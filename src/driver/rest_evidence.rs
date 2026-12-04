/// Causal settle window inside the rest-pose gate for CAN drivers (Damiao, RobStride): after a
/// motion command or enable write returns from `transmit()`, frames whose kernel/transport receive
/// time is not strictly greater than `write_done + TORQUE_CAUSAL_SETTLE_WINDOW` are never evidence
/// for the rest-pose gate.
pub const TORQUE_CAUSAL_SETTLE_WINDOW: Duration = Duration::from_millis(20);
/// Number of consecutive agreeing causal samples (distinct control releases) required before
/// `"at rest pose"` is confirmed by the rest-pose gate. A single sample never confirms.
pub const EVIDENCE_WINDOW_SAMPLES: u8 = 3;
/// Minimum time span between the 1st and K-th causal sample of the rest-pose evidence window
/// (spanning at least 2 control ticks at 50 Hz = 20 ms; prevents same-tick bursts from confirming).
pub const EVIDENCE_WINDOW_MIN_SPAN: Duration = Duration::from_millis(20);
/// Spacing between read-only causal status probes while awaiting the rest-pose gate.
const EVIDENCE_PROBE_INTERVAL: Duration = Duration::from_millis(10);
/// Time bound of one Damiao receive pass (with at most 64 frames).
pub const DAMIAO_RX_PASS: Duration = Duration::from_millis(5);
/// Maximum age for Damiao joint feedback to still be considered valid.
const DAMIAO_FEEDBACK_VALID_WINDOW: Duration = Duration::from_millis(250);

/// Zero-allocation per-pass rest compliance check on not-yet-disabled arm joints once K=3 rest
/// evidence was established before the first disable frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RemainingRestStatus {
    AllAtRest,
    NeedFreshFeedback,
    MovedBeyondRest { joint: usize },
}

/// Zero-allocation status of a driver's K=3 causal rest-pose evidence window (S2 / L1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestPoseGateStatus {
    /// Completed RX drain and every arm joint has K=3 consecutive causal samples spanning >= 2
    /// control ticks within the rest-pose tolerance.
    Confirmed,
    /// No arm joint has been observed outside the rest pose; confirmation is waiting ONLY on
    /// completing an exhausted RX drain / poisoned line drain OR accumulating the remaining
    /// K=3 consecutive causal rest-pose samples across >= 2 control ticks. Retryable within
    /// the 1 s stopped-disable request lifetime (L1).
    PendingDrainOrWindow,
    /// RX drain is complete and no arm joint disagrees with rest, yet at least one arm joint
    /// lacks fresh (<= 100 ms) feedback (silent/stale bus).
    StaleOrMissing,
    /// Missing rest-pose configuration, non-finite feedback, or a real non-rest pose was observed.
    RefusedNonRest,
}

/// Result of feeding one agreeing rest-pose sample into [`CausalWindow`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::driver) enum WindowRecord {
    Accepted,
    IgnoredOlder,
    OffsetDrifted,
}

/// Fixed capacity for distinct-release timestamps tracked inside [`CausalWindow`] (zero-alloc).
const CAUSAL_WINDOW_CAP: usize = 32;

/// Zero-allocation K=3 consecutive causal rest-pose evidence accumulator shared across all drivers.
///
/// Confirmation requires at least `EVIDENCE_WINDOW_SAMPLES` (3) **distinct control releases**
/// whose timestamps ALL lie within `max_age` of `now`, spanning at least
/// `EVIDENCE_WINDOW_MIN_SPAN` (20 ms) from the oldest still-fresh sample to the newest sample.
/// Multiple queued frames within the same control release update the current release's timestamp
/// without incrementing the distinct-release count. Any disagreeing sample, gap `> max_gap`, or
/// `CLOCK_REALTIME - CLOCK_MONOTONIC` offset change `> 1 ms` resets the window.
#[derive(Clone, Copy, Debug)]
struct CausalWindow {
    len: u8,
    samples: [Option<Instant>; CAUSAL_WINDOW_CAP],
    last_release: u64,
    anchor_offset_ns: Option<i128>,
}

impl Default for CausalWindow {
    fn default() -> Self {
        Self {
            len: 0,
            samples: [None; CAUSAL_WINDOW_CAP],
            last_release: 0,
            anchor_offset_ns: None,
        }
    }
}

impl CausalWindow {
    #[inline]
    fn reset(&mut self) {
        *self = Self::default();
    }

    #[inline]
    fn last_rx(&self) -> Option<Instant> {
        self.len.checked_sub(1).and_then(|i| self.samples[usize::from(i)])
    }

    #[inline]
    fn record_agree(
        &mut self,
        rx_at: Instant,
        release_id: u64,
        max_gap: Duration,
        offset_ns: Option<i128>,
    ) -> WindowRecord {
        if self.len > 0 {
            match (self.anchor_offset_ns, offset_ns) {
                (Some(anchor), Some(cur))
                    if (cur - anchor).abs() > MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS =>
                {
                    self.reset();
                    return WindowRecord::OffsetDrifted;
                }
                (Some(_), None) | (None, Some(_)) => {
                    self.reset();
                    return WindowRecord::OffsetDrifted;
                }
                _ => {}
            }
        }
        if self.last_rx().is_some_and(|prev| rx_at < prev) {
            return WindowRecord::IgnoredOlder;
        }
        if self.len == 0
            || self
                .last_rx()
                .is_some_and(|prev| rx_at.saturating_duration_since(prev) > max_gap)
        {
            self.samples = [None; CAUSAL_WINDOW_CAP];
            self.samples[0] = Some(rx_at);
            self.len = 1;
            self.last_release = release_id;
            self.anchor_offset_ns = offset_ns;
        } else if release_id == self.last_release {
            // Same control release: multiple queued samples never count as > 1 tick.
            self.samples[usize::from(self.len - 1)] = Some(rx_at);
        } else {
            // Evict any prefix samples already older than `max_gap` relative to `rx_at`:
            // timestamps are monotonically non-decreasing, so aged-out entries can never be fresh.
            let len = usize::from(self.len);
            let mut keep_from = 0usize;
            while keep_from < len {
                if self.samples[keep_from]
                    .is_some_and(|ts| rx_at.saturating_duration_since(ts) > max_gap)
                {
                    keep_from += 1;
                } else {
                    break;
                }
            }
            if keep_from > 0 {
                let remaining = len - keep_from;
                for i in 0..remaining {
                    self.samples[i] = self.samples[keep_from + i];
                }
                for i in remaining..len {
                    self.samples[i] = None;
                }
                self.len = remaining as u8;
            }
            // If > CAUSAL_WINDOW_CAP distinct releases arrived inside `max_gap`, drop an interior
            // entry (`samples[1]`) so the oldest fresh timestamp (`samples[0]`) and all newest
            // entries remain exact without falsely shrinking the span.
            if usize::from(self.len) == CAUSAL_WINDOW_CAP {
                for i in 1..(CAUSAL_WINDOW_CAP - 1) {
                    self.samples[i] = self.samples[i + 1];
                }
                self.samples[CAUSAL_WINDOW_CAP - 1] = None;
                self.len -= 1;
            }
            let idx = usize::from(self.len);
            self.samples[idx] = Some(rx_at);
            self.len += 1;
            self.last_release = release_id;
        }
        WindowRecord::Accepted
    }

    #[inline]
    fn record_disagree(&mut self) {
        self.reset();
    }

    #[inline]
    fn is_confirmed(&self, now: Instant, max_age: Duration) -> bool {
        let len = usize::from(self.len);
        if len < usize::from(EVIDENCE_WINDOW_SAMPLES) {
            return false;
        }
        let Some(last) = self.samples[len - 1] else {
            return false;
        };
        if last > now || now.saturating_duration_since(last) > max_age {
            return false;
        }
        let mut first_fresh_idx = None;
        for i in 0..len {
            if let Some(ts) = self.samples[i] {
                if ts <= now && now.saturating_duration_since(ts) <= max_age {
                    first_fresh_idx = Some(i);
                    break;
                }
            }
        }
        let Some(start) = first_fresh_idx else {
            return false;
        };
        let fresh_count = len - start;
        let Some(first_fresh) = self.samples[start] else {
            return false;
        };
        fresh_count >= usize::from(EVIDENCE_WINDOW_SAMPLES)
            && last.saturating_duration_since(first_fresh) >= EVIDENCE_WINDOW_MIN_SPAN
    }
}

/// Whole-arm K=3 causal confirmation window shared by CAN drivers (`DamiaoArmDriver`,
/// `RobStrideArmDriver`). Supports both simultaneous and staggered multi-release updates while
/// requiring every arm joint to agree on the full [`RestPoseEnvelope`] (including aggregate
/// `max_total_deviation`, per-joint velocity, and support torque) within `env.feedback_max_age`
/// inter-axis skew before crediting a round toward K=3. Zero heap allocations.
#[derive(Clone, Copy, Debug)]
pub(crate) struct WholeArmRestWindow {
    window: CausalWindow,
    round_seen_mask: u32,
    round_oldest_rx: Option<Instant>,
    round_newest_rx: Option<Instant>,
    round_offset_ns: Option<i128>,
    last_agree_rx: [Option<Instant>; crate::rt_core::mailbox::MAX_DOF],
    #[cfg(not(target_arch = "wasm32"))]
    last_verdict: Option<crate::torque::RestEnvelopeVerdict>,
}

impl Default for WholeArmRestWindow {
    fn default() -> Self {
        Self {
            window: CausalWindow::default(),
            round_seen_mask: 0,
            round_oldest_rx: None,
            round_newest_rx: None,
            round_offset_ns: None,
            last_agree_rx: [None; crate::rt_core::mailbox::MAX_DOF],
            #[cfg(not(target_arch = "wasm32"))]
            last_verdict: None,
        }
    }
}

impl WholeArmRestWindow {
    #[inline]
    pub(crate) fn reset(&mut self) {
        self.window.reset();
        self.clear_round();
        self.last_agree_rx = [None; crate::rt_core::mailbox::MAX_DOF];
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.last_verdict = None;
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub(crate) fn last_verdict(&self) -> Option<crate::torque::RestEnvelopeVerdict> {
        self.last_verdict
    }

    #[inline]
    fn clear_round(&mut self) {
        self.round_seen_mask = 0;
        self.round_oldest_rx = None;
        self.round_newest_rx = None;
        self.round_offset_ns = None;
    }

    /// Retains only arm joints in `round_seen_mask` whose `last_agree_rx` is at least `min_rx`
    /// and matches `pose_feedback_instant`, recomputing `round_oldest_rx` / `round_newest_rx`.
    /// Prevents older queued hold replies (`IgnoredOlder` / stale skew) from discarding already-
    /// decoded newer joints in the same release before the remaining joints of that batch arrive.
    fn prune_round_older_than(
        &mut self,
        env: &RestPoseEnvelope,
        pose_feedback_instant: &[Option<Instant>],
        min_rx: Instant,
    ) {
        let mut mask = 0u32;
        let mut oldest: Option<Instant> = None;
        let mut newest: Option<Instant> = None;
        for &j in env.arm_joint_indices() {
            if j < 32 && (self.round_seen_mask & (1u32 << j)) != 0 {
                if let (Some(at), Some(cur)) = (
                    self.last_agree_rx.get(j).copied().flatten(),
                    pose_feedback_instant.get(j).copied().flatten(),
                ) {
                    if at == cur && at >= min_rx {
                        mask |= 1u32 << j;
                        oldest = Some(oldest.map_or(at, |o| o.min(at)));
                        newest = Some(newest.map_or(at, |n| n.max(at)));
                    }
                }
            }
        }
        self.round_seen_mask = mask;
        self.round_oldest_rx = oldest;
        self.round_newest_rx = newest;
        if mask == 0 {
            self.round_offset_ns = None;
        }
    }

    #[inline]
    pub(crate) fn round_seen_mask(&self) -> u32 {
        self.round_seen_mask
    }

    #[inline]
    pub(crate) fn is_confirmed(&self, now: Instant, max_age: Duration) -> bool {
        self.window.is_confirmed(now, max_age)
    }

    #[inline]
    fn offset_drifted(anchor: Option<i128>, cur: Option<i128>) -> bool {
        match (anchor, cur) {
            (Some(a), Some(c)) => (c - a).abs() > MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS,
            (Some(_), None) | (None, Some(_)) => true,
            (None, None) => false,
        }
    }

    fn eval_whole_arm_snapshot(
        &self,
        env: &RestPoseEnvelope,
        cached_states: &[JointState],
        pose_feedback_instant: &[Option<Instant>],
        feedback_queue_bound: &[Option<Instant>],
        caps: DriverCapabilities,
    ) -> Result<Option<Instant>, ()> {
        let arm_joints = env.arm_joint_indices();
        let mut states = [JointState::default(); crate::rt_core::mailbox::MAX_DOF];
        let mut min_rx: Option<Instant> = None;
        let mut max_rx: Option<Instant> = None;
        for (k, &j) in arm_joints.iter().enumerate() {
            let (Some(s), Some(t), Some(agree_t), Some(_qb)) = (
                cached_states.get(j),
                pose_feedback_instant.get(j).copied().flatten(),
                self.last_agree_rx.get(j).copied().flatten(),
                feedback_queue_bound.get(j).copied().flatten(),
            ) else {
                return Ok(None);
            };
            if agree_t != t {
                return Ok(None);
            }
            if !joint_state_valid(s, caps) {
                return Err(());
            }
            states[k] = *s;
            min_rx = Some(min_rx.map_or(t, |m| m.min(t)));
            max_rx = Some(max_rx.map_or(t, |m| m.max(t)));
        }
        let (Some(oldest_rx), Some(newest_rx)) = (min_rx, max_rx) else {
            return Ok(None);
        };
        if newest_rx.saturating_duration_since(oldest_rx) > env.feedback_max_age {
            return Ok(None);
        }
        for &j in arm_joints {
            if !feedback_queue_bound
                .get(j)
                .copied()
                .flatten()
                .is_some_and(|qb| newest_rx.saturating_duration_since(qb) <= env.feedback_max_age)
            {
                return Ok(None);
            }
        }
        if env
            .check_arm_sample(&states[..arm_joints.len()], caps, None)
            .is_err()
        {
            return Err(());
        }
        Ok(Some(oldest_rx))
    }

    #[allow(clippy::too_many_arguments)]
    pub(in crate::driver) fn observe_arm_sample(
        &mut self,
        joint: usize,
        rx_at: Instant,
        release_id: u64,
        decode_offset_ns: Option<i128>,
        env: &RestPoseEnvelope,
        cached_states: &[JointState],
        pose_feedback_instant: &[Option<Instant>],
        feedback_queue_bound: &[Option<Instant>],
        caps: DriverCapabilities,
    ) -> WindowRecord {
        let Some(st) = cached_states.get(joint) else {
            self.reset();
            return WindowRecord::Accepted;
        };
        if env.check_joint(joint, st, caps, None).is_err() {
            self.reset();
            #[cfg(not(target_arch = "wasm32"))]
            {
                self.last_verdict = Some(crate::torque::RestEnvelopeVerdict::NotAtRest);
            }
            return WindowRecord::Accepted;
        }
        if (self.round_seen_mask != 0 && Self::offset_drifted(self.round_offset_ns, decode_offset_ns))
            || (self.window.len > 0 && Self::offset_drifted(self.window.anchor_offset_ns, decode_offset_ns))
        {
            self.reset();
            return WindowRecord::OffsetDrifted;
        }
        if joint < self.last_agree_rx.len() {
            self.last_agree_rx[joint] = Some(rx_at);
        }
        // If this control release already credited a round, do NOT bleed the remaining frames of
        // the same release into `round_seen_mask` for the next round; instead keep checking the
        // whole-arm envelope and advance this release's credited timestamp if `oldest_rx` moved.
        if self.window.len > 0 && release_id == self.window.last_release {
            match self.eval_whole_arm_snapshot(
                env,
                cached_states,
                pose_feedback_instant,
                feedback_queue_bound,
                caps,
            ) {
                Ok(Some(oldest_rx)) => {
                    let rec = self.window.record_agree(
                        oldest_rx,
                        release_id,
                        env.feedback_max_age,
                        decode_offset_ns,
                    );
                    if rec == WindowRecord::OffsetDrifted {
                        self.reset();
                    } else {
                        #[cfg(not(target_arch = "wasm32"))]
                        {
                            self.last_verdict = self
                                .window
                                .is_confirmed(rx_at, env.feedback_max_age)
                                .then_some(crate::torque::RestEnvelopeVerdict::AtRest);
                        }
                    }
                    return rec;
                }
                Ok(None) => return WindowRecord::Accepted,
                Err(()) => {
                    self.reset();
                    #[cfg(not(target_arch = "wasm32"))]
                    {
                        self.last_verdict = Some(crate::torque::RestEnvelopeVerdict::NotAtRest);
                    }
                    return WindowRecord::Accepted;
                }
            }
        }
        if self.round_seen_mask == 0 {
            self.round_oldest_rx = Some(rx_at);
            self.round_newest_rx = Some(rx_at);
            self.round_offset_ns = decode_offset_ns;
        } else {
            let oldest = self.round_oldest_rx.map_or(rx_at, |o| o.min(rx_at));
            let newest = self.round_newest_rx.map_or(rx_at, |n| n.max(rx_at));
            if newest.saturating_duration_since(oldest) > env.feedback_max_age {
                self.round_seen_mask = 0;
                self.round_oldest_rx = Some(rx_at);
                self.round_newest_rx = Some(rx_at);
                self.round_offset_ns = decode_offset_ns;
            } else {
                self.round_oldest_rx = Some(oldest);
                self.round_newest_rx = Some(newest);
            }
        }
        if joint < 32 {
            self.round_seen_mask |= 1u32 << joint;
        }
        let arm_mask = env.arm_mask();
        if arm_mask == 0 || (self.round_seen_mask & arm_mask) != arm_mask {
            return WindowRecord::Accepted;
        }
        let oldest_rx = match self.eval_whole_arm_snapshot(
            env,
            cached_states,
            pose_feedback_instant,
            feedback_queue_bound,
            caps,
        ) {
            Ok(Some(t)) => t,
            Ok(None) => {
                let min_keep = rx_at
                    .checked_sub(env.feedback_max_age)
                    .unwrap_or(rx_at);
                self.prune_round_older_than(env, pose_feedback_instant, min_keep);
                return WindowRecord::Accepted;
            }
            Err(()) => {
                self.reset();
                #[cfg(not(target_arch = "wasm32"))]
                {
                    self.last_verdict = Some(crate::torque::RestEnvelopeVerdict::NotAtRest);
                }
                return WindowRecord::Accepted;
            }
        };
        let rec = self
            .window
            .record_agree(oldest_rx, release_id, env.feedback_max_age, decode_offset_ns);
        match rec {
            WindowRecord::OffsetDrifted => self.reset(),
            WindowRecord::IgnoredOlder => {
                let min_keep = self.window.last_rx().unwrap_or(rx_at);
                self.prune_round_older_than(env, pose_feedback_instant, min_keep);
            }
            WindowRecord::Accepted => {
                self.clear_round();
                #[cfg(not(target_arch = "wasm32"))]
                {
                    self.last_verdict = self
                        .window
                        .is_confirmed(rx_at, env.feedback_max_age)
                        .then_some(crate::torque::RestEnvelopeVerdict::AtRest);
                }
            }
        }
        rec
    }
}
