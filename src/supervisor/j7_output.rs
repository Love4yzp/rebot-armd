//! J7 PosForce emission/staleness, TX stall accounting, tick output classification, and release TX cap helpers.

#[allow(unused_imports)]
use super::*;

impl SupervisorInner {

    /// Captures a single consistent `(stale, freeze_pos)` snapshot for J7 `PosForce` gating.
    /// Reuses Step 2's cached [`Self::rt_j7_pf_gate`] during an RT release (zero driver lock
    /// attempts on Step 4); outside an RT release, reads both fields under a single `try_lock()`.
    pub(crate) fn sample_pos_force_j7_gate(&self) -> J7PosForceGate {
        if let Some(gate) = self.rt_j7_pf_gate {
            return gate;
        }
        if self.check_pos_force_gripper_fresh_static().is_ok() {
            return J7PosForceGate::default();
        }
        J7PosForceGate {
            stale: true,
            freeze_pos: self.pos_force_j7_freeze_position(),
        }
    }

    /// Refuse new gripper targets while active `PosForce` J7 feedback is stale (`> 100 ms`).
    /// Returns [`ArmError::RejectedStatic`] so callers on `armd-control` allocate zero memory.
    pub(crate) fn check_pos_force_gripper_fresh(&self) -> Result<(), ArmError> {
        if let Err(code) = self.check_pos_force_gripper_fresh_static() {
            return Err(ArmError::RejectedStatic {
                status: 409,
                code,
                message: "Gripper (J7) position-force feedback is stale (> 100 ms); new gripper targets are refused until fresh feedback returns",
            });
        }
        Ok(())
    }

    /// Zero-alloc failure of a running or deferred-done gripper action (or `gripper=true` replay)
    /// when active `PosForce` J7 feedback is stale (`> 100 ms`). Snaps `commanded_positions[joint]`
    /// and `target_positions[joint]` to the last fresh J7 position and ends the action with code
    /// `"J7_FEEDBACK_STALE"`.
    pub(super) fn fail_running_gripper_for_j7_stale_rt(&mut self, joint: usize, deferred: Option<DeferredActionDone>) {
        let freeze_pos = self.pos_force_j7_freeze_position();
        let active_gripper_id = if self.active_reference_drives_gripper() {
            let old = self.active_trajectory.take();
            let id = old.as_ref().and_then(|a| a.action_id);
            if let Some(traj) = old {
                self.retire_active_trajectory(traj);
            }
            Some(id)
        } else {
            None
        };
        let deferred_gripper = deferred.filter(|d| d.is_gripper).or_else(|| {
            self.pending_deferred_done
                .as_ref()
                .is_some_and(|d| d.is_gripper)
                .then(|| self.pending_deferred_done.take())
                .flatten()
        });
        if active_gripper_id.is_none() && deferred_gripper.is_none() {
            return;
        }
        if let Some(fp) = freeze_pos {
            if joint < self.commanded_positions.len() {
                self.commanded_positions[joint] = fp;
            }
            if joint < self.target_positions.len() {
                self.target_positions[joint] = fp;
            }
        }
        if joint < self.commanded_velocities.len() {
            self.commanded_velocities[joint] = 0.0;
        }
        if let Some(id_opt) = active_gripper_id {
            if id_opt.is_none() && self.park_release == Some(ParkRelease::Opening) {
                self.park_release = None;
                self.park_gripper_contact = false;
                self.releasing = false;
            }
            if !self.pending_normal_unload {
                self.safety.mark_motion_finished();
            }
            let macro_sub = self.macro_run.as_ref().is_some_and(|m| Some(m.id) == id_opt);
            if macro_sub {
                if let Some(m) = self.macro_run.as_mut() {
                    m.sub = SubState::Failed {
                        code: crate::safety::BoundedText::new("J7_FEEDBACK_STALE"),
                        message: crate::motion::StepErrorText::new(
                            "Gripper (J7) position-force feedback became stale (> 100 ms)",
                        ),
                    };
                }
            } else if let Some(id) = id_opt {
                let mut msg = self.take_action_msg_buf(id, 160);
                msg.clear();
                msg.push_str("Gripper (J7) position-force feedback became stale (> 100 ms)");
                self.finish_action(id, "failed", Some("J7_FEEDBACK_STALE"), Some(msg), None, None, None);
            }
        }
        if let Some(done) = deferred_gripper {
            if !self.pending_normal_unload {
                self.safety.mark_motion_finished();
            }
            match done.target {
                DeferredCompletionTarget::MacroSub { action_id, ticket } => {
                    if let Some(m) = self.macro_run.as_mut().filter(|m| {
                        m.id == action_id && m.ticket() == Some(ticket) && !m.stop_requested && m.sub == SubState::Running
                    }) {
                        m.sub = SubState::Failed {
                            code: crate::safety::BoundedText::new("J7_FEEDBACK_STALE"),
                            message: crate::motion::StepErrorText::new(
                                "Gripper (J7) position-force feedback became stale (> 100 ms)",
                            ),
                        };
                    }
                }
                DeferredCompletionTarget::Action(id) => {
                    let mut msg = self.take_action_msg_buf(id, 160);
                    msg.clear();
                    msg.push_str("Gripper (J7) position-force feedback became stale (> 100 ms)");
                    self.finish_action(id, "failed", Some("J7_FEEDBACK_STALE"), Some(msg), None, None, None);
                }
                DeferredCompletionTarget::ParkRelease(ParkRelease::Opening) => {
                    self.park_release = None;
                    self.park_gripper_contact = false;
                    self.releasing = false;
                }
                DeferredCompletionTarget::ParkRelease(ParkRelease::Closing)
                | DeferredCompletionTarget::MacroFinish { .. }
                | DeferredCompletionTarget::Anonymous => {}
            }
        }
    }

    /// Maximum consecutive non-stopped ticks any joint has gone without a completed target TX.
    pub(super) fn max_tx_joint_no_progress_ticks(&self) -> u32 {
        let n = self.config.dof.min(self.tx_joint_no_progress_ticks.len());
        self.tx_joint_no_progress_ticks[..n].iter().copied().max().unwrap_or(0)
    }

    /// Maximum elapsed driver-clock duration any joint has gone without a completed target TX.
    pub(super) fn max_tx_joint_no_progress_age(&self, now: Instant) -> Option<Duration> {
        let n = self.config.dof.min(self.tx_joint_no_progress_since.len());
        self.tx_joint_no_progress_since[..n]
            .iter()
            .flatten()
            .map(|since| now.saturating_duration_since(*since))
            .max()
    }

    /// Zero-allocation motion stall latch (`CAN_TX_STALLED`) routed through `SafetyManager::latch`.
    pub(super) fn latch_can_tx_stalled_motion(&mut self, detail: crate::safety::TxStallDetail, now: Instant) {
        self.reset_tx_joint_progress();
        if let Some(d) = self.driver.as_mut() {
            let _ = d.try_with_mut(|drv| {
                drv.tx_mut().discard_pending_tx();
                drv.tx_mut().clear_tx_probe();
            });
        }
        self.stop_motion();
        self.tracking.invalidate();
        self.commanded_velocities.fill(0.0);
        if self.measured_positions.iter().all(|q| q.is_finite()) {
            copy_into(&mut self.commanded_positions, &self.measured_positions);
            copy_into(&mut self.target_positions, &self.measured_positions);
        }
        if !self.safety.state().is_stopped() {
            self.safety.latch(
                crate::safety::FaultKind::CanTxStalled,
                crate::safety::FaultDetail::CanTxStalled(Some(detail)),
            );
            self.hold_tx_stalled_latched = true;
            self.last_hold_tx_stall_log = Some(now);
        }
    }

    /// Per-motor (`(joint, slot)`) stopped-hold lack-of-progress accounting across ALL hold
    /// outcomes (`Complete`, `Deferred`, `Expired`, and hard `Error`):
    /// - Counts ticks in which a due motor's stopped-hold frame failed to reach the transport,
    ///   whether it remained queued, expired (`pending == 0`), or failed with a hard TX error.
    /// - Each motor's streak changes ONLY on that motor's own outcome: one motor's refusal
    ///   (e.g. stale feedback on J1 removing J1 from `due_mask`) never clears another motor's
    ///   no-progress streak.
    /// - When `reset_when_empty` is `true` and `due_mask == 0` (idle / disabled / nothing due),
    ///   resets progress counters and never latches `CAN_TX_STALLED`; when `reset_when_empty` is
    ///   `false` (e.g. an error pass where `due_mask == 0`), existing streaks are left intact.
    pub(super) fn account_stopped_hold_progress(
        &mut self,
        now: Instant,
        max_age: Duration,
        due_mask: u64,
        sent_mask: u64,
        queued: usize,
        dropped: usize,
        reset_when_empty: bool,
    ) {
        self.reset_tx_joint_progress();
        if due_mask == 0 {
            if reset_when_empty {
                self.reset_hold_tx_joint_progress();
            }
            return;
        }
        let slots = self
            .config
            .dof
            .saturating_mul(2)
            .min(self.hold_tx_no_progress_ticks.len())
            .min(self.hold_tx_no_progress_since.len())
            .min(64);
        let mut max_slot_ticks = 0u32;
        let mut max_slot_age = Duration::ZERO;
        for s in 0..slots {
            let bit = 1u64 << s;
            if (due_mask & bit) == 0 || (sent_mask & bit) != 0 {
                self.hold_tx_no_progress_ticks[s] = 0;
                self.hold_tx_no_progress_since[s] = None;
            } else {
                let ticks = self.hold_tx_no_progress_ticks[s].saturating_add(1);
                self.hold_tx_no_progress_ticks[s] = ticks;
                let since = *self.hold_tx_no_progress_since[s].get_or_insert(now);
                let age = now.saturating_duration_since(since);
                if ticks > max_slot_ticks {
                    max_slot_ticks = ticks;
                }
                if age > max_slot_age {
                    max_slot_age = age;
                }
            }
        }
        if max_slot_ticks == 0 || max_slot_age < max_age {
            return;
        }
        let mut escalated_now = false;
        if self.can_escalate_to_can_tx_stalled() {
            let detail = crate::safety::TxStallDetail {
                queued,
                dropped,
                age_ms: max_slot_age.as_millis().min(u128::from(u64::MAX)) as u64,
                limit_ms: max_age.as_millis().min(u128::from(u64::MAX)) as u64,
                consecutive_ticks: max_slot_ticks,
                is_hold: true,
            };
            self.safety.latch(
                crate::safety::FaultKind::CanTxStalled,
                crate::safety::FaultDetail::CanTxStalled(Some(detail)),
            );
            self.hold_tx_stalled_latched = true;
            // Single log event on the transition (emitted or deferred by `SafetyManager::latch`).
            self.last_hold_tx_stall_log = Some(now);
            escalated_now = true;
        }
        if !escalated_now && !self.safety.deferred_logging() && self.should_log_hold_tx_stall(now) {
            let age_ms = max_slot_age.as_millis().min(u128::from(u64::MAX)) as u64;
            let limit_ms = max_age.as_millis().min(u128::from(u64::MAX)) as u64;
            if dropped > 0 {
                tracing::error!(
                    dropped,
                    queued,
                    age_ms,
                    limit_ms,
                    consecutive_ticks = max_slot_ticks,
                    "Stopped hold CAN TX expired without reaching transport"
                );
            } else {
                tracing::error!(
                    queued,
                    age_ms,
                    limit_ms,
                    consecutive_ticks = max_slot_ticks,
                    "Stopped hold CAN TX stalled without reaching transport within age limit"
                );
            }
        }
    }

    /// Current owner `(stop_gen, estop_epoch, lease_gen)` stamp read in the tick epilogue (and
    /// used for non-target `Hold`/`Stop` intents). NEVER used to stamp a `PosForceIntent::Target`:
    /// every `Target` carries the A1 [`AdmissionStamp`] captured in `self.j7_admitted_stamp`.
    #[inline]
    pub(crate) fn current_j7_intent_stamp(&self) -> crate::driver::PosForceIntentStamp {
        let lease_gen = if self.pending_disconnect_hold.load(Ordering::SeqCst) > 0 {
            0
        } else {
            let cur = self.lease_gen_mirror.load(Ordering::SeqCst);
            let fenced = self.atomic_fenced_lease_gen.load(Ordering::SeqCst);
            if cur > 0 && cur > fenced { cur } else { 0 }
        };
        crate::driver::PosForceIntentStamp {
            stop_gen: self.current_stop_gen(),
            estop_epoch: self.safety.epoch_id(),
            lease_gen,
        }
    }
}
