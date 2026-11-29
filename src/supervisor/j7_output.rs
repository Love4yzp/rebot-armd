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

    /// Single owner-side J7 `PosForce` (`0x307`) emitter invoked strictly ONCE per control tick
    /// via [`Self::emit_j7_tick_epilogue`] in `tick_control_inner` (shared by BOTH Legacy and RT
    /// Executor owners).
    ///
    /// Runs AFTER whatever arm-write path ran (whether that path succeeded, refused, tripped the
    /// MIT fence, hit `BuildRefused`, had an invalid caller target, or returned early) and merges
    /// J7's progress masks and freshness status into `tick_output` without heap allocation.
    pub(super) fn emit_and_merge_pos_force_j7(
        drv: &mut dyn ArmDriver,
        j7_is_hold: bool,
        intent: crate::driver::PosForceIntent,
        current_stamp: crate::driver::PosForceIntentStamp,
        cutoff: Option<EffectiveTxCutoff>,
        tick_output: &mut TickOutput,
        allow_output_accepted: &mut bool,
    ) -> Option<(usize, crate::driver::JointHoldStatus)> {
        use crate::driver::{ArmDriverError, JointHoldStatus, PosForceEmitOutcome};
        // Reported `drv.enable_state()` is telemetry only (R10): never suppress J7 hold or
        // freeze frames based on feedback-claimed enable state.
        // Single effective TX cutoff with the stop/hold/freeze exception:
        // - Fresh J7 `Target` motion respects the active action/macro deadline (`drv_action_cutoff`)
        //   identically to arm motion frames (zero post-deadline target frames on the wire).
        // - Stop / Hold / Freeze-class J7 frames (`j7_is_hold`, explicit `Hold`/`Stop`, stale
        //   admission stamp degraded to `Hold`, or stale J7 feedback requiring a FREEZE frame)
        //   restore the unclipped control-release deadline (`drv_release_cap`) so an action/macro
        //   deadline ends motion and NEVER suppresses a stop, hold, or freeze.
        let j7_effective_hold_or_freeze = j7_is_hold
            || !matches!(intent.kind, crate::driver::PosForceIntentKind::Target { .. })
            || intent.stamp.is_stale_against(current_stamp)
            || !drv.pos_force().pos_force_feedback_fresh();
        let action_cap = cutoff.and_then(|c| c.drv_action_cutoff);
        if j7_effective_hold_or_freeze {
            if let Some(c) = cutoff {
                if c.drv_action_cutoff.is_some() {
                    drv.set_tx_release_deadline(Some(c.drv_release_cap));
                }
            }
        } else if let Some(cap) = action_cap {
            let pre_now = drv.clock_now();
            if matches!(tick_output, TickOutput::ActionDeadlineRefused { .. }) || pre_now >= cap {
                drv.tx_mut().discard_pending_tx();
                *allow_output_accepted = false;
                if !matches!(tick_output, TickOutput::ActionDeadlineRefused { .. }) {
                    *tick_output = TickOutput::ActionDeadlineRefused {
                        drv_now: pre_now,
                        pf_status: crate::driver::PosForceTxStatus::Unobserved,
                    };
                }
                return None;
            }
        }
        let now = drv.clock_now();
        let max_age = drv.tx().tx_frame_max_age();
        let emit_res = drv.pos_force_mut().emit_pos_force_j7(intent, current_stamp);
        if !j7_effective_hold_or_freeze
            && matches!(
                emit_res,
                Ok(PosForceEmitOutcome::Deferred { .. }
                    | PosForceEmitOutcome::SentHoldInsteadOfTarget { .. })
                    | Err(ArmDriverError::Transport(
                        crate::transport::TransportError::Timeout
                    ))
            )
            && action_cap.is_some_and(|cap| drv.clock_now() >= cap)
        {
            let refused_now = drv.clock_now();
            let pf_status = match emit_res {
                Ok(
                    PosForceEmitOutcome::Deferred { pf_status, .. }
                    | PosForceEmitOutcome::SentHoldInsteadOfTarget { pf_status, .. },
                ) => pf_status,
                _ => drv.pos_force_mut().take_last_pos_force_tx_status(),
            };
            drv.tx_mut().discard_pending_tx();
            *allow_output_accepted = false;
            *tick_output = TickOutput::ActionDeadlineRefused {
                drv_now: refused_now,
                pf_status,
            };
            return None;
        }
        let mut hold_status_update: Option<(usize, JointHoldStatus)> = None;
        match emit_res {
            Ok(PosForceEmitOutcome::NotApplicable) => {}
            Ok(PosForceEmitOutcome::AwaitingFirstFresh { joint, pf_status }) => {
                hold_status_update = Some((joint, JointHoldStatus::UnheldNoFreshFeedback));
                match tick_output {
                    TickOutput::None => {
                        *tick_output = TickOutput::Complete {
                            is_hold: j7_is_hold,
                            now,
                            max_age,
                            due_mask: 0,
                            sent_mask: 0,
                            pf_status,
                        };
                    }
                    TickOutput::ActionDeadlineRefused { pf_status: dst_pf, .. }
                    | TickOutput::Complete { pf_status: dst_pf, .. }
                    | TickOutput::Deferred { pf_status: dst_pf, .. }
                    | TickOutput::Expired { pf_status: dst_pf, .. }
                    | TickOutput::Error { pf_status: dst_pf, .. } => {
                        *dst_pf = pf_status;
                    }
                    TickOutput::EstopInhibited { .. } | TickOutput::LeaseFenced => {}
                }
            }
            Ok(PosForceEmitOutcome::Sent { joint, pf_status, .. }) => {
                let status = if matches!(pf_status, crate::driver::PosForceTxStatus::Stale { .. }) {
                    JointHoldStatus::HeldStaleTarget
                } else {
                    JointHoldStatus::Held
                };
                hold_status_update = Some((joint, status));
                let pf_bit_hold = if joint.saturating_mul(2) < 64 {
                    1u64 << (joint * 2)
                } else {
                    0
                };
                let pf_bit_motion = if joint < 64 { 1u64 << joint } else { 0 };
                match tick_output {
                    TickOutput::None => {
                        *tick_output = TickOutput::Complete {
                            is_hold: j7_is_hold,
                            now,
                            max_age,
                            due_mask: if j7_is_hold { pf_bit_hold } else { 0 },
                            sent_mask: if j7_is_hold { pf_bit_hold } else { 0 },
                            pf_status,
                        };
                    }
                    TickOutput::ActionDeadlineRefused { pf_status: dst_pf, .. } => {
                        *dst_pf = pf_status;
                    }
                    TickOutput::Complete { is_hold, due_mask, sent_mask, pf_status: dst_pf, .. } => {
                        if *is_hold {
                            *due_mask |= pf_bit_hold;
                            *sent_mask |= pf_bit_hold;
                        }
                        *dst_pf = pf_status;
                    }
                    TickOutput::Deferred { is_hold, due_mask, sent_mask, pf_status: dst_pf, .. } => {
                        if *is_hold {
                            *due_mask |= pf_bit_hold;
                            *sent_mask |= pf_bit_hold;
                        } else {
                            *sent_mask |= pf_bit_motion;
                        }
                        *dst_pf = pf_status;
                    }
                    TickOutput::Expired { is_hold, due_mask, sent_mask, pf_status: dst_pf, .. } => {
                        if *is_hold {
                            *due_mask |= pf_bit_hold;
                            *sent_mask |= pf_bit_hold;
                        }
                        *dst_pf = pf_status;
                    }
                    TickOutput::Error { is_hold, sent_any, due_mask, sent_mask, pf_status: dst_pf, .. } => {
                        if *is_hold {
                            *sent_any = true;
                            *due_mask |= pf_bit_hold;
                            *sent_mask |= pf_bit_hold;
                        }
                        *dst_pf = pf_status;
                    }
                    TickOutput::EstopInhibited { .. } | TickOutput::LeaseFenced => {}
                }
            }
            Ok(PosForceEmitOutcome::SentHoldInsteadOfTarget { joint, pf_status, .. }) => {
                // Stationary continuity Hold reached the wire (keeping J7 held), while the
                // requested J7 motion Target was NOT transmitted: never count the requested
                // output as accepted; defer it to the next release.
                let status = if matches!(pf_status, crate::driver::PosForceTxStatus::Stale { .. }) {
                    JointHoldStatus::HeldStaleTarget
                } else {
                    JointHoldStatus::Held
                };
                hold_status_update = Some((joint, status));
                *allow_output_accepted = false;
                let pf_bit_hold = if joint.saturating_mul(2) < 64 {
                    1u64 << (joint * 2)
                } else {
                    0
                };
                match std::mem::replace(tick_output, TickOutput::None) {
                    TickOutput::None => {
                        *tick_output = TickOutput::Deferred {
                            pending: 1,
                            now,
                            max_age,
                            oldest_age: drv.tx().oldest_pending_tx_age(),
                            due_mask: if j7_is_hold { pf_bit_hold } else { 0 },
                            is_hold: j7_is_hold,
                            sent_mask: if j7_is_hold { pf_bit_hold } else { 0 },
                            pf_status,
                        };
                    }
                    TickOutput::ActionDeadlineRefused { drv_now, .. } => {
                        *tick_output = TickOutput::ActionDeadlineRefused { drv_now, pf_status };
                    }
                    TickOutput::Complete { is_hold, now, max_age, due_mask, sent_mask, .. } => {
                        *tick_output = TickOutput::Deferred {
                            pending: 1,
                            now,
                            max_age,
                            oldest_age: drv.tx().oldest_pending_tx_age(),
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { 0 },
                            is_hold,
                            sent_mask: if is_hold {
                                sent_mask | pf_bit_hold
                            } else {
                                drv.tx().last_target_tx_sent_mask()
                            },
                            pf_status,
                        };
                    }
                    TickOutput::Deferred {
                        pending,
                        now,
                        max_age,
                        oldest_age,
                        due_mask,
                        is_hold,
                        sent_mask,
                        ..
                    } => {
                        *tick_output = TickOutput::Deferred {
                            pending: pending.saturating_add(1),
                            now,
                            max_age,
                            oldest_age: oldest_age.or_else(|| drv.tx().oldest_pending_tx_age()),
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { due_mask },
                            is_hold,
                            sent_mask: if is_hold { sent_mask | pf_bit_hold } else { sent_mask },
                            pf_status,
                        };
                    }
                    TickOutput::Expired {
                        dropped,
                        pending,
                        now,
                        max_age,
                        oldest_age,
                        due_mask,
                        sent_mask,
                        is_hold,
                        ..
                    } => {
                        *tick_output = TickOutput::Expired {
                            dropped,
                            pending: pending.saturating_add(1),
                            now,
                            max_age,
                            oldest_age,
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { due_mask },
                            sent_mask: if is_hold { sent_mask | pf_bit_hold } else { sent_mask },
                            is_hold,
                            pf_status,
                        };
                    }
                    TickOutput::Error {
                        message,
                        now,
                        max_age,
                        is_hold,
                        sent_any,
                        due_mask,
                        sent_mask,
                        ..
                    } => {
                        *tick_output = TickOutput::Error {
                            message,
                            now,
                            max_age,
                            is_hold,
                            sent_any: sent_any || is_hold,
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { due_mask },
                            sent_mask: if is_hold { sent_mask | pf_bit_hold } else { sent_mask },
                            pf_status,
                        };
                    }
                    TickOutput::EstopInhibited { is_hold } => {
                        *tick_output = TickOutput::EstopInhibited { is_hold };
                    }
                    TickOutput::LeaseFenced => {
                        *tick_output = TickOutput::LeaseFenced;
                    }
                }
            }
            Ok(PosForceEmitOutcome::Deferred { joint, pf_status }) => {
                hold_status_update = Some((joint, JointHoldStatus::Queued));
                let pf_bit_hold = if joint.saturating_mul(2) < 64 {
                    1u64 << (joint * 2)
                } else {
                    0
                };
                match std::mem::replace(tick_output, TickOutput::None) {
                    TickOutput::None => {
                        *tick_output = TickOutput::Deferred {
                            pending: 1,
                            now,
                            max_age,
                            oldest_age: drv.tx().oldest_pending_tx_age(),
                            due_mask: if j7_is_hold { pf_bit_hold } else { 0 },
                            is_hold: j7_is_hold,
                            sent_mask: 0,
                            pf_status,
                        };
                    }
                    TickOutput::ActionDeadlineRefused { drv_now, .. } => {
                        *tick_output = TickOutput::ActionDeadlineRefused { drv_now, pf_status };
                    }
                    TickOutput::Complete { is_hold, now, max_age, due_mask, sent_mask, .. } => {
                        *allow_output_accepted = false;
                        *tick_output = TickOutput::Deferred {
                            pending: 1,
                            now,
                            max_age,
                            oldest_age: drv.tx().oldest_pending_tx_age(),
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { 0 },
                            is_hold,
                            sent_mask: if is_hold { sent_mask } else { drv.tx().last_target_tx_sent_mask() },
                            pf_status,
                        };
                    }
                    TickOutput::Deferred {
                        pending,
                        now,
                        max_age,
                        oldest_age,
                        due_mask,
                        is_hold,
                        sent_mask,
                        ..
                    } => {
                        *tick_output = TickOutput::Deferred {
                            pending: pending.saturating_add(1),
                            now,
                            max_age,
                            oldest_age: oldest_age.or_else(|| drv.tx().oldest_pending_tx_age()),
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { due_mask },
                            is_hold,
                            sent_mask,
                            pf_status,
                        };
                    }
                    TickOutput::Expired {
                        dropped,
                        pending,
                        now,
                        max_age,
                        oldest_age,
                        due_mask,
                        sent_mask,
                        is_hold,
                        ..
                    } => {
                        *tick_output = TickOutput::Expired {
                            dropped,
                            pending: pending.saturating_add(1),
                            now,
                            max_age,
                            oldest_age,
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { due_mask },
                            sent_mask,
                            is_hold,
                            pf_status,
                        };
                    }
                    TickOutput::Error {
                        message,
                        now,
                        max_age,
                        is_hold,
                        sent_any,
                        due_mask,
                        sent_mask,
                        ..
                    } => {
                        *tick_output = TickOutput::Error {
                            message,
                            now,
                            max_age,
                            is_hold,
                            sent_any,
                            due_mask: if is_hold { due_mask | pf_bit_hold } else { due_mask },
                            sent_mask,
                            pf_status,
                        };
                    }
                    TickOutput::EstopInhibited { is_hold } => {
                        *tick_output = TickOutput::EstopInhibited { is_hold };
                    }
                    TickOutput::LeaseFenced => {
                        *tick_output = TickOutput::LeaseFenced;
                    }
                }
            }
            Err(ArmDriverError::EstopInhibited) => {
                if matches!(tick_output, TickOutput::None) {
                    *tick_output = TickOutput::EstopInhibited { is_hold: j7_is_hold };
                }
            }
            Err(ArmDriverError::LeaseFenced) => {
                if matches!(tick_output, TickOutput::None) {
                    *tick_output = TickOutput::LeaseFenced;
                }
            }
            Err(e) => {
                if let Some(c) = drv.pos_force().gripper_pos_force_info() {
                    hold_status_update = Some((c.joint, JointHoldStatus::UnheldTxFailed));
                }
                let pf_bit_hold = drv
                    .pos_force().gripper_pos_force_info()
                    .map_or(0, |c| if c.joint.saturating_mul(2) < 64 { 1u64 << (c.joint * 2) } else { 0 });
                let pf_status = drv.pos_force_mut().take_last_pos_force_tx_status();
                match tick_output {
                    TickOutput::ActionDeadlineRefused { pf_status: dst_pf, .. } => {
                        *dst_pf = pf_status;
                    }
                    TickOutput::Error { is_hold, due_mask, pf_status: dst_pf, .. }
                    | TickOutput::Expired { is_hold, due_mask, pf_status: dst_pf, .. } => {
                        if *is_hold {
                            *due_mask |= pf_bit_hold;
                        }
                        *dst_pf = pf_status;
                    }
                    TickOutput::Complete { is_hold, due_mask, sent_mask, .. }
                    | TickOutput::Deferred { is_hold, due_mask, sent_mask, .. } => {
                        let was_hold = *is_hold;
                        let prev_due = *due_mask;
                        let prev_sent = *sent_mask;
                        *allow_output_accepted = false;
                        let mut buf = crate::mit::OutputErrorText::empty();
                        e.write_bounded(&mut buf);
                        *tick_output = TickOutput::Error {
                            message: buf,
                            now,
                            max_age,
                            is_hold: was_hold || j7_is_hold,
                            sent_any: was_hold && prev_sent != 0,
                            due_mask: if was_hold || j7_is_hold { prev_due | pf_bit_hold } else { 0 },
                            sent_mask: if was_hold || j7_is_hold { prev_sent } else { 0 },
                            pf_status,
                        };
                    }
                    TickOutput::None => {
                        *allow_output_accepted = false;
                        let mut buf = crate::mit::OutputErrorText::empty();
                        e.write_bounded(&mut buf);
                        *tick_output = TickOutput::Error {
                            message: buf,
                            now,
                            max_age,
                            is_hold: j7_is_hold,
                            sent_any: false,
                            due_mask: if j7_is_hold { pf_bit_hold } else { 0 },
                            sent_mask: 0,
                            pf_status,
                        };
                    }
                    TickOutput::EstopInhibited { .. } | TickOutput::LeaseFenced => {}
                }
            }
        }
        hold_status_update
    }

    /// Tick-epilogue wrapper invoking [`Self::emit_and_merge_pos_force_j7`] directly on an
    /// exclusive RT driver (zero locks) or via non-blocking `try_lock()` on a legacy driver.
    pub(super) fn emit_j7_tick_epilogue(
        &mut self,
        j7_is_hold: bool,
        intent: crate::driver::PosForceIntent,
        current_stamp: crate::driver::PosForceIntentStamp,
        tick_output: &mut TickOutput,
        allow_output_accepted: &mut bool,
    ) {
        let cutoff = self.active_tx_cutoff;
        let Some(d) = self.driver.as_mut() else {
            return;
        };
        #[cfg(not(target_arch = "wasm32"))]
        let shadow_rt = &mut self.torque_shadow;
        let Some(hold_update) = d.try_with_mut_recover(|drv| {
            let out = Self::emit_and_merge_pos_force_j7(
                drv,
                j7_is_hold,
                intent,
                current_stamp,
                cutoff,
                tick_output,
                allow_output_accepted,
            );
            #[cfg(not(target_arch = "wasm32"))]
            shadow_rt.drain_from_driver(drv);
            out
        }) else {
            return;
        };
        if j7_is_hold {
            if let Some((joint, status)) = hold_update {
                if joint < self.measured_hold.joint_status.len() {
                    self.measured_hold.joint_status[joint] = status;
                }
            }
        }
    }

    /// Single shared constructor converting any bounded driver motion or stopped-hold write
    /// result into a zero-allocation [`TickOutput`] carrying attempt-scoped J7 freshness status.
    pub(crate) fn tick_output_from_driver_write(
        drv: &mut dyn ArmDriver,
        is_hold: bool,
        write_res: Result<crate::driver::TxBatchOutcome, crate::driver::ArmDriverError>,
    ) -> TickOutput {
        use crate::driver::TxBatchOutcome;
        let now = drv.clock_now();
        let max_age = drv.tx().tx_frame_max_age();
        let hold_sent_any = is_hold && drv.tx().last_hold_tx_sent_any();
        let due_mask = if is_hold { drv.tx().last_hold_tx_due_mask() } else { 0 };
        let hold_sent_mask = if is_hold { drv.tx().last_hold_tx_sent_mask() } else { 0 };
        let pf_status = drv.pos_force_mut().take_last_pos_force_tx_status();
        match write_res {
            Ok(TxBatchOutcome::Complete) => TickOutput::Complete {
                is_hold,
                now,
                max_age,
                due_mask,
                sent_mask: hold_sent_mask,
                pf_status,
            },
            Ok(TxBatchOutcome::Deferred { pending }) => TickOutput::Deferred {
                pending,
                now,
                max_age,
                oldest_age: drv.tx().oldest_pending_tx_age(),
                due_mask,
                is_hold,
                sent_mask: if is_hold { hold_sent_mask } else { drv.tx().last_target_tx_sent_mask() },
                pf_status,
            },
            Ok(TxBatchOutcome::Expired { dropped, pending }) => TickOutput::Expired {
                dropped,
                pending,
                now,
                max_age,
                oldest_age: drv.tx().last_tx_expired_age(),
                due_mask,
                sent_mask: hold_sent_mask,
                is_hold,
                pf_status,
            },
            Err(crate::driver::ArmDriverError::EstopInhibited) => {
                TickOutput::EstopInhibited { is_hold }
            }
            Err(crate::driver::ArmDriverError::LeaseFenced) => TickOutput::LeaseFenced,
            Err(e) => {
                let mut buf = crate::mit::OutputErrorText::empty();
                e.write_bounded(&mut buf);
                TickOutput::Error {
                    message: buf,
                    now,
                    max_age,
                    is_hold,
                    sent_any: hold_sent_any,
                    due_mask,
                    sent_mask: hold_sent_mask,
                    pf_status,
                }
            }
        }
    }

    /// Zero-allocation / zero-free motion halt for an RT fault latch on `skip_joint` (e.g. J7
    /// pos-force staleness): retires any active trajectory off-thread, clears servo/park/stream
    /// motion state WITHOUT calling allocating `stop_motion()`, snaps healthy joints to measured
    /// positions, and snaps `skip_joint` to its last fresh freeze position (when available).
    pub(super) fn halt_motion_for_fault_rt(&mut self, skip_joint: usize) {
        let freeze_pos = self.pos_force_j7_freeze_position();
        self.mit.park_after_hand_back = false;
        self.mit.deferred_park_action = None;
        self.release_servo_target();
        self.servo_settled_ticks.fill(0);
        self.clear_servo_ws_min_depths_rt();
        self.servo_stream_active = false;
        if let Some(old_traj) = self.active_trajectory.take() {
            self.retire_active_trajectory(old_traj);
        }
        self.pending_deferred_done = None;
        self.pending_normal_unload = false;
        self.clear_unload_settle();
        self.zero_check_persisting = None;
        self.gripper_stream_target = None;
        self.gripper_stream_contact = None;
        self.gripper_stream_lease = None;
        self.tracking.invalidate();
        self.commanded_velocities.fill(0.0);
        self.commanded_accelerations.fill(0.0);
        let dof = self.config.dof.min(self.commanded_positions.len()).min(self.measured_positions.len());
        for i in 0..dof {
            if i == skip_joint {
                if let Some(fp) = freeze_pos {
                    self.commanded_positions[i] = fp;
                }
            } else if self.measured_positions[i].is_finite() {
                self.commanded_positions[i] = self.measured_positions[i];
            }
        }
        copy_into(&mut self.target_positions, &self.commanded_positions);
    }

    /// Zero-allocation refusal for an in-flight planned motion (Cartesian path, replay, or
    /// quintic) whose next discrete tick increment fails static-load admission or restriction (M5).
    /// Keeps `commanded_positions` at the last safe reference, zeroes velocity, and fails the
    /// active action/macro with `STATIC_LOAD_LIMIT`.
    pub(crate) fn abort_planned_motion_static_load_rt(&mut self, action_id: Option<u64>) {
        if let Some(id) = action_id {
            if self
                .last_action
                .as_ref()
                .is_some_and(|a| a.id == id && a.is_running())
            {
                let mut msg = self.take_action_msg_buf(id, 192);
                msg.clear();
                let _ = core::fmt::Write::write_str(&mut msg, crate::power::STATIC_LOAD_LIMIT_MSG);
                self.finish_action(
                    id,
                    "failed",
                    Some("STATIC_LOAD_LIMIT"),
                    Some(msg),
                    None,
                    None,
                    None,
                );
            }
            if self.macro_run.as_ref().is_some_and(|m| m.id == id) {
                self.drop_macro_run("failed", Some("STATIC_LOAD_LIMIT"));
            }
        }
        self.replace_active_trajectory(None);
        self.pending_normal_unload = false;
        self.clear_unload_settle();
        self.quintic_settle = None;
        self.commanded_velocities.fill(0.0);
        copy_into(&mut self.target_positions, &self.commanded_positions);
        self.safety.mark_motion_finished();
        self.note_motion_limit(MotionLimitReason::Power, None);
    }

    /// Classify whether a `BusLoss` matches a synchronized multi-motor feedback drop (all
    /// previously reporting motors stale, with their last valid RX timestamps clustered within
    /// [`POWER_LOSS_SYNC_WINDOW_MS`]). Zero heap allocations, O(dof) timestamp comparisons.
    pub(crate) fn classify_bus_loss_detail(&self) -> Option<crate::safety::BusLossDetail> {
        let dof = self.config.dof.min(crate::model::MAX_MOTION_DOF);
        let mut reported = 0u8;
        let mut min_ts: Option<Instant> = None;
        let mut max_ts: Option<Instant> = None;
        for i in 0..dof {
            if let Some(ts) = self.last_valid_motor_rx[i] {
                reported = reported.saturating_add(1);
                min_ts = Some(min_ts.map_or(ts, |m| m.min(ts)));
                max_ts = Some(max_ts.map_or(ts, |m| m.max(ts)));
            }
        }
        if reported < 2 {
            return None;
        }
        let (min_ts, max_ts) = (min_ts?, max_ts?);
        let now = self.cached_driver_clock_now();
        // Every previously reporting motor must have gone stale (older than the 250 ms feedback
        // validity window), not merely experienced a single-axis silence or immediate read error
        // while other motors are still answering fresh frames.
        if now.saturating_duration_since(max_ts) < Duration::from_millis(250) {
            return None;
        }
        let spread = max_ts.saturating_duration_since(min_ts);
        if spread > Duration::from_millis(POWER_LOSS_SYNC_WINDOW_MS) {
            return None;
        }
        let last_power_a = self
            .power
            .last_valid_bus_a
            .or(self.power.last_valid_fast_a)
            .filter(|a| a.is_finite());
        Some(crate::safety::BusLossDetail {
            synchronized: true,
            reporting_motors: reported,
            spread_ms: spread.as_millis().min(u128::from(u64::MAX)) as u64,
            last_power_a,
        })
    }

    /// Notify the active driver that `BusLoss` latched so the next enable re-verifies `CTRL_MODE`
    /// and `TIMEOUT` causally across all motors. Non-blocking: defers via
    /// `pending_driver_bus_loss_notify` if the driver slot is currently contended.
    pub(crate) fn notify_driver_bus_loss(&mut self) {
        let notified = self
            .driver
            .as_mut()
            .and_then(|d| d.try_with_mut(|drv| drv.bus_recovery_mut().notify_bus_loss()).ok())
            .is_some();
        if !notified && self.driver.is_some() {
            self.pending_driver_bus_loss_notify = true;
        }
    }

    /// Single owner-side J7 position-force staleness handler shared by BOTH motion and stopped-hold
    /// paths:
    /// - `Fresh`: resets the staleness timer.
    /// - `Unobserved`: leaves state unchanged.
    /// - `Stale { joint, age, fresh_gen }`: immediately terminates any running gripper action with
    ///   `"J7_FEEDBACK_STALE"` (J7 gets the `vel_raw = 0` freeze frame at the last fresh measured
    ///   position plus a `0xCC` refresh while J1–J6 continue), and advances the continuous
    ///   staleness duration on the driver clock; at or above `damiao_gripper.feedback_stale_fault_ms`
    ///   (default 250 ms, 200..=450 ms), halts motion zero-alloc and latches recoverable
    ///   [`FaultKind::J7FeedbackStale`] once per fault episode.
    pub(super) fn handle_j7_feedback_staleness(
        &mut self,
        pf_status: crate::driver::PosForceTxStatus,
        now: Instant,
    ) {
        use crate::driver::PosForceTxStatus;
        match pf_status {
            PosForceTxStatus::Unobserved => {}
            PosForceTxStatus::Fresh => {
                self.j7_stale_since = None;
            }
            PosForceTxStatus::Stale { joint, age, fresh_gen } => {
                self.fail_running_gripper_for_j7_stale_rt(joint, None);
                let since = match self.j7_stale_since {
                    Some((gen, t)) if gen == fresh_gen => t,
                    _ => {
                        self.j7_stale_since = Some((fresh_gen, now));
                        now
                    }
                };
                let elapsed = now.saturating_duration_since(since);
                let effective_age = age.map_or(elapsed, |a| a.max(elapsed));
                let limit_ms = self.config.resolved_j7_stale_fault_ms();
                if effective_age >= Duration::from_millis(limit_ms)
                    && !self.safety.has_latched_fault_kind(crate::safety::FaultKind::J7FeedbackStale)
                {
                    self.halt_motion_for_fault_rt(joint);
                    let detail = crate::safety::J7StaleDetail {
                        joint: joint.min(u8::MAX as usize) as u8,
                        age_ms: Some(effective_age.as_millis().min(u128::from(u64::MAX)) as u64),
                        limit_ms,
                    };
                    self.safety.latch(
                        crate::safety::FaultKind::J7FeedbackStale,
                        crate::safety::FaultDetail::J7FeedbackStale(Some(detail)),
                    );
                }
            }
        }
    }

    /// Classify one release's (or immediate write's) bounded TX outcome. Returns `true` iff the
    /// submitted batch completed (`TickOutput::Complete`).
    /// - `count_release_streak`: `true` ONLY for periodic control releases (`tick_control`),
    ///   `false` for off-tick immediate writes (`gravity_comp_write_now`) so off-tick calls
    ///   never double-count against `tx_stall_ticks`.
    /// - `has_pending_motion`: when `output` is `TickOutput::None` during a periodic release,
    ///   preserves an active deferral streak ONLY while a genuinely pending motion batch remains
    ///   queued in the driver; otherwise resets the streak cleanly.
    pub(crate) fn classify_tick_output(
        &mut self,
        output: TickOutput,
        count_release_streak: bool,
        has_pending_motion: bool,
    ) -> bool {
        match output {
            TickOutput::None | TickOutput::LeaseFenced => {
                self.reset_hold_tx_joint_progress();
                if !self.is_torqued
                    || self.torque_intent == TorqueIntent::Off
                    || self.shutdown_committed
                {
                    self.reset_tx_joint_progress();
                    self.j7_stale_since = None;
                } else if count_release_streak && !has_pending_motion {
                    self.reset_tx_joint_progress();
                }
                false
            }
            TickOutput::EstopInhibited { is_hold } => {
                self.reset_tx_joint_progress();
                self.reset_hold_tx_joint_progress();
                if is_hold || self.safety.state().is_stopped() {
                    self.tracking.invalidate();
                    self.commanded_velocities.fill(0.0);
                    if self.measured_positions.iter().all(|q| q.is_finite()) {
                        copy_into(&mut self.commanded_positions, &self.measured_positions);
                        copy_into(&mut self.target_positions, &self.measured_positions);
                    }
                } else {
                    self.stop_motion();
                    self.tracking.invalidate();
                    self.commanded_velocities.fill(0.0);
                    if self.measured_positions.iter().all(|q| q.is_finite()) {
                        copy_into(&mut self.commanded_positions, &self.measured_positions);
                        copy_into(&mut self.target_positions, &self.measured_positions);
                    }
                    if !self.safety.has_latched_fault_code(FaultCode::DriverWriteFailed) {
                        self.safety.latch(
                            crate::safety::FaultKind::Other,
                            crate::safety::FaultDetail::formatted(FaultCode::DriverWriteFailed, |buf| {
                                buf.push_str("Control output failed: ");
                                buf.push_str(crate::driver::ESTOP_INHIBITED);
                            }),
                        );
                    }
                    if !self.safety.deferred_logging() {
                        tracing::error!("Control output failed: {}", crate::driver::ESTOP_INHIBITED);
                    }
                }
                false
            }
            TickOutput::ActionDeadlineRefused { drv_now, pf_status } => {
                // TX was refused by the active action/macro deadline, not a CAN bus stall:
                // clear any bus-stall streak and leave `batch_completed = false` so the tick's
                // post-output reconciliation terminates the expired action cleanly, while still
                // accounting any J7 staleness observed by a stop/hold/freeze epilogue frame.
                self.reset_tx_joint_progress();
                self.handle_j7_feedback_staleness(pf_status, drv_now);
                false
            }
            TickOutput::Complete { is_hold, now, max_age, due_mask, sent_mask, pf_status } => {
                self.reset_tx_joint_progress();
                if is_hold || self.safety.state().is_stopped() {
                    self.account_stopped_hold_progress(now, max_age, due_mask, sent_mask, 0, 0, true);
                } else {
                    self.reset_hold_tx_joint_progress();
                }
                self.handle_j7_feedback_staleness(pf_status, now);
                true
            }
            TickOutput::Deferred {
                pending,
                now,
                max_age,
                oldest_age,
                due_mask,
                is_hold,
                sent_mask,
                pf_status,
            } => {
                // Classify using the pass's original motion vs stopped-hold context BEFORE
                // `handle_j7_feedback_staleness` so a same-release J7 threshold crossing can never
                // mask a motion TX stall; both conditions record through `SafetyManager::latch`.
                let treat_as_hold = is_hold || self.safety.state().is_stopped();
                if treat_as_hold {
                    self.account_stopped_hold_progress(now, max_age, due_mask, sent_mask, pending, 0, true);
                    self.handle_j7_feedback_staleness(pf_status, now);
                    return false;
                }
                self.reset_hold_tx_joint_progress();

                if count_release_streak {
                    // Track per-motor lack of progress: joints that completed a target TX in this pass
                    // reset their streak, while unsent joints advance their own streak & age. Healthy
                    // partial passes where carry-over frames drain every 1-2 ticks never false-fault.
                    let n = self
                        .config
                        .dof
                        .min(self.tx_joint_no_progress_ticks.len())
                        .min(self.tx_joint_no_progress_since.len())
                        .min(64);
                    let mut max_joint_ticks = 0u32;
                    let mut max_joint_age = Duration::ZERO;
                    for j in 0..n {
                        if (sent_mask & (1u64 << j)) != 0 {
                            self.tx_joint_no_progress_ticks[j] = 0;
                            self.tx_joint_no_progress_since[j] = None;
                        } else {
                            let ticks = self.tx_joint_no_progress_ticks[j].saturating_add(1);
                            self.tx_joint_no_progress_ticks[j] = ticks;
                            let since = *self.tx_joint_no_progress_since[j].get_or_insert(now);
                            let age = now.saturating_duration_since(since);
                            if ticks > max_joint_ticks {
                                max_joint_ticks = ticks;
                            }
                            if age > max_joint_age {
                                max_joint_age = age;
                            }
                        }
                    }
                    let observed_age = oldest_age.map_or(max_joint_age, |a| a.max(max_joint_age));
                    let max_ticks = self.config.resolved_tx_stall_ticks();
                    if max_joint_ticks >= max_ticks || observed_age >= max_age {
                        let detail = crate::safety::TxStallDetail {
                            queued: pending,
                            dropped: 0,
                            age_ms: observed_age.as_millis().min(u128::from(u64::MAX)) as u64,
                            limit_ms: max_age.as_millis().min(u128::from(u64::MAX)) as u64,
                            consecutive_ticks: max_joint_ticks,
                            is_hold: false,
                        };
                        self.latch_can_tx_stalled_motion(detail, now);
                    }
                }
                self.handle_j7_feedback_staleness(pf_status, now);
                false
            }
            TickOutput::Expired {
                dropped,
                pending,
                now,
                max_age,
                oldest_age,
                due_mask,
                sent_mask,
                is_hold,
                pf_status,
            } => {
                // Classify using the pass's original motion vs stopped-hold context BEFORE
                // `handle_j7_feedback_staleness` so a same-release J7 threshold crossing can never
                // mask a non-recoverable motion `CAN_TX_STALLED` latch.
                let treat_as_hold = is_hold || self.safety.state().is_stopped();
                if treat_as_hold {
                    self.account_stopped_hold_progress(now, max_age, due_mask, sent_mask, pending, dropped, true);
                    self.handle_j7_feedback_staleness(pf_status, now);
                    return false;
                }
                self.reset_hold_tx_joint_progress();

                let age = oldest_age
                    .or_else(|| self.max_tx_joint_no_progress_age(now))
                    .unwrap_or(max_age)
                    .max(max_age);
                let detail = crate::safety::TxStallDetail {
                    queued: pending,
                    dropped,
                    age_ms: age.as_millis().min(u128::from(u64::MAX)) as u64,
                    limit_ms: max_age.as_millis().min(u128::from(u64::MAX)) as u64,
                    consecutive_ticks: self.max_tx_joint_no_progress_ticks().saturating_add(1),
                    is_hold: false,
                };
                self.latch_can_tx_stalled_motion(detail, now);
                self.handle_j7_feedback_staleness(pf_status, now);
                false
            }
            TickOutput::Error { message, now, max_age, is_hold, sent_any, due_mask, sent_mask, pf_status } => {
                // Classify using the pass's original motion vs stopped-hold context BEFORE
                // `handle_j7_feedback_staleness` so recoverable J7 staleness can never mask a
                // non-recoverable motion `DRIVER_WRITE_FAILED` latch.
                let treat_as_hold = is_hold || self.safety.state().is_stopped();
                if treat_as_hold {
                    self.reset_tx_joint_progress();
                    self.tracking.invalidate();
                    self.commanded_velocities.fill(0.0);
                    if self.measured_positions.iter().all(|q| q.is_finite()) {
                        copy_into(&mut self.commanded_positions, &self.measured_positions);
                        copy_into(&mut self.target_positions, &self.measured_positions);
                    }
                    // Rate-limit `"Stopped hold output failed"` (<= 1/s with exact suppressed
                    // counter) AND account per-motor lack of progress toward `CAN_TX_STALLED`.
                    self.log_stopped_hold_output_failed_throttled(now, sent_any, message.as_str());
                    self.account_stopped_hold_progress(now, max_age, due_mask, sent_mask, 0, 0, false);
                } else {
                    self.reset_tx_joint_progress();
                    self.reset_hold_tx_joint_progress();
                    self.stop_motion();
                    self.tracking.invalidate();
                    self.commanded_velocities.fill(0.0);
                    if self.measured_positions.iter().all(|q| q.is_finite()) {
                        copy_into(&mut self.commanded_positions, &self.measured_positions);
                        copy_into(&mut self.target_positions, &self.measured_positions);
                    }
                    if !self.safety.has_latched_fault_code(FaultCode::DriverWriteFailed) {
                        self.safety.latch(
                            crate::safety::FaultKind::Other,
                            crate::safety::FaultDetail::formatted(FaultCode::DriverWriteFailed, |buf| {
                                buf.push_str("Control output failed: ");
                                buf.push_str(message.as_str());
                            }),
                        );
                    }
                    if !self.safety.deferred_logging() {
                        tracing::error!("Control output failed: {message}");
                    }
                }
                self.handle_j7_feedback_staleness(pf_status, now);
                false
            }
        }
    }

    /// Snapshot of owner-side live disconnect fence & E-stop state borrowed across a driver closure.
    pub(crate) fn live_disconnect_fence_view(&self) -> LiveDisconnectFenceView<'_> {
        LiveDisconnectFenceView::new(
            &self.e_stop_latched,
            &self.pending_disconnect_hold,
            &self.atomic_fenced_lease_gen,
            self.fenced_lease_generation,
            self.active_lease_conn_id,
            self.active_lease.as_ref().map(|a| a.generation),
            &self.closed_connections,
            self.rt_closed_connections.as_deref(),
            &self.shared_closed_bitset,
        )
    }

    /// Shared gravity-comp target write helper used by both the periodic tick path and the
    /// immediate write path. Samples the live E-stop latch and live disconnect fence AFTER
    /// acquiring the driver, reading `enable_state()`, AND staging `output_lease_gen` (final
    /// normal-write boundary), switching to `write_estop_hold_bounded` (with lease gen `0`) if
    /// E-stop latched or suppressing non-hold output on disconnect, and returns `(output, effective_hold)`
    /// so callers align J7 intent and output acceptance with the actual write path.
    pub(crate) fn write_gravity_comp_targets_checked(
        drv: &mut dyn crate::driver::ArmDriver,
        targets: &[crate::driver::JointTarget],
        is_hold: bool,
        output_lease_gen: u64,
        fence: &LiveDisconnectFenceView<'_>,
    ) -> Option<(TickOutput, bool)> {
        if drv.enable_state() == EnableState::Disabled {
            return None;
        }
        let mut effective_hold = is_hold || fence.estop_latched();
        let write_res = if effective_hold {
            drv.tx_mut().set_output_lease_gen(0);
            drv.write_estop_hold_bounded(targets)
        } else {
            drv.tx_mut().set_output_lease_gen(output_lease_gen);
            if fence.estop_latched() {
                drv.tx_mut().set_output_lease_gen(0);
                effective_hold = true;
                drv.write_estop_hold_bounded(targets)
            } else if fence.blocks_non_hold() {
                drv.tx_mut().set_output_lease_gen(0);
                return None;
            } else {
                let r = drv.write_joint_targets_bounded(targets);
                drv.tx_mut().set_output_lease_gen(0);
                r
            }
        };
        Some((
            Self::tick_output_from_driver_write(drv, effective_hold, write_res),
            effective_hold,
        ))
    }

    /// Runs `f(&SupervisorInner, &mut dyn ArmDriver)` with a single implementation across both
    /// `DriverSlot::Legacy` (holding the `DriverLock` continuously across `f`) and
    /// `DriverSlot::Exclusive` (direct mutable access with panic-safe slot restoration).
    pub(crate) fn with_driver_and_owner_ref<R>(
        &mut self,
        f: impl FnOnce(&SupervisorInner, &mut dyn crate::driver::ArmDriver) -> R,
    ) -> Option<R> {
        if let Some(lock) = self.driver.as_ref().and_then(|d| d.as_legacy_lock()) {
            let mut drv = lock.lock().ok()?;
            return Some(f(self, &mut **drv));
        }
        let mut slot = self.driver.take()?;
        let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            slot.as_exclusive_mut().map(|drv| f(self, drv))
        }));
        self.driver = Some(slot);
        match res {
            Ok(out) => out,
            Err(payload) => std::panic::resume_unwind(payload),
        }
    }

    /// Publication margin reserved at the end of a control release when bounding per-tick CAN TX
    /// (`DAMIAO_TX_RELEASE_PUBLISH_MARGIN`, capped to `period / 2` for sub-4 ms control periods).
    pub(crate) fn tx_release_publish_margin(&self) -> Duration {
        let period = Duration::from_secs_f64(1.0 / f64::from(self.config.control_frequency_hz.max(1)));
        crate::driver::DAMIAO_TX_RELEASE_PUBLISH_MARGIN.min(period / 2)
    }

    /// Installs `driver.set_tx_release_deadline(Some(cap))` using conservative driver-clock-first,
    /// live-owner-clock-second translation, refusing expired cutoffs BEFORE staging any deadline.
    pub(crate) fn install_driver_tx_release_cap_with_clock(
        &mut self,
        release_deadline: Instant,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> DriverTxCapOutcome {
        self.install_driver_release_cutoff(release_deadline, None, now_fn)
    }

    pub(crate) fn begin_driver_step2_release(
        &mut self,
        budget: &crate::rt_core::budget::ReleaseBudget,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> DriverTxCapOutcome {
        self.install_driver_release_cutoff(budget.deadline(), Some(budget), now_fn)
    }

    fn install_driver_release_cutoff(
        &mut self,
        release_deadline: Instant,
        budget: Option<&crate::rt_core::budget::ReleaseBudget>,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> DriverTxCapOutcome {
        let margin = self.tx_release_publish_margin();
        let Some(owner_cap) = release_deadline.checked_sub(margin) else {
            return DriverTxCapOutcome::Expired;
        };
        let Some(d) = self.driver.as_mut() else {
            return DriverTxCapOutcome::NotInstalled;
        };
        d.try_with_mut(|driver| {
            match translate_driver_cutoff_conservative(driver, owner_cap, now_fn) {
                Ok((_, _, cap)) => {
                    if let Some(budget) = budget {
                        if driver.rt_ext().is_some() {
                            driver.set_tx_release_deadline(Some(cap));
                            driver.tx_mut().sync_release_budget_limits(
                                budget.rx_remaining(), budget.tx_remaining(),
                            );
                            return DriverTxCapOutcome::Installed;
                        }
                    }
                    driver.set_tx_release_deadline(Some(cap));
                    DriverTxCapOutcome::Installed
                }
                Err(_) => DriverTxCapOutcome::Expired,
            }
        })
        .unwrap_or(DriverTxCapOutcome::NotInstalled)
    }

    pub(crate) fn begin_driver_release_accounting(&mut self) -> bool {
        self.driver.as_mut().is_some_and(|d| {
            d.try_with_mut(|driver| {
                driver.rt_ext_mut().is_some_and(|rt| rt.begin_release_accounting())
            }).unwrap_or(false)
        })
    }

    pub(crate) fn end_driver_release_accounting(&mut self) {
        if let Some(d) = self.driver.as_mut() {
            let _ = d.try_with_mut(|driver| {
                if let Some(rt) = driver.rt_ext_mut() {
                    rt.end_release_accounting();
                }
            });
        }
    }

    /// Clears any active per-release TX deadline cap on the attached driver.
    pub(crate) fn clear_driver_tx_release_cap(&mut self) {
        if let Some(d) = self.driver.as_mut() {
            let _ = d.try_with_mut(|driver| driver.set_tx_release_deadline(None));
        }
    }
}
