//! Scheduled ProcessExit disable. The generic protective lane cannot service this job.

use super::super::schedule::{disable_packet, Goal, Lane, Slot};
use super::*;

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn rt_begin_shutdown_rest(
        &mut self,
        deadline: Instant,
        lease_gen: Option<u64>,
    ) -> bool {
        let fence = TxFence {
            expected_stop_stamp: Some(self.current_stop_stamp()),
            check_estop_pending: true,
            expected_lease_gen: lease_gen,
            authority_deadline: Some(deadline),
            ..TxFence::NONE
        };
        let job = Transition {
            disable: Some(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::ProcessExit,
            }),
            phase: Phase::ShutdownRest {
                last_round: None,
                rounds: 0,
            },
            expires: deadline,
            fence,
            park: None,
            mask: self.axis_mask(),
            retry_after: None,
            requested_ctx: None,
            recovery: None,
        };
        if !self.rt.schedule.enabled()
            || self.servo_ids.len() != 6
            || self.scheduled_rest_envelope.is_none()
            || self.rt.pending()
            || self.relock_mask != 0
            || !self.rt_shutdown_fence_is_live(job)
        {
            return false;
        }
        self.rt_cancel_read();
        self.reset_rest_evidence();
        self.rt.finished = None;
        self.rt.disable_keys.retire();
        self.line.set_hold_owed(false);
        self.rt.hold_wait_since = None;
        self.rt.transition = Some(job);
        true
    }

    pub(super) fn rt_shutdown_fence_is_live(&self, job: Transition) -> bool {
        self.estop_state
            .as_deref()
            .is_some_and(crate::rt_core::urgent::EstopState::is_latched)
            && self.rt_job_fence_is_live(job, self.clock_now())
    }

    pub(super) fn rt_cancel_shutdown_rest(&mut self) {
        if self.rt.transition.is_some_and(Transition::shutdown_rest) {
            self.rt_cancel_read();
            self.rt.transition = None;
            self.rt.finished = None;
            self.reset_rest_evidence();
            // Keep all possibly dispatched axes masked on interruption.
        }
    }

    fn rt_mixed_shutdown_on_mask(&self, now: Instant) -> Option<u64> {
        let mut on = 0;
        for axis in 0..self.servo_ids.len() {
            let state = self.rt.sequence.evidence(axis).state;
            if !matches!(state, TorqueReg::On | TorqueReg::Off)
                || !self.rt_torque_verified(axis, state, now)
            {
                return None;
            }
            if state == TorqueReg::On {
                on |= 1 << axis;
            }
        }
        (on != 0).then_some(on)
    }

    fn rt_finish_mixed_shutdown(&mut self, job: Transition, slot: &Slot, on: u64) {
        // Verification can outlast the last jaw pose. Refresh the stopped-hold
        // candidates using a read-only transaction under the same slot and fence.
        let posed_on = on & self.rt_refresh_shutdown_hold_pose(slot, on, &job.fence);
        let now = self.clock_now();
        if self.rt_shutdown_fence_is_live(job) && self.rt_mixed_shutdown_on_mask(now) == Some(on) {
            for axis in 0..self.servo_ids.len() {
                if posed_on & (1 << axis) != 0 {
                    if let Some(at) = self.rt.sequence.latest_at(axis) {
                        self.disable_dispatched_mask &= !(1 << axis);
                        self.feedback_continuity_epoch[axis] =
                            self.feedback_continuity_epoch[axis].wrapping_add(1);
                        self.record_reported_enable(axis, 1, at);
                    }
                }
            }
        }
        self.rt_cancel_shutdown_rest();
    }

    pub(super) fn rt_service_shutdown_rest(&mut self) -> Result<TorqueProgress, ArmDriverError> {
        let Some(job) = self.rt.transition.filter(|job| job.shutdown_rest()) else {
            return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
        };
        if !self.rt_shutdown_fence_is_live(job) {
            self.rt_cancel_shutdown_rest();
            return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
        }
        let pending = TorqueProgress::Pending { wake: job.expires };
        if job.shutdown_preserves_hold()
            && self
                .rt
                .schedule
                .staged_index()
                .is_none_or(|index| index.is_multiple_of(2))
        {
            return Ok(pending);
        }
        let Some(mut slot) = self.rt.schedule.claim(self.clock_now(), Lane::Transition) else {
            return Ok(pending);
        };
        slot.cutoff = slot.cutoff.min(job.expires);
        if matches!(job.phase, Phase::ShutdownVerify) {
            self.rt_grouped_verify(&slot, job.mask, &job.fence, None)?;
            self.rt_finalize();
            let now = self.clock_now();
            return match self.rt.finished.take() {
                Some(Ok(outcome)) => Ok(TorqueProgress::Done(outcome)),
                Some(Err(info)) => Err(ArmDriverError::FeetechPositionOutsideLimits(info)),
                None => {
                    if let Some(on) = self.rt_mixed_shutdown_on_mask(now) {
                        self.rt_finish_mixed_shutdown(job, &slot, on);
                        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
                    } else {
                        Ok(pending)
                    }
                }
            };
        }
        let Phase::ShutdownRest {
            last_round,
            mut rounds,
        } = job.phase
        else {
            return Ok(pending);
        };
        if last_round.is_none_or(|last| last.saturating_add(2) != slot.index) {
            self.reset_rest_evidence();
            rounds = 0;
        }
        let envelope = match self.scheduled_rest_envelope {
            Some(envelope) => envelope,
            None => {
                self.rt_cancel_shutdown_rest();
                return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
            }
        };
        if self.rt_scheduled_rest_round(&slot, &job.fence, None, false) {
            let (status, violation, expiry) = self.rest_gate_result();
            let adverse = envelope
                .arm_joint_indices()
                .iter()
                .any(|&axis| self.motor_status[axis] != 0);
            if adverse
                || (status == RestPoseGateStatus::RefusedNonRest
                    && !matches!(violation, Some(RestEnvelopeViolation::JointMoving { .. })))
            {
                self.rt_cancel_shutdown_rest();
                return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
            }
            rounds = (rounds + 1).min(EVIDENCE_WINDOW_SAMPLES);
            if rounds == EVIDENCE_WINDOW_SAMPLES {
                if let Some(expiry) = expiry {
                    let deadline = expiry.min(slot.cutoff);
                    let fence = TxFence {
                        authority_deadline: Some(deadline),
                        ..job.fence
                    };
                    let (packet, len) = disable_packet(&self.servo_ids, job.mask);
                    let goal = Goal {
                        class: TxClass::TorqueOffShutdownRest,
                        packet: &packet[..len],
                        fence,
                    };
                    let sources = FenceSources {
                        estop_state: self.estop_state.as_deref(),
                        estop_gate: self.estop_gate.as_ref(),
                        ..FenceSources::default()
                    };
                    if let Some(write) = slot.write(&mut self.line, goal, deadline, &sources) {
                        if let Tx::Proven { at } | Tx::Unproven { at } = write.tx.tx {
                            self.rt_record_disable_dispatch(job, job.mask, at);
                            return Ok(pending);
                        }
                    }
                }
            }
        } else {
            self.reset_rest_evidence();
            rounds = 0;
        }
        self.rt.transition = Some(Transition {
            phase: Phase::ShutdownRest {
                last_round: Some(slot.index),
                rounds,
            },
            ..job
        });
        Ok(pending)
    }
}
