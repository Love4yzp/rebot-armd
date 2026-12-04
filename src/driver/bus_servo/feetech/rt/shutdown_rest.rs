//! Scheduled ProcessExit disable. The generic protective lane cannot service this job.

use super::super::schedule::{disable_packet, Goal, Lane, Slot};
use super::super::shutdown_diag as diag;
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
        let now = self.clock_now();
        diag::start();
        self.rt.shutdown_diag_t0 = Some(now);
        diag::set(diag::EXPECTED_LEASE, lease_gen.unwrap_or(0) as u32);
        diag::set(
            diag::LEASE_CURRENT,
            self.estop_gate.as_ref().and_then(crate::rt_core::urgent::EstopGate::lease_current_gen).map_or(u32::MAX, |g| g as u32),
        );
        diag::set(diag::DEADLINE_US, diag::micros(Some(now), deadline));
        let refusal = if !self.rt.schedule.enabled() {
            2
        } else if self.servo_ids.len() != 6 {
            3
        } else if self.scheduled_rest_envelope.is_none() {
            4
        } else if self.rt.pending() {
            5
        } else if self.relock_mask != 0 {
            6
        } else if !self.rt_shutdown_fence_is_live(job) {
            7
        } else {
            1
        };
        diag::set(diag::ADMISSION, refusal);
        if refusal != 1 {
            diag::set(diag::FENCE_BITS, self.diag_fence_bits(job));
            self.diag_axes();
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
        diag::add(diag::SERVICES);
        diag::set(diag::LAST_SERVICE_US, diag::micros(self.rt.shutdown_diag_t0, self.clock_now()));
        if !self.rt_shutdown_fence_is_live(job) {
            self.diag_shutdown_end(job, 1);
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
            diag::add(diag::HOLD_SKIPS);
            return Ok(pending);
        }
        let Some(mut slot) = self.rt.schedule.claim(self.clock_now(), Lane::Transition) else {
            diag::add(diag::SLOT_MISSES);
            return Ok(pending);
        };
        slot.cutoff = slot.cutoff.min(job.expires);
        if matches!(job.phase, Phase::ShutdownVerify) {
            diag::add(diag::PROOF_READS);
            if let Err(error) = self.rt_grouped_verify(&slot, job.mask, &job.fence, None) {
                self.diag_shutdown_end(job, 9);
                return Err(error);
            }
            self.rt_finalize();
            let now = self.clock_now();
            return match self.rt.finished.take() {
                Some(Ok(outcome)) => {
                    let code = if outcome == TorqueOutcome::Confirmed { 6 } else { 7 };
                    self.diag_shutdown_end(job, code);
                    Ok(TorqueProgress::Done(outcome))
                }
                Some(Err(error)) => {
                    self.diag_shutdown_end(job, 9);
                    Err(error)
                }
                None => {
                    if let Some(on) = self.rt_mixed_shutdown_on_mask(now) {
                        self.diag_shutdown_end(job, 8);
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
                self.diag_shutdown_end(job, 4);
                self.rt_cancel_shutdown_rest();
                return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
            }
        };
        let round_ok = self.rt_scheduled_rest_round(&slot, &job.fence, None, false);
        self.diag_axes();
        if round_ok {
            diag::add(diag::ROUNDS_OK);
            let (status, violation, expiry) = self.rest_gate_result();
            diag::set_gate(
                match status {
                    RestPoseGateStatus::Confirmed => 0,
                    RestPoseGateStatus::RefusedNonRest => 2,
                    _ => 1,
                },
                violation,
            );
            let adverse = envelope
                .arm_joint_indices()
                .iter()
                .any(|&axis| self.motor_status[axis] != 0);
            if adverse
                || (status == RestPoseGateStatus::RefusedNonRest
                    && !matches!(violation, Some(RestEnvelopeViolation::JointMoving { .. })))
            {
                self.diag_shutdown_end(job, if adverse { 2 } else { 3 });
                self.rt_cancel_shutdown_rest();
                return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
            }
            rounds = (rounds + 1).min(EVIDENCE_WINDOW_SAMPLES);
            diag::set(diag::MAX_ROUNDS, u32::from(rounds));
            if rounds == EVIDENCE_WINDOW_SAMPLES && expiry.is_none() {
                diag::add(diag::EXPIRY_MISSING);
            }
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
                    diag::add(diag::WRITE_ATTEMPTS);
                    diag::set(diag::WRITE_US, diag::micros(self.rt.shutdown_diag_t0, self.clock_now()));
                    diag::set(diag::FENCE_BITS, self.diag_fence_bits(Transition { fence, ..job }));
                    let written = slot.write(&mut self.line, goal, deadline, &sources).map(|write| write.tx.tx);
                    diag::set(diag::WRITE_RESULT, match written {
                        Some(Tx::Proven { .. }) => 2,
                        Some(Tx::Unproven { .. }) => 3,
                        _ => 1,
                    });
                    match written {
                        Some(Tx::Proven { at }) => {
                            self.rt_record_disable_dispatch(job, job.mask, at, true);
                            return Ok(pending);
                        }
                        Some(Tx::Unproven { at }) => {
                            self.rt_record_disable_dispatch(job, job.mask, at, false);
                            return Ok(pending);
                        }
                        #[cfg(not(target_arch = "wasm32"))]
                        Some(Tx::NotSent(reason)) => {
                            self.stage_rt_disable_not_sent(
                                false,
                                job.mask,
                                !matches!(reason, TxRefusal::Fence),
                            );
                        }
                        #[cfg(not(target_arch = "wasm32"))]
                        None => {
                            self.stage_rt_disable_not_sent(false, job.mask, true);
                        }
                        #[cfg(target_arch = "wasm32")]
                        _ => {}
                    }
                }
            }
        } else {
            diag::add(diag::ROUNDS_INCOMPLETE);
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

    pub(super) fn diag_shutdown_end(&self, job: Transition, code: u32) {
        diag::set(diag::END_REASON, code);
        diag::set(diag::END_US, diag::micros(self.rt.shutdown_diag_t0, self.clock_now()));
        diag::set(diag::FENCE_BITS, self.diag_fence_bits(job));
        self.diag_axes();
    }

    /// Which part of the shutdown fence fails now (bits, see `shutdown_diag::report`).
    fn diag_fence_bits(&self, job: Transition) -> u32 {
        let mut bits = 0;
        if !self.estop_state.as_deref().is_some_and(crate::rt_core::urgent::EstopState::is_latched) {
            bits |= 1;
        }
        match self.estop_gate.as_ref() {
            Some(gate) => {
                if job.fence.check_estop_pending && gate.pending() {
                    bits |= 2;
                }
                if job.fence.expected_stop_stamp.is_some_and(|stamp| stamp != gate.generations()) {
                    bits |= 4;
                }
                if job.fence.expected_lease_gen.is_some_and(|lease| gate.is_lease_fenced(lease)) {
                    bits |= 8;
                }
            }
            None => bits |= 32,
        }
        if job.fence.authority_deadline.is_some_and(|deadline| self.clock_now() >= deadline) {
            bits |= 16;
        }
        bits
    }

    /// Per-axis rest verdict, torque evidence and proof age from the driver cache.
    fn diag_axes(&self) {
        let now = self.clock_now();
        let caps = self.capabilities();
        let envelope = self.scheduled_rest_envelope;
        for axis in 0..self.servo_ids.len() {
            let state = self.cached_states[axis];
            let load = self.cached_loads[axis];
            diag::set_axis_f(axis, diag::A_POS, state.position);
            diag::set_axis_f(axis, diag::A_VEL, state.velocity);
            diag::set_axis_f(axis, diag::A_LOAD, load);
            if let Some(env) = envelope.filter(|env| env.is_arm_joint(axis)) {
                diag::set_axis_f(axis, diag::A_REST, env.rest_positions[axis]);
                diag::set_axis_f(axis, diag::A_TOL, env.position_tolerances[axis]);
                diag::set_axis_f(axis, diag::A_VMAX, env.max_velocities[axis]);
                let verdict = env.check_joint(axis, &state, caps, Some(load)).err();
                diag::set_axis(axis, diag::A_VERDICT, diag::violation_code(verdict).0);
            }
            diag::set_axis(axis, diag::A_STATUS, u32::from(self.motor_status[axis]));
            let evidence = self.rt.sequence.evidence(axis);
            diag::set_axis(axis, diag::A_TORQUE, match evidence.state {
                TorqueReg::Unknown => 0,
                TorqueReg::Off => 1,
                TorqueReg::On => 2,
            });
            diag::set_axis(axis, diag::A_READS, u32::from(evidence.reads));
            diag::set_axis(axis, diag::A_PROOF_AGE_US, diag::micros(self.rt.sequence.latest_at(axis), now));
            diag::set_axis(axis, diag::A_REST_FULL, u32::from(self.rest_evidence_has_full(axis)));
            diag::set_axis(axis, diag::A_GOAL_STEPS, self.rt.last_goal_steps[axis].map_or(u32::MAX, u32::from));
            diag::set_axis(axis, diag::A_PRESENT_STEPS, self.cached_raw_steps[axis] as u32);
        }
    }
}
