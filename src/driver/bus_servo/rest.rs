//! Feetech whole-arm rest evidence from attributable full telemetry replies.

use std::time::Instant;

use crate::driver::*;
use crate::model::JointState;
use crate::rt_core::mailbox::MAX_DOF;
use crate::transport::Transport;

use super::FeetechArmDriver;

#[derive(Clone, Copy)]
struct Sample {
    at: Instant,
    state: JointState,
    load: f32,
}

#[derive(Default)]
pub(super) struct RestEvidence {
    full: [Option<Sample>; MAX_DOF],
    pose: [Option<(Instant, f32)>; MAX_DOF],
    queued_veto: [Option<(Instant, RestEnvelopeViolation)>; MAX_DOF],
    seen: u32,
    rounds: CausalWindow,
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) last_verdict: Option<crate::torque::RestEnvelopeVerdict>,
}

impl RestEvidence {
    pub(super) fn start_round(&mut self) {
        self.seen = 0;
    }

    pub(super) fn invalidate(&mut self) {
        self.start_round();
        self.rounds.reset();
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.last_verdict = None;
        }
    }

    fn check(
        &self,
        env: &RestPoseEnvelope,
        caps: DriverCapabilities,
        now: Instant,
    ) -> Result<Option<Instant>, RestEnvelopeViolation> {
        env.check_capabilities(caps)?;
        // A queued moving veto can report settling only with fresh full evidence
        // for every joint and no non-velocity violation.
        let mut moving = None;
        for &axis in env.arm_joint_indices() {
            match self.queued_veto[axis].filter(|(at, _)| *at <= now && now - *at <= env.feedback_max_age) {
                Some((_, violation @ RestEnvelopeViolation::JointMoving { .. })) => {
                    moving.get_or_insert(violation);
                }
                Some((_, violation)) => return Err(violation),
                None => {}
            }
        }
        match (moving, self.check_samples(env, caps, now)) {
            (Some(violation), Ok(Some(_)) | Err(RestEnvelopeViolation::JointMoving { .. })) => {
                Err(violation)
            }
            (_, result) => result,
        }
    }

    fn check_samples(
        &self,
        env: &RestPoseEnvelope,
        caps: DriverCapabilities,
        now: Instant,
    ) -> Result<Option<Instant>, RestEnvelopeViolation> {
        let joints = env.arm_joint_indices();
        let mut states = [JointState::default(); MAX_DOF];
        let mut loads = [0.0; MAX_DOF];
        let mut oldest = now;
        let mut missing = false;
        for (slot, &axis) in joints.iter().enumerate() {
            let Some(sample) =
                self.full[axis].filter(|s| s.at <= now && now - s.at <= env.feedback_max_age)
            else {
                missing = true;
                continue;
            };
            oldest = oldest.min(sample.at);
            states[slot] = sample.state;
            loads[slot] = sample.load;
        }
        let states = &mut states[..joints.len()];
        let loads = &loads[..joints.len()];
        if missing {
            for &axis in joints {
                if let Some(sample) =
                    self.full[axis].filter(|s| s.at <= now && now - s.at <= env.feedback_max_age)
                {
                    env.check_joint(axis, &sample.state, caps, Some(sample.load))
                        .or_else(|err| match err {
                            RestEnvelopeViolation::JointMoving { .. } => env.check_joint(
                                axis,
                                &JointState { velocity: 0.0, ..sample.state },
                                caps,
                                Some(sample.load),
                            ),
                            other => Err(other),
                        })?;
                }
            }
            return Ok(None);
        }
        for state in states.iter() {
            if !joint_state_valid(state, caps) {
                return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
            }
        }
        let evaluate = |states: &[JointState]| {
            env.check_arm_sample(states, caps, Some(loads))?;
            let mut latest = [JointState::default(); MAX_DOF];
            latest[..states.len()].copy_from_slice(states);
            for (slot, &axis) in joints.iter().enumerate() {
                if let Some((at, position)) = self.pose[axis] {
                    if self.full[axis].is_some_and(|sample| at > sample.at) && at <= now {
                        latest[slot].position = position;
                    }
                }
            }
            env.check_arm_sample(&latest[..states.len()], caps, Some(loads))
        };
        if let Err(violation) = evaluate(states) {
            if matches!(violation, RestEnvelopeViolation::JointMoving { .. }) {
                for state in states.iter_mut() {
                    state.velocity = 0.0;
                }
                evaluate(states)?;
            }
            return Err(violation);
        }
        Ok(Some(oldest))
    }
}

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn reset_rest_evidence(&mut self) {
        self.rest_evidence = RestEvidence::default();
    }

    pub(super) fn rest_evidence_has_full(&self, axis: usize) -> bool {
        self.rest_evidence.full.get(axis).is_some_and(Option::is_some)
    }

    pub(super) fn invalidate_rest_axis(&mut self, axis: usize) {
        if self
            .scheduled_rest_envelope
            .is_some_and(|env| env.is_arm_joint(axis))
        {
            self.rest_evidence.full[axis] = None;
            self.rest_evidence.pose[axis] = None;
            self.rest_evidence.invalidate();
        }
    }

    pub(super) fn record_rest_pose_only(&mut self, axis: usize, at: Instant, usable: bool) {
        let Some(env) = self
            .scheduled_rest_envelope
            .filter(|env| env.is_arm_joint(axis))
        else {
            return;
        };
        if !usable {
            self.invalidate_rest_axis(axis);
            return;
        }
        let caps = self.capabilities();
        let now = self.clock_now();
        self.rest_evidence.pose[axis] = Some((at, self.cached_states[axis].position));
        if self.rest_evidence.check(&env, caps, now).is_err() {
            self.rest_evidence.invalidate();
        }
    }

    pub(super) fn record_full_rest_reply(
        &mut self,
        axis: usize,
        at: Instant,
        request: Option<Instant>,
        position: f32,
        release: u64,
        usable: bool,
    ) {
        let Some(env) = self
            .scheduled_rest_envelope
            .filter(|env| env.is_arm_joint(axis))
        else {
            return;
        };
        let now = self.clock_now();
        let caps = self.capabilities();
        let mut state = self.cached_states[axis];
        state.position = position;
        let load = self.cached_loads[axis];
        // A moving sample is re-checked at zero velocity so a position, torque or load failure wins over
        // JointMoving (which the supervisor reports as settling), as in the whole-arm check.
        let joint = env.check_joint(axis, &state, caps, Some(load)).or_else(|err| match err {
            RestEnvelopeViolation::JointMoving { .. } => {
                env.check_joint(axis, &JointState { velocity: 0.0, ..state }, caps, Some(load)).and(Err(err))
            }
            other => Err(other),
        });
        let valid = joint_state_valid(&state, caps) && joint.is_ok();
        if request.is_none() && usable && at <= now && now - at <= env.feedback_max_age {
            if let Err(violation) = joint {
                self.invalidate_rest_axis(axis);
                self.rest_evidence.queued_veto[axis] = Some((at, violation));
            } else if valid {
                self.record_rest_pose_only(axis, at, true);
            } else {
                self.invalidate_rest_axis(axis);
            }
            return;
        }
        let Some(request) = request.filter(|&request| {
            usable
                && request <= at
                && at <= now
                && now - request <= env.feedback_max_age
                && self.last_motion_write_at[axis].is_none_or(|motion| request >= motion)
        }) else {
            if !valid || !usable {
                self.invalidate_rest_axis(axis);
            }
            return;
        };
        let evidence = &mut self.rest_evidence;
        if evidence.full[axis].is_some_and(|sample| request <= sample.at) {
            if !valid {
                evidence.invalidate();
            }
            return;
        }
        if evidence.queued_veto[axis].is_some_and(|(observed, _)| request > observed) {
            evidence.queued_veto[axis] = None;
        }
        evidence.full[axis] = Some(Sample {
            at: request,
            state,
            load,
        });
        match evidence.check(&env, caps, now) {
            Err(_) => {
                evidence.invalidate();
                #[cfg(not(target_arch = "wasm32"))]
                {
                    evidence.last_verdict = Some(crate::torque::RestEnvelopeVerdict::NotAtRest);
                }
            }
            Ok(_) if !valid => {
                evidence.invalidate();
                #[cfg(not(target_arch = "wasm32"))]
                {
                    evidence.last_verdict = Some(crate::torque::RestEnvelopeVerdict::Unqualified);
                }
            }
            Ok(oldest) => {
                evidence.seen |= 1 << axis;
                if let Some(oldest) = oldest.filter(|_| evidence.seen == env.arm_mask()) {
                    evidence
                        .rounds
                        .record_agree(oldest, release, env.feedback_max_age, None);
                    evidence.seen = 0;
                }
                #[cfg(not(target_arch = "wasm32"))]
                {
                    evidence.last_verdict = if evidence.rounds.is_confirmed(now, env.feedback_max_age) {
                        Some(crate::torque::RestEnvelopeVerdict::AtRest)
                    } else {
                        None
                    };
                }
            }
        }
    }

    pub(super) fn rest_gate_result(
        &self,
    ) -> (
        RestPoseGateStatus,
        Option<RestEnvelopeViolation>,
        Option<Instant>,
    ) {
        use RestPoseGateStatus::*;
        let Some(env) = self.scheduled_rest_envelope else {
            return (
                RefusedNonRest,
                Some(RestEnvelopeViolation::NoRestingPoseConfigured),
                None,
            );
        };
        let now = self.clock_now();
        let evidence = &self.rest_evidence;
        match evidence.check(&env, self.capabilities(), now) {
            Err(err) => (RefusedNonRest, Some(err), None),
            Ok(Some(_))
                if !self.line_poisoned
                    && !self.line.has_exchange()
                    && !self.line.is_quarantined()
                    && evidence.rounds.is_confirmed(now, env.feedback_max_age) =>
            {
                let rounds = &evidence.rounds;
                let latest = rounds.last_rx().expect("confirmed rest round");
                let oldest = rounds.samples[..usize::from(rounds.len)]
                    .iter()
                    .flatten()
                    .rev()
                    .skip(usize::from(EVIDENCE_WINDOW_SAMPLES - 1))
                    .find(|&&at| latest - at >= EVIDENCE_WINDOW_MIN_SPAN)
                    .expect("confirmed rest window span");
                (Confirmed, None, Some(*oldest + env.feedback_max_age))
            }
            Ok(_) => (PendingDrainOrWindow, None, None),
        }
    }

    pub(super) fn evaluate_rest_pose_gate(&self) -> RestPoseGateStatus {
        self.rest_gate_result().0
    }
}
