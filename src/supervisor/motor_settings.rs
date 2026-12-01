use super::SupervisorInner;
use crate::driver::RestPoseSample;
use crate::model::{
    motor_settings::{MotorSettingsReadback, MotorSettingsSample},
    ArmObservation, EnableState, JointState, MotorSettingsObservation, MotorSettingsRestEvidence,
    MotorSettingsRestFailure, MotorSettingsRestPlacement, MotorSettingsRestoreGate,
    MotorSettingsRestoreTarget, MotorSettingsRow, MotorSettingsRowStatus, MotorSettingsState,
    MotorSettingsTorqueEvidence, MotorSettingsWatermark,
};

const RESTORE_MATCH_MAX_AGE_MS: u64 = 6_000;
const JOINTS: [u8; 6] = [1, 2, 3, 4, 5, 6];

// Executor-owned cache of profile and TIMEOUT evidence only. Live feedback and interlock
// state are projected from the same observation as the rest of the published payload.
pub(super) struct MotorSettingsProjection {
    revision: u64,
    epoch: u64,
    generation: u64,
    computed_at_ms: u64,
    expires_at_ms: u64,
    configured: Option<MotorSettingsObservation>,
}

impl SupervisorInner {
    pub(crate) fn record_startup_timeout_restore_interruption(&mut self) {
        self.motor_settings_evidence().startup_restore_interrupted = true;
    }

    fn motor_settings_evidence(&mut self) -> &mut MotorSettingsSample {
        self.motor_settings_projection = None;
        if self.motor_settings_sample.generation != self.motor_settings_driver_generation {
            self.motor_settings_sample = MotorSettingsSample {
                generation: self.motor_settings_driver_generation,
                ..Default::default()
            };
        }
        if self.motor_settings_sample.epoch != self.safety.epoch_id() {
            let sample = &mut self.motor_settings_sample;
            sample.epoch = self.safety.epoch_id();
            sample.startup_restore_interrupted = false;
            for row in &mut sample.counts {
                if row.is_some_and(|row| row.expected == row.observed) {
                    *row = None;
                }
            }
        }
        &mut self.motor_settings_sample
    }

    pub(super) fn invalidate_changed_motor_settings_targets(&mut self) {
        let targets = timeout_targets(&self.config);
        for (row, target) in self.motor_settings_sample.counts.iter_mut().zip(targets) {
            if row.is_some_and(|row| Some(row.expected) != target) {
                *row = None;
            }
        }
    }

    pub(super) fn record_motor_settings_refusal(
        &mut self,
        info: crate::driver::MotorTimeoutUnsetInfo,
    ) {
        let targets = timeout_targets(&self.config);
        for (joint, target) in targets.into_iter().enumerate() {
            if info.joint_mask & (1 << joint) != 0 && target == Some(info.expected[joint]) {
                self.record_timeout_restore_evidence(joint, Some(info.observed[joint]));
            }
        }
    }

    pub(super) fn record_enable_timeout_readbacks(
        &mut self,
        readbacks: [Option<(u32, u32)>; crate::rt_core::mailbox::MAX_DOF],
    ) {
        let targets = timeout_targets(&self.config);
        for (joint, (target, readback)) in targets.into_iter().zip(readbacks).enumerate() {
            if let Some((_, observed)) = readback.filter(|(expected, _)| Some(*expected) == target) {
                self.record_timeout_restore_evidence(joint, Some(observed));
            }
        }
    }

    pub(crate) fn record_timeout_restore_evidence(&mut self, joint: usize, observed: Option<u32>) {
        if joint >= JOINTS.len() {
            return;
        }
        let now = self.start_time.elapsed().as_millis() as u64;
        let expected = self
            .config
            .expected_timeout_counts
            .as_ref()
            .and_then(|targets| targets.get(joint))
            .copied()
            .flatten();
        let row = &mut self.motor_settings_evidence().counts[joint];
        if let Some((expected, observed)) = expected.zip(observed) {
            let sampled_uptime_ms = row
                .filter(|old| old.expected == expected && old.observed == observed && observed != expected)
                .map_or(now, |old| old.sampled_uptime_ms);
            *row = Some(MotorSettingsReadback { expected, observed, sampled_uptime_ms });
        } else if row.is_some_and(|old| old.expected == old.observed || Some(old.expected) != expected) {
            // A possibly delivered write invalidates a previously verified match.
            *row = None;
        }
    }

    pub(super) fn fill_motor_settings(
        &self,
        obs: &mut ArmObservation,
        hardware_disarmed: bool,
    ) {
        obs.motor_settings = None;
        if self.config.expected_timeout_counts.is_some()
            && obs.safe_hold.is_none()
            && !obs.positions.is_empty()
        {
            let projection =
                self.motor_settings_projection_at(obs.epoch_id, (obs.timestamp * 1000.0) as u64);
            self.apply_motor_settings_projection(obs, hardware_disarmed, &projection);
        }
    }

    pub(super) fn fill_published_motor_settings(
        &mut self,
        obs: &mut ArmObservation,
        hardware_disarmed: bool,
    ) {
        if !self.rt_executor_owned {
            self.fill_motor_settings(obs, hardware_disarmed);
            return;
        }
        obs.motor_settings = None;
        if self.config.expected_timeout_counts.is_none()
            || obs.safe_hold.is_some()
            || obs.positions.is_empty()
        {
            return;
        }
        let now_ms = (obs.timestamp * 1000.0) as u64;
        // Evidence writes clear the cache. A matching readback also ages out without a write.
        if !self
            .motor_settings_projection
            .as_ref()
            .is_some_and(|cached| {
                cached.revision == self.motion_config_revision
                    && cached.epoch == obs.epoch_id
                    && cached.generation == self.motor_settings_driver_generation
                    && (cached.computed_at_ms..cached.expires_at_ms).contains(&now_ms)
            })
        {
            self.motor_settings_projection =
                Some(self.motor_settings_projection_at(obs.epoch_id, now_ms));
        }
        if let Some(cached) = &self.motor_settings_projection {
            self.apply_motor_settings_projection(obs, hardware_disarmed, cached);
        }
    }

    fn motor_settings_projection_at(&self, epoch: u64, now_ms: u64) -> MotorSettingsProjection {
        let config = &self.config;
        let generation = self.motor_settings_driver_generation;
        let mut projection = MotorSettingsProjection {
            revision: self.motion_config_revision,
            epoch,
            generation,
            computed_at_ms: now_ms,
            expires_at_ms: u64::MAX,
            configured: None,
        };
        let targets = timeout_targets(config);
        if !targets.iter().any(Option::is_some) {
            return projection;
        }
        let mut sample = self.motor_settings_sample;
        if sample.generation != generation {
            sample = MotorSettingsSample::default();
        }
        let envelope = crate::driver::RestPoseEnvelope::from_config(config);
        let count = targets.first().copied().flatten().filter(|count| {
            (1..=crate::mit::MAX_TIMEOUT_COUNTS).contains(count)
                && targets.iter().all(|axis| *axis == Some(*count))
                && envelope.arm_joints.get(..envelope.arm_joints_len) == Some(&[0, 1, 2, 3, 4, 5])
                && is_j7_position_force(config)
        });
        let mut result = MotorSettingsObservation {
            startup_restore_interrupted: sample.epoch == epoch && sample.startup_restore_interrupted,
            restore_target: count.map(|timeout_counts| MotorSettingsRestoreTarget {
                joints: JOINTS,
                timeout_counts,
            }),
            watermark: Some(MotorSettingsWatermark {
                driver_generation: generation,
                ..Default::default()
            }),
            ..Default::default()
        };
        let mut matches = 0;
        let mut first_mismatch = None;
        let mut latest_mismatch = None;
        let mut oldest = None;
        let mut latest = None;
        for (index, joint) in JOINTS.into_iter().enumerate() {
            let Some(expected) = targets[index] else {
                continue;
            };
            let mut row = MotorSettingsRow {
                joint,
                expected,
                ..Default::default()
            };
            if let Some(readback) = sample.counts[index].filter(|row| row.expected == expected) {
                let MotorSettingsReadback { observed, sampled_uptime_ms: at, .. } = readback;
                if observed != expected
                    || (sample.epoch == epoch && now_ms.saturating_sub(at) <= RESTORE_MATCH_MAX_AGE_MS)
                {
                    row.observed = Some(observed);
                    row.status = if observed == expected {
                        matches += 1;
                        projection.expires_at_ms = projection
                            .expires_at_ms
                            .min(at.saturating_add(RESTORE_MATCH_MAX_AGE_MS + 1));
                        MotorSettingsRowStatus::Match
                    } else {
                        first_mismatch = Some(first_mismatch.map_or(at, |old: u64| old.min(at)));
                        latest_mismatch = Some(latest_mismatch.map_or(at, |old: u64| old.max(at)));
                        MotorSettingsRowStatus::Mismatch
                    };
                    oldest = Some(oldest.map_or(at, |old: u64| old.min(at)));
                    latest = Some(latest.map_or(at, |last: u64| last.max(at)));
                }
                result.rows.upsert(row);
            }
        }
        result.state = if latest_mismatch.is_some() {
            MotorSettingsState::Mismatch
        } else if matches == JOINTS.len() && result.restore_target.is_some() {
            MotorSettingsState::ReadyToEnable
        } else {
            MotorSettingsState::Unknown
        };
        if let Some(watermark) = result.watermark.as_mut() {
            watermark.first_seen_uptime_ms = first_mismatch;
            watermark.last_mismatch_uptime_ms = latest_mismatch;
            watermark.oldest_sample_uptime_ms = oldest;
            watermark.last_sample_uptime_ms = latest;
            watermark.clock_synchronised = latest.map(|_| false);
        }
        projection.configured = Some(result);
        projection
    }

    fn apply_motor_settings_projection(
        &self,
        obs: &mut ArmObservation,
        hardware_disarmed: bool,
        projection: &MotorSettingsProjection,
    ) {
        let Some(base) = &projection.configured else {
            return;
        };
        let busy = self.calibration_busy
            || self.motor_zero_busy
            || self.commissioning.is_occupied()
            || self.core.config().held().is_some()
            || self.torque_transition.is_some()
            || self.handover_settling_since.is_some()
            || self.disable_pending
            || self.active_trajectory.is_some()
            || self.servo_target.is_some()
            || self.gravity_comp.is_some()
            || self.macro_run.is_some();
        let mut result = *base;
        // Read from the same driver cache as the tick's other evidence; held only by reference.
        let driver = self.read_driver_for_tick();
        let sample = driver.as_ref().and_then(|drv| drv.rest_pose_sample());
        let driver_enabled = driver
            .as_ref()
            .is_some_and(|drv| drv.is_enabled() || drv.has_any_joint_enabled());
        let stopped = self.estop_pending()
            || self.urgent_stop_unapplied()
            || driver.as_ref().is_some_and(|drv| drv.has_hardware_fault());
        project_gate(
            obs,
            &mut result,
            sample.as_ref(),
            hardware_disarmed,
            driver_enabled,
            busy,
            stopped,
        );
        obs.motor_settings = Some(result);
    }
}

#[cfg(test)]
#[path = "motor_settings_tests.rs"]
mod tests;

impl super::ArmSupervisor {
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn motor_settings_telemetry_is_current(&self, obs: &ArmObservation) -> bool {
        let Some(settings) = obs.motor_settings else {
            return true;
        };
        if obs.epoch_id != self.estop_epoch() {
            return false;
        }
        // Avoid refreshing the cockpit's observation clock with an expired Ready gate.
        // With unknown evidence, only the age of the observation bounds admission.
        if settings.torque_evidence == MotorSettingsTorqueEvidence::Unknown
            && settings.rest_evidence == MotorSettingsRestEvidence::Unknown
        {
            return settings.restore_gate != MotorSettingsRestoreGate::Ready
                || self.motor_settings_observation_age_ms(obs) <= MOTOR_SETTINGS_EVIDENCE_MS;
        }
        self.motor_settings_publish_age_ms(obs) <= MOTOR_SETTINGS_EVIDENCE_MS
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn motor_settings_observation_age_ms(&self, obs: &ArmObservation) -> u64 {
        ((self.observation_elapsed() - obs.timestamp).max(0.0) * 1000.0) as u64
    }

    /// Feedback age at publish time: time since the observation plus its oldest fresh joint sample.
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn motor_settings_publish_age_ms(&self, obs: &ArmObservation) -> u64 {
        self.motor_settings_observation_age_ms(obs)
            .saturating_add(fresh_feedback_age_ms(obs))
    }

    /// Stamps `motor_settings.sample_age_ms` with the age at this send (WS writer).
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn stamp_motor_settings_publish_age(&self, obs: &mut ArmObservation) {
        if obs.motor_settings.is_some() {
            let age = self.motor_settings_publish_age_ms(obs);
            if let Some(settings) = obs.motor_settings.as_mut() {
                settings.sample_age_ms = Some(u16::try_from(age).unwrap_or(u16::MAX));
            }
        }
    }
}

/// armd's positive-evidence limit for torque and rest evidence (ms).
pub(crate) const MOTOR_SETTINGS_EVIDENCE_MS: u64 = 250;

fn fresh_feedback_age_ms(obs: &ArmObservation) -> u64 {
    obs.feedback_age_ms
        .iter()
        .flatten()
        .copied()
        .filter(|age| *age <= MOTOR_SETTINGS_EVIDENCE_MS)
        .max()
        .unwrap_or_default()
}

fn is_j7_position_force(config: &crate::model::ArmConfig) -> bool {
    use crate::model::{DamiaoGripperMode, MotorControlMode};
    use crate::motor_mode::ModeLimits;

    if config.gripper_index() != Some(6) {
        return false;
    }
    // Match effective_damiao_gripper's precedence without cloning the drive's torque reference.
    if let Some(drive) = &config.damiao_gripper {
        return drive.mode == DamiaoGripperMode::PosForce;
    }
    config
        .control_mode
        .as_ref()
        .and_then(|entries| entries.get(6))
        .and_then(Option::as_ref)
        .is_some_and(|entry| {
            entry.mode == MotorControlMode::PositionForce
                && matches!(entry.limits, Some(ModeLimits::PositionForce(_)))
        })
}

fn timeout_targets(config: &crate::model::ArmConfig) -> [Option<u32>; 6] {
    let mut targets = [None; 6];
    if let Some(configured) = &config.expected_timeout_counts {
        for (target, count) in targets.iter_mut().zip(configured) {
            *target = *count;
        }
    }
    targets
}

fn project_gate(
    obs: &ArmObservation,
    result: &mut MotorSettingsObservation,
    sample: Option<&RestPoseSample>,
    hardware_disarmed: bool,
    driver_enabled: bool,
    busy: bool,
    stopped: bool,
) {
    use MotorSettingsRestEvidence as Rest;
    use MotorSettingsRestoreGate as Gate;
    use MotorSettingsTorqueEvidence as Torque;
    let (placement, rest) = project_rest(sample);
    result.sample_age_ms = Some(fresh_feedback_age_ms(obs) as u16); // <= 250
    result.rest_placement = Some(placement);
    result.rest_evidence = rest;
    let fresh = obs.feedback_valid;
    let torque_fresh = fresh
        && obs.feedback_age_ms.len() == obs.positions.len()
        && obs
            .feedback_age_ms
            .iter()
            .all(|sample_age| sample_age.is_some_and(|ms| ms <= MOTOR_SETTINGS_EVIDENCE_MS));
    result.torque_evidence = if obs.is_torqued
        || driver_enabled
        || obs.enable_state == EnableState::Enabled
    {
        Torque::On
    } else if torque_fresh && obs.driver_capabilities.enable_feedback && hardware_disarmed {
        Torque::Off
    } else {
        Torque::Unknown
    };
    result.restore_gate = if result.restore_target.is_none() {
        Gate::Unsupported
    } else if stopped || obs.safety_state.is_stopped() || obs.fault.is_some() {
        Gate::Stopped
    } else if busy
        || matches!(obs.safety_state, crate::safety::SafetyState::Moving)
        || obs.action.as_ref().is_some_and(|a| a.is_running())
    {
        Gate::Busy
    } else if matches!(placement.failing_check, Some(MotorSettingsRestFailure::Velocity { .. })) {
        // Still settling after a motion or a hand placement: wait and retry, no manual placement.
        Gate::Settling
    } else if result.rest_evidence == Rest::OffRest {
        Gate::OffRest
    } else if result.torque_evidence == Torque::On {
        Gate::TorqueOn
    } else if obs.safety_state == crate::safety::SafetyState::Idle {
        // Idle feedback can be incomplete. The restore transaction gathers and checks
        // fresh evidence before sending any register writes.
        Gate::Ready
    } else {
        Gate::Busy
    };
}

fn project_rest(
    sample: Option<&RestPoseSample>,
) -> (MotorSettingsRestPlacement, MotorSettingsRestEvidence) {
    use crate::driver::RestEnvelopeViolation as Violation;
    use MotorSettingsRestEvidence as Rest;
    use MotorSettingsRestFailure as Failure;

    let mut placement = MotorSettingsRestPlacement::default();
    // `still` zeroes velocities: the same canonical checks, minus the velocity check.
    let evaluate = |still: bool, placement: &mut MotorSettingsRestPlacement| sample
        .ok_or(Violation::InvalidOrMissingFeedback)
        .and_then(|sample| {
            let envelope = &sample.envelope;
            let joints = envelope.arm_joint_indices();
            let mut states = [JointState::default(); crate::rt_core::mailbox::MAX_DOF];
            let mut deviation = 0.0;
            let mut all_valid = !joints.is_empty();
            for (slot, &joint) in joints.iter().enumerate() {
                let Some(state) = sample.states[slot] else {
                    all_valid = false;
                    continue;
                };
                states[slot] = state;
                if still {
                    states[slot].velocity = 0.0;
                }
                all_valid &= crate::driver::joint_state_valid(&state, sample.capabilities);
                if state.position.is_finite() {
                    let delta = (state.position - envelope.rest_positions[joint]).abs();
                    deviation += delta;
                    if joint < JOINTS.len() {
                        placement.feedback_valid_mask |= 1 << joint;
                        if delta <= 0.08 {
                            placement.in_range_mask |= 1 << joint;
                        }
                    }
                }
            }
            placement.combined_in_envelope = all_valid && deviation <= envelope.max_total_deviation;
            // The CAN commissioning gate has no support-load witness.
            if all_valid {
                return envelope.check_arm_sample(
                    &states[..joints.len()],
                    sample.capabilities,
                    None,
                );
            }
            // A fresh joint can disprove rest even when another joint is missing.
            let mut partial_deviation = 0.0;
            for (&joint, state) in joints.iter().zip(&sample.states) {
                if let Some(mut state) = state.filter(|state| {
                    crate::driver::joint_state_valid(state, sample.capabilities)
                }) {
                    if still {
                        state.velocity = 0.0;
                    }
                    partial_deviation += envelope.check_joint(joint, &state, sample.capabilities, None)?;
                }
            }
            if partial_deviation > envelope.max_total_deviation {
                return Err(Violation::TotalDeviationExceeded {
                    total: partial_deviation,
                    max_total: envelope.max_total_deviation,
                });
            }
            Err(Violation::InvalidOrMissingFeedback)
        });
    let mut verdict = evaluate(false, &mut placement);
    if matches!(verdict, Err(Violation::JointMoving { .. })) {
        // A known non-velocity failure takes priority over settling, even if a joint is missing.
        match evaluate(true, &mut MotorSettingsRestPlacement::default()) {
            Ok(()) | Err(Violation::InvalidOrMissingFeedback) => {}
            other => verdict = other,
        }
    }
    let failure = match verdict {
        Ok(()) => return (placement, Rest::InEnvelope),
        Err(Violation::JointOutsideTolerance { joint, .. }) => {
            Failure::Position { joint: (joint + 1) as u8 }
        }
        Err(Violation::TotalDeviationExceeded { .. }) => Failure::TotalDeviation,
        // A known moving joint still blocks Restore with incomplete companion feedback.
        Err(Violation::JointMoving { joint, .. }) => Failure::Velocity { joint: (joint + 1) as u8 },
        Err(Violation::SupportTorqueExceeded { joint, .. }) => {
            Failure::SupportTorque { joint: (joint + 1) as u8 }
        }
        Err(Violation::SupportLoadExceeded { joint, .. }) => {
            Failure::SupportLoad { joint: (joint + 1) as u8 }
        }
        Err(_) => Failure::FeedbackUnavailable,
    };
    placement.failing_check = Some(failure);
    let evidence = if failure == Failure::FeedbackUnavailable {
        Rest::Unknown
    } else {
        Rest::OffRest
    };
    (placement, evidence)
}
