use super::SupervisorInner;
use crate::model::{
    motor_settings::MotorSettingsSample, ArmObservation, EnableState, MotorSettingsObservation,
    MotorSettingsRestEvidence, MotorSettingsRestPlacement, MotorSettingsRestoreGate,
    MotorSettingsRestoreTarget, MotorSettingsRow, MotorSettingsRowStatus, MotorSettingsState,
    MotorSettingsTorqueEvidence, MotorSettingsWatermark,
};

const RESTORE_MATCH_MAX_AGE_MS: u64 = 6_000;
const JOINTS: [u8; 6] = [1, 2, 3, 4, 5, 6];

impl SupervisorInner {
    fn motor_settings_evidence(&mut self) -> &mut MotorSettingsSample {
        if self.motor_settings_sample.epoch != self.safety.epoch_id()
            || self.motor_settings_sample.generation != self.motor_settings_driver_generation
        {
            self.motor_settings_sample = MotorSettingsSample {
                epoch: self.safety.epoch_id(),
                generation: self.motor_settings_driver_generation,
                ..Default::default()
            };
        }
        &mut self.motor_settings_sample
    }

    pub(super) fn record_motor_settings_refusal(
        &mut self,
        info: crate::driver::MotorTimeoutUnsetInfo,
    ) {
        let now = self.start_time.elapsed().as_millis() as u64;
        let sample = self.motor_settings_evidence();
        sample.first_seen.get_or_insert(now);
        for (joint, counts) in sample.counts.iter_mut().enumerate() {
            if info.joint_mask & (1 << joint) != 0 {
                *counts = Some((info.observed[joint], now));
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
        let sample = self.motor_settings_evidence();
        if let Some(observed) = observed {
            sample.counts[joint] = Some((observed, now));
            if expected.is_some_and(|expected| expected != observed) {
                sample.first_seen.get_or_insert(now);
            }
        } else if sample.counts[joint].is_some_and(|(old, _)| Some(old) == expected) {
            // A possibly delivered write invalidates a previously verified match.
            sample.counts[joint] = None;
        }
        if let Some(targets) = &self.config.expected_timeout_counts {
            let sample = &mut self.motor_settings_sample;
            let mismatch_remains = targets.iter().zip(&sample.counts).any(|(expected, row)| {
                expected
                    .zip(*row)
                    .is_some_and(|(expected, (observed, _))| expected != observed)
            });
            if !mismatch_remains {
                sample.first_seen = None;
            }
        }
    }

    /// Fill the same fixed-size projection for locked reads and the control owner's publication.
    pub(super) fn fill_motor_settings(&self, obs: &mut ArmObservation, hardware_disarmed: bool) {
        let config = &self.config;
        let targets = timeout_targets(config);
        if obs.safe_hold.is_some()
            || obs.positions.is_empty()
            || !targets.iter().any(Option::is_some)
        {
            obs.motor_settings = None;
            return;
        }
        let generation = self.motor_settings_driver_generation;
        let mut sample = self.motor_settings_sample;
        if sample.epoch != obs.epoch_id || sample.generation != generation {
            sample = MotorSettingsSample::default();
        }
        let now_ms = (obs.timestamp * 1000.0) as u64;
        let envelope = crate::driver::RestPoseEnvelope::from_config(config);
        let count = targets.first().copied().flatten().filter(|count| {
            (1..=crate::mit::MAX_TIMEOUT_COUNTS).contains(count)
                && targets.iter().all(|axis| *axis == Some(*count))
                && envelope.arm_joints.get(..envelope.arm_joints_len) == Some(&[0, 1, 2, 3, 4, 5])
                && is_j7_position_force(config)
        });
        let mut result = MotorSettingsObservation {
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
            if let Some((observed, at)) = sample.counts[index] {
                if observed != expected || now_ms.saturating_sub(at) <= RESTORE_MATCH_MAX_AGE_MS {
                    row.observed = Some(observed);
                    row.status = if observed == expected {
                        matches += 1;
                        MotorSettingsRowStatus::Match
                    } else {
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
            watermark.first_seen_uptime_ms = latest_mismatch.and(sample.first_seen);
            watermark.last_mismatch_uptime_ms = latest_mismatch;
            watermark.oldest_sample_uptime_ms = oldest;
            watermark.last_sample_uptime_ms = latest;
            watermark.clock_synchronised = latest.map(|_| false);
        }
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
        project_gate(obs, &mut result, &envelope, hardware_disarmed, busy);
        obs.motor_settings = Some(result);
    }
}

impl super::ArmSupervisor {
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn motor_settings_telemetry_is_current(&self, obs: &ArmObservation) -> bool {
        let Some(settings) = obs.motor_settings else {
            return true;
        };
        if obs.epoch_id != self.estop_epoch() {
            return false;
        }
        let elapsed_ms = ((self.observation_elapsed() - obs.timestamp) * 1000.0) as u64;
        let feedback_age = obs
            .feedback_age_ms
            .iter()
            .flatten()
            .copied()
            .filter(|age| *age <= 250)
            .max()
            .unwrap_or_default();
        // Avoid delivering expired positive evidence as a newly received cockpit frame.
        (settings.torque_evidence == MotorSettingsTorqueEvidence::Unknown
            && settings.rest_evidence == MotorSettingsRestEvidence::Unknown)
            || elapsed_ms.saturating_add(feedback_age) <= 250
    }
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
    envelope: &crate::driver::RestPoseEnvelope,
    hardware_disarmed: bool,
    busy: bool,
) {
    use MotorSettingsRestEvidence as Rest;
    use MotorSettingsRestoreGate as Gate;
    use MotorSettingsTorqueEvidence as Torque;
    let mut placement = MotorSettingsRestPlacement::default();
    let mut deviation = 0.0;
    let mut still = true;
    let mut in_envelope = true;
    let fresh = obs.feedback_valid;
    if fresh && envelope.policy_valid {
        for j in 0..JOINTS.len() {
            let valid = obs
                .feedback_age_ms
                .get(j)
                .copied()
                .flatten()
                .is_some_and(|ms| ms <= 250);
            let Some(position) = obs.positions.get(j).filter(|p| valid && p.is_finite()) else {
                continue;
            };
            placement.feedback_valid_mask |= 1 << j;
            let delta = (position - envelope.rest_positions[j]).abs();
            deviation += delta;
            in_envelope &= delta <= envelope.position_tolerances[j];
            if delta <= 0.08 {
                placement.in_range_mask |= 1 << j;
            }
            still &= obs.driver_capabilities.velocity_feedback
                && obs
                    .velocities
                    .get(j)
                    .is_some_and(|v| v.is_finite() && v.abs() <= envelope.max_velocities[j]);
        }
    }
    let all_valid = placement.feedback_valid_mask == 0x3f;
    placement.combined_in_envelope = all_valid && deviation <= envelope.max_total_deviation;
    result.rest_placement = Some(placement);
    result.rest_evidence = if !all_valid {
        Rest::Unknown
    } else if in_envelope && placement.combined_in_envelope {
        Rest::InEnvelope
    } else {
        Rest::OffRest
    };
    let torque_fresh = fresh
        && obs.feedback_age_ms.len() == obs.positions.len()
        && obs
            .feedback_age_ms
            .iter()
            .all(|sample_age| sample_age.is_some_and(|ms| ms <= 250));
    result.torque_evidence = if !torque_fresh || !obs.driver_capabilities.enable_feedback {
        Torque::Unknown
    } else if obs.enable_state == EnableState::Enabled {
        Torque::On
    } else if hardware_disarmed && !obs.is_torqued {
        Torque::Off
    } else {
        Torque::Unknown
    };
    result.restore_gate = if result.restore_target.is_none() {
        Gate::Unsupported
    } else if obs.safety_state.is_stopped() || obs.fault.is_some() {
        Gate::Stopped
    } else if busy
        || matches!(obs.safety_state, crate::safety::SafetyState::Moving)
        || obs.action.as_ref().is_some_and(|a| a.is_running())
    {
        Gate::Busy
    } else if result.rest_evidence == Rest::Unknown
        || result.torque_evidence == Torque::Unknown
        || !still
    {
        Gate::FeedbackStale
    } else if result.rest_evidence == Rest::OffRest {
        Gate::OffRest
    } else if result.torque_evidence == Torque::On {
        Gate::TorqueOn
    } else {
        Gate::Ready
    };
}
