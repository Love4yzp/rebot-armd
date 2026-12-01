use super::*;

#[test]
fn executor_motor_settings_projection_tracks_evidence_expiry_and_scope() {
    let mut inner = SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
    inner.rt_executor_owned = true;
    let mut obs = ArmObservation::blank();
    let project = |inner: &mut SupervisorInner, obs: &mut ArmObservation, now_ms| {
        inner.fill_observation((f64::from(now_ms) + 0.25) / 1000.0, obs);
        let locked = obs.motor_settings;
        inner.fill_published_motor_settings(obs, false);
        assert_eq!(obs.motor_settings, locked);
        obs.motor_settings
    };
    assert_eq!(
        project(&mut inner, &mut obs, 0).unwrap().state,
        MotorSettingsState::Unknown
    );
    inner.record_startup_timeout_restore_interruption();
    let interrupted = project(&mut inner, &mut obs, 0).unwrap();
    assert!(interrupted.startup_restore_interrupted);
    assert_eq!(interrupted.state, MotorSettingsState::Unknown);
    assert!(interrupted.rows.is_empty());
    for joint in 0..6 {
        inner.record_timeout_restore_evidence(joint, Some(2000));
    }
    let newest = inner.motor_settings_sample.counts[5].unwrap().1 as u32;
    let oldest = inner.motor_settings_sample.counts[0].unwrap().1 as u32;
    assert_eq!(
        project(&mut inner, &mut obs, newest).unwrap().state,
        MotorSettingsState::ReadyToEnable
    );
    let gate = project(&mut inner, &mut obs, newest).unwrap().restore_gate;
    inner.calibration_busy = true;
    assert_eq!(
        project(&mut inner, &mut obs, newest).unwrap().restore_gate,
        MotorSettingsRestoreGate::Busy
    );
    inner.calibration_busy = false;
    assert_eq!(
        project(&mut inner, &mut obs, newest).unwrap().restore_gate,
        gate
    );
    assert_eq!(
        project(&mut inner, &mut obs, oldest + 6000).unwrap().state,
        MotorSettingsState::ReadyToEnable
    );
    assert_eq!(
        project(&mut inner, &mut obs, oldest + 6001).unwrap().state,
        MotorSettingsState::Unknown
    );

    inner.record_timeout_restore_evidence(0, Some(0));
    let mismatch = project(&mut inner, &mut obs, newest).unwrap();
    assert!(mismatch.startup_restore_interrupted);
    assert_eq!(mismatch.state, MotorSettingsState::Mismatch);
    assert_eq!(mismatch.rows.as_slice()[0].observed, Some(0));
    inner.motor_settings_driver_generation += 1;
    let replaced = project(&mut inner, &mut obs, newest).unwrap();
    assert!(!replaced.startup_restore_interrupted);
    assert_eq!(replaced.state, MotorSettingsState::Unknown);

    inner.record_timeout_restore_evidence(0, Some(0));
    assert_eq!(
        project(&mut inner, &mut obs, newest).unwrap().state,
        MotorSettingsState::Mismatch
    );
    let epoch = inner.safety.trigger_e_stop();
    assert_eq!(
        project(&mut inner, &mut obs, newest).unwrap().state,
        MotorSettingsState::Unknown
    );
    assert_eq!(obs.epoch_id, epoch);

    inner.config.expected_timeout_counts = Some(vec![None; 7]);
    inner.bump_motion_config_revision();
    assert_eq!(project(&mut inner, &mut obs, newest), None);
}

struct MotorSettingsTestDriver {
    sample: std::sync::Arc<std::sync::Mutex<(RestPoseSample, EnableState)>>,
}

impl crate::driver::ArmDriver for MotorSettingsTestDriver {
    fn capabilities(&self) -> crate::model::DriverCapabilities {
        self.sample.lock().unwrap().0.capabilities
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, crate::driver::ArmDriverError> {
        let (sample, _) = *self.sample.lock().unwrap();
        Ok(sample
            .states
            .iter()
            .map(|state| state.unwrap_or_default())
            .collect())
    }

    fn write_joint_targets(
        &mut self,
        _: &[crate::driver::JointTarget],
    ) -> Result<(), crate::driver::ArmDriverError> {
        panic!("observation must not issue joint commands");
    }

    fn set_torque(&mut self, _: bool) -> Result<(), crate::driver::ArmDriverError> {
        panic!("observation must not toggle torque");
    }

    fn enable_state(&self) -> EnableState {
        self.sample.lock().unwrap().1
    }

    fn is_hardware_disarmed_confirmed(&self) -> bool {
        self.enable_state() == EnableState::Disabled
    }

    fn feedback_all_within(&self, _: usize, _: std::time::Duration) -> bool {
        true
    }

    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        out.resize(7, Some(0));
    }

    fn rest_pose_sample(&self) -> Option<RestPoseSample> {
        Some(self.sample.lock().unwrap().0)
    }

    fn rest_pose_gate_status(&self) -> crate::driver::RestPoseGateStatus {
        let (sample, _) = *self.sample.lock().unwrap();
        let axes = sample.envelope.arm_joint_indices().len();
        let states = sample.states.map(Option::unwrap_or_default);
        if sample
            .envelope
            .check_arm_sample(&states[..axes], sample.capabilities, None)
            .is_ok()
        {
            crate::driver::RestPoseGateStatus::Confirmed
        } else {
            crate::driver::RestPoseGateStatus::RefusedNonRest
        }
    }
}

#[test]
fn motor_settings_hub_matches_locked_across_live_rest_and_torque_changes() {
    use crate::driver::{RestEnvelopeViolation, RestPoseEnvelope};
    use crate::model::{DriverCapabilities, MotorSettingsRestFailure};
    use std::sync::{Arc, Mutex};

    let config = crate::model::ArmConfig::rebot_dm();
    let envelope = RestPoseEnvelope::from_config(&config);
    let sample = RestPoseSample {
        envelope,
        capabilities: DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            enable_feedback: true,
            ..DriverCapabilities::default()
        },
        states: [None; crate::rt_core::mailbox::MAX_DOF],
    };
    let driver_state = Arc::new(Mutex::new((sample, EnableState::Disabled)));
    let mut inner = SupervisorInner::new(config).with_driver(Box::new(MotorSettingsTestDriver {
        sample: driver_state.clone(),
    }));
    inner.rt_executor_owned = true;
    inner.feedback_numeric_valid = true;

    let mut obs = ArmObservation::blank();
    obs.positions = envelope.rest_positions[..7].to_vec();
    obs.velocities = vec![0.0; 7];
    obs.torques = vec![0.0; 7];
    obs.feedback_age_ms = vec![Some(0); 7];
    obs.enable_state = EnableState::Disabled;
    obs.driver_capabilities = sample.capabilities;

    let mut observation_copy = ArmObservation::blank();
    let mut generation = 0;
    let mut project = |inner: &mut SupervisorInner, obs: &ArmObservation, fresh_rest_mask: u32| {
        generation += 1;
        let mut sample = sample;
        for (slot, &joint) in envelope.arm_joint_indices().iter().enumerate() {
            if fresh_rest_mask & (1 << joint) != 0 && obs.feedback_age_ms[joint].is_some() {
                sample.states[slot] = Some(JointState {
                    position: obs.positions[joint],
                    velocity: obs.velocities[joint],
                    torque: obs.torques[joint],
                    ..Default::default()
                });
            }
        }
        *driver_state.lock().unwrap() = (sample, obs.enable_state);
        inner.is_torqued = obs.is_torqued;
        let timestamp = inner.start_time.elapsed().as_secs_f64();
        inner.publish_at(timestamp, generation, false);
        let hub_sample = inner.core.hub().latest().unwrap();
        assert_eq!(hub_sample.meta.generation, generation);
        let locked = inner.current_observation();
        assert_eq!(hub_sample.obs.motor_settings, locked.motor_settings);
        observation_copy.clone_from(&hub_sample.obs);
        assert_eq!(observation_copy.motor_settings, locked.motor_settings);
        hub_sample.obs.motor_settings.unwrap()
    };

    for enabled in [false, true, false] {
        obs.enable_state = if enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        };
        obs.is_torqued = enabled;
        let settings = project(&mut inner, &obs, envelope.arm_mask());
        let (torque, gate) = if enabled {
            (
                MotorSettingsTorqueEvidence::On,
                MotorSettingsRestoreGate::TorqueOn,
            )
        } else {
            (
                MotorSettingsTorqueEvidence::Off,
                MotorSettingsRestoreGate::Ready,
            )
        };
        assert_eq!(settings.torque_evidence, torque);
        assert_eq!(settings.restore_gate, gate);
        assert_eq!(
            settings.rest_evidence,
            MotorSettingsRestEvidence::InEnvelope
        );

        obs.positions[0] += envelope.position_tolerances[0] + 0.01;
        let settings = project(&mut inner, &obs, envelope.arm_mask());
        assert_eq!(settings.torque_evidence, torque);
        assert_eq!(settings.restore_gate, MotorSettingsRestoreGate::OffRest);
        assert_eq!(settings.rest_evidence, MotorSettingsRestEvidence::OffRest);
        assert_eq!(
            settings.rest_placement.unwrap().failing_check,
            Some(MotorSettingsRestFailure::Position { joint: 1 })
        );
        obs.positions[0] = envelope.rest_positions[0];
    }

    // Still moving at folded rest: settling (wait and retry), not a manual-placement case.
    obs.velocities[1] = envelope.max_velocities[1] + 0.01;
    let settings = project(&mut inner, &obs, envelope.arm_mask());
    assert_eq!(settings.restore_gate, MotorSettingsRestoreGate::Settling);
    assert_eq!(
        settings.rest_placement.unwrap().failing_check,
        Some(MotorSettingsRestFailure::Velocity { joint: 2 })
    );
    let json = serde_json::to_value(settings).unwrap();
    assert_eq!(json["restore_gate"], "settling", "{json}");
    assert!(json["sample_age_ms"].is_u64(), "{json}");
    obs.velocities[1] = 0.0;
    let settings = project(&mut inner, &obs, envelope.arm_mask());
    assert_ne!(settings.restore_gate, MotorSettingsRestoreGate::Settling);

    // Mixed: J1 in tolerance but moving, J2 out of position. The driver predicate stops at J1's
    // velocity; the advisory gate must still report the off-rest J2 (not settling).
    obs.velocities[0] = envelope.max_velocities[0] + 0.01;
    obs.positions[1] += envelope.position_tolerances[1] + 0.01;
    let settings = project(&mut inner, &obs, envelope.arm_mask());
    assert_eq!(settings.restore_gate, MotorSettingsRestoreGate::OffRest);
    assert_eq!(settings.rest_evidence, MotorSettingsRestEvidence::OffRest);
    assert_eq!(
        settings.rest_placement.unwrap().failing_check,
        Some(MotorSettingsRestFailure::Position { joint: 2 })
    );
    // Moving J1 with every position in tolerance but the aggregate deviation exceeded: off rest.
    obs.positions[1] = envelope.rest_positions[1];
    let per_joint = envelope.max_total_deviation / 6.0 + 1e-3;
    let fits = (0..6).all(|j| per_joint < envelope.position_tolerances[j]);
    if fits {
        for j in 0..6 {
            obs.positions[j] = envelope.rest_positions[j] + per_joint;
        }
        let settings = project(&mut inner, &obs, envelope.arm_mask());
        assert_eq!(settings.restore_gate, MotorSettingsRestoreGate::OffRest);
        assert_eq!(
            settings.rest_placement.unwrap().failing_check,
            Some(MotorSettingsRestFailure::TotalDeviation)
        );
        for j in 0..6 {
            obs.positions[j] = envelope.rest_positions[j];
        }
    }
    obs.velocities[0] = 0.0;

    assert!(envelope.support_torque_limits[1].is_finite());
    obs.torques[1] = envelope.support_torque_limits[1] + 0.1;
    let mut states = std::array::from_fn::<_, 6, _>(|slot| JointState {
        position: obs.positions[slot],
        torque: obs.torques[slot],
        ..JointState::default()
    });
    assert!(matches!(
        envelope.check_arm_sample(&states, obs.driver_capabilities, None),
        Err(RestEnvelopeViolation::SupportTorqueExceeded { joint: 1, .. })
    ));
    let settings = project(&mut inner, &obs, envelope.arm_mask());
    let driver = inner.read_driver_for_tick().unwrap();
    let refusal = inner.verify_commissioning_rest_pose_evidence(&*driver, false, true);
    assert!(matches!(refusal, Err((409, "ARM_NOT_AT_RESTING_POSE", _))));
    drop(driver);
    assert_eq!(settings.rest_evidence, MotorSettingsRestEvidence::OffRest);
    assert_eq!(settings.restore_gate, MotorSettingsRestoreGate::OffRest);
    let placement = settings.rest_placement.unwrap();
    assert!(placement.combined_in_envelope);
    assert_eq!(
        placement.failing_check,
        Some(MotorSettingsRestFailure::SupportTorque { joint: 2 })
    );
    let json = serde_json::to_string(&settings).unwrap();
    assert_eq!(
        serde_json::from_str::<MotorSettingsObservation>(&json).unwrap(),
        settings
    );
    println!("MOTOR_SETTINGS_SUPPORT_TORQUE_JSON {json}");

    let partially_fresh = project(&mut inner, &obs, envelope.arm_mask() & !(1 << 2));
    assert_eq!(
        partially_fresh.rest_evidence,
        MotorSettingsRestEvidence::OffRest
    );
    assert_eq!(
        partially_fresh.restore_gate,
        MotorSettingsRestoreGate::OffRest
    );
    assert_eq!(
        partially_fresh.rest_placement.unwrap().failing_check,
        placement.failing_check
    );

    obs.torques[1] = 0.0;
    states[1].torque = 0.0;
    assert!(envelope
        .check_arm_sample(&states, obs.driver_capabilities, None)
        .is_ok());
    assert_eq!(
        project(&mut inner, &obs, envelope.arm_mask()).restore_gate,
        MotorSettingsRestoreGate::Ready
    );
    let missing_pose = project(&mut inner, &obs, envelope.arm_mask() & !(1 << 1));
    assert_eq!(
        missing_pose.rest_evidence,
        MotorSettingsRestEvidence::Unknown
    );
    assert_eq!(
        missing_pose.restore_gate,
        MotorSettingsRestoreGate::FeedbackStale
    );
    let placement = missing_pose.rest_placement.unwrap();
    assert_eq!(placement.feedback_valid_mask & (1 << 1), 0);
    assert_eq!(placement.in_range_mask & (1 << 1), 0);
    assert!(!placement.combined_in_envelope);
    obs.feedback_age_ms[1] = None;
    let missing = project(&mut inner, &obs, envelope.arm_mask());
    assert_eq!(missing.rest_evidence, MotorSettingsRestEvidence::Unknown);
    assert_eq!(
        missing.restore_gate,
        MotorSettingsRestoreGate::FeedbackStale
    );
}
