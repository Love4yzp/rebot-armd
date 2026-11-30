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
    assert_eq!(
        project(&mut inner, &mut obs, newest).unwrap().state,
        MotorSettingsState::Mismatch
    );
    inner.motor_settings_driver_generation += 1;
    assert_eq!(
        project(&mut inner, &mut obs, newest).unwrap().state,
        MotorSettingsState::Unknown
    );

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
