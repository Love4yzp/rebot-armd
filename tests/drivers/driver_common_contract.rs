use super::*;
use armd::driver::{RestPoseGateStatus, StoppedDisableGate};

#[test]
fn feedback_age_is_inclusive_and_handles_missing_and_future_samples() {
    let (bus, clock) = ForwardingTestBus::new();
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
    let sample_at = clock.now();
    bus.rx.lock().unwrap().push_back((
        ForwardingTestBus::feedback_frame(1, 0, 0.0),
        Some(sample_at),
    ));
    driver.read_joint_states().unwrap();
    assert_eq!(driver.feedback_ages()[1], None);
    assert!(!driver.feedback_all_within(2, Duration::from_millis(250)));

    bus.rx.lock().unwrap().push_back((
        ForwardingTestBus::feedback_frame(2, 0, 0.0),
        Some(sample_at + Duration::from_millis(1)),
    ));
    driver.read_joint_states().unwrap();
    let newest = driver.feedback_receive_instants()[1].unwrap();
    assert_eq!(
        driver.feedback_ages()[1],
        Some(clock.now().saturating_duration_since(newest))
    );

    let limit = Duration::from_millis(250);
    let oldest = driver.feedback_receive_instants()[0].unwrap();
    clock.advance((oldest + limit).saturating_duration_since(clock.now()));
    assert!(driver.feedback_all_within(2, limit));
    clock.advance(Duration::from_nanos(1));
    assert!(!driver.feedback_all_within(2, limit));
    let mut ages = Vec::new();
    driver.feedback_age_ms_into(&mut ages);
    assert_eq!(ages[0], Some(250));
}

#[test]
fn invalid_scalar_rest_refuses_without_sending() {
    let (bus, clock) = ForwardingTestBus::new();
    let mut driver = enable_two_joint_driver(&bus, &clock);
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(true.into()),
        has_resting_pose: true,
        arm_joints: [0; armd::rt_core::mailbox::MAX_DOF],
        arm_joints_len: 1,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: f32::NAN,
    });
    assert_eq!(
        driver.scalar_rest_pose_gate_status(),
        RestPoseGateStatus::RefusedNonRest
    );
    assert!(bus.take_tx().is_empty());
}
