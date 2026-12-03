use super::*;
use crate::transport::{CanFrame, MockCanTransport, MockClock};

#[test]
fn damiao_constructors_and_profile_builders_do_not_touch_the_bus() {
    struct NoBusIo;
    impl crate::transport::CanTransport for NoBusIo {
        fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> {
            panic!("constructor attempted CAN TX")
        }

        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            panic!("constructor attempted CAN RX")
        }

        fn flush(&mut self) -> Result<(), TransportError> {
            panic!("constructor attempted CAN flush")
        }
    }

    let config = crate::model::ArmConfig::rebot_dm();
    let ranges = config.damiao_ranges.as_ref().unwrap()
        .iter().map(|range| range.limits()).collect();
    let damiao = DamiaoArmDriver::new(
        NoBusIo,
        (1..=7).collect(),
        config.expected_timeout_counts.clone().unwrap(),
    )
    .unwrap()
    .with_joint_limits(ranges)
    .unwrap()
    .with_gripper_drive(crate::driver::gripper_drive_from_profile(&config).unwrap())
    .unwrap()
    .with_tx_budget(config.damiao_tx_budget());
    assert!(damiao.range_check().is_none());
    let unchecked = DamiaoArmDriver::new_without_timeout_check(NoBusIo, vec![1]);
    assert!(unchecked.range_check().is_none());
}

#[test]
fn damiao_invalid_startup_config_does_not_acquire_the_transport() {
    let result = DamiaoArmDriver::<MockCanTransport>::open_with_startup_config::<crate::driver::ArmDriverError>(
        vec![1],
        Some(vec![Some(0)]),
        Some(Vec::new()),
        None,
        || panic!("invalid startup configuration attempted to open the transport"),
    );
    assert!(matches!(
        result,
        Err(crate::driver::ArmDriverError::JointCountMismatch { expected: 1, actual: 0 }),
    ));
}

fn driver() -> DamiaoArmDriver<MockCanTransport> {
    let can = MockCanTransport::new().with_clock(MockClock::new());
    DamiaoArmDriver::new_without_timeout_check(can, vec![1])
}

#[test]
fn damiao_survey_counts_failed_transport_submission_on_silent_bus() {
    let mut driver = driver();
    driver
        .can_mut()
        .set_error_on_next_tx(Some("failed TX".into()));
    let deadline = Instant::now() + Duration::from_millis(20);
    let mut axes = [AxisProbe::Silent];
    let report = driver.run_startup_survey(deadline, &mut axes);

    assert_eq!(
        report,
        ProbeReport {
            queried: true,
            tx: 1,
            rx: 0,
            complete: true,
            failure: None,
            measured_motion: false,
            unanswered: 0,
        }
    );
    assert_eq!(axes, [AxisProbe::Silent]);
    assert!(driver.can_mut().peek_tx_frames().is_empty());
}

#[test]
fn damiao_survey_competing_refresh_invalidates_query() {
    let mut driver = driver();
    let deadline = driver.now() + Duration::from_millis(20);
    let wall_deadline = Instant::now() + Duration::from_secs(1);
    driver
        .begin_startup_survey(deadline, wall_deadline, 1)
        .unwrap();
    assert_eq!(driver.dispatch_startup_queries(deadline), None);
    let request = damiao::build_refresh_frame(1);
    driver
        .send_plain(TxKind::DisableProbe, None, None, false, |_| Some(request))
        .unwrap();

    let mut axes = [AxisProbe::Silent];
    let report = driver.poll_startup_survey(&mut axes).unwrap();
    assert_eq!(
        (report.tx, report.complete, report.failure),
        (1, false, Some(ProbeFailure::Incomplete))
    );
    assert_eq!(axes, [AxisProbe::Unknown]);
    assert_eq!(driver.can_mut().take_tx_frames(), [request; 2]);
}

#[test]
fn damiao_survey_skips_outstanding_query_and_preserves_disarm_proof() {
    let mut driver = driver();
    let request = damiao::build_refresh_frame(1);
    driver
        .send_plain(TxKind::DisableProbe, None, None, false, |_| Some(request))
        .unwrap();
    driver.motor_disarmed_after_enable[0] = true;

    let deadline = Instant::now() + Duration::from_millis(20);
    let mut axes = [AxisProbe::Silent];
    let report = driver.run_startup_survey(deadline, &mut axes);
    assert_eq!(
        report,
        ProbeReport {
            complete: false,
            failure: Some(ProbeFailure::Incomplete),
            ..ProbeReport::PASSIVE
        }
    );
    assert_eq!(axes, [AxisProbe::Unknown]);
    assert_eq!(driver.can_mut().take_tx_frames(), [request]);
    assert!(driver.motor_disarmed_after_enable[0]);
}
