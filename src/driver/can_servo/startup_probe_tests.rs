use super::*;
use crate::transport::{MockCanTransport, MockClock};

fn driver() -> DamiaoArmDriver<MockCanTransport> {
    let can = MockCanTransport::new().with_clock(MockClock::new());
    DamiaoArmDriver::new_without_timeout_check(can, vec![1])
}

#[test]
fn damiao_survey_counts_failed_transport_submission() {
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
            complete: false,
            failure: Some(ProbeFailure::Transport),
        }
    );
    assert_eq!(axes, [AxisProbe::Unknown]);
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
