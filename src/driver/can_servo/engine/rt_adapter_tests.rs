use super::*;
use crate::driver::can_servo::TxRefusal;
use crate::driver::{
    DisableProtectiveReason, RestPoseGateStatus, STOPPED_DISABLE_FEEDBACK_MAX_AGE,
    StoppedDisableGate,
};
use crate::transport::{CanFrame, DriverClock, MockClock, TransportError};
use std::sync::Arc;

#[derive(Default)]
struct CountingBus {
    clock: Arc<MockClock>,
    attempts: usize,
}

impl CanTransport for CountingBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.clock.clone())
    }

    fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> {
        self.attempts += 1;
        Ok(())
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        Err(TransportError::Timeout)
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }
}

#[test]
fn damiao_exempt_tx_caps_refuse_transport_and_reset_on_next_release() {
    use ExemptTxClass::*;

    let mut driver = DamiaoArmDriver::new_without_timeout_check(CountingBus::default(), vec![1]);
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(false.into()),
        has_resting_pose: true,
        arm_joints: [0; crate::rt_core::mailbox::MAX_DOF],
        arm_joints_len: 1,
        rest_positions: [0.0; crate::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.01,
    });
    for release in 1..=3 {
        driver.can.clock.advance(Duration::from_millis(10));
        driver.rest_pose_window[0].record_agree(
            driver.can.clock.now(),
            release,
            STOPPED_DISABLE_FEEDBACK_MAX_AGE,
            None,
        );
    }
    let started_at = driver.now();
    driver.pose_feedback_instant[0] = Some(started_at);
    driver.feedback_queue_bound[0] = Some(started_at);
    driver.last_read_drained = true;
    assert_eq!(
        driver.scalar_rest_pose_gate_status(),
        RestPoseGateStatus::Confirmed
    );
    let bounds = driver.rt_io_bounds();
    for (index, (class, kind)) in [
        (WatchdogContinuity, TxKind::Hold),
        (RequestedDisable, TxKind::DisableRequested { started_at }),
        (ClientParkDisable, TxKind::ClientParkDisable { started_at }),
        (DisableProbe, TxKind::DisableProbe),
        (
            ProtectiveDisable,
            TxKind::DisableProtective {
                reason: DisableProtectiveReason::ProcessExit,
            },
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let limit = bounds.exempt_tx[class as usize].max_attempts;
        assert!(limit > 0, "{class:?}");
        let (bypass, frame) = match class {
            WatchdogContinuity => (
                ContinuityBypass::LedgerAndReleaseDeadline,
                damiao::build_pos_vel_frame(damiao::POS_VEL_BASE_ID, 1, 0.0, 1.0),
            ),
            DisableProbe => (ContinuityBypass::None, damiao::build_refresh_frame(1)),
            _ => (ContinuityBypass::None, damiao::build_disable_frame(1)),
        };
        let send = |driver: &mut DamiaoArmDriver<CountingBus>| {
            driver.send(kind, None, None, false, bypass, None, &mut None, |_| {
                Some(frame)
            })
        };

        let mut release = ReleaseIo {
            release_seq: (2 * index + 1) as u64,
            tx_cutoff: started_at,
            rx_remaining: 0,
            tx_remaining: 0,
        };
        driver.begin_release(release);
        let before = driver.can.attempts;
        for permitted in 1..=limit {
            send(&mut driver).unwrap_or_else(|err| panic!("{class:?} #{permitted}: {err:?}"));
            assert_eq!(driver.can.attempts, before + usize::from(permitted));
        }
        if class == WatchdogContinuity {
            // The legacy pass cap also rejects this attempt. Isolate the
            // additional class cap by making one slot in the pass available.
            driver.tick_tx.as_mut().unwrap().attempts -= 1;
        }
        assert!(
            matches!(send(&mut driver), Err(TxRefusal::Deferred)),
            "{class:?}"
        );
        assert_eq!(driver.can.attempts, before + usize::from(limit));
        let used = driver.end_release();
        let mut expected = [0; ExemptTxClass::COUNT];
        expected[class as usize] = limit;
        assert_eq!(used.exempt_tx, expected);

        release.release_seq += 1;
        driver.begin_release(release);
        send(&mut driver).unwrap();
        assert_eq!(driver.can.attempts, before + usize::from(limit) + 1);
        expected[class as usize] = 1;
        assert_eq!(driver.end_release().exempt_tx, expected);
    }
}

/// Drive the real CAN submission gate with the frame and classification used
/// by each owner path. An expired owner cutoff in Step 2 is never installed.
fn check_owner_tx(
    kind: impl Fn(std::time::Instant) -> TxKind,
    frame: CanFrame,
    bypass: ContinuityBypass,
    exempt: Option<ExemptTxClass>,
) {
    let mut driver = DamiaoArmDriver::new_without_timeout_check(CountingBus::default(), vec![1]);
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(false.into()),
        has_resting_pose: true,
        arm_joints: [0; crate::rt_core::mailbox::MAX_DOF],
        arm_joints_len: 1,
        rest_positions: [0.0; crate::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.01,
    });
    for release in 1..=3 {
        driver.can.clock.advance(Duration::from_millis(10));
        driver.rest_pose_window[0].record_agree(
            driver.can.clock.now(),
            release,
            STOPPED_DISABLE_FEEDBACK_MAX_AGE,
            None,
        );
    }
    let now = driver.now();
    driver.pose_feedback_instant[0] = Some(now);
    driver.feedback_queue_bound[0] = Some(now);
    driver.last_read_drained = true;
    let kind = kind(now);
    let send = |d: &mut DamiaoArmDriver<CountingBus>| {
        d.send_plain_with_bypass(kind, None, None, false, bypass, |_| Some(frame))
    };
    for (seq, expired) in [(1, false), (2, true)] {
        assert!(driver.begin_release_accounting());
        driver.begin_control_release(seq);
        assert!(!driver.begin_release_accounting());
        let mut expected_exempt = [0; ExemptTxClass::COUNT];
        let limit = if let Some(class) = exempt {
            let limit = driver.rt_io_bounds().exempt_tx[class as usize].max_attempts;
            expected_exempt[class as usize] = limit;
            limit
        } else if expired {
            0
        } else {
            1
        };
        // Exempt TX also runs with no staged cutoff in the Expired path.
        // For ordinary TX, verify the deadline gate starts zero attempts.
        if !expired || exempt.is_none() {
            driver.set_tx_release_deadline(Some(if expired {
                now
            } else {
                now + Duration::from_millis(10)
            }));
        }
        driver.sync_release_budget_limits(64, 1);
        let before = driver.can.attempts;
        for _ in 0..limit {
            send(&mut driver).unwrap();
        }
        if exempt == Some(ExemptTxClass::WatchdogContinuity) && limit > 0 {
            // Open a fresh pass as Window 2 can do, with the same owner accounting.
            driver.begin_wake_tx_pass();
            driver.tick_tx.as_mut().unwrap().attempts -= 1;
        }
        assert!(matches!(send(&mut driver), Err(TxRefusal::Deferred)));
        assert_eq!(driver.can.attempts - before, usize::from(limit));
        let used = driver.end_release();
        assert_eq!(used.exempt_tx, expected_exempt);
        assert_eq!(used.tx, if exempt.is_none() { limit } else { 0 });
    }
    if exempt == Some(ExemptTxClass::ProtectiveDisable) {
        let before = driver.can.attempts;
        send(&mut driver).unwrap();
        assert_eq!(driver.can.attempts, before + 1);
    }
}

macro_rules! owner_tx_case {
    ($name:ident, $kind:expr, $frame:expr, $bypass:ident, $exempt:expr) => {
        #[test]
        fn $name() {
            check_owner_tx($kind, $frame, ContinuityBypass::$bypass, $exempt);
        }
    };
}

fn hold_frame() -> CanFrame {
    damiao::build_pos_vel_frame(damiao::POS_VEL_BASE_ID, 1, 0.0, 1.0)
}

owner_tx_case!(damiao_owner_motion, |_| TxKind::Target, hold_frame(), None, None);
owner_tx_case!(damiao_owner_stop_hold, |_| TxKind::RollbackHold(0), hold_frame(), None, None);
owner_tx_case!(damiao_owner_measured_hold, |_| TxKind::MeasuredHold(0), hold_frame(), None, None);
owner_tx_case!(damiao_owner_mode_switch_hold, |_| TxKind::Hold, hold_frame(), LedgerAndReleaseDeadline, Some(ExemptTxClass::WatchdogContinuity));
owner_tx_case!(damiao_owner_mit_continuity, |_| TxKind::MeasuredHold(0), hold_frame(), LedgerAndReleaseDeadline, Some(ExemptTxClass::WatchdogContinuity));
owner_tx_case!(damiao_owner_thermal_disable, |_| TxKind::DisableProtective { reason: DisableProtectiveReason::Thermal }, damiao::build_disable_frame(1), None, Some(ExemptTxClass::ProtectiveDisable));
owner_tx_case!(damiao_owner_exit_disable, |_| TxKind::DisableProtective { reason: DisableProtectiveReason::ProcessExit }, damiao::build_disable_frame(1), None, Some(ExemptTxClass::ProtectiveDisable));
owner_tx_case!(damiao_owner_requested_disable, |started_at| TxKind::DisableRequested { started_at }, damiao::build_disable_frame(1), None, Some(ExemptTxClass::RequestedDisable));
owner_tx_case!(damiao_owner_client_park_disable, |started_at| TxKind::ClientParkDisable { started_at }, damiao::build_disable_frame(1), None, Some(ExemptTxClass::ClientParkDisable));
owner_tx_case!(damiao_owner_disable_probe, |_| TxKind::DisableProbe, damiao::build_refresh_frame(1), None, Some(ExemptTxClass::DisableProbe));
owner_tx_case!(damiao_owner_enable_handshake, |_| TxKind::Handshake, damiao::build_enable_frame(1), None, None);
owner_tx_case!(damiao_owner_mit_recovery_disable, |started_at| TxKind::MitRecoveryDisable { started_at }, damiao::build_disable_frame(1), None, None);
owner_tx_case!(damiao_owner_rx_recovery, |_| TxKind::Recovery, hold_frame(), None, None);
owner_tx_case!(damiao_owner_refresh, |_| TxKind::Refresh, damiao::build_refresh_frame(1), None, None);
owner_tx_case!(damiao_owner_mode_write, |_| TxKind::ModeWrite, damiao::build_set_control_mode_frame(1, damiao::CTRL_MODE_POS_VEL), None, None);
owner_tx_case!(damiao_owner_clear_fault, |_| TxKind::ClearFault, damiao::build_clear_faults_frame(1), None, None);
