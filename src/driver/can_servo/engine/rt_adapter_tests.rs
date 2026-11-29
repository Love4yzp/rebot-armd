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
