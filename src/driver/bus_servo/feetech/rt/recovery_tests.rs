use std::sync::Arc;

use crate::transport::{DriverClock, MockClock, TransportError};

use super::*;

#[derive(Default)]
struct CountGoalTransport {
    clock: MockClock,
    goals: usize,
}

impl Transport for CountGoalTransport {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.clock.clone()))
    }

    fn supports_bounded_io(&self) -> bool {
        true
    }

    fn tx_outq_bytes(&self) -> Option<usize> {
        Some(0)
    }

    fn write_bounded_fenced(
        &mut self,
        packet: &[u8],
        _: Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        if !check() {
            return Err(BoundedIoError::Fenced);
        }
        if packet[4] == feetech::INST_SYNC_WRITE && packet[5] == feetech::REG_GOAL_POSITION {
            self.goals += 1;
        }
        Ok(())
    }

    fn try_read_nonblocking(&mut self, _: &mut [u8]) -> Result<usize, BoundedIoError> {
        Ok(0)
    }

    fn write(&mut self, _: &[u8]) -> Result<usize, TransportError> {
        panic!("expected bounded goal write");
    }

    fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
        panic!("expected bounded line read");
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        panic!("expected bounded line service");
    }
}

#[test]
fn deferred_feetech_preseed_rechecks_rest_and_native_telemetry_at_wire_egress() {
    for (moved, native_stale) in [(false, false), (true, false), (false, true)] {
        let wire = CountGoalTransport::default();
        let clock = wire.clock.clone();
        let mut driver = FeetechArmDriver::new(wire, vec![1]);
        driver.set_estop_gate(crate::rt_core::urgent::EstopGate::new(
            Arc::new(Default::default()),
            Arc::new(Default::default()),
        ));
        driver.config.calibrated = true;
        driver.tx_echo = Some(false);
        driver.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::new(Default::default()),
            has_resting_pose: true,
            arm_joints: [0; MAX_DOF],
            arm_joints_len: 1,
            rest_positions: [0.0; MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        driver.rt_set_mode(true);
        driver.rt.recovery_test_inhibit_mask = 1;
        clock.advance(Duration::from_millis(160));
        let start = clock.now();
        for (index, offset) in [0, 10, 20].into_iter().enumerate() {
            let time = start + Duration::from_millis(offset);
            driver.rest_pose_window[0].record_agree(
                time,
                index as u64 + 1,
                STOPPED_DISABLE_FEEDBACK_MAX_AGE,
                None,
            );
            if index != 0 {
                let len = driver.rt.sequence.attempt(time, 1).unwrap();
                driver.rt.sequence.record(0, &[0; 10][..usize::from(len)], time);
                driver.rt.sequence.finish();
            }
        }
        clock.advance(Duration::from_millis(20));
        driver.cached_states[0].temperature = 25.0;
        driver.last_feedback_instant[0] = Some(clock.now());
        driver.reported_enable[0] = Some(0);
        driver.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: clock.now() + Duration::from_millis(10),
            rx_remaining: 64,
            tx_remaining: 0,
        });
        let max_native_age = Duration::from_millis(90);
        if native_stale {
            driver.last_feedback_instant[0] = Some(start - Duration::from_millis(60));
            driver.set_release_schedule(Some(ReleaseSchedule {
                index: 0, scheduled_at: clock.now(), cutoff: clock.now() + Duration::from_millis(10),
            }));
            // A fresh position-only sample cannot renew native telemetry.
            driver.last_feedback_instant[0] = Some(clock.now());
            assert!(driver.fresh_joint_states_into(&[0], max_native_age, &mut [JointState::default()]));
        }
        let result = driver.begin_recovery_preseed(RecoveryPreseedAuthorization {
            inhibit_mask: 1,
            stop_generation: 0,
        });
        assert!(matches!(result, Some(Ok(TorqueProgress::Pending { .. }))), "{result:?}");
        driver.service_post_output().unwrap();
        assert_eq!(driver.transport().goals, 0);
        assert!(driver.rt.pending());
        driver.end_release();

        clock.advance(Duration::from_millis(20));
        driver.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: clock.now() + Duration::from_millis(10),
            rx_remaining: 64,
            tx_remaining: 3,
        });
        if native_stale {
            driver.set_release_schedule(Some(ReleaseSchedule {
                index: 1, scheduled_at: clock.now(), cutoff: clock.now() + Duration::from_millis(10),
            }));
            driver.last_feedback_instant[0] = Some(clock.now());
            assert!(driver.fresh_joint_positions_into(&[0], max_native_age, &mut [0.0]));
            assert!(!driver.fresh_joint_states_into(&[0], max_native_age, &mut [JointState::default()]));
        }
        if moved {
            driver.cached_states[0].position = 0.2;
            driver.last_feedback_instant[0] = Some(clock.now());
            driver.rest_pose_window[0].reset();
        }
        let result = driver.service_post_output();
        if moved || native_stale {
            assert!(matches!(result, Err(ArmDriverError::ProtocolStatic(RECOVERY_REST_REQUIRED))));
            assert_eq!(driver.transport().goals, 0);
            assert!(!driver.rt.pending());
        } else {
            result.unwrap();
            assert_eq!(driver.transport().goals, 1);
        }
        driver.end_release();
    }
}

#[test]
fn ordinary_hold_uses_latest_attributable_on_read() {
    let wire = CountGoalTransport::default();
    let clock = wire.clock.clone();
    let mut driver = FeetechArmDriver::new(wire, vec![1]);
    driver.set_estop_gate(crate::rt_core::urgent::EstopGate::new(
        Arc::new(Default::default()),
        Arc::new(Default::default()),
    ));
    driver.config.calibrated = true;
    driver.tx_echo = Some(false);
    driver.rt_set_mode(true);
    driver.torque_enable_commanded = true;
    clock.advance(Duration::from_millis(150));
    let start = clock.now();
    driver.rt.legacy_goal_proof[0] =
        LegacyGoalProof::AwaitingReadback { deadline: start + TORQUE_FRESH };

    for advance in [0, 80] {
        clock.advance(Duration::from_millis(advance));
        let now = clock.now();
        let len = driver.rt.sequence.attempt(now, 1).unwrap();
        driver.rt.sequence.record(0, &[1; 10][..usize::from(len)], now);
        driver.rt.sequence.finish();
        driver.rt_publish_torque();
    }
    assert_eq!(driver.rt.sequence.evidence(0).at, Some(start));
    clock.advance(Duration::from_millis(21));
    driver.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: clock.now() + Duration::from_millis(20),
        rx_remaining: 64,
        tx_remaining: 64,
    });
    assert!(driver.rt_pump(true).unwrap(), "fixture must drain RX before Hold");
    let report = driver.rt_output(1, &[JointTarget::position(0.0)], true).unwrap();
    assert!(report.sent_any, "Hold at 101 ms must use the On read from 80 ms: {report:?}");
    assert_eq!(driver.transport().goals, 1);
}
