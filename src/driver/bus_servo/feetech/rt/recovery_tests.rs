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
        let mut env = RestPoseEnvelope::from_config(&crate::model::ArmConfig::default());
        env.has_resting_pose = true;
        env.policy_valid = true;
        env.arm_joints_len = 1;
        env.rest_positions.fill(0.0);
        env.position_tolerances.fill(0.05);
        env.max_velocities.fill(0.05);
        env.max_total_deviation = 0.05;
        driver.set_rest_envelope(env);
        driver.rt_set_mode(true);
        driver.rt.recovery_test_inhibit_mask = 1;
        clock.advance(Duration::from_millis(160));
        let start = clock.now();
        for index in 0..3 {
            if index != 0 {
                clock.advance(Duration::from_millis(10));
            }
            let time = clock.now();
            driver.control_release_id = index as u64 + 1;
            driver.apply_decoded_position_reply(
                1, 0, &[0, 8, 0, 0, 0, 0, 0, 25], time, Some(time),
            );
            if index != 0 {
                let len = driver.rt.sequence.attempt(time, 1).unwrap();
                driver.rt.sequence.record(0, &[0; 10][..usize::from(len)], time);
                driver.rt.sequence.finish();
            }
        }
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
            driver.apply_decoded_position_reply(
                1, 0, &[0x90, 0x08, 0, 0, 0, 0, 0, 25], clock.now(), Some(clock.now()),
            );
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

// These fixtures deliberately enter through the same eight-byte ancillary reply
// applicator used by the RX dispatcher.  Keeping the velocity/load bytes in the
// fixture is important: a position-only cache cannot prove recovery readiness.
#[test]
fn recovery_publication_uses_full_feedback_for_velocity_and_load_and_pending_window() {
    use crate::model::TorqueSampleSource;
    use crate::driver::StoppedDisableGate;
    use crate::model::ArmConfig;
    use crate::supervisor::{SupervisorInner, TorqueIntent};

    fn reply(position: u16, velocity: u16, load: u16) -> [u8; 8] {
        let [pl, ph] = position.to_le_bytes();
        let [vl, vh] = velocity.to_le_bytes();
        let [ll, lh] = load.to_le_bytes();
        [pl, ph, vl, vh, ll, lh, 0, 25]
    }

    fn publish_case(
        velocity: u16,
        load: u16,
        elbow_delta: f32,
        rounds: u64,
        uncorrelated_axes: &[usize],
    ) -> serde_json::Value {
        let config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
        let env = RestPoseEnvelope::from_config(&config);
        let wire = CountGoalTransport::default();
        let clock = wire.clock.clone();
        let mut driver = FeetechArmDriver::new(wire, (1..=6).collect());
        driver.config.calibrated = true;
        driver.tx_echo = Some(false);
        assert!(driver.rt_ext().is_some());
        driver.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::default(),
            has_resting_pose: true,
            arm_joints: env.arm_joints,
            arm_joints_len: env.arm_joints_len,
            rest_positions: env.rest_positions,
            rest_pose_tolerance_rad: 0.15,
        });
        driver.set_rest_envelope(env);

        // Form the real latch with an adverse status, then observe clean live status
        // and disarmed readback. The position, speed and load bytes enter the real decoder.
        let now = clock.now();
        driver.set_release_schedule(Some(ReleaseSchedule {
            index: 1, scheduled_at: now, cutoff: now + Duration::from_millis(10),
        }));
        let mut frame = super::super::line_types::RxFrame::empty(now);
        frame.id = 2;
        frame.error = 0x04;
        frame.req_started_at = Some(now);
        driver.rt_observe_negative(1, &frame, TorqueSampleSource::AuthorityRead);
        driver.set_release_schedule(None);
        driver.reported_enable.fill(Some(0));
        driver.last_enable_confirmed.fill(Some(now));
        for release in 1..=rounds {
            clock.advance(Duration::from_millis(20));
            let at = clock.now();
            driver.control_release_id = release;
            for axis in 0..6 {
                let pos = if axis < 5 { env.rest_positions[axis] } else { 0.0 };
                let pos = pos + if axis == 2 { elbow_delta } else { 0.0 };
                let calib = driver.config.joint_calib(axis);
                let raw = calib.checked_rad_to_steps_in_range(pos, (0, 4095)).unwrap();
                let (vel, load) = if axis == 1 { (velocity, load) } else { (0, 0) };
                let bytes = reply(raw, vel, load);
                let request = (!uncorrelated_axes.contains(&axis)).then_some(at);
                assert!(driver.apply_decoded_position_reply(axis as u8 + 1, 0, &bytes, at, request));
            }
        }
        let mut inner = SupervisorInner::new(config).with_driver(Box::new(driver));
        inner.is_torqued = false;
        inner.torque_intent = TorqueIntent::Off;
        inner.publish_at(0.1, 1, false);
        serde_json::to_value(inner.current_observation().position_inhibits.unwrap()).unwrap()
    }

    let a = publish_case(200, 0, 0.0, 3, &[]);
    let b = publish_case(0, 900, 0.0, 3, &[]);
    let c = publish_case(0, 0, 0.0, 3, &[]);
    let mixed = publish_case(200, 0, 0.3, 3, &[]);
    let pending = publish_case(0, 0, 0.0, 1, &[]);
    eprintln!("position_inhibits a={a}");
    eprintln!("position_inhibits b={b}");
    eprintln!("position_inhibits c={c}");
    eprintln!("position_inhibits mixed={mixed}");
    eprintln!("position_inhibits pending={pending}");
    assert_eq!(a["recovery_ready"], false);
    assert_eq!(a["not_ready_reason"], "settling");
    assert_eq!(a["settling_joint"], 1);
    assert_eq!(b["recovery_ready"], false);
    assert_eq!(b["not_ready_reason"], "off_rest");
    assert_eq!(b["off_rest_joint"], 1);
    assert_eq!(c["recovery_ready"], true);
    assert!(c.get("not_ready_reason").is_none());
    assert_eq!(mixed["not_ready_reason"], "off_rest");
    assert_eq!(mixed["off_rest_joint"], 2);
    assert!(mixed.get("settling_joint").is_none());
    assert_eq!(pending["not_ready_reason"], "evidence_pending");

    // The same moving joint is observed with or without a matching request.
    // The other joint has fresh decoded telemetry but no causal full sample.
    for uncorrelated_axes in [&[0, 1][..], &[0][..]] {
        let missing = publish_case(200, 0, 0.0, 3, uncorrelated_axes);
        assert_eq!(missing["recovery_ready"], false, "{missing}");
        assert_eq!(missing["not_ready_reason"], "evidence_pending", "{missing}");
        assert!(missing.get("settling_joint").is_none(), "{missing}");
    }
}

#[test]
fn position_poll_without_real_rx_invalidates_cached_reply_rx_instant() {
    use std::collections::HashSet;

    let wire = CountGoalTransport::default();
    let clock = wire.clock.clone();
    let mut driver = FeetechArmDriver::new(wire, vec![1]);
    driver.config.calibrated = true;
    driver.tx_echo = Some(false);

    // 1. Scheduled pose2 reply records real host rx_at = t1 (with earlier req_started_at = t0).
    let t0 = clock.now();
    clock.advance(Duration::from_millis(2));
    let t1 = clock.now();
    driver.rt_apply_pose2_reply(0, 0, 2048u16.to_le_bytes(), t1, Some(t0));
    assert_eq!(driver.feedback_receive_instants(), vec![Some(t1)]);
    let mut rx_out = Vec::with_capacity(1);
    driver.feedback_receive_instants_into(&mut rx_out);
    assert_eq!(rx_out, vec![Some(t1)]);
    assert_eq!(driver.feedback_seqs(), vec![1]);

    // 2. Position-poll decode without per-byte RX timestamps advances freshness + seq and MUST
    //    invalidate the cached RX instant (absent, never pairing the new sample with stale t1).
    clock.advance(Duration::from_millis(10));
    let t2 = clock.now();
    let mut params = [0u8; 8];
    params[0..2].copy_from_slice(&2100u16.to_le_bytes());
    params[7] = 25;
    let mut pkt = vec![0xFF, 0xFF, 1, 10, 0];
    pkt.extend_from_slice(&params);
    let checksum = !(pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b)));
    pkt.push(checksum);
    let expected: HashSet<u8> = [1].into_iter().collect();
    let mut replied = HashSet::new();
    driver.decode_position_frames_from(&mut pkt.clone(), None, &expected, &mut replied, t2, None);
    assert!(replied.contains(&1));
    assert_eq!(driver.feedback_seqs(), vec![2]);
    assert_eq!(driver.feedback_instants(), vec![Some(t2)]);
    assert_eq!(driver.feedback_receive_instants(), vec![None]);
    driver.feedback_receive_instants_into(&mut rx_out);
    assert_eq!(rx_out, vec![None]);

    let mut core = crate::rt_core::ArmCore::new(1);
    let mut sc = crate::rt_core::scratch::TickScratch::with_dof(1).fb;
    let mut bounds = Vec::with_capacity(1);
    core.poll_feedback(&mut bounds, 1, &driver, &mut sc);
    assert_eq!(core.feedback().rx_instants(), &[None]);
    assert_eq!(core.feedback().seqs(), &[2]);

    // 3. Position-poll decode WITH real per-byte RX timestamps refreshes the RX slot to t3 (not t1).
    clock.advance(Duration::from_millis(5));
    let t3 = clock.now();
    let mut rx_bytes = pkt;
    let mut rx_ts = vec![t3; rx_bytes.len()];
    replied.clear();
    driver.decode_position_frames_from(
        &mut rx_bytes,
        Some(&mut rx_ts),
        &expected,
        &mut replied,
        t2,
        None,
    );
    assert!(replied.contains(&1));
    assert_eq!(driver.feedback_seqs(), vec![3]);
    assert_eq!(driver.feedback_receive_instants(), vec![Some(t3)]);
    driver.feedback_receive_instants_into(&mut rx_out);
    assert_eq!(rx_out, vec![Some(t3)]);
}
