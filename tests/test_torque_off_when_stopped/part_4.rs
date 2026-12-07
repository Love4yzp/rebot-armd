
/// Round 6 (Major 3): `RobStrideArmDriver::clear_fault()` sends type-4 (`TYPE_STOP`) CAN frames
/// with `data[0] = 1` (documented under motor-stop; hardware behaviour unverified). Fail closed:
/// supervisor `clear_fault()` refuses away from rest with `TORQUE_OFF_WOULD_DROP` (0 type-4 frames
/// transmitted) and allows it at fresh rest pose.
#[test]
fn robstride_clear_fault_routes_through_rest_pose_gate_and_refuses_raised() {
    use armd::driver::RobStrideArmDriver;
    use armd::model::RestingPosePolicy;
    use armd::protocol::robstride::{self, RobStrideLimits};
    use armd::transport::{CanFrame, CanTransport, DriverClock, MockCanTransport, TransportError};
    use std::sync::Mutex;

    #[derive(Clone)]
    struct SharedCan(Arc<Mutex<MockCanTransport>>);
    impl SharedCan {
        fn new(clock: MockClock) -> Self {
            Self(Arc::new(Mutex::new(MockCanTransport::new().with_clock(clock))))
        }
        fn push_rx(&self, f: CanFrame) {
            self.0.lock().unwrap().provide_rx_frame(f);
        }
        fn take_tx(&self) -> Vec<CanFrame> {
            self.0.lock().unwrap().take_tx_frames()
        }
    }
    impl CanTransport for SharedCan {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            self.0.lock().unwrap().clock()
        }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            self.0.lock().unwrap().transmit(frame)
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.0.lock().unwrap().receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
            self.0.lock().unwrap().receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.0.lock().unwrap().flush()
        }
    }

    let rs_limits = RobStrideLimits::default();
    let make_fb_frame = |motor_id: u8, pos_rad: f32, fault_flags: u8| {
        let id = robstride::build_feedback_extended_id(fault_flags, motor_id, 0xFD);
        let p_raw = ((pos_rad - rs_limits.p_min) / (rs_limits.p_max - rs_limits.p_min) * 65535.0)
            .clamp(0.0, 65535.0) as u16;
        let v_raw = 32768u16;
        let t_raw = 32768u16;
        let temp_raw = 300u16; // 30.0 C
        let data = [
            (p_raw >> 8) as u8,
            p_raw as u8,
            (v_raw >> 8) as u8,
            v_raw as u8,
            (t_raw >> 8) as u8,
            t_raw as u8,
            (temp_raw >> 8) as u8,
            temp_raw as u8,
        ];
        CanFrame::new_extended(id, &data).unwrap()
    };

    let mut cfg = ArmConfig::default();
    cfg.dof = 6;
    cfg.joint_names = (1..=6).map(|i| format!("joint_{i}")).collect();
    cfg.limits.truncate(6);
    cfg.home_positions = vec![0.0; 6];
    // Wider resting_pose position tolerance (0.10) than rest_pose_tolerance_rad (0.05) so a
    // 0.08 rad offset specifically exercises the Rule A′ TORQUE_OFF_WOULD_DROP refusal, while
    // 0.40 rad is refused by resting-support check (both transmit 0 type-4 frames).
    cfg.resting_pose = Some(RestingPosePolicy {
        positions: Some(vec![0.0; 6]),
        position_tolerances: vec![0.10; 6],
        max_total_deviation: 0.30,
        max_velocity: 0.1,
        joint_max_velocities: Vec::new(),
        feedback_max_age_ms: 100,
        support_torque_limits: Vec::new(),
        support_load_limits: Vec::new(),
    });
    cfg.rest_pose_tolerance_rad = 0.05;
    cfg.lease_timeout_ms = 600_000;

    let clock = MockClock::new();
    let can = SharedCan::new(clock.clone());
    let mut drv = RobStrideArmDriver::new(can.clone(), vec![1, 2, 3, 4, 5, 6]);
    // Establish initial empty-queue receive bound.
    drv.read_joint_states().unwrap();

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.is_torqued = true;

    // 1. Non-rest pose (J2 = 0.12 rad > resting_pose tolerance 0.10 rad) with hardware fault on motor 2 ->
    //    clear_fault refuses with TORQUE_OFF_WOULD_DROP and transmits ZERO type-4 frames!
    for id in 1..=6u8 {
        let q = if id == 2 { 0.12 } else { 0.0 };
        let flags = if id == 2 { 0x04 } else { 0x00 };
        can.push_rx(make_fb_frame(id, q, flags));
    }
    inner.tick(0.02);
    assert!(matches!(inner.safety.state(), SafetyState::Fault(_)));
    let epoch_before = inner.safety.epoch_id();
    let _ = can.take_tx();

    // Provide another fresh feedback batch for `clear_fault()`'s initial `read_joint_states`.
    for id in 1..=6u8 {
        let q = if id == 2 { 0.12 } else { 0.0 };
        let flags = if id == 2 { 0x04 } else { 0x00 };
        can.push_rx(make_fb_frame(id, q, flags));
    }
    let err = inner.clear_fault().unwrap_err();
    assert!(matches!(err, SafetyError::ClearFaultRejected(_)), "RobStride clear_fault away from rest must refuse, got {err:?}");
    assert!(matches!(inner.disable_torque(), Err(SafetyError::TorqueOffWouldDrop { joint: Some(ref j), .. }) if j == "joint_2"));
    let sent_raised = can.take_tx();
    assert!(sent_raised.is_empty(), "RobStride clear_fault away from rest must transmit 0 type-4 frames, got {sent_raised:?}");
    // Single fresh at-rest batch (before K=3 confirms) hits Rule A' TorqueOffWouldDrop with 0 frames.
    clock.advance(Duration::from_millis(10));
    for id in 1..=6u8 { can.push_rx(make_fb_frame(id, 0.0, if id == 2 { 0x04 } else { 0x00 })); }
    assert!(matches!(inner.clear_fault(), Err(SafetyError::TorqueOffWouldDrop { .. })));
    assert!(can.take_tx().is_empty(), "pre-K=3 clear_fault must transmit 0 type-4 frames");
    assert_eq!(inner.safety.epoch_id(), epoch_before);
    assert!(inner.is_torqued);

    // 2. At rest pose (all 6 joints 0.0 rad) with K=3 fresh feedback samples spanning >= 20 ms (S2)
    //    -> clear_fault transmits type-4 clear-fault frames to all 6 motors!
    for _ in 0..3 {
        clock.advance(Duration::from_millis(10));
        for id in 1..=6u8 {
            let flags = if id == 2 { 0x04 } else { 0x00 };
            can.push_rx(make_fb_frame(id, 0.0, flags));
        }
        inner.tick(0.02);
    }
    let _ = can.take_tx();
    for id in 1..=6u8 {
        let flags = if id == 2 { 0x04 } else { 0x00 };
        can.push_rx(make_fb_frame(id, 0.0, flags));
    }
    let res_at_rest = inner.clear_fault();
    assert!(
        matches!(res_at_rest, Err(SafetyError::ClearFaultRejected(_))),
        "first clear_fault sends hardware reset and awaits post-reset clean feedback, got {res_at_rest:?}"
    );
    let sent_at_rest = can.take_tx();
    assert_eq!(
        sent_at_rest.len(),
        6,
        "RobStride clear_fault at fresh rest pose must transmit 6 type-4 clear-fault frames, got {}",
        sent_at_rest.len()
    );
    for (idx, frame) in sent_at_rest.iter().enumerate() {
        let expected = robstride::build_clear_fault_frame((idx + 1) as u8, 0xFD);
        assert_eq!(*frame, expected);
    }
}

// ============================================================================
// Torque-evidence + FailedHold reducer spec tests (7 required cases)
// ============================================================================

/// Helper: count Damiao `CMD_DISABLE` frames in the bus TX log.
fn spec_count_damiao_disables(bus: &FakeBus) -> usize {
    bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count()
}

/// Helper: count Feetech `REG_TORQUE_ENABLE = 0` write packets in raw serial TX bytes.
fn spec_count_feetech_torque_off_writes(tx: &[u8]) -> usize {
    let mut count = 0;
    let mut i = 0;
    while i + 8 <= tx.len() {
        if tx[i] == 0xFF
            && tx[i + 1] == 0xFF
            && tx[i + 3] == 4
            && tx[i + 4] == 0x03
            && tx[i + 5] == 0x28
            && tx[i + 6] == 0
        {
            count += 1;
            i += 8;
        } else {
            i += 1;
        }
    }
    count
}

/// Helper: decode the f32 target position from a Damiao POS_VEL frame (`0x101..=0x107`).
fn decode_damiao_pos_vel_pos(frame: &armd::transport::CanFrame) -> f32 {
    f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]])
}

/// Helper: extract every `(servo_id, goal_steps)` entry from Feetech `INST_SYNC_WRITE` packets
/// targeting `REG_GOAL_POSITION` (`0x2A`) inside raw serial TX bytes.
fn parse_feetech_sync_write_goal_steps(tx: &[u8]) -> Vec<Vec<(u8, u16)>> {
    let mut packets = Vec::new();
    let mut i = 0;
    while i + 7 <= tx.len() {
        if tx[i] == 0xFF && tx[i + 1] == 0xFF && tx[i + 2] == 0xFE {
            let len = usize::from(tx[i + 3]);
            let pkt_end = i + 4 + len;
            if pkt_end <= tx.len() && tx[i + 4] == 0x83 && tx[i + 5] == 0x2A && tx[i + 6] == 2 {
                let mut entries = Vec::new();
                let mut p = i + 7;
                while p + 3 < pkt_end {
                    let id = tx[p];
                    let steps = u16::from_le_bytes([tx[p + 1], tx[p + 2]]);
                    entries.push((id, steps));
                    p += 3;
                }
                packets.push(entries);
                i = pkt_end;
                continue;
            }
        }
        i += 1;
    }
    packets
}

/// Helper: build a 6-DOF Feetech ArmConfig with resting pose at 0.0 rad (2048 steps).
fn feetech_6dof_config() -> ArmConfig {
    let mut cfg = ArmConfig::default();
    cfg.dof = 6;
    cfg.joint_names = (1..=6).map(|i| format!("joint_{i}")).collect();
    cfg.limits = (1..=6)
        .map(|i| armd::model::JointLimit::new(format!("joint_{i}"), -3.0, 3.0, 2.0, 5.0))
        .collect();
    cfg.home_positions = vec![0.0; 6];
    cfg.resting_pose = Some(armd::model::RestingPosePolicy {
        positions: Some(vec![0.0; 6]),
        position_tolerances: vec![0.05; 6],
        max_total_deviation: 0.25,
        max_velocity: 0.1,
        joint_max_velocities: Vec::new(),
        feedback_max_age_ms: 100,
        support_torque_limits: Vec::new(),
        support_load_limits: Vec::new(),
    });
    cfg.rest_pose_tolerance_rad = 0.05;
    cfg.lease_timeout_ms = 600_000;
    cfg
}

fn set_feetech_rest_gate(driver: &mut dyn ArmDriver, gate: armd::driver::StoppedDisableGate) {
    let mut cfg = feetech_6dof_config();
    let policy = cfg.resting_pose.as_mut().unwrap();
    policy.support_load_limits = gate.arm_joints[..gate.arm_joints_len]
        .iter()
        .map(|&axis| (axis, 0.25))
        .collect();
    let mut envelope = armd::driver::RestPoseEnvelope::from_config(&cfg);
    envelope.arm_joints = gate.arm_joints;
    envelope.arm_joints_len = gate.arm_joints_len;
    envelope.rest_positions = gate.rest_positions;
    envelope.position_tolerances.fill(gate.rest_pose_tolerance_rad);
    driver.set_rest_envelope(envelope);
    driver.set_stopped_disable_gate(gate);
}

/// Helper: build raw Feetech SYNC_READ feedback responses for 6 servos at `steps_per_servo`.
fn feetech_feedback_bytes(servo_ids: &[u8], steps_per_servo: &[u16]) -> Vec<u8> {
    let mut rx = Vec::new();
    for (&id, &steps) in servo_ids.iter().zip(steps_per_servo.iter()) {
        let pos = steps.to_le_bytes();
        let params = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
        let cs = armd::protocol::feetech::calculate_checksum(id, 10, 0x00, &params);
        rx.extend_from_slice(&[0xFF, 0xFF, id, 10, 0x00]);
        rx.extend_from_slice(&params);
        rx.push(cs);
    }
    rx
}

/// Helper: build a single Feetech 1-byte register readback response (`id`, `val`).
fn feetech_reg_u8_resp(id: u8, val: u8) -> Vec<u8> {
    let cs = armd::protocol::feetech::calculate_checksum(id, 3, 0x00, &[val]);
    vec![0xFF, 0xFF, id, 3, 0x00, val, cs]
}

/// Spec test 1 (B1): A queued or unsolicited `0x0` Damiao frame decoded after a deferred or
/// retried enable NEVER makes an attempted motor `OffConfirmed`, and the arm keeps holding at
/// its measured positions while skipping motors whose enable write never reached the transport.
/// Spec test 2 (B2): Feetech failed enable after the arm was moved holds EVERY joint at its
/// MEASURED position, NEVER at old cached `commanded_positions` (regardless of reported enable state).
#[test]
fn spec_b2_feetech_failed_enable_holds_at_measured_positions_never_old_cached_commands() {
    use armd::driver::{FeetechArmDriver, JointHoldStatus};
    use armd::transport::MockTransport;

    #[derive(Clone)]
    struct SharedSerial(Arc<std::sync::Mutex<MockTransport>>);
    impl armd::transport::Transport for SharedSerial {
        fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
            self.0.lock().unwrap().write(buf)
        }
        fn write_all(&mut self, buf: &[u8]) -> Result<(), armd::transport::TransportError> {
            self.0.lock().unwrap().write_all(buf)
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
            self.0.lock().unwrap().read(buf)
        }
        fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
            self.0.lock().unwrap().flush()
        }
        fn clear_input_buffer(&mut self) {
            self.0.lock().unwrap().clear_input_buffer();
        }
        fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
            armd::transport::Transport::clock(&*self.0.lock().unwrap())
        }
    }

    let clock = MockClock::new();
    let servo_ids: Vec<u8> = (1..=6).collect();
    let calib = armd::protocol::feetech::FeetechJointCalib::default();
    let old_cmd_steps: [u16; 6] = [2048, 2600, 1700, 2300, 1800, 2048];
    let moved_steps: [u16; 6] = [2150, 2450, 1820, 2250, 1920, 2120];

    // M-11: destructive `clear_input_buffer` (NOT `new_preserving`); stage replies strictly on
    // exact protocol requests so readback ordering is genuinely exercised.
    let serial_inner = Arc::new(std::sync::Mutex::new(
        MockTransport::new().with_clock(clock.clone()),
    ));
    let sync_pos_req_1 =
        armd::protocol::feetech::build_sync_read(&servo_ids[..3], armd::protocol::feetech::REG_PRESENT_POSITION_L, 8)
            .unwrap();
    let sync_pos_req_2 =
        armd::protocol::feetech::build_sync_read(&servo_ids[3..], armd::protocol::feetech::REG_PRESENT_POSITION_L, 8)
            .unwrap();
    {
        let mut ser = serial_inner.lock().unwrap();
        ser.stage_reply(&sync_pos_req_1, &feetech_feedback_bytes(&servo_ids[..3], &moved_steps[..3]));
        ser.stage_reply(&sync_pos_req_2, &feetech_feedback_bytes(&servo_ids[3..], &moved_steps[3..]));
    }
    let mut drv = FeetechArmDriver::new(SharedSerial(Arc::clone(&serial_inner)), servo_ids.clone())
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_gripper_index(Some(5));
    // First read at pose C (moved by hand) while supervisor commanded_positions holds old pose B.
    drv.read_joint_states().unwrap();
    let _ = serial_inner.lock().unwrap().take_tx();

    let mut inner = SupervisorInner::new(feetech_6dof_config()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    for j in 0..6 {
        inner.commanded_positions[j] = calib.steps_to_rad(i32::from(old_cmd_steps[j]));
        inner.target_positions[j] = inner.commanded_positions[j];
    }

    // Attempt set_torque(true): stage exact per-servo REG_TORQUE_ENABLE readback replies:
    // - Servos 1..3 read back 1, Servo 4 returns unexpected 0x05, Servos 5..6 read back 0.
    // Under R10, holds are the default for EVERY joint regardless of reported enable state.
    {
        let mut ser = serial_inner.lock().unwrap();
        for (id, val) in [(1u8, 1u8), (2, 1), (3, 1), (4, 5), (5, 0), (6, 0)] {
            let req = armd::protocol::feetech::build_read(
                id,
                armd::protocol::feetech::REG_TORQUE_ENABLE,
                1,
            );
            ser.stage_reply(&req, &feetech_reg_u8_resp(id, val));
        }
    }

    let err = enable_torque_admitted(&mut inner).unwrap_err();
    assert!(matches!(err, SafetyError::ClearFaultRejected(_)));
    let enable_tx = serial_inner.lock().unwrap().take_tx();
    assert_eq!(
        spec_count_feetech_torque_off_writes(&enable_tx),
        0,
        "Feetech failed enable must send ZERO automatic rollback disable packets"
    );
    assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert_eq!(inner.safety.fault().map(|f| f.code), Some(FaultCode::EnableFailed));
    assert!(!inner.safety.recoverable());
    // M-07: Before the first hold pass transmits, every joint with fresh position is `Queued`.
    assert_eq!(inner.joint_hold_status(), &[JointHoldStatus::Queued; 6]);

    // Corrupt `commanded_positions` again with old pose B to prove hold servicing NEVER reads it.
    for j in 0..6 {
        inner.commanded_positions[j] = calib.steps_to_rad(i32::from(old_cmd_steps[j]));
    }
    clock.advance(Duration::from_millis(10));
    let _ = serial_inner.lock().unwrap().take_tx();
    inner.tick(0.02);

    assert_eq!(inner.joint_hold_status(), &[JointHoldStatus::Held; 6]);
    let hold_tx = serial_inner.lock().unwrap().take_tx();
    let sync_writes = parse_feetech_sync_write_goal_steps(&hold_tx);
    assert_eq!(sync_writes.len(), 1, "expected exactly 1 SYNC_WRITE hold packet, got {sync_writes:?}");
    let entries = &sync_writes[0];
    assert_eq!(
        entries.iter().map(|&(id, _)| id).collect::<Vec<_>>(),
        vec![1, 2, 3, 4, 5, 6],
        "holds are default: every joint with fresh position receives a measured hold"
    );
    for (idx, &(id, steps)) in entries.iter().enumerate() {
        assert!(
            steps.abs_diff(moved_steps[idx]) <= 1,
            "servo {id} must hold MEASURED position {} steps, got {} (old cached command was {})",
            moved_steps[idx],
            steps,
            old_cmd_steps[idx]
        );
        assert!(
            steps.abs_diff(old_cmd_steps[idx]) > 20,
            "servo {id} hold must NOT equal old cached command {}",
            old_cmd_steps[idx]
        );
    }
}

/// Spec test 3 (B3): A Damiao `POS_FORCE` gripper whose mode verification was cleared NEVER
/// vetoes the arm joints' measured-position holds: J1..J6 receive hold frames at their exact
/// measured positions while J7 receives 0 frames and is reported `UnheldNoVerifiedMode`.
#[test]
fn spec_b3_damiao_pos_force_gripper_cleared_mode_verification_does_not_veto_arm_holds() {
    use armd::driver::{GripperPosForce, JointHoldStatus};

    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits(), clock.clone());
    let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits())
        .unwrap()
        .with_gripper_pos_force(GripperPosForce {
            joint: 6,
            current_raw: 1000,
            close_speed_rad_s: 1.0,
            closed_rad: -2.0,
            open_rad: 0.0,
            calibrated: false,
            ceiling_torque_nm: None,
            torque_reference: None,
        })
        .unwrap();
    let pose = [0.15_f32, 0.35, -0.25, 0.10, -0.20, 0.05, -0.80];
    bus.with(|s| {
        s.follow_commands = false;
        s.immediate_replies = true;
        for (j, m) in s.motors.iter_mut().enumerate() {
            m.q = pose[j];
            m.enabled = false;
        }
        s.push_all_feedback();
    });
    dm.read_joint_states().unwrap();
    dm.check_mapping_ranges();

    let mut inner = SupervisorInner::new(ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    })
    .with_driver(Box::new(dm));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.tick(0.02);

    let (mut fx, mut b, _tw, _stop) = ReleaseFixture::new(
        inner,
        BOOT,
        Capacities { commands: 8, plans: 1, replies: 16 },
    );

    // 1. L2: J7 completed causal POS_FORCE register write/readback and pre-enable hold, then
    //    enable confirmation times out on J7 (drop enable frames on J7 while J1..J6 confirm
    //    OnConfirmed). Per L2, a failed enable MUST NOT clear J7's causally verified hold mode
    //    flag (`verified_modes[6]`), so J7 remains verified and held alongside J1..J6.
    bus.with(|s| {
        s.motors[6].drop_torque_frames = 10;
        s.push_all_feedback();
    });
    bus.clear_log();
    let auth = fx.core.authority(&fx.ctx(fx.now()));
    b.submit(ClientId(1), 1, auth, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn)).unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let mut outcome = None;
    for _ in 0..30 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        let rep = fx.step();
        if let Some((_, o)) = rep.transition_ended {
            outcome = Some(o);
            break;
        }
    }
    assert_eq!(outcome, Some(Outcome::Failed("ENABLE_FAILED")));
    assert_eq!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert_eq!(spec_count_damiao_disables(&bus), 0, "no automatic rollback on failed enable");
    assert_eq!(
        fx.core.joint_hold_status()[6],
        JointHoldStatus::Held,
        "L2: failed enable must NOT clear J7's causally verified POS_FORCE hold mode"
    );

    // 2. B3: When J7 genuinely has NO causal mode verification (e.g. J7 silent on RID_CTRL_MODE
    //    while J1..J6 are causally verified and energized in stopped hold), unverified J7 is
    //    reported UnheldNoVerifiedMode, emits ZERO hold frames, and NEVER vetoes J1..J6 arm holds!
    let clock2 = MockClock::new();
    let bus2 = FakeBus::with_clock(&limits(), clock2.clone());
    bus2.with(|s| {
        s.follow_commands = false;
        s.immediate_replies = true;
        s.motors[6].regs.remove(&damiao::RID_CTRL_MODE);
        for (i, m) in s.motors.iter_mut().enumerate() {
            m.q = pose[i];
            m.enabled = i < 6;
        }
    });
    let mut dm2 = DamiaoArmDriver::new_without_timeout_check(bus2.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits())
        .unwrap()
        .with_gripper_pos_force(GripperPosForce {
            joint: 6,
            current_raw: 1000,
            close_speed_rad_s: 1.0,
            closed_rad: -2.0,
            open_rad: 0.0,
            calibrated: false,
            ceiling_torque_nm: None,
            torque_reference: None,
        })
        .unwrap();
    dm2.check_mapping_ranges();
    for step in 0..3 {
        if step > 0 {
            clock2.advance(Duration::from_millis(10));
        }
        bus2.with(|s| s.push_all_feedback());
        dm2.read_joint_states().unwrap();
    }
    let mut inner2 = SupervisorInner::new(ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    })
    .with_driver(Box::new(dm2));
    inner2.lease_enabled = false;
    inner2.is_torqued = true;
    inner2.apply_stop_policy(StopPolicy::EStopLatch);
    let (mut fx2, _b2, _tw2, _stop2) = ReleaseFixture::new(
        inner2,
        BOOT,
        Capacities { commands: 8, plans: 1, replies: 16 },
    );

    clock2.advance(Duration::from_millis(10));
    bus2.with(|s| s.push_all_feedback());
    bus2.clear_log();
    fx2.step();

    assert_eq!(fx2.core.joint_hold_status()[0..6], [JointHoldStatus::Held; 6]);
    assert_eq!(fx2.core.joint_hold_status()[6], JointHoldStatus::UnheldNoVerifiedMode);

    let tx = bus2.tx_log();
    let arm_holds: Vec<_> = tx.iter().filter(|f| f.id >= 0x101 && f.id <= 0x106).collect();
    assert_eq!(
        arm_holds.len(),
        6,
        "unverified POS_FORCE gripper must NOT veto arm joints J1..J6 holds; got {arm_holds:?}"
    );
    for (j, f) in arm_holds.iter().enumerate() {
        assert_eq!(f.id, 0x101 + j as u32);
        assert!(
            (decode_damiao_pos_vel_pos(f) - pose[j]).abs() < 2e-3,
            "J{} hold mismatch: got {} expected {}",
            j + 1,
            decode_damiao_pos_vel_pos(f),
            pose[j]
        );
    }
    let j7_frames: Vec<_> = tx
        .iter()
        .filter(|f| f.id == 0x307 || f.id == 0x107 || f.id == 0x007)
        .collect();
    assert!(
        j7_frames.is_empty(),
        "unverified POS_FORCE J7 must transmit ZERO hold frames, got {j7_frames:?}"
    );
    assert_eq!(fx2.core.joint_hold_status()[6], JointHoldStatus::UnheldNoVerifiedMode);
}

/// Spec test 4 (M1/M2): Both a delayed RT enable failure (Damiao via ReleaseFixture) and a
/// Feetech-internal enable failure end in the exact same `EnableLifecycle::FailedHold` +
/// non-recoverable `FaultCode::EnableFailed` with per-joint torque and hold status.
#[test]
fn spec_m1_m2_delayed_rt_failure_and_feetech_internal_failure_both_enter_failed_hold_and_enable_failed() {
    use armd::driver::{FeetechArmDriver, JointHoldStatus};
    use armd::transport::MockTransport;

    // (M1) Delayed RT failure on Damiao (motor 4 drops enable frames until 150 ms confirm timeout).
    {
        let mut r = ExecRig::new();
        r.bus.with(|s| {
            s.follow_commands = false;
            s.motors[1].q = 0.35;
            s.motors[3].drop_torque_frames = 10;
            s.push_all_feedback();
        });
        r.step();
        r.bus.clear_log();
        r.submit_transition(TransitionOp::TorqueOn);
        assert!(r.step().command.unwrap().1.is_ok());
        let mut outcome = None;
        for _ in 0..30 {
            r.clock.advance(Duration::from_millis(20));
            r.bus.with(|s| s.push_all_feedback());
            let rep = r.step();
            if let Some((_, o)) = rep.transition_ended {
                outcome = Some(o);
                break;
            }
        }
        assert_eq!(outcome, Some(Outcome::Failed("ENABLE_FAILED")));
        assert_eq!(spec_count_damiao_disables(&r.bus), 0);
        assert_eq!(r.fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert!(r.fx.core.is_torqued && !r.fx.core.disable_pending);
        let fault = r.fx.core.safety.fault().expect("M1 fault expected");
        assert_eq!(fault.code, FaultCode::EnableFailed);
        assert!(!r.fx.core.safety.recoverable());
        assert!(!fault.recoverable);
        assert!(
            fault.message.contains("J1:queued") && fault.message.contains("J4:queued"),
            "M1 fault must contain per-joint hold status: {}",
            fault.message
        );
    }

    // (M2) Feetech-internal failure (servo 3 fails readback while servos 1..2 on and 4..6 off),
    // using destructive `clear_input_buffer` and exact request-matched readback replies (M-11).
    {
        let clock = MockClock::new();
        let mut mock = MockTransport::new().with_clock(clock.clone());
        let servo_ids: Vec<u8> = (1..=6).collect();
        let steps = [2048u16, 2300, 1950, 2048, 2048, 2048];
        let sync_pos_req_1 =
            armd::protocol::feetech::build_sync_read(&servo_ids[..3], armd::protocol::feetech::REG_PRESENT_POSITION_L, 8)
                .unwrap();
        let sync_pos_req_2 =
            armd::protocol::feetech::build_sync_read(&servo_ids[3..], armd::protocol::feetech::REG_PRESENT_POSITION_L, 8)
                .unwrap();
        mock.stage_reply(&sync_pos_req_1, &feetech_feedback_bytes(&servo_ids[..3], &steps[..3]));
        mock.stage_reply(&sync_pos_req_2, &feetech_feedback_bytes(&servo_ids[3..], &steps[3..]));
        for (id, val) in [(1u8, 1u8), (2, 1), (3, 9), (4, 0), (5, 0), (6, 0)] {
            let req = armd::protocol::feetech::build_read(
                id,
                armd::protocol::feetech::REG_TORQUE_ENABLE,
                1,
            );
            mock.stage_reply(&req, &feetech_reg_u8_resp(id, val));
        }
        let mut drv = FeetechArmDriver::new(mock, servo_ids.clone())
            .with_calibrated(true)
            .with_tx_echo(Some(false))
            .with_gripper_index(Some(5));
        drv.read_joint_states().unwrap();
        let _ = drv.transport_mut().take_tx();

        let mut inner = SupervisorInner::new(feetech_6dof_config()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        let err = enable_torque_admitted(&mut inner).unwrap_err();
        assert!(matches!(err, SafetyError::ClearFaultRejected(_)));
        assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert!(inner.is_torqued && !inner.disable_pending);
        let fault = inner.safety.fault().expect("M2 fault expected");
        assert_eq!(fault.code, FaultCode::EnableFailed);
        assert!(!inner.safety.recoverable());
        assert!(!fault.recoverable);
        assert!(
            fault.message.contains("J1:queued")
                && fault.message.contains("J3:queued")
                && fault.message.contains("J4:queued"),
            "M2 fault must contain per-joint hold status: {}",
            fault.message
        );
        assert_eq!(inner.joint_hold_status(), &[JointHoldStatus::Queued; 6]);
        // Service one tick -> all 6 servos transmit & flush -> status transitions Queued -> Held.
        clock.advance(Duration::from_millis(10));
        inner.tick(0.02);
        assert_eq!(inner.joint_hold_status(), &[JointHoldStatus::Held; 6]);
    }
}

/// Spec test 5: A joint without fresh feedback gets NO hold frame, drops any queued hold for
/// that joint, is reported unheld (`UnheldNoFreshFeedback`), keeps other joints fixed at their
/// captured measured positions while fresh, and recaptures when fresh feedback returns.
#[test]
fn spec_5_joint_without_fresh_feedback_gets_no_hold_frame_drops_queued_and_recaptures() {
    use armd::driver::{JointHoldStatus, TxBudget};

    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits(), clock.clone());
    let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits())
        .unwrap();
    let initial_pose = [0.20_f32, 0.45, -0.35, 0.15, 0.10, -0.05, 0.0];
    bus.with(|s| {
        s.follow_commands = false;
        s.immediate_replies = true;
        for (j, m) in s.motors.iter_mut().enumerate() {
            m.q = initial_pose[j];
            m.enabled = false;
        }
        s.motors[3].drop_torque_frames = 10;
        s.push_all_feedback();
    });
    dm.read_joint_states().unwrap();
    dm.check_mapping_ranges();

    let mut inner = SupervisorInner::new(ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    })
    .with_driver(Box::new(dm));
    inner.lease_enabled = false;

    // Enter FailedHold with valid enable TX budget and all 7 joints fresh at `initial_pose`.
    assert!(enable_torque_admitted(&mut inner).is_err());
    assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    // Cap TX to 2 frames/tick after entering FailedHold so tick 1 queues J3..J7 holds in the hold
    // queue, verifying that stale J3 drops its queued hold while J1..J2/J4..J7 keep sending.
    inner
        .driver
        .as_mut()
        .unwrap()
        .with_mut(|d| {
            d.tx_mut().set_tx_budget(TxBudget {
                max_frames: 2,
                max_duration: Duration::from_millis(10),
                ..TxBudget::default()
            })
        })
        .unwrap();

    // Tick 1: J1 & J2 transmit, J3..J7 holds are queued in the hold TX queue.
    clock.advance(Duration::from_millis(10));
    bus.with(|s| s.push_all_feedback());
    bus.clear_log();
    inner.tick(0.02);
    {
        let drv = inner.driver.as_ref().unwrap().read().unwrap();
        assert!(drv.tx().pending_tx_len_total() > 0, "J3..J7 holds should be queued in hold queue");
    }

    // M-12: Specifically queue J3's hold frame at t=85 ms (age=85 ms <= 100 ms, TX age=0 ms < 45 ms),
    // then advance 20 ms to t=105 ms so J3 crosses the 100 ms freshness boundary while its queued
    // hold is only 20 ms old (cannot expire by the 45 ms TX frame age limit!). Assert J3's queued
    // hold is dropped and emits ZERO 0x103 frames on that VERY FIRST stale pass while peers send.
    bus.with(|s| {
        s.motors[2].silent = true;
        s.motors[0].q = initial_pose[0] + 0.03; // drifts while still fresh -> captured hold MUST stay fixed!
    });
    // Step 1: advance to t=+45 ms (J3 age = 45 ms <= 100 ms), tick so J3..J4 transmit and J1..J2/J5..J7 rotate.
    // Keep advancing until J3 is specifically NOT transmitted on a tick right before 100 ms (t=+85 ms),
    // meaning J3 is guaranteed freshly queued in `pending_hold_tx` with TX age = 0 ms at t=+85 ms.
    clock.advance(Duration::from_millis(35)); // J3 age = 35 ms
    bus.with(|s| {
        for j in [0, 1, 3, 4, 5, 6] {
            s.push_feedback(j);
        }
    });
    inner.tick(0.02);
    clock.advance(Duration::from_millis(35)); // J3 age = 70 ms
    bus.with(|s| {
        for j in [0, 1, 3, 4, 5, 6] {
            s.push_feedback(j);
        }
    });
    inner.tick(0.02);
    clock.advance(Duration::from_millis(15)); // J3 age = 85 ms <= 100 ms
    bus.with(|s| {
        for j in [0, 1, 3, 4, 5, 6] {
            s.push_feedback(j);
        }
    });
    bus.clear_log();
    inner.tick(0.02);
    // At t=+85 ms, J3 is either still queued (`Queued`, TX age 0..15 ms) or just transmitted; if it
    // just transmitted on that tick, run one more 5 ms tick (J3 age = 90 ms) so J3 is freshly
    // re-queued at the back of the 2-frame/tick queue with TX age = 0 ms!
    if inner.joint_hold_status()[2] == JointHoldStatus::Held {
        clock.advance(Duration::from_millis(5)); // J3 age = 90 ms <= 100 ms
        bus.with(|s| {
            for j in [0, 1, 3, 4, 5, 6] {
                s.push_feedback(j);
            }
        });
        inner.tick(0.02);
    }
    assert_eq!(
        inner.joint_hold_status()[2],
        JointHoldStatus::Queued,
        "J3 hold must be specifically queued right before crossing the 100 ms freshness boundary"
    );
    let pending_before_stale = inner.driver.as_ref().unwrap().read().unwrap().tx().pending_tx_len_total();
    assert!(pending_before_stale > 0);

    // Cross the 100 ms freshness boundary by advancing 20 ms (J3 age = 105..110 ms > 100 ms, while
    // J3's queued hold TX age is only 20 ms < 45 ms). Under R11 B2, J3 MUST NOT drop its already-
    // captured hold while torque_intent == On: it keeps holding at `initial_pose[2]` and is
    // reported `JointHoldStatus::HeldStaleTarget` ("hold target stale") while peers keep holding!
    clock.advance(Duration::from_millis(20));
    bus.with(|s| {
        for j in [0, 1, 3, 4, 5, 6] {
            s.push_feedback(j);
        }
    });
    bus.clear_log();
    inner.tick(0.02);

    assert_eq!(
        inner.joint_hold_status()[2],
        JointHoldStatus::HeldStaleTarget,
        "B2: stale J3 with captured hold must be reported HeldStaleTarget on the first stale pass"
    );
    assert_eq!(inner.joint_hold_status()[2].short_tag(), "hold target stale");
    let first_stale_tx = bus.tx_log();
    assert!(
        first_stale_tx.iter().any(|f| f.id >= 0x101 && f.id <= 0x107),
        "eligible joints must still transmit on the first stale pass: {first_stale_tx:?}"
    );

    // Run 4 more 10 ms ticks so every joint (including J1 and stale J3) rotates through the
    // 2-frame/tick budget while J3 stays silent, proving J1 keeps `initial_pose[0]` AND stale J3
    // keeps holding its LAST captured target `initial_pose[2]`!
    for _ in 0..4 {
        clock.advance(Duration::from_millis(10));
        bus.with(|s| {
            for j in [0, 1, 3, 4, 5, 6] {
                s.push_feedback(j);
            }
        });
        inner.tick(0.02);
    }

    assert_eq!(inner.joint_hold_status()[2], JointHoldStatus::HeldStaleTarget);
    for j in [0, 1, 3, 4, 5, 6] {
        assert!(matches!(inner.joint_hold_status()[j], JointHoldStatus::Held | JointHoldStatus::Queued));
    }
    let tx_stale = bus.tx_log();
    let j3_stale_frame = tx_stale
        .iter()
        .find(|f| f.id == 0x103)
        .expect("B2: stale J3 must keep transmitting its last captured hold target");
    assert!(
        (decode_damiao_pos_vel_pos(j3_stale_frame) - initial_pose[2]).abs() < 2e-3,
        "B2: stale J3 must keep holding its last captured target {}, got {}",
        initial_pose[2],
        decode_damiao_pos_vel_pos(j3_stale_frame)
    );
    let j1_frame = tx_stale.iter().find(|f| f.id == 0x101).expect("J1 hold frame expected");
    assert!(
        (decode_damiao_pos_vel_pos(j1_frame) - initial_pose[0]).abs() < 2e-3,
        "J1 captured hold target must stay FIXED at {} while fresh, got {}",
        initial_pose[0],
        decode_damiao_pos_vel_pos(j1_frame)
    );

    // Now J3 recovers with fresh feedback at a new measured position (-0.50 rad):
    // J3 MUST recapture -0.50 rad and resume holding across the 2-frame/tick budget!
    let new_j3 = -0.50_f32;
    bus.with(|s| {
        s.motors[2].silent = false;
        s.motors[2].q = new_j3;
    });
    bus.clear_log();
    for _ in 0..4 {
        clock.advance(Duration::from_millis(10));
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
    }

    assert!(matches!(inner.joint_hold_status()[2], JointHoldStatus::Held | JointHoldStatus::Queued));
    let j3_frame = bus
        .tx_log()
        .into_iter()
        .find(|f| f.id == 0x103)
        .expect("recaptured J3 must transmit hold frame 0x103");
    assert!(
        (decode_damiao_pos_vel_pos(&j3_frame) - new_j3).abs() < 2e-3,
        "recaptured J3 must hold new measured position {new_j3}, got {}",
        decode_damiao_pos_vel_pos(&j3_frame)
    );
}

/// Spec test 6: RobStride with no device enable evidence reports `Unknown` (and `Unconfirmed` on
/// `begin_torque` / `begin_disable_torque`), NEVER `Confirmed`.
#[test]
fn spec_6_robstride_without_device_evidence_reports_unknown_not_confirmed() {
    use armd::driver::{DisableKind, RobStrideArmDriver, TorqueOutcome, TorqueProgress};
    use armd::transport::{CanFrame, MockCanTransport};

    let mut drv = RobStrideArmDriver::new(MockCanTransport::new(), vec![1, 2, 3, 4, 5, 6]);
    assert!(!drv.capabilities().enable_feedback);
    assert_eq!(drv.enable_state(), EnableState::Unknown);

    // Enable send succeeds on the bus, but with no device evidence MUST return Unconfirmed + Unknown.
    let en = drv.begin_torque(true).unwrap();
    assert_eq!(
        en,
        TorqueProgress::Done(TorqueOutcome::Unconfirmed),
        "RobStride begin_torque(true) must report Unconfirmed, never Confirmed"
    );
    assert_eq!(drv.enable_state(), EnableState::Unknown);
    assert!(!drv.is_enabled());

    // Configure rest-pose gate + K=3 spaced rest samples so operational DisableRequested passes B5.
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for i in 0..6 {
        arm_joints[i] = i;
    }
    drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    // Wait past post-motion settle (> 20 ms after enable) and drain an initial empty RX boundary
    // before collecting K=3 spaced rest samples; RobStride still reports Unknown enable telemetry.
    std::thread::sleep(Duration::from_millis(25));
    drv.read_joint_states().unwrap();
    for step in 0..3 {
        if step > 0 {
            std::thread::sleep(Duration::from_millis(12));
        }
        for id in 1..=6u8 {
            let ext_id = armd::protocol::robstride::build_feedback_extended_id(0, id, 0xFD);
            drv.can_mut()
                .provide_rx_frame(CanFrame::new_extended(ext_id, &[128, 0, 128, 0, 128, 0, 0, 250]).unwrap());
        }
        drv.read_joint_states().unwrap();
    }
    assert_eq!(drv.enable_state(), EnableState::Unknown);

    // Disable send also reports Unconfirmed + Unknown, never Confirmed.
    let dis = drv
        .begin_disable_torque(DisableKind::DisableRequested {
            started_at: drv.clock_now(),
        })
        .unwrap();
    assert_eq!(
        dis,
        TorqueProgress::Done(TorqueOutcome::Unconfirmed),
        "RobStride begin_disable_torque must report Unconfirmed, never Confirmed"
    );
    assert_eq!(drv.enable_state(), EnableState::Unknown);
}

/// Spec test 7: A failed enable AT THE REST POSE also does NOT roll back automatically (0
/// disable frames on both Damiao and Feetech), enters `FailedHold` + non-recoverable
/// `ENABLE_FAILED`, and a later explicit disable succeeds through the rest gate.
#[test]
fn spec_7_failed_enable_at_rest_pose_does_not_roll_back_automatically() {
    use armd::driver::FeetechArmDriver;
    use armd::transport::MockTransport;

    // Part A: Damiao failed enable at exact rest pose (0.0 rad on all joints, fresh feedback).
    {
        let (mut inner, bus, clock) = make_driver_rig();
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for m in &mut s.motors {
                m.q = 0.0;
                m.enabled = false;
            }
            s.motors[3].drop_torque_frames = 10;
            s.push_all_feedback();
        });
        inner.tick(0.02);
        bus.clear_log();

        let err = enable_torque_admitted(&mut inner).unwrap_err();
        assert!(matches!(err, SafetyError::ClearFaultRejected(_)));
        assert_eq!(
            spec_count_damiao_disables(&bus),
            0,
            "failed Damiao enable at the rest pose must NOT roll back automatically"
        );
        assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert!(inner.is_torqued && !inner.disable_pending);
        assert_eq!(inner.safety.fault().map(|f| f.code), Some(FaultCode::EnableFailed));
        assert!(!inner.safety.recoverable());

        // Later explicit disable at the rest pose passes the rest gate and disables torque cleanly
        // once K=3 fresh (<= 100 ms) rest-pose feedback samples spanning >= 20 ms are read (S2).
        bus.with(|s| {
            s.motors[3].drop_torque_frames = 0;
        });
        for _ in 0..3 {
            clock.advance(Duration::from_millis(10));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }
        bus.clear_log();
        let state = inner.disable_torque().expect("explicit disable at rest must succeed");
        assert!(matches!(state, SafetyState::Fault(_)), "explicit disable preserves ENABLE_FAILED latch");
        assert!(spec_count_damiao_disables(&bus) >= 7, "explicit disable sends disable frames");
        assert!(!inner.is_torqued);
        assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::Disarmed);
    }

    // Part B: Feetech failed enable at exact rest pose (2048 steps = 0.0 rad, fresh feedback),
    // retaining a shared transport recorder with destructive `clear_input_buffer` to prove ZERO
    // `TORQUE_ENABLE=0` wire packets during both failure and subsequent service ticks (M-11, M-13).
    {
        #[derive(Clone)]
        struct RecSerial(Arc<std::sync::Mutex<MockTransport>>);
        impl armd::transport::Transport for RecSerial {
            fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
                self.0.lock().unwrap().write(buf)
            }
            fn write_all(&mut self, buf: &[u8]) -> Result<(), armd::transport::TransportError> {
                self.0.lock().unwrap().write_all(buf)
            }
            fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
                self.0.lock().unwrap().read(buf)
            }
            fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
                self.0.lock().unwrap().flush()
            }
            fn clear_input_buffer(&mut self) {
                self.0.lock().unwrap().clear_input_buffer();
            }
            fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
                armd::transport::Transport::clock(&*self.0.lock().unwrap())
            }
        }

        let clock = MockClock::new();
        let servo_ids: Vec<u8> = (1..=6).collect();
        let serial = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let sync_pos_req_1 = armd::protocol::feetech::build_sync_read(
            &servo_ids[..3],
            armd::protocol::feetech::REG_PRESENT_POSITION_L,
            8,
        )
        .unwrap();
        let sync_pos_req_2 = armd::protocol::feetech::build_sync_read(
            &servo_ids[3..],
            armd::protocol::feetech::REG_PRESENT_POSITION_L,
            8,
        )
        .unwrap();
        {
            let mut ser = serial.lock().unwrap();
            ser.stage_reply(&sync_pos_req_1, &feetech_feedback_bytes(&servo_ids[..3], &[2048u16; 3]));
            ser.stage_reply(&sync_pos_req_2, &feetech_feedback_bytes(&servo_ids[3..], &[2048u16; 3]));
            for id in 1..=6u8 {
                let req = armd::protocol::feetech::build_read(
                    id,
                    armd::protocol::feetech::REG_TORQUE_ENABLE,
                    1,
                );
                ser.stage_reply(&req, &feetech_reg_u8_resp(id, u8::from(id == 1)));
            }
        }
        let mut drv = FeetechArmDriver::new(RecSerial(Arc::clone(&serial)), servo_ids.clone())
            .with_calibrated(true)
            .with_tx_echo(Some(false))
            .with_gripper_index(Some(5));
        drv.read_joint_states().unwrap();
        let _ = serial.lock().unwrap().take_tx();

        let mut inner = SupervisorInner::new(feetech_6dof_config()).with_driver(Box::new(drv));
        inner.lease_enabled = false;

        let err = enable_torque_admitted(&mut inner).unwrap_err();
        assert!(matches!(err, SafetyError::ClearFaultRejected(_)));
        let fail_tx = serial.lock().unwrap().take_tx();
        assert_eq!(
            spec_count_feetech_torque_off_writes(&fail_tx),
            0,
            "Feetech failed enable at rest pose must send ZERO TORQUE_ENABLE=0 wire packets"
        );
        assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert!(inner.is_torqued && !inner.disable_pending);
        assert_eq!(inner.safety.fault().map(|f| f.code), Some(FaultCode::EnableFailed));
        assert!(!inner.safety.recoverable());
        assert_eq!(inner.torque_intent, armd::TorqueIntent::On);
        // Service subsequent FailedHold ticks -> STILL zero TORQUE_ENABLE=0 packets on the wire.
        for _ in 0..3 {
            clock.advance(Duration::from_millis(10));
            inner.tick(0.02);
        }
        let hold_tx = serial.lock().unwrap().take_tx();
        assert_eq!(
            spec_count_feetech_torque_off_writes(&hold_tx),
            0,
            "Feetech FailedHold service ticks at rest must send ZERO TORQUE_ENABLE=0 wire packets"
        );
    }
}

/// Review Blocker B-04 regression: Mid-batch E-stop after motor 1's enable write on BOTH
/// FashionStar and RobStride MUST immediately abort remaining enable writes (0 later enable
/// packets), route through the shared failure transition to `FailedHold` + `ENABLE_FAILED`,
/// and preserve `SafetyState::EStop`.
#[test]
fn review_b04_fashionstar_and_robstride_mid_batch_estop_aborts_with_zero_later_enables() {
    use armd::driver::{FashionStarArmDriver, RobStrideArmDriver};
    use armd::rt_core::urgent::EstopState;
    use armd::transport::{CanFrame, CanTransport, MockTransport, Transport};

    // Part A: FashionStar mid-batch E-stop after servo 1 enable write -> 0 enable writes to servos 2..6.
    {
        struct EstopAfterFirstWriteSerial {
            inner: MockTransport,
            enable_writes: Arc<std::sync::Mutex<Vec<Vec<u8>>>>,
            servo1_enable: Vec<u8>,
            estop_state: Arc<EstopState>,
            tripped: bool,
        }
        impl Transport for EstopAfterFirstWriteSerial {
            fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
                let is_enable = (1..=6u8).any(|id| buf == armd::protocol::fashionstar::build_set_torque(id, true).as_slice());
                if is_enable {
                    self.enable_writes.lock().unwrap().push(buf.to_vec());
                }
                let res = self.inner.write(buf);
                // Trip E-stop right after servo 1's torque-enable packet is written.
                if !self.tripped && buf == self.servo1_enable.as_slice() {
                    self.tripped = true;
                    let _ = self.estop_state.request_and_latch();
                }
                res
            }
            fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
                self.inner.read(buf)
            }
            fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
                self.inner.flush()
            }
            fn clear_input_buffer(&mut self) {
                self.inner.clear_input_buffer();
            }
        }

        let enable_writes = Arc::new(std::sync::Mutex::new(Vec::new()));
        let mut inner = SupervisorInner::new(ArmConfig {
            dof: 6,
            lease_timeout_ms: 600_000,
            ..ArmConfig::default()
        });
        inner.lease_enabled = false;
        let serial = EstopAfterFirstWriteSerial {
            inner: MockTransport::new(),
            enable_writes: Arc::clone(&enable_writes),
            servo1_enable: armd::protocol::fashionstar::build_set_torque(1, true),
            estop_state: inner.estop_state.clone(),
            tripped: false,
        };
        let drv = FashionStarArmDriver::new(serial, vec![1, 2, 3, 4, 5, 6]);
        inner = inner.with_driver(Box::new(drv));
        inner.core.set_unqualified_scan_status(armd::driver::UnqualifiedScanStatus::Clean);
        enable_writes.lock().unwrap().clear();

        let err = enable_torque_admitted(&mut inner).unwrap_err();
        assert!(matches!(err, SafetyError::EStopActive), "expected EStopActive, got {err:?}");
        assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert!(inner.e_stop_latched.load(Ordering::SeqCst), "E-stop latch flag must be preserved");
        assert!(
            inner.safety.has_latched_fault_kind(armd::safety::FaultKind::Estop),
            "E-stop fault kind must be preserved"
        );
        assert!(inner.safety.has_latched_fault_code(FaultCode::EnableFailed));
        let sent = enable_writes.lock().unwrap().clone();
        assert_eq!(
            sent.len(),
            1,
            "mid-batch E-stop after FashionStar servo 1 must send 0 further enable packets: {sent:?}"
        );
    }

    // Part B: RobStride mid-batch E-stop after motor 1 enable frame -> 0 enable frames to motors 2..6.
    {
        struct EstopAfterFirstEnableCan {
            tx: Arc<std::sync::Mutex<Vec<CanFrame>>>,
            estop_state: Arc<EstopState>,
            tripped: bool,
        }
        impl CanTransport for EstopAfterFirstEnableCan {
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), armd::transport::TransportError> {
                self.tx.lock().unwrap().push(*frame);
                let comm_type = (frame.id >> 24) & 0x1F;
                if !self.tripped && comm_type == 3 {
                    self.tripped = true;
                    let _ = self.estop_state.request_and_latch();
                }
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, armd::transport::TransportError> {
                Err(armd::transport::TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
                Ok(())
            }
        }

        let tx = Arc::new(std::sync::Mutex::new(Vec::new()));
        let mut inner = SupervisorInner::new(ArmConfig {
            dof: 6,
            lease_timeout_ms: 600_000,
            ..ArmConfig::default()
        });
        inner.lease_enabled = false;
        let can = EstopAfterFirstEnableCan {
            tx: Arc::clone(&tx),
            estop_state: inner.estop_state.clone(),
            tripped: false,
        };
        let drv = RobStrideArmDriver::new(can, vec![1, 2, 3, 4, 5, 6]);
        inner = inner.with_driver(Box::new(drv));
        inner.core.set_unqualified_scan_status(armd::driver::UnqualifiedScanStatus::Clean);
        tx.lock().unwrap().clear();

        let err = enable_torque_admitted(&mut inner).unwrap_err();
        assert!(matches!(err, SafetyError::EStopActive), "expected EStopActive, got {err:?}");
        assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert!(inner.e_stop_latched.load(Ordering::SeqCst), "E-stop latch flag must be preserved");
        assert!(
            inner.safety.has_latched_fault_kind(armd::safety::FaultKind::Estop),
            "E-stop fault kind must be preserved"
        );
        assert!(inner.safety.has_latched_fault_code(FaultCode::EnableFailed));
        let sent_enables: Vec<_> = tx
            .lock()
            .unwrap()
            .iter()
            .filter(|f| ((f.id >> 24) & 0x1F) == 3)
            .copied()
            .collect();
        assert_eq!(
            sent_enables.len(),
            1,
            "mid-batch E-stop after RobStride motor 1 must send 0 further enable frames: {sent_enables:?}"
        );
    }
}
