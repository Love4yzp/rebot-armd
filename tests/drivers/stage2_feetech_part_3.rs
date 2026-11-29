
// -------------------------------------------------------------------------
// 49. REG_TORQUE_ENABLE polling unstarves and detects torque loss after >= 200ms
// -------------------------------------------------------------------------
#[test]
fn test_feetech_enable_poll_unstarves_when_position_chunk_timeouts() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]).with_calibrated(true);

    // Provide feedback and enable torque
    let pos = 2048u16.to_le_bytes();
    let params = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
    let cs = calculate_checksum(1, 10, 0x00, &params);
    let mut fb = vec![0xFF, 0xFF, 1, 10, 0x00];
    fb.extend_from_slice(&params);
    fb.push(cs);

    // Initial feedback so driver has verified feedback
    driver.transport_mut().provide_rx(&fb);
    driver.read_joint_states().unwrap();
    assert!(driver.is_feedback_valid());

    let cs_tq1 = calculate_checksum(1, 3, 0x00, &[1]);
    let rx_tq1 = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs_tq1];

    let mut init_rx = Vec::new();
    init_rx.extend_from_slice(&fb);
    init_rx.extend_from_slice(&rx_tq1);
    driver.transport_mut().provide_rx(&init_rx);

    driver.set_torque(true).unwrap();
    assert_eq!(driver.enable_state(), EnableState::Enabled);
    let _ = driver.transport_mut().take_tx();

    // Fast-forward last_enable_poll by setting it in the past (> 200ms)
    driver.last_enable_poll = Some(driver.clock_now() - Duration::from_millis(250));

    // Provide only the REG_TORQUE_ENABLE response with value 0 (disabled!),
    // NO position chunk feedback is provided, so position chunk read will hit timeout.
    let cs_tq0 = calculate_checksum(1, 3, 0x00, &[0]);
    let rx_tq0 = vec![0xFF, 0xFF, 1, 3, 0x00, 0, cs_tq0];
    driver.transport_mut().provide_rx(&rx_tq0);

    // read_joint_states() should poll REG_TORQUE_ENABLE first (before position chunks),
    // updating reported enable telemetry to EnableState::Disabled on the single causal 0 read,
    // and refresh_enable_state() also confirms EnableState::Disabled after position chunk timeout.
    let _ = driver.read_joint_states();
    assert_eq!(
        driver.enable_state(),
        EnableState::Disabled,
        "Telemetry must update to EnableState::Disabled on single causal 0 read even when position chunk hits timeout"
    );
    let en_read = feetech::build_read(1, REG_TORQUE_ENABLE, 1);
    driver.transport_mut().stage_reply(&en_read, &rx_tq0);
    assert_eq!(
        driver.refresh_enable_state().unwrap(),
        EnableState::Disabled,
        "Torque disable must be confirmed by causal readback after position chunk timeout"
    );
}

// -------------------------------------------------------------------------
// 50. Pending requested_estop_count > applied_estop_count rejects operations
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_supervisor_pending_estop_count_rejects_clear_fault_set_torque_and_servo() {
    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -PI, PI, 1.0, 1.0)];
    config.home_positions = vec![0.0];

    struct DummyDriver;
    impl ArmDriver for DummyDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: false,
                temperature_feedback: false,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState { EnableState::Disabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO)] }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState {
                position: 0.0,
                velocity: 0.0,
                torque: 0.0,
                temperature: 25.0,
            }])
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
    }

    let supervisor = Arc::new(ArmSupervisor::new(config));
    supervisor.set_driver(Box::new(DummyDriver)).await;

    // Simulate pending requested_estop_count increment without applied_estop_count
    supervisor.requested_estop_count.fetch_add(1, Ordering::SeqCst);

    // 1. clear_fault fails with EStopActive
    let clear_res = supervisor.clear_fault().await;
    assert!(matches!(clear_res, Err(ArmError::Safety(SafetyError::EStopActive))));
    assert!(supervisor.e_stop_latched.load(Ordering::SeqCst));

    // 2. set_torque(true) fails with EStopActive
    let torque_res = supervisor.enable_torque(supervisor.capture_admission_stamp()).await;
    assert!(matches!(torque_res, Err(ArmError::Safety(SafetyError::EStopActive))));

    // 3. servo fails with EStopActive
    let servo_res = supervisor.servo(supervisor.capture_admission_stamp(), vec![0.0], 1).await;
    assert!(matches!(servo_res, Err(ArmError::Safety(SafetyError::EStopActive))));
}

// -------------------------------------------------------------------------
// 51. Stale REG_TORQUE_ENABLE degradation to Unknown and HardwareFault
// -------------------------------------------------------------------------
#[test]
fn test_feetech_stale_enable_poll_degrades_to_unknown_and_hardware_fault() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]).with_calibrated(true);

    let pos = 2048u16.to_le_bytes();
    let params = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
    let cs = calculate_checksum(1, 10, 0x00, &params);
    let mut fb = vec![0xFF, 0xFF, 1, 10, 0x00];
    fb.extend_from_slice(&params);
    fb.push(cs);

    let cs_tq1 = calculate_checksum(1, 3, 0x00, &[1]);
    let rx_tq1 = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs_tq1];

    // Initial feedback so feedback is valid
    driver.transport_mut().provide_rx(&fb);
    driver.read_joint_states().unwrap();
    assert!(driver.is_feedback_valid());

    driver.transport_mut().provide_rx(&rx_tq1);
    driver.set_torque(true).unwrap();
    assert_eq!(driver.enable_state(), EnableState::Enabled);
    let _ = driver.transport_mut().take_tx();

    // Now position telemetry stays fresh, but enable responses either return 2 or are suppressed
    // First, test unexpected value 2 immediately degrades to Unknown:
    driver.last_enable_poll = Some(driver.clock_now() - Duration::from_millis(250));
    let cs_tq2 = calculate_checksum(1, 3, 0x00, &[2]);
    let rx_tq2 = vec![0xFF, 0xFF, 1, 3, 0x00, 2, cs_tq2];
    let mut poll_rx = Vec::new();
    poll_rx.extend_from_slice(&rx_tq2);
    poll_rx.extend_from_slice(&fb);
    driver.transport_mut().provide_rx(&poll_rx);
    let _ = driver.read_joint_states();
    assert_eq!(driver.enable_state(), EnableState::Unknown);

    // Re-enable and test 3 consecutive missed enable polls degrades to Unknown
    driver.transport_mut().provide_rx(&fb);
    driver.read_joint_states().unwrap();
    driver.transport_mut().provide_rx(&rx_tq1);
    driver.set_torque(true).unwrap();
    assert_eq!(driver.enable_state(), EnableState::Enabled);

    for _ in 0..3 {
        driver.last_enable_poll = Some(driver.clock_now() - Duration::from_millis(250));
        // Provide ONLY position feedback; enable poll receives no response
        driver.transport_mut().provide_rx(&fb);
        let _ = driver.read_joint_states();
    }
    assert_eq!(driver.enable_state(), EnableState::Unknown);
}

// -------------------------------------------------------------------------
// 52. Gripper overload 0x20 handling vs arm joint faults
// -------------------------------------------------------------------------
#[test]
fn test_feetech_gripper_benign_overload_vs_arm_fault() {
    let mock = MockTransport::new_preserving();
    let servo_ids = vec![1, 2, 3, 4, 5, 6];
    let mut driver = FeetechArmDriver::new(mock, servo_ids)
        .with_calibrated(true)
        .with_gripper_index(Some(5));

    // Case 1: Arm joint 0 has 0x20 overload -> check_hardware_status fails!
    driver.motor_status[0] = 0x20;
    assert!(driver.check_hardware_status().is_err());
    driver.motor_status[0] = 0;

    // Case 2: Gripper joint 5 has 0x04 overheat -> check_hardware_status fails!
    driver.motor_status[5] = 0x04;
    assert!(driver.check_hardware_status().is_err());

    // Case 3: Gripper joint 5 has 0x24 (overheat + overload) -> check_hardware_status fails!
    driver.motor_status[5] = 0x24;
    assert!(driver.check_hardware_status().is_err());

    // Case 4: Gripper joint 5 has 0x20 benign overload -> check_hardware_status SUCCEEDS!
    driver.motor_status[5] = 0x20;
    assert!(driver.check_hardware_status().is_ok());

    // And clear_fault_disables_joints() does NOT include gripper joint 5 when status is 0x20
    let disable_joints = driver.clear_fault_disables_joints();
    assert!(!disable_joints.contains(&5));
}

// -------------------------------------------------------------------------
// 53. Late drained frames and incomplete_chunk_idx handling
// -------------------------------------------------------------------------
#[test]
fn test_feetech_late_drained_frames_and_incomplete_chunk_idx() {
    let mock = MockTransport::new_preserving();
    let servo_ids = vec![1, 2, 3];
    let mut driver = FeetechArmDriver::new(mock, servo_ids);

    let build_resp = |id: u8| -> Vec<u8> {
        let pos = 2048u16.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    // Provide complete servos 1, 2, and incomplete servo 3 header
    let resp3 = build_resp(3);
    let mut rx = Vec::new();
    rx.extend_from_slice(&build_resp(1));
    rx.extend_from_slice(&build_resp(2));
    rx.extend_from_slice(&resp3[..4]); // incomplete frame!
    driver.transport_mut().provide_rx(&rx);

    let _ = driver.read_joint_states();
    assert_eq!(driver.incomplete_chunk_idx(), Some(0));

    // Next call, supply the rest of servo 3
    let mut rx2 = Vec::new();
    rx2.extend_from_slice(&resp3[4..]);
    driver.transport_mut().provide_rx(&rx2);

    let states = driver.read_joint_states().unwrap();
    assert_eq!(states.len(), 3);
    assert!(driver.feedback_ages()[2].is_some(), "Servo 3 reassembled across reads");
}

// -------------------------------------------------------------------------
// 54. Preserving hardware-derived effective_ranges in with_config
// -------------------------------------------------------------------------
#[test]
fn test_feetech_preserve_hw_effective_ranges_in_with_config() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]).with_calibrated(true);

    // Simulate configure_servos recording hw angle limits: min=120, max=3950
    driver.hw_angle_limits = vec![Some((120, 3950))];
    driver.effective_ranges = vec![(120, 3950)];

    // with_config with new config where range_min_steps and range_max_steps are None
    let mut new_cfg = driver.config().clone();
    new_cfg.joints[0].range_min_steps = None;
    new_cfg.joints[0].range_max_steps = None;
    new_cfg.p_coef = 45;

    let updated_driver = driver.with_config(new_cfg);
    assert_eq!(
        updated_driver.effective_ranges(),
        &[(120, 3950)],
        "Hardware-derived angle limits must be preserved in effective_ranges when range steps are None"
    );
}

// -------------------------------------------------------------------------
// 55. Reading REG_HOMING_OFFSET_L with tx_echo=Some(false) and matching byte response
// -------------------------------------------------------------------------
#[test]
fn test_feetech_read_u16_tx_echo_false_matching_bytes_not_skipped() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]).with_tx_echo(Some(false));

    // Request: [0xFF, 0xFF, 0x01, 0x04, 0x02, 0x1F, 0x02, 0xD7]
    // Response: id=1, len=4, status=0x02, params=[0x1F, 0x02], cs=0xD7
    // Response bytes are byte-for-byte identical to request!
    let resp = vec![0xFF, 0xFF, 0x01, 0x04, 0x02, 0x1F, 0x02, 0xD7];
    driver.transport_mut().provide_rx(&resp);

    let val = driver.read_register_u16_direct(1, 0x1F).expect("Must return response and not treat as echo");
    let expected_val = u16::from_le_bytes([0x1F, 0x02]);
    assert_eq!(val, expected_val);
}

// -------------------------------------------------------------------------
// 56. Cancelled trigger_e_stop() self-healing on tick() and single clear_fault()
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_cancelled_trigger_estop_self_heals_on_tick_and_single_clear_fault() {
    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -PI, PI, 1.0, 1.0)];
    config.home_positions = vec![0.0];

    let supervisor = Arc::new(ArmSupervisor::new(config));

    // Acquire write lock to simulate ongoing work holding the lock
    let guard = supervisor.inner().write().await;

    // Concurrently trigger e-stop with timeout so the future is dropped/cancelled
    // while waiting for the inner write lock
    let sup_clone = Arc::clone(&supervisor);
    let _ = tokio::time::timeout(Duration::from_millis(10), async move {
        sup_clone.trigger_e_stop().await;
    })
    .await;

    // requested_estop_count was incremented before write lock acquisition
    assert!(supervisor.requested_estop_count.load(Ordering::SeqCst) > 0);

    // Release write lock
    drop(guard);

    // tick() reconciles applied_estop_count via consume_pending_estop()
    supervisor.tick(0.01).await;

    // A single clear_fault() must now succeed!
    let res = supervisor.clear_fault().await;
    assert!(res.is_ok(), "Expected single clear_fault() to succeed, got: {:?}", res);
    assert!(!supervisor.e_stop_latched.load(Ordering::SeqCst));
}

// -------------------------------------------------------------------------
// 57. Persistent 0x20 gripper overload allows reverse escape while blocking squeeze
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_gripper_persistent_hw_overload_reverse_escape_and_re_squeeze() {
    let mut config = ArmConfig::default();
    config.dof = 7;
    config.gripper_joint = Some(6);
    config.limits = (0..7)
        .map(|i| JointLimit::new(format!("j{}", i + 1), -PI, PI, 1.0, 1.0))
        .collect();
    config.home_positions = vec![0.0; 7];
    let mut gp = GripperPolicy::rebot_dm();
    gp.closed_rad = 1.5;
    gp.open_rad = 0.0;
    gp.holding_mode = HoldingMode::LoadAndGap;
    gp.holding_gap_rad = 0.02;
    gp.holding_load_fraction = Some(0.2);
    config.gripper_policy = Some(gp);

    let supervisor = Arc::new(ArmSupervisor::new(config));
    {
        let mut inner = supervisor.inner().write().await;
        inner.lease_enabled = false;
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        inner.measured_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
        inner.commanded_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
        inner.target_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
        // Inject motor error 0x20 on gripper (index 6)
        inner.motor_errors = vec![
            None,
            None,
            None,
            None,
            None,
            None,
            Some(armd::model::MotorError {
                code: 0x20,
                name: "Overload".into(),
            }),
        ];
        inner.last_can_feedback_instant = Some(Instant::now());
    }

    // Tick: HW overload rises, gripper latches stall
    supervisor.tick(0.01).await;
    assert!(supervisor.is_gripper_stalled().await, "Gripper must latch stall on 0x20");

    // Reverse servo command (moving towards open_rad=0.0, delta is negative)
    let rev_targets = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.3];
    let servo_res = supervisor.servo(supervisor.capture_admission_stamp(), rev_targets, 1).await;
    assert!(servo_res.is_ok(), "Reverse servo command must be accepted");
    assert!(!supervisor.is_gripper_stalled().await, "Reverse servo command un-stalls gripper");

    // Tick multiple times while 0x20 persists: should NOT re-latch because escaping known stall
    for _ in 0..5 {
        {
            let mut inner = supervisor.inner().write().await;
            inner.last_can_feedback_instant = Some(Instant::now());
        }
        supervisor.tick(0.01).await;
        assert!(!supervisor.is_gripper_stalled().await, "Must not re-latch while escaping known stall");
    }

    // Now send squeeze command (towards closed_rad=1.5, delta is positive)
    let squeeze_targets = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.8];
    let sq_res = supervisor.servo(supervisor.capture_admission_stamp(), squeeze_targets, 1).await;
    assert!(sq_res.is_ok(), "Squeeze command accepted");

    // Tick: since 0x20 still asserted and pushing into stall, it must re-latch!
    {
        let mut inner = supervisor.inner().write().await;
        inner.last_can_feedback_instant = Some(Instant::now());
    }
    supervisor.tick(0.01).await;
    assert!(supervisor.is_gripper_stalled().await, "Must re-latch when pushing into stall with 0x20");
}

// -------------------------------------------------------------------------
// 58. [0xFF]-prefixed echo + partial echo in read_register_u16_direct returns model 777
// -------------------------------------------------------------------------
#[test]
fn test_feetech_drain_tx_echo_ff_noise_and_partial_echo_returns_model_777() {
    let mock = MockTransport::new();
    let mut driver = FeetechArmDriver::new(mock, vec![1]);
    driver.set_tx_echo_state(None, true);

    // Read model (id=1, reg=0x03, len=2)
    let req = feetech::build_read(1, feetech::REG_MODEL_L, 2);

    // Provide RX with leading 0xFF noise byte + full echo + model response (777 = 0x0309)
    let model_bytes = 777u16.to_le_bytes();
    let cs = calculate_checksum(1, 4, 0x00, &model_bytes);
    let mut rx = Vec::new();
    rx.push(0xFF); // noise byte
    rx.extend_from_slice(&req); // full echo
    rx.extend_from_slice(&[0xFF, 0xFF, 1, 4, 0x00, model_bytes[0], model_bytes[1], cs]);

    driver.transport_mut().stage_reply(&req, &rx);

    let val = driver.read_register_u16_direct(1, feetech::REG_MODEL_L).expect("Read model must succeed");
    assert_eq!(val, 777, "Expected model 777, got {}", val);
    assert_eq!(driver.tx_echo(), Some(true));
}

// -------------------------------------------------------------------------
// 59. 6-servo (2-chunk) incomplete_chunk_idx cross-call reassembly + ghost-header non-starvation
// -------------------------------------------------------------------------
#[test]
fn test_feetech_6servo_incomplete_chunk_idx_cross_call_reassembly_and_ghost_header() {
    let mock = MockTransport::new();
    let servo_ids = vec![1, 2, 3, 4, 5, 6];
    let mut driver = FeetechArmDriver::new(mock, servo_ids).with_tx_echo(Some(false));

    let build_resp = |id: u8| -> Vec<u8> {
        let pos = 2048u16.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    let sync_c0 = feetech::build_sync_read(&[1, 2, 3], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    let sync_c1 = feetech::build_sync_read(&[4, 5, 6], feetech::REG_PRESENT_POSITION_L, 8).unwrap();

    // Call 1: Chunk 0 (servos 1, 2, 3) complete, Chunk 1 (servos 4, 5) complete, servo 6 incomplete (4 bytes)
    let resp6 = build_resp(6);
    let mut rx_c0 = Vec::new();
    for id in 1..=3 {
        rx_c0.extend_from_slice(&build_resp(id));
    }
    let mut rx_c1 = Vec::new();
    for id in 4..=5 {
        rx_c1.extend_from_slice(&build_resp(id));
    }
    rx_c1.extend_from_slice(&resp6[..4]); // incomplete servo 6!

    driver.transport_mut().stage_reply(&sync_c0, &rx_c0);
    driver.transport_mut().stage_reply(&sync_c1, &rx_c1);

    let _ = driver.read_joint_states();
    assert_eq!(driver.incomplete_chunk_idx(), Some(1), "Chunk 1 must be marked incomplete");

    // Call 2: Supply the rest of servo 6 during reassembly, plus next cycle's Chunk 0 (servos 1, 2, 3)
    driver.transport_mut().clear_write_responses();
    driver.transport_mut().provide_rx(&resp6[4..]); // remaining bytes of servo 6
    driver.transport_mut().stage_reply(&sync_c0, &rx_c0);

    let states = driver.read_joint_states().unwrap();
    assert_eq!(states.len(), 6);
    assert!(driver.feedback_ages()[5].is_some(), "Servo 6 reassembled across calls");

    // Now test ghost header non-starvation: inject incomplete ghost header bytes
    let ghost = vec![0xFF, 0xFF, 0x42]; // non-existent servo 0x42 incomplete header
    driver.transport_mut().provide_rx(&ghost);
    driver.set_incomplete_chunk_idx(Some(0)); // simulate incomplete flag set

    let build_resp_pos = |id: u8, pos_steps: u16| -> Vec<u8> {
        let pos = pos_steps.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    // Next call should discard ghost header after timeout/drained limit and not starve.
    // Encode distinct joint positions (2500, 2600, 2700) different from baseline (2048).
    driver.transport_mut().clear_write_responses();
    let mut rx3 = Vec::new();
    rx3.extend_from_slice(&build_resp_pos(1, 2500));
    rx3.extend_from_slice(&build_resp_pos(2, 2600));
    rx3.extend_from_slice(&build_resp_pos(3, 2700));
    driver.transport_mut().stage_reply(&sync_c0, &rx3);

    let _ = driver.read_joint_states().expect("Ghost header discard must not fail");
    // Advance past LINE_IDLE_QUIET (20 ms) so non-blocking poison drain clears and polls Chunk 0
    driver.transport().advance_clock(Duration::from_millis(20));
    let states3 = driver.read_joint_states().expect("Must not starve or fail on ghost header");
    let calib = armd::protocol::feetech::FeetechJointCalib::default();
    let exp1 = calib.steps_to_rad(2500);
    let exp2 = calib.steps_to_rad(2600);
    let exp3 = calib.steps_to_rad(2700);
    assert!((states3[0].position - exp1).abs() < 1e-4, "Decoded position 1 must equal distinct value");
    assert!((states3[1].position - exp2).abs() < 1e-4, "Decoded position 2 must equal distinct value");
    assert!((states3[2].position - exp3).abs() < 1e-4, "Decoded position 3 must equal distinct value");

    let ages = driver.feedback_ages();
    for id in 0..3 {
        assert!(
            ages[id].is_some_and(|a| a < Duration::from_millis(50)),
            "Joint {} feedback age must be fresh (< 50ms) after recovering from ghost header, got {:?}",
            id + 1,
            ages[id]
        );
    }

    // Subsequent poll for Chunk 1 progresses cleanly after LINE_IDLE_QUIET (20 ms) clears
    // the line poison from Chunk 1's earlier unstaged timeout.
    let mut rx4 = Vec::new();
    for id in 4..=6 {
        rx4.extend_from_slice(&build_resp_pos(id, 2800));
    }
    driver.transport().advance_clock(Duration::from_millis(20));
    driver.transport_mut().stage_reply(&sync_c1, &rx4);
    let states4 = driver.read_joint_states().expect("Subsequent poll for Chunk 1 must progress cleanly");
    assert_eq!(states4.len(), 6);
    let exp4 = calib.steps_to_rad(2800);
    assert!((states4[3].position - exp4).abs() < 1e-4);
    assert_eq!(driver.incomplete_chunk_idx(), None);
}

// -------------------------------------------------------------------------
// 60. FeetechArmDriver narrower effective_ranges narrows config.limits via apply_driver_limits
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_feetech_narrower_effective_ranges_narrows_config_limits() {
    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -PI, PI, 1.0, 1.0)];
    config.home_positions = vec![0.0];

    let supervisor = Arc::new(ArmSupervisor::new(config));

    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]);
    // Steps 1024..3072 is narrower than full 0..4095
    driver.effective_ranges = vec![(1024, 3072)];

    let calib = driver.config().joints[0].clone();
    let expected_min = calib.steps_to_rad(1024).min(calib.steps_to_rad(3072));
    let expected_max = calib.steps_to_rad(1024).max(calib.steps_to_rad(3072));

    supervisor.set_driver(Box::new(driver)).await;

    let inner = supervisor.inner().read().await;
    let limit = &inner.config.limits[0];
    assert!(
        (limit.min_position - expected_min).abs() < 1e-4,
        "min_position should be narrowed to {:.4}, got {:.4}",
        expected_min,
        limit.min_position
    );
    assert!(
        (limit.max_position - expected_max).abs() < 1e-4,
        "max_position should be narrowed to {:.4}, got {:.4}",
        expected_max,
        limit.max_position
    );
}

// -------------------------------------------------------------------------
// 61. Incomplete frame preserved across enable poll and completed on next call
// -------------------------------------------------------------------------
#[test]
fn test_feetech_incomplete_chunk_preserved_across_enable_poll_and_completed_on_next_call() {
    let mock = MockTransport::new();
    let mut driver = FeetechArmDriver::new(mock, vec![1]).with_tx_echo(Some(false));
    let en_read = feetech::build_read(1, feetech::REG_TORQUE_ENABLE, 1);
    let en_cs = calculate_checksum(1, 3, 0x00, &[1]);
    driver.transport_mut().stage_reply(&en_read, &[0xFF, 0xFF, 1, 3, 0x00, 1, en_cs]);
    driver.refresh_enable_state().unwrap();
    driver.transport_mut().clear_write_responses();
    assert_eq!(driver.enable_state(), EnableState::Enabled);
    driver.set_read_poll_count(8);
    driver.last_enable_poll = Some(driver.clock_now());

    let build_resp = |id: u8| -> Vec<u8> {
        let pos = 2048u16.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    let resp1 = build_resp(1);
    let sync_read = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    // Call 1 (poll_count -> 9, no enable poll): supply partial frame for servo 1 (first 4 bytes)
    driver.transport_mut().stage_reply(&sync_read, &resp1[..4]);

    let _ = driver.read_joint_states();
    assert_eq!(driver.incomplete_chunk_idx(), Some(0), "Chunk 0 must be marked incomplete");

    // Call 2 (poll_count -> 10, enable poll due): supply partial continuation (bytes 4..8, still incomplete).
    // If enable poll had erroneously run while incomplete_chunk_idx was Some,
    // clear_input_buffer() would have been called and wiped the partial frame!
    driver.transport_mut().clear_write_responses();
    let clears_before_reassembly = driver.transport().clear_input_count();
    driver.last_enable_poll = Some(driver.clock_now() - Duration::from_millis(500));
    driver.transport_mut().provide_rx(&resp1[4..8]);

    let _ = driver.read_joint_states();
    assert_eq!(driver.incomplete_chunk_idx(), Some(0), "Chunk 0 must still be incomplete");
    assert_eq!(
        driver.transport().clear_input_count(),
        clears_before_reassembly,
        "clear_input_count must not increment during incomplete reassembly across ticks"
    );

    // Call 3: supply remaining bytes
    driver.transport_mut().provide_rx(&resp1[8..]);
    let states = driver.read_joint_states().expect("Reassembly must succeed without enable-poll wiping rx_buffer");
    assert_eq!(states.len(), 1);
    assert_eq!(driver.incomplete_chunk_idx(), None);
    assert!(driver.feedback_ages()[0].is_some_and(|a| a < Duration::from_millis(50)));
}

// -------------------------------------------------------------------------
// 61b. Partial RX frame survives 50 Hz (20ms) control tick gap (25ms TTL)
// -------------------------------------------------------------------------
#[test]
fn test_feetech_partial_rx_frame_survives_50hz_tick_gap() {
    let mock = MockTransport::new();
    let mut driver = FeetechArmDriver::new(mock, vec![1]).with_tx_echo(Some(false));
    let en_read = feetech::build_read(1, feetech::REG_TORQUE_ENABLE, 1);
    let en_cs = calculate_checksum(1, 3, 0x00, &[1]);
    driver.transport_mut().stage_reply(&en_read, &[0xFF, 0xFF, 1, 3, 0x00, 1, en_cs]);
    driver.refresh_enable_state().unwrap();
    driver.transport_mut().clear_write_responses();
    assert_eq!(driver.enable_state(), EnableState::Enabled);
    driver.last_enable_poll = Some(driver.clock_now());

    let build_resp = |id: u8| -> Vec<u8> {
        let pos = 2048u16.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    let resp1 = build_resp(1);
    let sync_read = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    // Supply partial frame (first 4 bytes)
    driver.transport_mut().stage_reply(&sync_read, &resp1[..4]);
    let _ = driver.read_joint_states();
    assert_eq!(driver.incomplete_chunk_idx(), Some(0));

    // Simulate 50 Hz control tick gap (18ms..20ms, well within 25ms TTL)
    driver.transport().advance_clock(Duration::from_millis(18));

    // Provide remaining bytes
    driver.transport_mut().clear_write_responses();
    driver.transport_mut().provide_rx(&resp1[4..]);
    let states = driver.read_joint_states().expect("Reassembly must survive 18ms tick gap");
    assert_eq!(states.len(), 1);
    assert_eq!(driver.incomplete_chunk_idx(), None);
    assert!(driver.feedback_ages()[0].is_some_and(|a| a < Duration::from_millis(60)));
}

// -------------------------------------------------------------------------
// 61c. Stray noise (0x00) without 0xFF 0xFF header does NOT pause polling
// -------------------------------------------------------------------------
#[test]
fn test_feetech_stray_noise_does_not_pause_polling() {
    let mock = MockTransport::new();
    let mut driver = FeetechArmDriver::new(mock, vec![1, 2, 3]).with_tx_echo(Some(false));

    let sync_read = feetech::build_sync_read(&[1, 2, 3], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    // Provide stray noise byte 0x00 (no 0xFF 0xFF header)
    driver.transport_mut().stage_reply(&sync_read, &[0x00]);

    let _ = driver.read_joint_states();
    assert_eq!(
        driver.incomplete_chunk_idx(), None,
        "Stray noise 0x00 must NOT set incomplete_chunk_idx or pause polling"
    );
    assert!(driver.rx_buffer().is_empty(), "rx_buffer must be cleared of noise");
}

// -------------------------------------------------------------------------
// 62. Multi-servo chunk reassembly: servo 4 split across calls, 5 & 6 arrive right after
// -------------------------------------------------------------------------
#[test]
fn test_feetech_multiservo_chunk_reassembly_split_first_servo_and_following_servos_complete() {
    let mock = MockTransport::new();
    let servo_ids = vec![1, 2, 3, 4, 5, 6];
    let mut driver = FeetechArmDriver::new(mock, servo_ids).with_tx_echo(Some(false));

    let build_resp_pos = |id: u8, pos_steps: u16| -> Vec<u8> {
        let pos = pos_steps.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    // Call 1: Chunk 0 (servos 1, 2, 3) complete, Chunk 1 servo 4 split (first 4 bytes only).
    // Servos 5 and 6 are NOT provided yet.
    let mut rx_c0 = Vec::new();
    for id in 1..=3 {
        rx_c0.extend_from_slice(&build_resp_pos(id, 2048));
    }
    let resp4 = build_resp_pos(4, 2500);

    let sync_c0 = feetech::build_sync_read(&[1, 2, 3], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    let sync_c1 = feetech::build_sync_read(&[4, 5, 6], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    driver.transport_mut().stage_reply(&sync_c0, &rx_c0);
    driver.transport_mut().stage_reply(&sync_c1, &resp4[..4]); // split servo 4!

    let _ = driver.read_joint_states();
    assert_eq!(driver.incomplete_chunk_idx(), Some(1), "Chunk 1 must be marked incomplete");

    // Call 2: supply remainder of servo 4 AND complete frames for servos 5 & 6 in that chunk
    driver.transport_mut().clear_write_responses();
    let mut rx2 = Vec::new();
    rx2.extend_from_slice(&resp4[4..]); // remainder of servo 4
    rx2.extend_from_slice(&build_resp_pos(5, 2600)); // servo 5
    rx2.extend_from_slice(&build_resp_pos(6, 2700)); // servo 6
    driver.transport_mut().provide_rx(&rx2);

    let states = driver.read_joint_states().expect("Multi-servo chunk reassembly must succeed");
    assert_eq!(states.len(), 6);
    assert_eq!(driver.incomplete_chunk_idx(), None, "Incomplete chunk index must be cleared after reassembly");

    // Verify all 3 servos in Chunk 1 (indices 3, 4, 5) updated
    let calib4 = driver.config().joints[3].clone();
    let calib5 = driver.config().joints[4].clone();
    let calib6 = driver.config().joints[5].clone();

    assert!((states[3].position - calib4.steps_to_rad(2500)).abs() < 1e-4, "Servo 4 position updated");
    assert!((states[4].position - calib5.steps_to_rad(2600)).abs() < 1e-4, "Servo 5 position updated");
    assert!((states[5].position - calib6.steps_to_rad(2700)).abs() < 1e-4, "Servo 6 position updated");

    let ages = driver.feedback_ages();
    assert!(ages[3].is_some_and(|a| a < Duration::from_millis(50)), "Servo 4 age fresh");
    assert!(ages[4].is_some_and(|a| a < Duration::from_millis(50)), "Servo 5 age fresh");
    assert!(ages[5].is_some_and(|a| a < Duration::from_millis(50)), "Servo 6 age fresh");
}

// -------------------------------------------------------------------------
// 63. apply_driver_limits rejection leaves home_positions & resting_pose unchanged and latches unclearable fault
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_apply_driver_limits_rejection_leaves_poses_unchanged_and_latches_unclearable_fault() {
    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -1.0, 1.0, 1.0, 1.0)];
    config.home_positions = vec![0.5];
    config.resting_pose = Some(RestingPosePolicy {
        positions: Some(vec![0.5]),
        position_tolerances: vec![0.08],
        max_total_deviation: 0.16,
        max_velocity: 0.015,
        joint_max_velocities: vec![],
        support_torque_limits: vec![],
        support_load_limits: vec![],
        feedback_max_age_ms: 100,
    });

    let supervisor = Arc::new(ArmSupervisor::new(config));

    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]);
    // Steps 100..200 corresponds to negative angles far from 0.5 rad (e.g. [-0.8, -0.2])
    driver.effective_ranges = vec![(100, 200)];

    supervisor.set_driver(Box::new(driver)).await;

    let inner = supervisor.inner().read().await;
    assert!(inner.driver_config_error.is_some(), "Must latch driver_config_error");
    // Crucial check: poses must NOT be silently clamped!
    assert_eq!(inner.config.home_positions, vec![0.5], "home_positions must remain unchanged on rejection");
    assert_eq!(
        inner.config.resting_pose.as_ref().unwrap().positions,
        Some(vec![0.5]),
        "resting_pose.positions must remain unchanged on rejection"
    );
    match inner.safety.state() {
        SafetyState::Fault(reason) => {
            assert!(reason.message().contains("Driver limits violated config invariants") || reason.message().contains("conflict"));
        }
        other => panic!("Expected Fault state, got {:?}", other),
    }
    drop(inner);

    // clear_fault must be blocked while driver_config_error persists
    let clear_err = supervisor.clear_fault().await.unwrap_err();
    assert!(
        clear_err.to_string().contains("Driver limit configuration error"),
        "clear_fault must be blocked with clear message, got: {clear_err}"
    );

    // set_torque must also be blocked
    let tq_err = supervisor.enable_torque(supervisor.capture_admission_stamp()).await.unwrap_err();
    assert!(
        tq_err.to_string().contains("Driver limit configuration error")
            || tq_err.to_string().contains("Motion forbidden")
            || tq_err.to_string().contains("Fault active"),
        "set_torque must be blocked, got: {tq_err}"
    );
}

// -------------------------------------------------------------------------
// 64. Feetech driver-backed 0x20 overload stale->rising edge triggers HardwareFault
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_feetech_driver_backed_arm_joint_0x20_rising_edge_triggers_hardware_fault() {
    let mock = Arc::new(Mutex::new(MockTransport::new_preserving()));
    let driver = FeetechArmDriver::new(SharedTransport(mock.clone()), vec![1]).with_calibrated(true);

    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -3.0, 3.0, 2.0, 5.0)];
    config.home_positions = vec![0.0];

    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(driver));

    // Provide normal feedback with error = 0x00
    let pos_1 = 2048u16.to_le_bytes();
    let normal_params = [pos_1[0], pos_1[1], 0, 0, 0, 0, 70, 35];
    let cs_normal = calculate_checksum(1, 10, 0x00, &normal_params);
    let mut rx_normal = vec![0xFF, 0xFF, 1, 10, 0x00];
    rx_normal.extend_from_slice(&normal_params);
    rx_normal.push(cs_normal);

    let cs_tq1 = calculate_checksum(1, 3, 0x00, &[1]);
    let rx_tq1 = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs_tq1];

    {
        let mut m = mock.lock().unwrap();
        m.provide_rx(&rx_normal);
        m.provide_rx(&rx_tq1);
        m.provide_rx(&rx_normal);
    }

    supervisor.enable_torque(supervisor.capture_admission_stamp()).await.unwrap();
    assert!(supervisor.inner().read().await.is_torqued);

    // Initial tick with normal 0x00 feedback -> arm stays Armed/Idle
    supervisor.tick(0.02).await;
    let obs = supervisor.get_observation().await;
    assert_eq!(obs.safety_state, armd::safety::SafetyState::Armed);
    assert!(obs.fault.is_none());

    // Allow feedback to age / tick without fresh bytes (stale condition)
    mock.lock().unwrap().advance_clock(Duration::from_millis(5));
    supervisor.tick(0.02).await;

    // Now rising edge: hardware packet arrives in response to the next SYNC_READ with error byte 0x20
    let cs_overload = calculate_checksum(1, 10, 0x20, &normal_params);
    let mut rx_overload = vec![0xFF, 0xFF, 1, 10, 0x20];
    rx_overload.extend_from_slice(&normal_params);
    rx_overload.push(cs_overload);
    let sync_read_pos = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    {
        let mut m = mock.lock().unwrap();
        // Wait LINE_IDLE_QUIET (20 ms) after the timed-out SYNC_READ poisoned the line.
        m.advance_clock(Duration::from_millis(20));
        m.stage_reply(&sync_read_pos, &rx_overload);
    }

    // Tick: Feetech driver decodes 0x20, check_hardware_status detects rising edge and faults
    let obs_fault = supervisor.tick(0.02).await;
    assert!(obs_fault.fault.is_some(), "Supervisor must fault on 0x20 rising edge");
    let fault = obs_fault.fault.unwrap();
    assert_eq!(fault.code, FaultCode::HardwareFault);
    assert!(fault.message.contains("0x20"));
}

// -------------------------------------------------------------------------
// 65. Cross-tick reassembly with active torque motion and echo drain (Codex M1 + Opus H1)
// -------------------------------------------------------------------------
#[test]
fn test_feetech_cross_tick_reassembly_with_active_torque_and_echo_drain() {
    let mock = MockTransport::new();
    let mut driver = FeetechArmDriver::new(mock, vec![1])
        .with_calibrated(true)
        .with_tx_echo(Some(false));
    let en_read = feetech::build_read(1, feetech::REG_TORQUE_ENABLE, 1);
    let en_cs = calculate_checksum(1, 3, 0x00, &[1]);
    driver.transport_mut().stage_reply(&en_read, &[0xFF, 0xFF, 1, 3, 0x00, 1, en_cs]);
    driver.refresh_enable_state().unwrap();
    driver.transport_mut().clear_write_responses();
    assert_eq!(driver.enable_state(), EnableState::Enabled);

    let build_resp_pos = |id: u8, pos_steps: u16| -> Vec<u8> {
        let pos = pos_steps.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    let full_pkt = build_resp_pos(1, 2500);

    // Call 1: Split after first 4 bytes
    let sync_read = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    driver.transport_mut().stage_reply(&sync_read, &full_pkt[..4]);

    let _ = driver.read_joint_states();
    assert_eq!(driver.incomplete_chunk_idx(), Some(0));
    assert_eq!(driver.partial_pos_rx(), &full_pkt[..4]);

    // Active torque motion: write_joint_targets must NOT wipe partial_pos_rx or incomplete_chunk_idx!
    let target = JointTarget::position(0.0);
    driver.write_joint_targets(&[target]).expect("write_joint_targets must succeed");
    assert_eq!(
        driver.incomplete_chunk_idx(),
        Some(0),
        "write_joint_targets must preserve incomplete_chunk_idx"
    );
    assert_eq!(
        driver.partial_pos_rx(),
        &full_pkt[..4],
        "write_joint_targets must preserve partial_pos_rx"
    );

    // Next tick: supply continuation bytes during reassembly
    driver.transport_mut().clear_write_responses();
    driver.transport_mut().provide_rx(&full_pkt[4..]);

    let states = driver.read_joint_states().expect("Reassembly must succeed after write_joint_targets");
    assert_eq!(states.len(), 1);
    assert_eq!(driver.incomplete_chunk_idx(), None);

    let calib = driver.config().joints[0].clone();
    let expected_pos = calib.steps_to_rad(2500);
    assert!((states[0].position - expected_pos).abs() < 1e-4, "Decoded position must match steps 2500");
    assert!(driver.feedback_ages()[0].is_some_and(|a| a < Duration::from_millis(50)), "feedback age must be fresh");
}

// -------------------------------------------------------------------------
// 66. Negative test: bogus ID and length do NOT set incomplete_chunk_idx (Opus M3)
// -------------------------------------------------------------------------
#[test]
fn test_feetech_trailing_partial_frame_rejects_bogus_id_and_length() {
    let mock = MockTransport::new();
    let mut driver = FeetechArmDriver::new(mock, vec![1, 2, 3]).with_tx_echo(Some(false));

    // Case 1: Wrong ID (0x42 not in [1, 2, 3])
    let sync_read = feetech::build_sync_read(&[1, 2, 3], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    driver.transport_mut().stage_reply(&sync_read, &[0xFF, 0xFF, 0x42, 0x0A]);
    let _ = driver.read_joint_states();
    assert_eq!(
        driver.incomplete_chunk_idx(),
        None,
        "Bogus ID 0x42 must NOT set incomplete_chunk_idx"
    );

    // Case 2: Wrong length (0x40 != 10 for 8-byte SyncRead)
    driver.transport_mut().clear_write_responses();
    driver.transport_mut().stage_reply(&sync_read, &[0xFF, 0xFF, 0x01, 0x40]);
    let _ = driver.read_joint_states();
    assert_eq!(
        driver.incomplete_chunk_idx(),
        None,
        "Bogus length 0x40 must NOT set incomplete_chunk_idx"
    );

    // Direct unit test of trailing_partial_frame_for_sync_read
    assert_eq!(feetech::trailing_partial_frame_for_sync_read(&[0xFF, 0xFF, 0x42, 0x0A], &[1, 2, 3], 10), None);
    assert_eq!(feetech::trailing_partial_frame_for_sync_read(&[0xFF, 0xFF, 0x01, 0x40], &[1, 2, 3], 10), None);
    assert_eq!(feetech::trailing_partial_frame_for_sync_read(&[0xFF], &[1, 2, 3], 10), Some(&[0xFF][..]));
    assert_eq!(feetech::trailing_partial_frame_for_sync_read(&[0xFF, 0xFF], &[1, 2, 3], 10), Some(&[0xFF, 0xFF][..]));
    assert_eq!(feetech::trailing_partial_frame_for_sync_read(&[0xFF, 0xFF, 0x01], &[1, 2, 3], 10), Some(&[0xFF, 0xFF, 0x01][..]));
    assert_eq!(feetech::trailing_partial_frame_for_sync_read(&[0xFF, 0xFF, 0x01, 0x0A], &[1, 2, 3], 10), Some(&[0xFF, 0xFF, 0x01, 0x0A][..]));
}

// -------------------------------------------------------------------------
// 67. MockClock deterministic read/error/sharing behavior
// -------------------------------------------------------------------------
#[test]
fn test_mock_clock_advances_only_on_zero_byte_or_nonempty_error_reads() {
    let clock = MockClock::new();
    let step = Duration::from_millis(2);
    clock.set_idle_read_step(step);

    let mut transport = MockTransport::new().with_clock(clock.clone());
    assert_eq!(clock.elapsed(), Duration::ZERO);
    assert_eq!(transport.clock().elapsed(), Duration::ZERO);

    // 1. Ok(n > 0) advances 0ns
    transport.provide_rx(&[0xAA, 0xBB, 0xCC]);
    let mut buf = [0u8; 4];
    assert_eq!(transport.read(&mut buf).unwrap(), 3);
    assert_eq!(clock.elapsed(), Duration::ZERO);

    // 2. Ok(0) on empty rx_buffer advances by idle_read_step
    assert_eq!(transport.read(&mut buf).unwrap(), 0);
    assert_eq!(clock.elapsed(), step);

    // 3. chunk_size_limit(Some(0)) with non-empty rx_buffer advances idle_read_step
    transport.provide_rx(&[0x11]);
    transport.set_chunk_size_limit(Some(0));
    assert_eq!(transport.read(&mut buf).unwrap(), 0);
    assert_eq!(clock.elapsed(), step * 2);

    // 4. chunk_size_limit(Some(0)) with non-empty staged_reads advances idle_read_step
    transport.queue_staged_read(&[0x22]);
    assert_eq!(transport.read(&mut buf).unwrap(), 0);
    assert_eq!(clock.elapsed(), step * 3);
    transport.clear();
    transport.set_chunk_size_limit(None);

    // 5. buf = &mut [] with error_on_next_read consumes & returns error with 0ns advance,
    //    and next nonempty read returns Ok(0) and advances idle_read_step
    transport.set_error_on_next_read(Some("one-shot empty buf error".to_string()));
    let elapsed_before_empty_err = clock.elapsed();
    let err = transport.read(&mut []).unwrap_err();
    assert!(err.to_string().contains("one-shot empty buf error"));
    assert_eq!(clock.elapsed(), elapsed_before_empty_err);

    assert_eq!(transport.read(&mut buf).unwrap(), 0);
    assert_eq!(clock.elapsed(), elapsed_before_empty_err + step);

    // 6. Nonempty buf (&mut [0u8; 4]) + set_error_on_next_read: returns Err, advances by
    //    exactly one idle_read_step, and subsequent nonempty read returns Ok(0) + advances step
    transport.set_error_on_next_read(Some("one-shot nonempty buf error".to_string()));
    let elapsed_before_nonempty_err = clock.elapsed();
    let mut nonempty_buf = [0u8; 4];
    let err2 = transport.read(&mut nonempty_buf).unwrap_err();
    assert!(err2.to_string().contains("one-shot nonempty buf error"));
    assert_eq!(clock.elapsed(), elapsed_before_nonempty_err + step);

    assert_eq!(transport.read(&mut nonempty_buf).unwrap(), 0);
    assert_eq!(clock.elapsed(), elapsed_before_nonempty_err + step * 2);
}

#[test]
#[should_panic(expected = "idle_read_step must be non-zero")]
fn test_mock_clock_rejects_zero_idle_step() {
    let clock = MockClock::new();
    clock.set_idle_read_step(Duration::ZERO);
}

#[test]
fn test_mock_clock_panics_on_overflow_exhaustion() {
    let clock = MockClock::new();
    let initial = Duration::from_nanos(u64::MAX - 10);
    clock.advance(initial);
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        clock.advance(Duration::from_nanos(20));
    }));
    assert!(res.is_err());
    assert_eq!(clock.elapsed(), initial);
}

#[test]
fn test_feetech_transport_replacement_with_different_clock_panics() {
    let replace_and_run = |f: fn(&mut FeetechArmDriver<MockTransport>)| {
        let mut driver = FeetechArmDriver::new(MockTransport::new(), vec![1, 2]).with_tx_echo(Some(false));
        let mut replacement = MockTransport::new();
        replacement.provide_rx(&[0xAA, 0xBB]);
        *driver.transport_mut() = replacement;

        let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| f(&mut driver)));
        let err = res.expect_err("expected panic when transport clock domain changed");
        let msg = err
            .downcast_ref::<&str>()
            .copied()
            .or_else(|| err.downcast_ref::<String>().map(String::as_str))
            .unwrap_or("");
        assert!(
            msg.contains("transport clock domain changed after construction"),
            "unexpected panic payload: {msg:?}"
        );
        assert!(
            driver.transport_mut().take_tx().is_empty(),
            "replacement transport must receive zero bytes before panic"
        );
        assert_eq!(driver.transport().rx_len(), 2);
        assert_eq!(driver.transport().clear_input_count(), 0);
    };

    replace_and_run(|d| {
        let _ = d.read_joint_states();
    });
    replace_and_run(|d| {
        let _ = d.set_torque(false);
    });
    replace_and_run(|d| {
        let targets = [JointTarget::position(0.0), JointTarget::position(0.0)];
        let _ = d.write_joint_targets(&targets);
    });
    replace_and_run(|d| {
        d.motor_status[0] = 0x20;
        let _ = d.clear_fault();
    });
    replace_and_run(|d| {
        let _ = d.configure_servos();
    });
    replace_and_run(|d| {
        let _ = d.refresh_enable_state();
    });
    replace_and_run(|d| {
        d.set_gripper_index(Some(0));
    });
    replace_and_run(|d| {
        d.set_abort_flag(Arc::new(AtomicBool::new(false)));
    });
}

#[test]
fn test_feetech_configure_servos_eeprom_2ms_pacing() {
    struct RecordingTransport {
        inner: MockTransport,
        clock: MockClock,
        writes: Arc<Mutex<Vec<(Duration, Vec<u8>)>>>,
        abort_on_lock0: Option<Arc<AtomicBool>>,
        on_min_angle_written: Option<Vec<u8>>,
    }
    impl Transport for RecordingTransport {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Transport::clock(&self.inner)
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
            self.inner.read(buf)
        }
        fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
            self.writes.lock().unwrap().push((self.clock.elapsed(), buf.to_vec()));
            if let Some(ref flag) = self.abort_on_lock0 {
                let lock0 = feetech::build_write_u8(1, feetech::REG_LOCK, 0);
                if buf == lock0.as_slice() {
                    flag.store(true, Ordering::SeqCst);
                }
            }
            let min_write = feetech::build_write_u16(1, feetech::REG_MIN_ANGLE_LIMIT_L, 200);
            if buf == min_write.as_slice() {
                if let Some(ref updated_reply) = self.on_min_angle_written {
                    let read_min = feetech::build_read(1, feetech::REG_MIN_ANGLE_LIMIT_L, 2);
                    self.inner.clear_write_responses();
                    self.inner.stage_reply(&read_min, updated_reply);
                }
            }
            self.inner.write(buf)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.inner.flush()
        }
        fn clear_input_buffer(&mut self) {
            self.inner.clear_input_buffer();
        }
    }

    let reply_u8 = |val: u8| -> Vec<u8> {
        let cs = calculate_checksum(1, 3, 0x00, &[val]);
        vec![0xFF, 0xFF, 1, 3, 0x00, val, cs]
    };
    let reply_u16 = |val: u16| -> Vec<u8> {
        let b = val.to_le_bytes();
        let cs = calculate_checksum(1, 4, 0x00, &b);
        vec![0xFF, 0xFF, 1, 4, 0x00, b[0], b[1], cs]
    };
    let stage_initial_reads = |mock: &mut MockTransport| {
        mock.stage_reply(&feetech::build_read(1, feetech::REG_MODEL_L, 2), &reply_u16(feetech::EXPECTED_MODEL_STS3215));
        mock.stage_reply(&feetech::build_read(1, REG_TORQUE_ENABLE, 1), &reply_u8(0));
        mock.stage_reply(&feetech::build_read(1, REG_RETURN_DELAY, 1), &reply_u8(0));
        mock.stage_reply(&feetech::build_read(1, REG_STATUS_RETURN_LEVEL, 1), &reply_u8(0));
        mock.stage_reply(&feetech::build_read(1, REG_MIN_ANGLE_LIMIT_L, 2), &reply_u16(0));
        mock.stage_reply(&feetech::build_read(1, REG_MAX_ANGLE_LIMIT_L, 2), &reply_u16(4095));
        mock.stage_reply(&feetech::build_read(1, REG_P_COEF, 1), &reply_u8(16));
        mock.stage_reply(&feetech::build_read(1, REG_D_COEF, 1), &reply_u8(32));
        mock.stage_reply(&feetech::build_read(1, REG_I_COEF, 1), &reply_u8(0));
        mock.stage_reply(&feetech::build_read(1, REG_MAX_TORQUE_L, 2), &reply_u16(1000));
        mock.stage_reply(&feetech::build_read(1, REG_PROTECTION_CURRENT_L, 2), &reply_u16(500));
        mock.stage_reply(&feetech::build_read(1, REG_OVERLOAD_TORQUE, 1), &reply_u8(100));
        mock.stage_reply(&feetech::build_read(1, REG_OPERATING_MODE, 1), &reply_u8(0));
    };

    let mut cfg = feetech::FeetechConfig::default();
    cfg.joints = vec![feetech::FeetechJointCalib {
        id: 1,
        range_min_steps: Some(200),
        range_max_steps: Some(4095),
        ..Default::default()
    }];

    // Subcase 1: Normal EEPROM programming (2ms after REG_LOCK=0 and 2ms after register write)
    {
        let mut mock = MockTransport::new_preserving();
        stage_initial_reads(&mut mock);
        let clock = mock.clock();
        let writes = Arc::new(Mutex::new(Vec::new()));
        let transport = RecordingTransport {
            inner: mock,
            clock,
            writes: writes.clone(),
            abort_on_lock0: None,
            on_min_angle_written: Some(reply_u16(200)),
        };
        let mut driver = FeetechArmDriver::new(transport, vec![1])
            .with_tx_echo(Some(false))
            .with_config(cfg.clone());
        driver.configure_servos().expect("configure_servos must succeed");

        let log = writes.lock().unwrap();
        let lock0 = feetech::build_write_u8(1, REG_LOCK, 0);
        let write_min = feetech::build_write_u16(1, REG_MIN_ANGLE_LIMIT_L, 200);
        let read_min = feetech::build_read(1, REG_MIN_ANGLE_LIMIT_L, 2);

        let lock0_idx = log.iter().position(|(_, b)| *b == lock0).unwrap();
        let min_idx = log.iter().position(|(_, b)| *b == write_min).unwrap();
        let readback_idx = log[min_idx + 1..]
            .iter()
            .position(|(_, b)| *b == read_min)
            .map(|o| min_idx + 1 + o)
            .unwrap();

        let t_lock0 = log[lock0_idx].0;
        let t_min = log[min_idx].0;
        let t_readback = log[readback_idx].0;
        assert_eq!(
            t_min - t_lock0,
            Duration::from_millis(2),
            "EEPROM write must wait exactly 2ms after REG_LOCK=0 (t_lock0={:?}, t_min={:?})",
            t_lock0,
            t_min
        );
        assert_eq!(
            t_readback - t_min,
            Duration::from_millis(2),
            "EEPROM readback must wait exactly 2ms after EEPROM write (t_min={:?}, t_readback={:?})",
            t_min,
            t_readback
        );
    }

    // Subcase 2: Abort/relock path (2ms elapses between REG_LOCK=0 and REG_LOCK=1)
    {
        let mut mock = MockTransport::new_preserving();
        stage_initial_reads(&mut mock);
        let clock = mock.clock();
        let writes = Arc::new(Mutex::new(Vec::new()));
        let abort_flag = Arc::new(AtomicBool::new(false));
        let transport = RecordingTransport {
            inner: mock,
            clock,
            writes: writes.clone(),
            abort_on_lock0: Some(abort_flag.clone()),
            on_min_angle_written: None,
        };
        let mut driver = FeetechArmDriver::new(transport, vec![1])
            .with_tx_echo(Some(false))
            .with_config(cfg);
        driver.set_abort_flag(abort_flag);
        let res = driver.configure_servos();
        assert!(res.is_err(), "aborted configure_servos must fail");

        let log = writes.lock().unwrap();
        let lock0 = feetech::build_write_u8(1, REG_LOCK, 0);
        let lock1 = feetech::build_write_u8(1, REG_LOCK, 1);
        let t_lock0 = log.iter().find(|(_, b)| *b == lock0).unwrap().0;
        let t_lock1 = log.iter().find(|(_, b)| *b == lock1).unwrap().0;
        assert_eq!(
            t_lock1 - t_lock0,
            Duration::from_millis(2),
            "REG_LOCK=1 relock must occur exactly 2ms after REG_LOCK=0 (t_lock0={:?}, t_lock1={:?})",
            t_lock0,
            t_lock1
        );
    }
}

#[test]
fn test_feetech_partial_frame_ttl_exact_25ms_boundary() {
    let build_resp = |id: u8, pos_steps: u16| -> Vec<u8> {
        let pos = pos_steps.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 100u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 75, 40];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, 0x00, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, 0x00];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    let target_steps = 2500u16;
    let full_pkt = build_resp(1, target_steps);
    let prefix = &full_pkt[..4];
    let suffix = &full_pkt[4..];
    let sync_read = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();

    // Case A: below boundary (25ms - 1ns) -> decodes exact target position
    {
        let mut driver = FeetechArmDriver::new(MockTransport::new(), vec![1]).with_tx_echo(Some(false));
        driver.transport_mut().stage_reply(&sync_read, prefix);
        let _ = driver.read_joint_states();
        let started_at = driver
            .incomplete_frame_started_at()
            .expect("partial frame start timestamp must be recorded");

        let elapsed = driver.clock_now().duration_since(started_at);
        let target_elapsed = Duration::from_millis(25) - Duration::from_nanos(1);
        driver
            .transport()
            .advance_clock(target_elapsed.checked_sub(elapsed).unwrap());
        assert_eq!(driver.clock_now().duration_since(started_at), target_elapsed);

        driver.transport_mut().clear_write_responses();
        driver.transport_mut().provide_rx(suffix);
        let states = driver
            .read_joint_states()
            .expect("reassembly just below 25ms TTL must succeed");
        let expected_pos = driver.config().joints[0].steps_to_rad(target_steps as i32);
        assert!(
            (states[0].position - expected_pos).abs() < 1e-4,
            "expected {}, got {}",
            expected_pos,
            states[0].position
        );
        assert!(driver.feedback_ages()[0].is_some());
    }

    // Case B: at boundary (exact 25ms) -> expires partial_pos_rx and does NOT decode suffix
    {
        let mut driver = FeetechArmDriver::new(MockTransport::new(), vec![1]).with_tx_echo(Some(false));
        driver.transport_mut().stage_reply(&sync_read, prefix);
        let _ = driver.read_joint_states();
        let started_at = driver
            .incomplete_frame_started_at()
            .expect("partial frame start timestamp must be recorded");

        let elapsed = driver.clock_now().duration_since(started_at);
        let target_elapsed = Duration::from_millis(25);
        driver
            .transport()
            .advance_clock(target_elapsed.checked_sub(elapsed).unwrap());
        assert_eq!(driver.clock_now().duration_since(started_at), target_elapsed);

        driver.transport_mut().clear_write_responses();
        driver.transport_mut().provide_rx(suffix);
        let states = driver
            .read_joint_states()
            .expect("expired partial frame poll must succeed cleanly");
        assert_eq!(states.len(), 1);
        assert_eq!(driver.incomplete_chunk_idx(), None);
        assert!(driver.feedback_ages()[0].is_none());
    }
}
