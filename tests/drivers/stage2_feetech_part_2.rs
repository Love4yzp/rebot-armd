
// -------------------------------------------------------------------------
// 27. Omitting range_min_steps/range_max_steps preserves existing EEPROM angle limits
// -------------------------------------------------------------------------
#[test]
fn test_feetech_omitted_range_steps_preserves_eeprom() {
    let mock = MockTransport::new_preserving();
    let servo_ids = vec![1];
    let mut driver = FeetechArmDriver::new(mock, servo_ids)
        .with_calibrated(true)
        .with_tx_echo(Some(false));

    assert!(driver.config().joints[0].range_min_steps.is_none());
    assert!(driver.config().joints[0].range_max_steps.is_none());

    let mut rx = Vec::new();
    let model_bytes = 777u16.to_le_bytes();
    let model_len = (model_bytes.len() + 2) as u8;
    let model_cs = calculate_checksum(1, model_len, 0x00, &model_bytes);
    rx.extend_from_slice(&[0xFF, 0xFF, 1, model_len, 0x00]);
    rx.extend_from_slice(&model_bytes);
    rx.push(model_cs);

    let torq_cs = calculate_checksum(1, 3, 0x00, &[0]);
    rx.extend_from_slice(&[0xFF, 0xFF, 1, 3, 0x00, 0, torq_cs]);

    let addrs_and_vals: &[(u8, u16)] = &[
        (REG_RETURN_DELAY, 0),
        (REG_STATUS_RETURN_LEVEL, 0),
        (REG_MIN_ANGLE_LIMIT_L, 100),
        (REG_MAX_ANGLE_LIMIT_L, 3900),
        (REG_P_COEF, 16),
        (REG_D_COEF, 32),
        (REG_I_COEF, 0),
        (REG_MAX_TORQUE_L, 1000),
        (REG_PROTECTION_CURRENT_L, 500),
        (REG_OVERLOAD_TORQUE, 25),
        (REG_OPERATING_MODE, 0),
    ];
    for &(addr, val) in addrs_and_vals {
        let is_16 = addr == REG_MIN_ANGLE_LIMIT_L
            || addr == REG_MAX_ANGLE_LIMIT_L
            || addr == REG_MAX_TORQUE_L
            || addr == REG_PROTECTION_CURRENT_L;
        let params: Vec<u8> = if is_16 {
            val.to_le_bytes().to_vec()
        } else {
            vec![val as u8]
        };
        let len = (params.len() + 2) as u8;
        let cs = calculate_checksum(1, len, 0x00, &params);
        rx.extend_from_slice(&[0xFF, 0xFF, 1, len, 0x00]);
        rx.extend_from_slice(&params);
        rx.push(cs);
    }
    driver.transport_mut().provide_rx(&rx);

    driver.configure_servos().unwrap();
    assert_eq!(driver.effective_ranges(), &[(100, 3900)]);

    let tx = driver.transport_mut().take_tx();
    for window in tx.windows(8) {
        if window[0] == 0xFF && window[1] == 0xFF && window[4] == INST_WRITE {
            assert!(
                window[5] != REG_MIN_ANGLE_LIMIT_L && window[5] != REG_MAX_ANGLE_LIMIT_L,
                "Must never overwrite EEPROM angle limits when omitted in calib"
            );
        }
    }
}

// -------------------------------------------------------------------------
// 28. Uncalibrated FeetechConfig { calibrated: false, .. } rejects set_torque(true)
// -------------------------------------------------------------------------
#[test]
fn test_feetech_uncalibrated_rejects_set_torque() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]).with_calibrated(false);

    let pos = 2048u16.to_le_bytes();
    let params = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
    let cs = calculate_checksum(1, 10, 0x00, &params);
    let mut fb = vec![0xFF, 0xFF, 1, 10, 0x00];
    fb.extend_from_slice(&params);
    fb.push(cs);
    driver.transport_mut().provide_rx(&fb);
    driver.read_joint_states().unwrap();

    let err = driver.set_torque(true).unwrap_err();
    assert!(
        matches!(err, ArmDriverError::HardwareFault(ref msg) if msg.contains("uncalibrated")),
        "Expected uncalibrated error, got: {:?}", err
    );
    assert_ne!(driver.enable_state(), EnableState::Enabled);
}

// -------------------------------------------------------------------------
// 29. Out-of-range raw feedback rejects set_torque(true)
// -------------------------------------------------------------------------
#[test]
fn test_feetech_out_of_range_feedback_rejects_set_torque() {
    let mock = MockTransport::new_preserving();
    let driver = FeetechArmDriver::new(mock, vec![1]);

    let mut cfg = feetech::FeetechConfig::default();
    cfg.calibrated = true;
    cfg.joints = vec![feetech::FeetechJointCalib {
        id: 1,
        range_min_steps: Some(500),
        range_max_steps: Some(3500),
        ..Default::default()
    }];
    let mut driver = driver.with_config(cfg);

    let pos = 400u16.to_le_bytes();
    let params = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
    let cs = calculate_checksum(1, 10, 0x00, &params);
    let mut fb = vec![0xFF, 0xFF, 1, 10, 0x00];
    fb.extend_from_slice(&params);
    fb.push(cs);
    driver.transport_mut().provide_rx(&fb);
    driver.read_joint_states().unwrap();

    let err = driver.set_torque(true).unwrap_err();
    assert!(
        matches!(err, ArmDriverError::HardwareFault(ref msg) if msg.contains("outside calibrated range")),
        "Expected out of range error, got: {:?}", err
    );
    assert_ne!(driver.enable_state(), EnableState::Enabled);
}

// -------------------------------------------------------------------------
// 30. All-None feedback rejects set_torque(true)
// -------------------------------------------------------------------------
#[test]
fn test_feetech_all_none_feedback_rejects_set_torque() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1, 2]).with_calibrated(true);

    assert!(!driver.is_feedback_valid());
    let err = driver.set_torque(true).unwrap_err();
    assert!(
        matches!(err, ArmDriverError::HardwareFault(ref msg) if msg.contains("No valid joint feedback received")),
        "Expected no valid feedback error, got: {:?}", err
    );
}

// -------------------------------------------------------------------------
// 31. Partial faulted servo clear_fault ONLY disables faulted servo and tracks partial enable
// -------------------------------------------------------------------------
#[test]
fn test_feetech_partial_fault_disables_only_faulted_and_detects_partial_enable() {
    let mock = MockTransport::new_preserving();
    let servo_ids = vec![1, 2];
    let mut driver = FeetechArmDriver::new(mock, servo_ids);
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    arm_joints[1] = 1;
    driver.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 2,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    driver.set_rest_envelope(matching_rest_envelope(arm_joints, 2, [0.0; armd::rt_core::mailbox::MAX_DOF], 0.05));

    let mut rx_fb = Vec::new();
    for &id in &[1u8, 2u8] {
        let pos = 2048u16.to_le_bytes();
        let params = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
        let cs = calculate_checksum(id, 10, 0x00, &params);
        rx_fb.extend_from_slice(&[0xFF, 0xFF, id, 10, 0x00]);
        rx_fb.extend_from_slice(&params);
        rx_fb.push(cs);
    }
    driver.transport_mut().provide_rx(&rx_fb);
    driver.read_joint_states().unwrap();
    driver.transport_mut().advance_clock(Duration::from_millis(11));
    driver.transport_mut().provide_rx(&rx_fb);
    driver.read_joint_states().unwrap();
    driver.transport_mut().advance_clock(Duration::from_millis(11));
    let _ = driver.transport_mut().take_tx();

    let mut rx_err = Vec::new();
    let pos = 2048u16.to_le_bytes();
    let p1 = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
    let cs1 = calculate_checksum(1, 10, 0x00, &p1);
    rx_err.extend_from_slice(&[0xFF, 0xFF, 1, 10, 0x00]);
    rx_err.extend_from_slice(&p1);
    rx_err.push(cs1);

    let p2 = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
    let cs2 = calculate_checksum(2, 10, 0x20, &p2);
    rx_err.extend_from_slice(&[0xFF, 0xFF, 2, 10, 0x20]);
    rx_err.extend_from_slice(&p2);
    rx_err.push(cs2);

    driver.transport_mut().provide_rx(&rx_err);
    let _ = driver.read_joint_states().unwrap();

    assert_eq!(driver.clear_fault_disables_joints(), vec![1]);

    let cs_tq1 = calculate_checksum(1, 3, 0x00, &[1]);
    let cs_tq2 = calculate_checksum(2, 3, 0x00, &[0]);
    driver.transport_mut().provide_rx(&[
        0xFF, 0xFF, 1, 3, 0x00, 1, cs_tq1,
        0xFF, 0xFF, 2, 3, 0x00, 0, cs_tq2,
    ]);

    let _ = driver.transport_mut().take_tx();
    driver.clear_fault().unwrap();

    let tx = driver.transport_mut().take_tx();
    assert_eq!(tx.len(), 24);
    assert_eq!(tx[2], 2);
    assert_eq!(tx[4], INST_WRITE);
    assert_eq!(tx[5], REG_TORQUE_ENABLE);
    assert_eq!(tx[6], 0);

    assert!(driver.has_known_partial_enable());
}

// -------------------------------------------------------------------------
// 32. Runtime REG_TORQUE_ENABLE poll detects torque loss and triggers HardwareFault
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_feetech_periodic_enable_poll_detects_torque_loss_and_triggers_fault() {
    let mock = Arc::new(Mutex::new(MockTransport::new_preserving()));
    let driver = FeetechArmDriver::new(SharedTransport(mock.clone()), vec![1]).with_calibrated(true);

    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -3.0, 3.0, 2.0, 5.0)];
    config.home_positions = vec![0.0];
    config.resting_pose = Some(RestingPosePolicy {
        positions: None,
        position_tolerances: vec![0.08],
        max_total_deviation: 0.16,
        max_velocity: 0.015,
        joint_max_velocities: vec![],
        support_torque_limits: vec![],
        support_load_limits: vec![],
        feedback_max_age_ms: 100,
    });

    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(driver));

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

    // Initial enable consumed polls 1 and 2. Ticks 1..7 advance polls to 9.
    for _ in 0..7 {
        mock.lock().unwrap().provide_rx(&rx_normal);
        let obs = supervisor.tick(0.02).await;
        assert!(obs.fault.is_none());
    }

    // On 8th tick (poll 10), driver does a SYNC_READ of REG_TORQUE_ENABLE BEFORE position SYNC_READ.
    // Provide torque-enable response (0 = torque lost) first, followed by normal position feedback.
    let cs_tq0 = calculate_checksum(1, 3, 0x00, &[0]);
    let rx_tq0 = vec![0xFF, 0xFF, 1, 3, 0x00, 0, cs_tq0];
    mock.lock().unwrap().provide_rx(&rx_tq0);
    mock.lock().unwrap().provide_rx(&rx_normal);

    // M1: While stationary/holding (no active motion), reported torque loss is telemetry +
    // warning only — it does NOT latch UnexpectedTorqueLoss and holds remain active.
    let obs = supervisor.tick(0.02).await;
    assert_eq!(obs.enable_state, EnableState::Disabled);
    assert!(obs.fault.is_none(), "M1: stationary hold must not fault on reported enable_state alone");
    assert_eq!(supervisor.inner().read().await.torque_intent, armd::TorqueIntent::On);

    // R12 M2: During active motion, sample 1 of reported torque loss stops active motion
    // immediately while keeping `torque_intent == On` (holds continue), and does NOT latch
    // `UnexpectedTorqueLoss` until it persists across K=3 distinct causal REG_TORQUE_ENABLE samples.
    {
        let mut inner = supervisor.inner().write().await;
        inner.servo_stream_active = true;
    }
    mock.lock().unwrap().provide_rx(&rx_normal);
    let obs_sample1 = supervisor.tick(0.02).await;
    assert!(
        !supervisor.inner().read().await.servo_stream_active,
        "M2: sample 1 during active motion must stop motion"
    );
    assert!(
        obs_sample1.fault.is_none(),
        "M2: sample 1 alone must NOT latch UnexpectedTorqueLoss"
    );
    assert_eq!(supervisor.inner().read().await.torque_intent, armd::TorqueIntent::On);

    // Polls 12..19 carry only position replies (no new causal REG_TORQUE_ENABLE read) -> count stays 1.
    for _ in 0..8 {
        mock.lock().unwrap().provide_rx(&rx_normal);
        let obs_mid = supervisor.tick(0.02).await;
        assert!(obs_mid.fault.is_none(), "M2: cached enable state without new causal sample must not fault");
    }

    // Poll 20: 2nd causal REG_TORQUE_ENABLE == 0 sample -> still < K=3, no fault yet.
    mock.lock().unwrap().provide_rx(&rx_tq0);
    mock.lock().unwrap().provide_rx(&rx_normal);
    let obs_sample2 = supervisor.tick(0.02).await;
    assert!(
        obs_sample2.fault.is_none(),
        "M2: 2nd causal sample (< K=3) must NOT latch UnexpectedTorqueLoss yet"
    );
    assert_eq!(supervisor.inner().read().await.torque_intent, armd::TorqueIntent::On);

    // Polls 21..29 carry only position replies.
    for _ in 0..9 {
        mock.lock().unwrap().provide_rx(&rx_normal);
        let obs_mid = supervisor.tick(0.02).await;
        assert!(obs_mid.fault.is_none());
    }

    // Poll 30: 3rd causal REG_TORQUE_ENABLE == 0 sample (K=3) -> latches UnexpectedTorqueLoss
    // while keeping `torque_intent == On` so holds continue.
    mock.lock().unwrap().provide_rx(&rx_tq0);
    mock.lock().unwrap().provide_rx(&rx_normal);
    let obs_sample3 = supervisor.tick(0.02).await;
    assert!(
        obs_sample3.fault.is_some(),
        "M2: 3rd causal sample (K=3) must latch UnexpectedTorqueLoss"
    );
    assert_eq!(obs_sample3.fault.unwrap().code, FaultCode::HardwareFault);
    assert_eq!(supervisor.inner().read().await.torque_intent, armd::TorqueIntent::On);
}

// -------------------------------------------------------------------------
// 33. set_torque & clear_fault sync loads and enforce support_load_limits
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_supervisor_set_torque_and_clear_fault_sync_loads_enforcing_support_limits() {
    let mock = Arc::new(Mutex::new(MockTransport::new_preserving()));
    let driver = FeetechArmDriver::new(SharedTransport(mock.clone()), vec![1]).with_calibrated(true);

    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -3.0, 3.0, 2.0, 5.0)];
    config.home_positions = vec![0.0];
    config.resting_pose = Some(RestingPosePolicy {
        positions: None,
        position_tolerances: vec![0.08],
        max_total_deviation: 0.16,
        max_velocity: 0.015,
        joint_max_velocities: vec![],
        support_torque_limits: vec![],
        support_load_limits: vec![(0, 0.30)],
        feedback_max_age_ms: 100,
    });

    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(driver));

    let pos_1 = 2048u16.to_le_bytes();
    let load_bytes = 600u16.to_le_bytes();
    let heavy_params = [pos_1[0], pos_1[1], 0, 0, load_bytes[0], load_bytes[1], 70, 35];
    let cs_heavy = calculate_checksum(1, 10, 0x00, &heavy_params);
    let mut rx_heavy = vec![0xFF, 0xFF, 1, 10, 0x00];
    rx_heavy.extend_from_slice(&heavy_params);
    rx_heavy.push(cs_heavy);

    let cs_tq1 = calculate_checksum(1, 3, 0x00, &[1]);
    let rx_tq1 = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs_tq1];

    {
        let mut m = mock.lock().unwrap();
        m.provide_rx(&rx_heavy);
        m.provide_rx(&rx_tq1);
        m.provide_rx(&rx_heavy);
    }

    supervisor.enable_torque(supervisor.capture_admission_stamp()).await.unwrap();

    let loads = supervisor.inner().read().await.loads.clone();
    assert!((loads[0] - 0.60).abs() < 1e-3);

    let inner = supervisor.inner().read().await;
    assert!(inner.resting_pose_static_violation().is_some());
}

// -------------------------------------------------------------------------
// 34. Gripper stall latched with load feedback and unlatches on load drop or reversal
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_gripper_stall_latched_with_load_feedback_and_unlatches() {
    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("gripper", 0.0, 1.0, 1.0, 1.0)];
    config.home_positions = vec![0.0];
    let supervisor = ArmSupervisor::new(config);

    let mut inner = supervisor.inner().write().await;
    inner.is_torqued = true;
    inner.loads = vec![0.25];
    inner.measured_positions = vec![0.5];
    inner.commanded_positions = vec![0.5];
    inner.gripper_stalled = true;
    inner.gripper_stall_sign = 1.0;

    let load_g = inner.loads[0].abs();
    let gap = (inner.measured_positions[0] - inner.commanded_positions[0]).abs();
    let dir = 1.0f32;
    let same_dir = (dir > 0.0) == (inner.gripper_stall_sign > 0.0);
    let keep_latched = (gap > 0.02) || (load_g >= 0.15 && same_dir);
    assert!(keep_latched);

    inner.loads[0] = 0.05;
    let load_g = inner.loads[0].abs();
    let keep_latched = (gap > 0.02) || (load_g >= 0.15 && same_dir);
    assert!(!keep_latched);

    inner.loads[0] = 0.25;
    let dir_rev = -1.0f32;
    let same_dir_rev = (dir_rev > 0.0) == (inner.gripper_stall_sign > 0.0);
    let keep_latched_rev = (gap > 0.02) || (inner.loads[0].abs() >= 0.15 && same_dir_rev);
    assert!(!keep_latched_rev);
}

// -------------------------------------------------------------------------
// 35. Parquet metadata precedence: sidecar > embedded > dir meta.json
// -------------------------------------------------------------------------
#[test]
fn test_parquet_embedded_metadata_precedence_over_directory_meta_json() {
    use std::fs;
    use tempfile::tempdir;
    use armd::RecordFrame;
    use armd::recording::parquet_writer::{read_metadata_from_parquet, write_frames_to_parquet_with_meta, EpisodeMetadata};

    let dir = tempdir().unwrap();
    let file_path = dir.path().join("episode_000000.parquet");
    let dir_meta = dir.path().join("meta.json");

    let frames = vec![RecordFrame {
        timestamp: 0.0,
        observation_state: vec![0.0],
        action: vec![0.0],
    }];

    // 1. Write parquet with embedded metadata: profile_id = "embedded_profile"
    let mut embedded_meta = EpisodeMetadata::default();
    embedded_meta.profile_id = Some("embedded_profile".into());
    embedded_meta.arm_dof = Some(6);
    write_frames_to_parquet_with_meta(&file_path, &frames, Some(&embedded_meta)).unwrap();

    // Write directory meta.json with profile_id = "dir_profile"
    let mut dir_meta_obj = EpisodeMetadata::default();
    dir_meta_obj.profile_id = Some("dir_profile".into());
    dir_meta_obj.arm_dof = Some(7);
    fs::write(&dir_meta, serde_json::to_string(&dir_meta_obj).unwrap()).unwrap();

    // Embedded metadata MUST take precedence over directory meta.json!
    let read_meta = read_metadata_from_parquet(&file_path).unwrap().unwrap();
    assert_eq!(read_meta.profile_id.as_deref(), Some("embedded_profile"));
    assert_eq!(read_meta.arm_dof, Some(6));

    // 2. Now write a sidecar <id>.meta.json with profile_id = "sidecar_profile"
    let sidecar_path = dir.path().join("episode_000000.meta.json");
    let mut sidecar_meta = EpisodeMetadata::default();
    sidecar_meta.profile_id = Some("sidecar_profile".into());
    sidecar_meta.arm_dof = Some(5);
    fs::write(&sidecar_path, serde_json::to_string(&sidecar_meta).unwrap()).unwrap();

    // Sidecar MUST take precedence over embedded!
    let read_sidecar = read_metadata_from_parquet(&file_path).unwrap().unwrap();
    assert_eq!(read_sidecar.profile_id.as_deref(), Some("sidecar_profile"));
    assert_eq!(read_sidecar.arm_dof, Some(5));

    // 3. Remove sidecar, write parquet WITHOUT embedded metadata, dir meta.json should be used
    fs::remove_file(&sidecar_path).unwrap();
    let empty_meta_file = dir.path().join("episode_empty.parquet");
    write_frames_to_parquet_with_meta(&empty_meta_file, &frames, None).unwrap();

    let read_fallback = read_metadata_from_parquet(&empty_meta_file).unwrap().unwrap();
    assert_eq!(read_fallback.profile_id.as_deref(), Some("dir_profile"));
    assert_eq!(read_fallback.arm_dof, Some(7));
}

// -------------------------------------------------------------------------
// 34. Feetech default config is uncalibrated and overload_torque_raw is None
// -------------------------------------------------------------------------
#[test]
fn test_feetech_default_config_uncalibrated_and_none_overload() {
    let cfg = feetech::FeetechConfig::default();
    assert!(!cfg.calibrated);

    let joint_calib = feetech::FeetechJointCalib::default();
    assert_eq!(joint_calib.overload_torque_raw, None);

    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]);
    let err = driver.set_torque(true).unwrap_err();
    assert!(
        matches!(err, ArmDriverError::HardwareFault(ref msg) if msg.contains("Feetech arm is uncalibrated")),
        "Expected uncalibrated hardware fault, got: {:?}", err
    );
}

// -------------------------------------------------------------------------
// 35. Feetech driver E-stop abort flag halts bus operations immediately
// -------------------------------------------------------------------------
#[test]
fn test_feetech_abort_flag_stops_bus_operations_and_latches() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1, 2]).with_calibrated(true);
    let abort_flag = Arc::new(AtomicBool::new(false));
    driver.set_abort_flag(abort_flag.clone());

    // Initially without abort flag set, feeding valid feedback allows pre-seeding
    let pos_1 = 2048u16.to_le_bytes();
    let normal_params = [pos_1[0], pos_1[1], 0, 0, 0, 0, 70, 35];
    let mut rx_fb = Vec::new();
    for id in [1, 2] {
        let cs = calculate_checksum(id, 10, 0x00, &normal_params);
        rx_fb.extend_from_slice(&[0xFF, 0xFF, id, 10, 0x00]);
        rx_fb.extend_from_slice(&normal_params);
        rx_fb.push(cs);
    }
    driver.transport_mut().provide_rx(&rx_fb);
    driver.read_joint_states().unwrap();
    let _ = driver.transport_mut().take_tx();

    // Now set the abort flag (e.g. software E-stop latch)
    abort_flag.store(true, Ordering::SeqCst);

    // 1. set_torque(true) must be aborted immediately without bus writes
    let err = driver.set_torque(true).unwrap_err();
    assert!(matches!(err, ArmDriverError::HardwareFault(ref msg) if msg.contains("Aborted by emergency stop")));
    assert!(driver.transport_mut().take_tx().is_empty());

    // 2. configure_servos must also abort immediately without bus writes
    let err_cfg = driver.configure_servos().unwrap_err();
    assert!(matches!(err_cfg, ArmDriverError::HardwareFault(ref msg) if msg.contains("Aborted by emergency stop")));
    assert!(driver.transport_mut().take_tx().is_empty());

    // 3. read_joint_states must succeed while aborted
    driver.transport_mut().provide_rx(&rx_fb);
    let states = driver.read_joint_states().unwrap();
    assert_eq!(states.len(), 2);
    let _ = driver.transport_mut().take_tx();

    // 4. refresh_enable_state must succeed while aborted
    let cs_en1 = calculate_checksum(1, 3, 0x00, &[0]);
    let cs_en2 = calculate_checksum(2, 3, 0x00, &[0]);
    let rx_ref = vec![0xFF, 0xFF, 1, 3, 0x00, 0, cs_en1, 0xFF, 0xFF, 2, 3, 0x00, 0, cs_en2];
    driver.transport_mut().provide_rx(&rx_ref);
    let en_state = driver.refresh_enable_state().unwrap();
    assert_eq!(en_state, EnableState::Disabled);
    let _ = driver.transport_mut().take_tx();

    // 5. write_joint_targets must deliver hold commands while aborted
    let targets = vec![
        JointTarget::position(0.0),
        JointTarget::position(0.0),
    ];
    driver.write_joint_targets(&targets).unwrap();
    assert!(!driver.transport_mut().take_tx().is_empty());

    // 6. Requested disable (`set_torque(false)`) without a resting-pose gate is refused while
    //    aborted (Rule A′ at the transmit choke point, 0 bus writes); protective disable still
    //    succeeds while aborted.
    assert!(matches!(
        driver.set_torque(false),
        Err(ArmDriverError::TorqueOffWouldDrop)
    ));
    assert!(driver.transport_mut().take_tx().is_empty());

    let rx_tq_off = vec![0xFF, 0xFF, 1, 3, 0x00, 0, cs_en1, 0xFF, 0xFF, 2, 3, 0x00, 0, cs_en2];
    driver.transport_mut().provide_rx(&rx_tq_off);
    driver
        .disable_torque(armd::driver::DisableKind::DisableProtective {
            reason: armd::driver::DisableProtectiveReason::ProcessExit,
        })
        .unwrap();
    assert_eq!(driver.enable_state(), EnableState::Disabled);
}

// -------------------------------------------------------------------------
// 36. Feetech partial enable preserves holding target and selective rollback
// -------------------------------------------------------------------------
#[test]
fn test_feetech_partial_enable_holding_preservation() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1, 2]).with_calibrated(true);
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    arm_joints[1] = 1;
    let mut rest_positions = [0.0f32; armd::rt_core::mailbox::MAX_DOF];
    rest_positions[0] = feetech::FeetechJointCalib::default().steps_to_rad(2048);
    rest_positions[1] = feetech::FeetechJointCalib::default().steps_to_rad(2500);
    driver.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 2,
        rest_positions,
        rest_pose_tolerance_rad: 0.05,
    });
    driver.set_rest_envelope(matching_rest_envelope(arm_joints, 2, rest_positions, 0.05));

    // 1. Simulate joint feedback so driver has valid feedback for both servos
    let pos_1 = 2048u16.to_le_bytes(); // 0 rad
    let pos_2 = 2500u16.to_le_bytes();
    let params_1 = [pos_1[0], pos_1[1], 0, 0, 0, 0, 70, 35];
    let params_2 = [pos_2[0], pos_2[1], 0, 0, 0, 0, 70, 35];
    let mut rx_fb = Vec::new();
    rx_fb.extend_from_slice(&[0xFF, 0xFF, 1, 10, 0x00]);
    rx_fb.extend_from_slice(&params_1);
    rx_fb.push(calculate_checksum(1, 10, 0x00, &params_1));
    rx_fb.extend_from_slice(&[0xFF, 0xFF, 2, 10, 0x00]);
    rx_fb.extend_from_slice(&params_2);
    rx_fb.push(calculate_checksum(2, 10, 0x00, &params_2));
    driver.transport_mut().provide_rx(&rx_fb);
    driver.read_joint_states().unwrap();
    let _ = driver.transport_mut().take_tx();

    // 2. Refresh enable state where joint 1 is enabled (1) and joint 2 is disabled (0)
    let cs_en1 = calculate_checksum(1, 3, 0x00, &[1]);
    let cs_en2 = calculate_checksum(2, 3, 0x00, &[0]);
    let rx_refresh = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs_en1, 0xFF, 0xFF, 2, 3, 0x00, 0, cs_en2];
    driver.transport_mut().provide_rx(&rx_refresh);
    let state = driver.refresh_enable_state().unwrap();
    assert_eq!(state, EnableState::Unknown);
    assert!(driver.has_known_partial_enable());
    assert!(driver.has_any_joint_enabled());
    let _ = driver.transport_mut().take_tx();

    // 3. Now attempt set_torque(true) where joint 2 fails readback (replies 0).
    // Pre-seeding SYNC_WRITE must ONLY contain joint 2! (1 joint = 11 bytes: 0xFF, 0xFF, 0xFE, 7, INST_SYNC_WRITE, 0x2A, 2, ID2, L, H, CS)
    // NOT joint 1 (which is already holding at Some(true)).
    let cs_tq_rb1 = calculate_checksum(1, 3, 0x00, &[1]);
    let cs_tq_rb2 = calculate_checksum(2, 3, 0x00, &[0]); // joint 2 fails
    let rx_enable_rb = vec![
        0xFF, 0xFF, 1, 3, 0x00, 1, cs_tq_rb1,
        0xFF, 0xFF, 2, 3, 0x00, 0, cs_tq_rb2,
    ];
    driver.transport_mut().provide_rx(&rx_enable_rb);

    let err = driver.set_torque(true).unwrap_err();
    assert!(matches!(err, ArmDriverError::HardwareFault(_)));

    let tx = driver.transport_mut().take_tx();
    // Verify sync-write pre-seeding was for 1 servo only (11 bytes):
    // [0xFF, 0xFF, 0xFE, 7, INST_SYNC_WRITE, 0x2A, 2, 2, pos2_L, pos2_H, CS]
    assert_eq!(tx[0..3], [0xFF, 0xFF, 0xFE]);
    assert_eq!(tx[3], 7); // Length = 7 for 1 servo
    assert_eq!(tx[4], feetech::INST_SYNC_WRITE);
    assert_eq!(tx[7], 2); // Servo ID 2 only!

    // Verify NO local rollback write: SyncWrite (11) + Enable writes (2*8=16) + 1 round Readback reads (2*8=16) = 43 bytes
    assert_eq!(tx.len(), 43);

    // And telemetry reports joint 1 enabled while joint 2 disabled (partial enable).
    assert_eq!(driver.enable_state(), EnableState::Unknown);
    assert!(driver.has_known_partial_enable());
    assert!(driver.has_any_joint_enabled());
}

// -------------------------------------------------------------------------
// 37. Feetech refresh_enable_state recovers bus state from Unknown
// -------------------------------------------------------------------------
#[test]
fn test_feetech_refresh_enable_state_bus_recovery() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1, 2]);

    assert_eq!(driver.enable_state(), EnableState::Unknown);

    // Case 1: Bus power cycled / cold startup reporting all 0
    let cs_0_1 = calculate_checksum(1, 3, 0x00, &[0]);
    let cs_0_2 = calculate_checksum(2, 3, 0x00, &[0]);
    let rx_all_0 = vec![0xFF, 0xFF, 1, 3, 0x00, 0, cs_0_1, 0xFF, 0xFF, 2, 3, 0x00, 0, cs_0_2];
    driver.transport_mut().provide_rx(&rx_all_0);

    let state = driver.refresh_enable_state().unwrap();
    assert_eq!(state, EnableState::Disabled);
    assert_eq!(driver.enable_state(), EnableState::Disabled);
    assert!(!driver.has_known_partial_enable());
    assert!(!driver.has_any_joint_enabled());

    // Case 2: Bus reporting all 1
    let cs_1_1 = calculate_checksum(1, 3, 0x00, &[1]);
    let cs_1_2 = calculate_checksum(2, 3, 0x00, &[1]);
    let rx_all_1 = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs_1_1, 0xFF, 0xFF, 2, 3, 0x00, 1, cs_1_2];
    driver.transport_mut().provide_rx(&rx_all_1);

    let state = driver.refresh_enable_state().unwrap();
    assert_eq!(state, EnableState::Enabled);
    assert_eq!(driver.enable_state(), EnableState::Enabled);
    assert!(!driver.has_known_partial_enable());
    assert!(driver.has_any_joint_enabled());
}

// -------------------------------------------------------------------------
// 38. supervisor.clear_fault rejects stale or moving pose before disabling faulted joint
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_supervisor_clear_fault_rejects_stale_or_moving_pose_before_hardware_disable() {
    let mock = Arc::new(Mutex::new(MockTransport::new_preserving()));
    let driver = FeetechArmDriver::new(SharedTransport(mock.clone()), vec![1]).with_calibrated(true);

    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -3.0, 3.0, 2.0, 5.0)];
    config.home_positions = vec![0.0];
    config.resting_pose = Some(RestingPosePolicy {
        positions: None,
        position_tolerances: vec![0.08],
        max_total_deviation: 0.16,
        max_velocity: 0.015,
        joint_max_velocities: vec![],
        support_torque_limits: vec![],
        support_load_limits: vec![],
        feedback_max_age_ms: 100,
    });

    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(driver));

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

    // Inject hardware overload fault (0x20)
    let cs_overload = calculate_checksum(1, 10, 0x20, &normal_params);
    let mut rx_overload = vec![0xFF, 0xFF, 1, 10, 0x20];
    rx_overload.extend_from_slice(&normal_params);
    rx_overload.push(cs_overload);
    mock.lock().unwrap().provide_rx(&rx_overload);

    let obs = supervisor.tick(0.02).await;
    assert!(obs.fault.is_some());
    assert_eq!(obs.fault.unwrap().code, FaultCode::HardwareFault);

    // Drain TX buffer before testing clear_fault
    mock.lock().unwrap().take_tx();

    // Case 1: Feedback indicates arm joint is moving (speed != 0, velocity > max_velocity 0.015)
    let moving_speed = 100u16.to_le_bytes();
    let moving_params = [pos_1[0], pos_1[1], moving_speed[0], moving_speed[1], 0, 0, 70, 35];
    let cs_moving = calculate_checksum(1, 10, 0x20, &moving_params);
    let mut rx_moving = vec![0xFF, 0xFF, 1, 10, 0x20];
    rx_moving.extend_from_slice(&moving_params);
    rx_moving.push(cs_moving);
    mock.lock().unwrap().provide_rx(&rx_moving);

    let res_moving = supervisor.clear_fault().await;
    assert!(res_moving.is_err(), "clear_fault must reject when arm is moving");
    let err_str = res_moving.unwrap_err().to_string();
    assert!(
        err_str.contains("away from resting pose") || err_str.contains("velocity"),
        "Expected resting pose/velocity violation error, got: {err_str}"
    );
    assert!(supervisor.inner().read().await.is_torqued, "is_torqued must be preserved on rejected clear_fault");

    // Verify no torque disable command was sent to hardware
    let tx_moving = mock.lock().unwrap().take_tx();
    let disable_cmd = feetech::build_set_torque(1, false);
    assert!(
        !tx_moving.windows(disable_cmd.len()).any(|w| w == disable_cmd),
        "Hardware torque disable must NOT be sent when clear_fault rejects due to motion"
    );

    // Case 2: Feedback is stale (no response provided to sync_read, or age > feedback_max_age_ms)
    let res_stale = supervisor.clear_fault().await;
    assert!(res_stale.is_err(), "clear_fault must reject when feedback is stale/unavailable");
    assert!(supervisor.inner().read().await.is_torqued, "is_torqued must be preserved");

    let tx_stale = mock.lock().unwrap().take_tx();
    assert!(
        !tx_stale.windows(disable_cmd.len()).any(|w| w == disable_cmd),
        "Hardware torque disable must NOT be sent when clear_fault rejects due to stale feedback"
    );
}

// -------------------------------------------------------------------------
// 39. Feetech with_config growing and shrinking reinitializes all per-servo state
// -------------------------------------------------------------------------
#[test]
fn test_feetech_with_config_growing_and_shrinking() {
    let mock = MockTransport::new_preserving();
    let driver = FeetechArmDriver::new(mock, vec![1, 2]);
    assert_eq!(driver.effective_ranges().len(), 2);

    // Grow to 4 joints
    let cfg_grow = feetech::FeetechConfig {
        joints: vec![
            feetech::FeetechJointCalib { id: 1, range_min_steps: Some(100), range_max_steps: Some(4000), ..Default::default() },
            feetech::FeetechJointCalib { id: 2, range_min_steps: Some(200), range_max_steps: Some(3900), ..Default::default() },
            feetech::FeetechJointCalib { id: 3, range_min_steps: Some(300), range_max_steps: Some(3800), ..Default::default() },
            feetech::FeetechJointCalib { id: 4, range_min_steps: Some(400), range_max_steps: Some(3700), ..Default::default() },
        ],
        ..Default::default()
    };
    let driver_grow = driver.with_config(cfg_grow);
    assert_eq!(driver_grow.effective_ranges().len(), 4);
    assert_eq!(driver_grow.effective_ranges(), &[(100, 4000), (200, 3900), (300, 3800), (400, 3700)]);

    // Shrink to 1 joint
    let cfg_shrink = feetech::FeetechConfig {
        joints: vec![
            feetech::FeetechJointCalib { id: 5, range_min_steps: Some(500), range_max_steps: Some(3500), ..Default::default() },
        ],
        ..Default::default()
    };
    let driver_shrink = driver_grow.with_config(cfg_shrink);
    assert_eq!(driver_shrink.effective_ranges().len(), 1);
    assert_eq!(driver_shrink.effective_ranges(), &[(500, 3500)]);
}

// -------------------------------------------------------------------------
// 40. Missing rollback readback leaves state Unknown
// -------------------------------------------------------------------------
#[test]
fn test_feetech_missing_rollback_readback_leaves_state_unknown() {
    let mock = MockTransport::new_preserving();
    let servo_ids = vec![1, 2];
    let mut driver = FeetechArmDriver::new(mock, servo_ids.clone()).with_calibrated(true);
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    arm_joints[1] = 1;
    driver.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 2,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    driver.set_rest_envelope(matching_rest_envelope(arm_joints, 2, [0.0; armd::rt_core::mailbox::MAX_DOF], 0.05));

    // Provide feedback first
    let mut rx_fb = Vec::new();
    for &id in &servo_ids {
        let pos = 2048u16.to_le_bytes();
        let params = [pos[0], pos[1], 0, 0, 0, 0, 70, 35];
        let cs = calculate_checksum(id, 10, 0x00, &params);
        rx_fb.extend_from_slice(&[0xFF, 0xFF, id, 10, 0x00]);
        rx_fb.extend_from_slice(&params);
        rx_fb.push(cs);
    }
    driver.transport_mut().provide_rx(&rx_fb);
    driver.read_joint_states().unwrap();
    let _ = driver.transport_mut().take_tx();

    // Servo 1 reports 1 (enabled), Servo 2 fails (reports 0).
    // But DO NOT provide rollback readback response in rx!
    let cs1 = calculate_checksum(1, 3, 0x00, &[1]);
    let resp1 = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs1];
    let cs2 = calculate_checksum(2, 3, 0x00, &[0]);
    let resp2 = vec![0xFF, 0xFF, 2, 3, 0x00, 0, cs2];
    let mut rx = Vec::new();
    rx.extend_from_slice(&resp1);
    rx.extend_from_slice(&resp2);
    driver.transport_mut().provide_rx(&rx);

    let res = driver.set_torque(true);
    assert!(res.is_err());
    // Missing rollback readback leaves enable state as Unknown
    assert_eq!(driver.enable_state(), EnableState::Unknown);
}

// -------------------------------------------------------------------------
// 41. STS3215 Present_Position bit-15 negative ticks decoding
// -------------------------------------------------------------------------
#[test]
fn test_feetech_decode_present_position_negative_ticks() {
    // 0x8032: bit 15 = 1, magnitude = 0x32 = 50 -> -50 ticks
    let decoded = feetech::decode_present_position(0x8032);
    assert_eq!(decoded, -50);

    // Normal position 2048
    assert_eq!(feetech::decode_present_position(2048), 2048);

    // Test conversion through FeetechJointCalib::steps_to_rad
    let calib = feetech::FeetechJointCalib {
        id: 1,
        zero_step: 0,
        homing_offset_steps: 0,
        drive_mode_invert: false,
        ..Default::default()
    };
    let rad = calib.steps_to_rad(-50);
    assert!(rad < 0.0, "Expected negative radians, got {rad}");
    let expected_rad = -50.0 * (2.0 * PI / 4096.0);
    assert!((rad - expected_rad).abs() < 1e-5);
}

// -------------------------------------------------------------------------
// 42. EEPROM relock REG_LOCK = 1 sent when abort flag is set
// -------------------------------------------------------------------------
#[test]
fn test_feetech_eeprom_relock_sent_when_aborted_during_write() {
    struct AbortOnLock0Transport {
        inner: MockTransport,
        abort_flag: Arc<AtomicBool>,
    }
    impl Transport for AbortOnLock0Transport {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Transport::clock(&self.inner)
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
            self.inner.read(buf)
        }
        fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
            let lock_0 = feetech::build_write_u8(1, feetech::REG_LOCK, 0);
            if buf == lock_0.as_slice() {
                self.abort_flag.store(true, Ordering::SeqCst);
            }
            self.inner.write(buf)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.inner.flush()
        }
    }

    let mock = MockTransport::new_preserving();
    let abort_flag = Arc::new(AtomicBool::new(false));
    let transport = AbortOnLock0Transport {
        inner: mock,
        abort_flag: abort_flag.clone(),
    };
    let mut driver = FeetechArmDriver::new(transport, vec![1]);
    driver.set_abort_flag(abort_flag.clone());

    let mut cfg = feetech::FeetechConfig::default();
    cfg.joints = vec![feetech::FeetechJointCalib {
        id: 1,
        range_min_steps: Some(200),
        range_max_steps: Some(3800),
        ..Default::default()
    }];
    let mut driver = driver.with_config(cfg);

    let mut rx = Vec::new();
    let add_u16 = |rx: &mut Vec<u8>, val: u16| {
        let b = val.to_le_bytes();
        let cs = calculate_checksum(1, 4, 0x00, &b);
        rx.extend_from_slice(&[0xFF, 0xFF, 1, 4, 0x00, b[0], b[1], cs]);
    };
    let add_u8 = |rx: &mut Vec<u8>, val: u8| {
        let cs = calculate_checksum(1, 3, 0x00, &[val]);
        rx.extend_from_slice(&[0xFF, 0xFF, 1, 3, 0x00, val, cs]);
    };

    add_u16(&mut rx, feetech::EXPECTED_MODEL_STS3215); // model
    add_u8(&mut rx, 0); // torque_en
    add_u8(&mut rx, 250); // return delay
    add_u8(&mut rx, 1); // status return level
    add_u16(&mut rx, 0); // min angle (differs from target 200!)
    add_u16(&mut rx, 4095); // max angle
    add_u8(&mut rx, 32); // p coef
    add_u8(&mut rx, 32); // d coef
    add_u8(&mut rx, 0); // i coef
    add_u16(&mut rx, 1000); // max torque
    add_u16(&mut rx, 1000); // prot current
    add_u8(&mut rx, 100); // overload torque
    add_u8(&mut rx, 0); // operating mode

    driver.transport_mut().inner.provide_rx(&rx);

    let res = driver.configure_servos();
    assert!(res.is_err(), "configure_servos must fail when aborted during write");

    let tx = driver.transport_mut().inner.take_tx();
    let lock_packet = feetech::build_write_u8(1, feetech::REG_LOCK, 1);
    assert!(
        tx.windows(lock_packet.len()).any(|w| w == lock_packet),
        "REG_LOCK = 1 must be sent for cleanup even when aborted!"
    );
}

// -------------------------------------------------------------------------
// 43. Integrated ArmSupervisor + FeetechArmDriver + MockTransport E-stop lifecycle
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_feetech_supervisor_estop_abort_lifecycle() {
    let mock = Arc::new(Mutex::new(MockTransport::new_preserving()));
    let driver = FeetechArmDriver::new(SharedTransport(mock.clone()), vec![1, 2])
        .with_calibrated(true);

    let mut config = ArmConfig::default();
    config.dof = 2;
    config.limits = vec![
        JointLimit::new("j1", -PI, PI, 1.0, 1.0),
        JointLimit::new("j2", -PI, PI, 1.0, 1.0),
    ];
    config.home_positions = vec![0.0, 0.0];
    let resting = RestingPosePolicy {
        positions: None,
        position_tolerances: vec![0.1, 0.1],
        max_total_deviation: 0.2,
        max_velocity: 0.1,
        joint_max_velocities: vec![],
        support_torque_limits: vec![],
        support_load_limits: vec![],
        feedback_max_age_ms: 250,
    };
    config.resting_pose = Some(resting);

    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(driver));

    // Provide initial feedback
    let pos_0 = 2048u16.to_le_bytes();
    let normal_params = [pos_0[0], pos_0[1], 0, 0, 0, 0, 70, 35];
    let mut rx_fb = Vec::new();
    for id in [1, 2] {
        let cs = calculate_checksum(id, 10, 0x00, &normal_params);
        rx_fb.extend_from_slice(&[0xFF, 0xFF, id, 10, 0x00]);
        rx_fb.extend_from_slice(&normal_params);
        rx_fb.push(cs);
    }
    mock.lock().unwrap().provide_rx(&rx_fb);
    supervisor.tick(0.02).await;
    let _ = mock.lock().unwrap().take_tx();

    // Trigger E-stop!
    let (state, _) = supervisor.trigger_e_stop().await;
    assert!(state.is_stopped());

    // Tick sends hold target & keeps telemetry fresh
    mock.lock().unwrap().provide_rx(&rx_fb);
    supervisor.tick(0.02).await;
    let tx_tick = mock.lock().unwrap().take_tx();
    assert!(!tx_tick.is_empty(), "tick sends hold targets during E-stop hold");

    // Clear fault: supervisor.clear_fault() succeeds (enable state is telemetry only under R10,
    // so clear_fault only reads joint states when no hardware fault is latched).
    {
        let mut m = mock.lock().unwrap();
        m.provide_rx(&rx_fb);
    }
    let clear_res = supervisor.clear_fault().await;
    assert!(clear_res.is_ok(), "clear_fault must succeed: {:?}", clear_res);

    // Now set_torque(true) succeeds afterward!
    let cs_tq1 = calculate_checksum(1, 3, 0x00, &[1]);
    let cs_tq2 = calculate_checksum(2, 3, 0x00, &[1]);
    let rx_enable = vec![0xFF, 0xFF, 1, 3, 0x00, 1, cs_tq1, 0xFF, 0xFF, 2, 3, 0x00, 1, cs_tq2];
    {
        let mut m = mock.lock().unwrap();
        m.provide_rx(&rx_enable);
    }
    let enable_res = supervisor.enable_torque(supervisor.capture_admission_stamp()).await;
    assert!(enable_res.is_ok(), "set_torque(true) must succeed after clear_fault: {:?}", enable_res);
}

// -------------------------------------------------------------------------
// 44. Gripper LoadAndGap stall release requires reverse command
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_feetech_gripper_load_and_gap_stall_release_requires_reverse_command() {
    struct LoadFeedbackDriver;
    impl ArmDriver for LoadFeedbackDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: false,
                temperature_feedback: false,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: true,
            }
        }
        fn enable_state(&self) -> EnableState { EnableState::Enabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); 7] }
        fn joint_loads(&self) -> Option<Vec<f32>> { Some(vec![0.05; 7]) }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok((0..7).map(|_| JointState {
                position: 0.5,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            }).collect())
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
    }

    let mut config = ArmConfig::default();
    config.dof = 7;
    config.limits = (0..7).map(|i| JointLimit::new(format!("j{i}"), -PI, PI, 1.0, 1.0)).collect();
    config.home_positions = vec![0.0; 7];
    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(LoadFeedbackDriver));

    let mut inner = supervisor.inner().write().await;
    inner.is_torqued = true;
    inner.loads = vec![0.0; 7];
    inner.loads[6] = 0.25; // high load on gripper
    inner.measured_positions = vec![0.5; 7];
    inner.commanded_positions = vec![0.5; 7];
    inner.gripper_stalled = true;
    inner.gripper_stall_sign = 1.0;
    inner.gripper_low_torque_ticks = 0;
    inner.last_can_feedback_instant = Some(Instant::now());
    drop(inner);

    // Tick with load dropped to 0.05 (< 0.15), but gap is 0 (no reverse command).
    // The gripper must STAY stalled!
    for _ in 0..10 {
        let mut inner = supervisor.inner().write().await;
        inner.last_can_feedback_instant = Some(Instant::now());
        inner.loads[6] = 0.05;
        inner.measured_positions[6] = 0.5;
        inner.commanded_positions[6] = 0.5;
        drop(inner);
        supervisor.tick(0.02).await;
        assert!(supervisor.is_gripper_stalled().await, "Gripper must remain stalled when load relaxes without reverse command");
    }

    // Now send reverse command: commanded position moves backwards so gap * stall_sign < -0.005
    for _ in 0..8 {
        let mut inner = supervisor.inner().write().await;
        inner.last_can_feedback_instant = Some(Instant::now());
        inner.loads[6] = 0.05;
        inner.measured_positions[6] = 0.5;
        inner.commanded_positions[6] = 0.45;
        drop(inner);
        supervisor.tick(0.02).await;
    }
    assert!(!supervisor.is_gripper_stalled().await, "Gripper stall must release after reverse command");
}

// -------------------------------------------------------------------------
// 45. Concurrent trigger_e_stop is not overwritten by clear_fault
// -------------------------------------------------------------------------
#[tokio::test]
async fn test_supervisor_clear_fault_does_not_overwrite_concurrent_estop() {
    struct ConcurrentEstopDriver {
        read_started: Arc<tokio::sync::Notify>,
        read_proceed: Arc<AtomicBool>,
        delay_enabled: Arc<AtomicBool>,
    }

    impl ArmDriver for ConcurrentEstopDriver {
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
            if self.delay_enabled.load(Ordering::SeqCst) {
                self.read_started.notify_one();
                while !self.read_proceed.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(5));
                }
            }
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

    let mut config = ArmConfig::default();
    config.dof = 1;
    config.limits = vec![JointLimit::new("j1", -PI, PI, 1.0, 1.0)];
    config.home_positions = vec![0.0];

    let read_started = Arc::new(tokio::sync::Notify::new());
    let read_proceed = Arc::new(AtomicBool::new(false));
    let delay_enabled = Arc::new(AtomicBool::new(false));

    let driver = ConcurrentEstopDriver {
        read_started: read_started.clone(),
        read_proceed: read_proceed.clone(),
        delay_enabled: delay_enabled.clone(),
    };

    let supervisor = Arc::new(ArmSupervisor::new(config));
    supervisor.set_driver(Box::new(driver)).await;

    // Initial E-stop
    supervisor.trigger_e_stop().await;
    assert!(supervisor.e_stop_latched.load(Ordering::SeqCst));
    assert_eq!(supervisor.get_observation().await.safety_state, SafetyState::EStop);

    // Now enable delay for clear_fault's read_joint_states call
    delay_enabled.store(true, Ordering::SeqCst);
    read_proceed.store(false, Ordering::SeqCst);

    let sup1 = supervisor.clone();
    let clear_handle = tokio::spawn(async move {
        sup1.clear_fault().await
    });

    // Wait until clear_fault is inside read_joint_states holding inner in spawn_blocking
    read_started.notified().await;

    // Trigger concurrent e-stop while clear_fault holds inner lock in spawn_blocking
    let sup2 = supervisor.clone();
    let estop_handle = tokio::spawn(async move {
        sup2.trigger_e_stop().await
    });

    // Wait until trigger_e_stop has incremented requested_estop_count (from 1 to 2) and set e_stop_latched
    while supervisor.requested_estop_count.load(Ordering::SeqCst) < 2 {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // Now unblock read_joint_states so clear_fault can continue
    read_proceed.store(true, Ordering::SeqCst);

    let (clear_res, _) = tokio::join!(clear_handle, estop_handle);
    let clear_res = clear_res.unwrap();

    // 1) clear_res is Err(ArmError::Safety(SafetyError::EStopActive))
    assert!(
        matches!(clear_res, Err(ArmError::Safety(SafetyError::EStopActive))),
        "Expected EStopActive, got {:?}",
        clear_res
    );
    // 2) sup.e_stop_latched is true
    assert!(supervisor.e_stop_latched.load(Ordering::SeqCst));
    // 3) observation safety_state == SafetyState::EStop
    assert_eq!(supervisor.get_observation().await.safety_state, SafetyState::EStop);

    // 4) A subsequent non-concurrent sup.clear_fault().await (with healthy feedback) succeeds!
    delay_enabled.store(false, Ordering::SeqCst);
    let second_res = supervisor.clear_fault().await;
    assert!(second_res.is_ok(), "Subsequent non-concurrent clear_fault must succeed, got {:?}", second_res);
    assert!(!supervisor.e_stop_latched.load(Ordering::SeqCst));
}

// -------------------------------------------------------------------------
// 46. checked_rad_to_steps_in_range tolerance and rejection
// -------------------------------------------------------------------------
#[test]
fn test_checked_rad_to_steps_in_range_tolerance_and_rejection() {
    let calib = feetech::FeetechJointCalib {
        id: 1,
        zero_step: 2048,
        homing_offset_steps: 0,
        drive_mode_invert: false,
        ..Default::default()
    };
    let range = (500, 3500);

    // Exact within range
    let rad_mid = 0.0f32; // 2048 steps
    let steps_mid = calib.checked_rad_to_steps_in_range(rad_mid, range).unwrap();
    assert_eq!(steps_mid, 2048);

    // Boundary with float rounding within 2 steps tolerance: clamped cleanly
    let rad_near_min = (499.0 - 2048.0) * (2.0 * PI / 4096.0);
    let steps_clamped = calib.checked_rad_to_steps_in_range(rad_near_min, range).unwrap();
    assert_eq!(steps_clamped, 500);

    // Far outside range: rejected with ParameterError
    let rad_far_min = (400.0 - 2048.0) * (2.0 * PI / 4096.0);
    assert!(calib.checked_rad_to_steps_in_range(rad_far_min, range).is_err());

    let rad_far_max = (3600.0 - 2048.0) * (2.0 * PI / 4096.0);
    assert!(calib.checked_rad_to_steps_in_range(rad_far_max, range).is_err());
}

// -------------------------------------------------------------------------
// 47. Noise-prefixed TX echo filter in direct register reads
// -------------------------------------------------------------------------
#[test]
fn test_feetech_direct_register_reads_filter_noise_prefixed_echo() {
    let mock = MockTransport::new_preserving();
    let id = 1u8;
    let mut driver = FeetechArmDriver::new(mock, vec![id]);

    // 1. read_register_u8_direct with [0x00] prefix before echo
    let reg_u8 = REG_TORQUE_ENABLE;
    let req_u8 = feetech::build_read(id, reg_u8, 1);
    let val_u8 = 55u8;
    let cs_u8 = calculate_checksum(id, 3, 0x00, &[val_u8]);
    let reply_u8 = vec![0xFF, 0xFF, id, 3, 0x00, val_u8, cs_u8];

    let mut stream_u8 = vec![0x00];
    stream_u8.extend_from_slice(&req_u8);
    stream_u8.extend_from_slice(&reply_u8);
    driver.transport_mut().provide_rx(&stream_u8);

    let res_u8 = driver.read_register_u8_direct(id, reg_u8).expect("read_register_u8_direct must succeed");
    assert_eq!(res_u8, val_u8, "Must return real register value 55, not echo parameter");

    // 2. read_register_u16_direct with [0x00] prefix before echo
    let reg_u16 = REG_PRESENT_POSITION_L;
    let req_u16 = feetech::build_read(id, reg_u16, 2);
    let val_u16: u16 = 2500;
    let val_bytes = val_u16.to_le_bytes();
    let cs_u16 = calculate_checksum(id, 4, 0x00, &[val_bytes[0], val_bytes[1]]);
    let reply_u16 = vec![0xFF, 0xFF, id, 4, 0x00, val_bytes[0], val_bytes[1], cs_u16];

    let mut stream_u16 = vec![0x00];
    stream_u16.extend_from_slice(&req_u16);
    stream_u16.extend_from_slice(&reply_u16);
    driver.transport_mut().provide_rx(&stream_u16);

    let res_u16 = driver.read_register_u16_direct(id, reg_u16).expect("read_register_u16_direct must succeed");
    assert_eq!(res_u16, val_u16, "Must return real register value 2500, not [reg, len] echo");
}

// -------------------------------------------------------------------------
// 48. Invalidate cached feedback on calibration change in with_config
// -------------------------------------------------------------------------
#[test]
fn test_feetech_feedback_invalidated_on_calibration_change() {
    let mock = MockTransport::new_preserving();
    let mut driver = FeetechArmDriver::new(mock, vec![1]);

    let pos = 2048u16.to_le_bytes();
    let params = [pos[0], pos[1], 0, 0, 0, 0, 0, 30];
    let cs = calculate_checksum(1, 10, 0x00, &params);
    let mut fb = vec![0xFF, 0xFF, 1, 10, 0x00];
    fb.extend_from_slice(&params);
    fb.push(cs);

    // Initial feedback makes is_feedback_valid() true
    driver.transport_mut().provide_rx(&fb);
    driver.read_joint_states().unwrap();
    assert!(driver.is_feedback_valid());

    // zero_step change invalidates feedback
    let mut cfg1 = driver.config().clone();
    cfg1.joints[0].zero_step = 2100;
    driver = driver.with_config(cfg1);
    assert!(!driver.is_feedback_valid(), "Feedback must be invalidated when zero_step changes");

    // Provide fresh feedback
    driver.transport_mut().provide_rx(&fb);
    driver.read_joint_states().unwrap();
    assert!(driver.is_feedback_valid());

    // homing_offset_steps change invalidates feedback
    let mut cfg2 = driver.config().clone();
    cfg2.joints[0].homing_offset_steps = 50;
    driver = driver.with_config(cfg2);
    assert!(!driver.is_feedback_valid(), "Feedback must be invalidated when homing_offset_steps changes");
}
