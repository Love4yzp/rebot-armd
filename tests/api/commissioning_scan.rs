use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::http::{header, Method, Request, StatusCode};
use serde_json::Value;
use tower::ServiceExt;

use armd::diagnostics::alloc::AllocCounts;
use armd::driver::zero_offset::ZeroOffsetDriver;
use armd::driver::{
    ArmDriver, DamiaoArmDriver, FashionStarArmDriver, FeetechArmDriver, RobStrideArmDriver,
};
use armd::protocol::damiao;
use armd::protocol::fashionstar::{
    self, FashionStarModelCheckConfig, CMD_PING, CMD_QUERY_SERVO_ANGLE, CMD_QUERY_STATUS,
    FASHIONSTAR_RESPONSE_HEADER,
};
use armd::protocol::feetech;
use armd::protocol::robstride::{
    self, build_feedback_extended_id_with_mode, build_get_device_id_frame,
    build_get_device_id_reply_frame, build_param_read_frame, build_param_read_reply_frame,
    float_to_uint, RobStrideDriverConfig, RobStrideJointConfig, RobStrideLimits,
    RobStrideModeStatus, RobStrideModel, RobStrideParamValue, PARAM_VBUS, TYPE_GET_DEVICE_ID,
    TYPE_PARAM_READ,
};
use armd::rt_core::executor::ExecutorConfig;
use armd::transport::{
    CanFrame, CanRxTime, CanTransport, DriverClock, MockCanTransport, MockClock, MockTransport,
    Transport, TransportError,
};
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn load_profile(rel: &str) -> ArmConfig {
    let mut cfg = ArmConfig::from_profile_file(repo_root().join(rel)).unwrap();
    cfg.validate().unwrap();
    cfg
}

fn default_config_dof(dof: usize) -> ArmConfig {
    let mut cfg = ArmConfig::default();
    cfg.dof = dof;
    cfg.joint_names = (1..=dof).map(|i| format!("joint_{i}")).collect();
    cfg.limits = (1..=dof)
        .map(|i| armd::JointLimit::new(format!("joint_{i}"), -2.0, 2.0, 2.0, 5.0))
        .collect();
    cfg.home_positions = vec![0.0; dof];
    cfg.validate().unwrap();
    cfg
}

#[derive(Clone, Default)]
struct SharedCan(Arc<Mutex<MockCanTransport>>);

impl SharedCan {
    fn with_mock(mock: MockCanTransport) -> Self {
        Self(Arc::new(Mutex::new(mock)))
    }
}

impl CanTransport for SharedCan {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        CanTransport::clock(&*self.0.lock().unwrap())
    }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        self.0.lock().unwrap().transmit(frame)
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.0.lock().unwrap().receive()
    }
    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        self.0.lock().unwrap().receive_timestamped()
    }
    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        self.0.lock().unwrap().receive_with_rx_time()
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        self.0.lock().unwrap().flush()
    }
    fn supports_bounded_flush(&self) -> bool {
        self.0.lock().unwrap().supports_bounded_flush()
    }
    fn flush_is_noop(&self) -> bool {
        self.0.lock().unwrap().flush_is_noop()
    }
    fn supports_nonblocking_rt(&self) -> bool {
        self.0.lock().unwrap().supports_nonblocking_rt()
    }
}

#[derive(Clone, Default)]
struct SharedSerial(Arc<Mutex<MockTransport>>);

impl SharedSerial {
    fn with_mock(mock: MockTransport) -> Self {
        Self(Arc::new(Mutex::new(mock)))
    }
}

impl Transport for SharedSerial {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Transport::clock(&*self.0.lock().unwrap())
    }
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        self.0.lock().unwrap().read(buf)
    }
    fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        self.0.lock().unwrap().write(buf)
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        self.0.lock().unwrap().flush()
    }
    fn clears_input_buffer(&self) -> bool {
        self.0.lock().unwrap().clears_input_buffer()
    }
}

fn robstride_type2_feedback(
    motor_id: u8,
    host_id: u8,
    pos: f32,
    temp_c: f32,
    limits: &RobStrideLimits,
) -> CanFrame {
    let p_int = float_to_uint(pos, limits.p_min, limits.p_max, 16);
    let v_int = float_to_uint(0.0, limits.v_min, limits.v_max, 16);
    let kp_int = 0u16;
    let kd_int = 0u16;
    let temp_raw = (temp_c * 10.0).round() as u16;
    let _ = (kp_int, kd_int);
    let t_int = float_to_uint(0.0, limits.t_min, limits.t_max, 16);
    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&p_int.to_be_bytes());
    data[2..4].copy_from_slice(&v_int.to_be_bytes());
    data[4..6].copy_from_slice(&t_int.to_be_bytes());
    data[6..8].copy_from_slice(&temp_raw.to_be_bytes());
    let ext_id =
        build_feedback_extended_id_with_mode(RobStrideModeStatus::Reset, 0, motor_id, host_id);
    CanFrame::new_extended(ext_id, &data).unwrap()
}

fn damiao_feedback_frame(motor_id: u16, pos: f32, temp_mos: u8, state: u8) -> CanFrame {
    let lim = damiao::DamiaoLimits::default();
    let p_int = damiao::float_to_uint(pos, lim.p_min, lim.p_max, 16);
    let v_int = damiao::float_to_uint(0.0, lim.v_min, lim.v_max, 12);
    let t_int = damiao::float_to_uint(0.0, lim.t_min, lim.t_max, 12);
    let mut data = [0u8; 8];
    data[0] = ((state & 0x0F) << 4) | ((motor_id as u8) & 0x0F);
    data[1] = (p_int >> 8) as u8;
    data[2] = (p_int & 0xFF) as u8;
    data[3] = (v_int >> 4) as u8;
    data[4] = (((v_int & 0x0F) << 4) | (t_int >> 8)) as u8;
    data[5] = (t_int & 0xFF) as u8;
    data[6] = temp_mos;
    data[7] = temp_mos;
    CanFrame::new_standard(0x10 + motor_id, &data).unwrap()
}

fn damiao_register_reply_frame(motor_id: u16, rid: u8, val: u32) -> CanFrame {
    let [id_l, id_h] = motor_id.to_le_bytes();
    let [d0, d1, d2, d3] = val.to_le_bytes();
    CanFrame::new_standard(
        0x10 + motor_id,
        &[id_l, id_h, damiao::REG_READ, rid, d0, d1, d2, d3],
    )
    .unwrap()
}

fn feetech_read_u8_response(id: u8, val: u8) -> Vec<u8> {
    let len = 3u8; // err + 1 param + checksum
    let err = 0u8;
    let sum = feetech::calculate_checksum(id, len, err, &[val]);
    vec![0xFF, 0xFF, id, len, err, val, sum]
}

fn fashionstar_response(id: u8, cmd_id: u8, content: &[u8]) -> Vec<u8> {
    fashionstar::build_packet_with_header(FASHIONSTAR_RESPONSE_HEADER, id, cmd_id, content)
}

fn fashionstar_status_content(voltage_mv: u16, temp_c: u8, current_ma: u16, status: u8) -> [u8; 6] {
    let [v0, v1] = voltage_mv.to_le_bytes();
    let [c0, c1] = current_ma.to_le_bytes();
    [v0, v1, temp_c, c0, c1, status]
}

fn shared_serial_bounded_read(
    t: &mut SharedSerial,
    buf: &mut [u8],
) -> Result<usize, TransportError> {
    match t.read(buf) {
        Ok(n) => Ok(n),
        Err(TransportError::Timeout | TransportError::WouldBlock) => Ok(0),
        Err(e) => Err(e),
    }
}

fn shared_serial_bounded_write(
    t: &mut SharedSerial,
    buf: &[u8],
) -> Result<usize, TransportError> {
    t.write(buf)
}

fn shared_serial_bounded_recover(t: &mut SharedSerial) -> Result<bool, TransportError> {
    let mut drain = [0u8; 64];
    loop {
        match t.read(&mut drain) {
            Ok(0) | Err(TransportError::Timeout | TransportError::WouldBlock) => break,
            Ok(_) => {}
            Err(e) => return Err(e),
        }
    }
    Ok(true)
}

fn build_robstride_test_driver(
    respond_mask: u8,
) -> (RobStrideArmDriver<SharedCan>, SharedCan, MockClock) {
    let clock = MockClock::new();
    let mut mock = MockCanTransport::new().with_clock(clock.clone());
    let host_id = 0xFD;
    let models = [
        RobStrideModel::Rs04,
        RobStrideModel::Rs04,
        RobStrideModel::Rs04,
        RobStrideModel::Rs03,
        RobStrideModel::Rs01,
        RobStrideModel::Rs00,
    ];
    let mut joints_cfg = Vec::new();
    for (idx, &model) in models.iter().enumerate() {
        let motor_id = (idx + 1) as u8;
        joints_cfg.push(RobStrideJointConfig {
            motor_id,
            model,
            control_mode: armd::motor_mode::ControlMode::Impedance,
            limits: None,
            supports_voltage: Some(true),
            voltage_param_index: Some(PARAM_VBUS),
            measure_note: None,
        });
        if (respond_mask & (1 << idx)) != 0 {
            let uid = [
                motor_id, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            ];
            mock.respond_to_transmit(
                build_get_device_id_frame(motor_id, host_id),
                build_get_device_id_reply_frame(motor_id, robstride::BROADCAST_CAN_ID, uid),
            );
            mock.respond_to_transmit(
                build_param_read_frame(motor_id, host_id, PARAM_VBUS),
                build_param_read_reply_frame(
                    motor_id,
                    host_id,
                    0,
                    PARAM_VBUS,
                    RobStrideParamValue::F32(24.1),
                ),
            );
        }
        let limits = model.documented_limits().unwrap();
        mock.provide_rx_frame(robstride_type2_feedback(
            motor_id,
            host_id,
            0.05 * ((idx + 1) as f32),
            29.5,
            &limits,
        ));
    }

    let can = SharedCan::with_mock(mock);
    let mut drv = RobStrideArmDriver::from_config(
        can.clone(),
        RobStrideDriverConfig {
            host_id,
            default_kp: 40.0,
            default_kd: 1.0,
            joints: joints_cfg,
            watchdog: None,
        },
    )
    .unwrap();
    // Seed cached telemetry once cleanly before attaching.
    let _ = drv.read_joint_states().unwrap();
    can.0.lock().unwrap().clear();
    clock.advance(Duration::from_millis(14));
    (drv, can, clock)
}

async fn get_motor_scan(router: &axum::Router, token: Option<&str>) -> (StatusCode, Value) {
    let mut builder = Request::builder()
        .method(Method::GET)
        .uri("/api/v1/commissioning/motor_scan");
    if let Some(tok) = token {
        builder = builder.header(header::AUTHORIZATION, format!("Bearer {tok}"));
    }
    let resp = router
        .clone()
        .oneshot(builder.body(Body::empty()).unwrap())
        .await
        .unwrap();
    let status = resp.status();
    let bytes = axum::body::to_bytes(resp.into_body(), 65536).await.unwrap();
    let json: Value = serde_json::from_slice(&bytes).unwrap_or_else(|e| {
        panic!("invalid JSON ({e}) for status {status}: {}", String::from_utf8_lossy(&bytes))
    });
    (status, json)
}

#[tokio::test]
async fn robstride_type0_scan_over_mock_can_and_partial_no_reply() {
    let cfg = load_profile("profiles/rebot_b601_rs.json");
    // Joint 3 (index 2, bit 0b000100) silent; all others respond.
    let (drv, can, _clock) = build_robstride_test_driver(0b111011);
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    let router = create_router(sup, OperatorAuth::disabled());

    let (status, body) = get_motor_scan(&router, None).await;
    assert_eq!(status, StatusCode::OK, "body={body}");

    assert_eq!(body["vendor"], "robstride");
    assert_eq!(body["scan_kind"], "robstride_type0");
    assert_eq!(body["profile_id"], "rebot_b601_rs");
    assert_eq!(body["read_only"], true);
    assert!(body.get("torque_enabled").is_none());
    assert_eq!(body["torque_state"], "unknown");
    assert_eq!(body["daemon_torque_intent"], false);
    assert_eq!(body["motion_admission_blocked"], true);
    assert_eq!(body["admission_block_reason"], "SCAN_AXIS_NO_REPLY");
    assert_eq!(body["doc_based_unqualified"], true);
    assert_eq!(
        body["startup_notice"],
        "Motor adapter not tested on hardware; torque state cannot be confirmed"
    );
    assert_eq!(body["software_zero"]["supported"], false);
    assert_eq!(body["software_zero"]["reason_code"], "SW_ZERO_NO_REFERENCE");
    assert!(body["software_zero"]["detail"].is_string());
    assert!(body["software_zero"]["reason"].is_string());
    assert_eq!(body["hardware_zero"]["supported"], false);
    assert_eq!(body["hardware_zero"]["reason_code"], "HW_ZERO_UNVERIFIED");
    assert!(body["hardware_zero"]["detail"]
        .as_str()
        .unwrap()
        .contains("RobStride"));
    assert_eq!(body["watchdog_restore"]["supported"], false);
    assert_eq!(body["watchdog_restore"]["reason_code"], "WATCHDOG_RESTORE_UNVERIFIED");
    assert!(body["watchdog_restore"]["detail"]
        .as_str()
        .unwrap()
        .contains("doc_based_unqualified"));
    assert_eq!(body["telemetry"]["supported"], true);
    assert!(body["telemetry"]["reason_code"].is_null());

    let joints = body["joints"].as_array().unwrap();
    assert_eq!(joints.len(), 6);

    // Joint 1 responded with UID, model, voltage, cached position/temp/age.
    assert_eq!(joints[0]["joint"], 1);
    assert_eq!(joints[0]["name"], "joint_1");
    assert_eq!(joints[0]["motor_id"], 1);
    assert_eq!(joints[0]["responded"], true);
    assert_eq!(joints[0]["torque_state"], "unknown");
    assert_eq!(joints[0]["model"], "rs-04");
    assert!(joints[0]["firmware"].is_null());
    assert_eq!(joints[0]["uid"], "0102030405060708");
    assert!((joints[0]["position_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2);
    assert_eq!(joints[0]["feedback_age_ms"].as_u64().unwrap(), 15); // 14 ms seeded + 1 ms post-match quiet drain
    assert!((joints[0]["temperature_c"].as_f64().unwrap() - 29.5).abs() < 0.2);
    assert!((joints[0]["voltage_v"].as_f64().unwrap() - 24.1).abs() < 1e-3);
    assert!(joints[0]["error"].is_null());

    // Joint 3 had no Type-0 reply: scan still finished joints 4..=6.
    assert_eq!(joints[2]["joint"], 3);
    assert_eq!(joints[2]["motor_id"], 3);
    assert_eq!(joints[2]["responded"], false);
    assert!(joints[2]["uid"].is_null());
    assert!(joints[2]["voltage_v"].is_null());
    assert_eq!(joints[2]["error"], "no_reply");

    assert_eq!(joints[3]["responded"], true);
    assert_eq!(joints[3]["model"], "rs-03");
    assert_eq!(joints[4]["responded"], true);
    assert_eq!(joints[4]["model"], "rs-01");
    assert_eq!(joints[5]["responded"], true);
    assert_eq!(joints[5]["model"], "rs-00");
    assert_eq!(joints[5]["uid"], "0602030405060708");

    // Audit CAN TX: strictly read-only Type 0 + Type 17 VBUS, ZERO torque/motion/write frames!
    let tx_frames = can.0.lock().unwrap().take_tx_frames();
    assert!(!tx_frames.is_empty());
    for f in &tx_frames {
        assert!(f.is_extended, "unexpected standard CAN frame: {}", f.id);
        let comm_type = ((f.id >> 24) & 0x1F) as u8;
        assert!(
            comm_type == TYPE_GET_DEVICE_ID || comm_type == TYPE_PARAM_READ,
            "non-read-only RobStride comm_type {comm_type} transmitted during motor scan!"
        );
    }
}

#[tokio::test]
async fn fashionstar_ping_scan_and_model_check_over_mock_serial() {
    // 1. Bounded Ping discovery with local TX echo, partial no-reply (ID 3 silent),
    //    cached angle + fresh status telemetry, and strict read-only TX audit.
    let clock = MockClock::new();
    let mut mock = MockTransport::new().with_clock(clock.clone());
    for id in 1u8..=6 {
        let angle_tenth = (i16::from(id) * 100).to_le_bytes(); // 10..60 deg
        mock.respond_to_write(
            &fashionstar::build_query_angle(id),
            &fashionstar_response(id, CMD_QUERY_SERVO_ANGLE, &angle_tenth),
        );
        mock.respond_to_write(
            &fashionstar::build_packet(id, CMD_QUERY_STATUS, &[]),
            &fashionstar_response(
                id,
                CMD_QUERY_STATUS,
                &fashionstar_status_content(12_400, 32, 180, 0),
            ),
        );
        if id != 3 {
            // Prepend local TX echo ([0x12, 0x4C]) ahead of servo Ping reply ([0x05, 0x1C]).
            let mut echoed_reply = fashionstar::build_ping(id);
            echoed_reply.extend_from_slice(&fashionstar_response(id, CMD_PING, &[]));
            mock.respond_to_write(&fashionstar::build_ping(id), &echoed_reply);
        }
    }

    let serial = SharedSerial::with_mock(mock);
    let mut fs_drv = FashionStarArmDriver::new(serial.clone(), vec![1, 2, 3, 4, 5, 6])
        .with_bounded_serial_io(
            shared_serial_bounded_read,
            shared_serial_bounded_write,
            shared_serial_bounded_recover,
        );
    // Seed cached angle + status telemetry before scanning.
    let _ = fs_drv.read_joint_states().unwrap();
    let _ = fs_drv
        .poll_status_bounded(0, clock.now() + Duration::from_millis(20), 16)
        .unwrap();
    serial.0.lock().unwrap().clear();
    clock.advance(Duration::from_millis(12));

    let cfg = load_profile("profiles/star_arm102.json");
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(fs_drv)));
    let router = create_router(sup, OperatorAuth::disabled());

    let (status, body) = get_motor_scan(&router, None).await;
    assert_eq!(status, StatusCode::OK, "body={body}");
    assert_eq!(body["vendor"], "fashionstar");
    assert_eq!(body["scan_kind"], "fashionstar_ping");
    assert_eq!(body["profile_id"], "star_arm102");
    assert_eq!(body["read_only"], true);
    assert!(body.get("torque_enabled").is_none());
    assert_eq!(body["torque_state"], "unknown");
    assert_eq!(body["daemon_torque_intent"], false);
    assert_eq!(body["motion_admission_blocked"], true);
    assert_eq!(body["admission_block_reason"], "SCAN_AXIS_NO_REPLY");
    assert_eq!(body["doc_based_unqualified"], true);
    assert_eq!(body["hardware_zero"]["supported"], false);
    assert_eq!(body["hardware_zero"]["reason_code"], "HW_ZERO_UNSUPPORTED");
    assert_eq!(body["watchdog_restore"]["supported"], false);
    assert_eq!(body["watchdog_restore"]["reason_code"], "WATCHDOG_RESTORE_UNVERIFIED");
    assert_eq!(body["telemetry"]["supported"], true);

    let joints = body["joints"].as_array().unwrap();
    assert_eq!(joints.len(), 6);
    assert_eq!(joints[0]["motor_id"], 1);
    assert_eq!(joints[0]["responded"], true);
    assert_eq!(joints[0]["torque_state"], "unknown");
    assert!(joints[0]["model"].is_null()); // unconfigured model_check stays null
    assert!((joints[0]["position_rad"].as_f64().unwrap() - fashionstar::tenth_deg_to_rad(100) as f64).abs() < 1e-2);
    let j0_age_ms = joints[0]["feedback_age_ms"].as_u64().unwrap();
    assert!((12..=30).contains(&j0_age_ms), "unexpected feedback_age_ms={j0_age_ms}");
    assert!((joints[0]["temperature_c"].as_f64().unwrap() - 32.0).abs() < 1e-2);
    assert!((joints[0]["voltage_v"].as_f64().unwrap() - 12.4).abs() < 1e-2);
    assert!(joints[0]["error"].is_null());

    // Servo 3 silent: scan continues through servos 4..=6.
    assert_eq!(joints[2]["motor_id"], 3);
    assert_eq!(joints[2]["responded"], false);
    assert_eq!(joints[2]["error"], "no_reply");
    assert_eq!(joints[3]["responded"], true);
    assert_eq!(joints[5]["responded"], true);

    // Audit serial TX: strictly CMD_PING frames only, ZERO torque/angle/reset commands.
    let tx_bytes = serial.0.lock().unwrap().take_tx();
    assert!(!tx_bytes.is_empty());
    let mut off = 0usize;
    while off < tx_bytes.len() {
        let (pkt, consumed) = fashionstar::parse_packet(&tx_bytes[off..]).expect("valid FS frame");
        assert_eq!(pkt.cmd_id, CMD_PING, "non-read-only FashionStar cmd 0x{:02X} sent during scan", pkt.cmd_id);
        off += consumed;
    }

    // 2. Configured read-only model check (allowlisted CMD_QUERY_RAW_MAGNETIC = 0x0C):
    //    J1 matches, J2 mismatches, J3 silent on model check.
    let model_cmd = fashionstar::CMD_QUERY_RAW_MAGNETIC;
    let model_check = FashionStarModelCheckConfig {
        cmd_id: model_cmd,
        request_payload: vec![],
        expected_response_content: vec![0xAA, 0x05],
        measure_note: None,
    };
    let mut mock_mc = MockTransport::new().with_clock(MockClock::new());
    for id in 1u8..=3 {
        mock_mc.respond_to_write(&fashionstar::build_ping(id), &fashionstar_response(id, CMD_PING, &[]));
    }
    mock_mc.respond_to_write(
        &fashionstar::build_packet(1, model_cmd, &[]),
        &fashionstar_response(1, model_cmd, &[0xAA, 0x05]),
    );
    mock_mc.respond_to_write(
        &fashionstar::build_packet(2, model_cmd, &[]),
        &fashionstar_response(2, model_cmd, &[0xDE, 0xAD]),
    );
    let serial_mc = SharedSerial::with_mock(mock_mc);
    let fs_mc = FashionStarArmDriver::new(serial_mc.clone(), vec![1, 2, 3])
        .with_model_check(Some(model_check))
        .unwrap();
    let sup_mc = Arc::new(ArmSupervisor::new(default_config_dof(3)).with_driver(Box::new(fs_mc)));
    let router_mc = create_router(sup_mc, OperatorAuth::disabled());
    let (status_mc, body_mc) = get_motor_scan(&router_mc, None).await;
    assert_eq!(status_mc, StatusCode::OK, "body={body_mc}");
    assert_eq!(body_mc["motion_admission_blocked"], true);
    assert_eq!(body_mc["torque_state"], "unknown");
    assert_eq!(body_mc["telemetry"]["supported"], false);
    assert_eq!(body_mc["telemetry"]["reason_code"], "TELEMETRY_UNAVAILABLE");
    assert!(body_mc["telemetry"]["detail"].is_string());
    let mc_joints = body_mc["joints"].as_array().unwrap();
    assert_eq!(mc_joints[0]["responded"], true);
    assert_eq!(mc_joints[0]["model"], "fashionstar");
    assert!(mc_joints[0]["error"].is_null());
    assert_eq!(mc_joints[1]["responded"], true);
    assert_eq!(mc_joints[1]["model"], "unknown");
    assert_eq!(mc_joints[1]["error"], "model_mismatch");
    assert_eq!(mc_joints[2]["responded"], true);
    assert_eq!(mc_joints[2]["error"], "model_check_no_reply");

    let tx_mc = serial_mc.0.lock().unwrap().take_tx();
    let mut off_mc = 0usize;
    while off_mc < tx_mc.len() {
        let (pkt, consumed) = fashionstar::parse_packet(&tx_mc[off_mc..]).expect("valid FS frame");
        assert!(
            pkt.cmd_id == CMD_PING || pkt.cmd_id == model_cmd,
            "unexpected FashionStar cmd 0x{:02X} sent during model-check scan",
            pkt.cmd_id
        );
        off_mc += consumed;
    }

    // 3. star_arm102 profile in mock mode -> 200 OK mock snapshot.
    let cfg_fs = load_profile("profiles/star_arm102.json");
    let sup_prof = Arc::new(ArmSupervisor::new(cfg_fs));
    let router_prof = create_router(sup_prof, OperatorAuth::disabled());
    let (status_p, body_p) = get_motor_scan(&router_prof, None).await;
    assert_eq!(status_p, StatusCode::OK, "body={body_p}");
    assert_eq!(body_p["vendor"], "mock");
    assert_eq!(body_p["profile_id"], "star_arm102");

    // 4. FashionStar 6-DOF on RT Executor -> 200 OK with 0 RT heap allocs!
    let clock_rt = MockClock::new();
    let mut mock_rt = MockTransport::new().with_clock(clock_rt.clone());
    for id in 1u8..=6 {
        mock_rt.respond_to_write(
            &fashionstar::build_packet(id, CMD_QUERY_STATUS, &[]),
            &fashionstar_response(
                id,
                CMD_QUERY_STATUS,
                &fashionstar_status_content(12_000, 30, 120, 0),
            ),
        );
        mock_rt.respond_to_write(
            &fashionstar::build_ping(id),
            &fashionstar_response(id, CMD_PING, &[]),
        );
    }
    let serial_rt = SharedSerial::with_mock(mock_rt);
    let fs_rt = FashionStarArmDriver::new(serial_rt.clone(), vec![1, 2, 3, 4, 5, 6])
        .with_bounded_serial_io(
            shared_serial_bounded_read,
            shared_serial_bounded_write,
            shared_serial_bounded_recover,
        );
    let sup_rt = Arc::new(
        ArmSupervisor::new(load_profile("profiles/star_arm102.json"))
            .with_driver(Box::new(fs_rt)),
    );
    let handle_rt = sup_rt
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start FashionStar RT executor");
    let router_rt = create_router(sup_rt.clone(), OperatorAuth::disabled());
    let locks_before = sup_rt.inner().control_thread_attempts();
    let allocs_before = handle_rt.stats().total_allocs();

    let (st_rt, body_rt) = get_motor_scan(&router_rt, None).await;

    let allocs_delta = handle_rt.stats().total_allocs().delta_since(allocs_before);
    let locks_delta = sup_rt.inner().control_thread_attempts() - locks_before;
    assert_eq!(st_rt, StatusCode::OK, "body={body_rt}");
    assert_eq!(body_rt["vendor"], "fashionstar");
    assert_eq!(body_rt["scan_kind"], "fashionstar_ping");
    assert_eq!(body_rt["joints"].as_array().unwrap().len(), 6);
    assert!(
        body_rt["joints"]
            .as_array()
            .unwrap()
            .iter()
            .all(|j| j["responded"] == true && j["error"].is_null()),
        "body_rt={body_rt}"
    );
    assert_eq!(allocs_delta, AllocCounts::ZERO, "FashionStar RT scan must do 0 allocs/frees");
    assert_eq!(locks_delta, 0);
    handle_rt.stop_and_join();
}

#[tokio::test]
async fn damiao_and_feetech_identity_scan_mapping() {
    // 1. Damiao 7-DOF with ZeroOffsetDriver and partial silent motor (J7 silent).
    let clock_dm = MockClock::new();
    let mut mock_dm = MockCanTransport::new().with_clock(clock_dm.clone());
    for id in 1u16..=6 {
        mock_dm.respond_to_transmit(
            damiao::build_read_register_frame(id, damiao::RID_ESC_ID),
            damiao_register_reply_frame(id, damiao::RID_ESC_ID, u32::from(id)),
        );
        mock_dm.respond_to_transmit(
            damiao::build_read_register_frame(id, damiao::RID_SW_VER),
            damiao_register_reply_frame(id, damiao::RID_SW_VER, 0x0102_0304),
        );
        mock_dm.respond_to_transmit(
            damiao::build_read_register_frame(id, damiao::RID_TIMEOUT),
            damiao_register_reply_frame(id, damiao::RID_TIMEOUT, 2000),
        );
    }
    for id in 1u16..=7 {
        mock_dm.provide_rx_frame(damiao_feedback_frame(id, 0.5, 31, 0));
    }
    let can_dm = SharedCan::with_mock(mock_dm);
    let mut dm_drv =
        DamiaoArmDriver::new_without_timeout_check(can_dm.clone(), vec![1, 2, 3, 4, 5, 6, 7]);
    let _ = dm_drv.read_joint_states().unwrap();
    can_dm.0.lock().unwrap().clear();
    clock_dm.advance(Duration::from_millis(12));

    let wrapped_dm = ZeroOffsetDriver::new(Box::new(dm_drv), &[0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let sup_dm = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(wrapped_dm)));
    let router_dm = create_router(sup_dm, OperatorAuth::disabled());

    let (status_dm, body_dm) = get_motor_scan(&router_dm, None).await;
    assert_eq!(status_dm, StatusCode::OK, "body={body_dm}");
    assert_eq!(body_dm["vendor"], "damiao");
    assert_eq!(body_dm["scan_kind"], "damiao_registers");
    assert_eq!(body_dm["profile_id"], "rebot_b601dm");
    assert_eq!(body_dm["doc_based_unqualified"], false);
    assert_eq!(body_dm["torque_state"], "off");
    assert_eq!(body_dm["daemon_torque_intent"], false);
    assert_eq!(body_dm["motion_admission_blocked"], false);
    assert_eq!(body_dm["software_zero"]["supported"], true);
    assert_eq!(body_dm["hardware_zero"]["supported"], true);
    assert_eq!(body_dm["watchdog_restore"]["supported"], true);
    assert!(body_dm["watchdog_restore"]["reason"].is_null());

    let dm_joints = body_dm["joints"].as_array().unwrap();
    assert_eq!(dm_joints.len(), 7);
    assert_eq!(dm_joints[0]["responded"], true);
    assert_eq!(dm_joints[0]["torque_state"], "off");
    assert_eq!(dm_joints[0]["model"], "Damiao");
    assert_eq!(dm_joints[0]["firmware"], "0x01020304");
    assert!(dm_joints[0]["voltage_v"].is_null());
    // Raw motor pos 0.5 minus ZeroOffsetDriver offset 0.25 => ~0.25.
    assert!((dm_joints[0]["position_rad"].as_f64().unwrap() - 0.25).abs() < 1e-2);
    assert!((dm_joints[0]["temperature_c"].as_f64().unwrap() - 31.0).abs() < 1e-3);
    assert_eq!(dm_joints[6]["responded"], false);
    assert_eq!(dm_joints[6]["error"], "no_reply");

    // Audit Damiao CAN TX: only 0x7FF register read frames (op == REG_READ), ZERO writes/torque.
    for f in can_dm.0.lock().unwrap().take_tx_frames() {
        assert!(!f.is_extended && f.id == 0x7FF && f.data[2] == damiao::REG_READ);
    }

    // 2. Feetech 2-DOF: servo 1 responds, servo 2 silent.
    let mut mock_ft = MockTransport::new();
    let [m_lo, m_hi] = feetech::EXPECTED_MODEL_STS3215.to_le_bytes();
    mock_ft.respond_to_write(
        &feetech::build_read_array(1, feetech::REG_MODEL_L, 1),
        &feetech_read_u8_response(1, m_lo),
    );
    mock_ft.respond_to_write(
        &feetech::build_read_array(1, feetech::REG_MODEL_L + 1, 1),
        &feetech_read_u8_response(1, m_hi),
    );
    mock_ft.respond_to_write(
        &feetech::build_read_array(1, feetech::REG_PRESENT_VOLTAGE, 1),
        &feetech_read_u8_response(1, 120),
    );
    mock_ft.respond_to_write(
        &feetech::build_read_array(1, feetech::REG_PRESENT_TEMPERATURE, 1),
        &feetech_read_u8_response(1, 34),
    );
    let serial_ft = SharedSerial::with_mock(mock_ft);
    let ft_drv = FeetechArmDriver::new(serial_ft, vec![1, 2]);
    let cfg_ft = default_config_dof(2);
    let sup_ft = Arc::new(ArmSupervisor::new(cfg_ft).with_driver(Box::new(ft_drv)));
    let router_ft = create_router(sup_ft, OperatorAuth::disabled());

    let (status_ft, body_ft) = get_motor_scan(&router_ft, None).await;
    assert_eq!(status_ft, StatusCode::OK, "body={body_ft}");
    assert_eq!(body_ft["vendor"], "feetech");
    assert_eq!(body_ft["scan_kind"], "feetech_registers");
    assert_eq!(body_ft["watchdog_restore"]["supported"], false);
    assert_eq!(body_ft["watchdog_restore"]["reason_code"], "WATCHDOG_RESTORE_UNSUPPORTED");
    assert!(body_ft["watchdog_restore"]["detail"].is_string());
    assert_eq!(body_ft["hardware_zero"]["supported"], false);
    assert_eq!(body_ft["hardware_zero"]["reason_code"], "HW_ZERO_PROFILE_CALIBRATED");
    let ft_joints = body_ft["joints"].as_array().unwrap();
    assert_eq!(ft_joints.len(), 2);
    assert_eq!(ft_joints[0]["responded"], true);
    assert_eq!(ft_joints[0]["model"], "STS3215");
    assert!((ft_joints[0]["voltage_v"].as_f64().unwrap() - 12.0).abs() < 1e-3);
    assert!((ft_joints[0]["temperature_c"].as_f64().unwrap() - 34.0).abs() < 1e-3);
    assert_eq!(ft_joints[1]["responded"], false);
    assert_eq!(ft_joints[1]["error"], "no_reply");

    // 2b. Feetech poisoned-line recovery: servo 1 silent (times out & poisons line), servo 2 still succeeds!
    let mut mock_ft_recover = MockTransport::new();
    mock_ft_recover.respond_to_write(
        &feetech::build_read_array(2, feetech::REG_MODEL_L, 1),
        &feetech_read_u8_response(2, m_lo),
    );
    mock_ft_recover.respond_to_write(
        &feetech::build_read_array(2, feetech::REG_MODEL_L + 1, 1),
        &feetech_read_u8_response(2, m_hi),
    );
    let serial_ft_rec = SharedSerial::with_mock(mock_ft_recover);
    let ft_rec_drv = FeetechArmDriver::new(serial_ft_rec, vec![1, 2]);
    let sup_ft_rec = Arc::new(ArmSupervisor::new(default_config_dof(2)).with_driver(Box::new(ft_rec_drv)));
    let router_ft_rec = create_router(sup_ft_rec, OperatorAuth::disabled());
    let (status_rec, body_rec) = get_motor_scan(&router_ft_rec, None).await;
    assert_eq!(status_rec, StatusCode::OK, "body={body_rec}");
    assert_eq!(body_rec["joints"][0]["responded"], false);
    assert_eq!(body_rec["joints"][0]["error"], "no_reply");
    assert_eq!(body_rec["joints"][1]["responded"], true);
    assert_eq!(body_rec["joints"][1]["model"], "STS3215");

    // 3. Feetech while RT active returns `rt_active_read_unavailable` with 0 TX bytes.
    let serial_ft_rt = SharedSerial::with_mock(MockTransport::new());
    let mut ft_rt_drv = FeetechArmDriver::new(serial_ft_rt.clone(), vec![1]);
    ft_rt_drv.set_rt_mode(true);
    let cfg_ft_rt = default_config_dof(1);
    let sup_ft_rt = Arc::new(ArmSupervisor::new(cfg_ft_rt).with_driver(Box::new(ft_rt_drv)));
    let router_ft_rt = create_router(sup_ft_rt, OperatorAuth::disabled());
    let (status_rt, body_rt) = get_motor_scan(&router_ft_rt, None).await;
    assert_eq!(status_rt, StatusCode::OK, "body={body_rt}");
    assert_eq!(body_rt["joints"][0]["responded"], false);
    assert_eq!(body_rt["joints"][0]["error"], "rt_active_read_unavailable");
    assert_eq!(serial_ft_rt.0.lock().unwrap().tx_len(), 0);
}

#[tokio::test]
async fn operator_auth_enforced_and_accepts_bearer_token() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    let auth = OperatorAuth::enforced("123456", 1800);
    let (token, _) = auth.unlock("123456").unwrap();
    let router = create_router(sup, auth);

    let (status_no_tok, body_no_tok) = get_motor_scan(&router, None).await;
    assert_eq!(status_no_tok, StatusCode::FORBIDDEN);
    assert_eq!(body_no_tok["code"], "OPERATOR_REQUIRED");

    let (status_bad_tok, body_bad_tok) = get_motor_scan(&router, Some("wrong-token")).await;
    assert_eq!(status_bad_tok, StatusCode::FORBIDDEN);
    assert_eq!(body_bad_tok["code"], "OPERATOR_REQUIRED");

    let (status_ok, body_ok) = get_motor_scan(&router, Some(&token)).await;
    assert_eq!(status_ok, StatusCode::OK, "body={body_ok}");
    assert_eq!(body_ok["vendor"], "mock");
}

#[tokio::test]
async fn safety_refusals_block_scan_before_any_driver_io() {
    let cfg = load_profile("profiles/rebot_b601_rs.json");
    let (drv, can, _clock) = build_robstride_test_driver(0b111111);
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    let router = create_router(sup.clone(), OperatorAuth::disabled());

    // 1. Torqued -> 409 MOTOR_SCAN_ARMED, 0 CAN TX
    {
        let mut inner = sup.inner().write().await;
        inner.is_torqued = true;
    }
    let (s, b) = get_motor_scan(&router, None).await;
    assert_eq!(s, StatusCode::CONFLICT, "body={b}");
    assert_eq!(b["code"], "MOTOR_SCAN_ARMED");
    assert_eq!(can.0.lock().unwrap().tx_len(), 0);

    // 2. Disable pending / handover settling -> 409 MOTOR_SCAN_ARMED, 0 CAN TX
    {
        let mut inner = sup.inner().write().await;
        inner.is_torqued = false;
        inner.disable_pending = true;
    }
    let (s, b) = get_motor_scan(&router, None).await;
    assert_eq!(s, StatusCode::CONFLICT, "body={b}");
    assert_eq!(b["code"], "MOTOR_SCAN_ARMED");
    assert_eq!(can.0.lock().unwrap().tx_len(), 0);

    {
        let mut inner = sup.inner().write().await;
        inner.disable_pending = false;
        inner.handover_settling_since = Some(Instant::now());
    }
    let (s, b) = get_motor_scan(&router, None).await;
    assert_eq!(s, StatusCode::CONFLICT, "body={b}");
    assert_eq!(b["code"], "MOTOR_SCAN_ARMED");
    assert_eq!(can.0.lock().unwrap().tx_len(), 0);

    // 3. Moving (`measured_velocities` or `servo_target`) -> 409 MOTION_BUSY, 0 CAN TX
    {
        let mut inner = sup.inner().write().await;
        inner.handover_settling_since = None;
        inner.measured_velocities = vec![0.12, 0.0, 0.0, 0.0, 0.0, 0.0];
    }
    let (s, b) = get_motor_scan(&router, None).await;
    assert_eq!(s, StatusCode::CONFLICT, "body={b}");
    assert_eq!(b["code"], "MOTION_BUSY");
    assert_eq!(can.0.lock().unwrap().tx_len(), 0);

    {
        let mut inner = sup.inner().write().await;
        inner.measured_velocities = vec![0.0; 6];
        inner.servo_target = Some(vec![0.0; 6]);
    }
    let (s, b) = get_motor_scan(&router, None).await;
    assert_eq!(s, StatusCode::CONFLICT, "body={b}");
    assert_eq!(b["code"], "MOTION_BUSY");
    assert_eq!(can.0.lock().unwrap().tx_len(), 0);

    // 4. Calibration busy -> 409 CONFIG_BUSY, 0 CAN TX
    {
        let mut inner = sup.inner().write().await;
        inner.servo_target = None;
        inner.calibration_busy = true;
    }
    let (s, b) = get_motor_scan(&router, None).await;
    assert_eq!(s, StatusCode::CONFLICT, "body={b}");
    assert_eq!(b["code"], "CONFIG_BUSY");
    assert_eq!(can.0.lock().unwrap().tx_len(), 0);
}

#[tokio::test]
async fn works_in_both_legacy_and_rt_executor_modes_with_zero_rt_allocs() {
    // 1. Mock follower: Legacy vs RT Executor
    let mut cfg_mock = default_config_dof(2);
    cfg_mock.joint_names = vec!["j1".into(), "j2".into()];
    let sup_mock = Arc::new(ArmSupervisor::new(cfg_mock));
    let router_mock = create_router(sup_mock.clone(), OperatorAuth::disabled());

    let (st_leg, body_leg) = get_motor_scan(&router_mock, None).await;
    assert_eq!(st_leg, StatusCode::OK, "body={body_leg}");
    assert_eq!(body_leg["vendor"], "mock");
    assert_eq!(body_leg["scan_kind"], "mock");
    assert_eq!(body_leg["joints"][0]["model"], "mock");
    assert_eq!(body_leg["joints"][0]["feedback_age_ms"], 0);

    let handle_mock = sup_mock
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start mock executor");
    let before_mock = handle_mock.stats().total_allocs();
    let (st_exec, body_exec) = get_motor_scan(&router_mock, None).await;
    let delta_mock = handle_mock.stats().total_allocs().delta_since(before_mock);
    assert_eq!(st_exec, StatusCode::OK, "body={body_exec}");
    assert_eq!(body_exec, body_leg);
    assert_eq!(delta_mock, AllocCounts::ZERO, "mock RT scan must do 0 allocs/frees");
    handle_mock.stop_and_join();

    // 2. RobStride 6-DOF on RT Executor -> 200 OK with 0 RT heap allocs!
    let cfg_rs = load_profile("profiles/rebot_b601_rs.json");
    let (drv_rs, can_rs, _clock_rs) = build_robstride_test_driver(0b111111);
    let sup_rs = Arc::new(ArmSupervisor::new(cfg_rs).with_driver(Box::new(drv_rs)));
    let handle_rs = sup_rs
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start RobStride RT executor");
    let router_rs = create_router(sup_rs.clone(), OperatorAuth::disabled());
    let locks_before = sup_rs.inner().control_thread_attempts();
    let allocs_before = handle_rs.stats().total_allocs();

    let (st_rs, body_rs) = get_motor_scan(&router_rs, None).await;

    let allocs_delta = handle_rs.stats().total_allocs().delta_since(allocs_before);
    let locks_delta = sup_rs.inner().control_thread_attempts() - locks_before;
    assert_eq!(st_rs, StatusCode::OK, "body={body_rs}");
    assert_eq!(body_rs["vendor"], "robstride");
    assert_eq!(body_rs["scan_kind"], "robstride_type0");
    assert_eq!(body_rs["joints"].as_array().unwrap().len(), 6);
    assert!(body_rs["joints"]
        .as_array()
        .unwrap()
        .iter()
        .all(|j| j["responded"] == true && j["voltage_v"].as_f64().is_some()));
    assert_eq!(allocs_delta, AllocCounts::ZERO, "RobStride RT scan must do 0 allocs/frees");
    assert_eq!(locks_delta, 0);
    for f in can_rs.0.lock().unwrap().take_tx_frames() {
        let comm_type = ((f.id >> 24) & 0x1F) as u8;
        assert!(comm_type == TYPE_GET_DEVICE_ID || comm_type == TYPE_PARAM_READ);
    }
    handle_rs.stop_and_join();

    // 3. Damiao 7-DOF on RT Executor -> 200 OK with 0 RT heap allocs!
    let mut mock_dm = MockCanTransport::new();
    for id in 1u16..=7 {
        mock_dm.respond_to_transmit(
            damiao::build_refresh_frame(id),
            damiao_feedback_frame(id, 0.1, 28, 0),
        );
        mock_dm.respond_to_transmit(
            damiao::build_read_register_frame(id, damiao::RID_ESC_ID),
            damiao_register_reply_frame(id, damiao::RID_ESC_ID, u32::from(id)),
        );
        mock_dm.respond_to_transmit(
            damiao::build_read_register_frame(id, damiao::RID_SW_VER),
            damiao_register_reply_frame(id, damiao::RID_SW_VER, 0x0001_0002),
        );
        mock_dm.respond_to_transmit(
            damiao::build_read_register_frame(id, damiao::RID_TIMEOUT),
            damiao_register_reply_frame(id, damiao::RID_TIMEOUT, 2000),
        );
        mock_dm.provide_rx_frame(damiao_feedback_frame(id, 0.1, 28, 0));
    }
    let can_dm = SharedCan::with_mock(mock_dm);
    let mut drv_dm =
        DamiaoArmDriver::new_without_timeout_check(can_dm.clone(), vec![1, 2, 3, 4, 5, 6, 7]);
    let _ = drv_dm.read_joint_states().unwrap();
    can_dm.0.lock().unwrap().clear();

    let sup_dm = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_dm)));
    let handle_dm = sup_dm
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start Damiao RT executor");
    let router_dm = create_router(sup_dm.clone(), OperatorAuth::disabled());
    let dm_allocs_before = handle_dm.stats().total_allocs();
    let (st_dm, body_dm) = get_motor_scan(&router_dm, None).await;
    let dm_allocs_delta = handle_dm.stats().total_allocs().delta_since(dm_allocs_before);
    assert_eq!(st_dm, StatusCode::OK, "body={body_dm}");
    assert_eq!(body_dm["vendor"], "damiao");
    assert_eq!(body_dm["joints"].as_array().unwrap().len(), 7);
    assert!(body_dm["joints"]
        .as_array()
        .unwrap()
        .iter()
        .all(|j| j["responded"] == true && j["firmware"] == "0x00010002"));
    assert_eq!(dm_allocs_delta, AllocCounts::ZERO, "Damiao RT scan must do 0 allocs/frees");
    handle_dm.stop_and_join();
}

#[test]
fn motor_scan_reason_and_error_codes_have_bilingual_cockpit_coverage() {
    let en = std::fs::read_to_string(repo_root().join("src/api/cockpit/i18n/en.js")).unwrap();
    let zh = std::fs::read_to_string(repo_root().join("src/api/cockpit/i18n/zh.js")).unwrap();

    for code in armd::api::commissioning::MOTOR_SCAN_REASON_CODES {
        let key = format!("'ms.reason.{code}':");
        assert!(en.contains(&key), "missing {key} in src/api/cockpit/i18n/en.js");
        assert!(zh.contains(&key), "missing {key} in src/api/cockpit/i18n/zh.js");
    }
    for code in armd::api::commissioning::MOTOR_SCAN_ERROR_CODES {
        let key = format!("'ms.scan.err.{code}':");
        assert!(en.contains(&key), "missing {key} in src/api/cockpit/i18n/en.js");
        assert!(zh.contains(&key), "missing {key} in src/api/cockpit/i18n/zh.js");
    }
    for code in armd::api::commissioning::MOTOR_SCAN_JOINT_ERROR_CODES {
        let key = format!("'ms.scan.jerr.{code}':");
        assert!(en.contains(&key), "missing {key} in src/api/cockpit/i18n/en.js");
        assert!(zh.contains(&key), "missing {key} in src/api/cockpit/i18n/zh.js");
    }
}

async fn try_enable_legacy_code(sup: &Arc<ArmSupervisor>) -> Result<(), Option<String>> {
    match sup.enable_torque(sup.capture_admission_stamp()).await {
        Ok(_) => Ok(()),
        Err(err) => Err(armd::api::rest::ApiError::from(err).code),
    }
}

async fn open_rt_lease(
    sup: &Arc<ArmSupervisor>,
    handle: &armd::rt_core::executor::RtExecutorHandle,
    client_id: u64,
) -> u64 {
    use armd::model::HolderLabel;
    use armd::rt_core::broker::{Authority, ClientId, Reply};
    use armd::rt_core::requests::lease::{ConnectionHandle, LeaseAcquire, LeaseOutcome, LeaseRequest};
    let conn = ConnectionHandle::try_new(client_id, "scan-test").unwrap();
    let _ = handle.open_connection_async(client_id).await.unwrap();
    let epoch = sup.hub().latest().map_or_else(|| sup.estop_epoch(), |s| s.obs.epoch_id);
    let reply = handle
        .submit_lease_async(
            ClientId(client_id),
            1,
            Authority {
                lease_generation: 0,
                epoch,
                stop_generation: sup.capture_admission_stamp().stop_gen,
                config_revision: 0,
                parent_generation: 0,
            },
            Instant::now() + Duration::from_secs(2),
            LeaseRequest::Acquire(LeaseAcquire {
                connection: conn,
                label: HolderLabel::new("scan-test"),
                has_label: true,
            }),
        )
        .await
        .unwrap();
    match reply {
        Reply::Lease {
            outcome: LeaseOutcome::Granted { generation, .. },
            ..
        } => generation,
        other => panic!("LeaseAcquire failed: {other:?}"),
    }
}

async fn try_enable_rt_code(
    sup: &Arc<ArmSupervisor>,
    handle: &armd::rt_core::executor::RtExecutorHandle,
    client_id: u64,
    lease_generation: u64,
    seq: u64,
) -> Result<(), String> {
    use armd::rt_core::broker::{Authority, ClientId, Outcome, Reply, TransitionOp};
    let stamp = sup.capture_admission_stamp();
    let epoch = sup.hub().latest().map_or_else(|| sup.estop_epoch(), |s| s.obs.epoch_id);
    let authority = Authority {
        epoch,
        lease_generation,
        stop_generation: stamp.stop_gen,
        config_revision: 0,
        parent_generation: 0,
    };
    let reply = handle
        .submit_transition_async(
            ClientId(client_id),
            seq,
            authority,
            Instant::now() + Duration::from_secs(2),
            TransitionOp::TorqueOn,
        )
        .await
        .expect("submit TorqueOn to RT executor");
    match reply {
        Reply::Refused { code, .. } => Err(code.to_string()),
        Reply::Terminal { outcome, .. } => match outcome {
            Outcome::Completed => Ok(()),
            Outcome::Failed(c) | Outcome::Cancelled(c) => Err(c.to_string()),
            other => Err(format!("{other:?}")),
        },
        other => Err(format!("{other:?}")),
    }
}

#[tokio::test]
async fn fashionstar_idle_drain_hard_rx_error_aborts_tx_and_latches_interlock() {
    #[derive(Clone)]
    struct FaultySerial {
        fail_rx: Arc<std::sync::atomic::AtomicBool>,
        tx_count: Arc<std::sync::atomic::AtomicUsize>,
        inner: SharedSerial,
    }
    impl Transport for FaultySerial {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            self.inner.clock()
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
            if self.fail_rx.load(std::sync::atomic::Ordering::SeqCst) {
                return Err(TransportError::Io(std::io::Error::from_raw_os_error(libc::EIO)));
            }
            self.inner.read(buf)
        }
        fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
            self.tx_count.fetch_add(buf.len(), std::sync::atomic::Ordering::SeqCst);
            self.inner.write(buf)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.inner.flush()
        }
    }

    let clock = MockClock::new();
    let mut mock = MockTransport::new().with_clock(clock.clone());
    mock.respond_to_write(&fashionstar::build_ping(1), &fashionstar_response(1, CMD_PING, &[]));
    mock.respond_to_write(
        &fashionstar::build_query_angle(1),
        &fashionstar_response(1, CMD_QUERY_SERVO_ANGLE, &0i16.to_le_bytes()),
    );
    let fail_rx = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let tx_count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let serial = FaultySerial {
        fail_rx: fail_rx.clone(),
        tx_count: tx_count.clone(),
        inner: SharedSerial::with_mock(mock),
    };
    let drv = FashionStarArmDriver::new(serial, vec![1]);
    let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
    let router = create_router(sup.clone(), OperatorAuth::disabled());

    // Hard RX error during initial idle drain MUST abort immediately with 0 TX bytes and latch interlock.
    let (st, body) = get_motor_scan(&router, None).await;
    assert_eq!(st, StatusCode::OK, "body={body}");
    assert_eq!(tx_count.load(std::sync::atomic::Ordering::SeqCst), 0, "must abort TX on hard RX error");
    assert_eq!(body["motion_admission_blocked"], true);
    assert_eq!(body["joints"][0]["responded"], false);
    assert_eq!(body["joints"][0]["error"], "transport_error");

    // Enable is refused with SCAN_RX_ERROR while scan failed on hard RX error.
    assert_eq!(body["admission_block_reason"], "SCAN_RX_ERROR");
    assert_eq!(
        try_enable_legacy_code(&sup).await,
        Err(Some("SCAN_RX_ERROR".to_string()))
    );

    // Clear RX fault and run clean rescan -> interlock clears.
    fail_rx.store(false, std::sync::atomic::Ordering::SeqCst);
    let (st2, body2) = get_motor_scan(&router, None).await;
    assert_eq!(st2, StatusCode::OK, "body={body2}");
    assert_eq!(body2["motion_admission_blocked"], false);
    assert!(body2["admission_block_reason"].is_null());
    assert_eq!(body2["joints"][0]["responded"], true);
    assert!(body2["joints"][0]["error"].is_null());

    // Enable is no longer blocked by any SCAN_* refusal.
    assert_ne!(
        try_enable_legacy_code(&sup).await,
        Err(Some("SCAN_RX_ERROR".to_string()))
    );
}

#[tokio::test]
async fn fashionstar_model_mismatch_and_ambiguous_reply_latch_interlock_until_clean_rescan() {
    // 1. Model mismatch on RT Executor latches interlock -> RT enable refused with MOTION_ADMISSION_BLOCKED (0 allocs) -> clean rescan lifts it.
    let model_cmd = fashionstar::CMD_QUERY_RAW_MAGNETIC;
    let model_check = FashionStarModelCheckConfig {
        cmd_id: model_cmd,
        request_payload: vec![],
        expected_response_content: vec![0xAA, 0x05],
        measure_note: None,
    };
    let clock = MockClock::new();
    let mut mock = MockTransport::new().with_clock(clock.clone());
    mock.respond_to_write(
        &fashionstar::build_packet(1, CMD_QUERY_STATUS, &[]),
        &fashionstar_response(1, CMD_QUERY_STATUS, &fashionstar_status_content(12_000, 30, 100, 0)),
    );
    mock.respond_to_write(
        &fashionstar::build_query_angle(1),
        &fashionstar_response(1, CMD_QUERY_SERVO_ANGLE, &0i16.to_le_bytes()),
    );
    mock.respond_to_write(&fashionstar::build_ping(1), &fashionstar_response(1, CMD_PING, &[]));
    mock.respond_to_write(
        &fashionstar::build_packet(1, model_cmd, &[]),
        &fashionstar_response(1, model_cmd, &[0xDE, 0xAD]), // wrong model!
    );
    let serial = SharedSerial::with_mock(mock);
    let drv = FashionStarArmDriver::new(serial.clone(), vec![1])
        .with_model_check(Some(model_check))
        .unwrap()
        .with_bounded_serial_io(
            shared_serial_bounded_read,
            shared_serial_bounded_write,
            shared_serial_bounded_recover,
        );
    let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start RT executor");
    let router = create_router(sup.clone(), OperatorAuth::disabled());

    let (st, body) = get_motor_scan(&router, None).await;
    assert_eq!(st, StatusCode::OK, "body={body}");
    assert_eq!(body["motion_admission_blocked"], true);
    assert_eq!(body["joints"][0]["error"], "model_mismatch");

    let lease_gen = open_rt_lease(&sup, &handle, 1).await;
    let allocs_before = handle.stats().total_allocs();
    let en_res = try_enable_rt_code(&sup, &handle, 1, lease_gen, 2).await;
    let allocs_delta = handle.stats().total_allocs().delta_since(allocs_before);
    assert_eq!(body["admission_block_reason"], "SCAN_MODEL_MISMATCH");
    assert_eq!(en_res, Err("SCAN_MODEL_MISMATCH".to_string()));
    assert_eq!(allocs_delta, AllocCounts::ZERO);

    // Fix model reply -> clean rescan clears interlock -> enable no longer blocked.
    {
        let mut fixed = MockTransport::new().with_clock(clock.clone());
        fixed.respond_to_write(
            &fashionstar::build_packet(1, CMD_QUERY_STATUS, &[]),
            &fashionstar_response(1, CMD_QUERY_STATUS, &fashionstar_status_content(12_000, 30, 100, 0)),
        );
        fixed.respond_to_write(
            &fashionstar::build_query_angle(1),
            &fashionstar_response(1, CMD_QUERY_SERVO_ANGLE, &0i16.to_le_bytes()),
        );
        fixed.respond_to_write(&fashionstar::build_ping(1), &fashionstar_response(1, CMD_PING, &[]));
        fixed.respond_to_write(
            &fashionstar::build_packet(1, model_cmd, &[]),
            &fashionstar_response(1, model_cmd, &[0xAA, 0x05]),
        );
        *serial.0.lock().unwrap() = fixed;
    }
    let (st2, body2) = get_motor_scan(&router, None).await;
    assert_eq!(st2, StatusCode::OK, "body={body2}");
    assert_eq!(body2["motion_admission_blocked"], false);
    assert!(body2["admission_block_reason"].is_null());
    assert_eq!(body2["joints"][0]["model"], "fashionstar");
    assert!(body2["joints"][0]["error"].is_null());

    assert_ne!(
        try_enable_rt_code(&sup, &handle, 1, lease_gen, 3).await,
        Err("SCAN_MODEL_MISMATCH".to_string())
    );
    handle.stop_and_join();

    // 2. Ambiguous / duplicate reply inside request window -> ambiguous_reply + SCAN_STALE_OR_DUPLICATE!
    let mut mock_amb = MockTransport::new().with_clock(MockClock::new());
    let mut dup_reply = fashionstar_response(1, CMD_PING, &[]);
    dup_reply.extend_from_slice(&fashionstar_response(2, CMD_PING, &[])); // stray/conflicting reply!
    mock_amb.respond_to_write(&fashionstar::build_ping(1), &dup_reply);
    let serial_amb = SharedSerial::with_mock(mock_amb);
    let drv_amb = FashionStarArmDriver::new(serial_amb.clone(), vec![1]);
    let sup_amb = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv_amb)));
    let router_amb = create_router(sup_amb.clone(), OperatorAuth::disabled());

    let (st_a, body_a) = get_motor_scan(&router_amb, None).await;
    assert_eq!(st_a, StatusCode::OK, "body={body_a}");
    assert_eq!(body_a["motion_admission_blocked"], true);
    assert_eq!(body_a["admission_block_reason"], "SCAN_STALE_OR_DUPLICATE");
    assert_eq!(body_a["joints"][0]["responded"], false);
    assert_eq!(body_a["joints"][0]["error"], "ambiguous_reply");

    assert_eq!(
        try_enable_legacy_code(&sup_amb).await,
        Err(Some("SCAN_STALE_OR_DUPLICATE".to_string()))
    );

    // 3. Pre-staged stale Ping reply sitting in RX before quiet drain MUST NOT be accepted as fresh reply!
    let mut mock_stale = MockTransport::new().with_clock(MockClock::new());
    mock_stale.provide_rx(&fashionstar_response(1, CMD_PING, &[])); // pre-TX stale reply; servo does NOT answer Ping
    let serial_stale = SharedSerial::with_mock(mock_stale);
    let drv_stale = FashionStarArmDriver::new(serial_stale, vec![1]);
    let sup_stale = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv_stale)));
    let router_stale = create_router(sup_stale, OperatorAuth::disabled());

    let (st_s, body_s) = get_motor_scan(&router_stale, None).await;
    assert_eq!(st_s, StatusCode::OK, "body={body_s}");
    assert_eq!(body_s["joints"][0]["responded"], false);
    assert_eq!(body_s["joints"][0]["error"], "no_reply");
}

#[tokio::test]
async fn single_actuator_bench_profiles_startup_classification_and_scan_reachable() {
    use armd::rt_core::executor::{resolve_startup_owner, RtOwner};

    // 1. RobStride 1-axis bench profile
    let rs_cfg = load_profile("profiles/rebot_b601_rs_bench1.json");
    assert_eq!(rs_cfg.dof, 1);
    let rs_owner = resolve_startup_owner(None, None, None, "rebot-rs", &rs_cfg).unwrap();
    assert_eq!(rs_owner.effective, RtOwner::Executor);

    let clock = MockClock::new();
    let mut mock_can = MockCanTransport::new().with_clock(clock);
    let host_id = 0xFD;
    mock_can.respond_to_transmit(
        build_get_device_id_frame(127, host_id),
        build_get_device_id_reply_frame(127, robstride::BROADCAST_CAN_ID, [1, 2, 3, 4, 5, 6, 7, 8]),
    );
    let can = SharedCan::with_mock(mock_can);
    let rs_drv = RobStrideArmDriver::from_config(can, rs_cfg.robstride.clone().unwrap()).unwrap();
    let sup_rs = Arc::new(ArmSupervisor::new(rs_cfg).with_driver(Box::new(rs_drv)));
    let handle_rs = sup_rs
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start 1-axis RobStride bench executor");
    let router_rs = create_router(sup_rs.clone(), OperatorAuth::disabled());
    let (st_rs, body_rs) = get_motor_scan(&router_rs, None).await;
    assert_eq!(st_rs, StatusCode::OK, "body={body_rs}");
    assert_eq!(body_rs["profile_id"], "rebot_b601_rs_bench1");
    assert_eq!(body_rs["joints"].as_array().unwrap().len(), 1);
    assert_eq!(body_rs["joints"][0]["responded"], true);
    assert_eq!(body_rs["joints"][0]["torque_state"], "unknown");
    handle_rs.stop_and_join();

    // 2. FashionStar 1-axis bench profile
    let fs_cfg = load_profile("profiles/star_arm102_bench1.json");
    assert_eq!(fs_cfg.dof, 1);
    let fs_owner = resolve_startup_owner(None, None, None, "star-arm102", &fs_cfg).unwrap();
    assert_eq!(fs_owner.effective, RtOwner::Executor);

    let mut mock_fs = MockTransport::new().with_clock(MockClock::new());
    mock_fs.respond_to_write(
        &fashionstar::build_packet(1, CMD_QUERY_STATUS, &[]),
        &fashionstar_response(1, CMD_QUERY_STATUS, &fashionstar_status_content(12_000, 30, 100, 0)),
    );
    mock_fs.respond_to_write(
        &fashionstar::build_ping(1),
        &fashionstar_response(1, CMD_PING, &[]),
    );
    let serial_fs = SharedSerial::with_mock(mock_fs);
    let fs_drv = FashionStarArmDriver::from_config(serial_fs, fs_cfg.fashionstar.clone().unwrap())
        .unwrap()
        .with_bounded_serial_io(
            shared_serial_bounded_read,
            shared_serial_bounded_write,
            shared_serial_bounded_recover,
        );
    let sup_fs = Arc::new(ArmSupervisor::new(fs_cfg).with_driver(Box::new(fs_drv)));
    let handle_fs = sup_fs
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start 1-axis FashionStar bench executor");
    let router_fs = create_router(sup_fs.clone(), OperatorAuth::disabled());
    let (st_fs, body_fs) = get_motor_scan(&router_fs, None).await;
    assert_eq!(st_fs, StatusCode::OK, "body={body_fs}");
    assert_eq!(body_fs["profile_id"], "star_arm102_bench1");
    assert_eq!(body_fs["joints"].as_array().unwrap().len(), 1);
    assert_eq!(body_fs["joints"][0]["responded"], true);
    assert_eq!(body_fs["joints"][0]["torque_state"], "unknown");
    handle_fs.stop_and_join();

    // 3. Six-axis profiles keep their 6-axis fence.
    assert_eq!(load_profile("profiles/rebot_b601_rs.json").dof, 6);
    assert_eq!(load_profile("profiles/star_arm102.json").dof, 6);
}
