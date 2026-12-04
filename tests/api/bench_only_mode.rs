//! M4 bench-only admission mode tests for `doc_based_unqualified` adapters (RobStride & FashionStar),
//! verifying every refused family returns `ADAPTER_UNQUALIFIED`, allowed bench operations succeed,
//! and Damiao / Feetech behavior is completely unchanged.

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::http::{Method, Request, StatusCode};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::{connect_async, tungstenite::Message};
use tower::ServiceExt;

use armd::driver::{
    DamiaoArmDriver, FashionStarArmDriver, FeetechArmDriver, RobStrideArmDriver,
};
use armd::gravity_comp::GravityCompRequest;
use armd::protocol::damiao;
use armd::protocol::fashionstar::{
    self, CMD_PING, CMD_QUERY_SERVO_ANGLE, CMD_QUERY_STATUS, FASHIONSTAR_RESPONSE_HEADER,
};
use armd::protocol::robstride::{
    self, build_feedback_extended_id_with_mode, build_get_device_id_frame,
    build_get_device_id_reply_frame, float_to_uint, RobStrideDriverConfig, RobStrideJointConfig,
    RobStrideLimits, RobStrideModeStatus, RobStrideModel,
};
use armd::rt_core::broker::BootId;
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::requests::motion::{
    prepare_motion, verify_motion_authority, MotionConfigSnapshot, MotionKind, MotionPlanSnapshot,
    MotionRequest, PlanAuthority,
};
use armd::transport::{
    CanFrame, CanRxTime, CanTransport, DriverClock, MockCanTransport, MockClock, MockTransport,
    Transport, TransportError,
};
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth, SupervisorInner};

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn load_profile(rel: &str) -> ArmConfig {
    let mut cfg = ArmConfig::from_profile_file(repo_root().join(rel)).unwrap();
    cfg.validate().unwrap();
    cfg
}

#[derive(Clone, Default)]
struct SharedCan(Arc<Mutex<MockCanTransport>>);
impl CanTransport for SharedCan {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> { CanTransport::clock(&*self.0.lock().unwrap()) }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> { self.0.lock().unwrap().transmit(frame) }
    fn receive(&mut self) -> Result<CanFrame, TransportError> { self.0.lock().unwrap().receive() }
    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> { self.0.lock().unwrap().receive_timestamped() }
    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> { self.0.lock().unwrap().receive_with_rx_time() }
    fn flush(&mut self) -> Result<(), TransportError> { self.0.lock().unwrap().flush() }
    fn supports_bounded_flush(&self) -> bool { self.0.lock().unwrap().supports_bounded_flush() }
    fn flush_is_noop(&self) -> bool { self.0.lock().unwrap().flush_is_noop() }
    fn supports_nonblocking_rt(&self) -> bool { self.0.lock().unwrap().supports_nonblocking_rt() }
}

#[derive(Clone, Default)]
struct SharedSerial(Arc<Mutex<MockTransport>>);
impl Transport for SharedSerial {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> { Transport::clock(&*self.0.lock().unwrap()) }
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> { self.0.lock().unwrap().read(buf) }
    fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> { self.0.lock().unwrap().write(buf) }
    fn flush(&mut self) -> Result<(), TransportError> { self.0.lock().unwrap().flush() }
    fn clears_input_buffer(&self) -> bool { self.0.lock().unwrap().clears_input_buffer() }
}

fn bounded_read(t: &mut SharedSerial, buf: &mut [u8]) -> Result<usize, TransportError> {
    match t.read(buf) {
        Ok(n) => Ok(n),
        Err(TransportError::Timeout | TransportError::WouldBlock) => Ok(0),
        Err(e) => Err(e),
    }
}
fn bounded_write(t: &mut SharedSerial, buf: &[u8]) -> Result<usize, TransportError> { t.write(buf) }
fn bounded_recover(t: &mut SharedSerial) -> Result<bool, TransportError> {
    let mut b = [0u8; 64];
    while matches!(t.read(&mut b), Ok(n) if n > 0) {}
    Ok(true)
}

fn fashionstar_response(id: u8, cmd_id: u8, content: &[u8]) -> Vec<u8> {
    fashionstar::build_packet_with_header(FASHIONSTAR_RESPONSE_HEADER, id, cmd_id, content)
}

fn fashionstar_status_content(voltage_mv: u16, temp_c: u8, current_ma: u16, status: u8) -> [u8; 6] {
    let [v0, v1] = voltage_mv.to_le_bytes();
    let [c0, c1] = current_ma.to_le_bytes();
    [v0, v1, temp_c, c0, c1, status]
}

fn robstride_type2_feedback(motor_id: u8, host_id: u8, pos: f32, limits: &RobStrideLimits) -> CanFrame {
    let p_int = float_to_uint(pos, limits.p_min, limits.p_max, 16);
    let v_int = float_to_uint(0.0, limits.v_min, limits.v_max, 16);
    let t_int = float_to_uint(0.0, limits.t_min, limits.t_max, 16);
    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&p_int.to_be_bytes());
    data[2..4].copy_from_slice(&v_int.to_be_bytes());
    data[4..6].copy_from_slice(&t_int.to_be_bytes());
    data[6..8].copy_from_slice(&300u16.to_be_bytes());
    let ext_id = build_feedback_extended_id_with_mode(RobStrideModeStatus::Reset, 0, motor_id, host_id);
    CanFrame::new_extended(ext_id, &data).unwrap()
}

fn build_fashionstar_6dof_supervisor() -> Arc<ArmSupervisor> {
    let clock = MockClock::new();
    let mut mock = MockTransport::new().with_clock(clock);
    for id in 1u8..=6 {
        mock.respond_to_write(
            &fashionstar::build_packet(id, CMD_QUERY_STATUS, &[]),
            &fashionstar_response(id, CMD_QUERY_STATUS, &fashionstar_status_content(12_000, 30, 100, 0)),
        );
        mock.respond_to_write(
            &fashionstar::build_query_angle(id),
            &fashionstar_response(id, CMD_QUERY_SERVO_ANGLE, &0i16.to_le_bytes()),
        );
        mock.respond_to_write(
            &fashionstar::build_ping(id),
            &fashionstar_response(id, CMD_PING, &[]),
        );
    }
    let serial = SharedSerial(Arc::new(Mutex::new(mock)));
    let drv = FashionStarArmDriver::new(serial, vec![1, 2, 3, 4, 5, 6]).with_bounded_serial_io(
        bounded_read,
        bounded_write,
        bounded_recover,
    );
    Arc::new(ArmSupervisor::new(load_profile("profiles/star_arm102.json")).with_driver(Box::new(drv)))
}

fn build_robstride_6dof_supervisor() -> Arc<ArmSupervisor> {
    let clock = MockClock::new();
    let mut mock = MockCanTransport::new().with_clock(clock);
    let host_id = 0xFD;
    let mut joints = Vec::new();
    for id in 1u8..=6 {
        let model = RobStrideModel::Rs04;
        let lim = model.documented_limits().unwrap();
        joints.push(RobStrideJointConfig {
            motor_id: id,
            model,
            control_mode: armd::motor_mode::ControlMode::Impedance,
            limits: None,
            supports_voltage: Some(false),
            voltage_param_index: None,
            measure_note: None,
        });
        mock.respond_to_transmit(
            build_get_device_id_frame(id, host_id),
            build_get_device_id_reply_frame(id, robstride::BROADCAST_CAN_ID, [id; 8]),
        );
        mock.provide_rx_frame(robstride_type2_feedback(id, host_id, 0.0, &lim));
    }
    let can = SharedCan(Arc::new(Mutex::new(mock)));
    let drv = RobStrideArmDriver::from_config(
        can,
        RobStrideDriverConfig {
            host_id,
            default_kp: 40.0,
            default_kd: 1.0,
            joints,
            watchdog: None,
        },
    )
    .unwrap();
    Arc::new(ArmSupervisor::new(load_profile("profiles/rebot_b601_rs.json")).with_driver(Box::new(drv)))
}

async fn get_json(router: &axum::Router, path: &str) -> (StatusCode, Value) {
    let req = Request::builder().method(Method::GET).uri(path).body(Body::empty()).unwrap();
    let resp = router.clone().oneshot(req).await.unwrap();
    let status = resp.status();
    let bytes = axum::body::to_bytes(resp.into_body(), 65536).await.unwrap();
    (status, serde_json::from_slice(&bytes).unwrap())
}

async fn post_empty(router: &axum::Router, path: &str) -> (StatusCode, Value) {
    let req = Request::builder().method(Method::POST).uri(path).body(Body::empty()).unwrap();
    let resp = router.clone().oneshot(req).await.unwrap();
    let status = resp.status();
    let bytes = axum::body::to_bytes(resp.into_body(), 65536).await.unwrap();
    (status, serde_json::from_slice(&bytes).unwrap())
}

async fn next_ws_typed<S>(ws: &mut S) -> Value
where
    S: futures_util::Stream<Item = Result<Message, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    loop {
        let msg = tokio::time::timeout(Duration::from_secs(3), ws.next())
            .await
            .expect("WS timeout")
            .unwrap()
            .unwrap();
        if let Message::Text(txt) = msg {
            let v: Value = serde_json::from_str(&txt).unwrap();
            if v.get("type").is_some() {
                return v;
            }
        }
    }
}

async fn next_ws_obs<S>(ws: &mut S) -> Value
where
    S: futures_util::Stream<Item = Result<Message, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    loop {
        let msg = tokio::time::timeout(Duration::from_secs(3), ws.next())
            .await
            .expect("WS obs timeout")
            .unwrap()
            .unwrap();
        if let Message::Text(txt) = msg {
            let v: Value = serde_json::from_str(&txt).unwrap();
            if v.get("type").is_none() && v.get("epoch_id").is_some() {
                return v;
            }
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn doc_based_unqualified_enforces_bench_only_mode_across_all_refused_families() {
    let sup = build_fashionstar_6dof_supervisor();
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start FashionStar RT executor");
    let router = create_router(sup.clone(), OperatorAuth::disabled());

    // 1. safety/describe exposes doc_based_unqualified & bench_only_mode; motor_scan & e_stop allowed.
    let (st_desc, desc) = get_json(&router, "/api/v1/safety/describe").await;
    assert_eq!(st_desc, StatusCode::OK);
    assert_eq!(desc["hardware"]["doc_based_unqualified"], true);
    assert_eq!(desc["hardware"]["bench_only_mode"]["active"], true);
    assert_eq!(desc["hardware"]["bench_only_mode"]["max_speed_scale"], 0.1);
    assert!((desc["hardware"]["bench_only_mode"]["max_step_rad"].as_f64().unwrap() - 0.1).abs() < 1e-5);
    assert_eq!(desc["hardware"]["bench_only_mode"]["single_joint_only"], true);

    let (st_scan, scan) = get_json(&router, "/api/v1/commissioning/motor_scan").await;
    assert_eq!(st_scan, StatusCode::OK, "body={scan}");
    assert_eq!(scan["doc_based_unqualified"], true);

    // Bind ephemeral server to exercise real WS command / preset / servo / action / gravity_comp / policy paths.
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv = tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let obs0 = next_ws_obs(&mut ws).await;
    let mut epoch = obs0["epoch_id"].as_u64().unwrap();

    // Acquire lease.
    ws.send(Message::Text(
        json!({ "type": "acquire_lease", "client_id": "bench-test" }).to_string().into(),
    ))
    .await
    .unwrap();
    let lease_msg = next_ws_typed(&mut ws).await;
    assert_eq!(lease_msg["type"], "lease_granted", "{lease_msg}");
    let gen = lease_msg["generation"].as_u64().unwrap();

    // Helper: send WS command and assert ADAPTER_UNQUALIFIED rejection.
    let mut req_id = 1u64;
    let mut make_cmd = |ep: u64, path: &str, body: Value| {
        req_id += 1;
        let id = req_id;
        json!({
            "type": "command",
            "request_id": id,
            "client_id": "bench-test",
            "generation": gen,
            "epoch_id": ep,
            "path": path,
            "body": body,
        })
    };

    // Allowed: torque enable + disable on bench!
    ws.send(Message::Text(make_cmd(epoch, "/api/v1/torque", json!({ "enable": true })).to_string().into()))
        .await
        .unwrap();
    let tq_reply = next_ws_typed(&mut ws).await;
    assert_ne!(tq_reply["code"], "ADAPTER_UNQUALIFIED", "enable must be allowed: {tq_reply}");
    epoch = sup.hub().latest().map_or(epoch, |s| s.obs.epoch_id);

    // Wait briefly for armed state or test refused families directly (all refuse with ADAPTER_UNQUALIFIED).
    // Refused family 1: Park / Home motion
    for (path, body) in [
        ("/api/v1/motion/home", json!({})),
        ("/api/v1/motion/unload", json!({})),
    ] {
        ws.send(Message::Text(make_cmd(epoch, path, body).to_string().into())).await.unwrap();
        let rep = next_ws_typed(&mut ws).await;
        assert_eq!(rep["code"], "ADAPTER_UNQUALIFIED", "expected ADAPTER_UNQUALIFIED for {path}, got {rep}");
    }

    // Refused family 2: Multi-joint jog, fast jog (>0.1), omitted speed_scale jog, large-step jog (>0.1 rad)
    for (label, body) in [
        ("multi_joint_jog", json!({ "target_positions": [0.05, 0.05, 0.0, 0.0, 0.0, 0.0], "speed_scale": 0.1 })),
        ("fast_jog", json!({ "target_positions": [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], "speed_scale": 0.2 })),
        ("default_speed_jog", json!({ "target_positions": [0.05, 0.0, 0.0, 0.0, 0.0, 0.0] })),
        ("large_step_jog", json!({ "target_positions": [0.2, 0.0, 0.0, 0.0, 0.0, 0.0], "speed_scale": 0.1 })),
    ] {
        ws.send(Message::Text(make_cmd(epoch, "/api/v1/motion/jog", body).to_string().into())).await.unwrap();
        let rep = next_ws_typed(&mut ws).await;
        assert_eq!(rep["code"], "ADAPTER_UNQUALIFIED", "expected ADAPTER_UNQUALIFIED for {label}, got {rep}");
    }

    // Allowed: single-joint joint-space jog at speed_scale <= 0.1 with step <= 0.1 rad!
    ws.send(Message::Text(
        make_cmd(
            epoch,
            "/api/v1/motion/jog",
            json!({ "target_positions": [0.08, 0.0, 0.0, 0.0, 0.0, 0.0], "speed_scale": 0.1 }),
        )
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let jog_ok = next_ws_typed(&mut ws).await;
    assert_ne!(jog_ok["code"], "ADAPTER_UNQUALIFIED", "single-joint slow small jog must be allowed: {jog_ok}");

    // Refused family 3: Gravity comp
    ws.send(Message::Text(make_cmd(epoch, "/api/v1/mode/gravity_comp", json!({ "enable": true })).to_string().into()))
        .await
        .unwrap();
    let gc_rep = next_ws_typed(&mut ws).await;
    assert_eq!(gc_rep["code"], "ADAPTER_UNQUALIFIED", "gravity_comp must return ADAPTER_UNQUALIFIED: {gc_rep}");

    // Refused families 4, 5, 6, 7: Cartesian move_to / move_relative / move_to_pose, sequences, grasp, measure_multiview
    for (path, body) in [
        ("/api/v1/action/move_to", json!({ "x": 0.2, "y": 0.0, "z": 0.2 })),
        ("/api/v1/action/move_relative", json!({ "dx": 0.01, "dy": 0.0, "dz": 0.0 })),
        ("/api/v1/action/move_to_pose", json!({ "name": "home" })),
        ("/api/v1/action/run_sequence", json!({ "name": "demo" })),
        ("/api/v1/action/grasp", json!({ "target": "cube" })),
        ("/api/v1/action/measure_multiview", json!({})),
    ] {
        ws.send(Message::Text(make_cmd(epoch, path, body).to_string().into())).await.unwrap();
        let rep = next_ws_typed(&mut ws).await;
        assert_eq!(rep["code"], "ADAPTER_UNQUALIFIED", "expected ADAPTER_UNQUALIFIED for {path}, got {rep}");
    }

    // Refused family 8: Teleop servo stream AND Cartesian jog (jog_armed servo frame)
    ws.send(Message::Text(
        json!({
            "type": "servo",
            "sequence_id": 1,
            "client_id": "bench-test",
            "generation": gen,
            "epoch_id": epoch,
            "positions": [0.02, 0.0, 0.0, 0.0, 0.0, 0.0],
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let servo_rep = next_ws_typed(&mut ws).await;
    assert_eq!(
        servo_rep["code"].as_str().or_else(|| servo_rep["reason"].as_str()),
        Some("ADAPTER_UNQUALIFIED"),
        "teleop servo must return ADAPTER_UNQUALIFIED: {servo_rep}"
    );

    // Cartesian jog (WS servo with jog_armed)
    ws.send(Message::Text(
        json!({
            "type": "servo",
            "sequence_id": 2,
            "client_id": "bench-test",
            "generation": gen,
            "epoch_id": epoch,
            "positions": [0.02, 0.0, 0.0, 0.0, 0.0, 0.0],
            "jog_armed": 1,
            "jog_seq": 1,
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let cart_jog_rep = next_ws_typed(&mut ws).await;
    assert_eq!(
        cart_jog_rep["code"].as_str().or_else(|| cart_jog_rep["reason"].as_str()),
        Some("ADAPTER_UNQUALIFIED"),
        "Cartesian jog must return ADAPTER_UNQUALIFIED: {cart_jog_rep}"
    );

    // Allowed: Stop + E-stop + Disable
    ws.send(Message::Text(make_cmd(epoch, "/api/v1/motion/stop", json!({})).to_string().into()))
        .await
        .unwrap();
    let stop_rep = next_ws_typed(&mut ws).await;
    assert_ne!(stop_rep["code"], "ADAPTER_UNQUALIFIED", "stop must be allowed: {stop_rep}");

    let router_estop = create_router(sup.clone(), OperatorAuth::disabled());
    let (st_estop, estop_body) = post_empty(&router_estop, "/api/v1/safety/e_stop").await;
    assert_eq!(st_estop, StatusCode::OK, "e_stop must be allowed: {estop_body}");

    srv.abort();
    handle.stop_and_join();
}

#[tokio::test]
async fn robstride_bench_only_and_damiao_feetech_unchanged() {
    // A. RobStride (doc_based_unqualified = true): policy, gravity comp, servo_slice, home/park, multi-joint jog refused;
    //    single-joint slow small jog accepted by prepare_motion & verify_motion_authority.
    let sup_rs = build_robstride_6dof_supervisor();
    {
        let mut inner = sup_rs.inner().write().await;
        let epoch = inner.safety.epoch_id();
        let cfg_snap = Arc::new(MotionConfigSnapshot::from_supervisor(&inner));
        assert!(cfg_snap.doc_based_unqualified);

        let snap = MotionPlanSnapshot {
            config: cfg_snap,
            commanded_positions: vec![0.0; 6],
            commanded_velocities: vec![0.0; 6],
            measured_positions: vec![0.0; 6],
            measured_velocities: vec![0.0; 6],
            torque_hold: None,
            power_hold: None,
            static_restricted: false,
            holding_after_clear: false,
            mit_active: false,
            has_active_trajectory: false,
            authority: PlanAuthority {
                boot: BootId::process(),
                epoch,
                lease_generation: 0,
                stop_generation: 0,
                deadline: Instant::now() + Duration::from_secs(2),
            },
            workspace_revision: inner.workspace_revision,
            motion_config_revision: inner.motion_config_revision,
        };

        // Allowed single-joint slow small jog
        let ok_jog = MotionRequest::jog(vec![0.05, 0.0, 0.0, 0.0, 0.0, 0.0], None, Some(0.1));
        assert!(prepare_motion(&snap, &ok_jog).is_ok());

        // Refused: Home, Park, multi-joint jog, >0.1 speed_scale, >0.1 rad step
        for bad_req in [
            MotionRequest::home(None),
            MotionRequest::park(),
            MotionRequest::jog(vec![0.05, 0.05, 0.0, 0.0, 0.0, 0.0], None, Some(0.1)),
            MotionRequest::jog(vec![0.05, 0.0, 0.0, 0.0, 0.0, 0.0], None, Some(0.15)),
            MotionRequest::jog(vec![0.15, 0.0, 0.0, 0.0, 0.0, 0.0], None, Some(0.1)),
        ] {
            let err = prepare_motion(&snap, &bad_req).unwrap_err();
            assert_eq!(
                armd::api::rest::ApiError::from(err).code.as_deref(),
                Some("ADAPTER_UNQUALIFIED")
            );
        }

        // Refused: policy start
        #[cfg(feature = "policy-runtime")]
        {
            let err = inner
                .check_policy_start_preconditions(armd::policy_runtime::PolicyMode::Live, epoch)
                .unwrap_err();
            assert_eq!(
                armd::api::rest::ApiError::from(err).code.as_deref(),
                Some("ADAPTER_UNQUALIFIED")
            );
        }

        // Refused: gravity comp
        let gc_blocker = inner.gravity_comp_blocker().expect("gravity comp blocked");
        assert_eq!(gc_blocker.code.as_str(), "ADAPTER_UNQUALIFIED");
        let stamp = inner.current_admission_stamp();
        let gc_err = SupervisorInner::enter_gravity_comp(
            inner.check_admission(stamp).unwrap(),
            GravityCompRequest { scale: None, damping_kd: None },
        )
        .unwrap_err();
        assert_eq!(
            armd::api::rest::ApiError::from(gc_err).code.as_deref(),
            Some("ADAPTER_UNQUALIFIED")
        );

        // Refused: legacy servo_slice
        let stamp2 = inner.current_admission_stamp();
        let srv_err = SupervisorInner::servo_slice(
            inner.check_admission(stamp2).unwrap(),
            &[0.01, 0.0, 0.0, 0.0, 0.0, 0.0],
            epoch,
        )
        .unwrap_err();
        assert_eq!(
            armd::api::rest::ApiError::from(armd::ArmError::Safety(srv_err)).code.as_deref(),
            Some("ADAPTER_UNQUALIFIED")
        );
    }

    // B. Damiao (qualified) — ZERO change: multi-joint fast large jog, home, park, servo, policy NOT refused with ADAPTER_UNQUALIFIED!
    let mut mock_dm = MockCanTransport::new();
    for id in 1u16..=7 {
        mock_dm.provide_rx_frame(CanFrame::new_standard(0x10 + id, &[id as u8, 0x80, 0, 0x80, 0x08, 0, 30, 30]).unwrap());
    }
    let dm_drv = DamiaoArmDriver::new_without_timeout_check(
        SharedCan(Arc::new(Mutex::new(mock_dm))),
        vec![1, 2, 3, 4, 5, 6, 7],
    );
    let sup_dm = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(dm_drv)));
    let router_dm = create_router(sup_dm.clone(), OperatorAuth::disabled());
    let (_, desc_dm) = get_json(&router_dm, "/api/v1/safety/describe").await;
    assert_eq!(desc_dm["hardware"]["doc_based_unqualified"], false);
    assert_eq!(desc_dm["hardware"]["bench_only_mode"]["active"], false);
    {
        let inner = sup_dm.inner().read().await;
        let epoch = inner.safety.epoch_id();
        let cfg_snap = Arc::new(MotionConfigSnapshot::from_supervisor(&inner));
        assert!(!cfg_snap.doc_based_unqualified);
        let snap = MotionPlanSnapshot {
            config: cfg_snap,
            commanded_positions: vec![0.0; 7],
            commanded_velocities: vec![0.0; 7],
            measured_positions: vec![0.0; 7],
            measured_velocities: vec![0.0; 7],
            torque_hold: None,
            power_hold: None,
            static_restricted: false,
            holding_after_clear: false,
            mit_active: false,
            has_active_trajectory: false,
            authority: PlanAuthority {
                boot: BootId::process(),
                epoch,
                lease_generation: 0,
                stop_generation: 0,
                deadline: Instant::now() + Duration::from_secs(2),
            },
            workspace_revision: inner.workspace_revision,
            motion_config_revision: inner.motion_config_revision,
        };
        // Multi-joint 0.2 rad jog with no speed_scale passes cleanly (no workspace violation, no ADAPTER_UNQUALIFIED)!
        let big_jog = MotionRequest::jog(vec![0.2, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0], None, None);
        assert!(prepare_motion(&snap, &big_jog).is_ok(), "{:?}", prepare_motion(&snap, &big_jog).err());
        assert!(prepare_motion(&snap, &MotionRequest::home(None)).is_ok());
        assert!(verify_motion_authority(&inner, MotionKind::Home, None, &[0.0; 7], Some(epoch), false)
            .map_or_else(|e| e.code() != "ADAPTER_UNQUALIFIED", |_| true));
        #[cfg(feature = "policy-runtime")]
        {
            if let Err(err) = inner.check_policy_start_preconditions(armd::policy_runtime::PolicyMode::Live, epoch) {
                assert_ne!(armd::api::rest::ApiError::from(err).code.as_deref(), Some("ADAPTER_UNQUALIFIED"));
            }
        }
        let _ = damiao::REG_READ; // keep import used
    }

    // C. Feetech (qualified) — ZERO change: multi-joint fast large jog, home NOT refused with ADAPTER_UNQUALIFIED!
    let ft_drv = FeetechArmDriver::new(SharedSerial::default(), vec![1, 2, 3, 4, 5, 6]);
    let sup_ft = Arc::new(ArmSupervisor::new(load_profile("profiles/so_arm101.json")).with_driver(Box::new(ft_drv)));
    let router_ft = create_router(sup_ft.clone(), OperatorAuth::disabled());
    let (_, desc_ft) = get_json(&router_ft, "/api/v1/safety/describe").await;
    assert_eq!(desc_ft["hardware"]["doc_based_unqualified"], false);
    assert_eq!(desc_ft["hardware"]["bench_only_mode"]["active"], false);
    {
        let inner = sup_ft.inner().read().await;
        let epoch = inner.safety.epoch_id();
        let cfg_snap = Arc::new(MotionConfigSnapshot::from_supervisor(&inner));
        assert!(!cfg_snap.doc_based_unqualified);
        let snap = MotionPlanSnapshot {
            config: cfg_snap,
            commanded_positions: vec![0.0; 6],
            commanded_velocities: vec![0.0; 6],
            measured_positions: vec![0.0; 6],
            measured_velocities: vec![0.0; 6],
            torque_hold: None,
            power_hold: None,
            static_restricted: false,
            holding_after_clear: false,
            mit_active: false,
            has_active_trajectory: false,
            authority: PlanAuthority {
                boot: BootId::process(),
                epoch,
                lease_generation: 0,
                stop_generation: 0,
                deadline: Instant::now() + Duration::from_secs(2),
            },
            workspace_revision: inner.workspace_revision,
            motion_config_revision: inner.motion_config_revision,
        };
        let big_jog = MotionRequest::jog(vec![0.4, 0.4, 0.0, 0.0, 0.0, 0.0], None, None);
        assert!(prepare_motion(&snap, &big_jog).is_ok());
        assert!(prepare_motion(&snap, &MotionRequest::home(None)).is_ok());
    }
}

#[tokio::test]
async fn bench_only_jog_refuses_overlapping_j1_j2_active_trajectory_and_nonzero_velocity() {
    use armd::rt_core::requests::motion::{
        install_jog, prepare_motion, verify_motion_authority, MotionInstallError, MotionKind,
        MotionPlanSnapshot, MotionRequest,
    };

    let sup_rs = build_robstride_6dof_supervisor();
    {
        let mut inner = sup_rs.inner().write().await;
        inner.lease_enabled = false;
        inner
            .core
            .set_unqualified_scan_status(armd::driver::UnqualifiedScanStatus::Clean);
    }
    sup_rs
        .enable_torque(sup_rs.capture_admission_stamp())
        .await
        .expect("RobStride bench enable after clean scan");
    let mut inner = sup_rs.inner().write().await;
    let epoch = inner.safety.epoch_id();
    let idle_snap = MotionPlanSnapshot::from_supervisor(&inner);
    let base = idle_snap.commanded_positions.clone();
    let mut j1_target = base.clone();
    j1_target[0] += 0.08;
    let mut j2_target = base.clone();
    j2_target[1] += 0.08;

    let j1_req = MotionRequest::jog(j1_target, None, Some(0.1));
    let j2_req = MotionRequest::jog(j2_target.clone(), None, Some(0.1));

    // 1. Both prepare cleanly against an idle snapshot; installing J1 starts an active trajectory.
    let plan_j1 = prepare_motion(&idle_snap, &j1_req).expect("J1 idle bench jog prepares");
    let plan_j2_raced = prepare_motion(&idle_snap, &j2_req).expect("J2 idle bench jog prepares");
    let stamp1 = inner.current_admission_stamp();
    install_jog(&mut inner, stamp1, &plan_j1.slot, plan_j1.heap_traj, Some(epoch), false)
        .expect("J1 bench jog installs");
    assert!(inner.active_trajectory.is_some());

    // 2. Concurrent / overlapping J2 commit while J1 trajectory is active MUST be refused with
    //    ADAPTER_UNQUALIFIED even at t=0 (when v0 is still 0.0).
    let stamp2 = inner.current_admission_stamp();
    let err_commit = install_jog(
        &mut inner,
        stamp2,
        &plan_j2_raced.slot,
        plan_j2_raced.heap_traj,
        Some(epoch),
        false,
    )
    .unwrap_err();
    assert_eq!(err_commit, MotionInstallError::AdapterUnqualified);

    // 3. Off-RT prepare_motion while J1 active trajectory is running MUST also refuse J2.
    let active_snap = MotionPlanSnapshot::from_supervisor(&inner);
    assert!(active_snap.has_active_trajectory);
    let err_prep_active = prepare_motion(&active_snap, &j2_req).unwrap_err();
    assert_eq!(
        armd::api::rest::ApiError::from(err_prep_active).code.as_deref(),
        Some("ADAPTER_UNQUALIFIED")
    );

    // 4. Even after active_trajectory clears, nonzero commanded_velocities[0] (J1 still moving)
    //    MUST refuse J2 on both prepare_motion and verify_motion_authority.
    inner.active_trajectory = None;
    inner.commanded_velocities[0] = 0.05;
    let moving_snap = MotionPlanSnapshot::from_supervisor(&inner);
    let err_prep_vel = prepare_motion(&moving_snap, &j2_req).unwrap_err();
    assert_eq!(
        armd::api::rest::ApiError::from(err_prep_vel).code.as_deref(),
        Some("ADAPTER_UNQUALIFIED")
    );
    let err_auth_vel = verify_motion_authority(
        &inner,
        MotionKind::Jog,
        Some(0.1),
        &j2_target,
        Some(epoch),
        false,
    )
    .unwrap_err();
    assert_eq!(err_auth_vel, MotionInstallError::AdapterUnqualified);

    // 5. Measured velocity sensor noise (0.00005 rad/s) on another axis MUST be ALLOWED
    //    (below 0.01 rad/s default still-velocity tolerance), while 0.05 rad/s MUST be REFUSED!
    inner.commanded_velocities.fill(0.0);
    inner.measured_velocities.fill(0.0);
    inner.measured_velocities[0] = 0.05;
    let meas_moving_snap = MotionPlanSnapshot::from_supervisor(&inner);
    let err_prep_meas = prepare_motion(&meas_moving_snap, &j2_req).unwrap_err();
    assert_eq!(
        armd::api::rest::ApiError::from(err_prep_meas).code.as_deref(),
        Some("ADAPTER_UNQUALIFIED")
    );
    let err_auth_meas = verify_motion_authority(
        &inner,
        MotionKind::Jog,
        Some(0.1),
        &j2_target,
        Some(epoch),
        false,
    )
    .unwrap_err();
    assert_eq!(err_auth_meas, MotionInstallError::AdapterUnqualified);

    // 6. Small sensor velocity noise (0.00005 rad/s) on J1 (other axis) MUST NOT block J2!
    inner.measured_velocities[0] = 0.00005;
    let noise_snap = MotionPlanSnapshot::from_supervisor(&inner);
    let plan_j2_noise = prepare_motion(&noise_snap, &j2_req)
        .expect("0.00005 rad/s sensor noise on J1 must not block J2 bench jog");
    assert!(
        verify_motion_authority(&inner, MotionKind::Jog, Some(0.1), &j2_target, Some(epoch), false)
            .is_ok(),
        "0.00005 rad/s measured noise must pass verify_motion_authority"
    );

    // 7. Profile resting_pose.max_velocity overrides default 0.01 rad/s tolerance.
    let mut custom_rp = armd::model::RestingPosePolicy::rebot_dm();
    custom_rp.max_velocity = 0.06;
    custom_rp.joint_max_velocities.clear();
    inner.config.resting_pose = Some(custom_rp);
    inner.measured_velocities[0] = 0.05; // < 0.06 profile tolerance -> allowed
    let rp_ok_snap = MotionPlanSnapshot::from_supervisor(&inner);
    assert!(
        prepare_motion(&rp_ok_snap, &j2_req).is_ok(),
        "measured 0.05 rad/s below profile still-velocity tolerance 0.06 must be allowed"
    );
    inner.measured_velocities[0] = 0.07; // > 0.06 profile tolerance -> refused
    let rp_refuse_snap = MotionPlanSnapshot::from_supervisor(&inner);
    assert_eq!(
        armd::api::rest::ApiError::from(prepare_motion(&rp_refuse_snap, &j2_req).unwrap_err())
            .code
            .as_deref(),
        Some("ADAPTER_UNQUALIFIED")
    );
    inner.config.resting_pose = None;

    // 8. Once J1 is within default still-velocity tolerance (0.00005 rad/s), J2 installs cleanly!
    inner.measured_velocities[0] = 0.00005;
    let stamp3 = inner.current_admission_stamp();
    install_jog(&mut inner, stamp3, &plan_j2_noise.slot, plan_j2_noise.heap_traj, Some(epoch), false)
        .expect("J2 installs when J1 only has 0.00005 rad/s noise");
}
