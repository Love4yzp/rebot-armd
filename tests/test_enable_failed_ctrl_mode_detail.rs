//! Milestone 2b-i integration tests: typed `ctrl_mode_readback_mismatch` detail on
//! `ENABLE_FAILED` across both RT executor and legacy WS paths, absence for other
//! `ENABLE_FAILED` causes (including after a prior mismatch), `MOTOR_TIMEOUT_UNSET`
//! compatibility, and REST `ApiError` serialization.

#[path = "mit_support/mod.rs"]
mod mit_support;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::body::to_bytes;
use axum::http::StatusCode;
use axum::response::IntoResponse;
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

use armd::api::rest::ApiError;
use armd::driver::{
    gripper_drive_from_profile, CtrlModeReadbackMismatchInfo, DamiaoArmDriver,
    RangeCheckStatus, MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION, MOTOR_TIMEOUT_UNSET_REPAIR_HINT,
};
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::requests::lease::map_torque_code_to_api_error;
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth, SafetyState};
use mit_support::FakeBus;

fn b601_config() -> ArmConfig {
    ArmConfig {
        lease_timeout_ms: 5_000,
        ..ArmConfig::rebot_dm()
    }
}

fn b601_limits(cfg: &ArmConfig) -> Vec<DamiaoLimits> {
    cfg.damiao_ranges
        .as_ref()
        .expect("rebot_dm ranges")
        .iter()
        .map(|r| r.limits())
        .collect()
}

fn make_bus_and_driver(cfg: &ArmConfig) -> (FakeBus, DamiaoArmDriver<FakeBus>) {
    let limits = b601_limits(cfg);
    let bus = FakeBus::new(&limits);
    bus.with(|s| {
        for i in 0..6 {
            s.motors[i].set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
        s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
        s.push_all_feedback();
    });
    let ids: Vec<u16> = (1..=7).collect();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), ids)
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(cfg).unwrap())
        .unwrap()
        .with_timeout_verification(cfg.expected_timeout_counts.clone())
        .unwrap();
    let rc = drv.check_mapping_ranges();
    assert_eq!(rc.status, RangeCheckStatus::Passed);
    (bus, drv)
}

async fn ws_cmd(
    ws: &mut tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    msg: Value,
    want_types: &[&str],
) -> Value {
    ws.send(Message::Text(msg.to_string().into()))
        .await
        .unwrap();
    let dl = Instant::now() + Duration::from_secs(5);
    while Instant::now() < dl {
        let next = tokio::time::timeout(Duration::from_millis(200), ws.next()).await;
        if let Ok(Some(Ok(Message::Text(txt)))) = next {
            if let Ok(v) = serde_json::from_str::<Value>(&txt) {
                if let Some(t) = v["type"].as_str() {
                    if want_types.contains(&t) {
                        return v;
                    }
                }
            }
        }
    }
    panic!("timed out waiting for {want_types:?}");
}

async fn wait_fresh_observation(sup: &ArmSupervisor) {
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl {
        if sup.observation().await.is_ok_and(|o| o.feedback_valid) {
            return;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    panic!("timed out waiting for fresh observation");
}

fn spawn_feedback_feeder(bus: FakeBus) -> (Arc<AtomicBool>, tokio::task::JoinHandle<()>) {
    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = stop.clone();
    let task = tokio::spawn(async move {
        while !stop_bg.load(Ordering::Relaxed) {
            bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
    });
    (stop, task)
}

async fn start_ws_server(
    sup: Arc<ArmSupervisor>,
) -> (
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>,
    tokio::task::JoinHandle<()>,
) {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup, OperatorAuth::disabled());
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });
    let (ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws?obs_hz=5"))
        .await
        .unwrap();
    (ws, server)
}

async fn torque_cmd(
    ws: &mut tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    req_id: u64,
    gen: u64,
    epoch_id: u64,
    enable: bool,
) -> Value {
    ws_cmd(
        ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": gen,
            "epoch_id": epoch_id,
            "path": "/api/v1/torque",
            "body": { "enable": enable }
        }),
        &["command_ack", "command_reject"],
    )
    .await
}

async fn clear_fault_cmd(
    ws: &mut tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    req_id: u64,
    gen: u64,
    epoch_id: u64,
) -> Value {
    ws_cmd(
        ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": gen,
            "epoch_id": epoch_id,
            "path": "/api/v1/safety/clear_fault",
            "body": {}
        }),
        &["command_ack", "command_reject"],
    )
    .await
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_ws_enable_failed_j7_ctrl_mode_mismatch_and_absence_on_other_causes() {
    let cfg = b601_config();
    let (bus, drv) = make_bus_and_driver(&cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(drv)).await.unwrap();

    let (stop_feed, feed_task) = spawn_feedback_feeder(bus.clone());
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_fresh_observation(&sup).await;
    let (mut ws, server) = start_ws_server(sup.clone()).await;

    let lease = ws_cmd(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "msr_2b1_exec", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = lease["generation"].as_u64().unwrap();

    // 1. Enable once so J7 CTRL_MODE=4 (POS_FORCE) is verified, then disable cleanly.
    let ep = sup.observation().await.unwrap().epoch_id;
    let ack1 = torque_cmd(&mut ws, 1, gen, ep, true).await;
    assert_eq!(ack1["type"], json!("command_ack"), "initial enable failed: {ack1}");
    let ep = sup.observation().await.unwrap().epoch_id;
    let ack2 = torque_cmd(&mut ws, 2, gen, ep, false).await;
    assert_eq!(ack2["type"], json!("command_ack"), "initial disable failed: {ack2}");

    // 2. Drift J7 CTRL_MODE from 4 (POS_FORCE) to 2 (POS_VEL) on FakeBus.
    bus.with(|s| {
        s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
    });
    let ep = sup.observation().await.unwrap().epoch_id;
    let rej_j7 = torque_cmd(&mut ws, 3, gen, ep, true).await;
    println!("EXECUTOR_ENABLE_FAILED_JSON={rej_j7}");

    assert_eq!(rej_j7["type"], json!("command_reject"), "{rej_j7}");
    assert_eq!(rej_j7["status"], json!(409), "{rej_j7}");
    assert_eq!(rej_j7["code"], json!("ENABLE_FAILED"), "{rej_j7}");
    assert_eq!(rej_j7["error"], json!("ENABLE_FAILED"), "{rej_j7}");
    assert_eq!(rej_j7["message"], json!("Hardware torque enable failed"), "{rej_j7}");
    assert_eq!(
        rej_j7["ctrl_mode_readback_mismatch"],
        json!({"joint": 7, "expected": 4, "observed": 2}),
        "must carry 1-based J7 ctrl_mode_readback_mismatch: {rej_j7}"
    );
    // The typed refusal is stamped with the request's epoch (the fault it raises may advance it).
    assert_eq!(rej_j7["epoch_id"], json!(ep), "{rej_j7}");
    assert!(matches!(sup.observation().await.unwrap().safety_state, SafetyState::Fault(_)));

    // 3. Clear fault, restore J7 via a clean Enable, then disable and silence J7.
    //    The RT preflight reports the missing reply while Idle and omits the prior mismatch detail.
    let ep = sup.observation().await.unwrap().epoch_id;
    let cleared = clear_fault_cmd(&mut ws, 4, gen, ep).await;
    assert_eq!(cleared["type"], json!("command_ack"), "clear_fault failed: {cleared}");

    let ep = sup.observation().await.unwrap().epoch_id;
    let ack_recover = torque_cmd(&mut ws, 5, gen, ep, true).await;
    assert_eq!(ack_recover["type"], json!("command_ack"), "recovery enable failed: {ack_recover}");
    let ep = sup.observation().await.unwrap().epoch_id;
    let ack_off = torque_cmd(&mut ws, 6, gen, ep, false).await;
    assert_eq!(ack_off["type"], json!("command_ack"), "disable failed: {ack_off}");

    bus.with(|s| {
        s.motors[6].silent = true;
    });
    let ep = sup.observation().await.unwrap().epoch_id;
    let rej_silent = torque_cmd(&mut ws, 7, gen, ep, true).await;
    assert_eq!(rej_silent["type"], json!("command_reject"), "{rej_silent}");
    assert_eq!(rej_silent["code"], json!("MOTOR_NO_REPLY"), "{rej_silent}");
    assert_eq!(rej_silent["joints"], json!(["gripper"]), "{rej_silent}");
    assert_eq!(rej_silent["recoverable"], json!(true), "{rej_silent}");
    assert!(
        !rej_silent
            .as_object()
            .unwrap()
            .contains_key("ctrl_mode_readback_mismatch"),
        "silent J7 must omit ctrl_mode_readback_mismatch: {rej_silent}"
    );
    assert_eq!(sup.observation().await.unwrap().safety_state, SafetyState::Idle);

    let _ = ws.close(None).await;
    stop_feed.store(true, Ordering::Relaxed);
    let _ = feed_task.await;
    handle.stop_and_join();
    server.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_ws_enable_failed_j7_ctrl_mode_mismatch_and_absence_on_other_causes() {
    let cfg = b601_config();
    let (bus, drv) = make_bus_and_driver(&cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(drv)).await.unwrap();

    let (stop_feed, feed_task) = spawn_feedback_feeder(bus.clone());
    let stop_tick = Arc::new(AtomicBool::new(false));
    let stop_tick_bg = stop_tick.clone();
    let sup_tick = sup.clone();
    let tick_task = tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(10));
        while !stop_tick_bg.load(Ordering::Relaxed) {
            interval.tick().await;
            sup_tick.control_tick(0.02).await;
        }
    });
    wait_fresh_observation(&sup).await;
    let (mut ws, server) = start_ws_server(sup.clone()).await;

    let lease = ws_cmd(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "msr_2b1_legacy", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = lease["generation"].as_u64().unwrap();

    // 1. Enable once to verify J7=4, then disable cleanly.
    let ep = sup.observation().await.unwrap().epoch_id;
    let ack1 = torque_cmd(&mut ws, 1, gen, ep, true).await;
    assert_eq!(ack1["type"], json!("command_ack"), "legacy initial enable failed: {ack1}");
    let ep = sup.observation().await.unwrap().epoch_id;
    let ack2 = torque_cmd(&mut ws, 2, gen, ep, false).await;
    assert_eq!(ack2["type"], json!("command_ack"), "legacy initial disable failed: {ack2}");

    // 2. Drift J7 CTRL_MODE to 2 -> legacy path keeps CLEAR_FAULT_REJECTED and attaches detail.
    bus.with(|s| {
        s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
    });
    let ep = sup.observation().await.unwrap().epoch_id;
    let rej_j7 = torque_cmd(&mut ws, 3, gen, ep, true).await;
    assert_eq!(rej_j7["type"], json!("command_reject"), "{rej_j7}");
    assert_eq!(rej_j7["status"], json!(409), "{rej_j7}");
    assert_eq!(rej_j7["code"], json!("CLEAR_FAULT_REJECTED"), "{rej_j7}");
    assert_eq!(rej_j7["safety_state"], json!("Fault"), "{rej_j7}");
    assert_eq!(
        rej_j7["ctrl_mode_readback_mismatch"],
        json!({"joint": 7, "expected": 4, "observed": 2}),
        "legacy WS must carry 1-based J7 ctrl_mode_readback_mismatch: {rej_j7}"
    );

    // 3. Clear fault, recover enable/disable, then fail with silent J7 (non-mismatch cause).
    let ep = sup.observation().await.unwrap().epoch_id;
    let cleared = clear_fault_cmd(&mut ws, 4, gen, ep).await;
    assert_eq!(cleared["type"], json!("command_ack"), "legacy clear_fault failed: {cleared}");
    let ep = sup.observation().await.unwrap().epoch_id;
    let ack_rec = torque_cmd(&mut ws, 5, gen, ep, true).await;
    assert_eq!(ack_rec["type"], json!("command_ack"), "legacy recovery enable failed: {ack_rec}");
    let ep = sup.observation().await.unwrap().epoch_id;
    let ack_off = torque_cmd(&mut ws, 6, gen, ep, false).await;
    assert_eq!(ack_off["type"], json!("command_ack"), "legacy disable failed: {ack_off}");

    bus.with(|s| {
        s.motors[6].silent = true;
    });
    let ep = sup.observation().await.unwrap().epoch_id;
    let rej_silent = torque_cmd(&mut ws, 7, gen, ep, true).await;
    assert_eq!(rej_silent["type"], json!("command_reject"), "{rej_silent}");
    assert_eq!(rej_silent["code"], json!("CLEAR_FAULT_REJECTED"), "{rej_silent}");
    assert!(
        !rej_silent
            .as_object()
            .unwrap()
            .contains_key("ctrl_mode_readback_mismatch"),
        "legacy non-mismatch EnableFailed must omit ctrl_mode_readback_mismatch: {rej_silent}"
    );

    let _ = ws.close(None).await;
    stop_tick.store(true, Ordering::Relaxed);
    stop_feed.store(true, Ordering::Relaxed);
    let _ = tick_task.await;
    let _ = feed_task.await;
    server.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_ws_motor_timeout_unset_details_unchanged_and_rest_helper_flattens_ctrl_mode() {
    let cfg = b601_config();
    let (bus, drv) = make_bus_and_driver(&cfg);
    bus.with(|s| {
        s.motors[1].set_reg_u32(damiao::RID_TIMEOUT, 0);
        s.motors[1].ignore_timeout_writes = true; // Enable's restore attempt does not stick
    });
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(drv)).await.unwrap();

    let (stop_feed, feed_task) = spawn_feedback_feeder(bus.clone());
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_fresh_observation(&sup).await;
    let (mut ws, server) = start_ws_server(sup.clone()).await;

    let lease = ws_cmd(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "msr_2b1_timeout", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = lease["generation"].as_u64().unwrap();
    let ep = sup.observation().await.unwrap().epoch_id;

    let rej = torque_cmd(&mut ws, 1, gen, ep, true).await;
    assert_eq!(rej["type"], json!("command_reject"), "{rej}");
    assert_eq!(rej["status"], json!(409), "{rej}");
    assert_eq!(rej["code"], json!("MOTOR_TIMEOUT_UNSET"), "{rej}");
    assert_eq!(rej["safety_state"], json!("Idle"), "{rej}");
    assert_eq!(rej["recovery_action"], json!(MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION), "{rej}");
    assert_eq!(rej["repair"], json!(MOTOR_TIMEOUT_UNSET_REPAIR_HINT), "{rej}");
    assert_eq!(rej["joints"], json!(["joint_2"]), "{rej}");
    assert_eq!(rej["expected"], json!({"joint_2": 2000}), "{rej}");
    assert_eq!(rej["observed"], json!({"joint_2": 0}), "{rej}");
    assert!(
        !rej.as_object()
            .unwrap()
            .contains_key("ctrl_mode_readback_mismatch"),
        "MOTOR_TIMEOUT_UNSET must not include ctrl_mode_readback_mismatch: {rej}"
    );

    // REST ApiError projection preserves status/code/error/message and flattens the field.
    fn assert_copy<T: Copy>() {}
    assert_copy::<CtrlModeReadbackMismatchInfo>();
    let info = CtrlModeReadbackMismatchInfo::new(6, 4, 2);
    assert_eq!(info.joint_one_based(), 7);
    let api_err: ApiError = map_torque_code_to_api_error("ENABLE_FAILED", None)
        .with_ctrl_mode_readback_mismatch(info);
    let resp = api_err.into_response();
    assert_eq!(resp.status(), StatusCode::CONFLICT);
    let bytes = to_bytes(resp.into_body(), 64 * 1024).await.unwrap();
    let body: Value = serde_json::from_slice(&bytes).unwrap();
    assert_eq!(body["code"], json!("ENABLE_FAILED"));
    assert_eq!(body["error"], json!("ENABLE_FAILED"));
    assert_eq!(body["message"], json!("Hardware torque enable failed"));
    assert_eq!(
        body["ctrl_mode_readback_mismatch"],
        json!({"joint": 7, "expected": 4, "observed": 2})
    );

    let _ = ws.close(None).await;
    stop_feed.store(true, Ordering::Relaxed);
    let _ = feed_task.await;
    handle.stop_and_join();
    server.abort();
}
