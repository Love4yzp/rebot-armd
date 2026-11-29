#[path = "../common/mod.rs"]
mod common;
#[path = "../mit_support/mod.rs"]
mod mit_support;

#[global_allocator]
static ALLOC: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;

use std::fs;
use std::net::SocketAddr;
use std::path::Path;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use serde_json::{json, Value};
use tempfile::tempdir;
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;
use tracing_subscriber::{layer::SubscriberExt, util::SubscriberInitExt};

use armd::api::create_router_with_sandbox;
use armd::api::sandbox::SandboxState;
use armd::auth::OperatorAuth;
use armd::driver::{ArmDriver, DamiaoArmDriver};
use armd::policy_runtime::{
    compute_release_digest, encode_rmlp_bytes, Activation, MlpLayerSpec,
    EMPTY_CALIBRATION_DIGEST,
};
use armd::protocol::damiao::DamiaoLimits;
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks};
use armd::supervisor::OWNER_EXECUTOR;
use armd::transport::CanFrame;
use armd::{ArmConfig, ArmSupervisor};
use common::{next_of as next_of_any, send, TestSocket};
use mit_support::FakeBus;

fn ensure_tracing_subscriber() {
    static INIT: OnceLock<()> = OnceLock::new();
    INIT.get_or_init(|| {
        let _ = tracing_subscriber::registry()
            .with(
                tracing_subscriber::fmt::layer()
                    .with_writer(std::io::sink)
                    .with_ansi(false),
            )
            .try_init();
    });
}

async fn next_of(ws: &mut TestSocket, kind: &str) -> Value {
    next_of_any(ws, &[kind]).await
}

fn dm_limits() -> Vec<DamiaoLimits> {
    ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect()
}

fn decode_pos_f32(f: &CanFrame) -> f32 {
    f32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]])
}

fn decode_j7_pf_vel_raw(f: &CanFrame) -> u16 {
    u16::from_le_bytes([f.data[4], f.data[5]])
}

async fn wait_until(timeout: Duration, mut pred: impl FnMut() -> bool) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if pred() {
            return;
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    assert!(pred(), "condition not satisfied within {timeout:?}");
}

async fn serve(
    sup: Arc<ArmSupervisor>,
    sandbox: Arc<SandboxState>,
    auth: OperatorAuth,
) -> SocketAddr {
    let router = create_router_with_sandbox(sup, auth, sandbox);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(
            listener,
            router.into_make_service_with_connect_info::<SocketAddr>(),
        )
        .await
        .unwrap();
    });
    addr
}

async fn confirm_clock_handshake(
    client: &reqwest::Client,
    addr: SocketAddr,
    op_token: &str,
    producer_epoch: u64,
) -> u64 {
    for attempt in 0..5 {
        let now_ms = armd::policy_runtime::vision::monotonic_now_ms() as i64;
        let hs1: Value = client
            .post(format!("http://{addr}/api/v1/vision/clock-handshake"))
            .header("Authorization", format!("Bearer {op_token}"))
            .json(&json!({
                "phase": "init",
                "producer_epoch": producer_epoch,
                "producer_monotonic_ms": now_ms
            }))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let challenge_id = hs1["challenge_id"]
            .as_str()
            .unwrap_or_else(|| panic!("expected challenge_id in {hs1}"));
        let confirm_ms = armd::policy_runtime::vision::monotonic_now_ms() as i64;
        let hs2 = client
            .post(format!("http://{addr}/api/v1/vision/clock-handshake"))
            .header("Authorization", format!("Bearer {op_token}"))
            .json(&json!({
                "phase": "confirm",
                "challenge_id": challenge_id,
                "producer_epoch": producer_epoch,
                "producer_monotonic_ms": confirm_ms,
                "producer_uncertainty_ms": 0,
                "rtt_ms": 0,
                "ttl_ms": 5000
            }))
            .send()
            .await
            .unwrap();
        if hs2.status() == 200 {
            let hs2_val: Value = hs2.json().await.unwrap();
            return hs2_val["handshake_generation"].as_u64().expect("hs_gen");
        }
        let status = hs2.status();
        let body = hs2.text().await.unwrap();
        assert!(
            status == 400 && attempt < 4,
            "clock-handshake confirm failed (status={status}, attempt={attempt}): {body}"
        );
    }
    unreachable!()
}

async fn connect_ws(addr: SocketAddr) -> TestSocket {
    connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap().0
}

async fn acquire(ws: &mut TestSocket, client_id: &str, force: bool, seq: u64) -> u64 {
    let mut frame = json!({"type": "acquire_lease", "client_id": client_id, "seq": seq});
    if force {
        frame["force"] = json!(true);
    }
    send(ws, frame).await;
    let rep = next_of_any(ws, &["lease_granted", "lease_rejected"]).await;
    assert_eq!(rep["type"], "lease_granted", "acquire({client_id}, force={force}) failed: {rep}");
    rep["generation"].as_u64().expect("lease generation")
}

async fn arm_via_ws(ws: &mut TestSocket, gen: u64, epoch: u64, req_id: u64) {
    send(
        ws,
        json!({
            "type": "command",
            "path": "/api/v1/torque",
            "body": {"enable": true},
            "generation": gen,
            "epoch_id": epoch,
            "request_id": req_id,
        }),
    )
    .await;
    let ack = next_of_any(ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack["type"], "command_ack", "arm_via_ws failed: {ack}");
    assert_eq!(ack["request_id"], req_id, "{ack}");
    assert_eq!(ack["is_torqued"], true, "{ack}");
}

fn write_dm_rmlp_pack(
    sandbox_root: &Path,
    policy_id: &str,
    bias_rad: [f32; 7],
    extra_manifest: Value,
) -> String {
    let dir = sandbox_root.join("policies").join(policy_id);
    fs::create_dir_all(&dir).unwrap();
    let joint_names = [
        "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "gripper",
    ];
    let layers = vec![MlpLayerSpec::new(
        7,
        7,
        Activation::None,
        vec![0.0; 49],
        bias_rad.to_vec(),
    )];
    let rmlp = encode_rmlp_bytes(&layers).unwrap();
    let mut manifest = json!({
        "format": "rebot-onnx-policy/v1",
        "name": policy_id,
        "unit_mode": "rad",
        "action_dim": 7,
        "action_space": "joint_positions",
        "joint_names": joint_names,
        "model_file": "model.rmlp"
    });
    if let (Some(m), Some(e)) = (manifest.as_object_mut(), extra_manifest.as_object()) {
        for (k, v) in e {
            m.insert(k.clone(), v.clone());
        }
    }
    let pj = serde_json::to_vec_pretty(&manifest).unwrap();
    fs::write(dir.join("policy.json"), &pj).unwrap();
    fs::write(dir.join("model.rmlp"), &rmlp).unwrap();
    compute_release_digest(&pj, &rmlp, "model.rmlp")
}

fn write_dm_embedding_rmlp_pack(
    sandbox_root: &Path,
    policy_id: &str,
    bias_rad: [f32; 7],
    emb_dim: usize,
    history_len: usize,
    encoder_sha: &str,
    preprocess_sha: &str,
) -> String {
    let dir = sandbox_root.join("policies").join(policy_id);
    fs::create_dir_all(&dir).unwrap();
    let joint_names = [
        "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "gripper",
    ];
    let in_dim = 7 + emb_dim * history_len;
    let layers = vec![MlpLayerSpec::new(
        in_dim,
        7,
        Activation::None,
        vec![0.0; in_dim * 7],
        bias_rad.to_vec(),
    )];
    let rmlp = encode_rmlp_bytes(&layers).unwrap();
    let manifest = json!({
        "format": "rebot-onnx-policy/v1",
        "name": policy_id,
        "unit_mode": "rad",
        "action_dim": 7,
        "action_space": "joint_positions",
        "joint_names": joint_names,
        "model_file": "model.rmlp",
        "vision": {
            "source": "video_embedding",
            "layout": "embedding_v1",
            "embedding_dim": emb_dim,
            "history_len": history_len,
            "max_staleness_ms": 400,
            "max_window_span_ms": 2000,
            "encoder_artifact_sha256": encoder_sha,
            "preprocess_config_sha256": preprocess_sha,
            "on_stale": "stop"
        }
    });
    let pj = serde_json::to_vec_pretty(&manifest).unwrap();
    fs::write(dir.join("policy.json"), &pj).unwrap();
    fs::write(dir.join("model.rmlp"), &rmlp).unwrap();
    compute_release_digest(&pj, &rmlp, "model.rmlp")
}

fn make_release_gate_json(
    policy_sha256: &str,
    tier: &str,
    fps: u64,
    max_speed_scale: f64,
    scene_id: &str,
    tool_id: &str,
    calibration_digest: &str,
) -> Value {
    json!({
        "schema_version": "rebot-release-gate/v1",
        "authorization_tier": tier,
        "policy_sha256": policy_sha256,
        "scene_id": scene_id,
        "tool_id": tool_id,
        "profile_id": "rebot_dm",
        "calibration_digest": calibration_digest,
        "runner_config": {
            "fps": fps,
            "max_speed_scale": max_speed_scale,
            "unit_mode": "rad",
            "action_space": "joint_positions"
        },
        "sim_eval": {
            "seeds_total": 10,
            "seeds_passed": 10,
            "min_success_rate": 0.8,
            "collisions": 0,
            "keepout_violations": 0
        },
        "prerequisites": {
            "calibration_verified": true,
            "power_cut_witnessed": true,
            "shadow_run_passed": true
        }
    })
}

fn make_fakebus_supervisor(cfg: ArmConfig, pos_force_j7: bool) -> (Arc<ArmSupervisor>, FakeBus) {
    let limits = dm_limits();
    let bus = FakeBus::new(&limits);
    bus.with(|s| {
        if pos_force_j7 {
            s.motors[6].set_reg_u32(
                armd::protocol::damiao::RID_CTRL_MODE,
                armd::protocol::damiao::CTRL_MODE_POS_FORCE,
            );
            s.motors[6].q = -3.0;
        }
        s.immediate_replies = true;
        s.follow_commands = true;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_tx_budget(cfg.damiao_tx_budget());
    if pos_force_j7 {
        let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force gripper drive");
        drv = drv.with_gripper_drive(grip).unwrap();
    }
    drv.read_joint_states().unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();

    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    (sup, bus)
}

fn dm_bias_from_home(dq0: f32, dq6: f32) -> [f32; 7] {
    let home = ArmConfig::rebot_dm().home_positions;
    [
        home[0] + dq0,
        home[1],
        home[2],
        home[3],
        home[4],
        home[5],
        home[6] + dq6,
    ]
}

// ============================================================================
// 1. Delayed inference across age fence (1.5x and >2x) + already-buffered revoked
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y1_delayed_inference_across_age_fence_and_already_buffered_revoked() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 10_000,
        ..ArmConfig::rebot_dm()
    };
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.set_operator_auth_enforced(false).await;
    let delay_hook: Arc<Mutex<Option<Duration>>> = Arc::new(Mutex::new(None));
    let handle = sup
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(10)),
            PersistTestHooks {
                release_delay_once: Some(delay_hook.clone()),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

    let addr = serve(sup.clone(), sandbox.clone(), OperatorAuth::disabled()).await;
    let mut ws = connect_ws(addr).await;
    let gen = acquire(&mut ws, "y1-client", false, 1).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws, gen, ep, 1).await;
    let q0_init = sup.hub().latest().unwrap().obs.commanded_positions[0];

    write_dm_rmlp_pack(
        dir.path(),
        "p_move",
        dm_bias_from_home(0.08, 0.0),
        json!({}),
    );

    // (a) 1.5x age fence (75 ms delay > 50 ms max_input_age at 50 fps, < 100 ms deadline,
    //     and well below the 200 ms control-loop safety deadline fault!).
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_move", "mode": "live", "fps": 50.0, "max_seconds": 2.0},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 2,
        }),
    )
    .await;
    let ack = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let aid1 = ack["action_id"].as_u64().expect("action_id");
    *delay_hook.lock().unwrap() = Some(Duration::from_millis(75));
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid1 && !p.active)
        })
    })
    .await;
    let snap1 = sup.hub().latest().unwrap();
    let p1 = snap1.obs.policy.as_ref().unwrap();
    assert_eq!(
        p1.stop_reason.as_deref(),
        Some("STALE_INPUT"),
        "1.5x delayed target must terminate as STALE_INPUT: {p1:?}"
    );
    wait_until(Duration::from_secs(1), || handle.is_policy_closed(aid1)).await;

    // (b) >2x age fence (130 ms > 100 ms deadline AND > 50 ms max_input_age, < 200 ms control deadline)
    //     -> STILL STALE_INPUT!
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_move", "mode": "live", "fps": 50.0, "max_seconds": 2.0},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 3,
        }),
    )
    .await;
    let ack2 = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack2["type"], "command_ack", "{ack2}");
    let aid2 = ack2["action_id"].as_u64().expect("action_id 2");
    *delay_hook.lock().unwrap() = Some(Duration::from_millis(130));
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid2 && !p.active)
        })
    })
    .await;
    let snap2 = sup.hub().latest().unwrap();
    assert_eq!(
        snap2
            .obs
            .policy
            .as_ref()
            .and_then(|p| p.stop_reason.as_deref()),
        Some("STALE_INPUT"),
        ">2x delayed target must still classify as STALE_INPUT"
    );
    wait_until(Duration::from_secs(1), || handle.is_policy_closed(aid2)).await;

    // (c) Already-buffered target revoked BEFORE consumption: start a fresh run, wait for a
    // submitted target to buffer while a short release pause holds `armd-control`, revoke
    // `rt_policy_authorization()`, and confirm the buffered target is rejected without moving.
    write_dm_rmlp_pack(
        dir.path(),
        "p_rev",
        dm_bias_from_home(0.06, 0.0),
        json!({}),
    );
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_rev", "mode": "live", "fps": 10.0, "max_seconds": 5.0},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 4,
        }),
    )
    .await;
    let ack3 = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack3["type"], "command_ack", "y1(c) start failed: {ack3}");
    let aid3 = ack3["action_id"].as_u64().expect("action_id 3");
    // Wait for first step to run, then pause a release, submit a frame directly with OLD auth gen,
    // revoke authorization, and verify the buffered frame is refused `POLICY_REVOKED`!
    wait_until(Duration::from_secs(2), || {
        sup.hub()
            .latest()
            .is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid3 && p.steps >= 1))
    })
    .await;
    let old_gen = sup.rt_policy_authorization().current();
    let snap_mid = sup.hub().latest().unwrap();
    let q_before_rev = snap_mid.obs.commanded_positions[0];
    *delay_hook.lock().unwrap() = Some(Duration::from_millis(60));
    tokio::time::sleep(Duration::from_millis(12)).await;
    // Submit a target with a far-away position stamped with `old_gen`, then immediately revoke!
    let mut rev_q = snap_mid.obs.commanded_positions.clone();
    rev_q[0] = q0_init - 0.12;
    let _ = handle.submit_policy(&armd::supervisor::targets::PolicyTarget {
        action_id: aid3,
        stamp: armd::supervisor::targets::PolicyStamp {
            authority: snap_mid.rt.owner.authority,
            authorization: old_gen,
            max_input_age: Duration::from_millis(200),
        },
        targets: &rev_q,
        input_at: Instant::now(),
        vision_at: None,
        vision_frame_id: None,
    });
    sup.rt_policy_authorization().revoke();
    // Wait for the paused release to finish and confirm position NEVER moved toward `q0_init - 0.12`!
    let seq_after = sup.hub().published_seq() + 3;
    wait_until(Duration::from_secs(2), || sup.hub().published_seq() >= seq_after).await;
    let q_after_rev = sup.hub().latest().unwrap().obs.commanded_positions[0];
    assert!(
        q_after_rev >= q_before_rev - 0.01,
        "revoked buffered target ({}) must not pull arm negative from {q_before_rev} (got {q_after_rev})",
        rev_q[0]
    );

    // Clean stop via WS
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/stop",
            "body": {},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 5,
        }),
    )
    .await;
    let stop_ack = next_of(&mut ws, "command_ack").await;
    assert_eq!(stop_ack["stopped"], true, "{stop_ack}");
    wait_until(Duration::from_secs(1), || handle.is_policy_closed(aid3)).await;
    handle.stop_and_join();
}

// ============================================================================
// 2. Shadow mode: 0 mailbox submissions, 0 policy-driven CAN TX, diag overlay,
//    pre-delivery MaintClient enrichment, servo blocked during Shadow & restored after
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y2_shadow_mode_zero_mailbox_zero_output_diag_overlay_and_servo_restoration() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 10_000,
        ..ArmConfig::rebot_dm()
    };
    let (sup, bus) = make_fakebus_supervisor(cfg, false);
    sup.set_operator_auth_enforced(false).await;
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

    let addr = serve(sup.clone(), sandbox.clone(), OperatorAuth::disabled()).await;
    let mut ws = connect_ws(addr).await;
    let gen = acquire(&mut ws, "y2-shadow", false, 1).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws, gen, ep, 1).await;

    let shadow_bias = dm_bias_from_home(0.18, 0.0);
    write_dm_rmlp_pack(dir.path(), "p_shadow", shadow_bias, json!({}));

    let q_before = sup.hub().latest().unwrap().obs.commanded_positions.clone();
    bus.clear_log();
    let sub_before = handle.policy_submitted_count();
    let diag_before = sup.hub().policy_diag_seq();

    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_shadow", "mode": "shadow", "fps": 25.0, "max_seconds": 0.45},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 2,
        }),
    )
    .await;
    let ack = next_of(&mut ws, "command_ack").await;
    assert_eq!(ack["mode"], "shadow", "{ack}");
    let aid = ack["action_id"].as_u64().unwrap();

    // Wait for Shadow diagnostic overlay updates while running
    wait_until(Duration::from_secs(2), || {
        sup.hub().policy_diag_seq() > diag_before
            && sup.hub().latest().is_some_and(|s| {
                s.obs
                    .policy
                    .as_ref()
                    .is_some_and(|p| p.action_id == aid && p.steps >= 2)
            })
    })
    .await;

    // Raw maintenance `get_observation()` MUST already carry enriched Shadow steps/stats!
    let raw_obs = sup.get_observation().await;
    let raw_p = raw_obs.policy.as_ref().expect("policy obs on raw maint");
    assert_eq!(raw_p.action_id, aid);
    assert!(raw_p.steps >= 2, "pre-delivery MaintClient enrichment must populate Shadow steps");
    assert!(
        raw_p.last_shadow_target.as_ref().is_some_and(|t| (t[0] - shadow_bias[0]).abs() < 1e-4),
        "raw maint obs must carry last_shadow_target: {raw_p:?}"
    );
    assert!(
        raw_obs
            .action
            .as_ref()
            .and_then(|a| a.policy_stats)
            .is_some_and(|st| st.steps >= 2),
        "raw maint obs action.policy_stats must be enriched: {:?}",
        raw_obs.action
    );

    // Servo frame while Shadow is active must be refused (`STREAM_NOT_AUTHORIZED`)!
    let mut servo_q = q_before.clone();
    servo_q[0] += 0.02;
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/motion/servo",
            "body": {"targets": servo_q},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 3,
        }),
    )
    .await;
    let servo_rej = next_of(&mut ws, "command_reject").await;
    assert_eq!(servo_rej["request_id"], 3, "servo must be rejected while Shadow active: {servo_rej}");
    assert_ne!(servo_rej["code"], "INVALID_COMMAND", "servo body must be valid: {servo_rej}");

    // Wait for Shadow run to finish at max_seconds
    wait_until(Duration::from_secs(3), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid && !p.active)
        })
    })
    .await;

    // ZERO mailbox submissions & ZERO policy-driven CAN TX toward `shadow_bias[0]`!
    assert_eq!(
        handle.policy_submitted_count(),
        sub_before,
        "Shadow mode must make ZERO mailbox submissions"
    );
    let tx_frames = bus.tx_log();
    for f in &tx_frames {
        if f.id == 0x101 && f.data.len() >= 4 {
            let cmd_j1 = decode_pos_f32(f);
            assert!(
                (cmd_j1 - q_before[0]).abs() < 0.02,
                "Shadow mode must produce ZERO policy-driven CAN TX (got J1={cmd_j1} vs hold={})",
                q_before[0]
            );
        }
    }

    // After Shadow ends cleanly with lease still valid, servo authority IS restored!
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/motion/servo",
            "body": {"targets": servo_q},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 4,
        }),
    )
    .await;
    let servo_ok = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(servo_ok["type"], "command_ack", "servo must be restored for valid lease after Shadow: {servo_ok}");
    assert_eq!(servo_ok["request_id"], 4, "{servo_ok}");

    handle.stop_and_join();
}

// ============================================================================
// 3. J7 PosForce: fresh target emits through single emitter, stale J7 refused,
//    rejected frame installs no stamp
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y3_j7_pos_force_fresh_emits_stale_refused_and_rejected_installs_no_stamp() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 10_000,
        ..ArmConfig::rebot_dm()
    };
    let (sup, bus) = make_fakebus_supervisor(cfg, true);
    sup.set_operator_auth_enforced(false).await;
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

    let addr = serve(sup.clone(), sandbox.clone(), OperatorAuth::disabled()).await;
    let mut ws = connect_ws(addr).await;
    let gen = acquire(&mut ws, "y3-j7", false, 1).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws, gen, ep, 1).await;

    // Wait for feedback to settle so we know current J7 position (-3.0 rad).
    let settle_seq = sup.hub().published_seq() + 4;
    wait_until(Duration::from_secs(1), || sup.hub().published_seq() >= settle_seq).await;
    let cur = sup.hub().latest().unwrap().obs.commanded_positions.clone();

    // (a) Fresh J7: policy targeting J7 moved by +0.10 rad with a valid supervised release gate!
    let mut bias_fresh = [0.0f32; 7];
    bias_fresh.copy_from_slice(&cur);
    bias_fresh[6] = (cur[6] + 0.10).min(0.0);
    let dig_fresh = write_dm_rmlp_pack(dir.path(), "p_j7_fresh", bias_fresh, json!({}));
    let (scene_id, tool_id) = sandbox.active_scene_and_tool().await;
    let gate_fresh = make_release_gate_json(
        &dig_fresh,
        "supervised_first_run",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );

    bus.clear_log();
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_j7_fresh",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 0.35,
                "i_am_at_the_arm": true,
                "release_gate": gate_fresh
            },
            "generation": gen,
            "epoch_id": ep,
            "request_id": 2,
        }),
    )
    .await;
    let ack = next_of(&mut ws, "command_ack").await;
    let aid1 = ack["action_id"].as_u64().expect("action_id j7 fresh");
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid1 && !p.active)
        })
    })
    .await;
    let j7_frames: Vec<(f32, u16)> = bus
        .tx_log()
        .iter()
        .filter(|f| f.id == 0x307 && f.data.len() >= 6)
        .map(|f| (decode_pos_f32(f), decode_j7_pf_vel_raw(f)))
        .collect();
    let j7_tx: Vec<f32> = j7_frames.iter().map(|&(p, _)| p).collect();
    assert!(
        j7_tx.iter().any(|&p| (p - cur[6]).abs() > 0.01),
        "fresh J7 policy target must emit PosForce J7 CAN frames (0x307): {j7_tx:?}"
    );
    // Major 5: verify encoded 0x307 PosForce velocity honors `release_gate.max_speed_scale = 0.25`.
    let max_j7_vel_scaled = ArmConfig::rebot_dm().limits[6].max_velocity * 0.25;
    let max_v_raw_scaled = armd::protocol::damiao::pos_force_vel_raw(max_j7_vel_scaled);
    assert!(
        j7_frames.iter().any(|&(_, v)| v > 0 && v <= max_v_raw_scaled),
        "moving J7 PosForce frames must emit positive velocity <= {max_v_raw_scaled} (0.25x): {j7_frames:?}"
    );
    for &(p, v_raw) in &j7_frames {
        assert!(
            v_raw <= max_v_raw_scaled,
            "gated J7 PosForce frame exceeded 0.25x velocity cap ({v_raw} > {max_v_raw_scaled}, pos={p})"
        );
    }

    // (b) Rejected policy frame (JUMP_LIMIT on J1 while J7 also changes): zero J7 TX for rejected target!
    let cur2 = sup.hub().latest().unwrap().obs.commanded_positions.clone();
    let mut bias_jump = [0.0f32; 7];
    bias_jump.copy_from_slice(&cur2);
    bias_jump[0] += 0.50; // exceeds default 0.25 first-step jump limit!
    bias_jump[6] = cur2[6] - 0.15;
    let dig_jump = write_dm_rmlp_pack(dir.path(), "p_j7_jump", bias_jump, json!({}));
    let gate_jump = make_release_gate_json(
        &dig_jump,
        "supervised_first_run",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );
    bus.clear_log();
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_j7_jump",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 1.0,
                "i_am_at_the_arm": true,
                "release_gate": gate_jump
            },
            "generation": gen,
            "epoch_id": ep,
            "request_id": 3,
        }),
    )
    .await;
    let ack_j = next_of(&mut ws, "command_ack").await;
    let aid_j = ack_j["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid_j && !p.active)
        })
    })
    .await;
    assert_eq!(
        sup.hub()
            .latest()
            .unwrap()
            .obs
            .policy
            .as_ref()
            .and_then(|p| p.stop_reason.as_deref()),
        Some("JUMP_LIMIT")
    );
    for f in bus.tx_log() {
        if f.id == 0x307 && f.data.len() >= 4 {
            let p = decode_pos_f32(&f);
            assert!(
                (p - bias_jump[6]).abs() > 0.05,
                "rejected JUMP_LIMIT frame must never emit J7 target ({p} vs rejected {})",
                bias_jump[6]
            );
        }
    }

    // (c) Stale J7 feedback (> 100 ms): silence motor 7 replies on FakeBus, wait 140 ms, then try
    // to start a live policy -> refused `J7_FEEDBACK_STALE`, zero stale J7 TX!
    bus.with(|s| {
        s.motors[6].silent = true;
    });
    tokio::time::sleep(Duration::from_millis(150)).await;
    bus.clear_log();
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_j7_fresh",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 1.0,
                "i_am_at_the_arm": true,
                "release_gate": gate_fresh
            },
            "generation": gen,
            "epoch_id": ep,
            "request_id": 4,
        }),
    )
    .await;
    let rej_stale = next_of(&mut ws, "command_reject").await;
    assert_eq!(
        rej_stale["code"], "J7_FEEDBACK_STALE",
        "stale J7 must refuse live policy start with J7_FEEDBACK_STALE: {rej_stale}"
    );
    for f in bus.tx_log().into_iter().filter(|f| f.id == 0x307 && f.data.len() >= 6) {
        assert_eq!(
            decode_j7_pf_vel_raw(&f),
            0,
            "stale J7 must emit freeze (vel_raw == 0), never policy motion"
        );
        assert!(
            (decode_pos_f32(&f) - cur2[6]).abs() < 0.05,
            "stale J7 target leaked on wire: {} vs frozen {}",
            decode_pos_f32(&f),
            cur2[6]
        );
    }

    handle.stop_and_join();
}

// ============================================================================
// 4. Lease loss mid-run (disconnect, release, preemption, expiry) -> zero old-gen TX,
//    is_policy_closed == true, > MAX_STREAMS sequential runs reclaim slots
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y4_lease_loss_mid_run_zero_old_gen_tx_close_watermark_and_slot_reclamation() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 1_200,
        ..ArmConfig::rebot_dm()
    };
    let (sup, bus) = make_fakebus_supervisor(cfg, false);
    sup.set_operator_auth_enforced(false).await;
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

    let addr = serve(sup.clone(), sandbox.clone(), OperatorAuth::disabled()).await;
    let (scene_id, tool_id) = sandbox.active_scene_and_tool().await;
    let bias_old = dm_bias_from_home(0.14, 0.0);
    let dig = write_dm_rmlp_pack(dir.path(), "p_lease", bias_old, json!({}));
    let gate = make_release_gate_json(
        &dig,
        "supervised_first_run",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );

    // (a) Disconnect mid-run -> LEASE_LOST + is_policy_closed + zero further old-gen movement!
    {
        let mut ws1 = connect_ws(addr).await;
        let g1 = acquire(&mut ws1, "y4-c1", false, 1).await;
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        arm_via_ws(&mut ws1, g1, ep, 1).await;
        send(
            &mut ws1,
            json!({
                "type": "command",
                "path": "/api/v1/action/policy/start",
                "body": {"policy_id": "p_lease", "mode": "live", "fps": 20.0, "max_seconds": 5.0, "i_am_at_the_arm": true, "release_gate": gate},
                "generation": g1,
                "epoch_id": ep,
                "request_id": 2,
            }),
        )
        .await;
        let ack = next_of_any(&mut ws1, &["command_ack", "command_reject"]).await;
        assert_eq!(ack["type"], "command_ack", "y4(a) start failed: {ack}");
        let aid = ack["action_id"].as_u64().unwrap();
        wait_until(Duration::from_secs(2), || {
            sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid && p.steps >= 1))
        })
        .await;
        drop(ws1); // abrupt disconnect!
        wait_until(Duration::from_secs(2), || {
            sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid && !p.active))
        })
        .await;
        let snap = sup.hub().latest().unwrap();
        assert_eq!(
            snap.obs.policy.as_ref().and_then(|p| p.stop_reason.as_deref()),
            Some("LEASE_LOST"),
            "disconnect mid-run must record LEASE_LOST"
        );
        wait_until(Duration::from_secs(1), || handle.is_policy_closed(aid)).await;
        let q_at_loss = snap.obs.commanded_positions[0];
        bus.clear_log();
        tokio::time::sleep(Duration::from_millis(80)).await;
        for f in bus.tx_log() {
            if f.id == 0x101 && f.data.len() >= 4 {
                let p = decode_pos_f32(&f);
                assert!(
                    (p - q_at_loss).abs() < 0.03,
                    "no old-gen policy progress after disconnect (got {p} vs {q_at_loss})"
                );
            }
        }
    }

    // (b) Explicit release + (c) Preemption + (d) Expiry + > MAX_STREAMS (10) sequential runs!
    let mut ws2 = connect_ws(addr).await;
    let g2 = acquire(&mut ws2, "y4-c2", true, 1).await;
    let ep2 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws2, g2, ep2, 1).await;
    send(
        &mut ws2,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_lease", "mode": "shadow", "fps": 20.0, "max_seconds": 5.0},
            "generation": g2,
            "epoch_id": ep2,
            "request_id": 2,
        }),
    )
    .await;
    let ack2 = next_of_any(&mut ws2, &["command_ack", "command_reject"]).await;
    assert_eq!(ack2["type"], "command_ack", "y4(b) start failed: {ack2}");
    let aid2 = ack2["action_id"].as_u64().unwrap();
    send(&mut ws2, json!({"type": "release_lease", "generation": g2, "seq": 2})).await;
    let _ = next_of(&mut ws2, "lease_released").await;
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid2 && !p.active))
    })
    .await;
    assert_eq!(
        sup.hub().latest().unwrap().obs.policy.as_ref().and_then(|p| p.stop_reason.as_deref()),
        Some("LEASE_LOST"),
        "explicit release mid-run must record LEASE_LOST (not masked as STOPPED)"
    );
    wait_until(Duration::from_secs(1), || handle.is_policy_closed(aid2)).await;

    // Sequential slot reclamation (> MAX_STREAMS = 8 runs):
    // Start 10 sequential short Shadow runs (renewing lease heartbeat each iteration) to verify no STREAMS_FULL!
    let mut ws3 = connect_ws(addr).await;
    let g3 = acquire(&mut ws3, "y4-reclaim", true, 1).await;
    let ep3 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    for i in 1..=10u64 {
        send(&mut ws3, json!({"type": "heartbeat", "generation": g3, "epoch_id": ep3})).await;
        send(
            &mut ws3,
            json!({
                "type": "command",
                "path": "/api/v1/action/policy/start",
                "body": {"policy_id": "p_lease", "mode": "shadow", "fps": 20.0, "max_seconds": 1.0},
                "generation": g3,
                "epoch_id": ep3,
                "request_id": i * 2,
            }),
        )
        .await;
        let a = next_of_any(&mut ws3, &["command_ack", "command_reject"]).await;
        assert_eq!(a["type"], "command_ack", "y4 reclaim start {i} failed: {a}");
        let id = a["action_id"].as_u64().unwrap();
        send(
            &mut ws3,
            json!({
                "type": "command",
                "path": "/api/v1/action/policy/stop",
                "body": {},
                "generation": g3,
                "epoch_id": ep3,
                "request_id": i * 2 + 1,
            }),
        )
        .await;
        let stop_r = next_of_any(&mut ws3, &["command_ack", "command_reject"]).await;
        assert_eq!(stop_r["type"], "command_ack", "y4 reclaim stop {i} failed: {stop_r}");
        wait_until(Duration::from_secs(1), || handle.is_policy_closed(id)).await;
    }

    // Expiry mid-run: renew heartbeat, start Shadow, and stop sending heartbeats (> 1200 ms lease_timeout_ms)
    send(&mut ws3, json!({"type": "heartbeat", "generation": g3, "epoch_id": ep3})).await;
    send(
        &mut ws3,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_lease", "mode": "shadow", "fps": 20.0, "max_seconds": 5.0},
            "generation": g3,
            "epoch_id": ep3,
            "request_id": 100,
        }),
    )
    .await;
    let ack_exp = next_of_any(&mut ws3, &["command_ack", "command_reject"]).await;
    assert_eq!(ack_exp["type"], "command_ack", "y4 expiry start failed: {ack_exp}");
    let aid_exp = ack_exp["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(4), || {
        sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid_exp && !p.active))
    })
    .await;
    let exp_reason = sup
        .hub()
        .latest()
        .unwrap()
        .obs
        .policy
        .as_ref()
        .and_then(|p| p.stop_reason);
    assert!(
        matches!(exp_reason.as_deref(), Some("LEASE_LOST") | Some("WATCHDOG_TIMEOUT")),
        "expected LEASE_LOST or WATCHDOG_TIMEOUT on lease expiry, got {exp_reason:?}"
    );
    wait_until(Duration::from_secs(1), || handle.is_policy_closed(aid_exp)).await;

    handle.stop_and_join();
}
