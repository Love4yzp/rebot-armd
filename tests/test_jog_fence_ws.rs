//! End-to-end WebSocket + HTTP tests for the `jog_gen` gesture fence on mock `armd`
//! with real `ArmSupervisor` + RT executor + Axum WS router
//! (wasm-jog-spec §2.1, §3.3, §5 A6: T1–T3, T6–T9, T11, T13–T14, plus `jog_required`).

#[path = "common/mod.rs"]
mod common;
#[path = "mit_support/mod.rs"]
mod mit_support;

use std::net::SocketAddr;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::api::ws::{
    set_test_ws_worker_before_lock_paused, test_ws_worker_before_lock_blocked_count,
};
use armd::auth::OperatorGrant;
use armd::driver::{ArmDriver, DamiaoArmDriver};
use armd::protocol::damiao::DamiaoLimits;
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::publish::Snapshot;
use armd::rt_core::requests::config::{
    CalibrationTxnKind, ConfigAuthContext, ConfigReply, ConfigRequest,
};
use armd::safety::SafetyState;
use armd::supervisor::AdmissionStamp;
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};
use common::{controller, next_of, rpc, send, ws_reply, TestSocket};
use futures_util::{SinkExt, StreamExt};
use mit_support::FakeBus;
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;
use tokio_tungstenite::tungstenite::Message;

static NEXT_REQ: AtomicU64 = AtomicU64::new(1000);
static NEXT_SEQ: AtomicU64 = AtomicU64::new(1);

fn next_req() -> u64 { NEXT_REQ.fetch_add(1, Ordering::Relaxed) }
fn next_seq() -> u64 { NEXT_SEQ.fetch_add(1, Ordering::Relaxed) }

fn dm_cfg(slow_vel: Option<f32>) -> ArmConfig {
    let mut cfg = ArmConfig { lease_timeout_ms: 30_000, ..ArmConfig::rebot_dm() };
    if let Some(v) = slow_vel {
        cfg.servo_max_velocity = Some(vec![Some(v); cfg.dof]);
    }
    cfg
}

struct PauseGuard(String);
impl Drop for PauseGuard {
    fn drop(&mut self) { set_test_ws_worker_before_lock_paused(&self.0, false); }
}

fn dm_limits() -> Vec<DamiaoLimits> {
    ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect()
}

/// Sends two JSON frames in a single TCP flush to avoid Nagle/delayed-ACK gaps.
async fn send_pair(ws: &mut TestSocket, first: Value, second: Value) {
    ws.feed(Message::Text(first.to_string().into())).await.unwrap();
    ws.feed(Message::Text(second.to_string().into())).await.unwrap();
    ws.flush().await.unwrap();
}

struct WsJogRig {
    addr: SocketAddr,
    sup: Arc<ArmSupervisor>,
    handle: RtExecutorHandle,
    ws: TestSocket,
    gen: u64,
    conn_id: String,
    model_rev: String,
}

impl WsJogRig {
    async fn start(cfg: ArmConfig, driver: Option<Box<dyn ArmDriver>>, hooks: PersistTestHooks) -> Self {
        let mut sup_inner = ArmSupervisor::new(cfg);
        if let Some(drv) = driver { sup_inner = sup_inner.with_driver(drv); }
        let sup = Arc::new(sup_inner);
        let handle = sup
            .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(10)), hooks)
            .await
            .expect("start RT executor");
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let router = create_router(sup.clone(), OperatorAuth::disabled());
        tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });

        let (mut ws, gen) = controller(addr).await;
        let conn_id = wait_snap(&sup, Duration::from_secs(2), |s| {
            s.owner.lease_generation == gen && s.owner.lease_owner.is_some()
        })
        .await
        .owner
        .lease_owner
        .unwrap()
        .as_str()
        .to_string();

        let ep = sup.hub().latest().unwrap().obs.epoch_id;
        let ack = rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "torque enable failed: {ack}");

        let snap = wait_snap(&sup, Duration::from_secs(3), |s| {
            s.obs.is_torqued && s.obs.model_rev.is_some()
        })
        .await;
        let model_rev = snap.obs.model_rev.unwrap().as_str().to_string();
        Self { addr, sup, handle, ws, gen, conn_id, model_rev }
    }

    async fn default_dm() -> Self { Self::start(dm_cfg(None), None, PersistTestHooks::default()).await }

    fn latest(&self) -> Arc<Snapshot> { self.sup.hub().latest().expect("executor snapshot") }

    fn build_jog(&self, q: &[f32], armed: u64, jog_seq: u32, stop_gen: u64) -> Value {
        json!({
            "type": "servo", "generation": self.gen, "epoch_id": self.latest().obs.epoch_id,
            "sequence_id": next_seq(), "model_rev": self.model_rev,
            "jog": { "armed": armed, "stop_generation": stop_gen, "seq": jog_seq },
            "positions": q,
        })
    }

    async fn send_jog(&mut self, q: &[f32], armed: u64, jog_seq: u32, stop_gen: u64) {
        let msg = self.build_jog(q, armed, jog_seq, stop_gen);
        send(&mut self.ws, msg).await;
    }

    async fn reply_jog(&mut self, q: &[f32], armed: u64, jog_seq: u32, stop_gen: u64, expected: &[&str]) -> Value {
        let msg = self.build_jog(q, armed, jog_seq, stop_gen);
        ws_reply(&mut self.ws, msg, expected).await
    }

    fn pose_offset(&self, dq0: f32) -> Vec<f32> {
        let mut q = self.latest().obs.commanded_positions.clone();
        q[0] += dq0;
        q
    }

    async fn shutdown(self) {
        let h = self.handle;
        tokio::task::spawn_blocking(move || h.stop_and_join()).await.unwrap();
    }
}

async fn wait_until(timeout: Duration, mut pred: impl FnMut() -> bool) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if pred() { return; }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    assert!(pred(), "condition not satisfied within {timeout:?}");
}

async fn wait_snap(sup: &ArmSupervisor, timeout: Duration, mut pred: impl FnMut(&Snapshot) -> bool) -> Arc<Snapshot> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(s) = sup.hub().latest() {
            if pred(&s) { return s; }
        }
        assert!(
            Instant::now() < deadline,
            "snapshot condition not met within {timeout:?}: latest={:?}",
            sup.hub().latest().map(|s| (
                s.obs.safety_state.clone(), s.obs.epoch_id, s.obs.stop_generation,
                s.obs.jog_gen, s.obs.jog_cause.code.as_str().to_string(), s.obs.jog_echo,
            ))
        );
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

async fn next_reply_within(ws: &mut TestSocket, expected: &[&str], timeout: Duration) -> Option<Value> {
    tokio::time::timeout(timeout, async {
        loop {
            let text = ws.next().await?.ok()?.into_text().ok()?;
            let v: Value = serde_json::from_str(&text).ok()?;
            if expected.iter().any(|k| v["type"] == *k) { return Some(v); }
        }
    })
    .await
    .ok()
    .flatten()
}

/// Parks the WS ordinary worker on a harmless no-op `clear_fault` (`CommandAsync`) using
/// `set_test_ws_worker_before_lock_paused` and returns the guard + blocker `request_id`.
async fn park_worker_on_noop_clear(ws: &mut TestSocket, conn_id: &str, gen: u64, ep: u64) -> (PauseGuard, u64) {
    let before = test_ws_worker_before_lock_blocked_count(conn_id);
    set_test_ws_worker_before_lock_paused(conn_id, true);
    let guard = PauseGuard(conn_id.to_string());
    let req_id = next_req();
    send(ws, json!({
        "type": "command", "request_id": req_id, "generation": gen, "epoch_id": ep,
        "path": "/api/v1/safety/clear_fault", "body": {}
    })).await;
    wait_until(Duration::from_secs(2), || test_ws_worker_before_lock_blocked_count(conn_id) > before).await;
    (guard, req_id)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn jog_required_when_model_rev_without_jog_and_legacy_unchanged() {
    let mut rig = WsJogRig::default_dm().await;
    let q0 = rig.latest().obs.commanded_positions[0];
    let ep = rig.latest().obs.epoch_id;
    let jog_gen_before = rig.latest().obs.jog_gen;

    // 1. `servo` frame with `model_rev` and NO `jog` -> `servo_reject { reason: "jog_required" }`.
    let q_req = rig.pose_offset(0.08);
    let rej = ws_reply(&mut rig.ws, json!({
        "type": "servo", "generation": rig.gen, "epoch_id": ep,
        "sequence_id": next_seq(), "model_rev": rig.model_rev, "positions": q_req,
    }), &["servo_reject"]).await;
    assert_eq!(rej["reason"], "jog_required", "{rej}");
    assert!((rig.latest().obs.commanded_positions[0] - q0).abs() < 1e-5);
    assert_eq!(rig.latest().obs.jog_gen, jog_gen_before);

    // 2. `servo` frame WITHOUT `model_rev` and WITHOUT `jog` -> accepted as legacy (no jog tag).
    let q_legacy = rig.pose_offset(0.06);
    send(&mut rig.ws, json!({
        "type": "servo", "generation": rig.gen, "epoch_id": ep,
        "sequence_id": next_seq(), "positions": q_legacy,
    })).await;
    let moved = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.commanded_positions[0] > q0 + 0.01).await;
    assert!(moved.obs.jog_echo.is_none(), "legacy servo must not emit jog_echo");
    assert_eq!(moved.obs.jog_gen, jog_gen_before);
    rig.shutdown().await;
}

/// T1: After a client Stop is applied, jog frames with old `armed` in:
/// (a) the mailbox before Stop,
/// (b) the worker ordinary queue when Stop arrives (reply tagged `jog: { armed, seq }`), and
/// (c) sent over WS after Stop applied (reply `STOPPED` tagged `jog: { armed, seq }`)
/// install nothing.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t1_stop_refuses_old_armed_in_mailbox_worker_queue_and_later_ws() {
    let delay = Arc::new(Mutex::new(None));
    let mut rig = WsJogRig::start(
        dm_cfg(None),
        None,
        PersistTestHooks { release_delay_once: Some(Arc::clone(&delay)), ..Default::default() },
    )
    .await;

    // (a) Jog frame sitting unconsumed in the RT mailbox when Stop arrives.
    let s0 = rig.latest();
    let (armed0, sg0, q0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.commanded_positions[0]);
    let q_bad = rig.pose_offset(0.12);

    *delay.lock().unwrap() = Some(Duration::from_millis(80));
    wait_until(Duration::from_secs(1), || delay.lock().unwrap().is_none()).await;

    rig.send_jog(&q_bad, armed0, 1, sg0).await;
    // Parking worker on a subsequent no-op clear guarantees the FIFO worker already submitted seq 1 to the mailbox!
    let (guard_a, req_a) = park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, s0.obs.epoch_id).await;
    let stop_req_a = next_req();
    send(&mut rig.ws, json!({
        "type": "command", "request_id": stop_req_a, "generation": rig.gen,
        "epoch_id": s0.obs.epoch_id, "path": "/api/v1/motion/stop", "body": {}
    })).await;
    drop(guard_a);

    let (mut saw_stop_a, mut saw_rej_a, mut saw_clear_a) = (false, None, false);
    let dl_a = Instant::now() + Duration::from_secs(3);
    while (!saw_stop_a || saw_rej_a.is_none() || !saw_clear_a) && Instant::now() < dl_a {
        let msg = next_of(&mut rig.ws, &["command_ack", "servo_reject"]).await;
        match msg["type"].as_str() {
            Some("command_ack") if msg["request_id"] == stop_req_a => {
                assert_eq!(msg["stop_generation"].as_u64(), Some(sg0 + 1));
                saw_stop_a = true;
            }
            Some("command_ack") if msg["request_id"] == req_a => saw_clear_a = true,
            Some("servo_reject") => saw_rej_a = Some(msg),
            _ => {}
        }
    }
    let rej_a = saw_rej_a.expect("mailbox jog frame must get STOPPED servo_reject");
    assert_eq!((rej_a["code"].as_str(), rej_a["reason"].as_str()), (Some("STOPPED"), Some("stopped")), "{rej_a}");
    assert_eq!(rej_a["jog"], json!({"armed": armed0, "seq": 1}), "{rej_a}");
    assert!((rig.latest().obs.commanded_positions[0] - q0).abs() < 1e-5);

    // (b) Jog frame sitting in the worker ordinary queue when Stop arrives.
    let s1 = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.stop_generation == sg0 + 1 && s.obs.jog_gen > armed0).await;
    let (armed1, sg1, ep1) = (s1.obs.jog_gen, s1.obs.stop_generation, s1.obs.epoch_id);
    let (guard_b, req_b) = park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep1).await;
    rig.send_jog(&q_bad, armed1, 2, sg1).await;
    let stop_req_b = next_req();
    send(&mut rig.ws, json!({
        "type": "command", "request_id": stop_req_b, "generation": rig.gen,
        "epoch_id": ep1, "path": "/api/v1/motion/stop", "body": {}
    })).await;

    let (mut saw_stop_b, mut saw_rej_b) = (false, None);
    let dl_b = Instant::now() + Duration::from_secs(3);
    while (!saw_stop_b || saw_rej_b.is_none()) && Instant::now() < dl_b {
        let msg = next_of(&mut rig.ws, &["command_ack", "servo_reject"]).await;
        match msg["type"].as_str() {
            Some("command_ack") if msg["request_id"] == stop_req_b => {
                assert_eq!(msg["stop_generation"].as_u64(), Some(sg1 + 1));
                saw_stop_b = true;
            }
            Some("servo_reject") => saw_rej_b = Some(msg),
            _ => {}
        }
    }
    let rej_b = saw_rej_b.expect("queued jog frame must be cancelled by Stop");
    assert_eq!((rej_b["code"].as_str(), rej_b["reason"].as_str()), (Some("STOPPED"), Some("stopped")), "{rej_b}");
    assert_eq!(rej_b["jog"], json!({"armed": armed1, "seq": 2}), "{rej_b}");
    drop(guard_b);
    while next_of(&mut rig.ws, &["command_ack"]).await["request_id"] != req_b {}
    assert!((rig.latest().obs.commanded_positions[0] - q0).abs() < 1e-5);

    // (c) Jog frame sent over WS AFTER Stop applied with old `armed1` / `sg1`.
    let rej_c = rig.reply_jog(&q_bad, armed1, 3, sg1, &["servo_reject"]).await;
    assert_eq!((rej_c["code"].as_str(), rej_c["reason"].as_str()), (Some("STOPPED"), Some("stopped")), "{rej_c}");
    assert_eq!(rej_c["jog"], json!({"armed": armed1, "seq": 3}), "{rej_c}");
    assert!((rig.latest().obs.commanded_positions[0] - q0).abs() < 1e-5);
    rig.shutdown().await;
}

/// T2: Forced `BACKLOG_FULL` on a jog frame aborts `jog_gen` ONLY (`stop_generation` unchanged),
/// releases the retained jog target within one tick, and rejects post-drain frames with `JOG_ENDED`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t2_forced_backlog_full_aborts_jog_without_stop_and_releases_retained_target() {
    let mut rig = WsJogRig::start(dm_cfg(Some(0.20)), None, PersistTestHooks::default()).await;
    let s0 = rig.latest();
    let (armed, sg0, q0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.commanded_positions[0]);
    let q_move = rig.pose_offset(0.28);

    rig.send_jog(&q_move, armed, 1, sg0).await;
    let moving = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| e.armed == armed && e.driven_seq == 1)
            && s.obs.commanded_positions[0] > q0 + 0.001
    })
    .await;
    assert_eq!((moving.obs.jog_gen, moving.obs.stop_generation), (armed, sg0));

    let (guard, blocker_req) = park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, moving.obs.epoch_id).await;
    let mut filler_reqs = Vec::with_capacity(64);
    for _ in 0..64 {
        let req = next_req();
        filler_reqs.push(req);
        send(&mut rig.ws, json!({
            "type": "command", "request_id": req, "generation": rig.gen,
            "epoch_id": moving.obs.epoch_id, "path": "/api/v1/safety/clear_fault", "body": {}
        })).await;
    }
    let q_over = rig.pose_offset(0.30);
    rig.send_jog(&q_over, armed, 2, sg0).await;

    let bf = next_of(&mut rig.ws, &["servo_reject"]).await;
    assert_eq!((bf["code"].as_str(), bf["reason"].as_str()), (Some("BACKLOG_FULL"), Some("backlog_full")), "{bf}");
    assert_eq!(bf["jog"], json!({"armed": armed, "seq": 2}), "{bf}");

    let braked = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed + 1
            && s.obs.jog_cause.code.as_str() == "BACKLOG_FULL"
            && s.obs.velocities.iter().all(|v| v.abs() < 1e-4)
    })
    .await;
    assert_eq!(braked.obs.stop_generation, sg0, "BACKLOG_FULL must not advance stop_generation");
    let braked_q0 = braked.obs.commanded_positions[0];
    assert!(braked_q0 < q0 + 0.22, "retained target must release before reaching target ({braked_q0})");

    drop(guard);
    let last_filler = *filler_reqs.last().unwrap();
    let (mut saw_blocker, mut saw_last) = (false, false);
    let dl = Instant::now() + Duration::from_secs(5);
    while (!saw_blocker || !saw_last) && Instant::now() < dl {
        let ack = next_of(&mut rig.ws, &["command_ack"]).await;
        if ack["request_id"] == blocker_req { saw_blocker = true; }
        if ack["request_id"] == last_filler { saw_last = true; }
    }
    assert!(saw_blocker && saw_last, "ordinary queue must drain cleanly");

    let rej_after = rig.reply_jog(&q_over, armed, 3, sg0, &["servo_reject"]).await;
    assert_eq!((rej_after["code"].as_str(), rej_after["reason"].as_str()), (Some("JOG_ENDED"), Some("jog_ended")), "{rej_after}");
    assert_eq!(rej_after["jog"], json!({"armed": armed, "seq": 3}), "{rej_after}");
    assert!((rig.latest().obs.commanded_positions[0] - braked_q0).abs() < 1e-5);
    assert_eq!(rig.latest().obs.stop_generation, sg0);
    rig.shutdown().await;
}

/// T3: Frame-intrinsic ingress refusals advance `jog_gen` ONLY (`INGRESS_REFUSED`, `stop_generation`
/// unchanged), tag replies with `jog: { armed, seq }`, cause an already-submitted sibling to be
/// refused `JOG_ENDED`, and do NOT cancel non-jog commands (including lease-renewing heartbeats)
/// admitted before/during. Meanwhile, RT owns `MODEL_STALE` and `CALIBRATION_BUSY` (distinct RT
/// causes + single `jog_gen` advance + target release), and strict jog frames ignore wire
/// `sequence_id` (missing, duplicate, and large IDs all install cleanly).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t3_ingress_refusals_advance_jog_gen_only_sibling_jog_ended_and_non_jog_succeeds() {
    let delay = Arc::new(Mutex::new(None));
    let mut rig = WsJogRig::start(
        dm_cfg(None),
        None,
        PersistTestHooks { release_delay_once: Some(Arc::clone(&delay)), ..Default::default() },
    )
    .await;

    // Seed an ordinary (non-jog) servo watermark at sequence_id = 200.
    let s_init = rig.latest();
    let q_init = s_init.obs.commanded_positions.clone();
    send(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": rig.gen, "epoch_id": s_init.obs.epoch_id,
            "sequence_id": 200, "positions": q_init,
        }),
    )
    .await;
    let stray_seed = next_reply_within(&mut rig.ws, &["servo_reject", "lease_lost", "epoch_sync"], Duration::from_millis(60)).await;
    assert!(stray_seed.is_none(), "ordinary seed frame must succeed: {stray_seed:?}");

    // 1. Strict jog frames ignore wire `sequence_id`: missing, duplicate (200), and large (50_000)
    //    all install cleanly on one live gesture without advancing or breaking the gesture.
    {
        let s = rig.latest();
        let (armed, sg, ep) = (s.obs.jog_gen, s.obs.stop_generation, s.obs.epoch_id);
        for (jseq, wire_seq, dq, label) in [
            (1u32, None, 0.02f32, "missing sequence_id"),
            (2, Some(200u64), 0.04, "duplicate sequence_id=200"),
            (3, Some(50_000u64), 0.06, "large sequence_id=50_000"),
        ] {
            let q = rig.pose_offset(dq);
            let mut msg = json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "model_rev": rig.model_rev,
                "jog": { "armed": armed, "stop_generation": sg, "seq": jseq },
                "positions": q,
            });
            if let Some(seq) = wire_seq {
                msg["sequence_id"] = json!(seq);
            }
            send(&mut rig.ws, msg).await;
            let sn = wait_snap(&rig.sup, Duration::from_secs(2), |sn| {
                sn.obs.jog_echo.is_some_and(|e| {
                    e.lease_generation == rig.gen && e.armed == armed && e.driven_seq == jseq
                }) || sn.obs.jog_gen > armed
            })
            .await;
            let stray = next_reply_within(&mut rig.ws, &["servo_reject", "lease_lost", "epoch_sync"], Duration::from_millis(40)).await;
            assert!(stray.is_none(), "{label} must install without reject: {stray:?}");
            assert_eq!(sn.obs.jog_gen, armed, "{label} must keep gesture live (cause={})", sn.obs.jog_cause.code.as_str());
            assert_eq!(sn.obs.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((armed, jseq)));
        }

        // 2. RT-decided `MODEL_STALE` (distinct from ingress aborts): send a valid 16-hex stale
        //    `model_rev` while the active gesture `armed` has an active target -> RT replies
        //    `code == "MODEL_STALE"`, advances `jog_gen` once (`armed -> armed + 1`) with cause
        //    `"MODEL_STALE"`, and releases the target.
        let q_drive = rig.pose_offset(0.10);
        rig.send_jog(&q_drive, armed, 4, sg).await;
        wait_snap(&rig.sup, Duration::from_secs(2), |sn| {
            sn.obs.jog_echo.is_some_and(|e| e.armed == armed && e.driven_seq == 4)
        })
        .await;
        let stale_rev = if rig.model_rev == "0000000000000001" { "0000000000000002" } else { "0000000000000001" };
        let rej_ms = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "model_rev": stale_rev,
                "jog": { "armed": armed, "stop_generation": sg, "seq": 5 },
                "positions": q_drive,
            }),
            &["servo_reject"],
        )
        .await;
        assert_eq!((rej_ms["code"].as_str(), rej_ms["reason"].as_str()), (Some("MODEL_STALE"), Some("model_stale")), "{rej_ms}");
        assert_eq!(rej_ms["jog"], json!({"armed": armed, "seq": 5}), "{rej_ms}");
        let post_ms = wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.obs.jog_gen == armed + 1).await;
        assert_eq!(post_ms.obs.jog_cause.code.as_str(), "MODEL_STALE");
        assert_eq!(post_ms.obs.stop_generation, sg);
        assert!(post_ms.obs.jog_echo.is_none_or(|e| e.armed < post_ms.obs.jog_gen));
        let settled_ms = wait_snap(&rig.sup, Duration::from_secs(2), |sn| {
            sn.meta.seq >= post_ms.meta.seq + 3 && sn.obs.velocities.iter().all(|v| v.abs() < 1e-4)
        })
        .await;
        assert_eq!(settled_ms.obs.jog_gen, armed + 1);
    }

    // 3. Frame-intrinsic ingress aborts (`INGRESS_REFUSED` + sibling `JOG_ENDED`).
    let run_case = async |name: &str,
                          rig: &mut WsJogRig,
                          make_bad: Box<dyn FnOnce(u64, u64, &str, &[f32]) -> Value>,
                          check: Box<dyn FnOnce(&Value)>| {
        let s = rig.latest();
        let (armed, sg, ep) = (s.obs.jog_gen, s.obs.stop_generation, s.obs.epoch_id);
        let q_sib = rig.pose_offset(0.06);

        *delay.lock().unwrap() = Some(Duration::from_millis(80));
        wait_until(Duration::from_secs(1), || delay.lock().unwrap().is_none()).await;

        let sib_frame = json!({
            "type": "servo", "generation": rig.gen, "epoch_id": ep,
            "model_rev": rig.model_rev,
            "jog": { "armed": armed, "stop_generation": sg, "seq": 1 },
            "positions": q_sib,
        });
        let bad_frame = make_bad(armed, sg, &rig.model_rev, &q_sib);
        send_pair(&mut rig.ws, sib_frame, bad_frame).await;

        let (mut saw_bad, mut saw_sib) = (None, None);
        let dl = Instant::now() + Duration::from_secs(3);
        while (saw_bad.is_none() || saw_sib.is_none()) && Instant::now() < dl {
            let msg = next_of(&mut rig.ws, &["servo_reject", "epoch_sync"]).await;
            match msg["jog"]["seq"].as_u64() {
                Some(2) => saw_bad = Some(msg),
                Some(1) => saw_sib = Some(msg),
                other => panic!("{name}: unexpected reject seq={other:?}: {msg}"),
            }
        }
        let bad = saw_bad.unwrap_or_else(|| panic!("{name}: missing ingress refusal"));
        let sib = saw_sib.unwrap_or_else(|| panic!("{name}: missing sibling JOG_ENDED"));
        check(&bad);
        assert_eq!(bad["jog"], json!({"armed": armed, "seq": 2}), "{name}: {bad}");
        assert_eq!((sib["code"].as_str(), sib["reason"].as_str()), (Some("JOG_ENDED"), Some("jog_ended")), "{name}: {sib}");
        assert_eq!(sib["jog"], json!({"armed": armed, "seq": 1}), "{name}: {sib}");
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.obs.jog_gen == armed + 1).await;
        assert_eq!(post.obs.jog_cause.code.as_str(), "INGRESS_REFUSED", "{name}: expected INGRESS_REFUSED");
        assert_eq!(post.obs.stop_generation, sg, "{name}: stop_generation must be unchanged");
    };

    let g = rig.gen;
    let ep0 = rig.latest().obs.epoch_id;
    run_case("invalid_model_rev", &mut rig, Box::new(move |armed, sg, _, q| json!({
        "type": "servo", "generation": g, "epoch_id": ep0,
        "model_rev": "bad-rev", "jog": { "armed": armed, "stop_generation": sg, "seq": 2 }, "positions": q,
    })), Box::new(|r| assert_eq!(r["reason"], "invalid_model_rev", "{r}"))).await;

    run_case("invalid_jog", &mut rig, Box::new(move |armed, _, rev, q| json!({
        "type": "servo", "generation": g, "epoch_id": ep0, "model_rev": rev,
        "jog": { "armed": armed, "seq": 2 }, "positions": q,
    })), Box::new(|r| assert_eq!(r["reason"], "invalid_jog", "{r}"))).await;

    run_case("bad_positions", &mut rig, Box::new(move |armed, sg, rev, _| json!({
        "type": "servo", "generation": g, "epoch_id": ep0, "model_rev": rev,
        "jog": { "armed": armed, "stop_generation": sg, "seq": 2 }, "positions": ["bad"],
    })), Box::new(|r| assert_eq!(r["code"], "SAFETY_ERROR", "{r}"))).await;

    run_case("missing_epoch_id", &mut rig, Box::new(move |armed, sg, rev, q| json!({
        "type": "servo", "generation": g, "model_rev": rev,
        "jog": { "armed": armed, "stop_generation": sg, "seq": 2 }, "positions": q,
    })), Box::new(|r| assert_eq!(r["type"], "epoch_sync", "{r}"))).await;

    // `jog_required` (model_rev present without `jog` tag): refused at ingress without an
    // identifiable gesture to abort (`jog_gen` and `stop_generation` unchanged).
    {
        let s = rig.latest();
        let (armed, sg, ep) = (s.obs.jog_gen, s.obs.stop_generation, s.obs.epoch_id);
        let q = rig.pose_offset(0.02);
        let rej = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "model_rev": rig.model_rev, "positions": q,
            }),
            &["servo_reject"],
        )
        .await;
        assert_eq!(rej["reason"], "jog_required", "{rej}");
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.meta.seq >= s.meta.seq + 3).await;
        assert_eq!((post.obs.jog_gen, post.obs.stop_generation), (armed, sg));
    }

    // 4. RT-decided `CALIBRATION_BUSY` (distinct from ingress aborts): RT replies
    //    `reason == "calibration_busy"`, advances `jog_gen` once with cause `"CALIBRATION_BUSY"`,
    //    and leaves no active target.
    {
        let s = wait_snap(&rig.sup, Duration::from_secs(2), |sn| {
            sn.obs.velocities.iter().all(|v| v.abs() < 1e-4)
        })
        .await;
        let (armed, sg, ep) = (s.obs.jog_gen, s.obs.stop_generation, s.obs.epoch_id);
        let conn_num: u64 = rig.conn_id.strip_prefix("connection:").unwrap().parse().unwrap();
        let txn_id = 77_001u64;
        let adm = AdmissionStamp {
            stop_gen: sg, estop_epoch: ep, lease_gen: rig.gen, connection_id: conn_num, request_id: next_req(),
        };
        let began = rig.sup.dispatch_config_request(ConfigRequest::BeginCalibrationTxn {
            txn_id,
            auth: ConfigAuthContext { admission: adm, lease_holder: Some((s.owner.lease_owner.unwrap(), rig.gen)) },
            operator_grant: OperatorGrant::unenforced(),
            expected_epoch: ep, expected_stop_gen: sg,
            kind: CalibrationTxnKind::CameraApply { require_kinematics_disarmed: false, dry_run: false },
        }).await;
        assert!(matches!(began, Ok(ConfigReply::CalibrationTxnBegan(Ok(_)))));
        wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.owner.calibration_busy).await;

        let q = rig.pose_offset(0.02);
        let rej = rig.reply_jog(&q, armed, 2, sg, &["servo_reject"]).await;
        assert_eq!(rej["reason"], "calibration_busy", "{rej}");
        assert_eq!(rej["jog"], json!({"armed": armed, "seq": 2}), "{rej}");
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.obs.jog_gen == armed + 1).await;
        assert_eq!(post.obs.jog_cause.code.as_str(), "CALIBRATION_BUSY");
        assert_eq!(post.obs.stop_generation, sg);
        assert!(post.obs.jog_echo.is_none_or(|e| e.armed < post.obs.jog_gen));
        assert!(post.obs.velocities.iter().all(|v| v.abs() < 1e-4));

        let ended = rig.sup.dispatch_config_request(ConfigRequest::EndCalibrationTxn { txn_id, force_reconcile: false }).await;
        assert!(matches!(ended, Ok(ConfigReply::CalibrationTxnEnded(_))));
        wait_snap(&rig.sup, Duration::from_secs(2), |sn| !sn.owner.calibration_busy).await;
    }

    // Non-jog commands staged BEFORE ingress jog aborts:
    // Phase 1: active motion action + staged heartbeat across bad_mid (verifying real lease renewal).
    let ep = rig.latest().obs.epoch_id;
    let q_act = rig.pose_offset(0.05);
    let act_ack = rpc(&mut rig.ws, rig.gen, ep, "/api/v1/motion/jog", json!({"target_positions": q_act, "duration_secs": 0.25})).await;
    assert_eq!(act_ack["type"], "command_ack", "{act_ack}");
    let act_id = act_ack["action_id"].as_u64().unwrap();

    {
        let exp_before = rig.latest().owner.lease_expires_at.expect("active lease expiry");
        tokio::time::sleep(Duration::from_millis(120)).await;
        let (worker_guard, blocker_req) =
            park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep).await;
        let (armed_mid, sg_mid) = (rig.latest().obs.jog_gen, rig.latest().obs.stop_generation);
        let auth_seq = 9001u64;
        for frame in [
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "model_rev": "bad-rev", "jog": { "armed": armed_mid, "stop_generation": sg_mid, "seq": 9 }, "positions": q_act,
            }),
            json!({"type": "heartbeat", "generation": rig.gen, "epoch_id": ep}),
            json!({"type": "auth", "seq": auth_seq}),
        ] {
            rig.ws.feed(Message::Text(frame.to_string().into())).await.unwrap();
        }
        rig.ws.flush().await.unwrap();
        let auth_reply = next_of(&mut rig.ws, &["auth_ack"]).await;
        assert_eq!(auth_reply["seq"].as_u64(), Some(auth_seq), "{auth_reply}");

        drop(worker_guard);
        let (mut saw_blocker, mut saw_bad) = (false, None);
        let dl = Instant::now() + Duration::from_secs(3);
        while (!saw_blocker || saw_bad.is_none()) && Instant::now() < dl {
            let msg = next_of(&mut rig.ws, &["command_ack", "command_reject", "servo_reject", "lease_lost"]).await;
            match msg["type"].as_str() {
                Some("command_ack") if msg["request_id"] == blocker_req => saw_blocker = true,
                Some("servo_reject") => saw_bad = Some(msg),
                _ => panic!("unexpected reject/lease_lost during Phase 1: {msg}"),
            }
        }
        assert!(saw_blocker, "blocker clear_fault must complete");
        let bad_mid = saw_bad.expect("bad_mid servo_reject must arrive");
        assert_eq!(bad_mid["reason"], "invalid_model_rev", "{bad_mid}");
        assert_eq!(bad_mid["jog"], json!({"armed": armed_mid, "seq": 9}), "{bad_mid}");
        let post_mid = wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.obs.jog_gen == armed_mid + 1).await;
        assert_eq!(post_mid.obs.stop_generation, sg_mid);
        let renewed_1 = wait_snap(&rig.sup, Duration::from_secs(2), |sn| {
            sn.owner.lease_generation == rig.gen
                && sn.owner.lease_expires_at.is_some_and(|exp| exp > exp_before)
        })
        .await;
        assert!(
            renewed_1.owner.lease_expires_at.unwrap() >= exp_before + Duration::from_millis(80),
            "Phase 1 staged heartbeat must measurably renew lease_expires_at"
        );
        wait_snap(&rig.sup, Duration::from_secs(3), |sn| {
            sn.obs.action.as_ref().is_some_and(|a| a.id == act_id && a.state.as_str() == "done")
        }).await;
        assert_eq!(rig.latest().owner.lease_generation, rig.gen);
    }

    // Phase 2: staged torque-on, keepout config, gripper action, and heartbeat all queued BEFORE
    // a second ingress jog abort (`bad_staged`).
    {
        let exp_before = rig.latest().owner.lease_expires_at.expect("active lease expiry");
        tokio::time::sleep(Duration::from_millis(120)).await;
        let (worker_guard, blocker_req) =
            park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep).await;
        let (armed_g, sg_g) = (rig.latest().obs.jog_gen, rig.latest().obs.stop_generation);
        let r_torque = next_req();
        let r_kp = next_req();
        let r_grip = next_req();
        let auth_seq = 9002u64;
        for frame in [
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "model_rev": "bad-rev", "jog": { "armed": armed_g, "stop_generation": sg_g, "seq": 10 }, "positions": q_act,
            }),
            json!({
                "type": "command", "request_id": r_torque, "generation": rig.gen, "epoch_id": ep,
                "path": "/api/v1/torque", "body": {"enable": true},
            }),
            json!({
                "type": "command", "request_id": r_kp, "generation": rig.gen, "epoch_id": ep,
                "path": "/api/v1/workspace/keepout",
                "body": {"boxes": [{"name": "t3_box", "min_m": [0.40, 0.30, 0.0], "max_m": [0.50, 0.40, 0.10]}]},
            }),
            json!({
                "type": "command", "request_id": r_grip, "generation": rig.gen, "epoch_id": ep,
                "path": "/api/v1/action/gripper", "body": {"command": "move", "fraction": 0.1, "speed": 2.0},
            }),
            json!({"type": "heartbeat", "generation": rig.gen, "epoch_id": ep}),
            json!({"type": "auth", "seq": auth_seq}),
        ] {
            rig.ws.feed(Message::Text(frame.to_string().into())).await.unwrap();
        }
        rig.ws.flush().await.unwrap();
        let auth_reply = next_of(&mut rig.ws, &["auth_ack"]).await;
        assert_eq!(auth_reply["seq"].as_u64(), Some(auth_seq), "{auth_reply}");

        drop(worker_guard);
        let (mut saw_blocker, mut saw_bad, mut saw_torque, mut saw_kp, mut saw_grip) =
            (false, None, None, None, None);
        let dl = Instant::now() + Duration::from_secs(3);
        while (!saw_blocker || saw_bad.is_none() || saw_torque.is_none() || saw_kp.is_none() || saw_grip.is_none())
            && Instant::now() < dl
        {
            let msg = next_of(&mut rig.ws, &["command_ack", "command_reject", "servo_reject", "lease_lost"]).await;
            match msg["type"].as_str() {
                Some("command_ack") if msg["request_id"] == blocker_req => saw_blocker = true,
                Some("command_ack") if msg["request_id"] == r_torque => saw_torque = Some(msg),
                Some("command_ack") if msg["request_id"] == r_kp => saw_kp = Some(msg),
                Some("command_ack") if msg["request_id"] == r_grip => saw_grip = Some(msg),
                Some("servo_reject") => saw_bad = Some(msg),
                _ => panic!("unexpected reject/lease_lost during Phase 2: {msg}"),
            }
        }
        assert!(saw_blocker, "blocker clear_fault must complete");
        let bad_g = saw_bad.expect("bad_staged servo_reject must arrive");
        assert_eq!(bad_g["reason"], "invalid_model_rev", "{bad_g}");
        assert_eq!(bad_g["jog"], json!({"armed": armed_g, "seq": 10}), "{bad_g}");
        assert!(saw_torque.is_some(), "staged torque-on must return command_ack");
        let kp_ack = saw_kp.expect("staged keepout config must return command_ack");
        assert!(
            kp_ack["boxes"].as_array().is_some_and(|b| b.iter().any(|x| x["name"] == "t3_box")),
            "staged keepout box must be applied: {kp_ack}"
        );
        let grip_ack = saw_grip.expect("staged gripper action must return command_ack");
        let grip_id = grip_ack["action_id"].as_u64().unwrap();
        let post_g = wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.obs.jog_gen == armed_g + 1).await;
        assert_eq!(post_g.obs.stop_generation, sg_g);
        let renewed_2 = wait_snap(&rig.sup, Duration::from_secs(2), |sn| {
            sn.owner.lease_generation == rig.gen
                && sn.owner.lease_expires_at.is_some_and(|exp| exp > exp_before)
        })
        .await;
        assert!(
            renewed_2.owner.lease_expires_at.unwrap() >= exp_before + Duration::from_millis(80),
            "Phase 2 staged heartbeat must measurably renew lease_expires_at"
        );
        wait_snap(&rig.sup, Duration::from_secs(3), |sn| {
            sn.obs.action.as_ref().is_some_and(|a| a.id == grip_id && a.state.as_str() == "done")
        }).await;
        assert_eq!(rig.latest().owner.lease_generation, rig.gen);
        let pub_cfg = rig.sup.published_config().await.unwrap();
        assert!(
            pub_cfg.keepout.runtime_boxes.iter().any(|b| b.name == "t3_box"),
            "keepout t3_box must persist in published_config"
        );
    }
    rig.shutdown().await;
}

/// T6 (WS, Spec F §6.4): Pending off-RT `stop_requests().request()` is applied at the next RT
/// checkpoint (`BeforeTarget`) and refuses the in-flight jog frame at RT consumption with `STOPPED`
/// (tagged `jog`), installing nothing; WS ingress performs no live stop read.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t6_ws_pending_off_rt_stop_request_refuses_ingress_before_apply() {
    let delay = Arc::new(Mutex::new(None));
    let mut rig = WsJogRig::start(
        dm_cfg(None),
        None,
        PersistTestHooks { release_delay_once: Some(Arc::clone(&delay)), ..Default::default() },
    )
    .await;

    let s0 = rig.latest();
    let (armed, q0) = (s0.obs.jog_gen, s0.obs.commanded_positions[0]);
    let q_move = rig.pose_offset(0.10);

    *delay.lock().unwrap() = Some(Duration::from_millis(120));
    wait_until(Duration::from_secs(1), || delay.lock().unwrap().is_none()).await;

    assert_eq!(rig.handle.stop_requests().request(), 1);
    assert_eq!((rig.handle.stop_requests().current(), rig.handle.stop_requests().applied()), (1, 0));

    let rej = rig.reply_jog(&q_move, armed, 1, 0, &["servo_reject"]).await;
    assert_eq!((rej["code"].as_str(), rej["reason"].as_str()), (Some("STOPPED"), Some("stopped")), "{rej}");
    assert_eq!(rej["jog"], json!({"armed": armed, "seq": 1}), "{rej}");
    assert_eq!(rig.handle.stop_requests().applied(), 1, "pending stop must apply in the same checkpoint before refusal");
    assert!((rig.latest().obs.commanded_positions[0] - q0).abs() < 1e-5);
    rig.shutdown().await;
}

/// T7: Un-leased second socket, takeover (lease preemption), and silent / dropped socket mid-gesture.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t7_takeover_unleased_socket_and_socket_drop_brake_and_timeout() {
    let mut rig = WsJogRig::start(dm_cfg(Some(0.20)), None, PersistTestHooks::default()).await;
    let s0 = rig.latest();
    let (armed1, sg0, ep0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.epoch_id);
    let q_move = rig.pose_offset(0.25);

    // (a) Un-leased second socket naming holder's `armed1` -> `lease_lost` tagged `jog`, holder undisturbed.
    let (mut ws2, _) = connect_async(format!("ws://{}/api/v1/ws", rig.addr)).await.unwrap();
    let unleased_rej = ws_reply(&mut ws2, json!({
        "type": "servo", "generation": rig.gen, "epoch_id": ep0, "sequence_id": next_seq(),
        "model_rev": rig.model_rev, "jog": { "armed": armed1, "stop_generation": sg0, "seq": 7 },
        "positions": q_move,
    }), &["lease_lost"]).await;
    assert_eq!(unleased_rej["jog"], json!({"armed": armed1, "seq": 7}), "{unleased_rej}");
    assert_eq!(rig.latest().obs.jog_gen, armed1);

    rig.send_jog(&q_move, armed1, 1, sg0).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == armed1 && e.driven_seq == 1)).await;

    // (b) Takeover -> `jog_gen` advances (`LEASE_CHANGE`), old socket's jog frame gets tagged `lease_lost`.
    let granted = ws_reply(&mut ws2, json!({"type": "acquire_lease", "client_id": "taker_ws2", "force": true}), &["lease_granted"]).await;
    let gen2 = granted["generation"].as_u64().unwrap();
    let after_takeover = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.owner.lease_generation == gen2 && s.obs.jog_gen > armed1).await;
    assert_eq!(after_takeover.obs.jog_cause.code.as_str(), "LEASE_CHANGE");
    assert_eq!(after_takeover.obs.stop_generation, sg0);

    let first_ll = rig.reply_jog(&q_move, armed1, 2, sg0, &["lease_lost"]).await;
    let tagged_ll = if first_ll.get("jog").is_none() { next_of(&mut rig.ws, &["lease_lost"]).await } else { first_ll };
    assert_eq!(tagged_ll["jog"], json!({"armed": armed1, "seq": 2}), "{tagged_ll}");

    // (c1) Silent socket mid-gesture -> arm brakes and `jog_gen` advances (`MOTION_TIMEOUT`).
    let s2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.velocities.iter().all(|v| v.abs() < 1e-4)).await;
    let armed2 = s2.obs.jog_gen;
    let mut q_silent = s2.obs.commanded_positions.clone();
    q_silent[0] += 0.25;
    send(&mut ws2, json!({
        "type": "servo", "generation": gen2, "epoch_id": s2.obs.epoch_id, "sequence_id": next_seq(),
        "model_rev": rig.model_rev, "jog": { "armed": armed2, "stop_generation": sg0, "seq": 1 },
        "positions": q_silent,
    })).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == armed2 && e.driven_seq == 1)).await;
    let timed_out = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed2 + 1
            && s.obs.jog_cause.code.as_str() == "MOTION_TIMEOUT"
            && s.obs.velocities.iter().all(|v| v.abs() < 1e-4)
    }).await;
    assert_eq!(timed_out.obs.stop_generation, sg0);
    assert!(timed_out.obs.commanded_positions[0] < q_silent[0] - 0.05);

    // (c2) Dropped socket mid-gesture -> arm brakes and `jog_gen` advances (`LEASE_CHANGE` or `MOTION_TIMEOUT`).
    let armed3 = timed_out.obs.jog_gen;
    let mut q_drop = timed_out.obs.commanded_positions.clone();
    q_drop[0] += 0.25;
    send(&mut ws2, json!({
        "type": "servo", "generation": gen2, "epoch_id": timed_out.obs.epoch_id, "sequence_id": next_seq(),
        "model_rev": rig.model_rev, "jog": { "armed": armed3, "stop_generation": sg0, "seq": 1 },
        "positions": q_drop,
    })).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == armed3 && e.driven_seq == 1)).await;
    drop(ws2);
    let dropped = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen > armed3 && s.obs.velocities.iter().all(|v| v.abs() < 1e-4)
    }).await;
    let cause = dropped.obs.jog_cause.code.as_str();
    assert!(cause == "LEASE_CHANGE" || cause == "MOTION_TIMEOUT", "unexpected cause {cause}");
    assert!(dropped.obs.commanded_positions[0] < q_drop[0] - 0.05);
    rig.shutdown().await;
}

/// T8: E-stop, state-clearing Clear, no-op Clear, and fault latched during first jog frames.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t8_estop_clear_noop_clear_and_fault_during_first_frames() {
    let limits = dm_limits();
    let bus = FakeBus::new(&limits);
    bus.with(|b| {
        b.immediate_replies = true;
        b.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
        .with_joint_limits(limits)
        .unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    let mut rig = WsJogRig::start(dm_cfg(None), Some(Box::new(drv)), PersistTestHooks::default()).await;

    // (a) E-stop -> epoch & `jog_gen` advance (`EPOCH_CHANGE`), frozen-epoch frame gets tagged `epoch_sync`.
    let s0 = rig.latest();
    let (armed0, ep0, sg0) = (s0.obs.jog_gen, s0.obs.epoch_id, s0.obs.stop_generation);
    let q_move = rig.pose_offset(0.05);

    send(&mut rig.ws, json!({"type": "estop"})).await;
    assert_eq!(next_of(&mut rig.ws, &["epoch_sync"]).await["safety_state"], "EStop");
    let s_es = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.safety_state == SafetyState::EStop && s.obs.epoch_id > ep0 && s.obs.jog_gen > armed0
    }).await;
    assert_eq!(s_es.obs.jog_cause.code.as_str(), "EPOCH_CHANGE");

    let frozen_rej = ws_reply(&mut rig.ws, json!({
        "type": "servo", "generation": rig.gen, "epoch_id": ep0, "sequence_id": next_seq(),
        "model_rev": rig.model_rev, "jog": { "armed": armed0, "stop_generation": sg0, "seq": 1 }, "positions": q_move,
    }), &["epoch_sync"]).await;
    assert_eq!(frozen_rej["jog"], json!({"armed": armed0, "seq": 1}), "{frozen_rej}");

    // (b) State-clearing Clear -> epoch & `jog_gen` advance (`EPOCH_CHANGE`).
    let (ep_es, jg_es) = (s_es.obs.epoch_id, s_es.obs.jog_gen);
    assert_eq!(rpc(&mut rig.ws, rig.gen, ep_es, "/api/v1/safety/clear_fault", json!({})).await["type"], "command_ack");
    let s_clr = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.safety_state == SafetyState::Idle && s.obs.epoch_id > ep_es && s.obs.jog_gen > jg_es
    }).await;
    assert_eq!(s_clr.obs.jog_cause.code.as_str(), "EPOCH_CHANGE");

    // Re-torque and verify (c) No-op Clear leaves epoch AND `jog_gen` UNCHANGED.
    assert_eq!(rpc(&mut rig.ws, rig.gen, s_clr.obs.epoch_id, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let s_armed = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.is_torqued && s.obs.model_rev.is_some()).await;
    rig.model_rev = s_armed.obs.model_rev.unwrap().as_str().to_string();
    let (ep_before, jg_before) = (s_armed.obs.epoch_id, s_armed.obs.jog_gen);
    assert_eq!(rpc(&mut rig.ws, rig.gen, ep_before, "/api/v1/safety/clear_fault", json!({})).await["type"], "command_ack");
    assert_eq!((rig.latest().obs.epoch_id, rig.latest().obs.jog_gen), (ep_before, jg_before));

    // (d) Fault latched during first jog frames -> epoch & `jog_gen` advance (`EPOCH_CHANGE`), frozen-epoch refused.
    let (ep_f, armed_f, sg_f) = (rig.latest().obs.epoch_id, rig.latest().obs.jog_gen, rig.latest().obs.stop_generation);
    bus.with(|b| {
        b.motors[0].temperature_c = 130;
        b.push_all_feedback();
    });
    let s_fault = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        matches!(s.obs.safety_state, SafetyState::Fault(_)) && s.obs.epoch_id > ep_f && s.obs.jog_gen > armed_f
    }).await;
    assert_eq!(s_fault.obs.jog_cause.code.as_str(), "EPOCH_CHANGE");
    let fault_rej = ws_reply(&mut rig.ws, json!({
        "type": "servo", "generation": rig.gen, "epoch_id": ep_f, "sequence_id": next_seq(),
        "model_rev": rig.model_rev, "jog": { "armed": armed_f, "stop_generation": sg_f, "seq": 1 }, "positions": q_move,
    }), &["epoch_sync"]).await;
    assert_eq!(fault_rej["jog"], json!({"armed": armed_f, "seq": 1}), "{fault_rej}");
    bus.with(|b| b.motors[0].temperature_c = 30);
    rig.shutdown().await;
}

/// T9: Stop applied before any jog frame exists -> observation has `stop_generation == 1`, `jog_gen > 1`;
/// frame naming `stop_generation == 0` refused `STOPPED`; frame naming `1` & observed `jog_gen` echoes.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t9_stop_before_first_jog_arms_with_observed_stop_generation() {
    let mut rig = WsJogRig::default_dm().await;
    let ep = rig.latest().obs.epoch_id;
    let q0 = rig.latest().obs.commanded_positions[0];

    let ack = rpc(&mut rig.ws, rig.gen, ep, "/api/v1/motion/stop", json!({})).await;
    assert_eq!((ack["type"].as_str(), ack["stop_generation"].as_u64()), (Some("command_ack"), Some(1)));

    let s1 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation == 1 && s.obs.jog_cause.code.as_str() == "STOPPED"
    }).await;
    assert!(s1.obs.jog_gen > 1 && s1.obs.jog_echo.is_none());

    let q_move = rig.pose_offset(0.06);
    let stale_rej = rig.reply_jog(&q_move, s1.obs.jog_gen, 1, 0, &["servo_reject"]).await;
    assert_eq!((stale_rej["code"].as_str(), stale_rej["reason"].as_str()), (Some("STOPPED"), Some("stopped")), "{stale_rej}");
    assert_eq!(stale_rej["jog"], json!({"armed": s1.obs.jog_gen, "seq": 1}), "{stale_rej}");

    let s2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_gen > s1.obs.jog_gen).await;
    let armed_ok = s2.obs.jog_gen;
    rig.send_jog(&q_move, armed_ok, 1, 1).await;
    let echoed = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| e.lease_generation == rig.gen && e.armed == armed_ok && e.driven_seq == 1)
            && s.obs.commanded_positions[0] > q0 + 0.005
    }).await;
    assert_eq!((echoed.obs.stop_generation, echoed.obs.jog_gen), (1, armed_ok));
    rig.shutdown().await;
}

/// T11: Delayed reply with older `armed` does not disturb `jog_gen` or end the current gesture.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t11_delayed_reply_with_older_armed_does_not_end_current_gesture() {
    let mut rig = WsJogRig::default_dm().await;
    let (armed1, ep) = (rig.latest().obs.jog_gen, rig.latest().obs.epoch_id);
    assert_eq!(rpc(&mut rig.ws, rig.gen, ep, "/api/v1/motion/stop", json!({})).await["type"], "command_ack");
    let s2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.stop_generation == 1 && s.obs.jog_gen > armed1).await;
    let (armed2, sg2) = (s2.obs.jog_gen, s2.obs.stop_generation);

    let q1 = rig.pose_offset(0.03);
    rig.send_jog(&q1, armed2, 1, sg2).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == armed2 && e.driven_seq == 1)).await;

    let late_rej = rig.reply_jog(&q1, armed1, 99, sg2, &["servo_reject"]).await;
    assert_eq!(late_rej["code"], "JOG_ENDED", "{late_rej}");
    assert_eq!(late_rej["jog"], json!({"armed": armed1, "seq": 99}), "{late_rej}");
    assert_eq!(rig.latest().obs.jog_gen, armed2, "late frame naming armed1 must not disturb armed2");

    let q2 = rig.pose_offset(0.07);
    let before = rig.latest().obs.commanded_positions[0];
    rig.send_jog(&q2, armed2, 2, sg2).await;
    let echoed2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| e.armed == armed2 && e.driven_seq == 2)
            && s.obs.commanded_positions[0] > before + 0.005
    }).await;
    assert_eq!(echoed2.obs.jog_gen, armed2);
    rig.shutdown().await;
}

/// T13: Stop delivered after re-arm ends the new gesture stopped and clears retained target.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t13_stop_after_rearm_ends_new_gesture_stopped() {
    let mut rig = WsJogRig::start(dm_cfg(Some(0.20)), None, PersistTestHooks::default()).await;
    let (armed1, ep) = (rig.latest().obs.jog_gen, rig.latest().obs.epoch_id);
    let q1 = rig.pose_offset(0.05);
    rig.send_jog(&q1, armed1, 1, 0).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == armed1 && e.driven_seq == 1)).await;

    assert_eq!(rpc(&mut rig.ws, rig.gen, ep, "/api/v1/motion/stop", json!({})).await["stop_generation"], 1);
    let s1 = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.stop_generation == 1 && s.obs.jog_gen > armed1).await;
    let armed2 = s1.obs.jog_gen;
    let mut q2 = s1.obs.commanded_positions.clone();
    q2[0] += 0.25;
    rig.send_jog(&q2, armed2, 1, 1).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == armed2 && e.driven_seq == 1)).await;

    assert_eq!(rpc(&mut rig.ws, rig.gen, ep, "/api/v1/motion/stop", json!({})).await["stop_generation"], 2);
    let s2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation == 2 && s.obs.jog_gen > armed2
            && s.obs.jog_cause.code.as_str() == "STOPPED"
            && s.obs.velocities.iter().all(|v| v.abs() < 1e-4)
    }).await;
    let stopped_q0 = s2.obs.commanded_positions[0];
    assert!(stopped_q0 < q2[0] - 0.05);

    let rej = rig.reply_jog(&q2, armed2, 2, 1, &["servo_reject"]).await;
    assert_eq!((rej["code"].as_str(), rej["reason"].as_str()), (Some("STOPPED"), Some("stopped")), "{rej}");
    assert_eq!(rej["jog"], json!({"armed": armed2, "seq": 2}), "{rej}");
    assert!((rig.latest().obs.commanded_positions[0] - stopped_q0).abs() < 1e-5);
    rig.shutdown().await;
}

/// T14 (WS): Dropped frames timeout (`MOTION_TIMEOUT`); when no frame reached RT and Stop was
/// dropped, `jog_gen` stays at `ended_at` until a resent Stop is applied and advances `jog_gen`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t14_ws_frames_and_stop_dropped_stays_unarmable_until_higher_gen() {
    let mut rig = WsJogRig::start(dm_cfg(Some(0.20)), None, PersistTestHooks::default()).await;
    let s0 = rig.latest();
    let (armed1, sg0) = (s0.obs.jog_gen, s0.obs.stop_generation);
    let q_move = rig.pose_offset(0.25);
    rig.send_jog(&q_move, armed1, 1, sg0).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == armed1 && e.driven_seq == 1)).await;

    let timed_out = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed1 + 1
            && s.obs.jog_cause.code.as_str() == "MOTION_TIMEOUT"
            && s.obs.velocities.iter().all(|v| v.abs() < 1e-4)
    }).await;
    assert_eq!(timed_out.obs.stop_generation, sg0);
    assert!(next_reply_within(&mut rig.ws, &["servo_reject"], Duration::from_millis(20)).await.is_none());

    // Part B: No frame reached RT AND Stop dropped -> `jog_gen` stays equal to `ended_at`
    // across >25 RT releases (~250ms) until resent Stop advances `jog_gen` above `ended_at`.
    let ended_at = timed_out.obs.jog_gen;
    let start_pub_seq = timed_out.meta.seq;
    let still_same = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.meta.seq >= start_pub_seq + 25).await;
    assert_eq!((still_same.obs.jog_gen, still_same.obs.stop_generation), (ended_at, sg0));

    let ack = rpc(&mut rig.ws, rig.gen, still_same.obs.epoch_id, "/api/v1/motion/stop", json!({})).await;
    assert_eq!((ack["type"].as_str(), ack["stop_generation"].as_u64()), (Some("command_ack"), Some(sg0 + 1)));

    let rearmable = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation == sg0 + 1 && s.obs.jog_gen > ended_at
    }).await;
    assert_eq!(rearmable.obs.jog_cause.code.as_str(), "STOPPED");

    let new_armed = rearmable.obs.jog_gen;
    let mut q_new = rearmable.obs.commanded_positions.clone();
    q_new[0] += 0.04;
    rig.send_jog(&q_new, new_armed, 1, sg0 + 1).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_echo.is_some_and(|e| e.armed == new_armed && e.driven_seq == 1)).await;
    rig.shutdown().await;
}

/// Blocker 1 (WS): A displaced socket A (preempted by B while A's cached `reader_generation` is
/// still non-zero) hitting `BACKLOG_FULL` with B's current `armed` MUST NOT abort B's `jog_gen`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn displaced_socket_backlog_full_does_not_abort_new_lease_holder_jog() {
    let mut rig = WsJogRig::start(dm_cfg(Some(0.20)), None, PersistTestHooks::default()).await;
    let s0 = rig.latest();
    let ep0 = s0.obs.epoch_id;

    // 1. Park socket A's ordinary worker and fill A's bounded ordinary queue (cap = 64)
    //    while A's `reader_generation` is still `rig.gen != 0`.
    let (guard_a, _blocker_req) =
        park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep0).await;
    for _ in 0..64 {
        send(
            &mut rig.ws,
            json!({
                "type": "command", "request_id": next_req(), "generation": rig.gen,
                "epoch_id": ep0, "path": "/api/v1/safety/clear_fault", "body": {}
            }),
        )
        .await;
    }

    // 2. Socket B preempts the lease and starts a live jog gesture (`armed_b`).
    let (mut ws_b, _) = connect_async(format!("ws://{}/api/v1/ws", rig.addr))
        .await
        .unwrap();
    let granted = ws_reply(
        &mut ws_b,
        json!({"type": "acquire_lease", "client_id": "holder_b", "force": true}),
        &["lease_granted"],
    )
    .await;
    let gen_b = granted["generation"].as_u64().unwrap();
    let s_b = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == gen_b
    })
    .await;
    let (armed_b, sg_b, ep_b) = (s_b.obs.jog_gen, s_b.obs.stop_generation, s_b.obs.epoch_id);
    let q_b1 = rig.pose_offset(0.05);
    send(
        &mut ws_b,
        json!({
            "type": "servo", "generation": gen_b, "epoch_id": ep_b, "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed_b, "stop_generation": sg_b, "seq": 1 },
            "positions": q_b1,
        }),
    )
    .await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == gen_b && e.armed == armed_b && e.driven_seq == 1)
    })
    .await;

    // 3. Displaced socket A (whose reader still holds cached `rig.gen != 0`) overflows its queue
    //    with a jog frame naming B's active `armed_b`. Reader returns BACKLOG_FULL to A, but
    //    `abort_for_lease(rig.gen, armed_b, BacklogFull)` MUST be a no-op against B's lease `gen_b`.
    send(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": rig.gen, "epoch_id": ep_b, "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed_b, "stop_generation": sg_b, "seq": 99 },
            "positions": q_b1,
        }),
    )
    .await;
    let bf = next_of(&mut rig.ws, &["servo_reject"]).await;
    assert_eq!(
        (bf["code"].as_str(), bf["reason"].as_str()),
        (Some("BACKLOG_FULL"), Some("backlog_full")),
        "{bf}"
    );
    assert_eq!(bf["jog"], json!({"armed": armed_b, "seq": 99}), "{bf}");

    // 4. B's gesture is completely undisturbed: `jog_gen == armed_b` and seq 2 steps cleanly.
    assert_eq!(
        rig.sup.hub().jog_fence().current(),
        armed_b,
        "displaced socket BACKLOG_FULL must not abort new holder's jog_gen"
    );
    let q_b2 = rig.pose_offset(0.10);
    let before = rig.latest().obs.commanded_positions[0];
    send(
        &mut ws_b,
        json!({
            "type": "servo", "generation": gen_b, "epoch_id": ep_b, "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed_b, "stop_generation": sg_b, "seq": 2 },
            "positions": q_b2,
        }),
    )
    .await;
    let echoed_b2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == gen_b && e.armed == armed_b && e.driven_seq == 2)
            && s.obs.commanded_positions[0] > before + 0.005
    })
    .await;
    assert_eq!(echoed_b2.obs.jog_gen, armed_b);

    drop(guard_a);
    rig.shutdown().await;
}

/// Major 5 (WS, Spec F §5 & §6.2): Malformed `jog.seq` (`0` and `u32::MAX + 1`) with valid
/// `jog.armed` from the active lease holder gets `invalid_jog` tagged `{ armed, seq: null }` AND
/// advances `jog_gen` with off-RT class `INGRESS_REFUSED`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn malformed_jog_seq_zero_and_overflow_still_aborts_active_lease_gesture() {
    let mut rig = WsJogRig::default_dm().await;
    let q = rig.pose_offset(0.04);

    // Case 1: `seq: 0`
    let s1 = rig.latest();
    let (armed1, sg1, ep1) = (s1.obs.jog_gen, s1.obs.stop_generation, s1.obs.epoch_id);
    let rej_zero = ws_reply(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": rig.gen, "epoch_id": ep1, "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed1, "stop_generation": sg1, "seq": 0 },
            "positions": q,
        }),
        &["servo_reject"],
    )
    .await;
    assert_eq!(rej_zero["reason"], "invalid_jog", "{rej_zero}");
    assert_eq!(rej_zero["jog"]["armed"], armed1, "{rej_zero}");
    assert!(rej_zero["jog"]["seq"].is_null(), "{rej_zero}");
    let post1 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed1 + 1
    })
    .await;
    assert_eq!(post1.obs.jog_cause.code.as_str(), "INGRESS_REFUSED");
    assert_eq!(post1.obs.stop_generation, sg1);

    // Case 2: `seq: u64::from(u32::MAX) + 1`
    let armed2 = post1.obs.jog_gen;
    let overflow_seq = u64::from(u32::MAX) + 1;
    let rej_ovf = ws_reply(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": rig.gen, "epoch_id": ep1, "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed2, "stop_generation": sg1, "seq": overflow_seq },
            "positions": q,
        }),
        &["servo_reject"],
    )
    .await;
    assert_eq!(rej_ovf["reason"], "invalid_jog", "{rej_ovf}");
    assert_eq!(rej_ovf["jog"]["armed"], armed2, "{rej_ovf}");
    assert!(rej_ovf["jog"]["seq"].is_null(), "{rej_ovf}");
    let post2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed2 + 1
    })
    .await;
    assert_eq!(post2.obs.jog_cause.code.as_str(), "INGRESS_REFUSED");
    assert_eq!(post2.obs.stop_generation, sg1);

    rig.shutdown().await;
}

/// r5 P1 (WS): SAFE-HOLD / internal-fault routing refusal of a jog frame attaches
/// `jog: { armed, seq }` and does NOT post an off-RT abort (`jog_gen` unchanged).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_and_internal_fault_refusal_tags_jog_without_abort() {
    let mut rig = WsJogRig::default_dm().await;
    let s0 = rig.latest();
    let (armed0, sg0) = (s0.obs.jog_gen, s0.obs.stop_generation);
    let q = rig.pose_offset(0.04);

    // Latch the internal-fault / SAFE-HOLD mutation fence on the supervisor.
    rig.sup.internal_fault_lane().latch_control_safe_hold_fence();
    assert!(rig.sup.internal_fault_fenced());

    let rej = rig.reply_jog(&q, armed0, 5, sg0, &["command_reject"]).await;
    assert_eq!(rej["code"], "INTERNAL_FAULT", "{rej}");
    assert_eq!(rej["jog"], json!({"armed": armed0, "seq": 5}), "{rej}");
    let seq_after = rig.latest().meta.seq;
    let settled = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= seq_after + 5
    })
    .await;
    assert_eq!(
        settled.obs.jog_gen,
        armed0,
        "SAFE-HOLD / internal-fault routing refusal must NOT post an off-RT abort (cause={})",
        settled.obs.jog_cause.code.as_str()
    );
    assert_eq!(rig.sup.hub().jog_fence().current(), armed0);

    rig.shutdown().await;
}

/// Major 7 (WS, Spec F §6.4): While an off-RT `stop_requests().request()` is pending (`current == 1`,
/// `applied == 0`), neither requested-but-unapplied `stop_generation == 1` nor old `stop_generation == 0`
/// can install a target (and future `stop_generation == 2 > stamp.stop_gen` is refused at ingress).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pending_off_rt_stop_refuses_both_applied_and_requested_stop_generation() {
    let delay = Arc::new(Mutex::new(None));
    let mut rig = WsJogRig::start(
        dm_cfg(None),
        None,
        PersistTestHooks {
            release_delay_once: Some(Arc::clone(&delay)),
            ..Default::default()
        },
    )
    .await;

    let s0 = rig.latest();
    let (armed0, q0) = (s0.obs.jog_gen, s0.obs.commanded_positions[0]);
    let q_move = rig.pose_offset(0.08);

    // Hold the RT thread so the requested stop stays pending (`current == 1, applied == 0`).
    *delay.lock().unwrap() = Some(Duration::from_millis(120));
    wait_until(Duration::from_secs(1), || delay.lock().unwrap().is_none()).await;

    assert_eq!(rig.handle.stop_requests().request(), 1);
    assert!(rig.handle.stop_requests().pending());
    assert_eq!(rig.handle.stop_requests().applied(), 0);

    // 1. Future `stop_generation == 2 > stamp.stop_gen (1)` is refused `STOPPED` at WS ingress immediately.
    let rej_future = rig.reply_jog(&q_move, armed0, 1, 2, &["servo_reject"]).await;
    assert_eq!(
        (rej_future["code"].as_str(), rej_future["reason"].as_str()),
        (Some("STOPPED"), Some("stopped")),
        "{rej_future}"
    );
    assert_eq!(rej_future["jog"], json!({"armed": armed0, "seq": 1}), "{rej_future}");

    // 2. Requested-but-unapplied `stop_generation == 1` with `armed0` is refused at RT consumption
    //    after RT applies the pending stop in the same checkpoint (installing nothing).
    let rej_req = rig.reply_jog(&q_move, armed0, 2, 1, &["servo_reject"]).await;
    assert_eq!(
        (rej_req["code"].as_str(), rej_req["reason"].as_str()),
        (Some("JOG_ENDED"), Some("jog_ended")),
        "{rej_req}"
    );
    assert_eq!(rej_req["jog"], json!({"armed": armed0, "seq": 2}), "{rej_req}");
    assert_eq!(rig.handle.stop_requests().applied(), 1);

    // 3. Old applied `stop_generation == 0` with the updated `jog_gen` is refused `STOPPED`.
    let post = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation == 1 && s.obs.jog_gen > armed0
    })
    .await;
    let armed_mid = post.obs.jog_gen;
    let rej_old = rig.reply_jog(&q_move, armed_mid, 3, 0, &["servo_reject"]).await;
    assert_eq!(
        (rej_old["code"].as_str(), rej_old["reason"].as_str()),
        (Some("STOPPED"), Some("stopped")),
        "{rej_old}"
    );
    assert_eq!(rej_old["jog"], json!({"armed": armed_mid, "seq": 3}), "{rej_old}");
    assert!((rig.latest().obs.commanded_positions[0] - q0).abs() < 1e-5);

    rig.shutdown().await;

    // 4. No-pending-Stop active-jog sub-case: a future `stop_generation == 1 > stamp.stop_gen (0)`
    //    returns tagged STOPPED without posting an off-RT abort, leaving both the active gesture
    //    generation and retained moving target advancing across subsequent RT releases.
    let mut live = WsJogRig::start(dm_cfg(Some(0.20)), None, PersistTestHooks::default()).await;
    assert!(!live.handle.stop_requests().pending());
    let l0 = live.latest();
    assert_eq!(l0.obs.stop_generation, 0);
    let armed_live = l0.obs.jog_gen;
    let q_live_0 = l0.obs.commanded_positions[0];
    let q_far = live.pose_offset(0.25);
    live.send_jog(&q_far, armed_live, 1, 0).await;
    let started = wait_snap(&live.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| {
            e.lease_generation == live.gen && e.armed == armed_live && e.driven_seq == 1
        }) && (s.obs.commanded_positions[0] - q_live_0).abs() > 1e-4
    })
    .await;
    let q_start = started.obs.commanded_positions[0];
    assert!(
        (q_far[0] - q_start).abs() > 0.05,
        "active jog target must still be mid-motion (q_start={q_start}, q_far={})",
        q_far[0]
    );

    let rej_live_future = live.reply_jog(&q_far, armed_live, 2, 1, &["servo_reject"]).await;
    assert_eq!(
        (rej_live_future["code"].as_str(), rej_live_future["reason"].as_str()),
        (Some("STOPPED"), Some("stopped")),
        "{rej_live_future}"
    );
    assert_eq!(
        rej_live_future["jog"],
        json!({"armed": armed_live, "seq": 2}),
        "{rej_live_future}"
    );

    let at_refusal = live.latest();
    let (q_at_refusal, seq_at_refusal) = (at_refusal.obs.commanded_positions[0], at_refusal.meta.seq);
    let survived = wait_snap(&live.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= seq_at_refusal + 4
    })
    .await;
    assert_eq!(survived.obs.jog_gen, armed_live);
    assert_eq!(survived.obs.stop_generation, 0);
    assert!(
        survived.obs.jog_echo.is_some_and(|e| e.armed == armed_live && e.driven_seq == 1),
        "active jog echo must survive future-stop refusal: {:?}",
        survived.obs.jog_echo
    );
    assert!(
        (q_far[0] - survived.obs.commanded_positions[0]).abs() + 1e-4
            < (q_far[0] - q_at_refusal).abs(),
        "active moving target must continue advancing without release (q_at_refusal={q_at_refusal}, q_after={}, q_far={})",
        survived.obs.commanded_positions[0],
        q_far[0]
    );

    live.send_jog(&q_far, armed_live, 3, 0).await;
    let progressed = wait_snap(&live.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| {
            e.lease_generation == live.gen && e.armed == armed_live && e.driven_seq == 3
        })
    })
    .await;
    assert_eq!(progressed.obs.jog_gen, armed_live);

    live.shutdown().await;
}
