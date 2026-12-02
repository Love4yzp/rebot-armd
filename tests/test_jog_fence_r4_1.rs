//! Red-first integration tests for jog fence r4.1 (`task-wasmjog-B1-r4.1.md`):
//!
//! 1. `future_armed_passes_ingress_when_live_gen_advanced_and_installs` (Major 2 / Decision 1)
//! 2. `stale_armed_does_not_advance_shared_stream_sequence` (Major 1 / Decision 2)
//! 3. `urgent_stop_lease_lost_carries_jog_reply_tag_without_abort` (Minor 2)
//! 4. `release_engine_ctx_uses_applied_stop_generation` (Minor 1)

#[path = "common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::api::ws::{
    set_test_ws_worker_before_lock_paused, test_ws_worker_before_lock_blocked_count,
};
use armd::rt_core::broker::{BootId, Capacities};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::jog_fence::OffRtAbortClass;
use armd::rt_core::ops::ReleaseEngine;
use armd::rt_core::publish::Snapshot;
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};
use common::{controller, next_of, rpc, send, ws_reply, TestSocket};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

static NEXT_REQ: AtomicU64 = AtomicU64::new(50_000);
static NEXT_SEQ: AtomicU64 = AtomicU64::new(1);

fn next_req() -> u64 {
    NEXT_REQ.fetch_add(1, Ordering::Relaxed)
}

fn next_seq() -> u64 {
    NEXT_SEQ.fetch_add(1, Ordering::Relaxed)
}

fn dm_cfg() -> ArmConfig {
    ArmConfig {
        lease_timeout_ms: 30_000,
        ..ArmConfig::rebot_dm()
    }
}

struct PauseGuard(String);
impl Drop for PauseGuard {
    fn drop(&mut self) {
        set_test_ws_worker_before_lock_paused(&self.0, false);
    }
}

async fn send_pair(ws: &mut TestSocket, first: Value, second: Value) {
    ws.feed(Message::Text(first.to_string().into()))
        .await
        .unwrap();
    ws.feed(Message::Text(second.to_string().into()))
        .await
        .unwrap();
    ws.flush().await.unwrap();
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

async fn wait_snap(
    sup: &ArmSupervisor,
    timeout: Duration,
    mut pred: impl FnMut(&Snapshot) -> bool,
) -> Arc<Snapshot> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(s) = sup.hub().latest() {
            if pred(&s) {
                return s;
            }
        }
        assert!(
            Instant::now() < deadline,
            "snapshot condition not met within {timeout:?}: latest={:?}",
            sup.hub().latest().map(|s| (
                s.meta.seq,
                s.obs.safety_state.clone(),
                s.obs.epoch_id,
                s.obs.stop_generation,
                s.obs.jog_gen,
                s.obs.jog_cause.code.as_str().to_string(),
                s.obs.jog_echo,
            ))
        );
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

async fn next_reply_within(
    ws: &mut TestSocket,
    expected: &[&str],
    timeout: Duration,
) -> Option<Value> {
    tokio::time::timeout(timeout, async {
        loop {
            let text = ws.next().await?.ok()?.into_text().ok()?;
            let v: Value = serde_json::from_str(&text).ok()?;
            if expected.iter().any(|k| v["type"] == *k) {
                return Some(v);
            }
        }
    })
    .await
    .ok()
    .flatten()
}

async fn wait_auth_ack(ws: &mut TestSocket, expected_seq: u64) {
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline {
        let rem = deadline.saturating_duration_since(Instant::now());
        if let Some(msg) = next_reply_within(ws, &["auth_ack"], rem).await {
            if msg["seq"].as_u64() == Some(expected_seq) {
                return;
            }
        }
    }
    panic!("timed out waiting for auth_ack seq={expected_seq}");
}

async fn park_worker_on_noop_clear(
    ws: &mut TestSocket,
    conn_id: &str,
    gen: u64,
    ep: u64,
) -> (PauseGuard, u64) {
    let before = test_ws_worker_before_lock_blocked_count(conn_id);
    set_test_ws_worker_before_lock_paused(conn_id, true);
    let guard = PauseGuard(conn_id.to_string());
    let req_id = next_req();
    send(
        ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": gen,
            "epoch_id": ep,
            "path": "/api/v1/safety/clear_fault",
            "body": {}
        }),
    )
    .await;
    wait_until(Duration::from_secs(2), || {
        test_ws_worker_before_lock_blocked_count(conn_id) > before
    })
    .await;
    (guard, req_id)
}

struct WsJogRig {
    sup: Arc<ArmSupervisor>,
    handle: RtExecutorHandle,
    ws: TestSocket,
    gen: u64,
    conn_id: String,
    model_rev: String,
}

impl WsJogRig {
    async fn default_dm() -> Self {
        let sup = Arc::new(ArmSupervisor::new(dm_cfg()));
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(10)),
                PersistTestHooks::default(),
            )
            .await
            .expect("start RT executor");
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let router = create_router(sup.clone(), OperatorAuth::disabled());
        tokio::spawn(async move {
            axum::serve(listener, router).await.unwrap();
        });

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
        Self {
            sup,
            handle,
            ws,
            gen,
            conn_id,
            model_rev,
        }
    }

    fn latest(&self) -> Arc<Snapshot> {
        self.sup.hub().latest().expect("executor snapshot")
    }

    fn build_jog_with_positions(
        &self,
        positions: Value,
        armed: u64,
        jog_seq: u32,
        stop_gen: u64,
        sequence_id: u64,
    ) -> Value {
        json!({
            "type": "servo",
            "generation": self.gen,
            "epoch_id": self.latest().obs.epoch_id,
            "sequence_id": sequence_id,
            "model_rev": self.model_rev,
            "jog": { "armed": armed, "stop_generation": stop_gen, "seq": jog_seq },
            "positions": positions,
        })
    }

    fn build_jog(
        &self,
        q: &[f32],
        armed: u64,
        jog_seq: u32,
        stop_gen: u64,
        sequence_id: u64,
    ) -> Value {
        self.build_jog_with_positions(json!(q), armed, jog_seq, stop_gen, sequence_id)
    }

    fn pose_offset(&self, dq0: f32) -> Vec<f32> {
        let mut q = self.latest().obs.commanded_positions.clone();
        q[0] += dq0;
        q
    }

    async fn shutdown(self) {
        let h = self.handle;
        tokio::task::spawn_blocking(move || h.stop_and_join())
            .await
            .unwrap();
    }
}

/// Test 1 — Major 2 / Decision 1:
/// Ingress MUST NEVER abort on a comparison against a sampled reader value:
/// - Sub-case A: reader samples `reader_jog_gen == G` on a queued frame carrying
///   `armed = G + 1, stop_generation = stop_g, seq = 1`; live `jog_gen` advances to `G + 1`
///   without changing `stop_generation` or lease before the worker processes the frame ->
///   frame passes ingress, installs at RT (`obs.jog_echo` shows `armed == G + 1, driven_seq == 1`),
///   and gesture `G + 1` is NOT aborted (`obs.jog_gen == G + 1`).
/// - Sub-case B: reader samples `stamp.stop_gen == S` on a queued frame carrying
///   `armed = live_g + 1, stop_generation = S + 1, seq = 1`; Stop advances live
///   `(stop_gen, jog_gen)` to `(S + 1, live_g + 1)` before the worker processes the frame ->
///   worker returns tagged `STOPPED` (`reply["jog"] == {"armed": live_g + 1, "seq": 1}`) AND
///   live gesture `live_g + 1` is NOT aborted (`obs.jog_gen == live_g + 1` after fresh publication).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn future_armed_passes_ingress_when_live_gen_advanced_and_installs() {
    let mut rig = WsJogRig::default_dm().await;

    // --- Sub-case A: future armed passes ingress once live jog_gen == G + 1 and installs ---
    let s0 = rig.latest();
    let (gen_g, stop_g, ep0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.epoch_id);
    let q_a = rig.pose_offset(0.05);

    let (worker_guard_a, blocker_req_a) =
        park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep0).await;

    // Enqueue the future-armed frame while the reader still samples reader_jog_gen == gen_g.
    // Following it with urgent `auth` establishes a happens-before barrier once `auth_ack` returns.
    let auth_seq_a = 1001;
    let msg_a = rig.build_jog(&q_a, gen_g + 1, 1, stop_g, next_seq());
    send_pair(
        &mut rig.ws,
        msg_a,
        json!({"type": "auth", "seq": auth_seq_a}),
    )
    .await;
    wait_auth_ack(&mut rig.ws, auth_seq_a).await;

    // Advance live jog_gen G -> G + 1 without changing stop_generation or lease.
    assert!(
        rig.sup
            .hub()
            .jog_fence()
            .request_abort(rig.gen, gen_g, OffRtAbortClass::BacklogFull),
        "request_abort(lease={}, gen={gen_g}) must succeed while live jog_gen == {gen_g}",
        rig.gen
    );
    let s_adv = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == gen_g + 1
    })
    .await;
    assert_eq!(s_adv.obs.stop_generation, stop_g);

    // Release the worker now that live jog_gen has already reached G + 1.
    drop(worker_guard_a);
    let mut stray_reject_a = None;
    let dl_a = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl_a {
        let msg = next_of(&mut rig.ws, &["command_ack", "command_reject", "servo_reject"]).await;
        match msg["type"].as_str() {
            Some("command_ack" | "command_reject") if msg["request_id"] == blocker_req_a => break,
            Some("servo_reject") => stray_reject_a = Some(msg),
            _ => {}
        }
    }

    let settled_a = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| {
            e.lease_generation == rig.gen && e.armed == gen_g + 1 && e.driven_seq == 1
        }) || s.obs.jog_gen > gen_g + 1
    })
    .await;
    if stray_reject_a.is_none() {
        stray_reject_a =
            next_reply_within(&mut rig.ws, &["servo_reject"], Duration::from_millis(60)).await;
    }

    assert!(
        stray_reject_a.is_none(),
        "future-armed frame must pass ingress once live jog_gen == G+1, not be rejected (got servo_reject={stray_reject_a:?}, obs.jog_gen={}, expected={})",
        settled_a.obs.jog_gen,
        gen_g + 1
    );
    assert_eq!(
        settled_a.obs.jog_gen,
        gen_g + 1,
        "live gesture G+1 must NOT be aborted (cause={})",
        settled_a.obs.jog_cause.code.as_str()
    );
    assert_eq!(
        settled_a
            .obs
            .jog_echo
            .map(|e| (e.lease_generation, e.armed, e.driven_seq)),
        Some((rig.gen, gen_g + 1, 1)),
        "frame must install at RT with armed == G+1 and driven_seq == 1"
    );
    let seq_a = settled_a.meta.seq;
    let fresh_a = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.meta.seq >= seq_a + 2).await;
    assert_eq!(fresh_a.obs.jog_gen, gen_g + 1);
    assert_eq!(fresh_a.obs.stop_generation, stop_g);
    rig.shutdown().await;

    // --- Sub-case B: tag.stop_generation > stamp.stop_gen replies tagged STOPPED with abort = false ---
    // Use a fresh rig (no active jog target retained) so Stop advances (stop_gen, jog_gen) by (+1, +1).
    let mut rig = WsJogRig::default_dm().await;
    let s1 = rig.latest();
    let (live_g, stop_s, ep1) = (s1.obs.jog_gen, s1.obs.stop_generation, s1.obs.epoch_id);
    let q_b = rig.pose_offset(0.08);

    let (worker_guard_b, blocker_req_b) =
        park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep1).await;

    let auth_seq_b = 1002;
    let msg_b = rig.build_jog(&q_b, live_g + 1, 1, stop_s + 1, next_seq());
    send_pair(
        &mut rig.ws,
        msg_b,
        json!({"type": "auth", "seq": auth_seq_b}),
    )
    .await;
    wait_auth_ack(&mut rig.ws, auth_seq_b).await;

    // Apply a Stop at RT without draining the WS ordinary queue so the queued frame
    // reaches handle_executor_ws_servo with stamp.stop_gen == stop_s while live is (stop_s+1, live_g+1).
    let req_sg = rig.handle.stop_requests().request();
    assert_eq!(req_sg, stop_s + 1);
    let s_stopped = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation == stop_s + 1 && s.obs.jog_gen == live_g + 1
    })
    .await;
    assert_eq!(s_stopped.obs.jog_gen, live_g + 1);

    drop(worker_guard_b);
    let mut saw_blocker_b = false;
    let mut saw_rej_b = None;
    let dl_b = Instant::now() + Duration::from_secs(3);
    while (!saw_blocker_b || saw_rej_b.is_none()) && Instant::now() < dl_b {
        let msg = next_of(&mut rig.ws, &["command_ack", "command_reject", "servo_reject"]).await;
        match msg["type"].as_str() {
            Some("command_ack" | "command_reject") if msg["request_id"] == blocker_req_b => {
                saw_blocker_b = true;
            }
            Some("servo_reject") => saw_rej_b = Some(msg),
            _ => {}
        }
    }
    assert!(saw_blocker_b, "blocker clear_fault must complete");
    let rej_b = saw_rej_b
        .expect("tag.stop_generation > stamp.stop_gen must return STOPPED servo_reject");
    assert_eq!(
        (rej_b["code"].as_str(), rej_b["reason"].as_str()),
        (Some("STOPPED"), Some("stopped")),
        "{rej_b}"
    );
    assert_eq!(
        rej_b["jog"],
        json!({"armed": live_g + 1, "seq": 1}),
        "STOPPED reply must carry JogReplyTag: {rej_b}"
    );

    let seq_b = rig.latest().meta.seq;
    let fresh_b = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.meta.seq >= seq_b + 2).await;
    assert_eq!(
        fresh_b.obs.jog_gen,
        live_g + 1,
        "tag.stop_generation > stamp.stop_gen refusal must NOT abort live gesture live_g+1 (cause={})",
        fresh_b.obs.jog_cause.code.as_str()
    );
    assert_eq!(fresh_b.obs.stop_generation, stop_s + 1);

    rig.shutdown().await;
}

/// Test 2 — Major 1 / Decision 2:
/// Stale-armed jog frames (`armed < live jog_gen`) from the same valid lease — whether with valid
/// positions or malformed positions — MUST receive tagged `JOG_ENDED` without advancing the shared
/// `sequence_id` watermark of the active gesture.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn stale_armed_does_not_advance_shared_stream_sequence() {
    let mut rig = WsJogRig::default_dm().await;
    let s0 = rig.latest();
    let (gen_g, stop_g) = (s0.obs.jog_gen, s0.obs.stop_generation);
    assert!(
        gen_g >= 2,
        "expected jog_gen >= 2 after lease acquire, got {gen_g}"
    );

    // 1. Install active gesture frame: armed = gen_g, seq = 1, sequence_id = 100.
    let q1 = rig.pose_offset(0.04);
    let msg_act1 = rig.build_jog(&q1, gen_g, 1, stop_g, 100);
    send(&mut rig.ws, msg_act1).await;
    let s1 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == rig.gen && e.armed == gen_g && e.driven_seq == 1)
    })
    .await;
    assert_eq!(s1.obs.jog_gen, gen_g);

    // 2. Send a stale frame (valid positions) with armed = gen_g - 1, sequence_id = 102.
    let q_stale = rig.pose_offset(0.06);
    let msg_stale_valid = rig.build_jog(&q_stale, gen_g - 1, 1, stop_g, 102);
    let rej_stale_valid = ws_reply(&mut rig.ws, msg_stale_valid, &["servo_reject"]).await;
    assert_eq!(
        (
            rej_stale_valid["code"].as_str(),
            rej_stale_valid["reason"].as_str()
        ),
        (Some("JOG_ENDED"), Some("jog_ended")),
        "{rej_stale_valid}"
    );
    assert_eq!(
        rej_stale_valid["jog"],
        json!({"armed": gen_g - 1, "seq": 1}),
        "{rej_stale_valid}"
    );

    // 3. Immediately send the next active frame with sequence_id = 101 (< 102!).
    // On 67622079, stale sequence_id = 102 advanced the shared stream watermark to 102,
    // causing sequence_id = 101 to fail with `invalid_sequence_id` and abort live gesture gen_g!
    let q2 = rig.pose_offset(0.07);
    let msg_act2 = rig.build_jog(&q2, gen_g, 2, stop_g, 101);
    send(&mut rig.ws, msg_act2).await;
    let s2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == rig.gen && e.armed == gen_g && e.driven_seq == 2)
            || s.obs.jog_gen > gen_g
    })
    .await;
    let stray_rej_2 =
        next_reply_within(&mut rig.ws, &["servo_reject"], Duration::from_millis(60)).await;
    assert!(
        stray_rej_2.is_none(),
        "active sequence_id=101 must NOT be rejected after stale sequence_id=102 (got {stray_rej_2:?}, obs.jog_gen={}, expected={gen_g})",
        s2.obs.jog_gen
    );
    assert_eq!(
        s2.obs.jog_gen,
        gen_g,
        "active gesture gen_g must NOT be aborted (cause={})",
        s2.obs.jog_cause.code.as_str()
    );
    assert_eq!(
        s2.obs
            .jog_echo
            .map(|e| (e.lease_generation, e.armed, e.driven_seq)),
        Some((rig.gen, gen_g, 2)),
        "active frame sequence_id=101 must install with driven_seq == 2"
    );

    // 4. Also verify stale frames with malformed positions (empty array + non-numeric array)
    // return tagged JOG_ENDED and do NOT advance the shared stream sequence watermark.
    let msg_stale_empty = rig.build_jog_with_positions(json!([]), gen_g - 1, 2, stop_g, 103);
    let rej_stale_empty = ws_reply(&mut rig.ws, msg_stale_empty, &["servo_reject"]).await;
    assert_eq!(
        (
            rej_stale_empty["code"].as_str(),
            rej_stale_empty["reason"].as_str()
        ),
        (Some("JOG_ENDED"), Some("jog_ended")),
        "{rej_stale_empty}"
    );
    assert_eq!(
        rej_stale_empty["jog"],
        json!({"armed": gen_g - 1, "seq": 2}),
        "{rej_stale_empty}"
    );

    let msg_stale_bad = rig.build_jog_with_positions(json!(["bad"]), gen_g - 1, 3, stop_g, 104);
    let rej_stale_bad = ws_reply(&mut rig.ws, msg_stale_bad, &["servo_reject"]).await;
    assert_eq!(
        (
            rej_stale_bad["code"].as_str(),
            rej_stale_bad["reason"].as_str()
        ),
        (Some("JOG_ENDED"), Some("jog_ended")),
        "{rej_stale_bad}"
    );
    assert_eq!(
        rej_stale_bad["jog"],
        json!({"armed": gen_g - 1, "seq": 3}),
        "{rej_stale_bad}"
    );

    // 5. Next active frame with sequence_id = 102 (< 103, < 104) MUST still install cleanly.
    let q3 = rig.pose_offset(0.09);
    let msg_act3 = rig.build_jog(&q3, gen_g, 3, stop_g, 102);
    send(&mut rig.ws, msg_act3).await;
    let s3 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == rig.gen && e.armed == gen_g && e.driven_seq == 3)
            || s.obs.jog_gen > gen_g
    })
    .await;
    let stray_rej_3 =
        next_reply_within(&mut rig.ws, &["servo_reject"], Duration::from_millis(60)).await;
    assert!(
        stray_rej_3.is_none(),
        "active sequence_id=102 must NOT be rejected after malformed stale frames (got {stray_rej_3:?})"
    );
    assert_eq!(s3.obs.jog_gen, gen_g);
    assert_eq!(
        s3.obs
            .jog_echo
            .map(|e| (e.lease_generation, e.armed, e.driven_seq)),
        Some((rig.gen, gen_g, 3))
    );

    let seq_end = s3.meta.seq;
    let fresh = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.meta.seq >= seq_end + 2).await;
    assert_eq!(fresh.obs.jog_gen, gen_g);

    rig.shutdown().await;
}

/// Test 3 — Minor 2:
/// An urgent Stop command rejected with `LEASE_LOST` (`generation != active lease`) carrying a
/// parseable top-level `jog` object MUST echo `reply["jog"] == {"armed": armed, "seq": 7}` on
/// the `command_reject` reply AND MUST NOT abort the active jog gesture.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn urgent_stop_lease_lost_carries_jog_reply_tag_without_abort() {
    let mut rig = WsJogRig::default_dm().await;
    let s0 = rig.latest();
    let (armed, stop_g) = (s0.obs.jog_gen, s0.obs.stop_generation);

    // Start an active jog gesture and confirm jog_echo.
    let q1 = rig.pose_offset(0.05);
    let msg_active = rig.build_jog(&q1, armed, 1, stop_g, next_seq());
    send(&mut rig.ws, msg_active).await;
    let s_active = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == rig.gen && e.armed == armed && e.driven_seq == 1)
    })
    .await;
    assert_eq!(s_active.obs.jog_gen, armed);

    // Send urgent Stop with WRONG generation (rig.gen + 1) and parseable top-level `jog`.
    let reply = ws_reply(
        &mut rig.ws,
        json!({
            "type": "command",
            "path": "/api/v1/motion/stop",
            "request_id": 99,
            "generation": rig.gen + 1,
            "body": {},
            "jog": { "armed": armed, "seq": 7 }
        }),
        &["command_reject", "command_ack"],
    )
    .await;
    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert_eq!(reply["code"], "LEASE_LOST", "{reply}");
    assert_eq!(reply["request_id"], 99, "{reply}");
    assert_eq!(
        reply["jog"],
        json!({"armed": armed, "seq": 7}),
        "urgent Stop LEASE_LOST reply must carry JogReplyTag: {reply}"
    );

    // Confirm after fresh RT publications that the active gesture was NOT aborted.
    let seq_after = rig.latest().meta.seq;
    let fresh = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= seq_after + 2
    })
    .await;
    assert_eq!(
        fresh.obs.jog_gen, armed,
        "wrong-generation urgent Stop must NOT abort active jog gesture"
    );
    assert_eq!(fresh.obs.stop_generation, stop_g);

    rig.shutdown().await;
}

/// Test 4 — Minor 1:
/// `ReleaseEngine::ctx()` MUST use `stop.applied()`, NOT the unapplied `stop.current()`.
#[test]
fn release_engine_ctx_uses_applied_stop_generation() {
    let (engine, _broker, _tw, stop) = ReleaseEngine::new(BootId(1), Capacities::default());
    let req_gen = stop.request();
    assert_eq!(req_gen, 1);
    assert_eq!(stop.applied(), 0);

    let ctx = engine.ctx(Instant::now());
    assert_eq!(
        ctx.stop_generation, 0,
        "ReleaseEngine::ctx() must report applied stop_generation (0), not unapplied current() ({req_gen})"
    );
}
