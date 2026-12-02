//! Red-first integration tests for jog fence r4 (Spec F & Spec C):
//!
//! 1. `legacy_stop_with_stale_stop_requests_advances_jog_key` (Spec F §C)
//! 2. `rt_to_legacy_to_rt_stop_handover_survives_and_admits_fresh_jog` (Spec F §C + Spec C §C)
//! 3. `backlog_abort_does_not_wait_for_hub` (Spec F §B + Spec C §B)
//! 4. `wrong_generation_frame_does_not_abort` (Spec F §B + Spec C §B)
//! 5. `feetech_profile_refuses_jog` (Spec F §A)

#[path = "common/mod.rs"]
mod common;

use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use armd::api::ws::{
    set_test_ws_worker_before_lock_paused, test_ws_worker_before_lock_blocked_count,
};
use armd::driver::ext::BoundedTxExt;
use armd::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, ReleaseSchedule, RtDriverExt,
    RtIoBounds, StopOutput, TorqueEvidence,
};
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::JointState;
use armd::rt_core::broker::{Authority, BootId};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::ids::ArmId;
use armd::rt_core::mailbox::{TargetAuthority, TargetFrame, MAX_DOF};
use armd::rt_core::ops::CommitCtx;
use armd::rt_core::publish::Snapshot;
use armd::rt_core::urgent::StopRequests;
use armd::supervisor::targets::servo_stream;
use armd::supervisor_lock::DriverSlot;
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth, SupervisorInner, TorqueIntent};
use common::{controller, next_of, rpc, send, ws_reply, TestSocket};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

const BOOT: BootId = BootId(77);
static NEXT_REQ: AtomicU64 = AtomicU64::new(40_000);
static NEXT_SEQ: AtomicU64 = AtomicU64::new(1);

fn next_req() -> u64 {
    NEXT_REQ.fetch_add(1, Ordering::Relaxed)
}

fn next_seq() -> u64 {
    NEXT_SEQ.fetch_add(1, Ordering::Relaxed)
}

fn dm_cfg(slow_vel: Option<f32>) -> ArmConfig {
    let mut cfg = ArmConfig {
        lease_timeout_ms: 30_000,
        ..ArmConfig::rebot_dm()
    };
    if let Some(v) = slow_vel {
        cfg.servo_max_velocity = Some(vec![Some(v); cfg.dof]);
    }
    cfg
}

fn so101_cfg() -> ArmConfig {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    let mut cfg = ArmConfig::from_profile_file(path).expect("load profiles/so_arm101.json");
    cfg.lease_timeout_ms = 30_000;
    cfg
}

struct PauseGuard(String);
impl Drop for PauseGuard {
    fn drop(&mut self) {
        set_test_ws_worker_before_lock_paused(&self.0, false);
    }
}

/// RAII guard holding `StateHub::reader_guard()` on a helper OS thread with a bounded
/// auto-release cap so blocking `hub.latest()` calls on a Tokio worker cannot hang the runner.
struct HubPauseGuard {
    rel_tx: Option<mpsc::SyncSender<()>>,
    jh: Option<thread::JoinHandle<()>>,
    held: Arc<AtomicBool>,
    sampling: Arc<AtomicBool>,
    peak_waiters: Arc<AtomicUsize>,
}

impl HubPauseGuard {
    fn pause_with_cap(sup: &Arc<ArmSupervisor>, max_hold: Duration) -> Self {
        let (held_tx, held_rx) = mpsc::sync_channel::<()>(1);
        let (rel_tx, rel_rx) = mpsc::sync_channel::<()>(1);
        let hub = sup.hub().clone();
        let held = Arc::new(AtomicBool::new(false));
        let sampling = Arc::new(AtomicBool::new(false));
        let peak_waiters = Arc::new(AtomicUsize::new(0));

        let held_c = Arc::clone(&held);
        let sampling_c = Arc::clone(&sampling);
        let peak_c = Arc::clone(&peak_waiters);
        let jh = thread::spawn(move || {
            let guard = hub.reader_guard();
            held_c.store(true, Ordering::Release);
            let _ = held_tx.send(());
            let deadline = Instant::now() + max_hold;
            while Instant::now() < deadline {
                if sampling_c.load(Ordering::Acquire) {
                    let w = hub.latest_waiters();
                    peak_c.fetch_max(w, Ordering::AcqRel);
                }
                match rel_rx.recv_timeout(Duration::from_millis(2)) {
                    Ok(()) | Err(mpsc::RecvTimeoutError::Disconnected) => break,
                    Err(mpsc::RecvTimeoutError::Timeout) => {}
                }
            }
            if sampling_c.load(Ordering::Acquire) {
                let w = hub.latest_waiters();
                peak_c.fetch_max(w, Ordering::AcqRel);
            }
            held_c.store(false, Ordering::Release);
            drop(guard);
        });
        held_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("acquire hub reader_guard");
        Self {
            rel_tx: Some(rel_tx),
            jh: Some(jh),
            held,
            sampling,
            peak_waiters,
        }
    }

    fn is_held(&self) -> bool {
        self.held.load(Ordering::Acquire)
    }

    fn start_sampling(&self, baseline: usize) {
        self.peak_waiters.store(baseline, Ordering::Release);
        self.sampling.store(true, Ordering::Release);
    }

    fn peak_waiters(&self) -> usize {
        self.peak_waiters.load(Ordering::Acquire)
    }
}

impl Drop for HubPauseGuard {
    fn drop(&mut self) {
        if let Some(tx) = self.rel_tx.take() {
            let _ = tx.send(());
        }
        if let Some(jh) = self.jh.take() {
            let _ = jh.join();
        }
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
    async fn start(cfg: ArmConfig, hooks: PersistTestHooks) -> Self {
        Self::start_with_motion_timeout(cfg, hooks, None).await
    }

    async fn start_with_motion_timeout(
        cfg: ArmConfig,
        hooks: PersistTestHooks,
        motion_frame_timeout: Option<Duration>,
    ) -> Self {
        let sup = Arc::new(ArmSupervisor::new(cfg));
        if let Some(timeout) = motion_frame_timeout {
            sup.inner().write().await.motion_frame_timeout = timeout;
        }
        let handle = sup
            .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(10)), hooks)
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

    async fn default_dm() -> Self {
        Self::start(dm_cfg(None), PersistTestHooks::default()).await
    }

    fn latest(&self) -> Arc<Snapshot> {
        self.sup.hub().latest().expect("executor snapshot")
    }

    fn build_jog(&self, q: &[f32], armed: u64, jog_seq: u32, stop_gen: u64) -> Value {
        json!({
            "type": "servo",
            "generation": self.gen,
            "epoch_id": self.latest().obs.epoch_id,
            "sequence_id": next_seq(),
            "model_rev": self.model_rev,
            "jog": { "armed": armed, "stop_generation": stop_gen, "seq": jog_seq },
            "positions": q,
        })
    }

    async fn send_jog(&mut self, q: &[f32], armed: u64, jog_seq: u32, stop_gen: u64) {
        let msg = self.build_jog(q, armed, jog_seq, stop_gen);
        send(&mut self.ws, msg).await;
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

/// Minimal scheduled Feetech driver matching `test_jog_fence_r3.rs`.
struct MockFeetechTxDriver {
    q: Arc<Mutex<Vec<f32>>>,
    sent_mask: Arc<AtomicU64>,
}

impl BoundedTxExt for MockFeetechTxDriver {
    fn last_target_tx_sent_mask(&self) -> u64 {
        self.sent_mask.load(Ordering::Acquire)
    }
}

impl RtDriverExt for MockFeetechTxDriver {
    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::SerialTransaction,
            max_tx_per_release: 16,
            max_rx_per_release: 16,
            worst_unit_time: Duration::from_micros(500),
            axis_watchdog: None,
            stall_limit: Duration::from_millis(50),
            evidence_reads_required: 1,
            exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }
    fn begin_release(&mut self, _io: ReleaseIo) {}
    fn supports_feetech_release_schedule(&self) -> bool {
        true
    }
    fn end_release(&mut self) -> ReleaseIoUsed {
        ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: true,
        }
    }
    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let n = self.q.lock().unwrap().len().min(out.len());
        out[..n].fill(TorqueEvidence::UNKNOWN);
        n
    }
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let mask = (1u64 << hold.len()) - 1;
        Ok(StopOutput::Sent { mask })
    }
}

impl ArmDriver for MockFeetechTxDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            temperature_feedback: true,
            load_feedback: false,
            torque_feedback: false,
            velocity_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
        }
    }
    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> {
        Some(self)
    }
    fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> {
        Some(self)
    }
    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }
    fn enable_state(&self) -> EnableState {
        EnableState::Enabled
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }
    fn is_enabled(&self) -> bool {
        true
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::ZERO); self.q.lock().unwrap().len()]
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(Instant::now()); self.q.lock().unwrap().len()]
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self
            .q
            .lock()
            .unwrap()
            .iter()
            .map(|&position| JointState {
                position,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mask = self.sent_mask.load(Ordering::Acquire);
        let mut q = self.q.lock().unwrap();
        for (i, t) in targets.iter().enumerate() {
            if i < q.len() && (mask & (1u64 << i)) != 0 {
                q[i] = t.position;
            }
        }
        Ok(())
    }
    fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> {
        Ok(())
    }
}

/// Test 1 — Spec F §C:
/// When `SupervisorInner` is in legacy mode (`rt_executor_owned == false`) with a stale
/// `StopRequests` still attached at `applied() == 3`, calling `advance_stop_generation()`
/// MUST advance the observed `stop_generation` to `4` AND advance `jog_gen` with cause `"STOPPED"`.
#[test]
fn legacy_stop_with_stale_stop_requests_advances_jog_key() {
    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
    assert_eq!(inner.advance_stop_generation(), 1);
    assert_eq!(inner.advance_stop_generation(), 2);
    assert_eq!(inner.advance_stop_generation(), 3);

    inner.attach_stop_requests(StopRequests::new_at(3));
    assert!(!inner.rt_executor_owned);

    let obs0 = inner.current_observation();
    assert_eq!(obs0.stop_generation, 3);
    let jog_gen0 = obs0.jog_gen;

    let next = inner.advance_stop_generation();
    assert_eq!(next, 4);

    let obs1 = inner.current_observation();
    assert_eq!(
        obs1.stop_generation, 4,
        "legacy observation stop_generation must reflect stop_gen == 4, not stale stop_requests.applied() == 3"
    );
    assert!(
        obs1.jog_gen > jog_gen0,
        "legacy stop must advance jog_gen (was {jog_gen0}, stayed at {})",
        obs1.jog_gen
    );
    assert_eq!(
        obs1.jog_cause.code.as_str(),
        "STOPPED",
        "jog_cause must be STOPPED"
    );
    assert_eq!(
        obs1.jog_cause.gen, obs1.jog_gen,
        "jog_cause.gen must match bumped jog_gen"
    );
}

/// Test 2 — Spec F §C + Spec C §C:
/// Full RT -> legacy -> RT handover on B601-DM:
/// - RT stop advances stop generation 0 -> 1.
/// - Handback RT -> legacy, then legacy Stop with no retained target advances `obs.stop_generation`
///   to 2 (`== sup.current_stop_gen()`) AND advances `obs.jog_gen` with `"STOPPED"`.
/// - Re-entering RT preserves `obs.stop_generation == 2`, advances `obs.jog_gen` on handover,
///   and admits a fresh jog frame (`seq: 1`) producing `obs.jog_echo.driven_seq == 1`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_to_legacy_to_rt_stop_handover_survives_and_admits_fresh_jog() {
    let sup = Arc::new(ArmSupervisor::new(dm_cfg(None)));
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr: SocketAddr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    // 1. Start RT executor #1 (legacy -> RT).
    let h1 = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start RT executor #1");
    let s_rt1 = wait_snap(&sup, Duration::from_secs(2), |s| s.obs.model_rev.is_some()).await;
    assert_eq!(s_rt1.obs.stop_generation, 0);
    assert_eq!(s_rt1.obs.stop_generation, sup.current_stop_gen());

    // 2. Issue an RT stop (0 -> 1) via WS.
    let (mut ws1, gen1) = controller(addr).await;
    let s_leased1 = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == gen1
    })
    .await;
    let ack = rpc(
        &mut ws1,
        gen1,
        s_leased1.obs.epoch_id,
        "/api/v1/motion/stop",
        json!({}),
    )
    .await;
    assert_eq!(ack["type"], "command_ack", "RT stop failed: {ack}");
    assert_eq!(ack["stop_generation"].as_u64(), Some(1), "{ack}");

    let s_rt_stopped = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation == 1
    })
    .await;
    assert_eq!(s_rt_stopped.obs.stop_generation, 1);
    assert_eq!(s_rt_stopped.obs.stop_generation, sup.current_stop_gen());
    drop(ws1);

    // 3. Hand back RT -> legacy (untorqued, idle).
    sup.handback_to_legacy(Duration::from_secs(3))
        .await
        .expect("handback_to_legacy");
    drop(h1);

    // 4. Issue a legacy Stop with no retained target.
    let (sg_leg_before, jg_leg_before) = {
        let inner = sup.inner().read().await;
        assert!(inner.servo_target.is_none());
        let obs = inner.current_observation();
        (obs.stop_generation, obs.jog_gen)
    };
    assert_eq!(sg_leg_before, 1);
    {
        let mut inner = sup.inner().write().await;
        assert!(
            inner.authorized_stop(),
            "legacy authorized_stop must apply with no watchdog park"
        );
    }

    let obs_leg_after = sup.inner().read().await.current_observation();
    assert_eq!(
        obs_leg_after.stop_generation, 2,
        "legacy Stop after handback must advance obs.stop_generation to 2 (sup.current_stop_gen()={})",
        sup.current_stop_gen()
    );
    assert_eq!(obs_leg_after.stop_generation, sup.current_stop_gen());
    assert!(
        obs_leg_after.jog_gen > jg_leg_before,
        "legacy Stop after handback must advance jog_gen (was {jg_leg_before}, got {})",
        obs_leg_after.jog_gen
    );
    assert_eq!(
        obs_leg_after.jog_cause.code.as_str(),
        "STOPPED",
        "legacy Stop must record jog_cause == STOPPED"
    );

    // 5. Re-enter RT executor (legacy -> RT).
    let h2 = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start RT executor #2");
    let s_rt2 = wait_snap(&sup, Duration::from_secs(2), |s| s.obs.model_rev.is_some()).await;
    assert_eq!(
        s_rt2.obs.stop_generation, 2,
        "stop_generation watermark == 2 must survive RT re-entry"
    );
    assert_eq!(s_rt2.obs.stop_generation, sup.current_stop_gen());
    assert!(
        s_rt2.obs.jog_gen > obs_leg_after.jog_gen,
        "legacy -> RT re-entry handover must advance jog_gen (was {}, got {})",
        obs_leg_after.jog_gen,
        s_rt2.obs.jog_gen
    );

    // 6. Acquire lease, enable torque, send a fresh jog frame with observed jog_gen & stop_generation == 2.
    let (mut ws2, gen2) = controller(addr).await;
    let s_leased2 = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == gen2
    })
    .await;
    let ack_t = rpc(
        &mut ws2,
        gen2,
        s_leased2.obs.epoch_id,
        "/api/v1/torque",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(ack_t["type"], "command_ack", "torque enable failed: {ack_t}");

    let s_ready = wait_snap(&sup, Duration::from_secs(3), |s| {
        s.obs.is_torqued && s.obs.model_rev.is_some()
    })
    .await;
    assert_eq!(s_ready.obs.stop_generation, 2);
    let armed = s_ready.obs.jog_gen;
    let model_rev = s_ready.obs.model_rev.unwrap().as_str().to_string();
    let mut q = s_ready.obs.commanded_positions.clone();
    q[0] += 0.04;

    send(
        &mut ws2,
        json!({
            "type": "servo",
            "generation": gen2,
            "epoch_id": s_ready.obs.epoch_id,
            "sequence_id": next_seq(),
            "model_rev": model_rev,
            "jog": { "armed": armed, "stop_generation": 2, "seq": 1 },
            "positions": q,
        }),
    )
    .await;

    let s_echo = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == gen2 && e.armed == armed && e.driven_seq == 1)
    })
    .await;
    assert_eq!(s_echo.obs.stop_generation, 2);
    assert_eq!(s_echo.obs.jog_gen, armed);

    tokio::task::spawn_blocking(move || h2.stop_and_join())
        .await
        .unwrap();
}

/// Test 3 — Spec F §B + Spec C §B:
/// Handling `BACKLOG_FULL` for a jog-tagged frame on the WS reader MUST NOT wait on `StateHub::latest()`:
/// - Sub-case A (`release_delay_once` keeps `armd-dispatch` idle): while `StateHub::reader_guard()`
///   is held and the ordinary queue is full, sending a jog-tagged frame followed immediately by an
///   urgent `auth` frame replies to BOTH within 100 ms while the hub mutex is still held, adds 0
///   waiters on `hub.latest_waiters()`, and after releasing the mutex + 1 RT tick advances `jog_gen`
///   with `jog_cause.code == "BACKLOG_FULL"`.
/// - Sub-case B (live 10 ms RT executor): while `StateHub::reader_guard()` is held and the ordinary
///   queue is full, sending a jog-tagged frame followed immediately by an urgent `estop` applies
///   E-stop (`epoch_sync` + `estop_epoch` bumped) within 100 ms while the hub mutex is still held,
///   adding 0 waiters on `hub.latest_waiters()`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn backlog_abort_does_not_wait_for_hub() {
    // --- Sub-case A: RT delayed pre-publish, urgent auth behind BACKLOG_FULL jog frame ---
    {
        let delay = Arc::new(Mutex::new(None));
        let mut rig = WsJogRig::start(
            dm_cfg(None),
            PersistTestHooks {
                release_delay_once: Some(Arc::clone(&delay)),
                ..Default::default()
            },
        )
        .await;
        let s0 = rig.latest();
        let (armed, sg0, ep0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.epoch_id);
        let q1 = rig.pose_offset(0.05);

        // Park ordinary worker and saturate the 64-slot ordinary queue.
        let (worker_guard, _blocker_req) =
            park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep0).await;
        for _ in 0..64 {
            send(
                &mut rig.ws,
                json!({
                    "type": "command",
                    "request_id": next_req(),
                    "generation": rig.gen,
                    "epoch_id": ep0,
                    "path": "/api/v1/safety/clear_fault",
                    "body": {}
                }),
            )
            .await;
        }

        // Delay the next RT release body for 150 ms (< 250 ms RELEASE_FLOOR so writer_monitor
        // does not trip E-Stop) before publication so armd-dispatch stays asleep.
        *delay.lock().unwrap() = Some(Duration::from_millis(150));
        wait_until(Duration::from_secs(1), || delay.lock().unwrap().is_none()).await;
        tokio::time::sleep(Duration::from_millis(10)).await;

        // Hold StateHub::state mutex (250 ms safety cap prevents Tokio reactor deadlock from hanging).
        let hub_guard = HubPauseGuard::pause_with_cap(&rig.sup, Duration::from_millis(250));
        // Let background `armd-persist` park on `hub.latest()` so baseline waiters stabilize.
        wait_until(Duration::from_millis(100), || {
            rig.sup.hub().latest_waiters() >= 1
        })
        .await;
        let baseline_waiters = rig.sup.hub().latest_waiters();
        assert_eq!(
            baseline_waiters, 1,
            "expected only armd-persist (1 waiter) while armd-dispatch is idle, got {baseline_waiters}"
        );
        hub_guard.start_sampling(baseline_waiters);

        let overflow_jog = json!({
            "type": "servo",
            "generation": rig.gen,
            "client_id": "test_controller",
            "epoch_id": ep0,
            "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed, "stop_generation": sg0, "seq": 1 },
            "positions": q1,
        });
        let urgent_auth = json!({"type": "auth", "seq": 77});

        let t0 = Instant::now();
        send_pair(&mut rig.ws, overflow_jog, urgent_auth).await;

        let mut saw_bf = None;
        let mut saw_auth = None;
        let deadline = t0 + Duration::from_millis(100);
        while (saw_bf.is_none() || saw_auth.is_none()) && Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            let Some(msg) =
                next_reply_within(&mut rig.ws, &["servo_reject", "auth_ack"], rem).await
            else {
                break;
            };
            match msg["type"].as_str() {
                Some("servo_reject") => saw_bf = Some(msg),
                Some("auth_ack") if msg["seq"] == 77 => saw_auth = Some(msg),
                _ => {}
            }
        }
        let elapsed = t0.elapsed();
        let still_held = hub_guard.is_held();
        let peak_waiters = hub_guard.peak_waiters();
        let added_waiters = peak_waiters.saturating_sub(baseline_waiters);
        assert_eq!(
            added_waiters, 0,
            "WS reader must NOT block on StateHub::latest() during BACKLOG_FULL abort (baseline={baseline_waiters}, peak={peak_waiters}, elapsed={elapsed:?}, still_held={still_held})"
        );
        assert!(
            still_held && elapsed <= Duration::from_millis(100),
            "BACKLOG_FULL + urgent auth must complete within 100 ms while StateHub mutex is held (elapsed={elapsed:?}, still_held={still_held})"
        );
        let bf = saw_bf
            .expect("BACKLOG_FULL servo_reject must arrive within 100 ms while hub mutex is held");
        assert_eq!(
            (bf["code"].as_str(), bf["reason"].as_str()),
            (Some("BACKLOG_FULL"), Some("backlog_full")),
            "{bf}"
        );
        assert_eq!(bf["jog"], json!({"armed": armed, "seq": 1}), "{bf}");
        assert!(
            saw_auth.is_some(),
            "urgent auth frame behind BACKLOG_FULL jog frame must reply within 100 ms while hub mutex is held"
        );

        // Release StateHub mutex and allow the next RT tick: jog_gen must advance with BACKLOG_FULL.
        drop(hub_guard);
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
            s.obs.jog_gen > armed && s.obs.jog_cause.code.as_str() == "BACKLOG_FULL"
        })
        .await;
        assert_eq!(post.obs.jog_gen, armed + 1);
        assert_eq!(post.obs.jog_cause.code.as_str(), "BACKLOG_FULL");

        drop(worker_guard);
        rig.shutdown().await;
    }

    // --- Sub-case B: Live RT executor, urgent E-stop applied within 100 ms while hub mutex held ---
    {
        let mut rig = WsJogRig::default_dm().await;
        let s0 = rig.latest();
        let (armed, sg0, ep0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.epoch_id);
        let q1 = rig.pose_offset(0.05);
        rig.send_jog(&q1, armed, 1, sg0).await;
        wait_snap(&rig.sup, Duration::from_secs(2), |s| {
            s.obs
                .jog_echo
                .is_some_and(|e| e.armed == armed && e.driven_seq == 1)
        })
        .await;

        let (worker_guard, _blocker_req) =
            park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep0).await;
        for _ in 0..64 {
            send(
                &mut rig.ws,
                json!({
                    "type": "command",
                    "request_id": next_req(),
                    "generation": rig.gen,
                    "epoch_id": ep0,
                    "path": "/api/v1/safety/clear_fault",
                    "body": {}
                }),
            )
            .await;
        }

        let hub_guard = HubPauseGuard::pause_with_cap(&rig.sup, Duration::from_millis(250));
        // Let background `armd-persist` + `armd-dispatch` settle on `hub.latest()`.
        wait_until(Duration::from_millis(100), || {
            rig.sup.hub().latest_waiters() >= 2
        })
        .await;
        let baseline_waiters = rig.sup.hub().latest_waiters();
        assert_eq!(
            baseline_waiters, 2,
            "expected only armd-persist + armd-dispatch (2 waiters) before sending, got {baseline_waiters}"
        );
        hub_guard.start_sampling(baseline_waiters);

        let q2 = {
            let mut q = q1.clone();
            q[0] += 0.02;
            q
        };
        let overflow_jog = json!({
            "type": "servo",
            "generation": rig.gen,
            "client_id": "test_controller",
            "epoch_id": ep0,
            "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed, "stop_generation": sg0, "seq": 2 },
            "positions": q2,
        });
        let estop_msg = json!({"type": "estop", "request_id": next_req()});

        let t0 = Instant::now();
        send_pair(&mut rig.ws, overflow_jog, estop_msg).await;

        let mut saw_estop_sync = None;
        let mut saw_bf = None;
        let deadline = t0 + Duration::from_millis(100);
        while (saw_estop_sync.is_none() || saw_bf.is_none()) && Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            let Some(msg) =
                next_reply_within(&mut rig.ws, &["epoch_sync", "servo_reject"], rem).await
            else {
                break;
            };
            match msg["type"].as_str() {
                Some("epoch_sync") if msg["safety_state"] == "EStop" => {
                    saw_estop_sync = Some(msg);
                }
                Some("servo_reject") => saw_bf = Some(msg),
                _ => {}
            }
        }

        let elapsed = t0.elapsed();
        let still_held = hub_guard.is_held();
        let peak_waiters = hub_guard.peak_waiters();
        let added_waiters = peak_waiters.saturating_sub(baseline_waiters);
        let estop_epoch_now = rig.sup.estop_epoch();
        assert_eq!(
            added_waiters, 0,
            "WS reader must not add a StateHub::latest() waiter (baseline={baseline_waiters}, peak={peak_waiters}, elapsed={elapsed:?}, still_held={still_held})"
        );
        assert!(
            still_held && elapsed <= Duration::from_millis(100) && saw_estop_sync.is_some() && estop_epoch_now > ep0,
            "urgent E-stop after BACKLOG_FULL jog frame must apply within 100 ms while StateHub mutex is held (epoch {ep0} -> {estop_epoch_now}, elapsed={elapsed:?}, still_held={still_held})"
        );
        let bf = saw_bf.expect(
            "BACKLOG_FULL servo_reject must arrive within 100 ms while StateHub mutex is held",
        );
        assert_eq!(
            (bf["code"].as_str(), bf["reason"].as_str()),
            (Some("BACKLOG_FULL"), Some("backlog_full")),
            "overflow frame must fail with BACKLOG_FULL: {bf}"
        );
        assert_eq!(
            bf["jog"],
            json!({"armed": armed, "seq": 2}),
            "BACKLOG_FULL servo_reject must echo overflow JogReplyTag: {bf}"
        );

        drop(hub_guard);
        drop(worker_guard);
        rig.shutdown().await;
    }
}

/// Test 4 — Spec F §B + Spec C §B:
/// On the lease holder's own WS socket during an active jog gesture:
/// - Sub-case A: full ordinary queue + `/api/v1/safety/clear_fault` carrying current `jog.armed`
///   and WRONG `generation: g + 1` -> tagged reply, gesture survives (`jog_gen` unchanged).
/// - Sub-case B: worker servo frames carrying current `jog.armed` with WRONG `generation: g + 1`
///   or WRONG `client_id: "other"` -> tagged `lease_lost` replies, gesture survives (`jog_gen` unchanged).
/// - Sub-case C (control): malformed jog frame (`seq: 0`) with the RIGHT `generation: g` and
///   `client_id` -> reply tagged `{"armed": armed, "seq": null}` AND `jog_gen` DOES advance.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn wrong_generation_frame_does_not_abort() {
    // Give the active jog gesture a 5 s inactivity window so draining the 65 clear_fault frames
    // (~650 ms) in Sub-case A does not expire the gesture via normal MOTION_TIMEOUT.
    let mut rig = WsJogRig::start_with_motion_timeout(
        dm_cfg(None),
        PersistTestHooks::default(),
        Some(Duration::from_secs(5)),
    )
    .await;
    let s0 = rig.latest();
    let (armed, sg0, ep0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.epoch_id);
    let q1 = rig.pose_offset(0.06);

    rig.send_jog(&q1, armed, 1, sg0).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.armed == armed && e.driven_seq == 1)
    })
    .await;
    assert_eq!(rig.latest().obs.jog_gen, armed);

    // --- Sub-case A: Full ordinary queue + wrong-gen clear_fault tagged with current jog ---
    {
        let (worker_guard, blocker_req) =
            park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep0).await;
        let mut filler_reqs = Vec::with_capacity(64);
        for _ in 0..64 {
            let req = next_req();
            filler_reqs.push(req);
            send(
                &mut rig.ws,
                json!({
                    "type": "command",
                    "request_id": req,
                    "generation": rig.gen,
                    "epoch_id": ep0,
                    "path": "/api/v1/safety/clear_fault",
                    "body": {}
                }),
            )
            .await;
        }

        let bad_req = next_req();
        let rej = ws_reply(
            &mut rig.ws,
            json!({
                "type": "command",
                "request_id": bad_req,
                "generation": rig.gen + 1,
                "epoch_id": ep0,
                "path": "/api/v1/safety/clear_fault",
                "body": {},
                "jog": { "armed": armed, "seq": 2 }
            }),
            &["command_reject"],
        )
        .await;
        assert_eq!(rej["request_id"], bad_req, "{rej}");
        assert_eq!(rej["code"].as_str(), Some("BACKLOG_FULL"), "{rej}");
        assert_eq!(rej["jog"], json!({"armed": armed, "seq": 2}), "{rej}");

        drop(worker_guard);
        let last_filler = *filler_reqs.last().unwrap();
        let (mut saw_blocker, mut saw_last) = (false, false);
        let dl = Instant::now() + Duration::from_secs(5);
        while (!saw_blocker || !saw_last) && Instant::now() < dl {
            let ack = next_of(&mut rig.ws, &["command_ack"]).await;
            if ack["request_id"] == blocker_req {
                saw_blocker = true;
            }
            if ack["request_id"] == last_filler {
                saw_last = true;
            }
        }
        assert!(saw_blocker && saw_last, "ordinary queue must drain cleanly");

        let seq_after = rig.latest().meta.seq;
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.meta.seq >= seq_after + 2).await;
        assert_eq!(
            post.obs.jog_gen,
            armed,
            "Sub-case A: wrong-generation BACKLOG_FULL command from holder socket must NOT abort active jog gesture"
        );
    }

    // --- Sub-case B: Worker servo frame with wrong generation or wrong client_id ---
    {
        let q_b1 = rig.pose_offset(0.08);
        let rej_gen = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo",
                "generation": rig.gen + 1,
                "epoch_id": ep0,
                "sequence_id": next_seq(),
                "model_rev": rig.model_rev,
                "jog": { "armed": armed, "stop_generation": sg0, "seq": 3 },
                "positions": q_b1,
            }),
            &["lease_lost", "servo_reject"],
        )
        .await;
        assert_eq!(rej_gen["jog"], json!({"armed": armed, "seq": 3}), "{rej_gen}");

        let seq_after = rig.latest().meta.seq;
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.meta.seq >= seq_after + 2).await;
        assert_eq!(
            post.obs.jog_gen,
            armed,
            "Sub-case B1: servo frame with wrong generation from holder socket must NOT abort active jog gesture"
        );

        let rej_cid = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo",
                "generation": rig.gen,
                "client_id": "other",
                "epoch_id": ep0,
                "sequence_id": next_seq(),
                "model_rev": rig.model_rev,
                "jog": { "armed": armed, "stop_generation": sg0, "seq": 4 },
                "positions": q_b1,
            }),
            &["lease_lost", "servo_reject"],
        )
        .await;
        assert_eq!(rej_cid["jog"], json!({"armed": armed, "seq": 4}), "{rej_cid}");

        let seq_after = rig.latest().meta.seq;
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.meta.seq >= seq_after + 2).await;
        assert_eq!(
            post.obs.jog_gen,
            armed,
            "Sub-case B2: servo frame with wrong client_id from holder socket must NOT abort active jog gesture"
        );
    }

    // --- Sub-case C (control): Correct lease + malformed jog (seq: 0) DOES abort ---
    {
        let q_c = rig.pose_offset(0.08);
        let rej_ctrl = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo",
                "generation": rig.gen,
                "client_id": "test_controller",
                "epoch_id": ep0,
                "sequence_id": next_seq(),
                "model_rev": rig.model_rev,
                "jog": { "armed": armed, "stop_generation": sg0, "seq": 0 },
                "positions": q_c,
            }),
            &["servo_reject"],
        )
        .await;
        assert_eq!(
            rej_ctrl["jog"],
            json!({"armed": armed, "seq": Value::Null}),
            "{rej_ctrl}"
        );

        let aborted = wait_snap(&rig.sup, Duration::from_secs(2), |s| s.obs.jog_gen > armed).await;
        assert_eq!(
            aborted.obs.jog_gen,
            armed + 1,
            "Sub-case C: refused jog frame with valid lease must advance jog_gen by 1"
        );
        assert_eq!(
            aborted.obs.jog_cause.code.as_str(),
            "INGRESS_REFUSED",
            "Sub-case C: control abort cause must be INGRESS_REFUSED"
        );
    }

    rig.shutdown().await;
}

/// Test 5 — Spec F §A:
/// Feetech profiles (`profiles/so_arm101.json`, `config.feetech.is_some()`) refuse WASM jog:
/// - `kin_model().capability(true)` reports `available == false`, `reason == Some("feetech_unsupported")`,
///   and `model_rev == None`.
/// - Jog-tagged WS servo frame receives a tagged `servo_reject` with `code == "JOG_UNSUPPORTED"`.
/// - RT `consume_target_frame` refuses jog-tagged frames with `JOG_UNSUPPORTED`, and stepping four
///   scheduled Feetech slots (even/odd/even/odd) leaves `commanded_positions` unchanged and
///   `obs.jog_echo == None`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_profile_refuses_jog() {
    let cfg = so101_cfg();
    assert!(cfg.feetech.is_some(), "so_arm101.json must have feetech config");

    // --- Part 1: Live RT executor + WS on profiles/so_arm101.json ---
    {
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
            .await
            .expect("start RT executor on so_arm101");
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let router = create_router(sup.clone(), OperatorAuth::disabled());
        tokio::spawn(async move {
            axum::serve(listener, router).await.unwrap();
        });

        // Wait briefly for kin_model worker / capability state to settle.
        let dl = Instant::now() + Duration::from_millis(500);
        while Instant::now() < dl {
            let cap = sup.hub().kin_model().capability(true);
            if cap.reason.as_deref() == Some("feetech_unsupported")
                || sup
                    .hub()
                    .latest()
                    .is_some_and(|s| s.obs.model_rev.is_some())
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        let cap = sup.hub().kin_model().capability(true);
        assert!(
            !cap.available
                && cap.reason.as_deref() == Some("feetech_unsupported")
                && cap.model_rev.is_none(),
            "Feetech profile capability must be unavailable with reason feetech_unsupported and model_rev None, got {cap:?}"
        );

        let (mut ws, gen) = controller(addr).await;
        let s_leased = wait_snap(&sup, Duration::from_secs(2), |s| {
            s.owner.lease_generation == gen
        })
        .await;
        let ack = rpc(
            &mut ws,
            gen,
            s_leased.obs.epoch_id,
            "/api/v1/torque",
            json!({"enable": true}),
        )
        .await;
        assert_eq!(ack["type"], "command_ack", "torque enable failed: {ack}");

        let s_ready = wait_snap(&sup, Duration::from_secs(3), |s| s.obs.is_torqued).await;
        assert!(s_ready.obs.model_rev.is_none());
        let armed = s_ready.obs.jog_gen;
        let sg = s_ready.obs.stop_generation;
        let mut q = s_ready.obs.commanded_positions.clone();
        q[0] += 0.05;

        send(
            &mut ws,
            json!({
                "type": "servo",
                "generation": gen,
                "client_id": "test_controller",
                "epoch_id": s_ready.obs.epoch_id,
                "sequence_id": next_seq(),
                "model_rev": "0000000000000001",
                "jog": { "armed": armed, "stop_generation": sg, "seq": 1 },
                "positions": q,
            }),
        )
        .await;
        let rej = next_reply_within(&mut ws, &["servo_reject"], Duration::from_millis(500))
            .await
            .expect("Feetech WS jog frame must receive servo_reject");
        assert_eq!(rej["code"].as_str(), Some("JOG_UNSUPPORTED"), "{rej}");
        assert_eq!(rej["jog"], json!({"armed": armed, "seq": 1}), "{rej}");

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // --- Part 2: RT scheduled Feetech fixture (even/odd/even/odd slots) ---
    {
        let dof = cfg.dof;
        let all_mask = (1u64 << dof) - 1;
        let q_state = Arc::new(Mutex::new(vec![0.0f32; dof]));
        let sent_mask = Arc::new(AtomicU64::new(all_mask));
        let drv = MockFeetechTxDriver {
            q: Arc::clone(&q_state),
            sent_mask: Arc::clone(&sent_mask),
        };

        let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        core.rt_executor_owned = true;
        core.lease_enabled = false;
        core.tick(0.02);
        let raw_drv = core
            .driver
            .take()
            .unwrap()
            .into_driver_recover_for_safe_hold();
        core.driver = Some(DriverSlot::exclusive(raw_drv));
        core.is_torqued = true;
        core.torque_intent = TorqueIntent::On;
        core.safety.set_torque(true).unwrap();
        core.commanded_positions.fill(0.0);
        core.measured_positions.fill(0.0);
        core.target_positions.fill(0.0);
        core.prewarm_rt_buffers();
        core.prewarm_observation_slots();
        core.bump_motion_config_revision();
        core.core.authorize_stream(TargetAuthority {
            stream: Some(servo_stream(0)),
            ..TargetAuthority::default()
        });

        let cap = core.core.hub().kin_model().capability(true);
        assert!(
            !cap.available
                && cap.reason.as_deref() == Some("feetech_unsupported")
                && cap.model_rev.is_none(),
            "RT fixture Feetech capability must report feetech_unsupported, got {cap:?}"
        );
        assert_eq!(core.core.hub().kin_model().active_kin_hash(), 0);

        let tick_slot = |c: &mut SupervisorInner, index: u64| {
            let now = Instant::now();
            let sched = ReleaseSchedule {
                index,
                scheduled_at: now,
                cutoff: now + Duration::from_millis(18),
            };
            c.testing_tick_feetech_release(sched, &mut Instant::now);
        };

        // Idle even slot 0 initializes the Feetech baseline.
        tick_slot(&mut core, 0);
        let obs0 = core.current_observation();
        let cmd0 = obs0.commanded_positions.clone();
        let armed = obs0.jog_gen;
        assert!(obs0.jog_echo.is_none());

        // Attempt to consume a jog-tagged frame on RT: MUST be refused with JOG_UNSUPPORTED.
        let now = Instant::now();
        let mut q = [0.0f32; MAX_DOF];
        q[0] = 0.05;
        let frame = TargetFrame {
            arm: ArmId::LOCAL,
            boot: BOOT,
            stream: servo_stream(0),
            seq: 1,
            authority: Authority {
                lease_generation: 0,
                epoch: core.safety.epoch_id(),
                stop_generation: 0,
                config_revision: core.workspace_revision,
                parent_generation: 0,
            },
            policy_generation: 0,
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline: now + Duration::from_secs(1),
            dof: dof as u8,
            q,
            replaceable: true,
            kin_hash: core.core.hub().kin_model().active_kin_hash(),
            jog_armed: armed,
            jog_seq: 1,
        };
        let ctx = CommitCtx {
            arm: ArmId::LOCAL,
            boot: BOOT,
            now,
            stop_generation: 0,
        };
        let err = core
            .consume_target_frame(&frame, &ctx)
            .expect_err("RT consume_target_frame must refuse jog frame on Feetech profile");
        assert_eq!(err.code, "JOG_UNSUPPORTED");

        // Step four scheduled Feetech slots (even, odd, even, odd): commanded_positions unchanged, jog_echo None.
        for slot_idx in [2u64, 3, 4, 5] {
            tick_slot(&mut core, slot_idx);
            let obs = core.current_observation();
            assert_eq!(
                obs.commanded_positions, cmd0,
                "slot {slot_idx}: commanded_positions must stay unchanged"
            );
            assert!(
                obs.jog_echo.is_none(),
                "slot {slot_idx}: jog_echo must stay None"
            );
        }
    }
}
