//! Red-first regression suite for the B1 r3 `jog_gen` gesture-fence redesign
//! (Spec F §1–§5, §7 / Spec C §1–§5).
//!
//! Uses only public/stable supervisor, RT-fixture, observation, and WebSocket APIs
//! (no `JogCauseCode` or packed `JogFence` mutation methods) so the file compiles on
//! `94e26905` and stays compatible across the r3 redesign.

#[path = "common/mod.rs"]
mod common;

use std::net::SocketAddr;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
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
use armd::model::{ArmConfig, ArmObservation, JointState};
use armd::power::predict_static_holding_current_a;
use armd::rt_core::broker::{Authority, BootId, Broker, Capacities};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::ids::ArmId;
use armd::rt_core::jog_fence::OffRtAbortClass;
use armd::rt_core::mailbox::{PolicyValidityBounds, Submitted, TargetAuthority, TargetFrame, MAX_DOF};
use armd::rt_core::ops::{CommitCtx, PlanSlot, ReleaseFixture};
use armd::rt_core::publish::Snapshot;
use armd::rt_core::requests::lease::ConnectionHandle;
use armd::rt_core::urgent::StopRequests;
use armd::supervisor::targets::{servo_stream, ServoStream, TargetPort};
use armd::supervisor::WatchdogPark;
use armd::supervisor_lock::DriverSlot;
use armd::{create_router, ArmSupervisor, OperatorAuth, SupervisorInner, TorqueIntent};
use common::{controller, next_of, rpc, send, ws_reply, TestSocket};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;

const CONN: &str = "connection:1";
const BOOT: BootId = BootId(0xB103);
const INSPECT: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];

static NEXT_REQ: AtomicU64 = AtomicU64::new(50_000);
static NEXT_SEQ: AtomicU64 = AtomicU64::new(50_000);

fn next_req() -> u64 {
    NEXT_REQ.fetch_add(1, Ordering::Relaxed)
}

fn next_seq() -> u64 {
    NEXT_SEQ.fetch_add(1, Ordering::Relaxed)
}

fn dm_cfg() -> ArmConfig {
    ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    }
}

struct PauseGuard(String);
impl Drop for PauseGuard {
    fn drop(&mut self) {
        set_test_ws_worker_before_lock_paused(&self.0, false);
    }
}

struct RtJogRig {
    fx: ReleaseFixture<SupervisorInner>,
    _broker: Broker<PlanSlot>,
    port: TargetPort,
    stop: StopRequests,
    _stream: ServoStream,
    gen: u64,
    next_seq: u64,
}

impl RtJogRig {
    fn new_with_initial_lease_counter(
        cfg: ArmConfig,
        driver: Option<Box<dyn ArmDriver>>,
        pose: Option<&[f32]>,
        initial_lease_counter: u64,
    ) -> Self {
        let mut inner = SupervisorInner::new(cfg);
        if let Some(drv) = driver {
            inner = inner.with_driver(drv);
        }
        inner.rt_executor_owned = true;
        inner.lease_generation_counter = initial_lease_counter;
        inner.register_live_connection(1).expect("register live conn");
        inner.tick(0.02);
        {
            let st = inner.current_admission_stamp();
            let adm = inner.check_admission(st).expect("enable torque admission");
            SupervisorInner::enable_torque(adm).expect("enable torque");
        }
        let gen = inner.acquire_lease(CONN).expect("acquire lease");
        {
            let st = inner.current_admission_stamp();
            let adm = inner.check_admission(st).expect("authorize servo admission");
            SupervisorInner::authorize_servo_stream(adm, gen).expect("authorize servo stream");
        }
        if let Some(q) = pose {
            inner.commanded_positions = q.to_vec();
            inner.measured_positions = q.to_vec();
            inner.target_positions = q.to_vec();
            inner.commanded_velocities = vec![0.0; q.len()];
            inner.commanded_accelerations = vec![0.0; q.len()];
        }
        inner.prewarm_rt_buffers();
        inner.prewarm_observation_slots();

        let (mut fx, broker, mut tw, stop) = ReleaseFixture::new(inner, BOOT, Capacities::default());
        fx.core.attach_stop_requests(stop.clone());
        tw.set_jog_gen(fx.core.core.hub().jog_fence().gen_atomic());
        let mut stream = ServoStream::new();
        stream.lease_granted(gen);
        Self {
            fx,
            _broker: broker,
            port: TargetPort::new(tw, ArmId::LOCAL, BOOT),
            stop,
            _stream: stream,
            gen,
            next_seq: 1,
        }
    }

    fn new(cfg: ArmConfig, driver: Option<Box<dyn ArmDriver>>, pose: Option<&[f32]>) -> Self {
        Self::new_with_initial_lease_counter(cfg, driver, pose, 0)
    }

    fn default_dm() -> Self {
        Self::new(dm_cfg(), None, Some(&INSPECT))
    }

    fn kin_hash(&self) -> u64 {
        let h = self.fx.core.core.hub().kin_model().active_kin_hash();
        assert_ne!(h, 0, "active_kin_hash must be initialized");
        h
    }

    fn epoch(&self) -> u64 {
        self.fx.core.safety.epoch_id()
    }

    fn authority(&self) -> Authority {
        Authority {
            lease_generation: self.gen,
            epoch: self.epoch(),
            stop_generation: self.stop.applied(),
            config_revision: self.fx.core.workspace_revision,
            parent_generation: 0,
        }
    }

    fn pose_offset(&self, j0_dq: f32) -> Vec<f32> {
        let mut q = self.fx.core.commanded_positions.clone();
        q[0] += j0_dq;
        q
    }

    fn build_jog_frame(
        &mut self,
        q_slice: &[f32],
        jog_armed: u64,
        jog_seq: u32,
        now: Instant,
        deadline: Instant,
    ) -> TargetFrame {
        let mut q = [0.0f32; MAX_DOF];
        q[..q_slice.len()].copy_from_slice(q_slice);
        let seq = self.next_seq;
        self.next_seq += 1;
        TargetFrame {
            arm: ArmId::LOCAL,
            boot: BOOT,
            stream: servo_stream(self.gen),
            seq,
            authority: self.authority(),
            policy_generation: 0,
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline,
            dof: q_slice.len() as u8,
            q,
            replaceable: true,
            kin_hash: self.kin_hash(),
            jog_armed,
            jog_seq,
        }
    }

    fn consume_with_ctx(&mut self, frame: &TargetFrame, ctx: &CommitCtx) -> Result<(), &'static str> {
        self.fx
            .core
            .consume_target_frame_with_validity(frame, PolicyValidityBounds::default(), ctx)
            .map_err(|r| r.code)
    }

    fn consume_at(&mut self, frame: &TargetFrame, now: Instant) -> Result<(), &'static str> {
        let ctx = self.fx.ctx(now);
        self.consume_with_ctx(frame, &ctx)
    }

    fn fill_obs(&mut self, t: f64) -> ArmObservation {
        let mut obs = ArmObservation::blank_rt();
        self.fx.core.fill_observation(t, &mut obs);
        obs
    }
}

struct WsJogRig {
    _addr: SocketAddr,
    sup: Arc<ArmSupervisor>,
    handle: RtExecutorHandle,
    ws: TestSocket,
    gen: u64,
    conn_id: String,
    model_rev: String,
}

impl WsJogRig {
    async fn start(cfg: ArmConfig) -> Self {
        let sup = Arc::new(ArmSupervisor::new(cfg));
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
            _addr: addr,
            sup,
            handle,
            ws,
            gen,
            conn_id,
            model_rev,
        }
    }

    async fn default_dm() -> Self {
        Self::start(dm_cfg()).await
    }

    fn latest(&self) -> Arc<Snapshot> {
        self.sup.hub().latest().expect("executor snapshot")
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
            "type": "command", "request_id": req_id, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/safety/clear_fault", "body": {}
        }),
    )
    .await;
    wait_until(Duration::from_secs(2), || {
        test_ws_worker_before_lock_blocked_count(conn_id) > before
    })
    .await;
    (guard, req_id)
}

/// Minimal scheduled Feetech driver whose `last_target_tx_sent_mask()` is test-controlled.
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

/// Case 1 — Spec F §1 / Spec C §1:
/// Full 64-bit lease identity: lease `(1 << 26) + 1` MUST NOT alias with lease `1` under
/// 26-bit truncation — a refusal from stale lease `1` cannot abort `(1 << 26) + 1`, while
/// a valid refusal from `(1 << 26) + 1` DOES end its gesture.
#[test]
fn jog_gen_and_lease_full_u64() {
    let high_lease = (1u64 << 26) + 1;
    let mut r = RtJogRig::new_with_initial_lease_counter(dm_cfg(), None, Some(&INSPECT), 1u64 << 26);
    assert_eq!(r.gen, high_lease);
    assert_eq!(r.fx.core.current_active_lease_gen(), high_lease);

    let obs0 = r.fill_obs(0.0);
    let armed = obs0.jog_gen;
    assert!(armed >= 1);

    let now = r.fx.now();
    let q = r.pose_offset(0.03);

    // (a) Refusal from aliased stale lease `1` MUST NOT abort active lease `(1 << 26) + 1`.
    let mut spoof_from_lease_1 = r.build_jog_frame(&q, armed, 1, now, now + Duration::from_secs(1));
    spoof_from_lease_1.stream = servo_stream(1);
    spoof_from_lease_1.authority.lease_generation = 1;
    let err_spoof = r.consume_at(&spoof_from_lease_1, now).unwrap_err();
    assert_eq!(err_spoof, "LEASE_LOST");
    let obs_after_spoof = r.fill_obs(0.02);
    assert_eq!(
        obs_after_spoof.jog_gen, armed,
        "stale lease 1 aliased with (1<<26)+1 must NOT advance jog_gen"
    );

    // (b) A valid refusal (MODEL_STALE) from the real lease holder `(1 << 26) + 1` MUST advance jog_gen.
    let mut real_stale = r.build_jog_frame(&q, armed, 2, now, now + Duration::from_secs(1));
    real_stale.kin_hash ^= 1;
    let err_real = r.consume_at(&real_stale, now).unwrap_err();
    assert_eq!(err_real, "MODEL_STALE");
    let obs_after_real = r.fill_obs(0.04);
    assert_eq!(
        obs_after_real.jog_gen,
        armed + 1,
        "refusal from active full-u64 lease (1<<26)+1 must end the gesture and advance jog_gen"
    );

    // (c) Full 64-bit jog_gen `(1 << 32) + 1`: must not truncate/alias with `1` on RT or off-RT.
    let high_gen = (1u64 << 32) + 1;
    r.fx.core.set_jog_gen_for_test(high_gen);
    assert_eq!(r.fill_obs(0.06).jog_gen, high_gen);
    assert_eq!(r.fx.core.core.hub().jog_fence().current(), high_gen);

    let trunc_armed = r.build_jog_frame(&q, 1, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&trunc_armed, now), Err("JOG_ENDED"));
    assert_eq!(r.fill_obs(0.08).jog_gen, high_gen, "truncated 32-bit armed=1 must not advance high_gen");

    let valid_high = r.build_jog_frame(&q, high_gen, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&valid_high, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs_high = r.fill_obs(0.10);
    assert_eq!(obs_high.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((high_gen, 1)));

    let mut stale_high = r.build_jog_frame(&q, high_gen, 2, now, now + Duration::from_secs(1));
    stale_high.kin_hash ^= 1;
    assert_eq!(r.consume_at(&stale_high, now), Err("MODEL_STALE"));
    assert_eq!(r.fill_obs(0.12).jog_gen, high_gen + 1, "high_gen must increment without 32-bit wrap");

    // Off-RT abort gated on coherent snapshot enforces full 64-bit `(lease, armed)`.
    let _ = r.fx.core.publish_at(0.14, 1, false);
    let snap = r.fx.core.core.hub().latest().expect("published snapshot");
    assert_eq!((snap.owner.lease_generation, snap.obs.jog_gen), (high_lease, high_gen + 1));
    let fence = r.fx.core.core.hub().jog_fence().clone();
    assert!(!fence.request_abort(&snap, 1, high_gen + 1, OffRtAbortClass::BacklogFull));
    assert!(!fence.request_abort(&snap, high_lease, 2, OffRtAbortClass::BacklogFull));
    assert!(fence.request_abort(&snap, high_lease, high_gen + 1, OffRtAbortClass::BacklogFull));
    r.fx.core.tick_control(0.02);
    let obs_abort = r.fill_obs(0.16);
    assert_eq!(obs_abort.jog_gen, high_gen + 2);
    assert_eq!(obs_abort.jog_cause.code.as_str(), "BACKLOG_FULL");
}

/// Case 2 — Spec F §1 / Spec C §1:
/// After Client A (lease `g1`) is preempted by Client B (lease `g1 + (1 << 26)`),
/// Client A's delayed disconnect (`fence_ws_connection_immediate`) MUST NOT advance
/// `jog_gen` or disturb Client B's active gesture.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn late_disconnect_of_displaced_socket_keeps_gen() {
    let sup = Arc::new(ArmSupervisor::new(dm_cfg()));
    let conn_a = ConnectionHandle::from_ws_id(901).unwrap();
    let g1 = {
        let mut inner = sup.inner().write().await;
        inner.register_live_connection(conn_a.id()).unwrap();
        let g = inner.acquire_lease(conn_a.as_str()).unwrap();
        // Fast-forward lease counter so Client B's takeover aliases with g1 under 26-bit masking.
        inner.lease_generation_counter = (1u64 << 26) + g - 1;
        g
    };
    assert_eq!(g1, 1);

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start RT executor");
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    // Client B preempts Client A and receives `g2 = g1 + (1 << 26)`.
    let (mut ws_b, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    let granted = ws_reply(
        &mut ws_b,
        json!({"type": "acquire_lease", "client_id": "client_b", "force": true}),
        &["lease_granted"],
    )
    .await;
    let g2 = granted["generation"].as_u64().unwrap();
    assert_eq!(g2, g1 + (1u64 << 26), "expected aliased high lease generation");

    let s_b0 = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == g2
    })
    .await;
    let ack = rpc(&mut ws_b, g2, s_b0.obs.epoch_id, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "torque enable failed: {ack}");

    let s_b1 = wait_snap(&sup, Duration::from_secs(3), |s| {
        s.obs.is_torqued && s.obs.model_rev.is_some()
    })
    .await;
    let model_rev = s_b1.obs.model_rev.unwrap().as_str().to_string();
    let (armed_b, sg_b, ep_b) = (s_b1.obs.jog_gen, s_b1.obs.stop_generation, s_b1.obs.epoch_id);

    // Client B starts an active jog gesture (`seq = 1`).
    let mut q1 = s_b1.obs.commanded_positions.clone();
    q1[0] += 0.04;
    send(
        &mut ws_b,
        json!({
            "type": "servo", "generation": g2, "epoch_id": ep_b, "sequence_id": next_seq(),
            "model_rev": model_rev,
            "jog": { "armed": armed_b, "stop_generation": sg_b, "seq": 1 },
            "positions": q1,
        }),
    )
    .await;
    let s_echo1 = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == g2 && e.armed == armed_b && e.driven_seq == 1)
    })
    .await;
    let seq_before = s_echo1.meta.seq;

    // Displaced Client A's delayed socket disconnect fires.
    sup.fence_ws_connection_immediate(conn_a, g1);

    // Allow multiple RT releases to process the disconnect and publish snapshots.
    let s_after = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.meta.seq >= seq_before + 5
    })
    .await;
    assert_eq!(s_after.owner.lease_generation, g2);
    assert_eq!(
        s_after.obs.jog_gen, armed_b,
        "delayed disconnect of displaced socket A (g1={g1}) must not advance B's jog_gen (g2={g2})"
    );

    // Client B's gesture continues undisturbed with `seq = 2`.
    let mut q2 = s_after.obs.commanded_positions.clone();
    q2[0] += 0.06;
    send(
        &mut ws_b,
        json!({
            "type": "servo", "generation": g2, "epoch_id": ep_b, "sequence_id": next_seq(),
            "model_rev": model_rev,
            "jog": { "armed": armed_b, "stop_generation": sg_b, "seq": 2 },
            "positions": q2,
        }),
    )
    .await;
    let s_echo2 = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == g2 && e.armed == armed_b && e.driven_seq == 2)
    })
    .await;
    assert_eq!(s_echo2.obs.jog_gen, armed_b);

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

/// Case 3 — Spec F §2 / Spec C §2:
/// After consuming and stepping `jog_seq = 9` (`driven_seq == 9`, mailbox now empty),
/// submitting and consuming `jog_seq = 8` on the same stream & `armed` MUST be refused
/// `INVALID_JOG`, advance `jog_gen`, install no new target, and keep `driven_seq == 9`.
#[test]
fn older_jog_seq_after_consumption_refused_driven_seq_monotonic() {
    let mut r = RtJogRig::default_dm();
    let armed = r.fill_obs(0.0).jog_gen;
    let now = r.fx.now();

    let q9 = r.pose_offset(0.03);
    let f9 = r.build_jog_frame(&q9, armed, 9, now, now + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(f9), Submitted::Accepted);
    let rep9 = r.fx.step();
    assert_eq!(rep9.target, Some((f9.seq, Ok(()))));
    let obs9 = r.fill_obs(0.02);
    assert_eq!(
        obs9.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 9))
    );
    assert_eq!(obs9.jog_gen, armed);

    // Mailbox is now empty; submit an older `jog_seq = 8` on the same stream & `armed`.
    let now2 = r.fx.now();
    let q8 = r.pose_offset(0.10);
    let f8 = r.build_jog_frame(&q8, armed, 8, now2, now2 + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(f8), Submitted::Accepted);
    let rep8 = r.fx.step();
    assert_eq!(
        rep8.target,
        Some((f8.seq, Err("INVALID_JOG"))),
        "older jog_seq after consumption must be refused with INVALID_JOG"
    );
    let obs8 = r.fill_obs(0.04);
    assert_eq!(
        obs8.jog_gen,
        armed + 1,
        "older jog_seq refusal must end the gesture and advance jog_gen"
    );
    assert!(
        r.fx.core.servo_target.is_none(),
        "older jog_seq refusal must install no new target and release any retained target"
    );
    assert_eq!(
        obs8.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 9)),
        "jog_echo.driven_seq must remain 9 and never regress to 8"
    );
}

/// Case 4 — Spec F §2 / Spec C §2:
/// Submitting a jog frame naming a future unapplied `stop_generation = current + 1`
/// (simulating a Stop requested between `BeforeTarget` and consumption while `applied == 0`)
/// MUST be refused `STOPPED` and install no target (`servo_target.is_none()`).
#[test]
fn future_stop_generation_frame_never_installs() {
    let mut r = RtJogRig::default_dm();
    let obs0 = r.fill_obs(0.0);
    assert_eq!(obs0.stop_generation, 0);
    assert_eq!(r.stop.current(), 0);
    assert_eq!(r.stop.applied(), 0);
    let armed = obs0.jog_gen;

    // Request a Stop off-RT so `current == 1` while `applied == 0` (stop not yet applied).
    assert_eq!(r.stop.request(), 1);
    assert_eq!(r.stop.current(), 1);
    assert_eq!(r.stop.applied(), 0);

    let now = r.fx.now();
    let q = r.pose_offset(0.04);
    let mut future_frame = r.build_jog_frame(&q, armed, 1, now, now + Duration::from_secs(1));
    future_frame.authority.stop_generation = 1;

    // Build ctx via `fx.ctx(now)` (mirrors `checkpoint`'s second `stop.current()` read on 94e26905).
    let ctx = r.fx.ctx(now);
    let res = r.consume_with_ctx(&future_frame, &ctx);
    assert_eq!(
        res,
        Err("STOPPED"),
        "jog frame naming unapplied future stop_generation must be refused STOPPED"
    );
    assert!(
        r.fx.core.servo_target.is_none(),
        "future stop_generation frame must install no target"
    );
    assert_eq!(r.stop.applied(), 0);
}

/// Case 5 — Spec F §3 / Spec C §3:
/// On scheduled Feetech (`SO-ARM101` profile):
/// - Paid even slot commits `commanded_positions` and `jog_echo.driven_seq == 1` together.
/// - Installing `seq = 2` and running an odd slot keeps BOTH `commanded_positions` AND
///   `jog_echo` unchanged at the accepted even-slot values.
/// - Failed/partial even slot rolls back BOTH `commanded_positions` and `jog_echo`.
/// - Paid zero-change even slot commits `driven_seq` with `driven_reached == true`.
#[test]
fn scheduled_feetech_odd_slot_keeps_commanded_and_echo() {
    let cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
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

    let armed = core.current_observation().jog_gen;

    let tick_slot = |c: &mut SupervisorInner, index: u64| {
        let now = Instant::now();
        let sched = ReleaseSchedule {
            index,
            scheduled_at: now,
            cutoff: now + Duration::from_millis(18),
        };
        c.testing_tick_feetech_release(sched, &mut Instant::now);
    };
    let install_jog = |c: &mut SupervisorInner, q_slice: &[f32], jog_seq: u32| {
        let kin_hash = c.core.hub().kin_model().active_kin_hash();
        assert_ne!(kin_hash, 0);
        let now = Instant::now();
        let mut q = [0.0f32; MAX_DOF];
        q[..q_slice.len()].copy_from_slice(q_slice);
        let frame = TargetFrame {
            arm: ArmId::LOCAL,
            boot: BOOT,
            stream: servo_stream(0),
            seq: u64::from(jog_seq),
            authority: Authority {
                lease_generation: 0,
                epoch: c.safety.epoch_id(),
                stop_generation: 0,
                config_revision: c.workspace_revision,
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
            kin_hash,
            jog_armed: armed,
            jog_seq,
        };
        let ctx = CommitCtx {
            arm: ArmId::LOCAL,
            boot: BOOT,
            now,
            stop_generation: 0,
        };
        assert_eq!(c.consume_target_frame(&frame, &ctx), Ok(()));
    };

    // Idle even slot 0 initializes the Feetech motion baseline.
    tick_slot(&mut core, 0);
    assert!(core.current_observation().jog_echo.is_none());

    // Paid even slot 2 with `seq = 1`: commits commanded_positions and driven_seq == 1 together.
    let mut q1 = vec![0.0f32; dof];
    q1[0] = 0.05;
    install_jog(&mut core, &q1, 1);
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, 2);
    let obs_even1 = core.current_observation();
    assert_eq!(
        obs_even1.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "paid even slot must commit seq 1"
    );
    let cmd_after_even1 = obs_even1.commanded_positions.clone();
    assert!(
        cmd_after_even1[0] > 0.0,
        "paid even slot must advance commanded_positions[0]"
    );

    // Install `seq = 2` and run an ODD slot (index 3): BOTH commanded_positions AND jog_echo
    // must remain unchanged at the accepted even-slot values.
    let mut q2 = vec![0.0f32; dof];
    q2[0] = 0.09;
    install_jog(&mut core, &q2, 2);
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, 3);
    let obs_odd = core.current_observation();
    assert_eq!(
        obs_odd.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "odd slot must keep accepted jog_echo seq 1"
    );
    assert_eq!(
        obs_odd.commanded_positions, cmd_after_even1,
        "odd slot must NOT advance commanded_positions while keeping old driven_seq 1"
    );

    // Failed/partial even slot (index 4): rolls back BOTH commanded_positions and jog_echo.
    sent_mask.store(0b00_0111, Ordering::Release);
    tick_slot(&mut core, 4);
    let obs_partial = core.current_observation();
    assert_eq!(
        obs_partial.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "partial even slot must restore jog_echo to seq 1"
    );
    assert_eq!(
        obs_partial.commanded_positions, cmd_after_even1,
        "partial even slot must restore commanded_positions to accepted baseline"
    );

    // Paid even slot (index 6): commits `seq = 2` together with new commanded_positions.
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, 6);
    let obs_even2 = core.current_observation();
    assert_eq!(
        obs_even2.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 2))
    );
    assert!(
        obs_even2.commanded_positions[0] > cmd_after_even1[0],
        "paid even slot 6 must advance commanded_positions[0]"
    );

    // Settle `seq = 2` across paid even slots so velocity returns to zero, then verify a paid
    // zero-change even slot commits `seq = 3` with `driven_reached == true`.
    let mut next_even = 8u64;
    for _ in 0..30 {
        sent_mask.store(all_mask, Ordering::Release);
        tick_slot(&mut core, next_even);
        next_even += 2;
        if core.servo_target.is_none()
            && core.commanded_velocities.iter().all(|v| v.abs() < 1e-5)
        {
            break;
        }
    }
    assert!(
        core.commanded_velocities.iter().all(|v| v.abs() < 1e-5),
        "reference must settle before zero-change test"
    );
    let q_zero = core.commanded_positions.clone();
    install_jog(&mut core, &q_zero, 3);
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, next_even);
    let obs_zero = core.current_observation();
    assert_eq!(obs_zero.commanded_positions, q_zero);
    assert_eq!(
        obs_zero
            .jog_echo
            .map(|e| (e.armed, e.driven_seq, e.driven_reached)),
        Some((armed, 3, true)),
        "paid zero-change even slot must commit driven_seq 3 with driven_reached == true"
    );
    assert!(core.servo_target.is_some() && core.servo_settled_ticks.iter().all(|&t| t == 1));
    // Failed even slot preserves accepted settle progress (1), then the 2nd paid slot finishes.
    sent_mask.store(0, Ordering::Release);
    tick_slot(&mut core, next_even + 2);
    assert!(core.servo_target.is_some() && core.servo_settled_ticks.iter().all(|&t| t == 1));
    assert_eq!(core.current_observation().jog_echo, obs_zero.jog_echo);
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, next_even + 4);
    assert!(core.servo_target.is_none(), "2nd paid reached slot must finish servo_target");
}

/// Case 6 — Spec F §4 / Spec C §4:
/// Executing an RT policy Stop (`EndPolicySpec::Stop` without a concurrent general Stop)
/// MUST advance BOTH `stop_generation` AND `jog_gen`.
#[cfg(feature = "policy-runtime")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn policy_stop_advances_jog_gen() {
    let mut rig = WsJogRig::default_dm().await;
    let s0 = rig.latest();
    let (sg0, jg0, ep0) = (s0.obs.stop_generation, s0.obs.jog_gen, s0.obs.epoch_id);

    let ack = rpc(&mut rig.ws, rig.gen, ep0, "/api/v1/action/policy/stop", json!({})).await;
    assert_eq!(ack["type"], "command_ack", "policy/stop must ack: {ack}");

    let s1 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation == sg0 + 1
    })
    .await;
    assert_eq!(s1.obs.stop_generation, sg0 + 1);
    assert!(
        s1.obs.jog_gen > jg0,
        "policy Stop advanced stop_generation {} -> {} without advancing jog_gen (stayed at {jg0})",
        sg0,
        s1.obs.stop_generation
    );

    // Concurrent policy Stop + general Stop (Spec C §4): both advance stop_generation and jog_gen.
    let (sg1, jg1, ep1) = (s1.obs.stop_generation, s1.obs.jog_gen, s1.obs.epoch_id);
    let req_pol = next_req();
    let req_gen = next_req();
    send(
        &mut rig.ws,
        json!({
            "type": "command", "request_id": req_pol, "generation": rig.gen, "epoch_id": ep1,
            "path": "/api/v1/action/policy/stop", "body": {}
        }),
    )
    .await;
    send(
        &mut rig.ws,
        json!({
            "type": "command", "request_id": req_gen, "generation": rig.gen, "epoch_id": ep1,
            "path": "/api/v1/motion/stop", "body": {}
        }),
    )
    .await;
    let (mut saw_pol, mut saw_gen) = (false, false);
    let dl = Instant::now() + Duration::from_secs(3);
    while (!saw_pol || !saw_gen) && Instant::now() < dl {
        let ack = next_of(&mut rig.ws, &["command_ack"]).await;
        if ack["request_id"] == req_pol { saw_pol = true; }
        if ack["request_id"] == req_gen { saw_gen = true; }
    }
    assert!(saw_pol && saw_gen, "both concurrent policy and general Stop must ack");
    let s2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.stop_generation >= sg1 + 2 && s.obs.jog_gen > jg1
    })
    .await;
    assert_eq!(s2.obs.jog_cause.code.as_str(), "STOPPED");

    rig.shutdown().await;
}

/// Case 7 — Spec F §4 / Spec C §4:
/// Applying an urgent Stop while a watchdog park is kept (`authorized_stop()` returns `false`,
/// yet `stops.mark_applied` advances `stop_generation`) MUST ALSO advance `jog_gen`.
#[test]
fn stop_with_kept_watchdog_park_advances_jog_gen() {
    let mut r = RtJogRig::default_dm();
    let obs0 = r.fill_obs(0.0);
    let (sg0, jg0) = (obs0.stop_generation, obs0.jog_gen);

    // Place the supervisor in an active watchdog park so `authorized_stop()` keeps the park.
    r.fx.core.watchdog_park = Some(WatchdogPark {
        elapsed_s: 0.1,
        budget_s: 5.0,
        grace_granted: false,
    });
    r.fx.core.pending_normal_unload = true;

    assert_eq!(r.stop.request(), sg0 + 1);
    let rep = r.fx.step();
    assert!(rep.stopped, "release must apply pending stop");
    assert!(
        r.fx.core.watchdog_park.is_some(),
        "watchdog park must be kept across client urgent stop"
    );
    assert_eq!(r.stop.applied(), sg0 + 1);

    let obs1 = r.fill_obs(0.02);
    assert_eq!(obs1.stop_generation, sg0 + 1);
    assert!(
        obs1.jog_gen > jg0,
        "urgent stop that kept watchdog park advanced stop_generation {} -> {} without advancing jog_gen (stayed at {jg0})",
        sg0,
        obs1.stop_generation
    );
}

/// Case 8 — Spec F §4 / Spec C §4:
/// Applying a Stop on a legacy `ArmSupervisor` (`stop_gen == 1`), then starting the RT
/// executor (`start_executor`), MUST preserve `stop_generation == 1` in published
/// observations, advance `jog_gen`, and allow a first jog frame arming with observed
/// `stop_generation == 1` & `jog_gen` to succeed rather than fail `STOPPED`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_to_rt_handover_advances_jog_gen_and_keeps_stop_generation() {
    let sup = Arc::new(ArmSupervisor::new(dm_cfg()));
    let jg_before_handover = {
        let mut inner = sup.inner().write().await;
        let sg = inner.advance_stop_generation();
        assert_eq!(sg, 1);
        inner.current_observation().jog_gen
    };
    assert_eq!(sup.stop_generation(), 1);

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start RT executor");

    let snap_rt = wait_snap(&sup, Duration::from_secs(2), |s| s.obs.model_rev.is_some()).await;
    assert_eq!(
        snap_rt.obs.stop_generation, 1,
        "RT handover must preserve legacy stop_generation == 1 instead of resetting to 0"
    );
    assert!(
        snap_rt.obs.jog_gen > jg_before_handover,
        "legacy-to-RT handover must advance jog_gen (was {jg_before_handover}, got {})",
        snap_rt.obs.jog_gen
    );

    // Connect a WS controller, enable torque, and send a first jog frame with observed stop_gen == 1.
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    let (mut ws, gen) = controller(addr).await;
    let s_leased = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == gen
    })
    .await;
    let ack = rpc(&mut ws, gen, s_leased.obs.epoch_id, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "torque enable failed: {ack}");

    let s_ready = wait_snap(&sup, Duration::from_secs(3), |s| {
        s.obs.is_torqued && s.obs.model_rev.is_some()
    })
    .await;
    assert_eq!(s_ready.obs.stop_generation, 1);
    let armed = s_ready.obs.jog_gen;
    let model_rev = s_ready.obs.model_rev.unwrap().as_str().to_string();
    let mut q = s_ready.obs.commanded_positions.clone();
    q[0] += 0.04;

    send(
        &mut ws,
        json!({
            "type": "servo", "generation": gen, "epoch_id": s_ready.obs.epoch_id,
            "sequence_id": next_seq(), "model_rev": model_rev,
            "jog": { "armed": armed, "stop_generation": 1, "seq": 1 },
            "positions": q,
        }),
    )
    .await;
    let s_echo = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == gen && e.armed == armed && e.driven_seq == 1)
    })
    .await;
    assert_eq!(s_echo.obs.stop_generation, 1);
    assert_eq!(s_echo.obs.jog_gen, armed);

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

/// Case 9 — Spec F §7 item 3:
/// Transitioning `rt_executor_owned` to `false` (handback to legacy) while a jog target
/// is retained on RT MUST release the retained jog target, clear `model_rev`, and advance
/// `jog_gen` (and must also advance `jog_gen` on owner transition even when no target is retained).
#[test]
fn handback_while_jog_target_retained_releases_and_advances() {
    let mut r = RtJogRig::default_dm();
    let h = r.kin_hash();
    r.fx.core.core.hub().kin_model().set_hash_for_test(h);
    let obs0 = r.fill_obs(0.0);
    assert!(obs0.model_rev.is_some());
    let armed1 = obs0.jog_gen;

    // Retain an active jog target on RT.
    let now = r.fx.now();
    let q = r.pose_offset(0.08);
    let frame = r.build_jog_frame(&q, armed1, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&frame, now), Ok(()));
    r.fx.core.tick_control(0.02);
    assert!(r.fx.core.servo_target.is_some());
    let cmd_before_handback = r.fx.core.commanded_positions[0];

    // Handback to legacy (`rt_executor_owned = false`) while jog target is retained.
    r.fx.core.rt_executor_owned = false;
    r.fx.core.tick_control(0.02);
    let obs_handback = r.fill_obs(0.04);
    assert!(
        r.fx.core.servo_target.is_none(),
        "handback must release retained jog target"
    );
    assert!(
        obs_handback.model_rev.is_none(),
        "model_rev must disappear after handback to legacy"
    );
    assert!(
        obs_handback.jog_gen > armed1,
        "handback while jog target retained must advance jog_gen"
    );
    assert_eq!(
        r.fx.core.commanded_positions[0], cmd_before_handback,
        "retained jog target must not step after handback"
    );

    // Owner transition back to RT then handback with NO retained target must ALSO advance jog_gen.
    r.fx.core.rt_executor_owned = true;
    r.fx.core.tick_control(0.02);
    let obs_rt2 = r.fill_obs(0.06);
    assert!(obs_rt2.model_rev.is_some());
    let armed2 = obs_rt2.jog_gen;
    assert!(r.fx.core.servo_target.is_none());

    r.fx.core.rt_executor_owned = false;
    r.fx.core.tick_control(0.02);
    let obs_legacy2 = r.fill_obs(0.08);
    assert!(obs_legacy2.model_rev.is_none());
    assert!(
        obs_legacy2.jog_gen > armed2,
        "handback owner transition must advance jog_gen even when no jog target is retained (stayed at {armed2})"
    );
}

/// Case 10 — Round 2 Major 4 / Spec F §4:
/// While a jog target of the current `jog_gen` is retained, a non-jog servo frame that
/// triggers `STATIC_LOAD_LIMIT` (causing `drop_worsening_servo_target_on_static_refusal`
/// -> `release_servo_target`) MUST advance `jog_gen` so the old `armed` cannot immediately
/// reinstall a new target.
#[test]
fn non_jog_static_load_refusal_advances_retained_jog_gen() {
    let mut cfg = dm_cfg();
    cfg.power_budget.as_mut().unwrap().planning.enabled = false;
    cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
    cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
    let arm = cfg.arm_model.clone();
    let raw_cap = cfg
        .power_budget
        .as_ref()
        .unwrap()
        .static_admission_cap_a()
        .unwrap();

    let q_low = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
    let q_mid = [0.0f32, -0.38, 1.4, 0.0, 0.0, 0.0, 0.0];
    let q_worse = [0.0f32, -0.50, 1.4, 0.0, 0.0, 0.0, 0.0];
    let i_low =
        predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_low).unwrap();
    let i_mid =
        predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_mid).unwrap();
    let i_worse =
        predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_worse)
            .unwrap();
    assert!(
        i_worse > i_mid && i_mid > i_low,
        "expected increasing static load: {i_low} < {i_mid} < {i_worse}"
    );
    // Allow `q_mid` through static-load admission while rejecting `q_worse`.
    cfg.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - 0.5 * (i_mid + i_worse);

    let mut r = RtJogRig::new(cfg, None, Some(&q_low));
    let armed = r.fill_obs(0.0).jog_gen;
    let now = r.fx.now();

    // 1. Install a valid jog target toward `q_mid`.
    let jog_frame = r.build_jog_frame(&q_mid, armed, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&jog_frame, now), Ok(()));
    assert!(r.fx.core.servo_target.is_some());
    assert_eq!(r.fill_obs(0.02).jog_gen, armed);

    // 2. Submit a NON-JOG servo frame targeting `q_worse` -> triggers `STATIC_LOAD_LIMIT`
    //    and drops the retained jog target via `drop_worsening_servo_target_on_static_refusal`.
    let mut non_jog_worse = r.build_jog_frame(&q_worse, 0, 0, now, now + Duration::from_secs(1));
    non_jog_worse.kin_hash = 0;
    assert_eq!(r.consume_at(&non_jog_worse, now), Err("STATIC_LOAD_LIMIT"));
    assert!(
        r.fx.core.servo_target.is_none(),
        "static-load refusal must drop the retained worsening target"
    );

    // 3. Dropping the retained jog target MUST have advanced `jog_gen`, preventing old `armed`
    //    from immediately reinstalling.
    let obs_after = r.fill_obs(0.04);
    assert!(
        obs_after.jog_gen > armed,
        "dropping retained jog target on non-jog STATIC_LOAD_LIMIT must advance jog_gen (stayed at {armed})"
    );
    let reinstall_old = r.build_jog_frame(&q_mid, armed, 2, now, now + Duration::from_secs(1));
    assert_eq!(
        r.consume_at(&reinstall_old, now),
        Err("JOG_ENDED"),
        "old armed must be refused JOG_ENDED after retained jog target was dropped"
    );
}

/// Case 11 — Spec F §5 / Spec C §5:
/// Over WS, EVERY refusal of a frame carrying a parseable `jog.armed >= 1` MUST tag the
/// reply with `reply["jog"]["armed"] == armed` and `reply["jog"]["seq"]` equal to `null`
/// when `seq` is missing/invalid (`0` or `u32::MAX + 1`) or the integer when valid:
/// (a) missing `seq`
/// (b) `seq: 0`
/// (c) `seq: u64::from(u32::MAX) + 1`
/// (d) valid `seq: 7` under SAFE-HOLD / `INTERNAL_FAULT`
/// (e) valid `seq: 8` under `BACKLOG_FULL`
/// (f) missing `seq` under `BACKLOG_FULL`
/// (g) non-servo command (`/api/v1/safety/clear_fault`) lease rejection carrying top-level `jog.armed`
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn every_reject_of_parseable_armed_is_tagged() {
    let mut rig = WsJogRig::default_dm().await;
    let q = rig.pose_offset(0.04);
    let mut failures: Vec<String> = Vec::new();
    let mut check_tag = |name: &str, reply: &Value, armed: u64, seq: Option<u32>| {
        let want = json!({ "armed": armed, "seq": seq });
        if reply["jog"] != want {
            failures.push(format!("{name}: expected reply.jog={want}, got {}", reply["jog"]));
        }
    };

    // Cases (a), (b), (c): invalid/missing `jog.seq` at WS ingress.
    let ingress_cases: [(&str, Option<Value>); 3] = [
        ("a_missing_seq", None),
        ("b_seq_zero", Some(json!(0))),
        ("c_seq_overflow", Some(json!(u64::from(u32::MAX) + 1))),
    ];
    for (name, seq_field) in ingress_cases {
        let s = rig.latest();
        let (armed, sg, ep) = (s.obs.jog_gen, s.obs.stop_generation, s.obs.epoch_id);
        let mut jog_obj = json!({ "armed": armed, "stop_generation": sg });
        if let Some(sv) = seq_field {
            jog_obj["seq"] = sv;
        }
        let reply = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "sequence_id": next_seq(), "model_rev": rig.model_rev,
                "jog": jog_obj, "positions": q,
            }),
            &["servo_reject"],
        )
        .await;
        assert_eq!(reply["reason"], "invalid_jog", "{name}: {reply}");
        check_tag(name, &reply, armed, None);
        wait_snap(&rig.sup, Duration::from_secs(2), |sn| sn.obs.jog_gen > armed).await;
    }

    // Cases (e) and (f): `BACKLOG_FULL` with valid `seq: 8` and with missing `seq`.
    {
        let s = rig.latest();
        let (armed_e, sg, ep) = (s.obs.jog_gen, s.obs.stop_generation, s.obs.epoch_id);
        let (guard, blocker_req) =
            park_worker_on_noop_clear(&mut rig.ws, &rig.conn_id, rig.gen, ep).await;
        let mut last_filler = 0u64;
        for _ in 0..64 {
            let req = next_req();
            last_filler = req;
            send(
                &mut rig.ws,
                json!({
                    "type": "command", "request_id": req, "generation": rig.gen,
                    "epoch_id": ep, "path": "/api/v1/safety/clear_fault", "body": {}
                }),
            )
            .await;
        }

        // (e) valid `seq: 8` under `BACKLOG_FULL`
        let reply_e = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "sequence_id": next_seq(), "model_rev": rig.model_rev,
                "jog": { "armed": armed_e, "stop_generation": sg, "seq": 8 },
                "positions": q,
            }),
            &["servo_reject"],
        )
        .await;
        assert_eq!(reply_e["code"], "BACKLOG_FULL", "e_backlog_valid_seq: {reply_e}");
        check_tag("e_backlog_valid_seq", &reply_e, armed_e, Some(8));

        // (f) missing `seq` under `BACKLOG_FULL`
        let armed_f = rig.latest().obs.jog_gen;
        let reply_f = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "sequence_id": next_seq(), "model_rev": rig.model_rev,
                "jog": { "armed": armed_f, "stop_generation": sg },
                "positions": q,
            }),
            &["servo_reject"],
        )
        .await;
        assert_eq!(reply_f["code"], "BACKLOG_FULL", "f_backlog_missing_seq: {reply_f}");
        check_tag("f_backlog_missing_seq", &reply_f, armed_f, None);

        drop(guard);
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
    }

    // Case (g): non-servo `/api/v1/safety/clear_fault` lease rejection carrying top-level `jog.armed`.
    for (name, seq_in, seq_want) in [("g_non_servo_seq9", 9u64, Some(9)), ("g_non_servo_seq0", 0u64, None)] {
        let s = rig.latest();
        let (armed_g, ep) = (s.obs.jog_gen, s.obs.epoch_id);
        let reply_g = ws_reply(
            &mut rig.ws,
            json!({
                "type": "command", "request_id": next_req(), "generation": 999_999u64, "epoch_id": ep,
                "path": "/api/v1/safety/clear_fault", "body": {},
                "jog": { "armed": armed_g, "seq": seq_in },
            }),
            &["command_reject"],
        )
        .await;
        assert_eq!(reply_g["code"], "LEASE_LOST", "{name}: {reply_g}");
        check_tag(name, &reply_g, armed_g, seq_want);
    }

    // Case (d): valid `seq: 7` under SAFE-HOLD / `INTERNAL_FAULT`.
    {
        let s = rig.latest();
        let (armed_d, sg, ep) = (s.obs.jog_gen, s.obs.stop_generation, s.obs.epoch_id);
        rig.sup.internal_fault_lane().latch_control_safe_hold_fence();
        assert!(rig.sup.internal_fault_fenced());

        let reply_d = ws_reply(
            &mut rig.ws,
            json!({
                "type": "servo", "generation": rig.gen, "epoch_id": ep,
                "sequence_id": next_seq(), "model_rev": rig.model_rev,
                "jog": { "armed": armed_d, "stop_generation": sg, "seq": 7 },
                "positions": q,
            }),
            &["command_reject"],
        )
        .await;
        assert_eq!(reply_d["code"], "INTERNAL_FAULT", "d_safe_hold_valid_seq: {reply_d}");
        check_tag("d_safe_hold_valid_seq", &reply_d, armed_d, Some(7));
    }

    rig.shutdown().await;
    assert!(
        failures.is_empty(),
        "untagged or mis-tagged jog rejections:\n{}",
        failures.join("\n")
    );
}

/// Case 12 — Decision 1 / Spec C §1:
/// Advancing `jog_gen` at `u64::MAX` MUST NOT wrap: it latches `jog_rt_exhausted`, keeps
/// `jog_gen == u64::MAX` with cause `JOG_GEN_EXHAUSTED`, clears `active_kin_hash` (even across
/// `recompute_active_kin_hash`), reports `jog_gen_exhausted` from `model_and_capability`,
/// releases any retained jog target, and refuses subsequent jog frames.
#[test]
fn jog_gen_exhaustion_disables_wasm_jog() {
    let mut r = RtJogRig::default_dm();
    let old_hash = r.kin_hash();
    r.fx.core.core.hub().kin_model().set_hash_for_test(old_hash);
    r.fx.core.set_jog_gen_for_test(u64::MAX);
    assert!(!r.fx.core.jog_rt_exhausted());

    let now = r.fx.now();
    let q = r.pose_offset(0.05);
    let f1 = r.build_jog_frame(&q, u64::MAX, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f1, now), Ok(()));
    assert!(r.fx.core.servo_target.is_some());

    // Trigger an advance at u64::MAX via urgent Stop.
    assert_eq!(r.stop.request(), 1);
    let rep = r.fx.step();
    assert!(rep.stopped);

    assert!(r.fx.core.jog_rt_exhausted());
    let obs = r.fill_obs(0.04);
    assert_eq!(obs.jog_gen, u64::MAX);
    assert_eq!(r.fx.core.core.hub().jog_fence().current(), u64::MAX);
    assert_eq!(obs.jog_cause.code.as_str(), "JOG_GEN_EXHAUSTED");
    assert!(obs.model_rev.is_none());
    assert!(r.fx.core.servo_target.is_none(), "exhaustion must release retained jog target");

    let kin = r.fx.core.core.hub().kin_model().clone();
    assert_eq!(kin.active_kin_hash(), 0);
    r.fx.core.recompute_active_kin_hash_for_test();
    assert_eq!(kin.active_kin_hash(), 0, "active_kin_hash must stay 0 after recompute");

    let (model, cap) = kin.model_and_capability(|| true);
    assert!(model.is_none());
    assert!(!cap.available);
    assert!(cap.model_rev.is_none());
    assert_eq!(cap.reason.as_deref(), Some("jog_gen_exhausted"));

    // Subsequent jog frames (with either stale kin_hash or kin_hash == 0) are refused.
    let now2 = r.fx.now();
    let mut f_with_hash = f1;
    f_with_hash.seq = 2;
    f_with_hash.authority = r.authority();
    f_with_hash.input_at = now2;
    f_with_hash.deadline = now2 + Duration::from_secs(1);
    f_with_hash.kin_hash = old_hash;
    f_with_hash.jog_seq = 2;
    assert_eq!(r.consume_at(&f_with_hash, now2), Err("MODEL_STALE"));
    let mut f_zero_hash = f_with_hash;
    f_zero_hash.seq = 3;
    f_zero_hash.kin_hash = 0;
    f_zero_hash.jog_seq = 3;
    assert_eq!(r.consume_at(&f_zero_hash, now2), Err("JOG_ENDED"));
    assert!(r.fx.core.servo_target.is_none());
    assert_eq!(r.fx.core.core.hub().jog_fence().current(), u64::MAX);
}
