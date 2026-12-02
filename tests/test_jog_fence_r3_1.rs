//! Red-first regression suite for the B1 r3.1 review findings (items 1–6).
//!
//! All 6 tests compile against `5be538e5` using only public/testing APIs, fail on
//! `5be538e5` for the exact bug of each finding, and remain valid once Fixes 1–6 land.

#[path = "common/mod.rs"]
mod common;

use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::ext::BoundedTxExt;
use armd::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, ReleaseSchedule, RtDriverExt,
    RtIoBounds, StopOutput, TorqueEvidence,
};
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::{ArmConfig, ArmObservation, JointState};
use armd::rt_core::broker::{Authority, BootId, Broker, Capacities};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::ids::ArmId;
use armd::rt_core::mailbox::{PolicyValidityBounds, TargetAuthority, TargetFrame, MAX_DOF};
use armd::rt_core::ops::{CommitCtx, PlanSlot, ReleaseFixture};
use armd::rt_core::publish::Snapshot;
use armd::rt_core::requests::lease::ConnectionHandle;
use armd::rt_core::urgent::StopRequests;
use armd::safety::SafetyState;
use armd::supervisor::targets::{servo_stream, ServoStream, TargetPort};
use armd::supervisor_lock::DriverSlot;
use armd::{create_router, ArmSupervisor, OperatorAuth, SupervisorInner, TorqueIntent};
use common::{controller, rpc, send, ws_reply, TestSocket};
use serde_json::{json, Value};
use tokio::net::TcpListener;

const CONN: &str = "connection:1";
const BOOT: BootId = BootId(0xB131);
const INSPECT: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];

static NEXT_REQ: AtomicU64 = AtomicU64::new(60_000);
static NEXT_SEQ: AtomicU64 = AtomicU64::new(60_000);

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

struct RtJogRig {
    fx: ReleaseFixture<SupervisorInner>,
    _broker: Broker<PlanSlot>,
    _port: TargetPort,
    stop: StopRequests,
    _stream: ServoStream,
    gen: u64,
    next_seq: u64,
}

impl RtJogRig {
    fn default_dm() -> Self {
        let mut inner = SupervisorInner::new(dm_cfg());
        inner.rt_executor_owned = true;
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
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.commanded_velocities = vec![0.0; INSPECT.len()];
        inner.commanded_accelerations = vec![0.0; INSPECT.len()];
        inner.prewarm_rt_buffers();
        inner.prewarm_observation_slots();

        let (mut fx, broker, mut tw, stop) =
            ReleaseFixture::new(inner, BOOT, Capacities::default());
        fx.core.attach_stop_requests(stop.clone());
        tw.set_jog_gen(fx.core.core.hub().jog_fence().gen_atomic());
        let mut stream = ServoStream::new();
        stream.lease_granted(gen);
        Self {
            fx,
            _broker: broker,
            _port: TargetPort::new(tw, ArmId::LOCAL, BOOT),
            stop,
            _stream: stream,
            gen,
            next_seq: 1,
        }
    }

    fn kin_hash(&self) -> u64 {
        let h = self.fx.core.core.hub().kin_model().active_kin_hash();
        assert_ne!(h, 0, "active_kin_hash must be initialized");
        h
    }

    fn authority(&self) -> Authority {
        Authority {
            lease_generation: self.gen,
            epoch: self.fx.core.safety.epoch_id(),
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
        let _ = wait_snap(&sup, Duration::from_secs(2), |s| {
            s.owner.lease_generation == gen && s.owner.lease_owner.is_some()
        })
        .await;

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
            model_rev,
        }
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
                s.owner.lease_generation,
                s.rt.lease_generation,
                s.obs.jog_gen,
                s.obs.jog_cause.code.as_str().to_string(),
                s.obs.jog_echo,
            ))
        );
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

/// Scheduled Feetech mock driver with test-controlled `sent_mask`, measured positions,
/// and per-joint hardware status bytes (e.g. bit `0x20` overload).
struct MockFeetechTxDriver {
    q: Arc<Mutex<Vec<f32>>>,
    sent_mask: Arc<AtomicU64>,
    motor_status: Arc<Mutex<Vec<u8>>>,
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
    fn fresh_joint_positions_into(
        &self,
        joints: &[usize],
        _max_age: Duration,
        out: &mut [f32],
    ) -> bool {
        let q = self.q.lock().unwrap();
        if out.len() < joints.len() {
            return false;
        }
        for (k, &j) in joints.iter().enumerate() {
            let Some(&pos) = q.get(j) else {
                return false;
            };
            out[k] = pos;
        }
        true
    }
    fn motor_status(&self) -> Option<Vec<u8>> {
        Some(self.motor_status.lock().unwrap().clone())
    }
    fn decode_motor_error_static(&self, code: u8) -> Option<&'static str> {
        if (code & 0x20) != 0 {
            Some("Overload")
        } else {
            None
        }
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

struct FeetechRig {
    core: SupervisorInner,
    dof: usize,
    all_mask: u64,
    q_state: Arc<Mutex<Vec<f32>>>,
    sent_mask: Arc<AtomicU64>,
    motor_status: Arc<Mutex<Vec<u8>>>,
    next_frame_seq: u64,
}

impl FeetechRig {
    fn new(initial_q: &[f32]) -> Self {
        let cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
        let dof = cfg.dof;
        assert_eq!(initial_q.len(), dof);
        let all_mask = (1u64 << dof) - 1;
        let q_state = Arc::new(Mutex::new(initial_q.to_vec()));
        let sent_mask = Arc::new(AtomicU64::new(all_mask));
        let motor_status = Arc::new(Mutex::new(vec![0u8; dof]));
        let drv = MockFeetechTxDriver {
            q: Arc::clone(&q_state),
            sent_mask: Arc::clone(&sent_mask),
            motor_status: Arc::clone(&motor_status),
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
        core.commanded_positions.copy_from_slice(initial_q);
        core.measured_positions.copy_from_slice(initial_q);
        core.target_positions.copy_from_slice(initial_q);
        core.prewarm_rt_buffers();
        core.prewarm_observation_slots();
        core.bump_motion_config_revision();
        core.core.authorize_stream(TargetAuthority {
            stream: Some(servo_stream(0)),
            ..TargetAuthority::default()
        });

        Self {
            core,
            dof,
            all_mask,
            q_state,
            sent_mask,
            motor_status,
            next_frame_seq: 1,
        }
    }

    fn tick_slot(&mut self, index: u64) {
        let now = Instant::now();
        let sched = ReleaseSchedule {
            index,
            scheduled_at: now,
            cutoff: now + Duration::from_millis(18),
        };
        self.core
            .testing_tick_feetech_release(sched, &mut Instant::now);
    }

    fn install_servo(&mut self, q_slice: &[f32], jog_armed: u64, jog_seq: u32) {
        let kin_hash = if jog_armed != 0 {
            let h = self.core.core.hub().kin_model().active_kin_hash();
            assert_ne!(h, 0);
            h
        } else {
            0
        };
        let now = Instant::now();
        let mut q = [0.0f32; MAX_DOF];
        q[..q_slice.len()].copy_from_slice(q_slice);
        let seq = self.next_frame_seq;
        self.next_frame_seq += 1;
        let frame = TargetFrame {
            arm: ArmId::LOCAL,
            boot: BOOT,
            stream: servo_stream(0),
            seq,
            authority: Authority {
                lease_generation: 0,
                epoch: self.core.safety.epoch_id(),
                stop_generation: 0,
                config_revision: self.core.workspace_revision,
                parent_generation: 0,
            },
            policy_generation: 0,
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline: now + Duration::from_secs(1),
            dof: self.dof as u8,
            q,
            replaceable: true,
            kin_hash,
            jog_armed,
            jog_seq,
        };
        let ctx = CommitCtx {
            arm: ArmId::LOCAL,
            boot: BOOT,
            now,
            stop_generation: 0,
        };
        assert_eq!(self.core.consume_target_frame(&frame, &ctx), Ok(()));
    }
}

/// Item 1 (Blocker 1): A concurrent disconnect injected mid-`publish_at` (via
/// `PersistTestHooks::before_publish`, executed off-RT on a helper thread while `publish_at`
/// is in progress) MUST NOT tear the published snapshot or panic `assert_jog_key_synced_at`:
/// every published snapshot must keep `(obs.jog_gen, owner.lease_generation, rt.lease_generation)`
/// coherent with a single lease sample, and the subsequent release must transition cleanly to
/// lease `0` with bumped `jog_gen` (`LEASE_CHANGE`).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn publish_at_concurrent_disconnect_keeps_jog_gen_and_owner_lease_coherent() {
    let sup = Arc::new(ArmSupervisor::new(dm_cfg()));
    let conn = ConnectionHandle::from_ws_id(1).expect("valid ws conn handle");
    let g = {
        let mut inner = sup.inner().write().await;
        inner.register_live_connection(conn.id()).unwrap();
        inner.acquire_lease(conn.as_str()).unwrap()
    };
    assert_eq!(g, 1);

    let arm_disconnect = Arc::new(AtomicBool::new(false));
    let trigger_off_rt = Arc::new(AtomicBool::new(false));
    let off_rt_done = Arc::new(AtomicBool::new(false));
    let seq_at_hook = Arc::new(AtomicU64::new(0));

    let hooks = PersistTestHooks {
        before_publish: Some(Arc::new({
            let sup = Arc::clone(&sup);
            let arm_disconnect = Arc::clone(&arm_disconnect);
            let trigger_off_rt = Arc::clone(&trigger_off_rt);
            let off_rt_done = Arc::clone(&off_rt_done);
            let seq_at_hook = Arc::clone(&seq_at_hook);
            move || {
                if arm_disconnect.swap(false, Ordering::AcqRel) {
                    seq_at_hook.store(sup.hub().published_seq(), Ordering::Release);
                    trigger_off_rt.store(true, Ordering::Release);
                    while !off_rt_done.load(Ordering::Acquire) {
                        std::hint::spin_loop();
                    }
                }
            }
        })),
        ..PersistTestHooks::default()
    };

    let handle = sup
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(20)), hooks)
        .await
        .expect("start RT executor");

    // Wait for a clean pre-disconnect snapshot showing lease `g` active.
    let s0 = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == g && s.rt.lease_generation == g
    })
    .await;
    let jg_active = s0.obs.jog_gen;
    assert!(jg_active >= 1);

    // Off-RT thread waits for `before_publish` signal and injects `fence_ws_connection_immediate`.
    let disconnector = std::thread::spawn({
        let sup = Arc::clone(&sup);
        let trigger_off_rt = Arc::clone(&trigger_off_rt);
        let off_rt_done = Arc::clone(&off_rt_done);
        move || {
            while !trigger_off_rt.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            sup.fence_ws_connection_immediate(conn, g);
            off_rt_done.store(true, Ordering::Release);
        }
    });

    // Arm one-shot mid-publish disconnect injection.
    arm_disconnect.store(true, Ordering::Release);
    disconnector.join().expect("disconnector thread");

    let hook_seq = seq_at_hook.load(Ordering::Acquire);
    let snap_after_hook = wait_snap(&sup, Duration::from_secs(2), |s| s.meta.seq > hook_seq).await;

    // The snapshot published across the concurrent disconnect must be internally coherent:
    // `owner.lease_generation`, `rt.lease_generation`, and `obs.jog_gen` must agree on one lease.
    assert_eq!(
        snap_after_hook.owner.lease_generation, snap_after_hook.rt.lease_generation,
        "mid-publish disconnect tore owner.lease_generation ({}) vs rt.lease_generation ({}) at seq {}",
        snap_after_hook.owner.lease_generation,
        snap_after_hook.rt.lease_generation,
        snap_after_hook.meta.seq,
    );
    if snap_after_hook.owner.lease_generation == g {
        assert_eq!(
            snap_after_hook.obs.jog_gen, jg_active,
            "snapshot reporting active lease {g} must keep active jog_gen {jg_active}"
        );
    } else {
        assert_eq!(snap_after_hook.owner.lease_generation, 0);
        assert!(
            snap_after_hook.obs.jog_gen > jg_active,
            "snapshot reporting dropped lease 0 must already have bumped jog_gen above {jg_active}"
        );
    }
    assert!(
        !sup.internal_fault_fenced(),
        "mid-publish concurrent disconnect must not panic publish_at or trip internal fault fence"
    );

    // Subsequent release must cleanly publish the dropped lease and bumped jog_gen.
    let s_dropped = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == 0 && s.rt.lease_generation == 0
    })
    .await;
    assert!(
        s_dropped.obs.jog_gen > jg_active,
        "dropped lease snapshot must advance jog_gen above {jg_active} (got {})",
        s_dropped.obs.jog_gen
    );
    assert_eq!(s_dropped.obs.jog_cause.code.as_str(), "LEASE_CHANGE");
    assert!(!sup.internal_fault_fenced());

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

/// Item 2 (Major 1): A Stop requested AFTER the `BeforeTarget` checkpoint (`ctx.stop_generation == 0`,
/// `stop.applied() == 0`, `stop.current() == 1`) MUST NOT be read live by `check_admission` during
/// `consume_target_frame`: consumption succeeds under `ctx.stop_generation == 0` without bumping
/// `jog_gen`, while the pending Stop remains visible to the final output gate (`estop_gate().pending()`
/// / `stop.pending()`), and the next checkpoint applies the Stop, advancing `jog_gen` (`STOPPED`)
/// and releasing the retained jog target.
#[test]
fn stop_requested_after_before_target_checkpoint_handled_by_output_gate_not_admission() {
    let mut r = RtJogRig::default_dm();
    let obs0 = r.fill_obs(0.0);
    assert_eq!(obs0.stop_generation, 0);
    assert_eq!(r.stop.applied(), 0);
    assert_eq!(r.stop.current(), 0);
    let gen_before = obs0.jog_gen;

    let now = r.fx.now();
    // Capture CommitCtx at BeforeTarget BEFORE the off-RT stop arrives.
    let ctx = r.fx.ctx(now);
    assert_eq!(ctx.stop_generation, 0);

    let q = r.pose_offset(0.04);
    let jog_frame = r.build_jog_frame(&q, gen_before, 1, now, now + Duration::from_secs(1));
    assert_eq!(jog_frame.authority.stop_generation, 0);

    // Stop arrives AFTER BeforeTarget checkpoint and BEFORE consume_target_frame.
    assert_eq!(r.stop.request(), 1);
    assert_eq!(r.stop.current(), 1);
    assert_eq!(r.stop.applied(), 0);

    let res = r
        .fx
        .core
        .consume_target_frame_with_validity(&jog_frame, PolicyValidityBounds::default(), &ctx);
    assert_eq!(
        res,
        Ok(()),
        "Stop arriving after BeforeTarget must belong to output gate, not live-read admission refusal"
    );
    assert_eq!(
        r.fx.core.current_observation().jog_gen,
        gen_before,
        "jog_gen must not bump prematurely before the pending Stop is applied"
    );
    assert!(
        r.stop.pending() && r.fx.core.estop_gate().pending(),
        "unapplied urgent Stop must remain armed for the final output gate"
    );
    assert!(
        r.fx.core.servo_target.is_some(),
        "target admitted under checkpoint ctx remains retained until Stop applies"
    );

    // Next release checkpoint applies the pending Stop, releasing the retained jog target and
    // advancing jog_gen with cause STOPPED.
    let rep = r.fx.step();
    assert!(rep.stopped, "next checkpoint must apply the pending Stop");
    assert_eq!(r.stop.applied(), 1);
    assert!(
        r.fx.core.servo_target.is_none(),
        "applying pending Stop must release retained jog target"
    );
    let obs_after = r.fill_obs(0.04);
    assert!(
        obs_after.jog_gen > gen_before,
        "applying pending Stop must advance jog_gen above {gen_before}"
    );
    assert_eq!(obs_after.jog_cause.code.as_str(), "STOPPED");
}

/// Item 3 (Major 2): On scheduled Feetech, a failed/partial even slot rolls back positions/echo
/// AND preserves accepted `servo_settled_ticks` progress in `MotionBaseline` instead of zeroing it
/// with `fill(0)`, so the 2nd paid reached even slot finishes the servo reference cleanly.
#[test]
fn scheduled_feetech_failed_even_slot_preserves_accepted_settle_progress() {
    let mut rig = FeetechRig::new(&[0.0; 6]);
    let armed = rig.core.current_observation().jog_gen;

    // Idle even slot 0 initializes the Feetech motion baseline.
    rig.tick_slot(0);

    // Install a zero-change jog target so every paid even slot reports `reached == true`.
    let q_same = rig.core.commanded_positions.clone();
    rig.install_servo(&q_same, armed, 1);
    assert!(rig.core.servo_target.is_some());

    // Even slot 2 (paid): 1st paid reached slot -> servo_settled_ticks == 1, target still active.
    rig.sent_mask.store(rig.all_mask, Ordering::Release);
    rig.tick_slot(2);
    let obs_even1 = rig.core.current_observation();
    assert!(
        rig.core.servo_target.is_some(),
        "1st paid reached slot must keep servo_target active (settled_ticks == 1)"
    );
    assert!(
        rig.core.servo_settled_ticks.iter().all(|&t| t == 1),
        "expected servo_settled_ticks == 1 after 1st paid reached slot, got {:?}",
        rig.core.servo_settled_ticks
    );
    assert_eq!(
        obs_even1
            .jog_echo
            .map(|e| (e.armed, e.driven_seq, e.driven_reached)),
        Some((armed, 1, true))
    );

    // Even slot 4 (FAILED write: sent_mask = 0): rollback keeps positions, echo, AND settled_ticks == 1.
    rig.sent_mask.store(0, Ordering::Release);
    rig.tick_slot(4);
    let obs_failed = rig.core.current_observation();
    assert!(
        rig.core.servo_target.is_some(),
        "failed even slot must not finish servo_target"
    );
    assert_eq!(obs_failed.commanded_positions, obs_even1.commanded_positions);
    assert_eq!(obs_failed.jog_echo, obs_even1.jog_echo);
    assert!(
        rig.core.servo_settled_ticks.iter().all(|&t| t == 1),
        "failed even slot must restore accepted servo_settled_ticks == 1 instead of zeroing to {:?}",
        rig.core.servo_settled_ticks
    );

    // Even slot 6 (paid — 2nd paid reached slot): must finish the servo reference.
    rig.sent_mask.store(rig.all_mask, Ordering::Release);
    rig.tick_slot(6);
    let obs_even3 = rig.core.current_observation();
    assert!(
        rig.core.servo_target.is_none(),
        "2nd paid reached even slot must finish servo_target (settled_ticks={:?})",
        rig.core.servo_settled_ticks
    );
    assert!(
        !matches!(rig.core.safety.state(), SafetyState::Moving),
        "finished servo reference must clear SafetyState::Moving"
    );
    assert_eq!(
        obs_even3.jog_gen, armed,
        "normal settle must not advance jog_gen"
    );
}

/// Item 4 (Major 3): On scheduled Feetech, a jaw hardware overload detected on an ODD (non-write)
/// slot latches `gripper.stalled == true` immediately WITHOUT mutating `commanded_positions` out of
/// step with `jog_echo`, and the next paid EVEN slot moves the jaw cleanly toward/to the hold
/// position without tripping `feetech_step_within_limits`.
#[test]
fn scheduled_feetech_odd_slot_jaw_overload_keeps_commanded_paired_with_echo() {
    let mut initial = [0.0f32; 6];
    let g = 5usize; // SO-ARM101 gripper joint index
    initial[g] = 0.50;
    let mut rig = FeetechRig::new(&initial);
    assert_eq!(rig.core.config.gripper_index(), Some(g));
    let armed = rig.core.current_observation().jog_gen;

    // Idle even slot 0 initializes the Feetech motion baseline.
    rig.tick_slot(0);

    // Paid even slot 2: move arm J0 and jaw slightly so commanded[g] advances with driven_seq == 1.
    let mut q1 = initial.to_vec();
    q1[0] = 0.05;
    q1[g] = initial[g] + 0.01;
    rig.install_servo(&q1, armed, 1);
    rig.sent_mask.store(rig.all_mask, Ordering::Release);
    rig.tick_slot(2);
    let obs_even = rig.core.current_observation();
    assert!(
        obs_even.commanded_positions[g] > initial[g],
        "paid even slot 2 must advance gripper commanded position"
    );
    assert!(
        obs_even.commanded_positions[0] > 0.0,
        "paid even slot 2 must advance arm commanded position"
    );
    assert_eq!(
        obs_even.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1))
    );

    // Odd slot 3: inject jaw hardware overload (bit 0x20) with measured jaw lagging 0.10 rad behind.
    let hold_q = obs_even.commanded_positions[g] - 0.10;
    {
        let mut q = rig.q_state.lock().unwrap();
        q[g] = hold_q;
    }
    {
        let mut st = rig.motor_status.lock().unwrap();
        st[g] = 0x20;
    }
    rig.tick_slot(3);
    let obs_odd = rig.core.current_observation();
    assert!(
        obs_odd
            .gripper
            .as_ref()
            .expect("gripper observation present on so_arm101")
            .stalled,
        "jaw hardware overload must latch gripper.stalled immediately on odd slot 3"
    );
    assert_eq!(
        obs_odd.commanded_positions, obs_even.commanded_positions,
        "odd slot jaw overload must NOT mutate commanded_positions out of step with paid bus write and echo"
    );
    assert_eq!(
        obs_odd.jog_echo, obs_even.jog_echo,
        "odd slot must keep jog_echo paired with the accepted even slot"
    );

    // Paid even slot 4: jaw moves cleanly toward/to hold_q without tripping feetech_step_within_limits,
    // while arm J0 also continues stepping cleanly paired with the even slot's echo.
    rig.sent_mask.store(rig.all_mask, Ordering::Release);
    rig.tick_slot(4);
    let obs_even4 = rig.core.current_observation();
    assert!(
        obs_even4.commanded_positions[g] < obs_even.commanded_positions[g],
        "paid even slot 4 must move jaw commanded position toward hold_q ({hold_q}); stayed at {} (was {})",
        obs_even4.commanded_positions[g],
        obs_even.commanded_positions[g]
    );
    assert!(
        obs_even4.commanded_positions[g] >= hold_q - 1e-4,
        "paid even slot 4 must not overshoot below hold_q ({hold_q}); got {}",
        obs_even4.commanded_positions[g]
    );
    assert!(
        obs_even4.commanded_positions[0] > obs_even.commanded_positions[0],
        "paid even slot 4 must not trip feetech_step_within_limits and roll back arm motion"
    );
    assert_eq!(
        obs_even4.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "paid even slot 4 must stay paired with the even slot's jog_echo"
    );
}

/// Item 5 (Minor 1): A classified lease-required non-servo WS command (`/api/v1/safety/clear_fault`)
/// carrying a parseable top-level `jog.armed` MUST receive `reply["jog"]` on lease rejection
/// (`seq: 9` preserved; `seq: 0` normalized to `null`), and a wrong-generation frame MUST NOT
/// abort the active lease holder's ongoing jog gesture.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn non_servo_command_with_top_level_jog_armed_tagged_on_lease_reject() {
    let mut rig = WsJogRig::default_dm().await;
    let s0 = rig.latest();
    let (armed, sg, ep) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.epoch_id);

    // Start an active jog gesture (`seq = 1`) on the legitimate lease holder.
    let q1 = rig.pose_offset(0.04);
    send(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": rig.gen, "epoch_id": ep, "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed, "stop_generation": sg, "seq": 1 },
            "positions": q1,
        }),
    )
    .await;
    let s_echo1 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == rig.gen && e.armed == armed && e.driven_seq == 1)
    })
    .await;
    let seq_before = s_echo1.meta.seq;

    let mut failures: Vec<String> = Vec::new();

    // (a) Wrong-generation non-servo command with valid `jog.seq = 9`.
    let reply_valid_seq = ws_reply(
        &mut rig.ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": 999_999u64,
            "epoch_id": ep,
            "path": "/api/v1/safety/clear_fault",
            "body": {},
            "jog": { "armed": armed, "seq": 9 },
        }),
        &["command_reject"],
    )
    .await;
    assert_eq!(reply_valid_seq["code"], "LEASE_LOST", "{reply_valid_seq}");
    let want_valid = json!({ "armed": armed, "seq": 9 });
    if reply_valid_seq["jog"] != want_valid {
        failures.push(format!(
            "valid seq=9 lease reject: expected reply.jog={want_valid}, got {} (reply={reply_valid_seq})",
            reply_valid_seq["jog"]
        ));
    }

    // (b) Wrong-generation non-servo command with invalid `jog.seq = 0` -> expects `seq: null`.
    let reply_zero_seq = ws_reply(
        &mut rig.ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": 999_999u64,
            "epoch_id": ep,
            "path": "/api/v1/safety/clear_fault",
            "body": {},
            "jog": { "armed": armed, "seq": 0 },
        }),
        &["command_reject"],
    )
    .await;
    assert_eq!(reply_zero_seq["code"], "LEASE_LOST", "{reply_zero_seq}");
    let want_zero = json!({ "armed": armed, "seq": Value::Null });
    if reply_zero_seq["jog"] != want_zero {
        failures.push(format!(
            "seq=0 lease reject: expected reply.jog={want_zero}, got {} (reply={reply_zero_seq})",
            reply_zero_seq["jog"]
        ));
    }

    // Unauthorized wrong-generation frames MUST NOT abort the active lease holder's gesture.
    let s_after = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= seq_before + 3
    })
    .await;
    assert_eq!(
        s_after.obs.jog_gen, armed,
        "wrong-generation non-servo command must not abort active lease holder's gesture"
    );

    let q2 = rig.pose_offset(0.07);
    send(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": rig.gen, "epoch_id": ep, "sequence_id": next_seq(),
            "model_rev": rig.model_rev,
            "jog": { "armed": armed, "stop_generation": sg, "seq": 2 },
            "positions": q2,
        }),
    )
    .await;
    let s_echo2 = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs
            .jog_echo
            .is_some_and(|e| e.lease_generation == rig.gen && e.armed == armed && e.driven_seq == 2)
    })
    .await;
    assert_eq!(s_echo2.obs.jog_gen, armed);

    rig.shutdown().await;
    assert!(
        failures.is_empty(),
        "missing/wrong jog tag on non-servo lease rejection:\n{}",
        failures.join("\n")
    );
}

/// Item 6 (Minor 2): On scheduled Feetech, after a paid jog even slot sets `jog_echo` (`seq = 1`),
/// installing a non-jog servo target (`jog_armed = 0, jog_seq = 0`) and running a paid even slot
/// MUST advance `commanded_positions` AND clear `jog_echo` (and the Feetech baseline echo) to `None`.
#[test]
fn paid_non_jog_feetech_write_clears_baseline_echo() {
    let mut rig = FeetechRig::new(&[0.0; 6]);
    let armed = rig.core.current_observation().jog_gen;

    // Idle even slot 0 initializes the Feetech motion baseline.
    rig.tick_slot(0);

    // Paid even slot 2 with jog target `seq = 1`.
    let mut q1 = vec![0.0f32; rig.dof];
    q1[0] = 0.04;
    rig.install_servo(&q1, armed, 1);
    rig.sent_mask.store(rig.all_mask, Ordering::Release);
    rig.tick_slot(2);
    let obs_jog = rig.core.current_observation();
    assert!(obs_jog.commanded_positions[0] > 0.0);
    assert_eq!(
        obs_jog.jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "paid jog even slot must set jog_echo"
    );

    // Install a non-jog servo target changing position, then run paid even slot 4.
    let mut q2 = vec![0.0f32; rig.dof];
    q2[0] = 0.09;
    rig.install_servo(&q2, 0, 0);
    rig.sent_mask.store(rig.all_mask, Ordering::Release);
    rig.tick_slot(4);
    let obs_non_jog = rig.core.current_observation();
    assert!(
        obs_non_jog.commanded_positions[0] > obs_jog.commanded_positions[0],
        "paid non-jog even slot must advance commanded_positions"
    );
    assert!(
        obs_non_jog.jog_echo.is_none(),
        "paid non-jog Feetech write must clear jog_echo instead of keeping stale {:?}",
        obs_non_jog.jog_echo
    );

    // A subsequent failed even slot 6 must also keep jog_echo as None (confirming baseline echo
    // itself was cleared, not resurrected on rollback).
    let mut q3 = vec![0.0f32; rig.dof];
    q3[0] = 0.14;
    rig.install_servo(&q3, 0, 0);
    rig.sent_mask.store(0, Ordering::Release);
    rig.tick_slot(6);
    let obs_rollback = rig.core.current_observation();
    assert_eq!(obs_rollback.commanded_positions, obs_non_jog.commanded_positions);
    assert!(
        obs_rollback.jog_echo.is_none(),
        "rollback after paid non-jog write must keep jog_echo as None (got {:?})",
        obs_rollback.jog_echo
    );
}
