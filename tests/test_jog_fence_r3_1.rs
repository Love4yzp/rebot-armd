//! Red-first regression suite for the B1 r3.1 review findings (items 1–6).
//!
//! All 6 tests compile against `5be538e5` using only public/testing APIs, fail on
//! `5be538e5` for the exact bug of each finding, and remain valid once Fixes 1–6 land.

#[path = "common/mod.rs"]
mod common;

use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::model::{ArmConfig, ArmObservation};
use armd::rt_core::broker::{Authority, BootId, Broker, Capacities};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::ids::ArmId;
use armd::rt_core::mailbox::{PolicyValidityBounds, TargetFrame, MAX_DOF};
use armd::rt_core::ops::{PlanSlot, ReleaseFixture};
use armd::rt_core::publish::Snapshot;
use armd::rt_core::requests::lease::ConnectionHandle;
use armd::rt_core::urgent::StopRequests;
use armd::supervisor::targets::{servo_stream, ServoStream, TargetPort};
use armd::supervisor::ActiveLease;
use armd::{create_router, ArmSupervisor, OperatorAuth, SupervisorInner};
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
        let kin_hash = inner.core.hub().kin_model().active_kin_hash();
        if kin_hash != 0 {
            inner.core.hub().kin_model().set_hash_for_test(kin_hash);
        }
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

/// Item 1 (Blocker 1): A concurrent disconnect injected mid-`publish_at` (via
/// `PersistTestHooks::before_publish`, executed off-RT on a helper thread while `publish_at`
/// is in progress) MUST NOT tear the published snapshot or panic `assert_jog_key_synced_with_lease`:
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

/// B1 r4.1 Item 3: The test-build jog-key oracle must compare against the reconciled lease sample
/// (or RT-owned state only) and never resample live lease expiry or off-RT disconnect atomics,
/// while still panicking if RT-owned authority (`stop_gen`) diverges without reconciliation.
#[tokio::test]
async fn jog_key_oracle_uses_reconciled_lease_sample_and_catches_unreconciled_stop_gen() {
    // (a) Lease expiry after reconciliation must not panic `assert_jog_key_synced_with_lease`
    //     or `assert_jog_key_synced_rt`.
    {
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 30,
            ..ArmConfig::rebot_dm()
        });
        inner.register_live_connection(1).expect("register live conn");
        let lease = inner.acquire_lease(CONN).expect("acquire lease");
        let _ = inner.publish_at(0.0, 1, false);
        inner.assert_jog_key_synced_with_lease(lease);
        inner.assert_jog_key_synced_rt();

        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(
            inner.current_active_lease_gen(),
            0,
            "lease must be expired by live clock"
        );
        inner.assert_jog_key_synced_with_lease(lease);
        inner.assert_jog_key_synced_rt();

        // Reconciling the expiry (`seen.lease == 0`, `last_zeroed_lease_gen == lease`) must also
        // pass `assert_jog_key_synced_rt` without false-panicking.
        let _ = inner.publish_at(0.05, 2, false);
        inner.assert_jog_key_synced_with_lease(0);
        inner.assert_jog_key_synced_rt();

        // Injecting a new lease (`0 -> lease + 1`) WITHOUT reconciling must panic `assert_jog_key_synced_rt`.
        let lease2 = lease + 1;
        inner.active_lease = Some(ActiveLease {
            client_id: CONN.to_string(),
            generation: lease2,
            label: String::new(),
            acquired_at: Instant::now(),
            last_valid_motion_instant: None,
        });
        let panicked_reacquire = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            inner.assert_jog_key_synced_rt();
        }))
        .is_err();
        assert!(
            panicked_reacquire,
            "assert_jog_key_synced_rt must panic on unreconciled 0 -> {lease2} lease acquisition after expiry"
        );
    }

    // (b) Off-RT disconnect fence atomic mutated after reconciliation must not panic
    //     `assert_jog_key_synced_with_lease` or `assert_jog_key_synced_rt`.
    let sup = ArmSupervisor::new(dm_cfg());
    let conn = ConnectionHandle::from_ws_id(1).expect("valid ws conn handle");
    let mut inner = sup.inner().write().await;
    inner.register_live_connection(conn.id()).expect("register live conn");
    let lease = inner.acquire_lease(conn.as_str()).expect("acquire lease");
    let _ = inner.publish_at(0.0, 1, false);
    inner.assert_jog_key_synced_with_lease(lease);
    inner.assert_jog_key_synced_rt();

    // Write guard is held, so `fence_ws_connection_immediate` only sets off-RT disconnect
    // atomics (`atomic_fenced_lease_gen` and `closed_bitset`) without running RT reconciliation.
    sup.fence_ws_connection_immediate(conn, lease);
    assert!(sup.atomic_fenced_lease_gen() >= lease);
    assert_eq!(inner.current_active_lease_gen(), 0);
    inner.assert_jog_key_synced_with_lease(lease);
    inner.assert_jog_key_synced_rt();

    // (c) Mutating `stop_gen` without reconciling must still panic `assert_jog_key_synced_rt`.
    inner.stop_gen.fetch_max(1, Ordering::SeqCst);
    let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        inner.assert_jog_key_synced_rt();
    }))
    .is_err();
    assert!(
        panicked,
        "assert_jog_key_synced_rt must panic when stop_gen advances without reconciliation"
    );

    // (d) Fresh unreconciled `0 -> 1` lease acquisition (`seen.lease == 0`, `active_lease == Some(1)`)
    //     must panic `assert_jog_key_synced_rt`.
    {
        let mut fresh = SupervisorInner::new(dm_cfg());
        fresh.register_live_connection(1).expect("register live conn");
        let _ = fresh.publish_at(0.0, 1, false);
        fresh.assert_jog_key_synced_rt();

        let new_gen = 1;
        fresh.active_lease = Some(ActiveLease {
            client_id: CONN.to_string(),
            generation: new_gen,
            label: String::new(),
            acquired_at: Instant::now(),
            last_valid_motion_instant: None,
        });
        let panicked_grant = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            fresh.assert_jog_key_synced_rt();
        }))
        .is_err();
        assert!(
            panicked_grant,
            "assert_jog_key_synced_rt must panic on unreconciled 0 -> {new_gen} lease acquisition"
        );
    }
}
