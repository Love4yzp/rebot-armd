//! Red-first integration tests for jog ingress r5 (P1 refusal authority & P2 sequence isolation):
//!
//! 1. `rt_unready_model_refuses_matching_active_hash_with_model_stale` (P1a)
//! 2. `ws_jog_model_stale_and_calibration_busy_decided_by_rt_and_malformed_during_calib` (P1b)
//! 3. `ws_routing_refusals_tag_without_posting_abort` (P1b)
//! 4. `jog_frames_ignore_and_preserve_ordinary_sequence_watermark` (P2)
//! 5. `rt_armed_jog_with_zero_kin_hash_refused_and_fenced` (r5.1 Major 1)
//! 6. `future_stop_precedes_every_servo_ingress_refusal_without_abort` (r5.2 Item 1)
//! 7. `ws_mailbox_regressive_pending_jog_seq_refused_invalid_jog_and_aborts_gesture` (r5.3)

#[path = "common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::auth::OperatorGrant;
use armd::model::ArmObservation;
use armd::rt_core::broker::{Authority, BootId, Broker, Capacities};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::ids::ArmId;
use armd::rt_core::mailbox::{PolicyValidityBounds, TargetFrame, MAX_DOF};
use armd::rt_core::ops::{CommitCtx, PlanSlot, ReleaseFixture};
use armd::rt_core::publish::Snapshot;
use armd::rt_core::requests::config::{
    CalibrationTxnKind, ConfigAuthContext, ConfigReply, ConfigRequest,
};
use armd::rt_core::urgent::StopRequests;
use armd::supervisor::targets::{servo_stream, ServoStream};
use armd::supervisor::AdmissionStamp;
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth, SupervisorInner};
use common::{controller, rpc, send, ws_reply, TestSocket};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

const CONN: &str = "connection:1";
const BOOT: BootId = BootId(0xB505);
const INSPECT: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];

static NEXT_REQ: AtomicU64 = AtomicU64::new(60_000);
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

fn alternate_model_rev(live: &str) -> &'static str {
    if live == "deadbeef00000001" {
        "deadbeef00000002"
    } else {
        "deadbeef00000001"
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
                s.obs.safety_state.clone(),
                s.obs.epoch_id,
                s.obs.stop_generation,
                s.obs.jog_gen,
                s.obs.jog_cause.code.as_str().to_string(),
                s.obs.jog_echo,
                s.owner.calibration_busy,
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

struct RtJogRig {
    fx: ReleaseFixture<SupervisorInner>,
    _broker: Broker<PlanSlot>,
    stop: StopRequests,
    _stream: ServoStream,
    gen: u64,
    next_seq: u64,
}

impl RtJogRig {
    fn default_dm() -> Self {
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        });
        inner.rt_executor_owned = true;
        inner
            .register_live_connection(1)
            .expect("register live conn");
        inner.tick(0.02);
        {
            let st = inner.current_admission_stamp();
            let adm = inner.check_admission(st).expect("enable torque admission");
            SupervisorInner::enable_torque(adm).expect("enable torque");
        }
        let gen = inner.acquire_lease(CONN).expect("acquire lease");
        {
            let st = inner.current_admission_stamp();
            let adm = inner
                .check_admission(st)
                .expect("authorize servo admission");
            SupervisorInner::authorize_servo_stream(adm, gen).expect("authorize servo stream");
        }
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.commanded_velocities = vec![0.0; INSPECT.len()];
        inner.commanded_accelerations = vec![0.0; INSPECT.len()];
        inner.recompute_active_kin_hash_for_test();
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
            stop_generation: self.stop.current(),
            config_revision: self.fx.core.workspace_revision,
            parent_generation: 0,
        }
    }

    fn pose_offset(&self, dq0: f32) -> Vec<f32> {
        let mut q = self.fx.core.commanded_positions.clone();
        q[0] += dq0;
        q
    }

    fn build_jog_frame(
        &mut self,
        q_slice: &[f32],
        kin_hash: u64,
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
            kin_hash,
            jog_armed,
            jog_seq,
        }
    }

    fn consume_at(&mut self, frame: &TargetFrame, now: Instant) -> Result<(), &'static str> {
        let ctx = CommitCtx {
            arm: ArmId::LOCAL,
            boot: BOOT,
            now,
            stop_generation: self.stop.current(),
        };
        self.fx
            .core
            .consume_target_frame_with_validity(frame, PolicyValidityBounds::default(), &ctx)
            .map_err(|r| r.code)
    }

    fn jog_snapshot(&mut self) -> (u64, String) {
        let mut obs = ArmObservation::blank_rt();
        self.fx.core.fill_observation(0.0, &mut obs);
        (obs.jog_gen, obs.jog_cause.code.as_str().to_string())
    }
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
    async fn start(cfg: ArmConfig) -> Self {
        Self::start_with_hooks(cfg, PersistTestHooks::default()).await
    }

    async fn start_with_hooks(cfg: ArmConfig, hooks: PersistTestHooks) -> Self {
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.inner().write().await.motion_frame_timeout = Duration::from_secs(5);
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(10)),
                hooks,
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

    async fn default_dm() -> Self {
        Self::start(dm_cfg(None)).await
    }

    fn latest(&self) -> Arc<Snapshot> {
        self.sup.hub().latest().expect("executor snapshot")
    }

    fn pose_offset(&self, dq0: f32) -> Vec<f32> {
        let mut q = self.latest().obs.commanded_positions.clone();
        q[0] += dq0;
        q
    }

    fn build_jog(
        &self,
        q: &[f32],
        armed: u64,
        jog_seq: u32,
        stop_gen: u64,
        model_rev: &str,
        sequence_id: Option<u64>,
    ) -> Value {
        let mut v = json!({
            "type": "servo",
            "generation": self.gen,
            "epoch_id": self.latest().obs.epoch_id,
            "model_rev": model_rev,
            "jog": { "armed": armed, "stop_generation": stop_gen, "seq": jog_seq },
            "positions": q,
        });
        if let Some(seq) = sequence_id {
            v["sequence_id"] = json!(seq);
        }
        v
    }

    async fn shutdown(self) {
        let h = self.handle;
        tokio::task::spawn_blocking(move || h.stop_and_join())
            .await
            .unwrap();
    }
}

/// Test 1 (P1a — RT ready-hash requirement):
/// - Sub-case A: `rt_executor_owned == true`, `active_kin_hash == H != 0`, lease active,
///   but `kin_model` has `ready_kin_hash == 0` (`rev_for(H).is_none()`). Consuming a jog frame
///   with `kin_hash == H` must return `Err("MODEL_STALE")`, advance `jog_gen` by 1 with cause
///   `"MODEL_STALE"`, and install no `servo_target`.
/// - Sub-case B: Model becomes ready for `H` (`set_hash_for_test(H)`), `jog_seq = 1` installs
///   `servo_target`, then readiness drops back to 0 while `active_kin_hash` remains `H`.
///   Consuming `jog_seq = 2` with `kin_hash == H` must return `Err("MODEL_STALE")`, advance
///   `jog_gen` by 1 with cause `"MODEL_STALE"`, and release the retained `servo_target`.
#[test]
fn rt_unready_model_refuses_matching_active_hash_with_model_stale() {
    let mut rig = RtJogRig::default_dm();
    let h = rig.kin_hash();
    assert!(rig.fx.core.rt_executor_owned);
    assert!(
        rig.fx.core.core.hub().kin_model().rev_for(h).is_none(),
        "precondition: model must start unready (ready_kin_hash == 0)"
    );

    // --- Sub-case A: active_kin_hash matches H, but ready_kin_hash == 0 ---
    let now = Instant::now();
    let (armed_a, _) = rig.jog_snapshot();
    let q1 = rig.pose_offset(0.03);
    let f_a = rig.build_jog_frame(&q1, h, armed_a, 1, now, now + Duration::from_secs(1));

    let err_a = rig
        .consume_at(&f_a, now)
        .expect_err("unready kin_model must refuse matching active_kin_hash with MODEL_STALE");
    assert_eq!(err_a, "MODEL_STALE");

    let (gen_after_a, cause_a) = rig.jog_snapshot();
    assert_eq!(gen_after_a, armed_a + 1);
    assert_eq!(cause_a, "MODEL_STALE");
    assert!(
        rig.fx.core.servo_target.is_none(),
        "refused unready jog frame must not install servo_target"
    );

    // --- Sub-case B: ready model installs jog_seq=1, then readiness drops before jog_seq=2 ---
    let (armed_b, _) = rig.jog_snapshot();
    rig.fx.core.core.hub().kin_model().set_hash_for_test(h);
    assert!(
        rig.fx.core.core.hub().kin_model().rev_for(h).is_some(),
        "model must be ready after set_hash_for_test(H)"
    );

    let f_b1 = rig.build_jog_frame(&q1, h, armed_b, 1, now, now + Duration::from_secs(1));
    assert_eq!(rig.consume_at(&f_b1, now), Ok(()));
    assert!(
        rig.fx.core.servo_target.is_some(),
        "ready model must install servo_target for jog_seq=1"
    );
    assert_eq!(rig.jog_snapshot().0, armed_b);

    // Drop readiness to 0 while keeping active_kin_hash == H on both owner and hub.
    {
        let kin = rig.fx.core.core.hub().kin_model();
        kin.set_hash_for_test(0);
        kin.publish_active_kin_hash(h);
        assert_eq!(kin.active_kin_hash(), h);
        assert!(kin.rev_for(h).is_none());
    }

    let q2 = rig.pose_offset(0.06);
    let f_b2 = rig.build_jog_frame(&q2, h, armed_b, 2, now, now + Duration::from_secs(1));
    let err_b = rig
        .consume_at(&f_b2, now)
        .expect_err("dropping model readiness before consumption must refuse with MODEL_STALE");
    assert_eq!(err_b, "MODEL_STALE");

    let (gen_after_b, cause_b) = rig.jog_snapshot();
    assert_eq!(gen_after_b, armed_b + 1);
    assert_eq!(cause_b, "MODEL_STALE");
    assert!(
        rig.fx.core.servo_target.is_none(),
        "retained servo_target must be released when readiness drops before consumption"
    );
}

/// Test 2 (P1b — RT owns `MODEL_STALE` & `CALIBRATION_BUSY`; malformed positions during calib):
/// - Sub-case A (`MODEL_STALE` from RT): syntactically valid mismatched 16-char lowercase hex
///   `model_rev` reaches RT -> tagged `servo_reject` with `code == "MODEL_STALE"`,
///   `obs.jog_gen == armed + 1`, `obs.jog_cause.code == "MODEL_STALE"`, retained target released.
/// - Sub-case B (`CALIBRATION_BUSY` from RT): active calibration txn + valid jog frame reaches RT
///   -> tagged `servo_reject` with `reason == "calibration_busy"`, `obs.jog_gen == armed2 + 1`,
///   `obs.jog_cause.code == "CALIBRATION_BUSY"`, no retained motion.
/// - Sub-case C (malformed positions during calibration): jog-tagged frame with malformed
///   `positions` during calibration returns positions parse error directly (not `calibration_busy`)
///   and advances `jog_gen` via `INGRESS_REFUSED`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_jog_model_stale_and_calibration_busy_decided_by_rt_and_malformed_during_calib() {
    let mut rig = WsJogRig::start(dm_cfg(Some(0.20))).await;

    // --- Sub-case A: MODEL_STALE decided by RT ---
    let s0 = rig.latest();
    let (armed1, sg0, q0) = (
        s0.obs.jog_gen,
        s0.obs.stop_generation,
        s0.obs.commanded_positions[0],
    );
    let q_move = rig.pose_offset(0.25);
    let msg_a1 = rig.build_jog(&q_move, armed1, 1, sg0, &rig.model_rev, Some(next_seq()));
    send(&mut rig.ws, msg_a1).await;

    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| {
            e.lease_generation == rig.gen && e.armed == armed1 && e.driven_seq == 1
        }) && s.obs.commanded_positions[0] > q0 + 0.002
    })
    .await;

    let stale_rev = alternate_model_rev(&rig.model_rev);
    let msg_a2 = rig.build_jog(&q_move, armed1, 2, sg0, stale_rev, Some(next_seq()));
    let rej_a = ws_reply(&mut rig.ws, msg_a2, &["servo_reject"]).await;
    assert_eq!(
        rej_a["jog"],
        json!({"armed": armed1, "seq": 2}),
        "MODEL_STALE reply must carry jog tag: {rej_a}"
    );
    assert_eq!(
        rej_a["code"].as_str(),
        Some("MODEL_STALE"),
        "MODEL_STALE must come from RT with code=MODEL_STALE: {rej_a}"
    );
    assert_eq!(rej_a["reason"].as_str(), Some("model_stale"), "{rej_a}");

    let post_a = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed1 + 1
    })
    .await;
    assert_eq!(
        post_a.obs.jog_cause.code.as_str(),
        "MODEL_STALE",
        "jog_cause must be RT MODEL_STALE, not INGRESS_REFUSED"
    );
    assert_eq!(post_a.obs.stop_generation, sg0);

    // Retained jog target must be released and stop short of q_move.
    let settled_a = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= post_a.meta.seq + 3 && s.obs.velocities.iter().all(|v| v.abs() < 1e-4)
    })
    .await;
    assert!(
        settled_a.obs.commanded_positions[0] < q_move[0] - 0.10,
        "retained target should have been released mid-move (pos={}, target={})",
        settled_a.obs.commanded_positions[0],
        q_move[0]
    );
    let hold_a = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= settled_a.meta.seq + 3
    })
    .await;
    assert!(
        (hold_a.obs.commanded_positions[0] - settled_a.obs.commanded_positions[0]).abs() < 1e-4,
        "released jog target must not keep moving"
    );

    // --- Sub-case B: CALIBRATION_BUSY decided by RT ---
    let s_b0 = rig.latest();
    let (armed2, sg2, ep2) = (s_b0.obs.jog_gen, s_b0.obs.stop_generation, s_b0.obs.epoch_id);
    let q_hold = s_b0.obs.commanded_positions.clone();

    // Arm gesture armed2 at current pose so it echoes and settles cleanly before CameraApply.
    let msg_b1 = rig.build_jog(&q_hold, armed2, 1, sg2, &rig.model_rev, Some(next_seq()));
    send(&mut rig.ws, msg_b1).await;
    let echoed_b = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| {
            e.lease_generation == rig.gen
                && e.armed == armed2
                && e.driven_seq == 1
                && e.positions() == q_hold.as_slice()
        }) && s.obs.velocities.iter().all(|v| v.abs() < 1e-4)
    })
    .await;
    // Let finish_servo_reference settle servo_target (2 ticks) while gesture armed2 stays live.
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= echoed_b.meta.seq + 3
    })
    .await;
    assert_eq!(rig.latest().obs.jog_gen, armed2);

    let conn_num: u64 = rig
        .conn_id
        .strip_prefix("connection:")
        .expect("connection:<id>")
        .parse()
        .expect("numeric conn id");
    let txn_id = 77_501u64;
    let adm = AdmissionStamp {
        stop_gen: sg2,
        estop_epoch: ep2,
        lease_gen: rig.gen,
        connection_id: conn_num,
        request_id: next_req(),
    };
    let began = rig
        .sup
        .dispatch_config_request(ConfigRequest::BeginCalibrationTxn {
            txn_id,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((s_b0.owner.lease_owner.unwrap(), rig.gen)),
            },
            operator_grant: OperatorGrant::unenforced(),
            expected_epoch: ep2,
            expected_stop_gen: sg2,
            kind: CalibrationTxnKind::CameraApply {
                require_kinematics_disarmed: false,
                dry_run: false,
            },
        })
        .await;
    assert!(
        matches!(began, Ok(ConfigReply::CalibrationTxnBegan(Ok(_)))),
        "BeginCalibrationTxn must succeed"
    );
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.owner.calibration_busy
    })
    .await;

    let q_b2 = rig.pose_offset(0.08);
    let msg_b2 = rig.build_jog(&q_b2, armed2, 2, sg2, &rig.model_rev, Some(next_seq()));
    let rej_b = ws_reply(&mut rig.ws, msg_b2, &["servo_reject"]).await;
    assert_eq!(rej_b["reason"].as_str(), Some("calibration_busy"), "{rej_b}");
    assert_eq!(
        rej_b["jog"],
        json!({"armed": armed2, "seq": 2}),
        "CALIBRATION_BUSY reply must carry jog tag: {rej_b}"
    );

    let post_b = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed2 + 1
    })
    .await;
    assert_eq!(
        post_b.obs.jog_cause.code.as_str(),
        "CALIBRATION_BUSY",
        "jog_cause must be RT CALIBRATION_BUSY, not INGRESS_REFUSED/SUBMIT_REFUSED"
    );
    assert_eq!(post_b.obs.stop_generation, sg2);
    let after_b = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= post_b.meta.seq + 3
    })
    .await;
    assert!(
        after_b.obs.velocities.iter().all(|v| v.abs() < 1e-4)
            && (after_b.obs.commanded_positions[0] - q_hold[0]).abs() < 1e-4,
        "CALIBRATION_BUSY must leave no active motion target"
    );

    // --- Sub-case C: malformed positions during calibration returns positions error directly ---
    let s_c = rig.latest();
    let (armed3, sg3, ep3) = (s_c.obs.jog_gen, s_c.obs.stop_generation, s_c.obs.epoch_id);
    assert!(s_c.owner.calibration_busy);

    let bad_pos_msg = json!({
        "type": "servo",
        "generation": rig.gen,
        "epoch_id": ep3,
        "model_rev": rig.model_rev,
        "jog": { "armed": armed3, "stop_generation": sg3, "seq": 1 },
        "positions": "bad",
    });
    let rej_c = ws_reply(&mut rig.ws, bad_pos_msg, &["servo_reject"]).await;
    assert_eq!(
        rej_c["jog"],
        json!({"armed": armed3, "seq": 1}),
        "malformed-positions reply must carry jog tag: {rej_c}"
    );
    assert_ne!(
        rej_c["reason"].as_str(),
        Some("calibration_busy"),
        "malformed jog positions during calibration must not return calibration_busy: {rej_c}"
    );
    assert_ne!(
        rej_c["code"].as_str(),
        Some("CALIBRATION_BUSY"),
        "malformed jog positions during calibration must not return CALIBRATION_BUSY: {rej_c}"
    );
    assert_eq!(
        rej_c["code"].as_str(),
        Some("INVALID_COMMAND"),
        "malformed jog positions must return INVALID_COMMAND directly: {rej_c}"
    );

    let post_c = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed3 + 1
    })
    .await;
    assert_eq!(post_c.obs.jog_cause.code.as_str(), "INGRESS_REFUSED");
    assert_eq!(post_c.obs.stop_generation, sg3);

    let ended = rig
        .sup
        .dispatch_config_request(ConfigRequest::EndCalibrationTxn {
            txn_id,
            force_reconcile: false,
        })
        .await;
    assert!(
        matches!(ended, Ok(ConfigReply::CalibrationTxnEnded(_))),
        "EndCalibrationTxn must succeed"
    );
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        !s.owner.calibration_busy
    })
    .await;

    rig.shutdown().await;
}

/// Test 3 (P1b — routing refusals tag replies WITHOUT posting an off-RT abort):
/// - Path A (`OWNER_LEGACY` / `not_rt_executor`): live lease + `(armed, lease_gen)` published on
///   `JogFence`; jog-tagged frame returns tagged `servo_reject { reason: "not_rt_executor" }` and
///   subsequent supervisor tick observes NO posted abort (`jog_gen` unchanged).
/// - Path B (`INTERNAL_FAULT` / SAFE-HOLD): live RT executor + active lease + latched internal
///   fault fence; jog-tagged frame returns tagged `command_reject { code: "INTERNAL_FAULT" }` and
///   subsequent RT ticks observe NO posted abort (`jog_gen` unchanged).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_routing_refusals_tag_without_posting_abort() {
    // --- Path A: OWNER_LEGACY (`not_rt_executor`) ---
    {
        let sup = Arc::new(ArmSupervisor::new(dm_cfg(None)));
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let router = create_router(sup.clone(), OperatorAuth::disabled());
        tokio::spawn(async move {
            axum::serve(listener, router).await.unwrap();
        });

        let (mut ws, gen) = controller(addr).await;
        // Reconcile jog_gen with the active lease so JogFence holds (armed_leg, gen).
        let (armed_leg, sg_leg, ep_leg, q_leg) = {
            let mut inner = sup.inner().write().await;
            inner.tick(0.02);
            let obs = inner.current_observation();
            (
                obs.jog_gen,
                obs.stop_generation,
                obs.epoch_id,
                obs.commanded_positions,
            )
        };
        assert_eq!(sup.hub().jog_fence().current(), armed_leg);

        let rej = ws_reply(
            &mut ws,
            json!({
                "type": "servo",
                "generation": gen,
                "epoch_id": ep_leg,
                "sequence_id": next_seq(),
                "model_rev": "deadbeef00000001",
                "jog": { "armed": armed_leg, "stop_generation": sg_leg, "seq": 7 },
                "positions": q_leg,
            }),
            &["servo_reject"],
        )
        .await;
        assert_eq!(rej["reason"].as_str(), Some("not_rt_executor"), "{rej}");
        assert_eq!(
            rej["jog"],
            json!({"armed": armed_leg, "seq": 7}),
            "OWNER_LEGACY refusal must still tag jog reply: {rej}"
        );

        // Reconcile on the owner: if WS posted an off-RT abort onto JogFence, tick() bumps jog_gen.
        let obs_after = {
            let mut inner = sup.inner().write().await;
            inner.tick(0.02);
            inner.current_observation()
        };
        assert_eq!(
            obs_after.jog_gen,
            armed_leg,
            "OWNER_LEGACY routing refusal must NOT post an off-RT abort (cause={})",
            obs_after.jog_cause.code.as_str()
        );
    }

    // --- Path B: INTERNAL_FAULT / SAFE-HOLD on live RT executor ---
    {
        let mut rig = WsJogRig::default_dm().await;
        let s0 = rig.latest();
        let (armed0, sg0) = (s0.obs.jog_gen, s0.obs.stop_generation);
        let q = rig.pose_offset(0.04);

        rig.sup.internal_fault_lane().latch_control_safe_hold_fence();
        assert!(rig.sup.internal_fault_fenced());

        let msg = rig.build_jog(&q, armed0, 5, sg0, &rig.model_rev, Some(next_seq()));
        let rej = ws_reply(&mut rig.ws, msg, &["command_reject"]).await;
        assert_eq!(rej["code"].as_str(), Some("INTERNAL_FAULT"), "{rej}");
        assert_eq!(
            rej["jog"],
            json!({"armed": armed0, "seq": 5}),
            "INTERNAL_FAULT refusal must still tag jog reply: {rej}"
        );

        // Wait several fresh RT snapshots: if WS posted an off-RT abort, RT bumps jog_gen.
        let seq_after = rig.latest().meta.seq;
        let settled = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
            s.meta.seq >= seq_after + 5
        })
        .await;
        assert_eq!(
            settled.obs.jog_gen,
            armed0,
            "INTERNAL_FAULT routing refusal must NOT post an off-RT abort (cause={})",
            settled.obs.jog_cause.code.as_str()
        );
        assert_eq!(rig.sup.hub().jog_fence().current(), armed0);

        rig.shutdown().await;
    }
}

/// Test 4 (P2 — jog frames ignore and preserve ordinary `sequence_id` watermark):
/// - Seed an ordinary (non-jog) servo frame at `sequence_id = 100`.
/// - Submit 3 live jog frames with:
///   1. missing `sequence_id` (`jog.seq = 1`) -> installs, no reject;
///   2. duplicate `sequence_id = 100` (`jog.seq = 2`) -> installs, no reject;
///   3. huge `sequence_id = 50_000` (`jog.seq = 3`) -> installs, no reject.
/// - Submit an RT-refused jog frame (`MODEL_STALE`, `sequence_id = 105`) and malformed-position
///   jog frames (`"positions": "bad"` with `sequence_id = 108` and `"positions": []` with
///   `sequence_id = 109`) -> tagged replies arrive.
/// - Finally submit an ordinary (non-jog) servo frame at `sequence_id = 101` (`seed + 1`) ->
///   succeeds with no `servo_reject` and moves the arm.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn jog_frames_ignore_and_preserve_ordinary_sequence_watermark() {
    let mut rig = WsJogRig::default_dm().await;

    // 1. Seed ordinary servo watermark at sequence_id = 100.
    let s0 = rig.latest();
    let (q0, ep0) = (s0.obs.commanded_positions[0], s0.obs.epoch_id);
    let q_seed = rig.pose_offset(0.04);
    send(
        &mut rig.ws,
        json!({
            "type": "servo",
            "generation": rig.gen,
            "epoch_id": ep0,
            "sequence_id": 100,
            "positions": q_seed,
        }),
    )
    .await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.commanded_positions[0] > q0 + 0.01
    })
    .await;
    let stray_seed = next_reply_within(
        &mut rig.ws,
        &["servo_reject", "lease_lost", "epoch_sync"],
        Duration::from_millis(60),
    )
    .await;
    assert!(
        stray_seed.is_none(),
        "ordinary seed frame (seq=100) must not be rejected: {stray_seed:?}"
    );

    // 2. Three valid jog frames on one live gesture: missing, duplicate (100), huge (50_000).
    let s1 = rig.latest();
    let (armed, sg) = (s1.obs.jog_gen, s1.obs.stop_generation);

    let cases: [(u32, Option<u64>, f32, &str); 3] = [
        (1, None, 0.02, "missing sequence_id"),
        (2, Some(100), 0.04, "duplicate sequence_id=100"),
        (3, Some(50_000), 0.06, "huge sequence_id=50_000"),
    ];
    for (jseq, wire_seq, dq, label) in cases {
        let q = rig.pose_offset(dq);
        let msg = rig.build_jog(&q, armed, jseq, sg, &rig.model_rev, wire_seq);
        send(&mut rig.ws, msg).await;

        let settled = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
            s.obs.jog_echo.is_some_and(|e| {
                e.lease_generation == rig.gen && e.armed == armed && e.driven_seq == jseq
            }) || s.obs.jog_gen > armed
        })
        .await;
        let stray = next_reply_within(
            &mut rig.ws,
            &["servo_reject", "lease_lost", "epoch_sync"],
            Duration::from_millis(40),
        )
        .await;
        assert!(
            stray.is_none(),
            "jog frame ({label}) must install without reject (got {stray:?}, obs.jog_gen={})",
            settled.obs.jog_gen
        );
        assert_eq!(
            settled.obs.jog_gen, armed,
            "jog frame ({label}) must keep gesture live (cause={})",
            settled.obs.jog_cause.code.as_str()
        );
        assert_eq!(
            settled
                .obs
                .jog_echo
                .map(|e| (e.lease_generation, e.armed, e.driven_seq)),
            Some((rig.gen, armed, jseq)),
            "jog frame ({label}) must drive jog_seq={jseq}"
        );
    }

    // 3. RT-refused jog frame (MODEL_STALE) carrying wire sequence_id = 105.
    let stale_rev = alternate_model_rev(&rig.model_rev);
    let q_stale = rig.pose_offset(0.02);
    let stale_msg = rig.build_jog(&q_stale, armed, 4, sg, stale_rev, Some(105));
    let rej_stale = ws_reply(&mut rig.ws, stale_msg, &["servo_reject"]).await;
    assert_eq!(rej_stale["jog"], json!({"armed": armed, "seq": 4}), "{rej_stale}");
    assert_eq!(rej_stale["code"].as_str(), Some("MODEL_STALE"), "{rej_stale}");
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed + 1
    })
    .await;

    // 4. Malformed-position jog frames carrying wire sequence_id = 108 and 109.
    let s2 = rig.latest();
    let (armed2, sg2, ep2) = (s2.obs.jog_gen, s2.obs.stop_generation, s2.obs.epoch_id);
    let rej_parse = ws_reply(
        &mut rig.ws,
        json!({
            "type": "servo",
            "generation": rig.gen,
            "epoch_id": ep2,
            "sequence_id": 108,
            "model_rev": rig.model_rev,
            "jog": { "armed": armed2, "stop_generation": sg2, "seq": 1 },
            "positions": "bad",
        }),
        &["servo_reject"],
    )
    .await;
    assert_eq!(rej_parse["jog"], json!({"armed": armed2, "seq": 1}), "{rej_parse}");
    assert_eq!(rej_parse["code"].as_str(), Some("INVALID_COMMAND"), "{rej_parse}");
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed2 + 1
    })
    .await;

    let s3 = rig.latest();
    let (armed3, sg3, ep3) = (s3.obs.jog_gen, s3.obs.stop_generation, s3.obs.epoch_id);
    let rej_empty = ws_reply(
        &mut rig.ws,
        json!({
            "type": "servo",
            "generation": rig.gen,
            "epoch_id": ep3,
            "sequence_id": 109,
            "model_rev": rig.model_rev,
            "jog": { "armed": armed3, "stop_generation": sg3, "seq": 1 },
            "positions": [],
        }),
        &["servo_reject"],
    )
    .await;
    assert_eq!(rej_empty["jog"], json!({"armed": armed3, "seq": 1}), "{rej_empty}");
    assert_eq!(rej_empty["code"].as_str(), Some("SAFETY_ERROR"), "{rej_empty}");
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed3 + 1
    })
    .await;

    // 5. Ordinary (non-jog) servo stream frame at sequence_id = 101 (seed + 1) must succeed.
    let s_final = rig.latest();
    let (before_pos, ep_final) = (s_final.obs.commanded_positions[0], s_final.obs.epoch_id);
    let q_ord = rig.pose_offset(0.05);
    send(
        &mut rig.ws,
        json!({
            "type": "servo",
            "generation": rig.gen,
            "epoch_id": ep_final,
            "sequence_id": 101,
            "positions": q_ord,
        }),
    )
    .await;
    let moved = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.commanded_positions[0] > before_pos + 0.01
    })
    .await;
    let stray_ord = next_reply_within(
        &mut rig.ws,
        &["servo_reject", "lease_lost", "epoch_sync"],
        Duration::from_millis(60),
    )
    .await;
    assert!(
        stray_ord.is_none(),
        "ordinary servo frame at sequence_id=101 must succeed after jog frames (got {stray_ord:?})"
    );
    assert!(moved.obs.commanded_positions[0] > before_pos + 0.01);

    rig.shutdown().await;
}

/// Test 5 (r5.1 Major 1 — strict armed jog frames with `kin_hash == 0` refused as `MODEL_STALE`
/// and fenced if retained; non-jog `kin_hash == 0` frames remain unaffected).
#[test]
fn rt_armed_jog_with_zero_kin_hash_refused_and_fenced() {
    let mut rig = RtJogRig::default_dm();
    let h = rig.kin_hash();
    assert!(rig.fx.core.rt_executor_owned);
    rig.fx.core.core.hub().kin_model().set_hash_for_test(h);
    assert!(
        rig.fx.core.core.hub().kin_model().rev_for(h).is_some(),
        "precondition: active_kin_hash must be ready so a normal armed jog would succeed"
    );

    // --- Sub-case A: consumption refuses strict armed jog frame with kin_hash == 0 ---
    let now = Instant::now();
    let (cur, _) = rig.jog_snapshot();
    let q1 = rig.pose_offset(0.03);
    let f_zero = rig.build_jog_frame(&q1, 0, cur, 1, now, now + Duration::from_secs(1));

    let err = rig
        .consume_at(&f_zero, now)
        .expect_err("strict armed jog frame with kin_hash == 0 must be refused as MODEL_STALE");
    assert_eq!(err, "MODEL_STALE");

    let (gen_after, cause_after) = rig.jog_snapshot();
    assert_eq!(gen_after, cur + 1);
    assert_eq!(cause_after, "MODEL_STALE");
    assert!(
        rig.fx.core.servo_target.is_none(),
        "refused zero-kin_hash jog frame must not install servo_target"
    );

    // --- Sub-case B: retained arm jog target with zero kin_hash is fenced ---
    let (cur2, _) = rig.jog_snapshot();
    let q2 = rig.pose_offset(0.05);
    let f_valid = rig.build_jog_frame(&q2, h, cur2, 1, now, now + Duration::from_secs(1));
    assert_eq!(rig.consume_at(&f_valid, now), Ok(()));
    assert!(
        rig.fx.core.servo_target.is_some(),
        "valid armed jog with ready kin_hash must install servo_target"
    );
    assert_ne!(
        rig.fx.core.target_positions[0],
        rig.fx.core.commanded_positions[0]
    );

    // Simulate a zero-hash retained arm jog target while jog_rt.target_armed == cur2.
    rig.fx.core.clear_retained_target_kin_hash_for_test();
    rig.fx.core.fence_stale_model_target_for_test();

    assert!(
        rig.fx.core.servo_target.is_none(),
        "retained arm jog target with kin_hash == 0 must be fenced"
    );
    assert_eq!(
        rig.fx.core.target_positions, rig.fx.core.commanded_positions,
        "fenced arm target must reset target_positions to commanded_positions"
    );
    let (gen_b, cause_b) = rig.jog_snapshot();
    assert_eq!(gen_b, cur2 + 1);
    assert_eq!(cause_b, "MODEL_STALE");

    // --- Sub-case C: retained jaw jog target with zero kin_hash is fenced ---
    let g_idx = rig
        .fx
        .core
        .config
        .gripper_index()
        .expect("rebot_dm fixture has a gripper joint");
    let (cur3, _) = rig.jog_snapshot();
    let jaw_target = rig.fx.core.commanded_positions[g_idx] - 0.05;
    rig.fx.core.target_positions[g_idx] = jaw_target;
    rig.fx.core.set_zero_hash_jog_jaw_for_test(jaw_target, cur3);
    assert_eq!(rig.fx.core.gripper_stream_target, Some(jaw_target));

    rig.fx.core.fence_stale_model_target_for_test();

    assert!(
        rig.fx.core.gripper_stream_target.is_none(),
        "retained jaw jog target with kin_hash == 0 must be fenced"
    );
    assert_eq!(
        rig.fx.core.target_positions[g_idx], rig.fx.core.commanded_positions[g_idx],
        "fenced jaw target must reset gripper target_position to commanded_position"
    );
    let (gen_c, cause_c) = rig.jog_snapshot();
    assert_eq!(gen_c, cur3 + 1);
    assert_eq!(cause_c, "MODEL_STALE");

    // --- Non-jog control: plain servo frame (jog_armed == 0, kin_hash == 0) is NOT fenced ---
    let mut q_plain = rig.pose_offset(0.04);
    q_plain[g_idx] = rig.fx.core.commanded_positions[g_idx] - 0.04;
    let f_plain = rig.build_jog_frame(&q_plain, 0, 0, 0, now, now + Duration::from_secs(1));
    assert_eq!(rig.consume_at(&f_plain, now), Ok(()));
    assert!(rig.fx.core.servo_target.is_some());
    assert!(rig.fx.core.gripper_stream_target.is_some());

    rig.fx.core.fence_stale_model_target_for_test();

    assert!(
        rig.fx.core.servo_target.is_some(),
        "non-jog servo_target (kin_hash == 0, target_armed == 0) must NOT be fenced"
    );
    assert!(
        rig.fx.core.gripper_stream_target.is_some(),
        "non-jog gripper_stream_target (kin_hash == 0, gripper_armed == 0) must NOT be fenced"
    );
    let (gen_plain, _) = rig.jog_snapshot();
    assert_eq!(gen_plain, gen_c);
}

/// Test 6 (r5.2 Item 1 — Ingress order rule: causal `tag.stop_generation > stamp.stop_gen`
/// precedes EVERY servo ingress refusal without posting an off-RT abort).
/// Covers missing/non-numeric `epoch_id`, missing/malformed `model_rev`, bad `kin_hash` syntax,
/// malformed/empty `positions`, missing/wrong `generation`, `/api/v1/motion/servo` with `jog`,
/// closed lease generation (`is_servo_closed`), and unavailable-executor routing refusal inside
/// servo ingress.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn future_stop_precedes_every_servo_ingress_refusal_without_abort() {
    let mut rig = WsJogRig::default_dm().await;

    // Arm a live jog gesture (jog_seq = 1) and wait for echo.
    let s0 = rig.latest();
    let (armed, sg0, ep0) = (s0.obs.jog_gen, s0.obs.stop_generation, s0.obs.epoch_id);
    let q1 = rig.pose_offset(0.03);
    let msg1 = rig.build_jog(&q1, armed, 1, sg0, &rig.model_rev, Some(next_seq()));
    send(&mut rig.ws, msg1).await;
    wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| {
            e.lease_generation == rig.gen && e.armed == armed && e.driven_seq == 1
        })
    })
    .await;
    assert_eq!(rig.latest().obs.jog_gen, armed);

    let q_move = rig.pose_offset(0.05);
    let rev = rig.model_rev.clone();
    let g = rig.gen;
    let future_sg = sg0 + 1;
    let jog = |seq: u32| json!({"armed": armed, "stop_generation": future_sg, "seq": seq});

    let cases: Vec<(&str, u32, Value)> = vec![
        ("missing_epoch_id", 2, json!({
            "type": "servo", "generation": g, "model_rev": rev, "jog": jog(2), "positions": q_move,
        })),
        ("non_numeric_epoch_id", 3, json!({
            "type": "servo", "generation": g, "epoch_id": "bad", "model_rev": rev, "jog": jog(3), "positions": q_move,
        })),
        ("missing_model_rev", 4, json!({
            "type": "servo", "generation": g, "epoch_id": ep0, "jog": jog(4), "positions": q_move,
        })),
        ("malformed_model_rev", 5, json!({
            "type": "servo", "generation": g, "epoch_id": ep0, "model_rev": "bad-rev", "jog": jog(5), "positions": q_move,
        })),
        ("zero_kin_hash", 6, json!({
            "type": "servo", "generation": g, "epoch_id": ep0, "model_rev": "0000000000000000", "jog": jog(6), "positions": q_move,
        })),
        ("uppercase_kin_hash", 7, json!({
            "type": "servo", "generation": g, "epoch_id": ep0, "model_rev": "ZZZZZZZZZZZZZZZZ", "jog": jog(7), "positions": q_move,
        })),
        ("malformed_positions", 8, json!({
            "type": "servo", "generation": g, "epoch_id": ep0, "model_rev": rev, "jog": jog(8), "positions": "bad",
        })),
        ("empty_positions", 9, json!({
            "type": "servo", "generation": g, "epoch_id": ep0, "model_rev": rev, "jog": jog(9), "positions": [],
        })),
        ("missing_generation", 10, json!({
            "type": "servo", "epoch_id": ep0, "model_rev": rev, "jog": jog(10), "positions": q_move,
        })),
        ("wrong_generation", 11, json!({
            "type": "servo", "generation": g + 99, "epoch_id": ep0, "model_rev": rev, "jog": jog(11), "positions": q_move,
        })),
        ("servo_cmd_with_jog", 12, json!({
            "type": "command", "path": "/api/v1/motion/servo", "request_id": next_req(),
            "generation": g, "epoch_id": ep0, "body": {"targets": q_move}, "jog": jog(12),
        })),
    ];

    for (label, seq, frame) in cases {
        let rej = ws_reply(
            &mut rig.ws,
            frame,
            &["servo_reject", "command_reject", "epoch_sync", "lease_lost"],
        )
        .await;
        assert_eq!(
            (rej["type"].as_str(), rej["code"].as_str(), rej["reason"].as_str()),
            (Some("servo_reject"), Some("STOPPED"), Some("stopped")),
            "case `{label}` with future stop_generation must return STOPPED/stopped: {rej}"
        );
        assert_eq!(
            rej["jog"],
            json!({"armed": armed, "seq": seq}),
            "case `{label}` must carry jog tag: {rej}"
        );
        let seq_after = rig.latest().meta.seq;
        let post = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
            s.meta.seq >= seq_after + 2
        })
        .await;
        assert_eq!(
            post.obs.jog_gen, armed,
            "case `{label}` must NOT post an off-RT abort (cause={})",
            post.obs.jog_cause.code.as_str()
        );
    }

    // Follow-up live jog frame (seq = 13) must still install on the surviving gesture.
    let q_live = rig.pose_offset(0.06);
    let msg_live = rig.build_jog(&q_live, armed, 13, sg0, &rig.model_rev, Some(next_seq()));
    send(&mut rig.ws, msg_live).await;
    let echoed = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| {
            e.lease_generation == rig.gen && e.armed == armed && e.driven_seq == 13
        })
    })
    .await;
    assert_eq!(echoed.obs.jog_gen, armed);

    // Closed generation (`is_servo_closed`) + future stop_generation -> tagged STOPPED, no abort.
    rig.handle.close_servo(rig.gen);
    assert!(rig.handle.is_servo_closed(rig.gen));
    let rej_closed = ws_reply(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": g, "epoch_id": ep0,
            "model_rev": rev, "jog": jog(14), "positions": q_move,
        }),
        &["servo_reject", "lease_lost"],
    )
    .await;
    assert_eq!(
        (rej_closed["type"].as_str(), rej_closed["code"].as_str(), rej_closed["reason"].as_str()),
        (Some("servo_reject"), Some("STOPPED"), Some("stopped")),
        "closed-generation future-stop frame must return STOPPED/stopped: {rej_closed}"
    );
    assert_eq!(rej_closed["jog"], json!({"armed": armed, "seq": 14}), "{rej_closed}");
    let seq_closed = rig.latest().meta.seq;
    let post_closed = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= seq_closed + 2
    })
    .await;
    assert_eq!(post_closed.obs.jog_gen, armed);

    // Routing refusal inside servo ingress (stopped executor while `owner_mode == OWNER_EXECUTOR`
    // and last snapshot expired past `valid_until`) + future stop_generation -> tagged STOPPED,
    // not EXECUTOR_UNAVAILABLE, and JogFence remains unchanged.
    let valid_until = rig.latest().meta.valid_until;
    let handle = rig.handle;
    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
    if let Some(rem) = valid_until.checked_duration_since(Instant::now()) {
        tokio::time::sleep(rem + Duration::from_millis(15)).await;
    } else {
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    assert_eq!(rig.sup.owner_mode(), armd::supervisor::OWNER_EXECUTOR);
    let rej_route = ws_reply(
        &mut rig.ws,
        json!({
            "type": "servo", "generation": g, "epoch_id": ep0,
            "model_rev": rev, "jog": jog(15), "positions": q_move,
        }),
        &["servo_reject", "command_reject", "lease_lost"],
    )
    .await;
    assert_eq!(
        (rej_route["type"].as_str(), rej_route["code"].as_str(), rej_route["reason"].as_str()),
        (Some("servo_reject"), Some("STOPPED"), Some("stopped")),
        "stopped-executor routing refusal with future stop_generation must return STOPPED/stopped: {rej_route}"
    );
    assert_eq!(rej_route["jog"], json!({"armed": armed, "seq": 15}), "{rej_route}");
    assert_eq!(rig.sup.hub().jog_fence().current(), armed);
}

/// Test 7 (r5.3 — real WS end-to-end proof of r12 delta 5):
/// When `jog_seq = 9` is pending in the RT mailbox and `jog_seq = 8` arrives over WS on the same
/// `armed` and lease, the production WS path returns tagged `INVALID_JOG` for `seq 8`, posts a
/// `SubmitRefused` abort without any manual helper, RT advances `jog_gen` (`SUBMIT_REFUSED`) and
/// refuses pending `seq 9` with tagged `JOG_ENDED`, and neither frame installs (`jog_echo == None`).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_mailbox_regressive_pending_jog_seq_refused_invalid_jog_and_aborts_gesture() {
    let delay = Arc::new(Mutex::new(None));
    let mut rig = WsJogRig::start_with_hooks(
        dm_cfg(None),
        PersistTestHooks {
            release_delay_once: Some(Arc::clone(&delay)),
            ..Default::default()
        },
    )
    .await;

    let s0 = rig.latest();
    let (armed, sg0, q0) = (
        s0.obs.jog_gen,
        s0.obs.stop_generation,
        s0.obs.commanded_positions[0],
    );
    let q_hi = rig.pose_offset(0.06);
    let q_lo = rig.pose_offset(0.02);

    // Hold RT inside the start of its next release so `seq 9` remains pending in the mailbox
    // when `seq 8` arrives over the WS stream, and send both frames in one TCP flush to avoid
    // loopback Nagle/delayed-ACK gaps.
    *delay.lock().unwrap() = Some(Duration::from_millis(80));
    let hold_deadline = Instant::now() + Duration::from_secs(1);
    while delay.lock().unwrap().is_some() {
        assert!(
            Instant::now() < hold_deadline,
            "RT release did not consume release_delay_once"
        );
        tokio::time::sleep(Duration::from_millis(1)).await;
    }

    let msg9 = rig.build_jog(&q_hi, armed, 9, sg0, &rig.model_rev, None);
    let msg8 = rig.build_jog(&q_lo, armed, 8, sg0, &rig.model_rev, None);
    rig.ws.feed(Message::Text(msg9.to_string().into())).await.unwrap();
    rig.ws.feed(Message::Text(msg8.to_string().into())).await.unwrap();
    rig.ws.flush().await.unwrap();

    let (mut rej8, mut rej9) = (None, None);
    let deadline = Instant::now() + Duration::from_secs(3);
    while (rej8.is_none() || rej9.is_none()) && Instant::now() < deadline {
        let Some(msg) = next_reply_within(&mut rig.ws, &["servo_reject"], Duration::from_secs(2)).await else {
            let s = rig.latest();
            panic!(
                "timed out waiting for servo_reject replies: rej8={rej8:?} rej9={rej9:?} latest_jog=({}, {}, {:?}) q0={}",
                s.obs.jog_gen,
                s.obs.jog_cause.code.as_str(),
                s.obs.jog_echo,
                s.obs.commanded_positions[0],
            );
        };
        match msg["jog"]["seq"].as_u64() {
            Some(8) => rej8 = Some(msg),
            Some(9) => rej9 = Some(msg),
            other => panic!("unexpected servo_reject jog.seq={other:?}: {msg}"),
        }
    }

    let r8 = rej8.expect("missing INVALID_JOG reply for seq 8");
    assert_eq!(
        (r8["type"].as_str(), r8["code"].as_str(), r8["reason"].as_str()),
        (Some("servo_reject"), Some("INVALID_JOG"), Some("invalid_jog")),
        "{r8}"
    );
    assert_eq!(r8["jog"], json!({"armed": armed, "seq": 8}), "{r8}");

    let r9 = rej9.expect("missing JOG_ENDED reply for pending seq 9");
    assert_eq!(
        (r9["type"].as_str(), r9["code"].as_str(), r9["reason"].as_str()),
        (Some("servo_reject"), Some("JOG_ENDED"), Some("jog_ended")),
        "{r9}"
    );
    assert_eq!(r9["jog"], json!({"armed": armed, "seq": 9}), "{r9}");

    let post = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen == armed + 1
    })
    .await;
    assert_eq!(post.obs.jog_cause.code.as_str(), "SUBMIT_REFUSED");
    assert!(post.obs.jog_echo.is_none(), "echo={:?}", post.obs.jog_echo);

    let settled = wait_snap(&rig.sup, Duration::from_secs(2), |s| {
        s.meta.seq >= post.meta.seq + 2
    })
    .await;
    assert_eq!(settled.obs.jog_gen, armed + 1);
    assert!(settled.obs.jog_echo.is_none(), "driven_seq must never be 8 or 9");
    assert!(
        (settled.obs.commanded_positions[0] - q0).abs() < 1e-5,
        "neither seq 8 nor seq 9 may move commanded_positions"
    );

    rig.shutdown().await;
}
