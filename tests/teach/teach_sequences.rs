//! Teach v1: pose ids, IN_USE, sequences and the run_sequence action on the mock follower.
#[path = "../common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use futures_util::StreamExt;
use armd::model::ArmConfig;
use armd::ArmSupervisor;
use common::INSPECT;
use serde_json::{json, Value};

fn profile() -> ArmConfig { ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() } }

static REQ: AtomicU64 = AtomicU64::new(1_000_000);

async fn free_cmd(ws: &mut common::TestSocket, path: &str, body: Value) -> Value {
    common::ws_reply(ws, json!({"type":"command", "request_id": REQ.fetch_add(1, Ordering::Relaxed), "path": path, "body": body}),
        &["command_ack", "command_reject"]).await
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pose_ids_are_stable_and_referenced_items_are_in_use() {
    let tmp = tempfile::tempdir().unwrap();
    let supervisor = Arc::new(ArmSupervisor::new(profile()));
    supervisor.set_episodes_dir(Some(tmp.path().join("episodes"))).await;
    let (mut ws, generation, epoch, sup, addr, _guard) = common::executor_torqued_rig(supervisor, &INSPECT).await;

    let a = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/save", json!({"name": "a"})).await;
    let id = a["pose"]["id"].as_str().unwrap().to_string();
    assert!(armd::recording::is_ulid(&id), "{a}");
    // saving the same name keeps the id; a rename by id keeps it too
    let again = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/save", json!({"name": "a"})).await;
    assert_eq!(again["pose"]["id"], id.as_str());
    let renamed = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/save", json!({"name": "a2", "id": id})).await;
    assert_eq!((renamed["pose"]["id"].as_str(), renamed["pose"]["name"].as_str()), (Some(id.as_str()), Some("a2")), "{renamed}");
    assert_eq!(sup.published_config().await.unwrap().poses.list.poses.len(), 1);
    // poses/rename keeps the id
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/rename", json!({"id": id, "name": "a3"})).await;
    assert_eq!((r["pose"]["id"].as_str(), r["pose"]["name"].as_str()), (Some(id.as_str()), Some("a3")), "{r}");
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/rename", json!({"id": id, "name": "a2"})).await;
    assert_eq!(r["pose"]["name"], "a2", "{r}");
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/rename", json!({"id": "01ARZ3NDEKTSV4RRFFQ69G5FAV", "name": "z"})).await;
    assert_eq!(r["code"], "POSE_NOT_FOUND", "{r}");
    let listed: Value = reqwest::get(format!("http://{addr}/api/v1/poses")).await.unwrap().json().await.unwrap();
    assert_eq!(listed["poses"][0]["id"], id.as_str());
    assert!(listed["poses"][0].get("stale").is_some_and(Value::is_null), "{listed}");
    let b = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/save", json!({"name": "b"})).await;
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/rename", json!({"id": id, "name": "b"})).await;
    assert_eq!(r["code"], "POSE_EXISTS", "{r}");
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/save", json!({"name": "b", "id": id})).await;
    assert_eq!(r["code"], "POSE_EXISTS", "{r}");
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/save", json!({"name": "c", "id": "01ARZ3NDEKTSV4RRFFQ69G5FAV"})).await;
    assert_eq!(r["code"], "POSE_NOT_FOUND", "{r}");

    // an episode
    sup.start_recording(None, None).await.unwrap();
    tokio::time::sleep(Duration::from_millis(200)).await;
    let path = sup.save_recording().await.unwrap();
    let ep = path.file_stem().unwrap().to_string_lossy().into_owned();

    // a sequence referencing pose a2 and the episode
    let seq_ack = common::rpc(&mut ws, generation, epoch, "/api/v1/sequences/save", json!({
        "name": "s",
        "steps": [
            {"type": "pose", "pose_id": id, "speed_scale": 0.5},
            {"type": "replay", "episode_id": ep, "speed": 0.5, "gripper": true},
        ]
    })).await;
    assert_eq!(seq_ack["type"], "command_ack", "{seq_ack}");
    let sid = seq_ack["sequence"]["id"].as_str().unwrap().to_string();
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/delete", json!({"name": "a2"})).await;
    assert_eq!((r["code"].as_str(), r["sequences"].clone()), (Some("IN_USE"), json!([sid])), "{r}");
    let (mut free, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let r = free_cmd(&mut free, "/api/v1/episodes/delete", json!({"id": ep})).await;
    assert_eq!((r["code"].as_str(), r["sequences"].clone()), (Some("IN_USE"), json!([sid])), "{r}");
    let r = free_cmd(&mut free, "/api/v1/datasets/delete", json!({"name": "default", "force": true})).await;
    assert_eq!(r["code"], "IN_USE", "{r}");
    let res = reqwest::Client::new().delete(format!("http://{addr}/api/v1/dataset/episodes/{ep}")).send().await.unwrap();
    assert_eq!(res.status().as_u16(), 409);
    assert!(sup.episode_store().await.contains(&ep), "still listed");
    // pose b is free
    let r = common::rpc(&mut ws, generation, epoch, "/api/v1/poses/delete", json!({"name": b["pose"]["name"]})).await;
    assert_eq!(r["type"], "command_ack", "{r}");
    // once the reference is gone both can be deleted
    assert_eq!(common::rpc(&mut ws, generation, epoch, "/api/v1/sequences/delete", json!({"id": sid})).await["type"], "command_ack");
    assert_eq!(common::rpc(&mut ws, generation, epoch, "/api/v1/poses/delete", json!({"name": "a2"})).await["type"], "command_ack");
    assert_eq!(free_cmd(&mut free, "/api/v1/episodes/delete", json!({"id": ep})).await["type"], "command_ack");
}

// ---- sequences and run_sequence on the mock follower ----

const A: [f32; 7] = [0.3, -1.0, -1.4, 1.3, 0.1, 0.2, 0.0];
const B: [f32; 7] = [-0.2, -1.2, -1.5, 1.4, -0.1, 0.0, 0.0];
const C: [f32; 7] = [0.5, -1.1, -1.5, 1.4, 0.0, 0.1, 0.0];

struct Rig {
    ws: common::TestSocket,
    generation: u64,
    epoch: u64,
    sup: Arc<ArmSupervisor>,
    addr: std::net::SocketAddr,
    _tmp: tempfile::TempDir,
    a: String,
    b: String,
    handle: Option<armd::rt_core::executor::RtExecutorHandle>,
    server: tokio::task::JoinHandle<()>,
}

impl Drop for Rig {
    fn drop(&mut self) {
        self.server.abort();
        if let Some(h) = self.handle.take() {
            h.stop_and_join();
        }
    }
}

impl Rig {
    async fn new() -> Self {
        Self::new_paced(Duration::from_millis(10)).await
    }

    async fn new_paced(tick_period: Duration) -> Self {
        let tmp = tempfile::tempdir().unwrap();
        let supervisor = Arc::new(ArmSupervisor::new(profile()));
        supervisor.set_episodes_dir(Some(tmp.path().join("episodes"))).await;
        armd::sequences::load_into(&supervisor, &tmp.path().join("sequences.json")).await;
        {
            let mut inner = supervisor.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
        }
        let handle = supervisor
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                tick_period.max(Duration::from_millis(10)),
            ))
            .await
            .expect("start RT executor");
        let router = armd::create_router(supervisor.clone(), armd::OperatorAuth::disabled());
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let srv = tokio::spawn(async move { let _ = axum::serve(listener, router).await; });
        let (mut ws, generation) = common::controller(addr).await;
        let epoch = supervisor.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        let ack = common::rpc(&mut ws, generation, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let epoch = supervisor.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        let mut rig = Rig { ws, generation, epoch, sup: supervisor, addr, _tmp: tmp, a: String::new(), b: String::new(), handle: Some(handle), server: srv };
        rig.a = rig.rpc("/api/v1/poses/save", json!({"name": "A", "positions": A})).await["pose"]["id"].as_str().unwrap().to_string();
        rig.b = rig.rpc("/api/v1/poses/save", json!({"name": "B", "positions": B})).await["pose"]["id"].as_str().unwrap().to_string();
        rig
    }

    async fn rpc(&mut self, path: &str, body: Value) -> Value {
        common::rpc(&mut self.ws, self.generation, self.epoch, path, body).await
    }

    async fn save(&mut self, name: &str, steps: Value) -> String {
        let r = self.rpc("/api/v1/sequences/save", json!({"name": name, "steps": steps})).await;
        assert_eq!(r["type"], "command_ack", "{r}");
        r["sequence"]["id"].as_str().unwrap().to_string()
    }

    async fn run(&mut self, body: Value) -> (u64, f64) {
        let r = self.rpc("/api/v1/action/run_sequence", body).await;
        assert_eq!(r["type"], "command_ack", "{r}");
        (r["action_id"].as_u64().unwrap(), r["expected_duration_s"].as_f64().unwrap())
    }

    /// Polls the action until it ends; returns it and the (repeat, step) pairs seen in order.
    /// Fails immediately if the action record is missing or mismatched.
    async fn wait(&mut self, id: u64, max_s: f64, mut each: impl FnMut(&armd::motion::ActionStatus)) -> (armd::motion::ActionStatus, Vec<(u32, usize)>) {
        let until = Instant::now() + Duration::from_secs_f64(max_s);
        let mut seen: Vec<(u32, usize)> = Vec::new();
        let mut rx = self.sup.subscribe_telemetry().expect("telemetry subscriber");
        let first = self.sup.get_observation().await;
        let first_ts = first.timestamp;
        let a = first.action.into_iter().chain(first.previous_action).find(|a| a.id == id).expect("the action");
        if let (Some(r), Some(k)) = (a.repeat_index, a.step_index) {
            if seen.last() != Some(&(r, k)) { seen.push((r, k)); }
        }
        each(&a);
        if !a.is_running() { return (a, seen); }
        let deadline = tokio::time::sleep_until(tokio::time::Instant::from_std(until));
        tokio::pin!(deadline);
        let mut ws_open = true;
        loop {
            // Wait directly on telemetry broadcasts while draining WS frames concurrently:
            // avoids the 20 ms `rx.recv()` timeout that raced with 20 ms real-time pacing and
            // fell back to `get_observation()`, skipping queued step observations under load.
            let obs = tokio::select! {
                biased;
                res = rx.recv() => match res {
                    Ok(obs) if obs.timestamp <= first_ts => continue,
                    Ok(obs) => obs,
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => {
                        panic!("telemetry channel closed while waiting for action {id}")
                    }
                },
                msg = self.ws.next(), if ws_open => {
                    if !matches!(msg, Some(Ok(_))) {
                        ws_open = false;
                    }
                    continue;
                }
                _ = &mut deadline => {
                    panic!("action {id} did not end in {max_s} s");
                }
            };
            let a = obs.action.into_iter().chain(obs.previous_action).find(|a| a.id == id).expect("the action");
            if let (Some(r), Some(k)) = (a.repeat_index, a.step_index) {
                if seen.last() != Some(&(r, k)) { seen.push((r, k)); }
            }
            each(&a);
            if !a.is_running() { return (a, seen); }
        }
    }

    async fn commanded(&self) -> Vec<f32> { self.sup.get_observation().await.commanded_positions }

    /// An episode in the store: J1 from INSPECT by `dj1` over `secs`.
    async fn episode(&self, dj1: f32, secs: f64) -> String {
        let st = self.sup.episode_store().await;
        self.sup.ensure_episodes_loaded().await.unwrap();
        let n = (secs / 0.02) as usize;
        let frames: Vec<armd::RecordFrame> = (0..=n).map(|k| {
            let u = k as f32 / n as f32;
            let mut q = INSPECT.to_vec();
            q[0] += dj1 * u * u * (3.0 - 2.0 * u);
            armd::RecordFrame { timestamp: k as f64 * 0.02, observation_state: q.clone(), action: q }
        }).collect();
        let pub_cfg = self.sup.published_config().await.unwrap();
        let inner = self.sup.inner().read().await;
        let id = armd::recording::new_ulid();
        let sc = armd::recording::EpisodeSidecar {
            id: id.clone(), dataset: "default".into(), task: "test".into(), source: "sdk".into(), sequence_id: None, repeat_index: None,
            outcome: "ok".into(), recorded_at: "2026-11-19T00:00:00.000Z".into(), duration_s: secs, frames: frames.len(), joint_names: inner.joint_names(),
            units: "rad".into(), joint_zero: armd::recording::JointZeroStamp::of(&pub_cfg.joint_zero_offsets), profile_id: inner.config.profile_id.clone(),
            armd_version: "test".into(), fps_nominal: 50.0, truncated: false, stopped_by: None, arm_dof: Some(inner.config.arm_dof()),
            gripper_joint: inner.config.gripper_index(), tool_id: Some(inner.config.active_tool.id.clone()),
            tool_config_digest: Some(inner.config.active_tool.config_digest.clone()), has_gripper_motion: Some(false), recovered: None, frames_dropped: None,
            first_state: Some(frames[0].observation_state.clone()), last_state: Some(frames[frames.len() - 1].observation_state.clone()),
        };
        drop(inner);
        tokio::task::spawn_blocking(move || st.write_episode(&sc, &frames, None)).await.unwrap().unwrap();
        id
    }
}

fn close(a: &[f32], b: &[f32], joints: usize) -> bool { a.iter().zip(b).take(joints).all(|(x, y)| (x - y).abs() < 2e-3) }

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn save_validates_and_steps_run_in_order() {
    let mut rig = Rig::new().await;
    let (a, b) = (rig.a.clone(), rig.b.clone());
    // validation
    let r = rig.rpc("/api/v1/sequences/save", json!({"name": "s", "steps": [{"type": "pose", "pose_id": "01ARZ3NDEKTSV4RRFFQ69G5FAV"}]})).await;
    assert_eq!((r["code"].as_str(), r["step"].as_u64()), (Some("SEQUENCE_REF_MISSING"), Some(0)), "{r}");
    let r = rig.rpc("/api/v1/sequences/save", json!({"name": "s", "steps": [{"type": "wait", "s": 1}, {"type": "replay", "episode_id": "nope"}]})).await;
    assert_eq!((r["code"].as_str(), r["step"].as_u64()), (Some("SEQUENCE_REF_MISSING"), Some(1)), "{r}");
    for bad in [json!([{"type": "pose", "pose_id": a, "speed_scale": 1.5}]), json!([{"type": "wait", "s": 61}]),
                json!([{"type": "gripper", "action": "move"}]), json!([{"type": "jump"}]), json!([{"type": "wait", "s": 1, "x": 2}])] {
        let r = rig.rpc("/api/v1/sequences/save", json!({"name": "s", "steps": bad})).await;
        assert_eq!(r["code"], "INVALID_COMMAND", "{bad}: {r}");
    }
    assert_eq!(rig.rpc("/api/v1/sequences/save", json!({"name": "a/b", "steps": []})).await["code"], "INVALID_COMMAND");
    let steps = json!([
        {"type": "pose", "pose_id": a, "speed_scale": 1.0},
        {"type": "gripper", "action": "move", "fraction": 0.5},
        {"type": "wait", "s": 0.2},
        {"type": "pose", "pose_id": b, "speed_scale": 0.8, "gripper": "pose"},
        {"type": "gripper", "action": "open"},
    ]);
    let r = rig.rpc("/api/v1/sequences/save", json!({"name": "取放 1", "description": "d", "steps": steps})).await;
    assert_eq!((r["type"].as_str(), r["sequence"]["rev"].as_u64()), (Some("command_ack"), Some(1)), "{r}");
    let sid = r["sequence"]["id"].as_str().unwrap().to_string();
    assert_eq!(rig.rpc("/api/v1/sequences/save", json!({"name": "取放 1", "steps": []})).await["code"], "SEQUENCE_EXISTS");
    let r = rig.rpc("/api/v1/sequences/save", json!({"id": sid, "name": "取放 1", "steps": steps, "rev": 7})).await;
    assert_eq!((r["code"].as_str(), r["rev"].as_u64()), (Some("SEQUENCE_CONFLICT"), Some(1)), "{r}");
    let r = rig.rpc("/api/v1/sequences/save", json!({"id": sid, "name": "取放 1", "steps": steps, "rev": 1})).await;
    assert_eq!(r["sequence"]["rev"], 2, "{r}");
    let list: Value = reqwest::get(format!("http://{}/api/v1/sequences", rig.addr)).await.unwrap().json().await.unwrap();
    assert_eq!((list["sequences"][0]["id"].as_str(), list["sequences"][0]["steps"].as_array().map(Vec::len)), (Some(sid.as_str()), Some(5)));
    assert_eq!(list["sequences"][0]["stale_steps"], json!([]));
    let one: Value = reqwest::get(format!("http://{}/api/v1/sequences/{sid}", rig.addr)).await.unwrap().json().await.unwrap();
    assert_eq!(one["name"], "取放 1");

    let (id, expected) = rig.run(json!({"id": sid, "tag": "t1"})).await;
    assert!(expected > 0.0, "expected duration bound must be positive: {expected}");
    let mut kinds = Vec::new();
    let (a_done, seen) = rig.wait(id, 30.0, |a| {
        if let Some(t) = &a.step_type { if kinds.last() != Some(t) { kinds.push(t.clone()); } }
    }).await;
    // Accelerated rig pacing: wall-time `took <= expected` is checked at real-time 20 ms pacing
    // in `sequence_wall_duration_stays_within_expected_bound_at_realtime_pacing`.
    assert_eq!((a_done.state.as_str(), a_done.kind.as_str(), a_done.tag.as_deref(), a_done.failed_step), ("done", "sequence", None, None), "{a_done:?}");
    assert_eq!(a_done.sequence_id.as_deref(), Some(sid.as_str()));
    assert_eq!(seen, vec![(0, 0), (0, 1), (0, 2), (0, 3), (0, 4)]);
    assert_eq!(kinds, vec!["pose", "gripper", "wait", "pose", "gripper"]);
    let q = rig.commanded().await;
    assert!(close(&q, &B, 6), "{q:?}");
    // single step / from_step
    let (id, _) = rig.run(json!({"id": sid, "from_step": 0, "single_step": true})).await;
    let (done, seen) = rig.wait(id, 20.0, |_| {}).await;
    assert_eq!((done.state.as_str(), seen), ("done", vec![(0, 0)]));
    assert!(close(&rig.commanded().await, &A, 6));
    assert_eq!(rig.rpc("/api/v1/action/run_sequence", json!({"id": sid, "from_step": 5})).await["code"], "INVALID_COMMAND");
    assert_eq!(rig.rpc("/api/v1/action/run_sequence", json!({"id": sid, "repeat": 101})).await["code"], "INVALID_COMMAND");
    // delete
    assert_eq!(rig.rpc("/api/v1/sequences/delete", json!({"id": sid})).await["type"], "command_ack");
    assert_eq!(rig.rpc("/api/v1/action/run_sequence", json!({"id": sid})).await["code"], "SEQUENCE_NOT_FOUND");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn stop_lease_loss_calibration_change_and_planning_refusal_end_the_run() {
    let mut rig = Rig::new().await;
    let a = rig.a.clone();
    let sid = rig.save("waits", json!([{"type": "wait", "s": 5}, {"type": "pose", "pose_id": a}])).await;
    // stop during the wait
    let (id, _) = rig.run(json!({"id": sid})).await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    let t0 = Instant::now();
    assert_eq!(rig.rpc("/api/v1/motion/stop", json!({})).await["type"], "command_ack");
    let (done, _) = rig.wait(id, 2.0, |_| {}).await;
    assert_eq!((done.state.as_str(), done.code.as_deref(), done.step_type.as_deref()), ("cancelled", Some("STOPPED"), Some("wait")), "{done:?}");
    assert!(t0.elapsed() < Duration::from_millis(500));
    // the orchestrator releases the pins when it sees the end (next poll)
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert!(rig.sup.published_config().await.unwrap().sequences.pins.is_none(), "pins released");
    let obs = rig.sup.get_observation().await;
    assert_eq!(obs.action.or(obs.previous_action).unwrap().failed_step, Some(0));
    // a calibration revision change before start refuses begin_executor with CALIBRATION_CHANGED,
    // and calibration reserve during a running sequence wait is refused with MotionBusy.
    {
        use armd::rt_core::config_iface::{CandidateId, ConfigDomain, ConfigProposal, Durability};
        use armd::rt_core::requests::config::{
            ActivateConfig, ConfigAuthContext, ConfigCandidate, ConfigError, ConfigReply,
            ConfigRequest, ReserveConfig, ReservePrecheck,
        };
        let cal_sup = Arc::new(ArmSupervisor::new(profile()));
        let sid2 = {
            let mut inner = cal_sup.inner().write().await;
            inner.lease_enabled = false;
            { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
            inner.lease_enabled = true;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let (pose_val, _) = armd::poses::save(&mut inner, &json!({"name": "A", "positions": A})).unwrap();
            let (seq_val, _) = armd::sequences::save(&mut inner, &json!({"name": "short wait", "steps": [{"type": "wait", "s": 0.4}, {"type": "pose", "pose_id": pose_val.id}]})).unwrap();
            seq_val.id
        };
        let handle = cal_sup.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(10))).await.unwrap();
        cal_sup.register_ws_connection(72).await.unwrap();
        handle.attach_external_reply_sink(Arc::new(|_, _| armd::rt_core::broker::DeliveryDecision::Delivered));
        let conn = armd::rt_core::requests::lease::ConnectionHandle::from_ws_id(72).unwrap();
        let armd::rt_core::requests::lease::LeaseOutcome::Granted { generation: lease_gen, .. } = cal_sup.acquire_lease_ws(conn, conn.as_str(), 1).await.unwrap() else { panic!("lease grant") };
        let _ = cal_sup.fresh_snapshot(None).await.unwrap();
        let mut stamp = cal_sup.capture_admission_stamp();
        stamp.connection_id = 72;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(&cal_sup, stamp, Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE).await.unwrap();
        let cal_rev = snap.env.calibration_revision;
        let stale_plan = armd::sequences::prepare_run_from_snapshot(&snap, &json!({"id": sid2}), snap.owner.authority.epoch, true).unwrap();
        let cal_precheck = || ReservePrecheck::Calibration {
            allow_during_calibration_busy: false, expected_txn_id: None,
            operator_grant: armd::auth::OperatorGrant::unenforced(),
            require_kinematics_disarmed: false, expected_grasp_setup_revision: None, expected_camera_epoch: None,
        };
        let mut cfg_stamp = cal_sup.capture_admission_stamp();
        cfg_stamp.connection_id = 72;
        let auth = ConfigAuthContext { admission: cfg_stamp, lease_holder: Some((conn.to_holder_label(), lease_gen)) };
        let proposal = ConfigProposal {
            domain: ConfigDomain::Calibration, expected_revision: cal_rev, candidate: CandidateId(cal_rev + 1),
            stamp: armd::rt_core::broker::Stamp {
                arm: snap.owner.arm, boot: snap.owner.boot, client: armd::rt_core::broker::ClientId(72),
                client_seq: 1, request: armd::rt_core::broker::RequestId(1),
                authority: snap.owner.authority, deadline: Instant::now() + Duration::from_secs(5),
            },
        };
        let ConfigReply::Reserved(Ok(reservation)) = cal_sup.dispatch_config_request_owned_reliable(ConfigRequest::Reserve(ReserveConfig {
            proposal, auth, precheck: cal_precheck(), expected_workspace_revision: None, expected_poses_revision: None,
        })).await.unwrap() else { panic!("expected ConfigReply::Reserved(Ok)") };
        let ConfigReply::Activated(Ok(activated)) = cal_sup.dispatch_config_request_owned_reliable(ConfigRequest::Activate(ActivateConfig {
            reservation, auth, revoked_off_thread: None, durability: Durability::Volatile,
            expected_workspace_revision: None, expected_poses_revision: None,
            candidate: ConfigCandidate::Calibration {
                calibration: None, #[cfg(feature = "policy-runtime")] calibration_digest: String::new(),
                camera_mount: snap.env.config.camera_mount.clone(), arm_model: snap.env.config.arm_model.clone(),
                kinematics_changed: false, next_pose_list: None, grasp_setup: None, expected_grasp_setup_revision: None,
                expected_txn_id: None, operator_grant: armd::auth::OperatorGrant::unenforced(), effective_floor: None, ws_eval_bufs: None,
            },
        })).await.unwrap() else { panic!("expected ConfigReply::Activated(Ok)") };
        assert_eq!(activated.calibration_revision, cal_rev + 1);
        if let Some(cur_env) = cal_sup.hub().prep_env() {
            let mut next_env = (*cur_env).clone();
            next_env.calibration_revision = activated.calibration_revision;
            cal_sup.hub().update_prep_env(Arc::new(next_env));
        }
        let err = armd::sequences::begin_executor(&cal_sup, stamp, stale_plan).await.expect_err("stale calibration_revision");
        assert_eq!(armd::api::rest::ApiError::from(err).code.as_deref(), Some("CALIBRATION_CHANGED"));

        let _ = cal_sup.fresh_snapshot(None).await.unwrap();
        let mut stamp2 = cal_sup.capture_admission_stamp();
        stamp2.connection_id = 72;
        let snap2 = armd::rt_core::requests::actions::ActionSnapshot::capture(&cal_sup, stamp2, Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE).await.unwrap();
        let fresh_plan = armd::sequences::prepare_run_from_snapshot(&snap2, &json!({"id": sid2}), snap2.owner.authority.epoch, true).unwrap();
        let (id, _) = armd::sequences::begin_executor(&cal_sup, stamp2, fresh_plan).await.unwrap();
        tokio::time::sleep(Duration::from_millis(100)).await;
        let mut cfg_stamp2 = cal_sup.capture_admission_stamp();
        cfg_stamp2.connection_id = 72;
        let mid_res = cal_sup.dispatch_config_request_owned_reliable(ConfigRequest::Reserve(ReserveConfig {
            proposal: ConfigProposal {
                domain: ConfigDomain::Calibration, expected_revision: activated.calibration_revision, candidate: CandidateId(activated.calibration_revision + 1),
                stamp: armd::rt_core::broker::Stamp {
                    arm: snap2.owner.arm, boot: snap2.owner.boot, client: armd::rt_core::broker::ClientId(72),
                    client_seq: 2, request: armd::rt_core::broker::RequestId(2),
                    authority: snap2.owner.authority, deadline: Instant::now() + Duration::from_secs(5),
                },
            },
            auth: ConfigAuthContext { admission: cfg_stamp2, lease_holder: Some((conn.to_holder_label(), lease_gen)) },
            precheck: cal_precheck(), expected_workspace_revision: None, expected_poses_revision: None,
        })).await.unwrap();
        assert!(matches!(mid_res, ConfigReply::Reserved(Err(ConfigError::MotionBusy { .. }))));
        let until = Instant::now() + Duration::from_secs(5);
        loop {
            let o = cal_sup.get_observation().await;
            if o.action.into_iter().chain(o.previous_action).any(|a| a.id == id && !a.is_running()) { break; }
            assert!(Instant::now() < until, "fresh sequence action did not finish");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        handle.stop_and_join();
    }
    rig.epoch = rig.sup.get_observation().await.epoch_id;
    // planning refusal (a replay step too fast to play) ends the run at that step
    let fast = rig.episode(1.0, 0.1).await;
    let sid3 = rig.save("too fast", json!([{"type": "pose", "pose_id": a}, {"type": "replay", "episode_id": fast, "speed": 1.0}, {"type": "wait", "s": 0.1}])).await;
    let (id, _) = rig.run(json!({"id": sid3})).await;
    let (done, seen) = rig.wait(id, 20.0, |_| {}).await;
    assert_eq!((done.state.as_str(), done.code.as_deref(), done.failed_step), ("failed", Some("REPLAY_TOO_FAST"), Some(1)), "{done:?}");
    assert_eq!(seen, vec![(0, 0), (0, 1)]);
    assert!(close(&rig.commanded().await, &A, 6));
    // lease loss during the wait
    let (id, _) = rig.run(json!({"id": sid})).await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    common::send(&mut rig.ws, json!({"type": "release_lease", "generation": rig.generation, "epoch_id": rig.epoch})).await;
    let (done, _) = rig.wait(id, 2.0, |_| {}).await;
    assert_eq!((done.state.as_str(), done.code.as_deref()), ("cancelled", Some("LEASE_LOST")), "{done:?}");
    tokio::time::sleep(Duration::from_millis(100)).await;
    let obs = rig.sup.get_observation().await;
    assert_eq!(obs.action.or(obs.previous_action).unwrap().failed_step, Some(0), "set by the orchestrator once it sees the end");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn run_pins_pose_revisions_and_refuses_stale_data() {
    let mut rig = Rig::new().await;
    let a = rig.a.clone();
    let sid = rig.save("pinned", json!([{"type": "wait", "s": 0.6}, {"type": "pose", "pose_id": a}])).await;
    let (id, _) = rig.run(json!({"id": sid})).await;
    tokio::time::sleep(Duration::from_millis(150)).await;
    // the pose is edited during the run: this run keeps the revision it started with
    let r = rig.rpc("/api/v1/poses/save", json!({"name": "A", "positions": C})).await;
    assert_eq!(r["pose"]["id"], a.as_str());
    // a pinned pose cannot be deleted even after the sequence dropped it
    let (done, _) = rig.wait(id, 20.0, |_| {}).await;
    assert_eq!(done.state, "done", "{done:?}");
    assert!(close(&rig.commanded().await, &A, 6), "pinned: {:?}", rig.commanded().await);
    let (id, _) = rig.run(json!({"id": sid})).await;
    rig.wait(id, 20.0, |_| {}).await;
    assert!(close(&rig.commanded().await, &C, 6), "next run uses the new revision");

    // a pose taught with another joint zero: DATA_STALE unless allow_stale
    {
        let tmp_stale = tempfile::tempdir().unwrap();
        let sup_stale = Arc::new(ArmSupervisor::new(profile()));
        sup_stale.set_episodes_dir(Some(tmp_stale.path().join("episodes"))).await;
        armd::sequences::load_into(&sup_stale, &tmp_stale.path().join("sequences.json")).await;
        let (stale_pid, stale_sid) = {
            let mut inner = sup_stale.inner().write().await;
            let (pv, _) = armd::poses::save(&mut inner, &json!({"name": "A", "positions": C})).unwrap();
            let pid = pv.id;
            inner.poses.list.poses.iter_mut().find(|p| p.id == pid).unwrap().stale =
                Some(armd::calibration::CalibrationStale { reason: "software zero of joints [1]".into(), at: "2026-11-19T00:00:00Z".into() });
            let (sv, _) = armd::sequences::save(&mut inner, &json!({"name": "pinned", "steps": [{"type": "wait", "s": 0.2}, {"type": "pose", "pose_id": pid}]})).unwrap();
            (pid, sv.id)
        };
        let _ = stale_pid;
        let (mut ws_s, gen_s, ep_s, sup_s, addr_s, _guard_s) = common::executor_torqued_rig(sup_stale, &INSPECT).await;
        let r = common::rpc(&mut ws_s, gen_s, ep_s, "/api/v1/action/run_sequence", json!({"id": stale_sid})).await;
        assert_eq!((r["code"].as_str(), r["steps"].clone()), (Some("DATA_STALE"), json!([1])), "{r}");
        let list: Value = reqwest::get(format!("http://{addr_s}/api/v1/sequences")).await.unwrap().json().await.unwrap();
        assert_eq!(list["sequences"][0]["stale_steps"], json!([1]));
        let ack = common::rpc(&mut ws_s, gen_s, ep_s, "/api/v1/action/run_sequence", json!({"id": stale_sid, "allow_stale": true})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let aid = ack["action_id"].as_u64().unwrap();
        let until = Instant::now() + Duration::from_secs(20);
        let done = loop {
            assert!(Instant::now() < until, "stale allow_stale sequence did not finish");
            let o = sup_s.get_observation().await;
            if let Some(act) = o.action.into_iter().chain(o.previous_action).find(|a| a.id == aid && !a.is_running()) {
                break act;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        assert_eq!(done.state, "done");
    }
    // an episode recorded with another joint zero
    let ep = rig.episode(0.1, 1.0).await;
    {
        // Same episode dir, but a supervisor booted with a shifted joint zero offset
        let sup_jz = Arc::new(ArmSupervisor::new(profile()));
        sup_jz.set_episodes_dir(Some(rig._tmp.path().join("episodes"))).await;
        sup_jz.ensure_episodes_loaded().await.unwrap();
        sup_jz.inner().write().await.joint_zero_offsets[1] = 0.05;
        let (mut ws_jz, gen_jz, ep_jz, _sup_jz, _addr_jz, _guard_jz) = common::executor_torqued_rig(sup_jz, &INSPECT).await;
        let seq_ack = common::rpc(&mut ws_jz, gen_jz, ep_jz, "/api/v1/sequences/save", json!({"name": "replay", "steps": [{"type": "replay", "episode_id": ep, "speed": 1.0}]})).await;
        assert_eq!(seq_ack["type"], "command_ack", "{seq_ack}");
        let sid_jz = seq_ack["sequence"]["id"].as_str().unwrap().to_string();
        let r = common::rpc(&mut ws_jz, gen_jz, ep_jz, "/api/v1/action/run_sequence", json!({"id": sid_jz})).await;
        assert_eq!((r["code"].as_str(), r["steps"].clone()), (Some("DATA_STALE"), json!([0])), "{r}");
    }
    let sid2 = rig.save("replay", json!([{"type": "replay", "episode_id": ep, "speed": 1.0}])).await;
    let (id, _) = rig.run(json!({"id": sid2})).await;
    let (done, _) = rig.wait(id, 20.0, |_| {}).await;
    assert_eq!(done.state, "done", "{done:?}");
    assert!((rig.commanded().await[0] - (INSPECT[0] + 0.1)).abs() < 2e-3);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn record_saves_one_episode_per_repeat_and_discards_an_aborted_repeat() {
    // Episode timestamps use wall clock, so pace at 4 ms (~5x real time): each ~5.6 s repeat
    // records > 0.5 s wall duration and > 20 frames while finishing 5x faster.
    let mut rig = Rig::new_paced(Duration::from_millis(4)).await;
    let (a, b) = (rig.a.clone(), rig.b.clone());
    let ep = rig.episode(0.15, 0.6).await;
    let sid = rig.save("rec", json!([{"type": "pose", "pose_id": a}, {"type": "replay", "episode_id": ep, "speed": 1.0, "gripper": false},
                                     {"type": "pose", "pose_id": b}])).await;
    let before = rig.sup.episode_store().await.list_episodes(None, None, None, &[]).len();
    let (id, expected) = rig.run(json!({"id": sid, "repeat": 2, "record": {"dataset": "default", "task": "pick"}})).await;
    assert!(expected > 0.0, "expected duration bound must be positive: {expected}");
    let (done, seen) = rig.wait(id, 60.0, |_| {}).await;
    // Accelerated rig pacing (4 ms/tick): wall-time `took <= expected` is checked at real-time
    // 20 ms pacing in `sequence_wall_duration_stays_within_expected_bound_at_realtime_pacing`.
    assert_eq!(done.state, "done", "{done:?}");
    assert_eq!(seen, vec![(0, 0), (0, 1), (0, 2), (1, 0), (1, 1), (1, 2)]);
    assert_eq!(done.episodes.len(), 2);
    let st = rig.sup.episode_store().await;
    for (r, eid) in done.episodes.iter().enumerate() {
        let sc = st.get(eid).unwrap();
        assert_eq!((sc.source.as_str(), sc.sequence_id.as_deref(), sc.repeat_index, sc.task.as_str(), sc.outcome.as_str()),
            ("sequence", Some(sid.as_str()), Some(r as u32), "pick", "ok"));
        assert!(sc.frames > 20 && sc.duration_s > 0.5, "{sc:?}");
    }
    assert_eq!(st.list_episodes(None, None, None, &[]).len(), before + 2);
    assert!(rig.sup.inner().read().await.recording.is_none());

    // the recorder is busy: refused at the start
    rig.sup.start_recording(None, None).await.unwrap();
    let r = rig.rpc("/api/v1/action/run_sequence", json!({"id": sid, "record": {"dataset": "default"}})).await;
    assert_eq!((r["code"].as_str(), r["owner"].as_str()), (Some("RECORDER_BUSY"), Some("legacy-rest")), "{r}");
    // ... and a sequence's recording cannot be stopped by others
    rig.sup.discard_recording().await.unwrap();

    // stop during the second repeat: its episode is discarded, the first is kept
    let sid2 = rig.save("rec wait", json!([{"type": "pose", "pose_id": a}, {"type": "wait", "s": 0.5}])).await;
    let (id, _) = rig.run(json!({"id": sid2, "repeat": 3, "record": {"dataset": "default"}})).await;
    let mut stopped = false;
    let until = Instant::now() + Duration::from_secs(20);
    while !stopped {
        assert!(Instant::now() < until);
        let a = rig.sup.get_observation().await.action.unwrap();
        if a.repeat_index == Some(1) && a.step_type.as_deref() == Some("wait") {
            let r = rig.sup.stop_recording_as(armd::teach::Stopper::Owner(armd::teach::RecorderOwner::LegacyRest), true, None, None).await;
            assert!(r.is_err(), "legacy cannot stop the sequence's recording");
            assert_eq!(rig.rpc("/api/v1/motion/stop", json!({})).await["type"], "command_ack");
            stopped = true;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let (done, _) = rig.wait(id, 3.0, |_| {}).await;
    assert_eq!((done.state.as_str(), done.code.as_deref(), done.episodes.len()), ("cancelled", Some("STOPPED"), 1), "{done:?}");
    tokio::time::sleep(Duration::from_millis(200)).await;
    let st = rig.sup.episode_store().await;
    let of_run: Vec<_> = st.list_episodes(None, None, None, &[]).into_iter().filter(|e| e.sidecar.sequence_id.as_deref() == Some(sid2.as_str())).collect();
    assert_eq!(of_run.len(), 1, "only the finished repeat");
    assert_eq!(of_run[0].sidecar.repeat_index, Some(0));
    assert!(rig.sup.inner().read().await.recording.is_none(), "the aborted repeat's recording is gone");
    assert_eq!(rig.sup.get_recording_state().await.0, armd::EpisodeState::Discarded);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sequence_wall_duration_stays_within_expected_bound_at_realtime_pacing() {
    // True 50 Hz (20 ms) real-time pacing so `took <= expected` verifies the planned wall-time
    // duration bound across pose, gripper, wait, and replay steps without time-scale distortion.
    let mut rig = Rig::new_paced(Duration::from_millis(20)).await;
    let a = rig.a.clone();
    let ep = rig.episode(0.15, 0.6).await;
    let steps = json!([
        {"type": "pose", "pose_id": a, "speed_scale": 1.0},
        {"type": "gripper", "action": "move", "fraction": 0.5},
        {"type": "wait", "s": 0.2},
        {"type": "replay", "episode_id": ep, "speed": 1.0, "gripper": false},
    ]);
    let sid = rig.save("rt_bound", steps).await;
    let t0 = Instant::now();
    let (id, expected) = rig.run(json!({"id": sid, "tag": "rt"})).await;
    let mut kinds = Vec::new();
    let (done, seen) = rig.wait(id, expected + 10.0, |a| {
        if let Some(t) = &a.step_type { if kinds.last() != Some(t) { kinds.push(t.clone()); } }
    }).await;
    let took = t0.elapsed().as_secs_f64();
    println!("realtime sequence: {took:.2} s, expected bound {expected:.2} s, steps {seen:?}");
    assert_eq!((done.state.as_str(), done.kind.as_str(), done.tag.as_deref(), done.failed_step), ("done", "sequence", None, None), "{done:?}");
    assert_eq!(seen, vec![(0, 0), (0, 1), (0, 2), (0, 3)]);
    assert_eq!(kinds, vec!["pose", "gripper", "wait", "replay"]);
    assert!(took <= expected, "{took} > {expected}");
}
