use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::auth::OperatorAuth;
use armd::calibration::{ApplyRequest, CalibrationDeps, CalibrationFile};
use armd::diagnostics::alloc::{AllocCounts, TimedAlloc};
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, JointTarget};
use armd::grasp::GraspDeps;
use armd::model::{HolderLabel, JawOpening, JointState, KeepoutBox, MotorZeroSupport};
use armd::motor_zero::{self, MotorZeroRequest};
use armd::persist::PendingWrite;
use armd::poses::{NamedPose, PoseList};
use armd::rt_core::broker::BootId;
use armd::rt_core::config_iface::{ConfigDomain, HoldState};
use armd::rt_core::executor::{ExecutorConfig, RtOwner};
use armd::rt_core::requests::config::{
    build_config_proposal, capture_config_admission, gravity_comp_command,
    prepare_eval_bufs_off_thread, run_config_commit, run_config_commit_detailed,
    ConfigAuthContext, ConfigCandidate, ConfigCommitPlan, ConfigCommitTestHooks, ConfigReply,
    ConfigRequest, ConfigWriteOp, ReleaseConfig, ReservationGuard, ReserveConfig, ReservePrecheck,
};
use armd::sequences::{Sequence, SequenceFile, Step};
use armd::supervisor::ArmError;
use armd::{ArmConfig, ArmSupervisor};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

#[global_allocator]
static ALLOC: TimedAlloc = TimedAlloc;

const INSPECT: [f32; 7] = [0.0, 0.3, -0.3, 0.0, 0.0, 0.0, 0.0];

fn make_box(name: &str, c: f32) -> KeepoutBox {
    KeepoutBox {
        name: name.into(),
        min_m: [c, c, c],
        max_m: [c + 0.05, c + 0.05, c + 0.05],
    }
}

fn disk_keepout_names(path: &Path) -> Vec<String> {
    let text = std::fs::read_to_string(path).expect("keepout file should exist");
    let v: Value = serde_json::from_str(&text).expect("valid keepout json");
    v["boxes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|b| b["name"].as_str().unwrap().to_string())
        .collect()
}

fn dir_entries(dir: &Path) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(dir)
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    names.sort();
    names
}

struct Rig {
    sup: Arc<ArmSupervisor>,
    _dir: tempfile::TempDir,
    keepout_path: PathBuf,
    collision_path: PathBuf,
    gripper_calib_path: PathBuf,
    poses_path: PathBuf,
    sequences_path: PathBuf,
    setup_path: PathBuf,
    commissioning_path: PathBuf,
    calib_path: PathBuf,
    lease_conn: String,
    lease_gen: u64,
    closed_conn_id: u64,
    epoch: u64,
}

impl Rig {
    async fn new(owner: RtOwner, configure: impl FnOnce(&mut ArmConfig)) -> Self {
        Self::new_with_initial_lease(owner, true, configure).await
    }

    async fn new_with_initial_lease(
        owner: RtOwner,
        acquire_initial_lease: bool,
        configure: impl FnOnce(&mut ArmConfig),
    ) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let keepout_path = dir.path().join("keepout.json");
        let collision_path = dir.path().join("collision.json");
        let gripper_calib_path = dir.path().join("gripper_calib.json");
        let poses_path = dir.path().join("poses.json");
        let sequences_path = dir.path().join("sequences.json");
        let setup_path = dir.path().join("grasp_setup.json");
        let commissioning_path = dir.path().join("tool_commissioning.json");
        let calib_path = dir.path().join("calibration.json");

        let mut cfg = ArmConfig::rebot_dm();
        configure(&mut cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg));

        armd::keepout::load_into(&sup, &keepout_path).await.unwrap();
        armd::collision::load_into(&sup, &collision_path).await;
        armd::gripper_calib::load_into(&sup, &gripper_calib_path).await;
        armd::poses::load_into(&sup, &poses_path).await;
        armd::sequences::load_into(&sup, &sequences_path).await;
        armd::grasp::load_into(&sup, &setup_path).await;
        armd::tool::load_commissioning_into(&sup, &commissioning_path).await;

        let lease_conn = "rt-c-owner-conn".to_string();
        let closed_conn_id = 7777;
        let (lease_gen, epoch) = {
            let mut inner = sup.inner().write().await;
            inner.measured_positions = INSPECT.to_vec();
            inner.commanded_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            inner.mark_connection_closed(closed_conn_id);
            let lease_gen = if acquire_initial_lease {
                inner
                    .acquire_lease(&lease_conn)
                    .expect("acquire initial lease")
            } else {
                0
            };
            (lease_gen, inner.safety.epoch_id())
        };

        if owner == RtOwner::Executor {
            let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(2));
            ecfg.alloc_timing = true;
            let handle = sup.start_executor(ecfg).await.expect("start RT executor");
            // Wait until at least one tick publishes a snapshot to StateHub.
            let deadline = Instant::now() + Duration::from_secs(3);
            while sup.hub().latest().is_none() {
                assert!(Instant::now() < deadline, "timed out waiting for StateHub snapshot");
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert_eq!(
                handle.stats().total_allocs(),
                AllocCounts::ZERO,
                "executor must start with zero RT allocations"
            );
        }

        Self {
            sup,
            _dir: dir,
            keepout_path,
            collision_path,
            gripper_calib_path,
            poses_path,
            sequences_path,
            setup_path,
            commissioning_path,
            calib_path,
            lease_conn,
            lease_gen,
            closed_conn_id,
            epoch,
        }
    }

    async fn is_config_inhibited(&self) -> bool {
        match self
            .sup
            .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::Keepout))
            .await
            .expect("inspect hold")
        {
            ConfigReply::HoldInspected { config_inhibited, .. } => config_inhibited,
            _ => panic!("unexpected InspectHold reply"),
        }
    }

    async fn hold_state(&self, domain: ConfigDomain) -> Option<HoldState> {
        match self
            .sup
            .dispatch_config_request(ConfigRequest::InspectHold(domain))
            .await
            .expect("inspect hold")
        {
            ConfigReply::HoldInspected { state, .. } => state,
            _ => panic!("unexpected InspectHold reply"),
        }
    }

    fn assert_executor_zero_alloc(&self, context: &str) {
        if let Some(h) = self.sup.executor_handle() {
            assert_eq!(
                h.stats().total_allocs(),
                AllocCounts::ZERO,
                "armd-control allocated during {context}: {:?}",
                h.stats().total_allocs()
            );
            assert_eq!(
                self.sup.inner().control_thread_attempts(),
                0,
                "armd-control attempted SupervisorLock during {context}"
            );
        }
    }

    async fn shutdown(self) {
        if let Some(h) = self.sup.executor_handle() {
            self.assert_executor_zero_alloc("before shutdown");
            tokio::task::spawn_blocking(move || h.stop_and_join())
                .await
                .expect("join executor thread");
        }
    }
}

fn keepout_plan(
    rig: &Rig,
    pub_cfg: &armd::rt_core::requests::config::PublishedConfig,
    boxes: Vec<KeepoutBox>,
    expected_revision: u64,
    conn_id: u64,
    lease_gen: u64,
    _refresh_window: bool,
) -> (
    ConfigCommitPlan,
    Vec<KeepoutBox>,
    Vec<KeepoutBox>,
    Vec<KeepoutBox>,
) {
    let profile_boxes = pub_cfg.profile_keepout();
    let effective_boxes: Vec<KeepoutBox> = profile_boxes.iter().chain(&boxes).cloned().collect();
    let (ws_pol, cam) = pub_cfg.workspace_policy().expect("workspace policy");
    let mut next_ws = ws_pol.clone();
    next_ws.keepout_boxes = effective_boxes.clone();
    let ws_eval_bufs = prepare_eval_bufs_off_thread(
        &pub_cfg.config.arm_model,
        &next_ws,
        cam,
        pub_cfg.config.active_tool.tcp_offset_m,
    );
    let admission = capture_config_admission(&rig.sup, conn_id, lease_gen, Some(rig.epoch));
    let proposal = build_config_proposal(
        &rig.sup,
        ConfigDomain::Keepout,
        expected_revision,
        admission,
        lease_gen,
        pub_cfg.workspace_revision,
    );
    let write = ConfigWriteOp::from(Some(PendingWrite::new(
        rig.keepout_path.clone(),
        serde_json::to_string_pretty(&armd::keepout::KeepoutList {
            boxes: boxes.clone(),
            expected_revision: None,
        })
        .unwrap(),
    )));
    let plan = ConfigCommitPlan {
        proposal,
        auth: ConfigAuthContext {
            admission,
            lease_holder: Some((HolderLabel::new(&rig.lease_conn), lease_gen)),
        },
        precheck: ReservePrecheck::Keepout,
        candidate: ConfigCandidate::Keepout {
            profile_boxes: profile_boxes.clone(),
            runtime_boxes: boxes.clone(),
            effective_boxes: effective_boxes.clone(),
            ws_eval_bufs,
        },
        write,
        expected_workspace_revision: Some(pub_cfg.workspace_revision),
        expected_poses_revision: None,
    };
    (plan, profile_boxes, boxes, effective_boxes)
}

async fn spawn_http_router(
    rig: &Rig,
    vision_addr: Option<std::net::SocketAddr>,
    auth: OperatorAuth,
) -> (String, tokio::task::JoinHandle<()>) {
    let det_url = vision_addr
        .map(|a| format!("http://{a}"))
        .unwrap_or_else(|| "http://127.0.0.1:1".to_string());
    let det_up = armd::api::proxy::DetectorUpstream::parse(&det_url).unwrap();
    let grasp_deps = GraspDeps::http(det_up.clone(), Some(rig.setup_path.clone()));
    let cal_deps = CalibrationDeps::new(
        rig.calib_path.clone(),
        Some(rig.setup_path.clone()),
        det_up.clone(),
    );
    let router = armd::api::create_router_calibration(
        rig.sup.clone(),
        det_up,
        grasp_deps,
        armd::diagnostics::DiagnosticsState::global(),
        cal_deps,
        auth,
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let handle = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });
    (format!("http://{addr}"), handle)
}

async fn spawn_mock_vision() -> (
    std::net::SocketAddr,
    Arc<Mutex<(u64, Value)>>,
    tokio::task::JoinHandle<()>,
) {
    let state = Arc::new(Mutex::new((
        1u64,
        json!({
            "fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0,
            "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
            "width": 640, "height": 360, "marker_size": 0.05
        }),
    )));
    let s_get = state.clone();
    let s_put = state.clone();
    let app = axum::Router::new().route(
        "/api/calibration/intrinsics",
        axum::routing::get(move || {
            let s_get = s_get.clone();
            async move {
                let st = s_get.lock().unwrap();
                let mut obj = st.1.as_object().unwrap().clone();
                obj.insert("revision".into(), json!(st.0));
                obj.insert("api_version".into(), json!(2));
                axum::Json(Value::Object(obj))
            }
        })
        .put(move |axum::Json(body): axum::Json<Value>| {
            let s_put = s_put.clone();
            async move {
                use axum::response::IntoResponse;
                let mut st = s_put.lock().unwrap();
                if body.get("expected_revision").and_then(Value::as_u64) != Some(st.0) {
                    return (
                        axum::http::StatusCode::CONFLICT,
                        axum::Json(json!({"error": "REVISION_MISMATCH", "revision": st.0})),
                    )
                        .into_response();
                }
                st.0 += 1;
                let obj = st.1.as_object_mut().unwrap();
                for k in [
                    "fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3", "width", "height",
                    "marker_size",
                ] {
                    if let Some(v) = body.get(k) {
                        obj.insert(k.into(), v.clone());
                    }
                }
                let mut out = obj.clone();
                out.insert("revision".into(), json!(st.0));
                out.insert("api_version".into(), json!(2));
                axum::Json(Value::Object(out)).into_response()
            }
        }),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let jh = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });
    (addr, state, jh)
}

/// Minimal zero-alloc RT-capable hardware driver for testing gravity-comp / executor capability refusals.
struct MinimalHwDriver {
    positions: Vec<f32>,
    rx_at: Vec<Option<Instant>>,
    seqs: Vec<u64>,
    nonblocking_mode_switch: bool,
}

impl MinimalHwDriver {
    fn new(dof: usize) -> Self {
        Self::with_nonblocking_mode_switch(dof, false)
    }

    fn with_nonblocking_mode_switch(dof: usize, nonblocking_mode_switch: bool) -> Self {
        let now = Instant::now();
        Self {
            positions: vec![0.0; dof],
            rx_at: vec![Some(now); dof],
            seqs: vec![1; dof],
            nonblocking_mode_switch,
        }
    }
}

armd::memory_rt_ext!(MinimalHwDriver);

impl ArmDriver for MinimalHwDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            enable_feedback: true,
            ..DriverCapabilities::default()
        }
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn motor_zero_support(&self) -> MotorZeroSupport {
        MotorZeroSupport::set_current("motor_flash", false, vec![])
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn feedback_all_within(&self, dof: usize, _max_age: Duration) -> bool {
        self.rx_at.len() == dof
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        for _ in &self.rx_at {
            out.push(Some(Duration::ZERO));
        }
    }

    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        for _ in &self.rx_at {
            out.push(Some(0));
        }
    }

    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }

    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        out.extend_from_slice(&self.seqs);
    }

    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }

    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let now = Instant::now();
        for t in &mut self.rx_at {
            *t = Some(now);
        }
        out.clear();
        for &p in &self.positions {
            out.push(JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 25.0,
            });
        }
        Ok(())
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(self.positions.len());
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }

    fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> {
        Ok(())
    }
    armd::ext_accessors!(mode_switch, joint_mode);
}
impl armd::driver::ModeSwitchExt for MinimalHwDriver { fn supports_nonblocking_mode_switch(&self) -> bool { self.nonblocking_mode_switch } }
impl armd::driver::JointModeExt for MinimalHwDriver { fn supports_mit_mode_switch(&self) -> bool { true } }

// ============================================================================
// 1. All 7 config domains + all 10 REST readers (lock-proof & zero-alloc)
// ============================================================================

async fn run_all_domains_test(owner: RtOwner) {
    let rig = Rig::new(owner, |cfg| {
        cfg.active_tool.id = "custom_finger".into();
        cfg.active_tool.is_stock = false;
        cfg.active_tool.config_digest = "v1:aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa".into();
        cfg.active_tool.commissioning_required = true;
    })
    .await;

    let (base, server_jh) = spawn_http_router(&rig, None, OperatorAuth::disabled()).await;
    let client = reqwest::Client::new();

    // In Executor mode, hold the detached legacy `SupervisorLock` write guard across ALL
    // 7 domain commits AND ALL 10 REST readers + REST commissioning confirm to prove 0 lock use.
    let _detached_guard = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };

    // 1. Keepout
    let pub0 = rig.sup.published_config().await.unwrap();
    let (plan, pb, rb, eb) = keepout_plan(&rig, &pub0, vec![make_box("bench", 0.3)], 1, 10, rig.lease_gen, true);
    let out = run_config_commit(
        &rig.sup,
        plan,
        || Ok(()),
        |cfg, act| {
            if let Some(ws) = cfg.config.workspace.as_mut() {
                ws.keepout_boxes = eb;
            }
            cfg.keepout.profile = Some(pb);
            cfg.keepout.runtime_boxes = rb;
            cfg.keepout.runtime = true;
            cfg.keepout.revision = act.revision;
            cfg.workspace_revision = act.workspace_revision;
        },
    )
    .await
    .expect("keepout commit");
    assert_eq!(out.activated.revision, 2);
    assert!(out.persisted && out.durability_confirmed);
    assert_eq!(disk_keepout_names(&rig.keepout_path), ["bench"]);

    let ko: Value = client
        .get(format!("{base}/api/v1/workspace/keepout"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(ko["revision"], 2);
    assert_eq!(ko["source"], "runtime");
    assert_eq!(ko["boxes"].as_array().unwrap().len(), 1);
    assert_eq!(ko["boxes"][0]["name"], "bench");

    // 2. Collision
    let pub1 = rig.sup.published_config().await.unwrap();
    let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::Collision,
        pub1.collision_revision,
        adm,
        rig.lease_gen,
        pub1.workspace_revision,
    );
    let out = run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::Collision { enabling: false },
            candidate: ConfigCandidate::Collision {
                enabled: Some(false),
                sensitivity: Some(armd::collision::Sensitivity::Low),
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.collision_path.clone(),
                serde_json::to_string_pretty(&armd::collision::CollisionSetting {
                    enabled: false,
                    sensitivity: armd::collision::Sensitivity::Low,
                })
                .unwrap(),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        move |cfg, act| {
            cfg.collision_enabled = false;
            cfg.collision_active = false;
            cfg.collision_sensitivity = armd::collision::Sensitivity::Low;
            cfg.collision_runtime = true;
            cfg.collision_revision = act.revision;
        },
    )
    .await
    .expect("collision commit");
    assert_eq!(out.activated.revision, 2);
    let col: Value = client
        .get(format!("{base}/api/v1/safety/collision"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(col["revision"], 2);
    assert_eq!(col["sensitivity"], "low");

    // 3. GripperCalibration
    let pub2 = rig.sup.published_config().await.unwrap();
    let jaw = JawOpening {
        points: vec![[0.0, 0.0], [-5.0, 0.075]],
        calibrated: true,
    };
    let mut next_policy = pub2.config.gripper_policy.clone().unwrap();
    next_policy.jaw_opening = Some(jaw.clone());
    let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::GripperCalibration,
        pub2.gripper_calib_revision,
        adm,
        rig.lease_gen,
        pub2.workspace_revision,
    );
    let pol_pub = next_policy.clone();
    let jaw_pub = jaw.clone();
    let out = run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::GripperCalibration {
                candidate_policy: Some(next_policy.clone()),
            },
            candidate: ConfigCandidate::GripperCalibration {
                offset_rad: Some(0.01),
                policy: next_policy,
                jaw_opening: Some(jaw),
                clear_stale: true,
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.gripper_calib_path.clone(),
                serde_json::to_string_pretty(&armd::gripper_calib::GripperCalibFile {
                    offset_rad: Some(0.01),
                    jaw_opening: Some(jaw_pub.clone()),
                    ts: Some(1),
                    stale: None,
                    tool_id: Some(pub2.config.active_tool.id.clone()),
                    tool_config_digest: Some(pub2.config.active_tool.config_digest.clone()),
                })
                .unwrap(),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        move |cfg, act| {
            cfg.config.gripper_policy = Some(pol_pub);
            cfg.gripper_calib_offset = Some(0.01);
            cfg.gripper_calib_jaw_opening = Some(jaw_pub);
            cfg.gripper_calib_invalid = false;
            cfg.gripper_calib_revision = act.revision;
        },
    )
    .await
    .expect("gripper calib commit");
    assert_eq!(out.activated.revision, 2);
    let gc: Value = client
        .get(format!("{base}/api/v1/gripper/calibration"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(gc["revision"], 2);
    assert_eq!(gc["calibrated"], true);

    // 4. Poses save
    let pub3 = rig.sup.published_config().await.unwrap();
    let pose_id = armd::recording::new_ulid();
    let pose = NamedPose {
        id: pose_id.clone(),
        name: "home_pick".into(),
        positions: INSPECT.to_vec(),
        tcp: pub3.pose_tcp(&INSPECT),
        saved_at_ms: 1000,
        profile_id: pub3.config.profile_id.clone(),
        arm_dof: Some(pub3.config.arm_dof()),
        gripper_joint: pub3.config.gripper_index(),
        joint_names: Some(pub3.joint_names()),
        tool_id: Some(pub3.config.active_tool.id.clone()),
        tool_config_digest: Some(pub3.config.active_tool.config_digest.clone()),
        stale: None,
    };
    let next_list = PoseList {
        profile_id: pub3.config.profile_id.clone(),
        arm_dof: Some(pub3.config.arm_dof()),
        gripper_joint: pub3.config.gripper_index(),
        joint_names: Some(pub3.joint_names()),
        poses: vec![pose],
    };
    let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::Poses,
        pub3.poses.revision,
        adm,
        rig.lease_gen,
        pub3.workspace_revision,
    );
    let nl_pub = next_list.clone();
    run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::PosesSave,
            candidate: ConfigCandidate::Poses {
                next_list: next_list.clone(),
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.poses_path.clone(),
                serde_json::to_string_pretty(&next_list).unwrap(),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        move |cfg, act| {
            cfg.poses.list = nl_pub;
            cfg.poses.revision = act.revision;
        },
    )
    .await
    .expect("poses save commit");
    let poses_v: Value = client
        .get(format!("{base}/api/v1/poses"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(poses_v["revision"], 2);
    assert_eq!(poses_v["poses"][0]["name"], "home_pick");

    // 5. Sequences save + pose delete refused IN_USE while referenced + sequence delete + pose delete
    let pub4 = rig.sup.published_config().await.unwrap();
    let seq_id = armd::recording::new_ulid();
    let seq = Sequence {
        id: seq_id.clone(),
        name: "pick_seq".into(),
        description: String::new(),
        steps: vec![Step::Pose {
            pose_id: pose_id.clone(),
            speed_scale: 1.0,
            gripper: armd::sequences::PoseGripper::Keep,
        }],
        created_at: "2026-11-24T00:00:00.000Z".into(),
        updated_at: "2026-11-24T00:00:00.000Z".into(),
        rev: 1,
    };
    let next_seq_file = SequenceFile {
        sequences: vec![seq.clone()],
    };
    let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::Sequences,
        pub4.sequences.revision,
        adm,
        rig.lease_gen,
        pub4.workspace_revision,
    );
    let nf_pub = next_seq_file.clone();
    run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::Sequences {
                steps: Some(seq.steps.clone()),
                deleting_sequence_id: None,
                reserved_pins: None,
            },
            candidate: ConfigCandidate::Sequences {
                next_file: next_seq_file.clone(),
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.sequences_path.clone(),
                serde_json::to_string_pretty(&next_seq_file).unwrap(),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        move |cfg, act| {
            cfg.sequences.file = nf_pub;
            cfg.sequences.revision = act.revision;
        },
    )
    .await
    .expect("sequences save commit");

    // REST GET /api/v1/sequences and /api/v1/sequences/{id}
    let seqs_v: Value = client
        .get(format!("{base}/api/v1/sequences"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(seqs_v["revision"], 1);
    assert_eq!(seqs_v["sequences"][0]["id"], seq_id);
    let one_seq: Value = client
        .get(format!("{base}/api/v1/sequences/{seq_id}"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(one_seq["name"], "pick_seq");

    // Deleting referenced pose fails IN_USE atomically on the owner!
    let pub_inuse = rig.sup.published_config().await.unwrap();
    let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::Poses,
        pub_inuse.poses.revision,
        adm,
        rig.lease_gen,
        pub_inuse.workspace_revision,
    );
    let err = run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::PosesDelete {
                deleting_pose_id: HolderLabel::new(&pose_id),
            },
            candidate: ConfigCandidate::Poses {
                next_list: PoseList::default(),
            },
            write: ConfigWriteOp::Volatile,
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        |_, _| {},
    )
    .await
    .unwrap_err();
    assert!(
        matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "IN_USE"),
        "expected 409 IN_USE, got {err:?}"
    );

    // 6. GraspSetup + SampleTableCapture
    let sampled = rig
        .sup
        .dispatch_config_request(ConfigRequest::SampleTableCapture)
        .await
        .expect("sample table capture");
    match sampled {
        ConfigReply::TableCaptureSampled(Ok((pos, len))) => {
            assert_eq!(len, 7);
            assert!((pos[1] - INSPECT[1]).abs() < 1e-5);
        }
        _ => panic!("unexpected sample reply"),
    }
    let pub5 = rig.sup.published_config().await.unwrap();
    let mut setup = pub5.grasp_setup().unwrap();
    setup.table_z_m = 0.04;
    let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::GraspSetup,
        pub5.grasp_setup_revision,
        adm,
        rig.lease_gen,
        pub5.workspace_revision,
    );
    let setup_pub = setup.clone();
    run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::GraspSetup {
                new_camera_tilt_deg: setup.camera_tilt_deg as f32,
                allow_during_calibration_busy: false,
            },
            candidate: ConfigCandidate::GraspSetup {
                setup: setup.clone(),
                effective_floor: None,
                ws_eval_bufs: None,
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.setup_path.clone(),
                armd::grasp::serialize_setup_for_tool(&setup, &pub5.config.active_tool),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        move |cfg, act| {
            cfg.config.grasp = Some(setup_pub);
            cfg.grasp_setup_revision = act.revision;
        },
    )
    .await
    .expect("grasp setup commit");
    let gs_v: Value = client
        .get(format!("{base}/api/v1/grasp/setup"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(gs_v["revision"], 2);
    assert!((gs_v["setup"]["table_z_m"].as_f64().unwrap() - 0.04).abs() < 1e-6);

    // 7. ToolCommissioning via real HTTP POST /api/v1/tool/commissioning/confirm + GET readers
    let tc_before: Value = client
        .get(format!("{base}/api/v1/tool/commissioning"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(tc_before["commissioning_required"], true);
    assert_eq!(tc_before["revision"], 1);

    let confirm_resp = client
        .post(format!("{base}/api/v1/tool/commissioning/confirm"))
        .json(&json!({
            "confirm": true,
            "tool_id": "custom_finger",
            "tool_config_digest": "v1:aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            "expected_revision": 1
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(confirm_resp.status(), 200);
    let confirm_body: Value = confirm_resp.json().await.unwrap();
    assert_eq!(confirm_body["commissioning_required"], false);
    assert_eq!(confirm_body["revision"], 2);
    assert_eq!(confirm_body["durability_confirmed"], true);
    assert!(rig.commissioning_path.exists());

    // Remaining REST readers: GET /api/v1/tool/commissioning, /api/v1/calibration, /api/v1/safety/describe
    let tc_after: Value = client
        .get(format!("{base}/api/v1/tool/commissioning"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(tc_after["commissioning_required"], false);
    assert_eq!(tc_after["revision"], 2);

    let cal_v: Value = client
        .get(format!("{base}/api/v1/calibration"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(cal_v["grasp_revision"], 2);

    let desc_v: Value = client
        .get(format!("{base}/api/v1/safety/describe"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(desc_v["limits"]["keepout_source"], "runtime");
    assert_eq!(desc_v["limits"]["keepout_boxes"].as_array().unwrap().len(), 1);
    assert_eq!(desc_v["device"]["active_tool"]["id"], "custom_finger");

    // Verify 503 CONFIG_UNAVAILABLE when PublishedConfigHub is marked unavailable in Executor mode.
    if owner == RtOwner::Executor {
        rig.sup.published_config_hub().set_available(false);
        let unavail = client
            .get(format!("{base}/api/v1/workspace/keepout"))
            .send()
            .await
            .unwrap();
        assert_eq!(unavail.status(), 503);
        let body: Value = unavail.json().await.unwrap();
        assert_eq!(body["code"], "CONFIG_UNAVAILABLE");
        rig.sup.published_config_hub().set_available(true);
    }

    rig.assert_executor_zero_alloc("all 7 config domains + 10 REST readers");
    drop(_detached_guard);
    server_jh.abort();
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn all_config_domains_commit_and_publish_legacy() {
    run_all_domains_test(RtOwner::Legacy).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn all_config_domains_commit_and_publish_executor() {
    run_all_domains_test(RtOwner::Executor).await;
}

// ============================================================================
// 2. Revision conflict & all pre-rename authority revocations (both owners)
// ============================================================================

async fn run_pre_rename_revocations_test(owner: RtOwner) {
    let rig = Rig::new(owner, |_| {}).await;
    // Seed initial keepout on disk.
    let pub0 = rig.sup.published_config().await.unwrap();
    let (plan, pb, rb, eb) = keepout_plan(&rig, &pub0, vec![make_box("initial", 0.3)], 1, 10, rig.lease_gen, true);
    run_config_commit(
        &rig.sup,
        plan,
        || Ok(()),
        |cfg, act| {
            if let Some(ws) = cfg.config.workspace.as_mut() {
                ws.keepout_boxes = eb;
            }
            cfg.keepout.profile = Some(pb);
            cfg.keepout.runtime_boxes = rb;
            cfg.keepout.runtime = true;
            cfg.keepout.revision = act.revision;
        },
    )
    .await
    .unwrap();
    assert_eq!(disk_keepout_names(&rig.keepout_path), ["initial"]);

    let _detached_guard = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };

    let pub_cur = rig.sup.published_config().await.unwrap();

    // 2a. Revision mismatch
    let (plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("bad_rev", 0.3)], 99, 10, rig.lease_gen, true);
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(
        matches!(err, ArmError::PolicyRevisionMismatch { expected: 99, current: 2 }),
        "got {err:?}"
    );

    // 2b. Wrong lease generation
    let (plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("bad_lease", 0.3)], 2, 10, rig.lease_gen + 5, true);
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "LEASE_LOST"), "{err:?}");

    // 2c. Closed connection
    let (plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("closed_conn", 0.3)], 2, rig.closed_conn_id, rig.lease_gen, true);
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "LEASE_LOST"), "{err:?}");

    // 2d. Stale boot & zero boot
    let (mut plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("stale_boot", 0.3)], 2, 10, rig.lease_gen, false);
    plan.proposal.stamp.boot = BootId::fresh();
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "WRONG_TARGET"), "{err:?}");

    let (mut plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("zero_boot", 0.3)], 2, 10, rig.lease_gen, false);
    plan.proposal.stamp.boot = BootId(0);
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "WRONG_TARGET"), "{err:?}");

    // 2e. Expired deadline
    let (mut plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("expired", 0.3)], 2, 10, rig.lease_gen, false);
    plan.proposal.stamp.deadline = Instant::now() - Duration::from_millis(5);
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "DEADLINE_EXPIRED"), "{err:?}");

    // 2f. Authorized stop intervened before reserve (`refresh_window: false` / `before_reserve` hook)
    let (mut plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("overtaken_stop", 0.3)], 2, 10, rig.lease_gen, false);
    plan.proposal.stamp.authority.stop_generation = rig.sup.current_stop_gen() + 1;
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "STOPPED"), "{err:?}");

    // 2g. Operator auth revoked BEFORE rename (after ReserveConfig granted) -> hold released `Cleared`!
    let auth_ok = Arc::new(AtomicBool::new(true));
    let auth_flip = Arc::clone(&auth_ok);
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        after_reserve_before_rename: Some(Arc::new(move || {
            auth_flip.store(false, Ordering::SeqCst);
        })),
        ..Default::default()
    });
    let (plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("revoked_auth", 0.3)], 2, 10, rig.lease_gen, true);
    let auth_check_flag = Arc::clone(&auth_ok);
    let err = run_config_commit(
        &rig.sup,
        plan,
        move || {
            if auth_check_flag.load(Ordering::SeqCst) {
                Ok(())
            } else {
                Err((
                    "OPERATOR_REQUIRED",
                    ArmError::Rejected {
                        status: 403,
                        code: "OPERATOR_REQUIRED".into(),
                        message: "Operator session locked".into(),
                    },
                ))
            }
        },
        |_, _| {},
    )
    .await
    .unwrap_err();
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    assert!(matches!(&err, ArmError::Rejected { status: 403, code, .. } if code == "OPERATOR_REQUIRED"), "{err:?}");
    assert!(!rig.is_config_inhibited().await, "pre-rename auth revocation must release hold");

    // 2h. Stamp reuse (`STAMP_CONSUMED`): reuse the same `admission.request_id` after a granted reservation.
    let (plan1, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("reuse_a", 0.3)], 2, 10, rig.lease_gen, false);
    let reused_req_id = plan1.auth.admission.request_id;
    let res1 = rig
        .sup
        .dispatch_config_request(ConfigRequest::Reserve(ReserveConfig {
            proposal: plan1.proposal,
            auth: plan1.auth,
            precheck: plan1.precheck,
            expected_workspace_revision: None,
            expected_poses_revision: None,
        }))
        .await
        .unwrap();
    let reservation = match res1 {
        ConfigReply::Reserved(Ok(r)) => r,
        _ => panic!("expected grant"),
    };
    let _ = rig
        .sup
        .dispatch_config_request(ConfigRequest::Release(ReleaseConfig { reservation }))
        .await
        .unwrap();
    let (mut plan2, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("reuse_b", 0.3)], 2, 10, rig.lease_gen, false);
    plan2.auth.admission.request_id = reused_req_id;
    let err = run_config_commit(&rig.sup, plan2, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "STAMP_CONSUMED"), "{err:?}");

    // 2i. Epoch mismatch (wrong epoch in proposal)
    let (mut plan, ..) = keepout_plan(&rig, &pub_cur, vec![make_box("bad_epoch", 0.3)], 2, 10, rig.lease_gen, true);
    plan.proposal.stamp.authority.epoch = rig.epoch + 9;
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {}).await.unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "EPOCH_MISMATCH"), "{err:?}");

    // Verify disk untouched, no temp files left behind, revision still 2, not inhibited, and next valid write succeeds.
    assert_eq!(disk_keepout_names(&rig.keepout_path), ["initial"]);
    assert!(
        !dir_entries(rig.keepout_path.parent().unwrap())
            .iter()
            .any(|n| n.contains(".tmp")),
        "staged leftovers must be cleaned up"
    );
    assert!(!rig.is_config_inhibited().await);
    assert_eq!(rig.sup.published_config().await.unwrap().keepout.revision, 2);

    let (plan_ok, pb, rb, eb) = keepout_plan(&rig, &pub_cur, vec![make_box("after_refusals", 0.3)], 2, 10, rig.lease_gen, true);
    let out = run_config_commit(
        &rig.sup,
        plan_ok,
        || Ok(()),
        |cfg, act| {
            if let Some(ws) = cfg.config.workspace.as_mut() {
                ws.keepout_boxes = eb;
            }
            cfg.keepout.profile = Some(pb);
            cfg.keepout.runtime_boxes = rb;
            cfg.keepout.runtime = true;
            cfg.keepout.revision = act.revision;
        },
    )
    .await
    .expect("valid write after pre-rename refusals must succeed");
    assert_eq!(out.activated.revision, 3);
    assert_eq!(disk_keepout_names(&rig.keepout_path), ["after_refusals"]);

    rig.assert_executor_zero_alloc("all 9 pre-rename revocation paths");
    drop(_detached_guard);
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn revision_conflict_and_authority_revocations_before_rename_legacy() {
    run_pre_rename_revocations_test(RtOwner::Legacy).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn revision_conflict_and_authority_revocations_before_rename_executor() {
    run_pre_rename_revocations_test(RtOwner::Executor).await;
}

// ============================================================================
// 3. Rename failure (Cleared) & dir-sync failure (active + warning) (both owners)
// ============================================================================

async fn run_rename_and_dir_sync_failures_test(owner: RtOwner) {
    let rig = Rig::new(owner, |_| {}).await;
    let pub0 = rig.sup.published_config().await.unwrap();
    let (plan, pb, rb, eb) = keepout_plan(&rig, &pub0, vec![make_box("old", 0.3)], 1, 10, rig.lease_gen, true);
    run_config_commit(
        &rig.sup,
        plan,
        || Ok(()),
        |cfg, act| {
            if let Some(ws) = cfg.config.workspace.as_mut() {
                ws.keepout_boxes = eb;
            }
            cfg.keepout.profile = Some(pb);
            cfg.keepout.runtime_boxes = rb;
            cfg.keepout.runtime = true;
            cfg.keepout.revision = act.revision;
        },
    )
    .await
    .unwrap();

    let _detached_guard = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };

    // 3a. Rename failure -> 500 PERSIST_FAILED, hold released (NOT Reconciling), disk/live unchanged.
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        fail_rename_once: Some(Arc::new(AtomicBool::new(true))),
        ..Default::default()
    });
    let pub1 = rig.sup.published_config().await.unwrap();
    let (plan_fail, ..) = keepout_plan(&rig, &pub1, vec![make_box("rename_fail", 0.3)], 2, 10, rig.lease_gen, true);
    let err = run_config_commit(&rig.sup, plan_fail, || Ok(()), |_, _| {})
        .await
        .unwrap_err();
    assert!(matches!(&err, ArmError::Rejected { status: 500, code, .. } if code == "PERSIST_FAILED"), "{err:?}");
    assert_eq!(disk_keepout_names(&rig.keepout_path), ["old"]);
    assert_eq!(rig.sup.published_config().await.unwrap().keepout.revision, 2);
    assert!(!rig.is_config_inhibited().await, "rename failure must NOT leave motion inhibited");
    if owner == RtOwner::Legacy {
        assert_eq!(rig.hold_state(ConfigDomain::Keepout).await, None);
    }

    // 3b. Dir-sync failure -> MUST NOT activate: keeps OLD policy active (rev 2, "old"),
    //     enters HoldState::Reconciling, keeps motion inhibited, refuses follow-up writes CONFIG_BUSY.
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        fail_dir_sync_once: Some(Arc::new(AtomicBool::new(true))),
        ..Default::default()
    });
    let (plan_ds, pb, rb, eb) = keepout_plan(&rig, &pub1, vec![make_box("ds_warn", 0.3)], 2, 10, rig.lease_gen, true);
    let ds_err = armd::rt_core::requests::config::run_config_commit_detailed(
        &rig.sup,
        plan_ds,
        || Ok(()),
        |cfg, act| {
            if let Some(ws) = cfg.config.workspace.as_mut() {
                ws.keepout_boxes = eb;
            }
            cfg.keepout.profile = Some(pb);
            cfg.keepout.runtime_boxes = rb;
            cfg.keepout.runtime = true;
            cfg.keepout.revision = act.revision;
        },
    )
    .await
    .expect_err("dir-sync failure must not activate and must enter Reconciling");
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    assert!(ds_err.disk_published, "rename occurred before dir-sync failure");
    assert!(ds_err.reconciling, "dir-sync failure must enter Reconciling");
    assert!(
        matches!(&ds_err.error, ArmError::Rejected { status: 500, code, .. } if code == "PERSIST_FAILED"),
        "{ds_err:?}"
    );
    // File on disk was renamed, while live policy and PublishedConfig stay at the OLD revision (2, "old").
    assert_eq!(disk_keepout_names(&rig.keepout_path), ["ds_warn"]);
    let pub_after_ds = rig.sup.published_config().await.unwrap();
    assert_eq!(pub_after_ds.keepout.revision, 2, "old policy revision must stay active");
    let live_names: Vec<String> = pub_after_ds
        .keepout
        .runtime_boxes
        .iter()
        .map(|b| b.name.clone())
        .collect();
    assert_eq!(live_names, ["old"], "old keepout policy must remain active after dir-sync failure");
    assert!(rig.is_config_inhibited().await, "motion must remain inhibited until reconciliation");
    assert_eq!(
        rig.hold_state(ConfigDomain::Keepout).await,
        Some(HoldState::Reconciling),
        "dir-sync failure must transition hold to Reconciling"
    );

    // Follow-up write while Reconciling is refused CONFIG_BUSY.
    let (plan_busy, ..) = keepout_plan(&rig, &pub_after_ds, vec![make_box("while_reconciling", 0.3)], 2, 10, rig.lease_gen, true);
    let busy_err = run_config_commit(&rig.sup, plan_busy, || Ok(()), |_, _| {})
        .await
        .unwrap_err();
    assert!(
        matches!(&busy_err, ArmError::Rejected { status: 409, code, .. } if code == "CONFIG_BUSY"),
        "expected CONFIG_BUSY while Reconciling after dir-sync failure, got {busy_err:?}"
    );
    assert!(rig.is_config_inhibited().await);

    rig.assert_executor_zero_alloc("rename failure and dir-sync failure");
    drop(_detached_guard);
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rename_failure_and_dir_sync_failure_legacy() {
    run_rename_and_dir_sync_failures_test(RtOwner::Legacy).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rename_failure_and_dir_sync_failure_executor() {
    run_rename_and_dir_sync_failures_test(RtOwner::Executor).await;
}
