//! Dual-owner (`OWNER_LEGACY` and `OWNER_EXECUTOR`) integration tests for 1.6.4 grasp backends:
//! planner selection by grasp task, compatibility alias precedence/conflicts, 5-DOF / exec-off
//! `TASK_UNSUPPORTED`, unknown planner refusal at setup store, dry-run == live verdict parity,
//! zero dry-run mutations (`needs_model_switch`), and `capabilities.grasp_backends`.

#[path = "../common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::grasp::{
    self, BoxFuture, CamModel, DetectionFrame, DetectionSource, GraspSetup, ModeInfo, Planner,
    TASK_UNSUPPORTED,
};
use armd::kinematics::{self, Pose, Vec3};
use armd::model::{CameraMount, Capabilities, KeepoutBox, CAPABILITIES_VERSION};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::rt_core::requests::actions::{ActionSnapshot, DEFAULT_ACTION_DEADLINE};
use armd::supervisor::OWNER_EXECUTOR;
use armd::{ArmConfig, ArmError, ArmSupervisor, SupervisorInner};
use serde_json::{json, Map, Value};

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Owner {
    Legacy,
    Executor,
}

impl Owner {
    const BOTH: [Self; 2] = [Self::Legacy, Self::Executor];
}

struct RecordingSource {
    mode: Mutex<Result<ModeInfo, String>>,
    mode_calls: AtomicUsize,
    set_models_calls: AtomicUsize,
    set_inference_calls: AtomicUsize,
}

impl RecordingSource {
    fn ok(mode: ModeInfo) -> Self {
        Self {
            mode: Mutex::new(Ok(mode)),
            mode_calls: AtomicUsize::new(0),
            set_models_calls: AtomicUsize::new(0),
            set_inference_calls: AtomicUsize::new(0),
        }
    }

    fn unreachable() -> Self {
        Self {
            mode: Mutex::new(Err("provider offline".into())),
            mode_calls: AtomicUsize::new(0),
            set_models_calls: AtomicUsize::new(0),
            set_inference_calls: AtomicUsize::new(0),
        }
    }
}

impl DetectionSource for RecordingSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }

    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        self.set_inference_calls.fetch_add(1, Ordering::SeqCst);
        Box::pin(async { Ok(()) })
    }

    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async { Ok(None) })
    }

    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        self.mode_calls.fetch_add(1, Ordering::SeqCst);
        let res = self.mode.lock().unwrap().clone();
        Box::pin(async move { res })
    }

    fn set_models(&self, _body: &Value) -> BoxFuture<'_, Result<(u16, Value), String>> {
        self.set_models_calls.fetch_add(1, Ordering::SeqCst);
        Box::pin(async { Ok((200, json!({"generation": 99}))) })
    }
}

fn mounted_dm() -> (ArmConfig, GraspSetup) {
    let mut c = ArmConfig::rebot_dm();
    c.camera_mount = CameraMount {
        rot_deg: 90.0,
        tilt_deg: -38.0,
        offset_m: Some([-0.0731, 0.0005, 0.0660]),
        ..CameraMount::default()
    };
    let s = GraspSetup {
        fx_px: 824.0,
        fy_px: 824.0,
        camera_tilt_deg: -38.0,
        ..GraspSetup::default()
    };
    (c, s)
}

fn solve_camera_down(config: &ArmConfig, setup: &GraspSetup, lens: Vec3) -> [f64; 6] {
    let arm = &config.arm_model;
    let cam = CamModel::assumed(arm, setup, &config.camera_mount);
    let az = lens[1].atan2(lens[0]);
    let r0 = kinematics::mat_mul(
        &kinematics::axis_r(&[0.0, 0.0, 1.0], az),
        &grasp::look_down(&arm.fk(&INSPECT).r),
    );
    let r = grasp::camera_down(&r0, &cam.rec);
    let off = kinematics::mat_vec(&r, &cam.offset);
    let goal = Pose::new(r, kinematics::sub(&lens, &off));
    let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
    let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
    let mut q = INSPECT;
    q[0] = az;
    for _ in 0..200 {
        let sol = arm.solve_dls(&goal, &q, &lo, &hi, kinematics::PAR.w);
        q = sol.q;
        if sol.ok {
            return q;
        }
    }
    panic!("camera-down start at {lens:?} unreachable");
}

fn banana(mid: [f64; 2], rc: f64, half_deg: f64, w: f64, turn_deg: f64) -> Vec<[f64; 2]> {
    let n = 12;
    let (h, t) = (half_deg.to_radians(), turn_deg.to_radians());
    let mut pts = Vec::new();
    for k in 0..=n {
        let a = -h + 2.0 * h * k as f64 / n as f64;
        pts.push([(rc + w / 2.0) * a.cos(), (rc + w / 2.0) * a.sin()]);
    }
    for k in (0..=n).rev() {
        let a = -h + 2.0 * h * k as f64 / n as f64;
        pts.push([(rc - w / 2.0) * a.cos(), (rc - w / 2.0) * a.sin()]);
    }
    pts.iter()
        .map(|p| {
            let x = p[0] - rc;
            let (xr, yr) = (x * t.cos() - p[1] * t.sin(), x * t.sin() + p[1] * t.cos());
            [mid[0] + xr, mid[1] + yr]
        })
        .collect()
}

struct Scene {
    owner: Owner,
    sup: Arc<ArmSupervisor>,
    handle: Option<RtExecutorHandle>,
    start: Pose,
    cam: CamModel,
    setup: GraspSetup,
}

impl Scene {
    async fn start(owner: Owner, config: ArmConfig, setup: GraspSetup, q: Vec<f32>) -> Self {
        let dof = config.dof;
        let arm_dof = config.arm_dof();
        let cam = CamModel::assumed(&config.arm_model, &setup, &config.camera_mount);
        let q_arm: Vec<f64> = q.iter().take(arm_dof).map(|v| f64::from(*v)).collect();
        let start = config.arm_model.fk(&q_arm);
        let sup = Arc::new(ArmSupervisor::new(config));
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            assert_eq!(q.len(), dof);
            inner.commanded_positions = q.clone();
            inner.measured_positions = q.clone();
            inner.target_positions = q;
            inner.set_grasp_setup(setup.clone());
        }
        let handle = match owner {
            Owner::Legacy => None,
            Owner::Executor => {
                let h = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .unwrap();
                let hub = sup.hub();
                tokio::time::timeout(Duration::from_secs(2), async {
                    while hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                })
                .await
                .expect("executor publishes initial observation");
                assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
                Some(h)
            }
        };
        Self { owner, sup, handle, start, cam, setup }
    }

    async fn start_dm(owner: Owner, tasks: Value, keepouts: Vec<KeepoutBox>, lens: Vec3) -> Self {
        let (mut cfg, mut setup) = mounted_dm();
        if !keepouts.is_empty() {
            cfg.workspace.as_mut().unwrap().keepout_boxes.extend(keepouts);
        }
        setup = setup.patched(&json!({"tasks": tasks})).expect("valid tasks setup");
        let q6 = solve_camera_down(&cfg, &setup, lens);
        let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q6[i] as f32 } else { 0.0 }).collect();
        Self::start(owner, cfg, setup, q7).await
    }

    async fn start_so101(owner: Owner, tasks: Value) -> Self {
        let cfg = armd::tool::baseline_arm_config_for_robot("so101").expect("so101 profile");
        let base_setup = cfg.grasp.clone().expect("so101 has grasp setup");
        let setup = base_setup.patched(&json!({"tasks": tasks})).expect("valid so101 tasks");
        let q6 = vec![0.0f32; cfg.dof];
        Self::start(owner, cfg, setup, q6).await
    }

    fn request(&self, poly: &[[f64; 2]], h: f64) -> Value {
        let table = self.setup.table_z_m;
        let norm = |p: [f64; 2]| self.cam.to_norm(p);
        let mut b = [1.0f64, 1.0, 0.0, 0.0];
        for z in [table, table + h] {
            for v in poly {
                let px = norm(self.cam.project(&self.start, &[v[0], v[1], z]).expect("in view"));
                b = [b[0].min(px[0]), b[1].min(px[1]), b[2].max(px[0]), b[3].max(px[1])];
            }
        }
        let contour: Vec<[f64; 2]> = poly
            .iter()
            .map(|v| norm(self.cam.project(&self.start, &[v[0], v[1], table + h / 2.0]).unwrap()))
            .collect();
        json!({
            "label": "banana",
            "box_norm": b,
            "frame_id": 7,
            "evidence": {"contour": contour, "height_m": [h * 0.9, h]}
        })
    }

    async fn prepare_live(&self, body: &Value) -> Result<grasp::PendingGrasp, ArmError> {
        match self.owner {
            Owner::Legacy => {
                let inner = self.sup.inner().read().await;
                grasp::prepare(&inner, body, inner.safety.epoch_id())
            }
            Owner::Executor => {
                let adm = self.sup.capture_admission_stamp();
                let snap = ActionSnapshot::capture(
                    &self.sup,
                    adm,
                    Instant::now() + DEFAULT_ACTION_DEADLINE,
                )
                .await?;
                let epoch = snap.owner.authority.epoch;
                grasp::prepare_from_snapshot(&snap, body, epoch)
            }
        }
    }

    fn stop(mut self) {
        if let Some(h) = self.handle.take() {
            h.stop_and_join();
        }
    }
}

fn strip_non_deterministic(mut m: Map<String, Value>, strip_task_fields: bool) -> Map<String, Value> {
    if strip_task_fields {
        m.remove("task_supported");
        m.remove("task_reason");
        m.remove("planner");
    }
    if let Some(Value::Object(search)) = m.get_mut("search") {
        search.remove("elapsed_ms");
    }
    m
}

fn mode_with_models(resident_det: Option<&str>, kind: &str, depth_metric: bool) -> ModeInfo {
    ModeInfo::parse(Some(&json!({
        "mode": "yolo",
        "available": {"yolo": true, "depth": true},
        "model": {"kind": kind},
        "depth_model": {"metric": depth_metric},
        "models": {
            "generation": 5,
            "swap": {"state": "idle", "generation": 5},
            "resident": {"detector": resident_det, "depth": null},
            "catalogue": [
                {"name": "det", "kind": "detect", "ion_mb": 12.0},
                {"name": "seg", "kind": "segment", "ion_mb": 19.5},
                {"name": "zd", "kind": "depth", "ion_mb": 20.5}
            ]
        },
        "ion": {"base_mb": 21.5, "used_mb": 33.5, "total_mb": 62.9, "reserve_mb": 8.0}
    })))
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn default_compatibility_and_setup_round_trip_both_owners() {
    // Stored setup without `planner` round-trips byte-equal with no `"planner"` key.
    let base = GraspSetup::default();
    let patched = base
        .patched(&json!({"tasks": {"plain": {"overrides": {"approach_speed_mps": 0.08}}}}))
        .unwrap();
    let task_json = serde_json::to_value(&patched.tasks["plain"]).unwrap();
    assert_eq!(task_json, json!({"overrides": {"approach_speed_mps": 0.08}}));
    assert!(!task_json.as_object().unwrap().contains_key("planner"));
    let round_trip = base.patched(&serde_json::to_value(&patched).unwrap()).unwrap();
    assert_eq!(serde_json::to_string(&round_trip).unwrap(), serde_json::to_string(&patched).unwrap());

    let src = RecordingSource::ok(mode_with_models(Some("det"), "detect", false));
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(owner, json!({"plain": {}}), vec![], [0.30, 0.0, 0.26]).await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let mut req_none = sc.request(&poly, 0.035);
        req_none["dry_run"] = json!(true);

        let mut req_legacy = req_none.clone();
        req_legacy["strategy"] = json!("legacy");

        let mut req_task = req_none.clone();
        req_task["task"] = json!("plain");

        let d_none = grasp::dry_run_task(&sc.sup, &src, &req_none).await.fields();
        let d_legacy = grasp::dry_run_task(&sc.sup, &src, &req_legacy).await.fields();
        let d_task = grasp::dry_run_task(&sc.sup, &src, &req_task).await.fields();

        assert_eq!(d_none["reachable"], json!(true), "{owner:?}: {d_none:?}");
        assert!(
            !d_none.contains_key("planner")
                && !d_none.contains_key("strategy")
                && !d_none.contains_key("selected_candidate"),
            "{owner:?}: default dry-run must stay byte-identical to 1.6.3 (no added planner key): {d_none:?}"
        );
        assert_eq!(d_none, d_legacy, "{owner:?}: default vs strategy=legacy must be byte-identical");
        assert!(!d_task.contains_key("planner"), "{owner:?}: task omitting planner must omit planner key");
        assert_eq!(d_task["task_supported"], json!(true));
        assert!(d_task["task_reason"].is_null());
        assert_eq!(
            strip_non_deterministic(d_task, true),
            d_none,
            "{owner:?}: task without planner must match no-task dry-run"
        );
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn task_planner_selects_adaptive_and_matches_strategy_both_owners() {
    let src = RecordingSource::ok(mode_with_models(Some("seg"), "segment", false));
    for owner in Owner::BOTH {
        // Target at x=0.42 m (max_tool_tilt_deg=0): top-down fails reach, adaptive oblique succeeds.
        let sc = Scene::start_dm(
            owner,
            json!({"oblique": {"planner": "adaptive", "overrides": {"max_tool_tilt_deg": 0.0}}}),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let base_req = sc.request(&poly, 0.035);

        let mut dry_task = base_req.clone();
        dry_task["dry_run"] = json!(true);
        dry_task["task"] = json!("oblique");

        let mut dry_strat = base_req.clone();
        dry_strat["dry_run"] = json!(true);
        dry_strat["strategy"] = json!("adaptive");
        dry_strat["overrides"] = json!({"max_tool_tilt_deg": 0.0});

        let v_task = grasp::dry_run_task(&sc.sup, &src, &dry_task).await.fields();
        let v_strat = grasp::dry_run_task(&sc.sup, &src, &dry_strat).await.fields();

        assert_eq!(v_task["reachable"], json!(true), "{owner:?}: {v_task:?}");
        assert_eq!(v_task["planner"], json!("adaptive"));
        assert!(!v_strat.contains_key("planner"), "{owner:?}: strategy-only dry-run keeps 1.6.3 keys");
        assert_eq!(v_task["outcome"], json!("selected"));
        assert_eq!(v_task["task_supported"], json!(true));
        assert!(v_task["task_reason"].is_null());
        assert_eq!(
            strip_non_deterministic(v_task, true),
            strip_non_deterministic(v_strat, false),
            "{owner:?}: task planner=adaptive must match strategy=adaptive except planner/task/elapsed_ms"
        );

        // Live prepare + plan via task alone (no `strategy` field in body).
        let mut live_req = base_req.clone();
        live_req["task"] = json!("oblique");
        let pending = sc.prepare_live(&live_req).await.expect("live task prepare");
        assert_eq!(pending.request.planner, Planner::Adaptive);
        assert!(pending.adaptive.is_some());
        let planned = grasp::plan(pending).expect("live task plan");
        assert!(planned.adaptive.is_some(), "{owner:?}: oblique chord route selected");
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn alias_match_and_conflict_both_owners() {
    let src = RecordingSource::ok(mode_with_models(Some("seg"), "segment", false));
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({
                "td_explicit": {"planner": "top_down"},
                "ad_explicit": {"planner": "adaptive"},
                "omitted": {}
            }),
            vec![],
            [0.30, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let base_req = sc.request(&poly, 0.035);

        // Matching aliases accepted (both dry-run and live prepare).
        for (task, strat, want, expect_planner_key) in [
            ("td_explicit", "legacy", Planner::TopDown, Some("top_down")),
            ("ad_explicit", "adaptive", Planner::Adaptive, Some("adaptive")),
            ("omitted", "adaptive", Planner::Adaptive, None),
        ] {
            let mut body = base_req.clone();
            body["task"] = json!(task);
            body["strategy"] = json!(strat);
            let mut dry_body = body.clone();
            dry_body["dry_run"] = json!(true);
            let dry = grasp::dry_run_task(&sc.sup, &src, &dry_body).await.fields();
            assert_eq!(dry["reachable"], json!(true), "{owner:?} {task}+{strat}: {dry:?}");
            assert_eq!(dry.get("planner").and_then(Value::as_str), expect_planner_key);
            let pending = sc.prepare_live(&body).await.expect("matching alias live prepare");
            assert_eq!(pending.request.planner, want);
        }

        // Conflicting aliases rejected with INVALID_COMMAND naming both values.
        for (task, strat, expect_a, expect_b) in [
            ("ad_explicit", "legacy", "adaptive", "legacy"),
            ("td_explicit", "adaptive", "top_down", "adaptive"),
        ] {
            let mut body = base_req.clone();
            body["task"] = json!(task);
            body["strategy"] = json!(strat);
            let mut dry_body = body.clone();
            dry_body["dry_run"] = json!(true);

            let dry = grasp::dry_run_task(&sc.sup, &src, &dry_body).await.fields();
            assert_eq!(dry["reachable"], json!(false), "{owner:?} {task}+{strat}: {dry:?}");
            assert_eq!(dry["code"], json!("INVALID_COMMAND"), "{dry:?}");
            let msg = dry["message"].as_str().unwrap_or("");
            assert!(
                msg.contains(task) && msg.contains(expect_a) && msg.contains(expect_b),
                "{owner:?}: conflict message must name task and both planners: {msg}"
            );

            let err = sc.prepare_live(&body).await.err().expect("conflict must fail live");
            let api = armd::api::rest::ApiError::from(err);
            assert_eq!(api.code.as_deref().unwrap_or(&api.error), "INVALID_COMMAND");
            assert!(
                api.message.contains(task)
                    && api.message.contains(expect_a)
                    && api.message.contains(expect_b),
                "{owner:?}: live conflict message must name both: {}",
                api.message
            );
        }
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn unsupported_planner_on_5dof_refuses_with_task_unsupported_and_no_macro_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_so101(owner, json!({"ad5": {"planner": "adaptive"}})).await;
        let src = RecordingSource::unreachable();
        let body = json!({
            "label": "cup",
            "box_norm": [0.45, 0.45, 0.55, 0.55],
            "frame_id": 1,
            "task": "ad5"
        });
        let mut dry_body = body.clone();
        dry_body["dry_run"] = json!(true);

        // Dry-run: TASK_UNSUPPORTED, task_supported: false, same reason naming task + planner + remedy,
        // without even needing to query the vision provider.
        let dry = grasp::dry_run_task(&sc.sup, &src, &dry_body).await.fields();
        assert_eq!(dry["reachable"], json!(false), "{owner:?}: {dry:?}");
        assert_eq!(dry["code"], json!(TASK_UNSUPPORTED), "{owner:?}: {dry:?}");
        assert_eq!(dry["task_supported"], json!(false), "{owner:?}: {dry:?}");
        assert_eq!(dry["planner"], json!("adaptive"), "{owner:?}: {dry:?}");
        let reason = dry["task_reason"].as_str().expect("task_reason");
        assert_eq!(dry["message"].as_str(), Some(reason));
        assert!(
            reason.contains("ad5")
                && reason.contains("adaptive")
                && reason.contains("6-DOF")
                && reason.contains("top_down"),
            "{owner:?}: reason must name task, planner, cause, and remedy: {reason}"
        );
        assert_eq!(src.mode_calls.load(Ordering::SeqCst), 0, "no provider read on static arm refusal");

        // Live prepare: identical TASK_UNSUPPORTED code & reason, zero BeginMacro.
        let err = sc.prepare_live(&body).await.err().expect("5-DOF adaptive task must fail live");
        let api = armd::api::rest::ApiError::from(err);
        assert_eq!(api.status.as_u16(), 422);
        assert_eq!(api.code.as_deref(), Some(TASK_UNSUPPORTED));
        assert_eq!(api.message, reason, "{owner:?}: live and dry-run reason must match verbatim");
        assert!(sc.sup.get_observation().await.action.is_none(), "no macro started");

        // Strategy-sourced adaptive (no task planner) keeps existing UNSUPPORTED code.
        let strat_body = json!({
            "label": "cup",
            "box_norm": [0.45, 0.45, 0.55, 0.55],
            "frame_id": 1,
            "strategy": "adaptive"
        });
        let strat_err = sc.prepare_live(&strat_body).await.err().expect("strategy adaptive on 5-DOF");
        let strat_api = armd::api::rest::ApiError::from(strat_err);
        assert_eq!(strat_api.code.as_deref().unwrap_or(&strat_api.error), "UNSUPPORTED");
        assert!(strat_api.message.contains("6-DOF"), "{}", strat_api.message);
        sc.stop();
    }
}

#[test]
fn unknown_planner_id_refused_at_task_save() {
    let base = GraspSetup::default();
    let err = base
        .patched(&json!({"tasks": {"bad": {"planner": "learned_v99"}}}))
        .expect_err("unknown planner id must be rejected at setup store");
    assert!(
        err.contains("learned_v99") || err.contains("unknown variant"),
        "unexpected error: {err}"
    );
    let err_type = base
        .patched(&json!({"tasks": {"bad": {"planner": 42}}}))
        .expect_err("non-string planner must be rejected");
    assert!(!err_type.is_empty());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dry_run_equals_live_verdict_on_same_snapshot_both_owners() {
    for owner in Owner::BOTH {
        // Blocking keep-out wall makes the adaptive task infeasible in the same phase live and dry-run.
        let wall = KeepoutBox {
            name: "wall".into(),
            min_m: [0.20, -0.20, 0.01],
            max_m: [0.45, 0.20, 0.22],
        };
        let sc = Scene::start_dm(
            owner,
            json!({
                "ad_block": {"planner": "adaptive"},
                "ad_metric": {"planner": "adaptive", "requires": {"depth": "metric"}}
            }),
            vec![wall],
            [0.30, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let src = RecordingSource::ok(mode_with_models(Some("seg"), "segment", false));

        let mut req = sc.request(&poly, 0.035);
        req["task"] = json!("ad_block");
        let mut dry_req = req.clone();
        dry_req["dry_run"] = json!(true);

        let dry = grasp::dry_run_task(&sc.sup, &src, &dry_req).await.fields();
        assert_eq!(dry["reachable"], json!(false), "{owner:?}: {dry:?}");
        let pending = sc.prepare_live(&req).await.expect("prepare succeeds before plan refusal");
        let live_err = grasp::plan(pending).err().expect("live plan refuses identically");
        match live_err {
            ArmError::Detailed { code, details, .. } => {
                assert_eq!(json!(code), dry["code"], "{owner:?}: dry-run vs live code");
                assert_eq!(details["failing_phase"], dry["failing_phase"], "{owner:?}: failing_phase");
            }
            other => panic!("{owner:?}: expected Detailed error, got {other:?}"),
        }
        sc.stop();

        // Requirement failure parity: non-metric depth refused identically in dry-run and live preflight.
        let sc2 = Scene::start_dm(
            owner,
            json!({"ad_metric": {"planner": "adaptive", "requires": {"depth": "metric"}}}),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        let poly2 = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let mut req2 = sc2.request(&poly2, 0.035);
        req2["task"] = json!("ad_metric");
        let mut dry_req2 = req2.clone();
        dry_req2["dry_run"] = json!(true);

        let dry2 = grasp::dry_run_task(&sc2.sup, &src, &dry_req2).await.fields();
        assert_eq!(dry2["reachable"], json!(false), "{owner:?}: {dry2:?}");
        assert_eq!(dry2["code"], json!(TASK_UNSUPPORTED));
        assert_eq!(dry2["task_supported"], json!(false));

        let pending2 = sc2.prepare_live(&req2).await.unwrap();
        let mut planned2 = grasp::plan(pending2).unwrap();
        let pre_err = grasp::preflight(&src, &mut planned2).await.err().expect("preflight refuses");
        let api2 = armd::api::rest::ApiError::from(pre_err);
        assert_eq!(api2.code.as_deref(), Some(TASK_UNSUPPORTED));
        assert!(
            api2.message.contains(dry2["task_reason"].as_str().unwrap()),
            "{owner:?}: live '{}' vs dry '{}'",
            api2.message,
            dry2["task_reason"]
        );
        sc2.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zero_dry_run_mutations_and_needs_model_switch_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({
                "plain_ad": {
                    "planner": "adaptive"
                },
                "seg_ad": {
                    "planner": "adaptive",
                    "models": {"detector": "seg"},
                    "requires": {"model_kind": "segment"}
                },
                "seg_metric_bad": {
                    "planner": "adaptive",
                    "models": {"detector": "seg"},
                    "requires": {"model_kind": "segment", "depth": "metric"}
                },
                "over_ion": {
                    "planner": "adaptive",
                    "models": {"detector": "seg", "depth": "zd"}
                }
            }),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        // Enable leases with NO lease held to prove dry-run is lease-free and mutation-free.
        if owner == Owner::Legacy {
            sc.sup.inner().write().await.lease_enabled = true;
        }
        let q_before = sc.sup.get_observation().await.commanded_positions;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let src = RecordingSource::ok(mode_with_models(Some("det"), "detect", false));

        // 1. Compatible model switch needed -> needs_model_switch: true, zero set_models calls.
        let mut req = sc.request(&poly, 0.035);
        req["dry_run"] = json!(true);
        req["task"] = json!("seg_ad");
        let dry = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{owner:?}: {dry:?}");
        assert_eq!(dry["planner"], json!("adaptive"));
        assert_eq!(dry["task_supported"], json!(true));
        assert_eq!(dry["task_reason"], json!("needs model switch"));
        assert_eq!(dry["needs_model_switch"], json!(true));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);
        assert_eq!(src.set_inference_calls.load(Ordering::SeqCst), 0);
        assert!(sc.sup.get_observation().await.action.is_none());
        assert_eq!(sc.sup.get_observation().await.commanded_positions, q_before);

        // 2. Resident already matches -> needs_model_switch omitted.
        *src.mode.lock().unwrap() = Ok(mode_with_models(Some("seg"), "segment", false));
        let dry_same = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry_same["task_supported"], json!(true), "{owner:?}: {dry_same:?}");
        assert!(dry_same["task_reason"].is_null());
        assert!(!dry_same.contains_key("needs_model_switch"));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);

        // 3. Switching detector while leaving non-metric depth unchanged fails unchanged reqs now.
        *src.mode.lock().unwrap() = Ok(mode_with_models(Some("det"), "detect", false));
        req["task"] = json!("seg_metric_bad");
        let dry_bad_depth = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry_bad_depth["reachable"], json!(false), "{owner:?}: {dry_bad_depth:?}");
        assert_eq!(dry_bad_depth["code"], json!(TASK_UNSUPPORTED));
        assert_eq!(dry_bad_depth["task_supported"], json!(false));
        assert_eq!(dry_bad_depth["needs_model_switch"], json!(true));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);

        // 4. Over-ION switch refused -> task_supported: false, TASK_UNSUPPORTED, still reports needs_model_switch, zero switches.
        req["task"] = json!("over_ion");
        let dry_over = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry_over["reachable"], json!(false), "{owner:?}: {dry_over:?}");
        assert_eq!(dry_over["code"], json!(TASK_UNSUPPORTED));
        assert_eq!(dry_over["task_supported"], json!(false));
        assert_eq!(dry_over["needs_model_switch"], json!(true));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);

        // 5. Unreachable provider with adaptive chord task (no requires/models) fails closed in dry-run like live.
        let offline = RecordingSource::unreachable();
        req["task"] = json!("plain_ad");
        let dry_off = grasp::dry_run_task(&sc.sup, &offline, &req).await.fields();
        assert_eq!(dry_off["reachable"], json!(false), "{owner:?}: {dry_off:?}");
        assert_eq!(dry_off["code"], json!("DETECTION_UNAVAILABLE"));
        sc.stop();
    }
}

#[test]
fn capability_list_per_profile() {
    // 6-DOF rebot_dm: both top_down and adaptive available.
    let dm = Capabilities::from_config(&ArmConfig::rebot_dm());
    assert_eq!(dm.version, CAPABILITIES_VERSION);
    assert_eq!(dm.version, 12);
    assert!(dm.grasp && dm.grasp_select && dm.grasp_select_exec);
    assert_eq!(dm.grasp_backends.len(), 2);
    assert_eq!(dm.grasp_backends[0].name, "top_down");
    assert!(dm.grasp_backends[0].available && dm.grasp_backends[0].reason.is_none());
    assert_eq!(dm.grasp_backends[1].name, "adaptive");
    assert!(dm.grasp_backends[1].available && dm.grasp_backends[1].reason.is_none());

    // 5-DOF so101: top_down available, adaptive unavailable with 6-DOF reason.
    let so101 = armd::tool::baseline_arm_config_for_robot("so101").expect("so101");
    let so = Capabilities::from_config(&so101);
    assert_eq!(so.version, 12);
    assert!(so.grasp && !so.grasp_select && !so.grasp_select_exec);
    assert_eq!(so.grasp_backends.len(), 2);
    assert_eq!(so.grasp_backends[0].name, "top_down");
    assert!(so.grasp_backends[0].available && so.grasp_backends[0].reason.is_none());
    assert_eq!(so.grasp_backends[1].name, "adaptive");
    assert!(!so.grasp_backends[1].available);
    assert!(
        so.grasp_backends[1].reason.as_deref().is_some_and(|r| r.contains("6-DOF")),
        "{:?}",
        so.grasp_backends[1]
    );

    // Generic profile without grasp setup: neither backend available, both report reason.
    let gen = Capabilities::from_config(&ArmConfig::default());
    assert_eq!(gen.version, 12);
    assert!(!gen.grasp && !gen.grasp_select_exec);
    assert_eq!(gen.grasp_backends.len(), 2);
    assert!(gen.grasp_backends.iter().all(|b| !b.available && b.reason.is_some()));
}
