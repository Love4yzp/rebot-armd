//! Adaptive route telemetry, REST/WS wire-shape parity, early-terminal binding,
//! urgent cancellation, error-metadata preservation, and structured INFO log tests.
//!
//! Covers:
//! - `top_down` and `chord` dry-run `grasp_selection` (over real registered REST HTTP route and
//!   WS) + admitted `action.measurement.grasp_selection`, full summary preserved across execution
//!   failure (`TARGET_LOST`) on both `OWNER_LEGACY` and `OWNER_EXECUTOR`
//! - legacy non-adaptive dry-run and admitted grasp replies remain unchanged (no `grasp_selection`)
//! - early executor terminal race (Stop/E-stop fired after RT admission and before sidecar commit)
//!   still freezes `measurement.grasp_selection` on the terminal record
//! - nested `details.grasp_selection` across plan refusal, WS preflight refusal, WS `LEASE_LOST`,
//!   WS `OWNER_TRANSFERRED` / `EXECUTOR_UNAVAILABLE`, WS urgent cancellation (`STOPPED`),
//!   `begin_macro_spec` refusal, and `ESTOP_ACTIVE` (preserving `safety_state: "EStop"`)
//! - `MAX_SUMMARY_REJECTION_CODES` deterministic truncation bound
//! - structured INFO log (`grasp_selection`) emitted exactly once per selection (admitted,
//!   dry-run, refused) on both owners, correlated by client wire `request_id`, with canonical
//!   JSON payload matching the wire/measurement summary field-for-field

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::api::rest::ApiError;
use armd::grasp::{
    self, BoxFuture, CamModel, Detection, DetectionFrame, DetectionSource, GraspDeps, GraspSetup,
    ModeInfo,
};
use armd::grasp_select::{
    GraspSelectionSummary, Outcome, Selection, MAX_SUMMARY_CANDIDATES, MAX_SUMMARY_REJECTION_CODES,
};
use armd::kinematics::{self, Pose, Vec3};
use armd::model::{CameraMount, KeepoutBox};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::rt_core::requests::actions::{ActionSnapshot, DEFAULT_ACTION_DEADLINE};
use armd::supervisor::OWNER_EXECUTOR;
use armd::{ArmConfig, ArmError, ArmSupervisor, OperatorAuth, SupervisorInner};
use axum::body::Body;
use axum::http::{Request, StatusCode};
use axum::response::IntoResponse;
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::sync::Notify;
use tokio_tungstenite::tungstenite::Message as WsMsg;
use tower::ServiceExt;
use tracing::field::{Field, Visit};
use tracing_subscriber::layer::{Context, SubscriberExt};
use tracing_subscriber::Layer;

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];

fn make_frame(
    frame_id: u64,
    captured_at: Instant,
    policy_captured_at: Option<Instant>,
    model_generation: Option<u64>,
    dets: Vec<Detection>,
) -> DetectionFrame {
    DetectionFrame {
        frame_id,
        captured_at,
        policy_captured_at,
        image_size_px: [640.0, 360.0],
        detections: dets,
        depth: None,
        model_generation,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Owner {
    Legacy,
    Executor,
}

impl Owner {
    const BOTH: [Self; 2] = [Self::Legacy, Self::Executor];
}

struct TelemetryScene {
    owner: Owner,
    sup: Arc<ArmSupervisor>,
    handle: Option<RtExecutorHandle>,
    ticker: Option<tokio::task::JoinHandle<()>>,
    start: Pose,
    cam: CamModel,
    setup: GraspSetup,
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
        settle_delay_s: 0.05,
        lost_timeout_s: 0.4,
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

impl TelemetryScene {
    async fn start(owner: Owner, lens: Vec3, keepouts: Vec<KeepoutBox>, lease_enabled: bool) -> Self {
        let (mut cfg, setup) = mounted_dm();
        if !keepouts.is_empty() {
            cfg.workspace.as_mut().unwrap().keepout_boxes.extend(keepouts);
        }
        let q6 = solve_camera_down(&cfg, &setup, lens);
        let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q6[i] as f32 } else { 0.0 }).collect();
        let cam = CamModel::assumed(&cfg.arm_model, &setup, &cfg.camera_mount);
        let start = cfg.arm_model.fk(&q6);
        let sup = Arc::new(ArmSupervisor::new(cfg));
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            inner.commanded_positions = q7.clone();
            inner.measured_positions = q7.clone();
            inner.target_positions = q7;
            inner.set_grasp_setup(setup.clone());
            inner.lease_enabled = lease_enabled;
        }
        let (handle, ticker) = match owner {
            Owner::Legacy => {
                let s_tick = sup.clone();
                let t = tokio::spawn(async move {
                    loop {
                        s_tick.tick(0.01).await;
                        {
                            let mut inner = s_tick.inner().write().await;
                            let cmd = inner.commanded_positions.clone();
                            inner.measured_positions = cmd;
                            inner.measured_velocities.fill(0.0);
                        }
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                });
                (None, Some(t))
            }
            Owner::Executor => {
                let h = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .unwrap();
                if !lease_enabled {
                    h.attach_external_reply_sink(Arc::new(|_, _| {
                        armd::rt_core::broker::DeliveryDecision::Delivered
                    }));
                }
                let hub = sup.hub();
                tokio::time::timeout(Duration::from_secs(2), async {
                    while hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                })
                .await
                .expect("executor publishes initial observation");
                assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
                (Some(h), None)
            }
        };
        Self { owner, sup, handle, ticker, start, cam, setup }
    }

    fn adaptive_request(&self, poly: &[[f64; 2]], h: f64, overrides: Value) -> Value {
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
        let mut req = json!({
            "label": "banana",
            "box_norm": b,
            "frame_id": 7,
            "strategy": "adaptive",
            "evidence": {"contour": contour, "height_m": [h * 0.9, h]}
        });
        if overrides.is_object() {
            req["overrides"] = overrides;
        }
        req
    }

    fn legacy_request(&self, poly: &[[f64; 2]], h: f64) -> Value {
        let mut req = self.adaptive_request(poly, h, Value::Null);
        let obj = req.as_object_mut().unwrap();
        obj.remove("strategy");
        obj.remove("evidence");
        req
    }

    async fn prepare_live(&self, body: &Value, request_id: u64) -> Result<grasp::PendingGrasp, ArmError> {
        let mut pending = match self.owner {
            Owner::Legacy => {
                let inner = self.sup.inner().read().await;
                grasp::prepare(&inner, body, inner.safety.epoch_id())?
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
                grasp::prepare_from_snapshot(&snap, body, epoch)?
            }
        };
        pending.set_request_id(request_id);
        Ok(pending)
    }

    async fn begin_planned(
        &self,
        planned: grasp::PlannedGrasp,
        src: Arc<dyn DetectionSource>,
    ) -> Result<u64, ArmError> {
        let stamp = self.sup.capture_admission_stamp();
        match self.owner {
            Owner::Legacy => {
                let mut inner = self.sup.inner().write().await;
                grasp::begin_with_stamp(&mut inner, stamp, &self.sup, src, planned)
                    .map(|(id, _)| id)
            }
            Owner::Executor => grasp::begin_executor(&self.sup, stamp, src, planned)
                .await
                .map(|(id, _)| id),
        }
    }

    async fn wait_action_terminal(&self, id: u64) -> (String, Option<String>, Option<Value>) {
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            assert!(Instant::now() < deadline, "action {id} did not end");
            let a_opt = match self.owner {
                Owner::Legacy => {
                    let obs = self.sup.observation().await.expect("observation");
                    obs.action
                        .filter(|a| a.id == id)
                        .or_else(|| obs.previous_action.filter(|a| a.id == id))
                }
                Owner::Executor => self.sup.hub().latest().and_then(|snap| {
                    snap.obs
                        .action
                        .as_ref()
                        .filter(|a| a.id == id)
                        .or_else(|| snap.obs.previous_action.as_ref().filter(|a| a.id == id))
                        .cloned()
                }),
            };
            if let Some(a) = a_opt {
                if a.state.as_str() != "running" {
                    return (
                        a.state.to_string(),
                        a.code.as_ref().map(|c| c.to_string()),
                        a.measurement,
                    );
                }
            }
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
    }

    fn stop(mut self) {
        if let Some(t) = self.ticker.take() {
            t.abort();
        }
        if let Some(h) = self.handle.take() {
            h.stop_and_join();
        }
    }
}

struct AlwaysStaleSource {
    stale_ts: Instant,
    next_id: AtomicUsize,
    pause_mode: Option<(Arc<Notify>, Arc<Notify>)>,
    fail_mode: bool,
}

impl AlwaysStaleSource {
    fn new() -> Self {
        Self {
            stale_ts: Instant::now() - Duration::from_secs(10),
            next_id: AtomicUsize::new(8),
            pause_mode: None,
            fail_mode: false,
        }
    }

    fn failing_mode() -> Self {
        Self {
            stale_ts: Instant::now() - Duration::from_secs(10),
            next_id: AtomicUsize::new(8),
            pause_mode: None,
            fail_mode: true,
        }
    }

    fn pausing_in_preflight(entered: Arc<Notify>, resume: Arc<Notify>) -> Self {
        Self {
            stale_ts: Instant::now() - Duration::from_secs(10),
            next_id: AtomicUsize::new(8),
            pause_mode: Some((entered, resume)),
            fail_mode: false,
        }
    }
}

impl DetectionSource for AlwaysStaleSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let id = self.next_id.fetch_add(1, Ordering::SeqCst) as u64;
        let ts = self.stale_ts;
        Box::pin(async move {
            tokio::time::sleep(Duration::from_millis(20)).await;
            Ok(Some(make_frame(id, ts, Some(ts), Some(1), vec![])))
        })
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        let pause = self.pause_mode.clone();
        let fail_mode = self.fail_mode;
        Box::pin(async move {
            if let Some((entered, resume)) = pause {
                entered.notify_one();
                resume.notified().await;
            }
            if fail_mode {
                return Err("provider unreachable".into());
            }
            Ok(ModeInfo::parse(Some(&json!({
                "mode": "yolo",
                "enabled": true,
                "available": {"yolo": true},
                "models": {"generation": 1}
            }))))
        })
    }
}

fn assert_summary_shape(gs: &Value, expected_route: Option<&str>, expected_outcome: &str) {
    let obj = gs.as_object().expect("grasp_selection must be a JSON object");
    assert!(obj.get("snapshot_id").and_then(Value::as_str).is_some_and(|s| !s.is_empty()));
    assert_eq!(obj.get("outcome").and_then(Value::as_str), Some(expected_outcome), "{gs}");
    assert_eq!(obj.get("selected_route").and_then(Value::as_str), expected_route, "{gs}");
    let ranked = obj.get("ranked_candidates").and_then(Value::as_array).expect("ranked_candidates");
    assert!(ranked.len() <= MAX_SUMMARY_CANDIDATES, "len {}", ranked.len());
    if expected_route.is_some() {
        let sel_id = obj.get("selected_candidate_id").and_then(Value::as_str).expect("selected_candidate_id");
        assert!(!ranked.is_empty(), "selected route must include winner: {gs}");
        assert_eq!(ranked[0].get("id").and_then(Value::as_str), Some(sel_id));
    } else {
        assert!(obj.get("selected_candidate_id").is_none_or(Value::is_null));
    }
    assert!(obj.get("rejections_by_phase").is_some_and(Value::is_object));
    assert!(obj.get("rejections_by_code").is_some_and(Value::is_object));
    assert!(obj.get("elapsed_ms").and_then(Value::as_f64).is_some_and(|v| v >= 0.0));
    assert!(obj.get("budget_ms").and_then(Value::as_f64).is_some_and(|v| v > 0.0));
}

#[derive(Default, Clone)]
struct EventCapture(Arc<Mutex<Vec<serde_json::Map<String, Value>>>>);

struct MapVisitor(serde_json::Map<String, Value>);

impl Visit for MapVisitor {
    fn record_u64(&mut self, f: &Field, v: u64) { self.0.insert(f.name().into(), json!(v)); }
    fn record_i64(&mut self, f: &Field, v: i64) { self.0.insert(f.name().into(), json!(v)); }
    fn record_f64(&mut self, f: &Field, v: f64) { self.0.insert(f.name().into(), json!(v)); }
    fn record_bool(&mut self, f: &Field, v: bool) { self.0.insert(f.name().into(), json!(v)); }
    fn record_str(&mut self, f: &Field, v: &str) { self.0.insert(f.name().into(), json!(v)); }
    fn record_debug(&mut self, f: &Field, v: &dyn std::fmt::Debug) {
        self.0.insert(f.name().into(), json!(format!("{v:?}")));
    }
}

impl<S: tracing::Subscriber> Layer<S> for EventCapture {
    fn on_event(&self, event: &tracing::Event<'_>, _ctx: Context<'_, S>) {
        let mut vis = MapVisitor(serde_json::Map::new());
        event.record(&mut vis);
        if vis.0.get("message").and_then(Value::as_str) == Some("grasp_selection") {
            vis.0.insert("level".into(), json!(event.metadata().level().as_str()));
            self.0.lock().unwrap().push(vis.0);
        }
    }
}

fn global_event_capture() -> &'static EventCapture {
    static GLOBAL_CAPTURE: std::sync::OnceLock<EventCapture> = std::sync::OnceLock::new();
    GLOBAL_CAPTURE.get_or_init(|| {
        let cap = EventCapture::default();
        let sub = tracing_subscriber::registry().with(cap.clone());
        let _ = tracing::subscriber::set_global_default(sub);
        cap
    })
}

fn build_router(sup: Arc<ArmSupervisor>, src: Arc<dyn DetectionSource>, tmp: &tempfile::TempDir) -> axum::Router {
    let deps = GraspDeps { source: src, setup_path: Some(tmp.path().join("grasp_setup.json")) };
    armd::api::create_router_with(
        sup,
        armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(),
        deps,
        OperatorAuth::disabled(),
    )
}

#[test]
fn rejection_code_summary_is_bounded_deterministically() {
    let mut by_code = BTreeMap::new();
    for i in 0..(MAX_SUMMARY_REJECTION_CODES + 25) {
        by_code.insert(format!("phase:CODE_{i:03}"), (i % 7) + 1);
    }
    let sel = Selection {
        snapshot_id: "snap-bound".into(),
        outcome: Outcome::Infeasible,
        code: Some("NO_CANDIDATE".into()),
        message: Some("none".into()),
        ranked: Vec::new(),
        rejected: Vec::new(),
        rejections_by_phase: BTreeMap::from([("phase", 100)]),
        rejections_by_code: by_code,
        evidence: json!({}),
        stats: Default::default(),
        elapsed_ms: 12.345,
        budget_ms: 1500,
        plan: None,
        best_refusal: None,
        top_advisory: None,
        top_candidate: None,
    };
    let summary = GraspSelectionSummary::from_selection(&sel, None);
    assert_eq!(summary.rejections_by_code.len(), MAX_SUMMARY_REJECTION_CODES);
    assert_eq!(summary.selected_route, None);
    assert_eq!(summary.selected_candidate_id, None);
    // Highest-frequency entries (count == 7) must all survive truncation.
    for (k, &v) in &sel.rejections_by_code {
        if v == 7 {
            assert_eq!(summary.rejections_by_code.get(k), Some(&7), "missing top entry {k}");
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn adaptive_route_telemetry_top_down_chord_refusal_dry_run_and_exec_failure() {
    let capture = global_event_capture();

    for owner in Owner::BOTH {
        // 1) Top-down winner: real REST HTTP dry-run + admitted measurement + full summary
        //    preserved across execution failure (`TARGET_LOST`), plus legacy non-adaptive parity.
        {
            let sc = TelemetryScene::start(owner, [0.30, 0.0, 0.26], vec![], false).await;
            let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
            let mut req = sc.adaptive_request(&poly, 0.035, Value::Null);
            req.as_object_mut().unwrap().remove("evidence");
            let src = Arc::new(AlwaysStaleSource::new());
            let tmp = tempfile::tempdir().unwrap();
            let router = build_router(sc.sup.clone(), src.clone(), &tmp);

            // Real registered REST route: `POST /api/v1/action/grasp` with `dry_run: true`.
            let mut dry_req = req.clone();
            dry_req["dry_run"] = json!(true);
            let resp = router
                .clone()
                .oneshot(
                    Request::builder()
                        .method("POST")
                        .uri("/api/v1/action/grasp")
                        .header("content-type", "application/json")
                        .body(Body::from(dry_req.to_string()))
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(resp.status(), StatusCode::OK);
            let dry_bytes = axum::body::to_bytes(resp.into_body(), 65_536).await.unwrap();
            let dry_json: Value = serde_json::from_slice(&dry_bytes).unwrap();
            assert_eq!(dry_json["reachable"], json!(true));
            assert_summary_shape(&dry_json["grasp_selection"], Some("top_down"), "selected");

            // Real registered REST route: live `POST /api/v1/action/grasp` returns connection-lease
            // error without running selection (WS-only live action model).
            let live_resp = router
                .clone()
                .oneshot(
                    Request::builder()
                        .method("POST")
                        .uri("/api/v1/action/grasp")
                        .header("content-type", "application/json")
                        .body(Body::from(req.to_string()))
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(live_resp.status(), StatusCode::CONFLICT);
            let live_bytes = axum::body::to_bytes(live_resp.into_body(), 65_536).await.unwrap();
            let live_json: Value = serde_json::from_slice(&live_bytes).unwrap();
            assert!(live_json.get("details").is_none_or(|d| d.get("grasp_selection").is_none()));

            // Legacy non-adaptive dry-run stays unchanged (no `grasp_selection` field).
            let mut leg_dry = sc.legacy_request(&poly, 0.035);
            leg_dry["dry_run"] = json!(true);
            let leg_resp = router
                .oneshot(
                    Request::builder()
                        .method("POST")
                        .uri("/api/v1/action/grasp")
                        .header("content-type", "application/json")
                        .body(Body::from(leg_dry.to_string()))
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(leg_resp.status(), StatusCode::OK);
            let leg_bytes = axum::body::to_bytes(leg_resp.into_body(), 65_536).await.unwrap();
            let leg_json: Value = serde_json::from_slice(&leg_bytes).unwrap();
            assert!(leg_json.get("grasp_selection").is_none(), "legacy dry-run must omit grasp_selection: {leg_json}");

            // Live admitted top-down adaptive grasp: exact full summary preserved through terminal.
            let pending = sc.prepare_live(&req, 101).await.unwrap();
            let planned = grasp::plan(pending).unwrap();
            assert!(planned.adaptive.is_none());
            let id = sc.begin_planned(planned, src).await.unwrap();
            let meas = sc.sup.action_measurement(id).await.expect("measurement at admission");
            assert_summary_shape(&meas["grasp_selection"], Some("top_down"), "selected");

            let (state, code, term_meas) = sc.wait_action_terminal(id).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_LOST")));
            let term_meas = term_meas.expect("terminal measurement preserved");
            assert_eq!(term_meas, meas, "{owner:?}: full summary must be preserved verbatim");
            sc.stop();
        }

        // 2) Chord winner: dry-run + admitted measurement + full summary preserved on TARGET_LOST,
        //    plus `ESTOP_ACTIVE` admission refusal preserves `safety_state: "EStop"` alongside
        //    nested `details.grasp_selection`, and `begin_macro_spec` refusal attaches summary once.
        {
            let sc = TelemetryScene::start(owner, [0.42, 0.0, 0.26], vec![], false).await;
            let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
            let src = Arc::new(AlwaysStaleSource::new());

            let dry = grasp::dry_run_task(&sc.sup, src.as_ref(), &req).await.fields();
            assert_eq!(dry["reachable"], json!(true));
            assert_summary_shape(&dry["grasp_selection"], Some("chord"), "selected");

            // Live chord grasp admitted + terminal preservation.
            let req_id_admit = if owner == Owner::Legacy { 2021 } else { 2022 };
            let pending = sc.prepare_live(&req, req_id_admit).await.unwrap();
            let planned = grasp::plan(pending).unwrap();
            assert!(planned.adaptive.is_some());
            let id = sc.begin_planned(planned, src.clone()).await.unwrap();
            let meas = sc.sup.action_measurement(id).await.expect("chord measurement");
            assert_summary_shape(&meas["grasp_selection"], Some("chord"), "selected");

            let (state, code, term_meas) = sc.wait_action_terminal(id).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_LOST")));
            let term_meas = term_meas.expect("chord measurement preserved on exec fail");
            assert_eq!(term_meas, meas, "{owner:?}: full chord summary must be preserved verbatim");

            // Check INFO log for admitted chord grasp on BOTH owners (canonical JSON == measurement).
            let evs: Vec<_> = capture
                .0
                .lock()
                .unwrap()
                .iter()
                .filter(|m| m.get("request_id").and_then(Value::as_str) == Some(&req_id_admit.to_string()))
                .cloned()
                .collect();
            assert_eq!(evs.len(), 1, "{owner:?}: expected exactly 1 INFO log: {evs:?}");
            assert_eq!(evs[0]["level"], json!("INFO"));
            assert_eq!(evs[0]["dry_run"], json!(false));
            assert_eq!(evs[0]["action_id"], json!(id));
            let logged_payload: Value =
                serde_json::from_str(evs[0]["grasp_selection"].as_str().unwrap()).unwrap();
            assert_eq!(logged_payload, meas["grasp_selection"], "{owner:?}: log payload must match measurement");

            // `begin_macro_spec` failure (invalid start_positions) preserves `details.grasp_selection`
            // through `begin_with_stamp` / `begin_executor` without duplicate serialization.
            {
                let pending = sc.prepare_live(&req, 209).await.unwrap();
                let mut planned = grasp::plan(pending).unwrap();
                planned.adaptive.as_mut().unwrap().start_positions.clear();
                let err = sc.begin_planned(planned, src.clone()).await.expect_err("empty start must fail begin_macro_spec");
                let api = ApiError::from(err);
                let resp = api.into_response();
                let bytes = axum::body::to_bytes(resp.into_body(), 65_536).await.unwrap();
                let body: Value = serde_json::from_slice(&bytes).unwrap();
                assert_eq!(body["failing_phase"], json!("begin"));
                assert_summary_shape(&body["details"]["grasp_selection"], Some("chord"), "selected");
            }

            // `ESTOP_ACTIVE` refusal after plan preserves `safety_state: "EStop"` AND `details.grasp_selection`.
            {
                let req_id_estop = if owner == Owner::Legacy { 2101 } else { 2102 };
                let pending = sc.prepare_live(&req, req_id_estop).await.unwrap();
                let planned = grasp::plan(pending).unwrap();
                let _ = sc.sup.trigger_e_stop().await;
                let err = sc.begin_planned(planned, src).await.expect_err("estop must refuse begin");
                let resp = ApiError::from(err).into_response();
                let bytes = axum::body::to_bytes(resp.into_body(), 65_536).await.unwrap();
                let body: Value = serde_json::from_slice(&bytes).unwrap();
                assert_eq!(body["code"], json!("ESTOP_ACTIVE"), "{owner:?}: {body}");
                assert_eq!(body["safety_state"], json!("EStop"), "{owner:?}: must preserve safety_state: {body}");
                assert_summary_shape(&body["details"]["grasp_selection"], Some("chord"), "selected");
                let evs: Vec<_> = capture
                    .0
                    .lock()
                    .unwrap()
                    .iter()
                    .filter(|m| m.get("request_id").and_then(Value::as_str) == Some(&req_id_estop.to_string()))
                    .cloned()
                    .collect();
                assert_eq!(evs.len(), 1, "{owner:?}: refused selection must log exactly once: {evs:?}");
                assert!(evs[0].get("action_id").is_none(), "refusal must omit action_id: {:?}", evs[0]);
                let logged_payload: Value =
                    serde_json::from_str(evs[0]["grasp_selection"].as_str().unwrap()).unwrap();
                assert_eq!(logged_payload, body["details"]["grasp_selection"]);
            }

            sc.stop();
        }
    }
}

/// Deterministic executor race test: pause right after RT `BeginMacro` ACK and BEFORE
/// `PendingActionMeasurement::commit`, trigger E-stop so `TerminalCaptureChannel::drain_into`
/// freezes the terminal record during the gap, and verify the frozen terminal record ALREADY
/// carries the exact `measurement.grasp_selection`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_early_terminal_before_sidecar_commit_preserves_grasp_selection() {
    let sc = TelemetryScene::start(Owner::Executor, [0.42, 0.0, 0.26], vec![], false).await;
    let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
    let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
    let src = Arc::new(AlwaysStaleSource::new());

    let stamp = sc.sup.capture_admission_stamp();
    let snap = ActionSnapshot::capture(&sc.sup, stamp, Instant::now() + DEFAULT_ACTION_DEADLINE)
        .await
        .unwrap();
    let epoch = snap.owner.authority.epoch;
    let pending = grasp::prepare_from_snapshot(&snap, &req, epoch).unwrap();
    let planned = grasp::plan(pending).unwrap();
    let expected_summary = planned.selection_telemetry.as_ref().unwrap().summary_json();

    let (term_tx, term_rx) = tokio::sync::oneshot::channel::<Option<Value>>();
    let term_tx = Arc::new(Mutex::new(Some(term_tx)));
    let _term_sub = sc.sup.test_subscribe_action_terminals(move |obs| {
        if let Some(a) = obs.action.as_ref().filter(|a| !a.is_running() && a.kind == "grasp") {
            if let Some(tx) = term_tx.lock().unwrap().take() {
                let _ = tx.send(a.measurement.clone());
            }
        }
        true
    });

    let entered = Arc::new(Notify::new());
    let resume = Arc::new(Notify::new());
    grasp::set_executor_admit_pause(stamp.request_id, entered.clone(), resume.clone());

    let sup_bg = sc.sup.clone();
    let src_bg = src.clone();
    let begin_task = tokio::spawn(async move {
        grasp::begin_executor(&sup_bg, stamp, src_bg, planned).await
    });

    // Wait until RT admitted `BeginMacro`, while `begin_executor_inner` is paused BEFORE `commit(id)`.
    tokio::time::timeout(Duration::from_secs(5), entered.notified())
        .await
        .expect("begin_executor must pause after RT ACK");

    // Fire E-stop right in the admission-to-commit window so RT terminates the action immediately.
    let _ = sc.sup.trigger_e_stop().await;

    // Wait for the lossless terminal broadcast to deliver the frozen record BEFORE resuming `commit(id)`!
    let frozen_meas = tokio::time::timeout(Duration::from_secs(5), term_rx)
        .await
        .expect("terminal must freeze and broadcast before commit resumes")
        .expect("terminal channel closed");

    let frozen_meas = frozen_meas.expect("frozen terminal must carry measurement before commit");
    assert_eq!(frozen_meas["grasp_selection"], expected_summary);

    // Resume `begin_executor_inner` cleanly.
    resume.notify_one();
    let _ = begin_task.await.unwrap().unwrap();
    sc.stop();
}

async fn ws_next_of_type(
    ws: &mut tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>,
    want_types: &[&str],
) -> Value {
    let dl = Instant::now() + Duration::from_secs(10);
    while Instant::now() < dl {
        let msg = tokio::time::timeout(Duration::from_secs(5), ws.next())
            .await
            .expect("ws read timeout")
            .expect("ws open")
            .expect("ws frame");
        if let WsMsg::Text(txt) = msg {
            let v: Value = serde_json::from_str(&txt).unwrap();
            if let Some(t) = v.get("type").and_then(Value::as_str) {
                if want_types.contains(&t) {
                    return v;
                }
            }
        }
    }
    panic!("did not receive WS message of types {want_types:?}");
}

/// Real full-stack WS tests on BOTH owners:
/// - Plan refusal: nested `details.grasp_selection` + wire `request_id` correlation in INFO log
/// - Direct WS preflight refusal (unreachable provider): nested `details.grasp_selection`
/// - Post-plan `LEASE_LOST`: completed `details.grasp_selection` preserved
/// - Urgent cancellation (`stop`) during preflight: completed `details.grasp_selection` preserved
/// - Owner transfer (`OWNER_TRANSFERRED` on Legacy->Executor) during preflight: preserved
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_refusal_wire_shape_cancellation_preflight_owner_change_and_lease_lost() {
    let capture = global_event_capture();

    for owner in Owner::BOTH {
        // Part A: WS plan refusal emits nested `details.grasp_selection`, matches REST dry-run
        // summary shape, and logs once correlated by the client's wire `request_id` (not internal stamp).
        {
            let blocker = KeepoutBox {
                name: "block_ws".into(),
                min_m: [0.20, -0.15, -0.05],
                max_m: [0.45, 0.15, 0.35],
            };
            let sc = TelemetryScene::start(owner, [0.30, 0.0, 0.26], vec![blocker], true).await;
            let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, Value::Null);
            let src = Arc::new(AlwaysStaleSource::new());
            let tmp = tempfile::tempdir().unwrap();
            let router = build_router(sc.sup.clone(), src, &tmp);

            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let srv = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

            let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
            ws.send(WsMsg::Text(json!({"type": "acquire_lease", "client_id": "c1"}).to_string().into())).await.unwrap();
            let lease = ws_next_of_type(&mut ws, &["lease_granted"]).await;
            let gen = lease["generation"].as_u64().unwrap();
            let ep = sc.sup.estop_epoch();
            let wire_req_id: u64 = if owner == Owner::Legacy { 9101 } else { 9102 };

            ws.send(WsMsg::Text(json!({
                "type": "command",
                "request_id": wire_req_id,
                "generation": gen,
                "epoch_id": ep,
                "path": "/api/v1/action/grasp",
                "body": req
            }).to_string().into())).await.unwrap();

            let rej = ws_next_of_type(&mut ws, &["command_reject"]).await;
            assert!(rej.get("grasp_selection").is_none(), "{owner:?}: WS must nest under details: {rej}");
            let ws_gs = &rej["details"]["grasp_selection"];
            let outcome = ws_gs["outcome"].as_str().unwrap();
            assert_ne!(outcome, "selected");
            assert_summary_shape(ws_gs, None, outcome);

            // Verify INFO log uses client wire `request_id`, omits `"null"` placeholders, and
            // embeds the exact same JSON summary.
            let evs: Vec<_> = capture
                .0
                .lock()
                .unwrap()
                .iter()
                .filter(|m| m.get("request_id").and_then(Value::as_str) == Some(&wire_req_id.to_string()))
                .cloned()
                .collect();
            assert_eq!(evs.len(), 1, "{owner:?}: expected 1 INFO log for WS refusal: {evs:?}");
            assert!(evs[0].get("selected_route").is_none(), "refusal must omit selected_route (no \"null\" string): {:?}", evs[0]);
            assert!(evs[0].get("selected_candidate_id").is_none(), "refusal must omit selected_candidate_id: {:?}", evs[0]);
            assert!(evs[0].get("connection_id").is_some(), "WS log must record connection_id: {:?}", evs[0]);
            let logged_payload: Value =
                serde_json::from_str(evs[0]["grasp_selection"].as_str().unwrap()).unwrap();
            assert_eq!(logged_payload, *ws_gs, "{owner:?}: WS log payload must equal wire details.grasp_selection");

            srv.abort();
            sc.stop();
        }

        // Part B: Direct WS preflight refusal (provider unreachable on chord route) returns nested
        // `details.grasp_selection` with the completed chord selection.
        {
            let sc = TelemetryScene::start(owner, [0.42, 0.0, 0.26], vec![], true).await;
            let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
            let src = Arc::new(AlwaysStaleSource::failing_mode());
            let tmp = tempfile::tempdir().unwrap();
            let router = build_router(sc.sup.clone(), src, &tmp);

            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let srv = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

            let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
            ws.send(WsMsg::Text(json!({"type": "acquire_lease", "client_id": "c1"}).to_string().into())).await.unwrap();
            let lease = ws_next_of_type(&mut ws, &["lease_granted"]).await;
            let gen = lease["generation"].as_u64().unwrap();
            let ep = sc.sup.estop_epoch();

            ws.send(WsMsg::Text(json!({
                "type": "command",
                "request_id": 2,
                "generation": gen,
                "epoch_id": ep,
                "path": "/api/v1/action/grasp",
                "body": req
            }).to_string().into())).await.unwrap();

            let rej = ws_next_of_type(&mut ws, &["command_reject"]).await;
            assert_eq!(rej["code"], json!("DETECTION_UNAVAILABLE"), "{owner:?}: {rej}");
            assert!(rej.get("grasp_selection").is_none());
            assert_summary_shape(&rej["details"]["grasp_selection"], Some("chord"), "selected");

            srv.abort();
            sc.stop();
        }

        // Part C: Lease lost after selection finishes (during preflight) still returns `LEASE_LOST`
        // with completed `details.grasp_selection` on BOTH owners.
        {
            let sc = TelemetryScene::start(owner, [0.42, 0.0, 0.26], vec![], true).await;
            let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
            let entered = Arc::new(Notify::new());
            let resume = Arc::new(Notify::new());
            let src = Arc::new(AlwaysStaleSource::pausing_in_preflight(entered.clone(), resume.clone()));
            let tmp = tempfile::tempdir().unwrap();
            let router = build_router(sc.sup.clone(), src, &tmp);

            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let srv = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

            let (mut ws1, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
            ws1.send(WsMsg::Text(json!({"type": "acquire_lease", "client_id": "c1"}).to_string().into())).await.unwrap();
            let lease1 = ws_next_of_type(&mut ws1, &["lease_granted"]).await;
            let gen1 = lease1["generation"].as_u64().unwrap();
            let ep = sc.sup.estop_epoch();

            ws1.send(WsMsg::Text(json!({
                "type": "command",
                "request_id": 10,
                "generation": gen1,
                "epoch_id": ep,
                "path": "/api/v1/action/grasp",
                "body": req
            }).to_string().into())).await.unwrap();

            tokio::time::timeout(Duration::from_secs(5), entered.notified())
                .await
                .expect("selection must finish and reach preflight");

            let (mut ws2, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
            ws2.send(WsMsg::Text(json!({"type": "acquire_lease", "client_id": "c2", "force": true}).to_string().into())).await.unwrap();
            let _ = ws_next_of_type(&mut ws2, &["lease_granted"]).await;
            let _ = ws_next_of_type(&mut ws1, &["lease_lost"]).await;

            resume.notify_one();
            let rej = ws_next_of_type(&mut ws1, &["command_reject"]).await;
            assert_eq!(rej["code"], json!("LEASE_LOST"), "{owner:?}: expected LEASE_LOST, got {rej}");
            assert!(rej.get("grasp_selection").is_none());
            assert_summary_shape(&rej["details"]["grasp_selection"], Some("chord"), "selected");

            srv.abort();
            sc.stop();
        }

        // Part D: Urgent `stop` arrives after selection completes while preflight is pending ->
        // urgent cancellation still returns `STOPPED` with nested `details.grasp_selection`
        // and emits exactly 1 INFO log!
        {
            let sc = TelemetryScene::start(owner, [0.42, 0.0, 0.26], vec![], true).await;
            let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
            let entered = Arc::new(Notify::new());
            let resume = Arc::new(Notify::new());
            let src = Arc::new(AlwaysStaleSource::pausing_in_preflight(entered.clone(), resume.clone()));
            let tmp = tempfile::tempdir().unwrap();
            let router = build_router(sc.sup.clone(), src, &tmp);

            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let srv = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

            let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
            ws.send(WsMsg::Text(json!({"type": "acquire_lease", "client_id": "c1"}).to_string().into())).await.unwrap();
            let lease = ws_next_of_type(&mut ws, &["lease_granted"]).await;
            let gen = lease["generation"].as_u64().unwrap();
            let ep = sc.sup.estop_epoch();
            let wire_req_id: u64 = if owner == Owner::Legacy { 9401 } else { 9402 };

            ws.send(WsMsg::Text(json!({
                "type": "command",
                "request_id": wire_req_id,
                "generation": gen,
                "epoch_id": ep,
                "path": "/api/v1/action/grasp",
                "body": req
            }).to_string().into())).await.unwrap();

            tokio::time::timeout(Duration::from_secs(5), entered.notified())
                .await
                .expect("selection must finish and reach preflight");

            ws.send(WsMsg::Text(json!({
                "type": "command",
                "request_id": wire_req_id + 1,
                "generation": gen,
                "epoch_id": ep,
                "path": "/api/v1/motion/stop",
                "body": {}
            }).to_string().into())).await.unwrap();

            let rej = ws_next_of_type(&mut ws, &["command_reject"]).await;
            assert_eq!(rej["request_id"], json!(wire_req_id), "{owner:?}: {rej}");
            assert_eq!(rej["code"], json!("STOPPED"), "{owner:?}: {rej}");
            assert!(rej.get("grasp_selection").is_none());
            assert_summary_shape(&rej["details"]["grasp_selection"], Some("chord"), "selected");

            let evs: Vec<_> = capture
                .0
                .lock()
                .unwrap()
                .iter()
                .filter(|m| m.get("request_id").and_then(Value::as_str) == Some(&wire_req_id.to_string()))
                .cloned()
                .collect();
            assert_eq!(evs.len(), 1, "{owner:?}: urgent cancel must log exactly once: {evs:?}");

            srv.abort();
            sc.stop();
        }
    }

    // Part E: Ownership transfer (`OWNER_LEGACY` -> `OWNER_EXECUTOR`) while paused in preflight ->
    // returns `OWNER_TRANSFERRED` with completed `details.grasp_selection`.
    {
        let mut sc = TelemetryScene::start(Owner::Legacy, [0.42, 0.0, 0.26], vec![], true).await;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
        let entered = Arc::new(Notify::new());
        let resume = Arc::new(Notify::new());
        let src = Arc::new(AlwaysStaleSource::pausing_in_preflight(entered.clone(), resume.clone()));
        let tmp = tempfile::tempdir().unwrap();
        let router = build_router(sc.sup.clone(), src, &tmp);

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let srv = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(WsMsg::Text(json!({"type": "acquire_lease", "client_id": "c1"}).to_string().into())).await.unwrap();
        let lease = ws_next_of_type(&mut ws, &["lease_granted"]).await;
        let gen = lease["generation"].as_u64().unwrap();
        let ep = sc.sup.estop_epoch();

        ws.send(WsMsg::Text(json!({
            "type": "command",
            "request_id": 50,
            "generation": gen,
            "epoch_id": ep,
            "path": "/api/v1/action/grasp",
            "body": req
        }).to_string().into())).await.unwrap();

        tokio::time::timeout(Duration::from_secs(5), entered.notified())
            .await
            .expect("selection must finish and reach preflight");

        // Stop legacy ticker and transfer ownership to RT executor while preflight is paused.
        if let Some(t) = sc.ticker.take() {
            t.abort();
        }
        let h = sc
            .sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        sc.handle = Some(h);

        resume.notify_one();
        let rej = ws_next_of_type(&mut ws, &["command_reject"]).await;
        assert_eq!(rej["code"], json!("OWNER_TRANSFERRED"), "expected OWNER_TRANSFERRED: {rej}");
        assert!(rej.get("grasp_selection").is_none());
        assert_summary_shape(&rej["details"]["grasp_selection"], Some("chord"), "selected");

        srv.abort();
        sc.stop();
    }
}
