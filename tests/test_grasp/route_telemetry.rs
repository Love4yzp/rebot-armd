//! Adaptive route telemetry, REST/WS wire-shape parity, and WS post-plan refusal tests.
//!
//! Covers:
//! - `top_down` and `chord` dry-run `grasp_selection` + admitted `action.measurement.grasp_selection`,
//!   preserved across execution failure (`TARGET_LOST`) on both `OWNER_LEGACY` and `OWNER_EXECUTOR`
//! - nested `details.grasp_selection` wire shape identical across REST and WS refusals (plan refusal
//!   and post-plan preflight refusal)
//! - WS post-selection `LEASE_LOST` refusal still carries completed `details.grasp_selection`
//!   on both `OWNER_LEGACY` and `OWNER_EXECUTOR`
//! - structured INFO log (`grasp_selection`) emitted once per selection correlated by
//!   `request_id` / `action_id`

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::api::rest::ApiError;
use armd::grasp::{
    self, BoxFuture, CamModel, Detection, DetectionFrame, DetectionSource, GraspDeps, GraspSetup,
    ModeInfo,
};
use armd::grasp_select::MAX_SUMMARY_CANDIDATES;
use armd::kinematics::{self, Pose, Vec3};
use armd::model::{CameraMount, KeepoutBox};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::rt_core::requests::actions::{ActionSnapshot, DEFAULT_ACTION_DEADLINE};
use armd::supervisor::OWNER_EXECUTOR;
use armd::{ArmConfig, ArmError, ArmSupervisor, OperatorAuth, SupervisorInner};
use axum::response::IntoResponse;
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::sync::Notify;
use tokio_tungstenite::tungstenite::Message as WsMsg;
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

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn adaptive_route_telemetry_top_down_chord_refusal_dry_run_and_exec_failure() {
    for owner in Owner::BOTH {
        // 1) Top-down winner: dry-run + admitted measurement + preserved on TARGET_LOST.
        {
            let sc = TelemetryScene::start(owner, [0.30, 0.0, 0.26], vec![], false).await;
            let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
            let mut req = sc.adaptive_request(&poly, 0.035, Value::Null);
            req.as_object_mut().unwrap().remove("evidence");
            let src = Arc::new(AlwaysStaleSource::new());

            let dry = grasp::dry_run_task(&sc.sup, src.as_ref(), &req).await.fields();
            assert_eq!(dry["reachable"], json!(true));
            assert_summary_shape(&dry["grasp_selection"], Some("top_down"), "selected");

            let pending = sc.prepare_live(&req, 101).await.unwrap();
            let planned = grasp::plan(pending).unwrap();
            assert!(planned.adaptive.is_none());
            let id = sc.begin_planned(planned, src).await.unwrap();
            let meas = sc.sup.action_measurement(id).await.expect("measurement at admission");
            assert_summary_shape(&meas["grasp_selection"], Some("top_down"), "selected");

            let (state, code, term_meas) = sc.wait_action_terminal(id).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_LOST")));
            let term_meas = term_meas.expect("terminal measurement preserved");
            assert_summary_shape(&term_meas["grasp_selection"], Some("top_down"), "selected");
            assert_eq!(
                term_meas["grasp_selection"]["selected_candidate_id"],
                meas["grasp_selection"]["selected_candidate_id"]
            );
            sc.stop();
        }

        // 2) Chord winner: dry-run + admitted measurement + preserved on TARGET_LOST.
        {
            let sc = TelemetryScene::start(owner, [0.42, 0.0, 0.26], vec![], false).await;
            let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
            let src = Arc::new(AlwaysStaleSource::new());

            let dry = grasp::dry_run_task(&sc.sup, src.as_ref(), &req).await.fields();
            assert_eq!(dry["reachable"], json!(true));
            assert_summary_shape(&dry["grasp_selection"], Some("chord"), "selected");

            let pending = sc.prepare_live(&req, 202).await.unwrap();
            let planned = grasp::plan(pending).unwrap();
            assert!(planned.adaptive.is_some());
            let id = sc.begin_planned(planned, src).await.unwrap();
            let meas = sc.sup.action_measurement(id).await.expect("chord measurement");
            assert_summary_shape(&meas["grasp_selection"], Some("chord"), "selected");

            let (state, code, term_meas) = sc.wait_action_terminal(id).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_LOST")));
            let term_meas = term_meas.expect("chord measurement preserved on exec fail");
            assert_summary_shape(&term_meas["grasp_selection"], Some("chord"), "selected");
            assert_eq!(
                term_meas["grasp_selection"]["selected_candidate_id"],
                meas["grasp_selection"]["selected_candidate_id"]
            );
            sc.stop();
        }

        // 3) Pre-admission plan refusal: REST response body nests `details.grasp_selection`.
        {
            let blocker = KeepoutBox {
                name: "block_target".into(),
                min_m: [0.20, -0.15, -0.05],
                max_m: [0.45, 0.15, 0.35],
            };
            let sc = TelemetryScene::start(owner, [0.30, 0.0, 0.26], vec![blocker], false).await;
            let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, Value::Null);
            let src = Arc::new(AlwaysStaleSource::new());

            let dry = grasp::dry_run_task(&sc.sup, src.as_ref(), &req).await.fields();
            assert_eq!(dry["reachable"], json!(false));
            let dry_outcome = dry["grasp_selection"]["outcome"].as_str().unwrap_or("");
            assert_ne!(dry_outcome, "selected");
            assert_summary_shape(&dry["grasp_selection"], None, dry_outcome);

            let pending = sc.prepare_live(&req, 303).await.unwrap();
            let err = match grasp::plan(pending) {
                Ok(_) => panic!("blocked target must be refused"),
                Err(e) => e,
            };
            // Verify REST wire serialization (`ApiError::into_response`) emits nested `details.grasp_selection`.
            let resp = ApiError::from(err).into_response();
            let bytes = axum::body::to_bytes(resp.into_body(), 65_536).await.unwrap();
            let rest_json: Value = serde_json::from_slice(&bytes).unwrap();
            assert!(rest_json.get("grasp_selection").is_none(), "REST must nest under details: {rest_json}");
            let rest_gs = &rest_json["details"]["grasp_selection"];
            assert_summary_shape(rest_gs, None, dry_outcome);
            sc.stop();
        }

        // 4) Post-plan preflight refusal (provider unreachable on chord route): preserves nested
        //    `details.grasp_selection` with the completed chord selection.
        {
            let sc = TelemetryScene::start(owner, [0.42, 0.0, 0.26], vec![], false).await;
            let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
            let src = Arc::new(AlwaysStaleSource::failing_mode());

            let pending = sc.prepare_live(&req, 404).await.unwrap();
            let mut planned = grasp::plan(pending).unwrap();
            assert!(planned.adaptive.is_some());
            let err = grasp::preflight(src.as_ref(), &mut planned)
                .await
                .expect_err("unreachable provider must refuse adaptive chord preflight");
            let resp = ApiError::from(err).into_response();
            let bytes = axum::body::to_bytes(resp.into_body(), 65_536).await.unwrap();
            let rest_json: Value = serde_json::from_slice(&bytes).unwrap();
            assert!(rest_json.get("grasp_selection").is_none(), "REST must nest under details: {rest_json}");
            assert_summary_shape(&rest_json["details"]["grasp_selection"], Some("chord"), "selected");
            sc.stop();
        }
    }

    // 5) Real INFO log lifecycle: exactly 1 event per selection correlated by request_id / action_id.
    {
        static GLOBAL_CAPTURE: std::sync::OnceLock<EventCapture> = std::sync::OnceLock::new();
        let capture = GLOBAL_CAPTURE.get_or_init(|| {
            let cap = EventCapture::default();
            let sub = tracing_subscriber::registry().with(cap.clone());
            let _ = tracing::subscriber::set_global_default(sub);
            cap
        });
        capture.0.lock().unwrap().clear();

        let sc = TelemetryScene::start(Owner::Legacy, [0.30, 0.0, 0.26], vec![], false).await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let req = sc.adaptive_request(&poly, 0.035, Value::Null);
        let src = Arc::new(AlwaysStaleSource::new());

        let _ = grasp::dry_run_task_with_request_id(&sc.sup, src.as_ref(), &req, Some(701)).await;
        let pending = sc.prepare_live(&req, 702).await.unwrap();
        let planned = grasp::plan(pending).unwrap();
        let id = sc.begin_planned(planned, src).await.unwrap();
        let _ = sc.wait_action_terminal(id).await;

        let evs: Vec<_> = capture
            .0
            .lock()
            .unwrap()
            .iter()
            .filter(|m| {
                matches!(
                    m.get("request_id").and_then(Value::as_str),
                    Some("Some(701)") | Some("Some(702)")
                )
            })
            .cloned()
            .collect();
        assert_eq!(evs.len(), 2, "expected 1 dry-run + 1 live INFO event: {evs:?}");
        assert_eq!(evs[0]["level"], json!("INFO"));
        assert_eq!(evs[0]["dry_run"], json!(true));
        assert_eq!(evs[0]["request_id"], json!("Some(701)"));
        assert_eq!(evs[0]["action_id"], json!("None"));
        assert_eq!(evs[1]["level"], json!("INFO"));
        assert_eq!(evs[1]["dry_run"], json!(false));
        assert_eq!(evs[1]["request_id"], json!("Some(702)"));
        assert_eq!(evs[1]["action_id"], json!(format!("Some({id})")));
        sc.stop();
    }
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

/// Real full-stack WS vs REST wire-shape parity (`details.grasp_selection` nested identically) AND
/// completed adaptive selection preserved on WS `LEASE_LOST` during planning, on BOTH owners.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_refusal_wire_shape_and_lease_lost_preserves_selection_both_owners() {
    for owner in Owner::BOTH {
        // Part A: WS pre-admission refusal emits nested `details.grasp_selection` identical to REST.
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

            // Capture REST shape from the same refusal.
            let pending = sc.prepare_live(&req, 801).await.unwrap();
            let err = match grasp::plan(pending) {
                Ok(_) => panic!("blocked"),
                Err(e) => e,
            };
            let rest_resp = ApiError::from(err).into_response();
            let rest_bytes = axum::body::to_bytes(rest_resp.into_body(), 65_536).await.unwrap();
            let rest_json: Value = serde_json::from_slice(&rest_bytes).unwrap();

            // Bind ephemeral port (0) and issue the same request over WebSocket.
            let tmp = tempfile::tempdir().unwrap();
            let deps = GraspDeps { source: src, setup_path: Some(tmp.path().join("grasp_setup.json")) };
            let router = armd::api::create_router_with(
                sc.sup.clone(),
                armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(),
                deps,
                OperatorAuth::disabled(),
            );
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
                "request_id": 1,
                "generation": gen,
                "epoch_id": ep,
                "path": "/api/v1/action/grasp",
                "body": req
            }).to_string().into())).await.unwrap();

            let rej = ws_next_of_type(&mut ws, &["command_reject"]).await;
            assert!(rej.get("grasp_selection").is_none(), "{owner:?}: WS must nest under details: {rej}");
            let ws_gs = &rej["details"]["grasp_selection"];
            let rest_gs = &rest_json["details"]["grasp_selection"];
            assert_summary_shape(ws_gs, None, rest_gs["outcome"].as_str().unwrap());
            let ws_keys: Vec<_> = ws_gs.as_object().unwrap().keys().collect();
            let rest_keys: Vec<_> = rest_gs.as_object().unwrap().keys().collect();
            assert_eq!(ws_keys, rest_keys, "{owner:?}: WS and REST summary keys must match");
            assert_eq!(ws_gs["outcome"], rest_gs["outcome"]);
            assert_eq!(ws_gs["selected_route"], rest_gs["selected_route"]);
            assert_eq!(ws_gs["selected_candidate_id"], rest_gs["selected_candidate_id"]);
            assert_eq!(ws_gs["rejections_by_phase"], rest_gs["rejections_by_phase"]);
            assert_eq!(ws_gs["rejections_by_code"], rest_gs["rejections_by_code"]);
            assert_eq!(ws_gs["budget_ms"], rest_gs["budget_ms"]);

            srv.abort();
            sc.stop();
        }

        // Part B: Lease lost after selection finishes (during preflight) still returns `LEASE_LOST`
        // with completed `details.grasp_selection` on BOTH owners.
        {
            let sc = TelemetryScene::start(owner, [0.42, 0.0, 0.26], vec![], true).await;
            let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
            let req = sc.adaptive_request(&poly, 0.035, json!({"max_tool_tilt_deg": 0.0}));
            let entered = Arc::new(Notify::new());
            let resume = Arc::new(Notify::new());
            let src = Arc::new(AlwaysStaleSource::pausing_in_preflight(entered.clone(), resume.clone()));

            let tmp = tempfile::tempdir().unwrap();
            let deps = GraspDeps { source: src, setup_path: Some(tmp.path().join("grasp_setup.json")) };
            let router = armd::api::create_router_with(
                sc.sup.clone(),
                armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(),
                deps,
                OperatorAuth::disabled(),
            );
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

            // Wait until adaptive selection finished and entered `preflight` (`mode_info`).
            tokio::time::timeout(Duration::from_secs(5), entered.notified())
                .await
                .expect("selection must finish and reach preflight");

            // Second client preempts the lease while ws1 is paused in preflight.
            let (mut ws2, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
            ws2.send(WsMsg::Text(json!({"type": "acquire_lease", "client_id": "c2", "force": true}).to_string().into())).await.unwrap();
            let _ = ws_next_of_type(&mut ws2, &["lease_granted"]).await;
            // Ensure ws1 observes lease revocation before resuming preflight.
            let _ = ws_next_of_type(&mut ws1, &["lease_lost"]).await;

            // Resume preflight -> complete_macro_check sees LEASE_LOST and keeps completed selection.
            resume.notify_one();
            let rej = ws_next_of_type(&mut ws1, &["command_reject"]).await;
            assert_eq!(rej["code"], json!("LEASE_LOST"), "{owner:?}: expected LEASE_LOST, got {rej}");
            assert!(rej.get("grasp_selection").is_none(), "{owner:?}: must nest under details: {rej}");
            assert_summary_shape(&rej["details"]["grasp_selection"], Some("chord"), "selected");

            srv.abort();
            sc.stop();
        }
    }
}
