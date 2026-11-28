//! W1-GRASP R3 review regression tests (K1 conservative settle fence, K2 short-stop snap
//! restriction + J7 limit clamp, K3 focused terminal-motion / retained-force / next-child test).
#![allow(clippy::too_many_arguments)]

mod common;

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::chain::ArmModel;
use armd::grasp::{
    self, BoxFuture, CamModel, DepthFrameInfo, Detection, DetectionFrame, DetectionSource,
    GraspSetup, HeightSource, MaskFocus,
};
use armd::kinematics::{self, Pose, Vec3};
use armd::macro_action::{ActionId, ChildSpec, ChildTicket, SubState};
use armd::model::CameraMount;
use armd::motion::{
    ActionStatus, GripperCommand, GripperMotion, GripperRequest, StepCtx, StepStatus,
};
use armd::rt_core::broker::plan_slots;
use armd::rt_core::mailbox::MAX_DOF;
use armd::rt_core::ops::{PlanSlot, Primitive};
use armd::rt_core::requests::actions::{
    install_begin_macro, install_macro_child, ActionSnapshot, BeginMacroSpec, GripperCommandKind,
    MacroChildPayload, MacroKind, OwnerCheckCtx, StagedAction,
};
use armd::{ArmConfig, ArmSupervisor, SupervisorInner};
use serde_json::json;

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
const ARM: ArmModel = ArmModel::REBOT_DEV_ARM;
const DT: f64 = 0.02;
const OBJECT_J7: f32 = -1.5;

fn solve_look_down(config: &ArmConfig, tcp: Vec3) -> [f64; 6] {
    let r = grasp::look_down(&config.arm_model.fk(&INSPECT).r);
    let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
    let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
    let mut q = INSPECT;
    for _ in 0..200 {
        let sol = config.arm_model.solve_dls(&Pose::new(r, tcp), &q, &lo, &hi, kinematics::PAR.w);
        q = sol.q;
        if sol.ok {
            return q;
        }
    }
    panic!("pose {tcp:?} unreachable");
}

#[derive(Clone)]
struct R3CamCfg {
    object_xy: [f64; 2],
    half_xy: [f64; 2],
    height_m: f64,
    depth_enabled: bool,
}

type FrameOverride = Arc<dyn Fn(u64, &Pose, DetectionFrame) -> DetectionFrame + Send + Sync>;
type OverheadDepthOverride = Arc<dyn Fn(u64, &Pose, &DetectionFrame) -> DetectionFrame + Send + Sync>;

struct R3Camera {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    cfg: Mutex<R3CamCfg>,
    frame: AtomicU64,
    per_request: bool,
    depth_available: bool,
    frame_override: Option<FrameOverride>,
    overhead_depth_override: Option<OverheadDepthOverride>,
    depth_triggers: AtomicUsize,
}

impl R3Camera {
    fn new(sup: Arc<ArmSupervisor>, cam: CamModel, cfg: R3CamCfg) -> Self {
        Self {
            sup,
            cam,
            cfg: Mutex::new(cfg),
            frame: AtomicU64::new(0),
            per_request: false,
            depth_available: false,
            frame_override: None,
            overhead_depth_override: None,
            depth_triggers: AtomicUsize::new(0),
        }
    }

    fn build_frame(&self, pose: &Pose, with_depth: bool) -> DetectionFrame {
        let fid = self.frame.fetch_add(1, Ordering::SeqCst) + 1;
        let c = self.cfg.lock().unwrap().clone();
        let cx = c.object_xy[0];
        let cy = c.object_xy[1];
        let mut detections = Vec::new();
        let mut depth_info = None;

        let mut b = [1.0f64, 1.0, 0.0, 0.0];
        let mut ok = true;
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for z in [0.0, c.height_m] {
                    if let Some(px) =
                        self.cam.project(pose, &[cx + sx * c.half_xy[0], cy + sy * c.half_xy[1], z])
                    {
                        let n = self.cam.to_norm(px);
                        b = [b[0].min(n[0]), b[1].min(n[1]), b[2].max(n[0]), b[3].max(n[1])];
                    } else {
                        ok = false;
                    }
                }
            }
        }
        if ok {
            let box_norm = [
                b[0].clamp(0.0, 1.0),
                b[1].clamp(0.0, 1.0),
                b[2].clamp(0.0, 1.0),
                b[3].clamp(0.0, 1.0),
            ];
            let (mut disp_fg, mut disp_bg, mut depth_conf) = (None, None, None);
            if with_depth && c.depth_enabled {
                let o = self.cam.origin(pose);
                let r = self.cam.rotation(pose);
                let z_top = kinematics::dot(
                    &kinematics::sub(&[cx, cy, c.height_m], &o),
                    &kinematics::column(&r, 2),
                );
                let z_bg = kinematics::dot(
                    &kinematics::sub(&[cx, cy, 0.0], &o),
                    &kinematics::column(&r, 2),
                );
                let mut samples = Vec::new();
                for u in [40.0, 200.0, 320.0, 440.0, 600.0] {
                    for v in [30.0, 120.0, 240.0, 330.0] {
                        if let Some(zt) = self.cam.table_optical_depth(pose, [u, v], 0.0) {
                            samples.push([u, v, 1.0 / zt]);
                        }
                    }
                }
                depth_info = Some(DepthFrameInfo { metric_model: true, table_samples: samples });
                if z_top > 0.05 && z_bg > z_top {
                    disp_fg = Some(1.0 / z_top);
                    disp_bg = Some(1.0 / z_bg);
                    depth_conf = Some(0.95);
                }
            }
            detections.push(Detection {
                label: "cup".into(),
                score: 0.95,
                raw_score_valid: true,
                box_norm,
                angle_deg: None,
                angle_conf: None,
                grasp_width_px: None,
                mask_focus: false,
                disp_fg,
                disp_bg,
                depth_conf,
                length_px: Some(60.0),
                jaw_clear: Some(true),
                depth_angle_deg: None,
                depth_angle_conf: None,
                depth_width_px: None,
                contour_norm: None,
            });
        }
        let now = Instant::now();
        DetectionFrame {
            frame_id: fid,
            captured_at: now,
            policy_captured_at: Some(now),
            image_size_px: self.cam.size,
            detections,
            depth: depth_info,
            model_generation: None,
        }
    }
}

impl DetectionSource for R3Camera {
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> {
        let p = self.per_request;
        Box::pin(async move { Ok(p) })
    }
    fn depth_available(&self) -> BoxFuture<'_, Result<bool, String>> {
        let d = self.depth_available;
        Box::pin(async move { Ok(d) })
    }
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
        Box::pin(async move {
            tokio::time::sleep(Duration::from_millis(4)).await;
            let q = self.sup.inner().read().await.measured_positions.clone();
            let pose = ARM.fk(&kinematics::q6(&q));
            let frame = self.build_frame(&pose, false);
            let fid = frame.frame_id;
            let frame = match &self.frame_override {
                Some(ov) => ov(fid, &pose, frame),
                None => frame,
            };
            Ok(Some(frame))
        })
    }
    fn trigger_with_focus(
        &self,
        pipelines: &'static [&'static str],
        _wait_ms: u64,
        _focus: Option<&MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let with_depth = pipelines.contains(&"depth");
        Box::pin(async move {
            tokio::time::sleep(Duration::from_millis(4)).await;
            let q = self.sup.inner().read().await.measured_positions.clone();
            let pose = ARM.fk(&kinematics::q6(&q));
            let frame = self.build_frame(&pose, with_depth);
            if with_depth {
                let n = self.depth_triggers.fetch_add(1, Ordering::SeqCst);
                if n >= 1 {
                    if let Some(ref ov) = self.overhead_depth_override {
                        return Ok(Some(ov(frame.frame_id, &pose, &frame)));
                    }
                }
            }
            let fid = frame.frame_id;
            let frame = match &self.frame_override {
                Some(ov) => ov(fid, &pose, frame),
                None => frame,
            };
            Ok(Some(frame))
        })
    }
}

struct SimRun {
    status: ActionStatus,
    phases: Vec<String>,
    fault_count: usize,
}

async fn run_r3_sim(
    cfg: ArmConfig,
    mut setup: GraspSetup,
    q0: [f64; 6],
    cam_cfg: R3CamCfg,
    per_request: bool,
    depth_available: bool,
    frame_override: Option<FrameOverride>,
    overhead_depth_override: Option<OverheadDepthOverride>,
) -> SimRun {
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let cam = CamModel::assumed(&cfg.arm_model, &setup, &cfg.camera_mount);
    let start = cfg.arm_model.fk(&q0);
    let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
    let mut gcam = R3Camera::new(sup.clone(), cam.clone(), cam_cfg.clone());
    gcam.per_request = per_request;
    gcam.depth_available = depth_available;
    gcam.frame_override = frame_override;
    gcam.overhead_depth_override = overhead_depth_override;

    let app = Pose::new(
        grasp::look_down(&start.r),
        [cam_cfg.object_xy[0], cam_cfg.object_xy[1], setup.table_z_m + setup.approach_height_m],
    );
    let det = gcam.build_frame(&app, false).detections.pop().expect("visible at approach");
    setup.grip_pixel_norm = grasp::box_centre(&det.box_norm);
    gcam.frame.store(0, Ordering::SeqCst);

    let start_det = gcam.build_frame(&start, false).detections.pop().expect("visible at start");
    gcam.frame.store(0, Ordering::SeqCst);
    let gcam = Arc::new(gcam);
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
        inner.commanded_positions = q7.clone();
        inner.measured_positions = q7.clone();
        inner.target_positions = q7;
        inner.set_grasp_setup(setup);
    }
    let body = json!({"label": "cup", "box_norm": start_det.box_norm, "frame_id": 1});

    let stop = Arc::new(AtomicBool::new(false));
    let fault_count = Arc::new(AtomicUsize::new(0));
    let (tsup, tstop, tfault) = (sup.clone(), stop.clone(), fault_count.clone());
    let ticker = tokio::spawn(async move {
        while !tstop.load(Ordering::Relaxed) {
            {
                let mut inner = tsup.inner().write().await;
                let _ = inner.tick(DT);
                if inner.safety.fault_code().is_some() {
                    tfault.fetch_add(1, Ordering::Relaxed);
                }
                if inner.commanded_positions[6] > OBJECT_J7
                    && inner.measured_positions[6] >= OBJECT_J7 - 0.3
                {
                    inner.measured_positions[6] = OBJECT_J7;
                    inner.measured_velocities[6] = 0.0;
                    inner.torques[6] = 0.3;
                } else {
                    inner.torques[6] = 0.0;
                }
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    });

    let (id, _) = grasp::start(&sup, sup.capture_admission_stamp(), gcam.clone(), &body)
        .await
        .expect("grasp accepted");
    let mut phases = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(30);
    let status = loop {
        assert!(Instant::now() < deadline, "sim grasp timed out");
        let obs = sup.get_observation().await;
        let a = obs.action.clone().or(obs.previous_action.clone()).expect("action");
        if a.id == id {
            if let Some(p) = a.phase.as_deref() {
                if phases.last().map(String::as_str) != Some(p) {
                    phases.push(p.to_string());
                }
            }
            if !a.is_running() {
                break a;
            }
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    };
    stop.store(true, Ordering::Relaxed);
    let _ = ticker.await;
    SimRun { status, phases, fault_count: fault_count.load(Ordering::Relaxed) }
}

// ============================================================================
// K1 (H2): Conservative timestamp comparison in legacy centring and overhead
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn k1_legacy_centring_rejects_pre_settle_frame_when_http_latency_shifts_captured_at_past_fence() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
    let setup = GraspSetup {
        settle_delay_s: 0.01,
        lost_timeout_s: 0.25,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        height_probe_m: 0.0,
        height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
        height_sources: vec![HeightSource::Prior],
        recentre_height_m: 0.0,
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.18]);
    let start_pose = cfg.arm_model.fk(&q0);
    let cam_model = CamModel::assumed(&cfg.arm_model, &setup, &cfg.camera_mount);
    // 64 mm wide object: refused OPENING at approach z=0.15 m, falsely passes if replaced by the
    // higher-id pre-settle start-pose frame (z=0.18 m) whose receipt-age `captured_at` was pushed
    // past the settle fence by HTTP latency while conservative `policy_captured_at` stayed before it.
    let cam_cfg = R3CamCfg {
        object_xy: [0.30, 0.0],
        half_xy: [0.020, 0.032],
        height_m: 0.04,
        depth_enabled: false,
    };
    let sup_tmp = Arc::new(ArmSupervisor::new(cfg.clone()));
    let start_frame = R3Camera::new(sup_tmp, cam_model, cam_cfg.clone()).build_frame(&start_pose, false);

    // (a) First 8 frames (32 ms > 10 ms settle_delay_s) have higher id + `captured_at >= fence`
    //     (HTTP latency shifted receipt-age) while conservative `policy_captured_at < fence`:
    //     legacy centring must reject them and refetch the post-settle approach frame (OPENING).
    {
        let injected = Arc::new(AtomicUsize::new(0));
        let sf = start_frame.clone();
        let pre_settle_ts = Instant::now();
        let ov: FrameOverride = Arc::new(move |fid, _pose, fresh| {
            if injected.fetch_add(1, Ordering::SeqCst) < 8 {
                DetectionFrame {
                    frame_id: fid + 100,
                    captured_at: Instant::now(),
                    policy_captured_at: Some(pre_settle_ts),
                    ..sf.clone()
                }
            } else {
                DetectionFrame { frame_id: fid + 200, ..fresh }
            }
        });
        let run = run_r3_sim(cfg.clone(), setup.clone(), q0, cam_cfg.clone(), false, false, Some(ov), None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("OPENING")),
            "legacy centring must reject higher-id pre-settle frames whose conservative policy_captured_at < fence: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
    }

    // (b) When every frame has conservative `policy_captured_at < fence` (captured before settle,
    //     while HTTP latency keeps `captured_at >= fence`), legacy centring must fail TARGET_LOST.
    {
        let sf = start_frame;
        let pre_settle_ts = Instant::now();
        let ov: FrameOverride = Arc::new(move |fid, _pose, _fresh| {
            DetectionFrame {
                frame_id: fid + 100,
                captured_at: Instant::now(),
                policy_captured_at: Some(pre_settle_ts),
                ..sf.clone()
            }
        });
        let run = run_r3_sim(cfg, setup, q0, cam_cfg, false, false, Some(ov), None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("TARGET_LOST")),
            "legacy centring must fail TARGET_LOST when all frames have conservative policy_captured_at < settle: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn k1_legacy_overhead_rejects_pre_settle_frame_when_http_latency_shifts_captured_at_past_fence() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
    let setup = GraspSetup {
        settle_delay_s: 0.04,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        height_probe_m: 0.0,
        height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
        height_sources: vec![HeightSource::Prior],
        height_record: vec![HeightSource::Depth],
        recentre_height_m: 0.0,
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.18]);
    let start_pose = cfg.arm_model.fk(&q0);
    let cam_model = CamModel::assumed(&cfg.arm_model, &setup, &cfg.camera_mount);
    let cam_cfg = R3CamCfg {
        object_xy: [0.30, 0.0],
        half_xy: [0.020, 0.032],
        height_m: 0.04,
        depth_enabled: true,
    };
    let sup_tmp = Arc::new(ArmSupervisor::new(cfg.clone()));
    let start_frame = R3Camera::new(sup_tmp, cam_model, cam_cfg.clone()).build_frame(&start_pose, true);

    // Higher-id pre-settle start-pose overhead frame: HTTP latency shifted `captured_at` past the
    // settle fence, while conservative `policy_captured_at` remains before the settle fence.
    let pre_settle_ts = Instant::now();
    let ov: OverheadDepthOverride = Arc::new(move |fresh_fid, _pose, _fresh| {
        DetectionFrame {
            frame_id: fresh_fid + 100,
            captured_at: Instant::now(),
            policy_captured_at: Some(pre_settle_ts),
            ..start_frame.clone()
        }
    });
    let run = run_r3_sim(cfg, setup, q0, cam_cfg, true, true, None, Some(ov)).await;
    assert_eq!(run.fault_count, 0);
    assert_eq!(
        (run.status.state.as_str(), run.status.code.as_deref()),
        ("failed", Some("OPENING")),
        "overhead depth trigger must reject higher-id pre-settle frame when conservative policy_captured_at < fence: {:?}",
        run.status
    );
    assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn k1_http_source_latency_moves_captured_at_past_fence_while_policy_captured_at_stays_before_fence() {
    use axum::{routing::post, Json, Router};
    use tokio::net::TcpListener;

    let app = Router::new().route(
        "/api/trigger",
        post(|| async {
            // Simulate 80 ms HTTP round-trip delay with reported age_ms = 10 ms: the client cannot
            // tell whether the 80 ms happened before capture or in response transit, so receipt-age
            // `captured_at` (`received - 10 ms`, ~t+70 ms) lands after the t+20 ms settle fence,
            // while conservative `policy_captured_at` (`received - (age_ms + rtt)`, ~t-10 ms)
            // stays before the fence.
            tokio::time::sleep(Duration::from_millis(80)).await;
            Json(json!({
                "frame_id": 42,
                "age_ms": 10.0,
                "width": 640,
                "height": 360,
                "detections": []
            }))
        }),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let upstream = armd::api::proxy::DetectorUpstream::parse(&format!("http://{addr}")).unwrap();
    let src = armd::grasp::HttpDetectionSource { upstream, image_size_px: [640.0, 360.0] };

    let fence = Instant::now() + Duration::from_millis(20);
    let frame = src.trigger_with_focus(&["yolo"], 500, None).await.unwrap().expect("triggered frame");
    assert_eq!(frame.frame_id, 42);
    assert!(
        frame.captured_at >= fence,
        "HTTP latency should shift receipt-age captured_at past the fence"
    );
    assert!(
        frame.policy_captured_at.is_some_and(|pt| pt < fence),
        "conservative policy_captured_at must remain strictly before the settle fence"
    );

    srv.abort();
}

// ============================================================================
// K2 + K3: Unified idle-hold terminal command (short stop + in-limit/out-of-limit
//          overshoot), J7 limit clamping, retained force, and next-child admission
// ============================================================================

fn step_gripper_to_done(
    motion: &mut GripperMotion,
    start_q: f32,
    measured_fn: impl Fn(f32) -> f32,
) -> (Vec<f32>, Vec<f32>, Option<bool>, Option<f32>) {
    let mut cmd = vec![0.0_f32; 7];
    cmd[6] = start_q;
    let mut cmd_v = vec![0.0_f32; 7];
    let mut meas = cmd.clone();
    let meas_v = vec![0.0_f32; 7];
    let torques = vec![0.0_f32; 7];
    let loads = vec![0.0_f32; 7];
    for _ in 0..800 {
        meas[6] = measured_fn(cmd[6]);
        let ctx = StepCtx {
            dt: DT,
            time_scale: 1.0,
            measured: &meas,
            measured_velocities: &meas_v,
            commanded: &cmd,
            commanded_velocities: &cmd_v,
            torques: &torques,
            loads: &loads,
            feedback_fresh: true,
            torque_feedback: true,
            load_feedback: false,
            gripper_stalled: false,
            gripper_stall_sign: 0.0,
            gripper_force_capped: false,
        };
        let out = motion.step(&ctx);
        cmd = out.positions;
        cmd_v = out.velocities;
        match out.status {
            StepStatus::Running => continue,
            StepStatus::Done { holding, gripper_gap_rad, .. } => {
                return (cmd, cmd_v, holding, gripper_gap_rad);
            }
            StepStatus::Failed { code, message } => {
                panic!("unexpected gripper failure {code}: {message}");
            }
        }
    }
    panic!("GripperMotion did not finish within 800 ticks");
}

fn make_sim_inner(j7_start: f32) -> SupervisorInner {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    cfg.lease_timeout_ms = 600_000;
    let mut q = [0.0_f32; 7];
    for (dst, &src) in q.iter_mut().zip(&INSPECT) {
        *dst = src as f32;
    }
    q[6] = j7_start;
    let mut inner = common::sim_at(cfg, &q);
    for _ in 0..5 {
        inner.tick(DT);
    }
    inner
}

fn begin_grasp_macro(inner: &mut SupervisorInner) -> (u64, OwnerCheckCtx) {
    let stamp = inner.current_admission_stamp();
    let ctx = OwnerCheckCtx::for_legacy(inner);
    let spec = BeginMacroSpec::new(MacroKind::Grasp, ctx.boot);
    let snap = ActionSnapshot::from_inner(inner, stamp, Instant::now() + Duration::from_secs(5));
    let parent_id = install_begin_macro(inner, &snap.stamp, &ctx, &spec, None, None)
        .expect("install_begin_macro");
    (parent_id, ctx)
}

fn install_gripper_child(
    inner: &mut SupervisorInner,
    parent_id: u64,
    ctx: &OwnerCheckCtx,
    seq: u32,
    command: GripperCommandKind,
    fraction: Option<f64>,
    grasp: bool,
) -> ChildTicket {
    let mut start_arr = [0.0_f32; MAX_DOF];
    start_arr[..7].copy_from_slice(&inner.commanded_positions[..7]);
    let ticket = ChildTicket { parent: ActionId(parent_id), child_seq: seq };
    let child = ChildSpec {
        ticket,
        timeout_s: 15.0,
        timeout_code: "GRIPPER_TIMEOUT",
        contact: None,
    };
    let mut slot = PlanSlot::default();
    slot.primitive = Primitive::Action(StagedAction::Gripper {
        child: Some(child),
        dof: 7,
        start: start_arr,
        command,
        fraction,
        grasp,
        speed: 2.0,
        timeout_s: None,
        max_budget_s: None,
        extend_pos_force_close_timeout: false,
        speed_scale: None,
    });
    let (mut pw, pr) = plan_slots(1, PlanSlot::default);
    let h = pw.stage(|dst| *dst = slot).unwrap();
    let slot_ref = pr.pin(h).unwrap();
    let s_c = inner.current_admission_stamp();
    let mut child_stamp =
        ActionSnapshot::from_inner(inner, s_c, Instant::now() + Duration::from_secs(5)).stamp;
    child_stamp.parent_generation = parent_id;
    install_macro_child(inner, &child_stamp, ctx, true, MacroChildPayload::Slot(slot_ref))
        .expect("install macro gripper child");
    ticket
}

fn commit_next_joint_child(
    inner: &mut SupervisorInner,
    parent_id: u64,
    seq: u32,
    start_q: &[f32],
    dq0: f32,
) -> Result<ActionId, &'static str> {
    let mut start = [0.0_f32; MAX_DOF];
    start[..start_q.len()].copy_from_slice(start_q);
    let mut q = start;
    q[0] += dq0;
    let prim = Primitive::JointQuinticLimited {
        child: Some(ChildSpec {
            ticket: ChildTicket { parent: ActionId(parent_id), child_seq: seq },
            timeout_s: 15.0,
            timeout_code: "GRASP_TIMEOUT",
            contact: None,
        }),
        dof: 7,
        start,
        q,
        duration_s: 1.0,
        max_velocity: [0.0; MAX_DOF],
        settle_s: 0.0,
    };
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).expect("admission");
    SupervisorInner::commit_macro_child(admitted, &prim, Instant::now())
}

#[test]
fn k2_non_grasp_terminal_command_matches_idle_hold_across_short_stop_and_overshoot() {
    let cfg = ArmConfig::rebot_dm();
    let policy = cfg.gripper_policy.clone().unwrap();
    let limit = cfg.limits[6].clone();
    assert!((limit.min_position - (-5.75)).abs() < 1e-5);
    assert!((limit.max_position - 0.10).abs() < 1e-5);
    assert!((policy.open_rad - (-5.70)).abs() < 1e-5);

    // (1) Out-of-limit open overshoot (-5.82 vs -5.70, limit -5.75): lead 0.12 > 0.02 -> clamp to -5.75.
    {
        let req = GripperRequest {
            command: GripperCommand::Open,
            fraction: None,
            grasp: false,
            speed: 2.0,
            timeout_s: None,
            tag: None,
        };
        let mut motion = GripperMotion::new(req, policy.clone(), limit.clone(), 0.0, 6);
        let (cmd, vel, holding, _) =
            step_gripper_to_done(&mut motion, 0.0, |q| if q <= -5.65 { -5.82 } else { q });
        assert_eq!(holding, None);
        assert!(
            (cmd[6] - (-5.75)).abs() < 1e-4,
            "out-of-limit open overshoot -5.82 vs -5.70 must publish clamped idle hold -5.75; got {}",
            cmd[6]
        );
        assert_eq!(vel[6], 0.0);
    }

    // (2) In-limit open overshoot (-5.73 vs -5.70, limit -5.75): lead 0.03 > 0.02 -> publish -5.73.
    {
        let req = GripperRequest {
            command: GripperCommand::Open,
            fraction: None,
            grasp: false,
            speed: 2.0,
            timeout_s: None,
            tag: None,
        };
        let mut motion = GripperMotion::new(req, policy.clone(), limit.clone(), 0.0, 6);
        let (cmd, vel, _, _) =
            step_gripper_to_done(&mut motion, 0.0, |q| if q <= -5.65 { -5.73 } else { q });
        assert!(
            (cmd[6] - (-5.73)).abs() < 1e-4,
            "in-limit open overshoot -5.73 vs -5.70 must publish idle hold -5.73; got {}",
            cmd[6]
        );
        assert_eq!(vel[6], 0.0);
    }

    // (3) Small overshoot within GRIPPER_END_LEAD_RAD (-5.71 vs -5.70): lead 0.01 <= 0.02 -> keep -5.70.
    {
        let req = GripperRequest {
            command: GripperCommand::Open,
            fraction: None,
            grasp: false,
            speed: 2.0,
            timeout_s: None,
            tag: None,
        };
        let mut motion = GripperMotion::new(req, policy.clone(), limit.clone(), 0.0, 6);
        let (cmd, vel, _, _) =
            step_gripper_to_done(&mut motion, 0.0, |q| if q <= -5.65 { -5.71 } else { q });
        assert!(
            (cmd[6] - (-5.70)).abs() < 1e-4,
            "overshoot within GRIPPER_END_LEAD_RAD (-5.71 vs -5.70) must keep target -5.70; got {}",
            cmd[6]
        );
        assert_eq!(vel[6], 0.0);
    }

    // (4) Fractional Move (pre-open): short stop outside limit (-5.80 -> -5.60, measured -5.78)
    //     clamps to J7 limit (-5.75), and mid-stroke in-limit overshoot (-2.88 vs -2.85) publishes -2.88.
    {
        let mut lim_custom = limit.clone();
        lim_custom.min_position = -5.75;
        let req = GripperRequest {
            command: GripperCommand::Move,
            fraction: Some(5.60 / 5.70), // target = -5.60
            grasp: false,
            speed: 2.0,
            timeout_s: None,
            tag: None,
        };
        let mut motion = GripperMotion::new(req, policy.clone(), lim_custom, -5.80, 6);
        let (cmd, vel, _, _) = step_gripper_to_done(&mut motion, -5.60, |_| -5.78);
        assert!(
            (cmd[6] - (-5.75)).abs() < 1e-4,
            "clamped fractional Move terminal command must respect J7 limit -5.75; got {}",
            cmd[6]
        );
        assert_eq!(vel[6], 0.0);

        let req_mid = GripperRequest {
            command: GripperCommand::Move,
            fraction: Some(0.5), // target = -2.85
            grasp: false,
            speed: 2.0,
            timeout_s: None,
            tag: None,
        };
        let mut motion_mid = GripperMotion::new(req_mid, policy.clone(), limit.clone(), 0.0, 6);
        let (cmd_mid, vel_mid, _, _) =
            step_gripper_to_done(&mut motion_mid, 0.0, |q| if q <= -2.80 { -2.88 } else { q });
        assert!(
            (cmd_mid[6] - (-2.88)).abs() < 1e-4,
            "fractional Move in-limit overshoot (-2.88 vs -2.85) must publish -2.88; got {}",
            cmd_mid[6]
        );
        assert_eq!(vel_mid[6], 0.0);
    }
}

#[test]
fn k2_sim_open_short_and_overshoot_no_idle_rewrite_admits_next_child_without_fault() {
    // Against open target -5.70 (J7 min limit -5.75):
    //   -5.61 (short stop)          -> terminal -5.61
    //   -5.73 (in-limit overshoot)  -> terminal -5.73
    //   -5.82 (out-of-limit over)   -> terminal -5.75 (clamped)
    // In every case: no rewrite on subsequent idle ticks, next child admitted (no PLAN_STALE),
    // and no SERVO_NO_BRAKE fault.
    for (label, meas_final, expected_cmd) in [
        ("short_stop_-5.61", -5.61_f32, -5.61_f32),
        ("in_limit_overshoot_-5.73", -5.73_f32, -5.73_f32),
        ("out_of_limit_overshoot_-5.82", -5.82_f32, -5.75_f32),
    ] {
        let mut inner = make_sim_inner(0.0);
        let (parent_id, ctx) = begin_grasp_macro(&mut inner);
        let ticket = install_gripper_child(
            &mut inner,
            parent_id,
            &ctx,
            1,
            GripperCommandKind::Open,
            None,
            false,
        );
        let mut done = false;
        for _ in 0..800 {
            if meas_final > -5.70 {
                if inner.measured_positions[6] < meas_final {
                    inner.measured_positions[6] = meas_final;
                    inner.measured_velocities[6] = 0.0;
                }
            } else if inner.commanded_positions[6] <= -5.65 {
                inner.measured_positions[6] = meas_final;
                inner.measured_velocities[6] = 0.0;
            }
            inner.tick(DT);
            assert_eq!(
                inner.safety.fault_code(),
                None,
                "{label}: unexpected fault during open: {:?}",
                inner.safety.fault_code()
            );
            if matches!(inner.macro_child_state(ticket), Some(SubState::Done(_))) {
                done = true;
                break;
            }
        }
        assert!(done, "{label}: open child must complete");
        assert!(
            (inner.commanded_positions[6] - expected_cmd).abs() < 1e-4,
            "{label}: expected terminal command {expected_cmd:.3}, got {}",
            inner.commanded_positions[6]
        );
        assert_eq!(inner.commanded_velocities[6], 0.0, "{label}: terminal velocity must be 0");

        let snap_after_open = inner.commanded_positions.clone();
        for tick_i in 0..5 {
            inner.measured_positions[6] = meas_final;
            inner.measured_velocities[6] = 0.0;
            inner.tick(DT);
            assert_eq!(
                inner.safety.fault_code(),
                None,
                "{label}: idle tick {tick_i} must not fault (no SERVO_NO_BRAKE): {:?}",
                inner.safety.fault_code()
            );
            assert_eq!(
                inner.commanded_positions[6].to_bits(),
                snap_after_open[6].to_bits(),
                "{label}: idle tick {tick_i} rewrote J7 command from {} to {}",
                snap_after_open[6],
                inner.commanded_positions[6]
            );
        }

        let next = commit_next_joint_child(&mut inner, parent_id, 2, &snap_after_open, 0.05);
        assert_eq!(
            next,
            Ok(ActionId(parent_id)),
            "{label}: next child must be admitted without PLAN_STALE: {next:?}"
        );
        assert_eq!(inner.safety.fault_code(), None, "{label}: fault after child admission");
    }
}

#[test]
fn k2_k3_terminal_motion_non_grasp_close_fractional_move_and_grasp_close_retained_force() {
    // Case 1: Non-grasp Close (-5.70 -> 0.0, limit max +0.10):
    //   - short stop -0.09 -> -0.09
    //   - in-limit overshoot +0.05 -> +0.05
    //   - out-of-limit overshoot +0.15 -> +0.10 (clamped)
    //   Each: no rewrite across next 3+ idle ticks, next child admitted without PLAN_STALE, 0 faults.
    for (label, meas_final, expected_cmd) in [
        ("non_grasp_close_short_-0.09", -0.09_f32, -0.09_f32),
        ("non_grasp_close_in_limit_+0.05", 0.05_f32, 0.05_f32),
        ("non_grasp_close_out_limit_+0.15", 0.15_f32, 0.10_f32),
    ] {
        let mut inner = make_sim_inner(-5.70);
        let (parent_id, ctx) = begin_grasp_macro(&mut inner);
        let ticket = install_gripper_child(
            &mut inner,
            parent_id,
            &ctx,
            1,
            GripperCommandKind::Close,
            None,
            false,
        );
        let mut done = false;
        for _ in 0..800 {
            if meas_final < 0.0 {
                if inner.measured_positions[6] > meas_final {
                    inner.measured_positions[6] = meas_final;
                    inner.measured_velocities[6] = 0.0;
                }
            } else if inner.commanded_positions[6] >= -0.05 {
                inner.measured_positions[6] = meas_final;
                inner.measured_velocities[6] = 0.0;
            }
            inner.tick(DT);
            assert_eq!(inner.safety.fault_code(), None, "{label}: fault during close");
            if matches!(inner.macro_child_state(ticket), Some(SubState::Done(_))) {
                done = true;
                break;
            }
        }
        assert!(done, "{label}: non-grasp close must complete");
        assert!(
            (inner.commanded_positions[6] - expected_cmd).abs() < 1e-4,
            "{label}: expected terminal command {expected_cmd:.3}, got {}",
            inner.commanded_positions[6]
        );
        assert_eq!(inner.commanded_velocities[6], 0.0);
        let snap = inner.commanded_positions.clone();
        for tick_i in 0..5 {
            inner.measured_positions[6] = meas_final;
            inner.measured_velocities[6] = 0.0;
            inner.tick(DT);
            assert_eq!(inner.safety.fault_code(), None, "{label}: fault on idle tick {tick_i}");
            assert_eq!(
                inner.commanded_positions[6].to_bits(),
                snap[6].to_bits(),
                "{label}: idle tick {tick_i} rewrote J7 from {} to {}",
                snap[6],
                inner.commanded_positions[6]
            );
        }
        let next = commit_next_joint_child(&mut inner, parent_id, 2, &snap, 0.05);
        assert_eq!(
            next,
            Ok(ActionId(parent_id)),
            "{label}: next child must be admitted without PLAN_STALE: {next:?}"
        );
        assert_eq!(inner.safety.fault_code(), None);
    }

    // Case 2: Fractional Move (pre-open to fraction 0.5 -> target -2.85):
    //   in-limit overshoot -2.88 -> terminal -2.88, no idle rewrite, next child admitted.
    {
        let mut inner = make_sim_inner(0.0);
        let (parent_id, ctx) = begin_grasp_macro(&mut inner);
        let ticket = install_gripper_child(
            &mut inner,
            parent_id,
            &ctx,
            1,
            GripperCommandKind::Move,
            Some(0.5),
            false,
        );
        let mut done = false;
        for _ in 0..800 {
            if inner.commanded_positions[6] <= -2.80 {
                inner.measured_positions[6] = -2.88;
                inner.measured_velocities[6] = 0.0;
            }
            inner.tick(DT);
            assert_eq!(inner.safety.fault_code(), None);
            if matches!(inner.macro_child_state(ticket), Some(SubState::Done(_))) {
                done = true;
                break;
            }
        }
        assert!(done, "fractional Move pre-open must complete");
        assert!(
            (inner.commanded_positions[6] - (-2.88)).abs() < 1e-4,
            "fractional Move overshoot -2.88 vs -2.85 must publish -2.88; got {}",
            inner.commanded_positions[6]
        );
        assert_eq!(inner.commanded_velocities[6], 0.0);
        let snap = inner.commanded_positions.clone();
        for tick_i in 0..5 {
            inner.measured_positions[6] = -2.88;
            inner.measured_velocities[6] = 0.0;
            inner.tick(DT);
            assert_eq!(inner.safety.fault_code(), None);
            assert_eq!(
                inner.commanded_positions[6].to_bits(),
                snap[6].to_bits(),
                "pre-open idle tick {tick_i} rewrote J7 from {} to {}",
                snap[6],
                inner.commanded_positions[6]
            );
        }
        let next = commit_next_joint_child(&mut inner, parent_id, 2, &snap, 0.05);
        assert_eq!(
            next,
            Ok(ActionId(parent_id)),
            "next child after fractional Move pre-open must be admitted without PLAN_STALE: {next:?}"
        );
        assert_eq!(inner.safety.fault_code(), None);
    }

    // Case 3: Grasp Close (grasp=true, object at -1.5 with torque 0.3 N·m) -> untouched squeeze/hold
    //         path: retains closing preload (commanded > measured by squeeze_rad), holding=Some(true),
    //         preserved across idle ticks, and next child (lift) admitted without PLAN_STALE.
    {
        let mut inner = make_sim_inner(-5.70);
        let squeeze_rad = inner.config.gripper_policy.as_ref().unwrap().squeeze_rad;
        assert!(squeeze_rad > 0.05, "expected positive squeeze_rad in rebot_dm policy");
        let expected_hold = OBJECT_J7 + squeeze_rad;
        let (parent_id, ctx) = begin_grasp_macro(&mut inner);
        let ticket = install_gripper_child(
            &mut inner,
            parent_id,
            &ctx,
            1,
            GripperCommandKind::Close,
            None,
            true,
        );
        let mut done_sub = None;
        for _ in 0..1200 {
            if inner.commanded_positions[6] > OBJECT_J7
                && inner.measured_positions[6] >= OBJECT_J7 - 0.3
            {
                inner.measured_positions[6] = OBJECT_J7;
                inner.measured_velocities[6] = 0.0;
                inner.torques[6] = 0.3;
            } else {
                inner.torques[6] = 0.0;
            }
            inner.tick(DT);
            assert_eq!(inner.safety.fault_code(), None);
            if let Some(SubState::Done(d)) = inner.macro_child_state(ticket) {
                done_sub = Some(d);
                break;
            }
        }
        let d = done_sub.expect("grasp close child must finish");
        assert_eq!(d.holding, Some(true), "grasp close must report holding=Some(true)");
        assert!(
            (inner.commanded_positions[6] - expected_hold).abs() < 1e-3,
            "grasp close must retain squeeze hold {expected_hold:.3} rad (not snap to measured {OBJECT_J7:.3}); got {}",
            inner.commanded_positions[6]
        );
        let preload = inner.commanded_positions[6] - OBJECT_J7;
        assert!(
            preload >= squeeze_rad - 1e-3,
            "retained gripping preload must stay >= squeeze_rad ({squeeze_rad:.3}); got {preload:.3}"
        );
        assert_eq!(inner.commanded_velocities[6], 0.0);

        let snap_after_grasp = inner.commanded_positions.clone();
        for _ in 0..5 {
            inner.measured_positions[6] = OBJECT_J7;
            inner.measured_velocities[6] = 0.0;
            inner.torques[6] = 0.3;
            inner.tick(DT);
            assert_eq!(inner.safety.fault_code(), None);
            assert!(
                (inner.commanded_positions[6] - expected_hold).abs() < 1e-3,
                "retained force hold must survive post-completion idle ticks; got {}",
                inner.commanded_positions[6]
            );
        }
        let next = commit_next_joint_child(&mut inner, parent_id, 2, &snap_after_grasp, 0.05);
        assert_eq!(
            next,
            Ok(ActionId(parent_id)),
            "next child after grasp close must be admitted without PLAN_STALE while retaining force: {next:?}"
        );
        assert_eq!(inner.safety.fault_code(), None);
    }
}

// ============================================================================
// R5 (P1-P4): Committed J7 macro handoff hold across changing feedback,
//             outside-macro idle lead correction, release on macro end / fault /
//             E-stop / lease change, and stalled-branch raw measured hold
// ============================================================================

fn run_macro_non_grasp_gripper_to_done(
    inner: &mut SupervisorInner,
    parent_id: u64,
    ctx: &OwnerCheckCtx,
    seq: u32,
    command: GripperCommandKind,
    fraction: Option<f64>,
    trigger_q: f32,
    trigger_leq: bool,
    meas_final: f32,
) -> ChildTicket {
    let ticket = install_gripper_child(inner, parent_id, ctx, seq, command, fraction, false);
    let mut done = false;
    for _ in 0..800 {
        let hit = if trigger_leq {
            inner.commanded_positions[6] <= trigger_q
        } else {
            inner.commanded_positions[6] >= trigger_q
        };
        if hit {
            inner.measured_positions[6] = meas_final;
            inner.measured_velocities[6] = 0.0;
        }
        inner.tick(DT);
        assert_eq!(
            inner.safety.fault_code(),
            None,
            "unexpected fault during gripper move: {:?}",
            inner.safety.fault_code()
        );
        if matches!(inner.macro_child_state(ticket), Some(SubState::Done(_))) {
            done = true;
            break;
        }
    }
    assert!(done, "macro gripper child must complete");
    ticket
}

#[test]
fn k2_r5_macro_committed_handoff_hold_survives_changing_feedback_and_noise() {
    // (1) Open (-5.73 -> next tick -5.70, then ±0.03 noise for 3 ticks),
    // (2) Non-grasp Close (+0.05 -> next tick +0.02, then ±0.03 noise for 3 ticks),
    // (3) Fractional Move pre-open (-2.88 -> next tick -2.85, then ±0.03 noise for 3 ticks).
    for (label, j7_start, cmd_kind, frac, trigger_q, trigger_leq, meas_done, feedback_seq) in [
        (
            "open_-5.73_to_-5.70_and_noise",
            0.0_f32,
            GripperCommandKind::Open,
            None,
            -5.65_f32,
            true,
            -5.73_f32,
            [-5.70_f32, -5.76_f32, -5.70_f32, -5.73_f32],
        ),
        (
            "non_grasp_close_+0.05_to_+0.02_and_noise",
            -5.70_f32,
            GripperCommandKind::Close,
            None,
            -0.05_f32,
            false,
            0.05_f32,
            [0.02_f32, 0.08_f32, 0.02_f32, 0.05_f32],
        ),
        (
            "pre_open_move_-2.88_to_-2.85_and_noise",
            0.0_f32,
            GripperCommandKind::Move,
            Some(0.5),
            -2.80_f32,
            true,
            -2.88_f32,
            [-2.85_f32, -2.91_f32, -2.85_f32, -2.88_f32],
        ),
    ] {
        let mut inner = make_sim_inner(j7_start);
        let (parent_id, ctx) = begin_grasp_macro(&mut inner);
        let _ticket = run_macro_non_grasp_gripper_to_done(
            &mut inner,
            parent_id,
            &ctx,
            1,
            cmd_kind,
            frac,
            trigger_q,
            trigger_leq,
            meas_done,
        );
        assert!(
            (inner.commanded_positions[6] - meas_done).abs() < 1e-4,
            "{label}: expected terminal command {meas_done:.3}, got {}",
            inner.commanded_positions[6]
        );
        assert_eq!(inner.commanded_velocities[6], 0.0);

        let snap = inner.commanded_positions.clone();
        assert_eq!(
            inner.macro_run.as_ref().and_then(|m| m.j7_handoff_hold).map(f32::to_bits),
            Some(snap[6].to_bits()),
            "{label}: committed handoff hold must record published terminal J7 command"
        );
        for (tick_i, &fb_j7) in feedback_seq.iter().enumerate() {
            inner.measured_positions[6] = fb_j7;
            inner.measured_velocities[6] = 0.0;
            inner.tick(DT);
            assert_eq!(
                inner.safety.fault_code(),
                None,
                "{label}: idle tick {tick_i} (fb={fb_j7:.3}) must not fault (no SERVO_NO_BRAKE): {:?}",
                inner.safety.fault_code()
            );
            assert_eq!(
                inner.commanded_positions[6].to_bits(),
                snap[6].to_bits(),
                "{label}: idle tick {tick_i} (fb={fb_j7:.3}) rewrote committed J7 handoff hold from {} to {}",
                snap[6],
                inner.commanded_positions[6]
            );
        }

        let next = commit_next_joint_child(&mut inner, parent_id, 2, &snap, 0.05);
        assert_eq!(
            next,
            Ok(ActionId(parent_id)),
            "{label}: next child must be admitted without PLAN_STALE after changing feedback: {next:?}"
        );
        assert_eq!(
            inner.macro_run.as_ref().and_then(|m| m.j7_handoff_hold),
            None,
            "{label}: admitting next child must release committed handoff hold"
        );
        assert_eq!(inner.safety.fault_code(), None, "{label}: fault after next child admission");
    }

    // Immediate next-child admission before Tick T+1: next child owns J7 so changing feedback on
    // Tick T+1 must not clobber target_positions[6] or fault.
    {
        let mut inner = make_sim_inner(0.0);
        let (parent_id, ctx) = begin_grasp_macro(&mut inner);
        let _ticket = run_macro_non_grasp_gripper_to_done(
            &mut inner,
            parent_id,
            &ctx,
            1,
            GripperCommandKind::Open,
            None,
            -5.65,
            true,
            -5.73,
        );
        let snap = inner.commanded_positions.clone();
        let next = commit_next_joint_child(&mut inner, parent_id, 2, &snap, 0.05);
        assert_eq!(next, Ok(ActionId(parent_id)));
        assert_eq!(inner.macro_run.as_ref().and_then(|m| m.j7_handoff_hold), None);
        inner.measured_positions[6] = -5.70;
        inner.measured_velocities[6] = 0.0;
        inner.tick(DT);
        assert_eq!(inner.safety.fault_code(), None);
        assert_eq!(
            inner.target_positions[6].to_bits(),
            snap[6].to_bits(),
            "next child owns J7; Tick T+1 must not clobber target_positions[6]"
        );
    }

    // Release checks (both on Tick T+1 and after an idle tick T+1 -> Tick T+2): macro end,
    // fault, E-stop (with fresh feedback), and lease change release the committed handoff hold.
    for (reason, extra_idle_tick) in [
        ("macro_end", false),
        ("fault", false),
        ("estop", false),
        ("lease_change", false),
        ("fault", true),
        ("lease_change", true),
    ] {
        let mut inner = make_sim_inner(0.0);
        if reason == "lease_change" {
            let _ = inner.acquire_lease("client-a").expect("lease a");
        }
        let (parent_id, ctx) = begin_grasp_macro(&mut inner);
        let _ticket = run_macro_non_grasp_gripper_to_done(
            &mut inner,
            parent_id,
            &ctx,
            1,
            GripperCommandKind::Open,
            None,
            -5.65,
            true,
            -5.73,
        );
        assert!((inner.commanded_positions[6] - (-5.73)).abs() < 1e-4);
        if extra_idle_tick {
            inner.measured_positions[6] = -5.70;
            inner.measured_velocities[6] = 0.0;
            inner.tick(DT);
            assert!(
                (inner.commanded_positions[6] - (-5.73)).abs() < 1e-4,
                "handoff hold ({reason}, T+1) must stay at -5.73 before release"
            );
        }

        match reason {
            "macro_end" => {
                inner.finish_macro(parent_id, "done", None, None, None, None);
            }
            "fault" => {
                inner.safety.latch(
                    armd::safety::FaultKind::Other,
                    armd::safety::FaultDetail::Static(armd::safety::StaticFault::HandoverSettlingTimeout),
                );
            }
            "estop" => {
                inner.execute_stop(armd::safety::StopPolicy::EStopLatch);
            }
            "lease_change" => {
                let _ = inner.preempt_lease("client-b", "b").expect("lease b");
            }
            _ => unreachable!(),
        }

        inner.measured_positions[6] = -5.70;
        inner.measured_velocities[6] = 0.0;
        inner.tick(DT);
        assert!(
            (inner.commanded_positions[6] - (-5.70)).abs() < 1e-4,
            "handoff release ({reason}, extra_idle={extra_idle_tick}): idle lead correction must rewrite J7 to -5.70; got {}",
            inner.commanded_positions[6]
        );
    }
}

#[test]
fn k2_r5_outside_macro_idle_lead_correction_still_applies() {
    let mut inner = make_sim_inner(0.0);
    let epoch = inner.safety.epoch_id();
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).expect("admission");
    let req = GripperRequest {
        command: GripperCommand::Open,
        fraction: None,
        grasp: false,
        speed: 2.0,
        timeout_s: None,
        tag: None,
    };
    let (id, _) = SupervisorInner::start_gripper(admitted, req, epoch).expect("start_gripper");

    let mut done = false;
    for _ in 0..800 {
        if inner.commanded_positions[6] <= -5.65 {
            inner.measured_positions[6] = -5.73;
            inner.measured_velocities[6] = 0.0;
        }
        inner.tick(DT);
        assert_eq!(inner.safety.fault_code(), None);
        if inner.last_action.as_ref().is_some_and(|a| a.id == id && !a.is_running()) {
            done = true;
            break;
        }
    }
    assert!(done, "standalone open must complete");
    assert!((inner.commanded_positions[6] - (-5.73)).abs() < 1e-4);

    // Outside a macro: next tick feedback moves to -5.70 (lead 0.03 > GRIPPER_END_LEAD_RAD) ->
    // af043624 idle path must rewrite J7 to -5.70.
    inner.measured_positions[6] = -5.70;
    inner.measured_velocities[6] = 0.0;
    inner.tick(DT);
    assert_eq!(inner.safety.fault_code(), None);
    assert!(
        (inner.commanded_positions[6] - (-5.70)).abs() < 1e-4,
        "outside a macro, idle lead correction must snap J7 to -5.70; got {}",
        inner.commanded_positions[6]
    );
}

#[test]
fn k2_r5_stalled_branch_commands_raw_measured_without_clamp() {
    let cfg = ArmConfig::rebot_dm();
    let policy = cfg.gripper_policy.clone().unwrap();
    let limit = cfg.limits[6].clone();
    assert!((limit.min_position - (-5.75)).abs() < 1e-5);

    // (1) Stalled within GRIPPER_STOP_SHORT_RAD (Done) outside J7 min limit (-5.82 < -5.75):
    //     must command raw measured -5.82 (af043624 behaviour), not clamped -5.75.
    for (label, meas_j7, expect_done) in [
        ("stalled_done_raw_-5.82", -5.82_f32, true),
        ("stalled_fail_raw_-5.95", -5.95_f32, false),
    ] {
        let req = GripperRequest {
            command: GripperCommand::Open,
            fraction: None,
            grasp: false,
            speed: 2.0,
            timeout_s: None,
            tag: None,
        };
        let mut motion = GripperMotion::new(req, policy.clone(), limit.clone(), -5.50, 6);
        let mut cmd = vec![0.0_f32; 7];
        cmd[6] = -5.70;
        let cmd_v = vec![0.0_f32; 7];
        let mut meas = vec![0.0_f32; 7];
        meas[6] = meas_j7;
        let meas_v = vec![0.0_f32; 7];
        let torques = vec![0.0_f32; 7];
        let loads = vec![0.0_f32; 7];
        let ctx = StepCtx {
            dt: DT,
            time_scale: 1.0,
            measured: &meas,
            measured_velocities: &meas_v,
            commanded: &cmd,
            commanded_velocities: &cmd_v,
            torques: &torques,
            loads: &loads,
            feedback_fresh: true,
            torque_feedback: true,
            load_feedback: false,
            gripper_stalled: true,
            gripper_stall_sign: -1.0,
            gripper_force_capped: false,
        };
        let out = motion.step(&ctx);
        assert!(
            (out.positions[6] - meas_j7).abs() < 1e-6,
            "{label}: stalled branch must command raw measured {meas_j7:.3} without clamping; got {}",
            out.positions[6]
        );
        assert_eq!(out.velocities[6], 0.0, "{label}: stalled velocity must be 0");
        if expect_done {
            assert!(
                matches!(out.status, StepStatus::Done { holding: None, .. }),
                "{label}: expected Done, got {:?}",
                out.status
            );
        } else {
            assert!(
                matches!(out.status, StepStatus::Failed { code: "GRIPPER_TIMEOUT", .. }),
                "{label}: expected GRIPPER_TIMEOUT, got {:?}",
                out.status
            );
        }
    }
}
