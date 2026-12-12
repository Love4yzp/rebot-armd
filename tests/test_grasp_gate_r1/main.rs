//! W1-GRASP R1 review regression tests (M1, M2, M3, m1).
#![allow(clippy::too_many_arguments)]

#[path = "../common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::chain::ArmModel;
use armd::grasp::{
    self, BoxFuture, CamModel, DepthFrameInfo, Detection, DetectionFrame, DetectionSource,
    GraspSetup, HeightSource, MaskFocus, PreOpen, YawSource,
};
use armd::kinematics::{self, Pose, Vec3};
use armd::model::CameraMount;
use armd::motion::ActionStatus;
use armd::{ArmConfig, ArmSupervisor};
use serde_json::{json, Value};

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
const ARM: ArmModel = ArmModel::REBOT_DEV_ARM;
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
struct R1CamCfg {
    object_xy: [f64; 2],
    half_xy: [f64; 2],
    height_m: f64,
    box_shift_xy: [f64; 2],
    visible: bool,
    width_px: Option<f64>,
    angle: Option<(f64, f64)>,
    depth_angle: Option<(f64, f64)>,
    depth_enabled: bool,
}

impl R1CamCfg {
    fn box_obj(object_xy: [f64; 2], half_xy: [f64; 2], height_m: f64) -> Self {
        Self {
            object_xy,
            half_xy,
            height_m,
            box_shift_xy: [0.0, 0.0],
            visible: true,
            width_px: None,
            angle: None,
            depth_angle: None,
            depth_enabled: false,
        }
    }
}

type FrameHook = Arc<dyn Fn(u64, &Pose, &mut R1CamCfg) + Send + Sync>;
type OverheadDepthOverride = Arc<dyn Fn(u64, &Pose, &DetectionFrame) -> DetectionFrame + Send + Sync>;

struct R1Camera {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    cfg: Mutex<R1CamCfg>,
    frame: AtomicU64,
    per_request: bool,
    depth_available: bool,
    on_frame: Option<FrameHook>,
    overhead_depth_override: Option<OverheadDepthOverride>,
    depth_triggers: AtomicUsize,
}

impl R1Camera {
    fn new(sup: Arc<ArmSupervisor>, cam: CamModel, cfg: R1CamCfg) -> Self {
        Self {
            sup,
            cam,
            cfg: Mutex::new(cfg),
            frame: AtomicU64::new(0),
            per_request: false,
            depth_available: false,
            on_frame: None,
            overhead_depth_override: None,
            depth_triggers: AtomicUsize::new(0),
        }
    }

    fn build_frame(&self, pose: &Pose, with_depth: bool) -> DetectionFrame {
        let fid = self.frame.fetch_add(1, Ordering::SeqCst) + 1;
        let mut guard = self.cfg.lock().unwrap();
        if let Some(ref hook) = self.on_frame {
            hook(fid, pose, &mut guard);
        }
        let c = guard.clone();
        drop(guard);

        let cx = c.object_xy[0] + c.box_shift_xy[0];
        let cy = c.object_xy[1] + c.box_shift_xy[1];
        let mut detections = Vec::new();
        let mut depth_info = None;

        if c.visible {
            let mut b = [1.0f64, 1.0, 0.0, 0.0];
            let mut ok = true;
            for sx in [-1.0, 1.0] {
                for sy in [-1.0, 1.0] {
                    for z in [0.0, c.height_m] {
                        if let Some(px) = self.cam.project(pose, &[cx + sx * c.half_xy[0], cy + sy * c.half_xy[1], z]) {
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
                    let z_top = kinematics::dot(&kinematics::sub(&[cx, cy, c.height_m], &o), &kinematics::column(&r, 2));
                    let z_bg = kinematics::dot(&kinematics::sub(&[cx, cy, 0.0], &o), &kinematics::column(&r, 2));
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
                    angle_deg: c.angle.map(|a| a.0),
                    angle_conf: c.angle.map(|a| a.1),
                    grasp_width_px: c.width_px,
                    mask_focus: false,
                    disp_fg,
                    disp_bg,
                    depth_conf,
                    length_px: Some(60.0),
                    jaw_clear: Some(true),
                    depth_angle_deg: c.depth_angle.map(|a| a.0),
                    depth_angle_conf: c.depth_angle.map(|a| a.1),
                    depth_width_px: None,
                    contour_norm: None,
                });
            }
        }
        let now = Instant::now();
        DetectionFrame {
            frame_id: fid,
            captured_at: now,
            policy_captured_at: Some(now),
            image_size_px: self.cam.size,
            detections,
            depth: depth_info,
            model_generation: None, instance_id: None
        }
    }
}

impl DetectionSource for R1Camera {
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> {
        let p = self.per_request;
        Box::pin(async move { Ok(p) })
    }
    fn depth_available(&self) -> BoxFuture<'_, Result<bool, String>> {
        let d = self.depth_available;
        Box::pin(async move { Ok(d) })
    }
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(true) }) }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            tokio::time::sleep(Duration::from_millis(4)).await;
            let q = self.sup.inner().read().await.measured_positions.clone();
            let pose = ARM.fk(&kinematics::q6(&q));
            Ok(Some(self.build_frame(&pose, false)))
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
            Ok(Some(frame))
        })
    }
}

struct SimRun {
    status: ActionStatus,
    phases: Vec<String>,
    fault_count: usize,
}

async fn run_r1_sim(
    cfg: ArmConfig,
    mut setup: GraspSetup,
    q0: [f64; 6],
    cam_cfg: R1CamCfg,
    per_request: bool,
    depth_available: bool,
    calibrate_grip: bool,
    req_patch: impl FnOnce(&mut Value, &CamModel, &Pose),
    on_frame: Option<FrameHook>,
    overhead_depth_override: Option<OverheadDepthOverride>,
) -> SimRun {
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let cam = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
    let start = cfg.arm_model.fk(&q0);
    let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
    let mut gcam = R1Camera::new(sup.clone(), cam.clone(), cam_cfg.clone());
    gcam.per_request = per_request;
    gcam.depth_available = depth_available;
    gcam.on_frame = on_frame;
    gcam.overhead_depth_override = overhead_depth_override;
    if calibrate_grip {
        let app = Pose::new(
            grasp::look_down(&start.r),
            [cam_cfg.object_xy[0], cam_cfg.object_xy[1], setup.table_z_m + setup.approach_height_m],
        );
        let det = gcam.build_frame(&app, false).detections.pop().expect("visible at approach");
        setup.grip_pixel_norm = grasp::box_centre(&det.box_norm);
        gcam.frame.store(0, Ordering::SeqCst);
    }
    let start_det = gcam.build_frame(&start, false).detections.pop().expect("visible at start");
    gcam.frame.store(0, Ordering::SeqCst);
    let gcam = Arc::new(gcam);
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        inner.commanded_positions = q7.clone();
        inner.measured_positions = q7.clone();
        inner.target_positions = q7;
        inner.set_grasp_setup(setup);
    }
    let mut body = json!({"label": "cup", "box_norm": start_det.box_norm, "frame_id": 1});
    req_patch(&mut body, &cam, &start);

    let stop = Arc::new(AtomicBool::new(false));
    let fault_count = Arc::new(AtomicUsize::new(0));
    let (tsup, tstop, tfault) = (sup.clone(), stop.clone(), fault_count.clone());
    let ticker = tokio::spawn(async move {
        while !tstop.load(Ordering::Relaxed) {
            tsup.tick(0.02).await;
            let mut inner = tsup.inner().write().await;
            if inner.safety.fault_code().is_some() {
                tfault.fetch_add(1, Ordering::Relaxed);
            }
            if inner.commanded_positions[6] > OBJECT_J7 && inner.measured_positions[6] >= OBJECT_J7 - 0.3 {
                inner.measured_positions[6] = OBJECT_J7;
                inner.measured_velocities[6] = 0.0;
                inner.torques[6] = 0.3;
            } else {
                inner.torques[6] = 0.0;
            }
            drop(inner);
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
// M1: Overhead depth capture must reject stale captured_at and non-monotonic frame_id
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m1_stale_overhead_depth_frame_cannot_replace_centred_view_for_gate() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
    let setup = GraspSetup {
        settle_delay_s: 0.05,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        height_probe_m: 0.0,
        height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
        height_sources: vec![HeightSource::Prior],
        height_record: vec![HeightSource::Depth],
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.18]);
    let start_pose = cfg.arm_model.fk(&q0);
    let cam_model = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
    // 64 mm wide along jaw axis y: at approach z=0.15 m (D=0.11 m) live gate MUST refuse OPENING;
    // at start z=0.18 m (D=0.14 m) the box is 0.786x smaller (area ratio 0.617 > 0.60, so both
    // Tracker::find and align_guard accept it!) and falsely passes the gate (~54 mm) if paired
    // with the centred z=0.15 m pose!
    let mut cam_cfg = R1CamCfg::box_obj([0.30, 0.0], [0.020, 0.032], 0.04);
    cam_cfg.depth_enabled = true;
    let sup_tmp = Arc::new(ArmSupervisor::new(cfg.clone()));
    let start_frame = R1Camera::new(sup_tmp, cam_model, cam_cfg.clone()).build_frame(&start_pose, true);
    let stale_ts = Instant::now() - Duration::from_secs(5);

    // (a) Stale frame_id (frame_id = 1 <= *after) even with fresh timestamp -> MUST be rejected!
    {
        let sf = start_frame.clone();
        let ov: OverheadDepthOverride = Arc::new(move |_fid, _pose, _fresh| {
            let now = Instant::now();
            DetectionFrame {
                frame_id: 1,
                captured_at: now,
                policy_captured_at: Some(now),
                ..sf.clone()
            }
        });
        let run = run_r1_sim(
            cfg.clone(), setup.clone(), q0, cam_cfg.clone(), true, true, true,
            |_, _, _| {}, None, Some(ov),
        ).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("OPENING")),
            "old frame_id overhead frame must not replace centred view: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }

    // (b) New frame_id (> *after) but captured_at before settle point -> MUST be rejected!
    {
        let sf = start_frame;
        let ov: OverheadDepthOverride = Arc::new(move |fresh_fid, _pose, _fresh| {
            DetectionFrame {
                frame_id: fresh_fid + 100,
                captured_at: stale_ts,
                policy_captured_at: Some(stale_ts),
                ..sf.clone()
            }
        });
        let run = run_r1_sim(
            cfg, setup, q0, cam_cfg, true, true, true,
            |_, _, _| {}, None, Some(ov),
        ).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("OPENING")),
            "pre-settle captured_at overhead frame must not replace centred view: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }
}

// ============================================================================
// M2: Post-recentre must re-gate over full supported span (no ceiling clamp)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m2_post_recentre_re_gates_full_supported_span_and_fails_when_unprojectable() {
    // (a) Unbounded height_span = [0.015, 0.130] m while recentre puts lens at z = 0.090 m (< hi_z)
    // with an unclipped 20 mm object (160 px at z=0.090): after 1 horizontal recentre move, the
    // new frame cannot project span.hi_z, so post-recentre MUST fail NO_WIDTH_EVIDENCE instead
    // of clamping hi_z down to 0.080 m and falsely passing.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
        let setup = GraspSetup {
            settle_delay_s: 0.01,
            approach_speed_mps: 0.14,
            descend_speed_mps: 0.12,
            post_lift_settle_ms: 20,
            align_j6: false,
            height_probe_m: 0.0,
            recentre_height_m: 0.09,
            recentre_max_iterations: 6,
            ..GraspSetup::default()
        };
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let shifted = Arc::new(AtomicBool::new(false));
        let on_frame: FrameHook = Arc::new(move |_fid, pose, cc| {
            if pose.p[2] < 0.12 && !shifted.swap(true, Ordering::SeqCst) {
                cc.box_shift_xy = [0.0, 0.010];
            }
        });
        let cam = R1CamCfg::box_obj([0.30, 0.0], [0.010, 0.010], 0.015);
        let run = run_r1_sim(cfg, setup, q0, cam, false, false, true, |_, _, _| {}, Some(on_frame), None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(run.status.recentre.as_deref(), Some("done"), "recentre must converge first: {:?}", run.status);
        assert!(run.status.recentre_iterations.is_some_and(|n| n >= 1), "must have moved horizontally: {:?}", run.status);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("NO_WIDTH_EVIDENCE")),
            "unprojectable supported span after recentre must fail NO_WIDTH_EVIDENCE: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }

    // (b) Lens 80 mm above TCP and 45 mm off-axis along jaw axis y (offset = [-0.08, 0.045, 0.0]),
    // prior = 0.08 m -> height_span = [0.064, 0.096] m (below lens z=0.155 m at recentre z=0.075 m,
    // but above tcp_z - 0.005 = 0.070 m!). Pre-descend at z=0.15 (lens z=0.23) passes; at recentre
    // z=0.075 (lens z=0.155) the full span's hi_z=0.096 projects past half_open -> OPENING (would
    // falsely pass if clamped_below lowered hi_z to 0.070 m).
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount = CameraMount { offset_m: Some([-0.08, 0.045, 0.0]), ..CameraMount::default() };
        let setup = GraspSetup {
            fx_px: 220.0,
            fy_px: 220.0,
            approach_height_m: 0.18,
            centre_tol_px: 4.0,
            settle_delay_s: 0.01,
            approach_speed_mps: 0.14,
            descend_speed_mps: 0.12,
            post_lift_settle_ms: 20,
            align_j6: false,
            height_probe_m: 0.0,
            height_priors: [("cup".to_string(), 0.08)].into_iter().collect(),
            height_sources: vec![HeightSource::Prior],
            recentre_height_m: 0.075,
            recentre_max_iterations: 10,
            ..GraspSetup::default()
        };
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let shifted = Arc::new(AtomicBool::new(false));
        let on_frame: FrameHook = Arc::new(move |_fid, pose, cc| {
            if pose.p[2] < 0.11 && !shifted.swap(true, Ordering::SeqCst) {
                cc.box_shift_xy = [0.0, 0.012];
            }
        });
        let cam = R1CamCfg::box_obj([0.30, 0.0], [0.012, 0.012], 0.064);
        let run = run_r1_sim(cfg, setup, q0, cam, false, false, true, |_, _, _| {}, Some(on_frame), None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(run.status.recentre.as_deref(), Some("done"), "recentre must converge first: {:?}", run.status);
        assert!(run.status.recentre_iterations.is_some_and(|n| n >= 1), "must have moved horizontally: {:?}", run.status);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("OPENING")),
            "full supported span hi_z=0.096 must be checked after recentre (no ceiling collapse): {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }
}

// ============================================================================
// M3: Unknown-lens pre-open must keep the exact 1.6.1 scalar reserve floor
// ============================================================================

struct NoSource;
impl DetectionSource for NoSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(false) }) }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> { Box::pin(async { Ok(None) }) }
}

async fn init_sup(cfg: ArmConfig, setup: GraspSetup, q0: [f64; 6]) -> Arc<ArmSupervisor> {
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
    let mut inner = sup.inner().write().await;
    inner.lease_enabled = false;
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(admitted).unwrap();
    inner.commanded_positions = q7.clone();
    inner.measured_positions = q7.clone();
    inner.target_positions = q7;
    inner.set_grasp_setup(setup);
    drop(inner);
    sup
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m3_unknown_lens_pre_open_keeps_161_scalar_reserve_floor_with_deferred_admission() {
    let cfg = ArmConfig::rebot_dm();
    assert!(cfg.camera_mount.offset_m.is_none(), "kit profile ships unknown lens centre");
    let setup = GraspSetup {
        pre_open: PreOpen::On,
        pre_open_margin_m: 0.005, // narrow margin so 1.6.1 scalar_min floor dominates
        align_j6: false,
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
    let wide_start_box = [0.30, 0.20, 0.70, 0.80];

    // Confirm admission is deferred with unverified:no_lens_centre and read its hard_error_m.
    let hard_error_m = {
        let sup = init_sup(cfg.clone(), setup.clone(), q0).await;
        let body = json!({"label": "cup", "box_norm": wide_start_box, "frame_id": 1, "dry_run": true});
        let dry = grasp::dry_run_task(&sup, &NoSource, &body).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{dry:?}");
        assert_eq!(dry["jaw"]["evidence"], json!("unverified:no_lens_centre"), "{dry:?}");
        assert_eq!(dry["jaw"]["status"], json!("deferred"), "expected deferred admission: {:?}", dry["jaw"]);
        assert!(dry["jaw"]["min_opening_m"].is_null(), "deferred admission has no fit: {:?}", dry["jaw"]);
        dry["jaw"]["error_margin"]["hard_error_m"]
            .as_f64()
            .filter(|e| e.is_finite() && *e > 0.005)
            .expect("finite hard_error_m in deferred admission")
    };

    let mut cam = R1CamCfg::box_obj([0.30, 0.0], [0.015, 0.015], 0.03);
    cam.width_px = Some(130.0); // ~29 mm mask width at z=0.15 m
    let run = run_r1_sim(
        cfg,
        setup.clone(),
        q0,
        cam,
        false,
        false,
        true,
        |body, _, _| {
            body["box_norm"] = json!(wide_start_box);
        },
        None,
        None,
    )
    .await;
    assert_eq!(run.fault_count, 0);
    assert_eq!((run.status.state.as_str(), run.status.holding), ("done", Some(true)), "{:?}", run.status);
    assert_eq!(run.status.pre_open.as_deref(), Some("done"), "{:?}", run.status);
    let w = f64::from(run.status.grasp_width_m.expect("mask grasp_width_m recorded"));
    let pre_open_m = f64::from(run.status.pre_open_m.expect("pre_open_m recorded"));
    let expected_161 = w + 2.0 * hard_error_m + 2.0 * armd::grasp_select::candidates::MIN_OPENING_RESERVE_M;
    assert!(
        expected_161 > w + setup.pre_open_margin_m + 0.010,
        "test setup must make 1.6.1 scalar floor strictly exceed w + margin"
    );
    assert!(
        (pre_open_m - expected_161).abs() < 1e-4,
        "unknown-lens pre_open_m {pre_open_m:.6} m must match 1.6.1 scalar reserve floor {expected_161:.6} m (w={w:.6}, hard_error={hard_error_m:.6})"
    );
}

// ============================================================================
// m1: J6-turned settled-axis live gate + live insertion keep-out assertions
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m1_j6_turned_settled_axis_refuses_long_side_and_passes_short_side() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount { offset_m: Some([-0.06, 0.0, 0.0]), ..CameraMount::default() };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);

    // (a) R3 Fable M2 (J6-turned negative): object is 68 mm along base X and 28 mm along base Y.
    // Admission along initial jaw axis Y sees 28 mm and PASSES, then align_j6 with depth yaw
    // turns J6 by ~90 deg onto base X (68 mm) -> live gate MUST evaluate the settled post-turn
    // closing axis and refuse OPENING (catching any reuse of pre-turn admission geometry).
    {
        let setup = GraspSetup {
            settle_delay_s: 0.01,
            approach_speed_mps: 0.14,
            descend_speed_mps: 0.12,
            post_lift_settle_ms: 20,
            align_j6: true,
            yaw_sources: vec![YawSource::Depth],
            height_probe_m: 0.0,
            height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
            height_sources: vec![HeightSource::Prior],
            ..GraspSetup::default()
        };
        let mut cam = R1CamCfg::box_obj([0.30, 0.0], [0.034, 0.014], 0.04);
        // Confirm pre-turn admission passes as checked along initial jaw axis Y (~28 mm < 35 mm).
        let cam_model = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
        let start_det = R1Camera::new(Arc::new(ArmSupervisor::new(cfg.clone())), cam_model, cam.clone())
            .build_frame(&cfg.arm_model.fk(&q0), false)
            .detections
            .pop()
            .unwrap();
        let sup_adm = init_sup(cfg.clone(), setup.clone(), q0).await;
        let dry = grasp::dry_run_task(
            &sup_adm,
            &NoSource,
            &json!({"label": "cup", "box_norm": start_det.box_norm, "frame_id": 1, "dry_run": true}),
        )
        .await
        .fields();
        assert_eq!(dry["reachable"], json!(true), "{dry:?}");
        assert_eq!(dry["jaw"]["status"], json!("checked"), "pre-turn admission must pass checked: {:?}", dry["jaw"]);
        assert!(
            dry["jaw"]["width_m"].as_f64().is_some_and(|w| w < 0.038),
            "pre-turn admission must see short side (~28 mm): {:?}",
            dry["jaw"]
        );
        // Report long side along image x (0 deg = base Y, the initial jaw axis) so J6 turns
        // ~90 deg and jaws close along base X (68 mm).
        cam.depth_angle = Some((0.0, 0.95));
        let run = run_r1_sim(cfg.clone(), setup, q0, cam, false, false, true, |_, _, _| {}, None, None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(run.status.align.as_deref(), Some("turned:depth"), "J6 must turn: {:?}", run.status);
        assert!(
            run.status.align_turn_rad.is_some_and(|t| (t.abs() - std::f32::consts::FRAC_PI_2).abs() < 0.2),
            "expected ~pi/2 J6 turn, got {:?}",
            run.status.align_turn_rad
        );
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("OPENING")),
            "post-turn settled axis across 68 mm long side must refuse OPENING: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }

    // (b) Positive J6-turned case: object is 28 mm along base X and 68 mm along base Y.
    // Initial jaw axis Y sees 68 mm (would refuse OPENING); align_j6 turns J6 by ~90 deg onto
    // base X (28 mm) -> live gate evaluates the settled post-turn axis and PASSES cleanly.
    {
        let setup = GraspSetup {
            settle_delay_s: 0.01,
            approach_speed_mps: 0.14,
            descend_speed_mps: 0.12,
            post_lift_settle_ms: 20,
            align_j6: true,
            height_probe_m: 0.0,
            height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
            height_sources: vec![HeightSource::Prior],
            ..GraspSetup::default()
        };
        let cam = R1CamCfg::box_obj([0.30, 0.0], [0.014, 0.034], 0.04);
        let run = run_r1_sim(cfg, setup, q0, cam, false, false, true, |_, _, _| {}, None, None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(run.status.align.as_deref(), Some("turned:box"), "J6 must turn to short side: {:?}", run.status);
        assert!(
            run.status.align_turn_rad.is_some_and(|t| (t.abs() - std::f32::consts::FRAC_PI_2).abs() < 0.2),
            "expected ~pi/2 J6 turn, got {:?}",
            run.status.align_turn_rad
        );
        assert_eq!((run.status.state.as_str(), run.status.holding), ("done", Some(true)), "{:?}", run.status);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m1_keepout_blocks_preflight_insertion_phase_and_live_descent() {
    let mut cfg_base = ArmConfig::rebot_dm();
    cfg_base.camera_mount = CameraMount { offset_m: Some([-0.06, 0.0, 0.0]), ..CameraMount::default() };
    let setup = GraspSetup {
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        height_probe_m: 0.0,
        height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
        height_sources: vec![HeightSource::Prior],
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg_base, [0.30, 0.0, 0.24]);

    // (a) Preflight keep-out directly on the nominal insertion path: asserts WORKSPACE_VIOLATION
    // and failing_phase / best_refusal.phase == "insertion" on both dry-run and live grasp::start.
    {
        let mut cfg = cfg_base.clone();
        cfg.workspace.as_mut().expect("workspace").keepout_boxes.push(armd::model::KeepoutBox {
            name: "desk_guard".into(),
            min_m: [0.27, -0.03, 0.05],
            max_m: [0.33, 0.03, 0.09],
        });
        let sup = init_sup(cfg, setup.clone(), q0).await;
        let ad_body = json!({
            "label": "cup",
            "box_norm": [0.45, 0.45, 0.55, 0.55],
            "dry_run": true,
            "strategy": "adaptive",
            "evidence": {"payload_kg": 4.0}
        });
        let ad_dry = grasp::dry_run_task(&sup, &NoSource, &ad_body).await.fields();
        assert_eq!((&ad_dry["reachable"], &ad_dry["code"], &ad_dry["failing_phase"]), (&json!(false), &json!("WORKSPACE_VIOLATION"), &json!("insertion")), "{ad_dry:?}");
        assert_eq!((&ad_dry["best_refusal"]["phase"], &ad_dry["best_refusal"]["code"]), (&json!("insertion"), &json!("WORKSPACE_VIOLATION")), "{ad_dry:?}");

        let live_ad_body = json!({
            "label": "cup",
            "box_norm": [0.45, 0.45, 0.55, 0.55],
            "strategy": "adaptive",
            "evidence": {"payload_kg": 4.0}
        });
        let err = grasp::start(&sup, sup.capture_admission_stamp(), Arc::new(NoSource), &live_ad_body)
            .await
            .expect_err("adaptive grasp::start must refuse insertion keep-out");
        assert_eq!(err.code.as_deref(), Some("WORKSPACE_VIOLATION"), "{err:?}");
        let details = err.details.as_deref().expect("detailed refusal fields");
        assert_eq!((&details["failing_phase"], &details["best_refusal"]["phase"]), (&json!("insertion"), &json!("insertion")), "{details:?}");
    }

    // (b) Live insertion keep-out execution (both legacy and adaptive -top): keep-out box sits off
    // the initial tap ray (y in [0.025, 0.065], z in [0.04, 0.09]) so admission passes; visual
    // servoing centres over the live object at y = +0.040, live jaw gate PASSES, and live descend
    // (Orchestrator::descend -> insert) refuses WORKSPACE_VIOLATION in phase "descend" before close.
    let cam_model = CamModel::resolved(&cfg_base.arm_model, &setup, &cfg_base.camera_mount, &armd::camera_orientation::CamView::sensor());
    let start_pose = cfg_base.arm_model.fk(&q0);
    let nominal_tap_box = R1Camera::new(
        Arc::new(ArmSupervisor::new(cfg_base.clone())),
        cam_model,
        R1CamCfg::box_obj([0.30, 0.0], [0.015, 0.015], 0.04),
    )
    .build_frame(&start_pose, false)
    .detections
    .pop()
    .unwrap()
    .box_norm;

    for (tag, is_adaptive) in [("legacy", false), ("adaptive-top", true)] {
        let mut cfg = cfg_base.clone();
        cfg.workspace.as_mut().expect("workspace").keepout_boxes.push(armd::model::KeepoutBox {
            name: "live_insertion_guard".into(),
            min_m: [0.27, 0.035, 0.04],
            max_m: [0.33, 0.075, 0.09],
        });
        let cam = R1CamCfg::box_obj([0.30, 0.042], [0.015, 0.015], 0.04);
        let run = run_r1_sim(
            cfg,
            setup.clone(),
            q0,
            cam,
            false,
            false,
            true,
            |body, _, _| {
                body["box_norm"] = json!(nominal_tap_box);
                if is_adaptive {
                    body["strategy"] = json!("adaptive");
                    body["evidence"] = json!({"payload_kg": 4.0});
                }
            },
            None,
            None,
        )
        .await;
        assert_eq!(run.fault_count, 0, "{tag} faults");
        assert!(
            run.phases.iter().any(|p| p == "descend"),
            "{tag}: live gate must pass and enter descend before keep-out refusal: {:?}",
            run.phases
        );
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref(), run.status.phase.as_deref()),
            ("failed", Some("WORKSPACE_VIOLATION"), Some("descend")),
            "{tag}: live insertion must fail WORKSPACE_VIOLATION in phase descend: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "close"), "{tag}: must not close after keep-out: {:?}", run.phases);
    }
}
