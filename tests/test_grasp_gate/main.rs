//! Live frame-bound jaw gate integration tests (W1-GRASP):
//! - R3 / R4 failure mode regressions (stale depth width, recentre horizontal correction &
//!   early projection failure, settled axis mismatch, tangential miss, asymmetric −5..+45 mm,
//!   aligned_to_angle, plain YOLO default [mask, depth]).
//! - Scalar vs geometry decoupling (wide scalar + narrow box passes; narrow scalar + wide box refuses).
//! - J7 66.469 mm pre-open floor from live geometric `JawFit.min_opening_m`.
//! - Unknown lens centre (`unverified:no_lens_centre` + calibration hint in dry-run & tracing).
//! - v8 camera-down refusal-rate cases (30/40 mm pass incl. 40×90; 60×90 refused).
//! - `-top` sim dispatch parity across mounts, checked/deferred, and recentre (< 1e-6 rad).
#![allow(clippy::too_many_arguments)]

#[path = "../common/mod.rs"]
mod common;
#[cfg(feature = "ibvs-mask")]
mod ibvs;

use std::io;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::chain::ArmModel;
use armd::grasp::{
    self, AcquireCameraDown, BoxFuture, CamModel, DepthFrameInfo, Detection, DetectionFrame,
    DetectionSource, GraspSetup, HeightSource, MaskFocus, PreOpen, WidthSource, YawSource,
};
use armd::kinematics::{self, Pose, Vec3};
use armd::model::CameraMount;
use armd::motion::ActionStatus;
use armd::{ArmConfig, ArmSupervisor};
use serde_json::{json, Value};

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
const ARM: ArmModel = ArmModel::REBOT_DEV_ARM;
const OBJECT_J7: f32 = -1.5;
const V8_OFFSET: [f32; 3] = [-0.0731, 0.0005, 0.0660];

fn solve_look_down(config: &ArmConfig, tcp: Vec3) -> [f64; 6] {
    let r = grasp::look_down(&config.arm_model.fk(&INSPECT).r);
    solve_pose(config, Pose::new(r, tcp), INSPECT)
}

fn solve_camera_down(config: &ArmConfig, setup: &GraspSetup, lens: Vec3) -> [f64; 6] {
    let cam = CamModel::resolved(&config.arm_model, setup, &config.camera_mount, &armd::camera_orientation::CamView::sensor());
    let az = lens[1].atan2(lens[0]);
    let r0 = kinematics::mat_mul(
        &kinematics::axis_r(&[0.0, 0.0, 1.0], az),
        &grasp::look_down(&config.arm_model.fk(&INSPECT).r),
    );
    let r = grasp::camera_down(&r0, &cam.rec);
    let off = kinematics::mat_vec(&r, &cam.offset);
    let mut seed = INSPECT;
    seed[0] = az;
    solve_pose(config, Pose::new(r, kinematics::sub(&lens, &off)), seed)
}

fn solve_pose(config: &ArmConfig, goal: Pose, mut q: [f64; 6]) -> [f64; 6] {
    let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
    let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
    for _ in 0..200 {
        let sol = config.arm_model.solve_dls(&goal, &q, &lo, &hi, kinematics::PAR.w);
        q = sol.q;
        if sol.ok {
            return q;
        }
    }
    panic!("pose {:?} unreachable", goal.p);
}

#[derive(Clone)]
struct GateCamCfg {
    object_xy: [f64; 2],
    half_xy: [f64; 2],
    height_m: f64,
    box_shift_xy: [f64; 2],
    visible: bool,
    width_px: Option<f64>,
    angle: Option<(f64, f64)>,
    depth_angle: Option<(f64, f64)>,
    depth_width_px: Option<f64>,
    contour_world: Option<Vec<[f64; 2]>>,
    box_override_norm: Option<[f64; 4]>,
    depth_enabled: bool,
    depth_start_only_width_px: Option<f64>,
    size_jitter_frac: f64,
}

impl GateCamCfg {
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
            depth_width_px: None,
            contour_world: None,
            box_override_norm: None,
            depth_enabled: false,
            depth_start_only_width_px: None,
            size_jitter_frac: 0.0,
        }
    }
}

type FrameHook = Arc<dyn Fn(u64, &Pose, &mut GateCamCfg) + Send + Sync>;

struct GateCamera {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    cfg: Mutex<GateCamCfg>,
    frame: AtomicU64,
    per_request: bool,
    depth_available: bool,
    on_frame: Option<FrameHook>,
}

impl GateCamera {
    fn new(sup: Arc<ArmSupervisor>, cam: CamModel, cfg: GateCamCfg) -> Self {
        Self {
            sup,
            cam,
            cfg: Mutex::new(cfg),
            frame: AtomicU64::new(0),
            per_request: false,
            depth_available: false,
            on_frame: None,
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
        let jitter = if c.size_jitter_frac > 0.0 {
            match fid % 3 {
                0 => 1.0 - c.size_jitter_frac,
                1 => 1.0,
                _ => 1.0 + c.size_jitter_frac,
            }
        } else {
            1.0
        };
        let hx = c.half_xy[0] * jitter;
        let hy = c.half_xy[1] * jitter;

        let mut detections = Vec::new();
        let mut depth_info = None;

        if c.visible {
            let box_norm = if let Some(b) = c.box_override_norm {
                Some(b)
            } else if let Some(ref poly) = c.contour_world {
                let mut b = [1.0f64, 1.0, 0.0, 0.0];
                let mut ok = true;
                for z in [0.0, c.height_m] {
                    for p in poly {
                        if let Some(px) = self.cam.project(pose, &[p[0] + c.box_shift_xy[0], p[1] + c.box_shift_xy[1], z]) {
                            let n = self.cam.to_norm(px);
                            b = [b[0].min(n[0]), b[1].min(n[1]), b[2].max(n[0]), b[3].max(n[1])];
                        } else {
                            ok = false;
                        }
                    }
                }
                ok.then_some([b[0].clamp(0.0, 1.0), b[1].clamp(0.0, 1.0), b[2].clamp(0.0, 1.0), b[3].clamp(0.0, 1.0)])
            } else {
                let mut b = [1.0f64, 1.0, 0.0, 0.0];
                let mut ok = true;
                for sx in [-1.0, 1.0] {
                    for sy in [-1.0, 1.0] {
                        for z in [0.0, c.height_m] {
                            if let Some(px) = self.cam.project(pose, &[cx + sx * hx, cy + sy * hy, z]) {
                                let n = self.cam.to_norm(px);
                                b = [b[0].min(n[0]), b[1].min(n[1]), b[2].max(n[0]), b[3].max(n[1])];
                            } else {
                                ok = false;
                            }
                        }
                    }
                }
                let [w, h] = self.cam.size;
                let vis_w = (b[2].min(1.0) - b[0].max(0.0)) * w;
                let vis_h = (b[3].min(1.0) - b[1].max(0.0)) * h;
                (ok && vis_w >= 4.0 && vis_h >= 4.0).then_some([
                    b[0].clamp(0.0, 1.0),
                    b[1].clamp(0.0, 1.0),
                    b[2].clamp(0.0, 1.0),
                    b[3].clamp(0.0, 1.0),
                ])
            };

            if let Some(box_norm) = box_norm {
                let contour_norm = c.contour_world.as_ref().map(|poly| {
                    let pts = poly
                        .iter()
                        .filter_map(|p| {
                            self.cam
                                .project(pose, &[p[0] + c.box_shift_xy[0], p[1] + c.box_shift_xy[1], c.height_m / 2.0])
                                .map(|px| self.cam.to_norm(px))
                        })
                        .collect::<Vec<_>>();
                    Ok(pts)
                });
                let (mut disp_fg, mut disp_bg, mut depth_conf, mut depth_width_px) =
                    (None, None, None, c.depth_width_px);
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
                    // Start frame (higher z) has table samples; if depth_start_only_width_px is set,
                    // overhead frame omits table samples so depth_overhead falls back to cached start frame.
                    let provide_table = c.depth_start_only_width_px.is_none() || pose.p[2] > 0.20;
                    if provide_table {
                        for u in [40.0, 200.0, 320.0, 440.0, 600.0] {
                            for v in [30.0, 120.0, 240.0, 330.0] {
                                if let Some(zt) = self.cam.table_optical_depth(pose, [u, v], 0.0) {
                                    samples.push([u, v, 1.0 / zt]);
                                }
                            }
                        }
                    }
                    depth_info = Some(DepthFrameInfo {
                        metric_model: true,
                        table_samples: samples,
                    });
                    if z_top > 0.06 && z_bg > z_top {
                        disp_fg = Some(1.0 / z_top);
                        disp_bg = Some(1.0 / z_bg);
                        depth_conf = Some(0.95);
                        if let Some(w_start) = c.depth_start_only_width_px {
                            if pose.p[2] > 0.20 {
                                depth_width_px = Some(w_start);
                            }
                        }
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
                    depth_width_px,
                    contour_norm,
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

impl DetectionSource for GateCamera {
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
            Ok(Some(self.build_frame(&pose, with_depth)))
        })
    }
}

struct SimRun {
    status: ActionStatus,
    phases: Vec<String>,
    motion_q: Vec<[f32; 7]>,
    fault_count: usize,
    pre_descend_j7: Option<f32>,
}

fn spawn_ticker(
    sup: Arc<ArmSupervisor>,
    stop: Arc<AtomicBool>,
) -> (
    tokio::task::JoinHandle<()>,
    Arc<Mutex<Vec<[f32; 7]>>>,
    Arc<AtomicUsize>,
    Arc<Mutex<Option<f32>>>,
) {
    let motion_log: Arc<Mutex<Vec<[f32; 7]>>> = Arc::new(Mutex::new(Vec::new()));
    let fault_count = Arc::new(AtomicUsize::new(0));
    let pre_descend_j7: Arc<Mutex<Option<f32>>> = Arc::new(Mutex::new(None));
    let (tlog, tfault, tj7) = (motion_log.clone(), fault_count.clone(), pre_descend_j7.clone());
    let handle = tokio::spawn(async move {
        let mut last_q: Option<[f32; 7]> = None;
        while !stop.load(Ordering::Relaxed) {
            sup.tick(0.02).await;
            let mut inner = sup.inner().write().await;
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
            if let Some(act) = &inner.last_action {
                if act.phase.as_deref() == Some("descend") {
                    let mut g = tj7.lock().unwrap();
                    if g.is_none() {
                        *g = inner.commanded_positions.get(6).copied();
                    }
                }
            }
            let q: [f32; 7] = std::array::from_fn(|i| inner.commanded_positions[i]);
            if last_q.is_none_or(|p| (0..7).any(|i| (p[i] - q[i]).abs() > 1e-7)) {
                tlog.lock().unwrap().push(q);
                last_q = Some(q);
            }
            drop(inner);
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    });
    (handle, motion_log, fault_count, pre_descend_j7)
}

async fn run_gate_sim(
    cfg: ArmConfig,
    mut setup: GraspSetup,
    q0: [f64; 6],
    cam_cfg: GateCamCfg,
    per_request: bool,
    depth_available: bool,
    calibrate_grip_for_look_down: bool,
    req_patch: impl FnOnce(&mut Value, &CamModel, &Pose),
    on_phase: Option<Arc<dyn Fn(&str, &GateCamera) + Send + Sync>>,
    on_frame: Option<FrameHook>,
) -> SimRun {
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let cam = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
    let start = cfg.arm_model.fk(&q0);
    let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
    let mut gcam = GateCamera::new(sup.clone(), cam.clone(), cam_cfg.clone());
    gcam.per_request = per_request;
    gcam.depth_available = depth_available;
    gcam.on_frame = on_frame;
    if calibrate_grip_for_look_down && !grasp::camera_down_mode(&setup, &cfg.camera_mount).unwrap_or(false) {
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
    let (ticker, motion_log, fault_count, pre_descend_j7) = spawn_ticker(sup.clone(), stop.clone());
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
                    if let Some(ref cb) = on_phase {
                        cb(p, &gcam);
                    }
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
    let motion_q = motion_log.lock().unwrap().clone();
    let j7 = *pre_descend_j7.lock().unwrap();
    SimRun { status, phases, motion_q, fault_count: fault_count.load(Ordering::Relaxed), pre_descend_j7: j7 }
}

fn look_down_cfg() -> (ArmConfig, GraspSetup) {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount { offset_m: Some([-0.06, 0.0, 0.0]), ..CameraMount::default() };
    let setup = GraspSetup {
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        ..GraspSetup::default()
    };
    (cfg, setup)
}

fn v8_cfg() -> (ArmConfig, GraspSetup) {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount {
        rot_deg: 0.0,
        tilt_deg: -38.0,
        offset_m: Some(V8_OFFSET),
        ..CameraMount::default()
    };
    let setup = GraspSetup {
        fx_px: 824.0,
        fy_px: 824.0,
        camera_tilt_deg: -38.0,
        acquire_camera_down: AcquireCameraDown::Auto,
        approach_height_m: 0.15,
        height_probe_m: 0.10,
        recheck_tol_px: 120.0,
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        ..GraspSetup::default()
    };
    (cfg, setup)
}

// ============================================================================
// 1. R3 B1 & R4 B: Stale narrow start-frame depth cannot authorize wide box
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r3_b1_and_r4_b_stale_narrow_depth_cannot_authorize_wide_object() {
    let (cfg, mut setup) = look_down_cfg();
    setup.height_sources = vec![HeightSource::Depth, HeightSource::Probe];
    setup.width_sources = vec![WidthSource::Depth];
    setup.align_j6 = false;
    setup.max_grasp_width_m = 0.075;
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.26]);
    // Physical object is 68 mm wide along jaw closing axis (y), while start-frame depth reports
    // a stale narrow 40 px (~12 mm) width and overhead depth falls back to the cached start frame.
    let mut cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.034], 0.04);
    cam.depth_enabled = true;
    cam.depth_start_only_width_px = Some(40.0);
    let run = run_gate_sim(cfg, setup, q0, cam, true, true, true, |_, _, _| {}, None, None).await;
    assert_eq!(run.fault_count, 0);
    assert_eq!(run.status.state, "failed", "stale narrow depth must not authorize 68 mm box: {:?}", run.status);
    assert_eq!(run.status.code.as_deref(), Some("OPENING"), "{:?}", run.status);
    assert!(!run.phases.iter().any(|p| p == "close"), "must refuse before close: {:?}", run.phases);
}

// ============================================================================
// 2. Addendum 1 §2.2: Scalar vs geometry decoupling
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn scalar_decoupling_wide_scalar_narrow_box_passes_and_narrow_scalar_wide_box_refuses() {
    let (cfg, mut setup) = look_down_cfg();
    setup.max_grasp_width_m = 0.060;
    setup.align_j6 = false;
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);

    // (a) Large scalar width (350 px -> ~88 mm) + narrow 30 mm geometry -> NOT refused
    let mut narrow_cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.015], 0.04);
    narrow_cam.width_px = Some(350.0);
    let ok = run_gate_sim(cfg.clone(), setup.clone(), q0, narrow_cam, false, false, true, |_, _, _| {}, None, None).await;
    assert_eq!(ok.fault_count, 0);
    assert_eq!((ok.status.state.as_str(), ok.status.holding), ("done", Some(true)), "{:?}", ok.status);

    // (b) Narrow scalar width (40 px -> ~10 mm) + wide 68 mm geometry -> REFUSED (TOO_WIDE)
    let mut wide_cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.034], 0.04);
    wide_cam.width_px = Some(40.0);
    let rej = run_gate_sim(cfg, setup, q0, wide_cam, false, false, true, |_, _, _| {}, None, None).await;
    assert_eq!(rej.fault_count, 0);
    assert_eq!((rej.status.state.as_str(), rej.status.code.as_deref()), ("failed", Some("TOO_WIDE")), "{:?}", rej.status);
    assert!(!rej.phases.iter().any(|p| p == "close"), "{:?}", rej.phases);
}

// ============================================================================
// 3. R3 M1 & R4 B & R4 m: Recentre horizontal correction stops on loss/exhaustion/wide
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r3_m1_recentre_horizontal_correction_stops_on_loss_and_exhaustion() {
    let (cfg, mut setup) = look_down_cfg();
    setup.recentre_height_m = 0.07;
    setup.recentre_max_iterations = 2;
    setup.lost_frames = 2;
    setup.lost_timeout_s = 0.3;
    setup.align_j6 = false;
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);

    // (a) 1 horizontal move at recentre, then target vanishes -> MUST STOP (TARGET_LOST), no descent!
    {
        let shifted = Arc::new(AtomicBool::new(false));
        let moved_once = Arc::new(AtomicBool::new(false));
        let sh = shifted.clone();
        let mo = moved_once.clone();
        let on_frame: FrameHook = Arc::new(move |_fid, pose, cc| {
            if pose.p[2] < 0.11 {
                if !sh.swap(true, Ordering::SeqCst) {
                    cc.box_shift_xy = [0.0, 0.015];
                } else if (pose.p[1] - 0.0).abs() > 0.004 && !mo.swap(true, Ordering::SeqCst) {
                    cc.visible = false;
                }
            }
        });
        let cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.015], 0.04);
        let run = run_gate_sim(cfg.clone(), setup.clone(), q0, cam, false, false, true, |_, _, _| {}, None, Some(on_frame)).await;
        assert!(moved_once.load(Ordering::SeqCst), "arm must have performed >= 1 horizontal recentre correction");
        assert_eq!(run.fault_count, 0);
        assert_eq!((run.status.state.as_str(), run.status.code.as_deref()), ("failed", Some("TARGET_LOST")), "{:?}", run.status);
        assert!(!run.phases.iter().any(|p| p == "close"), "must not descend/close after failed recentre: {:?}", run.phases);
    }

    // (b) Target keeps drifting during recentre -> exhausts recentre_max_iterations -> MUST STOP (CENTRING_FAILED)!
    {
        let on_frame: FrameHook = Arc::new(move |_fid, pose, cc| {
            if pose.p[2] < 0.11 {
                // Keep object 15 mm ahead of current TCP y so recentre always moves and never converges.
                cc.box_shift_xy = [0.0, (pose.p[1] - cc.object_xy[1]) + 0.015];
            }
        });
        let cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.015], 0.04);
        let run = run_gate_sim(cfg.clone(), setup.clone(), q0, cam, false, false, true, |_, _, _| {}, None, Some(on_frame)).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!((run.status.state.as_str(), run.status.code.as_deref()), ("failed", Some("CENTRING_FAILED")), "{:?}", run.status);
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }

    // (c) R4 B: After 1 horizontal correction, converged object is now 68 mm wide while initial depth
    // was 30 mm -> re-gate MUST refuse OPENING without trusting stale depth!
    {
        let mut s = setup.clone();
        s.recentre_max_iterations = 6;
        s.height_sources = vec![HeightSource::Depth, HeightSource::Probe];
        s.width_sources = vec![WidthSource::Depth];
        let widened = Arc::new(AtomicBool::new(false));
        let wd = widened.clone();
        let on_frame: FrameHook = Arc::new(move |_fid, pose, cc| {
            if pose.p[2] < 0.11 && !wd.swap(true, Ordering::SeqCst) {
                cc.box_shift_xy = [0.0, 0.012];
                cc.half_xy = [0.020, 0.031]; // 62 mm -> projected ~69 mm (< 75 mm cap, fails OPENING)
            }
        });
        let mut cam = GateCamCfg::box_obj([0.30, 0.0], [0.020, 0.015], 0.04);
        cam.depth_enabled = true;
        cam.depth_width_px = Some(80.0);
        let run = run_gate_sim(cfg, s, q0, cam, true, true, true, |_, _, _| {}, None, Some(on_frame)).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!((run.status.state.as_str(), run.status.code.as_deref()), ("failed", Some("OPENING")), "{:?}", run.status);
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }
}

// ============================================================================
// 4. R3 Fable M2 (settled axis), M6 (tangential miss), R4 M3 (asymmetric -5..+45)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r3_m2_m6_and_r4_m3_axis_tangential_and_asymmetric_live_refusals() {
    let (cfg, mut setup) = look_down_cfg();
    setup.align_j6 = false;
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);

    // (a) R3 Fable M2: elongated 72×28 mm box along jaw closing axis (y) with align_j6=false -> OPENING
    let cam_axis = GateCamCfg::box_obj([0.30, 0.0], [0.014, 0.036], 0.04);
    let r_axis = run_gate_sim(cfg.clone(), setup.clone(), q0, cam_axis, false, false, true, |_, _, _| {}, None, None).await;
    assert_eq!((r_axis.status.state.as_str(), r_axis.status.code.as_deref()), ("failed", Some("OPENING")), "{:?}", r_axis.status);

    // (b) R3 Fable M6: tangential offset (object shifted +35 mm along base x, perpendicular to jaw y)
    // via miscalibrated grip pixel so hull across closing axis u does not contain TCP -> TARGET_DISPLACED
    {
        let mut s_tan = setup.clone();
        let cam_model = CamModel::resolved(&cfg.arm_model, &s_tan, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
        let app = Pose::new(grasp::look_down(&cfg.arm_model.fk(&q0).r), [0.30, 0.0, 0.15]);
        let off_px = cam_model.project(&app, &[0.335, 0.0, 0.04]).unwrap();
        s_tan.grip_pixel_norm = cam_model.to_norm(off_px);
        let cam_tan = GateCamCfg::box_obj([0.30, 0.0], [0.015, 0.015], 0.04);
        let r_tan = run_gate_sim(cfg.clone(), s_tan, q0, cam_tan, false, false, false, |_, _, _| {}, None, None).await;
        assert_eq!((r_tan.status.state.as_str(), r_tan.status.code.as_deref()), ("failed", Some("TARGET_DISPLACED")), "{:?}", r_tan.status);
    }

    // (c) R4 M3: asymmetric box spanning [-5, +45] mm relative to TCP along closing axis y
    // (width = 50 mm passes symmetric check, +45 mm exceeds half_open 42.5 mm -> OPENING)
    {
        let mut s_asym = setup.clone();
        let cam_model = CamModel::resolved(&cfg.arm_model, &s_asym, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
        let app = Pose::new(grasp::look_down(&cfg.arm_model.fk(&q0).r), [0.30, 0.0, 0.15]);
        // Calibrate grip_pixel so object centred at y = +20 mm lands on grip_pixel when TCP is at y = 0:
        // object half_y = 25 mm -> relative to TCP, interval is [-5, +45] mm!
        let off_px = cam_model.project(&app, &[0.30, 0.020, 0.04]).unwrap();
        s_asym.grip_pixel_norm = cam_model.to_norm(off_px);
        let cam_asym = GateCamCfg::box_obj([0.30, 0.0], [0.020, 0.025], 0.04);
        let r_asym = run_gate_sim(cfg, s_asym, q0, cam_asym, false, false, false, |_, _, _| {}, None, None).await;
        assert_eq!((r_asym.status.state.as_str(), r_asym.status.code.as_deref()), ("failed", Some("OPENING")), "{:?}", r_asym.status);
    }
}

// ============================================================================
// 5. v8 camera-down refusal-rate table cases (30/40 mm pass incl. 40x90; 60x90 refused)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn v8_camera_down_refusal_rate_cases_30_40_pass_and_60x90_refused() {
    let (cfg, setup) = v8_cfg();
    let q0 = solve_camera_down(&cfg, &setup, [0.28, 0.0, 0.25]);

    for (w_mm, h_mm, expect_pass) in [
        (30.0, 20.0, true),
        (30.0, 90.0, true),
        (40.0, 20.0, true),
        (40.0, 90.0, true), // passes Fable gate, fails codex table-plane
        (60.0, 90.0, false),
    ] {
        let mut s = setup.clone();
        s.align_j6 = false;
        let cam = GateCamCfg::box_obj([0.28, 0.0], [0.025, (w_mm / 1000.0) / 2.0], h_mm / 1000.0);
        let run = run_gate_sim(cfg.clone(), s, q0, cam, false, false, false, |_, _, _| {}, None, None).await;
        assert_eq!(run.fault_count, 0, "{w_mm}x{h_mm} faults");
        if expect_pass {
            assert_eq!(
                (run.status.state.as_str(), run.status.holding),
                ("done", Some(true)),
                "v8 {w_mm}x{h_mm} mm must pass: {:?}",
                run.status
            );
        } else {
            assert_eq!(
                (run.status.state.as_str(), run.status.code.as_deref()),
                ("failed", Some("OPENING")),
                "v8 {w_mm}x{h_mm} mm must be refused OPENING: {:?}",
                run.status
            );
            assert!(!run.phases.iter().any(|p| p == "close"), "must refuse before close");
        }
    }
}

// ============================================================================
// 6. Commit 3: Unknown lens centre -> 1.6.1 behaviour + unverified:no_lens_centre
// ============================================================================

#[derive(Clone)]
struct SharedBuf(Arc<Mutex<Vec<u8>>>);

impl io::Write for SharedBuf {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

struct NoSource;
impl DetectionSource for NoSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(false) }) }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> { Box::pin(async { Ok(None) }) }
}

#[tokio::test(flavor = "current_thread")]
async fn unknown_lens_centre_keeps_161_behaviour_and_labels_unverified_in_dry_run_and_tracing() {
    let mut cfg = ArmConfig::rebot_dm();
    assert!(cfg.camera_mount.offset_m.is_none(), "kit default ships offset_m = None");
    let mut setup = GraspSetup {
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        inner.commanded_positions = q7.clone();
        inner.measured_positions = q7.clone();
        inner.target_positions = q7;
        inner.set_grasp_setup(setup.clone());
    }

    // Dry-run legacy and adaptive (-top): jaw.evidence == "unverified:no_lens_centre" + hint
    let leg_req = json!({"label": "cup", "box_norm": [0.40, 0.40, 0.60, 0.60], "dry_run": true});
    let leg_dry = grasp::dry_run_task(&sup, &NoSource, &leg_req).await.fields();
    assert_eq!(leg_dry["reachable"], json!(true), "{leg_dry:?}");
    assert_eq!(leg_dry["jaw"]["evidence"], json!("unverified:no_lens_centre"), "{leg_dry:?}");
    assert!(
        leg_dry["jaw"]["hint"].as_str().is_some_and(|h| h.contains("offset_m") || h.contains("calibrate")),
        "expected mount calibration hint in dry-run jaw: {:?}",
        leg_dry["jaw"]
    );
    let ad_req = json!({"label": "cup", "box_norm": [0.40, 0.40, 0.60, 0.60], "dry_run": true, "strategy": "adaptive"});
    let ad_dry = grasp::dry_run_task(&sup, &NoSource, &ad_req).await.fields();
    assert_eq!(ad_dry["reachable"], json!(true), "{ad_dry:?}");
    assert_eq!(ad_dry["legacy"]["jaw"]["evidence"], json!("unverified:no_lens_centre"), "{ad_dry:?}");

    // Calibrated mount + calibrated gripper opening: jaw.hint MUST be omitted (keeps ws_replay and calibrated dry-run unchanged)
    cfg.camera_mount.offset_m = Some([-0.06, 0.0, 0.0]);
    if let Some(ref mut p) = cfg.gripper_policy {
        p.jaw_opening = Some(armd::model::JawOpening {
            points: armd::model::JawOpening::SIM_DEFAULT_POINTS.to_vec(),
            calibrated: true,
        });
    }
    let sup_cal = Arc::new(ArmSupervisor::new(cfg.clone()));
    {
        let mut inner = sup_cal.inner().write().await;
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        inner.commanded_positions = vec![q0[0] as f32, q0[1] as f32, q0[2] as f32, q0[3] as f32, q0[4] as f32, q0[5] as f32, 0.0];
        inner.measured_positions = inner.commanded_positions.clone();
        inner.target_positions = inner.commanded_positions.clone();
        inner.set_grasp_setup(setup.clone());
    }
    let cal_dry = grasp::dry_run_task(&sup_cal, &NoSource, &leg_req).await.fields();
    assert!(cal_dry["jaw"].get("hint").is_none(), "calibrated dry-run must omit jaw.hint: {cal_dry:?}");

    // Live run with offset_m = None on a wide 68 mm box-only target: no width refusal, tracing warns!
    let buf = Arc::new(Mutex::new(Vec::<u8>::new()));
    let writer_buf = buf.clone();
    let sub = tracing_subscriber::fmt()
        .with_ansi(false)
        .with_max_level(tracing::Level::INFO)
        .with_writer(move || SharedBuf(writer_buf.clone()))
        .finish();
    let _guard = tracing::subscriber::set_default(sub);

    cfg.camera_mount.offset_m = None;
    setup.max_grasp_width_m = 0.075;
    let cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.034], 0.04);
    let run = run_gate_sim(cfg, setup, q0, cam, false, false, true, |_, _, _| {}, None, None).await;
    assert_eq!(run.fault_count, 0);
    assert_eq!((run.status.state.as_str(), run.status.holding), ("done", Some(true)), "{:?}", run.status);
    let logs = String::from_utf8_lossy(&buf.lock().unwrap()).to_string();
    assert!(
        logs.contains("unverified:no_lens_centre"),
        "expected tracing warning with unverified:no_lens_centre, got:\n{logs}"
    );
}

// ============================================================================
// 7. Addendum 1 §2.1: Explicit 40 mm object reproducing J7 66.469 mm floor
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn j7_pre_open_66_469_mm_floor_from_live_geometric_fit_not_scalar_min() {
    let (mut cfg, mut setup) = look_down_cfg();
    // Centred lens at [0, 0, 0] with start pose z = 0.2669 m over [0.30, 0.0] gives
    // hard_error_m = 0.03*0.30 + 3*0.2469/600 = 0.0102345 m -> for a 40 mm object:
    // fit.min_opening_m = 2 * (0.020 + 0.0102345 + 0.003) = 0.066469 m!
    cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
    setup.pre_open = PreOpen::On;
    setup.pre_open_margin_m = 0.005; // narrow margin so live fit.min_opening_m dominates
    setup.align_j6 = false;
    setup.height_probe_m = 0.10;
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.2669]);
    let mut cam = GateCamCfg::box_obj([0.30, 0.0], [0.020, 0.020], 0.0);
    // Scalar width_px = 110 px (~27.5 mm) so base's scalar_min would only be ~54 mm while
    // start-frame tap box is wide enough to defer admission (adm_min = 0).
    cam.width_px = Some(110.0);
    let run = run_gate_sim(
        cfg,
        setup,
        q0,
        cam,
        false,
        false,
        true,
        |body, _, _| {
            // Wide start box defers admission (adm_min = None), while live camera sees real 40 mm box.
            body["box_norm"] = json!([0.35, 0.25, 0.65, 0.75]);
        },
        None,
        None,
    )
    .await;
    assert_eq!(run.fault_count, 0);
    assert_eq!((run.status.state.as_str(), run.status.holding), ("done", Some(true)), "{:?}", run.status);
    assert_eq!(run.status.pre_open.as_deref(), Some("done"), "{:?}", run.status);
    let pre_w = f64::from(run.status.pre_open_m.expect("pre_open_m recorded"));
    assert!(
        (pre_w - 0.066469).abs() < 0.001,
        "pre_open_m {pre_w:.6} m must match live geometric 66.469 mm floor (not scalar_min ~54 mm)"
    );
    let j7 = run.pre_descend_j7.expect("J7 captured at descend start");
    let expected_j7 = -5.7 * (pre_w as f32 / 0.085);
    assert!((j7 - expected_j7).abs() < 0.2, "J7 {j7} vs expected {expected_j7}");
}

// ============================================================================
// 8. R4 m: aligned_to_angle stays mask-only (turned:depth -> skipped:not_aligned)
//    and recentre early projection failure does not overreport iterations
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r4_m_aligned_to_angle_and_recentre_early_projection_failure() {
    // (a) aligned_to_angle: yaw_sources = [depth], mask also reports confident angle -> align is
    // turned:depth / kept:depth, pre_open must skip with skipped:not_aligned (mask-only rule).
    {
        let (cfg, mut setup) = look_down_cfg();
        setup.pre_open = PreOpen::On;
        setup.yaw_sources = vec![YawSource::Depth];
        setup.height_sources = vec![HeightSource::Probe];
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let mut cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.015], 0.04);
        cam.width_px = Some(120.0);
        cam.angle = Some((25.0, 0.9));
        cam.depth_angle = Some((0.0, 0.9));
        let run = run_gate_sim(cfg, setup, q0, cam, false, false, true, |_, _, _| {}, None, None).await;
        assert_eq!(run.status.state, "done", "{:?}", run.status);
        assert!(
            matches!(run.status.align.as_deref(), Some("turned:depth" | "kept:depth")),
            "expected depth align: {:?}",
            run.status.align
        );
        assert_eq!(run.status.pre_open.as_deref(), Some("skipped:not_aligned"), "{:?}", run.status);
    }

    // (b) recentre early projection failure (0 horizontal moves) must NOT report recentre_max_iterations.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount = CameraMount { tilt_deg: -25.0, offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
        let mut setup = GraspSetup {
            camera_tilt_deg: -25.0,
            acquire_camera_down: AcquireCameraDown::Off,
            fx_px: 80.0,
            fy_px: 80.0,
            acquire_dist_px: 400.0,
            match_dist_px: 400.0,
            settle_delay_s: 0.01,
            approach_speed_mps: 0.14,
            descend_speed_mps: 0.12,
            post_lift_settle_ms: 20,
            height_probe_m: 0.0,
            recentre_height_m: 0.07,
            recentre_max_iterations: 4,
            align_j6: false,
            height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
            height_sources: vec![HeightSource::Prior],
            ..GraspSetup::default()
        };
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let cam_model = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
        let app = Pose::new(grasp::look_down(&cfg.arm_model.fk(&q0).r), [0.30, 0.0, 0.15]);
        let gpx = cam_model.project(&app, &[0.30, 0.0, 0.04]).expect("visible at approach");
        setup.grip_pixel_norm = cam_model.to_norm(gpx);

        let mid = Pose::new(grasp::look_down(&cfg.arm_model.fk(&q0).r), [0.30, 0.0, 0.07]);
        let bad_box = if cam_model.plane_point(&mid, cam_model.to_px([0.5, 0.99]), 0.04).is_none() {
            [0.45, 0.985, 0.55, 0.995]
        } else {
            assert!(
                cam_model.plane_point(&mid, cam_model.to_px([0.5, 0.01]), 0.04).is_none(),
                "expected extreme vertical edge ray to miss plane at recentre pose"
            );
            [0.45, 0.005, 0.55, 0.015]
        };

        let on_frame: FrameHook = Arc::new(move |_fid, pose, cc| {
            if pose.p[2] < 0.11 {
                cc.box_override_norm = Some(bad_box);
            }
        });
        let cam = GateCamCfg::box_obj([0.30, 0.0], [0.015, 0.015], 0.04);
        let run = run_gate_sim(cfg, setup, q0, cam, false, false, false, |_, _, _| {}, None, Some(on_frame)).await;
        assert_eq!(run.status.state, "done", "0-move projection failure keeps pre-recentre pass: {:?}", run.status);
        assert_eq!(
            run.status.recentre.as_deref(),
            Some("unconverged"),
            "expected early projection CENTRING_FAILED -> unconverged: {:?}",
            run.status
        );
        assert_eq!(
            run.status.recentre_iterations,
            Some(0),
            "must report 0 horizontal moves (not recentre_max_iterations=4) on 0-move projection failure: {:?}",
            run.status
        );
    }
}

// ============================================================================
// 9. R4 M1 plain YOLO [mask, depth], noisy probe_up ratio bounds, and R4 M2 oblique view
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r4_m1_plain_yolo_noisy_probe_ratio_bounds_and_r4_m2_oblique() {
    // (a) R4 M1: plain YOLO with default width_sources=[mask, depth], no scalar width reported ->
    // 34 mm box passes live gate cleanly.
    {
        let (cfg, mut setup) = look_down_cfg();
        setup.width_sources = vec![WidthSource::Mask, WidthSource::Depth];
        setup.align_j6 = false;
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let cam = GateCamCfg::box_obj([0.30, 0.0], [0.025, 0.017], 0.04);
        let run = run_gate_sim(cfg, setup, q0, cam, false, false, true, |_, _, _| {}, None, None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!((run.status.state.as_str(), run.status.holding), ("done", Some(true)), "{:?}", run.status);
        assert!(run.status.grasp_width_m.is_none());
    }

    // (b) Noisy probe_up (4% box jitter rejects scale_height with scale_noise) on v8 40x50 mm:
    // probe_ratio span + probe_high view let the live gate pass without falling back to refusal.
    {
        let (cfg, mut setup) = v8_cfg();
        setup.align_j6 = false;
        let q0 = solve_camera_down(&cfg, &setup, [0.28, 0.0, 0.25]);
        let mut cam = GateCamCfg::box_obj([0.28, 0.0], [0.025, 0.020], 0.05);
        cam.size_jitter_frac = 0.04;
        let run = run_gate_sim(cfg, setup, q0, cam, false, false, false, |_, _, _| {}, None, None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!((run.status.state.as_str(), run.status.holding), ("done", Some(true)), "{:?}", run.status);
        assert_eq!(run.status.height_source.as_deref(), Some("setup"), "{:?}", run.status);
        assert!(
            run.status.height_reason.as_deref().is_some_and(|r| r.starts_with("scale_noise:")),
            "expected scale_noise fallback using probe_ratio span: {:?}",
            run.status.height_reason
        );
    }

    // (c) R4 M2: oblique look-down view (-15 deg tilt, camera_down off) passes narrow 32 mm box
    // and refuses wide 68 mm box.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount = CameraMount { tilt_deg: -15.0, offset_m: Some([-0.06, 0.0, 0.0]), ..CameraMount::default() };
        let setup = GraspSetup {
            camera_tilt_deg: -15.0,
            acquire_camera_down: AcquireCameraDown::Off,
            height_probe_m: 0.0,
            height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
            height_sources: vec![HeightSource::Prior],
            align_j6: false,
            settle_delay_s: 0.01,
            approach_speed_mps: 0.14,
            descend_speed_mps: 0.12,
            post_lift_settle_ms: 20,
            ..GraspSetup::default()
        };
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let narrow = GateCamCfg::box_obj([0.30, 0.0], [0.020, 0.016], 0.04);
        let ok = run_gate_sim(cfg.clone(), setup.clone(), q0, narrow, false, false, true, |_, _, _| {}, None, None).await;
        assert_eq!((ok.status.state.as_str(), ok.status.holding), ("done", Some(true)), "{:?}", ok.status);

        let wide = GateCamCfg::box_obj([0.30, 0.0], [0.020, 0.031], 0.04);
        let rej = run_gate_sim(cfg, setup, q0, wide, false, false, true, |_, _, _| {}, None, None).await;
        assert_eq!((rej.status.state.as_str(), rej.status.code.as_deref()), ("failed", Some("OPENING")), "{:?}", rej.status);
    }
}

// ============================================================================
// 10. -top sim dispatch parity across look-down+recentre and v8 camera-down (< 1e-6 rad)
// ============================================================================

async fn assert_top_parity(
    label: &str,
    cfg: ArmConfig,
    setup: GraspSetup,
    q0: [f64; 6],
    cam_cfg: GateCamCfg,
    calibrate_look_down: bool,
    leg_patch: impl Fn(&mut Value, &CamModel, &Pose),
    ad_patch: impl Fn(&mut Value, &CamModel, &Pose),
    make_hook: impl Fn() -> Option<FrameHook>,
) {
    // Verify adaptive dry-run actually selects the `-top` route
    {
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        let cam = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
        let start = cfg.arm_model.fk(&q0);
        let gcam = GateCamera::new(sup.clone(), cam.clone(), cam_cfg.clone());
        let mut s = setup.clone();
        if calibrate_look_down && !grasp::camera_down_mode(&s, &cfg.camera_mount).unwrap_or(false) {
            let app = Pose::new(
                grasp::look_down(&start.r),
                [cam_cfg.object_xy[0], cam_cfg.object_xy[1], s.table_z_m + s.approach_height_m],
            );
            let det = gcam.build_frame(&app, false).detections.pop().unwrap();
            s.grip_pixel_norm = grasp::box_centre(&det.box_norm);
        }
        let start_det = gcam.build_frame(&start, false).detections.pop().unwrap();
        let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            armd::SupervisorInner::enable_torque(admitted).unwrap();
            inner.commanded_positions = q7.clone();
            inner.measured_positions = q7.clone();
            inner.target_positions = q7;
            inner.set_grasp_setup(s);
        }
        let mut body = json!({"label": "cup", "box_norm": start_det.box_norm, "frame_id": 1, "dry_run": true});
        ad_patch(&mut body, &cam, &start);
        let dry = grasp::dry_run_task(&sup, &NoSource, &body).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{label}: {dry:?}");
        assert!(
            dry["selected_candidate"]["id"].as_str().is_some_and(|id| id.ends_with("-top")),
            "{label}: expected -top route, got {:?}",
            dry["selected_candidate"]
        );
    }

    let leg = run_gate_sim(
        cfg.clone(), setup.clone(), q0, cam_cfg.clone(), false, false, calibrate_look_down,
        &leg_patch, None, make_hook(),
    ).await;
    let ad = run_gate_sim(
        cfg, setup, q0, cam_cfg, false, false, calibrate_look_down,
        &ad_patch, None, make_hook(),
    ).await;

    assert_eq!((leg.status.state.as_str(), leg.status.holding), ("done", Some(true)), "{label} leg: {:?}", leg.status);
    assert_eq!((ad.status.state.as_str(), ad.status.holding), ("done", Some(true)), "{label} ad: {:?}", ad.status);
    assert_eq!(leg.fault_count, 0, "{label} leg faults");
    assert_eq!(ad.fault_count, 0, "{label} ad faults");
    assert_eq!(leg.status.recentre, ad.status.recentre, "{label}: recentre status");
    assert_eq!(leg.status.recentre_iterations, ad.status.recentre_iterations, "{label}: recentre_iterations");
    assert_eq!(leg.status.pre_open_m, ad.status.pre_open_m, "{label}: pre_open_m");
    let mut leg_keys: Vec<&String> = leg.status.phase_ms.keys().collect();
    let mut ad_keys: Vec<&String> = ad.status.phase_ms.keys().collect();
    leg_keys.sort();
    ad_keys.sort();
    assert_eq!(leg_keys, ad_keys, "{label}: phase_ms keys must match");
    assert_eq!(leg.motion_q.len(), ad.motion_q.len(), "{label}: motion tick count");
    let max_diff = leg
        .motion_q
        .iter()
        .zip(&ad.motion_q)
        .flat_map(|(a, b)| (0..7).map(move |i| (a[i] - b[i]).abs()))
        .fold(0.0f32, f32::max);
    assert!(max_diff < 1e-6, "{label}: joint trajectory diverged by {max_diff} rad (> 1e-6 rad)");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn top_down_sim_dispatch_parity_across_mounts_recentre_and_deferred() {
    // (1) Look-down with mid-height recentre + horizontal correction + post-recentre re-gate
    {
        let (cfg, mut setup) = look_down_cfg();
        setup.recentre_height_m = 0.08;
        setup.recentre_max_iterations = 6;
        setup.align_j6 = false;
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let cam = GateCamCfg::box_obj([0.30, 0.0], [0.020, 0.015], 0.04);
        assert_top_parity(
            "look-down-recentre",
            cfg,
            setup,
            q0,
            cam,
            true,
            |_b, _c, _s| {},
            |b, _c, _s| {
                b["strategy"] = json!("adaptive");
                b["evidence"] = json!({"payload_kg": 4.0});
            },
            || {
                let shifted = Arc::new(AtomicBool::new(false));
                Some(Arc::new(move |_fid, pose, cc| {
                    if pose.p[2] < 0.11 && !shifted.swap(true, Ordering::SeqCst) {
                        cc.box_shift_xy = [0.0, 0.010];
                    }
                }))
            },
        )
        .await;
    }

    // (2) v8 camera-down deferred box-only forced -top (wide start box defers admission; live 36 mm box passes)
    {
        let (cfg, mut setup) = v8_cfg();
        setup.align_j6 = false;
        let q0 = solve_camera_down(&cfg, &setup, [0.28, 0.0, 0.25]);
        let cam = GateCamCfg::box_obj([0.28, 0.0], [0.020, 0.018], 0.04);
        assert_top_parity(
            "v8-deferred-box-only",
            cfg,
            setup,
            q0,
            cam,
            false,
            |b, _c, _s| {
                b["box_norm"] = json!([0.30, 0.20, 0.70, 0.80]);
            },
            |b, _c, _s| {
                b["strategy"] = json!("adaptive");
                b["box_norm"] = json!([0.30, 0.20, 0.70, 0.80]);
            },
            || None,
        )
        .await;
    }
}

// ============================================================================
// 11. Live banana contour asymmetric refusal & keep-out violation phase/code
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn live_banana_contour_asymmetric_refusal_and_keepout_code_phase() {
    // (a) Live curved banana contour whose cross-section through TCP is asymmetrically shifted -> OPENING
    {
        let (cfg, mut setup) = look_down_cfg();
        setup.fx_px = 450.0;
        setup.fy_px = 450.0;
        setup.align_j6 = false;
        setup.height_probe_m = 0.0;
        setup.height_priors = [("cup".to_string(), 0.035)].into_iter().collect();
        setup.height_sources = vec![HeightSource::Prior];
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let rc = 0.12;
        let half_ang = 25f64.to_radians();
        let w = 0.034;
        let mut banana = Vec::new();
        for k in 0..=16 {
            let a = -half_ang + 2.0 * half_ang * k as f64 / 16.0;
            banana.push([0.30 + (rc + w / 2.0) * a.sin(), -0.095 + (rc + w / 2.0) * a.cos()]);
        }
        for k in (0..=16).rev() {
            let a = -half_ang + 2.0 * half_ang * k as f64 / 16.0;
            banana.push([0.30 + (rc - w / 2.0) * a.sin(), -0.095 + (rc - w / 2.0) * a.cos()]);
        }
        let mut cam = GateCamCfg::box_obj([0.30, 0.0], [0.05, 0.02], 0.035);
        cam.contour_world = Some(banana);
        // Aim TCP at [0.30, 0.0] while banana waist sits at y in [+0.008, +0.042] -> reserve_pos < 0 -> OPENING
        let cam_model = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
        let app = Pose::new(grasp::look_down(&cfg.arm_model.fk(&q0).r), [0.30, 0.0, 0.15]);
        let gcam_tmp = GateCamera::new(Arc::new(ArmSupervisor::new(cfg.clone())), cam_model.clone(), cam.clone());
        let app_det = gcam_tmp.build_frame(&app, false).detections.pop().unwrap();
        setup.grip_pixel_norm = grasp::box_centre(&app_det.box_norm);
        let run = run_gate_sim(cfg, setup, q0, cam, false, false, false, |_, _, _| {}, None, None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!((run.status.state.as_str(), run.status.code.as_deref()), ("failed", Some("OPENING")), "{:?}", run.status);
        assert!(!run.phases.iter().any(|p| p == "close"), "{:?}", run.phases);
    }

    // (b) Keep-out box on the descent path preserves refusal code WORKSPACE_VIOLATION and phase "insertion".
    {
        let (mut cfg, mut setup) = look_down_cfg();
        setup.align_j6 = false;
        setup.height_probe_m = 0.0;
        setup.height_priors = [("cup".to_string(), 0.04)].into_iter().collect();
        setup.height_sources = vec![HeightSource::Prior];
        let ws = cfg.workspace.as_mut().expect("workspace");
        ws.keepout_boxes.push(armd::model::KeepoutBox {
            name: "desk_guard".into(),
            min_m: [0.27, -0.03, 0.05],
            max_m: [0.33, 0.03, 0.09],
        });
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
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
        let body = json!({"label": "cup", "box_norm": [0.45, 0.45, 0.55, 0.55], "dry_run": true});
        let dry = grasp::dry_run_task(&sup, &NoSource, &body).await.fields();
        assert_eq!(dry["reachable"], json!(false), "{dry:?}");
        assert_eq!(dry["code"], json!("WORKSPACE_VIOLATION"), "{dry:?}");
        let ad = grasp::dry_run_task(
            &sup,
            &NoSource,
            &json!({"label": "cup", "box_norm": [0.45, 0.45, 0.55, 0.55], "dry_run": true, "strategy": "adaptive"}),
        )
        .await
        .fields();
        assert_eq!(ad["legacy"]["code"], json!("WORKSPACE_VIOLATION"), "{ad:?}");
    }
}
