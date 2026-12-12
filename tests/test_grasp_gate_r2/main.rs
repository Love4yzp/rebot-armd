//! W1-GRASP R2 review regression tests (H1, H2, H3).
#![allow(clippy::too_many_arguments)]

#[path = "../common/mod.rs"]
mod common;

use std::io;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::chain::ArmModel;
use armd::grasp::{
    self, BoxFuture, CamModel, DepthFrameInfo, Detection, DetectionFrame, DetectionSource,
    GraspSetup, HeightSource, MaskFocus, PreOpen, WidthSource,
};
use armd::kinematics::{self, Pose, Vec3};
use armd::model::{CameraMount, JawOpening};
use armd::motion::ActionStatus;
use armd::{ArmConfig, ArmSupervisor};
use serde_json::json;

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
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(false) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async { Ok(None) })
    }
}

#[derive(Clone)]
struct R2CamCfg {
    object_xy: [f64; 2],
    half_xy: [f64; 2],
    height_m: f64,
    width_px: Option<f64>,
    depth_enabled: bool,
    omit_policy_ts: bool,
}

impl R2CamCfg {
    fn box_obj(object_xy: [f64; 2], half_xy: [f64; 2], height_m: f64) -> Self {
        Self {
            object_xy,
            half_xy,
            height_m,
            width_px: None,
            depth_enabled: false,
            omit_policy_ts: false,
        }
    }
}

type FrameOverride = Arc<dyn Fn(u64, &Pose, DetectionFrame) -> DetectionFrame + Send + Sync>;
type OverheadDepthOverride = Arc<dyn Fn(u64, &Pose, &DetectionFrame) -> DetectionFrame + Send + Sync>;

struct R2Camera {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    cfg: Mutex<R2CamCfg>,
    frame: AtomicU64,
    per_request: bool,
    depth_available: bool,
    frame_override: Option<FrameOverride>,
    overhead_depth_override: Option<OverheadDepthOverride>,
    depth_triggers: AtomicUsize,
}

impl R2Camera {
    fn new(sup: Arc<ArmSupervisor>, cam: CamModel, cfg: R2CamCfg) -> Self {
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
                angle_deg: None,
                angle_conf: None,
                grasp_width_px: c.width_px,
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
            policy_captured_at: if c.omit_policy_ts { None } else { Some(now) },
            image_size_px: self.cam.size,
            detections,
            depth: depth_info,
            model_generation: None, instance_id: None
        }
    }
}

impl DetectionSource for R2Camera {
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

async fn run_r2_sim(
    cfg: ArmConfig,
    mut setup: GraspSetup,
    q0: [f64; 6],
    cam_cfg: R2CamCfg,
    per_request: bool,
    depth_available: bool,
    j7_open_stop: Option<f32>,
    j7_preopen_short: Option<(f32, f32)>,
    frame_override: Option<FrameOverride>,
    overhead_depth_override: Option<OverheadDepthOverride>,
) -> SimRun {
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let cam = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
    let start = cfg.arm_model.fk(&q0);
    let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q0[i] as f32 } else { 0.0 }).collect();
    let mut gcam = R2Camera::new(sup.clone(), cam.clone(), cam_cfg.clone());
    gcam.per_request = per_request;
    gcam.depth_available = depth_available;
    gcam.frame_override = frame_override;
    gcam.overhead_depth_override = overhead_depth_override;

    // Calibrate grip_pixel_norm at approach pose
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
        armd::SupervisorInner::enable_torque(admitted).unwrap();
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
                let _ = inner.tick(0.02);
                if inner.safety.fault_code().is_some() {
                    tfault.fetch_add(1, Ordering::Relaxed);
                }
                // Simulate mechanical full-open endpoint short of command (e.g. -5.61 vs -5.70)
                // atomically inside the same tick lock so planning snapshots never observe a
                // transient unclamped value.
                if let Some(open_stop) = j7_open_stop {
                    if inner.measured_positions[6] < open_stop {
                        inner.measured_positions[6] = open_stop;
                        inner.measured_velocities[6] = 0.0;
                    }
                }
                // Simulate pre-open closing slightly past / stopping narrower than commanded target
                // within GRIPPER_STOP_SHORT_RAD (0.25 rad) so GripperMotion reports Done.
                if let Some((cmd_thresh, actual_j7)) = j7_preopen_short {
                    let in_preopen = inner
                        .last_action
                        .as_ref()
                        .and_then(|a| a.phase.as_deref())
                        == Some("preopen");
                    if in_preopen && inner.commanded_positions[6] >= cmd_thresh {
                        inner.measured_positions[6] = actual_j7;
                        inner.measured_velocities[6] = 0.0;
                    }
                }
                if inner.commanded_positions[6] > OBJECT_J7 && inner.measured_positions[6] >= OBJECT_J7 - 0.3 {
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
// H1: Gate on achieved opening (min(commanded, achieved)) + unverified:gripper_uncalibrated
// ============================================================================

#[tokio::test(flavor = "current_thread")]
async fn h1_achieved_opening_refuses_short_full_open_when_calibrated_and_labels_when_uncalibrated() {
    // At start z = 0.24 m over [0.30, 0.0], lens offset [0, 0, 0], height_priors = 0.04 m
    // (span [0.032, 0.048] m):
    // - hard_error_m = max(0.03 * 0.30, tan(2 deg) * 0.225) + 3 * 0.225 / 600 = 0.010125 m.
    // - Full-open commanded -5.70 rad -> opening = 0.0850 m -> half_open = 0.0425 m.
    //   Max passing half-extent at hi_z=0.048 is 0.0425 - 0.010125 - 0.003 = 0.029375 m.
    // - Mechanical stop at -5.61 rad -> opening = 0.085 * 5.61 / 5.70 = 0.083658 m -> half_open = 0.041829 m.
    //   Max passing half-extent at hi_z=0.048 is 0.041829 - 0.010125 - 0.003 = 0.028704 m.
    // - Object half_y = 0.0258 m at top z=0.040 m projected from approach z=0.15 m (D=0.11 m)
    //   to span lo_z=0.032 m (D_lo=0.118 m) gives half-extent 0.0258 * 0.118 / 0.110 = 0.02768 m,
    //   Wait: box corners also include base z=0.0 (D_base=0.15 m) so projected onto lo_z=0.032:
    //   half_y = 0.0270 m at height 0.040 m -> box half-extent at z=0.040 is 0.0270/0.110 = 0.24545 rad,
    //   projected to lo_z=0.032 (D=0.118 m) -> 0.0270 * 0.118 / 0.110 = 0.028964 m!
    //   0.028704 < 0.028964 < 0.029375 -> PASSES at -5.70 rad (0.0850 m), REFUSED at -5.61 rad (0.08366 m)!
    let base_setup = GraspSetup {
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        pre_open: PreOpen::Off,
        height_probe_m: 0.0,
        height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
        height_sources: vec![HeightSource::Prior],
        recentre_height_m: 0.0,
        ..GraspSetup::default()
    };
    let cam_cfg = R2CamCfg::box_obj([0.30, 0.0], [0.020, 0.0270], 0.04);

    // (a) Calibrated gripper stopping at -5.61 rad vs -5.70 commanded -> MUST fail OPENING!
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
        cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(JawOpening {
            points: vec![[0.0, 0.0], [-5.70, 0.085]],
            calibrated: true,
        });
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);

        // Calibrated dry-run MUST NOT label unverified:gripper_uncalibrated and MUST omit jaw.hint.
        let sup = init_sup(cfg.clone(), base_setup.clone(), q0).await;
        let dry_req = json!({"label": "cup", "box_norm": [0.40, 0.40, 0.60, 0.60], "dry_run": true});
        let dry = grasp::dry_run_task(&sup, &NoSource, &dry_req).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{dry:?}");
        assert_ne!(dry["jaw"]["evidence"], json!("unverified:gripper_uncalibrated"), "{dry:?}");
        assert!(dry["jaw"].get("hint").is_none(), "calibrated dry-run must omit jaw.hint: {dry:?}");

        let run = run_r2_sim(
            cfg,
            base_setup.clone(),
            q0,
            cam_cfg.clone(),
            false,
            false,
            Some(-5.61),
            None,
            None,
            None,
        )
        .await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("OPENING")),
            "calibrated gripper stopping at -5.61 rad vs -5.70 commanded must fail OPENING on marginal fit: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
    }

    // (b) Uncalibrated gripper ("calibrated": false) stopping at -5.61 rad -> keeps commanded-width
    // behaviour AND labels evidence `unverified:gripper_uncalibrated` in dry-run and tracing.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
        cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(JawOpening {
            points: vec![[0.0, 0.0], [-5.70, 0.085]],
            calibrated: false,
        });
        let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);

        // Dry-run legacy and adaptive (-top): jaw.evidence == "unverified:gripper_uncalibrated" + hint
        let sup = init_sup(cfg.clone(), base_setup.clone(), q0).await;
        let leg_req = json!({"label": "cup", "box_norm": [0.40, 0.40, 0.60, 0.60], "dry_run": true});
        let leg_dry = grasp::dry_run_task(&sup, &NoSource, &leg_req).await.fields();
        assert_eq!(leg_dry["reachable"], json!(true), "{leg_dry:?}");
        assert_eq!(
            leg_dry["jaw"]["evidence"],
            json!("unverified:gripper_uncalibrated"),
            "uncalibrated gripper dry-run must label unverified:gripper_uncalibrated: {:?}",
            leg_dry["jaw"]
        );
        assert!(
            leg_dry["jaw"]["hint"].as_str().is_some_and(|h| h.contains("jaw_opening") || h.contains("calibrate")),
            "expected gripper calibration hint in dry-run jaw: {:?}",
            leg_dry["jaw"]
        );
        let ad_req = json!({"label": "cup", "box_norm": [0.40, 0.40, 0.60, 0.60], "dry_run": true, "strategy": "adaptive"});
        let ad_dry = grasp::dry_run_task(&sup, &NoSource, &ad_req).await.fields();
        assert_eq!(ad_dry["reachable"], json!(true), "{ad_dry:?}");
        assert_eq!(
            ad_dry["legacy"]["jaw"]["evidence"],
            json!("unverified:gripper_uncalibrated"),
            "adaptive legacy verdict must also label unverified:gripper_uncalibrated: {:?}",
            ad_dry["legacy"]
        );

        let buf = Arc::new(Mutex::new(Vec::<u8>::new()));
        let writer_buf = buf.clone();
        let sub = tracing_subscriber::fmt()
            .with_ansi(false)
            .with_max_level(tracing::Level::INFO)
            .with_writer(move || SharedBuf(writer_buf.clone()))
            .finish();
        let _guard = tracing::subscriber::set_default(sub);
        tracing::callsite::rebuild_interest_cache();

        let run = run_r2_sim(
            cfg,
            base_setup,
            q0,
            cam_cfg,
            false,
            false,
            Some(-5.61),
            None,
            None,
            None,
        )
        .await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.holding),
            ("done", Some(true)),
            "uncalibrated gripper keeps commanded-width behaviour on marginal fit: {:?}",
            run.status
        );
        let logs = String::from_utf8_lossy(&buf.lock().unwrap()).to_string();
        assert!(
            logs.contains("unverified:gripper_uncalibrated"),
            "expected tracing warning with unverified:gripper_uncalibrated, got:\n{logs}"
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn h1_calibrated_preopen_short_achieved_opening_refuses_opening_before_descend() {
    // Calibrated gripper reaches full open (-5.70 rad), passes pre_descend, then preopen
    // commands target_w ≈ 0.068 m (j7 ≈ -4.56 rad), but physical J7 stops narrower at -4.38 rad
    // (achieved 0.0653 m < min_opening_m ≈ 0.067 m, |diff| = 0.18 rad < GRIPPER_STOP_SHORT_RAD).
    // Post-preopen achieved-opening gate MUST refuse OPENING before descend!
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
    cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(JawOpening {
        points: vec![[0.0, 0.0], [-5.70, 0.085]],
        calibrated: true,
    });
    let setup = GraspSetup {
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        pre_open: PreOpen::On,
        pre_open_margin_m: 0.005, // narrow margin so fit.min_opening_m dominates target_w
        height_probe_m: 0.0,
        height_priors: [("cup".to_string(), 0.04)].into_iter().collect(),
        height_sources: vec![HeightSource::Prior],
        recentre_height_m: 0.0,
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
    // 40 mm wide object: projected half-extent at lo_z=0.032 ≈ 0.02145 m, hard_error ≈ 0.01013 m
    // -> fit.min_opening_m ≈ 2 * (0.02145 + 0.01013 + 0.003) ≈ 0.0692 m (j7 ≈ -4.64 rad).
    let mut cam_cfg = R2CamCfg::box_obj([0.30, 0.0], [0.018, 0.020], 0.04);
    cam_cfg.width_px = Some(140.0); // ~26 mm scalar width so target_w sits right on fit.min_opening_m
    // When preopen commands J7 toward ~-4.64 rad, physical jaw lands 0.18 rad narrower (-4.46 rad -> 0.0665 m < 0.0692 m).
    let run = run_r2_sim(
        cfg,
        setup,
        q0,
        cam_cfg,
        false,
        false,
        None,
        Some((-5.0, -4.46)),
        None,
        None,
    )
    .await;
    assert_eq!(run.fault_count, 0);
    assert!(run.phases.iter().any(|p| p == "preopen"), "preopen phase must run first: {:?}", run.phases);
    assert_eq!(
        (run.status.state.as_str(), run.status.code.as_deref()),
        ("failed", Some("OPENING")),
        "calibrated preopen stopping narrower than fit.min_opening_m must fail OPENING: {:?}",
        run.status
    );
    assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
}

// ============================================================================
// H2 (M1): Gate evidence requires an upstream frame timestamp (no receipt-time substitution)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn h2_overhead_frame_without_age_ms_higher_id_receipt_time_cannot_pass_settle_fence() {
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
        recentre_height_m: 0.0,
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.18]);
    let start_pose = cfg.arm_model.fk(&q0);
    let cam_model = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
    // 64 mm wide object: refused OPENING at approach z=0.15 m, falsely passes if replaced by
    // the pre-settle start-pose frame (z=0.18 m) that has higher frame_id and receipt-time
    // `captured_at = Instant::now()` with `policy_captured_at = None` (lacking age_ms).
    let mut cam_cfg = R2CamCfg::box_obj([0.30, 0.0], [0.020, 0.032], 0.04);
    cam_cfg.depth_enabled = true;
    let sup_tmp = Arc::new(ArmSupervisor::new(cfg.clone()));
    let start_frame = R2Camera::new(sup_tmp, cam_model, cam_cfg.clone()).build_frame(&start_pose, true);

    let ov: OverheadDepthOverride = Arc::new(move |fresh_fid, _pose, _fresh| DetectionFrame {
        frame_id: fresh_fid + 100,
        captured_at: Instant::now(), // receipt-time substitution passes `captured_at >= not_before`
        policy_captured_at: None,    // upstream lacked valid age_ms
        ..start_frame.clone()
    });
    let run = run_r2_sim(cfg, setup, q0, cam_cfg, true, true, None, None, None, Some(ov)).await;
    assert_eq!(run.fault_count, 0);
    assert_eq!(
        (run.status.state.as_str(), run.status.code.as_deref()),
        ("failed", Some("OPENING")),
        "overhead frame lacking age_ms (policy_captured_at: None) with higher id & receipt-time captured_at must NOT replace centred view: {:?}",
        run.status
    );
    assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn h2_centring_matcher_rejects_frames_lacking_age_ms_for_gate_purposes() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.camera_mount = CameraMount { offset_m: Some([0.0, 0.0, 0.0]), ..CameraMount::default() };
    let setup = GraspSetup {
        settle_delay_s: 0.02,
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
    let cam_model = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());

    // (a) Source ONLY returns frames lacking age_ms (`policy_captured_at: None`) with receipt-time
    // `captured_at = Instant::now()` -> MUST fail NO_WIDTH_EVIDENCE (never reach descend/close).
    {
        let mut cam_cfg = R2CamCfg::box_obj([0.30, 0.0], [0.015, 0.015], 0.04);
        cam_cfg.omit_policy_ts = true;
        let run = run_r2_sim(cfg.clone(), setup.clone(), q0, cam_cfg, false, false, None, None, None, None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("NO_WIDTH_EVIDENCE")),
            "frames lacking upstream age_ms must fail NO_WIDTH_EVIDENCE for gate purposes: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
    }

    // (b) Pre-settle stale boxes with higher frame_id and receipt-time `captured_at` lacking age_ms
    // are skipped (refetched) until valid timestamped frames of the real 64 mm wide object arrive,
    // which the live gate then refuses with OPENING.
    {
        let cam_cfg = R2CamCfg::box_obj([0.30, 0.0], [0.020, 0.032], 0.04);
        let sup_tmp = Arc::new(ArmSupervisor::new(cfg.clone()));
        let start_frame = R2Camera::new(sup_tmp, cam_model, cam_cfg.clone()).build_frame(&start_pose, false);
        let injected = Arc::new(AtomicUsize::new(0));
        let ov: FrameOverride = Arc::new(move |fid, _pose, fresh| {
            // First 4 centring frames are queued pre-settle start-pose frames lacking age_ms
            // (higher id + receipt-time captured_at); subsequent frames carry valid timestamps.
            if injected.fetch_add(1, Ordering::SeqCst) < 4 {
                DetectionFrame {
                    frame_id: fid + 100,
                    captured_at: Instant::now(),
                    policy_captured_at: None,
                    ..start_frame.clone()
                }
            } else {
                DetectionFrame {
                    frame_id: fid + 200,
                    ..fresh
                }
            }
        });
        let run = run_r2_sim(cfg, setup, q0, cam_cfg, false, false, None, None, Some(ov), None).await;
        assert_eq!(run.fault_count, 0);
        assert_eq!(
            (run.status.state.as_str(), run.status.code.as_deref()),
            ("failed", Some("OPENING")),
            "centring must refetch past untrusted-timestamp pre-settle frames and refuse OPENING on real wide object: {:?}",
            run.status
        );
        assert!(!run.phases.iter().any(|p| p == "descend" || p == "close"), "{:?}", run.phases);
    }
}

// ============================================================================
// H3 (M3 parity): Unknown-lens branch restores 1.6.1 scalar-cap TOO_WIDE refusal
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn h3_unknown_lens_restores_161_scalar_cap_too_wide_refusal() {
    let cfg = ArmConfig::rebot_dm();
    assert!(cfg.camera_mount.offset_m.is_none(), "kit profile ships unknown lens centre");
    let setup = GraspSetup {
        settle_delay_s: 0.01,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        post_lift_settle_ms: 20,
        align_j6: false,
        max_grasp_width_m: 0.055,
        width_sources: vec![WidthSource::Mask],
        height_probe_m: 0.0,
        recentre_height_m: 0.0,
        ..GraspSetup::default()
    };
    let q0 = solve_look_down(&cfg, [0.30, 0.0, 0.24]);
    // Narrow 30 mm box geometry, but scalar mask grasp_width_px = 320 px (~72 mm at D=0.135 m > 55 mm cap).
    let mut cam_cfg = R2CamCfg::box_obj([0.30, 0.0], [0.015, 0.015], 0.03);
    cam_cfg.width_px = Some(320.0);

    let run = run_r2_sim(cfg, setup, q0, cam_cfg, false, false, None, None, None, None).await;
    assert_eq!(run.fault_count, 0);
    assert_eq!(
        (run.status.state.as_str(), run.status.code.as_deref()),
        ("failed", Some("TOO_WIDE")),
        "unknown-lens branch must restore v1.6.1 scalar-cap TOO_WIDE refusal: {:?}",
        run.status
    );
    assert!(
        run.status.grasp_width_m.is_some_and(|w| f64::from(w) > 0.055),
        "expected recorded measured grasp_width_m > 0.055, got {:?}",
        run.status.grasp_width_m
    );
    assert!(!run.phases.iter().any(|p| p == "preopen" || p == "descend" || p == "close"), "{:?}", run.phases);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn h2_http_source_missing_age_ms_preserves_receipt_time_fallback_and_marks_untrusted() {
    use axum::{routing::get, Json, Router};
    use tokio::net::TcpListener;

    let step = Arc::new(AtomicUsize::new(0));
    let step_srv = step.clone();
    let app = Router::new().route(
        "/api/results/latest",
        get(move || {
            let n = step_srv.fetch_add(1, Ordering::SeqCst);
            async move {
                match n {
                    0 => Json(json!({
                        "frame_id": 10,
                        "width": 640,
                        "height": 360,
                        "detections": []
                    })),
                    1 => Json(json!({
                        "frame_id": 11,
                        "age_ms": -5.0,
                        "width": 640,
                        "height": 360,
                        "detections": []
                    })),
                    _ => Json(json!({
                        "frame_id": 12,
                        "age_ms": 25.0,
                        "width": 640,
                        "height": 360,
                        "detections": []
                    })),
                }
            }
        }),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let upstream = armd::api::proxy::DetectorUpstream::parse(&format!("http://{addr}")).unwrap();
    let src = armd::grasp::HttpDetectionSource { upstream, image_size_px: [640.0, 360.0] };

    let t0 = Instant::now();
    let f0 = src.next_frame(Some(9), 200).await.unwrap().expect("missing age_ms frame");
    assert_eq!(f0.frame_id, 10);
    assert!(f0.captured_at >= t0, "other consumers still see receipt-time fallback");
    assert!(f0.policy_captured_at.is_none(), "missing age_ms must leave policy_captured_at None");

    let t1 = Instant::now();
    let f1 = src.next_frame(Some(10), 200).await.unwrap().expect("negative age_ms frame");
    assert_eq!(f1.frame_id, 11);
    assert!(f1.captured_at >= t1, "other consumers still see receipt-time fallback on invalid age_ms");
    assert!(f1.policy_captured_at.is_none(), "invalid age_ms must leave policy_captured_at None");

    let f2 = src.next_frame(Some(11), 200).await.unwrap().expect("valid age_ms frame");
    assert_eq!(f2.frame_id, 12);
    assert!(f2.policy_captured_at.is_some(), "valid age_ms must populate policy_captured_at");

    srv.abort();
}
