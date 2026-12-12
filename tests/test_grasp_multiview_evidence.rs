//! Integration and unit tests for multiview measurement evidence binding, quality gating,
//! single-view fallback, pre-motion recheck, and dry-run no-motion semantics.

use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::grasp::{self, BoxFuture, CamModel, DetectionFrame, DetectionSource, GraspSetup, ModeInfo};
use armd::kinematics::{self, Pose, Vec3};
use armd::measure_multiview::evidence_store::{
    bounded_height_interval, MultiviewEvidenceRecord, RETURN_JOINT_TOL_RAD,
};
use armd::model::{CameraMount, Capabilities};
use armd::supervisor::ArmError;
use armd::{ArmConfig, ArmSupervisor};
use serde_json::{json, Map, Value};

struct StaticModeSource {
    instance_id: Option<String>,
    frame_instance_id: Option<String>,
    model_generation: Option<u64>,
    detections: Value,
    frame_id: u64,
}

impl StaticModeSource {
    fn matching(instance_id: Option<&str>, label: &str, box_norm: [f64; 4]) -> Self {
        let inst = instance_id.map(str::to_string);
        Self {
            instance_id: inst.clone(),
            frame_instance_id: inst,
            model_generation: Some(0),
            detections: json!([{"name": label, "score": 0.95, "box_norm": box_norm}]),
            frame_id: 20,
        }
    }
}

impl DetectionSource for StaticModeSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(false) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let dets = grasp::parse_detections(&self.detections, [640.0, 360.0]);
        let fid = self.frame_id;
        let inst = self.frame_instance_id.clone();
        let gen = self.model_generation;
        Box::pin(async move {
            let now = Instant::now();
            Ok(Some(DetectionFrame {
                frame_id: fid,
                captured_at: now,
                policy_captured_at: Some(now),
                image_size_px: [640.0, 360.0],
                detections: dets,
                depth: None,
                model_generation: gen,
                instance_id: inst,
            }))
        })
    }
    fn trigger_with_focus(
        &self,
        _pipelines: &'static [&'static str],
        _wait_ms: u64,
        _focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.next_frame(None, 0)
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        let inst = self.instance_id.clone();
        Box::pin(async move {
            let v = json!({
                "api_version": 2,
                "per_request_pipelines": true,
                "instance_id": inst,
            });
            Ok(ModeInfo::parse(Some(&v)))
        })
    }
}

fn err_code(e: &ArmError) -> &str {
    match e {
        ArmError::Detailed { code, .. } | ArmError::Rejected { code, .. } => code.as_str(),
        ArmError::Motion(m) => m.code(),
        other => panic!("unexpected ArmError variant: {other:?}"),
    }
}

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];

struct Scene {
    sup: Arc<ArmSupervisor>,
    start: Pose,
    cam: CamModel,
    setup: GraspSetup,
}

fn mounted() -> (ArmConfig, GraspSetup) {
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
    let cam = CamModel::resolved(arm, setup, &config.camera_mount, &armd::camera_orientation::CamView::sensor());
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

async fn make_scene(q: [f64; 6]) -> Scene {
    let (config, setup) = mounted();
    let sup = Arc::new(ArmSupervisor::new(config));
    let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q[i] as f32 } else { 0.0 }).collect();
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
    let inner = sup.inner().read().await;
    let s = inner.grasp_setup().unwrap();
    let cam = CamModel::resolved(&inner.config.arm_model, &s, &inner.config.camera_mount, &armd::camera_orientation::CamView::sensor());
    let start = inner.config.arm_model.fk(&q);
    drop(inner);
    Scene { sup, start, cam, setup: s }
}

fn rect_poly(centre: [f64; 2], l: f64, w: f64, yaw_deg: f64) -> Vec<[f64; 2]> {
    armd::grasp_select::multiview::oriented_rect_ccw(centre, l, w, yaw_deg, 0.0)
}

fn project_box_and_contour(sc: &Scene, poly: &[[f64; 2]], h: f64) -> ([f64; 4], Vec<[f64; 2]>) {
    let table = sc.setup.table_z_m;
    let mut b = [1.0f64, 1.0, 0.0, 0.0];
    for z in [table, table + h] {
        for v in poly {
            let px = sc.cam.to_norm(sc.cam.project(&sc.start, &[v[0], v[1], z]).unwrap());
            b = [b[0].min(px[0]), b[1].min(px[1]), b[2].max(px[0]), b[3].max(px[1])];
        }
    }
    let contour = poly
        .iter()
        .map(|v| sc.cam.to_norm(sc.cam.project(&sc.start, &[v[0], v[1], table + h / 2.0]).unwrap()))
        .collect();
    (b, contour)
}

async fn insert_record(
    sc: &Scene,
    label: &str,
    centroid: [f64; 2],
    width_m: f64,
    length_m: f64,
    height_m: f64,
    yaw_deg: f64,
    ref_box_norm: [f64; 4],
    tweak: impl FnOnce(&mut MultiviewEvidenceRecord),
) -> String {
    let inner = sc.sup.inner().read().await;
    let ref_id = sc.sup.multiview_evidence().next_ref(inner.boot_id().0, 1);
    let mut rec = MultiviewEvidenceRecord {
        measurement_ref: ref_id,
        action_id: 1,
        captured_at: Instant::now(),
        max_age: Duration::from_secs(90),
        boot_id: inner.boot_id().0,
        epoch: inner.safety.epoch_id(),
        lease_generation: inner.active_lease.as_ref().map_or(0, |l| l.generation),
        workspace_revision: inner.workspace_revision,
        calibration_revision: inner.calibration_revision,
        poses_revision: inner.poses.revision,
        grasp_setup_revision: inner.grasp_setup_revision,
        gripper_calib_revision: inner.gripper_calib_revision,
        power_budget_revision: inner.power_budget_revision,
        provider_instance_id: Some("prov-1".into()),
        model_generation: Some(0),
        label: label.into(),
        orig_box_norm: Some(ref_box_norm),
        orig_frame_id: Some(7),
        ref_box_norm,
        ref_frame_id: 7,
        reference_joints: inner.measured_positions.clone(),
        return_joints: inner.measured_positions.clone(),
        return_pose: sc.start,
        cam: sc.cam.clone(),
        table_z_m: sc.setup.table_z_m,
        height_m,
        height_interval_m: bounded_height_interval(height_m, Some(1.0), 0.7),
        centroid_m: centroid,
        width_m,
        length_m,
        yaw_deg,
        yaw_determinate: true,
        top_z_m: sc.setup.table_z_m + height_m,
        views_used: 3,
        footprint_views: 3,
        n_points: 60,
        n_top_points: 30,
        n_top_band_points: 24,
        reproj_rms_px: 0.7,
        table_plane_fitted: true,
        table_plane_z_at_object_m: Some(sc.setup.table_z_m),
        table_plane_offset_mm: Some(0.0),
        table_mad_mm: Some(1.1),
        table_check_median_abs_mm: Some(1.2),
        footprint_source: "stereo_points".into(),
        footprint_method: "top_band".into(),
        length_confidence: "high".into(),
        width_confidence: "high".into(),
        unique_same_label_all_views: true,
    };
    drop(inner);
    tweak(&mut rec);
    sc.sup.multiview_evidence().insert(rec)
}

async fn dry(sc: &Scene, body: &Value) -> Map<String, Value> {
    let label = body["label"].as_str().unwrap_or("box");
    let b = body["box_norm"]
        .as_array()
        .map(|a| [a[0].as_f64().unwrap(), a[1].as_f64().unwrap(), a[2].as_f64().unwrap(), a[3].as_f64().unwrap()])
        .unwrap_or([0.4, 0.4, 0.6, 0.6]);
    let src = StaticModeSource::matching(Some("prov-1"), label, b);
    grasp::dry_run_task(&sc.sup, &src, body).await.fields()
}

#[tokio::test]
async fn capabilities_advertises_grasp_multiview_evidence_matching_grasp() {
    let (config, _setup) = mounted();
    let caps = Capabilities::from_config(&config);
    assert_eq!(caps.grasp_multiview_evidence, caps.grasp);
    assert!(caps.grasp_multiview_evidence);
}

#[tokio::test]
async fn dry_run_with_valid_ref_applies_multiview_without_moving_arm() {
    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;

    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 15.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.120);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 15.0, box_norm, |_| {}).await;

    let before_cmd = sc.sup.inner().read().await.commanded_positions.clone();
    let before_meas = sc.sup.inner().read().await.measured_positions.clone();

    let body = json!({
        "label": "box",
        "box_norm": box_norm,
        "frame_id": 7,
        "dry_run": true,
        "strategy": "adaptive",
        "measurement_ref": mref,
        "evidence": {"contour": contour}
    });
    let res = dry(&sc, &body).await;
    assert_eq!(res["reachable"], json!(true), "adaptive dry-run with multiview ref: {res:?}");
    assert_eq!(res["evidence_from"], json!("multiview"));
    assert!(res.get("multiview_fallback_reason").is_none());
    assert_eq!(res["evidence"]["multiview"]["measurement_ref"], json!(mref));

    // Also test top_down dry-run with measurement_ref.
    let td_body = json!({
        "label": "box",
        "box_norm": box_norm,
        "frame_id": 7,
        "dry_run": true,
        "strategy": "legacy",
        "measurement_ref": mref,
        "evidence": {"contour": contour}
    });
    let td_res = dry(&sc, &td_body).await;
    assert_eq!(td_res["reachable"], json!(true), "top_down dry-run with multiview ref: {td_res:?}");
    assert_eq!(td_res["evidence_from"], json!("multiview"));

    // Dry-run must not move the arm or install any action.
    let inner = sc.sup.inner().read().await;
    assert!(inner.last_action.is_none(), "dry-run must not start an action");
    assert_eq!(inner.commanded_positions, before_cmd);
    assert_eq!(inner.measured_positions, before_meas);
}

#[tokio::test]
async fn binding_refusals_reject_before_motion() {
    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.120);

    // 1. Unknown ref -> MEASUREMENT_REF_INVALID
    let r = dry(&sc, &json!({
        "label": "box", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": "mview-does-not-exist", "evidence": {"contour": contour}
    })).await;
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_INVALID"));

    // 2. Wrong label -> MEASUREMENT_REF_MISMATCH
    let ref_ok = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |_| {}).await;
    let r = dry(&sc, &json!({
        "label": "cup", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": ref_ok, "evidence": {"contour": contour}
    })).await;
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_MISMATCH"));

    // 3. Moved object -> MEASUREMENT_REF_TARGET_MOVED
    let moved_box = [0.02, 0.02, 0.12, 0.12];
    let r = dry(&sc, &json!({
        "label": "box", "box_norm": moved_box, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": ref_ok
    })).await;
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_TARGET_MOVED"));

    // 4. Expired ref -> MEASUREMENT_REF_EXPIRED
    let ref_exp = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |rec| {
        rec.captured_at = Instant::now() - Duration::from_secs(120);
        rec.max_age = Duration::from_secs(30);
    }).await;
    let r = dry(&sc, &json!({
        "label": "box", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": ref_exp, "evidence": {"contour": contour}
    })).await;
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_EXPIRED"));

    // 5. Revision change -> MEASUREMENT_REF_STALE
    let ref_rev = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |rec| {
        rec.calibration_revision += 1;
    }).await;
    let r = dry(&sc, &json!({
        "label": "box", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": ref_rev, "evidence": {"contour": contour}
    })).await;
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_STALE"));

    // 6. Arm moved away from return pose -> MEASUREMENT_REF_STALE
    let ref_moved_arm = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |rec| {
        rec.return_joints[0] += RETURN_JOINT_TOL_RAD + 0.05;
    }).await;
    let r = dry(&sc, &json!({
        "label": "box", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": ref_moved_arm, "evidence": {"contour": contour}
    })).await;
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_STALE"));

    // 7. Pre-motion admission recheck catches revision drift between plan() and begin_with_stamp()
    let live_body = json!({
        "label": "box", "box_norm": box_norm, "strategy": "adaptive",
        "measurement_ref": ref_ok, "evidence": {"contour": contour}
    });
    let stamp = {
        let inner = sc.sup.inner().read().await;
        inner.current_admission_stamp()
    };
    let pending = {
        let inner = sc.sup.inner().read().await;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
            &inner,
            stamp,
            Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        );
        grasp::prepare_from_snapshot_with_evidence(&snap, sc.sup.multiview_evidence(), &live_body, stamp.estop_epoch).unwrap()
    };
    let mut planned = grasp::plan(pending).unwrap();
    // Provider instance mismatch on fresh frame caught in preflight before motion!
    let wrong_prov = StaticModeSource::matching(Some("prov-restarted"), "box", box_norm);
    let pre_err = grasp::preflight(&wrong_prov, &mut planned).await.unwrap_err();
    assert_eq!(err_code(&pre_err), "MEASUREMENT_REF_STALE");

    // Matching provider passes preflight, then workspace_revision bumps before begin_with_stamp.
    planned.mode = None;
    let ok_prov = Arc::new(StaticModeSource::matching(Some("prov-1"), "box", box_norm));
    grasp::preflight(ok_prov.as_ref(), &mut planned).await.unwrap();
    let mut inner = sc.sup.inner().write().await;
    inner.workspace_revision += 1;
    let begin_err = grasp::begin_with_stamp(&mut inner, stamp, &sc.sup, ok_prov, planned).unwrap_err();
    assert_eq!(err_code(&begin_err), "MEASUREMENT_REF_STALE");
    assert!(inner.last_action.is_none(), "refusal must occur before installing any motion macro");
}

#[tokio::test]
async fn weak_quality_gate_falls_back_to_single_view_with_reason() {
    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.040);

    // High reproj RMS -> fallback to single_view with explicit reason (NOT a hard refusal).
    let ref_weak = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.040, 0.0, box_norm, |rec| {
        rec.reproj_rms_px = 4.2;
    }).await;
    let res = dry(&sc, &json!({
        "label": "box",
        "box_norm": box_norm,
        "dry_run": true,
        "strategy": "adaptive",
        "measurement_ref": ref_weak,
        "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
    })).await;
    assert_eq!(res["reachable"], json!(true), "weak quality should replan single-view, not refuse: {res:?}");
    assert_eq!(res["evidence_from"], json!("single_view"));
    let reason = res["multiview_fallback_reason"].as_str().expect("fallback reason reported");
    assert!(reason.contains("reproj_residual_high"), "got reason: {reason}");

    // Weak table fit -> fallback to single_view with explicit reason.
    let ref_tbl = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.040, 0.0, box_norm, |rec| {
        rec.table_mad_mm = Some(11.5);
    }).await;
    let res2 = dry(&sc, &json!({
        "label": "box",
        "box_norm": box_norm,
        "dry_run": true,
        "strategy": "adaptive",
        "measurement_ref": ref_tbl,
        "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
    })).await;
    assert_eq!(res2["evidence_from"], json!("single_view"));
    let reason2 = res2["multiview_fallback_reason"].as_str().expect("fallback reason reported");
    assert!(reason2.contains("table_fit_weak"), "got reason: {reason2}");
}

/// Configurable mock detection source returning a fresh frame on `trigger()` / `next_frame()`
/// for end-to-end live orchestrator verification (Item B + Item M6).
struct ScriptedSource {
    instance_id: Option<String>,
    detections: Value,
    frame_id: u64,
}

impl DetectionSource for ScriptedSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let dets = grasp::parse_detections(&self.detections, [640.0, 360.0]);
        let fid = self.frame_id;
        let inst = self.instance_id.clone();
        Box::pin(async move {
            let now = Instant::now();
            Ok(Some(DetectionFrame {
                frame_id: fid,
                captured_at: now,
                policy_captured_at: Some(now),
                image_size_px: [640.0, 360.0],
                detections: dets,
                depth: None,
                model_generation: Some(0),
                instance_id: inst,
            }))
        })
    }
    fn trigger(
        &self,
        _pipelines: &'static [&'static str],
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.next_frame(None, 0)
    }
    fn trigger_with_focus(
        &self,
        _pipelines: &'static [&'static str],
        _wait_ms: u64,
        _focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.next_frame(None, 0)
    }
    fn tracking_trigger(
        &self,
        _pipelines: &'static [&'static str],
        _wait_ms: u64,
        _mask_focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<(Option<DetectionFrame>, Option<f64>), String>> {
        let dets = grasp::parse_detections(&self.detections, [640.0, 360.0]);
        let fid = self.frame_id;
        let inst = self.instance_id.clone();
        Box::pin(async move {
            let now = Instant::now();
            Ok((
                Some(DetectionFrame {
                    frame_id: fid,
                    captured_at: now,
                    policy_captured_at: Some(now),
                    image_size_px: [640.0, 360.0],
                    detections: dets,
                    depth: None,
                    model_generation: Some(0),
                    instance_id: inst,
                }),
                Some(1.0),
            ))
        })
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        let inst = self.instance_id.clone();
        Box::pin(async move {
            let v = json!({
                "api_version": 2,
                "per_request_pipelines": true,
                "instance_id": inst,
                "models": {"generation": 0, "swap": {"state": "idle", "generation": 0}, "resident": {"detector": "seg", "depth": null}},
            });
            Ok(ModeInfo::parse(Some(&v)))
        })
    }
}

#[tokio::test]
async fn item_b_fresh_start_check_refuses_moved_or_replaced_before_any_motion() {
    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.120);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |_| {}).await;

    // 1) Object moved in fresh start frame (request box_norm is still the stale pre-move box).
    // Refused directly in `grasp::start` (preflight) AND in `dry_run_task` BEFORE any macro/motion.
    let moved_src = Arc::new(ScriptedSource {
        instance_id: Some("prov-1".into()),
        detections: json!([{"name": "box", "score": 0.95, "box_norm": [0.02, 0.02, 0.12, 0.12]}]),
        frame_id: 20,
    });
    let live_body = json!({
        "label": "box",
        "box_norm": box_norm,
        "frame_id": 7,
        "strategy": "legacy",
        "measurement_ref": mref,
        "evidence": {"contour": contour}
    });
    let dry_moved = grasp::dry_run_task(&sc.sup, moved_src.as_ref(), &json!({
        "label": "box", "box_norm": box_norm, "frame_id": 7, "dry_run": true,
        "strategy": "legacy", "measurement_ref": mref, "evidence": {"contour": contour}
    })).await.fields();
    assert_eq!(dry_moved["reachable"], json!(false));
    assert_eq!(dry_moved["code"], json!("MEASUREMENT_REF_TARGET_MOVED"));

    let stamp = sc.sup.inner().read().await.current_admission_stamp();
    let err = grasp::start(&sc.sup, stamp, moved_src, &live_body).await.unwrap_err();
    assert_eq!(err.code.as_deref(), Some("MEASUREMENT_REF_TARGET_MOVED"));
    assert!(sc.sup.inner().read().await.last_action.is_none(), "refused before installing any macro or actuator motion");

    // 2) Object replaced by another class (no relabel fallback allowed).
    let replaced_src = Arc::new(ScriptedSource {
        instance_id: Some("prov-1".into()),
        detections: json!([{"name": "cup", "score": 0.95, "box_norm": box_norm}]),
        frame_id: 21,
    });
    let stamp2 = sc.sup.inner().read().await.current_admission_stamp();
    let err2 = grasp::start(&sc.sup, stamp2, replaced_src, &live_body).await.unwrap_err();
    assert_eq!(err2.code.as_deref(), Some("MEASUREMENT_REF_TARGET_MOVED"));
    assert!(sc.sup.inner().read().await.last_action.is_none(), "must refuse replaced object before any motion");
}

#[tokio::test]
async fn item_m1_poses_revision_and_in_queue_expiry_refused_at_admission() {
    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.120);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |_| {}).await;

    // 1) Pose edit bumps poses_revision -> dry-run without lease refuses with MEASUREMENT_REF_STALE.
    sc.sup.inner().write().await.poses.revision += 1;
    let body = json!({
        "label": "box", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": mref, "evidence": {"contour": contour}
    });
    let r = dry(&sc, &body).await;
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_STALE"));

    // 2) Atomic BeginMacro commit fence catches ref expiring in the broker queue (`now > expires_at`)
    // AND poses_revision bump in the exact same step that installs the macro.
    let mref2 = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |_| {}).await;
    let stamp = sc.sup.inner().read().await.current_admission_stamp();
    let pending = {
        let inner = sc.sup.inner().read().await;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
            &inner,
            stamp,
            Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        );
        grasp::prepare_from_snapshot_with_evidence(&snap, sc.sup.multiview_evidence(), &json!({
            "label": "box", "box_norm": box_norm, "strategy": "legacy",
            "measurement_ref": mref2, "evidence": {"contour": contour}
        }), stamp.estop_epoch).unwrap()
    };
    let planned = grasp::plan(pending).unwrap();
    let mut inner = sc.sup.inner().write().await;
    let mut spec = grasp::begin_macro_spec(
        &planned,
        inner.boot_id(),
        inner.config.dof,
        inner.config.gripper_index(),
        Instant::now() + Duration::from_secs(30),
    ).unwrap();
    spec.calibration_revision = Some(inner.calibration_revision);
    spec.poses_revision = Some(inner.poses.revision);
    spec.grasp_setup_revision = Some(inner.grasp_setup_revision);
    spec.gripper_calib_revision = Some(inner.gripper_calib_revision);
    spec.power_budget_revision = Some(inner.power_budget_revision);
    // Simulate ref expiring while queued in the broker (expires_at < owner_ctx.now).
    spec.measurement_ref_expires_at = Some(Instant::now() - Duration::from_millis(50));
    let action_stamp = armd::rt_core::requests::actions::ActionStamp {
        arm: inner.core.id(),
        boot: inner.boot_id(),
        admission: stamp,
        config_revision: inner.workspace_revision,
        calibration_revision: spec.calibration_revision,
        poses_revision: spec.poses_revision,
        sequences_revision: None,
        grasp_setup_revision: spec.grasp_setup_revision,
        gripper_calib_revision: spec.gripper_calib_revision,
        power_budget_revision: spec.power_budget_revision,
        parent_generation: 0,
        deadline: Instant::now() + Duration::from_secs(10),
    };
    let owner_ctx = armd::rt_core::requests::actions::OwnerCheckCtx::for_legacy(&inner);
    let refusal = armd::rt_core::requests::actions::install_begin_macro(
        &mut inner, &action_stamp, &owner_ctx, &spec, None, None,
    ).unwrap_err();
    assert_eq!(refusal.code, "MEASUREMENT_REF_EXPIRED");
    assert!(inner.last_action.is_none());

    // Simulate poses_revision changing while queued in the broker.
    spec.measurement_ref_expires_at = Some(Instant::now() + Duration::from_secs(30));
    inner.poses.revision += 1;
    let refusal2 = armd::rt_core::requests::actions::install_begin_macro(
        &mut inner, &action_stamp, &owner_ctx, &spec, None, None,
    ).unwrap_err();
    assert_eq!(refusal2.code, "MEASUREMENT_REF_STALE");
    assert!(inner.last_action.is_none());
}

#[tokio::test]
async fn item_m2_provider_identity_uniform_across_views_and_required_at_grasp() {
    use armd::measure_multiview::evidence_store::uniform_provider_instance_id;

    // Uniform across all views -> Some; missing on any view or disagreeing -> None.
    assert_eq!(uniform_provider_instance_id([Some("p1"), Some("p1"), Some("p1")]), Some("p1".into()));
    assert_eq!(uniform_provider_instance_id([Some("p1"), None, Some("p1")]), None);
    assert_eq!(uniform_provider_instance_id([Some("p1"), Some("p2"), Some("p1")]), None);
    assert_eq!(uniform_provider_instance_id([None, None]), None);
    assert_eq!(uniform_provider_instance_id(std::iter::empty::<Option<&str>>()), None);

    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.120);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |_| {}).await;
    let body = json!({
        "label": "box", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": mref, "evidence": {"contour": contour}
    });

    // Missing instance_id on THAT fresh frame (even if mode_info still reports old instance) -> MEASUREMENT_REF_STALE.
    let missing_frame_inst = StaticModeSource {
        instance_id: Some("prov-1".into()),
        frame_instance_id: None,
        model_generation: Some(0),
        detections: json!([{"name": "box", "score": 0.95, "box_norm": box_norm}]),
        frame_id: 25,
    };
    let r = grasp::dry_run_task(&sc.sup, &missing_frame_inst, &body).await.fields();
    assert_eq!(r["reachable"], json!(false));
    assert_eq!(r["code"], json!("MEASUREMENT_REF_STALE"));

    // Restarted provider reported on THAT fresh frame (even if cached mode_info was stale) -> MEASUREMENT_REF_STALE.
    let restarted_frame = StaticModeSource {
        instance_id: Some("prov-1".into()),
        frame_instance_id: Some("prov-2".into()),
        model_generation: Some(0),
        detections: json!([{"name": "box", "score": 0.95, "box_norm": box_norm}]),
        frame_id: 26,
    };
    let r2 = grasp::dry_run_task(&sc.sup, &restarted_frame, &body).await.fields();
    assert_eq!(r2["reachable"], json!(false));
    assert_eq!(r2["code"], json!("MEASUREMENT_REF_STALE"));

    // Changed model_generation reported on THAT fresh frame -> MEASUREMENT_REF_STALE.
    let changed_gen = StaticModeSource {
        instance_id: Some("prov-1".into()),
        frame_instance_id: Some("prov-1".into()),
        model_generation: Some(9),
        detections: json!([{"name": "box", "score": 0.95, "box_norm": box_norm}]),
        frame_id: 27,
    };
    let r3 = grasp::dry_run_task(&sc.sup, &changed_gen, &body).await.fields();
    assert_eq!(r3["reachable"], json!(false));
    assert_eq!(r3["code"], json!("MEASUREMENT_REF_STALE"));
}

#[test]
fn item_m3_union_sweep_catches_overhang_outside_measured_rectangle() {
    use armd::grasp_select::candidates::{sweep_hits_union, CollisionPrism};
    use armd::grasp_select::snapshot::ToolVolumes;

    // Measured rectangle is 40x40 mm around (0.27, 0.0), while the single-view silhouette has a
    // 35 mm overhang extending to y = +0.055 m (outside the measured rectangle).
    let mv_rect = rect_poly([0.27, 0.0], 0.040, 0.040, 0.0);
    let overhang_poly = vec![
        [0.25, -0.020],
        [0.29, -0.020],
        [0.29, 0.055],
        [0.25, 0.055],
    ];
    let narrowed_only = CollisionPrism::union(std::slice::from_ref(&mv_rect), 0.0, 0.08, 0.002);
    let union_polys = [overhang_poly, mv_rect.clone()];
    let union_prism = CollisionPrism::union(&union_polys, 0.0, 0.08, 0.002);

    // Finger descending at y = +0.045 m (open width 0.08 m -> fingers at y = ±0.04 m around TCP).
    let tool = ToolVolumes::b601dm_assumed(0.08, 0.075);
    let r_down = grasp::look_down(&kinematics::IDENTITY);
    let pre = Pose::new(r_down, [0.27, 0.0, 0.14]);
    let grasp_p = Pose::new(r_down, [0.27, 0.0, 0.03]);
    let mut t1 = 0usize;
    let mut t2 = 0usize;
    assert!(
        sweep_hits_union(&tool, 0.08, &pre, &grasp_p, &narrowed_only, &mut t1).is_none(),
        "narrowed-only prism misses the overhang"
    );
    assert!(
        sweep_hits_union(&tool, 0.08, &pre, &grasp_p, &union_prism, &mut t2).is_some(),
        "union prism MUST catch the overhang outside the measured rectangle"
    );
}

#[tokio::test]
async fn item_m4_and_m6_table_mismatch_fallback_published_on_dry_run_and_live_action() {
    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.040);

    // Fitted plane differs from configured table_z_m by +8 mm (> 5 mm) -> fallback `table_mismatch`.
    let ref_tm = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.040, 0.0, box_norm, |rec| {
        rec.table_plane_z_at_object_m = Some(rec.table_z_m + 0.008);
        rec.table_plane_offset_mm = Some(8.0);
    }).await;

    let body = json!({
        "label": "box",
        "box_norm": box_norm,
        "dry_run": true,
        "strategy": "legacy",
        "measurement_ref": ref_tm,
        "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
    });
    let res = dry(&sc, &body).await;
    assert_eq!(res["reachable"], json!(true), "table_mismatch should fall back cleanly: {res:?}");
    assert_eq!(res["evidence_from"], json!("single_view"));
    let reason = res["multiview_fallback_reason"].as_str().expect("fallback reason");
    assert!(reason.contains("table_mismatch"), "expected table_mismatch, got: {reason}");

    // Rule 1: Quality fallback NEVER skips or weakens the fresh-target gate!
    // If the target moved/disappeared on the fallback path, BOTH dry-run and live start MUST refuse
    // with MEASUREMENT_REF_TARGET_MOVED BEFORE any gripper or arm command.
    let moved_fallback_src = Arc::new(ScriptedSource {
        instance_id: Some("prov-1".into()),
        detections: json!([]),
        frame_id: 29,
    });
    let dry_moved = grasp::dry_run_task(&sc.sup, moved_fallback_src.as_ref(), &body).await.fields();
    assert_eq!(dry_moved["reachable"], json!(false));
    assert_eq!(dry_moved["code"], json!("MEASUREMENT_REF_TARGET_MOVED"));

    let live_body = json!({
        "label": "box",
        "box_norm": box_norm,
        "strategy": "legacy",
        "measurement_ref": ref_tm,
        "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
    });
    let stamp_moved = sc.sup.inner().read().await.current_admission_stamp();
    let err_moved = grasp::start(&sc.sup, stamp_moved, moved_fallback_src, &live_body).await.unwrap_err();
    assert_eq!(err_moved.code.as_deref(), Some("MEASUREMENT_REF_TARGET_MOVED"));
    assert!(
        sc.sup.inner().read().await.last_action.is_none(),
        "fallback path with moved object must refuse before any gripper or arm command"
    );

    // When target IS present at the measured footprint, fallback path passes the gate and
    // publishes `evidence_from` and `multiview_fallback_reason` on live ActionStatus (M6).
    let live_src = Arc::new(ScriptedSource {
        instance_id: Some("prov-1".into()),
        detections: json!([{"name": "box", "score": 0.95, "box_norm": box_norm}]),
        frame_id: 30,
    });
    let stamp = sc.sup.inner().read().await.current_admission_stamp();
    let (id, _) = grasp::start(&sc.sup, stamp, live_src, &live_body).await.expect("live fallback starts when target is verified");
    tokio::time::sleep(Duration::from_millis(80)).await;
    let status = sc.sup.inner().read().await.last_action.clone().expect("action recorded");
    assert_eq!(status.id, id);
    assert_eq!(status.evidence_from.as_deref(), Some("single_view"));
    assert!(
        status.multiview_fallback_reason.as_deref().unwrap_or("").contains("table_mismatch"),
        "live ActionStatus must publish multiview_fallback_reason: {:?}",
        status.multiview_fallback_reason
    );
}

#[tokio::test]
async fn redesign_rule2_collision_volumes_with_measurement_are_superset_of_single_view() {
    use armd::grasp_select::candidates::CollisionPrism;
    use armd::grasp_select::feasibility::CarriedObjectBox;
    use armd::grasp_select::snapshot;
    const TOP_MARGIN_M: f64 = 0.003;

    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.34]);
    let sc = make_scene(q).await;
    // Low measured object (34 mm banana, BELOW DEFAULT_HEIGHT_M[1] = 60 mm!) with a narrower
    // measured rectangle than the single-view silhouette.
    let sv_poly = rect_poly([0.27, 0.0], 0.140, 0.055, 25.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &sv_poly, 0.034);
    let mref = insert_record(&sc, "banana", [0.27, 0.0], 0.032, 0.100, 0.034, 25.0, box_norm, |_| {}).await;

    let stamp = sc.sup.inner().read().await.current_admission_stamp();
    let sv_body = json!({
        "label": "banana", "box_norm": box_norm, "strategy": "adaptive",
        "evidence": {"contour": contour}
    });
    let mv_body = json!({
        "label": "banana", "box_norm": box_norm, "strategy": "adaptive",
        "measurement_ref": mref, "evidence": {"contour": contour}
    });
    let (sv_t, mv_t) = {
        let inner = sc.sup.inner().read().await;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
            &inner,
            stamp,
            Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        );
        let p_sv = grasp::prepare_from_snapshot(&snap, &sv_body, stamp.estop_epoch).unwrap();
        let p_mv = grasp::prepare_from_snapshot_with_evidence(&snap, sc.sup.multiview_evidence(), &mv_body, stamp.estop_epoch).unwrap();
        (
            snapshot::target(&p_sv.adaptive.unwrap().snapshot).unwrap(),
            snapshot::target(&p_mv.adaptive.unwrap().snapshot).unwrap(),
        )
    };
    assert_eq!(sv_t.evidence_from, "single_view");
    assert_eq!(mv_t.evidence_from, "multiview");
    // Measured height is ~34 mm (< default 60 mm), yet collision_height_hi_m >= single-view 60 mm!
    assert!(mv_t.height[1] < sv_t.height[1], "test requires measured height < single-view height");
    assert!(
        mv_t.collision_height_hi_m >= sv_t.height[1] - 1e-12,
        "collision height must never shrink: mv={} sv={}",
        mv_t.collision_height_hi_m,
        sv_t.height[1]
    );
    assert!(mv_t.collision_hard_error_m >= sv_t.hard_error_m - 1e-12);

    // 1) CollisionPrism(mv) ⊇ CollisionPrism(sv) over dense 3D grid around the single-view prism.
    let sv_prism = CollisionPrism::union(
        &sv_t.collision_polys,
        sv_t.table_z - 1.0,
        sv_t.table_z + sv_t.collision_height_hi_m + TOP_MARGIN_M,
        sv_t.collision_hard_error_m,
    );
    let mv_prism = CollisionPrism::union(
        &mv_t.collision_polys,
        mv_t.table_z - 1.0,
        mv_t.table_z + mv_t.collision_height_hi_m + TOP_MARGIN_M,
        mv_t.collision_hard_error_m,
    );
    let mut sv_inside = 0usize;
    for ix in -12..=12 {
        for iy in -12..=12 {
            for iz in 0..=10 {
                let p = [
                    0.27 + ix as f64 * 0.010,
                    iy as f64 * 0.010,
                    sv_t.table_z + iz as f64 * 0.008,
                ];
                if sv_prism.contains(&p) {
                    sv_inside += 1;
                    assert!(
                        mv_prism.contains(&p),
                        "CollisionPrism(mv) missed point {p:?} inside CollisionPrism(sv)"
                    );
                }
            }
        }
    }
    assert!(sv_inside > 50, "sanity check: sampled {sv_inside} interior points");

    // 2) ObjectBox(mv) ⊇ ObjectBox(sv): every corner of sv_box lies inside mv_box.
    let grasp_pose = Pose::new(grasp::look_down(&kinematics::IDENTITY), [0.27, 0.0, sv_t.table_z + 0.02]);
    let sv_box = CarriedObjectBox::from_target_grasp(&sv_t, &grasp_pose);
    let mv_box = CarriedObjectBox::from_target_grasp(&mv_t, &grasp_pose);
    assert_eq!(sv_box.axes_tcp, mv_box.axes_tcp, "carried_axis preserved so OBB frames match");
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                let mut corner = sv_box.center_tcp;
                for i in 0..3 {
                    corner[i] += sx * sv_box.half[0] * sv_box.axes_tcp[i][0]
                        + sy * sv_box.half[1] * sv_box.axes_tcp[i][1]
                        + sz * sv_box.half[2] * sv_box.axes_tcp[i][2];
                }
                let d = kinematics::sub(&corner, &mv_box.center_tcp);
                for j in 0..3 {
                    let proj = d[0] * mv_box.axes_tcp[0][j]
                        + d[1] * mv_box.axes_tcp[1][j]
                        + d[2] * mv_box.axes_tcp[2][j];
                    assert!(
                        proj.abs() <= mv_box.half[j] + 1e-9,
                        "ObjectBox(mv) missed corner of ObjectBox(sv) along axis {j}: |{proj}| > {}",
                        mv_box.half[j]
                    );
                }
            }
        }
    }

    // 3) No-ref dry-run omits multiview-only fields (Rule 3 parity).
    let no_ref_dry = dry(&sc, &json!({
        "label": "banana", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "evidence": {"contour": contour}
    })).await;
    assert!(no_ref_dry.get("evidence_from").is_none(), "no-ref dry-run must not add evidence_from");
    assert!(no_ref_dry.get("multiview_fallback_reason").is_none());
}

#[test]
fn item_m5_and_sim_a_b_untruncated_height_and_curved_banana_footprint_hit() {
    use armd::grasp::HeightSpan;

    // M5: HeightSpan::from_multiview preserves tall upper bound (0.21 m > 0.13 m) without truncation.
    let span = HeightSpan::from_multiview(0.012, [0.195, 0.210]);
    assert!((span.lo_z - 0.207).abs() < 1e-9);
    assert!((span.hi_z - 0.222).abs() < 1e-9, "upper bound must not be truncated: {}", span.hi_z);
    assert_eq!(span.source, "multiview");

    // Sim (a): curved banana where partial stereo rectangle (length 0.10 m, width 0.036 m) has its
    // centroid shifted 47 mm along the banana from the full 2D box centre -> box-centre ray hits
    // the measured rectangle inflated by measured XY error (PASS), whereas a 90 mm shift FAILS.
    let (c, s) = mounted();
    let cam = CamModel::resolved(&c.arm_model, &s, &c.camera_mount, &armd::camera_orientation::CamView::sensor());
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.34]);
    let pose = c.arm_model.fk(&q);
    let z_mid = s.table_z_m + 0.015;
    let p_curved = cam.to_norm(cam.project(&pose, &[0.27 + 0.047, 0.005, z_mid]).unwrap());
    let banana_box = [
        (p_curved[0] - 0.06).clamp(0.0, 1.0),
        (p_curved[1] - 0.12).clamp(0.0, 1.0),
        (p_curved[0] + 0.06).clamp(0.0, 1.0),
        (p_curved[1] + 0.12).clamp(0.0, 1.0),
    ];
    let ok = grasp::multiview::check_box_against_footprint(
        "banana",
        &banana_box,
        Some(&banana_box),
        [0.27, 0.0],
        0.100,
        0.036,
        0.0,
        s.table_z_m,
        0.030,
        0.007,
        &cam,
        &pose,
    );
    assert!(ok.is_ok(), "curved banana partial stereo centroid offset must pass: {ok:?}");

    let p_moved = cam.to_norm(cam.project(&pose, &[0.27 + 0.095, 0.040, z_mid]).unwrap());
    let moved_box = [
        (p_moved[0] - 0.05).clamp(0.0, 1.0),
        (p_moved[1] - 0.05).clamp(0.0, 1.0),
        (p_moved[0] + 0.05).clamp(0.0, 1.0),
        (p_moved[1] + 0.05).clamp(0.0, 1.0),
    ];
    let err = grasp::multiview::check_box_against_footprint(
        "banana",
        &moved_box,
        Some(&banana_box),
        [0.27, 0.0],
        0.100,
        0.036,
        0.0,
        s.table_z_m,
        0.030,
        0.007,
        &cam,
        &pose,
    );
    assert!(err.is_err(), "genuinely moved banana must be rejected");
}

#[tokio::test]
async fn fix3_item1_strict_capture_time_refuses_cached_reply_50ms_before_settle() {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.040);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.040, 0.0, box_norm, |_| {}).await;

    // Spin up a loopback continuous HTTP detector (`per_request_pipelines: false`) that simulates a
    // cached reply captured 50 ms BEFORE the settle boundary (`t0`), delayed by 150 ms RTT:
    // - age_ms is measured at request arrival (`elapsed_since_t0 + 50 ms`), then delayed 150 ms;
    // - optimistic `received - age_ms` is `t0 + 100 ms` (falsely appears post-settle if wait_ms
    //   is credited against RTT);
    // - strict `policy_captured_at = received - (age_ms + RTT) = t0 - 50 ms` (< settle).
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    assert!(port >= 19000, "ephemeral loopback port {port} should be >= 19000");
    let t0 = Instant::now();
    let det_box = box_norm;
    let srv = tokio::spawn(async move {
        let mut next_fid: u64 = 10;
        while let Ok((mut sock, _)) = listener.accept().await {
            let mut buf = [0u8; 4096];
            let n = sock.read(&mut buf).await.unwrap_or(0);
            let req = String::from_utf8_lossy(&buf[..n]);
            let first_line = req.lines().next().unwrap_or("");
            let body = if first_line.contains("/api/mode") {
                json!({
                    "api_version": 2,
                    "per_request_pipelines": false,
                    "instance_id": "prov-1",
                    "models": {"generation": 0, "swap": {"state": "idle", "generation": 0}, "resident": {"detector": "seg", "depth": null}}
                })
                .to_string()
            } else {
                let age_at_arrival_ms = t0.elapsed().as_millis() as f64 + 50.0;
                tokio::time::sleep(Duration::from_millis(150)).await;
                next_fid += 1;
                json!({
                    "frame_id": next_fid,
                    "age_ms": age_at_arrival_ms,
                    "width": 640,
                    "height": 360,
                    "instance_id": "prov-1",
                    "model_generation": 0,
                    "detections": [{"name": "box", "score": 0.95, "box_norm": det_box}]
                })
                .to_string()
            };
            let resp = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                body.len(),
                body
            );
            let _ = sock.write_all(resp.as_bytes()).await;
        }
    });

    let http_src = Arc::new(grasp::HttpDetectionSource {
        upstream: armd::api::proxy::DetectorUpstream::parse(&format!("http://127.0.0.1:{port}")).unwrap(),
        image_size_px: [640.0, 360.0],
    });
    let live_body = json!({
        "label": "box",
        "box_norm": box_norm,
        "frame_id": 7,
        "strategy": "legacy",
        "measurement_ref": mref,
        "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
    });
    let stamp = sc.sup.inner().read().await.current_admission_stamp();
    let err = grasp::start(&sc.sup, stamp, http_src.clone(), &live_body).await.unwrap_err();
    assert_eq!(err.code.as_deref(), Some("MEASUREMENT_REF_TARGET_MOVED"));
    assert!(
        sc.sup.inner().read().await.last_action.is_none(),
        "cached continuous reply 50 ms before settle must be refused before any command"
    );

    let dry_res = grasp::dry_run_task(
        &sc.sup,
        http_src.as_ref(),
        &json!({
            "label": "box", "box_norm": box_norm, "frame_id": 7, "dry_run": true,
            "strategy": "legacy", "measurement_ref": mref,
            "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
        }),
    )
    .await
    .fields();
    assert_eq!(dry_res["reachable"], json!(false));
    assert_eq!(dry_res["code"], json!("MEASUREMENT_REF_TARGET_MOVED"));
    srv.abort();
}

#[tokio::test]
async fn fix3_item2_geometric_uniqueness_allows_far_same_label_and_refuses_near_or_overlapping() {
    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.34]);
    let sc = make_scene(q).await;
    let cam = &sc.cam;
    let pose = &sc.start;

    // Measured 50x50 mm box at (0.27, 0.0), height 40 mm.
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.040);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.040, 0.0, box_norm, |_| {}).await;
    let body = json!({
        "label": "box", "box_norm": box_norm, "dry_run": true, "strategy": "adaptive",
        "measurement_ref": mref, "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
    });

    // Helper: project a small non-overlapping box centred at a 3D point on mid-height plane.
    let z_mid = sc.setup.table_z_m + 0.020;
    let project_small_box = |xy: [f64; 2], half_n: f64| -> [f64; 4] {
        let p = cam.to_norm(cam.project(pose, &[xy[0], xy[1], z_mid]).unwrap());
        [
            (p[0] - half_n).clamp(0.0, 1.0),
            (p[1] - half_n).clamp(0.0, 1.0),
            (p[0] + half_n).clamp(0.0, 1.0),
            (p[1] + half_n).clamp(0.0, 1.0),
        ]
    };

    // Case 1: Far-away same-label object (55 mm away from centre = 30 mm outside footprint edge,
    // well outside 2× measured error ~16 mm, no box overlap, even though image centre distance is
    // < 0.25 norm!) -> ALLOWED.
    let far_box = project_small_box([0.325, 0.0], 0.01);
    let c_main = grasp::box_centre(&box_norm);
    let c_far = grasp::box_centre(&far_box);
    let norm_dist = (c_far[0] - c_main[0]).hypot(c_far[1] - c_main[1]);
    assert!(norm_dist < 0.25, "test verifies far object works even inside old 0.25 norm radius (dist={norm_dist:.3})");
    assert_eq!(grasp::iou(&box_norm, &far_box), 0.0, "far box must not overlap matched box");
    let far_src = ScriptedSource {
        instance_id: Some("prov-1".into()),
        detections: json!([
            {"name": "box", "score": 0.95, "box_norm": box_norm},
            {"name": "box", "score": 0.90, "box_norm": far_box},
        ]),
        frame_id: 40,
    };
    let r_far = grasp::dry_run_task(&sc.sup, &far_src, &body).await.fields();
    assert_eq!(r_far["reachable"], json!(true), "far-away same-label object must be allowed: {r_far:?}");

    // Case 2: Another same-label detection whose box OVERLAPS the matched box -> REFUSED.
    let overlap_box = [
        box_norm[2] - 0.01,
        box_norm[1],
        (box_norm[2] + 0.08).min(1.0),
        box_norm[3],
    ];
    assert!(grasp::iou(&box_norm, &overlap_box) > 0.0);
    let overlap_src = ScriptedSource {
        instance_id: Some("prov-1".into()),
        detections: json!([
            {"name": "box", "score": 0.95, "box_norm": box_norm},
            {"name": "box", "score": 0.85, "box_norm": overlap_box},
        ]),
        frame_id: 41,
    };
    let r_ov = grasp::dry_run_task(&sc.sup, &overlap_src, &body).await.fields();
    assert_eq!(r_ov["reachable"], json!(false));
    assert_eq!(r_ov["code"], json!("MEASUREMENT_REF_TARGET_MOVED"));

    // Case 3: Non-overlapping same-label detection whose mid-height box-centre ray hits within 2×
    // measured error (~0.008 m -> 2× = 0.016 m; edge at y=0.025, centre at y=0.033 -> 8 mm outside
    // footprint edge, non-overlapping small box) -> REFUSED.
    let near_box = project_small_box([0.27, 0.034], 0.002);
    assert_eq!(grasp::iou(&box_norm, &near_box), 0.0, "near box must be non-overlapping to isolate ray hit");
    let near_src = ScriptedSource {
        instance_id: Some("prov-1".into()),
        detections: json!([
            {"name": "box", "score": 0.95, "box_norm": box_norm},
            {"name": "box", "score": 0.85, "box_norm": near_box},
        ]),
        frame_id: 42,
    };
    let r_near = grasp::dry_run_task(&sc.sup, &near_src, &body).await.fields();
    assert_eq!(r_near["reachable"], json!(false), "ray within 2x measured error must refuse: {r_near:?}");
    assert_eq!(r_near["code"], json!("MEASUREMENT_REF_TARGET_MOVED"));
}

#[tokio::test]
async fn fix3_item3_target_union_height_range_sv_60mm_measured_30mm_catches_off_pad_contact() {
    use armd::grasp_select::candidates::off_pad_contact;
    use armd::grasp_select::snapshot::{self, ToolVolumes};

    let (c, s) = mounted();
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.34]);
    let sc = make_scene(q).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.040, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.035);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.040, 0.050, 0.036, 0.0, box_norm, |rec| {
        rec.height_interval_m = [0.030, 0.042];
    }).await;

    let stamp = sc.sup.inner().read().await.current_admission_stamp();
    let mv_body = json!({
        "label": "box", "box_norm": box_norm, "strategy": "adaptive",
        "measurement_ref": mref,
        "evidence": {"contour": contour, "height_m": [0.060, 0.080]}
    });
    let mv_t = {
        let inner = sc.sup.inner().read().await;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
            &inner,
            stamp,
            Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        );
        let p = grasp::prepare_from_snapshot_with_evidence(&snap, sc.sup.multiview_evidence(), &mv_body, stamp.estop_epoch).unwrap();
        snapshot::target(&p.adaptive.unwrap().snapshot).unwrap()
    };
    assert_eq!(mv_t.evidence_from, "multiview");
    assert!((mv_t.collision_height_lo_m - 0.030).abs() < 1e-6, "lo={}", mv_t.collision_height_lo_m);
    assert!((mv_t.collision_height_hi_m - 0.080).abs() < 1e-6, "hi={}", mv_t.collision_height_hi_m);

    // Finger shank placed horizontally at z = table_z + 0.050 m (above measured [30, 42] mm, below
    // SV lower 60 mm) and at z = table_z + 0.065 m (inside SV [60, 80] mm): both caught!
    let tool = ToolVolumes::b601dm_assumed(0.09, 0.075);
    let max_x = mv_t.collision_polys.iter().flatten().map(|v| v[0]).fold(f64::NEG_INFINITY, f64::max);
    let max_y = mv_t.collision_polys.iter().flatten().map(|v| v[1].abs()).fold(0.0_f64, f64::max);
    let w = (2.0 * max_y - 0.008).max(0.010);
    for z_off in [0.030, 0.050, 0.065] {
        let pose = Pose::new(kinematics::IDENTITY, [max_x + 0.035, 0.0, mv_t.table_z + z_off]);
        assert!(
            off_pad_contact(&tool, &mv_t, &pose, w).is_some(),
            "off_pad_contact must catch vertex in union height range at z_off={z_off:.3} m"
        );
    }
}

#[tokio::test]
async fn fix3_item4_dry_run_and_live_with_ref_refuse_model_switch() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct SwitchCheckSource {
        resident_detector: &'static str,
        box_norm: [f64; 4],
        set_models_calls: AtomicUsize,
    }
    impl DetectionSource for SwitchCheckSource {
        fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(true) }) }
        fn set_inference(&self, _: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
        fn next_frame(&self, _: Option<u64>, _: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
            let dets = grasp::parse_detections(
                &json!([{"name": "box", "score": 0.95, "box_norm": self.box_norm}]),
                [640.0, 360.0],
            );
            Box::pin(async move {
                let now = Instant::now();
                Ok(Some(DetectionFrame {
                    frame_id: 50,
                    captured_at: now,
                    policy_captured_at: Some(now),
                    image_size_px: [640.0, 360.0],
                    detections: dets,
                    depth: None,
                    model_generation: Some(0),
                    instance_id: Some("prov-1".into()),
                }))
            })
        }
        fn trigger_with_focus(
            &self,
            _: &'static [&'static str],
            _: u64,
            _: Option<&grasp::MaskFocus>,
        ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
            self.next_frame(None, 0)
        }
        fn set_models(&self, _: &Value) -> BoxFuture<'_, Result<(u16, Value), String>> {
            self.set_models_calls.fetch_add(1, Ordering::SeqCst);
            Box::pin(async { Ok((200, json!({"generation": 1}))) })
        }
        fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
            let det = self.resident_detector;
            Box::pin(async move {
                let v = json!({
                    "api_version": 2,
                    "per_request_pipelines": true,
                    "instance_id": "prov-1",
                    "models": {
                        "generation": 0,
                        "swap": {"state": "idle", "generation": 0},
                        "resident": {"detector": det, "depth": null},
                        "catalogue": [
                            {"name": "detect", "kind": "detect", "slot": "detector"},
                            {"name": "seg", "kind": "segment", "slot": "detector"}
                        ]
                    }
                });
                Ok(ModeInfo::parse(Some(&v)))
            })
        }
    }

    let (c, mut s) = mounted();
    s.tasks.insert(
        "pick_seg".into(),
        grasp::GraspTask {
            description: None,
            planner: Some(grasp::Planner::Adaptive),
            requires: grasp::TaskRequires::default(),
            models: Some(grasp::TaskModels {
                detector: Some(Some("seg".into())),
                depth: None,
            }),
            overrides: serde_json::Map::new(),
        },
    );
    s.tasks.insert(
        "pick_top_seg".into(),
        grasp::GraspTask {
            description: None,
            planner: Some(grasp::Planner::TopDown),
            requires: grasp::TaskRequires::default(),
            models: Some(grasp::TaskModels {
                detector: Some(Some("seg".into())),
                depth: None,
            }),
            overrides: serde_json::Map::new(),
        },
    );
    let q = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let mut sc = make_scene(q).await;
    sc.sup.inner().write().await.set_grasp_setup(s.clone());
    sc.setup = s;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.040);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.040, 0.0, box_norm, |_| {}).await;

    // Provider currently runs "detect", task wants "seg" -> model switch needed -> refused!
    let src_need_switch = Arc::new(SwitchCheckSource {
        resident_detector: "detect",
        box_norm,
        set_models_calls: AtomicUsize::new(0),
    });
    for (task_name, strat_desc) in [("pick_seg", "adaptive"), ("pick_top_seg", "top_down")] {
        let dry_res = grasp::dry_run_task(
            &sc.sup,
            src_need_switch.as_ref(),
            &json!({
                "label": "box", "box_norm": box_norm, "dry_run": true,
                "task": task_name, "measurement_ref": mref,
                "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
            }),
        )
        .await
        .fields();
        assert_eq!(dry_res["reachable"], json!(false), "{strat_desc} dry-run must be not reachable: {dry_res:?}");
        assert_eq!(dry_res["code"], json!("MEASUREMENT_REF_MODEL_SWITCH"), "{strat_desc}: {dry_res:?}");
        assert_eq!(dry_res["needs_model_switch"], json!(true));
    }

    // Live start must also refuse with MEASUREMENT_REF_MODEL_SWITCH without calling set_models.
    let stamp = sc.sup.inner().read().await.current_admission_stamp();
    let err = grasp::start(
        &sc.sup,
        stamp,
        src_need_switch.clone(),
        &json!({
            "label": "box", "box_norm": box_norm, "task": "pick_seg", "measurement_ref": mref,
            "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
        }),
    )
    .await
    .unwrap_err();
    assert_eq!(err.code.as_deref(), Some("MEASUREMENT_REF_MODEL_SWITCH"));
    assert_eq!(src_need_switch.set_models_calls.load(Ordering::SeqCst), 0, "must not switch models before refusing");
    assert!(sc.sup.inner().read().await.last_action.is_none());

    // Control: when "seg" is ALREADY resident, no model switch is needed -> reachable!
    let src_already_seg = SwitchCheckSource {
        resident_detector: "seg",
        box_norm,
        set_models_calls: AtomicUsize::new(0),
    };
    let dry_ok = grasp::dry_run_task(
        &sc.sup,
        &src_already_seg,
        &json!({
            "label": "box", "box_norm": box_norm, "dry_run": true,
            "task": "pick_seg", "measurement_ref": mref,
            "evidence": {"contour": contour, "height_m": [0.035, 0.045]}
        }),
    )
    .await
    .fields();
    assert_eq!(dry_ok["reachable"], json!(true), "already-loaded model must stay reachable: {dry_ok:?}");
    assert!(dry_ok.get("needs_model_switch").is_none());
}

#[tokio::test]
async fn measurement_ref_commit_fence_checks_recorded_return_pose() {
    use armd::rt_core::requests::actions::{
        install_begin_macro, ActionSnapshot, ActionStamp, OwnerCheckCtx, DEFAULT_ACTION_DEADLINE,
    };
    let (c, s) = mounted();
    let q_rec = solve_camera_down(&c, &s, [0.27, 0.0, 0.30]);
    let sc = make_scene(q_rec).await;
    let poly = rect_poly([0.27, 0.0], 0.050, 0.050, 0.0);
    let (box_norm, contour) = project_box_and_contour(&sc, &poly, 0.120);
    let mref = insert_record(&sc, "box", [0.27, 0.0], 0.050, 0.050, 0.120, 0.0, box_norm, |_| {}).await;
    let body = json!({
        "label": "box", "box_norm": box_norm, "strategy": "legacy",
        "measurement_ref": mref, "evidence": {"contour": contour}
    });

    // Helper: plan with q0 offset `q0_delta` from recorded return pose, wire the commit fence via
    // `apply_measurement_ref_fence`, then apply `live_drift` in the same direction to live joints.
    let run_case = |q0_delta: f32, live_drift: f32| {
        let sc_sup = sc.sup.clone();
        let body = body.clone();
        async move {
            let q_plan0 = q_rec[0] as f32 + q0_delta;
            {
                let mut inner = sc_sup.inner().write().await;
                inner.measured_positions[0] = q_plan0;
                inner.commanded_positions[0] = q_plan0;
            }
            let stamp = sc_sup.inner().read().await.current_admission_stamp();
            let pending = {
                let inner = sc_sup.inner().read().await;
                let snap = ActionSnapshot::from_inner(&inner, stamp, Instant::now() + DEFAULT_ACTION_DEADLINE);
                grasp::prepare_from_snapshot_with_evidence(&snap, sc_sup.multiview_evidence(), &body, stamp.estop_epoch).unwrap()
            };
            let planned = grasp::plan(pending).unwrap();
            let mut inner = sc_sup.inner().write().await;
            let mut spec = grasp::begin_macro_spec(
                &planned, inner.boot_id(), inner.config.dof, inner.config.gripper_index(),
                Instant::now() + Duration::from_secs(30),
            ).unwrap();
            let mut action_stamp = ActionStamp {
                arm: inner.core.id(), boot: inner.boot_id(), admission: stamp,
                config_revision: inner.workspace_revision, calibration_revision: None,
                poses_revision: None, sequences_revision: None, grasp_setup_revision: None,
                gripper_calib_revision: None, power_budget_revision: None,
                parent_generation: 0, deadline: Instant::now() + DEFAULT_ACTION_DEADLINE,
            };
            grasp::apply_measurement_ref_fence(&sc_sup, &planned, &mut spec, Some(&mut action_stamp)).unwrap();
            inner.measured_positions[0] = q_plan0 + live_drift;
            let owner_ctx = OwnerCheckCtx::for_legacy(&inner);
            install_begin_macro(&mut inner, &action_stamp, &owner_ctx, &spec, None, None)
        }
    };

    // q0 +0.03 from recorded pose + live drift +0.02 same direction = 0.05 rad > 0.04 tol -> refuse.
    let err = run_case(0.03, 0.02).await.unwrap_err();
    assert_eq!(err.code, "MEASUREMENT_REF_STALE");
    assert!(sc.sup.inner().read().await.last_action.is_none());

    // q0 +0.01 from recorded pose + live drift +0.02 same direction = 0.03 rad <= 0.04 tol -> pass.
    let action_id = run_case(0.01, 0.02).await.expect("0.01 + 0.02 = 0.03 rad must pass fence");
    assert!(action_id > 0);
}
