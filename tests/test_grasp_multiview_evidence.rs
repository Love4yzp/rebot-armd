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
}

impl DetectionSource for StaticModeSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(false) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async { Ok(None) })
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
    let cam = CamModel::assumed(&inner.config.arm_model, &s, &inner.config.camera_mount);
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
        grasp_setup_revision: inner.grasp_setup_revision,
        gripper_calib_revision: inner.gripper_calib_revision,
        power_budget_revision: inner.power_budget_revision,
        provider_instance_id: Some("prov-1".into()),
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
    let src = StaticModeSource { instance_id: Some("prov-1".into()) };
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
        grasp::prepare_with_evidence(&inner, sc.sup.multiview_evidence(), &live_body, stamp.estop_epoch).unwrap()
    };
    let mut planned = grasp::plan(pending).unwrap();
    // Provider instance mismatch caught in preflight before motion!
    let wrong_prov = StaticModeSource { instance_id: Some("prov-restarted".into()) };
    let pre_err = grasp::preflight(&wrong_prov, &mut planned).await.unwrap_err();
    assert_eq!(err_code(&pre_err), "MEASUREMENT_REF_STALE");

    // Matching provider passes preflight, then workspace_revision bumps before begin_with_stamp.
    planned.mode = None;
    let ok_prov = Arc::new(StaticModeSource { instance_id: Some("prov-1".into()) });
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
