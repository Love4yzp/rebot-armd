//! Multiview `measurement_ref` parsing, binding verification, quality gating, and pre-motion
//! recheck shared across REST dry-run, WS dry-run, and live WS grasp preparation.

use std::time::Instant;

use serde_json::{json, Value};

use crate::grasp::{self, CamModel, GraspRequest};
use crate::grasp_select::multiview::{
    oriented_rect_ccw, MultiviewEvidence, MultiviewResolution, FOOTPRINT_BOUND_MARGIN_M,
};
use crate::kinematics::Pose;
use crate::measure_multiview::evidence_store::{
    max_arm_joint_diff, MultiviewEvidenceRecord, MultiviewEvidenceStore, RETURN_JOINT_TOL_RAD,
};
use crate::motion::MotionError;
use crate::supervisor::ArmError;

/// Maximum reprojection RMS (px) accepted by the multiview geometry quality gate.
pub const MAX_REPROJ_RMS_PX: f64 = 2.5;
/// Maximum fitted table plane MAD (mm) accepted by the multiview geometry quality gate.
pub const MAX_TABLE_MAD_MM: f64 = 6.0;
/// Maximum calibrated table check median residual (mm) when no table plane was fitted.
pub const MAX_TABLE_CHECK_MEDIAN_MM: f64 = 10.0;
/// Minimum triangulated points for multiview evidence to pass the quality gate.
pub const MIN_MULTIVIEW_POINTS: usize = 6;
/// Minimum top-band points when `footprint_method == "top_band"`.
pub const MIN_TOP_BAND_POINTS: usize = 8;
/// Minimum IoU between the grasp request's `box_norm` and the reprojected measured 3D box (or
/// `ref_box_norm`) to confirm the object did not move between measurement and grasp.
pub const MIN_REPROJ_IOU: f64 = 0.25;
/// Maximum normalised image-centre shift between request `box_norm` and `ref_box_norm` /
/// reprojected 3D box centre before refusing with `MEASUREMENT_REF_TARGET_MOVED`.
pub const MAX_BOX_CENTRE_SHIFT_NORM: f64 = 0.12;
/// Maximum base-frame XY centre shift (m) between request box ray at mid-height and measured
/// centroid before refusing with `MEASUREMENT_REF_TARGET_MOVED`.
pub const MAX_CENTROID_SHIFT_M: f64 = 0.045;

/// Parse optional `measurement_ref` from a `/api/v1/action/grasp` request body.
pub fn parse_measurement_ref(body: &Value) -> Result<Option<String>, MotionError> {
    match body.get("measurement_ref") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) if !s.is_empty() && s.len() <= 128 => Ok(Some(s.clone())),
        Some(_) => Err(MotionError::InvalidCommand(
            "measurement_ref must be a non-empty string of at most 128 bytes".into(),
        )),
    }
}

/// Live supervisor/snapshot authority and arm-state context against which a `measurement_ref` is
/// verified at grasp preparation and again before motion admission.
#[derive(Debug, Clone)]
pub struct BindingContext {
    pub boot_id: u64,
    pub epoch: u64,
    /// Active lease generation of the requesting connection (live grasp) or the supervisor's
    /// active lease (dry-run; `None` only when no lease is active on dry-run).
    pub lease_generation: Option<u64>,
    pub workspace_revision: u64,
    pub calibration_revision: u64,
    pub grasp_setup_revision: u64,
    pub gripper_calib_revision: u64,
    pub power_budget_revision: u64,
    pub arm_joints: Vec<f32>,
    pub arm_dof: usize,
    pub pose_end: Pose,
    pub cam: CamModel,
}

fn binding_refusal(code: &str, message: String) -> ArmError {
    let br = crate::grasp_select::BestRefusal {
        candidate_id: None,
        phase: "evidence".into(),
        code: code.into(),
        message: message.clone(),
        value: None,
        bound: None,
    };
    ArmError::Detailed {
        status: 422,
        code: code.into(),
        message,
        details: Box::new(json!({
            "failing_phase": "evidence",
            "outcome": "infeasible",
            "best_refusal": br.to_json(),
        })),
    }
}

/// Project the 8 corners of the measured 3D bounding box (footprint rectangle × `[table_z,
/// table_z + height_m]`) into normalised image coordinates `[x0, y0, x1, y1]`.
pub fn reprojected_box_norm(rec: &MultiviewEvidenceRecord, cam: &CamModel, pose_end: &Pose) -> Option<[f64; 4]> {
    let rect = oriented_rect_ccw(rec.centroid_m, rec.length_m, rec.width_m, rec.yaw_deg, 0.0);
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    let mut n = 0usize;
    for z in [rec.table_z_m, rec.table_z_m + rec.height_m] {
        for c in &rect {
            if let Some(px) = cam.project(pose_end, &[c[0], c[1], z]) {
                let p = cam.to_norm(px);
                lo[0] = lo[0].min(p[0]);
                lo[1] = lo[1].min(p[1]);
                hi[0] = hi[0].max(p[0]);
                hi[1] = hi[1].max(p[1]);
                n += 1;
            }
        }
    }
    if n < 4 {
        return None;
    }
    let out = [
        lo[0].clamp(0.0, 1.0),
        lo[1].clamp(0.0, 1.0),
        hi[0].clamp(0.0, 1.0),
        hi[1].clamp(0.0, 1.0),
    ];
    (out[2] > out[0] && out[3] > out[1]).then_some(out)
}

/// Hard binding verification (refusal before motion on any stale/mismatched/moved/ambiguous ref).
pub fn verify_binding(
    rec: &MultiviewEvidenceRecord,
    request: Option<&GraspRequest>,
    ctx: &BindingContext,
    now: Instant,
) -> Result<(), ArmError> {
    if rec.boot_id != ctx.boot_id {
        return Err(binding_refusal(
            "MEASUREMENT_REF_STALE",
            "measurement_ref belongs to an earlier armd boot".into(),
        ));
    }
    if now.saturating_duration_since(rec.captured_at) > rec.max_age {
        return Err(binding_refusal(
            "MEASUREMENT_REF_EXPIRED",
            format!(
                "measurement_ref expired (age {:.1} s > {:.1} s)",
                now.saturating_duration_since(rec.captured_at).as_secs_f64(),
                rec.max_age.as_secs_f64()
            ),
        ));
    }
    if rec.epoch != ctx.epoch {
        return Err(binding_refusal(
            "MEASUREMENT_REF_STALE",
            format!(
                "safety epoch changed since measurement (measured {}, current {})",
                rec.epoch, ctx.epoch
            ),
        ));
    }
    if let Some(cur_lease) = ctx.lease_generation {
        if rec.lease_generation != 0 && cur_lease != rec.lease_generation {
            return Err(binding_refusal(
                "MEASUREMENT_REF_STALE",
                format!(
                    "control lease changed since measurement (measured gen {}, current {})",
                    rec.lease_generation, cur_lease
                ),
            ));
        }
    }
    if rec.calibration_revision != ctx.calibration_revision {
        return Err(binding_refusal(
            "MEASUREMENT_REF_STALE",
            "calibration changed since multiview measurement".into(),
        ));
    }
    if rec.workspace_revision != ctx.workspace_revision
        || rec.grasp_setup_revision != ctx.grasp_setup_revision
        || rec.gripper_calib_revision != ctx.gripper_calib_revision
        || rec.power_budget_revision != ctx.power_budget_revision
    {
        return Err(binding_refusal(
            "MEASUREMENT_REF_STALE",
            "workspace, grasp setup, gripper calibration, or power budget changed since multiview measurement".into(),
        ));
    }
    if !rec.unique_same_label_all_views {
        return Err(binding_refusal(
            "MEASUREMENT_REF_AMBIGUOUS",
            "multiview measurement had ambiguous same-label detections across views".into(),
        ));
    }
    let Some(diff) = max_arm_joint_diff(&ctx.arm_joints, &rec.return_joints, ctx.arm_dof) else {
        return Err(binding_refusal(
            "MEASUREMENT_REF_STALE",
            "arm joints unavailable to verify multiview return pose".into(),
        ));
    };
    if diff > RETURN_JOINT_TOL_RAD {
        return Err(binding_refusal(
            "MEASUREMENT_REF_STALE",
            format!(
                "arm moved {:.3} rad away from multiview return pose (limit {:.3} rad)",
                diff, RETURN_JOINT_TOL_RAD
            ),
        ));
    }
    if let Some(req) = request {
        if !req.label.eq_ignore_ascii_case(&rec.label) {
            return Err(binding_refusal(
                "MEASUREMENT_REF_MISMATCH",
                format!(
                    "grasp label '{}' does not match measured label '{}'",
                    req.label, rec.label
                ),
            ));
        }
        // Fresh detection agreement against both the reprojected 3D footprint and the measurement's
        // reference view box.
        let req_c = grasp::box_centre(&req.box_norm);
        let ref_c = grasp::box_centre(&rec.ref_box_norm);
        let ref_shift = (req_c[0] - ref_c[0]).hypot(req_c[1] - ref_c[1]);
        let ref_iou = grasp::iou(&req.box_norm, &rec.ref_box_norm);
        let reproj_ok = match reprojected_box_norm(rec, &ctx.cam, &ctx.pose_end) {
            Some(rb) => {
                let rc = grasp::box_centre(&rb);
                let shift = (req_c[0] - rc[0]).hypot(req_c[1] - rc[1]);
                let iou = grasp::iou(&req.box_norm, &rb);
                iou >= MIN_REPROJ_IOU && shift <= MAX_BOX_CENTRE_SHIFT_NORM
            }
            None => false,
        };
        let ref_ok = ref_iou >= MIN_REPROJ_IOU && ref_shift <= MAX_BOX_CENTRE_SHIFT_NORM;
        if !reproj_ok && !ref_ok {
            return Err(binding_refusal(
                "MEASUREMENT_REF_TARGET_MOVED",
                format!(
                    "target '{}' detection disagrees with measured footprint (ref IoU {:.2}, centre shift {:.3})",
                    req.label, ref_iou, ref_shift
                ),
            ));
        }
        // Also check base-frame XY centre at measured mid-height against measured XY centroid.
        let z_mid = rec.table_z_m + 0.5 * rec.height_m;
        if let Some(pt) = ctx.cam.plane_point(&ctx.pose_end, ctx.cam.to_px(req_c), z_mid) {
            let dxy = (pt[0] - rec.centroid_m[0]).hypot(pt[1] - rec.centroid_m[1]);
            let tol = MAX_CENTROID_SHIFT_M.max(0.5 * rec.length_m);
            if dxy > tol {
                return Err(binding_refusal(
                    "MEASUREMENT_REF_TARGET_MOVED",
                    format!(
                        "target '{}' shifted {:.3} m from measured XY centroid (limit {:.3} m)",
                        req.label, dxy, tol
                    ),
                ));
            }
        }
    }
    Ok(())
}

/// Evaluate geometry quality gates on a bound measurement record.
/// Returns `Ok(())` when the measurement is strong enough to narrow target geometry, or
/// `Err(reason)` when the caller should discard multiview and fall back to single-view.
pub fn check_quality_gates(rec: &MultiviewEvidenceRecord) -> Result<(), String> {
    if rec.views_used < 2 {
        return Err(format!("insufficient_view_support: views_used {} < 2", rec.views_used));
    }
    if rec.n_points < MIN_MULTIVIEW_POINTS {
        return Err(format!(
            "insufficient_points: n_points {} < {MIN_MULTIVIEW_POINTS}",
            rec.n_points
        ));
    }
    if !rec.reproj_rms_px.is_finite() || rec.reproj_rms_px > MAX_REPROJ_RMS_PX {
        return Err(format!(
            "reproj_residual_high: {:.2} px > {MAX_REPROJ_RMS_PX:.1} px",
            rec.reproj_rms_px
        ));
    }
    if rec.table_plane_fitted {
        if let Some(mad) = rec.table_mad_mm {
            if !mad.is_finite() || mad > MAX_TABLE_MAD_MM {
                return Err(format!(
                    "table_fit_weak: table_plane mad {mad:.2} mm > {MAX_TABLE_MAD_MM:.1} mm"
                ));
            }
        }
    } else if let Some(med) = rec.table_check_median_abs_mm {
        if !med.is_finite() || med > MAX_TABLE_CHECK_MEDIAN_MM {
            return Err(format!(
                "table_fit_weak: table_check median_abs {med:.2} mm > {MAX_TABLE_CHECK_MEDIAN_MM:.1} mm"
            ));
        }
    }
    if rec.footprint_method == "top_band" && rec.n_top_band_points < MIN_TOP_BAND_POINTS {
        return Err(format!(
            "insufficient_top_band_support: n_top_band_points {} < {MIN_TOP_BAND_POINTS}",
            rec.n_top_band_points
        ));
    }
    if rec.footprint_method == "mid_height" && rec.footprint_views < 2 {
        return Err(format!(
            "insufficient_footprint_views: footprint_views {} < 2",
            rec.footprint_views
        ));
    }
    if !rec.height_m.is_finite() || !(0.005..=0.45).contains(&rec.height_m) {
        return Err(format!("height_out_of_range: {:.4} m", rec.height_m));
    }
    if !rec.width_m.is_finite()
        || !rec.length_m.is_finite()
        || rec.width_m < 0.008
        || rec.length_m < rec.width_m - 1e-4
        || rec.length_m > 0.45
    {
        return Err(format!(
            "footprint_dimensions_invalid: width {:.4} m, length {:.4} m",
            rec.width_m, rec.length_m
        ));
    }
    if rec.footprint_source == "stereo_points"
        && rec.width_confidence == "low"
        && rec.n_points < 15
    {
        return Err("weak_footprint_source: low-confidence stereo_points with < 15 points".into());
    }
    Ok(())
}

/// Resolve an optional `measurement_ref` in shared grasp preparation:
/// - `None` ref -> `Ok(MultiviewResolution::None)`
/// - invalid/stale/expired/wrong-label/moved/ambiguous ref -> `Err(ArmError)` (refusal before motion)
/// - weak quality gates -> `Ok(MultiviewResolution::Fallback { reason })` (replan single-view)
/// - passed -> `Ok(MultiviewResolution::Applied(MultiviewEvidence))`
pub fn resolve(
    store: &MultiviewEvidenceStore,
    measurement_ref: Option<&str>,
    request: &GraspRequest,
    ctx: &BindingContext,
) -> Result<MultiviewResolution, ArmError> {
    let Some(ref_id) = measurement_ref else {
        return Ok(MultiviewResolution::None);
    };
    let Some(rec) = store.get(ref_id) else {
        return Err(binding_refusal(
            "MEASUREMENT_REF_INVALID",
            format!("unknown or evicted measurement_ref '{ref_id}'"),
        ));
    };
    verify_binding(&rec, Some(request), ctx, Instant::now())?;
    if let Err(reason) = check_quality_gates(&rec) {
        return Ok(MultiviewResolution::Fallback { reason });
    }
    let footprint_poly = oriented_rect_ccw(
        rec.centroid_m,
        rec.length_m,
        rec.width_m,
        rec.yaw_deg,
        FOOTPRINT_BOUND_MARGIN_M,
    );
    Ok(MultiviewResolution::Applied(MultiviewEvidence {
        measurement_ref: rec.measurement_ref,
        height_m: rec.height_m,
        height_interval_m: rec.height_interval_m,
        centroid_m: rec.centroid_m,
        width_m: rec.width_m,
        length_m: rec.length_m,
        yaw_deg: rec.yaw_deg,
        yaw_determinate: rec.yaw_determinate,
        table_z_m: rec.table_z_m,
        footprint_poly,
        reproj_rms_px: rec.reproj_rms_px,
        views_used: rec.views_used,
        footprint_source: rec.footprint_source,
        footprint_method: rec.footprint_method,
        provider_instance_id: rec.provider_instance_id,
    }))
}

/// Re-check binding immediately before motion admission (`begin_executor_inner` / `begin_with_stamp`)
/// so expiry, revision drift, epoch/lease change, or arm movement during planning is rejected
/// before any motion begins.
pub fn recheck_before_motion(
    store: &MultiviewEvidenceStore,
    measurement_ref: Option<&str>,
    ctx: &BindingContext,
) -> Result<(), ArmError> {
    let Some(ref_id) = measurement_ref else {
        return Ok(());
    };
    let Some(rec) = store.get(ref_id) else {
        return Err(binding_refusal(
            "MEASUREMENT_REF_INVALID",
            format!("measurement_ref '{ref_id}' is no longer present before motion admission"),
        ));
    };
    verify_binding(&rec, None, ctx, Instant::now())
}
