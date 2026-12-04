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
/// Maximum allowed discrepancy (mm) between the fitted table plane at the object and configured
/// `table_z_m` before falling back to single-view with `table_mismatch` (M4).
pub const MAX_TABLE_PLANE_OFFSET_MM: f64 = 5.0;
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
/// Minimum XY footprint-hit tolerance (m) around the measured footprint rectangle for fresh target
/// verification (bounds 2D box-centre vs partial-stereo-cluster offset on curved objects).
pub const MIN_FOOTPRINT_HIT_MARGIN_M: f64 = 0.015;
/// Maximum XY footprint-hit tolerance (m) around the measured footprint rectangle.
pub const MAX_FOOTPRINT_HIT_MARGIN_M: f64 = 0.030;

/// Conservative XY measurement error (m) derived from stereo reprojection RMS and table plane MAD.
pub fn measured_xy_error_m(reproj_rms_px: f64, table_mad_mm: Option<f64>) -> f64 {
    let rms_m = if reproj_rms_px.is_finite() && reproj_rms_px >= 0.0 {
        0.002 * reproj_rms_px.min(4.0)
    } else {
        0.006
    };
    let mad_m = table_mad_mm
        .filter(|m| m.is_finite() && *m >= 0.0)
        .map_or(0.003, |m| m / 1000.0);
    (FOOTPRINT_BOUND_MARGIN_M + rms_m + mad_m).clamp(0.005, 0.015)
}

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
    pub poses_revision: u64,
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

/// Project the 8 corners of a measured 3D bounding box (footprint rectangle × `[base_z,
/// base_z + height_m]`) into normalised image coordinates `[x0, y0, x1, y1]`.
pub fn reprojected_box_norm_from(
    centroid_m: [f64; 2],
    length_m: f64,
    width_m: f64,
    yaw_deg: f64,
    base_z_m: f64,
    height_m: f64,
    cam: &CamModel,
    pose_end: &Pose,
) -> Option<[f64; 4]> {
    let rect = oriented_rect_ccw(centroid_m, length_m, width_m, yaw_deg, 0.0);
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    let mut n = 0usize;
    for z in [base_z_m, base_z_m + height_m] {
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

/// Project the 8 corners of the measured 3D bounding box from `rec`.
pub fn reprojected_box_norm(rec: &MultiviewEvidenceRecord, cam: &CamModel, pose_end: &Pose) -> Option<[f64; 4]> {
    let base_z = rec.table_plane_z_at_object_m.unwrap_or(rec.table_z_m);
    reprojected_box_norm_from(
        rec.centroid_m,
        rec.length_m,
        rec.width_m,
        rec.yaw_deg,
        base_z,
        rec.height_m,
        cam,
        pose_end,
    )
}

/// Check that a detection box `box_norm` viewed from `pose_end` agrees with the measured 3D
/// footprint:
/// 1. 2D agreement against either the reprojected 3D bounding box or `ref_box_norm` (when given);
/// 2. Box-centre ray at measured mid-height hits the measured footprint rectangle inflated by
///    measured XY error (avoids false positives on curved objects whose stereo centroid sits off
///    the full 2D box centre while still catching moved/replaced objects).
#[allow(clippy::too_many_arguments)]
pub fn check_box_against_footprint(
    label: &str,
    box_norm: &[f64; 4],
    ref_box_norm: Option<&[f64; 4]>,
    centroid_m: [f64; 2],
    length_m: f64,
    width_m: f64,
    yaw_deg: f64,
    base_z_m: f64,
    height_m: f64,
    xy_error_m: f64,
    cam: &CamModel,
    pose_end: &Pose,
) -> Result<(), String> {
    let req_c = grasp::box_centre(box_norm);
    let reproj_ok = match reprojected_box_norm_from(
        centroid_m, length_m, width_m, yaw_deg, base_z_m, height_m, cam, pose_end,
    ) {
        Some(rb) => {
            let rc = grasp::box_centre(&rb);
            let shift = (req_c[0] - rc[0]).hypot(req_c[1] - rc[1]);
            let iou = grasp::iou(box_norm, &rb);
            iou >= MIN_REPROJ_IOU && shift <= MAX_BOX_CENTRE_SHIFT_NORM
        }
        None => false,
    };
    let (ref_ok, ref_iou, ref_shift) = match ref_box_norm {
        Some(rb) => {
            let rc = grasp::box_centre(rb);
            let shift = (req_c[0] - rc[0]).hypot(req_c[1] - rc[1]);
            let iou = grasp::iou(box_norm, rb);
            (iou >= MIN_REPROJ_IOU && shift <= MAX_BOX_CENTRE_SHIFT_NORM, iou, shift)
        }
        None => (false, 0.0, 0.0),
    };
    if !reproj_ok && !ref_ok {
        return Err(format!(
            "target '{label}' detection disagrees with measured footprint (ref IoU {ref_iou:.2}, centre shift {ref_shift:.3})"
        ));
    }
    let z_mid = base_z_m + 0.5 * height_m;
    let Some(pt) = cam.plane_point(pose_end, cam.to_px(req_c), z_mid) else {
        return Err(format!(
            "target '{label}' detection ray does not intersect measured mid-height plane"
        ));
    };
    // Footprint-hit test: box-centre ray at mid height must hit the measured footprint inflated by
    // measured error (distance outside the rectangle boundary <= inflate_m).
    let rect = oriented_rect_ccw(centroid_m, length_m, width_m, yaw_deg, 0.0);
    let inflate_m = (xy_error_m + 0.010).clamp(MIN_FOOTPRINT_HIT_MARGIN_M, MAX_FOOTPRINT_HIT_MARGIN_M);
    let dist_outside = crate::grasp_select::geometry::signed_dist(&rect, [pt[0], pt[1]]);
    if !dist_outside.is_finite() || dist_outside > inflate_m {
        return Err(format!(
            "target '{label}' mid-height ray misses measured footprint by {dist_outside:.3} m (limit {inflate_m:.3} m)"
        ));
    }
    Ok(())
}

/// Same footprint-hit + reprojected-box consistency predicate using [`MultiviewEvidence`] (used by
/// the live orchestrator's fresh-frame check before any gripper opening or arm approach).
pub fn check_fresh_detection_against_evidence(
    label: &str,
    box_norm: &[f64; 4],
    ref_box_norm: Option<&[f64; 4]>,
    mv: &MultiviewEvidence,
    cam: &CamModel,
    pose_end: &Pose,
) -> Result<(), String> {
    check_box_against_footprint(
        label,
        box_norm,
        ref_box_norm,
        mv.centroid_m,
        mv.length_m,
        mv.width_m,
        mv.yaw_deg,
        mv.table_base_z_m,
        mv.height_m,
        mv.measured_xy_error_m,
        cam,
        pose_end,
    )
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
        || rec.poses_revision != ctx.poses_revision
        || rec.grasp_setup_revision != ctx.grasp_setup_revision
        || rec.gripper_calib_revision != ctx.gripper_calib_revision
        || rec.power_budget_revision != ctx.power_budget_revision
    {
        return Err(binding_refusal(
            "MEASUREMENT_REF_STALE",
            "workspace, poses, grasp setup, gripper calibration, or power budget changed since multiview measurement".into(),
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
        let base_z = rec.table_plane_z_at_object_m.unwrap_or(rec.table_z_m);
        let xy_err = measured_xy_error_m(rec.reproj_rms_px, rec.table_mad_mm);
        if let Err(msg) = check_box_against_footprint(
            &req.label,
            &req.box_norm,
            Some(&rec.ref_box_norm),
            rec.centroid_m,
            rec.length_m,
            rec.width_m,
            rec.yaw_deg,
            base_z,
            rec.height_m,
            xy_err,
            &ctx.cam,
            &ctx.pose_end,
        ) {
            return Err(binding_refusal("MEASUREMENT_REF_TARGET_MOVED", msg));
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
        if let Some(plane_z) = rec.table_plane_z_at_object_m {
            let off_mm = (plane_z - rec.table_z_m) * 1000.0;
            if !off_mm.is_finite() || off_mm.abs() > MAX_TABLE_PLANE_OFFSET_MM {
                return Err(format!(
                    "table_mismatch: fitted table plane at object differs from table_z_m by {off_mm:+.1} mm (limit ±{MAX_TABLE_PLANE_OFFSET_MM:.1} mm)"
                ));
            }
        } else if let Some(off_mm) = rec.table_plane_offset_mm {
            if !off_mm.is_finite() || off_mm.abs() > MAX_TABLE_PLANE_OFFSET_MM {
                return Err(format!(
                    "table_mismatch: fitted table plane differs from table_z_m by {off_mm:+.1} mm (limit ±{MAX_TABLE_PLANE_OFFSET_MM:.1} mm)"
                ));
            }
        }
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
    let table_base_z_m = rec.table_plane_z_at_object_m.unwrap_or(rec.table_z_m);
    let xy_err = measured_xy_error_m(rec.reproj_rms_px, rec.table_mad_mm);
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
        table_base_z_m,
        measured_xy_error_m: xy_err,
        footprint_poly,
        reproj_rms_px: rec.reproj_rms_px,
        views_used: rec.views_used,
        footprint_source: rec.footprint_source,
        footprint_method: rec.footprint_method,
        provider_instance_id: rec.provider_instance_id,
        ref_box_norm: rec.ref_box_norm,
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
