//! Server-held multiview measurement evidence records (`measurement_ref`) bound to the arm's
//! boot, lease, safety epoch, configuration revisions, target identity, and settled return pose.
//!
//! Off-RT sidecar store on `ArmSupervisor` (never locked on `armd-control`).

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::grasp::{self, CamModel, Detection};
use crate::kinematics::Pose;

/// Maximum retained multiview measurement records per supervisor instance.
pub const MAX_RECORDS: usize = 16;
/// Default validity window of a published `measurement_ref` (s).
pub const DEFAULT_MAX_AGE_S: f64 = 60.0;
/// Maximum arm-joint deviation (rad) from the measurement's settled return pose allowed at
/// publication and at grasp admission.
pub const RETURN_JOINT_TOL_RAD: f32 = 0.04;
/// Base vertical half-margin (m) added to the stereo height estimate to form the bounded
/// `[lo, hi]` height interval.
pub const HEIGHT_BASE_HALF_MARGIN_M: f64 = 0.005;
/// Minimum/maximum half-margin (m) for the bounded height interval.
pub const HEIGHT_HALF_MARGIN_MIN_M: f64 = 0.006;
pub const HEIGHT_HALF_MARGIN_MAX_M: f64 = 0.025;

/// Server-held binding and geometry record published by `measure_multiview` after a successful
/// measurement and return-to-start settle.
#[derive(Debug, Clone)]
pub struct MultiviewEvidenceRecord {
    pub measurement_ref: String,
    pub action_id: u64,
    pub boot_id: u64,
    pub lease_generation: u64,
    pub epoch: u64,
    pub workspace_revision: u64,
    pub calibration_revision: u64,
    pub poses_revision: u64,
    pub grasp_setup_revision: u64,
    pub gripper_calib_revision: u64,
    pub power_budget_revision: u64,
    pub provider_instance_id: Option<String>,
    /// Provider `model_generation` reported uniformly across all measurement views, when present.
    pub model_generation: Option<u64>,
    pub label: String,
    pub orig_box_norm: Option<[f64; 4]>,
    pub orig_frame_id: Option<u64>,
    pub ref_box_norm: [f64; 4],
    pub ref_frame_id: u64,
    pub captured_at: Instant,
    pub max_age: Duration,
    pub reference_joints: Vec<f32>,
    pub return_joints: Vec<f32>,
    pub return_pose: Pose,
    pub cam: CamModel,
    pub table_z_m: f64,
    pub unique_same_label_all_views: bool,
    // Measured geometry & quality diagnostics
    pub height_m: f64,
    pub height_interval_m: [f64; 2],
    pub centroid_m: [f64; 2],
    pub width_m: f64,
    pub length_m: f64,
    pub yaw_deg: f64,
    pub yaw_determinate: bool,
    pub top_z_m: f64,
    pub views_used: usize,
    pub footprint_views: usize,
    pub n_points: usize,
    pub n_top_points: usize,
    pub n_top_band_points: usize,
    pub reproj_rms_px: f64,
    pub footprint_source: String,
    pub footprint_method: String,
    pub length_confidence: String,
    pub width_confidence: String,
    pub table_plane_fitted: bool,
    pub table_plane_z_at_object_m: Option<f64>,
    pub table_plane_offset_mm: Option<f64>,
    pub table_mad_mm: Option<f64>,
    pub table_check_median_abs_mm: Option<f64>,
}

/// Bounded off-RT store of published [`MultiviewEvidenceRecord`]s.
pub struct MultiviewEvidenceStore {
    records: Mutex<VecDeque<MultiviewEvidenceRecord>>,
    seq: AtomicU64,
    nonce: u64,
}

impl Default for MultiviewEvidenceStore {
    fn default() -> Self {
        Self::new()
    }
}

impl MultiviewEvidenceStore {
    pub fn new() -> Self {
        let now_ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos() as u64);
        let pid = u64::from(std::process::id());
        let nonce = now_ns ^ (pid.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        Self {
            records: Mutex::new(VecDeque::with_capacity(MAX_RECORDS)),
            seq: AtomicU64::new(1),
            nonce,
        }
    }

    pub fn next_ref(&self, boot_id: u64, action_id: u64) -> String {
        let seq = self.seq.fetch_add(1, Ordering::Relaxed);
        let tag = (self.nonce ^ boot_id ^ seq.wrapping_mul(0x517c_c1b7_2722_0a95)) & 0xffff_ffff;
        format!("mv-{action_id}-{seq}-{tag:08x}")
    }

    pub fn insert(&self, record: MultiviewEvidenceRecord) -> String {
        let key = record.measurement_ref.clone();
        let mut guard = self.records.lock().unwrap_or_else(|e| e.into_inner());
        guard.retain(|r| r.measurement_ref != key);
        if guard.len() >= MAX_RECORDS {
            guard.pop_front();
        }
        guard.push_back(record);
        key
    }

    pub fn get(&self, measurement_ref: &str) -> Option<MultiviewEvidenceRecord> {
        let guard = self.records.lock().unwrap_or_else(|e| e.into_inner());
        guard
            .iter()
            .rev()
            .find(|r| r.measurement_ref == measurement_ref)
            .cloned()
    }

    /// Backdate a stored record's `captured_at` (or override its `max_age`) for deterministic
    /// expiry tests.
    pub fn set_captured_at(&self, measurement_ref: &str, captured_at: Instant) -> bool {
        let mut guard = self.records.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(rec) = guard.iter_mut().find(|r| r.measurement_ref == measurement_ref) {
            rec.captured_at = captured_at;
            return true;
        }
        false
    }

    pub fn clear(&self) {
        self.records.lock().unwrap_or_else(|e| e.into_inner()).clear();
    }
}

/// Compute the conservative bounded height interval `[lo, hi]` above `table_z_m` from a multiview
/// height measurement and its table/reprojection residuals.
pub fn bounded_height_interval(
    height_m: f64,
    table_mad_mm: Option<f64>,
    reproj_rms_px: f64,
) -> [f64; 2] {
    let mad_m = table_mad_mm
        .filter(|m| m.is_finite() && *m >= 0.0)
        .map_or(0.003, |m| m / 1000.0);
    let rms_m = if reproj_rms_px.is_finite() && reproj_rms_px >= 0.0 {
        0.001 * reproj_rms_px.min(4.0)
    } else {
        0.004
    };
    let half = (HEIGHT_BASE_HALF_MARGIN_M + mad_m + rms_m)
        .clamp(HEIGHT_HALF_MARGIN_MIN_M, HEIGHT_HALF_MARGIN_MAX_M);
    let lo = (height_m - half).clamp(0.005, 0.50);
    let hi = (height_m + half).clamp(lo, 0.50);
    [lo, hi]
}

/// Largest absolute difference across the arm joints `0..arm_dof` between `a` and `b` (rad).
pub fn max_arm_joint_diff(a: &[f32], b: &[f32], arm_dof: usize) -> Option<f32> {
    let n = arm_dof.min(a.len()).min(b.len());
    if n == 0 || a.len() < arm_dof || b.len() < arm_dof {
        return None;
    }
    let mut max_d = 0.0f32;
    for i in 0..n {
        if !a[i].is_finite() || !b[i].is_finite() {
            return None;
        }
        max_d = max_d.max((a[i] - b[i]).abs());
    }
    Some(max_d)
}

/// Measured footprint geometry used by [`view_association_is_unique`] to test whether another
/// same-label detection's mid-height box-centre ray hits the measured footprint inflated by
/// `2 × xy_error_m`.
#[derive(Debug, Clone, Copy)]
pub struct FootprintCheck<'a> {
    pub centroid_m: [f64; 2],
    pub length_m: f64,
    pub width_m: f64,
    pub yaw_deg: f64,
    pub mid_z_m: f64,
    pub xy_error_m: f64,
    pub cam: &'a CamModel,
    pub pose_end: &'a Pose,
}

/// Construct a [`FootprintCheck`] for one captured view from a completed multiview measurement.
pub fn footprint_check_for_view<'a>(
    object: Option<&super::ObjectResult>,
    table_plane: Option<&crate::mview_stereo::TablePlane>,
    table_z_m: f64,
    cam: &'a CamModel,
    pose_end: &'a Pose,
) -> Option<FootprintCheck<'a>> {
    let obj = object?;
    let m = &obj.m;
    if !m.centroid_m[0].is_finite()
        || !m.centroid_m[1].is_finite()
        || !m.length_m.is_finite()
        || !m.width_m.is_finite()
        || !m.yaw_deg.is_finite()
        || !m.height_m.is_finite()
        || m.length_m <= 0.0
        || m.width_m <= 0.0
    {
        return None;
    }
    let base_z = table_plane
        .and_then(|p| {
            let n = p.plane;
            (n[2].abs() > 1e-6)
                .then(|| -(n[0] * m.centroid_m[0] + n[1] * m.centroid_m[1] + n[3]) / n[2])
        })
        .unwrap_or(table_z_m);
    let xy_error_m =
        crate::grasp::multiview::measured_xy_error_m(m.reproj_rms_px, table_plane.map(|p| p.mad_mm));
    Some(FootprintCheck {
        centroid_m: [m.centroid_m[0], m.centroid_m[1]],
        length_m: m.length_m,
        width_m: m.width_m,
        yaw_deg: m.yaw_deg,
        mid_z_m: base_z + 0.5 * m.height_m,
        xy_error_m,
        cam,
        pose_end,
    })
}

fn boxes_overlap(a: &[f64; 4], b: &[f64; 4]) -> bool {
    a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3]
}

/// Whether `selected_idx` in `detections` is unambiguously the unique same-label candidate for the
/// measured target: returns `false` if any OTHER same-label detection (`score >= min_score`) has
/// a box overlapping the selected box, OR (when `footprint` is provided) its box-centre ray at
/// mid-height hits the measured footprint inflated by `2 × xy_error_m`. Far-away same-label
/// objects are allowed.
pub fn view_association_is_unique(
    detections: &[Detection],
    selected_idx: Option<usize>,
    label: &str,
    min_score: f64,
    footprint: Option<&FootprintCheck<'_>>,
) -> bool {
    let Some(idx) = selected_idx else {
        return false;
    };
    let Some(sel) = detections.get(idx) else {
        return false;
    };
    if !sel.label.eq_ignore_ascii_case(label) {
        return false;
    }
    let fp_rect = footprint.map(|fp| {
        let rect = crate::grasp_select::multiview::oriented_rect_ccw(
            fp.centroid_m,
            fp.length_m,
            fp.width_m,
            fp.yaw_deg,
            0.0,
        );
        (fp, rect, 2.0 * fp.xy_error_m.max(0.0))
    });
    for (i, d) in detections.iter().enumerate() {
        if i == idx
            || d.score < min_score
            || !d.label.eq_ignore_ascii_case(label)
            || !d.box_norm.iter().all(|v| v.is_finite())
            || d.box_norm[2] <= d.box_norm[0]
            || d.box_norm[3] <= d.box_norm[1]
        {
            continue;
        }
        if boxes_overlap(&d.box_norm, &sel.box_norm) {
            return false;
        }
        if let Some((fp, ref rect, inflate_2x)) = fp_rect {
            let c = grasp::box_centre(&d.box_norm);
            if let Some(pt) = fp.cam.plane_point(fp.pose_end, fp.cam.to_px(c), fp.mid_z_m) {
                let dist_outside = crate::grasp_select::geometry::signed_dist(rect, [pt[0], pt[1]]);
                if dist_outside.is_finite() && dist_outside <= inflate_2x {
                    return false;
                }
            }
        }
    }
    true
}

/// Require every captured view to report a non-empty `instance_id` and all views to agree on the
/// exact same provider instance. Returns `None` if empty, any view is missing `instance_id`, or
/// two views disagree (provider restarted mid-measurement).
pub fn uniform_provider_instance_id<'a>(
    ids: impl IntoIterator<Item = Option<&'a str>>,
) -> Option<String> {
    let mut expected: Option<&str> = None;
    let mut count = 0usize;
    for raw in ids {
        count += 1;
        let id = raw.map(str::trim).filter(|s| !s.is_empty())?;
        match expected {
            None => expected = Some(id),
            Some(prev) if prev == id => {}
            Some(_) => return None,
        }
    }
    (count > 0).then(|| expected.map(str::to_string)).flatten()
}

/// Error returned by [`uniform_model_generation`] when views disagree on `model_generation`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelGenerationError {
    Inconsistent,
}

/// Check that `model_generation` is consistent across all views that report it.
/// Returns `Ok(Some(g))` when every view reports the same generation, `Ok(None)` when no view
/// reports one, or `Err(ModelGenerationError::Inconsistent)` when views disagree or mix
/// present/absent generations.
pub fn uniform_model_generation(
    gens: impl IntoIterator<Item = Option<u64>>,
) -> Result<Option<u64>, ModelGenerationError> {
    let mut first: Option<Option<u64>> = None;
    for g in gens {
        match first {
            None => first = Some(g),
            Some(prev) if prev == g => {}
            Some(_) => return Err(ModelGenerationError::Inconsistent),
        }
    }
    Ok(first.flatten())
}

/// Inputs bundled from a completed `measure_multiview` run to decide whether to publish a
/// server-held `measurement_ref`.
pub struct PublishInput<'a> {
    pub action_id: u64,
    pub boot_id: u64,
    pub lease_generation: u64,
    pub epoch: u64,
    pub workspace_revision: u64,
    pub calibration_revision: u64,
    pub poses_revision: u64,
    pub grasp_setup_revision: u64,
    pub gripper_calib_revision: u64,
    pub power_budget_revision: u64,
    pub provider_instance_id: Option<String>,
    pub model_generation: Result<Option<u64>, ModelGenerationError>,
    pub return_to_start: bool,
    pub return_ok: bool,
    pub start_joints: &'a [f32],
    pub return_joints: &'a [f32],
    pub return_pose: Option<Pose>,
    pub arm_dof: usize,
    pub cam: CamModel,
    pub table_z_m: f64,
    pub orig_box_norm: Option<[f64; 4]>,
    pub orig_frame_id: Option<u64>,
    pub ref_det: &'a Detection,
    pub ref_frame_id: u64,
    pub reference_joints: &'a [f32],
    pub unique_same_label_all_views: bool,
    pub views_used: usize,
    pub object: Option<&'a super::ObjectResult>,
    pub table_plane: Option<&'a crate::mview_stereo::TablePlane>,
    pub table_check: &'a crate::mview_stereo::TableCheck,
}

/// Publish a `measurement_ref` into `store` only when the run returned to start, settled within
/// [`RETURN_JOINT_TOL_RAD`], associated a unique same-label target across views, and produced a
/// valid object measurement. Returns `(Some(ref_id), None)` on publish or `(None, Some(reason))`
/// when withheld.
pub fn maybe_publish(
    store: &MultiviewEvidenceStore,
    input: PublishInput<'_>,
) -> (Option<String>, Option<&'static str>) {
    if !input.return_to_start {
        return (None, Some("return_to_start_false"));
    }
    if !input.return_ok {
        return (None, Some("return_to_start_failed"));
    }
    let Some(obj) = input.object else {
        return (None, Some("no_object_measurement"));
    };
    if !input.unique_same_label_all_views {
        return (None, Some("ambiguous_same_label"));
    }
    let Some(provider_instance_id) = input
        .provider_instance_id
        .filter(|s| !s.trim().is_empty())
    else {
        return (None, Some("provider_instance_missing_or_inconsistent"));
    };
    let Ok(model_generation) = input.model_generation else {
        return (None, Some("model_generation_inconsistent"));
    };
    let Some(return_pose) = input.return_pose else {
        return (None, Some("return_pose_unavailable"));
    };
    let Some(diff) = max_arm_joint_diff(input.start_joints, input.return_joints, input.arm_dof) else {
        return (None, Some("return_joints_invalid"));
    };
    if diff > RETURN_JOINT_TOL_RAD {
        return (None, Some("return_not_settled"));
    }
    let m = &obj.m;
    if !m.height_m.is_finite()
        || !m.width_m.is_finite()
        || !m.length_m.is_finite()
        || !m.yaw_deg.is_finite()
        || !m.centroid_m[0].is_finite()
        || !m.centroid_m[1].is_finite()
    {
        return (None, Some("non_finite_measurement"));
    }
    let table_mad_mm = input.table_plane.map(|p| p.mad_mm);
    let table_plane_z_at_object_m = input.table_plane.and_then(|p| {
        let n = p.plane;
        (n[2].abs() > 1e-6).then(|| {
            -(n[0] * m.centroid_m[0] + n[1] * m.centroid_m[1] + n[3]) / n[2]
        })
    });
    let table_plane_offset_mm = table_plane_z_at_object_m
        .map(|z| (z - input.table_z_m) * 1000.0)
        .or_else(|| input.table_plane.map(|p| p.offset_mm));
    let height_interval_m = bounded_height_interval(m.height_m, table_mad_mm, m.reproj_rms_px);
    let measurement_ref = store.next_ref(input.boot_id, input.action_id);
    let rec = MultiviewEvidenceRecord {
        measurement_ref: measurement_ref.clone(),
        action_id: input.action_id,
        boot_id: input.boot_id,
        lease_generation: input.lease_generation,
        epoch: input.epoch,
        workspace_revision: input.workspace_revision,
        calibration_revision: input.calibration_revision,
        poses_revision: input.poses_revision,
        grasp_setup_revision: input.grasp_setup_revision,
        gripper_calib_revision: input.gripper_calib_revision,
        power_budget_revision: input.power_budget_revision,
        provider_instance_id: Some(provider_instance_id),
        model_generation,
        label: input.ref_det.label.clone(),
        orig_box_norm: input.orig_box_norm,
        orig_frame_id: input.orig_frame_id,
        ref_box_norm: input.ref_det.box_norm,
        ref_frame_id: input.ref_frame_id,
        captured_at: Instant::now(),
        max_age: Duration::from_secs_f64(DEFAULT_MAX_AGE_S),
        reference_joints: input.reference_joints.to_vec(),
        return_joints: input.return_joints.to_vec(),
        return_pose,
        cam: input.cam,
        table_z_m: input.table_z_m,
        unique_same_label_all_views: input.unique_same_label_all_views,
        height_m: m.height_m,
        height_interval_m,
        centroid_m: [m.centroid_m[0], m.centroid_m[1]],
        width_m: m.width_m,
        length_m: m.length_m,
        yaw_deg: m.yaw_deg,
        yaw_determinate: obj.yaw_determinate,
        top_z_m: m.top_z_m,
        views_used: input.views_used,
        footprint_views: obj.footprint_views.len(),
        n_points: m.n_points,
        n_top_points: m.n_top_points,
        n_top_band_points: m.n_top_band_points,
        reproj_rms_px: m.reproj_rms_px,
        footprint_source: obj.footprint_source.to_string(),
        footprint_method: obj.footprint_method.to_string(),
        length_confidence: obj.length_confidence.to_string(),
        width_confidence: obj.width_confidence.to_string(),
        table_plane_fitted: input.table_plane.is_some(),
        table_plane_z_at_object_m,
        table_plane_offset_mm,
        table_mad_mm,
        table_check_median_abs_mm: input.table_check.median_abs_mm,
    };
    store.insert(rec);
    (Some(measurement_ref), None)
}
