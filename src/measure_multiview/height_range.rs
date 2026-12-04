//! Multi-view sweep height-range bounds and reconstruction compute entry points.

use std::time::Instant;

use crate::mview_stereo::{self, Camera, Params, View};

use super::{
    feature_region, gripper_region_px, object_result, ObjectResult, PoseRefine, ViewSilhouette,
    MIN_MARKER_CORNERS,
};

/// Bounds of the optional request's `max_height_m` (can only narrow the geometry-derived sweep
/// upper bound above the table plane; `[0.05, 0.60]` m).
pub const MAX_HEIGHT_M: [f64; 2] = [mview_stereo::MAX_HEIGHT_MIN_M, mview_stereo::MAX_HEIGHT_MAX_M];

/// What [`compute`] returns.
pub struct Computed {
    pub measure: Result<mview_stereo::ObjectMeasure, &'static str>,
    pub table: mview_stereo::TableCheck,
    pub rec: mview_stereo::Reconstruction,
    pub region_px: [f64; 4],
    /// The per-view rotation refinement ([`mview_stereo::pose`]); its cameras were used.
    pub pose: Option<mview_stereo::PoseRefinement>,
    /// The fitted table plane the heights are measured from (None: z = table_z).
    pub plane: Option<mview_stereo::TablePlane>,
    /// The object threshold used (m).
    pub object_min_h_m: f64,
    /// Active NCC backend, selection reason, and kernel call counts for this run.
    pub ncc_backend: mview_stereo::BackendDiagnostics,
    /// Per-view silhouettes and the footprint fused from them (None: no stereo height).
    pub silhouettes: Vec<ViewSilhouette>,
    pub footprint: Option<Result<mview_stereo::footprint::Footprint, String>>,
    /// The stereo measurement with the footprint applied ([`object_result`]).
    pub object: Option<ObjectResult>,
    /// In-box depth sweep height range above the table plane `[min_m, max_m]` used in this run.
    pub sweep_height_range_m: [f64; 2],
    /// Geometry-derived upper bound above the table plane before any `max_height_m` cap (m).
    pub geometry_max_height_m: f64,
    /// Optional request `max_height_m` cap (m).
    pub requested_max_height_m: Option<f64>,
    /// Coarse sweep step used for in-box features (full-resolution px).
    pub coarse_step_px: f64,
    pub ms: f64,
}

/// The reconstruction of the captures (blocking; spawn_blocking): the per-view rotation
/// refinement (`mode`; `markers` per view, camera model pixels), then the reconstruction with
/// the refined cameras.
pub fn compute(views: &[View], reference: usize, ref_box_px: [f64; 4], table_z: f64, mode: PoseRefine, markers: &[Vec<mview_stereo::Marker>]) -> Computed {
    compute_full(views, reference, ref_box_px, table_z, mode, markers, Vec::new())
}

/// [`compute`] with the views' silhouettes ([`super::silhouettes`]): after the stereo height, the
/// footprint from the silhouettes with the cameras the reconstruction used and the fitted table
/// plane (else z = table_z).
pub fn compute_full(views: &[View], reference: usize, ref_box_px: [f64; 4], table_z: f64, mode: PoseRefine, markers: &[Vec<mview_stereo::Marker>],
    sils: Vec<ViewSilhouette>) -> Computed {
    compute_full_with_max_height(views, reference, ref_box_px, table_z, mode, markers, sils, None)
}

/// [`compute_full`] with an optional `max_height_m` cap (narrows the geometry-derived sweep upper bound).
pub fn compute_full_with_max_height(views: &[View], reference: usize, ref_box_px: [f64; 4], table_z: f64, mode: PoseRefine, markers: &[Vec<mview_stereo::Marker>],
    sils: Vec<ViewSilhouette>, max_height_m: Option<f64>) -> Computed {
    let t0 = Instant::now();
    let region_px = feature_region(ref_box_px);
    let mut p = Params::new(table_z);
    p.max_height_m = max_height_m;
    p.exclude_px = views.get(reference).map(|v| gripper_region_px([v.img.w as f64, v.img.h as f64]));
    mview_stereo::reset_kernel_counts();
    // one half-resolution image per view (and the reference corner map) for the pose
    // refinement and the reconstruction
    let prep = mview_stereo::Prepared::new(views);
    let pose = (mode != PoseRefine::Off).then(|| {
        let mut pp = mview_stereo::PoseParams::default();
        let exclude = views.get(reference).map(|v| vec![gripper_region_px([v.img.w as f64, v.img.h as f64])]).unwrap_or_default();
        let corners = mview_stereo::marker_corrs(markers, reference, ref_box_px);
        if mode == PoseRefine::Aruco { pp.min_points = MIN_MARKER_CORNERS; }
        mview_stereo::refine_views_prepared(views, &prep, reference, ref_box_px, &exclude, table_z, &corners, mode == PoseRefine::Auto, &pp)
    });
    let used_cams: Vec<Camera> = pose.as_ref().map(|pr| pr.cams.clone()).unwrap_or_else(|| views.iter().map(|v| v.cam).collect());
    let geometry_max_height_m = mview_stereo::geometry_max_height_m(&used_cams, &p);
    // the refined cameras with the same images and half-resolution images (no copies)
    let rec = mview_stereo::reconstruct_prepared(views, pose.as_ref().map(|pr| pr.cams.as_slice()), &prep, reference, region_px, ref_box_px, &p);
    let ncc_backend = mview_stereo::backend_diagnostics();
    // heights from the table plane fitted to the points outside the box (else z = table_z)
    let cam0 = views.get(reference).map(|v| v.cam);
    let centre = cam0.and_then(|c| {
        let d = c.ray([0.5 * (ref_box_px[0] + ref_box_px[2]), 0.5 * (ref_box_px[1] + ref_box_px[3])]);
        (d[2] < -1e-3).then(|| { let t = (table_z - c.c[2]) / d[2]; [c.c[0] + t * d[0], c.c[1] + t * d[1]] })
    }).unwrap_or([0.0; 2]);
    let plane = mview_stereo::fit_table_plane(&rec.points, &p, centre);
    let mut pm = p;
    if let Some(t) = &plane {
        pm.plane = Some(t.plane);
        pm.object_min_h_m = t.threshold_mm / 1000.0;
    }
    let measure = mview_stereo::measure(&rec.points, &pm);
    let table = mview_stereo::table_check(&rec.points, &p);
    let (footprint, object) = match &measure {
        Ok(m) => {
            let plane_v = plane.as_ref().map_or([0.0, 0.0, 1.0, -table_z], |t| t.plane);
            let list: Vec<mview_stereo::footprint::Silhouette> = sils.iter().filter_map(|v| v.sil.clone()).collect();
            let fp = mview_stereo::footprint::footprint(&used_cams, &list, plane_v, m.height_m, &mview_stereo::footprint::FootprintParams::default());
            let o = object_result(m, &fp);
            (Some(fp), Some(o))
        }
        Err(_) => (None, None),
    };
    let sweep_height_range_m = rec.sweep_height_range_m;
    let coarse_step_px = rec.coarse_step_px;
    Computed {
        measure, table, rec, region_px, pose, plane, object_min_h_m: pm.object_min_h_m, ncc_backend,
        silhouettes: sils, footprint, object, sweep_height_range_m, geometry_max_height_m,
        requested_max_height_m: max_height_m, coarse_step_px, ms: t0.elapsed().as_secs_f64() * 1000.0,
    }
}
