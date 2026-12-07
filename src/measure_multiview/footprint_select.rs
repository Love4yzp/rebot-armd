//! Silhouette extraction, tall-object top-band footprint selection, and object/footprint JSON reporting.

use serde_json::{json, Value};

use crate::grasp::Detection;
use crate::mview_stereo;

use super::{decode_frame_rgb, gripper_region_px, r4};

/// One `objects` entry: the stereo height and point diagnostics (`views_used`: the stereo views),
/// the footprint (length, width, yaw, centroid, top) and its source, views and grades.
pub fn object_value(target: &Detection, o: &ObjectResult, views_used: usize) -> Value {
    let r1 = |x: f64| (x * 10.0).round() / 10.0;
    let r2 = |x: f64| (x * 100.0).round() / 100.0;
    let m = &o.m;
    json!({
        "label": target.label, "score": target.score,
        "centroid_m": m.centroid_m.map(r4), "top_z_m": r4(m.top_z_m), "height_m": r4(m.height_m),
        "width_m": r4(m.width_m), "length_m": r4(m.length_m), "yaw_deg": r1(m.yaw_deg),
        "n_points": m.n_points, "n_edge_points": m.n_edge_points, "n_top_points": m.n_top_points, "top_method": m.top_method,
        "reproj_rms_px": r2(m.reproj_rms_px), "views_used": views_used,
        "footprint_source": o.footprint_source, "footprint_method": o.footprint_method,
        "n_top_band_points": m.n_top_band_points, "footprint_views": o.footprint_views.len(),
        "length_confidence": o.length_confidence, "width_confidence": o.width_confidence,
    })
}

/// What one view offers for its silhouette: its detections, the target among them, whether the
/// image pixels are known to be of the trigger's frame, and the snapshot JPEG (colour) if any.
#[derive(Debug, Clone, Default)]
pub struct SilInput {
    pub detections: Vec<Detection>,
    pub selected: Option<usize>,
    /// The image is the trigger's frame (gray frames are fetched by frame id; a refreshed
    /// snapshot is only known to be newer than the trigger request).
    pub frame_verified: bool,
    pub jpeg: Option<Vec<u8>>,
    pub min_score: f64,
}

/// A view's silhouette or why it has none.
#[derive(Debug, Clone)]
pub struct ViewSilhouette {
    pub sil: Option<mview_stereo::footprint::Silhouette>,
    /// Why the model contour (if any) or the classical mask was not used.
    pub rejected: Vec<String>,
}

/// The silhouette of view `view` (camera model of `size` px): the target detection's model contour
/// when valid; else the classical colour mask in its box, from the snapshot's colour, only when
/// the snapshot is the trigger's frame or the target is the only detection of its label (so a box
/// from another frame cannot select another object). The gripper jaws are its occluder.
pub fn view_silhouette(view: usize, input: &SilInput, size: [f64; 2]) -> ViewSilhouette {
    use mview_stereo::footprint::{classical_silhouette, ClassicalParams, MaskSource, Silhouette};
    let mut rejected = Vec::new();
    let Some(det) = input.selected.and_then(|i| input.detections.get(i)) else {
        return ViewSilhouette { sil: None, rejected: vec!["no_target".into()] };
    };
    let occluders_px = vec![gripper_region_px(size)];
    match &det.contour_norm {
        Some(Ok(c)) => {
            let poly_px = c.iter().map(|q| [q[0] * size[0], q[1] * size[1]]).collect();
            return ViewSilhouette { sil: Some(Silhouette { view, poly_px, source: MaskSource::Seg, occluders_px }), rejected };
        }
        Some(Err(e)) => rejected.push(format!("contour: {e}")),
        None => {}
    }
    let Some(jpeg) = input.jpeg.as_deref() else {
        rejected.push("classical: no_colour_image".into());
        return ViewSilhouette { sil: None, rejected };
    };
    let same_label = input.detections.iter().filter(|d| d.score >= input.min_score && d.label.eq_ignore_ascii_case(&det.label)).count();
    if !input.frame_verified && same_label != 1 {
        rejected.push("classical: frame_unverified_ambiguous".into());
        return ViewSilhouette { sil: None, rejected };
    }
    let b = det.box_norm;
    let box_px = [b[0] * size[0], b[1] * size[1], b[2] * size[0], b[3] * size[1]];
    let res = decode_frame_rgb(jpeg, size).and_then(|rgb| classical_silhouette(&rgb, box_px, &ClassicalParams::default()).map_err(str::to_string));
    match res {
        Ok(poly_px) => ViewSilhouette { sil: Some(Silhouette { view, poly_px, source: MaskSource::Classical, occluders_px }), rejected },
        Err(e) => { rejected.push(format!("classical: {e}")); ViewSilhouette { sil: None, rejected } }
    }
}

/// The silhouettes of all views ([`view_silhouette`]).
pub fn silhouettes(inputs: &[SilInput], size: [f64; 2]) -> Vec<ViewSilhouette> {
    inputs.iter().enumerate().map(|(k, i)| view_silhouette(k, i, size)).collect()
}

/// The measured object: for tall objects (`height_m >= TALL_OBJECT_MIN_HEIGHT_M`) with enough
/// top-band stereo points, width/length/yaw come from the top-band 3D outline (`top_band`);
/// otherwise from the mid-height silhouettes when they agree (`mid_height`), falling back to the
/// stereo points' footprint with low grades.
#[derive(Debug, Clone, PartialEq)]
pub struct ObjectResult {
    pub m: mview_stereo::ObjectMeasure,
    /// `top_band`, `seg_mask`, `classical_mask`, `mixed_mask` or `stereo_points`.
    pub footprint_source: &'static str,
    /// `top_band`, `mid_height` or `all_points`.
    pub footprint_method: &'static str,
    /// Views whose silhouettes were fused (empty for `top_band` / `stereo_points`).
    pub footprint_views: Vec<usize>,
    pub length_confidence: &'static str,
    pub width_confidence: &'static str,
    pub yaw_determinate: bool,
}

/// [`ObjectResult`] from the stereo measurement and the mid-height silhouette footprint (heights
/// stay the stereo's). Tall objects prefer the top-band outline when available and fall back to
/// the mid-height silhouette when the top band has too few points.
pub fn object_result(m: &mview_stereo::ObjectMeasure, fp: &Result<mview_stereo::footprint::Footprint, String>) -> ObjectResult {
    let sq_ratio = mview_stereo::footprint::FootprintParams::default().square_ratio;
    let use_top_band = m.height_m >= mview_stereo::footprint::TALL_OBJECT_MIN_HEIGHT_M
        && m.footprint_method == "top_band";
    if use_top_band {
        let grade = if m.n_top_band_points >= 12 { "medium" } else { "low" };
        return ObjectResult {
            m: m.clone(),
            footprint_source: "top_band",
            footprint_method: "top_band",
            footprint_views: Vec::new(),
            length_confidence: grade,
            width_confidence: grade,
            yaw_determinate: m.length_m - m.width_m >= sq_ratio * m.length_m,
        };
    }
    match fp {
        Ok(f) => {
            let mut o = m.clone();
            o.length_m = f.length_m;
            o.width_m = f.width_m;
            o.yaw_deg = f.yaw_deg;
            o.centroid_m = f.centroid_m;
            o.top_z_m = f.top_z_m;
            ObjectResult { m: o, footprint_source: f.source, footprint_method: "mid_height", footprint_views: f.views.clone(), length_confidence: f.length_confidence.name(),
                width_confidence: f.width_confidence.name(), yaw_determinate: f.yaw_determinate }
        }
        Err(_) => ObjectResult { m: m.clone(), footprint_source: "stereo_points", footprint_method: m.footprint_method, footprint_views: Vec::new(), length_confidence: "low", width_confidence: "low",
            yaw_determinate: m.length_m - m.width_m >= sq_ratio * m.length_m },
    }
}

/// The `footprint` diagnostics of the measurement.
pub fn footprint_value(sils: &[ViewSilhouette], fp: &Option<Result<mview_stereo::footprint::Footprint, String>>) -> Value {
    let r1 = |x: f64| (x * 10.0).round() / 10.0;
    let views: Vec<Value> = sils.iter().map(|v| json!({
        "source": v.sil.as_ref().map(|s| s.source.name()),
        "n_vertices": v.sil.as_ref().map(|s| s.poly_px.len()),
        "rejected": v.rejected,
    })).collect();
    let (result, why) = match fp {
        Some(Ok(f)) => (json!({
            "source": f.source, "views": f.views, "length_mm": r1(f.length_m * 1000.0), "width_mm": r1(f.width_m * 1000.0), "yaw_deg": r1(f.yaw_deg),
            "yaw_determinate": f.yaw_determinate, "length_confidence": f.length_confidence.name(), "width_confidence": f.width_confidence.name(),
            "view_spans_mm": f.view_spans_m.iter().map(|s| [r1(s[0] * 1000.0), r1(s[1] * 1000.0)]).collect::<Vec<_>>(),
            "height_sensitivity_mm": f.height_sensitivity_m.map(|x| if x.is_finite() { json!(r1(x * 1000.0)) } else { Value::Null }),
            "max_ray_angle_deg": r1(f.max_ray_angle_deg),
            "view_shifts_mm": f.view_shifts_m.iter().map(|s| [r1(s[0] * 1000.0), r1(s[1] * 1000.0)]).collect::<Vec<_>>(),
            "chord_length_mm": r1(f.chord_length_m * 1000.0), "chord_width_mm": r1(f.chord_width_m * 1000.0),
            "rejected": f.rejected.iter().map(|(v, r)| json!({"view": v, "reason": r})).collect::<Vec<_>>(),
        }), Value::Null),
        Some(Err(e)) => (Value::Null, json!(e)),
        None => (Value::Null, json!("no_stereo_height")),
    };
    json!({"views": views, "result": result, "why": why})
}
