//! Multiview measurement evidence applied at `Target` construction:
//! - bounded height interval `[lo, hi]` (lower bound → pad overlap, upper bound → clearance);
//! - measured XY centroid + width/length/yaw bounding the projected footprint via exact 2D convex
//!   clipping while preserving the reprojected contour's contact shape;
//! - seeding chord/alignment axes from the measured OBB when the footprint is nearly square;
//! - keeping width cap, 3 mm/jaw reserve, swept clearance, and non-ray-height error terms intact.

use serde_json::{json, Value};

use super::geometry::{self as g, V2};

/// Conservative per-side padding (m) added to the measured multiview footprint rectangle when
/// clipping the single-view reprojected contour (bounds ±1 mm sim measurement error without
/// over-inflating a 50 mm box).
pub const FOOTPRINT_BOUND_MARGIN_M: f64 = 0.002;
/// Minimum fraction of the measured rectangle area that the clipped single-view contour must
/// cover to be considered in geometric agreement (below this, fall back to single-view).
pub const MIN_CLIP_AREA_FRACTION: f64 = 0.18;

/// Validated, quality-gated multiview geometry evidence attached to a planning [`super::Snapshot`].
#[derive(Debug, Clone, PartialEq)]
pub struct MultiviewEvidence {
    pub measurement_ref: String,
    pub height_m: f64,
    pub height_interval_m: [f64; 2],
    pub centroid_m: V2,
    pub width_m: f64,
    pub length_m: f64,
    pub yaw_deg: f64,
    pub yaw_determinate: bool,
    pub table_z_m: f64,
    /// Height base (m): fitted table plane z at the object centroid when fitted, else `table_z_m`.
    /// Measured object top is `table_base_z_m + height_m` (M4).
    pub table_base_z_m: f64,
    /// Conservative XY measurement uncertainty (m) covering stereo reprojection and table fit
    /// residuals; used to inflate the measured rectangle for collision union (M3) and fresh
    /// target consistency checks (B / Sim (a)).
    pub measured_xy_error_m: f64,
    /// Counter-clockwise 4-corner oriented bounding rectangle in base XY (with
    /// [`FOOTPRINT_BOUND_MARGIN_M`] padding).
    pub footprint_poly: Vec<V2>,
    pub reproj_rms_px: f64,
    pub views_used: usize,
    pub footprint_source: String,
    pub footprint_method: String,
    pub provider_instance_id: Option<String>,
    /// Server-captured reference-view box from `measure_multiview` (used by live fresh-frame check).
    pub ref_box_norm: [f64; 4],
}

impl MultiviewEvidence {
    /// Unit major axis of the measured OBB in base XY (`[cos(yaw), sin(yaw)]`).
    pub fn yaw_axis(&self) -> V2 {
        let r = self.yaw_deg.to_radians();
        [r.cos(), r.sin()]
    }

    /// Measured top-z interval `[lo_z, hi_z]` in base frame (`table_base_z_m + height_interval_m`).
    pub fn top_z_interval_m(&self) -> [f64; 2] {
        [
            self.table_base_z_m + self.height_interval_m[0],
            self.table_base_z_m + self.height_interval_m[1],
        ]
    }

    /// Measured top height above the configured `table_z_m` (`top_z_interval_m - table_z_m`).
    pub fn height_interval_above_table_m(&self) -> [f64; 2] {
        let lo = (self.table_base_z_m + self.height_interval_m[0] - self.table_z_m).max(0.005);
        let hi = (self.table_base_z_m + self.height_interval_m[1] - self.table_z_m).max(lo);
        [lo, hi]
    }

    /// Measured nominal top height above `table_z_m` (`table_base_z_m + height_m - table_z_m`).
    pub fn height_above_table_m(&self) -> f64 {
        (self.table_base_z_m + self.height_m - self.table_z_m).max(0.005)
    }

    /// Measured footprint rectangle inflated by `measured_xy_error_m` on every side (for union
    /// collision/sweep checks and footprint-hit consistency tests).
    pub fn collision_rect_ccw(&self) -> Vec<V2> {
        oriented_rect_ccw(
            self.centroid_m,
            self.length_m,
            self.width_m,
            self.yaw_deg,
            self.measured_xy_error_m.max(FOOTPRINT_BOUND_MARGIN_M),
        )
    }

    pub fn to_json(&self) -> Value {
        json!({
            "measurement_ref": self.measurement_ref,
            "height_m": self.height_m,
            "height_interval_m": self.height_interval_m,
            "table_base_z_m": self.table_base_z_m,
            "measured_xy_error_m": self.measured_xy_error_m,
            "centroid_m": self.centroid_m,
            "width_m": self.width_m,
            "length_m": self.length_m,
            "yaw_deg": self.yaw_deg,
            "yaw_determinate": self.yaw_determinate,
            "reproj_rms_px": self.reproj_rms_px,
            "views_used": self.views_used,
            "footprint_source": self.footprint_source,
            "footprint_method": self.footprint_method,
        })
    }
}

/// Outcome of resolving an optional `measurement_ref` during grasp preparation.
#[derive(Debug, Clone, PartialEq)]
pub enum MultiviewResolution {
    /// Request did not specify a `measurement_ref` (normal single-view path).
    None,
    /// Ref bound and passed quality gates; multiview evidence will be applied at `Target`
    /// construction (`evidence_from = "multiview"`).
    Applied(Box<MultiviewEvidence>),
    /// Ref bound cleanly to the target, but measurement quality or geometry agreement was too
    /// weak; discard multiview and replan single-view with full inflation, reporting `reason`.
    Fallback { reason: String },
}

impl MultiviewResolution {
    pub fn evidence_from(&self) -> &'static str {
        match self {
            Self::Applied(_) => "multiview",
            Self::None | Self::Fallback { .. } => "single_view",
        }
    }

    pub fn fallback_reason(&self) -> Option<&str> {
        match self {
            Self::Fallback { reason } => Some(reason.as_str()),
            Self::None | Self::Applied(_) => None,
        }
    }

    pub fn evidence(&self) -> Option<&MultiviewEvidence> {
        match self {
            Self::Applied(ev) => Some(ev),
            Self::None | Self::Fallback { .. } => None,
        }
    }
}

/// Counter-clockwise 4-corner oriented rectangle in base XY centred at `centroid`, with major
/// length `length_m` along `yaw_deg`, minor width `width_m` perpendicular, padded by `margin_m`
/// on every side.
pub fn oriented_rect_ccw(
    centroid: V2,
    length_m: f64,
    width_m: f64,
    yaw_deg: f64,
    margin_m: f64,
) -> Vec<V2> {
    let r = yaw_deg.to_radians();
    let u = [r.cos(), r.sin()];
    let v = g::perp2(u);
    let hl = 0.5 * length_m + margin_m;
    let hw = 0.5 * width_m + margin_m;
    let mut corners = vec![
        g::add2(centroid, g::add2(g::scale2(u, -hl), g::scale2(v, -hw))),
        g::add2(centroid, g::add2(g::scale2(u, hl), g::scale2(v, -hw))),
        g::add2(centroid, g::add2(g::scale2(u, hl), g::scale2(v, hw))),
        g::add2(centroid, g::add2(g::scale2(u, -hl), g::scale2(v, hw))),
    ];
    g::ensure_ccw(&mut corners);
    corners
}

/// Exact Sutherland-Hodgman clipping of an arbitrary simple 2D polygon `subject` (concave or
/// convex) against a counter-clockwise convex clip polygon `clip_ccw`.
/// Preserves concave contact shape inside `clip_ccw` while trimming overhang outside it.
pub fn clip_polygon_to_convex(subject: &[V2], clip_ccw: &[V2]) -> Vec<V2> {
    if subject.len() < 3 || clip_ccw.len() < 3 {
        return Vec::new();
    }
    let mut output: Vec<V2> = subject.to_vec();
    for i in 0..clip_ccw.len() {
        let a = clip_ccw[i];
        let b = clip_ccw[(i + 1) % clip_ccw.len()];
        let edge = g::sub2(b, a);
        let inside = |p: V2| g::cross2(edge, g::sub2(p, a)) >= -1e-12;
        let intersect = |p1: V2, p2: V2| -> V2 {
            let d = g::sub2(p2, p1);
            let denom = g::cross2(edge, d);
            if denom.abs() < 1e-15 {
                return p1;
            }
            let t = (g::cross2(edge, g::sub2(a, p1)) / denom).clamp(0.0, 1.0);
            g::add2(p1, g::scale2(d, t))
        };
        let input = std::mem::take(&mut output);
        if input.is_empty() {
            break;
        }
        let mut prev = *input.last().unwrap();
        let mut prev_in = inside(prev);
        for cur in input {
            let cur_in = inside(cur);
            match (prev_in, cur_in) {
                (true, true) => output.push(cur),
                (true, false) => output.push(intersect(prev, cur)),
                (false, true) => {
                    output.push(intersect(prev, cur));
                    output.push(cur);
                }
                (false, false) => {}
            }
            prev = cur;
            prev_in = cur_in;
        }
    }
    // Deduplicate near-coincident consecutive vertices.
    let mut dedup: Vec<V2> = Vec::with_capacity(output.len());
    for p in output {
        if dedup.last().is_none_or(|q| g::norm2(g::sub2(*q, p)) > 1e-7) {
            dedup.push(p);
        }
    }
    if dedup.len() >= 2 && g::norm2(g::sub2(*dedup.first().unwrap(), *dedup.last().unwrap())) <= 1e-7 {
        dedup.pop();
    }
    if dedup.len() < 3 {
        return Vec::new();
    }
    g::ensure_ccw(&mut dedup);
    if g::signed_area(&dedup) < 1e-8 {
        return Vec::new();
    }
    dedup
}

/// Narrow `single_poly` (the reprojected single-view contour or box at `z_mid`) against the
/// measured multiview footprint rectangle `mv.footprint_poly`.
/// Returns `Ok(clipped_ccw)` when the clipped footprint agrees geometrically with `mv`, or
/// `Err(reason)` when the contour disagrees so the caller can fall back to single-view.
pub fn narrow_footprint(
    single_poly: &[V2],
    mv: &MultiviewEvidence,
) -> Result<Vec<V2>, String> {
    let mv_area = g::signed_area(&mv.footprint_poly);
    if mv_area < 1e-7 {
        return Err("multiview_footprint_degenerate".into());
    }
    let clipped = clip_polygon_to_convex(single_poly, &mv.footprint_poly);
    if clipped.len() < 3 {
        return Err("geometry_disagreement: single-view footprint does not intersect multiview footprint".into());
    }
    let clipped_area = g::signed_area(&clipped);
    let frac = clipped_area / mv_area;
    if frac < MIN_CLIP_AREA_FRACTION {
        return Err(format!(
            "geometry_disagreement: clipped contour covers only {:.0}% of multiview footprint (min {:.0}%)",
            frac * 100.0,
            MIN_CLIP_AREA_FRACTION * 100.0,
        ));
    }
    Ok(clipped)
}

/// Clip a single-view projection (`poly_lo` / `poly_hi` or fresh revalidation contour) against
/// `mv_footprint`, falling back to `mv_footprint` if the single-view rays did not overlap it.
pub fn clip_or_fallback_poly(poly: &[V2], mv_footprint: &[V2]) -> Vec<V2> {
    let clipped = clip_polygon_to_convex(poly, mv_footprint);
    if clipped.len() >= 3 && g::signed_area(&clipped) >= 1e-7 {
        clipped
    } else {
        mv_footprint.to_vec()
    }
}

/// Build `evidence` JSON for adaptive selection replies (including `evidence_from` and
/// optional `multiview` / `multiview_fallback_reason`).
pub fn evidence_json(s: &super::snapshot::Snapshot, t: Option<&super::snapshot::Target>) -> Value {
    let evidence_from = t.map_or(
        if s.multiview.is_some() { "multiview" } else { "single_view" },
        |t| t.evidence_from,
    );
    let mv_fallback = t
        .and_then(|t| t.multiview_fallback_reason.as_deref())
        .or(s.multiview_fallback_reason.as_deref());
    let mut v = json!({
        "frame_id": s.frame_id,
        "box_norm": s.box_norm,
        "camera_down_acquisition": s.camera_down,
        "tool_volumes": s.tool.source,
        "jaw_open_width_m": s.tool.open_width_m,
        "max_grasp_width_m": s.tool.max_grasp_width_m,
        "torque_limits": s.torque_limits.as_ref().map(|(_, src)| *src),
        "payload_bound_kg": s.evidence.payload_kg.unwrap_or(super::feasibility::ASSUMED_PAYLOAD_KG),
        "payload_bound_source": if s.evidence.payload_kg.is_some() { "evidence" } else { "assumed" },
        "contour_error": s.evidence.contour_error,
    });
    if s.multiview.is_some() || mv_fallback.is_some() {
        v["evidence_from"] = json!(evidence_from);
    }
    if let Some(reason) = mv_fallback {
        v["multiview_fallback_reason"] = json!(reason);
    }
    if evidence_from == "multiview" {
        if let Some(mv) = &s.multiview {
            v["multiview"] = mv.to_json();
        }
    }
    if let Some(t) = t {
        v["footprint_source"] = json!(t.source.name());
        v["footprint_fallback_reason"] = json!(t.fallback_reason);
        v["footprint_vertices"] = json!(t.poly.len());
        v["footprint_centroid_m"] = json!(t.centroid);
        v["long_axis"] = json!(t.axis);
        v["aspect"] = json!(if t.aspect.is_finite() { Some(t.aspect) } else { None });
        v["axis_ambiguous"] = json!(t.axis_ambiguous);
        v["height_m"] = json!(t.height);
        v["height_source"] = json!(t.height_source);
        v["uncertainty"] = json!({
            "hard_error_m": t.hard_error_m, "scale_error_m": t.scale_error_m, "hand_eye_error_m": t.hand_eye_error_m,
            "contour_error_m": t.contour_error_m, "projection_spread_m": t.projection_spread_m, "table_error_m": super::snapshot::TABLE_ERROR_M,
            "view_distance_m": t.view_distance_m,
            "error_margin": t.margin.to_json(),
        });
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clip_removes_parallax_tail_and_preserves_concave_arc() {
        // 50x50 mm box with a 70 mm parallax tail along +x: clipping to the 50x50 (+2 mm) OBB
        // trims only the tail and leaves a 54x54 mm footprint.
        let stretched = vec![[0.225, -0.025], [0.345, -0.025], [0.345, 0.025], [0.225, 0.025]];
        let mv_rect = oriented_rect_ccw([0.25, 0.0], 0.050, 0.050, 0.0, FOOTPRINT_BOUND_MARGIN_M);
        let clipped = clip_polygon_to_convex(&stretched, &mv_rect);
        assert!(clipped.len() >= 4);
        let (x0, x1) = g::extent_along(&clipped, [0.25, 0.0], [1.0, 0.0]);
        let (y0, y1) = g::extent_along(&clipped, [0.25, 0.0], [0.0, 1.0]);
        assert!((x1 - x0 - 0.052).abs() < 1e-4, "x span {}", x1 - x0);
        assert!((y1 - y0 - 0.050).abs() < 1e-4, "y span {}", y1 - y0);

        // Concave C-shape inside a larger OBB stays concave (area strictly less than OBB).
        let mut concave = vec![
            [0.20, -0.02], [0.30, -0.02], [0.30, 0.02], [0.27, 0.02],
            [0.27, 0.00], [0.23, 0.00], [0.23, 0.02], [0.20, 0.02],
        ];
        g::ensure_ccw(&mut concave);
        let obb = oriented_rect_ccw([0.25, 0.0], 0.11, 0.05, 0.0, FOOTPRINT_BOUND_MARGIN_M);
        let kept = clip_polygon_to_convex(&concave, &obb);
        assert!((g::signed_area(&kept) - g::signed_area(&concave)).abs() < 1e-8);
    }
}
