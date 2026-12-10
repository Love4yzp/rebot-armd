//! Frame-bound live jaw gate for top-down grasps (legacy and adaptive `-top`).
//!
//! Each accepted [`View`] binds one complete, non-clipped, `align_guard`-passing detection to the
//! camera pose at which it was captured. Polygon priority is:
//! `det.contour_norm` (`Some(Ok(..))`) -> optional `View.obb_corners_norm` -> `det.box_norm`.
//!
//! For every view, the polygon is projected onto `[span.lo_z, span.hi_z]` to obtain a conservative
//! closing-axis interval and tangential span relative to the settled TCP and closing axis `u`.
//! Intersecting hulls across independent views (e.g. centred + `probe_up` raised view) tightens
//! the geometric bound without ever letting scalar widths (`grasp_width_px`, cached depth widths)
//! enter the gate. [`JawGatePass`] can only be minted in this module, and [`super::Orchestrator::descend`]
//! requires `&JawGatePass`.
//!
//! A view whose box touches the image border (a long object seen close up) is evidence only
//! through its cross-section: the polygon is cut to the slab of half-width
//! [`CROSS_SECTION_HALF_M`] across the closing axis around the TCP, and the view is refused when a
//! polygon vertex or edge within [`BORDER_MARGIN_PX`] of the image border projects into that slab
//! (the border then cuts the object where the jaws close). Without any usable view, an optional
//! scan-view fallback (the request box seen at the start pose, whole object visible) is evaluated
//! alone; [`JawGatePass::width_source`] tells which evidence decided.

use super::probes::occlusion_guard;
use crate::grasp::{align_guard, touches_border, CamModel, Centred, Detection};
use crate::grasp_select::admission::{jaw_check, JawCut, JawFit};
use crate::grasp_select::geometry::{self as g, V2};
use crate::kinematics::{self, Pose, Vec3};
use crate::macro_action::{fail, Stop};

/// Half-width (m) around an accepted probe / depth / parallax top height.
pub const ACCEPTED_HEIGHT_TOL_M: f64 = 0.010;
/// Relative half-band around an accepted `height_priors` height (±20 %).
pub const PRIOR_HEIGHT_REL_TOL: f64 = 0.20;
/// Clearance below `approach_height_m` for the unbounded height ceiling (`probes.rs` `accept_height`).
pub const APPROACH_TOP_MARGIN_M: f64 = 0.020;
/// Minimum horizontal component of the settled jaw closing axis `u`.
const MIN_AXIS_HORIZ: f64 = 0.5;
/// Slack (m) for containment / non-empty intersection checks.
const SPAN_EPS_M: f64 = 1e-9;
/// Distance (px) from the image border within which a polygon vertex counts as cut by the border.
pub const BORDER_MARGIN_PX: f64 = 4.0;
/// Half-width (m) of the cross-section slab across the closing axis that a border-clipped view
/// must show uncut: half the 18 mm finger width plus 6 mm for centring and tracking error.
pub const CROSS_SECTION_HALF_M: f64 = 0.015;

/// `width_source` of a gate pass whose views all showed the whole object.
pub const WIDTH_SOURCE_FULL: &str = "full_view";
/// `width_source` when a border-clipped view's cross-section decided.
pub const WIDTH_SOURCE_CROSS_SECTION: &str = "cross_section";
/// `width_source` when only the scan-view fallback projected.
pub const WIDTH_SOURCE_SCAN: &str = "scan_view";

/// One `align_guard`-passing frame bound to its camera pose: complete and non-clipped, or (built by
/// [`View::from_frames_clipped`]) cut by the image border and used through its cross-section only.
#[derive(Debug, Clone)]
pub struct View {
    pub det: Detection,
    pub pose: Pose,
    /// Optional oriented bounding box corners in normalised image coordinates (tested / wired
    /// ahead of `det.box_norm` and behind `det.contour_norm`).
    pub obb_corners_norm: Option<[[f64; 2]; 4]>,
    pub label: &'static str,
}

impl View {
    /// Build a [`View`] from a settled detection and its frame set. Returns `None` if the box is
    /// invalid, clipped by the image border, or rejected by [`align_guard`].
    pub fn from_frames(
        last: &Detection,
        frames: &[Detection],
        pose: Pose,
        size: [f64; 2],
        label: &'static str,
    ) -> Option<Self> {
        if !valid_box(&last.box_norm) || align_guard(last, frames, size).is_err() {
            return None;
        }
        Some(Self {
            det: last.clone(),
            pose,
            obb_corners_norm: None,
            label,
        })
    }

    /// [`Self::from_frames`] that also accepts a box cut by the image border (the occlusion part
    /// of [`align_guard`] still applies). The gate uses such a view only through its uncut
    /// cross-section at the TCP.
    pub fn from_frames_clipped(
        last: &Detection,
        frames: &[Detection],
        pose: Pose,
        label: &'static str,
    ) -> Option<Self> {
        if !valid_box(&last.box_norm) || occlusion_guard(last, frames).is_err() {
            return None;
        }
        Some(Self {
            det: last.clone(),
            pose,
            obb_corners_norm: None,
            label,
        })
    }

    /// [`Self::from_centred`], else [`Self::from_frames_clipped`] of the same frames.
    pub fn from_centred_or_clipped(c: &Centred, size: [f64; 2], label: &'static str) -> Option<Self> {
        Self::from_centred(c, size, label)
            .or_else(|| Self::from_frames_clipped(&c.last, &c.frames, c.pose, label))
    }

    /// Build a [`View`] from a converged [`Centred`] result.
    pub fn from_centred(c: &Centred, size: [f64; 2], label: &'static str) -> Option<Self> {
        Self::from_frames(&c.last, &c.frames, c.pose, size, label)
    }

    /// Attach oriented bounding box corners in normalised image coordinates.
    pub fn with_obb(mut self, obb: [[f64; 2]; 4]) -> Self {
        self.obb_corners_norm = Some(obb);
        self
    }
}

/// Conservative base-frame z interval `[lo_z, hi_z]` (m) containing the object's top face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeightSpan {
    pub lo_z: f64,
    pub hi_z: f64,
    pub source: &'static str,
}

impl HeightSpan {
    fn max_top_h(approach_height_m: f64, close_h: f64) -> f64 {
        (approach_height_m - APPROACH_TOP_MARGIN_M).max(close_h).max(0.0)
    }

    /// Accepted `scale` / `parallax` / `depth` top height `h_m` above `table_z_m` (±10 mm).
    pub fn from_accepted(
        table_z_m: f64,
        h_m: f64,
        approach_height_m: f64,
        close_h: f64,
        source: &'static str,
    ) -> Self {
        let max_h = Self::max_top_h(approach_height_m, close_h);
        let lo_h = (h_m - ACCEPTED_HEIGHT_TOL_M).max(0.0).min(max_h);
        let hi_h = (h_m + ACCEPTED_HEIGHT_TOL_M).clamp(lo_h, max_h);
        Self { lo_z: table_z_m + lo_h, hi_z: table_z_m + hi_h, source }
    }

    /// Accepted multiview top-height interval `[lo_m, hi_m]` above `base_z_m` (fitted plane at
    /// object when fitted, else `table_z_m`): keeps the full measured upper bound without
    /// truncating to `approach_height_m - 0.020` (M4 + M5).
    pub fn from_multiview(base_z_m: f64, interval_m: [f64; 2]) -> Self {
        let lo_h = interval_m[0].max(0.0);
        let hi_h = interval_m[1].max(lo_h);
        Self { lo_z: base_z_m + lo_h, hi_z: base_z_m + hi_h, source: "multiview" }
    }

    /// Accepted `prior` top height `h_m` above `table_z_m` (0.8..1.2 h).
    pub fn from_prior(table_z_m: f64, h_m: f64, approach_height_m: f64, close_h: f64) -> Self {
        let max_h = Self::max_top_h(approach_height_m, close_h);
        let lo_h = ((1.0 - PRIOR_HEIGHT_REL_TOL) * h_m).max(0.0).min(max_h);
        let hi_h = ((1.0 + PRIOR_HEIGHT_REL_TOL) * h_m).clamp(lo_h, max_h);
        Self { lo_z: table_z_m + lo_h, hi_z: table_z_m + hi_h, source: "prior" }
    }

    /// Conservative `[h_min, h_max]` top-height bounds above `table_z_m` from a rejected `probe_up`
    /// ratio interval; falls back to [`Self::unbounded`] when the bounds are non-finite or
    /// inconsistent with `[0, max_top_h]`.
    pub fn from_probe_bounds(
        table_z_m: f64,
        bounds_h: [f64; 2],
        approach_height_m: f64,
        close_h: f64,
    ) -> Self {
        let max_h = Self::max_top_h(approach_height_m, close_h);
        let [raw_lo, raw_hi] = bounds_h;
        if !raw_hi.is_finite()
            || raw_hi <= 0.0
            || (raw_lo.is_finite() && (raw_lo >= max_h || raw_lo > raw_hi))
        {
            return Self::unbounded(table_z_m, approach_height_m, close_h);
        }
        let hi_h = raw_hi.min(max_h);
        let floor_h = close_h.max(0.0);
        let lo_h = if hi_h < floor_h {
            if raw_lo.is_finite() { raw_lo.clamp(0.0, hi_h) } else { 0.0 }
        } else if raw_lo.is_finite() {
            raw_lo.clamp(floor_h, hi_h)
        } else {
            floor_h
        };
        Self { lo_z: table_z_m + lo_h, hi_z: table_z_m + hi_h, source: "probe_ratio" }
    }

    /// No height measurement: `[table + close_h, table + approach_height_m - 0.02]`.
    pub fn unbounded(table_z_m: f64, approach_height_m: f64, close_h: f64) -> Self {
        let lo_h = close_h.max(0.0);
        let hi_h = Self::max_top_h(approach_height_m, lo_h);
        Self { lo_z: table_z_m + lo_h, hi_z: table_z_m + hi_h, source: "unbounded" }
    }
}

/// Sealed proof that the live jaw gate passed (or that `camera_mount.offset_m` is unset and the
/// unverified 1.6.1 pass-through was explicitly recorded). All fields are private and every
/// constructor lives in this module; [`super::Orchestrator::descend`] requires `&JawGatePass`.
#[derive(Debug, Clone)]
pub struct JawGatePass {
    fit: Option<JawFit>,
    cut: Option<JawCut>,
    hard_error_m: f64,
    open_width_m: f64,
    max_grasp_width_cap: Option<f64>,
    span_source: &'static str,
    views_used: usize,
    width_source: &'static str,
}

impl JawGatePass {
    /// Evidence that decided the cut: [`WIDTH_SOURCE_FULL`], [`WIDTH_SOURCE_CROSS_SECTION`] or
    /// [`WIDTH_SOURCE_SCAN`] (`unverified:no_lens_centre` for the unverified pass).
    pub fn width_source(&self) -> &'static str {
        self.width_source
    }

    pub fn fit(&self) -> Option<JawFit> {
        self.fit
    }

    pub fn cut(&self) -> Option<JawCut> {
        self.cut
    }

    pub fn is_verified(&self) -> bool {
        self.fit.is_some()
    }

    pub fn span_source(&self) -> &'static str {
        self.span_source
    }

    pub fn views_used(&self) -> usize {
        self.views_used
    }

    pub fn open_width_m(&self) -> f64 {
        self.open_width_m
    }

    /// Re-verify this pass against a reduced jaw opening (e.g. after `preopen` moves J7).
    pub fn recheck_opening(&self, open_width_m: f64) -> Result<Self, Stop> {
        let Some(cut) = self.cut else {
            return Ok(self.clone());
        };
        let fit = jaw_check(&cut, self.hard_error_m, open_width_m, self.max_grasp_width_cap)
            .map_err(|r| fail(&r.code, r.message))?;
        Ok(Self {
            fit: Some(fit),
            open_width_m,
            ..self.clone()
        })
    }
}

/// Explicit unverified pass-through ONLY when `camera_mount.offset_m` is unset (`lens_known == false`).
/// Fails closed with `NO_WIDTH_EVIDENCE` if called when the lens centre is known.
pub fn unverified_no_lens_centre(lens_known: bool) -> Result<JawGatePass, Stop> {
    if lens_known {
        return Err(fail(
            "NO_WIDTH_EVIDENCE",
            "unverified no-lens-centre pass is forbidden when camera_mount.offset_m is set",
        ));
    }
    Ok(JawGatePass {
        fit: None,
        cut: None,
        hard_error_m: f64::NAN,
        open_width_m: f64::NAN,
        max_grasp_width_cap: None,
        span_source: "unverified:no_lens_centre",
        views_used: 0,
        width_source: "unverified:no_lens_centre",
    })
}

/// Compute the live multi-view [`JawCut`] along settled closing axis `u` relative to `tcp_xy`
/// over `span` (`[lo_z, hi_z]`), intersecting hulls across all valid views.
pub fn jaw_cut(
    cam: &CamModel,
    views: &[View],
    span: HeightSpan,
    tcp_xy: V2,
    u: V2,
) -> Result<JawCut, Stop> {
    jaw_cut_counted(cam, views, None, span, [tcp_xy[0], tcp_xy[1], 0.0], [u[0], u[1], 0.0], None).map(|(cut, ..)| cut)
}

/// Evaluate the live frame-bound jaw gate and mint a [`JawGatePass`] on success.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_gate(
    cam: &CamModel,
    views: &[View],
    span: HeightSpan,
    tcp_xy: V2,
    u: V2,
    hard_error_m: f64,
    open_width_m: f64,
    max_grasp_width_cap: Option<f64>,
) -> Result<JawGatePass, Stop> {
    evaluate_gate_3d(
        cam, views, None, span, [tcp_xy[0], tcp_xy[1], 0.0], [u[0], u[1], 0.0],
        hard_error_m, open_width_m, max_grasp_width_cap,
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn evaluate_gate_3d(
    cam: &CamModel,
    views: &[View],
    scan_fallback: Option<&View>,
    span: HeightSpan,
    contact: Vec3,
    jaw: Vec3,
    hard_error_m: f64,
    open_width_m: f64,
    max_grasp_width_cap: Option<f64>,
) -> Result<JawGatePass, Stop> {
    evaluate_gate_3d_with_clip(
        cam, views, scan_fallback, span, contact, jaw, hard_error_m, open_width_m,
        max_grasp_width_cap, None,
    )
}

/// [`evaluate_gate_3d`] with an optional multiview convex XY footprint clip (`mv_footprint`) so
/// live top-down jaw checks apply the exact same measured XY clip as dry-run planning (Sim (b)).
#[allow(clippy::too_many_arguments)]
pub(super) fn evaluate_gate_3d_with_clip(
    cam: &CamModel,
    views: &[View],
    scan_fallback: Option<&View>,
    span: HeightSpan,
    contact: Vec3,
    jaw: Vec3,
    hard_error_m: f64,
    open_width_m: f64,
    max_grasp_width_cap: Option<f64>,
    mv_footprint: Option<&[V2]>,
) -> Result<JawGatePass, Stop> {
    let (cut, views_used, width_source) =
        jaw_cut_counted(cam, views, scan_fallback, span, contact, jaw, mv_footprint)?;
    let fit = jaw_check(&cut, hard_error_m, open_width_m, max_grasp_width_cap)
        .map_err(|r| fail(&r.code, r.message))?;
    Ok(JawGatePass {
        fit: Some(fit),
        cut: Some(cut),
        hard_error_m,
        open_width_m,
        max_grasp_width_cap,
        span_source: span.source,
        views_used,
        width_source,
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum PolyKind {
    Box = 0,
    Obb = 1,
    Contour = 2,
}

impl PolyKind {
    fn evidence(self) -> &'static str {
        match self {
            Self::Contour => "contour",
            Self::Obb => "obb",
            Self::Box => "box",
        }
    }
}

struct ViewHull {
    u_lo: f64,
    u_hi: f64,
    v_lo: f64,
    v_hi: f64,
    kind: PolyKind,
    clipped: bool,
}

fn valid_box(b: &[f64; 4]) -> bool {
    b.iter().all(|x| x.is_finite()) && b[2] > b[0] && b[3] > b[1]
}

fn project_poly(cam: &CamModel, pose: &Pose, px: &[V2], z: f64) -> Option<Vec<V2>> {
    px.iter()
        .map(|p| cam.plane_point(pose, *p, z).map(|q| [q[0], q[1]]))
        .collect()
}

/// Image-border sides (bit mask) within [`BORDER_MARGIN_PX`] of pixel `p`.
pub(super) fn border_sides(p: V2, size: [f64; 2]) -> u8 {
    let m = BORDER_MARGIN_PX;
    u8::from(p[0] <= m)
        | (u8::from(p[1] <= m) << 1)
        | (u8::from(p[0] >= size[0] - m) << 2)
        | (u8::from(p[1] >= size[1] - m) << 3)
}

/// Clip a polygon given in (u, v) coordinates to `v <= hi` (`sign` 1) or `v >= -hi` (`sign` -1).
fn clip_half(poly: &[V2], hi: f64, sign: f64) -> Vec<V2> {
    let inside = |p: &V2| sign * p[1] <= hi;
    let mut out = Vec::with_capacity(poly.len() + 2);
    for (i, a) in poly.iter().enumerate() {
        let b = &poly[(i + 1) % poly.len()];
        match (inside(a), inside(b)) {
            (true, true) => out.push(*b),
            (true, false) | (false, true) => {
                let t = (sign * hi - a[1]) / (b[1] - a[1]);
                out.push([a[0] + t * (b[0] - a[0]), sign * hi]);
                if inside(b) {
                    out.push(*b);
                }
            }
            (false, false) => {}
        }
    }
    out
}

/// Cross-section of a border-clipped polygon `px` (image px) at height `z`: the closing-axis
/// extent of its part within `|v| <= CROSS_SECTION_HALF_M` of the TCP, and the tangential extent of
/// the visible polygon. None when the border cuts the polygon inside that slab, or the polygon
/// does not reach the slab.
#[allow(clippy::too_many_arguments)]
fn cross_section(
    cam: &CamModel,
    pose: &Pose,
    px: &[V2],
    z: f64,
    contact: Vec3,
    jaw: Vec3,
    v_hat: V2,
    mv_footprint: Option<&[V2]>,
) -> Option<(f64, f64, f64, f64)> {
    let tcp_xy = [contact[0], contact[1]];
    let plane = project_poly(cam, pose, px, z)?;
    let to_uv = |pts: &[V2]| -> Vec<V2> {
        pts.iter()
            .map(|p| {
                let d = [p[0] - tcp_xy[0], p[1] - tcp_xy[1]];
                [d[0] * jaw[0] + d[1] * jaw[1], g::dot2(d, v_hat)]
            })
            .collect()
    };
    let uv_raw = to_uv(&plane);
    let half = CROSS_SECTION_HALF_M;
    let sides: Vec<u8> = px.iter().map(|p| border_sides(*p, cam.size)).collect();
    for i in 0..uv_raw.len() {
        let j = (i + 1) % uv_raw.len();
        if sides[i] != 0 && uv_raw[i][1].abs() <= half {
            return None;
        }
        // an edge along one border: its projection is the segment between the endpoints
        if sides[i] & sides[j] != 0 {
            let (lo, hi) = (uv_raw[i][1].min(uv_raw[j][1]), uv_raw[i][1].max(uv_raw[j][1]));
            if lo <= half && hi >= -half {
                return None;
            }
        }
    }
    let plane = match mv_footprint {
        Some(clip) => {
            let mut p = plane;
            g::ensure_ccw(&mut p);
            let c = crate::grasp_select::multiview::clip_polygon_to_convex(&p, clip);
            if c.len() < 3 {
                return None;
            }
            c
        }
        None => plane,
    };
    let uv = to_uv(&plane);
    let slab = clip_half(&clip_half(&uv, half, 1.0), half, -1.0);
    if slab.is_empty() {
        return None;
    }
    let (u_lo, u_hi) = slab
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[0]), hi.max(p[0])));
    let (v_lo, v_hi) = g::extent_along(&plane, tcp_xy, v_hat);
    let shift = (z - contact[2]) * jaw[2];
    Some((u_lo + shift, u_hi + shift, v_lo, v_hi))
}

fn view_hull(
    cam: &CamModel,
    view: &View,
    span: HeightSpan,
    contact: Vec3,
    jaw: Vec3,
    v: V2,
    mv_footprint: Option<&[V2]>,
) -> Option<ViewHull> {
    let tcp_xy = [contact[0], contact[1]];
    if !valid_box(&view.det.box_norm) {
        return None;
    }
    let clipped = touches_border(&view.det.box_norm, cam.size);
    let poly_hull = |pts_norm: &[V2], kind: PolyKind, require_area: bool| -> Option<ViewHull> {
        if pts_norm.len() < 3 || !pts_norm.iter().all(|p| p[0].is_finite() && p[1].is_finite()) {
            return None;
        }
        let px: Vec<V2> = pts_norm.iter().map(|p| cam.to_px(*p)).collect();
        let mut lo = project_poly(cam, &view.pose, &px, span.lo_z)?;
        let mut hi = project_poly(cam, &view.pose, &px, span.hi_z)?;
        if require_area || mv_footprint.is_some() {
            g::ensure_ccw(&mut lo);
            g::ensure_ccw(&mut hi);
            if require_area && (g::signed_area(&lo) < 1e-8 || g::signed_area(&hi) < 1e-8) {
                return None;
            }
        }
        if clipped {
            let a = cross_section(cam, &view.pose, &px, span.lo_z, contact, jaw, v, mv_footprint)?;
            let b = cross_section(cam, &view.pose, &px, span.hi_z, contact, jaw, v, mv_footprint)?;
            return Some(ViewHull {
                u_lo: a.0.min(b.0),
                u_hi: a.1.max(b.1),
                v_lo: a.2.min(b.2),
                v_hi: a.3.max(b.3),
                kind,
                clipped,
            });
        }
        if let Some(clip) = mv_footprint {
            lo = crate::grasp_select::multiview::clip_polygon_to_convex(&lo, clip);
            hi = crate::grasp_select::multiview::clip_polygon_to_convex(&hi, clip);
            if lo.len() < 3 || hi.len() < 3 {
                return None;
            }
        }
        let (v_lo_a, v_hi_a) = g::extent_along(&lo, tcp_xy, v);
        let (v_lo_b, v_hi_b) = g::extent_along(&hi, tcp_xy, v);
        let (u_lo_a, u_hi_a, u_lo_b, u_hi_b) = if mv_footprint.is_some() && jaw[2].abs() < 1e-6 {
            // Upright multiview top-down: measure the closing interval within the physical
            // finger-width slab `|v| <= CROSS_SECTION_HALF_M` around TCP (matching dry-run
            // `cut_interval_near` and border-clipped `cross_section`), so far-away curved tips
            // outside the 18 mm fingers do not inflate the opening check (Sim (b)).
            let slab_u = |poly: &[V2]| -> Option<(f64, f64)> {
                let uv: Vec<V2> = poly
                    .iter()
                    .map(|p| {
                        let d = [p[0] - tcp_xy[0], p[1] - tcp_xy[1]];
                        [d[0] * jaw[0] + d[1] * jaw[1], g::dot2(d, v)]
                    })
                    .collect();
                let slab = clip_half(&clip_half(&uv, CROSS_SECTION_HALF_M, 1.0), CROSS_SECTION_HALF_M, -1.0);
                (!slab.is_empty()).then(|| {
                    slab.iter()
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p[0]), b.max(p[0])))
                })
            };
            let (a0, a1) = slab_u(&lo).unwrap_or_else(|| g::jaw_extent_at_height(&lo, contact, jaw, span.lo_z));
            let (b0, b1) = slab_u(&hi).unwrap_or_else(|| g::jaw_extent_at_height(&hi, contact, jaw, span.hi_z));
            (a0, a1, b0, b1)
        } else {
            let (a0, a1) = g::jaw_extent_at_height(&lo, contact, jaw, span.lo_z);
            let (b0, b1) = g::jaw_extent_at_height(&hi, contact, jaw, span.hi_z);
            (a0, a1, b0, b1)
        };
        Some(ViewHull {
            u_lo: u_lo_a.min(u_lo_b),
            u_hi: u_hi_a.max(u_hi_b),
            v_lo: v_lo_a.min(v_lo_b),
            v_hi: v_hi_a.max(v_hi_b),
            kind,
            clipped,
        })
    };
    if let Some(Ok(pts)) = view.det.contour_norm.as_ref() {
        if let Some(h) = poly_hull(pts, PolyKind::Contour, true) {
            return Some(h);
        }
    }
    if let Some(obb) = view.obb_corners_norm.as_ref() {
        if let Some(h) = poly_hull(obb, PolyKind::Obb, false) {
            return Some(h);
        }
    }
    let b = view.det.box_norm;
    let box_corners = [[b[0], b[1]], [b[2], b[1]], [b[2], b[3]], [b[0], b[3]]];
    poly_hull(&box_corners, PolyKind::Box, false)
}

fn jaw_cut_counted(
    cam: &CamModel,
    views: &[View],
    scan_fallback: Option<&View>,
    span: HeightSpan,
    contact: Vec3,
    jaw: Vec3,
    mv_footprint: Option<&[V2]>,
) -> Result<(JawCut, usize, &'static str), Stop> {
    if !contact.iter().all(|p| p.is_finite()) {
        return Err(fail("NO_WIDTH_EVIDENCE", "non-finite TCP contact for live jaw gate"));
    }
    let u_norm = jaw[0].hypot(jaw[1]);
    if !u_norm.is_finite() || u_norm < MIN_AXIS_HORIZ || !jaw[2].is_finite() {
        return Err(fail(
            "NO_WIDTH_EVIDENCE",
            format!("degenerate horizontal jaw closing axis (norm {u_norm:.3})"),
        ));
    }
    let jaw = kinematics::unit(&jaw);
    if !span.lo_z.is_finite() || !span.hi_z.is_finite() || span.hi_z < span.lo_z - SPAN_EPS_M {
        return Err(fail("NO_WIDTH_EVIDENCE", "invalid height span for live jaw gate"));
    }
    let v_hat = g::perp2(g::unit2([jaw[0], jaw[1]]));

    let mut hulls: Vec<ViewHull> = views
        .iter()
        .filter_map(|view| view_hull(cam, view, span, contact, jaw, v_hat, mv_footprint))
        .collect();
    let mut width_source = if hulls.iter().any(|h| h.clipped) {
        WIDTH_SOURCE_CROSS_SECTION
    } else {
        WIDTH_SOURCE_FULL
    };
    // The scan view is used alone, and only when no acquisition view projects; it must show the
    // whole object (a clipped scan box is no evidence).
    if hulls.is_empty() {
        if let Some(h) = scan_fallback
            .and_then(|view| view_hull(cam, view, span, contact, jaw, v_hat, mv_footprint))
            .filter(|h| !h.clipped)
        {
            width_source = WIDTH_SOURCE_SCAN;
            hulls.push(h);
        }
    }
    let used = hulls.len();
    let (mut u_lo, mut u_hi) = (f64::NEG_INFINITY, f64::INFINITY);
    let (mut v_lo, mut v_hi) = (f64::NEG_INFINITY, f64::INFINITY);
    let mut best_kind = PolyKind::Box;
    for h in hulls {
        u_lo = u_lo.max(h.u_lo);
        u_hi = u_hi.min(h.u_hi);
        v_lo = v_lo.max(h.v_lo);
        v_hi = v_hi.min(h.v_hi);
        best_kind = best_kind.max(h.kind);
    }
    if used == 0 {
        return Err(fail(
            "NO_WIDTH_EVIDENCE",
            "no complete non-clipped view projects onto the height span",
        ));
    }
    if v_lo > SPAN_EPS_M || v_hi < -SPAN_EPS_M || v_lo > v_hi + SPAN_EPS_M {
        return Err(fail(
            "TARGET_DISPLACED",
            format!(
                "TCP lies outside target tangential span [{v_lo:.4}, {v_hi:.4}] m across the jaw closing axis"
            ),
        ));
    }
    if !u_lo.is_finite() || !u_hi.is_finite() || u_hi <= u_lo + SPAN_EPS_M {
        return Err(fail(
            "TARGET_DISPLACED",
            format!("multi-view closing-axis intervals are disjoint ([{u_lo:.4}, {u_hi:.4}] m)"),
        ));
    }
    Ok((JawCut::new(u_lo, u_hi, best_kind.evidence()), used, width_source))
}

#[cfg(test)]
mod sealed_token_tests {
    use super::*;

    #[test]
    fn tilted_live_jaw_gate_includes_target_height_in_physical_opening() {
        let cam = CamModel {
            rec: kinematics::axis_r(&[1.0, 0.0, 0.0], 0.0),
            offset: [0.0; 3],
            fx: 400.0,
            fy: 400.0,
            cx: 320.0,
            cy: 180.0,
            size: [640.0, 360.0],
            view: crate::camera_orientation::CamView::sensor(),
        };
        let pose = Pose::new(kinematics::axis_r(&[1.0, 0.0, 0.0], std::f64::consts::PI), [0.0, 0.0, 0.3]);
        let det = crate::grasp::parse_detections(
            &serde_json::json!([{"box_norm": [0.4375, 0.4444444444444444, 0.5625, 0.5555555555555556]}]),
            cam.size,
        ).pop().unwrap();
        let views = [View { det, pose, obb_corners_norm: None, label: "tilt_replay" }];
        let span = HeightSpan { lo_z: 0.1, hi_z: 0.1, source: "exact" };
        let contact = [0.0; 3];
        let horizontal = evaluate_gate_3d(&cam, &views, None, span, contact, [1.0, 0.0, 0.0], 0.0, 0.06, None).unwrap();
        assert!((horizontal.fit().unwrap().hi_m - 0.02).abs() < 1e-9);

        let (sin, cos) = 20.0f64.to_radians().sin_cos();
        let jaw = [cos, 0.0, sin];
        let err = evaluate_gate_3d(&cam, &views, None, span, contact, jaw, 0.0, 0.06, None).unwrap_err();
        assert!(matches!(err, Stop::Fail(ref code, _) if code == "OPENING"));
        let pass = evaluate_gate_3d(&cam, &views, None, span, contact, jaw, 0.0, 0.12, None).unwrap();
        let hi = pass.fit().unwrap().hi_m;
        assert!((hi - (0.02 * cos + 0.1 * sin)).abs() < 1e-9);
        assert!(matches!(pass.recheck_opening(0.06), Err(Stop::Fail(ref code, _)) if code == "OPENING"));
        println!("Tilted live jaw gate: horizontal edge 0.020 m, tilted edge {hi:.6} m, 0.060 m opening refused");
    }

    /// Camera looking straight down from z 0.3 (`pose_z`): image x = base x, image y = -base y.
    fn down_cam(pose_z: f64) -> (CamModel, Pose) {
        let cam = CamModel {
            rec: kinematics::axis_r(&[1.0, 0.0, 0.0], 0.0),
            offset: [0.0; 3],
            fx: 400.0,
            fy: 400.0,
            cx: 320.0,
            cy: 180.0,
            size: [640.0, 360.0],
            view: crate::camera_orientation::CamView::sensor(),
        };
        (cam, Pose::new(kinematics::axis_r(&[1.0, 0.0, 0.0], std::f64::consts::PI), [0.0, 0.0, pose_z]))
    }

    fn box_view(b: [f64; 4], pose: Pose, label: &'static str) -> View {
        let det = crate::grasp::parse_detections(&serde_json::json!([{ "box_norm": b }]), [640.0, 360.0]).pop().unwrap();
        View::from_frames_clipped(&det, std::slice::from_ref(&det), pose, label).unwrap()
    }

    const TOP: HeightSpan = HeightSpan { lo_z: 0.1, hi_z: 0.1, source: "exact" };

    /// Real B601-DM 2026-12-02: a ~18 cm banana seen close up runs past the top and bottom of the
    /// image. Its 30 mm cross-section at the TCP lies inside the image: that is width evidence.
    #[test]
    fn long_object_clipped_at_both_ends_measures_its_cross_section() {
        let (cam, pose) = down_cam(0.3);
        // 30 mm wide along base x (60 px at 0.2 m), longer than the image along base y
        let b = [290.0 / 640.0, 0.0, 350.0 / 640.0, 1.0];
        let view = box_view(b, pose, "centred");
        assert!(View::from_frames(&view.det, std::slice::from_ref(&view.det), pose, cam.size, "centred").is_none());
        let (cut, used, source) = jaw_cut_counted(&cam, std::slice::from_ref(&view), None, TOP, [0.0; 3], [1.0, 0.0, 0.0], None).unwrap();
        println!("clipped ends: cut [{:.4}, {:.4}] m, {used} view, {source}", cut.lo_m, cut.hi_m);
        assert!((cut.lo_m + 0.015).abs() < 1e-9 && (cut.hi_m - 0.015).abs() < 1e-9, "{cut:?}");
        assert_eq!((used, source, cut.evidence), (1, WIDTH_SOURCE_CROSS_SECTION, "box"));
        let pass = evaluate_gate_3d(&cam, std::slice::from_ref(&view), None, TOP, [0.0; 3], [1.0, 0.0, 0.0], 0.0, 0.06, Some(0.05)).unwrap();
        assert_eq!(pass.width_source(), WIDTH_SOURCE_CROSS_SECTION);
        // the existing gates still apply to the cross-section
        let err = evaluate_gate_3d(&cam, std::slice::from_ref(&view), None, TOP, [0.0; 3], [1.0, 0.0, 0.0], 0.0, 0.06, Some(0.02)).unwrap_err();
        assert!(matches!(err, Stop::Fail(ref c, _) if c != "NO_WIDTH_EVIDENCE"), "{err:?}");

        // a TCP 80 mm along the object reaches within the slab of the top border: no evidence
        let err = jaw_cut_counted(&cam, std::slice::from_ref(&view), None, TOP, [0.0, 0.08, 0.0], [1.0, 0.0, 0.0], None).unwrap_err();
        assert!(matches!(err, Stop::Fail(ref c, _) if c == "NO_WIDTH_EVIDENCE"), "{err:?}");
    }

    /// The border cuts the object where the jaws close: no evidence from that view; the request
    /// box at the scan pose (whole object visible) decides, and only when nothing else projects.
    #[test]
    fn border_across_the_cross_section_falls_back_to_the_scan_view() {
        let (cam, pose) = down_cam(0.3);
        // jaws closing along base x across a box cut by the left and right borders
        let across = box_view([0.0, 0.45, 1.0, 0.55], pose, "centred");
        let err = jaw_cut_counted(&cam, std::slice::from_ref(&across), None, TOP, [0.0; 3], [1.0, 0.0, 0.0], None).unwrap_err();
        assert!(matches!(err, Stop::Fail(ref c, ref m) if c == "NO_WIDTH_EVIDENCE" && m.contains("non-clipped")), "{err:?}");
        // a frame-filling box (detector box over the whole image) cuts every cross-section
        let full = box_view([0.0, 0.0, 1.0, 1.0], pose, "centred");
        for jaw in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            assert!(jaw_cut_counted(&cam, std::slice::from_ref(&full), None, TOP, [0.0; 3], jaw, None).is_err());
        }

        // scan view from z 0.6: object 0.30 m along base x, 20 mm along base y, whole in the image
        let (_, scan_pose) = down_cam(0.6);
        let scan = box_view([200.0 / 640.0, 172.0 / 360.0, 440.0 / 640.0, 188.0 / 360.0], scan_pose, "scan");
        let jaw_y = [0.0, 1.0, 0.0];
        let (cut, used, source) = jaw_cut_counted(&cam, std::slice::from_ref(&full), Some(&scan), TOP, [0.0; 3], jaw_y, None).unwrap();
        println!("scan fallback: cut [{:.4}, {:.4}] m, {used} view, {source}", cut.lo_m, cut.hi_m);
        assert!((cut.lo_m + 0.010).abs() < 1e-9 && (cut.hi_m - 0.010).abs() < 1e-9, "{cut:?}");
        assert_eq!((used, source), (1, WIDTH_SOURCE_SCAN));
        let pass = evaluate_gate_3d(&cam, std::slice::from_ref(&full), Some(&scan), TOP, [0.0; 3], jaw_y, 0.0, 0.06, Some(0.05)).unwrap();
        assert_eq!(pass.width_source(), WIDTH_SOURCE_SCAN);
        // too wide along the jaws in the scan view: the width gates refuse it
        let err = evaluate_gate_3d(&cam, std::slice::from_ref(&full), Some(&scan), TOP, [0.0; 3], [1.0, 0.0, 0.0], 0.0, 0.06, Some(0.05)).unwrap_err();
        assert!(matches!(err, Stop::Fail(ref c, _) if c != "NO_WIDTH_EVIDENCE"), "{err:?}");

        // an acquisition view that projects wins over the scan view
        let narrow = box_view([300.0 / 640.0, 0.0, 340.0 / 640.0, 1.0], pose, "centred");
        let (_, _, source) = jaw_cut_counted(&cam, &[narrow], Some(&scan), TOP, [0.0; 3], [1.0, 0.0, 0.0], None).unwrap();
        assert_eq!(source, WIDTH_SOURCE_CROSS_SECTION);
        let whole = box_view([300.0 / 640.0, 160.0 / 360.0, 340.0 / 640.0, 200.0 / 360.0], pose, "centred");
        let (_, _, source) = jaw_cut_counted(&cam, &[whole], Some(&scan), TOP, [0.0; 3], [1.0, 0.0, 0.0], None).unwrap();
        assert_eq!(source, WIDTH_SOURCE_FULL);
        // a scan box cut by the border is no evidence either
        let scan_cut = box_view([0.0, 172.0 / 360.0, 440.0 / 640.0, 188.0 / 360.0], scan_pose, "scan");
        assert!(jaw_cut_counted(&cam, std::slice::from_ref(&full), Some(&scan_cut), TOP, [0.0; 3], jaw_y, None).is_err());
    }

    #[test]
    fn unverified_no_lens_centre_fails_closed_when_lens_known() {
        let err = unverified_no_lens_centre(true).expect_err("must refuse when lens_known == true");
        match err {
            Stop::Fail(code, _) => assert_eq!(code, "NO_WIDTH_EVIDENCE"),
            other => panic!("expected Fail(NO_WIDTH_EVIDENCE), got {other:?}"),
        }
        let pass = unverified_no_lens_centre(false).expect("allowed when lens_known == false");
        assert!(!pass.is_verified());
        assert_eq!(pass.fit(), None);
        assert_eq!(pass.span_source(), "unverified:no_lens_centre");
    }

    #[test]
    fn multiview_xy_clip_and_untruncated_tall_top_in_live_jaw_gate() {
        let (cam, pose) = down_cam(0.45);
        // Wide single-view box (80 mm along x at z = 0.20 m) clipped by 50 mm multiview footprint.
        let wide = box_view([256.0 / 640.0, 140.0 / 360.0, 384.0 / 640.0, 220.0 / 360.0], pose, "centred");
        let span = HeightSpan::from_multiview(0.0, [0.19, 0.21]);
        assert!((span.hi_z - 0.21).abs() < 1e-9, "M5: tall top must not truncate");
        let mv_fp = crate::grasp_select::multiview::oriented_rect_ccw([0.0, 0.0], 0.050, 0.050, 0.0, 0.002);
        // Without XY clip, 0.075 m opening refuses OPENING; with XY clip (Sim (b)), passes cleanly.
        let unclipped = evaluate_gate_3d_with_clip(
            &cam, std::slice::from_ref(&wide), None, span, [0.0, 0.0, 0.06], [1.0, 0.0, 0.0], 0.005, 0.075, None, None,
        );
        assert!(matches!(unclipped, Err(Stop::Fail(ref c, _)) if c == "OPENING"), "{unclipped:?}");
        let clipped = evaluate_gate_3d_with_clip(
            &cam, std::slice::from_ref(&wide), None, span, [0.0, 0.0, 0.06], [1.0, 0.0, 0.0], 0.005, 0.075, None, Some(&mv_fp),
        );
        assert!(clipped.is_ok(), "XY-clipped live jaw gate must pass: {clipped:?}");
        // M5: tilted jaws include the full untruncated measured top (0.21 m) in projection.
        let (sin, cos) = 20.0f64.to_radians().sin_cos();
        let tilted = evaluate_gate_3d_with_clip(
            &cam, std::slice::from_ref(&wide), None, span, [0.0, 0.0, 0.06], [cos, 0.0, sin], 0.0, 0.08, None, Some(&mv_fp),
        );
        assert!(matches!(tilted, Err(Stop::Fail(ref c, _)) if c == "OPENING"), "tilted gate must include tall measured top: {tilted:?}");
    }
}
