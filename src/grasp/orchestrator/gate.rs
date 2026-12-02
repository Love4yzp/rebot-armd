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

/// One complete, non-clipped, `align_guard`-passing frame bound to its camera pose.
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
}

impl JawGatePass {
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
    jaw_cut_counted(cam, views, span, [tcp_xy[0], tcp_xy[1], 0.0], [u[0], u[1], 0.0]).map(|(cut, _)| cut)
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
        cam, views, span, [tcp_xy[0], tcp_xy[1], 0.0], [u[0], u[1], 0.0],
        hard_error_m, open_width_m, max_grasp_width_cap,
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn evaluate_gate_3d(
    cam: &CamModel,
    views: &[View],
    span: HeightSpan,
    contact: Vec3,
    jaw: Vec3,
    hard_error_m: f64,
    open_width_m: f64,
    max_grasp_width_cap: Option<f64>,
) -> Result<JawGatePass, Stop> {
    let (cut, views_used) = jaw_cut_counted(cam, views, span, contact, jaw)?;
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
}

fn valid_box(b: &[f64; 4]) -> bool {
    b.iter().all(|x| x.is_finite()) && b[2] > b[0] && b[3] > b[1]
}

fn project_poly(cam: &CamModel, pose: &Pose, px: &[V2], z: f64) -> Option<Vec<V2>> {
    px.iter()
        .map(|p| cam.plane_point(pose, *p, z).map(|q| [q[0], q[1]]))
        .collect()
}

fn view_hull(
    cam: &CamModel,
    view: &View,
    span: HeightSpan,
    contact: Vec3,
    jaw: Vec3,
    v: V2,
) -> Option<ViewHull> {
    let tcp_xy = [contact[0], contact[1]];
    if !valid_box(&view.det.box_norm) || touches_border(&view.det.box_norm, cam.size) {
        return None;
    }
    let poly_hull = |pts_norm: &[V2], kind: PolyKind, require_area: bool| -> Option<ViewHull> {
        if pts_norm.len() < 3 || !pts_norm.iter().all(|p| p[0].is_finite() && p[1].is_finite()) {
            return None;
        }
        let px: Vec<V2> = pts_norm.iter().map(|p| cam.to_px(*p)).collect();
        let mut lo = project_poly(cam, &view.pose, &px, span.lo_z)?;
        let mut hi = project_poly(cam, &view.pose, &px, span.hi_z)?;
        if require_area {
            g::ensure_ccw(&mut lo);
            g::ensure_ccw(&mut hi);
            if g::signed_area(&lo) < 1e-8 || g::signed_area(&hi) < 1e-8 {
                return None;
            }
        }
        let (u_lo_a, u_hi_a) = g::jaw_extent_at_height(&lo, contact, jaw, span.lo_z);
        let (u_lo_b, u_hi_b) = g::jaw_extent_at_height(&hi, contact, jaw, span.hi_z);
        let (v_lo_a, v_hi_a) = g::extent_along(&lo, tcp_xy, v);
        let (v_lo_b, v_hi_b) = g::extent_along(&hi, tcp_xy, v);
        Some(ViewHull {
            u_lo: u_lo_a.min(u_lo_b),
            u_hi: u_hi_a.max(u_hi_b),
            v_lo: v_lo_a.min(v_lo_b),
            v_hi: v_hi_a.max(v_hi_b),
            kind,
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
    span: HeightSpan,
    contact: Vec3,
    jaw: Vec3,
) -> Result<(JawCut, usize), Stop> {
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

    let mut u_lo = f64::NEG_INFINITY;
    let mut u_hi = f64::INFINITY;
    let mut v_lo = f64::NEG_INFINITY;
    let mut v_hi = f64::INFINITY;
    let mut best_kind = PolyKind::Box;
    let mut used = 0usize;

    for view in views {
        let Some(h) = view_hull(cam, view, span, contact, jaw, v_hat) else {
            continue;
        };
        u_lo = u_lo.max(h.u_lo);
        u_hi = u_hi.min(h.u_hi);
        v_lo = v_lo.max(h.v_lo);
        v_hi = v_hi.min(h.v_hi);
        best_kind = best_kind.max(h.kind);
        used += 1;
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
    Ok((JawCut::new(u_lo, u_hi, best_kind.evidence()), used))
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
        };
        let pose = Pose::new(kinematics::axis_r(&[1.0, 0.0, 0.0], std::f64::consts::PI), [0.0, 0.0, 0.3]);
        let det = crate::grasp::parse_detections(
            &serde_json::json!([{"box_norm": [0.4375, 0.4444444444444444, 0.5625, 0.5555555555555556]}]),
            cam.size,
        ).pop().unwrap();
        let views = [View { det, pose, obb_corners_norm: None, label: "tilt_replay" }];
        let span = HeightSpan { lo_z: 0.1, hi_z: 0.1, source: "exact" };
        let contact = [0.0; 3];
        let horizontal = evaluate_gate_3d(&cam, &views, span, contact, [1.0, 0.0, 0.0], 0.0, 0.06, None).unwrap();
        assert!((horizontal.fit().unwrap().hi_m - 0.02).abs() < 1e-9);

        let (sin, cos) = 20.0f64.to_radians().sin_cos();
        let jaw = [cos, 0.0, sin];
        let err = evaluate_gate_3d(&cam, &views, span, contact, jaw, 0.0, 0.06, None).unwrap_err();
        assert!(matches!(err, Stop::Fail(ref code, _) if code == "OPENING"));
        let pass = evaluate_gate_3d(&cam, &views, span, contact, jaw, 0.0, 0.12, None).unwrap();
        let hi = pass.fit().unwrap().hi_m;
        assert!((hi - (0.02 * cos + 0.1 * sin)).abs() < 1e-9);
        assert!(matches!(pass.recheck_opening(0.06), Err(Stop::Fail(ref code, _)) if code == "OPENING"));
        println!("Tilted live jaw gate: horizontal edge 0.020 m, tilted edge {hi:.6} m, 0.060 m opening refused");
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
}
