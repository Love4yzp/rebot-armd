//! Geometry-derived depth sweep height range, coarse sweep step scaling, and inverse-depth ray sweep.

use crate::kinematics::{self, Vec3};
use crate::{ncc, ncc_nearest_last, prof_count, to_half, Camera, PView, Params, ProfT, Tmpl};

/// A feature's sweep starts this far below the table plane (m).
pub const DEPTH_BELOW_TABLE_M: f64 = 0.02;
/// A feature outside the object box is swept at most this far above the table (m).
pub const TABLE_SWEEP_ABOVE_M: f64 = 0.01;
/// Historical reference in-box sweep upper bound above the table (m), used to scale the coarse
/// sweep step so sample count stays roughly constant for taller height ranges.
pub const DEFAULT_SWEEP_MAX_HEIGHT_M: f64 = 0.12;
/// Minimum / maximum geometry-derived in-box sweep upper bound above the table (m).
pub const MAX_HEIGHT_MIN_M: f64 = 0.05;
pub const MAX_HEIGHT_MAX_M: f64 = 0.60;
/// Clearance kept below the lowest camera centre above the table plane (m).
pub const CAMERA_CLEARANCE_M: f64 = 0.05;
/// Reference in-box height range length (`DEFAULT_SWEEP_MAX_HEIGHT_M + DEPTH_BELOW_TABLE_M`, m).
pub const REF_SWEEP_RANGE_M: f64 = DEFAULT_SWEEP_MAX_HEIGHT_M + DEPTH_BELOW_TABLE_M;
/// Upper cap on the coarse sweep step (full-resolution px per depth sample): 2.0 full-res px =
/// 1.0 half-resolution pixel, the Nyquist bound for nearest-pixel half-resolution NCC so sharp
/// edges are not skipped as the height range grows.
pub const MAX_COARSE_STEP_PX: f64 = 2.0;

/// Geometry-derived in-box sweep upper bound above the table plane (m): the lowest camera height
/// above the table plane across `cams`, minus [`CAMERA_CLEARANCE_M`], clamped to
/// `[[MAX_HEIGHT_MIN_M], [MAX_HEIGHT_MAX_M]]`. Falls back to [`DEFAULT_SWEEP_MAX_HEIGHT_M`] if
/// `cams` is empty or non-finite.
pub fn geometry_max_height_m(cams: &[Camera], p: &Params) -> f64 {
    let min_h = cams.iter().map(|c| p.height(&c.c)).filter(|h| h.is_finite()).fold(f64::INFINITY, f64::min);
    if min_h.is_finite() { (min_h - CAMERA_CLEARANCE_M).clamp(MAX_HEIGHT_MIN_M, MAX_HEIGHT_MAX_M) } else { DEFAULT_SWEEP_MAX_HEIGHT_M }
}

/// Effective in-box sweep upper bound above the table plane (m): [`geometry_max_height_m`]
/// optionally narrowed (never widened) by `p.max_height_m`, clamped to
/// `[[MAX_HEIGHT_MIN_M], [MAX_HEIGHT_MAX_M]]`.
pub fn effective_max_height_m(cams: &[Camera], p: &Params) -> f64 {
    let geom = geometry_max_height_m(cams, p);
    match p.max_height_m.filter(|v| v.is_finite()) {
        Some(cap) => geom.min(cap).clamp(MAX_HEIGHT_MIN_M, MAX_HEIGHT_MAX_M),
        None => geom,
    }
}

/// Coarse sweep step (full-resolution pixels of image motion per depth sample) scaled with the
/// sweep height range length `range_m = z_hi - z_lo` relative to [`REF_SWEEP_RANGE_M`] (0.14 m):
/// `min(2 * sweep_step_px * max(1.0, range_m / REF_SWEEP_RANGE_M), max(2 * sweep_step_px, MAX_COARSE_STEP_PX))`.
pub fn coarse_sweep_step_px(sweep_step_px: f64, range_m: f64) -> f64 {
    let base = 2.0 * sweep_step_px;
    let scale = if range_m.is_finite() && range_m > REF_SWEEP_RANGE_M { range_m / REF_SWEEP_RANGE_M } else { 1.0 };
    (base * scale).min(base.max(MAX_COARSE_STEP_PX))
}

pub(crate) enum SweepEnd { NoPeak, Ambiguous }

/// The projection into a target camera of the point at inverse optical depth w on a source ray:
/// w X_cam(w) = w a + b (a = R_t^T (c_s - c_t), b = R_t^T d), so a pixel costs a few
/// multiply-adds and one division per depth sample.
pub(crate) struct RayProj { a: Vec3, b: Vec3, fx: f64, fy: f64, cx: f64, cy: f64 }

impl RayProj {
    pub(crate) fn new(src: &Camera, d: &Vec3, t: &Camera) -> Self {
        let rt = kinematics::transpose(&t.r);
        Self { a: kinematics::mat_vec(&rt, &kinematics::sub(&src.c, &t.c)), b: kinematics::mat_vec(&rt, d), fx: t.fx, fy: t.fy, cx: t.cx, cy: t.cy }
    }
    /// As [`Camera::project`] of the point at inverse depth `w` (> 0).
    #[inline]
    pub(crate) fn at(&self, w: f64) -> Option<[f64; 2]> {
        let z = self.a[2] * w + self.b[2];
        if z <= 0.01 * w { return None; }
        let inv = 1.0 / z;
        Some([self.fx * (self.a[0] * w + self.b[0]) * inv + self.cx, self.fy * (self.a[1] * w + self.b[1]) * inv + self.cy])
    }
    /// Intersect `[w_lo, w_hi]` with the inverse-depth sub-interval where this ray projects in
    /// front of the target camera (`z > 0.01 w`) and inside `[0, w_px] x [0, h_px]`.
    pub(crate) fn clip_interval(&self, mut w_lo: f64, mut w_hi: f64, w_px: f64, h_px: f64) -> Option<(f64, f64)> {
        let mut clip = |alpha: f64, beta: f64| -> bool {
            if alpha > 1e-12 { w_lo = w_lo.max(-beta / alpha); }
            else if alpha < -1e-12 { w_hi = w_hi.min(-beta / alpha); }
            else if beta < 0.0 { return false; }
            w_lo <= w_hi
        };
        let (a, b) = (&self.a, &self.b);
        if !clip(a[2] - 0.01, b[2]) { return None; }
        if !clip(self.fx * a[0] + self.cx * a[2], self.fx * b[0] + self.cx * b[2]) { return None; }
        if !clip(-self.fx * a[0] + (w_px - self.cx) * a[2], -self.fx * b[0] + (w_px - self.cx) * b[2]) { return None; }
        if !clip(self.fy * a[1] + self.cy * a[2], self.fy * b[1] + self.cy * b[2]) { return None; }
        if !clip(-self.fy * a[1] + (h_px - self.cy) * a[2], -self.fy * b[1] + (h_px - self.cy) * b[2]) { return None; }
        (w_hi > w_lo).then_some((w_lo, w_hi))
    }
}

/// Sweep the ray of `px` in `src` (inverse depth, world z between `z_lo` and `z_hi`) against
/// `targets`: coarse on the half-resolution images with `tc`, then (with `tf`) refined at full
/// resolution. Returns the inverse optical depth (1/m).
pub(crate) fn sweep(src: &Camera, px: [f64; 2], tc: &Tmpl, tf: Option<&Tmpl>, targets: &[&PView], z_lo: f64, z_hi: f64, p: &Params) -> Result<f64, SweepEnd> {
    let d = src.ray(px);
    if d[2] > -1e-3 { return Err(SweepEnd::NoPeak); }
    let z_far = (z_lo - src.c[2]) / d[2];
    let z_near = ((z_hi - src.c[2]) / d[2]).max(0.05);
    if z_far.is_nan() || z_near.is_nan() || z_far <= z_near { return Err(SweepEnd::NoPeak); }
    let (mut w0, mut w1) = (1.0 / z_far, 1.0 / z_near);
    let proj: Vec<RayProj> = targets.iter().map(|v| RayProj::new(src, &d, &v.cam)).collect();
    for (v, pr) in targets.iter().zip(&proj) {
        let Some((lo, hi)) = pr.clip_interval(w0, w1, v.full.w as f64, v.full.h as f64) else {
            return Err(SweepEnd::NoPeak);
        };
        w0 = lo;
        w1 = hi;
    }
    let mut span: f64 = 0.0;
    for pr in &proj {
        match (pr.at(w0), pr.at(w1)) {
            (Some(a), Some(b)) => span = span.max((a[0] - b[0]).hypot(a[1] - b[1])),
            _ => span = span.max(800.0),
        }
    }
    let step = coarse_sweep_step_px(p.sweep_step_px, (z_hi - z_lo).max(0.0));
    let n = ((span / step).ceil() as usize).clamp(2, 600);
    let dw = (w1 - w0) / n as f64;
    let t_coarse = ProfT::start();
    prof_count(if tf.is_some() { "sweep.fwd_calls" } else { "sweep.back_calls" }, 1);
    prof_count("sweep.coarse_samples", (n + 1) as u64);
    let mut scores = vec![f32::NEG_INFINITY; n + 1];
    let mut last = vec![None; targets.len()];
    for (i, s) in scores.iter_mut().enumerate() {
        let w = w0 + i as f64 * dw;
        let mut sum = 0.0f32;
        let mut ok = true;
        for ((v, pr), last) in targets.iter().zip(&proj).zip(last.iter_mut()) {
            match pr.at(w).and_then(|q| { let h = to_half(q); ncc_nearest_last(v.half, tc, h[0], h[1], last) }) {
                Some(c) => sum += c,
                None => { ok = false; break; }
            }
        }
        if ok { *s = sum / targets.len() as f32; }
    }
    t_coarse.stop(if tf.is_some() { "sweep.coarse_ms" } else { "sweep.back_coarse_ms" });
    let (ib, &best) = scores.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).ok_or(SweepEnd::NoPeak)?;
    if f64::from(best) < p.sweep_min { return Err(SweepEnd::NoPeak); }
    // best separate peak: local maxima at least 3 px of image motion from the best
    let excl = (3.0 / step).ceil().max(1.0) as usize;
    let mut second = f32::NEG_INFINITY;
    for i in 0..=n {
        if i.abs_diff(ib) <= excl || !scores[i].is_finite() { continue; }
        let l = if i > 0 { scores[i - 1] } else { f32::NEG_INFINITY };
        let r = if i < n { scores[i + 1] } else { f32::NEG_INFINITY };
        if scores[i] >= l && scores[i] >= r { second = second.max(scores[i]); }
    }
    if second.is_finite() && (1.0 - f64::from(best)) > p.ratio * (1.0 - f64::from(second)) { return Err(SweepEnd::Ambiguous); }
    let wb = w0 + ib as f64 * dw;
    let Some(tf) = tf else { return Ok(wb); };
    // full resolution: bilinear scores at fixed p.sweep_step_px spacing over +-step around wb, parabola
    let score_at = |w: f64| -> f32 {
        let x = src.at_inv_depth(&d, w);
        let mut sum = 0.0f32;
        for v in targets {
            match v.cam.project(&x).and_then(|q| ncc(v.full, tf, q[0], q[1], true)) {
                Some(c) => sum += c,
                None => return f32::NEG_INFINITY,
            }
        }
        sum / targets.len() as f32
    };
    let q = dw * (p.sweep_step_px / step);
    let half_k = ((step / p.sweep_step_px).ceil() as i32).clamp(4, 8);
    let t_fine = ProfT::start();
    let fine: Vec<(f64, f32)> = (-half_k..=half_k).map(|k| { let w = wb + f64::from(k) * q; (w, score_at(w)) }).collect();
    t_fine.stop("sweep.fine_ms");
    let (k, _) = fine.iter().enumerate().max_by(|a, b| a.1.1.total_cmp(&b.1.1)).ok_or(SweepEnd::NoPeak)?;
    let mut w = fine[k].0;
    if k > 0 && k + 1 < fine.len() {
        let (a, b, c) = (f64::from(fine[k - 1].1), f64::from(fine[k].1), f64::from(fine[k + 1].1));
        let den = a - 2.0 * b + c;
        if a.is_finite() && c.is_finite() && den < -1e-9 { w += 0.5 * (a - c) / den * q; }
    }
    Ok(w.clamp(w0, w1))
}
