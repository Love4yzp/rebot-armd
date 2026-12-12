//! Selection in one exposure. Capture time and generation are checked by the orchestrator.
use crate::grasp::{iou, Detection, MAX_CONTOUR_VERTICES};
use crate::grasp_select::geometry::{
    centroid, cross2, dot2, extent_along, signed_area, signed_dist, sub2, V2,
};
use crate::model::HolderLabel;
use crate::mview_stereo::footprint::{convex_hull, validate_polygon};
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Debug, PartialEq)]
pub struct Feature<'a> {
    pub source_index: usize,
    pub label: &'a str,
    pub center: V2,
    pub area: f64,
    pub major_px: f64,
    pub minor_px: f64,
    pub jaw_angle: f64,
}

#[derive(Clone, Copy)]
pub enum Selector<'a> {
    Click {
        point: V2,
        label: Option<&'a str>,
    },
    Box {
        bounds: [f64; 4],
        label: &'a str,
    },
    Track {
        label: &'a str,
        predicted: V2,
        area: f64,
        limits: (f64, f64, f64),
    },
}

#[derive(Debug, PartialEq)]
pub struct Ambiguous;

fn normalized(values: &[f64]) -> bool {
    values.iter().all(|v| (0.0..=1.0).contains(v))
}

fn valid_box(b: [f64; 4]) -> bool {
    normalized(&b) && b[0] < b[2] && b[1] < b[3]
}

fn contains([x0, y0, x1, y1]: [f64; 4], [x, y]: V2) -> bool {
    (x0..=x1).contains(&x) && (y0..=y1).contains(&y)
}

// A nonzero signed area alone does not exclude a crossing or an overlapping edge.
// The caller checks the vertex limit before this quadratic pass.
fn simple_polygon(p: &[V2]) -> bool {
    let n = p.len();
    let side = |a, b, c| cross2(sub2(b, a), sub2(c, a));
    for i in 0..n {
        let (a, b, next) = (p[i], p[(i + 1) % n], p[(i + 2) % n]);
        if a == b || (side(a, b, next) == 0.0 && dot2(sub2(a, b), sub2(next, b)) > 0.0) {
            return false;
        }
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (c, d) = (p[j], p[(j + 1) % n]);
            if (0..2)
                .all(|k| a[k].min(b[k]).max(c[k].min(d[k])) <= a[k].max(b[k]).min(c[k].max(d[k])))
                && side(a, b, c) * side(a, b, d) <= 0.0
                && side(c, d, a) * side(c, d, b) <= 0.0
            {
                return false;
            }
        }
    }
    true
}

// Several hull edges may yield the same minimum area. Preserve the mask planner's
// preference for the least absolute jaw rotation within its relative area tolerance.
fn jaw_geometry(hull: &[V2]) -> Option<(f64, f64, f64)> {
    const TOL: f64 = 1e-6;
    let wrap = |a: f64| (a + FRAC_PI_2).rem_euclid(PI) - FRAC_PI_2;
    let span = |dir| {
        let (lo, hi) = extent_along(hull, [0.0; 2], dir);
        hi - lo
    };
    let mut candidates = Vec::with_capacity(hull.len());
    let mut min_area = f64::INFINITY;
    for (p, q) in hull.iter().zip(hull.iter().cycle().skip(1)) {
        let theta = (q[1] - p[1]).atan2(q[0] - p[0]);
        let (s, c) = theta.sin_cos();
        let (a, b) = (span([c, s]), span([-s, c]));
        let area = a * b;
        if !area.is_finite() || area <= 0.0 {
            return None;
        }
        let major = wrap(if b > a { theta + FRAC_PI_2 } else { theta });
        let mut jaw = wrap(major + FRAC_PI_2);
        if (a - b).abs() <= TOL * a.max(b) && major.abs() < jaw.abs() {
            jaw = major;
        }
        min_area = min_area.min(area);
        candidates.push((a.max(b), a.min(b), jaw));
    }
    candidates
        .into_iter()
        .filter(|&(a, b, _)| a * b <= min_area * (1.0 + TOL))
        .min_by(|a, b| a.2.abs().total_cmp(&b.2.abs()))
}

fn analyze<'a>(
    index: usize,
    d: &'a Detection,
    [w, h]: V2,
    selector: Selector<'_>,
) -> Option<Feature<'a>> {
    // parse_detections uses "obj" for a missing label. It cannot prove a class binding.
    if !d.raw_score_valid
        || !normalized(&[d.score])
        || !valid_box(d.box_norm)
        || d.label.trim().is_empty()
        || d.label == "obj"
        || d.label.len() > HolderLabel::CAPACITY
        || d.label.chars().any(char::is_control)
    {
        return None;
    }
    let p = d.contour_norm.as_ref()?.as_ref().ok()?;
    validate_polygon(p, MAX_CONTOUR_VERTICES).ok()?;
    if !p.iter().all(|v| normalized(v)) || !simple_polygon(p) {
        return None;
    }
    let mut bounds = [1.0_f64, 1.0, 0.0, 0.0];
    for &[x, y] in p {
        bounds[0] = bounds[0].min(x);
        bounds[1] = bounds[1].min(y);
        bounds[2] = bounds[2].max(x);
        bounds[3] = bounds[3].max(y);
    }
    let center = centroid(p);
    let area = signed_area(p).abs();
    if !contains(d.box_norm, center) || iou(&bounds, &d.box_norm) < 0.5 {
        return None;
    }
    let matched = match selector {
        Selector::Click { point, label } => {
            label.is_none_or(|l| l == d.label)
                && contains(d.box_norm, point)
                && signed_dist(p, point) <= 1e-9
        }
        Selector::Box { bounds, label } => {
            label == d.label && valid_box(bounds) && iou(&bounds, &d.box_norm) >= 0.5
        }
        Selector::Track {
            label,
            predicted,
            area: expected,
            limits: (max_dist, min_ratio, max_ratio),
        } => {
            label == d.label
                && predicted.iter().all(|v| (-0.25..=1.25).contains(v))
                && (min_ratio..=max_ratio).contains(&(area / expected))
                && (center[0] - predicted[0]).hypot(center[1] - predicted[1]) <= max_dist
        }
    };
    if !matched {
        return None;
    }
    let pixels: Vec<_> = p.iter().map(|[x, y]| [x * w, y * h]).collect();
    let (major_px, minor_px, jaw_angle) = jaw_geometry(&convex_hull(&pixels))?;
    Some(Feature {
        source_index: index,
        label: &d.label,
        center,
        area,
        major_px,
        minor_px,
        jaw_angle,
    })
}

pub fn select<'a>(
    detections: &'a [Detection],
    size: V2,
    selector: Selector<'_>,
) -> Result<Option<Feature<'a>>, Ambiguous> {
    if !size.iter().all(|v| v.is_finite() && *v > 0.0) {
        return Ok(None);
    }
    let mut matches = detections
        .iter()
        .enumerate()
        .filter_map(|(i, d)| analyze(i, d, size, selector));
    let first = matches.next();
    if matches.next().is_some() {
        return Err(Ambiguous);
    }
    Ok(first)
}

#[cfg(test)]
mod tests;
