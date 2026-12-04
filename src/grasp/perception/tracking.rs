use serde_json::Value;

use super::frames::{parse_contour, Detection, DetectionFrame};
use crate::grasp::{touches_border, GraspSetup};

/// ArUco markers of a trigger reply (`markers`: `[{id, corners: [[x, y] x 4]}]`, pixels of the
/// frame, the format calib_hover reads from rebot-vision's `aruco` pipeline). Entries without an
/// integer id or four finite corners are skipped.
pub fn parse_markers(raw: &Value) -> Vec<crate::mview_stereo::Marker> {
    raw.as_array().map(|a| a.iter().filter_map(|m| {
        let id = m.get("id").and_then(Value::as_i64)?;
        let c = m.get("corners").and_then(Value::as_array).filter(|c| c.len() == 4)?;
        let mut corners = [[0.0; 2]; 4];
        for (k, p) in c.iter().enumerate() {
            let p = p.as_array()?;
            corners[k] = [p.first()?.as_f64().filter(|x| x.is_finite())?, p.get(1)?.as_f64().filter(|x| x.is_finite())?];
        }
        Some(crate::mview_stereo::Marker { id, corners })
    }).collect()).unwrap_or_default()
}

pub(in crate::grasp) fn f(v: &Value, keys: &[&str]) -> Option<f64> {
    keys.iter().find_map(|k| v.get(*k).and_then(Value::as_f64)).filter(|x| x.is_finite())
}

/// Detector boxes → normalised boxes. Accepts `[cx, cy, w, h, score, label]` arrays and
/// objects with `box_norm`, or `format` `xyxy` / `xywh_center` / `xywh_top_left` (as the
/// cockpit's `parseDetections`), or centre `x`, `y`, `w`, `h` without `format` (rebot-vision
/// 1.2). Values above 1.05 are pixels of `size`. Objects may carry `angle_deg` (long side,
/// wrapped to [-90, 90)) and `angle_conf` (clamped to [0, 1]).
pub fn parse_detections(raw: &Value, size: [f64; 2]) -> Vec<Detection> {
    let Some(items) = raw.as_array() else { return Vec::new(); };
    let mut out = Vec::new();
    for item in items {
        let (label, raw_score_opt, cx, cy, w, h) = if let Some(a) = item.as_array().filter(|a| a.len() >= 5) {
            let n = |i: usize| a.get(i).and_then(Value::as_f64).filter(|x| x.is_finite());
            let (Some(cx), Some(cy), Some(w), Some(h), Some(s)) = (n(0), n(1), n(2), n(3), n(4)) else { continue };
            let label = a.get(5).map(|l| l.as_str().map(str::to_string).unwrap_or_else(|| l.to_string())).unwrap_or_else(|| "obj".into());
            (label, Some(s), cx, cy, w, h)
        } else if item.is_object() {
            let label = ["label", "name", "target", "class_name"].iter()
                .find_map(|k| item.get(*k).and_then(Value::as_str)).unwrap_or("obj").to_string();
            let raw_score_opt = f(item, &["score", "confidence"]);
            if let Some(b) = item.get("box_norm").and_then(Value::as_array).filter(|b| b.len() == 4) {
                let b: Vec<f64> = b.iter().filter_map(Value::as_f64).collect();
                if b.len() != 4 { continue; }
                (label, raw_score_opt, (b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0, b[2] - b[0], b[3] - b[1])
            } else {
                let arr = |k: &str| item.get(k).and_then(Value::as_array).filter(|b| b.len() >= 4)
                    .map(|b| b.iter().take(4).filter_map(Value::as_f64).collect::<Vec<_>>()).filter(|b| b.len() == 4);
                let bb = arr("bbox").or_else(|| arr("box"));
                match item.get("format").and_then(Value::as_str) {
                    Some("xyxy") => {
                        let (x0, y0, x1, y1) = match (&bb, f(item, &["x0", "x1"]), f(item, &["y0", "y1"])) {
                            (Some(b), _, _) => (b[0], b[1], b[2], b[3]),
                            _ => match (f(item, &["x1"]), f(item, &["x2"]), f(item, &["y1"]), f(item, &["y2"])) {
                                (Some(x1), Some(x2), Some(y1), Some(y2)) => (x1, y1, x2, y2),
                                _ => match (f(item, &["x0"]), f(item, &["x1"]), f(item, &["y0"]), f(item, &["y1"])) {
                                    (Some(a), Some(b), Some(c), Some(d)) => (a, c, b, d),
                                    _ => continue,
                                },
                            },
                        };
                        (label, raw_score_opt, (x0 + x1) / 2.0, (y0 + y1) / 2.0, x1 - x0, y1 - y0)
                    }
                    Some("xywh_center") => {
                        let (Some(cx), Some(cy), Some(w), Some(h)) = (f(item, &["cx", "x"]), f(item, &["cy", "y"]), f(item, &["w", "width"]), f(item, &["h", "height"])) else { continue };
                        (label, raw_score_opt, cx, cy, w, h)
                    }
                    Some("xywh_top_left") => {
                        let (x0, y0, w, h) = match &bb {
                            Some(b) => (b[0], b[1], b[2], b[3]),
                            None => match (f(item, &["x", "x0"]), f(item, &["y", "y0"]), f(item, &["w", "width"]), f(item, &["h", "height"])) {
                                (Some(a), Some(b), Some(c), Some(d)) => (a, b, c, d),
                                _ => continue,
                            },
                        };
                        (label, raw_score_opt, x0 + w / 2.0, y0 + h / 2.0, w, h)
                    }
                    // rebot-vision 1.2 (perception API 1) sent centre x, y, w, h without `format`
                    None if bb.is_none() => {
                        let (Some(cx), Some(cy), Some(w), Some(h)) = (f(item, &["cx", "x"]), f(item, &["cy", "y"]), f(item, &["w"]), f(item, &["h"])) else { continue };
                        (label, raw_score_opt, cx, cy, w, h)
                    }
                    _ => continue,
                }
            }
        } else { continue };
        let score = raw_score_opt.unwrap_or(0.0);
        if !(w > 0.0 && h > 0.0 && score.is_finite()) { continue; }
        let pixel = cx > 1.05 || cy > 1.05 || w > 1.05 || h > 1.05;
        let (sx, sy) = if pixel { (size[0], size[1]) } else { (1.0, 1.0) };
        let b = [(cx - w / 2.0) / sx, (cy - h / 2.0) / sy, (cx + w / 2.0) / sx, (cy + h / 2.0) / sy].map(|v| v.clamp(0.0, 1.0));
        if b[2] <= b[0] || b[3] <= b[1] { continue; }
        let angle_deg = item.is_object().then(|| f(item, &["angle_deg"])).flatten().map(|a| (a + 90.0).rem_euclid(180.0) - 90.0);
        let angle_conf = item.is_object().then(|| f(item, &["angle_conf"])).flatten().map(|c| c.clamp(0.0, 1.0));
        let grasp_width_px = item.is_object().then(|| f(item, &["grasp_width_px", "width_px"])).flatten().filter(|w| *w > 0.0);
        let mask_focus = item.is_object().then(|| item.get("mask_focus").and_then(Value::as_bool)).flatten().unwrap_or(false);
        let disp_fg = item.is_object().then(|| f(item, &["disp_fg"])).flatten();
        let disp_bg = item.is_object().then(|| f(item, &["disp_bg"])).flatten();
        let depth_conf = item.is_object().then(|| f(item, &["depth_conf"])).flatten().map(|c| c.clamp(0.0, 1.0));
        let length_px = item.is_object().then(|| f(item, &["length_px"])).flatten().filter(|l| *l > 0.0);
        let jaw_clear = item.is_object().then(|| item.get("jaw_clear").and_then(Value::as_bool)).flatten();
        let depth_angle_deg = item.is_object().then(|| f(item, &["depth_angle_deg"])).flatten().map(|a| (a + 90.0).rem_euclid(180.0) - 90.0);
        let depth_angle_conf = item.is_object().then(|| f(item, &["depth_angle_conf"])).flatten().map(|c| c.clamp(0.0, 1.0));
        let depth_width_px = item.is_object().then(|| f(item, &["depth_width_px"])).flatten().filter(|w| *w > 0.0);
        let raw_score_valid = raw_score_opt.is_some_and(|s| s.is_finite() && (0.0..=1.0).contains(&s));
        let contour_norm = item.get("contour").filter(|c| !c.is_null()).map(|c| parse_contour(c, pixel, size));
        out.push(Detection { label, score: score.clamp(0.0, 1.0), raw_score_valid, box_norm: b, angle_deg, angle_conf, grasp_width_px, mask_focus, disp_fg, disp_bg, depth_conf, length_px, jaw_clear,
            depth_angle_deg, depth_angle_conf, depth_width_px, contour_norm });
    }
    out
}

pub fn box_changed_px(a: &[f64; 4], b: &[f64; 4], size: [f64; 2]) -> bool {
    let dx0 = (a[0] - b[0]).abs() * size[0];
    let dy0 = (a[1] - b[1]).abs() * size[1];
    let dx1 = (a[2] - b[2]).abs() * size[0];
    let dy1 = (a[3] - b[3]).abs() * size[1];
    dx0 > 5.0 || dy0 > 5.0 || dx1 > 5.0 || dy1 > 5.0
}

/// A box spanning this fraction of the image width or height covers the frame along that axis
/// ([`Tracker::find`]).
pub const FRAME_FILL_FRAC: f64 = 0.9;

/// A detection with another label than the target's is the target ([`Tracker::find`]): IoU
/// of its box `b` with the `predicted` box at least `match_iou`, or its centre `dist_px` from
/// the predicted centre within `match_dist_px` with 0.5..2 times the predicted area or a box
/// spanning [`FRAME_FILL_FRAC`] of the image along an axis.
pub fn relabel_matches(b: &[f64; 4], predicted: &[f64; 4], dist_px: f64, setup: &GraspSetup) -> bool {
    let area = |b: &[f64; 4]| (b[2] - b[0]) * (b[3] - b[1]);
    let pred_area = area(predicted);
    let ratio = if pred_area > 0.0 { area(b) / pred_area } else { 0.0 };
    let fills = b[2] - b[0] >= FRAME_FILL_FRAC || b[3] - b[1] >= FRAME_FILL_FRAC;
    iou(b, predicted) >= setup.match_iou || (dist_px <= setup.match_dist_px && ((0.5..=2.0).contains(&ratio) || fills))
}

pub fn box_centre(b: &[f64; 4]) -> [f64; 2] { [(b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0] }

pub fn iou(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    let w = (a[2].min(b[2]) - a[0].max(b[0])).max(0.0);
    let h = (a[3].min(b[3]) - a[1].max(b[1])).max(0.0);
    let inter = w * h;
    let union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter;
    if union > 0.0 { inter / union } else { 0.0 }
}

pub(in crate::grasp) fn median(v: &mut [f64]) -> f64 {
    v.sort_by(|a, b| a.total_cmp(b));
    let n = v.len();
    if n % 2 == 1 { v[n / 2] } else { (v[n / 2 - 1] + v[n / 2]) / 2.0 }
}

/// Follows the picked target across frames: same label, and centre within the gate of the
/// predicted centre or IoU above `match_iou` with the predicted box. While the predicted box
/// touches the image border the gate is at least `acquire_dist_px`: the centre of a cut box
/// moves by up to half the hidden part as the box comes into view.
///
/// The tracker starts from a detection of the target, so it has been seen once. When no
/// same-label detection matches, a detection with another label is taken as the target (the
/// detector relabels an object seen close up, real B601-DM 2026-12-02: `banana` at the scan
/// pose, `vase` at the camera-down acquisition pose) when its IoU with the predicted box is at
/// least `match_iou`, or its centre is within `match_dist_px` of the predicted centre with 0.5..2
/// times the predicted area, or it spans [`FRAME_FILL_FRAC`] of the image along an axis (the
/// object is larger than the frame) with its centre within `match_dist_px`. Score thresholds
/// are unchanged.
#[derive(Debug, Clone)]
pub struct Tracker {
    pub label: String,
    /// Predicted box (normalised) of the target in the next frame.
    pub predicted: [f64; 4],
    pub gate_px: f64,
}

impl Tracker {
    pub fn find(&self, frame: &DetectionFrame, setup: &GraspSetup) -> Option<Detection> {
        let [w, h] = setup.image_size_px;
        let pc = box_centre(&self.predicted);
        let gate = if touches_border(&self.predicted, [w, h]) { self.gate_px.max(setup.acquire_dist_px) } else { self.gate_px };
        let dist = |d: &Detection| {
            let c = box_centre(&d.box_norm);
            ((c[0] - pc[0]) * w).hypot((c[1] - pc[1]) * h)
        };
        let same = |d: &&Detection| d.label.eq_ignore_ascii_case(&self.label);
        let nearest = |ds: Vec<(f64, &Detection)>| ds.into_iter().min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, d)| d.clone());
        let same_label = frame.detections.iter().filter(same)
            .map(|d| (dist(d), d))
            .filter(|(dist, d)| *dist <= gate || iou(&d.box_norm, &self.predicted) > setup.match_iou)
            .collect();
        if let Some(d) = nearest(same_label) { return Some(d); }
        let relabelled = frame.detections.iter().filter(|d| !same(d))
            .map(|d| (dist(d), d))
            .filter(|(dist, d)| relabel_matches(&d.box_norm, &self.predicted, *dist, setup))
            .collect();
        nearest(relabelled)
    }

    /// Re-centre the predicted box on `centre_norm`, its size times `scale` (the ratio of the
    /// target's optical depth where the box was seen to the depth now); the size is kept when
    /// `scale` is not finite or outside 0.1..10.
    pub fn predict_at_scaled(&mut self, centre_norm: [f64; 2], scale: f64) {
        if scale.is_finite() && (0.1..=10.0).contains(&scale) {
            let c = box_centre(&self.predicted);
            let [hw, hh] = [(self.predicted[2] - self.predicted[0]) * scale / 2.0, (self.predicted[3] - self.predicted[1]) * scale / 2.0];
            self.predicted = [c[0] - hw, c[1] - hh, c[0] + hw, c[1] + hh];
        }
        self.predict_at(centre_norm);
    }

    /// Re-centre the predicted box on `centre_norm`, keeping its size.
    pub fn predict_at(&mut self, centre_norm: [f64; 2]) {
        let c = box_centre(&self.predicted);
        let (dx, dy) = (centre_norm[0] - c[0], centre_norm[1] - c[1]);
        self.predicted = [self.predicted[0] + dx, self.predicted[1] + dy, self.predicted[2] + dx, self.predicted[3] + dy];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn det(label: &str, b: [f64; 4]) -> Detection {
        let mut d = parse_detections(&serde_json::json!([{"label": label, "score": 0.3, "box_norm": b}]), [640.0, 360.0]);
        d.remove(0)
    }

    fn frame(detections: Vec<Detection>) -> DetectionFrame {
        let now = std::time::Instant::now();
        DetectionFrame { frame_id: 1, captured_at: now, policy_captured_at: Some(now), image_size_px: [640.0, 360.0], detections, depth: None, model_generation: None, instance_id: None }
    }

    fn tracker(predicted: [f64; 4]) -> (Tracker, GraspSetup) {
        let setup = GraspSetup::default();
        (Tracker { label: "banana".into(), predicted, gate_px: setup.match_dist_px }, setup)
    }

    /// Real B601-DM 2026-12-02: the target seen as `banana` is labelled `vase` at the
    /// acquisition pose; at the same place (IoU >= match_iou) it is the target.
    #[test]
    fn relabelled_detection_at_the_predicted_box_is_the_target() {
        let (t, s) = tracker([0.40, 0.30, 0.60, 0.70]);
        let found = t.find(&frame(vec![det("vase", [0.41, 0.31, 0.61, 0.71])]), &s).expect("relabelled target");
        assert_eq!(found.label, "vase");
        // same label preferred over another label at the same place
        let found = t.find(&frame(vec![det("vase", [0.40, 0.30, 0.60, 0.70]), det("banana", [0.42, 0.32, 0.62, 0.72])]), &s).unwrap();
        assert_eq!(found.label, "banana");
        // centre within match_dist_px (33.5 px) and similar area, IoU 0.27 below match_iou
        let (t, s) = tracker([0.45, 0.40, 0.55, 0.60]);
        let found = t.find(&frame(vec![det("vase", [0.49, 0.46, 0.59, 0.66])]), &s).expect("near, similar area");
        assert_eq!(found.label, "vase");
    }

    #[test]
    fn another_object_elsewhere_is_not_the_target() {
        let (t, s) = tracker([0.40, 0.30, 0.60, 0.70]);
        assert_eq!(t.find(&frame(vec![det("bottle", [0.75, 0.30, 0.95, 0.70]), det("person", [0.0, 0.0, 0.08, 0.1])]), &s), None);
        // near but much smaller (area ratio < 0.5): not the same object
        assert_eq!(t.find(&frame(vec![det("cup", [0.47, 0.45, 0.53, 0.55])]), &s), None);
    }

    /// Real B601-DM 2026-12-02: at the acquisition pose the object fills the frame
    /// ([0.357, 0.004, 0.65, 0.987]); the predicted box keeps the scan pose's size.
    #[test]
    fn frame_filling_box_is_the_target_by_its_centre() {
        let (t, s) = tracker([0.46, 0.40, 0.54, 0.60]);
        let found = t.find(&frame(vec![det("vase", [0.357, 0.004, 0.65, 0.987])]), &s).expect("frame-filling target");
        assert_eq!(found.label, "vase");
        // the same box with its centre far from the prediction is not taken
        let (t, s) = tracker([0.16, 0.40, 0.24, 0.60]);
        assert_eq!(t.find(&frame(vec![det("vase", [0.357, 0.004, 0.65, 0.987])]), &s), None);
    }
}
