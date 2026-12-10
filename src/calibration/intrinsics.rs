//! Validation of the intrinsics written to rebot-vision.

use serde_json::{json, Map, Value};

use super::{IMAGE_SIZE_PX, INTRINSIC_KEYS};

/// Validated intrinsics (W7 rules): fx..k3, width 640, height 360, marker_size optional.
pub fn validate_intrinsics(v: &Value) -> Result<Map<String, Value>, String> {
    let o = v.as_object().ok_or("intrinsics must be an object")?;
    let num = |k: &str| o.get(k).and_then(Value::as_f64).filter(|x| x.is_finite()).ok_or(format!("intrinsics.{k} must be a finite number"));
    let mut out = Map::new();
    for k in INTRINSIC_KEYS { out.insert(k.into(), json!(num(k)?)); }
    let (w, h) = (num("width")?, num("height")?);
    if w != IMAGE_SIZE_PX[0] || h != IMAGE_SIZE_PX[1] { return Err("intrinsics.width / height must be 640 x 360".into()); }
    let g = |k: &str| out[k].as_f64().unwrap_or(f64::NAN);
    for k in ["fx", "fy"] { if !(100.0..=5000.0).contains(&g(k)) { return Err(format!("intrinsics.{k} must be in [100, 5000]")); } }
    if !(g("cx") > 0.0 && g("cx") < w) { return Err("intrinsics.cx must be in (0, width)".into()); }
    if !(g("cy") > 0.0 && g("cy") < h) { return Err("intrinsics.cy must be in (0, height)".into()); }
    for k in ["k1", "k2", "k3"] { if g(k).abs() > 10.0 { return Err(format!("intrinsics.{k} must be in [-10, 10]")); } }
    for k in ["p1", "p2"] { if g(k).abs() > 1.0 { return Err(format!("intrinsics.{k} must be in [-1, 1]")); } }
    out.insert("width".into(), json!(640));
    out.insert("height".into(), json!(360));
    if let Some(ms) = o.get("marker_size").filter(|v| !v.is_null()) {
        let ms = ms.as_f64().filter(|x| x.is_finite() && *x > 0.0 && *x <= 1.0).ok_or("intrinsics.marker_size must be in (0, 1] m")?;
        out.insert("marker_size".into(), json!(ms));
    }
    // the capture rotation stays with the values (backups, rollback, restore)
    match o.get(crate::camera_orientation::STAMP_KEY) {
        None | Some(Value::Null) => {}
        Some(v) => match v.as_u64() {
            Some(0) => {}
            Some(180) => { out.insert(crate::camera_orientation::STAMP_KEY.into(), json!(180)); }
            _ => return Err("intrinsics.capture_rotation_deg must be 0 or 180".into()),
        },
    }
    Ok(out)
}
