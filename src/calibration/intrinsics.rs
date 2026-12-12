//! Validation of the intrinsics written to rebot-vision.

use serde_json::{json, Map, Value};

use super::{IMAGE_SIZE_PX, INTRINSIC_KEYS};

/// Validated intrinsics (W7 rules): fx..k3, width 640, height 360, marker_size optional.
pub fn validate_intrinsics(v: &Value) -> Result<Map<String, Value>, String> {
    checked_fields(v, true)
}

/// Old calibration records may contain only some intrinsics. Validate every
/// supplied field without synthesizing the ones that were never measured.
pub(super) fn validate_record(v: &Value) -> Result<(), String> {
    checked_fields(v, false).map(|_| ())
}

fn checked_fields(v: &Value, complete: bool) -> Result<Map<String, Value>, String> {
    let o = v.as_object().ok_or("intrinsics must be an object")?;
    let mut out = Map::new();
    for k in INTRINSIC_KEYS.into_iter().chain(["width", "height"]) {
        if !complete && !o.contains_key(k) {
            continue;
        }
        let x = o
            .get(k)
            .and_then(Value::as_f64)
            .filter(|x| x.is_finite())
            .ok_or_else(|| format!("intrinsics.{k} must be a finite number"))?;
        match k {
            "fx" | "fy" if !(100.0..=5000.0).contains(&x) => {
                return Err(format!("intrinsics.{k} must be in [100, 5000]"))
            }
            "cx" if !(x > 0.0 && x < IMAGE_SIZE_PX[0]) => {
                return Err("intrinsics.cx must be in (0, width)".into())
            }
            "cy" if !(x > 0.0 && x < IMAGE_SIZE_PX[1]) => {
                return Err("intrinsics.cy must be in (0, height)".into())
            }
            "k1" | "k2" | "k3" if x.abs() > 10.0 => {
                return Err(format!("intrinsics.{k} must be in [-10, 10]"))
            }
            "p1" | "p2" if x.abs() > 1.0 => {
                return Err(format!("intrinsics.{k} must be in [-1, 1]"))
            }
            "width" | "height" => {
                if x != IMAGE_SIZE_PX[usize::from(k == "height")] {
                    return Err("intrinsics.width / height must be 640 x 360".into());
                }
                out.insert(k.into(), json!(x as u32));
                continue;
            }
            _ => {}
        }
        out.insert(k.into(), json!(x));
    }
    if let Some(ms) = o.get("marker_size").filter(|v| !v.is_null()) {
        let ms = ms
            .as_f64()
            .filter(|x| x.is_finite() && *x > 0.0 && *x <= 1.0)
            .ok_or("intrinsics.marker_size must be in (0, 1] m")?;
        out.insert("marker_size".into(), json!(ms));
    }
    // the capture rotation stays with the values (backups, rollback, restore)
    match o.get(crate::camera_orientation::STAMP_KEY) {
        None | Some(Value::Null) => {}
        Some(v) => match v.as_u64() {
            Some(r @ (0 | 180)) => {
                out.insert(crate::camera_orientation::STAMP_KEY.into(), json!(r));
            }
            _ => return Err("intrinsics.capture_rotation_deg must be 0 or 180".into()),
        },
    }
    Ok(out)
}
