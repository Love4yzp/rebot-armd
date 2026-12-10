//! Calibration fingerprints (change detection, not security).

use serde_json::{json, Value};

use super::{ToolCalibration, INTRINSIC_KEYS};
use crate::kinematics::Correction;
use crate::model::CameraMount;

/// FNV-1a 64 of `s`, 16 hex digits (change detection, not security).
fn fnv64(s: &str) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in s.bytes() { h ^= u64::from(b); h = h.wrapping_mul(0x0000_0100_0000_01b3); }
    format!("{h:016x}")
}

/// Fingerprint of a camera calibration: the intrinsics (fx..k3) and X = T_end_cam
/// (`q_end_cam`, `offset_m`, and the image rotation they were captured in when not 0). A
/// fingertip measurement is bound to it.
pub fn x_fingerprint(intrinsics: Option<&Value>, mount: &CameraMount) -> String {
    let intr: Vec<Value> = INTRINSIC_KEYS.iter().map(|k| intrinsics.and_then(|i| i.get(*k)).and_then(Value::as_f64).map_or(Value::Null, |v| json!(v))).collect();
    let x = format!("x1|{}|{}|{}", Value::Array(intr), json!(mount.q_end_cam), json!(mount.offset_m));
    // the capture image rotation is part of X; 0 keeps the fingerprints of older files
    match mount.capture_rotation_deg.unwrap_or(0) {
        0 => fnv64(&x),
        r => fnv64(&format!("{x}|r{r}")),
    }
}

/// Fingerprint of everything an acceptance depends on: [`x_fingerprint`], the kinematic
/// correction, the joint zero (offsets, method, time), the measured tool record, and the active
/// tool configuration digest.
pub fn fingerprint(
    x_fp: &str,
    kin: Option<&Correction>,
    offsets: &[f32],
    zero: Option<&crate::joint_zero::JointZero>,
    tool: Option<&ToolCalibration>,
    active_tool_digest: Option<&str>,
) -> String {
    let z = zero.map(|z| json!([z.method, z.set_at]));
    let t = tool.map(|t| json!([t.tool_id, t.tip_cam_m, t.gripper_opening, t.edge_to_low_m, t.tool_config_digest]));
    fnv64(&format!("f1|{x_fp}|{}|{}|{}|{}|{}", json!(kin), json!(offsets), json!(z), json!(t), json!(active_tool_digest)))
}

/// Legacy pre-tool-pack fingerprint (omitting `tool_config_digest` and `active_tool_digest`),
/// accepted only for legacy unkeyed stock `AcceptanceRecord` entries.
pub fn legacy_fingerprint(
    x_fp: &str,
    kin: Option<&Correction>,
    offsets: &[f32],
    zero: Option<&crate::joint_zero::JointZero>,
    tool: Option<&ToolCalibration>,
) -> String {
    let z = zero.map(|z| json!([z.method, z.set_at]));
    let t = tool.map(|t| json!([t.tool_id, t.tip_cam_m, t.gripper_opening, t.edge_to_low_m]));
    fnv64(&format!("f1|{x_fp}|{}|{}|{}|{}", json!(kin), json!(offsets), json!(z), json!(t)))
}
