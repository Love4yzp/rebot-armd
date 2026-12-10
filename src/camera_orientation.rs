//! Camera image orientation (`/userdata/local/camera.conf`, shared with the reCamera supervisor).
//!
//! The reCamera applies `CAM_MIRROR` / `CAM_FLIP` / `CAM_ROTATION` at VI init, before VPSS, so
//! every consumer of rebot-vision (YOLO, ArUco, snapshots, video) sees one orientation. armd
//! offers 0° and 180° (mirror = flip = 1); a mirror-only or flip-only image is reported as
//! `mirrored` / `flipped` and refuses every camera-geometry consumer.
//!
//! Calibration values (hand-eye `q_end_cam`, grasp intrinsics and `grip_pixel_norm`, vision
//! intrinsics) are stamped with the orientation they were captured in (`capture_rotation_deg`,
//! missing = 0). The 0 <-> 180 delta is applied once, in [`crate::grasp::CamModel::resolved`]:
//! `cx' = W - cx`, `cy' = H - cy`, `R_end_cam' = R_end_cam * diag(-1, -1, 1)`.
//!
//! The geometry gate ([`geometry_rotation_deg`], [`admit_geometry`]) is a process-wide atomic: one
//! armd drives one camera, and the gate is read on every plan without a lock. It defaults to
//! "ready, 0°", so a build or a test without the service behaves as before.

use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicU8, Ordering};

#[cfg(not(target_arch = "wasm32"))]
pub mod api;
#[cfg(not(target_arch = "wasm32"))]
pub mod conf;
#[cfg(not(target_arch = "wasm32"))]
mod service;
#[cfg(not(target_arch = "wasm32"))]
pub use service::{
    install, service, Accepted, BoxFut, HttpVision, Service, Settings, VisionPort, VisionReport, CAPABILITY_VERSION, DEFAULT_CONF_PATH,
    DEFAULT_RESTART_TIMEOUT,
};

/// Orientation of the image as the camera delivers it (`effective` / `applied` in the API).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Orientation {
    Deg0,
    Deg180,
    /// Left-right mirrored only (not offered by armd; set elsewhere).
    Mirrored,
    /// Top-bottom flipped only (not offered by armd; set elsewhere).
    Flipped,
}

impl Orientation {
    /// Effective orientation of camera.conf bits: h = mirror XOR (rotation == 180),
    /// v = flip XOR (rotation == 180).
    pub fn from_bits(mirror: bool, flip: bool, rotation_deg: u16) -> Self {
        let r = rotation_deg == 180;
        match (mirror ^ r, flip ^ r) {
            (false, false) => Self::Deg0,
            (true, true) => Self::Deg180,
            (true, false) => Self::Mirrored,
            (false, true) => Self::Flipped,
        }
    }

    /// 0 or 180 for a rotation; None for a mirrored or flipped image.
    pub fn rotation_deg(self) -> Option<u16> {
        match self {
            Self::Deg0 => Some(0),
            Self::Deg180 => Some(180),
            Self::Mirrored | Self::Flipped => None,
        }
    }

    pub fn of_rotation(deg: u16) -> Option<Self> {
        match deg {
            0 => Some(Self::Deg0),
            180 => Some(Self::Deg180),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Deg0 => "deg0",
            Self::Deg180 => "deg180",
            Self::Mirrored => "mirrored",
            Self::Flipped => "flipped",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        [Self::Deg0, Self::Deg180, Self::Mirrored, Self::Flipped].into_iter().find(|o| o.name() == s)
    }
}

/// `state` of the orientation service.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Phase {
    Ready,
    Restarting,
    Failed,
}

/// `code` of a failed (or unavailable) orientation service.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum FailCode {
    VisionRestartTimeout,
    VisionUnavailable,
    CameraConfigWriteFailed,
}

/// `observation.camera_orientation` (same field names as `GET /api/v1/vision/orientation`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraOrientationObs {
    pub effective: Orientation,
    pub applied: Option<Orientation>,
    pub revision: u64,
    pub state: Phase,
    pub code: Option<FailCode>,
}

/// True when two image rotations (0 / 180) differ by 180°: values captured in one must be turned
/// once to be used in the other.
pub fn turned(captured_deg: u16, current_deg: u16) -> bool {
    (captured_deg % 360 == 180) != (current_deg % 360 == 180)
}

// ---- geometry gate (process-wide) ----

const GATE_ROT180: u8 = 1;
const GATE_UNSUPPORTED_MIRRORED: u8 = 2;
const GATE_UNSUPPORTED_FLIPPED: u8 = 4;
const GATE_UNAVAILABLE: u8 = 8;

/// 0 = ready, 0°, supported (the default without the service).
static GATE: AtomicU8 = AtomicU8::new(0);

/// Publish the geometry gate: the rotation the running camera delivers (`applied`, else the
/// configured one), whether the image is mirrored / flipped only, whether it is unavailable.
pub fn publish_gate(rotation: Option<Orientation>, unsupported: Option<Orientation>, available: bool) {
    let mut g = 0;
    if rotation == Some(Orientation::Deg180) { g |= GATE_ROT180; }
    match unsupported {
        Some(Orientation::Mirrored) => g |= GATE_UNSUPPORTED_MIRRORED,
        Some(Orientation::Flipped) => g |= GATE_UNSUPPORTED_FLIPPED,
        _ => {}
    }
    if !available { g |= GATE_UNAVAILABLE; }
    GATE.store(g, Ordering::Release);
}

/// The image rotation (0 or 180) every camera model is resolved in ([`crate::grasp::CamModel::assumed`]).
pub fn geometry_rotation_deg() -> u16 {
    if GATE.load(Ordering::Acquire) & GATE_ROT180 != 0 { 180 } else { 0 }
}

/// Refusal codes of camera-geometry consumers.
pub const CODE_UNSUPPORTED: &str = "CAMERA_ORIENTATION_UNSUPPORTED";
pub const CODE_VISION_UNAVAILABLE: &str = "VISION_UNAVAILABLE";

/// `Err((status, code, message_en, message_zh))` when camera geometry cannot be used now: the
/// image is mirrored / flipped only, or the camera is restarting / failed.
pub fn geometry_refusal() -> Result<(), (u16, &'static str, &'static str, &'static str)> {
    let g = GATE.load(Ordering::Acquire);
    if g & GATE_UNSUPPORTED_MIRRORED != 0 {
        return Err((409, CODE_UNSUPPORTED,
            "The camera image is mirrored left-right: grasp, measurement and camera calibration are off. Set the image to 0° or 180° in Settings › Camera image.",
            "相机画面被左右镜像：抓取、测量和相机标定不可用。到「设置 › 相机画面方向」改成 0° 或 180°。"));
    }
    if g & GATE_UNSUPPORTED_FLIPPED != 0 {
        return Err((409, CODE_UNSUPPORTED,
            "The camera image is flipped top-bottom only: grasp, measurement and camera calibration are off. Set the image to 0° or 180° in Settings › Camera image.",
            "相机画面只做了上下翻转：抓取、测量和相机标定不可用。到「设置 › 相机画面方向」改成 0° 或 180°。"));
    }
    if g & GATE_UNAVAILABLE != 0 {
        return Err((503, CODE_VISION_UNAVAILABLE,
            "The camera is restarting or did not come back after an image orientation change. Wait for the image, or press Restart camera in Settings › Camera image.",
            "相机正在重启，或改画面方向后没有恢复。等画面出现，或在「设置 › 相机画面方向」点「重启相机」。"));
    }
    Ok(())
}

/// [`geometry_refusal`] as an [`crate::supervisor::ArmError`] (`details.message_zh`).
#[cfg(not(target_arch = "wasm32"))]
pub fn admit_geometry() -> Result<(), crate::supervisor::ArmError> {
    geometry_refusal().map_err(|(status, code, en, zh)| crate::supervisor::ArmError::Detailed {
        status,
        code: code.into(),
        message: en.into(),
        details: Box::new(serde_json::json!({ "message_zh": zh })),
    })
}

/// Stamp validated calibration intrinsics with the image rotation they were captured in, after
/// [`admit_geometry`]: `capture_rotation_deg` is added only for 180 (0 is the legacy default, so
/// files and rebot-vision requests at 0° are unchanged).
#[cfg(not(target_arch = "wasm32"))]
pub fn stamp_capture(
    mut intrinsics: serde_json::Map<String, serde_json::Value>,
) -> Result<serde_json::Map<String, serde_json::Value>, crate::supervisor::ArmError> {
    admit_geometry()?;
    intrinsics.remove(STAMP_KEY);
    let rot = geometry_rotation_deg();
    if rot != 0 {
        intrinsics.insert(STAMP_KEY.into(), serde_json::json!(rot));
    }
    Ok(intrinsics)
}

/// Key of the capture stamp in intrinsics objects, `camera_mount` and the grasp setup.
pub const STAMP_KEY: &str = "capture_rotation_deg";

/// Capture rotation of an intrinsics object (missing = 0).
pub fn capture_rotation(intrinsics: Option<&serde_json::Value>) -> u16 {
    intrinsics
        .and_then(|i| i.get(STAMP_KEY))
        .and_then(serde_json::Value::as_u64)
        .map_or(0, |v| if v == 180 { 180 } else { 0 })
}

/// Validation of a stored capture stamp (0 or 180).
pub fn validate_stamp(field: &str, deg: u16) -> Result<(), String> {
    if deg == 0 || deg == 180 { Ok(()) } else { Err(format!("{field} must be 0 or 180")) }
}

/// serde `skip_serializing_if` for stamps.
pub fn is_zero_deg(v: &u16) -> bool { *v == 0 }

/// The observation field ([`CameraOrientationObs`]) of the installed service; None without one.
pub fn observation() -> Option<CameraOrientationObs> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        service::installed().map(|s| s.observation())
    }
    #[cfg(target_arch = "wasm32")]
    {
        None
    }
}

#[cfg(test)]
mod tests;
