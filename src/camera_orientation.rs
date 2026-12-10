//! Camera image orientation (`/userdata/local/camera.conf`, shared with the reCamera supervisor).
//!
//! The reCamera applies `CAM_MIRROR` / `CAM_FLIP` / `CAM_ROTATION` at VI init, before VPSS, so
//! every consumer of rebot-vision (YOLO, ArUco, snapshots, video) sees one orientation. armd
//! offers 0° and 180° (mirror = flip = 1); a mirror-only or flip-only image is reported as
//! `mirrored` / `flipped` and refuses every camera-geometry consumer.
//!
//! Calibration values (hand-eye `q_end_cam`, grasp intrinsics and `grip_pixel_norm`, vision
//! intrinsics) are stamped with the orientation they were captured in (`capture_rotation_deg`,
//! missing = 0) and are valid only in that orientation (CO-D3: no 0 <-> 180 conversion): every
//! geometry use refuses `CALIBRATION_ORIENTATION_MISMATCH` until the user recalibrates or turns the
//! image back. Calibration capture and apply are allowed and stamp the current orientation.
//!
//! Safety model (CO-D2): a frame is combined only with a camera model of the same rebot-vision
//! instance, and an instance's orientation never changes. [`view`] gives the one snapshot
//! [`CamView`] `{epoch, instance_id, rotation_deg}` every camera model is resolved with;
//! [`BoundSource`] refuses frames of another instance; actions bound with [`bind_action`] are
//! stopped by `MacroCtx` when the epoch moves; request-scoped consumers call
//! [`CamView::still_current`] before they reply or move. Without the service (mock, sim, tests)
//! the view is static: rotation 0, any instance.

use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicU16, AtomicU64, Ordering};
use std::sync::RwLock;

#[cfg(not(target_arch = "wasm32"))]
pub mod api;
#[cfg(not(target_arch = "wasm32"))]
pub mod conf;
#[cfg(not(target_arch = "wasm32"))]
mod bound;
#[cfg(not(target_arch = "wasm32"))]
pub use bound::{action_check, bind_action, bind_view, check_frame, BoundSource, ViewBinding};
#[cfg(not(target_arch = "wasm32"))]
mod service;
#[cfg(not(target_arch = "wasm32"))]
pub use service::{
    enabled, enabled_from_env, install, installed, Accepted, BoxFut, HttpVision, Service, Settings, VisionPort, VisionReport, CAPABILITY_VERSION, DEFAULT_CONF_PATH,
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
    /// The new camera.conf was renamed into place but its directory sync failed.
    CameraConfigDurabilityUnknown,
    /// rebot-vision does not report what it latched: only 0° is usable.
    VisionTooOld,
}

/// A camera generation: one rebot-vision process (`instance_id`) and its delivered-frame counter.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Generation {
    pub instance_id: Option<String>,
    pub frame_seq: Option<u64>,
}

/// `observation.camera_orientation` (same field names as `GET /api/v1/vision/orientation`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraOrientationObs {
    pub effective: Orientation,
    pub applied: Option<Orientation>,
    pub revision: u64,
    pub state: Phase,
    pub code: Option<FailCode>,
    /// The ready generation (`applied` comes from it); nulls while none is ready.
    pub generation: Generation,
    /// End of the restart budget (unix ms) while armd restarts rebot-vision.
    pub deadline_ms: Option<u64>,
    /// Monotonic per armd process: increments on every published change (clients order by it).
    pub seq: u64,
    /// Capture orientation (0 / 180) of the stored camera calibration; None without one.
    pub calibration_rotation: Option<u16>,
}

// ---- camera view (process-wide) ----

pub const CODE_UNSUPPORTED: &str = "CAMERA_ORIENTATION_UNSUPPORTED";
pub const CODE_VISION_UNAVAILABLE: &str = "VISION_UNAVAILABLE";
pub const CODE_GENERATION_CHANGED: &str = "CAMERA_GENERATION_CHANGED";
pub const CODE_MISMATCH: &str = "CALIBRATION_ORIENTATION_MISMATCH";

/// The camera generation a camera model belongs to: one snapshot of the gate.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CamView {
    /// Gate epoch when taken ([`CamView::still_current`]); 0 for a static view.
    pub epoch: u64,
    /// The rebot-vision instance whose frames this view may be combined with; None = any.
    pub instance_id: Option<String>,
    /// Image rotation (0 / 180) the camera delivers.
    pub rotation_deg: u16,
}

impl CamView {
    /// Without the service: rotation 0, any instance.
    pub const fn sensor() -> Self { Self { epoch: 0, instance_id: None, rotation_deg: 0 } }

    /// A frame of `instance` may be combined with this view.
    pub fn accepts(&self, instance: Option<&str>) -> bool {
        match &self.instance_id { None => true, Some(v) => instance == Some(v.as_str()) }
    }

    /// The gate has not moved since this view was taken (request-scoped consumers check it before
    /// they reply or move).
    #[cfg(not(target_arch = "wasm32"))]
    pub fn still_current(&self) -> Result<(), crate::supervisor::ArmError> {
        let now = view()?;
        if now.epoch != self.epoch { return Err(generation_changed()); }
        Ok(())
    }
}

/// Refusal of [`view`]: `(status, code, message_en, message_zh, orientation)`.
pub type Refusal = (u16, &'static str, &'static str, &'static str, Option<Orientation>);

#[derive(Debug, Clone)]
enum Gate {
    /// No service: [`CamView::sensor`].
    Disabled,
    Ready(CamView),
    Closed(Refusal),
}

static GATE: RwLock<Gate> = RwLock::new(Gate::Disabled);
static EPOCH: AtomicU64 = AtomicU64::new(0);

fn gate() -> Gate { GATE.read().unwrap_or_else(|e| e.into_inner()).clone() }

/// The current camera view for calibration capture and apply: the camera must be ready; the
/// stored calibration's orientation does not matter (that is how the user recalibrates).
pub fn capture_view() -> Result<CamView, Refusal> {
    match gate() {
        Gate::Disabled => Ok(CamView::sensor()),
        Gate::Ready(v) => Ok(v),
        Gate::Closed(r) => Err(r),
    }
}

/// The current camera view for camera geometry, or why it cannot be used now: also refused when
/// the stored calibration was captured in another image orientation.
pub fn current_view() -> Result<CamView, Refusal> {
    let v = capture_view()?;
    match calibration_rotation() {
        Some(c) if !matches!(gate(), Gate::Disabled) && c != v.rotation_deg => Err(REFUSE_MISMATCH),
        _ => Ok(v),
    }
}

/// Capture orientation of the stored calibration (u16::MAX = none), kept by the service.
static CALIB_ROTATION: AtomicU16 = AtomicU16::new(u16::MAX);

pub fn calibration_rotation() -> Option<u16> {
    let r = CALIB_ROTATION.load(Ordering::Acquire);
    (r != u16::MAX).then_some(r)
}

/// Record the stored calibration's capture orientation; a change moves the epoch (running
/// geometry actions stop). Returns true when it changed.
pub fn set_calibration_rotation(rot: Option<u16>) -> bool {
    let changed = CALIB_ROTATION.swap(rot.unwrap_or(u16::MAX), Ordering::AcqRel) != rot.unwrap_or(u16::MAX);
    if changed { EPOCH.fetch_add(1, Ordering::AcqRel); }
    changed
}

/// Capture orientation of a stored calibration: the calibrated mount's stamp, else the grasp
/// setup's when it has a calibrated principal point; None without a camera calibration.
#[cfg(not(target_arch = "wasm32"))]
pub fn calibration_rotation_of(mount: &crate::model::CameraMount, setup: Option<&crate::grasp::GraspSetup>) -> Option<u16> {
    if mount.q_end_cam.is_some() { return Some(mount.capture_rotation_deg.unwrap_or(0)); }
    setup.filter(|s| s.cx_px.is_some() || s.cy_px.is_some()).map(|s| s.capture_rotation_deg.unwrap_or(0))
}

/// A refusal as an [`crate::supervisor::ArmError`] (`details.message_zh`, `details.effective`); a
/// mismatch names both orientations.
#[cfg(not(target_arch = "wasm32"))]
fn refusal_error((status, code, en, zh, eff): Refusal) -> crate::supervisor::ArmError {
    if code == CODE_MISMATCH {
        let (a, b) = (calibration_rotation().unwrap_or(0), capture_view().map_or(0, |v| v.rotation_deg));
        return crate::supervisor::ArmError::Detailed { status, code: code.into(),
            message: format!("Camera calibration was made with the image at {a}°; the image is now {b}°. Recalibrate, or turn the image back to {a}°."),
            details: Box::new(serde_json::json!({ "message_zh": format!("相机标定时画面方向为 {a}°，现在是 {b}°。请重新标定，或把画面转回 {a}°。"),
                "calibration_rotation": a, "image_rotation": b })) };
    }
    crate::supervisor::ArmError::Detailed { status, code: code.into(), message: en.into(),
        details: Box::new(serde_json::json!({ "message_zh": zh, "effective": eff })) }
}

/// [`current_view`] as an [`crate::supervisor::ArmError`].
#[cfg(not(target_arch = "wasm32"))]
pub fn view() -> Result<CamView, crate::supervisor::ArmError> { current_view().map_err(refusal_error) }

/// [`capture_view`] as an [`crate::supervisor::ArmError`] (calibration capture and apply).
#[cfg(not(target_arch = "wasm32"))]
pub fn view_for_capture() -> Result<CamView, crate::supervisor::ArmError> { capture_view().map_err(refusal_error) }

pub const REFUSE_MIRRORED: Refusal = (409, CODE_UNSUPPORTED,
    "The camera image is mirrored left-right: grasp, measurement and camera calibration are off. Set the image to 0° or 180° in Settings › Camera image.",
    "相机画面被左右镜像：抓取、测量和相机标定不可用。到「设置 › 相机画面方向」改成 0° 或 180°。", Some(Orientation::Mirrored));
pub const REFUSE_FLIPPED: Refusal = (409, CODE_UNSUPPORTED,
    "The camera image is flipped top-bottom only: grasp, measurement and camera calibration are off. Set the image to 0° or 180° in Settings › Camera image.",
    "相机画面只做了上下翻转：抓取、测量和相机标定不可用。到「设置 › 相机画面方向」改成 0° 或 180°。", Some(Orientation::Flipped));
pub const REFUSE_UNAVAILABLE: Refusal = (503, CODE_VISION_UNAVAILABLE,
    "The camera is restarting or did not come back after an image orientation change. Wait for the image, or press Restart camera in Settings › Camera image.",
    "相机正在重启，或改画面方向后没有恢复。等画面出现，或在「设置 › 相机画面方向」点「重启相机」。", None);
pub const REFUSE_MISMATCH: Refusal = (409, CODE_MISMATCH,
    "Camera calibration was made with the image in the other orientation. Recalibrate, or turn the image back.",
    "相机标定时的画面方向与现在不同。请重新标定，或把画面转回去。", None);

/// Publish the gate (the service): a new ready view or a refusal; the epoch moves on every change.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn set_gate(ready: Option<(String, u16)>, refusal: Refusal) -> u64 {
    let mut g = GATE.write().unwrap_or_else(|e| e.into_inner());
    let same = match (&*g, &ready) {
        (Gate::Ready(v), Some((inst, rot))) => v.instance_id.as_deref() == Some(inst.as_str()) && v.rotation_deg == *rot,
        (Gate::Closed(r), None) => r.1 == refusal.1 && r.4 == refusal.4,
        _ => false,
    };
    if same { return EPOCH.load(Ordering::Acquire); }
    let epoch = EPOCH.fetch_add(1, Ordering::AcqRel) + 1;
    *g = match ready {
        Some((inst, rot)) => Gate::Ready(CamView { epoch, instance_id: Some(inst), rotation_deg: rot }),
        None => Gate::Closed(refusal),
    };
    epoch
}

/// A ready view at `rotation_deg` for any instance, without the service (tests and simulators
/// that stand in for rebot-vision); detections served since count as current.
pub fn set_gate_for_test(rotation_deg: u16) {
    let epoch = EPOCH.fetch_add(1, Ordering::AcqRel) + 1;
    *GATE.write().unwrap_or_else(|e| e.into_inner()) = Gate::Ready(CamView { epoch, instance_id: None, rotation_deg });
    note_detection_served();
}

/// Back to the static view (tests, a stopped service).
pub fn disable_gate() {
    *GATE.write().unwrap_or_else(|e| e.into_inner()) = Gate::Disabled;
    EPOCH.fetch_add(1, Ordering::AcqRel);
}

/// The gate epoch now.
pub fn epoch() -> u64 { EPOCH.load(Ordering::Acquire) }

#[cfg(not(target_arch = "wasm32"))]
pub fn generation_changed() -> crate::supervisor::ArmError {
    crate::supervisor::ArmError::Detailed {
        status: 409,
        code: CODE_GENERATION_CHANGED.into(),
        message: "The camera restarted since this target was detected. Detect again, then retry.".into(),
        details: Box::new(serde_json::json!({ "message_zh": "检测到目标后相机重启过。请重新检测后再试。" })),
    }
}

/// Epoch when armd last served a detection (detection proxy): an untagged request body is
/// accepted only while the gate has not moved since.
static LAST_SERVED_EPOCH: AtomicU64 = AtomicU64::new(u64::MAX);

/// The detection proxy served a detection now.
pub fn note_detection_served() { LAST_SERVED_EPOCH.store(epoch(), Ordering::Release); }

/// The view a request is planned with: [`view`], then the body's `generation.instance_id` must be
/// the view's instance (else `CAMERA_GENERATION_CHANGED`); a body without `generation` (SDK,
/// older clients) that names an image box (`box_norm`, `target.box_norm`) is accepted only when
/// no gate change happened since the last detection armd served; one without a box measures the
/// current image and is accepted. Every parser of a camera-geometry request calls it.
#[cfg(not(target_arch = "wasm32"))]
pub fn bind_request(body: &serde_json::Value) -> Result<CamView, crate::supervisor::ArmError> {
    let v = view()?;
    if v.instance_id.is_none() { return Ok(v); }
    match body.pointer("/generation/instance_id") {
        Some(serde_json::Value::String(want)) => {
            if v.accepts(Some(want)) { Ok(v) } else { Err(generation_changed()) }
        }
        Some(serde_json::Value::Null) | None => {
            // only a body naming an image box can carry a stale detection
            let has_box = body.get("box_norm").is_some() || body.pointer("/target/box_norm").is_some();
            if !has_box || LAST_SERVED_EPOCH.load(Ordering::Acquire) == v.epoch { Ok(v) } else { Err(generation_changed()) }
        }
        Some(_) => Err(crate::supervisor::ArmError::Rejected {
            status: 400, code: "INVALID_COMMAND".into(), message: "generation must be {instance_id, frame_seq}".into(),
        }),
    }
}

/// Stamp validated calibration intrinsics with the image rotation they were captured in:
/// `capture_rotation_deg` is added only for 180 (0 is the legacy default, so files and
/// rebot-vision requests at 0° are unchanged).
#[cfg(not(target_arch = "wasm32"))]
pub fn stamp_capture(
    mut intrinsics: serde_json::Map<String, serde_json::Value>,
    rot: u16,
) -> serde_json::Map<String, serde_json::Value> {
    intrinsics.remove(STAMP_KEY);
    if rot != 0 {
        intrinsics.insert(STAMP_KEY.into(), serde_json::json!(rot));
    }
    intrinsics
}

/// Capture rotation of a calibration apply from its `capture`
/// `{rotation_deg, generations: [{instance_id, frame_seq}]}`: the rotation armd recorded for every
/// view's instance (the client's `rotation_deg` is informative only); an instance armd did not
/// see ready or mixed rotations ->
/// 409 `CALIBRATION_CAPTURE_STALE`. Views of several instances at one rotation are valid. Without
/// `capture` (older clients) only a ready 0° camera is accepted (stamp 0).
#[cfg(not(target_arch = "wasm32"))]
pub fn capture_rotation_of_samples(body: &serde_json::Map<String, serde_json::Value>) -> Result<u16, crate::supervisor::ArmError> {
    let stale = |en: &str, zh: &str| crate::supervisor::ArmError::Detailed {
        status: 409, code: "CALIBRATION_CAPTURE_STALE".into(), message: en.into(),
        details: Box::new(serde_json::json!({ "message_zh": zh })),
    };
    let current = view_for_capture()?.rotation_deg;
    let Some(cap) = body.get("capture") else {
        let v = view_for_capture()?;
        return if v.rotation_deg == 0 { Ok(0) } else {
            Err(stale("The views do not say which camera image orientation they were captured in. Capture them again.",
                "这些视图没有记录采集时的画面方向，请重新采集。"))
        };
    };
    let gens = cap.get("generations").and_then(serde_json::Value::as_array).filter(|a| !a.is_empty())
        .ok_or_else(|| stale("capture.generations must list {instance_id, frame_seq} for every view", "capture.generations 格式不对"))?;
    let mut rot: Option<u16> = None;
    for g in gens {
        let recorded = g.get("instance_id").and_then(serde_json::Value::as_str).and_then(service::rotation_of_instance);
        let Some(r) = recorded else {
            return Err(stale("A view comes from a camera start armd did not see with a known image orientation. Capture the views again.",
                "有视图来自 armd 未确认画面方向的相机启动，请重新采集。"));
        };
        if rot.is_some_and(|x| x != r) {
            return Err(stale("The views were captured in different image orientations. Capture all views again.",
                "这些视图在不同的画面方向下采集，请重新采集全部视图。"));
        }
        rot = Some(r);
    }
    // `capture.rotation_deg` is informative: the views must come from the current orientation
    let rot = rot.unwrap_or(current);
    if rot != current {
        return Err(stale("The views were captured in the other image orientation. Capture them again.",
            "这些视图是在另一个画面方向下采集的，请重新采集。"));
    }
    Ok(rot)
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

/// Validation of a stored capture stamp (0 or 180; absent = legacy).
pub fn validate_stamp(field: &str, deg: Option<u16>) -> Result<(), String> {
    match deg { None | Some(0 | 180) => Ok(()), _ => Err(format!("{field} must be 0 or 180")) }
}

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
