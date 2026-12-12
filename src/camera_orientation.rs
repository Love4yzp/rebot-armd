//! Camera image orientation (`/userdata/local/camera.conf`, shared with the reCamera supervisor).
//!
//! The reCamera applies `CAM_MIRROR` / `CAM_FLIP` / `CAM_ROTATION` at VI init, before VPSS, so
//! every consumer of rebot-vision (YOLO, ArUco, snapshots, video) sees one orientation. armd
//! offers 0° and 180° (mirror = flip = 1); a mirror-only or flip-only image is reported as
//! `mirrored` / `flipped` and refuses every camera-geometry consumer.
//!
//! A camera calibration is valid only in the image orientation it was captured in (CO-D4, no 0 <->
//! 180 conversion). One record, `calibration.json` `orientation`, is written in the same
//! transaction as the calibration; geometry checks it against the view with the config snapshot
//! the camera model is built from ([`check_calibration`]). Turning the image from armd retires the
//! calibration (archived, reset); an external turn leaves `CALIBRATION_ORIENTATION_MISMATCH` until
//! the user recalibrates (capture and apply ignore the mismatch) or turns the image back.
//!
//! Safety model (CO-D2): a frame is combined only with a camera model of the same rebot-vision
//! instance, and an instance's orientation never changes. [`view`] gives the one snapshot
//! [`CamView`] `{epoch, instance_id, rotation_deg}` every camera model is resolved with;
//! [`BoundSource`] refuses frames of another instance; actions bound with [`bind_action`] are
//! stopped by `MacroCtx` when the epoch moves; request-scoped consumers call
//! [`CamView::still_current`] before they reply or move. Without the service (mock, sim, tests)
//! the view is static: rotation 0, any instance.

use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicU64, Ordering};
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
mod setup_write;
pub mod migrate;
#[cfg(not(target_arch = "wasm32"))]
pub use setup_write::image_setup_write;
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
    /// The stored camera calibration and the orientation it is valid in.
    pub calibration: CalibrationInfo,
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

/// The current camera view, or why camera geometry cannot be used now (closed, mirrored,
/// flipped). Whether the stored calibration fits the view is checked with the config snapshot the
/// camera model is built from ([`check_calibration`]).
pub fn current_view() -> Result<CamView, Refusal> {
    match gate() {
        Gate::Disabled => Ok(CamView::sensor()),
        Gate::Ready(v) => Ok(v),
        Gate::Closed(r) => Err(r),
    }
}

/// Close the gate (`VISION_UNAVAILABLE`, epoch moves) only if `v` is exactly the ready view, in one
/// step under the gate lock (a calibration re-issue holds the same lock, fix7 6). True if closed.
pub(crate) fn close_if_current(v: &CamView) -> bool {
    let mut g = GATE.write().unwrap_or_else(|e| e.into_inner());
    if !matches!(&*g, Gate::Ready(cur) if cur == v) { return false; }
    EPOCH.fetch_add(1, Ordering::AcqRel);
    *g = Gate::Closed(REFUSE_UNAVAILABLE);
    true
}

/// The orientation service drives the gate (feature on); false for the static view.
pub fn gate_active() -> bool { !matches!(gate(), Gate::Disabled) }

/// The ready view (a running rebot-vision instance with its orientation); None while the gate is
/// closed or without the service.
pub fn ready_view() -> Option<CamView> {
    match gate() { Gate::Ready(v) if v.instance_id.is_some() => Some(v), _ => None }
}

/// The instance rebot-vision itself reports now (`GET /api/status`, not the cached ready one);
/// None without the service, when unreachable or when it reports none.
#[cfg(not(target_arch = "wasm32"))]
pub async fn producer_instance() -> Option<String> {
    let s = service::installed()?;
    s.producer_instance().await
}

/// [`current_view`] as an [`crate::supervisor::ArmError`] (`details.message_zh`, `details.effective`).
#[cfg(not(target_arch = "wasm32"))]
pub fn view() -> Result<CamView, crate::supervisor::ArmError> {
    current_view().map_err(|(status, code, en, zh, eff)| crate::supervisor::ArmError::Detailed {
        status, code: code.into(), message: en.into(),
        details: Box::new(serde_json::json!({ "message_zh": zh, "effective": eff })),
    })
}

/// `camera_orientation.calibration`: whether a camera calibration is stored and the image
/// orientation it is valid in (None: none stored, or a pre-1.6.8 calibration at a 180° image).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CalibrationInfo {
    pub present: bool,
    pub orientation: Option<u16>,
}

/// Any part of the camera calibration set is stored: the hand-eye mount, the intrinsics copy
/// (rebot-vision's intrinsics are written with it), a calibrated principal point in the grasp
/// setup, or a grip point other than the profile's (picked in the image, fix7 5), also as an
/// image-space task override (fix8 1): an orientation check covers all of them (fix5 G).
#[cfg(not(target_arch = "wasm32"))]
pub fn calibration_present(cal: Option<&crate::calibration::CalibrationFile>, grasp: Option<&crate::grasp::GraspSetup>) -> bool {
    let (profile_grip, profile_tilt) = PROFILE_GRIP.read().unwrap_or_else(|e| e.into_inner()).unwrap_or((crate::grasp::GraspSetup::default().grip_pixel_norm, None));
    cal.is_some_and(|c| c.camera_mount.q_end_cam.is_some() || c.intrinsics.is_some())
        || grasp.is_some_and(|g| g.cx_px.is_some() || g.cy_px.is_some() || g.grip_pixel_norm.iter().zip(profile_grip).any(|(a, b)| (a - b).abs() > 1e-6)
            // an off-profile camera tilt was set in an image (fix9 2)
            || profile_tilt.is_some_and(|t| (g.camera_tilt_deg - t).abs() > 1e-3)
            || g.tasks.values().any(|t| IMAGE_SPACE_FIELDS.iter().any(|k| t.overrides.contains_key(*k))))
}

/// A grasp setup as an API reply: without the feature the 1.6.7 shape, no orientation record
/// (GET /api/v1/grasp/setup and the WS ACK, fix12 6, fix13 4).
#[cfg(not(target_arch = "wasm32"))]
pub fn setup_reply(setup: &crate::grasp::GraspSetup) -> serde_json::Value {
    let mut v = serde_json::json!(setup);
    if !gate_active() { if let Some(o) = v.as_object_mut() { o.remove("image_orientation"); } }
    v
}

/// Grasp-setup fields in image space: valid only in the orientation they were picked or
/// calibrated in (fix8 1).
pub const IMAGE_SPACE_FIELDS: [&str; 4] = ["grip_pixel_norm", "cx_px", "cy_px", "camera_tilt_deg"];

/// Drop image-space fields from every task override of `g` and its own record (retire, and an
/// apply / cross-tool restore whose new record is not their orientation, fix9 3).
#[cfg(not(target_arch = "wasm32"))]
pub fn strip_image_overrides(g: &mut crate::grasp::GraspSetup) {
    g.image_orientation = None;
    strip_task_image_overrides(g);
}

/// Drop image-space fields from every task override of `g` (its record stays).
#[cfg(not(target_arch = "wasm32"))]
pub fn strip_task_image_overrides(g: &mut crate::grasp::GraspSetup) {
    for t in g.tasks.values_mut() { t.overrides.retain(|k, _| !IMAGE_SPACE_FIELDS.contains(&k.as_str())); }
}

/// Any task override of `g` holds an image-space field.
#[cfg(not(target_arch = "wasm32"))]
pub fn has_task_image_overrides(g: &crate::grasp::GraspSetup) -> bool {
    g.tasks.values().any(|t| IMAGE_SPACE_FIELDS.iter().any(|k| t.overrides.contains_key(*k)))
}

/// Every image-space field of `g` back to the profile's values (grip point, no calibrated
/// principal point, the profile tilt, no image-space task override): a cross-tool restore of a
/// backup without camera calibration (fix12 5). Returns the task overrides it dropped.
#[cfg(not(target_arch = "wasm32"))]
pub fn reset_image_space_to_profile(g: &mut crate::grasp::GraspSetup) -> Vec<String> {
    let (grip, tilt) = profile_grip_state().unwrap_or((crate::grasp::GraspSetup::default().grip_pixel_norm, None));
    let before = g.clone();
    (g.grip_pixel_norm, g.cx_px, g.cy_px) = (grip, None, None);
    if let Some(t) = tilt { g.camera_tilt_deg = t; }
    strip_image_overrides(g);
    dropped_overrides(Some(&before), Some(g))
}

/// Image-space task overrides in `before` that are gone in `after`, as "task.field".
#[cfg(not(target_arch = "wasm32"))]
pub fn dropped_overrides(before: Option<&crate::grasp::GraspSetup>, after: Option<&crate::grasp::GraspSetup>) -> Vec<String> {
    let Some(b) = before else { return Vec::new() };
    b.tasks.iter().flat_map(|(name, t)| IMAGE_SPACE_FIELDS.iter().filter(move |k| t.overrides.contains_key(**k)
        && !after.and_then(|a| a.tasks.get(name)).is_some_and(|at| at.overrides.contains_key(**k))).map(move |k| format!("{name}.{k}"))).collect()
}

/// With the feature on: when the stored set's orientation (`old`, None = unknown) is not the new
/// calibration record `new`, the image-space task overrides go (fix9 3).
#[cfg(not(target_arch = "wasm32"))]
pub fn keep_overrides_for_record(g: &mut crate::grasp::GraspSetup, old: Option<u16>, new: Option<u16>) -> Option<Vec<String>> {
    if !gate_active() { return None; }
    if old.is_none() || old != new {
        let before = g.clone();
        strip_image_overrides(g);
        return Some(dropped_overrides(Some(&before), Some(g)));
    }
    Some(Vec::new())
}

/// The orientation record of the stored camera set: the calibration's, else the one armd recorded
/// with an image-space setup write (fix8 1).
#[cfg(not(target_arch = "wasm32"))]
pub fn record_of(cal: Option<&crate::calibration::CalibrationFile>, grasp: Option<&crate::grasp::GraspSetup>) -> Option<u16> {
    // every consumed group's record counts (fix12 1): an unknown setup mark (a feature-off pick)
    // wins over the hand-eye record, and two known records that disagree are unknown
    let known = |r: u16| r == 0 || r == 180;
    // a calibration record counts only with a stored camera calibration (fix13 2)
    let cal = cal.filter(|c| calibration_present(Some(c), None));
    match (cal.and_then(|c| c.orientation), grasp.and_then(|g| g.image_orientation)) {
        (_, Some(g)) if !known(g) => Some(UNKNOWN_RECORD),
        (Some(c), Some(g)) if known(c) && c != g => Some(UNKNOWN_RECORD),
        (Some(c), _) => Some(c),
        (None, g) => g,
    }
}

/// [`check_calibration`] for a snapshot's stored camera set (`grasp`: the effective setup).
#[cfg(not(target_arch = "wasm32"))]
pub fn check_setup(view: &CamView, cal: Option<&crate::calibration::CalibrationFile>, grasp: Option<&crate::grasp::GraspSetup>) -> Result<(), crate::supervisor::ArmError> {
    check_calibration(view, record_of(cal, grasp), calibration_present(cal, grasp))
}

/// The profile's grasp-setup grip point and camera tilt (set when the supervisor is built;
/// [`calibration_present`]).
static PROFILE_GRIP: RwLock<Option<([f64; 2], Option<f64>)>> = RwLock::new(None);

/// The recorded profile values, to keep them across a supervisor built from a live config (the RT
/// executor's detached shell carries the loaded setup, not the profile).
pub fn profile_grip_state() -> Option<([f64; 2], Option<f64>)> { *PROFILE_GRIP.read().unwrap_or_else(|e| e.into_inner()) }

pub fn restore_profile_grip_state(s: Option<([f64; 2], Option<f64>)>) { *PROFILE_GRIP.write().unwrap_or_else(|e| e.into_inner()) = s; }

/// Record the profile's grip point and camera-mount tilt (supervisor construction).
pub fn set_profile_grip(p: Option<[f64; 2]>, tilt_deg: Option<f64>) {
    *PROFILE_GRIP.write().unwrap_or_else(|e| e.into_inner()) = Some((p.unwrap_or([0.5, 0.5]), tilt_deg)); // [0.5, 0.5]: GraspSetup::default()
}

/// [`CalibrationInfo`] of a stored calibration (`calibrated`: the snapshot's camera calibration
/// flag) for an image at `rotation_deg`. A calibration without a record is from before the record
/// existed: valid at 0, unknown at 180 (it may have been made in a turned image).
pub fn calibration_info(record: Option<u16>, calibrated: bool, rotation_deg: u16) -> CalibrationInfo {
    if !calibrated { return CalibrationInfo { present: false, orientation: None }; }
    CalibrationInfo { present: true, orientation: resolve_record(record, rotation_deg) }
}

/// A stored record that is not a known orientation (corrupt, or written with the feature off):
/// unknown, never legacy (CO-D5).
pub const UNKNOWN_RECORD: u16 = 1;

/// The orientation a stored set is valid in: its record when it is 0 or 180; any other value is
/// unknown; no record is the legacy case, 0° at a 0° image only until the one-time migration has
/// run (CO-D5: afterwards no record with image-space data = unknown).
pub fn resolve_record(record: Option<u16>, rotation_deg: u16) -> Option<u16> {
    match record {
        Some(r @ (0 | 180)) => Some(r),
        Some(_) => None,
        None => (!migrate::migrated() && rotation_deg == 0).then_some(0),
    }
}

/// The stored calibration (from the same config snapshot as the camera model) is valid for
/// `view`; else 409 `CALIBRATION_ORIENTATION_MISMATCH` with `calibration_rotation` (None: unknown
/// legacy, only recalibration fixes it) and `image_rotation` at the top level of the body.
/// Without the service (static view) or without a camera calibration (presets) it passes.
#[cfg(not(target_arch = "wasm32"))]
pub fn check_calibration(view: &CamView, record: Option<u16>, calibrated: bool) -> Result<(), crate::supervisor::ArmError> {
    if view.epoch == 0 && view.instance_id.is_none() && matches!(gate(), Gate::Disabled) { return Ok(()); }
    let info = calibration_info(record, calibrated, view.rotation_deg);
    if !info.present || info.orientation == Some(view.rotation_deg) { return Ok(()); }
    let b = view.rotation_deg;
    let (en, zh) = match info.orientation {
        Some(a) => (format!("Camera calibration was made with the image at {a}°; the image is now {b}°. Recalibrate, or turn the image back to {a}°."),
                    format!("相机标定时画面方向为 {a}°，现在是 {b}°。请重新标定，或把画面转回 {a}°。")),
        // neutral: unknown also after a feature-off write or an unreadable record (fix13 3)
        None => ("The image orientation of the stored camera calibration is unknown. Remove the camera calibration and recalibrate.".to_string(),
                 "已存相机标定的画面方向未知。请移除相机标定并重新标定。".to_string()),
    };
    Err(crate::supervisor::ArmError::Detailed { status: 409, code: CODE_MISMATCH.into(), message: en,
        details: Box::new(serde_json::json!({ "message_zh": zh, "calibration_rotation": info.orientation, "image_rotation": b })) })
}

/// [`bind_request`] then [`check_calibration`] with the snapshot's calibration (`calibration`,
/// `calibrated`: the same snapshot the camera model is built from).
#[cfg(not(target_arch = "wasm32"))]
pub fn bind_checked(body: &serde_json::Value, calibration: Option<&crate::calibration::CalibrationFile>, grasp: Option<&crate::grasp::GraspSetup>) -> Result<CamView, crate::supervisor::ArmError> {
    let v = bind_request(body)?;
    check_setup(&v, calibration, grasp)?;
    Ok(v)
}

/// A `move_relative` body in the image camera frame: the view now must be usable and the stored
/// calibration (record of the planning snapshot) must fit it. Ok(true) for `frame: "camera"`.
#[cfg(not(target_arch = "wasm32"))]
pub fn check_camera_move(body: &serde_json::Value, cal: Option<&crate::calibration::CalibrationFile>, grasp: Option<&crate::grasp::GraspSetup>) -> Result<bool, crate::supervisor::ArmError> {
    if body.get("frame").and_then(serde_json::Value::as_str) != Some("camera") { return Ok(false); }
    check_setup(&view()?, cal, grasp)?;
    Ok(true)
}

/// The view a camera-frame `move_relative` is admitted with (before planning; the WS submit and
/// the RT installation require its epoch, fix5 A / fix6 1). Ok(None) for other bodies and without
/// the service; a closed gate refuses (never None).
#[cfg(not(target_arch = "wasm32"))]
pub fn camera_move_admit(body: &serde_json::Value) -> Result<Option<CamView>, crate::supervisor::ArmError> {
    if body.get("frame").and_then(serde_json::Value::as_str) != Some("camera") || !gate_active() { return Ok(None); }
    view().map(Some)
}

/// The stored calibration changed (apply, restore, retire): running geometry actions stop (the
/// epoch moves and the ready view is re-issued with it under the gate lock).
pub fn calibration_changed() {
    let mut g = GATE.write().unwrap_or_else(|e| e.into_inner());
    let epoch = EPOCH.fetch_add(1, Ordering::AcqRel) + 1;
    if let Gate::Ready(v) = &mut *g { v.epoch = epoch; }
}

pub const REFUSE_MIRRORED: Refusal = (409, CODE_UNSUPPORTED,
    "The camera image is mirrored left-right: grasp, measurement and camera calibration are off. Set the image to 0° or 180° in Settings › Camera image.",
    "相机画面被左右镜像：抓取、测量和相机标定不可用。到「设置 › 相机画面方向」改成 0° 或 180°。", Some(Orientation::Mirrored));
pub const REFUSE_FLIPPED: Refusal = (409, CODE_UNSUPPORTED,
    "The camera image is flipped top-bottom only: grasp, measurement and camera calibration are off. Set the image to 0° or 180° in Settings › Camera image.",
    "相机画面只做了上下翻转：抓取、测量和相机标定不可用。到「设置 › 相机画面方向」改成 0° 或 180°。", Some(Orientation::Flipped));
pub const REFUSE_UNAVAILABLE: Refusal = (503, CODE_VISION_UNAVAILABLE,
    "The camera is restarting or did not come back after an image orientation change. Wait for the image, or press Restart camera in Settings › Camera image.",
    "相机正在重启，或改画面方向后没有恢复。等画面出现，或在「设置 › 相机画面方向」点「重启相机」。", None);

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
/// that stand in for rebot-vision).
pub fn set_gate_for_test(rotation_deg: u16) {
    let epoch = EPOCH.fetch_add(1, Ordering::AcqRel) + 1;
    *GATE.write().unwrap_or_else(|e| e.into_inner()) = Gate::Ready(CamView { epoch, instance_id: None, rotation_deg });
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

pub const CODE_GENERATION_REQUIRED: &str = "CAMERA_GENERATION_REQUIRED";

/// The view a request is planned with: [`view`], then the body's `generation.instance_id` must be
/// the view's instance (else `CAMERA_GENERATION_CHANGED`). With the service (feature on) a body
/// naming an image box (`box_norm`, `target.box_norm`) must carry `generation {instance_id,
/// frame_seq}` of the frame the box was picked in, else 409 `CAMERA_GENERATION_REQUIRED`; a body
/// without a box measures the current image and needs none. Every parser of a camera-geometry
/// request calls it.
#[cfg(not(target_arch = "wasm32"))]
pub fn bind_request(body: &serde_json::Value) -> Result<CamView, crate::supervisor::ArmError> {
    let v = view()?;
    if matches!(gate(), Gate::Disabled) { return Ok(v); }
    let has_box = body.get("box_norm").is_some() || body.pointer("/target/box_norm").is_some();
    match body.get("generation") {
        Some(g) if g.is_object() => {
            let inst = g.get("instance_id").and_then(serde_json::Value::as_str);
            let seq = g.get("frame_seq").and_then(serde_json::Value::as_u64);
            if has_box && (inst.is_none() || seq.is_none()) { return Err(generation_required()); }
            if v.accepts(inst) || inst.is_none() { Ok(v) } else { Err(generation_changed()) }
        }
        Some(serde_json::Value::Null) | None if has_box => Err(generation_required()),
        Some(serde_json::Value::Null) | None => Ok(v),
        Some(_) => Err(crate::supervisor::ArmError::Rejected {
            status: 400, code: "INVALID_COMMAND".into(), message: "generation must be {instance_id, frame_seq}".into(),
        }),
    }
}

/// A frame named by a client (`generation`): {instance_id, frame_seq} of a detection frame or
/// {instance_id, camera_epoch, kind: "snapshot"} of an armd-stamped snapshot (amendment 10); it
/// must be of `v` (snapshot: also its epoch). Missing / malformed: `CAMERA_GENERATION_REQUIRED`.
#[cfg(not(target_arch = "wasm32"))]
pub fn bind_frame(v: &CamView, g: Option<&serde_json::Value>) -> Result<(), crate::supervisor::ArmError> {
    let g = g.filter(|g| g.is_object()).ok_or_else(generation_required)?;
    let inst = g.get("instance_id").and_then(serde_json::Value::as_str).ok_or_else(generation_required)?;
    let fresh = if g.get("kind").and_then(serde_json::Value::as_str) == Some("snapshot") {
        g.get("camera_epoch").and_then(serde_json::Value::as_u64).ok_or_else(generation_required)? == v.epoch
    } else {
        g.get("frame_seq").and_then(serde_json::Value::as_u64).ok_or_else(generation_required)?;
        true
    };
    if v.accepts(Some(inst)) && fresh { Ok(()) } else { Err(generation_changed()) }
}

/// 409 `CAMERA_GENERATION_REQUIRED`: an image box without the camera generation of its frame.
#[cfg(not(target_arch = "wasm32"))]
pub fn generation_required() -> crate::supervisor::ArmError {
    crate::supervisor::ArmError::Detailed {
        status: 409, code: CODE_GENERATION_REQUIRED.into(),
        message: "This request names an image box but not the camera generation of its frame (generation {instance_id, frame_seq}). Update the SDK / MCP server, detect again and send the detection's instance_id and frame_seq.".into(),
        details: Box::new(serde_json::json!({ "message_zh": "请求包含图像框，但没有该帧的相机代号（generation {instance_id, frame_seq}）。请更新 SDK / MCP，重新检测并带上检测结果的 instance_id 和 frame_seq。" })),
    }
}

/// Stamp validated calibration intrinsics with the image rotation they were captured in (0 or
/// 180, always written: rebot-vision treats intrinsics without a stamp as retired / never
/// calibrated and reports ArUco poses at any orientation).
#[cfg(not(target_arch = "wasm32"))]
pub fn stamp_capture(
    mut intrinsics: serde_json::Map<String, serde_json::Value>,
    rot: u16,
) -> serde_json::Map<String, serde_json::Value> {
    intrinsics.insert(STAMP_KEY.into(), serde_json::json!(rot));
    intrinsics
}

/// Capture orientation of a calibration apply (its record): `capture`
/// `{orientation, generations: [{instance_id, frame_seq}]}` lists every contributing sample. The
/// orientation must be the current image's; a sample of the ready instance is of it, a sample of
/// another instance must be that exact sample (instance, frame_seq) in a stored session whose
/// armd-persisted orientation is the same (`crate::calibration_sessions::orientation_of_sample`);
/// anything else is 409 `CALIBRATION_CAPTURE_STALE`. With the service, an apply without `capture`
/// is refused at any orientation; without it (feature off) the static view's rotation is used.
#[cfg(not(target_arch = "wasm32"))]
pub fn capture_rotation_of_samples(body: &serde_json::Map<String, serde_json::Value>, v: &CamView) -> Result<u16, crate::supervisor::ArmError> {
    let stale = |en: &str, zh: &str| crate::supervisor::ArmError::Detailed {
        status: 409, code: "CALIBRATION_CAPTURE_STALE".into(), message: en.into(),
        details: Box::new(serde_json::json!({ "message_zh": zh })),
    };
    if !gate_active() { return Ok(v.rotation_deg); } // feature off: `capture` is not validated (fix7 4)
    let Some(cap) = body.get("capture") else {
        // feature on: every apply names its samples, at any orientation (fix6 2)
        return Err(stale("The views do not say which camera image orientation they were captured in. Capture them again.",
            "这些视图没有记录采集时的画面方向，请重新采集。"));
    };
    if cap.get("orientation").and_then(serde_json::Value::as_u64) != Some(u64::from(v.rotation_deg)) {
        return Err(stale("The views were captured in another image orientation than the camera's now. Capture them again.",
            "这些视图的画面方向与相机现在的不同，请重新采集。"));
    }
    let gens = cap.get("generations").and_then(serde_json::Value::as_array).filter(|a| !a.is_empty())
        .ok_or_else(|| stale("capture.generations must list {instance_id, frame_seq} for every sample", "capture.generations 格式不对"))?;
    for g in gens {
        // a JPEG snapshot sample (fingertip) carries what armd's proxy stamped: the ready instance
        // and the camera epoch of the fetch (X-Camera-Instance-Id / X-Camera-Epoch); it is valid
        // only in that same epoch (amendment 10, fix8 2)
        if g.get("kind").and_then(serde_json::Value::as_str) == Some("snapshot") {
            let ok = g.get("instance_id").and_then(serde_json::Value::as_str).is_some_and(|i| v.accepts(Some(i)))
                && g.get("camera_epoch").and_then(serde_json::Value::as_u64) == Some(v.epoch);
            if !ok { return Err(stale("A fingertip image was taken before the camera changed. Measure the fingertip again.", "指尖图像拍摄后相机发生了变化，请重新测量指尖。")); }
            continue;
        }
        // every other sample names its frame: instance and an integer frame_seq (fix7 2)
        let ok = match (g.get("instance_id").and_then(serde_json::Value::as_str), g.get("frame_seq").and_then(serde_json::Value::as_u64)) {
            (Some(i), Some(_)) if v.instance_id.as_deref() == Some(i) || v.instance_id.is_none() => true,
            // a sample of an earlier camera start: that exact sample (instance and frame_seq) must be
            // in a stored session whose armd record is this orientation
            (Some(i), Some(seq)) => crate::calibration_sessions::orientation_of_sample(&crate::calibration_sessions::default_dir(), i, seq) == Some(v.rotation_deg),
            _ => false,
        };
        if !ok {
            return Err(stale("A sample comes from a camera start without a known image orientation. Capture the views again.",
                "有样本来自未知画面方向的相机启动，请重新采集。"));
        }
    }
    Ok(v.rotation_deg)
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
