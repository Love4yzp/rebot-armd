//! Retire the camera calibration (CO-D4, contract amendment 9): archive everything, reset only
//! the camera calibration.

use std::sync::Arc;

use serde_json::{json, Value};

use super::{armd_state_from_published, blocking, vision_get, CalibError, CalibrationDeps, CalibrationFile, IMAGE_SIZE_PX};
use crate::model::CameraMount;
use crate::supervisor::ArmSupervisor;

/// Name prefix of a staged retire target in the backup directory (never listed as a backup;
/// removed when the retire ends).
pub const STAGING_PREFIX: &str = "retire-";

/// A client restore of a retire staging directory is refused: staging is never a backup
/// (fix6 8; a crash can leave one until the next start).
pub(crate) fn refuse_retire_staging(body: &Value) -> Result<(), CalibError> {
    match body.get("backup").and_then(Value::as_str) {
        Some(n) if n.starts_with(STAGING_PREFIX) => Err(CalibError::new(404, "BACKUP_NOT_FOUND", format!("{n} is not a backup (GET /api/v1/calibration lists them)"))),
        _ => Ok(()),
    }
}

/// Remove retire staging directories a crash left behind (at startup, before any retire runs).
pub(crate) fn remove_leftover_staging(backup_dir: &std::path::Path) {
    let Ok(rd) = std::fs::read_dir(backup_dir) else { return };
    for e in rd.flatten().filter(|e| e.file_name().to_string_lossy().starts_with(STAGING_PREFIX)) {
        if let Err(err) = std::fs::remove_dir_all(e.path()) { tracing::warn!("calibration: leftover retire staging {} not removed: {err}", e.path().display()); }
    }
}

/// `/api/v1/calibration/retire`: stage the target ([`stage_retire_target`]), restore it through
/// the restore transaction (which archives the current calibration: reply `backup_id`), and
/// remove the staging directory on every outcome (fix5 I).
pub(crate) async fn retire_executor_with_guard(
    sup: &Arc<ArmSupervisor>, deps: &CalibrationDeps, auth: super::ExecutorCalibAuth, guard: super::ExecutorTxnGuard,
) -> Result<Value, CalibError> {
    let body = match stage_retire_target(sup, deps).await {
        Ok(b) => b,
        Err(e) => { guard.release().await; return Err(e); }
    };
    let r = super::restore_executor_with_guard(sup, deps, &body, auth, Some(guard)).await;
    if let Some(name) = body["backup"].as_str() {
        let dir = deps.backup_dir.join(name);
        if let Err(e) = blocking(move || std::fs::remove_dir_all(&dir)).await {
            tracing::warn!("calibration retire: staging {name} not removed: {e}");
        }
    }
    r
}

/// Stage the "retired" camera calibration as a backup named in the returned restore body
/// (`/api/v1/calibration/retire`, CO-D4, amendment 9). Restoring it runs the restore
/// transaction, which first archives the current calibration as a backup. Only the camera
/// calibration is reset ([`retire_camera_fields`], [`retire_vision_intrinsics`]); the kinematic
/// correction, joint zero and MIT records stay.
async fn stage_retire_target(sup: &Arc<ArmSupervisor>, deps: &CalibrationDeps) -> Result<Value, CalibError> {
    let pub_cfg = sup.published_config().await.map_err(CalibError::from)?;
    if !pub_cfg.camera_calibration_present() { return Err(CalibError::new(409, "NO_CAMERA_CALIBRATION", "No camera calibration is stored.")); }
    let mut target = armd_state_from_published(&pub_cfg);
    target.camera_mount = pub_cfg.profile_camera_mount.clone();
    target.calibration = target.calibration.and_then(retire_camera_fields);
    if let Some(g) = target.grasp_setup.as_mut() {
        // the image-space fields go back to the profile's presets (fix6 4); focal lengths and the
        // table height only when the calibration produced them (intrinsics / table_z_m stored,
        // fix10 2: a table height set by TCP touch on a unit without hand-eye calibration stays)
        let p = pub_cfg.profile_grasp.clone().unwrap_or_default();
        let cal = pub_cfg.calibration.as_ref();
        (g.cx_px, g.cy_px, g.grip_pixel_norm) = (p.cx_px, p.cy_px, p.grip_pixel_norm);
        // ... and only while the setup still holds the calibration's value (a later TCP touch or
        // setup write is the user's, fix11 2)
        let same = |a: f64, b: Option<f64>| b.is_some_and(|b| (a - b).abs() < 1e-6);
        let intr = |k: &str| cal.and_then(|c| c.intrinsics.as_ref()).and_then(|i| i.get(k)).and_then(Value::as_f64);
        if same(g.fx_px, intr("fx")) && same(g.fy_px, intr("fy")) { (g.fx_px, g.fy_px, g.image_size_px) = (p.fx_px, p.fy_px, p.image_size_px); }
        if same(g.table_z_m, cal.and_then(|c| c.table_z_m)) { g.table_z_m = p.table_z_m; }
        g.camera_tilt_deg = f64::from(pub_cfg.profile_camera_mount.tilt_deg);
        // image-space task overrides and the setup's own orientation record go too (fix8 1)
        crate::camera_orientation::strip_image_overrides(g);
    }
    let vision = retire_vision_intrinsics(vision_get(deps).await?);
    let name = format!("{STAGING_PREFIX}{}", chrono::Utc::now().format("%Y%m%dT%H%M%S%3fZ"));
    let dir = deps.backup_dir.join(&name);
    let manifest = serde_json::to_string_pretty(&target).map_err(|e| CalibError::new(500, "INTERNAL", e.to_string()))?;
    blocking(move || {
        std::fs::create_dir_all(dir.parent().expect("staging under backup root"))?;
        super::backup::build_dir(&dir, || {
            crate::persist::write_atomic(&dir.join("vision_intrinsics.json"), &serde_json::to_string_pretty(&vision)?)?;
            crate::persist::write_atomic(&dir.join("manifest.json"), &manifest)?;
            Ok(crate::persist::PublishOutcome::Published)
        })
    }).await.map_err(|e| CalibError::new(500, "PERSIST_FAILED", e))?;
    Ok(json!({"backup": name}))
}

/// `calibration.json` without its camera calibration: hand-eye mount, the intrinsics copy and
/// what is bound to the camera calibration (table height from the board / hovers, fingertip,
/// hover acceptance, solve metadata, stale mark, orientation record). Kept: kinematic correction,
/// joint zero, MIT qualification. None when nothing is left.
pub fn retire_camera_fields(mut c: CalibrationFile) -> Option<CalibrationFile> {
    (c.camera_mount, c.intrinsics, c.table_z_m, c.solved_at, c.rms) = (CameraMount::default(), None, None, None, None);
    (c.tool, c.acceptance, c.table_z_source, c.orientation, c.stale) = (None, None, None, None, None);
    (c.kinematics.is_some() || c.joint_zero.is_some() || c.mit_qualification.is_some()).then_some(c)
}

/// rebot-vision intrinsics after a retire: principal point at the image centre, no distortion,
/// no orientation stamp; focal lengths, size and marker size kept.
pub fn retire_vision_intrinsics(mut v: Value) -> Value {
    if let Some(o) = v.as_object_mut() {
        o.insert("cx".into(), json!(IMAGE_SIZE_PX[0] / 2.0));
        o.insert("cy".into(), json!(IMAGE_SIZE_PX[1] / 2.0));
        for k in ["k1", "k2", "p1", "p2", "k3"] { o.insert(k.into(), json!(0.0)); }
        o.remove(crate::camera_orientation::STAMP_KEY);
    }
    v
}
