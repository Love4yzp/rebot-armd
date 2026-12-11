//! One-time migration of the camera orientation record (CO-D5). The first start with the feature
//! on writes record 0 for image-space data stored without one while the image is at 0° (the
//! legacy case), then a marker next to calibration.json. From then on a missing record with
//! image-space data present is unknown at any orientation.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};

/// Marker file name, next to calibration.json.
pub const MARKER: &str = "camera-orientation-migrated";

static MIGRATED: AtomicBool = AtomicBool::new(false);

/// The migration has run (or its marker exists): a missing record is unknown.
pub fn migrated() -> bool { MIGRATED.load(Ordering::Acquire) }

/// Tests: set the migration state of this process.
pub fn set_migrated(on: bool) { MIGRATED.store(on, Ordering::Release); }

pub fn marker_path(calibration_path: &Path) -> PathBuf { calibration_path.with_file_name(MARKER) }

/// At start (feature on, after the calibration and grasp setup loads): run the migration once.
/// `image_deg0`: camera.conf says the image is 0° (None: it could not be read); `stamps_allowed`:
/// no pending calibration commit (a quarantined start writes nothing); `setup_file_ok`: the grasp
/// setup file loaded whole or is missing (a partly loaded or invalid file is not rewritten).
/// Without the feature nothing happens. In every other case legacy inference ends here for this
/// process (fix12 3): runtime never reads a missing record as 0°; a start that could not finish
/// writes no marker and tries again next time.
#[cfg(not(target_arch = "wasm32"))]
pub async fn migrate_on_start(
    sup: &crate::supervisor::ArmSupervisor, calibration_path: &Path, setup_path: &Path,
    image_deg0: Option<bool>, stamps_allowed: bool, setup_file_ok: bool,
) {
    if !super::enabled_from_env() { return; }
    set_migrated(true);
    let marker = marker_path(calibration_path);
    if marker.exists() || !stamps_allowed { return; }
    let Some(image_deg0) = image_deg0 else {
        tracing::warn!("camera orientation migration: camera.conf unreadable; legacy records stay unknown, retried at the next start");
        return;
    };
    let mut inner = sup.inner().write().await;
    // a set the feature-off mark says is unknown is never stamped (fix12 1)
    let marked = inner.grasp_setup().and_then(|g| g.image_orientation).is_some_and(|r| r != 0 && r != 180);
    if image_deg0 && !marked {
        if let Some(mut c) = inner.calibration.clone().filter(|c| c.orientation.is_none() && super::calibration_present(Some(c), None)) {
            c.orientation = Some(0);
            let text = serde_json::to_string_pretty(&c).unwrap_or_default();
            if let Err(e) = crate::persist::write_atomic(calibration_path, &text) {
                tracing::warn!("camera orientation migration: {} not written ({e}); retried at the next start", calibration_path.display());
                return;
            }
            inner.set_calibration(Some(c));
        }
        if let Some(mut g) = inner.grasp_setup().filter(|g| setup_file_ok && g.image_orientation.is_none() && super::calibration_present(None, Some(g))) {
            g.image_orientation = Some(0);
            let text = crate::grasp::serialize_setup_for_tool(&g, &inner.config.active_tool);
            if let Err(e) = crate::persist::write_atomic(setup_path, &text) {
                tracing::warn!("camera orientation migration: {} not written ({e}); retried at the next start", setup_path.display());
                return;
            }
            inner.set_grasp_setup(g);
        }
    }
    match crate::persist::write_atomic(&marker, "1\n") {
        Ok(()) => tracing::info!("camera orientation: legacy records migrated (image {})", if image_deg0 { "0°: record 0" } else { "not 0°: unknown" }),
        Err(e) => {
            // the rename may have landed before the sync failed: no marker, so the next start retries
            let _ = std::fs::remove_file(&marker);
            tracing::warn!("camera orientation migration marker {} not written ({e}); retried at the next start", marker.display());
        }
    }
}
