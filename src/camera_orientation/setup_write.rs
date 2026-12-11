//! Image-space grasp-setup writes (grip point picker, principal point, tilt, also as task
//! overrides): bound to the camera view they were picked in (contract amendment 10, fix8 1).

use serde_json::{Map, Value};

use super::{bind_frame, check_setup, view, IMAGE_SPACE_FIELDS};
use crate::grasp::GraspSetup;
use crate::supervisor::ArmError;

/// The patch writes an image-space field, at the root or in a task's overrides.
fn touches_image_space(patch: &Map<String, Value>) -> bool {
    IMAGE_SPACE_FIELDS.iter().any(|k| patch.contains_key(*k))
        || patch.get("tasks").and_then(Value::as_object).is_some_and(|t| t.values().any(|task|
            task.get("overrides").and_then(Value::as_object).is_some_and(|o| IMAGE_SPACE_FIELDS.iter().any(|k| o.contains_key(*k)))))
}

/// Apply a grasp-setup `patch` to `base`. `generation` is removed from the patch and a client
/// `image_orientation` is refused. With the orientation service, a patch touching image space
/// names the frame it was picked in (`generation`: {instance_id, frame_seq} or {instance_id,
/// camera_epoch, kind: "snapshot"}), that frame must be of the current view, the stored camera
/// set must fit the view, and without a calibration record the view's orientation becomes the
/// setup's `image_orientation` in the same write. The returned guard serializes the write with a
/// camera restart (fix8 5); hold it until the write is committed.
pub fn image_setup_write(
    cal: Option<&crate::calibration::CalibrationFile>, base: &GraspSetup, patch: &mut Map<String, Value>,
) -> Result<(GraspSetup, Option<crate::vision_detector::CameraSetupGuard>), ArmError> {
    let generation = patch.remove("generation");
    if patch.contains_key("image_orientation") {
        return Err(crate::motion::MotionError::InvalidCommand("image_orientation is recorded by armd".into()).into());
    }
    let image = touches_image_space(patch);
    let mut setup = base.patched_arm(&Value::Object(patch.clone()))?;
    if !image { return Ok((setup, None)); }
    // feature off: the stored set is of an unknown orientation from now on (CO-D5: re-enabling
    // never reads it as legacy 0°)
    if !super::gate_active() { setup.image_orientation = Some(super::UNKNOWN_RECORD); return Ok((setup, None)); }
    let guard = crate::vision_detector::try_begin_camera_setup()?;
    let v = view()?;
    bind_frame(&v, generation.as_ref())?;
    check_setup(&v, cal, Some(base))?;
    // the calibration's record covers the pick only when a camera calibration is stored (fix13 2)
    if cal.filter(|c| super::calibration_present(Some(c), None)).and_then(|c| c.orientation).is_none() { setup.image_orientation = Some(v.rotation_deg); }
    Ok((setup, Some(guard)))
}
