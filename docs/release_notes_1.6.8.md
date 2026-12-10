# rebot-teleop / rebot-armd 1.6.8 release notes (draft)

[中文](release_notes_1.6.8.zh-CN.md)

Draft: only the camera image orientation section is filled in. Results below are host, mock and simulation results; nothing in this section was run on a device.

## What's New

### Camera image orientation 0° / 180°

- Settings › Camera image sets the camera image to 0° or 180° (for a camera mounted upside down). armd writes `/userdata/local/camera.conf` (the file the reCamera console uses) and restarts only rebot-vision; the arm stays enabled. The console's rebot-teleop settings have the same field (group Camera, Image rotation).
- **After turning the image 180°, recalibrate the camera (or turn it back).** A camera calibration (hand-eye, grasp intrinsics and grip point, ArUco intrinsics) is valid only in the image orientation it was captured in. While they differ, grasp, measurement, hover check and camera-frame moves are refused with `CALIBRATION_ORIENTATION_MISMATCH`; the calibration wizard works and stamps the current orientation.
- A calibration made before this release has no orientation stamp and counts as 0°. A unit calibrated while the image was at 180° (set in the reCamera console before this release) must be recalibrated.
- Mirror-only or flip-only images (set elsewhere) refuse camera geometry (`CAMERA_ORIENTATION_UNSUPPORTED`); the cockpit offers 0° or 180°.
- While rebot-vision restarts, camera geometry is refused (`VISION_UNAVAILABLE`); an action that was planned with the old camera stops with `CAMERA_GENERATION_CHANGED`.
- API: `GET`/`POST /api/v1/vision/orientation`, `POST /api/v1/vision/orientation/restart`, observation field `camera_orientation`, capability `camera_orientation` (version 1). The package starts armd with `ARMD_CAMERA_ORIENTATION=on`; without it these routes answer 404.
- Not measured yet: the rebot-vision restart time (the 30 s budget is a placeholder).
