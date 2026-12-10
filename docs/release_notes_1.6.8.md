# rebot-teleop / rebot-armd 1.6.8 release notes (draft)

[中文](release_notes_1.6.8.zh-CN.md)

Draft: only the camera image orientation section is filled in. Results below are host, mock and simulation results; nothing in this section was run on a device.

## What's New

### Camera image orientation 0° / 180°

- Settings › Camera image sets the camera image to 0° or 180° (for a camera mounted upside down). armd writes `/userdata/local/camera.conf` (the file the reCamera console uses) and restarts only rebot-vision; the arm stays enabled. The console's rebot-teleop settings have the same field (group Camera, Image rotation).
- **A camera calibration is valid only in the image orientation it was captured in.** armd records that orientation with the calibration (`calibration.json` `orientation`, written in the same step as the calibration; a restored backup brings its own).
- **Turning the image in the cockpit removes the camera calibration first.** `POST /api/v1/vision/orientation` answers `409 CALIBRATION_WOULD_BE_RETIRED` while a camera calibration of another orientation is stored (busy refusals such as `MOTION_BUSY` come before it). The cockpit then runs the WS command `/api/v1/calibration/retire` (needs control of the arm and the operator session) and turns the image. Retire removes the hand-eye calibration, the grasp principal point and grip point, the fingertip, the hover acceptance and the table height measured with the board, and resets rebot-vision's principal point and distortion (focal lengths stay); the kinematic correction, joint zero and MIT qualification stay. The reply names the archive (`backup_id`). If the turn fails after a retire, the calibration stays removed. Turning back to the orientation of the stored calibration keeps the calibration.
- Restoring a backup: `GET /api/v1/calibration` lists the backups; the WS command `/api/v1/calibration/restore` with `{"backup": "<name>"}` (needs control) puts one back, with its orientation record.
- When the image is turned elsewhere (reCamera console), grasp, measurement and camera-frame moves are refused with `CALIBRATION_ORIENTATION_MISMATCH` until the camera is recalibrated or the image is turned back. The calibration wizard, including the hover check, keeps working in the turned image.
- Without a camera calibration the profile presets are used in either orientation; at 180° on a normally mounted camera the preset geometry is wrong (calibrate the camera in the orientation it is used in).
- A calibration made before this release has no record: at 0° it counts as 0°; at 180° the orientation is unknown and only recalibration clears the refusal. A unit that was calibrated at 180° and turned back to 0° before the upgrade must be recalibrated (armd cannot tell); likewise a legacy calibration at 180° whose image is turned to 0° later counts as 0°.
- Stored calibration sessions record the image orientation only when every view comes from the running camera start; views of a session without that record, or stored in another orientation, are refused at apply.
- ArUco marker poses are not reported while the stored intrinsics' orientation differs from the image (marker corners are). Intrinsics without a calibration orientation (never calibrated, or removed by a retire) give poses at 0° and 180°.
- After an external turn (mismatch), recalibrate with "Remove camera calibration and recalibrate": it retires the old calibration first, so marker poses are available to the wizard again. A client with access to rebot-vision's control port can still write the stamp directly (the port exists before this release).
- SDK and MCP: with this feature on, a grasp, grasp dry run or measurement that names an image box (`box_norm`, `target.box_norm`) must send `generation: {instance_id, frame_seq}` of the detection it came from; without it armd answers `409 CAMERA_GENERATION_REQUIRED`. Requests without a box need no generation. Without the feature nothing changes.
- Mirror-only or flip-only images (set elsewhere) refuse camera geometry (`CAMERA_ORIENTATION_UNSUPPORTED`); the cockpit offers 0° or 180°.
- While rebot-vision restarts, camera geometry is refused (`VISION_UNAVAILABLE`); an action that was planned with the old camera stops with `CAMERA_GENERATION_CHANGED`.
- API: `GET`/`POST /api/v1/vision/orientation`, `POST /api/v1/vision/orientation/restart`, observation field `camera_orientation`, capability `camera_orientation` (version 1). The package starts armd with `ARMD_CAMERA_ORIENTATION=on`; without it these routes answer 404.
- Not measured yet: the rebot-vision restart time (the 30 s budget is a placeholder).
