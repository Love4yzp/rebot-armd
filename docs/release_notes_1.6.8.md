# rebot-teleop / rebot-armd 1.6.8 release notes

[中文](release_notes_1.6.8.zh-CN.md)

`rebot-armd` for the Seeed reCamera (SG2002), shipped in the `rebot-teleop` package. Follows 1.6.7.

Released 2026-12-18. Tag `v1.6.8` on the commit that adds these notes; the release binaries were built from `5805fd45` (the notes commit changes only these two files).

**The final 1.6.8 build was not tested on any arm.** The B601-DM test unit runs a pre-release build (`1.6.8~dev2.a2603e1f`; its `armd` binary is the same as in `1.6.8~dev3`, built from `a2603e1f`; the release commit `5805fd45` changes only the version), but its motors did not answer on the CAN bus during this cycle, so no B601-DM motion was tested. The SO-ARM101 unit was not reachable for the final build. All results below are host, mock or simulation results unless a line names the device, build and date.

## Assets

| File | What it is |
|---|---|
| `rebot-teleop_1.6.8_riscv64.deb` | The reCamera package (`armd`, `rebot-vision`, vision models, RobStride and FashionStar kits). Install with `opkg install` or from the reCamera console. |
| `armd-1.6.8-riscv64-musl` | The `armd` binary alone. |
| `rebot-vision-1.6.8-riscv64` | The vision binary alone. |
| `SHA256SUMS` | Checksums of the files above. |

SDK: `rebot-companion` `main` at `516144f`, bundled in the deb under `/usr/share/rebot-teleop/python` (see "SDK").

SHA256SUMS:

```
dc64e222fecf12a40848546267a640280585db66fb8a5b8e20a824d346b48e7b  armd-1.6.8-riscv64-musl
efc1b4eb79042c1549b9ff0991f841c8154604f3315bb7c508fbe242a4ef806a  rebot-teleop_1.6.8_riscv64.deb
2ff1a266a34615a86e5396648ff4ffacc440dcb1ad663a700eed6daf9d8a057b  rebot-vision-1.6.8-riscv64
```

## What's New

### Operator PIN startup switch

- New console setting **Require operator PIN** (`security.operator_auth`, Operator Access group, default `on`). With `off`, the init script (K92) starts `armd` with `--no-operator-auth`, does not pass a PIN to `armd`, and logs one warning to stdout and syslog: "Operator PIN is off (security.operator_auth); anyone on the network can calibrate, save poses and reset an E-stop. Turn it on before deployment."
- With the PIN off, gravity mode, calibration, detection, saving poses and resetting an E-stop need no PIN. The setting is for local debugging and takes effect after the app is restarted. Values `false`, `"false"`, `"False"`, `0`, `"0"` and `"off"` turn it off; any other value or a missing key keeps the PIN enforced.
- `GET /api/v1/auth/status` is answered while the arm is silent (unpowered motors); before this fix it returned `503 ARM_SILENT`, so a client could not tell whether a PIN is required. Unlock and lock stay unavailable while the arm is silent.
- K92 removes an inherited `OPERATOR_PIN` / `ARMD_OPERATOR_PIN` from the environment before starting `armd` and its sibling processes, and the `ip link` statistics child process no longer receives operator credentials.
- The cockpit shows no indicator that the PIN is off (see Known issues).

### Camera image orientation 0° / 180°

Summary; the full rules, migration and downgrade notes are in "Camera image orientation: details" below.

- Settings › Camera image sets the camera image to 0° or 180° (for a camera mounted upside down). `armd` writes `/userdata/local/camera.conf` and restarts only `rebot-vision`; the arm stays enabled. The reCamera console's rebot-teleop settings have the same field (group Camera, Image rotation).
- A camera calibration is valid only in the image orientation it was captured in. `armd` records the orientation with the calibration (`calibration.json` `orientation`).
- Turning the image in the cockpit while a calibration of the other orientation is stored first retires (archives) the camera calibration after the user confirms (`409 CALIBRATION_WOULD_BE_RETIRED`, then WS `/api/v1/calibration/retire` with `{"confirm":true}`). The kinematic correction, joint zero and MIT qualification are kept. The backup can be restored with WS `/api/v1/calibration/restore`.
- When the image is turned elsewhere (reCamera console), grasp, measurement and camera-frame moves are refused with `CALIBRATION_ORIENTATION_MISMATCH` until the camera is recalibrated or the image is turned back.
- Requests that name an image box (`box_norm`, `target.box_norm`) must carry the `generation` (`{instance_id, frame_seq}`) of the detection the box came from, otherwise `409 CAMERA_GENERATION_REQUIRED`. The bundled SDK forwards it from detections.
- Data stored before this release is migrated once at the first start: with the image at 0° it is recorded as 0°; with the image at 180° its orientation stays unknown and the unit must be recalibrated.
- API: `GET`/`POST /api/v1/vision/orientation`, `POST /api/v1/vision/orientation/restart`, observation field `camera_orientation`, observation and schema field `calibration_revision`, capability `camera_orientation` (version 1). The package starts `armd` and `rebot-vision` with `ARMD_CAMERA_ORIENTATION=on`.

### Grasp: per-grasp closing torque limit

- `/api/v1/action/grasp` accepts `close_torque_nm`: the closing torque limit in N·m for this grasp, including any regrip. Top-down and adaptive grasps accept values from the tool's `holding_torque_nm` through `max_close_torque_nm` inclusive. Omitted or `null` uses the tool profile; suction tools and profiles without a closing limit reject it. The stored profile is not changed. Adapted from contributor PR #8 (@mjq2020).
- The limit also applies to the closing pre-open gripper move of a grasp (the first implementation capped that move only with the profile limit, 1.0 N·m on the B601-DM). Opening moves keep the profile limit so that an opening step does not trip on the lower one.
- The software reacts to measured torque, so the contact peak can exceed the limit.

### Grasp strategy plugins

- Internal grasp strategy registry (`GraspStrategyPlugin`, `StrategyRegistry`) behind the existing planners; public Rust APIs and the wire format are unchanged, and a request for a planner that is not registered is refused (PR #10, co-authored by @mjq2020).
- The packaged build registers `top_down` and `adaptive`. `ibvs_mask` (mask servoing) exists only in builds with the `ibvs-mask` Cargo feature and runs only on simulated followers; it is not in the deb.
- SDK and MCP (companion PR #1 by @mjq2020, with contract fixes): grasp strategy and plugin options in `Arm` and the MCP grasp tools. The SDK sends the advertised name `top_down` as the wire strategy `legacy`. A point-only grasp (`point_norm` without a box) is refused by the SDK unless `armd` advertises `ibvs_mask`; the SDK no longer synthesizes a box and label for it.

### Residual policies (joint space)

- Policy packages can carry a `residual` section: a second RMLP model whose output is scaled, clamped per axis (`max_residual`) and added to the base policy's action. Requirements: action space `joint_positions`, `chunking.chunk_size` 1, both models RMLP. `input_includes_base_action` selects whether the residual model also receives the base action.
- The bundle digest covers `policy.json`, the base model and the residual model in that order (3 entries); single-model packages keep the 2-entry digest. The combined parameter and MAC count of both models is checked against the RMLP limits before any weights are loaded.
- A non-finite value in either model stops the run with `NON_FINITE` without writing a target; a non-finite warmup output is refused at WS start with `NON_FINITE`.
- Policy observations and `policy_stats` carry `residual_enabled` (omitted when false).
- Companion: residual pair export and upload in `rmlp_export`, the same validation and 3-entry digest on the PC runner, SDK `policy_stats.residual_enabled` and hints for `NON_FINITE` and `POLICY_TOO_LARGE`. A golden fixture is checked byte for byte between `armd` and the companion.
- SG2002 timing of a residual pair was not measured in this cycle.

### RT, CAN and lease fixes (PR #9, co-authored by @mjq2020)

- Damiao: the clear-fault probe is kept across idle stopped ticks; the CAN TX engine checks the release cutoff separately from frame expiry.
- New optional profile key `tx_frame_max_age_ms` (45 to 500 ms, default 45 ms): the maximum age of a queued Damiao TX frame. The `CAN_TX_STALLED` tick count is derived from it (4 ticks at 50 Hz with the default).
- Lease renewal: only a valid lease (not expired, not fenced) renews its heartbeat and acquisition time.
- Watchdog park planning is guarded when the ring is full; watchdog park and WebSocket disconnects are logged.

### Simulation-only and disabled features in the source

- Suction grasp and place with a per-point compliant floor allowance (contributor PR #7, @Love4yzp) are merged. They are advertised only when an external tool I/O runtime is attached; tool I/O is still disabled in this release (`disabled_in_release`), so suction grasp and place requests are refused before any motion.
- Mask tracking for `ibvs_mask` (bounded tracking, settled-motion and aperture checks) and a cockpit "tidy" workflow, adapted from PR #8 (@mjq2020). Both are available only with simulated drivers and matching simulated capabilities.

### Other changes

- `rebot-vision`: quantized segmentation model outputs are supported, and tensor buffers and mask scores are validated against their bounds (adapted from PR #8).
- Calibration backups are written complete before they are published; restore rejects damaged inputs; camera and joint-zero backups are validated before publishing or restoring. Invalid calibration WS commands are refused before any state change.
- Gripper zero check: a feedback hold during the check fails it instead of sampling or skipping a release.
- WebSocket: terminal diagnostics match their action again after per-socket redaction.
- `grasp_setup.json` that does not load as a whole keeps the fields that apply and logs the dropped ones (1.6.7 fell back to the profile's whole setup).

### Internal

- `rest.rs` split into modules (1546 to 768 lines; move only); `policy_runtime` manifest and runner split into modules (move only).
- Shared admission, workspace and lease-admission paths; one observation copy shared across subscribers; reused diagnostic batch storage.
- Fixed a debug-build stack overflow in motor-zero commissioning (config dispatch futures are boxed).
- Test stabilisation: MockClock or on-CPU lock-hold checks in place of wall-clock bounds in commissioning, Damiao enable, lease-expiry and watchdog tests; deterministic simulator regression harness.

## SDK

`rebot-companion` `main` at `516144f`, bundled in the deb (1.6.7 bundled `2eae981`). Changes:

- Joint moves and `home` wait for the duration `armd` planned (`expected_duration_s` in the ack) when it is longer than the requested one, so a move that `armd` stretches to its velocity cap no longer ends with `MOTION_TIMEOUT`.
- Camera generation: `parse_detections` keeps `instance_id` and `frame_seq` from the envelope that supplied the boxes; grasp, grasp dry run, `grasp_search` and multi-view measurement send `generation` at the body root; hand-made boxes take a `generation=` keyword. A conflicting explicit generation raises `ValueError`. MCP `detect` and `snapshot_annotated` report the generation.
- Grasp strategy plugins (companion PR #1, @mjq2020) and the contract fixes listed under "Grasp strategy plugins".
- Residual policies (see above).
- WebSocket reads use `poll()` instead of `select()` (`select()` failed with file descriptors ≥ 1024).
- `onnxruntime` constrained below 1.24 on Python < 3.11 (no wheel for 1.24.3 on 3.10).
- Module splits (move only): `onnx_policy`, `rmlp_export`, `policy_runner`.

## Camera image orientation: details

- Settings › Camera image sets the camera image to 0° or 180° (for a camera mounted upside down). armd writes `/userdata/local/camera.conf` (the file the reCamera console uses) and restarts only rebot-vision; the arm stays enabled. The console's rebot-teleop settings have the same field (group Camera, Image rotation).
- **A camera calibration is valid only in the image orientation it was captured in.** armd records that orientation with the calibration (`calibration.json` `orientation`, written in the same step as the calibration; a restored backup brings its own).
- **Turning the image in the cockpit removes the camera calibration first.** `POST /api/v1/vision/orientation` answers `409 CALIBRATION_WOULD_BE_RETIRED` while a camera calibration of another orientation is stored (busy refusals such as `MOTION_BUSY` come before it). The cockpit sends the turn first; only when armd answers `409 CALIBRATION_WOULD_BE_RETIRED` does it ask for confirmation, run the WS command `/api/v1/calibration/retire` (needs control of the arm and the operator session) and send the turn again. The cockpit shows the backup name as soon as the retire succeeds, also when the turn is then refused or its outcome is uncertain. A calibration counts as stored when any of these is: the hand-eye calibration, rebot-vision intrinsics written by armd, a calibrated principal point, a grip point or camera tilt other than the profile's (also one set in the image without a hand-eye calibration), or such a value in a grasp task override. Retire removes the hand-eye calibration, the fingertip, the hover acceptance and the table height measured with the board, puts the grasp-setup values the calibration produced (principal point, grip point, camera tilt, focal lengths, table height) back to the profile's, removes image-space values (grip point, principal point, camera tilt) from grasp task overrides, and resets rebot-vision's principal point and distortion (its focal lengths stay); the kinematic correction, joint zero and MIT qualification stay. The reply names the archive (`backup_id`). If the turn is refused after a successful retire (for example `VISION_BUSY`), the calibration stays removed and the image unturned: restore the named backup or turn again. If the setting was written but its durability is uncertain (`CAMERA_CONFIG_DURABILITY_UNKNOWN`), the calibration is removed and rebot-vision restarts with the new setting; the restart can still fail (`state: failed`). The new image is confirmed when `GET /api/v1/vision/orientation` reports `state: ready` with `applied` equal to the new orientation; the same holds for a turn that keeps the calibration (back to its recorded orientation). Retire and restore need a usable camera view: with a mirror-only or flip-only image, or while rebot-vision does not come back, they answer `CAMERA_ORIENTATION_UNSUPPORTED` / `VISION_UNAVAILABLE`; turning the image to the recorded orientation (or 0° / 180°) is the way out. With a mirror-only or flip-only image and a stored calibration of unknown orientation the cockpit has no way out (every turn first needs a retire, and the retire needs a usable image): set the image to 0° or 180° in the reCamera console (rebot-teleop settings, group Camera, Image rotation), then use "Remove camera calibration and recalibrate". The backup name is in the retire reply. Turning back to the orientation of the stored calibration keeps the calibration.
- The WebSocket command `/api/v1/calibration/retire` requires `{"confirm":true}` after the user confirms removal. Missing or non-boolean confirmation and `false` return `400 INVALID_COMMAND` before any backup or calibration change.
- Restoring a backup: `GET /api/v1/calibration` lists the backups; the WS command `/api/v1/calibration/restore` with `{"backup": "<name>"}` (needs control of the arm and the operator session) puts one back, with its orientation record. Retire staging directories are never listed or restorable.
- When the image is turned elsewhere (reCamera console), grasp, measurement and camera-frame moves are refused with `CALIBRATION_ORIENTATION_MISMATCH` until the camera is recalibrated or the image is turned back. Capture and the hover check work in the turned image, but when the mismatch comes from rebot-vision intrinsics stamped by a calibration, ArUco marker poses stay off while rebot-vision still holds the old calibration's orientation (a mismatch from the grasp setup alone, with preset intrinsics, keeps poses on): start with "Remove camera calibration and recalibrate" (next bullets).
- Without a camera calibration the profile presets are used in either orientation; at 180° on a normally mounted camera the preset geometry is wrong (calibrate the camera in the orientation it is used in). A grip point picked in the image (cockpit picker), and other image-space grasp-setup values (principal point, camera tilt, also in grasp task overrides), are not presets: with the feature on their write names the frame they were picked in (`generation` at the body root: `{instance_id, frame_seq}` of a detection frame or `{instance_id, camera_epoch, kind: "snapshot"}` of a camera snapshot) and armd records the image orientation with them (`grasp_setup.json` `image_orientation` when no calibration record exists); they are valid in that orientation only, count as a stored camera calibration, and are reset by a retire. A request's own `overrides` of these values belong to that request and its box `generation`. A calibration apply, and a restore that keeps the live grasp tasks (backup of another tool), drop image-space task overrides whose orientation is not the new calibration's, or is unknown; such a restore also resets a grip point the backup's camera cannot place in the image to the image centre, and returns the image-space setup to the profile when the backup holds no camera calibration. A `grasp_setup.json` that does not load as a whole keeps the fields that apply and logs the ones dropped (instead of using the profile's setup). 1.6.7 cannot read a `grasp_setup.json` with `image_orientation` (remove the key before a downgrade). The migration below writes that key on every unit whose grasp setup holds image-space values (first start at 0°), and image-space setup writes do when no calibration record exists (also with the feature off), as do a feature-off calibration apply that keeps image-space task overrides and a feature-off cross-tool restore that keeps a grip point the backup's camera cannot place: check every calibrated unit before a downgrade.
- Data stored before this release (camera calibration, grasp-setup image values, task overrides) has no record. The first start with the feature on migrates it once: with the image at 0° armd writes record 0 (`calibration.json` `orientation`, `grasp_setup.json` `image_orientation`); with the image at 180° the orientation stays unknown and only "Remove camera calibration and recalibrate" clears the refusal (turning the image to 0° later does not migrate: the marker is already written). armd then writes the marker `camera-orientation-migrated` next to `calibration.json`; from then on image-space data without a record is unknown at any orientation. When `camera.conf` cannot be read, a calibration/zero commit is pending (quarantined start), or writing a record or the marker fails, armd writes no marker and migrates at the next start; until then image-space data without a record is unknown as well. A backup made before this release has no record: restored after the migration, its camera calibration is unknown at any orientation (recalibrate). A `grasp_setup.json` that loaded only partly is not rewritten by the migration (its calibration still is); without a hand-eye calibration its image-space values then stay unknown until "Remove camera calibration and recalibrate". A unit that was calibrated at 180° and turned back to 0° before the upgrade must be recalibrated (armd cannot tell). A stored record armd cannot read, and image-space values written with the feature off, are unknown as well (the table height and other values not tied to the image stay usable).
- With the feature on, every calibration apply lists its samples (`capture {orientation, generations}`) at any orientation; an apply without it is refused (`CALIBRATION_CAPTURE_STALE`). Stored calibration sessions record the image orientation only when every view comes from the running camera start; a sample of an earlier camera start is accepted only when that exact sample (instance and frame) is in a session stored in the same orientation. Sessions stored before this release have no record and cannot be applied: capture the views again. A session saved again (wizard autosave) keeps its record for samples armd recorded before. Fingertip images are camera snapshots without a frame number: a fingertip sample names the instance and camera epoch armd stamped on the snapshot (`X-Camera-Instance-Id`, `X-Camera-Epoch`) and is valid only in that camera epoch. The live detection stream (`/api/v1/detection/ws`) carries `instance_id` and `frame_seq` of each frame.
- ArUco marker poses are not reported while the stored intrinsics' orientation differs from the image (marker corners are). Intrinsics without an orientation stamp: preset or retired ones (principal point at the image centre, no distortion) give poses at 0° and 180°; a calibration written before this release (unstamped, calibrated values) gives poses only at 0°.
- After an external turn (mismatch), recalibrate with "Remove camera calibration and recalibrate": it retires the old calibration first, so marker poses are available to the wizard again where stamped intrinsics had switched them off. Retire resets the table height only while the grasp setup still holds the value the calibration stored (`calibration.json` `table_z_m`), and the focal lengths only while they equal the stored intrinsics; a table height set later by TCP touch stays, with or without hand-eye calibration. A recalibration at 0° keeps grasp task overrides written before the record existed only when the first start with the feature was at 0° (the migration recorded them as 0°); after a first start at 180° they are unknown and a calibration apply drops them. With the feature on, the replies of a calibration apply and of a restore that keeps the live grasp tasks (backup of another tool) list the task overrides they dropped (`dropped_task_overrides`, an empty list when none); a same-tool restore puts back the backup's tasks and has no such field, a retire removes every image-space override without a list, and without the feature the field is absent. A cross-tool restore of a backup without camera calibration returns the whole image-space setup to the profile (grip point, no principal point, profile tilt, no image-space task override). A client with access to rebot-vision's control port can still write the stamp directly (the port exists before this release).
- SDK and MCP: with this feature on, a grasp, grasp dry run or measurement that names an image box (`box_norm`, `target.box_norm`) must send `generation: {instance_id, frame_seq}` of the detection it came from at the root of the body (also for `target.box_norm` in a multi-view measurement; never inside `target`); without it armd answers `409 CAMERA_GENERATION_REQUIRED`. The calibration hover check (`/api/v1/action/calib_hover`, new and resumed jobs) needs the `generation` of the board capture its points were computed from. Requests without a box need no generation.
- Without the feature (`ARMD_CAMERA_ORIENTATION` unset; the package sets it for armd and rebot-vision): calibration apply records the orientation as unknown (`calibration.json` `orientation: 1`, also in `GET /api/v1/calibration`, the apply reply and backup manifests; 1.6.7 had no such key), neither previews nor sends rebot-vision a stamp and does not validate `capture`, rebot-vision reports ArUco poses without an orientation check, keeps a grip point the new calibration cannot place, stored sessions get no orientation, image boxes need no generation, `/api/v1/calibration/retire` and the orientation routes answer 404, and camera snapshots carry no `X-Camera-*` headers. armd accepts the `capture` and `generation` fields there (apply, hover, grasp setup, boxes) and does not require them; rebot-vision's status, results and intrinsics have the shape of before this release. A `calibration.json` holding only a kinematic correction (left by a retire) is valid in this release with or without the feature; 1.6.7 does not load it. An image-space grasp-setup write (grip point, principal point, camera tilt, also in task overrides) stores `grasp_setup.json` `image_orientation: 1` (unknown), so a later start with the feature on does not take the value as 0°; `GET /api/v1/grasp/setup` leaves `image_orientation` out. 1.6.7 ignores `calibration.json` `orientation` but does not load a `grasp_setup.json` with `image_orientation` (it logs the file as invalid and uses the profile's setup): remove the key before a downgrade. A restore that keeps the live grasp tasks (backup of another tool) removes image-space values from grasp task overrides also without the feature (1.6.7 kept them; the reply has no `dropped_task_overrides` then); a calibration apply without the feature keeps them and, when any remain, records the grasp setup's orientation as unknown (`grasp_setup.json` `image_orientation: 1`; without such overrides it writes no setup record). Such a restore without the feature keeps a grip point the backup's camera cannot place in the image (as 1.6.7) and records the grasp setup's orientation as unknown.
- Mirror-only or flip-only images (set elsewhere) refuse camera geometry (`CAMERA_ORIENTATION_UNSUPPORTED`); the cockpit offers 0° or 180°.
- While rebot-vision restarts, camera geometry is refused (`VISION_UNAVAILABLE`); an action that was planned with the old camera stops with `CAMERA_GENERATION_CHANGED`.
- API: `GET`/`POST /api/v1/vision/orientation`, `POST /api/v1/vision/orientation/restart`, observation field `camera_orientation`, observation and schema field `calibration_revision` (the committed calibration's revision; it moves on every calibration apply, restore, retire and joint-zero commit, also without the feature; the schema's value is the one its `camera_mount` belongs to), capability `camera_orientation` (version 1). The package starts armd with `ARMD_CAMERA_ORIENTATION=on`; without it these routes answer 404.
- Not measured yet: the rebot-vision restart time (the 30 s budget is a placeholder).

## Tested

### Final build

- **Not tested on any arm.**

### B601-DM, pre-release build `1.6.8~dev2.a2603e1f` (installed 2026-12-17), no motion

- The motors did not answer on the CAN bus during this cycle (2026-12-16 and 2026-12-17: no reply from Damiao IDs 1 to 7; on 12-17 no ACK from any node). No motion, enable, grasp or torque test was run.
- Observed on the unit without motor power: `armd` started; `GET /api/v1/auth/status` answered 200; arm routes answered `503 ARM_SILENT`. During the upgrades from `1.6.5~dev5` to `1.6.8~dev1` (2026-12-16) and from `dev1` to `dev2` (2026-12-17) the old `armd` was in a detached SAFE-HOLD and exited only on a second stop signal (see Known issues).

### SO-ARM101

- Not tested. The unit was not reachable for the final build.

### Host and simulation

- Merge gate on `996861b2` (operator PIN switch and pre-open torque fix): `cargo nextest` 4379 of 4379 passed; clippy, doc tests and cockpit node tests pass.
- Gate on the release commit `5805fd45`: clippy pass; `cargo nextest` 4388 of 4388 passed (17 skipped); doc tests (29), cockpit node tests and source limits pass. SDK `516144f`: `pytest` 1640 passed, 42 skipped; ruff check and format pass.
- Camera orientation (final integration `9536bf1b`): `cargo nextest` 4301 of 4301; Playwright cockpit walks against a host `armd` with a fake `rebot-vision`.
- Companion `516144f`: `pytest` 1640 passed, 42 skipped (`--all-extras`); ruff check and format pass.

## Not yet verified on hardware

- Every change in this release, on both arms.
- The PR #9 CAN TX and clear-fault changes and the new `tx_frame_max_age_ms` on a powered B601-DM.
- Camera image orientation on a device, including the `rebot-vision` restart time.
- Residual policies on the SG2002 (timing and a supervised run).
- Per-grasp `close_torque_nm` on a real gripper.
- Tool I/O and suction grasp/place on any hardware (disabled in this release).
- RobStride and FashionStar (carried over).

## Known issues

- The cockpit shows no indicator when the operator PIN is off (`security.operator_auth` = `off`); the K92 log warning is the only notice.
- On a silent CAN bus (motors unpowered), a package upgrade needs a second stop signal to the old `armd`: it is in a detached SAFE-HOLD (`startup_energized`) and keeps waiting after the first signal. Seen on both upgrades of the B601-DM unit (2026-12-16, 2026-12-17).
- Grasp strategies: only `top_down` and `adaptive` are in the packaged build; `ibvs_mask` is a simulation-only build feature. A point-only grasp (`point_norm` without a box) is refused by the SDK unless `armd` advertises `ibvs_mask`.
- Damiao clear-fault: the probe confirmation can use later J1 feedback that is not the probe's reply (no maximum probe age).
- A `calibration.json` whose camera mount tilt is outside ±60° makes `armd` stop at startup with an internal fault instead of ignoring the file. Found during the 1.6.8 cycle (present since at least 2026-12-09); not fixed in 1.6.8.
- Tool I/O is still disabled (`disabled_in_release`): a configured tool adapter is not started, tool commands are refused, and suction grasp and place are not advertised.
- Carried over from 1.6.7: SO-ARM101 enable can fail under high CPU load (`FEETECH_GOAL_MISMATCH`, `ENABLE_FAILED`); the first SAFE-HOLD release can be refused with `stale_feedback`; startup reply loss can latch a `startup_energized` SAFE-HOLD. The fix branch for these was not merged into 1.6.8. The other SO-ARM101 items in the 1.6.7 notes were not re-checked.
- Camera orientation: with a mirror-only or flip-only image and a stored calibration of unknown orientation, the way out is the reCamera console (see details). The `rebot-vision` restart budget (30 s) is a placeholder.
- Downgrade to 1.6.7: 1.6.7 does not load a `grasp_setup.json` with `image_orientation` or a `calibration.json` holding only a kinematic correction (see details).
- Tests: some wall-clock RT tests fail intermittently under full-suite host load (`BUDGET_EXPIRED`, zero-alloc checks) and pass when run alone.

## Not in this release

- The SO-ARM101 enable-under-load, torque-off and read-scheduler fixes (`fix/enable-under-load-v3`).
- Full tool I/O enablement (dispatch-authority redesign).
- The rest of contributor PR #8 (@mjq2020): `ibvs_mask` and the tidy-table workflow on hardware.
- A cockpit indicator for the PIN-off state.
- Residual policies with `chunk_size` > 1, ONNX residual models, or other action spaces.
- Torque reducer as the authoritative path; Damiao parity for the 1.6.7 SAFE-HOLD changes.

## Upgrade notes

- New console setting `security.operator_auth` (default `on`); a change takes effect after the app restarts.
- Wire changes: observation fields `camera_orientation` and `calibration_revision`; schema field `calibration_revision`; capability `camera_orientation`; `residual_enabled` in policy observations and `policy_stats`; `instance_id` and `frame_seq` on `/api/v1/detection/ws` frames; `X-Camera-Instance-Id` and `X-Camera-Epoch` on camera snapshots; `calibration.json` `orientation`; grasp request field `close_torque_nm`; profile key `tx_frame_max_age_ms`. Clients that ignore unknown fields are unaffected by the added fields.
- Behaviour changes: grasp, grasp dry run and measurement requests with an image box need `generation` (`409 CAMERA_GENERATION_REQUIRED` otherwise); SDK `516144f` sends it, older SDKs do not. A calibration apply needs `capture` (`CALIBRATION_CAPTURE_STALE` otherwise); calibration sessions stored before this release cannot be applied. Units with image data stored at 180° need "Remove camera calibration and recalibrate" after the upgrade.
- Before a downgrade to 1.6.7, remove `image_orientation` from `grasp_setup.json` on every calibrated unit.
- The package installs nothing under `/userdata`; settings there are not replaced. `armd` writes `/userdata/local/camera.conf` when the image orientation is changed. Profile files under `/usr/share/rebot-teleop/profile` are replaced on upgrade.
