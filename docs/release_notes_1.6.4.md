# rebot-armd 1.6.4 release notes

[中文](release_notes_1.6.4.zh-CN.md)

`rebot-armd` for the Seeed reCamera (SG2002). Follows 1.6.3.

1.6.4 is the `v1.6.4` tag (release commit `de0d2b7f` plus this release-notes update). The WASM Cartesian jog in the cockpit ships as an opt-in preview: it is enabled with `?cart=wasm`, and the default cockpit jog is unchanged. Unless a line says "measured on the real arm" or "measured on the SO-ARM101", results below are host or simulation results. Hardware checks that are not done are listed under "Not yet verified on hardware".

Marker used below: **[pending qualification]** means the code is in the release but the hardware check has not been done.

## Assets

| File | What it is |
|---|---|
| `rebot-teleop_1.6.4_riscv64.deb` | The reCamera package (`armd`, `rebot-vision`, vision models). Install with `opkg install` or from the reCamera console. |
| `armd-1.6.4-riscv64-musl` | The `armd` binary alone. |
| `rebot-vision-1.6.4-riscv64` | The vision binary alone. |
| `SHA256SUMS` | Checksums of the files above. |


## What's New

### WASM Cartesian jog in the cockpit (opt-in preview, B601-DM and SO-ARM101)

- The cockpit can compute the Cartesian jog step in the browser with armd's own kinematics module and stream full-DOF servo frames. Open the cockpit with `?cart=wasm` to use it. Without the flag the cockpit uses the existing jog, unchanged. `?cart=legacy` wins over `?cart=wasm` in any order. It stays opt-in in 1.6.4 because of the smoothness and tracking limits listed under Known issues.
- The page loads `/assets/jog_wasm.js` and `/api/v1/kinematics/jog.wasm`, and the kinematic model from `GET /api/v1/kinematics/model` (field `wasm_jog {available, reason}`). Each frame carries `model_rev` (16 hex characters, content hash of the model) and `jog {armed, stop_generation, seq}`.
- Fallback: when armd reports the WASM jog unavailable, the model request fails, the module fails to load or traps, the cockpit switches to the existing Cartesian jog and shows the reason, for example "armd reports the WASM jog as unavailable ({why}). The standard Cartesian jog is active."
- Operator PIN: when armd enforces the PIN and the session is locked, the model request is refused and the cockpit uses the existing jog. After an operator unlock the page loads the WASM model without a page reload (it retries once on unlock). A takeover happens only between gestures: a control that is held while the model loads does not move the arm until it is pressed again. Lock or session expiry returns to the existing jog.
- Both arm families use it: B601-DM (served period 20 ms) and SO-ARM101 (scheduled Feetech, served period 40 ms). Held keys and the on-screen buttons and sticks use the same path. Speed scales with the cockpit speed setting. Module caps are 0.3 m/s linear and 1 rad/s angular on the B601-DM.
- Cockpit input fence: releasing all inputs or invalidating control intents while the gesture is Idle clears held inputs and requires a fresh press; a button input ends on `lostpointercapture`, `blur` and page hide; the jaw target is resampled at the end of a gesture; a new armd session resets the generation watermark so new presses work without a page reload; `wj.e.stop_unconfirmed` clears once `jog_gen` has passed the ended gesture (found on the real B601-DM, where the jog stayed un-armable after the arm went Idle).
- Speed cap per profile: the profile key `jog_speed_scale_max` limits the jog; caps = min(default, speed cap) x scale. Feetech arms default to 0.3 when the profile omits the key, which gives 0.09 m/s and 0.3 rad/s on the SO-ARM101 (`14669d46`, `95ba50c5`, `e0139562`, `81ff9809`). The B601-DM is unchanged at 0.3 m/s and 1 rad/s. Before the default existed, a user profile without the key left the SO-ARM101 uncapped and a phone gesture at 60 % reached 25 to 200 mm/s in 100 ms windows.
- Lag-taper smoothing: the jog slows its reference when a joint's commanded minus measured position exceeds 0.12 rad and stops at 0.18 rad. The lag is now low-passed, with a rate-limited rise and an immediate fall, and the arming offset is compensated (`b4f23ab6`, `77a8f569`, `d29d76c9`). On the SO-ARM101 before the change the taper was active on 20 of 29 frames with scale 0.27 to 0.99 (stop-go motion); on the SO-ARM101 simulation the chatter is gone (1 direction flip, monotone scale), and the B601-DM mock is unchanged. WASM and native step parity: 1000 steps, 0 failures.
- The legacy jog path and the WASM path never

### Page and WASM assets

- The cockpit page, `jmuxer`, `jog_wasm.js` and `jog.wasm` are served pre-gzipped when the client accepts it, with an ETag per encoding (`aca42299`, `e243ad09`, `029bf783`). Together they are 2.73 MB uncompressed and about 0.84 MB gzipped (the gzip figure was estimated before the change; the cockpit page served 416,527 B with `content-encoding: gzip` on the rc3 build). `instantiateStreaming` works, and the fetched WASM hash equals the uncompressed file.

### Wrist stick and Roll buttons

- Simple mode, SO-ARM101: the right wrist stick is shown (up/down = J4 wrist pitch, left/right = J5 wrist roll), as on the B601-DM. The Pose button and Shift wrist mode on the left stick are hidden on every arm; keyboard Q/E and the arrow keys are unchanged.
- Expert Cartesian, stick input, both arms: the Pitch stick is a 2-D wrist pad (pitch and roll). Roll is now reachable by touch.
- The B601 Roll± buttons are labelled **Swing L / Swing R** (J5 swing in the base frame). English and Simplified Chinese strings were added.
- Sticks do not overlap from 360 to 1280 px width (Playwright, both arm mocks).
- On the SO-ARM101 with `?cart=wasm`, translation and wrist roll go through the same WASM stream. Without it (legacy fallback) roll does not stream while a `move_relative` translate chunk runs, because armd refuses a servo frame while a trajectory runs.

### Jog fence and WebSocket contract (API clients)

These changes apply to `servo` frames that carry `model_rev` and `jog`. Frames without them behave as in 1.6.3 (WebSocket replay corpus: 8/8 with zero diff).

- A frame with `model_rev` and no `jog` is refused with `servo_reject {reason: "jog_required"}`.
- `armd` keeps one `jog_gen` per arm. A gesture is valid while `jog.armed == jog_gen`. `jog_gen` advances when a jog frame is refused, on the backlog limit, on a model change, when a non-jog servo target replaces a retained jog target, and on a lease, epoch, stop or owner change. A frame of an ended gesture is refused with `JOG_ENDED`. `jog.seq` must increase within an `armed`; a violation is `INVALID_JOG` and ends the gesture.
- A frame whose `stop_generation` differs from the applied one is refused with `STOPPED`.
- Replies to jog frames are tagged with `jog {armed, seq}`; `seq` may be `null`.
- Ingress order for a jog-tagged frame: tag parse, transport capacity (abort on `BACKLOG_FULL`), causal future-stop (tagged `STOPPED`, no abort), frame field validation, then the RT decides all state. Off-RT aborts report one of `BACKLOG_FULL`, `INGRESS_REFUSED`, `SUBMIT_REFUSED` in `jog_cause.code`; the specific reason is in the tagged reply.
- New observation fields (always present): `stop_generation` (applied), `jog_gen`, `jog_cause {gen, code}`. `jog_echo {lease_generation, armed, driven_seq, positions}` is omitted until a jog-tagged submission completes. `positions` is the active DOF slice in arm joint order and radians, published when the full-mask submission completes; it is cleared on any `jog_gen` advance and at torque or ownership boundaries.
- A confirmed torque-off (park, disable, lease-watchdog park, thermal trip, fault) advances `jog_gen` once with `jog_cause.code = TORQUE_OFF`; the rising edge (enable) does not advance it. Before, after a lease-watchdog park on the real B601-DM the arm was Idle and torque off but `jog_gen` stayed, so the next gesture needed a manual Stop.
- `GET /api/v1/kinematics/model` carries `wasm_jog {available, reason}`.
- The jog snapshot is built from the live served period, so the SO-ARM101 WASM jog self-test passes on the mock follower with the `so_arm101` profile (40 ms).

### Grasp backends: planner by grasp task

- `GraspTask` has an optional `planner` field: `top_down` (default) or `adaptive`. A grasp that names a task uses that task's planner.
- `strategy` (`legacy` | `adaptive`) on the grasp request stays as an alias. Request `strategy` only: used. Task `planner` only: used. Both given and different: `INVALID_COMMAND` naming both. Neither: `top_down`. The cockpit sends `strategy` only when no task is selected.
- Capability `grasp_backends: [{name, available, reason}]`; capabilities version 11 to 12. A task planner the arm cannot serve (for example `adaptive` on a 5-DOF arm, or with `grasp_select_exec` off) is refused with `TASK_UNSUPPORTED` that names the task, the planner and the remedy. Saving a task with an unknown planner id is refused.
- Dry-run: live and dry-run share one ordered preflight. Dry-run predicts refusals that follow from the stored task, setup, arm kinematics, workspace and limits, target geometry and the provider capability reported by `GET /api/mode` and `models.catalogue` at the time of the call. It does not predict provider outages after the call, `VISION_BUSY` at model switch, or model properties missing from `models.catalogue`. With a task it reports `task_supported`, `task_reason` and `needs_model_switch`; it never switches models. A request without a task keeps the 1.6.3 dry-run behaviour and does not probe the provider. A stored task whose `models` unload a slot its `requires` needs is listed in `GET /api/v1/grasp/setup` `invalid_tasks` and refused with `TASK_UNSUPPORTED` at use; the rest of the setup still loads. (`docs/agent_action_api.md`)
- The cockpit keeps an invalid saved task selected, shows the reason and disables Go; it does not fall back to the default grasp.
- No motion or executor code changed in this step: both planners produce the existing `PlannedGrasp` and run through the existing orchestrator.
- The contract for a learned-model grasp backend (provider-side inference, versioned response, bounded proposals, armd re-derives and validates the route) is defined for a later release; it is not implemented and not shipped in 1.6.4.
- Downgrade: a stored `grasp_setup.json` that contains `planner` is refused by 1.6.3 (`deny_unknown_fields`). Remove the field before rolling back.

### SDK (`rebot-companion`, separate branch `feat/sdk-grasp-evidence`)

- `Arm.grasp` forwards the detection's evidence fields (contour, angle, width) so a task-selected adaptive grasp plans from full evidence.
- `grasp`, `grasp_dry_run`, `grasp_any` documentation and MCP tool descriptions name the planners; `grasp_any` stops iterating on `TASK_UNSUPPORTED`.
- `AGENTS.md` cheat sheet: grasp row, `grasp_backends` capability, `TASK_UNSUPPORTED` row; dry-run contract documented.
- Contour unit detection uses the declared field or the box and clamps normalized coordinates to [0, 1]; contour vertices are bounded.
- Files over 1500 lines did not grow (helpers moved to new modules).
- `uv run pytest -q`: 1210 passed at `b175cd3`. Commit `0f372e0` accepts WebSocket close codes 1012 to 1014 and reports the close reason (before, the SDK rejected 1013 as an invalid close code). The branch is not yet merged into `rebot-companion` main.

### Other

- Test: the `m13` power-diagnostics case in the `safety` test binary no longer depends on fixed timing (`7253f4cd`: the mock clock no longer runs ahead during arm, and a fixed sleep became a poll of the diagnostics with a 10 s deadline). Safety binary under `-j 8`: 7/10 before, 30/30 after.
- Test: `dual_owner_mit_recovery` runs on an 8 MiB thread stack (the larger `ArmObservation` overflowed the default test stack once).
- The gate script (`gates-1.6.4.sh`) includes the tooling self-tests (`source_paths_test.sh`, CAN-stall self-test).
- armd logs a WARN with the writer's fatal reason before it closes a WebSocket with code 1013 (`10ad9a93`).

## Verification

Host and simulation results unless a line says "measured on the real arm" or "measured on the SO-ARM101".

- Combined branch `feat/wasm-jog` at `c0e95ee0` (WASM jog, wrist stick, torque-off edge, grasp backends, version 1.6.4): full `cargo nextest` (`--features testing`) 3824/3824; allocation and lock suites 260/260; WebSocket replay 8/8; clippy, riscv64 and wasm32 checks, jog WASM build, source-size limits, `source_paths`, CAN-stall self-test and 11 cockpit node tests pass. Final gate on the release commit `v1.6.4`: to be filled.
- Release commit `de0d2b7f` (code of `8b8f1c23` merged with `main`: hotspot IP docs and CI test isolation): full `cargo nextest` 3837/3837, allocation and lock suites 260/260, WebSocket replay 8/8, clippy `-D warnings`, riscv64 and wasm32 checks, jog WASM build, source limits, `source_paths`, CAN-stall self-test and 12 cockpit node tests pass.
- Release candidates: `1.6.4~rc2.10ad9a93` gates: `cargo nextest` 3826/3826, allocation and lock suites 260, replay 8, clippy, riscv64, wasm32, jog WASM, limits, `source_paths`, CAN-stall and 11 cockpit node tests pass. `1.6.4~rc4.9e9fee3c` (deb `2c139da8`): `cargo nextest` 3836/3836, allocation and lock 260, replay 8, tooling and cockpit tests pass. Between them, one run of `test_drv_f1_lifecycle` (`safe_hold_and_handback_emit_and_flush_torque_shadow`) failed once under load and passed 3/3 alone. Gate on the release commit `v1.6.4`: to be filled.
- SO-ARM101 WASM jog on the mock follower:
- Grasp backends `feat/grasp-backends`: full `cargo nextest` 3688/3688 at step 1 (`5c1085f9`) and 3697 passed with 0 failures at the last fix round (`e865bc2e`); replay 8/8, clippy, riscv64 and wasm32 checks; new suite `tests/test_grasp_backends` runs under both owners (legacy and executor) with a table-driven dry-run/live refusal parity test. SDK `pytest` 1210 passed.
- B601-DM, real arm, build `1.6.4~wj1.170f3be5` (office unit; the browser script ran on the office Pi over the LAN, HTTP RTT p50 20 ms, max 32.5 ms), run 3, `?cart=wasm`, speed 10 %, one 0.3 s hold per leg, starting from the inspect pose (J2 -1.167, J3 -1.565, J4 1.435 rad):
  - WASM jog owned the stream (`model_rev` `ec52d6c90ea930c7`, served period 20 ms, observations 49.2-50.2 Hz).
  - Eight legs, TCP displacement and peak TCP speed: z up 3.0 mm / 12.6 mm/s, z down 3.5 mm / 13.9, x forward 5.4 / 20.2, x back 3.1 / 11.5, roll + 1.7 / 9.6, roll - 1.5 / 9.9, pitch - 1.7 / 14.4, pitch + 1.3 / 21.0. Distance travelled after release 0.7-5.3 mm (the B601-DM position-velocity lag moves the arm mostly after release).
  - z legs showed 1.3-2.4 mm of x coupling. First echo 41-88 ms after the first frame. Served cadence p50 about 20 ms.
  - 1 `STOPPED` refusal, after release; 0 refusals while a key was held; 0 page errors; collision guard never active; no fault.
  - Return to the start: 0.0088 rad maximum joint deviation. Preset home took 10.3 s. Final state: Idle, torque off, no lease.
  - Runs 1 and 2 are not counted: run 1 aborted on a script settle timeout; in run 2 the script judged "settled" before the leg started and the jog was then not armable (the `wj.e.stop_unconfirmed` case fixed above). A run over a WAN tunnel (about 2 s RTT) let the lease watchdog park the arm.
- SO-ARM101, real arm, build `1.6.4~wj1`, run 2, `?cart=wasm`, speed 10 %, from the folded rest `[-0.003, -1.962, 1.644, 0.133, -1.694, 0.020]` (browser script on the office Pi via the reRouter, HTTP RTT p50 17.2 ms, max 38.7 ms; abort limit 0.25 rad joint deviation):
  - WASM jog owned the stream (`model_rev` `c4daa6c9cc844ff6`, served period 40 ms, scheduled Feetech).
  - Legs (TCP displacement / peak speed): z up 5.4 mm / 27.1 mm/s, z down 6.7 / 37.4, x forward 6.0 / 37.7, x back 6.7 / 32.6, roll + 0.1 / 0.7, roll - 0.1 / 0.6, pitch - 2.6 / 12.3, pitch + 1.5 / 12.2. Distance travelled after release 0.1-6.6 mm.
  - Direction: the z up leg moved the TCP **down** 5.1 mm and the z down leg moved it up 6.2 mm (x back moved z up 4.7 mm). See Known issues. The roll legs rotated 0.9 and -0.6 degrees about the tool axis (command: 0.03 rad = 1.7 degrees).
  - First echo 55-96 ms. 1 `STOPPED` refusal, after release; 0 while a key was held; 0 page errors. Return deviation 0.023 rad. Final state: Idle, torque off, no lease.
  - Run 1 (same setup): the x forward leg moved J2 0.153 rad, above that run's 0.15 rad abort limit; the script stopped and held.
- SO-ARM101 mock-versus-real, from the same start pose: on the mock the first z up leg moves the TCP up 8 mm with 0 limited frames; the real arm does not follow small steps (see Known issues).
- B601-DM, real arm, build `1.6.4~rc1.de05e659` (SDK script running on the reCamera at `127.0.0.1`): top-down grasp of a banana, detection score 0.93, dry-run reachable, `holding = True`, 58 s; the operator took the banana, then the arm opened the gripper, homed and parked (Idle, torque off, no fault). Attempt 1 (SDK on a PC over the reCamera USB link) failed, attempt 2 ended `TARGET_LOST` (see Known issues); attempt 3 succeeded. `grasp_backends` reported `top_down` and `adaptive` available.
- SO-ARM101 joint-step tracking, real arm (`so-steps-20261203T024349Z`, +-0.03 rad steps through the jog at the folded rest and at the inspect pose): steady-state error up to 0.046 rad (J3 at the inspect pose, -0.03 rad step); see Known issues.

- B601-DM, real arm, `1.6.4~rc2.10ad9a93` (A9, office unit):
  - WASM 8 legs pass; the same 8 legs with the existing jog were run for comparison. WASM stop distance is at most 1.1 x the existing jog's on 8 of 8 legs, about half of it on x forward (3.0 mm against 5.7 mm).
  - Keep-out: a +X hold stopped at TCP x 258.2 mm (box face at 274.4 mm, the gripper geometry reaches it first), 0.4 mm of travel after the stop; the retreat moved 11.9 mm and the temporary box was restored.
  - Floor case not run: see Known issues. Joint-limit case not run on hardware: from the inspect pose every joint limit needs a large travel. The WASM client stops at the profile limit (client limit stop; armd does not refuse); this was verified on the mock only.
  - A J5 large-angle pre-move for the joint-limit case ended in `BUS_LOSS` (see Known issues).
- B601-DM, real arm, `1.6.4~rc1` and `1.6.4~rc2` (SDK on the reCamera): task planner `adaptive` (task `t164_adaptive`) grasped a banana 2 of 2 times (detection 0.56; dry-run reachable; `holding = True`, about 58 s; the second with `pose_preferences` `vertical_weight 0`, `approach_side lateral`). Both times the selected route was top-down: the gripper came straight down. The oblique route was not seen. An adaptive dry-run from the folded rest view (banana at 0.71) took 77 ms of the 2000 ms budget and was infeasible: the top route met `IK_BRANCH_FLIP` (J2 jump 0.104 rad), and the oblique candidates failed geometry gates (jaw axis tilt 104, opening 44, depth band 26, pad overlap 26 rejections). A grasp must start from an observation pose. A standing-box oblique attempt found no detection of the box (the loaded segmentation model returned only `chair` 0.27).
- SO-ARM101, real arm, `1.6.4~rc2` (A9, Pi): WASM 8 legs pass at 10 % (0 refusals while a key was held; z up 8.3 mm peak 38 mm/s; x forward 7.7 mm peak 44 mm/s; first echo 57-88 ms; cadence p50 18-22 ms; return deviation 0.034 rad, above the 0.03 rad script limit, logged). Keep-out: refused `WORKSPACE_VIOLATION` at TCP x 261.8 mm with 0 mm of travel after, then the retreat failed (-X refused `WORKSPACE_VIOLATION`, "previous depth 0.000, new depth 0.5 mm", then `STOPPED`, 0 mm); the box was restored. See Known issues.
- Phones: the operator used the cockpit on Android and iPhone devices with the SO-ARM101 on rc3 and rc4. No metrics were measured on real phones. A8 on emulated mobile (Chromium on the Pi with CPU throttling) is not valid: the host was too slow (frame gaps above 200 ms ended the gesture with `JOG_ENDED`), so no numbers are claimed. The operator's observations on the SO-ARM101: lift, lower and rotation smooth; forward/back and left/right not smooth; on the B601-DM the WASM jog was less smooth than the existing jog at 60 % speed.
- Not measured: SG2002 tick time of the 1.6.4 build against 1.6.3, jog frame ingress cost on the SG2002 with vision on.

## Not yet verified on hardware

- Cockpit WASM jog on the release build `v1.6.4`: the A9 runs above used `1.6.4~rc2`; the DM and SO phone runs used rc3 and rc4. The `81ff9809` speed-cap default, the operator-unlock load on a phone, and the lag-taper change on the B601-DM were not re-measured on hardware after the last change.
- WASM jog over a Wi-Fi hotspot or WAN link; metrics on real phones.
- Floor refusal (not run: contact risk), joint-limit stop on the real arm, SO-ARM101 keep-out retreat (failed, see Known issues).
- WASM jog on the second SO-ARM101 (non-12 V) unit; on RobStride; with the collision guard on while jogging.
- Grasp backends: the oblique route of the adaptive planner was never selected on hardware; only top-down routes ran (twice under the `adaptive` planner, once under `top_down`).
- The wrist stick on a touch device (Playwright mocks only).
- Carried over from 1.6.3: SAFE-HOLD Release at rest; start state `silent` with arm power off (see Known issues).

## Known issues

- SO-ARM101 small-step tracking: the servos do not follow small jog steps, at the folded rest and at the inspect pose. Measured on the SO-ARM101 with +-0.03 rad joint steps: steady-state error up to 0.046 rad (`so-steps-20261203T024349Z`; 0.024 to 0.046 rad on J3), and a joint moves only once the error exceeds about 0.02 to 0.03 rad. J3 at the inspect pose moved 0 % of a +0.03 rad step; J3 at rest moved 5 % of +0.03 and 24 % of -0.03; J2 at inspect moved 32 % of -0.03; J4 and J2 positive steps moved 92 to 96 %. At the folded rest J2 can move alone, so the TCP moves the opposite way to the command (z up moved the TCP down 5-7 mm with pitch +2.5 degrees; real-arm run above). armd's commanded end position and the WASM target are correct (commanded end z +4 mm) and the mock from the same pose moves +8 mm. The behaviour matches the servo dead band and low stiffness (profile `p_coef` 32, `i` 0), not the jog software. No gain change is in 1.6.4; the `so_arm101` profile is `calibrated: false`. Small SO-ARM101 jogs may not move J3 or J2, and the TCP may move off-axis. A gain and dead-band register experiment and a tracking-error flag are planned for 1.6.5.
- SO-ARM101 roll does not stream during a legacy `move_relative` chunk (armd refuses a servo frame while a trajectory runs). With `?cart=wasm` the roll goes through the WASM stream. Merging servo into `move_relative` is not planned.
- WASM jog needs a LAN-quality link. Over a slow link (2 s RTT through a tunnel) the lease watchdog parks the arm and the gesture ends. Use the cockpit on the same network as the arm.
- B601-DM: stop distance after release is as large as the whole displacement of a short hold (0.7-5.3 mm in the run above) because of the position-velocity lag of the Damiao motors. B601-DM z legs from the folded rest are limited by the workspace (0 to 1.8 mm in run 1); the 8-leg run started from the inspect pose.
- The WASM jog is an opt-in preview (`?cart=wasm`); the default is the existing jog. On the B601-DM the operator found it less smooth than the existing jog at 60 % speed. The probable cause is the lag taper (starts at 0.12 rad) against the B601-DM position-velocity lag (J1 time constant about 0.7 s); the existing B601-DM jog has no taper. Not confirmed with a B601-DM trace.
- SO-ARM101 WASM jog on a phone: lateral (left/right, forward/back) motion is still uneven. SO-ARM101 J1 stick-slips (measured 0.32 to 0.93 rad/s) and the commanded J1 velocity varied 0.37 to 0.74 rad/s with the lag taper (rc4, uncapped speed). The speed cap default is meant to reduce this; not re-measured.
- SO-ARM101 descent near the folded rest: the 5-DOF arm holds pitch and roll during a Cartesian jog, so when J2 reaches its limit a straight descent at constant pitch is infeasible and the WASM client stops the jog (client limit stop); J3 does not take over. Near the folded workspace J2 and J3 can swing 0.37 rad for almost no TCP motion.
- Floor: armd's jog floor is z 0 at the gripper corners, while the calibrated table on the B601-DM is at `table_z_m` 0.0098 m (9.8 mm above the base). A downward jog can push the gripper about 1 cm into the table before `WORKSPACE_VIOLATION` (mock refusal at TCP z about 18 mm). The refusal was not run on the real arm. Keep the jog away from the table.
- SO-ARM101 keep-out retreat: a retreat out of a keep-out box was refused on the real arm (see Verification). On the B601-DM the retreat worked (11.9 mm). Probable cause: the gap between commanded and measured positions from the servo dead band feeds the refusal baseline; not proven.
- B601-DM `BUS_LOSS` during a J5 large-angle pre-move (0.01 to 1.974 rad at `speed_scale` 0.2, from the inspect pose): all 7 motors went silent within 18 ms (last power estimate 0.97 A) and can0 went ERROR-PASSIVE. The operator reported that the arm sagged slightly and attributed it to a loose cable (power or CAN). After power was restored armd started `disarmed_confirmed` with the `TIMEOUT` registers restored and no fault; no damage was reported.
- The collision guard stays default-off with uncalibrated thresholds (unchanged from 1.6.3).
- B601-DM grasp driven from a PC over the reCamera USB link: on 2026-12-03 the reCamera USB gadget re-enumerated during the descent (reCamera `dwc2` new device, then `cdc_ncm usb0` on the PC), the link dropped, armd's WebSocket writer hit `WRITE_TIMEOUT` and closed with code 1013, heartbeats stopped, and the lease watchdog parked the arm (no fault, object not grasped). Drive grasps from the device (SDK on `127.0.0.1`), not over the USB link. armd now logs the writer fatal reason before the 1013 close (`10ad9a93`).
- A grasp that ended `TARGET_LOST` ("No frame captured after the motion settled within 1.0 s") was seen once on the real B601-DM with no USB reset; a retry succeeded. The 1.0 s window against the vision frame rate has not been checked.
- armd `1.6.3~rc8` started with arm power off entered SAFE-HOLD (`start_state` contradictory, `bus_loss` latched) instead of the documented `silent`. SAFE-HOLD Release was refused with 503 `bus_loss`; the exit was the documented second shutdown signal. To be re-checked on 1.6.3 and 1.6.4 final.
- A grasp task saved with `planner` cannot be read by 1.6.3 (see Upgrade notes).
- Oblique grasp approach modes (beyond the `adaptive` planner) and a learned-model backend are not in this release (see "Not in this release").

## Attended acceptance

Run on 2026-12-03 with the operator at the arm, on release candidates rc1 to rc4 (not on `v1.6.4`).

| Check | Arm | Result |
|---|---|---|
| Top-down grasp (SDK on the device) | B601-DM | pass (banana, `holding = True`, 58 s) |
| Adaptive planner grasp | B601-DM | 2/2 grasps succeeded; both used the top-down route; oblique route not verified |
| A9: WASM 8 legs | B601-DM, SO-ARM101 | pass at 10 % |
| A9: stop distance against the existing jog | B601-DM | WASM at most 1.1 x existing on 8/8 legs |
| A9: keep-out refusal and retreat | B601-DM | pass (retreat 11.9 mm) |
| A9: keep-out refusal and retreat | SO-ARM101 | refusal pass, retreat failed |
| A9: floor refusal | B601-DM | not run (see Known issues) |
| A9: joint-limit stop | B601-DM | not run on hardware (mock only) |
| A9: ripple | B601-DM, SO-ARM101 | not run |
| A8: cockpit on phones | SO-ARM101 | used on Android and iPhone by the operator; no metrics measured |
| Full WASM jog re-run on `v1.6.4` | B601-DM, SO-ARM101 | not run |

## Not in this release

Moved to 1.6.5:

- Deletion of the legacy control code.
- Collision guard redesign phase 1 device acceptance (needs an instrumented fixture).
- Park-pending redesign (Feetech Park that ends `Unconfirmed` can be reported as done; client torque-off in that state ends `FEEDBACK_UNCONFIRMED`).
- `simplify-s1` merge.
- SG2002 RT stack high-water measurement.
- Oblique grasp route verification on hardware, multi-view grasp search across scan poses when the inspect view misses the object, logging of the adaptive route choice, and the `TARGET_LOST` 1.0 s frame window against the vision frame rate.
- Jog at joint limits (position priority over orientation against stop and explain), per-arm rework of the lag taper (thresholds per arm or from echo latency), floor from the calibrated `table_z_m`, and the SO-ARM101 keep-out retreat with servo lag (reseed after a refused jog from the measured hold, or a baseline from the deeper of measured and commanded).
- Feetech staged-candidate commit and any change to the SO-ARM101 stepper beyond the self-describing `jog_echo`.
- Learned-model grasp backend (contract defined, not implemented).
- SO-ARM101 servo gain and dead-band experiment, tracking-error flag.
- Items the 1.6.3 notes listed as planned for 1.6.4: D-RECOVER (STRICT soundness, ESCAPE), D-SWEEP, T1b (CAN TX scheduler and exempt-class enforcement), D-EVID, the cockpit error-message rewrite, the shared recovery-banner module, and the keep-out escape refused while the arm lags its command.

## Upgrade notes

- Wire changes are additive: observation fields `stop_generation`, `jog_gen`, `jog_cause`, optional `jog_echo`; servo reply codes `JOG_ENDED`, `INVALID_JOG`, `jog_required` and the `jog` reply tag; `wasm_jog` in the kinematics model response; capability `grasp_backends` (capabilities version 12); `GraspTask.planner`; `needs_model_switch` in grasp dry-run replies; `invalid_tasks` in `GET /api/v1/grasp/setup` (new in 1.6.4). Clients that ignore unknown fields are unaffected. 
- Behaviour changes: a confirmed torque-off ends a jog gesture (`TORQUE_OFF`); a grasp request that gives `strategy` and a task whose `planner` differs is `INVALID_COMMAND`; a task whose requirements cannot be served is `TASK_UNSUPPORTED`.
- The WASM jog is an opt-in preview, enabled per page load with `?cart=wasm`; no setting changes the default. New optional profile key `jog_speed_scale_max`; Feetech profiles that omit it get 0.3. A user profile on the device (for example `/userdata/rebot-teleop/profile/so_arm101.json`) needs no edit.
- Downgrading to 1.6.3 with a stored grasp task that has `planner`: 1.6.3 refuses the file (`deny_unknown_fields`); remove `planner` from the task first.
- SDK: the `rebot-companion` branch `feat/sdk-grasp-evidence` (fast-forwarded into main with this release) adds planner documentation, evidence forwarding and WebSocket close codes 1012 to 1014. A task-free `strategy` grasp works against armd 1.6.3. 
