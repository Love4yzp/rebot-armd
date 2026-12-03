# rebot-armd 1.6.3 release notes

[中文](release_notes_1.6.3.zh-CN.md)

`rebot-armd` for the Seeed reCamera (SG2002). Follows 1.6.2.

1.6.3 is the `v1.6.3` tag. Unless a line says "measured on the real arm" or "measured on the SO-ARM101", results below are host or simulation results. Hardware checks that are not done are listed under "Not yet verified on hardware".

Marker used below: **[pending qualification]** means the code is in the release but the hardware check has not been done.

## Assets

| File | What it is |
|---|---|
| `rebot-teleop_1.6.3_riscv64.deb` | The reCamera package (`armd`, `rebot-vision`, vision models). Install with `opkg install` or from the reCamera console. |
| `armd-1.6.3-riscv64-musl` | The `armd` binary alone. |
| `rebot-vision-1.6.3-riscv64` | The vision binary alone. |
| `SHA256SUMS` | Checksums of the files above. |

## What's New

### Control owner: executor only

- The legacy control owner is no longer selectable. Every admitted follower runs on the RT executor: `rebot-dm`, `rebot-rs`, `sim` and `mock` with up to eight axes. Legacy code is deleted in 1.6.4.
- `--owner` accepts `auto` or `executor`. `--owner legacy` and `ARMD_RT_OWNER=legacy` are refused before armd opens a transport, with a message that names the fix.
- A saved `arm.armd_owner = legacy` runs the executor. armd logs the original file and key, leaves the saved file unchanged, and the cockpit shows this notice: "Saved owner setting `legacy` is deprecated and is ignored: the arm runs on the real-time executor. Change it to `executor` in the console settings."
- `K92rebot-teleop` no longer adds `--owner`; it passes the saved config path in `ARMD_APP_CONFIG`.
- `GET /api/v1/owner/status` reports the owner, alias, start state and SAFE-HOLD status. Observation and diagnostics carry the effective owner and its reason.
- Followers refused before open in this release: FashionStar and Star ARM102 (support pending, see "Supported arms") and SO-ARM100 (not qualified; `--feetech-qualification` admits it for testing).
- 1.6.0 and 1.6.1 documented a fallback to legacy for unqualified followers and for failed executor startup. That fallback no longer exists. Cockpit and docs text that referred to it was rewritten to state the cause, the current state and the applicable exit.

### Startup states and SAFE-HOLD

At startup armd surveys every axis on the writer thread before it restores `TIMEOUT` and before it reports Ready. The survey classifies the arm:

| Start state | Condition | Result |
|---|---|---|
| Disarmed | every axis attributably off, no fault | `TIMEOUT` restore, then Ready |
| Silent (`start_state = silent`) | no axis answers | armd stays in the commissioning phase, repeats the survey once per second, and refuses motion and enable with `ARM_SILENT`. When axes answer, startup continues on the same thread. A partial answer directly after an all-silent survey is not classified; the next survey one second later decides |
| Faulted | no axis on, at least one named motor fault, the other axes answer | Ready with a motor-fault gate: enable is refused with the joint and fault name; the operator clears the fault. armd never clears it |
| Uncertain | all answers unknown, no contradiction | allowed only for RobStride (see "Supported arms"); enable stays operator-gated and the notice is shown |
| Energized or contradictory | any axis on, a partial answer after the settle rule, or a failed proof | SAFE-HOLD with reason `StartupEnergized` |

- A torqued MIT axis at start now enters SAFE-HOLD (the 1.6.2 behaviour was pinned by `tests/test_mit_startup.rs`; that pin was flipped).
- In SAFE-HOLD one writer holds the axes it can prove are torqued. Motion and re-enable are fenced. An axis whose live evidence leaves "on" is dropped and stays unheld; it is published as unheld.
- Exits in 1.6.3: **Release at verified rest** (operator PIN; fresh evidence from every axis; motors off; armd exits after the motor connection closes; API `POST /api/v1/safety/safe_hold_release`, operator only); stop armd (motors turn off in any pose, so support the arm first); power cut. In a detached SAFE-HOLD the first shutdown signal keeps holding and a deliberate second signal requests torque-off and exit. If the writer does not respond or holding cannot be confirmed, support the arm and cut arm power; power cut is also the exit when the arm has no physical E-stop.
- Stop is accepted in SAFE-HOLD without a lease from any authenticated client, because it can only reduce motion. An E-stop gets a per-request acknowledgement after the hold tick applied it; if that times out the reply is `ESTOP_UNCONFIRMED` and the latch stays.
- Observations in SAFE-HOLD are always published with the actual sample age and validity flags; stale data is labelled stale and not replaced by a 503.
- A hang monitor (50 ms) runs on the writer. On a hang armd sets `writer_hung` and `hold_unconfirmed`, latches an E-stop and fences the writer; it does not start a second writer. The thresholds are not yet measured on the SG2002 [pending qualification].
- The writer thread is spawned before the transport is opened. A startup that fails after armd acquired a driver and cannot confirm disarm keeps custody in SAFE-HOLD. `--test-fail-executor-startup` (attended tests, `--follower rebot-dm` only) injects a spawn failure before any device lock or open.
- Park-and-release from SAFE-HOLD is not part of 1.6.3.

### Supported arms

| Arm | State in 1.6.3 |
|---|---|
| B601-DM (Damiao) | Executor. Real-arm qualification of 1.6.2 passed on 2026-11-30 (see the 1.6.2 notes). 1.6.3 ran on the real arm on 2026-12-01 and 2026-12-02: enable and jog, motors-unpowered startup, gripper calibration, grasp, collision and `TIMEOUT` checks (see "Verification" and "B601-DM fixes found on the real arm, 2026-12-02"). |
| SO-ARM101 (Feetech STS3215) | Executor with 25 Hz position output and servo setting checks at startup and before every Enable; started on the executor without a flag (`owner_reason = auto_qualified`). Qualified on one 12 V unit: S2, S3 and S4 passed on rc12 (see "Verification"). Details below. |
| B601-RS (RobStride) | Admitted on the executor as `doc_based_unqualified`. |
| FashionStar, Star ARM102 | Pending. Refused before the transport opens. The FashionStar adapter exists, but there is no production bounded serial transport yet. |
| `sim`, `mock` | Executor. The sim protocol is v2 with a non-blocking writer handoff and a sim RT adapter. |

#### SO-ARM101 (Feetech STS3215)


- Output rate is **25 Hz**. The executor and the `so_arm101` profile stay at 50 Hz; the Feetech adapter serves every second scheduled release, which gives a 40 ms wire opportunity. `control_hz` in `describe` stays 50. Observations and cockpit telemetry keep their existing cadence and repeat positions between valid replies. Recorded teach and policy data keep nominal 50 Hz metadata and can repeat samples, so they do not contain 50 independent bus readings per second.
- Each ordinary position goal is preceded by a torque check for that joint in the same release (check-before-goal). The ordinary wire order is a six-ID `SYNC_READ 0x28/1` (torque), a six-ID `SYNC_READ 0x38/2` (position and status), then one `SYNC_WRITE` of goals.
- A latch is kept per axis. An attributable torque-off report or a blocking motor status stops position output to that joint until an explicit Enable from the cockpit or the leased WebSocket `torque` command. The gripper's overload flag (`0x20`) alone does not latch; combined with other adverse bits it does. Missing or unusable torque replies pause output for the affected joints; after 220 ms without usable evidence the active motion ends and needs a new request.
- Recovery Enable requires: no axis holding and whole-arm torque-off confirmed, fresh verified rest evidence, and no blocking live motor status. It then runs one whole-arm measured-position preseed and a verify step. Latches clear only after two distinct fresh torque-on samples per axis. Clear fault, good readbacks, cancel, expiry and reconnect do not clear a latch. Refusals are `409 FEETECH_POSITION_INHIBITED` with `refusal_kind` `disarm_and_rest_required`, `rest_required` or `blocking_live_status`.
- A silent axis is isolated from the polling set after two consecutive clean misses while another axis responds. Isolation runs under the existing `BUS_LOSS` latch. Re-admitting the axis to the polling set does not clear `BUS_LOSS`; the operator checks cable and power and clears the fault.
- A position goal is an implicit enable on the STS3215. Measured on the SO-ARM101: a `GOAL_POSITION` write equal to the present position, sent while `TORQUE_ENABLE = 0`, turned torque on for all six servos with no motion. For this reason armd sends no position frame to an axis that is meant to be disarmed.
- Vision-on UART constraint (measured on the SO-ARM101 reCamera): the sc16is7xx UART has a 64-byte hardware receive FIFO and the kernel logs `ttySC0: Possible RX FIFO overrun: 64` when the host drains late under vision load. A six-ID length-24 read (194 bytes echo plus reply) returned 43 invalid exchanges in 500 and a length-8 read 14 in 500; length-1 and length-2 reads returned none. armd therefore keeps each exchange's echo plus reply at or below 56 bytes by default and 62 bytes absolute, refuses larger forms before transmit, and requires the previous goal echo to be fully consumed before an exchange that expects a reply. Raising the UART thread priority did not help: the kernel capped the request at FIFO 80 and the vision threads at FIFO 90/95 still preempted.
- Bench results without vision (measured on the SO-ARM101, torque off, read-only): 17,855 exchanges in 30 minutes with 0 invalid or missing; PING first-RX maximum 1.368 ms, READ 1.432 ms.
- Residual risk, as accepted for this release (quoted from `docs/feetech_position_authority.md`): "Each ordinary position goal requires a fresh torque-on check for that joint (check-before-goal). The 25 Hz schedule allocates up to **17.5 ms** (normally up to **~18 ms**) from the start of the check to servo acceptance, subject to the qualified write and wire timing bounds. Under vision load, host write preemption tails extend the measured worst check-to-acceptance window to **~28 ms** (always shorter than one **40 ms** control period). A silent torque drop during that window may be re-energized by that goal; if the servo retains no indication, the drop can go undetected and can repeat. An attributable torque-off report or blocking motor status latches the joint until explicit Enable from the UI recovery action. The gripper's overload flag (`0x20`) alone does not inhibit it; combined adverse bits still latch. If a matching late reply replaces a lost current reply, the check can read stale torque-on data; RT admission depends on bounding delivery of late replies."
- Goal writes that return after the release closure deadline are counted as overruns with unknown acceptance and published in `observation.rt_admission_metrics` (`overrun_count`, `admission_limit`, `max_observed_us`; `admission_limit` is `null` while unqualified).
- **Servo setting checks.** At startup and inside every Enable attempt armd reads each servo's mode, angle limits, homing offset, protection current and overload torque, and its present position, with fresh reads (exchanges of at most 62 bytes, 26 ms line quiet). It refuses Enable without sending a goal or torque frame when:
  - a setting differs from the profile (`feetech.joints[]`): the refusal names the servo, the setting, the expected and the observed value;
  - a servo's angle limits are not a valid range (minimum above maximum, maximum above 4095): the refusal gives the bound;
  - a joint is outside its servo angle limits (`FEETECH_POSITION_OUTSIDE_LIMITS`, with joint, raw position, min and max). Measured on the SO-ARM101: limits that excluded the rest pose made the servo clamp the goal into range, so J2 and J6 moved on Enable.

  All refusals are recoverable (the arm stays Idle) and the cockpit shows the joints and the fix in EN and ZH. When every servo reports torque off but the measured speed of any servo exceeds 0.05 rad/s, the start is classified as contradictory and armd enters SAFE-HOLD.
- Profile: the `so_arm101` and `so_arm100` gripper overload torque is 25 (the value LeRobot writes; was 40).
- Kit: `kits/recamera-soarm101/` documents the reCamera + SO-ARM101 hardware, servo limit calibration and packaging (EN/ZH).
- New observation fields: `observation.position_inhibits`, `observation.isolated_axes`, `observation.rt_admission_metrics`, and `safe_hold.inhibited_axis_mask`, `isolated_axis_mask`, `holding_unconfirmed`. All are omitted when empty. Wire shapes are in `docs/feetech_position_authority.md`.

#### B601-RS (RobStride)

- The RobStride adapter is written from the vendor protocol documentation and has not been tested on hardware. The protocol sources define no torque-state field with reply attribution, so torque evidence is always unknown for this adapter.
- Because of that, the adapter is admitted as `doc_based_unqualified`: a normal start is allowed when all evidence is unknown and nothing contradicts; enable stays an operator action; a requested torque-off at verified rest is sent and reported as unconfirmed; the rest gate, fault handling and shutdown rules are unchanged. The cockpit and the startup log show "not tested on hardware; torque state cannot be confirmed". The notice is shown in every start state.

#### FashionStar and Star ARM102

- Both are refused at startup with cause and fix in 1.6.3 and keep their 1.6.2 behaviour on 1.6.2. The FashionStar adapter and its output-first scheduler (one outstanding query on the bus, one slot per axis with pending output) are in the code base; production serial I/O is not.

### Motor-settings recovery from the cockpit (B601-DM)

Background: on 2026-11-30 a motor brownout reset the Damiao `TIMEOUT` register to 0 on J1–J6 and J7 `CTRL_MODE` to 2 while the reCamera stayed up. Enable then failed until armd was restarted.

- `MOTOR_TIMEOUT_UNSET` and J7 mode failures now open one recovery banner in the cockpit with a **Restore motor settings** action. The action needs the arm at folded rest with torque off, fresh feedback, the control lease and (when armd enforces it) the operator PIN. It writes the profile's `TIMEOUT` count (2000 on B601-DM, RAM only, never EEPROM) to J1–J6 through the existing `/api/v1/calibration/mit_timeout` WebSocket transaction. It verifies each joint by readback and does not enable, clear faults or change torque. After six verified readbacks the banner shows an explicit **Enable** step. A partial or uncertain write returns `502 MIT_TIMEOUT_FAILED` with the per-axis outcome.
- An arm that is not at rest gets an at-arm recovery drawer (place the arm at rest by hand when torque is confirmed off; otherwise support, power off, fold, power on).
- J7 `CTRL_MODE` is restored by the next explicit Enable, not by Restore. A J7 that was verified and then drifts to mode 2 makes Enable fail with `409 ENABLE_FAILED` carrying `details.ctrl_mode_readback_mismatch {joint: 7, expected: 4, observed: 2}`; after Clear fault the next Enable restores mode 4. A cold start with J7 in mode 2 is normal and does not latch a fault.
- Wire additions (all optional): `ArmObservation.motor_settings` (state, restore gate, torque and rest evidence, up to seven rows `joint, register, expected, observed, status, sampled_at_ms`; omitted on older servers); `restore_watermark {retired_uptime_ms, epoch_id, driver_generation}` on commissioning replies; `details.recovery_action: "restore_motor_settings"` and a compatibility `repair` string on every `MOTOR_TIMEOUT_UNSET`; `details.ctrl_mode_readback_mismatch` on `ENABLE_FAILED`. The English workflow text was removed from the `MOTOR_TIMEOUT_UNSET` message.
- Scope: Damiao profiles with six homogeneous positive `expected_timeout_counts` and a Damiao J7 position-force gripper. J7 `TIMEOUT` and J1–J6 `CTRL_MODE` are outside the scan and the restore.
- The idle scan that detects a register reset without an Enable attempt is not enabled in this release (see Known issues). The banner opens from an Enable refusal.
- Real-arm check of Restore after a reproduced `TIMEOUT = 0`: not done [pending qualification].

### Startup, enable and calibration fixes found on the real arm (B601-DM)

Added 2026-12-01.

- **Startup on the reCamera.** A release-build compiler issue (the LLVM RISC-V machine outliner) made 1.6.3 candidates crash at start on the B601-DM. The outliner is now disabled for the reCamera target; the binary is 0.1 MB smaller. armd also starts now on kernels without network namespaces (the reCamera image).
- **Motors powered after armd.** Enable re-checks the motor ranges and `TIMEOUT` before it sends anything. If motors do not answer, it refuses with `MOTOR_NO_REPLY`, names the joints and says "check motor power, then press Enable again". The arm stays Idle and no fault latches. Before, this case latched a non-recoverable `ENABLE_FAILED` that Clear fault could not clear.
- **Startup `TIMEOUT` restore.** The per-round status window is 20 ms (was 8 ms). On the real arm the restore stopped after two joints with 8 ms. Errors now name the motors whose status was missing.
- **Gripper empty-stroke calibration.** Stroke speed is judged on jaw progress over windows of at least 400 ms. On the B601-DM the per-sample check reported `CALIBRATION_OBSTRUCTED` on a free jaw (stick-slip). Measured after the fix: 14/14 strokes in 177 s, baseline learned.
- **Verify and restore at idle.** The cockpit offers **Verify and restore** when the arm is idle with torque off and current telemetry. Before, the button needed a restore gate that idle feedback (one joint polled per tick) never reached. armd gathers rest evidence before it writes; stop, busy, torque on, off rest and stale telemetry still block the action, and a failed verification shows armd's refusal (EN/ZH).
- **Mismatches survive an E-stop reset.** A measured `TIMEOUT` mismatch stays in `motor_settings` until a newer readback of that joint replaces it; an E-stop reset no longer clears the rows.
- **Repeated torque-off.** Disable on an arm whose torque is already off (torque intent Off, causal disarm evidence, no Enable since) is acknowledged with no frames sent. Measured on the real arm before the fix: refused with `ARM_NOT_AT_RESTING_POSE` at the rest pose, because idle feedback is 100–180 ms old. A real torque-off still goes through the rest gate.
- **Clear fault for carried-over motor errors.** At idle, a motor error carried over from before armd started is cleared with Clear fault when the arm is disarmed at rest and every joint's status is no older than 250 ms. Before, the check required 100 ms; the idle refresh polls one joint per 20 ms tick, so on the real arm all joints were never that fresh together (0 of 600 samples) and Clear fault was refused. The refusal names a joint whose status is too old.
- **Lease loss at rest.** When the lease is lost while the arm holds at the verified rest pose, torque turns off (measured on the real arm: off within 2 s). A park that started before the lease loss finishes closing the gripper and parking.
- **Cockpit fixes from the real-arm session:** gripper stream, preset end and calibration-wizard settle are judged on position over a window, not on one velocity sample; hand-eye capture requires current joint feedback; the fault banner shows one sentence for the user with armd's raw text under "Technical details"; gripper panel actions follow the same gate as other motion controls; expert-mode labels and the phone header fit without clipping; a Restore that fails after readback rows stays unconfirmed.
- **CAN TX stall advisory.** When armd suspects a stalled CAN transmitter (`observation.can.suspected_tx_stall`, `hardware.can_diagnostics` in `describe`), the cockpit shows the cause and the recovery steps (EN/ZH).

### SO-ARM101 and Feetech fixes found on the real arm (2026-12-02)

Found on two SO-ARM101 units (reCamera, vision on) while qualifying 1.6.3 candidates rc2 to rc12.

- **Enable with vision on.** On rc2 with vision on, Enable was refused 3 of 3 times with "readback unverified" on a random joint: the reply window was 3 ms and the first reply byte arrived up to 13.6 ms after the request. Enable now keeps its reads open for delayed replies. Measured on the SO-ARM101 (12 V unit, vision on) on rc3: Enable succeeded on the first try.
- **Goal readback guard and motion monitor.** Enable now proves the goals and the present position by readback and watches the first 500 ms after Enable for uncommanded motion. A goal that reads back different, or uncommanded motion in that window, triggers a protective torque-off (accepted as the third explicit torque-off exception, user decision 2026-12-02). Background: on 2026-12-02 (rc2, vision off, unit 1) J4 was driven from command 0.101 rad to measured -1.971 rad within 1 s of Enable (Overload `0x20`, FollowingError). **The root cause is not found.** Read-only diagnosis found no joint swap in the source, and the incident did not reproduce on the 12 V unit (goals read back equal to the present position). The guard limits the effect; it is not verified that it catches the original event.
- **Torque-off that stays pending.** In Fault (BusLoss) a WebSocket `torque(false)` was acknowledged with `is_torqued = false` while all six servos still had torque on, because the Feetech lane returned `Done(Unconfirmed)` and the supervisor treated it as success. Now the disable stays pending and is retried every 200 ms, also through BusLoss, until every axis is confirmed off. Broker and legacy WebSocket torque-off end with `FEEDBACK_UNCONFIRMED` instead of success. Park completion and other drivers are unchanged (see "Known issues").
- **Write closure budget.** The closure budget for echoed scheduled writes (torque-off probe) is 6 (was 3). A rest-qualified scheduled shutdown now sends the protective disable.
- **Temperature plausibility.** One checksum-valid 150 °C byte tripped `ThermalTrip` on J3 at a real 33 °C and, because the disable was then not confirmed, the arm held torque in Fault for about 45 minutes (SO-ARM101 S4 soak, rc4). Each axis now rejects values outside 0..100 °C and jumps above 10 °C within 1 s, and publishes the minimum of the last three accepted samples within 1 s. Without an accepted sample for 5 s the temperature is NaN, which latches `INVALID_TELEMETRY` while torqued.
- **Persistent protective disable.** A protective disable that is not proven after the 8 x 25 ms burst latches `DisableUnconfirmed` and retries every 200 ms, independent of lease, later temperature samples and BusLoss, until the driver confirms every axis off. Requested (non-protective) disables keep their bounded retry.
- **Startup resurvey.** A torque-off start where one servo gave no valid reply (UART byte loss with vision on) ended in SAFE-HOLD. The probe now surveys the remaining servos and runs the survey again (up to 3 times, 1 s apart) when every answering servo proves torque off. A reply that shows torque on still enters SAFE-HOLD at once; replies still missing after the resurveys stay contradictory. A drooping wrist after Park that reports a nonzero speed register is resurveyed the same way (motion counts only when the position also changed by more than 2 steps). A torque-off start away from the resting pose publishes `owner_status.startup_warning` and the start is unchanged.
- **Shutdown after park and re-enable.** After Park, a second Enable and a stop of armd, the rest-qualified shutdown stayed pending (rc11: rest gate pending, no disable write; 3 of 3 stops refused on rc10). A loaded STS3215 reads +-1 step around its hold goal, and a repeated hold goal was counted as motion unless the position equalled the goal exactly. A repeated hold goal that reads within 3 steps of the previous proven goal is now not motion. The rest gate still checks position tolerance and velocity on every read. A refused scheduled shutdown logs a decision record.
- **SO-ARM101 profile.** Resting pose is `[0, -1.94, 1.66, 0.12, 0, 0]` (was `[0, -1.65, 1.55, 0.5, 0, 0]`), J2 minimum -2.10 rad, J3 maximum 1.80 rad. Two LeRobot-homed units rest folded at J2 -1.905 and -1.971 rad and J3 1.671 and 1.646 rad, on the mechanical stops; under load J3 settles at 1.684 rad. The previous limits (J2 >= -1.745, J3 <= 1.69) excluded that pose: startup latched `SERVO_NO_BRAKE` and the first move from rest was refused with `SOFT_LIMIT_EXCEEDED`. The rest-side limits are now past the mechanical stops. The 12 V unit also needs a per-unit protection current (310 instead of the profile's 500).
- **Simple-mode jog.** `move_relative` accepts `jog: true` (capability `move_relative_jog`): the action ends when the straight path ends, without the settle phase of up to 2 s (`|cmd - meas| < 0.05 rad`). The SO-ARM101 cockpit jogs in chunks, and the settle phase stopped the arm after every chunk (J3 droop median 0.047 rad). `jog` is refused on `move_to`, with `path: "joint"` and with a same-side approach. The cockpit translate stick sends chunks of 0.35 s of stick travel (31.5 mm at 30 %) and the attitude stick holds the J4/J5 target locally. Host and mock-armd tests only; not measured on the SO-ARM101 [pending qualification].

### B601-DM fixes found on the real arm (2026-12-02)

- **Collision-guard rest exemption.** The folded B601-DM rests J3 on its support whatever the wrist does. With a 0.08 rad wrist tolerance, J4 at -0.141 rad ended the exemption and the supported J3 load (7.8-8.7 N.m) latched `COLLISION` on every Enable. J1 and J4-J6 now use 0.15 rad for the rest pose and 0.5 rad for the support exemption; the supported J2/J3 keep 0.08 rad. The guard stays default-off with uncalibrated thresholds. A redesign of the guard is planned for 1.6.4.
- **Damiao `TIMEOUT` restore.** The startup restore of `TIMEOUT` (a RAM register of a disabled motor) needs only fresh causal disarm evidence from every motor, torque off and the usual stop, E-stop and deadline gates. Before, the whole arm had to be inside the resting-pose envelope, and a wrist 0.105 rad off rest blocked the restore and every Enable until armd restarted. Enable also writes the profile value to disabled motors whose `TIMEOUT` reads back wrong, once per attempt, and continues only when all joints read back correctly; otherwise it refuses with `MOTOR_TIMEOUT_UNSET`. Measured on the real arm (rc7): `TIMEOUT` restored at startup without a restart.
- **Torque-off refusal text.** A refusal for a joint away from rest names the joint's deviation and its limit.

### Grasp fixes (B601-DM, 2026-12-02)

Found in tap-to-grasp runs on the real B601-DM with a banana. Host and simulation tests cover each change.

- **Triggered detection holds the camera.** A triggered grasp holds the camera (`rebot-vision` camera hold) during tracking, and waits up to 2500 ms for each triggered frame. Misses are counted by frames (`lost_frames`), with the time measured from the settle; before, the `lost_timeout_s` clock started at the call and a grasp ended in `TARGET_LOST` after 2 frames and 1.6 s (triggered frames take 0.6-1.5 s each on the device).
- **Tracking under another label.** At the camera-down pose the detector labelled the same banana "vase" (0.29-0.33) or nothing, and the grasp ended in `TARGET_LOST`. The tracker keeps preferring same-label matches; without one it accepts a detection of another label when its IoU with the predicted box is at least `match_iou`, or its centre is near the prediction with 0.5-2x the predicted area, or the box spans 0.9 of the image along an axis. A decoy of another label elsewhere stays `TARGET_LOST`. `ActionStatus.label_flip {count, label}` is added (absent without a flip).
- **Width from a clipped box.** At the ~0.15 m camera-down pose (VFOV about 25 degrees) the banana box ran past the image border and the grasp failed with `NO_WIDTH_EVIDENCE`. A view whose box touches the border now counts through its cross-section across the jaw axis (refused when the border cuts that cross-section; clipping at the ends of a long object passes). When no acquisition view projects, the pre-descend gate uses the box seen from the scan pose alone; a scan box touching the border is no evidence. `max_grasp_width`, jaw reserve and table-height gates are unchanged. `ActionStatus.width_source` is added (`full_view`, `cross_section`, `scan_view`).
- **J6 alignment on an end-clipped box.** A long box cut by the border only at its ends keeps the mask or depth angle for the J6 alignment (before: `skipped:border`).
- **Outward tilt at the reach limit.** A banana 0.40 m out needs J2 -123 degrees for a vertical top-down grasp (limit -120 degrees). When the top-down grasp is out of reach, the grasp falls back to an outward tool tilt of 10-20 degrees (`max_tool_tilt_deg` 20). Measured on the real arm (rc3b): the dry-run at 0.40 m is reachable with the tilt. A grasp with oblique approach modes is not in 1.6.3 (1.6.4).

### Hotspot (reCamera)

- The reCamera has one radio (wlan0 STA and wlan1 AP share phy#0). Measured on two units on 2026-12-02: wlan0 associated on 2.4 GHz channel 6 while the hotspot ran on 5 GHz channel 44, and the hotspot was not visible; on channel 6 it was visible at once. With `network.ap_band` 5g and `network.ap_channel` 0 or unset (the console defaults) the hotspot now starts on wlan0's band and channel while wlan0 is associated, else on 5 GHz channel 44 (fallback 2.4 GHz channel 6). A pinned band or channel is kept and a warning is logged when wlan0 is on another channel. While the hotspot runs, a guard checks wlan0 every 5 s and restarts only armd's own hostapd on the new channel (at most once per 30 s).
- The default SSID is `reCamera-Arm-Teleop-XXXX` (last 4 hex digits of the wlan1 MAC, else wlan0). Before, all units advertised the same SSID. An empty `network.ap_ssid` or the old default gives the new name; any other value is used unchanged. Measured: DM unit `reCamera-Arm-Teleop-3FE3`, SO-ARM101 unit `reCamera-Arm-Teleop-F8C7`, both on channel 6.

### Cockpit

- Incident ledger: the cockpit keeps one ledger of Enable and Restore refusals. Each refusal has one owner (the motor-settings banner, the Feetech latch banner, the fault line or a toast), assigned when the reply arrives. A duplicate, stale or replaced-socket terminal does not reopen an incident, and a newer J7 refusal retires an older Restore receipt.
- Feetech latch banner and recovery Enable, with an on-site recovery panel. Strings are in `docs/feetech_position_authority.md` (EN and ZH).
- Arm-adaptive UI: the cockpit builds one arm descriptor from `/api/v1/observation/schema` (joint names, gripper only when the profile declares one, Cartesian control family, model). A valid but unrecognised profile gets joint jogging only, with the note "Joint control only. This profile has no configured Cartesian controls." The SO-ARM101 gets five arm joints and a revolute jaw with base-frame XYZ steps through `move_relative`. B601-RS gets joint rows and "3D model unavailable for this profile." Models for B601-DM and SO-ARM101 are packaged in the `.deb`; a missing model removes the figure and shows a note. An optional profile `ui` block declares these choices. Presentation polish is 1.6.4.
- SAFE-HOLD banners and the Release control are in English and Chinese.

### API and WebSocket

Fixes for differences between the executor and the documented WebSocket API (present since the executor became the default owner in 1.6.0; listed as known issues in 1.6.2):

- Motion ACKs carry `control_mode`, `is_torqued`, `safety_state` and `status`, taken from published state.
- Park `expected_duration_s` includes the 0.8 s settle allowance.
- Linear and joint moves echo `action.tag`; pose moves report `action.approach` and `approach_signs`.
- Grasp dry-run validates the label before reporting `NOT_ARMED`.
- Sequence `expected_duration_s` includes the final 1 s and the run deadline follows it.
- `action.phase_ms` is reported.
- A frame without a generation that the executor cannot place gets a `lease_lost` reply; before, it got none.
- An unknown command or action returns `400 INVALID_COMMAND`; the executor had returned `503 EXECUTOR_ROUTING_PENDING`.
- The WebSocket replay corpus was re-recorded with the executor. It replays with zero diff apart from two approved differences.
- Stroke calibration, its REST routes (404 and 405 for unsupported methods) and the lease and background fence run on the executor.

### Other fixes

- **SO-ARM101 stop and restart.** Stopping armd on an idle, torque-off SO-ARM101 was refused in about half of the attempts ("Shutdown refused: hardware disable is not confirmed"; measured on the SO-ARM101: 1 of 2 stops refused, and the repeated stop then latched `DRIVER_WRITE_FAILED`). The shutdown check needs two torque-off reads per servo, the older under 100 ms old; the idle reads repeat every 160 ms, so the proof held for about 80 ms of each cycle. Shutdown admission and commit now wait for a valid proof (at most until 250 ms and 50 ms before the 600 ms shutdown deadline), with a stop latched during the wait and read-only bus traffic. The proof rules are unchanged. Measured on the SO-ARM101 after the fix: 10 of 10 stops confirmed, 6–7 s each including the service script.
- **`SERVO_NO_BRAKE` at a still joint outside its limits.** The message now reads "Joint '<name>' reads <q> rad, outside its profile limits [<min>, <max>] while the arm is still. Check the servo calibration (homing) or the profile limits, then restart armd." Before, it said "invalid or infeasible servo braking state" (measured on the SO-ARM101 at startup). Other cases keep the old text. The cockpit recovery text names the calibration and profile cause (EN/ZH).
- **Depth map while recognition runs.** With continuous segmentation on, `GET /api/depth` waited behind up to two recognition passes and timed out (measured on the real arm: 3 of 3 requests returned 504). A pending depth request now runs on the first eligible frame and continuous-only work waits; trigger pipelines (YOLO + depth for measure and grasp) are unchanged and in-flight inference is not interrupted. Measured on the real arm with recognition on: 6 of 6 depth maps in 1.4–2.1 s. The cockpit allows 7.5 s and on a timeout during recognition says so (EN/ZH).
- WebSocket motion that is planned and then finds the arm has drifted from the planned start (`StartDrifted`) is replanned from fresh feedback. Before, the executor returned `PLAN_STALE` without a retry. Host test with keep-out boxes under load: 0 of 16 runs returned `PLAN_STALE`; the base build returned it in 2 of 16.
- Reach and pair-reach bounds in the workspace certificate include the calibrated joint angular gain (`1 + scale`). Before, a loaded kinematic correction with nonzero `scale` could make the certificate underestimate displacement by that fraction of the cell sweep. The change covers reach coefficients only (`joint_reach`, `joint_reach_for_frame`, `pair_relative_reach`).
- A self-collision refusal at or near the start (the start is inside the modelled clearance) now says: "The arm starts inside the modelled clearance of <pair>; armd cannot plan a move out. Support the arm, cut power or move it away from the base by hand, then restart." It appears on HTTP, WebSocket and RT writer paths. Behaviour and codes are unchanged.
- A test of the Phase B grasp stop matrix changed its assertion: after a thermal fault there must be zero enabled TX; after a bus loss there must be zero motion and holds only at the last measured pose.
- Cockpit: a frame without `motor_settings` no longer resets the known driver generation (it had cleared an open refusal).
- Build: the `wasm32` library build failed because `MAX_DOF` sat behind a feature gate; it moved to the ungated `rt_core::ids`. `cargo check --target wasm32-unknown-unknown --lib --no-default-features` passes on `eaa84ff1`.

## Verification

Host and simulation results unless a line says "measured on the real arm" or "measured on the SO-ARM101".

- Full `cargo nextest` (`--features testing`) on `arch/1.6.3` at `42202e22` (version 1.6.3): 3591/3591; with the SO-ARM101 admission change (`06e6b96f`): 3592/3592; with the `SERVO_NO_BRAKE` message fix: 3592/3592. Clippy clean. Some timing-sensitive tests failed under heavy parallel load and passed in isolation; they are tracked as flaky and not closed (`m13` power diagnostics, `sim_rt_contract::stop_hold_stalls…`, `pf1` WebSocket replay, `diagnostics::tick_records_lock_wait…`).
- Cockpit JS tests and 9 Playwright suites passed at `42202e22`. `tests/test_cockpit_boot.js` failed (`LEDGER is not defined`, a stale test harness); fixed before the release (see the final gates below).
- Allocation and lock suites 167/168, WebSocket replay 8/8 zero diff (re-recorded corpus), clippy, riscv64 and wasm32 builds, feature-off build, source-size limits, Playwright suites (three modes, the motor-settings spec and the SO-ARM101 latch specs) passed at the merge points recorded on the task board.
- Python MuJoCo simulation suite on `arch/1.6.3`: 43/43.
- SO-ARM101 hardware, read-only and no motion (torque off, measured on the SO-ARM101): 600 s with vision off, 21,762 reads (torque, position, speed per servo), 0 missing; 600 s with vision on, 21,402 reads, 0 missing, no RX FIFO overrun. Servo speed read 0 on all six servos at rest in both runs (motion threshold 0.05 rad/s = 33 counts/s).
- SO-ARM101 startup on the 1.6.3 candidate without a flag (measured on the SO-ARM101): executor owner, `start_state = disarmed_confirmed`, torque off. With the packaged profile of that candidate the folded rest of the bench unit (J2 −1.916 rad) was outside the J2 limit (±1.745 rad) and startup latched `SERVO_NO_BRAKE`; the packaged profile was changed afterwards (see "SO-ARM101 and Feetech fixes").
- B601-DM, 1.6.3 candidates rc1 and rc2 (measured on the real arm): on-device smoke (restart with 0 errors in the log, `disarmed_confirmed`, `TIMEOUT` 2000 on J1–J6, cockpit Enable, E-stop, E-stop reset, park and torque off); rollback to the 1.6.1 release package and reinstall: both start Idle with torque off and no fault, configuration and operator PIN files unchanged.
- Real-arm qualification of the 1.6.3 candidate (B601-DM, office unit, measured on the real arm): S2 enable and jog PASS; S4 motors-unpowered startup PASS (the observation reports `ARM_SILENT` with a power hint); S6 PASS after the calibration fix above. RT release timing on the SG2002: idle p99 4.67-4.76 ms, jog max 12.95 ms, 0 skipped.
- SO-ARM101 on 1.6.3 candidate rc12 (`1.6.3~rc12.eaa84ff1`), 12 V unit, vision on, no `--feetech-qualification` flag (measured on the SO-ARM101):
  - S2 (enable at rest, 30 s hold, torque off at rest): pass, hold drift 0.0061 rad.
  - S3 (J1-J5 out-and-back, J6 open and close): J1-J6 pass.
  - S4 (soak, 70 min, vision on): 149 cycles (745 legs, targets relative to the fixed settled soak vector), no refusal, no fault, maximum temperature 37 °C, 6 tick overruns (cycles 54 and 88 on J3, cycles 127-129 on J5/J1/J5), maximum tick 13.7 ms; parked, Idle, torque off at rest. An earlier run on rc12 stopped at cycle 21 with a floor `WORKSPACE_VIOLATION` (gripper capsule -0.9 mm); the diagnosis found a test-script defect (leg targets were the fresh measurement plus a delta, so tracking error accumulated) and no armd defect on current evidence; the legs are now relative to the fixed soak vector. The `admission_limit` for goal-write overruns was not derived from this run [not verified].
  - Park, re-enable, stop of armd: 3 of 3 stopped within 5 s with all torque registers at 0.
  - rc10: 10 of 10 restarts ended Idle (the startup resurvey fired on runs 3-5).
  - Earlier on rc4 and rc5 (12 V unit, vision on): S2 and S3 passed; two S4 runs stopped early (rc4: `ThermalTrip` from the 150 °C sample above; rc5: J3 end error 0.055 rad above the 0.05 tolerance, then a floor refusal) and are fixed or explained above.
- Gates on `rc/1.6.3-rc3` for rc12 (build `eaa84ff1`, fixture fix `f78e35d6`):
  - `cargo nextest` (`--features testing`, 3679 tests): 3677 passed, 2 failed. One failure was the fixture `feetech_lost_torque_reply_is_resurveyed_and_starts_idle`, which still used the old resting pose (J4 0.5 rad) and raised the off-rest warning; fixed in `f78e35d6`, and the Feetech qualification suite then passed 51/51. The other was a stack overflow (SIGABRT) in `joint_tracking::tracking_active_lead_transitions_with_leases_and_faulty_driver`, which the board does not classify; it was not rerun for this draft [not verified]. The full suite was not rerun after `f78e35d6` [not verified].
  - Allocation and lock suites 255/255 (2 skipped); WebSocket replay 8/8; libtest `safety` 368/368 and `api` 97 passed, 1 ignored (default and `--test-threads=1`); clippy clean; riscv64 and wasm32 checks pass; source-size limits pass (board).
  - The feature-off test build (`cargo test --no-run` without features) fails (`E0599` in `test_enable_failed_ctrl_mode_detail`); it fails the same way on rc10 and on `arch/1.6.3` `7bb69c0f`, and is not a release gate.
- Final gates on the release commit `d647b219`: `cargo nextest` (`--features testing`) 3679/3679; allocation and lock suites 255/255; WebSocket replay 8/8; libtest `api` 97 passed, 1 ignored (default and `--test-threads=1`); libtest `safety` 368/368 with `--test-threads=1` (default threads: 1 failure, `m13_rt_executor_diagnostics_power_reads_live_state_hub`, a timing test that also fails about 1 in 20 runs before 1.6.3); clippy clean; riscv64 and wasm32 checks; source-size limits; 15 cockpit JS tests and self-tests; 10 Playwright suites.
- B601-DM, candidates rc3b to rc8 on the real arm, 2026-12-02: dry-run of the 0.40 m banana reachable with the tilt (rc3b); `TIMEOUT` restored at startup without a restart and the hotspot visible on the STA channel (rc7); real grasp attempts #1 (`COLLISION` false trip at J1 2.10 against the 2.00 N.m threshold during acquisition) and #2 (`TARGET_LOST`, "No detection frames arrived") and the rc7 cockpit grasp (`NO_WIDTH_EVIDENCE`) led to the fixes above. No grasp of the banana has completed on the real arm with these fixes [not verified].
- Not measured: SG2002 tick time of the 1.6.3 build against the 1.6.2 baseline (the freeze comparison for the shared RT contract), the hang-monitor thresholds, the Feetech 80 ms idle torque-poll timer (open review item).

## Not yet verified on hardware

- B601-DM: the `TIMEOUT` Restore after a reproduced reset, start states with arm power off (expected `start_state = silent` after 10 s), SAFE-HOLD Release at rest.
- SO-ARM101: the final build on the second (non-12 V) unit, the admission limit for goal-write overruns (`admission_limit` stays `null` while unqualified), the 30-minute latency run with vision on, the simple-mode jog on the arm, and a grasp or other contact task. S2 to S4 passed on rc12 on the 12 V unit only.
- RobStride on a real arm.

## Known issues

- SO-ARM101 J4 runaway: on 2026-12-02 (rc2, vision off, unit 1) J4 was driven from command 0.101 rad to measured -1.971 rad within 1 s of Enable. The root cause is unknown. It did not reproduce on the 12 V unit, and a standalone preseed on unit 1 held J4. The goal readback guard and the 500 ms motion monitor are mitigations; whether they catch the original event is not verified.
- Feetech Park that ends `Unconfirmed` (an axis never gave two torque-off reads) can be reported as done. This is unchanged from earlier releases; the fix is planned for 1.6.4. A client-requested torque-off in this state ends with `FEEDBACK_UNCONFIRMED` and the disable stays pending.
- Grasp: oblique approach modes are not in 1.6.3 (1.6.4). Parking while holding an object releases it at the resting pose.
- B601-DM: the collision guard stays default-off with uncalibrated thresholds. On 2026-12-02 two false trips occurred on the real arm (J1 slow friction ramp, J3 constant support load). Redesign is planned for 1.6.4.
- SO-ARM101 calibration: the packaged `so_arm101` profile assumes LeRobot homing (the homing pose reads 2048 counts). Its resting pose and the J2 and J3 limits now cover the folded rest of two LeRobot-homed units (see "SO-ARM101 and Feetech fixes"). A folded rest outside the profile joint limits latches `SERVO_NO_BRAKE` at startup; the message gives the joint, its reading and the limits. Servo angle limits that exclude the present position are refused at Enable. Home the servos and install a per-unit profile with the kit procedure (`kits/recamera-soarm101/calibration/`). SO-ARM100 is refused at startup (not qualified).
- Self-collision recovery from a pose that is already inside the modelled clearance is refused. In 1.6.3 the refusal explains the manual recovery. The planning fix (D-RECOVER-A, with the ESCAPE rule for Home, Park and jog-away moves) is in 1.6.4.
- The near-parallel segment distance fallback in the workspace certificate (present in 1.6.1 and 1.6.2) can return about 2.5e-7 m where the true distance is 0. This is far below the 52 mm and 84 mm capsule radii. It is not fixed in 1.6.3.
- A keep-out escape opposite to the last motion is refused while the arm lags its command (real arm: 2.4 mm). Planned for 1.6.4.
- Sweeping near a keep-out box on large workspaces can overrun the 20 ms period (see the 1.6.2 notes).
- Idle detection of a motor-register reset (`TIMEOUT` scan) is implemented but disabled by default pending SG2002 qualification. Recovery starts from an Enable refusal. There is no idle motor-settings scan: a `TIMEOUT` reset while armd runs shows on the next Enable.
- Tick-statistics snapshots can occasionally be marked lapped on the single-core SG2002. Control timing is unaffected; this concerns diagnostics only.
- If the common bus-loss order sends no hold frame while torque stays on, the Damiao 100 ms `TIMEOUT` watchdog can disable the motors away from rest. Found by code reading; not observed on hardware.
- FashionStar: Release at verified rest is refused (the hold cadence resets its rest window); production serial transport is not implemented.
- The cockpit still shows some error messages in their 1.6.2 wording. The full error-message rewrite is in 1.6.4.
- Shared recovery-banner module (motor settings and Feetech latch use separate code) is in 1.6.4.
- Planned for 1.6.4: D-RECOVER (STRICT soundness with finite-precision formalisation, ESCAPE), D-SWEEP, T1b (CAN TX scheduler and exempt-class enforcement), D-EVID, legacy code deletion.

## Upgrade notes

- Wire changes are additive: new optional observation fields (`motor_settings`, `position_inhibits`, `isolated_axes`, `rt_admission_metrics`, `safe_hold` masks), new optional `details` fields, new codes (`ARM_SILENT`, `FEETECH_POSITION_INHIBITED`, `ESTOP_UNCONFIRMED`, `FEEDBACK_UNCONFIRMED`), new optional `ActionStatus` fields (`label_flip`, `width_source`), the `move_relative` `jog` flag (capability `move_relative_jog`), and a new operator-only route `POST /api/v1/safety/safe_hold_release`. Clients that ignore unknown fields need no change.
- Behaviour changes: `legacy` owner settings run the executor; `--owner legacy` and `ARMD_RT_OWNER=legacy` fail at start; an arm that starts with torqued axes enters SAFE-HOLD and needs Release, a stop of armd, or a power cut; `MOTOR_TIMEOUT_UNSET` `message` no longer contains the English workflow text (use `details.repair` or `details.recovery_action`); executor ACK and duration fields now match the documented API (clients that adapted to the old values need to re-check).
- Profiles: `so_arm101.json` stays at 50 Hz; its resting pose, J2 minimum and J3 maximum changed (see "SO-ARM101 and Feetech fixes"). The 25 Hz Feetech output comes from serving every second release. The B601-DM rest tolerance is 0.15 rad on J1 and J4-J6.
- Hotspot: the default SSID is now `reCamera-Arm-Teleop-XXXX`, and without a pinned channel the hotspot follows wlan0's channel. Clients that stored the old SSID need to join the new one.
- Saved owner settings are not rewritten. Change `arm.armd_owner` to `executor` in the console settings to remove the notice.
- Scripts that depended on legacy-only behaviour no longer have a legacy owner to pin.
