# RobStride & FashionStar First Power-On Bring-Up Checklist

English | [中文](rs_fs_first_power_on.zh-CN.md)

Status: **`doc_based_unqualified`** for both RobStride (`rebot-rs` / reBot B601-RS) and FashionStar (`fashionstar`, `star-arm102` / Star ARM102). Neither adapter has been qualified on physical hardware.

This checklist consolidates every hardware-dependent item from the RobStride driver, FashionStar half-duplex serial transport, FashionStar adapter, and kit profile implementations into one ordered bring-up sequence. Execute Stages 0 through 5 in order without skipping. Do not claim hardware qualification or remove `doc_based_unqualified` until every requirement in [Stage 6](#stage-6--evidence-required-to-lift-doc_based_unqualified) is recorded.

For architecture and kit file inventories, see [`rs_fs_bringup.md`](rs_fs_bringup.md), [`kits/robstride/README.md`](../kits/robstride/README.md), and [`kits/fashionstar/README.md`](../kits/fashionstar/README.md).

---

## Stage 0 — Power-Off Checks & Offline Profile Validation

Perform all electrical checks with power **OFF**. Both shipped profiles set `hardware.physical_estop = false` and `resting_pose = null`; keep a physical arm power cut within immediate reach of the operator throughout every subsequent stage.

| # | Scope | Command / Cockpit Action | Expected Result | What to Record | Profile Field Filled |
|---|---|---|---|---|---|
| 0.1 | Both | Measure supply rail resistance (`V+` to `GND`) and verify PSU voltage/current rating against actuator labels and harness pinout (do not assume wire colors match B601-DM; FashionStar models span 7.4 V / 12 V / 24 V). | No short across `V+`/`GND`; verified polarity, common `GND` between host interface and PSU, inline fuse/breaker, and reachable physical power cut. | Actuator model labels, rated voltage/peak current, PSU model & current limit, harness pinout photo. | `hardware.physical_estop`, `hardware.notes[]`, `_measure_before_motion.power_and_termination` |
| 0.2 | RobStride | Measure resistance across `CAN_H` and `CAN_L` with power off; inspect controller board (e.g. reCamera B4 onboard 124 Ω) and far-end actuator termination. | ~60 Ω across `CAN_H`/`CAN_L` (120 Ω at both physical bus ends). | Measured resistance (Ω), termination resistor locations, CAN cable length. | `_measure_before_motion.power_and_termination` |
| 0.3 | FashionStar | Inspect servo hub and USB-serial adapter to confirm electrical standard (single-wire half-duplex TTL UART vs differential RS-485 `A`/`B`), termination/pull-up biasing, and Linux device permissions (`ls -l /dev/ttyUSB*`, `groups`, ensure `ModemManager` does not claim port). | Electrical standard matches servos; adapter visible and accessible by `armd` user with no competing process. | Adapter chipset (CH340/FT232/CP2102/SC16IS752), bus type (TTL vs RS-485), device path, RS-485 termination or TTL pull-up value. | `fashionstar.port`, `fashionstar.half_duplex.local_echo`, `_measure_before_motion.serial_port_and_baud`, `_measure_before_motion.power_and_termination` |
| 0.4 | Both | Validate profile JSON and URDF offline in mock mode:<br>`armd --follower mock --config profiles/rebot_b601_rs.json --port 19101`<br>`armd --follower mock --config profiles/star_arm102.json --port 19102`<br>Then `curl -s http://127.0.0.1:19101/api/v1/safety/describe`. | `armd` starts cleanly, validates schema/URDF, and `/api/v1/safety/describe` reports `physical_estop: false` and `doc_based_unqualified` notes. | Startup log confirming zero config validation errors. | Verifies `profiles/rebot_b601_rs.json` / `profiles/star_arm102.json` syntax before touching hardware |

---

## Stage 1 — Read-Only ID Scan (`motor_scan`, No Torque)

Run first on a **single actuator on the bench**, then after daisy-chaining all 6 actuators. Torque remains **OFF**; `motor_scan` refuses with `409 MOTOR_SCAN_ARMED` or `409 MOTION_BUSY` if torque or motion is active.

| # | Scope | Command / Cockpit Action | Expected Result | What to Record | Profile Field Filled |
|---|---|---|---|---|---|
| 1.1 | RobStride | Bring up SocketCAN and start capture:<br>`sudo ip link set can0 down 2>/dev/null \|\| true`<br>`sudo ip link set can0 up type can bitrate 1000000`<br>`ip -details -statistics link show can0`<br>`candump -ta can0 > /tmp/rs_scan.log` | `can0` state `ERROR-ACTIVE`; zero `BUS-OFF`, `ERROR-PASSIVE`, RX/TX errors. | Bitrate, `ip -details` counters, idle PSU current. | `_measure_before_motion.power_and_termination` |
| 1.2 | RobStride | Start `armd --follower rebot-rs --follower-port can0 --config profiles/rebot_b601_rs.json --port 19101`.<br>Run **Cockpit → Settings → Motor settings → Scan motor IDs** or:<br>`curl -s http://127.0.0.1:19101/api/v1/commissioning/motor_scan` | HTTP `200`, `vendor: "robstride"`, `scan_kind: "robstride_type0"`, `read_only: true`, `torque_enabled: false`, `doc_based_unqualified: true`. Each connected motor returns unique `uid` and `voltage_v` (if supported). `candump` contains only `TYPE_GET_DEVICE_ID (0)` and `TYPE_PARAM_READ (17, 0x701C)` — zero `TYPE_ENABLE (3)` or `TYPE_MOTION_CONTROL (1)`. | Per-joint `motor_id`, `host_id` (`0xFD` or configured), `uid`, model label (`rs-00`..`rs-06` or `custom`), reported `voltage_v` vs multimeter reading, Type-17 reply latency. | `robstride.host_id`, `robstride.joints[].motor_id`, `robstride.joints[].model`, `robstride.joints[].supports_voltage`, `robstride.joints[].voltage_param_index` |
| 1.3 | FashionStar | Start `armd --follower star-arm102 --follower-port /dev/ttyUSB0 --config profiles/star_arm102.json --port 19102` (with serial line tap/logger if available).<br>Run **Cockpit → Settings → Motor settings → Scan motor IDs** or:<br>`curl -s http://127.0.0.1:19102/api/v1/commissioning/motor_scan` | HTTP `200`, `vendor: "fashionstar"`, `scan_kind: "fashionstar_ping"`, `read_only: true`, `torque_enabled: false`, `doc_based_unqualified: true`. Each connected servo answers `CMD_PING (0x01)` (`responded: true`) with zero torque/angle/reset TX frames. If `telemetry.reason_code == "TELEMETRY_UNAVAILABLE"`, cockpit displays localized notice. | Actual baud rate (`115200` or verified value), per-joint unicast `servo_id` (`0..=253`, never `0xFE`), presence of local TX echo (`[0x12, 0x4C]`), Ping RTT, checksum/noise counters. | `fashionstar.port`, `fashionstar.baud_rate`, `fashionstar.joints[].servo_id`, `fashionstar.half_duplex.local_echo` |
| 1.4 | FashionStar | Query target servo firmware's read-only model/version command on the bench (if supported by vendor manual) and capture exact request/response bytes. | Deterministic read-only reply distinct from `CMD_SET_SERVO_ANGLE`/`CMD_SET_TORQUE`/`CMD_RESET`. | `cmd_id`, `request_payload` hex, `expected_response_content` hex per servo model. | `fashionstar.model_check` (`cmd_id`, `request_payload`, `expected_response_content`) |

---

## Stage 2 — Secured Single-Actuator Enable / Disable & Bus Capture

Clamp **one actuator** to a rigid bench fixture with an **uncoupled output shaft / horn** and a current-limited bench PSU. Capture every bus frame with timestamps throughout this stage.

| # | Scope | Command / Cockpit Action | Expected Result | What to Record | Profile Field Filled |
|---|---|---|---|---|---|
| 2.1 | RobStride | With `candump -ta can0` running, send `TYPE_ENABLE (3)` then `TYPE_STOP (4)` (and `TYPE_STOP` with `data[0] = 1` clear-fault) on the secured motor; test under both fault-free and faulted conditions. | Motor energizes on Type 3 and releases cleanly on Type 4 without unintended jump; `TYPE_STOP (data[0]=1)` clears latched faults while disabling torque. | Raw CAN capture showing whether Type-2 bits 23..22 (`mode_status`: `Reset` / `Calibration` / `Motor`) deterministically and causally track physical torque on/off, and whether Type-21 (`0x15`) faults clear cleanly. | Required evidence for lifting `doc_based_unqualified` (`TorqueOutcome` / `TorqueReg`); no profile field until verified |
| 2.2 | RobStride | Send small low-gain `TYPE_MOTION_CONTROL (1)` commands (`kp` small, `kd` small, `t_ff = 0`, `Δq = ±0.1 rad`); verify position, velocity, torque, and `mos_temperature` (`0.1 °C`) scaling against physical protractor/thermometer. | Shaft rotates smoothly by the commanded angle; decoded Type-2 position, velocity, torque, and temperature match physical measurements. | Verified `p_min/max`, `v_min/max`, `t_min/max`, `kp_min/max`, `kd_min/max`, safe `default_kp`/`default_kd`, and whether non-MIT modes (`0x7005`) are needed (keep `control_mode: "impedance"` otherwise). | `robstride.default_kp`, `robstride.default_kd`, `robstride.joints[].limits` (`p_min`, `p_max`, `v_min`, `v_max`, `kp_min`, `kp_max`, `kd_min`, `kd_max`, `t_min`, `t_max`) |
| 2.3 | RobStride | Inspect Type-2 (`fault_flags`, bits 21..16) and Type-21 (`0x15`, `fault_bits`/`warning_bits`) frames during induced benign fault (e.g. undervoltage on bench PSU) and test `PARAM_VBUS (0x701C)` polling cadence. | Fault bits decode cleanly with no unexpected `unknown_bit_<n>`; `0x701C` replies stay bounded without starving Type-2 feedback. | Observed Type-2 and Type-21 bitmask meanings on shipped firmware; `0x701C` error/latency measurements. | `robstride.joints[].supports_voltage`, `robstride.joints[].voltage_param_index` |
| 2.4 | FashionStar | On the real USB-UART / RS-485 adapter, capture timestamped TX/RX traces for `CMD_PING (0x01)`, `CMD_QUERY_SERVO_ANGLE (0x0A)`, `CMD_QUERY_RAW_MAGNETIC (0x0C)`, `CMD_QUERY_STATUS (0x1E)`, and `CMD_BATCH_QUERY_ANGLES (0x20)`. Inject a truncated request prefix and measure parser reset time. | Clean framing with zero collisions; parser recovers cleanly after truncated prefix without corrupting the next valid frame. | Measured `tx_fifo_allowance` (TX FIFO + RS-485 DE/RE turnaround), `rx_fifo_drain_allowance` (USB latency timer — check FTDI 16 ms vs 1–2 ms), worst-case `reply_wire_window`, `device_parser_reset_quiet`, `rx_to_tx_turnaround` (note: if `> 0`, check `rt_service_survey` `WouldBlock` handling), `local_echo`. | `fashionstar.half_duplex.{tx_fifo_allowance, rx_fifo_drain_allowance, reply_wire_window, device_parser_reset_quiet, rx_to_tx_turnaround, local_echo}` |
| 2.5 | FashionStar | Send `CMD_SET_TORQUE (0x1A)` (`1` on, `0` off) while capturing `CMD_QUERY_STATUS (0x1E)` before and after each transition; test benign voltage/stall conditions on bench PSU. | Horn locks on `1`, freewheels on `0`; `0x1E` returns valid `voltage_v` (mV), `temperature_c` (°C), `current_ma` (mA), and `status` byte. | Raw `0x1E` bytes before/after enable/disable and faults; confirm whether any `status` bit causally proves torque on/off; exact bitmasks for fault, overvoltage, undervoltage, overtemp, overcurrent, stall, and power-reset; brownout threshold. | `fashionstar.status_poll.status_bits.{fault_mask, overvoltage_mask, undervoltage_mask, overtemp_mask, overcurrent_mask, stall_mask, power_reset_mask, brownout_voltage_v}` |
| 2.6 | FashionStar | Send small `CMD_SET_SERVO_ANGLE (0x08)` moves (`±5°` = `±50` tenth-deg) with conservative `interval_ms` and `power_limit`; test `power = 0` vs nonzero `power` and check whether `0x08` / `0x1A` emit reply frames. Measure 6-servo bus load with `CMD_QUERY_STATUS (0x1E)` interleaved. | Horn moves by ±5° smoothly; `0x0A` angle readback matches physical angle; no bus overrun when polling status. | Whether `0x08`/`0x1A` emit ACKs (`expect_reply_on_set_commands`), meaning of `power = 0` vs `power = 1000`, safe per-axis `interval_ms` / `power_limit`, sustainable `poll_interval` and `telemetry_max_age`. | `fashionstar.half_duplex.expect_reply_on_set_commands`, `fashionstar.joints[].{interval_ms, power_limit}`, `control_mode[].limits.{interval_ms, power_limit}`, `fashionstar.status_poll.{poll_interval, telemetry_max_age}` |

---

## Stage 3 — Link Loss, Watchdog, Fault Injection & Power-Cycle

Still on the **secured single actuator** (bench fixture, uncoupled shaft).

| # | Scope | Command / Cockpit Action | Expected Result | What to Record | Profile Field Filled |
|---|---|---|---|---|---|
| 3.1 | RobStride | While enabled on bench, pause host CAN TX or disconnect `can0`; inspect motor behavior and read candidate CAN-timeout parameter via Type 17 (`TYPE_PARAM_READ`). | Documented whether motor freewheels, brakes, or holds indefinitely on link loss; `armd` detects stale feedback / bus loss and latches fault. | Onboard watchdog `param_index`, raw unit/scaling (`expected_raw`), expiry latency, post-expiry torque behavior, and whether `TYPE_SAVE_PARAMS (22)` is required across power cycles. Keep `restore_enabled: false` until verified. | `robstride.watchdog.{param_index, expected_raw, restore_enabled}` |
| 3.2 | RobStride | With torque OFF, record raw position, send `TYPE_SET_ZERO (6)` (test both without and with `TYPE_SAVE_PARAMS (22)`), power-cycle the motor, and re-read position. Also trigger a brownout/power-cycle while enabled and confirm `Motor -> Reset` detection. | Clear evidence of whether `TYPE_SET_ZERO` persists across power-off and whether `zero_sta`/`mechPos` verification succeeds reliably; `motor_id` persists across power-cycle. | Raw position before zero, after zero, after power-cycle (with/without type 22); `reset_detected_mask` observation on brownout. | Evidence to lift `HW_ZERO_UNVERIFIED` (code gate in `motor_zero_support()`) |
| 3.3 | FashionStar | While enabled on bench: (a) pause host serial TX / disconnect bus; (b) unplug USB-serial mid-transfer; (c) induce brownout/power-cycle and reconnect. | `armd` fails closed on `EIO`/`ENXIO`/short write (`DirtyPartialTx`) until destructive recovery completes; bus loss faults cleanly; reconnect resumes without stale/corrupt frame acceptance. | Servo behavior on serial silence (hold vs release vs timeout), recovery time after unplug/replug, `power_reset_mask` / `brownout_voltage_v` trigger on power-cycle, persistence of `servo_id`, `baud_rate`, and `zero_offset`. | `fashionstar.status_poll.status_bits.{power_reset_mask, brownout_voltage_v}`, `fashionstar.half_duplex.device_parser_reset_quiet` |

---

## Stage 4 — Assembled Arm: Torque-Off Measurements & Slow Small Moves

Proceed only after **all 6 actuators pass Stages 1–3** and the assembled arm is bolted to a rigid base with a clear workspace and reachable physical power cut.

| # | Scope | Command / Cockpit Action | Expected Result | What to Record | Profile Field Filled |
|---|---|---|---|---|---|
| 4.1 | Both | With torque **OFF** and read-only telemetry active (`GET /api/v1/commissioning/motor_scan` or live observation stream), hand-sweep each joint J1..J6 across its full mechanical travel. | Continuous, finite angle readings on all 6 axes with no dropouts or wrap surprises. | Mechanical hard stops (rad) per axis; conservative soft `min_position`/`max_position` (inset from hard stops); physical direction of positive motor rotation vs URDF `<axis>`. | `limits[].{min_position, max_position, max_velocity, max_acceleration}`, `planned_max_velocity`, `chain.joints[].sign` |
| 4.2 | Both | Place the arm in its documented mechanical zero pose with torque **OFF**; record raw motor readings per joint. Optionally configure `zero_reference` and run **Cockpit → Settings → Motor settings → Software zero calibration** (`POST /api/v1/calibration/motor_zero` with `method: "software"`). | At mechanical zero pose, calibrated joint readings are within tolerance of `0.0 rad`; software zero persists in `calibration.json`. | Raw motor angles at mechanical zero; magnetic encoder center steps (FashionStar `0..4095`); chosen `home_positions`. | `chain.joints[].offset_rad`, `home_positions`, `zero_reference`, `fashionstar.joints[].zero_offset` |
| 4.3 | Both | Measure end-effector envelope, base/pedestal clearances, table plane (`floor_z_m`), link lengths, joint origins/axes, link masses/COM, and folded rest pose (with torque OFF, verify arm rests stably with low support torque). | All geometric and inertial values measured from physical hardware (no placeholders). On B601-RS, reconcile `assets/ReBot_Arm_RS.urdf` masses vs `rs_arm.xml`. On Star ARM102, replace every `MEASURE BEFORE MOTION` field in `star_arm102.placeholder.urdf` and run `sha256sum`. | Measured URDF file + `sha256sum`, workspace box/floor/reach, `check_points_end_m`, `link_capsules`, `self_collision_pairs`, folded `resting_pose` angles & tolerances. | `urdf`, `urdf_sha256`, `kinematics`, `gravity_model`, `chain`, `workspace.*`, `link_capsules`, `self_collision_pairs`, `resting_pose` |
| 4.4 | Both | Re-validate the updated profile offline in mock mode:<br>`armd --follower mock --config <measured-profile.json> --port 19101`<br>Then start live `armd` with operator at the power cut and inspect `GET /api/v1/owner/status` and `GET /api/v1/safety/describe`. | Mock validation passes with zero errors; live `armd` reports `effective_owner: "executor"`, loaded `profile_id`, and `doc_based_unqualified` notice until qualified. | Output of `/api/v1/owner/status` and `/api/v1/safety/describe`. | Confirms updated profile loads cleanly on RT executor |
| 4.5 | Both | With operator hand on the physical power cut, enable torque and command slow, small single-axis moves (`<= 0.05 rad` for FashionStar, `<= 0.1 rad` for RobStride) one joint at a time from **Cockpit joint jog** (with conservative velocity/acceleration caps). | Each joint moves smoothly in the expected URDF sign direction, tracks commanded position within tolerance, and stays within thermal/voltage bounds. | Commanded vs measured angle per axis, tracking error, direction confirmation (`+1.0` / `-1.0`), bus voltage droop and motor temperatures under load. | Final verification of `limits[]`, `chain.joints[].sign`, `robstride.default_kp/kd`, `fashionstar.joints[].{interval_ms, power_limit}` |

---

## Stage 5 — Stop, E-Stop, Park & Release

Keep an operator positioned to physically support the arm whenever testing `Park`, `Release`, or `armd` shutdown until torque-off is confirmed or arm power is cut.

| # | Scope | Command / Cockpit Action | Expected Result | What to Record | Profile Field Filled |
|---|---|---|---|---|---|
| 5.1 | Both | During a slow single-axis move, press **Cockpit → Stop** (`POST /api/v1/motion/stop`). | Motion decelerates and holds current position cleanly with zero overshoot or fault. | Stopping distance/time and hold position stability. | Validates `limits[].max_acceleration` |
| 5.2 | Both | During a slow single-axis move, press **Cockpit → E-Stop** (`POST /api/v1/safety/estop`), verify motion halts and subsequent motion commands are refused, then clear via **Clear fault** (`POST /api/v1/safety/clear_fault`). | Arm stops immediately; safety state latches `EStop`; no motion accepted until explicit clear; no jump on clear. | E-stop latency, bus log during E-stop and clear, post-clear state. | Validates E-stop & clear-fault path |
| 5.3 | Both | Support the arm physically. Test **Park** (once `resting_pose` is measured and configured), **Torque off**, and **SAFE-HOLD Release / `armd` shutdown**. | With `resting_pose: null`, automatic torque release is refused (`ARM_NOT_AT_RESTING_POSE` / `TORQUE_OFF_WOULD_DROP`). Once `resting_pose` is verified, Park reaches folded rest and torque-off succeeds cleanly. On FashionStar, SAFE-HOLD Release stays blocked (`hold_cadence_blocks_release = true`) until Stage 6 evidence lands. | Measured rest-pose deviation, support torque/current at rest, confirmation that arm does not drop on torque-off or shutdown. | `resting_pose` (positions, tolerances, support torque/load limits) |

---

## Stage 6 — Evidence Required to Lift `doc_based_unqualified`

Do **not** remove `doc_based_unqualified` (or flip `enable_state()` / `TorqueOutcome` / `hold_cadence_blocks_release()` / `watchdog.restore_enabled` / `motor_zero_support()`) until all archived bench and assembled-arm evidence below is attached to a qualification review:

### Common Requirements (Both RobStride and FashionStar)

1. **Causal torque-state proof**: Timestamped bus capture (`candump` or serial tap) proving a deterministic, hardware-attributed feedback signal distinguishes torque-ON from torque-OFF after enable, disable, fault, and power-cycle (required before changing `TorqueReg::Unknown` / `TorqueOutcome::Unconfirmed` / `EnableState::Unknown`).
2. **Fault & link-loss proof**: Recorded captures of fault trigger, fault clear (confirming no unintended motion), bus disconnect/silence behavior, and clean recovery after reconnect.
3. **Complete measured profile**: Every `_measure_before_motion` item replaced with real measurements (`limits[]`, `chain.joints[].sign`, `offset_rad` / `zero_offset`, `home_positions`, `workspace`, verified URDF + `urdf_sha256`, `resting_pose`), validated offline (`--follower mock`) and on the live assembled arm (Stages 4–5).
4. **Stop / E-Stop / Park / Release proof**: Logs and observation traces showing clean Stop hold, E-Stop halt/clear, and supported Park/Release without arm drop.

### RobStride-Specific Requirements (`rebot-rs`)

- Verified Type-2 bits 23..22 (`mode_status`) causality after `TYPE_ENABLE (3)` and `TYPE_STOP (4)` (including `data[0] = 1` fault-clear).
- Verified per-model `RobStrideLimits` (`p`/`v`/`t`/`kp`/`kd`) and Type-2 / Type-21 (`0x15`) fault bit definitions on the shipped motor firmware.
- Verified `PARAM_VBUS (0x701C)` readback accuracy and bus latency budget.
- Before enabling `robstride.watchdog.restore_enabled = true`: verified `param_index`, raw scaling (`expected_raw`), expiry action, and RAM-vs-flash persistence (`TYPE_SAVE_PARAMS = 22`).
- Before lifting `HW_ZERO_UNVERIFIED` in `RobStrideArmDriver::motor_zero_support()`: verified `TYPE_SET_ZERO (6)` (+ `TYPE_SAVE_PARAMS = 22`) persistence across power-cycle and `zero_sta`/`mechPos` readback.
- Before exposing non-MIT modes in `supported_control_modes()`: verified `0x7005` mode-switch handshake and feedback semantics on hardware.

### FashionStar-Specific Requirements (`fashionstar`, `star-arm102`)

- Verified `HalfDuplexProfile` timing bounds on real target USB-UART / RS-485 hardware (`tx_fifo_allowance`, `rx_fifo_drain_allowance`, `reply_wire_window`, `device_parser_reset_quiet`, `rx_to_tx_turnaround`, `local_echo`, `expect_reply_on_set_commands`) plus real-hardware fault injection (USB unplug, mid-frame short write, bus contention, power-cycle).
- Verified `CMD_SET_TORQUE (0x1A)` + `CMD_QUERY_STATUS (0x1E)` causal torque-state evidence and complete `status` byte bitmask map (`fault_mask`, `overvoltage_mask`, `undervoltage_mask`, `overtemp_mask`, `overcurrent_mask`, `stall_mask`, `power_reset_mask`, `brownout_voltage_v`) — required before lifting `doc_based_unqualified` or `hold_cadence_blocks_release()`.
- Verified `CMD_SET_SERVO_ANGLE (0x08)` ACK behavior, `interval_ms`, `power_limit`, and `power = 0` vs nonzero semantics.
- Verified 6-servo bus polling budget for `CMD_QUERY_STATUS (0x1E)` (`poll_interval`, `telemetry_max_age`) alongside `CMD_QUERY_SERVO_ANGLE (0x0A)`.
- Verified read-only `FashionStarModelCheckConfig` command/payload bytes on target firmware (or explicit decision to keep Ping-only discovery).
- Complete measured Star ARM102 URDF (replacing `star_arm102.placeholder.urdf`) with `urdf_sha256`, `kinematics`, `gravity_model`, `workspace`, and `resting_pose`.
