# Kit: RobStride (`rebot-rs` / reBot B601-RS)

Status: **`doc_based_unqualified`** — written from vendor protocol documentation and **not verified on hardware**.

`armd` admits `--follower rebot-rs` on the real-time executor with a `doc_based_unqualified` notice (`src/rt_core/executor/owner.rs`, `src/driver/can_servo/robstride/rt.rs`). Because `TYPE_ENABLE` (3) and `TYPE_STOP` (4) torque-state confirmation has not been verified on hardware, unattributable torque evidence remains `Unknown` and startup enters `SAFE-HOLD` until operator verification. Never claim hardware qualification until every item in the [Needs hardware](#items-left-needs-hardware) table is verified on a real bench and arm.

## Contents

| Path | Contents | Status |
|---|---|---|
| [`profile/rebot_b601_rs.json`](profile/rebot_b601_rs.json) | Symlink to [`profiles/rebot_b601_rs.json`](../../profiles/rebot_b601_rs.json) (6 arm joints, no gripper, `Urdf` kinematics/gravity, `hardware.physical_estop = false`, `resting_pose = null`) | `doc_based_unqualified` — measure before motion |
| [`profile/README.md`](profile/README.md) | Profile fields, `ReBot_Arm_RS.urdf` measurement placeholders, and mock validation command | Placeholder checklist |
| `assets` | Symlink to [`../../assets`](../../assets) (`ReBot_Arm_RS.urdf` and `b601rs_meshes/`) | Unverified on hardware |

## Protocol facts in `armd` (vendor-doc only)

These values come from `src/protocol/robstride.rs` and `src/driver/can_servo/robstride/`:

| Item | Current `armd` implementation | Verification status |
|---|---|---|
| CLI follower & transport | `--follower rebot-rs --follower-port can0 --config profiles/rebot_b601_rs.json` (Linux SocketCAN; `--config` is mandatory, unconfigured defaults are refused) | Software-tested only |
| CAN ID format | 29-bit extended ID: `(comm_type << 24) \| (data_field << 8) \| motor_id` | Vendor-doc only |
| Control mode | `impedance` (`TYPE_MOTION_CONTROL = 1`): 16-bit big-endian `p_des`, `v_des`, `kp`, `kd` in 8-byte payload; 16-bit `torque` in CAN ID bits 23..8 | Vendor-doc only |
| Feedback frame | `TYPE_FEEDBACK = 2`: CAN ID bits 23..16 `fault_flags`, 15..8 `motor_id`, 7..0 `master_id`; payload 16-bit BE `pos`, `vel`, `torque`, `mos_temperature` (`0.1 °C`) | Vendor-doc only |
| Control / admin types | `TYPE_GET_DEVICE_ID = 0`, `TYPE_ENABLE = 3`, `TYPE_STOP = 4` (`data[0] = 1` clear fault), `TYPE_SET_ZERO = 6`, `TYPE_PARAM_READ = 17`, `TYPE_PARAM_WRITE = 18` | Vendor-doc only; torque-state causality and zero persistence unverified |
| Default wire scaling (`RobStrideLimits::default`) | `p = ±4π rad`, `v = ±30 rad/s`, `t = ±18 N·m`, `kp = 0..500`, `kd = 0..5` | **Measure / verify against exact motor model (e.g. RS01/RS02/RS03/RS04) datasheet before motion** |
| Default IDs in current driver | Motor IDs `1..6`, host/master ID `0xFD`, default MIT gains `kp = 40.0`, `kd = 1.0` | Verify programmed IDs and gains on bench before arm motion |
| Packaging note | `build_deb.sh` stages `rebot_b601_rs.json`, `ReBot_Arm_RS.urdf`, and `b601rs_meshes/`, but `K92rebot-teleop` currently omits `--config` for `rebot-rs` | Pass `--config` explicitly when invoking `armd` |

## Wiring

- Use a twisted pair for `CAN_H` and `CAN_L` daisy-chained across all six actuators and the Linux SocketCAN interface (`can0`).
- Connect a common ground (`GND`) reference between the CAN transceiver / controller board and the motor power supply.
- Route high-current motor power cables physically away from the `CAN_H`/`CAN_L` pair.
- **reCamera B4 CAN board reference**: pinout for J2 (`VIN`, `GND`, `CAN_H`, `CAN_L`) and the onboard MCP2518FD / 124 Ω termination is documented in [`kits/recamera-b601dm/docs/README.md`](../recamera-b601dm/docs/README.md#wiring-recamera-b4-can-board). Check the silkscreen of your physical board revision before connecting.
- **Connector pinouts on the motor side**: verify against the physical harness and vendor motor manual before power-on (do not assume wire colours match B601-DM).

## Power

- **Voltage and current rating**: **verify on hardware** from the exact RobStride actuator labels and vendor datasheet before connecting a supply (do not guess supply voltage).
- Use a dedicated DC power supply sized for peak multi-axis current, with an inline fuse/breaker and a physical power cut within immediate reach of the operator (`hardware.physical_estop` is `false`).
- During bench bring-up of a single motor, use a current-limited bench power supply and verify regeneration / over-voltage handling if braking from speed.

## CAN Bus Termination

- A CAN 2.0 bus requires **120 Ω termination at both physical ends** (nominal **~60 Ω** measured power-off across `CAN_H` and `CAN_L` with a multimeter).
- Check whether your USB-CAN adapter, controller board (reCamera B4 has an onboard 124 Ω resistor), and the far-end actuator already include termination before adding external resistors.
- Bring up Linux SocketCAN at the motor bus bitrate (typically `1000000` bit/s; verify against motor manual):

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 up type can bitrate 1000000
ip -details -statistics link show can0
```

## ID Setup

1. Connect **one motor at a time** on the bench (never change IDs with multiple motors sharing the same default ID on the bus).
2. Read the current motor ID and MCU UID with a read-only `TYPE_GET_DEVICE_ID` (`0`) query before sending any motion or enable frame.
3. Program unique IDs for J1..J6 matching the configured profile / driver expectation (current driver defaults to CAN IDs `1, 2, 3, 4, 5, 6` and host/master ID `0xFD`).
4. Power-cycle the motor and re-verify the programmed ID and `master_id` byte in Type-2 feedback before moving to the next motor.
5. After daisy-chaining all six motors, confirm all six unique IDs answer without bus errors or duplicate-ID collisions.

## First Power-On Checklist

Follow both stages in order. Do not skip Stage A.

### Stage A: Bench (single secured motor, uncoupled shaft)

Clamp one motor to a rigid bench fixture with nothing attached to the output shaft, and run `candump -ta can0` in a separate terminal throughout the session.

1. **Power-off checks**
   - Verify no short across `V+` / `GND` and verify polarity.
   - Verify common `GND` between CAN adapter and motor PSU.
   - Measure `CAN_H` to `CAN_L` resistance (~60 Ω for two-end termination).
   - Confirm physical power cut is within reach.
2. **Power-on & bus health (read-only)**
   - Power on with a current-limited PSU; record idle current and verify no fault LEDs.
   - Bring up `can0` and confirm `ip -details -statistics link show can0` shows zero `BUS-OFF`, `ERROR-PASSIVE`, or RX/TX errors.
   - Send read-only `TYPE_GET_DEVICE_ID (0)` and record motor ID, MCU UID, and firmware/model.
3. **Enable / disable confirmation capture**
   - Capture raw CAN frames while sending `TYPE_ENABLE (3)` and `TYPE_STOP (4)`.
   - Verify whether Type-2 feedback or status bits change deterministically on enable and stop (needed to establish causal torque-state evidence and lift `doc_based_unqualified`).
4. **Low-gain motion & scaling check**
   - Send small Type-1 (`TYPE_MOTION_CONTROL`) commands with low `kp`, low `kd`, and zero feedforward torque; check rotation direction (`sign`), position/velocity/torque scale against `RobStrideLimits`, and `mos_temperature` (`0.1 °C`) decode.
5. **Fault, link-loss, watchdog, and power-cycle checks**
   - Record raw `fault_flags` (bits 23..16 of Type-2 CAN ID) and verify `TYPE_STOP (4)` with `data[0] = 1` behavior (whether it clears faults without unexpected motion).
   - Disconnect CAN or stop TX while enabled: observe whether the actuator has an onboard CAN timeout/watchdog, how long it takes to trip, and whether it freewheels or brakes.
   - Power-cycle the motor: confirm ID persistence and test whether `TYPE_SET_ZERO (6)` persists across power-off with or without parameter save (type 22).

### Stage B: Assembled Arm

Proceed only after all six actuators pass Stage A and the arm is mounted securely with clear workspace.

1. **Unpowered / torque-off physical measurements (measure before motion)**
   - Validate profile syntax offline first:
     ```bash
     armd --follower mock --config profiles/rebot_b601_rs.json --port 19101
     ```
   - With arm torque **OFF** and read-only telemetry active, manually move each joint J1..J6 through its physical travel:
     - Record mechanical hard stops and set conservative soft `limits[]` inside them.
     - Check each motor's positive rotation direction against `assets/ReBot_Arm_RS.urdf` axes and record `chain.joints[].sign` (`+1.0` or `-1.0`).
     - Place the arm in the URDF zero pose and record `chain.joints[].offset_rad` and `home_positions`.
     - Measure the folded resting pose (`resting_pose`) and verify support torques before enabling automatic torque release.
     - Measure end-effector envelope (`workspace.check_points_end_m`), `floor_z_m`, `box_min_m` / `box_max_m`, `max_reach_m`, and `link_capsules` / `self_collision_pairs` clearance.
     - Check `ReBot_Arm_RS.urdf` link masses against the physical arm (note: `ReBot_Arm_RS.urdf` differs from `rs_arm.xml`).
2. **Supervised first motion**
   - Start `armd --follower rebot-rs --follower-port can0 --config <measured-profile.json>` with an operator at the power cut.
   - Confirm `GET /api/v1/owner/status` and `GET /api/v1/safety/describe` show the loaded profile and `doc_based_unqualified` notice.
   - Enable with low speed caps and execute small, slow single-joint moves (`<= 0.1 rad`) one axis at a time, confirming commanded vs measured sign and tracking error.
3. **Stop, E-stop, park, and release checks**
   - Verify normal `Stop` holds position smoothly.
   - Verify `E-Stop` stops motion cleanly.
   - Keep the arm physically supported when testing `Park` or `Release` / shutdown until `armd` logs confirm torque-off or power is cut.

## Items Left `needs hardware`

| Item | Why hardware is required | Current safe behavior |
|---|---|---|
| `TYPE_ENABLE (3)` / `TYPE_STOP (4)` causal torque-state confirmation | Unverified whether Type-2 feedback or register readback proves torque on/off | `doc_based_unqualified = true`; unattributable evidence stays `Unknown` → `SAFE-HOLD` |
| Model-specific wire scaling (`p_max`, `v_max`, `t_max`, `kp`, `kd`) and fault-flag bit definitions | Scaling and fault bits vary across RobStride models/firmware | Defaults to `RobStrideLimits::default()` (`±4π / ±30 / ±18`) |
| Onboard CAN watchdog / timeout register & startup restore | Register index, units, and motor expiry behavior unverified on hardware | Startup restore stays disabled for `rebot-rs` |
| `TYPE_SET_ZERO (6)` persistence (with vs without type 22 save) | Vendor persistence semantics unverified on hardware | Motor zero tool disabled for `rebot-rs` |
| Physical joint limits, signs, zeros, resting pose, workspace clearance, and link masses | `profiles/rebot_b601_rs.json` and `assets/ReBot_Arm_RS.urdf` are unverified on a real arm | Marked `measure before motion`; `resting_pose` omitted (automatic torque release forbidden) |
| Supply voltage/current rating, bus termination measurement, and thermal/rate behavior | Depends on physical motor variant and harness | Must be verified during Stage A power-off and bench checks |
