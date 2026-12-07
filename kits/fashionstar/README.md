# Kit: FashionStar / Star ARM102 (`fashionstar`, `star-arm102`)

Status: **`doc_based_unqualified`** (and currently **`AdapterStatus::Pending`** in `armd`) — written from vendor protocol documentation and **not verified on hardware**.

In this build (`src/rt_core/executor/owner.rs`), `--follower fashionstar` and `--follower star-arm102` are refused before opening a serial port because bounded Linux real-time serial transport qualification is not yet complete. Even after transport admission, the adapter remains **`doc_based_unqualified`** (`src/driver/bus_servo/fashionstar/rt.rs`) until torque-state confirmation, angle command ACK/power semantics, and physical arm geometry are verified on hardware. Never claim hardware qualification until every item in [Items left `needs hardware`](#items-left-needs-hardware) is verified on a real bench and arm.

## Contents

| Path | Contents | Status |
|---|---|---|
| [`profile/star_arm102.json`](profile/star_arm102.json) | Symlink to [`profiles/star_arm102.json`](../../profiles/star_arm102.json) (6 joints, `ControlMode::Position`, `kinematics = null`, `workspace = null`, `resting_pose = null`, `hardware.physical_estop = false`) | `doc_based_unqualified` — measure before motion |
| [`profile/star_arm102.placeholder.urdf`](profile/star_arm102.placeholder.urdf) | Parseable 6-DOF URDF placeholder with every link length, axis/sign, zero, limit, inertial, and clearance marked `MEASURE BEFORE MOTION` | Placeholder only — do not use for motion or gravity comp |
| [`profile/README.md`](profile/README.md) | Measurement placeholders, how to switch from placeholder to a measured URDF, and offline mock check | Placeholder checklist |

## Protocol facts in `armd` (vendor-doc only)

These values come from `src/protocol/fashionstar.rs` and `src/driver/bus_servo/fashionstar/`:

| Item | Current `armd` implementation | Verification status |
|---|---|---|
| CLI followers & transport | `--follower fashionstar` or `--follower star-arm102`, `--follower-port /dev/ttyUSB0` (default); 6 DOF | Refused before serial open (`AdapterStatus::Pending`) until bounded RT serial transport lands |
| Baud rate | Documented default `115200` baud | **Measure / verify programmed servo baud rate on hardware** (check servo labels / vendor tool before opening) |
| Wire frame | `[Header0, Header1, Cmd, Length, Id, ...payload, Checksum]` (`Length = payload.len() + 1`, `Checksum = sum(Header0..last_payload_byte) & 0xFF`) | Vendor-doc only |
| Headers & broadcast ID | Request header `[0x12, 0x4C]`, response header `[0x05, 0x1C]`, broadcast ID `0xFE` | Vendor-doc only; local TX echo (`[0x12, 0x4C]`) filtered from `[0x05, 0x1C]` replies |
| Control mode & angle frame | `position` via `CMD_SET_SERVO_ANGLE = 0x08` (`angle` as `i16` LE in `0.1°`, `interval_ms = 20`, `power = 1000`) | Vendor-doc only; ACK semantics and `power = 0` meaning unverified on hardware |
| Torque & discovery commands | `CMD_PING = 0x01`, `CMD_RESET = 0x02`, `CMD_SET_TORQUE = 0x1A` (`1` = on, `0` = off), `CMD_QUERY_SERVO_ANGLE = 0x0A`, `CMD_QUERY_RAW_MAGNETIC = 0x0C`, `CMD_QUERY_STATUS = 0x1E`, `CMD_BATCH_QUERY_ANGLES = 0x20` | Vendor-doc only |
| Encoder scaling | 12-bit magnetic encoder: `4096` steps/rev, `DEFAULT_ZERO_OFFSET = 2048` | Verify zero convention and sign per joint on hardware |
| Feedback & telemetry | Round-robin `CMD_QUERY_SERVO_ANGLE (0x0A)` updates `position` only. `decode_status_content` decodes `CMD_QUERY_STATUS (0x1E)` (`voltage_v`, `temperature_c`, `current_ma`, uninterpreted `status` byte), not polled in the motion loop yet. `enable_state` stays `Unknown`; `hold_cadence_blocks_release = true` | Velocity, torque, temperature, and torque-state causality unverified on hardware |
| Packaging note | Not yet staged by `scripts/build_deb.sh` or selected by `K92rebot-teleop` | Pass `--config profiles/star_arm102.json` explicitly when testing |

## Wiring

- **Verify physical bus standard before connecting**: FashionStar bus servos exist in single-wire half-duplex TTL UART and differential RS485 (`A`/`B`) variants depending on the exact Star ARM102 servo series and hub board. Confirm the physical interface and connector pinout from the servo and adapter labels before powering on.
- Connect a common ground (`GND`) between the USB-to-serial / controller UART interface and the servo power supply.
- Daisy-chain the six servos on the serial bus with short, strain-relieved harnesses; keep signal wiring separated from power leads.
- On Linux, verify device permissions (for example `dialout` group on `/dev/ttyUSB0`) and confirm no other process (`ModemManager`, serial consoles) holds the port.

## Power

- **Supply voltage and current rating**: **verify on hardware** from the servo labels and vendor datasheet before connecting power (FashionStar series span multiple voltage classes such as 7.4 V, 12 V, and 24 V — **do not guess**).
- Use a dedicated DC power supply sized for peak 6-servo stall/startup current; **never** power the assembled arm from a host USB 5 V port.
- Provide an inline fuse/breaker and a physical power cut within immediate reach of the operator (`hardware.physical_estop` is `false`).
- Use a current-limited bench PSU during single-servo Stage A testing.

## Bus Termination and Half-Duplex Biasing

- **RS485 differential bus**: verify 120 Ω termination at the physical ends of long buses and fail-safe biasing (`A` pull-up / `B` pull-down) on the USB-RS485 adapter; check whether the adapter and hub board already include termination resistors.
- **Single-wire half-duplex TTL UART bus**: verify the adapter's half-duplex direction switch / pull-up resistor. On single-wire buses, transmitted request frames (`[0x12, 0x4C]`) echo back into RX; `armd`'s parser distinguishes echoed requests from servo replies (`[0x05, 0x1C]`), but half-duplex turnaround delay and RX FIFO behavior must be measured on the real adapter.

## ID Setup

1. Connect **one servo at a time** on the bench before daisy-chaining.
2. Verify communication at the servo's factory baud rate with read-only `CMD_PING (0x01)`.
3. Assign unique IDs for J1..J6 matching the configured profile/driver (default unique IDs `1, 2, 3, 4, 5, 6`; never assign broadcast ID `0xFE`).
4. Ensure all six servos share the exact same baud rate, power-cycle each servo, and re-verify with `CMD_PING (0x01)`.
5. After daisy-chaining all six servos, confirm each ID `1..6` responds individually with zero checksum errors or framing noise.

## First Power-On Checklist

Follow both stages in order. Do not skip Stage A.

### Stage A: Bench (single secured servo, uncoupled horn)

Clamp one servo to a rigid bench fixture with an uncoupled horn (or tape flag) and record raw TX/RX serial bytes with timestamps throughout the session.

1. **Power-off checks**
   - Confirm bus type (TTL half-duplex vs RS485 A/B), connector pinout, and polarity.
   - Verify no short across `V+` / `GND` and confirm common `GND` with the serial adapter.
   - Confirm RS485 termination or TTL pull-up as applicable.
   - Confirm physical power cut is within reach.
2. **Power-on & read-only discovery**
   - Power on with a current-limited bench PSU; record idle current.
   - Send read-only `CMD_PING (0x01)`, `CMD_QUERY_SERVO_ANGLE (0x0A)`, and `CMD_QUERY_STATUS (0x1E)` before any torque command.
   - Record raw request, local echo (if any), and response byte streams and turnaround latency; verify checksums, voltage (mV), temperature (°C), current (mA), and record the raw `status` byte value while idle.
3. **Enable / disable confirmation capture**
   - Send `CMD_SET_TORQUE (0x1A)` with `1` (on) and `0` (off) while capturing `CMD_QUERY_STATUS (0x1E)` before and after each transition.
   - Determine whether `CMD_QUERY_STATUS` (or another register) provides causal torque-state evidence (required to lift `doc_based_unqualified`).
4. **Small-angle command & parameter verification**
   - Send small `CMD_SET_SERVO_ANGLE (0x08)` moves (`±5°` = `±50` tenth-deg) with conservative `interval_ms` and `power`:
     - Verify whether `0x08` returns an ACK frame or is fire-and-forget.
     - Verify `power = 0` vs `power = 1000` behavior against the vendor manual.
     - Verify rotation direction (`sign`) and `0.1°` angle readback vs physical horn movement.
5. **Link-loss, corruption, watchdog, and power-cycle checks**
   - Unplug the bus cable or pause host TX while torqued: observe whether the servo holds indefinitely, releases after a timeout, or faults.
   - Reconnect and verify parser recovery from truncated/corrupted frames and delayed same-shape replies.
   - Power-cycle the servo and verify ID, baud rate, and zero offset persistence.

### Stage B: Assembled Arm

Proceed only after: (a) bounded Linux serial transport admission is active for `fashionstar` / `star-arm102`, and (b) all six servos pass Stage A.

1. **Unpowered / torque-off physical measurements (measure before motion)**
   - Validate the placeholder profile offline first:
     ```bash
     armd --follower mock --config profiles/star_arm102.json --port 19102
     ```
   - With servo torque **OFF**, manually sweep each joint J1..J6 through its physical range:
     - Measure mechanical hard stops and record conservative soft `limits[]` inside them.
     - Record physical rotation direction (`sign`) per joint.
     - Place the arm in its reference zero pose and record zero offsets and `home_positions`.
     - Measure link lengths, joint origins/axes, link masses/COM, end-effector envelope, `floor_z_m`, `box_min_m` / `box_max_m`, `max_reach_m`, and self-collision clearances.
     - Replace every placeholder in [`profile/star_arm102.placeholder.urdf`](profile/star_arm102.placeholder.urdf) with measured geometry and inertials, compute `sha256sum`, and record `resting_pose`.
   - Validate your updated profile with `--follower mock` before powering the arm.
2. **Supervised first motion**
   - Keep an operator at the power cut (`hardware.physical_estop = false`).
   - Confirm `GET /api/v1/owner/status` and `GET /api/v1/safety/describe` show the loaded profile and `doc_based_unqualified` notice.
   - Enable and command small, slow single-joint moves (`<= 0.05 rad` / `~3°`) one axis at a time; verify measured angle tracks commanded angle in the expected direction.
3. **Stop, E-stop, park, and release checks**
   - Verify normal `Stop` holds position and `E-Stop` halts motion.
   - Support the arm physically whenever testing `Park`, `Release`, or `armd` shutdown until torque-off is confirmed or servo power is cut.

## Items Left `needs hardware`

| Item | Why hardware is required | Current safe behavior |
|---|---|---|
| Bounded Linux serial transport & half-duplex recovery on real USB-UART/RS485 adapter | Turnaround latency, TX echo timing, FIFO drops, and parser resync must be tested on real serial hardware | `AdapterStatus::Pending` (refused before serial open) |
| `CMD_SET_TORQUE (0x1A)` / `CMD_QUERY_STATUS (0x1E)` causal torque-state & fault bit decoding | `0x1E` `status` byte bits and torque-state causality are unverified on hardware | `doc_based_unqualified = true`; `enable_state = Unknown`; `hold_cadence_blocks_release = true` |
| `CMD_SET_SERVO_ANGLE (0x08)` ACK semantics, `interval_ms`, and `power` (`0` vs nonzero) behavior | Vendor ACK and power-cap semantics unverified on hardware | Defaults to `interval_ms = 20`, `power_limit = 1000` |
| Velocity, load/current, and temperature polling cadence on a 6-servo half-duplex bus | Bus turnaround budget and `CMD_QUERY_STATUS (0x1E)` vs `CMD_QUERY_SERVO_ANGLE (0x0A)` contention unmeasured | Only `CMD_QUERY_SERVO_ANGLE` polled; velocity/torque/temp telemetry not yet qualified |
| Servo watchdog / link-loss behavior and startup restore | Unverified whether servos hold or release on serial silence or power-cycle | No startup restore |
| Physical joint limits, signs, zeros, URDF link geometry & inertials, workspace clearance, and resting pose | No verified Star ARM102 URDF or measurements in repo | `profiles/star_arm102.json` leaves `kinematics`, `gravity_model`, `workspace`, and `resting_pose` unset (`null`); `star_arm102.placeholder.urdf` marked `MEASURE BEFORE MOTION` |
| Bus electrical standard (TTL vs RS485), baud rate, supply voltage/current rating, and termination | Depends on physical Star ARM102 servo/adapter variant | Must be verified during Stage A power-off and bench checks |
