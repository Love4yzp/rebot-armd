# RobStride & FashionStar Hardware Bring-Up Guide

English | [中文](rs_fs_bringup.zh-CN.md)

Status: **`doc_based_unqualified`** for both adapters. Neither RobStride (`rebot-rs`) nor FashionStar (`fashionstar` / `star-arm102`) has been qualified on physical hardware. Do not claim hardware qualification until all bench and assembled-arm checks below pass with recorded evidence.

## Current Software Status

| Adapter | CLI `--follower` | Executor admission (`src/rt_core/executor/owner.rs`) | Profile & URDF | Kit guide |
|---|---|---|---|---|
| **RobStride** (reBot B601-RS) | `rebot-rs` | `AdapterStatus::Ready` with `doc_based_unqualified = true`; `--config` required; unattributable torque evidence stays `Unknown` → `SAFE-HOLD` | [`profiles/rebot_b601_rs.json`](../profiles/rebot_b601_rs.json) + `assets/ReBot_Arm_RS.urdf` (all hardware measurements marked `measure before motion`) | [`kits/robstride/README.md`](../kits/robstride/README.md) |
| **FashionStar** (Star ARM102) | `fashionstar`, `star-arm102` | `AdapterStatus::Ready` on Linux builds (`AdapterStatus::Pending` on non-Linux builds, refused before serial open) in bench-only `doc_based_unqualified = true` mode; `--config` required | [`profiles/star_arm102.json`](../profiles/star_arm102.json) + [`kits/fashionstar/profile/star_arm102.placeholder.urdf`](../kits/fashionstar/profile/star_arm102.placeholder.urdf) (`kinematics`/`workspace`/`resting_pose` omitted until measured) | [`kits/fashionstar/README.md`](../kits/fashionstar/README.md) |

## Pre-Motion Measurement Gate

Both profiles explicitly keep `hardware.physical_estop = false` and omit `resting_pose` (forbidding automatic torque release). Before commanding assembled-arm motion on either vendor, measure and record on hardware:

1. **Joint limits (`limits[]`)**: mechanical hard stops per axis, with conservative soft margins and initial slow velocity/acceleration caps.
2. **Joint signs (`chain.joints[].sign`)**: verify positive motor rotation matches URDF `<axis>` for J1..J6.
3. **Zero offsets (`chain.joints[].offset_rad`, `home_positions`)**: record the mechanical zero pose against raw motor readings.
4. **Clearance (`workspace`, `check_points_end_m`, `link_capsules`, `self_collision_pairs`)**: measure end-effector envelope, `floor_z_m`, base pedestal, and table clearances.
5. **Bus identity & transport settings**: verify programmed actuator IDs (one motor at a time on a bench), host/master ID (`0xFD` for RobStride), bus bitrate/baud rate, and wire limits (`RobStrideLimits` model scaling or FashionStar `interval_ms`/`power_limit`).
6. **URDF geometry & inertials**: verify `assets/ReBot_Arm_RS.urdf` masses on B601-RS; replace every placeholder in `star_arm102.placeholder.urdf` and set `urdf_sha256` before enabling `kinematics: "Urdf"` or `gravity_model: "Urdf"` on Star ARM102.

Validate any edited profile offline first with `--follower mock`:

```bash
armd --follower mock --config profiles/rebot_b601_rs.json --port 19101
armd --follower mock --config profiles/star_arm102.json --port 19102
```

## Two-Stage First Power-On Gate

For the consolidated, ordered step-by-step bring-up checklist (power-off → `motor_scan` → bench capture → link-loss/watchdog/power-cycle → assembled arm → stop/park/release → evidence to lift `doc_based_unqualified`), see [`rs_fs_first_power_on.md`](rs_fs_first_power_on.md).

Detailed wiring, power, termination, ID setup, and step-by-step checklists live in each vendor kit README:

- **RobStride**: [`kits/robstride/README.md`](../kits/robstride/README.md#first-power-on-checklist)
- **FashionStar / Star ARM102**: [`kits/fashionstar/README.md`](../kits/fashionstar/README.md#first-power-on-checklist)

Both vendors follow the same progression:

1. **Power-off checks**: verify supply polarity, no power shorts, common ground, CAN 120 Ω two-end termination (~60 Ω) or RS485/TTL half-duplex biasing, and a reachable physical power cut.
2. **Stage A — Bench (single secured actuator, uncoupled shaft, raw bus capture)**:
   - Read-only ID discovery (`TYPE_GET_DEVICE_ID = 0` for RobStride; `CMD_PING = 0x01`, `CMD_QUERY_SERVO_ANGLE = 0x0A`, `CMD_QUERY_STATUS = 0x1E` for FashionStar) before any enable.
   - Enable/disable capture (`TYPE_ENABLE`/`TYPE_STOP` or `CMD_SET_TORQUE`) to check whether replies give causal torque-state evidence.
   - Small, low-gain/low-power motion check for sign, scaling, ACK semantics, and telemetry decode.
   - Fault reporting/clear, link-loss/watchdog expiry behavior, and power-cycle persistence.
3. **Stage B — Assembled arm**:
   - Torque-off hand sweeps to measure limits, signs, zeros, resting pose, and clearances; update profile and validate under `--follower mock`.
   - Supervised enable with operator at the power cut; single-axis slow small moves; verify `Stop`, `E-Stop`, `Park`, and `Release` (supporting the arm until torque-off is confirmed or power is cut).

## Summary of Items Left `needs hardware`

- **RobStride (`rebot-rs`)**: `TYPE_ENABLE`/`TYPE_STOP` causal torque-state evidence; per-model `RobStrideLimits` scaling and fault-flag bit map; onboard CAN timeout/watchdog register and startup restore; `TYPE_SET_ZERO (6)` vs type 22 persistence; physical B601-RS limits, signs, zeros, workspace clearance, resting pose, and link masses; PSU voltage/current rating and termination check.
- **FashionStar (`fashionstar`, `star-arm102`)**: real-hardware qualification of Linux bounded serial transport and half-duplex echo/FIFO recovery (admitted on Linux in bench-only `doc_based_unqualified` mode; `AdapterStatus::Pending` on non-Linux builds); `CMD_SET_TORQUE (0x1A)` / `CMD_QUERY_STATUS (0x1E)` torque-state and status-byte semantics; `CMD_SET_SERVO_ANGLE (0x08)` ACK and `power = 0` semantics; status/temperature/voltage/current polling budget on a 6-servo bus; link-loss/watchdog behavior and startup restore; complete Star ARM102 URDF geometry/inertials, limits, signs, zeros, clearance, and resting pose; physical bus type (TTL vs RS485), baud rate, PSU rating, and termination/pull-up check.
