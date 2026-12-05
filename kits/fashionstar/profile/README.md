# FashionStar / Star ARM102 Profile & URDF Placeholders

`star_arm102.json` in this directory is a symlink to [`profiles/star_arm102.json`](../../../profiles/star_arm102.json).
`star_arm102.placeholder.urdf` is a schema-valid placeholder URDF with synthetic dimensions and masses.

Status: **`doc_based_unqualified`** — **not verified on hardware**.

## Why `kinematics`, `gravity_model`, `workspace`, and `resting_pose` are `null`

Because no verified CAD or physical measurements exist in the repository for Star ARM102 yet, `profiles/star_arm102.json` intentionally omits `kinematics`, `gravity_model`, `workspace`, and `resting_pose`:

- Omitting `kinematics` / `gravity_model` prevents `armd` from running workspace checks or computing gravity torques against synthetic placeholder geometry.
- Omitting `resting_pose` forbids automatic torque release until the physical resting pose is measured.

## Measurement Placeholders (Measure Before Motion)

| Field / File | Current placeholder | What to measure on hardware |
|---|---|---|
| `limits[]` | `[-1.57, 1.57]` rad, `1.0 rad/s`, `2.0 rad/s²` (`planned_max_velocity = 0.3`) | Physical hard stops with soft margin, safe speed and acceleration per joint |
| `chain.joints[].sign` (once URDF enabled) | Not enabled yet (`1.0` default in example) | Physical servo rotation direction vs URDF `<axis>` for J1..J6 |
| Zero offsets & `home_positions` | Encoder default `2048` (0..4095), `home_positions = [0..0]` | Mechanical zero pose per servo |
| `star_arm102.placeholder.urdf` | Synthetic link lengths, axes, limits, masses | Measured link dimensions, joint origins/axes, link masses/COM/inertias |
| `workspace` | Omitted (`null`) | `floor_z_m`, `box_min_m`, `box_max_m`, `max_reach_m`, `check_points_end_m`, and `link_capsules` / `self_collision_pairs` clearance |
| `resting_pose` | Omitted (`null`) | Folded rest pose and tolerances |
| `control_mode[].limits` | `interval_ms = 20`, `power_limit = 1000` | Verify `CMD_SET_SERVO_ANGLE (0x08)` ACK and power semantics on bench |
| Servo IDs, port, baud | IDs `1..6`, `/dev/ttyUSB0`, `115200` baud (documented) | Verify actual IDs via `CMD_PING (0x01)`, serial device node, and baud rate |

## Enabling URDF Kinematics After Hardware Measurement

1. Copy `star_arm102.placeholder.urdf` to a measured URDF (e.g. `star_arm102.urdf`) and replace every `MEASURE BEFORE MOTION` origin, axis, limit, and inertial.
2. Compute its SHA-256 digest:
   ```bash
   sha256sum star_arm102.urdf
   ```
3. Add `kinematics`, `gravity_model`, `urdf`, `urdf_sha256`, `chain`, and `workspace` to your unit profile (matching [`kits/_template/profile/example_urdf.json`](../../_template/profile/example_urdf.json)):
   ```json
   "kinematics": "Urdf",
   "gravity_model": "Urdf",
   "urdf": "star_arm102.urdf",
   "urdf_sha256": "<sha256-from-step-2>",
   "chain": {
     "base_link": "base_link",
     "tip_link": "tool_link",
     "joints": [
       { "urdf_joint": "joint1", "sign": 1.0, "offset_rad": 0.0 },
       { "urdf_joint": "joint2", "sign": 1.0, "offset_rad": 0.0 },
       { "urdf_joint": "joint3", "sign": 1.0, "offset_rad": 0.0 },
       { "urdf_joint": "joint4", "sign": 1.0, "offset_rad": 0.0 },
       { "urdf_joint": "joint5", "sign": 1.0, "offset_rad": 0.0 },
       { "urdf_joint": "joint6", "sign": 1.0, "offset_rad": 0.0 }
     ]
   }
   ```
4. Validate offline with the mock follower before powering hardware:
   ```bash
   armd --follower mock --config profiles/star_arm102.json --port 19102
   curl -s http://127.0.0.1:19102/api/v1/observation/schema | jq '{dof, joint_names, capabilities}'
   curl -s http://127.0.0.1:19102/api/v1/safety/describe | jq '{hardware}'
   ```
