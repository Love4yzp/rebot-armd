# RobStride Profile & URDF Placeholders (`rebot_b601_rs`)

`rebot_b601_rs.json` in this directory is a symlink to [`profiles/rebot_b601_rs.json`](../../../profiles/rebot_b601_rs.json).
It references [`assets/ReBot_Arm_RS.urdf`](../../../assets/ReBot_Arm_RS.urdf) (resolved through `kits/robstride/assets`).

Status: **`doc_based_unqualified`** — **not verified on hardware**.

## Measurement Placeholders (Measure Before Motion)

Every item below in `profiles/rebot_b601_rs.json` is an unverified placeholder and must be measured on hardware before assembled arm motion:

| Profile field | Current placeholder | What to measure on hardware |
|---|---|---|
| `limits[].min_position` / `max_position` / `max_velocity` / `max_acceleration` | Copied from `assets/ReBot_Arm_RS.urdf` (`[-2.8, 2.8]`, `[0, 3.14]`, `[0, 3.14]`, `[-1.57, 1.57]`, `[-1.57, 1.57]`, `[-3.14, 3.14]`) | Mechanical hard stops per joint (leave margin inside stops) and safe velocity/acceleration |
| `chain.joints[].sign` | `1.0` for all 6 joints | Physical motor rotation direction vs `ReBot_Arm_RS.urdf` `<axis>` for J1..J6 (`+1.0` or `-1.0`) |
| `chain.joints[].offset_rad` & `home_positions` | `0.0` for all 6 joints | Mechanical zero pose offset for J1..J6 |
| `workspace.check_points_end_m`, `floor_z_m`, `box_min_m`, `box_max_m`, `max_reach_m`, `link_capsules` | Check points copied from B601-DM gripper envelope; `max_reach_m` and `link_capsules` unset | Actual end-effector envelope, base/table clearance, reach cap, and self-collision capsules |
| `resting_pose` | Omitted (`null`) | Folded rest pose, tolerances, velocities, and support torque limits (omitting forbids automatic torque release) |
| `assets/ReBot_Arm_RS.urdf` `<inertial>` masses | SolidWorks export (differs from `rs_arm.xml`) | Physical link masses / gravity residuals before enabling gravity comp or collision guard |
| Motor IDs, host ID, wire limits | Driver defaults: CAN IDs `1..6`, host `0xFD`, `RobStrideLimits` (`±4π / ±30 / ±18`) | Programmed bus IDs and exact motor model wire limits |

## Offline Validation (No Hardware)

Check that the profile and URDF load, pass SHA-256 verification, and expose the expected schema before touching hardware:

```bash
armd --follower mock --config profiles/rebot_b601_rs.json --port 19101
curl -s http://127.0.0.1:19101/api/v1/observation/schema | jq '{dof, joint_names, capabilities}'
curl -s http://127.0.0.1:19101/api/v1/safety/describe | jq '{hardware}'
```

When you modify `ReBot_Arm_RS.urdf` for your unit, update `urdf_sha256` with:

```bash
sha256sum assets/ReBot_Arm_RS.urdf
```
