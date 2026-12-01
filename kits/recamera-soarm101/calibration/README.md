# Calibration

The shipped profile declares `calibrated: false`. This page holds the servo limit procedure run
on one unit (2026-12-01) and the camera calibration status.

## Camera

Intrinsics, tool-to-camera transform, frame and sign conventions, method and validation error:
TBD (to be supplied). The B601-DM mount presets and grasp defaults do not apply to this arm.

## Homing (zero) and the per-unit profile

The `so_arm101` profile uses the LeRobot convention: each servo reads 2048 counts at the joint's
URDF zero, and `feetech.joints[].zero_step` is 2048. armd converts counts to radians as
`(counts - 2048) * 2π / 4096` (sign inverted for a joint with `drive_mode_invert: true`).

Homing writes each servo's OFFSET (`0x1F`, sign-magnitude, sign bit 11) so that the homing pose
reads 2048 (present = raw − offset):

1. Torque off on all servos; back up MIN, MAX, OFFSET, MODE and present position.
2. Set OFFSET 0, MIN 0, MAX 4095 on every servo (EEPROM unlocked with `0x37` = 0, locked again
   with `0x37` = 1), so the offset change cannot leave a position outside its limits.
3. Pose the arm by hand: J1 pointing straight ahead in the middle of its travel, J2 upper arm
   vertical, J3 forearm level pointing forward, J4 wrist in line with the forearm, J5 middle of
   its roll travel, **J6 jaws closed** (the URDF gripper zero is closed).
4. Per servo: read the raw position, write OFFSET = raw − 2048, read back and check 2048 ± 3.
5. Record the servo limits (next section) and the folded rest position.

The profile must then match the unit:

- `limits[]`: each joint's recorded range in radians, inside the servo limits. The limit must
  include the folded rest pose; J2 rests on its mechanical stop. A rest position outside the
  profile limit latches `SERVO_NO_BRAKE` at startup ("Joint '…' reads … rad, outside its profile
  limits …").
- `resting_pose.positions`: the measured folded rest pose. Park and the end of a program move
  to this pose.
- `feetech.joints[].range_min_steps` / `range_max_steps`: the servo limits.
- J6: when the recorded gripper range lies below 2048 (opening reads negative), set
  `drive_mode_invert: true` for servo 6 so that opening reads positive.

Install a per-unit profile at `/userdata/rebot-teleop/profile/so_arm101.json`; armd prefers it
over the packaged profile. A relative `urdf` path is resolved from the profile's directory, so set
`urdf` to the absolute `/usr/share/rebot-teleop/assets/so101_new_calib.urdf` and keep `urdf_sha256`.

Status: the procedure above runs on the bench unit on 2026-12-02; results are added below.

## Servo EEPROM limits

Each STS3215 stores a minimum and maximum angle limit in EEPROM. armd refuses Enable with
`FEETECH_POSITION_OUTSIDE_LIMITS` when a present position is outside these limits.

Registers: MIN `0x09`, MAX `0x0B`, OFFSET `0x1F`, MODE `0x21`, EEPROM lock `0x37`, present
position `0x38`. Positions are encoder counts, 0..4095 per turn.

Procedure (arm supervised, someone able to cut power):

1. Torque off on all servos.
2. Back up MIN, MAX, OFFSET, MODE and present position of every servo.
3. Record present positions at 20 Hz while moving one joint at a time, J1 to J6, by hand from
   one end of its travel to the other.
4. Segment the recording per joint: for each 2 s window, attribute the window to the joint with
   the largest motion. This excludes coupled motion of the other joints.
5. Take each joint's measured minimum and maximum as its EEPROM limits. A joint whose range
   crosses the encoder zero keeps 0..4095 (J5 on this unit, 335 degrees of travel).
6. Per servo: unlock the EEPROM (`0x37` = 0), write MIN and MAX, lock (`0x37` = 1), read back
   and compare.
7. Check that the rest pose is inside the limits of every joint.

Result on this unit (counts, old to new):

| Joint | Old MIN-MAX | New MIN-MAX |
|---|---|---|
| J1 | 722-3469 | 706-3440 |
| J2 | 856-3241 | 795-3159 |
| J3 | 904-3147 | 896-3136 |
| J4 | 806-3181 | 792-3119 |
| J5 | 0-4095 | unchanged |
| J6 (gripper) | 1332-2855 | 309-1844 |

Notes from this unit:

- J2 rests on its lower mechanical stop; its rest position is below the old minimum.
- The old J6 limits excluded the closed gripper, which made the gripper move on enable.
- These numbers belong to this unit. Repeat the procedure for each arm; mechanical travel
  differs between assemblies.
