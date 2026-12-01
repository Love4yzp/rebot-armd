# Kit: reCamera + SO-ARM101 (qualification)

Status: **qualification**. SO-ARM101 support is being qualified on this hardware combination.
armd admits the Feetech driver only with `--feetech-qualification` or
`ARMD_FEETECH_QUALIFICATION=1`, for supervised runs. This kit makes no statement on production
admission, safe default limits, supply adequacy, control rate, payload, accuracy, repeatability
or grasp success; none of these has been measured.

Controller: Seeed reCamera (SG2002) on an expansion board (`B4_v0.3-arm`, rev2 schematic). Arm:
SO-ARM101, 6 Feetech STS3215 servos (IDs 1-6, J6 = gripper) on a serial bus. Camera: the
reCamera. Camera mount for this arm: TBD (to be supplied).

The kit adds data and documentation to the armd core; it does not change armd's code. It uses
the existing `rebot-teleop` deb and the `rebot-vision` process of the
[reCamera B601-DM kit](../recamera-b601dm/README.md). How core and kits fit together:
[docs/architecture.md](../../docs/architecture.md).

| Directory | Contents | Contract |
|---|---|---|
| [`profile/`](profile/) | `so_arm101.json` (symlink to `profiles/so_arm101.json`), the arm profile; declares `calibrated: false` | arm profile |
| `assets` | symlink to `../../assets`; the profile's relative URDF path `../assets/so101_new_calib.urdf` resolves through it | - |
| [`vision/`](../recamera-b601dm/vision/) | symlink to the B601-DM kit's `rebot-vision` | perception provider API v2 |
| [`hardware/`](hardware/README.md) | measured bus and board facts, BOM and power placeholders | - |
| [`calibration/`](calibration/README.md) | servo EEPROM limit calibration procedure and the result for one unit; camera calibration (TBD) | - |
| [`docs/`](docs/README.md) | bring-up, qualification and measured results (EN/ZH) | - |
| [`packaging/`](packaging/README.md) | pointer to the shared deb and the settings that select this kit | - |

## Build and install

No packaging change is needed: the deb built from the repository root (see the
[B601-DM kit README](../recamera-b601dm/README.md)) already stages `so_arm101.json`, the URDF,
the mesh manifest and mesh binary.

## Select the SO-ARM101

In `/userdata/local/apps/rebot-teleop.config.json`:

```json
{ "arm": { "follower_model": "so-arm101", "serial_port": "/dev/ttySC0" } }
```

`K92rebot-teleop` passes the follower and port to `armd`. If the configured port is absent it
also probes USB serial devices; note the port actually used in your records. The profile is
looked up at `/userdata/rebot-teleop/profile/so_arm101.json`, then
`/usr/share/rebot-teleop/profile/so_arm101.json`. A per-unit override must also resolve the
profile's relative `../assets/so101_new_calib.urdf` and match the digest the profile declares.

Selecting the follower does not enable the RT admission. For a supervised qualification run,
start armd from a build that contains the Feetech qualification entry point with
`--feetech-qualification` (or `ARMD_FEETECH_QUALIFICATION=1`). Do not put the opt-in into
shared boot defaults.

## Commissioning

1. Hardware and power: [hardware/](hardware/README.md). A dedicated supply is required before
   publication; its specification is TBD (to be supplied).
2. Servo limits per unit: [calibration/](calibration/README.md). armd refuses Enable with
   `FEETECH_POSITION_OUTSIDE_LIMITS` when a present position is outside the servo limits.
3. First motion: supervised, user at the arm, lowest speed, power cut within reach. The arm has
   no physical E-stop.

SDK programs: see [AGENTS.md](../../AGENTS.md) for the `rebot` API. Dated bench results:
[docs/README.md](docs/README.md).

## Not yet supplied

BOM part numbers, servo voltage variant confirmation, power supply specification and wiring,
board revision and design files and licence, camera mount CAD and licence, camera calibration
values. Each is marked TBD in the relevant page.
