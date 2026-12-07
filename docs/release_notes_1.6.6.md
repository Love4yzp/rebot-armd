# rebot-teleop / rebot-armd 1.6.6 release notes

[中文](release_notes_1.6.6.zh-CN.md)

`rebot-armd` for the Seeed reCamera (SG2002), shipped in the `rebot-teleop` package. Follows 1.6.4. 1.6.5 was not released separately; this release contains everything after `v1.6.4`.

Released 2026-12-05 as tag `v1.6.6`. The code, the gate run and the assets are from commit `83bd397d` (version bump `9b2fd4cf`); the tagged commit adds only these notes.

Hardware results are from the SO-ARM101 only. The B601-DM (Damiao) was not available on 2026-12-04 and 2026-12-05 and was **not tested on the final build**. The last B601-DM runs used `1.6.5~dev4` (legacy-deletion step 1 and jog changes). See "Tested". Unless a line says "measured on the SO-ARM101" or "measured on the B601-DM", results are host, mock or simulation results.

Marker used below: **[pending qualification]** means the code is in the release but the hardware check has not been done.

## Assets

| File | What it is |
|---|---|
| `rebot-teleop_1.6.6_riscv64.deb` | The reCamera package (`armd`, `rebot-vision`, vision models, RobStride and FashionStar kits). Install with `opkg install` or from the reCamera console. |
| `armd-1.6.6-riscv64-musl` | The `armd` binary alone. |
| `rebot-vision-1.6.6-riscv64` | The vision binary alone. |
| `SHA256SUMS` | Checksums of the files above. |

SDK: `rebot-companion` `main` at `f62cbc8`, bundled in the deb under `/usr/share/rebot-teleop/python` (see "SDK and tools").

SHA256SUMS:

```
51d3eea2d217ac4648a51d607de28ce8a59c17d6470e94892f1f76b1fb79cc1a  armd-1.6.6-riscv64-musl
3cbe4e9ca6c2b69641aafcfe216b4c9e32a9e6f120e407cf8b69294e5fc6d7ac  rebot-teleop_1.6.6_riscv64.deb
ef025654063292c0f6ef3f00ec700966fdfbc3ec6f190fccf5122f2cd5bed343  rebot-vision-1.6.6-riscv64
```

## What's New

### WASM Cartesian jog in the cockpit (still opt-in with `?cart=wasm`)

The default cockpit jog is unchanged. Numbers are TCP or camera travel for one scripted gesture at 30 % cockpit speed, from the browser script `ux_compare_real.js` run on the office Pi over the LAN; "WASM / legacy" means the same gesture with `?cart=wasm` and with the existing jog.

- **Lag cap is not scaled by the speed setting.** In 1.6.4 the lag-cap speed was multiplied by the cockpit speed scale while the twist was already scaled, so the cap applied twice at 30 %. The cap now comes from the servo lag only; speed scales the twist and joint rates (`6020c1b9`, `7a6d9ad8`, `3a92280e`). Measured on the B601-DM, Simple mode, 30 %, before the change: forward 5.6 mm (legacy 17), strafe 3.1 mm (25.8), lift 4.2 mm (18.5). After the change (`1.6.5~dev4`, WASM / legacy): forward 22.5 / 25.8, strafe 33.1 / 40, lift 21.6 / 30.2 mm.
- **Expert look stick follows the legacy joint mapping.** Look right moves J5 only, look up moves J4 only, in the base and view frames; the base-frame look rate cap is 1.5 rad/s (WASM ABI `kin_abi` 3). Measured on the B601-DM, Expert, 30 %, camera rotation WASM / legacy: look up 3.9 / 8.1 degrees, look right 5.2 / 5.8 degrees (`dev4`); before the change (`dev2`) look up 2.8 / 7.1, look right 0.5 / 5.6, with J1 and J6 also moving.
- **Stall auto-restart.** If the page stalls at the start of a gesture (no observations, no echo, or jog `MOTION_TIMEOUT`) while the control is still held, the WASM jog restarts the gesture up to 3 times per press. It does not restart after a stop, a fault or a limit stop. Mock only. **[pending qualification]**
- **Expert stick layout.** The `#ext-banner` no longer shows or hides while a pointer is held, which had moved the Expert sticks under the finger (shift 74.8 px to 0 on desktop, 91.9 px to 0 on a phone viewport; Playwright, mock). **[pending qualification]** on a real phone.
- **SO-ARM101 minimum rate above the servo dead band.** When the profile `jog_lag.dead_band` is above 0, the jog commands at least dead_band / 0.25 s per joint, inside all caps. The B601-DM (dead band 0) is not affected. Measured on the SO-ARM101, Simple, half stick forward, WASM / legacy: 6.6 / 29 mm before, 16.3 / 29.3 mm after at 30 % (`dev4`); 16.9 / 35.4 mm at 60 %.
- **Simple mode left/right turns the arm.** In Simple mode the left and right stick moves J1 so the camera follows; forward/back stays camera-frame and the look stick still drives the wrist. The earlier strafe behaviour is available with `?simple_lr=strafe`. Measured at 30 % with the right-stick case (`dev5`): B601-DM J1 -14.4 degrees, J2 to J6 at most 0.2 degrees; SO-ARM101 J1 11.6 degrees, other joints 0. Mock, 2 s hold: forward changed by 1.4 % or less, Expert by 0.5 % or less.
- **Floor margin.** The jog stops at the floor plus a margin (`jog.floor_margin_m` in the profile, default 5 mm), checked at the end point, `check_points_end_m` and the non-base link capsules. Lateral and upward moves continue when only the downward component is clamped. Mock: stop at floor + margin within 0.01 mm on both arms. Read-only check on the B601-DM: calibrated table 9.8 mm, effective floor 6.8 mm, profile floor 0. The floor refusal was not run on a real arm (contact risk). **[pending qualification]**
- **Joint-limit stop mode.** At a joint limit the WASM jog stops that joint and shows a message that names the joint (English and Simplified Chinese); `jog.limit_mode` in the profile selects the mode, and `stop` is the only mode. Mock, B601-DM and SO-ARM101, J1 to J5: stop within 0.00001 rad of the limit, 0 refusals. **[pending qualification]**

### Legacy owner control code deletion (steps 1, 2a, 2b)

- The legacy owner control paths are removed: step 1, slice 2a (`LegacyZeroCheckBackend`, net -621 lines) and slice 2b (legacy prepare/begin backends for grasp, place, calib_hover, measure_multiview and sequences, net -699 lines). No user-visible change is intended; wire behaviour is as in 1.6.4.
- Two executor-path defects found while migrating tests are fixed: `measure_multiview` did not publish phases, and the executor schema lacked `camera_mount`, live workspace and gripper policy (`29231003`, `0c907377`). Both exist in 1.6.4; no 1.6.4.x backport is planned.
- The remaining legacy-deletion slices are not in this release.

### Multi-view measurement: timing, height range, footprint

All results in this subsection are MuJoCo simulation results; they were not repeated on a real arm.

- **Time per measurement.** New request parameter `settle_dwell_s` (0 to 3 s, default 1.0; 0 uses the stillness gate only). 360 sim trials (box, bottle, banana): p50 total time 25.5 s with the 1.6.4 settings (baseline 80 mm, speed 0.3, dwell 1 s), 15.1 s with baseline 50 mm, speed 0.5, dwell 1 s, and 8.9 s with baseline 80 mm, speed 0.5, dwell 0. The simulator has no Damiao position-velocity lag, so the dwell-0 figure is optimistic. The defaults `baseline_m` 0.08 m and `speed_scale` 0.3 are unchanged.
- **Height range from geometry.** The sweep upper bound is derived from the camera height (camera height minus 5 cm, clamped to 0.05 to 0.60 m); a request `max_height_m` can narrow it, not widen it. 1.6.4 used a fixed 0.12 m. Sim, bottle height error p50 107 mm to 0.9 mm.
- **Footprint from the top band for tall objects.** Sim, box width error 14.2 mm to 0.7 mm, length error 44.9 mm to 1.2 mm; banana within 0.4 mm. Bottle width stays 56 to 62 mm with the x-only orbit (axes `xy` is needed). Compute time p50 is 52 to 75 % lower.
- `measure_multiview` source was split into submodules (no behaviour change).

### Grasp: measurement evidence and route telemetry

- **`measurement_ref`.** `measure_multiview` publishes its result in a server-held evidence store under a `measurement_ref`. A grasp request may carry `measurement_ref` (string, at most 128 bytes); armd binds the measured height and footprint to the grasp plan. Rules: one fresh-target gate for every grasp that carries a ref (REST, WebSocket, dry-run), including when the quality gate falls back to single-view planning; measurement never shrinks a collision or carried volume; a grasp without a ref plans as in 1.6.4. Refusals: `MEASUREMENT_REF_STALE`, `MEASUREMENT_REF_EXPIRED`, `MEASUREMENT_REF_TARGET_MOVED`, `MEASUREMENT_REF_MODEL_SWITCH`. The commit fence checks the recorded return pose (`22140740`). SDK: `Arm.grasp(detection, measure=...)` forwards a `MultiViewResult` or a `measurement_ref` string, and `Arm.measure_multiview(max_height_m=...)` passes the height bound. The wire fields are not yet described in `docs/agent_action_api.md`.
- Simulation, 30 seeds per case, `--follower sim`: grasp success with a multi-view reference 99 of 120 (82.5 %) against 30 of 120 with single-view planning in the first round of the same harness (box 23/30 top-down and 23/30 adaptive; banana 27/30 and 26/30; `grasp-sim-rate-mview-fix3`). Remaining failures are mostly `OPENING` (box) and `TARGET_DISPLACED`. The first-round baseline predates a sim torque-proof tolerance fix, so the two figures are not from identical sim settings.
- **Route telemetry.** The adaptive route selection is logged at INFO when made, and a bounded summary (`grasp_selection`: selected route `top_down` or `chord`, ranked candidates, rejections, elapsed and budget ms) is attached to dry-run replies, admitted `measurement.grasp_selection` and synchronous planning refusals (`docs/agent_action_api.md`). The summary is not kept across asynchronous edges (lease loss, abort); the INFO log keeps the record. Not read back from a real grasp. **[pending qualification]**
- SDK `Arm.grasp_search` (searches saved views, each step through the existing fenced actions) is in `rebot-companion` `main` since `d5a4353`; it has no MCP tool.

### Torque reducer shadow (PR2 and PR3; no change to live torque decisions)

- The torque-state reducer runs next to the live path, compares its verdict with the live decision per event kind and records divergences. It does not drive torque. `torque_shadow_enabled` is on by default as in 1.6.0.
- PR2 adds per-event-kind counters, the `GET /api/v1/diagnostics/shadow-blackbox` endpoint, taps for Stop, Fault, Watchdog, LeaseLoss, FaultClear and grasp state updates, and `scripts/torque_shadow_report.py` (per-kind coverage, boot identity check, refuses negative deltas). PR3 adds reducer model extensions, a stop-settle bound derived from the arm's own velocity and acceleration limits (`max(vmax/amax) + 50 ms`, floor 100 ms) and a rest-gate verdict derived off the live path.
- Live-path check: with the shadow off, the shadow work counters (`history_writes`, `tap_copies`, allocations) stay at 0. The frames written by the four drivers (Damiao, Feetech, FashionStar, RobStride) are identical with the shadow on and off in the parity test (124 cases, PR3). Debug-build tap p99 20.25 us on the mock.
- Measured on the SO-ARM101 (details under "Tested"): shadow divergences went from 4 (`dev7`) to 1 (`dev10`) to 0 (`dev11`, `dev12`).
- The reducer is not authoritative on any arm family in this release.

### RobStride and FashionStar adapters (doc-based, not tested on hardware)

- Adds a RobStride driver (models RS00 to RS06, configured IDs and host ID, per-axis limits, fault decoders, voltage readback) and a FashionStar adapter on a half-duplex serial transport, with profiles `profiles/rebot_b601_rs.json` and `profiles/star_arm102.json`, bench profiles for a single actuator, kits `kits/robstride` and `kits/fashionstar` (placeholder URDF for the Star ARM102; all hardware measurements marked "measure before motion"), and the `rebot-teleop` package stages the kits. The code follows the vendor documents only.
- **Both adapters are flagged `doc_based_unqualified`.** The cockpit shows a notice; armd runs a bench-only admission mode: enable/disable (only after a complete, clean `motor_scan`), stop and E-stop, `motor_scan`, and single-joint joint-space jog at `speed_scale` 0.1 or less with steps of 0.1 rad or less, one axis at a time. Cartesian jog, park/home, gravity compensation, policies, sequences, grasp, place, `measure_multiview` and teleop streams are refused with `ADAPTER_UNQUALIFIED`. The cockpit speed selector shows 5 % and 10 % (default 5 %) for these adapters. Damiao and Feetech arms are unaffected (parity test against the build before the merge).
- **Motor scan.** `GET /api/v1/commissioning/motor_scan` (operator role) is a read-only identity and voltage scan: it is refused with 409 when the arm is torqued or moving, and it fails closed on RX/TX errors, wrong model and late or duplicate replies, with reason codes (`SCAN_REQUIRED`, `SCAN_AXIS_NO_REPLY`, `SCAN_BUDGET_EXHAUSTED`, `SCAN_RX_ERROR`, `SCAN_TX_ERROR`, `SCAN_STALE_OR_DUPLICATE`, `SCAN_MODEL_MISMATCH`) translated in English and Simplified Chinese. The cockpit "Motor settings" panel shows the scan table. RobStride uses Type 0 and VBUS; FashionStar uses Ping and a read-only model check.
- **First power-on guide:** `docs/rs_fs_first_power_on.md` (and `.zh-CN.md`): stages 0 to 6 (power-off checks, `motor_scan`, bench capture, link-loss and watchdog, assembled arm, stop/park/release, and the evidence required to lift `doc_based_unqualified`). `docs/rs_fs_bringup.md` lists the profile fields to measure before motion.
- Tested on the host only: stateful CAN mock, PTY serial tests and gate runs (3935 tests at the end of the branch). Items that need hardware are listed in the guide and under "Not yet verified on hardware". `docs/rs_fs_bringup.md` still lists the FashionStar adapter as `AdapterStatus::Pending`; in the code, Linux builds admit it in the bench-only mode above.

### Servo identification (recorder columns and host tool)

- armd adds three nullable recorder columns, `release_seq`, `fb_rx_t`, `fb_seq`; no tick or driver change. A Feetech fix keeps a fresh position-poll sample from being paired with a cached reply RX time (`e221e390`).
- The host tool `rebot-servo-id` is in `rebot-companion` `main` at `f62cbc8`. It prints a proposal and does not change the device profile. First real run on the SO-ARM101 (`dev5`, J1 to J5 at rest, 0.02 rad steps, run from the Pi): completed with no aborts and parked afterwards. Time constants J1 0.029 s, J2 0.080, J3 0.237, J4 0.075, J5 0.111; dead band 0.005 to 0.018 rad; only J5 was identified, J1 to J4 were refused (`UNIDENTIFIABLE_DELAY` or `NON_REPEATABLE`) because the Feetech scheduled path writes no `fb_rx_t` and feedback arrives at 25 Hz. Evidence `hw-evidence/servoid-so-20261204/`. Not run on the B601-DM.

### SDK and tools (`rebot-companion`, `main` at `f62cbc8`)

- **Sim-to-real bridge** (`rebot_companion/s2r`, command `rebot-s2r convert`, guide `docs/sim_to_real.md`): converts sim `.npz` episodes to and from LeRobot v3.0 datasets (round trip on 3 episodes, 384 frames: state and action error 0.0), and `train_and_export.py --resume ... --data sim:0.7,real:0.3 --stats-from ...` fine-tunes ACT-lite on weighted sim and real data with frozen statistics. Intervention recording, a real-arm eval harness and the camera parity check are not available (guide, section 1).
- **`Arm.motor_scan()`** and the MCP tool `motor_scan` (read-only; also in `--read-only` mode) call `GET /api/v1/commissioning/motor_scan`.
- `rebot-servo-id` (see Servo identification) and the `measurement_ref` / `max_height_m` passthrough (see Grasp).
- `Arm.grasp_search` (see Grasp). `.gitignore` now excludes generated scene artefacts (`MUJOCO_LOG.TXT`, `*.log`, `bundle*/`, `checkpoints*/`).

## Tested

### SO-ARM101, real arm

- **Final code:** build `1.6.5~dev12.70dfd818` (`rebot-teleop` deb `ca8e3fc7…`), which is the release code without the version bump. Gated install, then 6 scenario cycles (home, joint move, gripper, stop mid-motion, park): all completed, arm Idle, 0 faults. Torque shadow: 0 divergences, 0 unexplained, 0 dropped records. Evidence `hw-evidence/shadow-so-dev12-20261205/`.
- **Torque shadow history on earlier builds** (same 5 to 6 scenario cycles): `dev7` 3 agree / 4 diverged; `dev10` 9 agree / 1 diverged (stop settle bound too short for the braking time; fixed in `50bb631f`); `dev11` 10 agree / 0 diverged. Stop events are deduplicated per lease generation, so each run observed 1 or 2 stop events.
- **Jog A/B, legacy deletion and joint limits** (`dev4`, `dev5`, `dev6`; WASM / legacy at 30 %, Simple): `dev6` forward 46.4 / 35.5 mm, half stick 18.6 / 28.8, lift 32.4 / 29.1; 0 aborts, park OK, matching `dev4` and `dev5`. `dev4` also at 60 %. Smoke after legacy deletion: unlock, joint moves, both jog families and park passed on `dev4` (step 1); `dev6` (with slices 2a and 2b) ran the A/B with 0 aborts and park OK.
- **Servo identification first run:** see above (`dev5`).

### B601-DM, real arm

- **Not tested on the final build.** The B601-DM was unavailable from 2026-12-04. Last runs: `1.6.5~dev4` (legacy-deletion step 1 smoke: unlock, joint moves, both jog families, park, collision guard on at low sensitivity, 0 aborts) and `dev5` (Simple turn and floor-margin builds, 0 aborts). Not run on any B601-DM build: legacy-deletion slices 2a and 2b, the torque shadow, `measurement_ref` grasps, route telemetry in a grasp, the stall auto-restart, joint-limit stop mode.

### Host and simulation

- Gate on the release commit `83bd397d`: `cargo nextest` 4010 run, 4010 passed, 17 skipped; clippy, riscv64 and wasm32 builds, source limits, WS replay and the cockpit node tests pass. Earlier gates on the integration branch before `70dfd818`: all suites pass except one timing test (`tx_coalesce`, 15.007 ms against its bound) that passes 3/3 when run alone. Branch gates before merge: torque PR3 `cargo nextest` 3899 (one `PLAN_STALE` test that passes 3/3 alone), RobStride/FashionStar 3935, 1.6.5 merge 3909.
- Companion `rebot-companion` `f62cbc8` (after the `feat/grasp-mview-evidence` and `feat/servo-id` merges): tests of the affected files 985 passed, 39 skipped. `75b35c9`: targeted run (files importing `rebot.arm` or `rebot.client`, `mcp_server`, `s2r`) 962 passed, 38 skipped, 1 timing test (`test_lease_lost_right_after_grant_is_not_lost`) that passes 3/3 alone. The full suite did not complete: `test_real2sim` render aborts with SIGABRT, also on the previous `main`; a full run took more than 50 minutes and was not finished.
- Not measured: SG2002 tick time of the 1.6.6 build against 1.6.4, jog ingress cost on the SG2002 with vision on.

## Not yet verified on hardware

- B601-DM on the final build (all items in "Tested").
- RobStride and FashionStar on any hardware (see the first power-on guide for the list).
- `measurement_ref` grasp, `measure_multiview` timing and footprint changes, and route telemetry on a real arm (a real grasp needs the operator at the arm).
- `Arm.grasp_search` on a real arm.
- Stall auto-restart, ext-banner fix on a real phone, joint-limit stop mode, floor margin refusal.
- Torque shadow on the B601-DM and on the SO-ARM101 with long idle periods or a power-cycle.
- First `rebot-servo-id` run on the B601-DM.
- Carried over from 1.6.4: SAFE-HOLD when started with arm power off, WASM jog over Wi-Fi or WAN.

## Known issues

- SO-ARM101 `ENABLE_FAILED` (non-recoverable, torqued at rest): seen on 2026-12-04 after a page load timeout in a legacy A/B run (`dev5`) and on 2026-12-05 on the first scenario cycle of `dev8` (`FEETECH_GOAL_MISMATCH`, "Servo 1 Enable proof expired", all joints without fresh feedback). It was cleared through the cockpit with the operator's approval each time. Not seen on `dev10`, `dev11`, `dev12` (enable succeeded first try). The cause is not identified; a codex review of the torque-shadow code found no change to Feetech enable decisions (timing is the working hypothesis).
- SO-ARM101 half stick is slower than the existing jog: 16.3 / 29.3 mm at 30 % and 16.9 / 35.4 mm at 60 % (WASM / legacy, `dev4`). Full stick is faster (forward 46.6 / 36.7 mm at 30 %).
- B601-DM Expert look up varies between builds (camera rotation 3.9 degrees in `dev4`, 5.8 in `dev3`, against legacy 8.1 and 7.8); the cause is not identified. B601-DM forward, strafe and lift stay below the existing jog at 30 % because the lag cap binds near the legacy lead.
- Torque shadow stop coverage is thin: 1 stop and 1 stop-lease-loss event per run on the SO-ARM101. 19 of 33 event kinds were not observed in the scenario runs (`dev11`).
- RobStride and FashionStar: see the guide. Doc-based; factory defaults and timing allowances are profile values that need measuring (for example RobStride factory motor ID 127, FashionStar absolute angles, `interval_ms`). The cockpit scan table was checked at desktop width and 400 px.
- Sim grasp results depend on the MuJoCo torque-proof tolerance and on placements within 0.31 to 0.33 m of the base; the real B601-DM top-down banana grasp was 2 of 2 in 1.6.4.
- `rebot-servo-id`: two review findings are open: a stale RX sample can pass the completeness check, and one timestamp is taken after the frame is submitted instead of before.
- Test timing: `tx_coalesce` and `merge_b3_epoch_mirror…` (`PLAN_STALE`) fail intermittently under host load and pass alone.
- Carried over from 1.6.4 and not re-tested: SO-ARM101 small-step tracking and keep-out retreat, B601-DM `BUS_LOSS` during a large J5 pre-move, collision guard default-off with uncalibrated thresholds, `TARGET_LOST` 1.0 s frame window, SAFE-HOLD when started with arm power off, grasp driven over the reCamera USB link.

## Not in this release

- Torque reducer as the authoritative path (emitter, Feetech, Damiao, RobStride/FashionStar stages) and removal of the legacy comparator.
- Hardware qualification of RobStride and FashionStar (`doc_based_unqualified` stays).
- Applying servo identification results to the device profile.
- Armd-side multi-view grasp search macro.
- Sim-to-real steps 3 to 5 (intervention recording, real-arm eval harness, camera parity check).
- WASM jog as the default; jog joint-limit position priority.
- Remaining legacy-deletion slices, park-pending redesign, collision guard phase 1 device acceptance, D-RECOVER, D-SWEEP, T1b, D-EVID, error-message rewrite (from earlier lists).

## Upgrade notes

- Wire changes are additive: recorder episodes may carry `release_seq`, `fb_rx_t`, `fb_seq`; grasp request field `measurement_ref` and the refusal codes above; `grasp_selection` in dry-run replies and refusal details; measurement parameters `settle_dwell_s` and `max_height_m`; `GET /api/v1/commissioning/motor_scan`; `GET /api/v1/diagnostics/shadow-blackbox`; refusal codes `ADAPTER_UNQUALIFIED` and `SCAN_*` (RobStride and FashionStar only); profile keys `jog.floor_margin_m` and `jog.limit_mode`; WASM ABI `kin_abi` 3. Clients that ignore unknown fields are unaffected.
- Behaviour changes: with `?cart=wasm`, Simple mode left/right turns the arm (old behaviour: `?simple_lr=strafe`), the speed button no longer scales the lag cap, the jog stops at floor + 5 mm and at joint limits. The default jog and all Damiao and Feetech motion paths are unchanged.
- The `rebot-teleop` deb stages the RobStride and FashionStar kits; `K92rebot-teleop` selects the profile. Profile files under `/usr/share/rebot-teleop/profile` belong to the package and are replaced on upgrade, as in earlier releases. The package installs nothing under `/userdata`, so files there (settings in `/userdata/local/apps/rebot-teleop.config.json`, `/userdata/rebot-teleop/`) are not replaced.
- SDK: `rebot-companion` `main` at `f62cbc8` adds `rebot-s2r`, `rebot-servo-id`, `Arm.motor_scan`, the MCP `motor_scan` tool, `Arm.grasp_search` and the `measurement_ref` / `max_height_m` passthrough. A checkout with local edits to `examples/scenes/module_assembly/train_and_export.py` conflicts with the `s2r` change on pull.
