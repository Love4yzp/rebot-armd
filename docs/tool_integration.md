# Integrating a New End-Effector Tool Pack

Every tool pack (`tool.json`) is mutually exclusive with the stock jaw gripper: one arm runs one active end-effector at a time. Follow every section below in order so the tool integrates cleanly across RT safety, APIs, sequences, calibration, and cockpit UI.

## 1. Tool pack manifest & overlay (`src/tool.rs`, `kits/*/tools/<name>/tool.json`)

- Create `tool.json` declaring `id`, `name`, `kind` (`"gripper"` | `"suction"` | `"screwdriver"`), `robots`, `attach_body`, `tcp_offset`, and `io` channels.
- Package the default `tool.json` under `/usr/share/rebot-teleop/tools/<name>/tool.json` in `scripts/build_deb.sh`, and prefer `/userdata/rebot-teleop/tools/<name>/tool.json` in `K92rebot-teleop` so calibrated overrides survive `.deb` upgrades.
- In `src/tool.rs` (`apply_tool_overlay`), ensure non-jaw tools clear `gripper_policy` and `damiao_gripper`, keep `grasp` if vision pick-and-place is supported, and keep J7 frozen during home/park (`src/rt_core/requests/motion.rs`, `src/supervisor/motion.rs`).
- Keep `dynamics_qualified = false` until the physical tool's mass/CoM delta relative to the stock jaw is weighed and recorded under `armd.dynamics`. Supplying `armd.dynamics` unlocks `gravity_comp` hand-guiding for teaching poses.
- Expose selection in `kits/recamera-b601dm/packaging/rootfs/usr/share/rebot-teleop/rebot-teleop.json` and map presets in `K92rebot-teleop` (ignoring dormant controller URLs when switched back to `default`).

**Done when**: `armd --tool <path> --tool-info` validates, `apply_tool_overlay` passes startup validation on `rebot-dm`, and launcher argv tests pass.

## 2. External I/O adapter & safety interlock (`src/tool_io/`, `src/main_cli.rs`, `src/main.rs`)

- Implement `EndEffectorIo` off the RT thread (`armd-control` never touches network I/O, mutexes, or heap allocations for tool I/O).
- Wrap the adapter in `ToolIoRuntime` (`src/tool_io/safety.rs`) and verify all safety transitions against live `StateHub` snapshots (`is_at_rest_position_from`, never the executor's detached shell):
  - E-Stop / Fault / SAFE-HOLD while holding → bounded retention (never drop payload mid-air); while idle → immediate cut once.
  - Active vent/release pulse → protected by `ToolIoRuntime` command serialization so safety polls never truncate physical release.
  - Daemon shutdown & verified-rest `safe_hold_release` (`src/main.rs`) → wait full release vent before exiting when safe; otherwise stop keepalive and shut down cleanly.
- Expose `obs.tool_io` off-RT in `src/supervisor/observation.rs` and `src/api/ws.rs`, and advertise `schema.capabilities.tool_io` across all `schema()` return paths (including `safety_route().is_some()`).

**Done when**: Stage-2 safety interlock unit & REST/WS integration tests pass for E-Stop, Fault, SAFE-HOLD, off-rest torque-off, watchdog park, and vent non-truncation.

## 3. REST, WebSocket, and SAFE-HOLD routing (`src/api/`)

- Register lease-gated control (`/api/v1/tool/io`) as `Fenced` during faults/SAFE-HOLD, and operator-authenticated escape-hatch release (`/api/v1/tool/io/release`) as `Allowed` in both REST (`src/api/routes.rs`) and WS (`src/api/ws/dispatch.rs::safe_hold()`).
- Keep the route-table policy tests in `src/api/routes.rs` updated whenever adding or changing `Allowed` routes.

**Done when**: `src/api/routes.rs` policy tests and WS/REST tool I/O tests pass.

## 4. Sequences & deterministic repeat cycles (`src/sequences.rs`, `src/api/ws/config.rs`)

- Enforce mutual exclusion in both `sequences::check_steps` and `api/ws/config.rs::check_sequence_steps_published` via a shared validator: `Step::ToolIo` requires a compatible external tool; `Step::Gripper` requires `gripper_policy`.
- Check tool match (`TOOL_MISMATCH`) in both `prepare_run` and `prepare_run_from_snapshot`, include release/vent duration in `expected_duration*`, and fail closed (`TOOL_IO_NOT_READY`) before step 0 if the adapter is not ready.
- Wait the full physical release/vent time before advancing to the next `Pose` step, and run `rt.cleanup_after_failure` when a run fails or cancels after engaging.

**Done when**: Real-Executor integration tests cover mutual-exclusion validation, multi-repeat cycle determinism, full vent wait, `TOOL_IO_NOT_READY` before motion, cancel vent, and E-Stop retention.

## 5. Calibration, grasp/place, and RT workspace certificates (`src/calibration.rs`, `src/grasp/`, `src/place.rs`, `src/chain/`)

- Record `tool_id` and `tool_config_digest` on calibration/hover records (`calibration.rs`, `calib_hover.rs`); bypass jaw-specific sticker/grip checks for non-jaw tools (`src/api/cockpit/panels/calibration/verify.js`).
- Gate autonomous actions on `commissioning_required == false` and adapter `Ready`.
- If compliant tips need controlled floor overtravel during vertical descents, use zero-alloc per-point `EndPointFloorAllowance` (`src/chain/compliant_floor.rs`) validated on RT with `ContactGuard`, matching `grasp_setup_revision`, and no approach leg — never relax global `floor_z_m`.
- Update `PendingPlace` / `Orchestrator` test initializers if structs change (e.g. `tests/drivers/stage3_so_arm101_part_*.rs`).

**Done when**: Unit tests, real-Executor grasp/place E2E tests, and `cargo check --tests --features testing` pass with zero errors.

## 6. Cockpit UI & i18n (`src/api/cockpit/`, `src/api/index.html`)

- Keep `.armui-jaw` elements owned by `arm_ui.js` (hide jaw wrappers when suction is active without unhiding `.armui-jaw` on non-jaw arms).
- Show tool control panels in Simple and Expert modes; block engage and route release through the escape hatch during E-Stop, Fault, and SAFE-HOLD (`render.js`, `teleop.js`).
- Add tool steps to the sequence editor (`panels/teaching/teach.js`) and add both EN and ZH keys in `i18n/en.js` and `i18n/zh.js`, defaulting pose steps to `gripper: 'keep'` for non-jaw tools.

**Done when**: Every non-Playwright JS test (`tests/test_cockpit_*.js`) passes.

## 7. Optional parity before upstream release

- **MuJoCo sandbox**: add a `SimIoAdapter` bridging `EndEffectorIo` to `/sim/io` (e.g. `pcb_suction`) and ship 3D mesh/MJCF assets for `view3d.js`.
- **Safety describe**: surface tool I/O retention/vent parameters in `src/safety_describe.rs`.
- **Docs**: update `docs/agent_action_api.md` and `docs/control_safety_contract.md` alongside code changes.

## Verification gate (all required)

- `python3 scripts/check_source_limits` — `errors=0`; keep newly added files `<= 1500` lines (zero new warnings).
- `cargo check --tests --features testing` — zero errors, zero warnings.
- `cargo clippy --lib --bins --features testing -- -D warnings -A clippy::collapsible_match` — clean.
- Targeted Rust unit + real-Executor integration tests for the tool, sequences, launcher, and routes.
- All Node cockpit unit suites (`tests/test_cockpit_*.js`, excluding `*playwright*`).
