# rebot-armd Agent Guide

## Hard Invariants

- **Executor-only (1.6.3+)**: Do not add or re-enable `--owner legacy` / `ARMD_RT_OWNER=legacy` selection or legacy fallback paths.
- **RT thread (`armd-control`)**: Keep real-time paths zero-allocation, lock-free, and network-free. External device I/O (e.g. `src/tool_io/`) runs strictly off-RT and reads live state from `StateHub` snapshots, never from the executor's detached `SupervisorInner` shell.
- **Source line limits**: Run `python3 scripts/check_source_limits` before committing. Allowlisted files (`> 3000` lines, such as `src/model.rs` and `src/calibration.rs`) may only shrink relative to merge-base; keep new files `<= 1500` lines.
- **Verification**: Run `cargo check --tests --features testing`, relevant real-Executor integration tests, `cargo clippy --lib --bins --features testing -- -D warnings -A clippy::collapsible_match`, and Node cockpit tests (`tests/test_cockpit_*.js`, non-Playwright) for UI edits.

## Context Pointers

- **Adding or modifying a tool pack, external `tool_io` adapter, tool sequence step, or cockpit tool panel**: read [docs/tool_integration.md](docs/tool_integration.md) first and complete every applicable section.
- **Changing safety states, SAFE-HOLD, E-Stop, rest-pose checks, or tool retention/vent rules**: read [docs/control_safety_contract.md](docs/control_safety_contract.md).
- **Changing REST/WS endpoints, capabilities, grasp/place, or sequence step schemas**: update [docs/agent_action_api.md](docs/agent_action_api.md) in the same change.
- **Working on the Electronic-Sucker geometry, calibration, or Stage 3/4 suction contracts**: read [docs/suction_end_effector_design.md](docs/suction_end_effector_design.md).
