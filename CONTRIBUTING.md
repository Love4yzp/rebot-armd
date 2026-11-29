# Contributing

## Setup

Requires a stable Rust toolchain (edition 2021). Node.js (20 or newer) runs the web cockpit
self-tests. Cross-compiling for the reCamera is described in the README
("Cross-compile for reCamera").

```bash
cargo build
cargo run -- --follower mock     # simulated arm, cockpit at http://localhost:8765/
```

## Checks

Run these before opening a pull request; CI (`.github/workflows/ci.yml`) runs the same.

```bash
cargo clippy --all-targets --features testing -- -D warnings
cargo test --features testing
node scripts/view_ik_selftest.mjs
node scripts/calib_selftest.mjs
node tests/test_rpc_error_contract.js
```

The tests use the mock arm and in-process servers; they do not need a robot arm or a camera.
`cargo fmt --check` is not enforced because the existing code is not rustfmt-formatted; do not
reformat files you do not otherwise change, so that diffs stay reviewable.

### Faster test runs

[cargo-nextest](https://nexte.st) runs each test in its own process and in parallel across all
test binaries; `.config/nextest.toml` holds the profiles.

```bash
cargo install cargo-nextest --locked                    # once
cargo nextest run --workspace --features testing --profile quick           # iteration lane: excludes slow integration suites, 10 s slow warning
cargo nextest run --workspace --features testing --profile fast            # day to day
cargo nextest run --workspace --features testing                           # every test (test-threads = "num-cpus")
cargo nextest run --workspace --features testing --profile ci              # full suite before a merge, then `cargo test --workspace --features testing` once
cargo nextest run --workspace --features testing -j $(( $(nproc) * 2 ))    # more test processes than CPUs (see below)
```

- `quick` is the fast iteration lane: it excludes the slow motion, vision, replay and multi-view
  integration suites (`test_mview_gray_bundle`, `test_ws_replay`, `motion::move_path_joint`,
  `motion::place`, `test_grasp`, `teach::replay`, `teach::poses`, `motion::yaw_outward`,
  `teach::teach_sequences`, `test_measure_multiview`, `vision::mview_stereo`, `test_calib_hover`,
  and `stage3_so_arm101::test_5dof_place_execution_lateral_target`) and warns after 10 s.
- `fast` leaves out the ten suites that drive simulated motions or the multi-view
  measurement in real time (`test_grasp`, `test_measure_multiview`, `vision::mview_stereo`,
  `test_mview_gray_bundle`, `motion::move_path_joint`, `motion::place`, `test_calib_hover`,
  `motion::yaw_outward`, `teach::teach_sequences`, `teach::poses`). Run `ci` (or the default profile,
  which uses `test-threads = "num-cpus"`) when a change touches grasp, place, measurement,
  calibration hover, replay or motion planning, and before a merge.
- No profile retries a failing test, except `ci` for the wall-clock-rate tests
  (`drivers::damiao_smoothness`, `runtime::obs_rate`, `model::kincal_timing`, `test_alloc_timing`), which also
  run one at a time. A test is reported SLOW after 30 s and killed after 3 min.
- Most of the slow tests wait for 50 Hz simulated motion rather than use the CPU, so more test
  processes than CPUs shorten the run. Measured on spark (20 cores), full run: 117.8 s with
  `-j 20`, 76.6 s with `-j 40`.

Keep suites that write process-global state in separate integration targets when other suites use
the same state. This includes vision model switches that update `VISION_USE`.

Build settings that keep the test cycle short (in `Cargo.toml` and `.cargo/config.toml`):

- aarch64 Linux hosts link with rustup's `rust-lld` (`scripts/host-linker-lld.sh`); x86_64 Linux
  does by default. Set `CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=cc` to use the system linker.
- Dev and test builds carry line tables only (file:line in panics and backtraces). For a debugger
  session: `CARGO_PROFILE_DEV_DEBUG=full cargo test ...`.
- Dependencies and `mview-stereo` build at opt-level 2 in dev and test builds; armd itself stays at
  opt-level 0, so a change in `src/` rebuilds as before.

Several worktrees: keep one `target/` per worktree (the default). A shared `CARGO_TARGET_DIR`
makes parallel builds wait for each other's lock, and `target/debug/armd`, which the tests start,
would be the binary of whichever worktree built last. sccache (`RUSTC_WRAPPER=sccache`) speeds up
rebuilds in the same `target/` but not a new worktree: the compiler arguments carry the target
directory's path. Measured on spark with sccache 0.19 (2026-11-23): a second worktree built after
a first one with a warm cache got 2 Rust cache hits of 285, also with both roots in
`SCCACHE_BASEDIRS`. Keep a worktree's `target/` across branch switches instead of deleting it, and
`cargo clean` worktrees that are merged (a test build's `target/` is about 25 GB).

A change that affects motion, safety or a motor driver should also be tried on hardware. Say in
the pull request whether it was, on which arm and motors, and what was observed. Changes to the
safety behaviour should update `docs/control_safety_contract.md`; changes to actions should
update `docs/agent_action_api.md`.

If you change the kinematics in `src/kinematics.rs` or the cockpit IK, keep the fixtures in
`tests/fixtures/` in sync (`tests/fixtures/gen_vik_fixture.mjs` regenerates the cockpit IK
samples). rebot-companion ports the same kinematics.

## Release candidate qualification

`scripts/release_qual.sh` runs the fixed local release-candidate qualification gates and cross-compiled
Debian package build sequentially from one entry point (`scripts/release_qual/supervisor.py`, Python 3
stdlib). The `device` subcommand is not yet available.

```bash
RECAMERA_TOOLCHAIN=/path/to/riscv64-linux-musl-x86_64 \
RECAMERA_DOCKER=tpuc_recamera \
SSCMA_ROOT=/recamera/sscma-rebot-vision \
REBOT_SDK_DIR=/path/to/rebot-companion \
scripts/release_qual.sh local --rc rc1
```

- **Worktree lock**: acquires a nonblocking `flock` in the worktree's git admin directory
  (`release_qual_local.lock`) before preflight, independent of `--evidence-root` / `--evidence-dir`,
  and writes an in-progress marker (`release_qual_local.active`) recording `run_id` and gate PGIDs
  as they start. The marker is removed only on a verified clean finish; if the supervisor is killed
  (`SIGKILL` / closed terminal) or process-group cleanup fails, the remaining marker refuses
  subsequent runs until manually inspected and removed.
- **Cleanliness & isolation**: requires a clean worktree (no modified or untracked files) and builds
  all 11 fixed gates plus `build_vision.sh` / `build_deb.sh` from a detached private checkout of the
  admitted commit. SSCMA must be at the `kits/recamera-b601dm/vision/sscma.lock` commit with clean
  top-level status (`--ignore-submodules=all`, because spark's `sscma-rebot-vision` checkout has an
  uninitialized submodule alternate) and is cloned to a run-local snapshot before compilation. Docker
  mode requires the local daemon socket (`/var/run/docker.sock`) and refuses if `DOCKER_HOST` is set.
- **Allowlisted environment**: every child subprocess (`git`, `docker`, `dpkg-deb`, `objcopy`,
  builders, and test gates) receives an explicit allowlist; `GIT_*`, `DOCKER_*`,
  `CARGO_ENCODED_RUSTFLAGS`, caller `RUSTFLAGS`, `ARMD_REPLAY_BIN`, `ONLY_OWNER_HONESTY`,
  `REBOT_VISION_PUBLISH_PREBUILT`, caller `REBOT_VISION_BIN`, and ambient `ARMD_BIN` never pass.
- **Artifacts & stamps**: creates a fresh atomic evidence directory with isolated `cargo`, `vision`,
  `staging`, and `.deb` output paths. Embeds the commit SHA and run ID into `armd` and `rebot-vision`
  (`.rebot.qual` ELF section) and `DEBIAN/control` (`X-Rebot-Qual-Commit`, `X-Rebot-Qual-Run-Id`),
  verifies all stamps after extraction, checks packaged binary SHA-256 against compiler outputs with
  full-hex validation, and validates completion markers on every fixed gate (cargo `Finished`,
  nextest summary + `junit.xml`, every `REPLAY_SUMMARY` line `diffs=0`, Node final `PASS:` lines,
  and all 9 Playwright scenarios).
- **Process lifecycle**: each gate runs sequentially in its own session (`setsid`) with a monotonic
  deadline (`--gate-timeout`, `--grace-seconds`). No cgroups are used (local dev tool); a descendant
  that deliberately calls `setsid`/`setpgid` to leave its process group is not covered. `summary.json`
  is written atomically (`tmp` + `os.replace`) only at the end after cleanup.

## Commits

- One logical change per commit; keep unrelated changes apart.
- Subject in English, imperative mood, following the existing history:
  `type(scope): summary`, for example `fix(cockpit): sync the gripper target after grasp actions`.
  Types in use: `feat`, `fix`, `test`, `docs`, `ci`, `build`, `style`, `chore`.
- Explain in the body why the change is needed when it is not obvious from the diff.

## License

By contributing you agree that your contributions are licensed under the MIT License
(see `LICENSE`), except contributions to `kits/*/hardware/`, which are licensed under the
licence in that directory (CERN-OHL-W-2.0 for `kits/recamera-b601dm/hardware/`). Files
listed in `THIRD_PARTY_NOTICES.md` stay under their own licenses.
