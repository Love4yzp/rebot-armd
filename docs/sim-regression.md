# Local simulation regression

Use a trusted POSIX checkout with Git, Rust, cargo-nextest (tested configuration targets
0.9.152) and uv. Once online, prepare the caches from the repository root with
`cargo fetch --locked` and `(cd sim/mujoco && uv sync --locked)` (Python 3.13+).
Then use a fresh output directory each time. These optional debug settings match
the local build cache.

```sh
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0
uv run --no-project python scripts/sim_regression.py --out /tmp/armd-before
# After changing the implementation
uv run --no-project python scripts/sim_regression.py --out /tmp/armd-after --baseline /tmp/armd-before
uv run --no-project python scripts/sim_regression.py --full --out /tmp/armd-full
uv run --no-project python scripts/tests/sim_regression_test.py
```

Both modes build the local debug daemon with `testing`, run nextest using the CI
profile with zero retries, then run MuJoCo's `test_armd_sim.py` and
`test_server_commands.py`. The child commands use offline locked dependencies.
The default Rust selection covers the mock servo model, UDP hello, simulator RT
pins and driver contract, tick golden tests, WS replay and API diagnostics.
It includes supervisor action admission tests when present.
`--full` selects the entire Rust workspace. Use the same mode on both sides.
The 17 known Rust opt-in tests are recorded separately when reported by nextest.
Any other skip fails. No device or deployment is involved.

Inspect `build.log`, `nextest.log`, `pytest.log`, the two XML reports and
`manifest.json`. Commands stop at the first failing stage. The manifest records
the revision, dirty flag, tool versions, fixed input SHA-256 digests and test IDs.
Keep the baseline directory intact. A comparison requires a successful baseline
with matching inputs and JUnit evidence, and every previously passed test must
still pass. Review fixture or lock changes separately before collecting a new
baseline. New passing IDs are allowed. A local pass does not qualify hardware,
cross builds or cockpit behavior.

For a separate run with limited nextest concurrency, specify a positive integer.

```sh
uv run --no-project python scripts/sim_regression.py --full --test-threads 8 --out /tmp/armd-full-8
```

The runner clears inherited `NEXTEST_*` variables and sets `NEXTEST_TEST_THREADS`
only when requested. The manifest records `test_threads` as the requested count
or `null` for default concurrency. Older baselines without this field remain
comparable. Keep and report any default-concurrency failures even if a limited
run passes.
