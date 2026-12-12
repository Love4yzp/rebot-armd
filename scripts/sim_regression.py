"""Collect and compare local armd simulation regression evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shlex
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "sim/mujoco"
BINARIES = ("test_mock_servo_model", "sim_hello", "test_sim_rt_pins",
            "test_sim_driver_common_contract", "test_tick_extract_golden", "test_ws_replay")
PY_TESTS = ("test_armd_sim", "test_server_commands")
FILTER = " | ".join([f"binary(={name})" for name in BINARIES] +
                    ["(binary(=api) & test(/^diagnostics::/))",
                     "(binary(=armd) & test(/^supervisor::actions::admission_tests::/))"])
REQUIRED = set("""rust/armd::test_ws_replay/replay_corpus_matches_baseline_zero_diff
python/tests.test_armd_sim/test_armd_on_simulator
python/tests.test_armd_sim/test_park_at_home_rests_on_the_supports_and_turns_torque_off
python/tests.test_armd_sim/test_watchdog_on_a_frozen_client_parks_and_turns_torque_off
python/tests.test_server_commands/test_malformed_commands_change_nothing
python/tests.test_server_commands/test_target_only_command_preserves_torque_state
python/tests.test_server_commands/test_j2_j3_rest_on_their_stops_at_home
python/tests.test_server_commands/test_command_requires_session
python/tests.test_server_commands/test_v2_orders_commands_and_attributes_applied_state
python/tests.test_server_commands/test_reconnecting_writer_cannot_inherit_a_delayed_enable""".splitlines())
# Only the existing opt-in benchmarks / manual tests may be absent from the pass set.
IGNORED = set("""armd/jog::content_hash::tests::content_hash_host_timing
armd/policy_runtime::runner::chunking_gate_tests::loads_and_steps_exported_microduck_recamera_bundle_when_present
armd::api/diagnostics::blackbox_cpu_cost
armd::model/chain::gravity_cost
armd::motion/actions::bench_plan
armd::policy/policy_runtime::tract_e2e::bench_largest_model_tract
armd::policy/policy_runtime::tract_e2e::bench_largest_model_rmlp
armd::policy/policy_runtime::tract_e2e::bench_baseline_harness
armd::runtime/tick_load::tick_latency_under_observation_readers_and_cpu_hogs
armd::runtime/tick_load::tick_latency_under_observation_readers_writer_and_cpu_hogs
armd::test_feetech_t2_rt_alloc/regressions::protective_process_exit_disables_without_an_open_release
armd::test_park_settle_noise/report_settle_time_vs_noise
armd::test_rt_c_config/automatic_gravity_comp_exit_default_resting_pose_zero_alloc_executor
armd::test_rt_whole_release_alloc/b3_blocked_torque_transition_failure_zero_alloc
armd::vision/mview_stereo::bench_compute_and_decode
armd::vision/mview_stereo::write_realistic_bundles
armd::vision/mview_stereo::thresholds_on_a_dim_glossy_scene""".splitlines())


def environment():
    env = {k: v for k, v in os.environ.items()
           if not k.startswith(("ARMD_", "REBOT_", "PYTEST_", "NEXTEST_", "CARGO_NEXTEST_"))
           and not (k.startswith("CARGO_TARGET_") and k.endswith("_RUNNER"))
           and k not in {"UV_PYTHON", "CARGO_BUILD_TARGET", "PYTHONPATH", "PYTHONOPTIMIZE", "UV_PROJECT_ENVIRONMENT"}}
    env.update(ARMD_BIND_HOST="127.0.0.1", NO_PROXY="127.0.0.1,localhost",
               no_proxy="127.0.0.1,localhost", PYTEST_DISABLE_PLUGIN_AUTOLOAD="1",
               CARGO_TARGET_DIR=str(ROOT / "target"), CARGO_NET_OFFLINE="true", UV_OFFLINE="1")
    return env


def inputs():
    files = ["Cargo.lock", "sim/mujoco/uv.lock", "kits/recamera-b601dm/profile/rebot-b601dm.json",
             "sim/mujoco/models/rebot_b601dm_scene.xml", "tests/common/sim_bootstrap.rs",
             *[f"sim/mujoco/tests/{name}.py" for name in PY_TESTS],
             *[f"tests/{name}.rs" for name in (*BINARIES[:3], "test_ws_replay")],
             "tests/test_sim_driver_common_contract/main.rs"]
    for pattern in ("tests/ws_replay/*.json", "tests/ws_replay_harness/*.rs",
                    "tests/test_tick_extract_golden/*.rs"):
        paths = sorted(ROOT.glob(pattern))
        if not paths:
            raise ValueError(f"missing inputs: {pattern}")
        files.extend(str(path.relative_to(ROOT)) for path in paths)
    return {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in files}


def results(directory, full):
    passed, ignored = set(), set()
    for filename, prefix in (("nextest.xml", "rust"), ("pytest.xml", "python")):
        root = ET.parse(directory / filename).getroot()
        if root.tag != "testsuites" or not root.findall("testsuite"):
            raise ValueError(f"invalid report: {filename}")
        if any(int(root.get(k, "0")) for k in ("errors", "failures")):
            raise ValueError(f"failed report: {filename}")
        if "tests" in root.attrib and int(root.get("tests")) != len(root.findall("testsuite/testcase")):
            raise ValueError(f"incomplete report: {filename}")
        for suite in root.findall("testsuite"):
            cases = suite.findall("testcase")
            if (int(suite.get("tests", "-1")) != len(cases)
                    or any(int(suite.get(k, "-1")) for k in ("errors", "failures"))
                    or int(suite.get("skipped", "-1")) != len(suite.findall("testcase/skipped"))):
                raise ValueError(f"failed or incomplete suite: {suite.get('name')}")
            for case in cases:
                cls, name = case.get("classname"), case.get("name")
                if not cls or not name:
                    raise ValueError("missing test identity")
                key = f"{prefix}/{cls}/{name}"
                if key in passed or key in ignored:
                    raise ValueError(f"duplicate test: {key}")
                skip = case.find("skipped")
                if any(child.tag not in {"system-out", "system-err", "properties", "skipped"} for child in case):
                    raise ValueError(f"failed or retried test: {key}")
                if skip is None:
                    passed.add(key)
                elif (prefix == "rust" and f"{cls}/{name}" in IGNORED
                      and skip.get("message") == "Skipped: test does not match the run-ignored option"):
                    ignored.add(key)
                else:
                    raise ValueError(f"unexpected skip: {key}")
    groups = [f"rust/armd::{name}/" for name in BINARIES] + ["rust/armd::api/diagnostics::"]
    groups += [f"python/tests.{name}/" for name in PY_TESTS]
    if full:
        groups.append("rust/armd/")
    for group in groups:
        if not any(key.startswith(group) for key in passed):
            raise ValueError(f"empty required group: {group}")
    if REQUIRED - passed:
        raise ValueError(f"missing required tests: {sorted(REQUIRED - passed)}")
    return {"passed": sorted(passed), "ignored": sorted(ignored)}


def baseline(directory, current):
    data = json.loads((directory / "manifest.json").read_text())
    if not isinstance(data, dict) or data.get("success") is not True or "error" in data:
        raise ValueError("baseline did not succeed")
    for key in ("schema", "scope", "inputs"):
        if data.get(key) != current[key]:
            raise ValueError(f"baseline mismatch: {key}")
    previous = results(directory, current["scope"] == "full")
    if data.get("results") != previous:
        raise ValueError("baseline results disagree with JUnit")
    return set(previous["passed"])


def cleanup(proc):
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        for _ in range(20):
            proc.poll()
            time.sleep(0.1)
            os.killpg(proc.pid, 0)
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    proc.wait()


def run(out, label, argv, env, cwd=ROOT, timeout=1800):
    print(f"[{cwd}] {shlex.join(argv)}", flush=True)
    with (out / f"{label}.log").open("x") as log:
        print(f"[{cwd}] {shlex.join(argv)}", file=log, flush=True)
        proc = subprocess.Popen(argv, env=env, cwd=cwd, start_new_session=True,
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            if proc.wait(timeout=timeout):
                raise ValueError(f"{label} exited {proc.returncode}, see {log.name}")
        finally:
            cleanup(proc)


def nextest_config(out):
    source = (ROOT / ".config/nextest.toml").read_text()
    key = 'path = "junit.xml"'
    if source.count(key) != 1:
        raise ValueError("expected one CI JUnit path in .config/nextest.toml")
    config = out / "nextest.toml"
    path = json.dumps(str(out / "nextest.xml"), ensure_ascii=False)
    # Each nextest test owns a separate process group. A simulation daemon
    # may stay alive on TERM after its test exits. Terminate the whole group.
    timeout = 'slow-timeout = { period = "60s", terminate-after = 5 }'
    if source.count(timeout) != 1:
        raise ValueError("expected one CI slow-timeout in .config/nextest.toml")
    source = source.replace(timeout, timeout[:-2] + ', grace-period = "0s" }')
    config.write_text(source.replace(key, f'path = {path}, report-skipped = "ignored"'))
    return config


def collect(out, full, env):
    config = nextest_config(out)
    run(out, "build", ["cargo", "build", "--offline", "--locked", "--features", "testing",
                       "--bin", "armd"], env)
    binary = ROOT / "target/debug/armd"
    env.update(ARMD_BIN=str(binary), ARMD_REPLAY_BIN=str(binary))
    rust = ["cargo", "nextest", "run", "--workspace", "--features", "testing", "--profile",
            "ci", "--offline", "--locked", "--retries", "0", "--config-file", str(config),
            "--user-config-file", "none", "--no-tests", "fail"]
    if not full:
        rust.extend(["-E", FILTER])
    run(out, "nextest", rust, env)
    run(out, "pytest", ["uv", "run", "--offline", "--locked", "pytest", "-q", "-s",
                         *[f"tests/{name}.py" for name in PY_TESTS],
                         f"--junitxml={out / 'pytest.xml'}"], env, SIM, 300)
    report = results(out, full)
    if (ROOT / "src/supervisor/actions/admission_tests.rs").exists() and not any(
            key.startswith("rust/armd/supervisor::actions::admission_tests::") for key in report["passed"]):
        raise ValueError("empty required group: supervisor action admission")
    return report


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", required=True, type=Path)
    cli.add_argument("--baseline", type=Path)
    cli.add_argument("--full", action="store_true")
    cli.add_argument("--test-threads", type=int, metavar="N", help="run nextest with N test threads")
    args = cli.parse_args(argv)
    if args.test_threads is not None and args.test_threads < 1:
        cli.error("--test-threads must be a positive integer")
    out = args.out.absolute()
    try:
        out.mkdir(parents=True, exist_ok=False)
    except OSError as error:
        cli.error(str(error))
    env = environment()
    if args.test_threads is not None:
        env["NEXTEST_TEST_THREADS"] = str(args.test_threads)
    data = {"schema": 1, "scope": "full" if args.full else "focused", "success": False,
            "test_threads": args.test_threads}

    def output(*args):
        return subprocess.check_output(args, env=env, cwd=ROOT, text=True, timeout=20).strip()

    try:
        data.update(head=output("git", "rev-parse", "HEAD"),
                    dirty=bool(output("git", "status", "--porcelain")), inputs=inputs(),
                    versions={"python": platform.python_version(), "cargo": output("cargo", "-V"),
                              "rustc": output("rustc", "-V"), "uv": output("uv", "-V"),
                              "nextest": output("cargo", "nextest", "--version")})
        old = baseline(args.baseline, data) if args.baseline else set()
        data["baseline"] = str(args.baseline.absolute()) if args.baseline else None
        data["results"] = collect(out, args.full, env)
        if data["inputs"] != inputs():
            raise ValueError("inputs changed during run")
        missing = sorted(old.difference(data["results"]["passed"]))
        if missing:
            raise ValueError(f"missing baseline tests: {missing}")
        data["success"] = True
    except (OSError, ValueError, ET.ParseError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        data["error"] = str(error) or type(error).__name__
        print(data["error"], file=sys.stderr)
    finally:
        (out / "manifest.json").write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")
    if data["success"]:
        print(f"{len(data['results']['passed'])} passed, {len(data['results']['ignored'])} ignored")
    return int(not data["success"])


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    sys.exit(main())
