"""Exercise the runner with synthetic JUnit files, without building or moving anything."""
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import time
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import sim_regression as runner


def reports(out, extra=False):
    rust = [(f"armd::{binary}", "ok") for binary in runner.BINARIES]
    rust.append(("armd::api", "diagnostics::ok"))
    if extra:
        rust.append(("armd::api", "diagnostics::extra"))
    python = []
    for key in sorted(runner.REQUIRED):
        lang, cls, name = key.split("/")
        (rust if lang == "rust" else python).append((cls, name))
    for filename, tests in (("nextest.xml", rust), ("pytest.xml", python)):
        root = ET.Element("testsuites")
        suite = ET.SubElement(root, "testsuite", tests=str(len(tests)), errors="0",
                              failures="0", skipped="0")
        for cls, name in tests:
            ET.SubElement(suite, "testcase", classname=cls, name=name)
        ET.ElementTree(root).write(out / filename)
    return runner.results(out, False)


class RegressionTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.base = self.root / "base"
        self.base.mkdir()
        self.data = dict(schema=1, inputs=runner.inputs(), scope="focused", success=True,
                         results=reports(self.base, extra=True))
        self.manifest = self.base / "manifest.json"
        self.manifest.write_text(json.dumps(self.data))

    def test_missing_group_and_wrong_diagnostics(self):
        path = self.base / "nextest.xml"
        xml = path.read_text()
        for source in ("armd::sim_hello", "diagnostics::"):
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, "empty required"):
                path.write_text(xml.replace(source, "other"))
                runner.results(self.base, False)

    def test_required_cases_cannot_disappear_in_nonempty_groups(self):
        for filename, case in (("nextest.xml", "replay_corpus_matches_baseline_zero_diff"),
                               ("pytest.xml", "test_armd_on_simulator")):
            reports(self.base)
            path = self.base / filename
            path.write_text(path.read_text().replace(case, "renamed"))
            with self.subTest(case=case), self.assertRaisesRegex(ValueError, "missing required"):
                runner.results(self.base, False)

    def test_bad_case(self):
        path = self.base / "pytest.xml"
        for tag in ("failure", "error", "skipped", "flakyFailure"):
            reports(self.base)
            tree = ET.parse(path)
            ET.SubElement(tree.find(".//testcase"), tag)
            if tag == "skipped":
                tree.find("testsuite").set("skipped", "1")
            tree.write(path)
            with self.subTest(tag=tag), self.assertRaises(ValueError):
                runner.results(self.base, False)

    def test_ignored_is_never_a_pass(self):
        path = self.base / "nextest.xml"
        tree = ET.parse(path)
        suite = tree.find("testsuite")
        suite.set("tests", str(len(suite) + 1))
        suite.set("skipped", "1")
        case = ET.SubElement(suite, "testcase", classname="armd::api", name="diagnostics::blackbox_cpu_cost")
        ET.SubElement(case, "skipped", message="Skipped: test does not match the run-ignored option")
        tree.write(path)
        results = runner.results(self.base, False)
        self.assertEqual(results["ignored"], ["rust/armd::api/diagnostics::blackbox_cpu_cost"])
        self.assertEqual(results["passed"], self.data["results"]["passed"])
        case.set("name", "diagnostics::new_skip")
        tree.write(path)
        with self.assertRaisesRegex(ValueError, "unexpected skip"):
            runner.results(self.base, False)

    def test_inconsistent_report_and_duplicate_id(self):
        path = self.base / "nextest.xml"
        for attr in ("failures", "tests"):
            tree = ET.parse(path)
            tree.getroot().set(attr, "1")
            tree.write(path)
            with self.assertRaises(ValueError):
                runner.results(self.base, False)
            reports(self.base, extra=True)
        path.write_text(path.read_text().replace("diagnostics::extra", "diagnostics::ok"))
        with self.assertRaisesRegex(ValueError, "duplicate test"):
            runner.results(self.base, False)

    def test_incompatible_baseline(self):
        for change in (dict(success=False), dict(inputs={}), dict(scope="full"),
                       dict(results={}), dict(schema=0)):
            self.manifest.write_text(json.dumps(dict(self.data, **change)))
            with self.subTest(change=change), self.assertRaises(ValueError):
                runner.baseline(self.base, self.data)
        self.manifest.write_text("{")
        with self.assertRaises(ValueError):
            runner.baseline(self.base, self.data)

    def test_removed_case_in_nonempty_group(self):
        out = self.root / "new"
        with patch.object(runner, "collect", side_effect=lambda d, *_: reports(d)), \
                patch.object(subprocess, "check_output", return_value="version"), \
                contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(runner.main(["--out", str(out), "--baseline", str(self.base),
                                          "--test-threads", "3"]), 1)
        data = json.loads((out / "manifest.json").read_text())
        self.assertFalse(data["success"])
        self.assertEqual(data["test_threads"], 3)
        self.assertIn("rust/armd::api/diagnostics::extra", data["error"])

    def test_thread_selection_with_legacy_baseline(self):
        for count in (None, 8):
            out = self.root / str(count)
            args = ["--out", str(out), "--baseline", str(self.base)]
            if count is not None:
                args.extend(["--test-threads", str(count)])
            with self.subTest(count=count), patch.dict(os.environ, NEXTEST_TEST_THREADS="99"), \
                    patch.object(subprocess, "check_output", return_value="version"), \
                    patch.object(runner, "collect", return_value=self.data["results"]) as collect, \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(runner.main(args), 0)
                env = collect.call_args.args[2]
                self.assertEqual(env.get("NEXTEST_TEST_THREADS"), str(count) if count else None)
                data = json.loads((out / "manifest.json").read_text())
                self.assertTrue(data["success"])
                self.assertEqual(data["test_threads"], count)

    def test_invalid_test_threads(self):
        out = self.root / "invalid"
        for value in ("0", "-1", "1.5", "abc"):
            with self.subTest(value=value), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    runner.main(["--out", str(out), "--test-threads", value])
                self.assertEqual(error.exception.code, 2)
                self.assertFalse(out.exists())

    def test_old_directory(self):
        before = self.manifest.read_bytes()
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            runner.main(["--out", str(self.base)])
        self.assertEqual(error.exception.code, 2)
        self.assertEqual(before, self.manifest.read_bytes())

    def test_external_filters_and_hosts(self):
        poison = dict(REBOT_HOST="remote", ARMD_BIND_HOST="remote", ARMD_BIN="foreign",
                      UV_PYTHON="/foreign", CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_RUNNER="foreign",
                      PYTEST_ADDOPTS="-k nothing", NEXTEST_RETRIES="2", NEXTEST_FILTER_EXPR="none()")
        with patch.dict(os.environ, poison):
            env = runner.environment()
        self.assertEqual(env["ARMD_BIND_HOST"], "127.0.0.1")
        self.assertFalse((poison.keys() - {"ARMD_BIND_HOST"}) & env.keys())

    @unittest.skipUnless(shutil.which("cargo-nextest"), "requires cargo-nextest")
    def test_nextest_stops_separate_group_with_term_resistant_child(self):
        # A temporary Rust test exits on TERM while its child traps TERM.
        # Exercise the installed nextest's group handling, not a mock.
        d = self.root
        (d / "Cargo.toml").write_text(
            '[package]\nname="group-probe"\nversion="0.1.0"\nedition="2021"\n[workspace]\n')
        (d / "src").mkdir()
        (d / "src/lib.rs").write_text(r"""
#[test]
fn probe() {
    let mut child = std::process::Command::new("sh").args(["-c",
        "trap '' TERM; i=0; while [ $i -lt 200 ]; do echo alive >> pulse; sleep .05; i=$((i+1)); done"
    ]).spawn().unwrap();
    let _ = child.wait();
}
""")
        config = runner.nextest_config(d)
        # Drop overrides and filters referencing binaries outside the probe.
        ci = config.read_text().split("[profile.ci]", 1)[1].split("\n[", 1)[0]
        config.write_text("[profile.ci]" + ci)
        env = dict(runner.environment(), CARGO_TARGET_DIR=str(d / "target"))
        args = ["cargo", "nextest", "run", "--offline", "--profile", "ci",
                "--config-file", str(config), "--user-config-file", "none"]
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                runner.run(d, "prepare", ["cargo", "nextest", "list", *args[3:]], env, d, 30)
                self.assertIn("probe", (d / "prepare.log").read_text())
                with self.assertRaises(subprocess.TimeoutExpired):
                    runner.run(d, "nextest", args, env, d, 3)
                pulse = d / "pulse"
                size = pulse.stat().st_size
                self.assertLess(size, 200 * len(b"alive\n"))
                self.assertGreater(size, 0)
                time.sleep(0.25)
                self.assertEqual(size, pulse.stat().st_size)
            except Exception as error:
                self.fail(f"{error}: " + "\n".join(p.read_text() for p in d.glob("*.log")))

    def test_timeout_stops_process(self):
        pid = self.root / "pid"
        code = f"import os,time; open({str(pid)!r}, 'w').write(str(os.getpid())); time.sleep(30)"
        with self.assertRaises(subprocess.TimeoutExpired), contextlib.redirect_stdout(io.StringIO()):
            runner.run(self.root, "timeout", [sys.executable, "-c", code], runner.environment(), timeout=1)
        with self.assertRaises(ProcessLookupError):
            os.kill(int(pid.read_text()), 0)


if __name__ == "__main__":
    unittest.main()
