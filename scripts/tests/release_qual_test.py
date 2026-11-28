#!/usr/bin/env python3
"""Hermetic self-tests for the 7 W2-QUAL invariants (+ --verify-mutations)."""
from __future__ import annotations

import importlib.util, json, os, shutil, signal, struct, subprocess, sys, tempfile, time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_GIT = shutil.which("git") or "/usr/bin/git"
REAL_DPKG_DEB = shutil.which("dpkg-deb") or "/usr/bin/dpkg-deb"


def _make_minimal_elf64() -> bytes:
    shstrtab = b"\x00.text\x00.shstrtab\x00"
    shoff = (64 + len(shstrtab) + 7) & ~7
    ehdr = struct.pack("<16sHHIQQQIHHHHHH", b"\x7fELF\x02\x01\x01" + b"\x00" * 9, 1, 243, 1, 0, 0, shoff, 0x0005, 64, 0, 0, 64, 3, 2)
    sh = (struct.pack("<IIQQQQIIQQ", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
          + struct.pack("<IIQQQQIIQQ", 1, 1, 0, 0, 64, 0, 0, 0, 1, 0)
          + struct.pack("<IIQQQQIIQQ", 7, 3, 0, 0, 64, len(shstrtab), 0, 0, 1, 0))
    return ehdr + shstrtab + b"\x00" * (shoff - 64 - len(shstrtab)) + sh


def _load_mod(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, str(path))
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _write_exec(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    os.chmod(path, 0o755)


class Fixture:
    """Hermetic git repo + fake toolchain/SDK/SSCMA/cargo/node/builders + real git/dpkg-deb wrappers."""

    def __init__(self, tmp: Path, qual_src: Path) -> None:
        self.tmp, self.repo = tmp, tmp / "repo"
        self.tc, self.sdk, self.sg_sdk, self.sscma = tmp / "tc", tmp / "sdk", tmp / "sg_sdk", tmp / "sscma"
        self.fake_bin, self.ctrl = tmp / "fake_bin", tmp / "ctrl"
        self.ctrl.mkdir(parents=True)
        self.base_elf = tmp / "base.elf"
        self.base_elf.write_bytes(_make_minimal_elf64())

        (self.tc / "lib/gcc/riscv64-unknown-linux-musl/10.2.0/lib64v0p7_xthead/lp64d").mkdir(parents=True)
        (self.tc / "sysroot/lib64v0p7_xthead/lp64d").mkdir(parents=True)
        (self.tc / "sysroot/usr/lib64v0p7_xthead/lp64d").mkdir(parents=True)
        (self.sdk / "rebot").mkdir(parents=True)
        (self.sdk / "rebot/__init__.py").write_text("VERSION = '1'\n", encoding="utf-8")
        self.sg_sdk.mkdir(parents=True)
        self.sscma.mkdir(parents=True)
        self._git(self.sscma, "init", "-q")
        self._git(self.sscma, "config", "user.email", "t@example.com")
        self._git(self.sscma, "config", "user.name", "t")
        (self.sscma / "README.md").write_text("sscma\n", encoding="utf-8")
        (self.sscma / ".gitignore").write_text("components/libwebsockets/prebuilt/\n", encoding="utf-8")
        self._git(self.sscma, "add", ".")
        self._git(self.sscma, "commit", "-q", "-m", "init sscma")
        self.sscma_sha = self._git(self.sscma, "rev-parse", "HEAD")
        (self.sscma / "components/libwebsockets/prebuilt/lib").mkdir(parents=True)
        (self.sscma / "components/libwebsockets/prebuilt/lib/libws.a").write_bytes(b"stub")

        # Real git & dpkg-deb wrappers record child env before exec'ing real binaries
        _write_exec(self.fake_bin / "git", f"""#!/usr/bin/env bash
CTRL="{self.ctrl}"
if [ -f "$CTRL/dump_env" ]; then echo "--- git ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; fi
exec "{REAL_GIT}" "$@"
""")
        _write_exec(self.fake_bin / "dpkg-deb", f"""#!/usr/bin/env bash
CTRL="{self.ctrl}"
if [ -f "$CTRL/dump_env" ]; then echo "--- dpkg-deb ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; fi
exec "{REAL_DPKG_DEB}" "$@"
""")
        _write_exec(self.fake_bin / "docker", f"""#!/usr/bin/env bash
set -euo pipefail
CTRL="{self.ctrl}"
if [ -f "$CTRL/dump_env" ]; then echo "--- docker ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; fi
sub="${{1:-}}"; shift || true
if [ "$sub" = "inspect" ]; then echo "sophgo/tpuc_dev:fake@sha256:1234"; exit 0; fi
if [ "$sub" = "exec" ]; then shift; exec "$@"; fi
exit 1
""")
        real_sysroot = subprocess.check_output(["rustc", "--print", "sysroot"], text=True).strip()
        _write_exec(self.fake_bin / "riscv64-unknown-linux-musl-g++",
                    "#!/usr/bin/env bash\necho 'riscv64-unknown-linux-musl-g++ (Fake 10.2.0)'\n")
        _write_exec(self.fake_bin / "rustc", f"""#!/usr/bin/env bash
if [ "${{1:-}}" = "--print" ] && [ "${{2:-}}" = "sysroot" ]; then echo "{real_sysroot}"; exit 0; fi
echo "rustc 1.97.1 (fake)"
""")
        _write_exec(self.fake_bin / "cargo", f"""#!/usr/bin/env bash
set -euo pipefail
CTRL="{self.ctrl}"
[ -f "$CTRL/dump_env" ] && {{ echo "--- cargo ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; }}
case "${{1:-}}" in
  --version) echo "cargo 1.97.1 (fake)"; exit 0 ;;
  clippy)
    if [ -f "$CTRL/bad_clippy" ]; then echo "no finished marker"; exit 0; fi
    echo "    Finished dev profile [unoptimized] target(s) in 0.10s"; exit 0 ;;
  nextest)
    if [ "${{2:-}}" = "--version" ]; then echo "cargo-nextest 0.9.99"; exit 0; fi
    if printf '%s\\n' "$@" | grep -qx "test_ws_replay"; then
      echo "REPLAY_SUMMARY: binary=armd sessions=2 frames=40 diffs=0"
      if [ -f "$CTRL/bad_replay_second" ]; then
        echo "REPLAY_SUMMARY: binary=armd sessions=2 frames=40 diffs=1"
      fi
      echo "     Summary [   0.200s] 5 tests run: 5 passed, 0 skipped"
      exit 0
    fi
    if printf '%s\\n' "$@" | grep -qx "ci"; then
      mkdir -p "${{CARGO_TARGET_DIR}}/nextest/ci"
      cat > "${{CARGO_TARGET_DIR}}/nextest/ci/junit.xml" <<'XML'
<?xml version="1.0" encoding="UTF-8"?>
<testsuites name="nextest-run" tests="10" skipped="0" failures="0" errors="0"></testsuites>
XML
    fi
    echo "     Summary [   0.100s] 10 tests run: 10 passed, 0 skipped"; exit 0 ;;
  build)
    mkdir -p "${{CARGO_TARGET_DIR}}/debug"
    printf '#!/bin/sh\\nexit 0\\n' > "${{CARGO_TARGET_DIR}}/debug/armd"
    chmod +x "${{CARGO_TARGET_DIR}}/debug/armd"
    exit 0 ;;
  *) echo "    Finished dev profile [unoptimized] target(s) in 0.01s"; exit 0 ;;
esac
""")
        _write_exec(self.fake_bin / "node", f"""#!/usr/bin/env bash
set -euo pipefail
CTRL="{self.ctrl}"
[ -f "$CTRL/dump_env" ] && {{ echo "--- node ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; }}
if [ "${{1:-}}" = "--version" ]; then echo "v20.0.0"; exit 0; fi
exec bash "$1"
""")

        self.repo.mkdir(parents=True)
        (self.repo / "scripts").mkdir(parents=True)
        shutil.copy(qual_src / "release_qual.sh", self.repo / "scripts/release_qual.sh")
        os.chmod(self.repo / "scripts/release_qual.sh", 0o755)
        shutil.copytree(qual_src / "release_qual", self.repo / "scripts/release_qual",
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        (self.repo / "kits/recamera-b601dm/vision").mkdir(parents=True)
        (self.repo / "kits/recamera-b601dm/vision/sscma.lock").write_text(f"commit={self.sscma_sha}\n", encoding="utf-8")
        (self.repo / "kits/recamera-b601dm/packaging/debian").mkdir(parents=True)
        (self.repo / "kits/recamera-b601dm/packaging/debian/control").write_text("Package: rebot-teleop\nVersion: 1.6.2\n", encoding="utf-8")
        (self.repo / "marker.txt").write_text("ADMITTED_CONTENT\n", encoding="utf-8")

        _write_exec(self.repo / "scripts/check_source_limits", f"""#!/usr/bin/env python3
import os, pathlib, subprocess, sys, time
ctrl = pathlib.Path("{self.ctrl}")
if (ctrl / "dump_env").exists():
    with open(ctrl / "env_dump.txt", "a") as fp:
        fp.write("--- check_source_limits ---\\n")
        for k, v in os.environ.items(): fp.write(f"{{k}}={{v}}\\n")
if (ctrl / "mutate_origin").exists():
    orig = pathlib.Path("{self.repo}")
    (orig / "marker.txt").write_text("MUTATED_AFTER_ADMISSION\\n")
    subprocess.run(["{REAL_GIT}", "-C", str(orig), "add", "marker.txt"], check=True)
    subprocess.run(["{REAL_GIT}", "-C", str(orig), "commit", "-q", "-m", "post-admission"], check=True)
if (ctrl / "sleep_and_signal").exists():
    (ctrl / "gate_pid").write_text(str(os.getpid()))
    (ctrl / "gate_started").write_text("1")
    time.sleep(float((ctrl / "sleep_and_signal").read_text().strip()))
if (ctrl / "term_resistant").exists():
    p = subprocess.Popen(["bash", "-c", "trap '' TERM; bash -c 'trap \\"\\" TERM; sleep 60' & echo $! > " + str(ctrl / "gc.pid") + "; sleep 60"])
    (ctrl / "child.pid").write_text(str(p.pid))
    p.wait()
print("source_limits: PASS (checked=5, warn_1501_3000=0, allowlisted_gt3000=0, errors=0, base=stub)")
""")
        _write_exec(self.repo / "tests/test_rpc_error_contract.js", f"""#!/usr/bin/env bash
CTRL="{self.ctrl}"
if [ -f "$CTRL/bad_rpc" ]; then echo "PASS: partial only"; exit 0; fi
echo "PASS: typed RPC errors drive unload fallback and business-error UI; no network misclassification"
echo "PASS: lease_lost reason selects preempted / connection-dropped / released wording"
echo "PASS: workspace refusals (box edges + Park/Home, sweep_budget, max_reach) translate cleanly in zh/en"
echo "PASS: drag-teach outside-workspace banner, inline exit block, and GC_EXIT_OUTSIDE_WORKSPACE strings verified in zh/en"
""")
        _write_exec(self.repo / "tests/test_cockpit_executor_gravity.js",
                    "#!/usr/bin/env bash\necho 'PASS: cockpit hand-guide enables on executor when gravity_comp.supported=true and fails closed on unsupported'\n")
        _write_exec(self.repo / "tests/test_cockpit_lease_playwright.js", f"""#!/usr/bin/env bash
CTRL="{self.ctrl}"
[ -f "$CTRL/dump_env" ] && {{ echo "--- playwright ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; }}
if [ -f "$CTRL/scenario9_only" ] || [ "${{ONLY_OWNER_HONESTY:-0}}" = "1" ]; then
  echo "PASS Scenario 9: owner status verified"
  exit 0
fi
for m in "PASS Scenario 1: ok" "PASS Scenario 2: ok" "PASS Scenario 3: ok" "PASS Scenario 4: ok" \
         "PASS 5(f): ok" "PASS 6(e): ok" "PASS 7(c): ok" "PASS Scenario 8: ok" "PASS Scenario 9: ok" \
         "ALL 9 COCKPIT LEASE & OWNER HONESTY PLAYWRIGHT E2E SCENARIOS PASSED!"; do
  echo "$m"
done
""")
        _write_exec(self.repo / "scripts/build_vision.sh", f"""#!/usr/bin/env bash
set -euo pipefail
OUT_DIR=""
while [ $# -gt 0 ]; do
  case "$1" in --out-dir) OUT_DIR="$2"; shift 2 ;; *) shift ;; esac
done
CTRL="{self.ctrl}"
[ -f "$CTRL/dump_env" ] && {{ echo "--- build_vision ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; }}
mkdir -p "$OUT_DIR"
cp "{self.base_elf}" "$OUT_DIR/rebot-vision"
chmod 0755 "$OUT_DIR/rebot-vision"
""")
        _write_exec(self.repo / "scripts/build_deb.sh", f"""#!/usr/bin/env bash
set -euo pipefail
TARGET_DIR=""; STAGING_DIR=""; OUTPUT_DEB=""; VER=""
while [ $# -gt 0 ]; do
  case "$1" in
    --target-dir) TARGET_DIR="$2"; shift 2 ;;
    --staging-dir) STAGING_DIR="$2"; shift 2 ;;
    --output-deb) OUTPUT_DEB="$2"; shift 2 ;;
    *) VER="$1"; shift ;;
  esac
done
CTRL="{self.ctrl}"
[ -f "$CTRL/dump_env" ] && {{ echo "--- build_deb ---" >> "$CTRL/env_dump.txt"; env >> "$CTRL/env_dump.txt"; }}
ROOT="$(cd "$(dirname "${{BASH_SOURCE[0]}}")/.." && pwd)"
cp "$ROOT/marker.txt" "$CTRL/seen_marker.txt"
if [ -f "$CTRL/zero_exit_no_deb" ]; then exit 0; fi
STAMP_OBJ="$(printf '%s' "${{RUSTFLAGS:-}}" | sed -n 's/.*-C link-arg=\\([^ ]*\\).*/\\1/p')"
BIN="$TARGET_DIR/riscv64gc-unknown-linux-musl/release/armd"
mkdir -p "$(dirname "$BIN")" "$STAGING_DIR/DEBIAN" "$STAGING_DIR/usr/bin"
if [ -f "$CTRL/wrong_stamp" ]; then cp "{self.base_elf}" "$BIN"; else cp "$STAMP_OBJ" "$BIN"; fi
chmod 0755 "$BIN"
cp "$BIN" "$STAGING_DIR/usr/bin/armd"
cp "$REBOT_VISION_BIN" "$STAGING_DIR/usr/bin/rebot-vision"
chmod 0755 "$STAGING_DIR/usr/bin/armd" "$STAGING_DIR/usr/bin/rebot-vision"
cat > "$STAGING_DIR/DEBIAN/control" <<EOF
Package: rebot-teleop
Version: $VER
Architecture: riscv64
Maintainer: Test <t@example.com>
Description: fixture
EOF
mkdir -p "$(dirname "$OUTPUT_DEB")"
dpkg-deb -Zgzip --root-owner-group --build "$STAGING_DIR" "$OUTPUT_DEB" >/dev/null
if [ -f "$CTRL/corrupt_compiler_out" ]; then : > "$BIN"; fi
""")
        self._git(self.repo, "init", "-q")
        self._git(self.repo, "config", "user.email", "t@example.com")
        self._git(self.repo, "config", "user.name", "t")
        self._git(self.repo, "add", ".")
        self._git(self.repo, "commit", "-q", "-m", "fixture init")
        self.init_sha = self._git(self.repo, "rev-parse", "HEAD")

    @staticmethod
    def _git(repo: Path, *args: str) -> str:
        return subprocess.check_output([REAL_GIT, "-C", str(repo), *args], text=True).strip()

    def base_env(self, extra: Optional[Dict[str, str]] = None) -> Dict[str, str]:
        env = {"PATH": f"{self.fake_bin}:{os.environ.get('PATH', '/usr/bin:/bin')}",
               "HOME": os.environ.get("HOME", str(self.tmp)), "RECAMERA_TOOLCHAIN": str(self.tc),
               "REBOT_SDK_DIR": str(self.sdk), "SG200X_SDK_PATH": str(self.sg_sdk), "SSCMA_ROOT": str(self.sscma)}
        if extra: env.update(extra)
        return env

    def run_qual(self, args: List[str], *, env: Optional[Dict[str, str]] = None, cwd: Optional[Path] = None) -> subprocess.CompletedProcess:
        return subprocess.run([str(self.repo / "scripts/release_qual.sh"), *args], cwd=cwd or self.tmp,
                              env=self.base_env(env), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)


def test_1_dirty_and_post_admission(qual_src: Path) -> None:
    with tempfile.TemporaryDirectory() as td:
        fx = Fixture(Path(td), qual_src)
        (fx.repo / "untracked.tmp").write_text("x\n", encoding="utf-8")
        r_dirty = fx.run_qual(["local", "--rc", "t1d", "--evidence-dir", str(fx.tmp / "ev_dirty")])
        assert r_dirty.returncode != 0 and not (fx.tmp / "ev_dirty/summary.json").exists(), f"dirty repo was not refused: {r_dirty.stderr}"
        (fx.repo / "untracked.tmp").unlink()

        (fx.ctrl / "mutate_origin").write_text("1", encoding="utf-8")
        ev = fx.tmp / "ev_ok"
        r_ok = fx.run_qual(["local", "--rc", "t1", "--evidence-dir", str(ev)])
        assert r_ok.returncode == 0, f"clean run failed: {r_ok.stdout}\n{r_ok.stderr}"
        summary = json.loads((ev / "summary.json").read_text())
        assert summary["overall_pass"] is True and summary["git"]["sha"] == fx.init_sha
        assert (fx.ctrl / "seen_marker.txt").read_text().strip() == "ADMITTED_CONTENT"
        assert fx._git(fx.repo, "rev-parse", "HEAD") != fx.init_sha


def test_2_seeded_deb_zero_exit_and_stamp_mismatch(qual_src: Path) -> None:
    with tempfile.TemporaryDirectory() as td:
        fx = Fixture(Path(td), qual_src)
        (fx.repo / "dist").mkdir(exist_ok=True)
        (fx.repo / "dist/rebot-teleop_1.6.2-t2_riscv64.deb").write_bytes(b"STALE_SEEDED_DEB")
        fx._git(fx.repo, "add", "dist"); fx._git(fx.repo, "commit", "-q", "-m", "seed dist deb")
        (fx.ctrl / "zero_exit_no_deb").write_text("1", encoding="utf-8")
        ev1 = fx.tmp / "ev_seed"
        r1 = fx.run_qual(["local", "--rc", "t2", "--evidence-dir", str(ev1)])
        assert r1.returncode != 0 and json.loads((ev1 / "summary.json").read_text())["overall_pass"] is False, "seeded/no-output deb not refused"
        (fx.ctrl / "zero_exit_no_deb").unlink()

        (fx.ctrl / "wrong_stamp").write_text("1", encoding="utf-8")
        ev2 = fx.tmp / "ev_stamp"
        r2 = fx.run_qual(["local", "--rc", "t2s", "--evidence-dir", str(ev2)])
        s2 = json.loads((ev2 / "summary.json").read_text())
        assert r2.returncode != 0 and s2["overall_pass"] is False, f"wrong stamp was not refused: rc={r2.returncode} overall_pass={s2['overall_pass']}"


def test_3_bypass_env_vars_blocked(qual_src: Path) -> None:
    with tempfile.TemporaryDirectory() as td:
        fx = Fixture(Path(td), qual_src)
        (fx.ctrl / "dump_env").write_text("1", encoding="utf-8")
        poison = {
            "ONLY_OWNER_HONESTY": "1", "REBOT_VISION_PUBLISH_PREBUILT": "/tmp/poison_prebuilt",
            "REBOT_VISION_BIN": "/tmp/poison_vision", "REBOT_VISION_ALLOW_UNPINNED": "1",
            "RUSTFLAGS": "-C opt-level=0 --poison", "CARGO_ENCODED_RUSTFLAGS": "poison_encoded",
            "ARMD_REPLAY_BIN": "/tmp/poison_replay", "ARMD_BIN": "/tmp/poison_armd",
            "GIT_DIR": "/tmp/poison_git_dir", "GIT_WORK_TREE": "/tmp/poison_git_wt",
            "GIT_CONFIG_PARAMETERS": "'poison=1'", "DOCKER_CONFIG": "/tmp/poison_docker_cfg",
            "DOCKER_CONTEXT": "poison_ctx",
        }
        ev = fx.tmp / "ev_env"
        r = fx.run_qual(["local", "--rc", "t3", "--evidence-dir", str(ev)], env=poison)
        dumped = (fx.ctrl / "env_dump.txt").read_text() if (fx.ctrl / "env_dump.txt").exists() else ""
        # Verify real subprocess wrappers ran and received ZERO bypass/GIT_*/DOCKER_* vars
        assert "--- git ---" in dumped, "real git wrapper did not execute"
        for forbidden in ("ONLY_OWNER_HONESTY=", "REBOT_VISION_PUBLISH_PREBUILT=", "REBOT_VISION_ALLOW_UNPINNED=",
                          "CARGO_ENCODED_RUSTFLAGS=", "ARMD_REPLAY_BIN=", "/tmp/poison_vision", "/tmp/poison_armd",
                          "--poison", "GIT_DIR=", "GIT_WORK_TREE=", "GIT_CONFIG_PARAMETERS=", "DOCKER_CONFIG=", "DOCKER_CONTEXT="):
            assert forbidden not in dumped, f"bypass env leaked to real child subprocess: {forbidden}"
        assert "--- dpkg-deb ---" in dumped, "real dpkg-deb wrapper did not execute"
        assert r.returncode == 0, f"run failed under poisoned parent env: {r.stdout}\n{r.stderr}"

        # Docker mode must refuse DOCKER_HOST before launching docker
        r_dh = fx.run_qual(["local", "--rc", "t3d", "--evidence-dir", str(fx.tmp / "ev_dh")],
                           env={"RECAMERA_DOCKER": "fake_docker", "DOCKER_HOST": "tcp://127.0.0.1:2375",
                                "SSCMA_ROOT": str(fx.sscma), "SG200X_SDK_PATH": str(fx.sg_sdk)})
        assert r_dh.returncode == 2 and "DOCKER_HOST" in r_dh.stderr, f"DOCKER_HOST was not refused: rc={r_dh.returncode} err={r_dh.stderr}"


def test_4_missing_gate_and_completion_markers(qual_src: Path) -> None:
    with tempfile.TemporaryDirectory() as td:
        fx = Fixture(Path(td), qual_src)
        # 4a: Scenario-9-only Playwright -> FAIL
        (fx.ctrl / "scenario9_only").write_text("1", encoding="utf-8")
        ev = fx.tmp / "ev_s9"
        r = fx.run_qual(["local", "--rc", "t4a", "--evidence-dir", str(ev)])
        s = json.loads((ev / "summary.json").read_text())
        assert r.returncode != 0 and s["overall_pass"] is False, f"scenario-9-only Playwright was not refused: rc={r.returncode}"
        (fx.ctrl / "scenario9_only").unlink()

        # 4b: ws_replay with second REPLAY_SUMMARY diffs=1 + clippy missing Finished + rpc missing final PASS -> all FAIL
        for flag in ("bad_replay_second", "bad_clippy", "bad_rpc"):
            (fx.ctrl / flag).write_text("1", encoding="utf-8")
        ev2 = fx.tmp / "ev_markers"
        r2 = fx.run_qual(["local", "--rc", "t4b", "--evidence-dir", str(ev2)])
        s2 = json.loads((ev2 / "summary.json").read_text())
        by_name = {g["name"]: g for g in s2["gates"]}
        assert r2.returncode != 0 and s2["overall_pass"] is False
        assert by_name["ws_replay"]["pass"] is False, "ws_replay accepted diffs=1 second REPLAY_SUMMARY line"
        assert by_name["clippy"]["pass"] is False, "clippy accepted exit 0 without Finished marker"
        assert by_name["cockpit_rpc_error"]["pass"] is False, "cockpit_rpc_error accepted exit 0 without final PASS line"

        # 4c: Missing gate record -> overall_pass False
        sup = _load_mod(qual_src / "release_qual/supervisor.py", "sup_t4")
        meta = Path(td) / "meta_missing"; meta.mkdir()
        for g in sup.FIXED_LOCAL_GATES:
            if g != "clippy":
                (meta / f"{g}.json").write_text(json.dumps({"name": g, "status": "PASS", "pass": True, "cleanup_verified": True}))
        s3 = sup.build_summary({"rc": "t4", "run_id": "r1", "deb_version": "1.6.2", "timestamp_utc": "now", "git": {}},
                               meta, Path(td), True, "", True, "")
        assert s3["overall_pass"] is False and s3["gates_failed"] == 1


def test_5_digest_failure_and_empty_digest(qual_src: Path) -> None:
    art = _load_mod(qual_src / "release_qual/artifacts.py", "art_t5")
    for bad in ("", "abc", "0" * 63, "G" * 64):
        try:
            art.validate_hex(bad, "sha256")
            raise AssertionError(f"validate_hex accepted {bad!r}")
        except ValueError:
            pass
    with tempfile.TemporaryDirectory() as td:
        fx = Fixture(Path(td), qual_src)
        (fx.ctrl / "corrupt_compiler_out").write_text("1", encoding="utf-8")
        ev = fx.tmp / "ev_empty"
        r = fx.run_qual(["local", "--rc", "t5", "--evidence-dir", str(ev)])
        s = json.loads((ev / "summary.json").read_text())
        assert r.returncode != 0 and s["overall_pass"] is False and s["build_artifacts_ok"] is False


def test_6_lock_busy_and_sigkilled_supervisor_marker(qual_src: Path) -> None:
    with tempfile.TemporaryDirectory() as td:
        fx = Fixture(Path(td), qual_src)
        # 6a: Concurrent invocation with different --evidence-root busy before preflight
        (fx.ctrl / "sleep_and_signal").write_text("3.0", encoding="utf-8")
        p1 = subprocess.Popen([str(fx.repo / "scripts/release_qual.sh"), "local", "--rc", "t6a",
                               "--evidence-root", str(fx.tmp / "root_a")],
                              cwd=fx.tmp, env=fx.base_env(), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            for _ in range(100):
                if (fx.ctrl / "gate_started").exists(): break
                time.sleep(0.05)
            assert (fx.ctrl / "gate_started").exists(), "run 1 did not start"
            bad_env = {"PATH": fx.base_env()["PATH"], "HOME": fx.base_env()["HOME"]}
            r2 = subprocess.run([str(fx.repo / "scripts/release_qual.sh"), "local", "--rc", "t6b",
                                 "--evidence-root", str(fx.tmp / "root_b")],
                                cwd=fx.tmp, env=bad_env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            assert r2.returncode == 3 and "lock held" in r2.stderr.lower(), f"expected lock busy before preflight: rc={r2.returncode} err={r2.stderr}"
            assert not (fx.tmp / "root_b").exists(), "busy run created evidence root"
        finally:
            p1.wait(timeout=30)
        assert p1.returncode == 0
        marker = fx.repo / ".git/release_qual_local.active"
        assert not marker.exists(), "clean run left active marker behind"

        # 6b: Real child supervisor killed by SIGKILL mid-gate -> marker persists with run_id + PGID and blocks next run
        (fx.ctrl / "gate_started").unlink(); (fx.ctrl / "gate_pid").unlink()
        (fx.ctrl / "sleep_and_signal").write_text("30.0", encoding="utf-8")
        p_kill = subprocess.Popen([str(fx.repo / "scripts/release_qual.sh"), "local", "--rc", "t6k",
                                   "--evidence-root", str(fx.tmp / "root_k")],
                                  cwd=fx.tmp, env=fx.base_env(), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        gate_pid = 0
        try:
            for _ in range(100):
                if (fx.ctrl / "gate_pid").exists(): break
                time.sleep(0.05)
            assert (fx.ctrl / "gate_pid").exists(), "gate did not start before SIGKILL"
            gate_pid = int((fx.ctrl / "gate_pid").read_text().strip())
            os.kill(p_kill.pid, signal.SIGKILL)
            krc = p_kill.wait(timeout=10)
            assert krc == -signal.SIGKILL, f"expected -SIGKILL, got {krc}"
            assert marker.is_file(), "SIGKILLed supervisor left no active marker"
            mdata = json.loads(marker.read_text(encoding="utf-8"))
            assert mdata.get("run_id") and gate_pid in mdata.get("pgids", []), f"marker missing run_id/gate pgid: {mdata}"
            # Next invocation (different evidence root) must refuse due to present marker
            r_next = fx.run_qual(["local", "--rc", "t6n", "--evidence-root", str(fx.tmp / "root_n")])
            assert r_next.returncode == 3 and "marker present" in r_next.stderr.lower(), f"post-SIGKILL run was not refused: rc={r_next.returncode} err={r_next.stderr}"
            assert not (fx.tmp / "root_n").exists(), "refused post-SIGKILL run created evidence root"
        finally:
            if gate_pid:
                try: os.killpg(gate_pid, signal.SIGKILL)
                except ProcessLookupError: pass


def _pid_alive(pid: int) -> bool:
    try: os.kill(pid, 0); return True
    except ProcessLookupError: return False


def test_7_sigint_and_deadline_term_resistant_no_survivor(qual_src: Path) -> None:
    with tempfile.TemporaryDirectory() as td:
        fx = Fixture(Path(td), qual_src)
        (fx.ctrl / "term_resistant").write_text("1", encoding="utf-8")
        ev_to = fx.tmp / "ev_to"
        r_to = fx.run_qual(["local", "--rc", "t7a", "--evidence-dir", str(ev_to), "--gate-timeout", "0.8", "--grace-seconds", "0.3"])
        cpid, gpid = int((fx.ctrl / "child.pid").read_text()), int((fx.ctrl / "gc.pid").read_text())
        try:
            assert r_to.returncode != 0 and json.loads((ev_to / "summary.json").read_text())["overall_pass"] is False
            time.sleep(0.1)
            assert not _pid_alive(cpid) and not _pid_alive(gpid), f"survivors after deadline: child={cpid} gc={gpid}"
        finally:
            for pid in (cpid, gpid):
                try: os.kill(pid, signal.SIGKILL)
                except ProcessLookupError: pass

        (fx.ctrl / "child.pid").unlink(); (fx.ctrl / "gc.pid").unlink()
        ev_int = fx.tmp / "ev_int"
        p = subprocess.Popen([str(fx.repo / "scripts/release_qual.sh"), "local", "--rc", "t7b",
                              "--evidence-dir", str(ev_int), "--grace-seconds", "0.3"],
                             cwd=fx.tmp, env=fx.base_env(), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        for _ in range(100):
            if (fx.ctrl / "gc.pid").exists() and (fx.ctrl / "child.pid").exists(): break
            time.sleep(0.05)
        cpid2, gpid2 = int((fx.ctrl / "child.pid").read_text()), int((fx.ctrl / "gc.pid").read_text())
        try:
            p.send_signal(signal.SIGINT)
            rc = p.wait(timeout=15)
            time.sleep(0.1)
            assert rc == 130, f"expected exit 130 on SIGINT, got {rc}"
            assert not (ev_int / "summary.json").exists(), "interrupted run must not write summary.json"
            assert not _pid_alive(cpid2) and not _pid_alive(gpid2), f"survivors after SIGINT: child={cpid2} gc={gpid2}"
        finally:
            for pid in (cpid2, gpid2):
                try: os.kill(pid, signal.SIGKILL)
                except ProcessLookupError: pass


TESTS: List[Tuple[str, Callable[[Path], None], Tuple[str, str, str]]] = [
    ("1_dirty_and_post_admission", test_1_dirty_and_post_admission,
     ("release_qual/supervisor.py", 'if dirty := run_probe(["git", "-C", str(self.repo_root), "status", "--porcelain=v1", "--untracked-files=all", "--ignore-submodules=none"], env=penv):',
      'if False and (dirty := ""):')),
    ("2_seeded_deb_and_stamp", test_2_seeded_deb_zero_exit_and_stamp_mismatch,
     ("release_qual/artifacts.py", 'if read_elf_qual_stamp(ext_armd) != (commit, run_id) or read_elf_qual_stamp(ext_vision) != (commit, run_id):',
      'if False:')),
    ("3_bypass_env_blocked", test_3_bypass_env_vars_blocked,
     ("release_qual/supervisor.py", 'env = {k: self.caller_env[k] for k in BASE_ENV_ALLOWLIST if k in self.caller_env}',
      'env = dict(self.caller_env)')),
    ("4_missing_gate_and_markers", test_4_missing_gate_and_completion_markers,
     ("release_qual/supervisor.py", 'if not r_lines or not all(WS_REPLAY_RE.match(ln) for ln in r_lines):',
      'if not any(WS_REPLAY_RE.match(ln) for ln in r_lines):')),
    ("5_digest_failure_empty", test_5_digest_failure_and_empty_digest,
     ("release_qual/artifacts.py", 'if not isinstance(digest, str) or not pat.match(digest):',
      'if False:')),
    ("6_lock_busy_and_sigkill_marker", test_6_lock_busy_and_sigkilled_supervisor_marker,
     ("release_qual/supervisor.py", 'self._write_active_marker("in_progress")',
      'pass')),
    ("7_sigint_and_deadline_kill", test_7_sigint_and_deadline_term_resistant_no_survivor,
     ("release_qual/supervisor.py", 'for sig, wait_s in ((signal.SIGTERM, self.args.grace_seconds), (signal.SIGKILL, 2.0)):',
      'for sig, wait_s in ((signal.SIGTERM, self.args.grace_seconds),):')),
]


def main() -> int:
    verify_mut = "--verify-mutations" in sys.argv[1:]
    qual_src = REPO_ROOT / "scripts"
    for name, fn, _ in TESTS:
        fn(qual_src)
        print(f"PASS: test_{name}")
    if verify_mut:
        for name, fn, (rel, old, new) in TESTS:
            with tempfile.TemporaryDirectory() as td:
                mut_root = Path(td) / "scripts"; mut_root.mkdir()
                shutil.copy(qual_src / "release_qual.sh", mut_root / "release_qual.sh")
                os.chmod(mut_root / "release_qual.sh", 0o755)
                shutil.copytree(qual_src / "release_qual", mut_root / "release_qual",
                                ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
                target = mut_root / rel
                src = target.read_text(encoding="utf-8")
                assert old in src, f"mutation target not found in {rel}: {old}"
                target.write_text(src.replace(old, new, 1), encoding="utf-8")
                failed = False
                try:
                    fn(mut_root)
                except AssertionError as exc:
                    failed = True
                    print(f"MUTATION_DETECTED: test_{name} failed as expected ({str(exc)[:100]})")
                assert failed, f"MUTATION ESCAPED: test_{name} passed despite mutation in {rel}"
    print(f"release_qual_test: all {len(TESTS)} tests passed" + (" + 7/7 mutations detected" if verify_mut else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
