#!/usr/bin/env python3
"""Local RC qualification supervisor (Python 3 stdlib only).

Threat model: maintainer's accidental mistakes on a trusted local Linux host.
No cgroups: each gate runs in its own session/process group (`setsid`); a
descendant that deliberately leaves the group via setsid/setpgid is not covered.
"""
from __future__ import annotations

import argparse, datetime, fcntl, glob, json, os, platform, re, secrets, shutil, signal, subprocess, sys, time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import artifacts  # noqa: E402

FIXED_LOCAL_GATES: Tuple[str, ...] = (
    "check_source_limits", "cockpit_rpc_error", "cockpit_executor_gravity", "clippy", "check_riscv64",
    "check_wasm32", "ws_replay", "alloc_lock", "nextest_ci", "cockpit_lease_playwright", "build_deb",
)
BASE_ENV_ALLOWLIST: Tuple[str, ...] = (
    "PATH", "HOME", "USER", "LOGNAME", "LANG", "LC_ALL", "TZ", "TERM",
    "XDG_CACHE_HOME", "XDG_CONFIG_HOME", "XDG_RUNTIME_DIR", "RUSTUP_HOME", "CARGO_HOME", "SSL_CERT_FILE", "SSL_CERT_DIR",
)
PLAYWRIGHT_MARKERS: Tuple[str, ...] = (
    "PASS Scenario 1:", "PASS Scenario 2:", "PASS Scenario 3:", "PASS Scenario 4:",
    "PASS 5(f):", "PASS 6(e):", "PASS 7(c):", "PASS Scenario 8:", "PASS Scenario 9:",
    "ALL 9 COCKPIT LEASE & OWNER HONESTY PLAYWRIGHT E2E SCENARIOS PASSED!",
)
WS_REPLAY_RE = re.compile(r"^REPLAY_SUMMARY:\s+binary=\S+\s+sessions=\d+\s+frames=\d+\s+diffs=0\s*$")
DEFAULT_EVIDENCE_ROOT = "/home/harvest/project/_scratch/hw-evidence/qual"


def atomic_write_json(path: Path, payload: Dict[str, object]) -> None:
    tmp = path.parent / f".{path.name}.tmp.{os.getpid()}"
    tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def resolve_host_path(inv_dir: Path, raw: str) -> Path:
    p = Path(raw)
    return p.resolve() if p.is_absolute() else (inv_dir / p).resolve()


def run_probe(cmd: Sequence[str], *, cwd: Optional[Path] = None, env: Optional[Dict[str, str]] = None) -> str:
    proc = subprocess.run(cmd, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if proc.returncode != 0:
        raise RuntimeError(f"probe failed ({' '.join(cmd)}): {proc.stderr.strip() or proc.stdout.strip()}")
    return proc.stdout.strip()


def pgid_has_live_procs(pgid: int) -> bool:
    for entry in os.listdir("/proc"):
        if entry.isdigit():
            try:
                stat = Path(f"/proc/{entry}/stat").read_text(encoding="utf-8", errors="ignore")
                rp = stat.rfind(")")
                fields = stat[rp + 2 :].split() if rp != -1 else []
                if len(fields) >= 3 and fields[0] != "Z" and int(fields[2]) == pgid:
                    return True
            except OSError:
                pass
    try:
        os.killpg(pgid, 0); return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def validate_gate_log(gate: str, log_path: Path) -> Tuple[bool, str, str]:
    lines = [ln.strip() for ln in log_path.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()]
    summary = lines[-1] if lines else ""
    if gate == "ws_replay":
        m = [ln for ln in lines if WS_REPLAY_RE.match(ln)]
        return (True, "", m[0]) if len(m) == 1 else (False, f"expected 1 REPLAY_SUMMARY diffs=0, got {len(m)}", summary)
    if gate == "cockpit_lease_playwright":
        missing = [m for m in PLAYWRIGHT_MARKERS if not any(m in ln for ln in lines)]
        if missing:
            return False, f"missing Playwright scenario markers: {', '.join(missing[:3])}", summary
        return True, "", next((ln for ln in reversed(lines) if PLAYWRIGHT_MARKERS[-1] in ln), summary)
    if gate == "check_source_limits":
        m = [ln for ln in lines if "source_limits: PASS" in ln]
        return (True, "", m[-1]) if m else (False, "missing 'source_limits: PASS' line", summary)
    return True, "", summary


def build_summary(params: Dict[str, object], meta_dir: Path, ev_dir: Path, art_ok: bool, art_err: str, clean_ok: bool, clean_err: str) -> Dict[str, object]:
    gates, present = [], (sorted(p.stem for p in meta_dir.glob("*.json")) if meta_dir.is_dir() else [])
    for name in FIXED_LOCAL_GATES:
        rec, p = None, meta_dir / f"{name}.json"
        if p.is_file():
            try:
                data = json.loads(p.read_text(encoding="utf-8"))
                if isinstance(data, dict) and data.get("name") == name:
                    rec = data
            except Exception:
                pass
        gates.append(rec or {"name": name, "status": "FAIL", "pass": False, "missing": True, "exit_code": None,
                             "duration_s": 0, "cleanup_verified": False, "log_file": None, "summary_line": "missing gate result"})
    passed = sum(1 for g in gates if g.get("pass") is True and g.get("cleanup_verified") is True)
    exact = set(present) == set(FIXED_LOCAL_GATES) and len(present) == len(FIXED_LOCAL_GATES)
    return {"mode": "local", "rc": params["rc"], "run_id": params["run_id"], "deb_version": params["deb_version"],
            "timestamp_utc": params["timestamp_utc"], "evidence_dir": str(ev_dir),
            "overall_pass": exact and passed == len(FIXED_LOCAL_GATES) and art_ok and clean_ok,
            "expected_gates": list(FIXED_LOCAL_GATES), "gates_total": len(gates), "gates_passed": passed,
            "gates_failed": len(gates) - passed, "build_artifacts_ok": art_ok, "build_artifact_error": art_err or None,
            "cleanup_ok": clean_ok, "cleanup_error": clean_err or None, "git": params["git"],
            "artifacts": params.get("artifacts", {}), "gates": gates}


class LocalQualSupervisor:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args, self.repo_root, self.inv_dir = args, Path(args.repo_root).resolve(), Path(args.invocation_dir).resolve()
        self.caller_env, self.interrupted_sig, self.lock_fd = dict(os.environ), None, None
        self.dirty_marker = self.work_dir = self.checkout_dir = None
        self.container_work = self.docker_name = None

    def _base_env(self, extra: Optional[Dict[str, str]] = None) -> Dict[str, str]:
        env = {k: self.caller_env[k] for k in BASE_ENV_ALLOWLIST if k in self.caller_env}
        if self.work_dir is not None:
            env["TMPDIR"] = str(self.work_dir / "tmp")
        if extra:
            env.update(extra)
        return env

    def _mark_dirty(self, reason: str) -> None:
        if self.dirty_marker is not None:
            self.dirty_marker.write_text(f"{datetime.datetime.now(datetime.timezone.utc).isoformat()} {reason}\n", encoding="utf-8")

    def _terminate_pgid(self, proc: subprocess.Popen, pgid: int) -> bool:
        for sig, wait_s in ((signal.SIGTERM, self.args.grace_seconds), (signal.SIGKILL, 2.0)):
            end = time.monotonic() + wait_s
            while True:
                try: os.killpg(pgid, sig)
                except ProcessLookupError: pass
                if proc.poll() is not None and not pgid_has_live_procs(pgid):
                    return True
                if time.monotonic() >= end: break
                time.sleep(0.05)
        return proc.poll() is not None and not pgid_has_live_procs(pgid)

    def _run_managed(self, cmd: Sequence[str], cwd: Path, env: Dict[str, str], log_fp, deadline: float) -> Tuple[int, bool, bool]:
        if self.interrupted_sig is not None:
            return 128 + self.interrupted_sig, False, True
        proc = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=log_fp, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True, close_fds=True)
        to, rc = False, 1
        try:
            while True:
                if (ret := proc.poll()) is not None: rc = ret; break
                if self.interrupted_sig is not None: rc = 128 + self.interrupted_sig; break
                if time.monotonic() >= deadline: to, rc = True, 124; break
                time.sleep(0.05)
        finally:
            clean = True if (proc.poll() is not None and not pgid_has_live_procs(proc.pid)) else self._terminate_pgid(proc, proc.pid)
            if not clean: self._mark_dirty(f"process group {proc.pid} not empty after SIGKILL")
        return rc, to, clean

    def _acquire_lock(self) -> None:
        raw = run_probe(["git", "-C", str(self.repo_root), "rev-parse", "--git-dir"])
        git_admin = Path(raw) if os.path.isabs(raw) else (self.repo_root / raw).resolve()
        lock_path, self.dirty_marker = git_admin / "release_qual_local.lock", git_admin / "release_qual_local.dirty"
        fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(fd); raise SystemExit(f"Error: another release_qual.sh local run is active (lock held: {lock_path})")
        self.lock_fd = fd
        if self.dirty_marker.exists():
            raise SystemExit(f"Error: previous run left unverified process cleanup ({self.dirty_marker}): {self.dirty_marker.read_text(errors='replace').strip()}")

    def _probe_vision(self, lock_sha: str) -> Dict[str, object]:
        self.docker_name = self.caller_env.get("RECAMERA_DOCKER", "").strip() or None
        sscma_raw = self.caller_env.get("SSCMA_ROOT", "").strip()
        if not sscma_raw: raise ValueError("SSCMA_ROOT is required")
        # C1: --ignore-submodules=all because spark's sscma-rebot-vision has an uninitialized submodule alternate.
        if self.docker_name:
            rr = self.caller_env.get("RECAMERA_ROOT", "/recamera")
            gcc, sdk = self.caller_env.get("RECAMERA_GCC", f"{rr}/host-tools/gcc/riscv64-linux-musl-x86_64/bin"), self.caller_env.get("SG200X_SDK_PATH", f"{rr}/sg2002_recamera_emmc")
            if not all(v.startswith("/") for v in (sscma_raw, gcc, sdk)): raise ValueError("container paths must be absolute")
            denv = self._base_env({k: self.caller_env[k] for k in ("DOCKER_HOST", "DOCKER_CONFIG") if k in self.caller_env})
            dimg = run_probe(["docker", "inspect", "--format", "{{.Config.Image}}@{{.Image}}", self.docker_name], env=denv)
            out = run_probe(["docker", "exec", self.docker_name, "bash", "-c",
                             'set -euo pipefail; test -d "$3" && test -d "$1/components/libwebsockets/prebuilt"; git -c safe.directory=* -C "$1" rev-parse --verify HEAD^{commit}; '
                             'st="$(git -c safe.directory=* -C "$1" status --porcelain=v1 --untracked-files=all --ignore-submodules=all)"; test -z "$st" || { echo "SSCMA dirty: $st" >&2; exit 1; }; '
                             'PATH="$2:$PATH" riscv64-unknown-linux-musl-g++ --version | head -n1', "_", sscma_raw, gcc, sdk], env=denv).splitlines()
            head, cfg = artifacts.validate_hex(out[0], "commit"), {"mode": "docker", "docker_container": self.docker_name, "docker_image": dimg, "recamera_gcc": gcc, "sg200x_sdk_path": sdk, "sscma_root": sscma_raw, "vision_gxx": out[1]}
        else:
            sg_raw = self.caller_env.get("SG200X_SDK_PATH", "").strip()
            if not sg_raw: raise ValueError("SG200X_SDK_PATH is required when RECAMERA_DOCKER is unset")
            sg_p, sp = resolve_host_path(self.inv_dir, sg_raw), resolve_host_path(self.inv_dir, sscma_raw)
            if not sg_p.is_dir() or not (sp / "components/libwebsockets/prebuilt").is_dir(): raise ValueError(f"missing SG200X_SDK_PATH or SSCMA prebuilt: {sg_p}, {sp}")
            head = artifacts.validate_hex(run_probe(["git", "-c", "safe.directory=*", "-C", str(sp), "rev-parse", "--verify", "HEAD^{commit}"]), "commit")
            if st := run_probe(["git", "-c", "safe.directory=*", "-C", str(sp), "status", "--porcelain=v1", "--untracked-files=all", "--ignore-submodules=all"]):
                raise ValueError(f"SSCMA_ROOT is dirty:\n{st}")
            gxx = shutil.which("riscv64-unknown-linux-musl-g++", path=self.caller_env.get("PATH", ""))
            if not gxx: raise ValueError("riscv64-unknown-linux-musl-g++ not found in PATH")
            cfg = {"mode": "host", "docker_container": None, "docker_image": None, "recamera_gcc": str(Path(gxx).parent),
                   "sg200x_sdk_path": str(sg_p), "sscma_root": str(sp), "vision_gxx": run_probe([gxx, "--version"]).splitlines()[0]}
        if head != lock_sha: raise ValueError(f"SSCMA_ROOT HEAD ({head}) != sscma.lock ({lock_sha})")
        return {**cfg, "sscma_lock_commit": lock_sha, "sscma_head": head, "sscma_clean_policy": "--ignore-submodules=all"}

    def _preflight(self, run_id: str, ts_utc: str) -> Dict[str, object]:
        commit = artifacts.validate_hex(run_probe(["git", "-C", str(self.repo_root), "rev-parse", "--verify", "HEAD^{commit}"]), "commit")
        if dirty := run_probe(["git", "-C", str(self.repo_root), "status", "--porcelain=v1", "--untracked-files=all", "--ignore-submodules=none"]):
            raise ValueError(f"worktree is not clean:\n{dirty}")
        branch = subprocess.run(["git", "-C", str(self.repo_root), "branch", "--show-current"], stdout=subprocess.PIPE, text=True, check=True).stdout.strip() or "detached"
        tc_raw = self.caller_env.get("RECAMERA_TOOLCHAIN") or self.caller_env.get("REC_TOOLCHAIN") or self.caller_env.get("RISCV_SYSROOT") or ""
        tc_path = resolve_host_path(self.inv_dir, tc_raw) if tc_raw else Path("")
        gcc_libs = sorted(glob.glob(f"{tc_path}/lib/gcc/riscv64-unknown-linux-musl/*/lib64v0p7_xthead/lp64d")) if tc_raw else []
        lib1, lib2 = tc_path / "sysroot/lib64v0p7_xthead/lp64d", tc_path / "sysroot/usr/lib64v0p7_xthead/lp64d"
        if not tc_raw or any(c.isspace() for c in str(tc_path)) or not gcc_libs or not lib1.is_dir() or not lib2.is_dir():
            raise ValueError(f"invalid or missing RECAMERA_TOOLCHAIN: {tc_raw!r}")
        sdk_raw = self.caller_env.get("REBOT_SDK_DIR", "")
        sdk_path = resolve_host_path(self.inv_dir, sdk_raw) if sdk_raw else Path("")
        if not sdk_raw or not (sdk_path / "rebot").is_dir(): raise ValueError(f"REBOT_SDK_DIR missing rebot/: {sdk_raw!r}")
        lock_vals = [ln.split("=", 1)[1].strip() for ln in (self.repo_root / "kits/recamera-b601dm/vision/sscma.lock").read_text(encoding="utf-8").splitlines() if ln.startswith("commit=")]
        vcfg, penv = self._probe_vision(artifacts.validate_hex(lock_vals[0] if lock_vals else "", "commit")), self._base_env()
        ctrl = (self.repo_root / "kits/recamera-b601dm/packaging/debian/control").read_text(encoding="utf-8").splitlines()
        base_ver = next((ln.split()[1] for ln in ctrl if ln.startswith("Version:")), "0.0.0")
        deb_ver = self.args.version or (self.args.rc if re.match(r"^\d+\.\d+", self.args.rc) else f"{base_ver}-{self.args.rc}")
        models_raw = self.caller_env.get("REBOT_MODELS_DIR", "")
        return {
            "rc": self.args.rc, "run_id": run_id, "deb_version": deb_ver, "timestamp_utc": ts_utc, "repo_root": str(self.repo_root),
            "host": {"system": platform.system(), "machine": platform.machine(), "release": platform.release()},
            "git": {"sha": commit, "short_sha": commit[:8], "branch": branch, "dirty": False},
            "toolchain": {"rustc": run_probe(["rustc", "--version"], env=penv), "cargo": run_probe(["cargo", "--version"], env=penv),
                          "nextest": run_probe(["cargo", "nextest", "--version"], env=penv).splitlines()[0], "node": run_probe(["node", "--version"], env=penv),
                          "dpkg_deb": run_probe(["dpkg-deb", "--version"], env=penv).splitlines()[0], "objcopy": artifacts.find_objcopy(run_probe(["rustc", "--print", "sysroot"], env=penv))},
            "linker": {"toolchain_root": str(tc_path), "gcc_lib_dir": gcc_libs[0], "sysroot_lib1": str(lib1), "sysroot_lib2": str(lib2)},
            "sdk": {"rebot_sdk_dir": str(sdk_path), "rebot_models_dir": str(resolve_host_path(self.inv_dir, models_raw)) if models_raw else None},
            "vision": vcfg, "artifacts": {},
        }

    def _create_evidence_dir(self, ts_utc: str) -> Path:
        if self.args.evidence_dir:
            ev = resolve_host_path(self.inv_dir, self.args.evidence_dir); ev.parent.mkdir(parents=True, exist_ok=True); os.mkdir(ev); return ev
        root = resolve_host_path(self.inv_dir, self.args.evidence_root); root.mkdir(parents=True, exist_ok=True)
        for _ in range(16):
            try: cand = root / f"realarm-{self.args.rc}-{ts_utc}-{secrets.token_hex(4)}"; os.mkdir(cand); return cand
            except FileExistsError: pass
        raise RuntimeError(f"failed to create unique evidence dir under {root}")

    def _cleanup_container(self, denv: Dict[str, str]) -> bool:
        if not self.docker_name or not self.container_work: return True
        cwork, grace = self.container_work, max(1, int(self.args.grace_seconds))
        res = subprocess.run(["docker", "exec", self.docker_name, "bash", "-c",
                              'set -u; W="$1"; G="$2"; if [ -f "$W/cpgid" ]; then P="$(cat "$W/cpgid")"; kill -TERM -- "-$P" 2>/dev/null || true; '
                              'for _ in $(seq 1 $((G*10))); do ps -o stat= -g "$P" 2>/dev/null | grep -qv "^Z" || break; sleep 0.1; done; '
                              'kill -KILL -- "-$P" 2>/dev/null || true; sleep 0.2; ps -o stat= -g "$P" 2>/dev/null | grep -qv "^Z" && exit 1; fi; rm -rf -- "$W"; test ! -e "$W"',
                              "_", cwork, str(grace)], env=denv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=grace + 30)
        self.container_work = None
        if res.returncode != 0: self._mark_dirty(f"container cleanup failed for {cwork}"); return False
        return True

    def _build_vision(self, vcfg: Dict[str, object], run_id: str, bdir: Path, log_fp, deadline: float) -> Tuple[int, bool, bool]:
        assert self.checkout_dir is not None
        raw_vis = bdir / "vision/rebot-vision"
        if vcfg["mode"] == "docker":
            denv = self._base_env({k: self.caller_env[k] for k in ("DOCKER_HOST", "DOCKER_CONFIG") if k in self.caller_env})
            cwork = f"/tmp/rebot-qual-vision-{run_id}"; self.container_work = cwork
            run_probe(["docker", "exec", str(vcfg["docker_container"]), "mkdir", "-p", f"{cwork}/repo/scripts", f"{cwork}/repo/kits/recamera-b601dm", f"{cwork}/out"], env=denv)
            for rel in ("scripts/build_vision.sh", "kits/recamera-b601dm/vision"):
                subprocess.run(["docker", "cp", str(self.checkout_dir / rel), f"{vcfg['docker_container']}:{cwork}/repo/{rel}"], check=True, env=denv)
            rc, to, clean = self._run_managed([
                "docker", "exec", str(vcfg["docker_container"]), "bash", "-c",
                'set -euo pipefail; W="$1"; S="$2"; SHA="$3"; GCC="$4"; SDK="$5"; setsid bash -c \'echo "$$" > "$1/cpgid"; '
                'git -c safe.directory=* clone -q --no-hardlinks --no-checkout "$2" "$1/sscma"; git -c safe.directory=* -C "$1/sscma" checkout -q --detach "$3"; '
                'cp -a "$2/components/libwebsockets/prebuilt" "$1/sscma/components/libwebsockets/prebuilt"; unset RECAMERA_DOCKER REBOT_VISION_PUBLISH_PREBUILT REBOT_VISION_ALLOW_UNPINNED; '
                'export PATH="$4:$PATH" SG200X_SDK_PATH="$5" SSCMA_ROOT="$1/sscma"; exec "$1/repo/scripts/build_vision.sh" --out-dir "$1/out"\' _ "$W" "$S" "$SHA" "$GCC" "$SDK"',
                "_", cwork, str(vcfg["sscma_root"]), str(vcfg["sscma_lock_commit"]), str(vcfg["recamera_gcc"]), str(vcfg["sg200x_sdk_path"]),
            ], self.checkout_dir, denv, log_fp, deadline)
            if rc == 0 and clean:
                raw_vis.parent.mkdir(parents=True, exist_ok=True)
                subprocess.run(["docker", "cp", "-L", f"{vcfg['docker_container']}:{cwork}/out/rebot-vision", str(raw_vis)], check=True, env=denv)
            return rc, to, self._cleanup_container(denv) and clean
        snap = bdir / "sscma_snap"
        run_probe(["git", "-c", "safe.directory=*", "clone", "-q", "--no-hardlinks", "--no-checkout", str(vcfg["sscma_root"]), str(snap)])
        run_probe(["git", "-c", "safe.directory=*", "-C", str(snap), "checkout", "-q", "--detach", str(vcfg["sscma_lock_commit"])])
        shutil.copytree(Path(str(vcfg["sscma_root"])) / "components/libwebsockets/prebuilt", snap / "components/libwebsockets/prebuilt")
        vcfg["sscma_prebuilt_sha256"] = artifacts.tree_sha256(snap / "components/libwebsockets/prebuilt")
        return self._run_managed([str(self.checkout_dir / "scripts/build_vision.sh"), "--out-dir", str(bdir / "vision")], self.checkout_dir,
                                 self._base_env({"SG200X_SDK_PATH": str(vcfg["sg200x_sdk_path"]), "SSCMA_ROOT": str(snap)}), log_fp, deadline)

    def _run_build_deb_gate(self, params: Dict[str, object], ev_dir: Path, log_path: Path, deadline: float) -> Tuple[int, bool, bool, Dict[str, object]]:
        assert self.work_dir is not None and self.checkout_dir is not None
        bdir, commit, run_id, deb_ver = self.work_dir / "build", str(params["git"]["sha"]), str(params["run_id"]), str(params["deb_version"])
        linker, sdk, stamped_vis = params["linker"], params["sdk"], bdir / "vision_stamped/rebot-vision"
        with log_path.open("w", encoding="utf-8") as log_fp:
            rc, to, clean = self._build_vision(params["vision"], run_id, bdir, log_fp, deadline)
            if rc != 0 or not clean: return rc or 1, to, clean, {}
            resolved_vis = (bdir / "vision/rebot-vision").resolve()
            if not resolved_vis.is_relative_to(bdir / "vision"): raise ValueError(f"vision output escaped build dir: {resolved_vis}")
            artifacts.stamp_elf_copy(resolved_vis, stamped_vis, commit, run_id, str(params["toolchain"]["objcopy"]))
            stamp_obj = artifacts.write_qual_stamp_obj(bdir / "qual_stamp.o", commit, run_id)
            if any(c.isspace() for c in str(stamp_obj)): raise ValueError(f"evidence path cannot contain whitespace: {stamp_obj}")
            eff_rf = f"-C linker=rust-lld -C target-feature=+crt-static -L {linker['gcc_lib_dir']} -L {linker['sysroot_lib1']} -L {linker['sysroot_lib2']} -C link-arg={stamp_obj}"
            linker["effective_rustflags"], sdk_snap = eff_rf, bdir / "sdk_snap"
            shutil.copytree(Path(sdk["rebot_sdk_dir"]) / "rebot", sdk_snap / "rebot", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
            sdk["rebot_tree_sha256"] = artifacts.tree_sha256(sdk_snap / "rebot", skip_pycache=True)
            deb_name = f"rebot-teleop_{deb_ver}_riscv64.deb"; (bdir / "out_raw").mkdir(parents=True, exist_ok=True)
            deb_env = self._base_env({"CARGO_PROFILE_DEV_DEBUG": "0", "RUSTFLAGS": eff_rf, "RECAMERA_TOOLCHAIN": linker["toolchain_root"],
                                      "REBOT_SDK_DIR": str(sdk_snap), "REBOT_VISION_BIN": str(stamped_vis), "REBOT_MODELS_DIR": sdk["rebot_models_dir"] or str(bdir / "models-cache")})
            rc, to, clean = self._run_managed([str(self.checkout_dir / "scripts/build_deb.sh"), "--target-dir", str(bdir / "cargo_deb"),
                                               "--staging-dir", str(bdir / "staging"), "--output-deb", str(bdir / "out_raw" / deb_name), deb_ver],
                                              self.checkout_dir, deb_env, log_fp, deadline)
            if rc != 0 or not clean: return rc or 1, to, clean, {}
        return 0, False, True, artifacts.verify_and_publish_deb(bdir / "out_raw", bdir / "out", ev_dir, bdir, deb_name, deb_ver, commit, run_id,
                                                                bdir / "cargo_deb/riscv64gc-unknown-linux-musl/release/armd", stamped_vis)

    def _run_gate(self, gate: str, params: Dict[str, object], ev_dir: Path, meta_dir: Path) -> Tuple[bool, Dict[str, object], str]:
        assert self.work_dir is not None and self.checkout_dir is not None
        log_path = ev_dir / (f"{gate}.log" if gate == "build_deb" else f"gate_{gate}.log")
        start, deadline = time.monotonic(), time.monotonic() + self.args.gate_timeout
        cenv = self._base_env({"CARGO_TARGET_DIR": str(self.work_dir / "build/cargo_gates"), "CARGO_PROFILE_DEV_DEBUG": "0"})
        art_dict, art_err, rc, to, clean, note = {}, "", 0, False, True, ""
        try:
            if gate == "build_deb":
                rc, to, clean, art_dict = self._run_build_deb_gate(params, ev_dir, log_path, deadline)
                if rc != 0: art_err = "build_deb timed out" if to else f"build_deb failed (exit {rc})"
            elif gate == "cockpit_lease_playwright":
                with log_path.open("w", encoding="utf-8") as log_fp:
                    rc, to, clean = self._run_managed(["cargo", "build", "--bin", "armd", "--locked"], self.checkout_dir, cenv, log_fp, deadline)
                    armd_bin = self.work_dir / "build/cargo_gates/debug/armd"
                    if rc == 0 and clean and not armd_bin.is_file(): rc, note = 1, f"missing built armd binary: {armd_bin}"
                    elif rc == 0 and clean:
                        pw = {"ARMD_BIN": str(armd_bin), "SHOT_DIR": str(ev_dir / "cockpit_lease_shots"), **{k: self.caller_env[k] for k in ("CHROME", "PLAYWRIGHT_BROWSERS_PATH") if k in self.caller_env}}
                        rc, to, clean = self._run_managed(["node", str(self.checkout_dir / "tests/test_cockpit_lease_playwright.js")], self.checkout_dir, self._base_env(pw), log_fp, deadline)
            else:
                lcmd = [sys.executable, str(self.checkout_dir / "scripts/check_source_limits")] + (["--base", self.args.check_source_limits_base] if self.args.check_source_limits_base else [])
                specs = {"check_source_limits": (lcmd, self._base_env()), "cockpit_rpc_error": (["node", str(self.checkout_dir / "tests/test_rpc_error_contract.js")], self._base_env()),
                         "cockpit_executor_gravity": (["node", str(self.checkout_dir / "tests/test_cockpit_executor_gravity.js")], self._base_env()),
                         "clippy": (["cargo", "clippy", "--all-targets", "--locked", "--", "-D", "warnings"], cenv), "check_riscv64": (["cargo", "check", "--target", "riscv64gc-unknown-linux-musl"], cenv),
                         "check_wasm32": (["cargo", "check", "--target", "wasm32-unknown-unknown", "--lib", "--no-default-features"], cenv),
                         "ws_replay": (["cargo", "nextest", "run", "--test", "test_ws_replay", "--no-capture"], cenv), "alloc_lock": (["cargo", "nextest", "run", "-E", "binary(/alloc|lock/)"], cenv),
                         "nextest_ci": (["cargo", "nextest", "run", "--workspace", "--profile", "ci", "-j", str(self.args.jobs)], cenv)}
                with log_path.open("w", encoding="utf-8") as log_fp:
                    rc, to, clean = self._run_managed(specs[gate][0], self.checkout_dir, specs[gate][1], log_fp, deadline)
        except Exception as exc:
            rc, note = 1, str(exc)
            if gate == "build_deb": art_err = str(exc)
        ok, sline = (rc == 0 and clean and self.interrupted_sig is None), ""
        if log_path.is_file():
            vok, vreason, sline = validate_gate_log(gate, log_path)
            if ok and not vok: ok, rc, note = False, 1, vreason
        rec = {"name": gate, "status": "PASS" if ok else "FAIL", "pass": ok, "exit_code": rc, "timed_out": to, "cleanup_verified": clean,
               "duration_s": round(time.monotonic() - start, 2), "log_file": log_path.name, "summary_line": note or (f"gate timed out after {self.args.gate_timeout}s" if to else sline)}
        if self.interrupted_sig is None: atomic_write_json(meta_dir / f"{gate}.json", rec)
        return ok, art_dict, art_err

    def _cleanup_workdir(self) -> Tuple[bool, str]:
        errs: List[str] = []
        if self.checkout_dir is not None and self.checkout_dir.exists():
            res = subprocess.run(["git", "-C", str(self.repo_root), "worktree", "remove", "--force", str(self.checkout_dir)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            if res.returncode != 0 or self.checkout_dir.exists(): errs.append(f"worktree remove failed: {res.stderr.strip()}")
        if self.work_dir is not None and self.work_dir.exists():
            try: shutil.rmtree(self.work_dir)
            except OSError as exc: errs.append(f"work_dir remove failed: {exc}")
        return not errs, "; ".join(errs)

    def run(self) -> int:
        signal.signal(signal.SIGINT, lambda s, _f: setattr(self, "interrupted_sig", s))
        signal.signal(signal.SIGTERM, lambda s, _f: setattr(self, "interrupted_sig", s))
        self._acquire_lock()
        try:
            ts_utc = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            run_id = f"{ts_utc}-{os.getpid()}-{secrets.token_hex(4)}"
            params = self._preflight(run_id, ts_utc)
            ev_dir = self._create_evidence_dir(ts_utc)
            self.work_dir, self.checkout_dir, meta_dir = ev_dir / "_work", ev_dir / "_work/checkout", ev_dir / ".gate_meta"
            for sub in (self.work_dir / "tmp", self.work_dir / "build", meta_dir): sub.mkdir(parents=True, exist_ok=True)
            run_probe(["git", "-C", str(self.repo_root), "worktree", "add", "--detach", str(self.checkout_dir), str(params["git"]["sha"])])
            print(f"[release_qual] run_id={run_id} commit={params['git']['short_sha']} version={params['deb_version']} evidence={ev_dir}", flush=True)
            art_ok, art_err = False, "build_deb gate did not run"
            for gate in FIXED_LOCAL_GATES:
                if self.interrupted_sig is not None: break
                ok, art_dict, aerr = self._run_gate(gate, params, ev_dir, meta_dir)
                if gate == "build_deb":
                    art_ok, art_err = ok and bool(art_dict), aerr
                    if art_dict: params["artifacts"] = art_dict
                print(f"[release_qual] gate {gate:26s} {'PASS' if ok else 'FAIL'}", flush=True)
            clean_ok, clean_err = self._cleanup_workdir()
            atomic_write_json(ev_dir / "build_params.json", params)
            if self.interrupted_sig is not None: shutil.rmtree(meta_dir, ignore_errors=True); return 128 + self.interrupted_sig
            summary = build_summary(params, meta_dir, ev_dir, art_ok, art_err, clean_ok, clean_err)
            shutil.rmtree(meta_dir, ignore_errors=True)
            atomic_write_json(ev_dir / "summary.json", summary)
            print(f"[release_qual] Summary ({'PASS' if summary['overall_pass'] else 'FAIL'}): {summary['gates_passed']}/{summary['gates_total']} passed -> {ev_dir / 'summary.json'}", flush=True)
            return 0 if summary["overall_pass"] else 1
        except (ValueError, RuntimeError, FileExistsError) as exc:
            print(f"Error: {exc}", file=sys.stderr); return 2
        finally:
            if self.work_dir is not None and self.work_dir.exists(): self._cleanup_workdir()
            if self.lock_fd is not None: os.close(self.lock_fd); self.lock_fd = None


def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog="scripts/release_qual.sh", description="Local RC qualification runner (device: not yet available).")
    p.add_argument("--repo-root", required=True, help=argparse.SUPPRESS); p.add_argument("--invocation-dir", required=True, help=argparse.SUPPRESS)
    sub = p.add_subparsers(dest="subcmd")
    loc = sub.add_parser("local", help="Run fixed local qualification gates and deb packaging")
    loc.add_argument("--rc", default="dev"); loc.add_argument("--version", default="")
    loc.add_argument("--evidence-root", default=os.environ.get("RELEASE_QUAL_EVIDENCE_ROOT", DEFAULT_EVIDENCE_ROOT))
    loc.add_argument("--evidence-dir", default=""); loc.add_argument("--jobs", "-j", type=int, default=int(os.environ.get("RELEASE_QUAL_JOBS", "8")))
    loc.add_argument("--gate-timeout", type=float, default=1800.0); loc.add_argument("--grace-seconds", type=float, default=5.0)
    loc.add_argument("--check-source-limits-base", default="")
    sub.add_parser("device", help="Not yet available")
    args = p.parse_args(argv)
    if args.subcmd == "device": print("Error: device subcommand is not yet available", file=sys.stderr); raise SystemExit(2)
    if args.subcmd != "local": p.print_help(sys.stderr); raise SystemExit(2)
    return args


def main(argv: Optional[Sequence[str]] = None) -> int:
    try: return LocalQualSupervisor(parse_args(sys.argv[1:] if argv is None else argv)).run()
    except SystemExit as exc:
        if isinstance(exc.code, str):
            print(exc.code, file=sys.stderr)
            return 3 if "lock held" in exc.code or "unverified process cleanup" in exc.code else 2
        return int(exc.code) if isinstance(exc.code, int) else 1


if __name__ == "__main__":
    sys.exit(main())
