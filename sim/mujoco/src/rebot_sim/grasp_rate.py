"""MuJoCo camera-grasp success-rate baseline harness (single-view runs).

Evaluates three single-view grasp strategies on paired seeds across four realistic shapes:
  - shapes: bottle (Ø65x200 mm), cup (upright_cup Ø80x95 mm), box (50x50x120 mm), banana (lying curved)
  - runs:
      * top_down:   legacy vertical top-down grasp (`strategy: "legacy"`)
      * adaptive:   adaptive single-view (`strategy: "adaptive"`)
      * chord_only: sim-only chord-only (`ARMD_SIM_CHORD_ONLY=1` + `strategy: "adaptive"`,
                    normal admission; no admissible chord counts as failure)

Success criterion: intended object held by both jaws, off the table, and lifted > 50 mm above
its resting height continuously for 1.0 s in the simulator.
"""
from __future__ import annotations

import argparse
import collections
import concurrent.futures
import fcntl
import json
import math
import os
import queue
import random
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

# Import rebot_sim before mujoco so MUJOCO_GL defaults cleanly on headless Linux.
from rebot_sim.camera import DETECTION_SIZE, CameraMount, project_points
from rebot_sim.model import Indexer, load_model

import mujoco
import numpy as np
from websockets.sync.client import connect

REPO = Path(__file__).resolve().parents[4]
PROFILE = REPO / "kits" / "recamera-b601dm" / "profile" / "rebot-b601dm.json"
MESA_EGL = Path("/usr/share/glvnd/egl_vendor.d/50_mesa.json")

# Benchmark shape name -> (rebot_sim.scene kind, detection label)
BENCHMARK_SHAPES: dict[str, tuple[str, str]] = {
    "bottle": ("bottle", "bottle"),
    "cup": ("upright_cup", "cup"),
    "box": ("box", "box"),
    "banana": ("banana", "banana"),
}
# Nominal graspable cross-section width (m) per benchmark shape (for width-margin reporting).
SHAPE_NOMINAL_WIDTH_M: dict[str, float] = {
    "bottle": 0.065,
    "cup": 0.080,
    "box": 0.050,
    "banana": 0.034,
}
# Conservative radial inset (m) inside the empty-evidence top-down IK boundary so rotated
# silhouettes (especially curved lying banana) stay strictly inside the reachable region.
SHAPE_REACH_MARGIN_M: dict[str, float] = {
    "bottle": 0.005,
    "cup": 0.005,
    "box": 0.005,
    "banana": 0.010,
}
RUN_TYPES: tuple[str, ...] = ("top_down", "adaptive", "chord_only")
VARIANTS: tuple[str, ...] = ("single_view", "oracle_height", "multiview")
ORACLE_HEIGHT_HALF_WINDOW_M = 0.005
PLACEMENT_X_MIN_M = 0.22
PLACEMENT_Y_HALF_M = 0.14
PLACEMENT_R_MIN_M = 0.22
PROBE_R_MIN_M = 0.18
PROBE_R_MAX_M = 0.36
PROBE_AZIMUTH_CHECK_DEG: tuple[float, ...] = (-30.0, 0.0, 30.0)
FORBIDDEN_PORTS = frozenset({18765, 18001, 18990})
MIN_PORT = 19000
HOLD_LIFT_THRESHOLD_M = 0.05
HOLD_DURATION_S = 1.0
HOLD_POLL_S = 0.1
DEFAULT_MOUNT_ROT_DEG = 0.0
DEFAULT_MOUNT_TILT_DEG = -38.0
SCAN_J2_RAD = -1.25
SCAN_J3_RAD = -2.05
WILSON_Z_95 = 1.959963984540054


@dataclass
class TrialResult:
    run_type: str
    shape: str
    scene_kind: str
    seed: int
    object_xy: list[float]
    object_yaw_rad: float
    route_selected: str
    outcome_code: str
    success: bool
    holding: bool
    dry_run_reachable: bool
    dry_run_code: str | None
    selected_candidate_id: str | None
    approach_class: str | None
    tilt_deg: float | None
    rejection_codes: dict[str, int]
    min_lifted_m: float | None
    hold_ok_samples: int
    hold_samples: int
    armd_state: str | None
    armd_holding: bool | None
    elapsed_s: float
    note: str | None = None
    variant: str = "single_view"
    height_evidence_m: list[float] | None = None
    opening_reserve_m: float | None = None
    measurement_ref: str | None = None
    evidence_from: str | None = None
    multiview_fallback_reason: str | None = None


_PORT_LOCK = threading.Lock()
_GLOBAL_USED_PORTS: set[int] = set()


def alloc_port(
    kind: int = socket.SOCK_STREAM,
    used: set[int] | None = None,
    min_port: int = MIN_PORT,
    max_port: int = 59000,
) -> int:
    """Allocate a free local port in [min_port, max_port], never in FORBIDDEN_PORTS or `used`."""
    rng = random.SystemRandom()
    lo = max(min_port, MIN_PORT)
    hi = max(lo + 10, max_port)
    with _PORT_LOCK:
        reserved = set(FORBIDDEN_PORTS) | _GLOBAL_USED_PORTS | (used or set())
        for _ in range(400):
            cand = rng.randint(lo, hi)
            if cand in reserved:
                continue
            with socket.socket(socket.AF_INET, kind) as s:
                try:
                    s.bind(("127.0.0.1", cand))
                    port = int(s.getsockname()[1])
                except OSError:
                    continue
            if port >= MIN_PORT and port not in reserved:
                _GLOBAL_USED_PORTS.add(port)
                if used is not None:
                    used.add(port)
                return port
    raise RuntimeError(f"failed to allocate a free port in [{lo}, {hi}]")


def release_ports(ports: set[int]) -> None:
    with _PORT_LOCK:
        _GLOBAL_USED_PORTS.difference_update(ports)


def wilson_interval(successes: int, trials: int, z: float = WILSON_Z_95) -> tuple[float, float]:
    """95 % Wilson score confidence interval (lower, upper) in [0, 1]."""
    if trials <= 0:
        return (0.0, 0.0)
    p = successes / trials
    z2 = z * z
    denom = 1.0 + z2 / trials
    center = (p + z2 / (2.0 * trials)) / denom
    half = (z / denom) * math.sqrt((p * (1.0 - p) + z2 / (4.0 * trials)) / trials)
    return (max(0.0, center - half), min(1.0, center + half))


def http_json(url: str, body: dict | None = None, timeout: float = 15.0) -> tuple[int, dict]:
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(
        url,
        data=data,
        method="GET" if body is None else "POST",
        headers={"Content-Type": "application/json"},
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as err:
        raw = err.read()
        try:
            payload = json.loads(raw)
        except Exception:
            payload = {"error": raw.decode("utf-8", errors="replace")}
        return err.code, payload


def wait_http(url: str, proc: subprocess.Popen, log_path: Path, timeout: float = 35.0) -> None:
    deadline = time.time() + timeout
    while True:
        try:
            with urllib.request.urlopen(url, timeout=1.0):
                return
        except OSError:
            pass
        if time.time() > deadline or proc.poll() is not None:
            tail = log_path.read_text(errors="replace")[-3000:] if log_path.exists() else "<no log>"
            raise RuntimeError(f"service failed to start at {url} (rc={proc.poll()}):\n{tail}")
        time.sleep(0.15)


class WsClient:
    """Thread-safe WebSocket client for armd lease, heartbeats, and commands."""

    def __init__(self, http_port: int):
        self.base = f"http://127.0.0.1:{http_port}"
        self.ws = connect(f"ws://127.0.0.1:{http_port}/api/v1/ws", max_size=None, ping_interval=None)
        self._send_lock = threading.Lock()
        self.replies: queue.Queue[dict] = queue.Queue()
        self.obs: dict | None = None
        self.epoch_id: int | None = None
        self.request_id = 0
        self.generation = 0
        self.running = True
        threading.Thread(target=self._recv, daemon=True).start()
        self.send({"type": "acquire_lease", "client_id": "grasp_rate_harness"})
        self.generation = int(self.reply({"lease_granted"})["generation"])
        self.epoch_id = int(self.observation()["epoch_id"])
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def _recv(self) -> None:
        try:
            for text in self.ws:
                msg = json.loads(text)
                if "type" in msg:
                    self.replies.put(msg)
                elif "positions" in msg:
                    self.obs = msg
                    if "epoch_id" in msg:
                        self.epoch_id = int(msg["epoch_id"])
        except Exception:
            pass

    def _heartbeat(self) -> None:
        while self.running:
            ep = self.epoch_id
            if ep is not None:
                try:
                    self.send({
                        "type": "heartbeat",
                        "generation": self.generation,
                        "epoch_id": ep,
                    })
                except Exception:
                    if not self.running:
                        return
            time.sleep(0.2)

    def send(self, msg: dict) -> None:
        payload = json.dumps(msg)
        with self._send_lock:
            self.ws.send(payload)

    def reply(self, kinds: set[str], timeout: float = 10.0) -> dict:
        deadline = time.time() + timeout
        while True:
            msg = self.replies.get(timeout=max(0.01, deadline - time.time()))
            if msg["type"] in kinds:
                return msg

    def observation(self) -> dict:
        status, payload = http_json(self.base + "/api/v1/observation", timeout=3.0)
        if status != 200:
            raise RuntimeError(f"observation HTTP {status}: {payload}")
        if "epoch_id" in payload:
            self.epoch_id = int(payload["epoch_id"])
        return payload

    def send_command(self, path: str, body: dict, timeout: float = 10.0) -> dict:
        last_reply: dict = {}
        for attempt in range(4):
            self.request_id += 1
            epoch = self.observation()["epoch_id"]
            self.send({
                "type": "command",
                "request_id": self.request_id,
                "generation": self.generation,
                "epoch_id": epoch,
                "path": path,
                "body": body,
            })
            reply = self.reply({"command_ack", "command_reject"}, timeout=timeout)
            last_reply = reply
            if reply["type"] == "command_reject" and reply.get("code") in ("EPOCH_MISMATCH", "PLAN_STALE") and attempt < 3:
                time.sleep(0.08)
                continue
            return reply
        return last_reply

    def command(self, path: str, body: dict, timeout: float = 10.0) -> dict:
        msg = self.send_command(path, body, timeout=timeout)
        if msg["type"] != "command_ack":
            raise RuntimeError(f"command {path} rejected: {msg}")
        return msg

    def wait_action(self, action_id: int, timeout: float = 90.0) -> dict:
        deadline = time.time() + timeout
        while time.time() < deadline:
            obs = self.observation()
            for rec in (obs.get("action"), obs.get("previous_action")):
                if rec and rec["id"] == action_id and rec["state"] != "running":
                    return rec
            time.sleep(0.1)
        raise TimeoutError(f"action {action_id} did not finish within {timeout:.1f} s")

    def close(self) -> None:
        self.running = False
        try:
            self.ws.close()
        except Exception:
            pass


class ScanPoseSolver:
    """Computes collision-free scan joint angles `[j1, J2, J3, j4, 0, 0, 0]` that centre
    a target point `(x, y, z)` in the v8 wrist camera image (0 IK branch flips, TCP z >= 0.39 m)."""

    def __init__(self, mount: CameraMount):
        self.mount = mount
        self.model = load_model(devarm_dir="", camera=mount)
        self.data = mujoco.MjData(self.model)
        self.idx = Indexer(self.model)
        self.cam_id = self.model.camera("wrist").id

    def solve(self, target_pt: tuple[float, float, float]) -> list[float]:
        j1 = math.atan2(target_pt[1], target_pt[0])
        lo, hi = 1.0, 2.3
        # At J2=-1.25, J3=-2.05 increasing J4 moves the projected image v monotonically upward (smaller v).
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            self.idx.set_motor_positions(self.data, [j1, SCAN_J2_RAD, SCAN_J3_RAD, mid, 0.0, 0.0])
            mujoco.mj_forward(self.model, self.data)
            uv, dep = project_points(self.data, self.cam_id, [target_pt], mount=self.mount)
            if dep[0] <= 0.05 or float(uv[0, 1]) > DETECTION_SIZE[1] / 2.0:
                lo = mid
            else:
                hi = mid
        j4 = 0.5 * (lo + hi)
        return [float(j1), SCAN_J2_RAD, SCAN_J3_RAD, float(j4), 0.0, 0.0, 0.0]


def _mesa_env(base_env: dict[str, str], use_mesa: bool = True) -> dict[str, str]:
    env = dict(base_env)
    env.setdefault("MUJOCO_GL", "egl")
    if use_mesa and MESA_EGL.is_file() and "__EGL_VENDOR_LIBRARY_FILENAMES" not in env:
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = str(MESA_EGL)
    return env


def resolve_armd_binary(explicit: Path | None = None) -> Path:
    if explicit is not None:
        return explicit
    if os.environ.get("ARMD_BIN"):
        return Path(os.environ["ARMD_BIN"])
    cand = REPO / "target" / "debug" / "armd"
    if cand.is_file():
        return cand
    subprocess.run(["cargo", "build", "--quiet", "--bin", "armd"], cwd=REPO, check=True)
    return cand


class SimRig:
    """Manages one `rebot-sim` + one `armd --follower sim` pair with recorded-PID cleanup."""

    def __init__(
        self,
        scene_kind: str,
        armd_bin: Path,
        chord_only: bool = False,
        rot_deg: float = DEFAULT_MOUNT_ROT_DEG,
        tilt_deg: float = DEFAULT_MOUNT_TILT_DEG,
        use_mesa: bool = True,
        port_range: tuple[int, int] = (19500, 59000),
    ):
        self.scene_kind = scene_kind
        self.armd_bin = armd_bin
        self.chord_only = chord_only
        self.rot_deg = rot_deg
        self.tilt_deg = tilt_deg
        self.use_mesa = use_mesa
        self.port_range = port_range
        self._tmp = tempfile.TemporaryDirectory(prefix=f"grasp_rate_{scene_kind}_")
        self.tmp_path = Path(self._tmp.name)
        self.procs: list[subprocess.Popen] = []
        self.pids: list[int] = []
        self._ports: set[int] = set()
        self.client: WsClient | None = None
        self.sim_base: str = ""
        self.cam: dict[str, Any] = {}
        self._log_handles: list[Any] = []
        self._scan_solver: ScanPoseSolver | None = None

    def start(self) -> None:
        self._ports.clear()
        p_lo, p_hi = self.port_range
        udp = alloc_port(socket.SOCK_DGRAM, self._ports, min_port=p_lo, max_port=p_hi)
        http_port = alloc_port(socket.SOCK_STREAM, self._ports, min_port=p_lo, max_port=p_hi)
        video = alloc_port(socket.SOCK_STREAM, self._ports, min_port=p_lo, max_port=p_hi)
        percep = alloc_port(socket.SOCK_STREAM, self._ports, min_port=p_lo, max_port=p_hi)

        sim_log_path = self.tmp_path / "sim.log"
        sim_log = open(sim_log_path, "w")
        self._log_handles.append(sim_log)
        sim_env = _mesa_env(os.environ, use_mesa=self.use_mesa)
        sim_cmd = [
            sys.executable, "-m", "rebot_sim.server",
            "--port", str(udp),
            "--headless",
            "--stats", "5",
            "--hold-start-pose",
            "--camera",
            "--video-port", str(video),
            "--perception-port", str(percep),
            "--objects", self.scene_kind,
            "--camera-rot-deg", str(self.rot_deg),
            "--camera-tilt-deg", str(self.tilt_deg),
        ]
        sim = subprocess.Popen(sim_cmd, env=sim_env, stdout=sim_log, stderr=subprocess.STDOUT)
        self.procs.append(sim)
        self.pids.append(sim.pid)

        self.sim_base = f"http://127.0.0.1:{percep}"
        wait_http(self.sim_base + "/sim/camera", sim, sim_log_path, timeout=40.0)
        _, self.cam = http_json(self.sim_base + "/sim/camera")

        m = self.cam["camera_mount"]
        mount = CameraMount(m["flip"], m["rot_deg"], m["tilt_deg"], tuple(m["offset_m"]))
        self._scan_solver = ScanPoseSolver(mount)

        profile = json.loads(PROFILE.read_text())
        profile["camera_mount"].update({k: m[k] for k in ("offset_m", "rot_deg", "tilt_deg")})
        profile.setdefault("grasp", {}).update({"fx_px": float(self.cam["fx_px"]), "fy_px": float(self.cam["fx_px"])})
        profile_path = self.tmp_path / "profile.json"
        profile_path.write_text(json.dumps(profile))
        armd_env = dict(
            os.environ,
            ARMD_POSES=str(self.tmp_path / "poses.json"), ARMD_KEEPOUT=str(self.tmp_path / "keepout.json"),
            ARMD_GRASP_SETUP=str(self.tmp_path / "grasp.json"), ARMD_GRIPPER_CALIB=str(self.tmp_path / "gripper_calib.json"),
            ARMD_CALIBRATION=str(self.tmp_path / "calibration.json"), ARMD_DETECTOR_URL=self.sim_base,
            ARMD_SNAPSHOT_PORT=str(video), RUST_LOG="armd=warn",
        )
        if self.chord_only:
            armd_env["ARMD_SIM_CHORD_ONLY"] = "1"
        else:
            armd_env.pop("ARMD_SIM_CHORD_ONLY", None)

        armd_log_path = self.tmp_path / "armd.log"
        armd_log = open(armd_log_path, "w")
        self._log_handles.append(armd_log)
        armd = subprocess.Popen(
            [
                str(self.armd_bin),
                "--follower", "sim",
                "--follower-port", f"udp://127.0.0.1:{udp}",
                "--config", str(profile_path),
                "--port", str(http_port),
                "--log-dir", "off",
                "--blackbox-dir", "off",
            ],
            env=armd_env,
            stdout=armd_log,
            stderr=subprocess.STDOUT,
        )
        self.procs.append(armd)
        self.pids.append(armd.pid)

        wait_http(f"http://127.0.0.1:{http_port}/api/v1/observation", armd, armd_log_path, timeout=30.0)
        self.client = WsClient(http_port)

        deadline = time.time() + 10.0
        while not self.client.observation()["feedback_valid"] and time.time() < deadline:
            time.sleep(0.1)
        if not self.client.observation()["feedback_valid"]:
            raise RuntimeError("simulator feedback never became valid")
        self.client.command("/api/v1/torque", {"enable": True})
        rec = self.client.wait_action(self.client.command("/api/v1/motion/home", {})["action_id"], timeout=30.0)
        if rec["state"] != "done":
            raise RuntimeError(f"initial home failed: {rec}")
        time.sleep(0.3)

    def close(self) -> None:
        if self.client is not None:
            self.client.close()
            self.client = None
        for p in reversed(self.procs):
            if p.poll() is None:
                p.terminate()
        for p in reversed(self.procs):
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
                try:
                    p.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
        self.procs.clear()
        for fh in self._log_handles:
            try:
                fh.close()
            except Exception:
                pass
        self._log_handles.clear()
        release_ports(self._ports)
        self._ports.clear()
        self._tmp.cleanup()

    def reset_for_trial(
        self,
        seed: int,
        poses: list[list[float]] | None = None,
        scan_q: list[float] | None = None,
    ) -> dict:
        assert self.client is not None
        obs = self.client.observation()
        if obs.get("fault") or not obs.get("is_torqued"):
            raise RuntimeError(f"armd unhealthy before reset: fault={obs.get('fault')} torqued={obs.get('is_torqued')}")
        # Release any held object (also clears armd's held state) before repositioning the arm.
        positions = obs.get("positions") or []
        need_open = obs.get("held") is not None or (len(positions) > 6 and abs(float(positions[6])) > 0.25)
        if need_open:
            ack = self.client.send_command("/api/v1/action/gripper", {"command": "open", "speed": 2.0, "timeout_s": 8.0})
            if ack["type"] == "command_ack":
                self.client.wait_action(ack["action_id"], timeout=15.0)
        # Move the arm up to the high scan posture (TCP z >= 0.39 m) BEFORE calling /sim/reset
        # so tall objects (e.g. 200 mm bottle at x = 0.22 m) never spawn inside the folded arm.
        if scan_q is not None:
            mv = self.client.send_command("/api/v1/motion/jog", {"target_positions": scan_q, "speed_scale": 1.0})
            if mv["type"] != "command_ack":
                raise RuntimeError(f"reset scan jog rejected: {mv}")
            rec = self.client.wait_action(mv["action_id"], timeout=30.0)
            if rec["state"] != "done":
                raise RuntimeError(f"reset scan jog failed: {rec}")
        else:
            rec = self.client.wait_action(self.client.command("/api/v1/motion/home", {})["action_id"], timeout=30.0)
            if rec["state"] != "done":
                raise RuntimeError(f"reset home failed: {rec}")
        reset_body: dict[str, Any] = {"seed": seed}
        if poses is not None:
            reset_body["poses"] = poses
        status, state = http_json(self.sim_base + "/sim/reset", reset_body, timeout=10.0)
        if status != 200 or "error" in state:
            raise RuntimeError(f"/sim/reset failed ({status}): {state}")
        time.sleep(0.2)
        _, state = http_json(self.sim_base + "/sim/state", timeout=5.0)
        return state


def classify_dry_run_route(run_type: str, dry: dict) -> tuple[str, str | None, str | None, float | None]:
    """Return `(route_selected, selected_candidate_id, approach_class, tilt_deg)`."""
    if not dry.get("reachable"):
        return ("none", None, None, None)
    if run_type == "top_down":
        return ("top_down", None, "vertical", dry.get("tool_tilt_deg"))
    sc = dry.get("selected_candidate") or {}
    cid = sc.get("id")
    approach_class = sc.get("approach_class")
    tilt_deg = dry.get("tool_tilt_deg", sc.get("tilt_deg"))
    if sc.get("pregrasp_mode") == "legacy" or (isinstance(cid, str) and cid.endswith("-top")):
        return ("top_down", cid, approach_class, tilt_deg)
    return ("chord", cid, approach_class, tilt_deg)


def extract_rejection_codes(run_type: str, dry: dict) -> dict[str, int]:
    """Extract `phase:code -> count` map from a dry-run reply."""
    raw = dry.get("rejection_codes")
    if isinstance(raw, dict):
        return {str(k): int(v) for k, v in raw.items()}
    if not dry.get("reachable"):
        br = dry.get("best_refusal") or {}
        phase = br.get("phase") or dry.get("failing_phase") or "admission"
        code = br.get("code") or dry.get("code") or "REFUSED"
        return {f"{phase}:{code}": 1}
    return {}


def verify_hold_1s(sim_base: str, target_name: str) -> tuple[bool, str, float | None, int, int]:
    """Poll `/sim/state` over 1.0 s: require both jaws in contact, off table, lifted > 50 mm."""
    t0 = time.monotonic()
    samples = 0
    ok_samples = 0
    min_lifted: float | None = None
    lost_contact = False
    touched_table = False
    other_jaw_contact = False

    while True:
        _, st = http_json(sim_base + "/sim/state", timeout=5.0)
        objs = st.get("objects") or []
        target = next((o for o in objs if o["name"] == target_name), None)
        others = [o for o in objs if o["name"] != target_name]
        samples += 1
        if target is None:
            lost_contact = True
        else:
            lifted = float(target["lifted_m"])
            min_lifted = lifted if min_lifted is None else min(min_lifted, lifted)
            jaws = target.get("contacts", {}).get("jaws") or []
            on_table = bool(target.get("contacts", {}).get("table"))
            other_hit = any(bool(o.get("contacts", {}).get("jaws")) for o in others)
            if len(jaws) < 2:
                lost_contact = True
            if on_table:
                touched_table = True
            if other_hit:
                other_jaw_contact = True
            if len(jaws) == 2 and not on_table and not other_hit and lifted > HOLD_LIFT_THRESHOLD_M:
                ok_samples += 1
        elapsed = time.monotonic() - t0
        if elapsed >= HOLD_DURATION_S and samples >= 2:
            break
        time.sleep(min(HOLD_POLL_S, max(0.01, HOLD_DURATION_S - elapsed)))

    if ok_samples == samples and samples >= 2:
        return True, "holding", min_lifted, ok_samples, samples
    if other_jaw_contact:
        return False, "WRONG_OBJECT_CONTACT", min_lifted, ok_samples, samples
    if touched_table:
        return False, "TABLE_CONTACT_DURING_HOLD", min_lifted, ok_samples, samples
    if lost_contact:
        return False, "DROPPED_HOLD", min_lifted, ok_samples, samples
    return False, "LOW_LIFT", min_lifted, ok_samples, samples


def sample_reachable_pose(
    shape: str,
    seed: int,
    region: dict[str, Any],
) -> tuple[float, float, float]:
    """Deterministically sample `(x, y, yaw)` inside `region` for `(shape, seed)`."""
    rng = np.random.default_rng(seed)
    x_lo, x_hi = float(region["x_range_m"][0]), float(region["x_range_m"][1])
    y_lo, y_hi = float(region["y_range_m"][0]), float(region["y_range_m"][1])
    r_lo, r_hi = float(region["r_range_m"][0]), float(region["r_range_m"][1])
    x, y = x_lo, 0.0
    for _ in range(2000):
        cx = float(rng.uniform(x_lo, x_hi))
        cy = float(rng.uniform(y_lo, y_hi))
        r = math.hypot(cx, cy)
        if r_lo <= r <= r_hi:
            x, y = cx, cy
            break
    else:
        raise RuntimeError(f"failed to sample XY in reachable region {region} for {shape} seed {seed}")
    yaw_bound = math.pi if shape == "banana" else math.pi / 2.0
    yaw = float(rng.uniform(-yaw_bound, yaw_bound))
    return (round(x, 5), round(y, 5), round(yaw, 5))


def _probe_shape_topdown_ik_at(
    rig: SimRig,
    label: str,
    target_z: float,
    x: float,
    y: float,
    overrides: dict[str, Any],
) -> tuple[bool, str | None]:
    """Move to the scan posture for `(x, y, target_z)` and run an empty-evidence vertical legacy dry-run."""
    assert rig.client is not None and rig._scan_solver is not None
    # Move to the high scan posture FIRST (TCP z >= 0.39 m) so tall objects never spawn inside
    # the folded arm at home (x ~ 0.26, z ~ 0.19).
    scan_q = rig._scan_solver.solve((x, y, target_z))
    mv = rig.client.send_command("/api/v1/motion/jog", {"target_positions": scan_q, "speed_scale": 1.0})
    if mv["type"] != "command_ack" and mv.get("code") == "TRAJECTORY_ERROR":
        time.sleep(0.3)
        mv = rig.client.send_command("/api/v1/motion/jog", {"target_positions": scan_q, "speed_scale": 0.7})
    if mv["type"] != "command_ack":
        return False, f"JOG_{mv.get('code', 'REJECTED')}"
    rec = rig.client.wait_action(mv["action_id"], timeout=25.0)
    if rec["state"] != "done":
        return False, f"JOG_{rec.get('code', 'FAILED')}"
    http_json(rig.sim_base + "/sim/reset", {"seed": 0, "poses": [[x, y, 0.0]]}, timeout=10.0)
    time.sleep(0.15)
    det_frame = None
    det_match = None
    for _ in range(3):
        status, det = http_json(
            rig.client.base + "/api/v1/detection/trigger?wait_ms=2000",
            {"pipelines": ["yolo"]},
            timeout=10.0,
        )
        if status == 200:
            det_frame = det
            matches = [d for d in det.get("detections") or [] if d.get("class_name") == label]
            if matches:
                det_match = max(matches, key=lambda item: item.get("pixels", 0))
                break
        time.sleep(0.08)
    if det_match is None or det_frame is None:
        return False, "NOT_DETECTED"
    cx, cy = float(det_match["x"]), float(det_match["y"])
    tiny_box = [
        max(0.0, cx - 0.005),
        max(0.0, cy - 0.005),
        min(1.0, cx + 0.005),
        min(1.0, cy + 0.005),
    ]
    _, dry = http_json(
        rig.client.base + "/api/v1/action/grasp",
        {
            "label": label,
            "box_norm": tiny_box,
            "frame_id": det_frame["frame_id"],
            "overrides": {**overrides, "max_tool_tilt_deg": 0.0},
            "strategy": "legacy",
            "dry_run": True,
        },
        timeout=15.0,
    )
    return bool(dry.get("reachable")), dry.get("code")


def _probe_one_shape_region(
    shape: str,
    binary_str: str,
    use_mesa: bool,
    slot_idx: int,
) -> tuple[str, dict[str, Any]]:
    from rebot_sim.scene import parse_objects

    scene_kind, label = BENCHMARK_SHAPES[shape]
    height_m = float(parse_objects(scene_kind)[0].height_m)
    target_z = min(height_m * 0.5, 0.10)
    port_lo = 19200 + slot_idx * 400
    port_hi = port_lo + 350
    rig = SimRig(
        scene_kind=scene_kind,
        armd_bin=Path(binary_str),
        chord_only=False,
        use_mesa=use_mesa,
        port_range=(port_lo, port_hi),
    )
    rig.start()
    try:
        overrides = {"fx_px": rig.cam["fx_px"], "fy_px": rig.cam["fx_px"]}
        ok_lo, code_lo = _probe_shape_topdown_ik_at(rig, label, target_z, PLACEMENT_R_MIN_M, 0.0, overrides)
        if not ok_lo:
            raise RuntimeError(f"inner reach bound r={PLACEMENT_R_MIN_M} unreachable for {shape}: {code_lo}")
        # Binary-search outer vertical top-down IK boundary to 2 mm precision.
        lo, hi = PLACEMENT_R_MIN_M, PROBE_R_MAX_M
        ok_hi, _ = _probe_shape_topdown_ik_at(rig, label, target_z, hi, 0.0, overrides)
        if ok_hi:
            probe_r_max = hi
        else:
            for _ in range(7):
                mid = 0.5 * (lo + hi)
                ok_mid, _ = _probe_shape_topdown_ik_at(rig, label, target_z, mid, 0.0, overrides)
                if ok_mid:
                    lo = mid
                else:
                    hi = mid
            probe_r_max = lo
        inset = SHAPE_REACH_MARGIN_M.get(shape, 0.005)
        r_max_safe = round(max(PLACEMENT_R_MIN_M + 0.02, probe_r_max - inset), 4)
        # Verify radial symmetry across azimuths at r_max_safe.
        az_checks: dict[str, bool] = {}
        for deg in PROBE_AZIMUTH_CHECK_DEG:
            rad = math.radians(deg)
            ok_az, _ = _probe_shape_topdown_ik_at(
                rig, label, target_z, r_max_safe * math.cos(rad), r_max_safe * math.sin(rad), overrides
            )
            az_checks[f"{deg:+.0f}deg"] = ok_az
        return shape, {
            "shape": shape,
            "scene_kind": scene_kind,
            "height_m": round(height_m, 4),
            "scan_target_z_m": round(target_z, 4),
            "probe_method": "armd_empty_evidence_legacy_vertical_dry_run",
            "probe_r_max_m": round(probe_r_max, 4),
            "inset_margin_m": inset,
            "r_range_m": [PLACEMENT_R_MIN_M, r_max_safe],
            "x_range_m": [PLACEMENT_X_MIN_M, r_max_safe],
            "y_range_m": [-PLACEMENT_Y_HALF_M, PLACEMENT_Y_HALF_M],
            "azimuth_checks_at_r_max": az_checks,
        }
    finally:
        rig.close()


def precompute_reachable_regions(
    shapes: list[str],
    armd_bin: Path,
    use_mesa: bool = True,
    workers: int = 4,
) -> dict[str, dict[str, Any]]:
    """Precompute top-down IK-reachable XY placement regions per shape using `armd` dry-run probes."""
    eff_workers = max(1, min(int(workers), len(shapes)))
    regions: dict[str, dict[str, Any]] = {}
    if eff_workers == 1:
        for idx, shape in enumerate(shapes):
            sh, reg = _probe_one_shape_region(shape, str(armd_bin), use_mesa, idx)
            regions[sh] = reg
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=eff_workers) as pool:
            futs = [
                pool.submit(_probe_one_shape_region, shape, str(armd_bin), use_mesa, idx)
                for idx, shape in enumerate(shapes)
            ]
            for fut in concurrent.futures.as_completed(futs):
                sh, reg = fut.result()
                regions[sh] = reg
    return {sh: regions[sh] for sh in shapes}


def compute_width_margins(shapes: list[str], profile_path: Path = PROFILE) -> dict[str, dict[str, Any]]:
    """Report per-shape nominal width vs profile `max_grasp_width_m` and `pre_open_margin_m`."""
    prof = json.loads(profile_path.read_text())
    grasp_cfg = prof.get("grasp") or {}
    max_w = float(grasp_cfg.get("max_grasp_width_m", 0.075))
    pre_open_m = float(grasp_cfg.get("pre_open_margin_m", 0.015))
    out: dict[str, dict[str, Any]] = {}
    for sh in shapes:
        nom = float(SHAPE_NOMINAL_WIDTH_M.get(sh, 0.0))
        margin = max_w - nom
        out[sh] = {
            "nominal_width_mm": round(nom * 1000.0, 1),
            "max_grasp_width_mm": round(max_w * 1000.0, 1),
            "width_margin_mm": round(margin * 1000.0, 1),
            "pre_open_margin_mm": round(pre_open_m * 1000.0, 1),
        }
    return out


def run_single_trial(
    rig: SimRig,
    run_type: str,
    shape: str,
    scene_kind: str,
    label: str,
    seed: int,
    variant: str = "single_view",
    placement_region: dict[str, Any] | None = None,
) -> TrialResult:
    from rebot_sim.scene import parse_objects

    assert rig.client is not None and rig._scan_solver is not None
    t_start = time.monotonic()
    explicit_poses = None
    pre_scan_q: list[float] | None = None
    if placement_region is not None:
        px, py, pyaw = sample_reachable_pose(shape, seed, placement_region)
        explicit_poses = [[px, py, pyaw]]
        est_h = float(parse_objects(scene_kind)[0].height_m)
        pre_scan_q = rig._scan_solver.solve((px, py, min(est_h * 0.5, 0.10)))
    st0 = rig.reset_for_trial(seed, poses=explicit_poses, scan_q=pre_scan_q)
    obj0 = next(o for o in st0["objects"] if o["name"] == scene_kind)
    obj_xy = (float(obj0["pos"][0]), float(obj0["pos"][1]))
    quat = obj0["quat"]
    obj_yaw = 2.0 * math.atan2(float(quat[3]), float(quat[0]))
    true_h = float(obj0["height_m"])
    height_ev: list[float] | None = None
    if variant == "oracle_height":
        height_ev = [
            round(max(0.001, true_h - ORACLE_HEIGHT_HALF_WINDOW_M), 5),
            round(min(0.5, true_h + ORACLE_HEIGHT_HALF_WINDOW_M), 5),
        ]

    # When `pre_scan_q` was not used (legacy sampling), jog to the scan pose now.
    if pre_scan_q is None:
        target_z = min(true_h * 0.5, 0.10)
        scan_q = rig._scan_solver.solve((obj_xy[0], obj_xy[1], target_z))
        mv_reply = rig.client.send_command(
            "/api/v1/motion/jog",
            {"target_positions": scan_q, "speed_scale": 1.0},
        )
        if mv_reply["type"] != "command_ack" and mv_reply.get("code") == "TRAJECTORY_ERROR":
            time.sleep(0.3)
            mv_reply = rig.client.send_command(
                "/api/v1/motion/jog",
                {"target_positions": scan_q, "speed_scale": 0.7},
            )
        if mv_reply["type"] != "command_ack":
            return TrialResult(
                run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
                object_xy=[round(obj_xy[0], 5), round(obj_xy[1], 5)], object_yaw_rad=round(obj_yaw, 5),
                route_selected="none", outcome_code=f"VIEW_{mv_reply.get('code', 'REJECTED')}",
                success=False, holding=False, dry_run_reachable=False,
                dry_run_code=mv_reply.get("code"), selected_candidate_id=None,
                approach_class=None, tilt_deg=None, rejection_codes={},
                min_lifted_m=None, hold_ok_samples=0, hold_samples=0,
                armd_state=None, armd_holding=None, elapsed_s=round(time.monotonic() - t_start, 3),
                note=f"scan jog rejected: {mv_reply.get('message')}",
                variant=variant, height_evidence_m=height_ev,
            )
        mv_rec = rig.client.wait_action(mv_reply["action_id"], timeout=30.0)
        if mv_rec["state"] != "done":
            return TrialResult(
                run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
                object_xy=[round(obj_xy[0], 5), round(obj_xy[1], 5)], object_yaw_rad=round(obj_yaw, 5),
                route_selected="none", outcome_code=f"VIEW_{mv_rec.get('code', 'FAILED')}",
                success=False, holding=False, dry_run_reachable=False,
                dry_run_code=mv_rec.get("code"), selected_candidate_id=None,
                approach_class=None, tilt_deg=None, rejection_codes={},
                min_lifted_m=None, hold_ok_samples=0, hold_samples=0,
                armd_state=mv_rec.get("state"), armd_holding=None,
                elapsed_s=round(time.monotonic() - t_start, 3),
                note=f"scan jog failed: {mv_rec.get('message')}",
                variant=variant, height_evidence_m=height_ev,
            )
        time.sleep(0.2)

    from rebot_sim.grasp_rate_mview import acquire_multiview_evidence, det_to_box_norm, trigger_detection
    det_frame, det_match = trigger_detection(rig.client.base, label, retries=3)
    if det_match is None or det_frame is None:
        return TrialResult(
            run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
            object_xy=[round(obj_xy[0], 5), round(obj_xy[1], 5)], object_yaw_rad=round(obj_yaw, 5),
            route_selected="none", outcome_code="NOT_DETECTED", success=False, holding=False,
            dry_run_reachable=False, dry_run_code="NOT_DETECTED", selected_candidate_id=None,
            approach_class=None, tilt_deg=None, rejection_codes={"detection:NOT_DETECTED": 1},
            min_lifted_m=None, hold_ok_samples=0, hold_samples=0, armd_state=None, armd_holding=None,
            elapsed_s=round(time.monotonic() - t_start, 3), note=f"no detection for label {label!r}",
            variant=variant, height_evidence_m=height_ev,
        )

    box = det_to_box_norm(det_match)
    measurement_ref: str | None = None
    if variant == "multiview":
        measurement_ref, det_frame, det_match, mv_code, mv_note = acquire_multiview_evidence(rig, label, det_frame, box)
        if mv_code is not None or det_frame is None or det_match is None:
            return TrialResult(
                run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
                object_xy=[round(obj_xy[0], 5), round(obj_xy[1], 5)], object_yaw_rad=round(obj_yaw, 5),
                route_selected="none", outcome_code=mv_code or "MVIEW_FAILED", success=False, holding=False,
                dry_run_reachable=False, dry_run_code=mv_code, selected_candidate_id=None,
                approach_class=None, tilt_deg=None, rejection_codes={f"multiview:{mv_code}": 1},
                min_lifted_m=None, hold_ok_samples=0, hold_samples=0, armd_state=None, armd_holding=None,
                elapsed_s=round(time.monotonic() - t_start, 3), note=mv_note, variant=variant,
                measurement_ref=measurement_ref,
            )
        box = det_to_box_norm(det_match)

    evidence: dict[str, Any] = {}
    if det_match.get("contour"):
        evidence["contour"] = det_match["contour"]
    if det_match.get("angle_deg") is not None:
        evidence["angle_deg"] = det_match["angle_deg"]
    if det_match.get("angle_conf") is not None:
        evidence["angle_conf"] = det_match["angle_conf"]
    if height_ev is not None:
        evidence["height_m"] = height_ev

    request: dict[str, Any] = {
        "label": label, "box_norm": box, "frame_id": det_frame["frame_id"],
        "overrides": {"fx_px": rig.cam["fx_px"], "fy_px": rig.cam["fx_px"]},
        "strategy": "legacy" if run_type == "top_down" else "adaptive",
    }
    if evidence:
        request["evidence"] = evidence
    if measurement_ref is not None:
        request["measurement_ref"] = measurement_ref

    _, dry = http_json(rig.client.base + "/api/v1/action/grasp", {**request, "dry_run": True}, timeout=15.0)
    route_selected, cand_id, approach_class, tilt_deg = classify_dry_run_route(run_type, dry)
    rejection_codes = extract_rejection_codes(run_type, dry)
    dry_reachable, dry_code = bool(dry.get("reachable")), dry.get("code")
    evidence_from = dry.get("evidence_from") if isinstance(dry.get("evidence_from"), str) else None
    mv_fallback = dry.get("multiview_fallback_reason") if isinstance(dry.get("multiview_fallback_reason"), str) else None
    margins_obj = dry.get("margins") if isinstance(dry.get("margins"), dict) else {}
    raw_reserve = margins_obj.get("opening_reserve_m")
    opening_reserve_m = round(float(raw_reserve), 5) if isinstance(raw_reserve, (int, float)) else None

    reply = rig.client.send_command("/api/v1/action/grasp", request, timeout=15.0)
    if reply["type"] == "command_reject":
        code = str(reply.get("code") or dry_code or "REJECTED")
        return TrialResult(
            run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
            object_xy=[round(obj_xy[0], 5), round(obj_xy[1], 5)], object_yaw_rad=round(obj_yaw, 5),
            route_selected=route_selected, outcome_code=code, success=False, holding=False,
            dry_run_reachable=dry_reachable, dry_run_code=dry_code, selected_candidate_id=cand_id,
            approach_class=approach_class, tilt_deg=tilt_deg, rejection_codes=rejection_codes,
            min_lifted_m=None, hold_ok_samples=0, hold_samples=0, armd_state="rejected", armd_holding=False,
            elapsed_s=round(time.monotonic() - t_start, 3), note=reply.get("message"), variant=variant,
            height_evidence_m=height_ev, opening_reserve_m=opening_reserve_m,
            measurement_ref=measurement_ref, evidence_from=evidence_from, multiview_fallback_reason=mv_fallback,
        )

    rec = rig.client.wait_action(reply["action_id"], timeout=120.0)
    armd_state, armd_holding = rec.get("state"), rec.get("holding")
    if armd_state != "done":
        code = str(rec.get("code") or armd_state or "FAILED")
        return TrialResult(
            run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
            object_xy=[round(obj_xy[0], 5), round(obj_xy[1], 5)], object_yaw_rad=round(obj_yaw, 5),
            route_selected=route_selected, outcome_code=code, success=False, holding=False,
            dry_run_reachable=dry_reachable, dry_run_code=dry_code, selected_candidate_id=cand_id,
            approach_class=approach_class, tilt_deg=tilt_deg, rejection_codes=rejection_codes,
            min_lifted_m=None, hold_ok_samples=0, hold_samples=0, armd_state=armd_state, armd_holding=armd_holding,
            elapsed_s=round(time.monotonic() - t_start, 3), note=rec.get("message"), variant=variant,
            height_evidence_m=height_ev, opening_reserve_m=opening_reserve_m,
            measurement_ref=measurement_ref, evidence_from=evidence_from, multiview_fallback_reason=mv_fallback,
        )

    ok, hold_code, min_lifted, ok_samples, total_samples = verify_hold_1s(rig.sim_base, scene_kind)
    return TrialResult(
        run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
        object_xy=[round(obj_xy[0], 5), round(obj_xy[1], 5)], object_yaw_rad=round(obj_yaw, 5),
        route_selected=route_selected, outcome_code=hold_code, success=ok, holding=ok,
        dry_run_reachable=dry_reachable, dry_run_code=dry_code, selected_candidate_id=cand_id,
        approach_class=approach_class, tilt_deg=tilt_deg, rejection_codes=rejection_codes,
        min_lifted_m=None if min_lifted is None else round(min_lifted, 5),
        hold_ok_samples=ok_samples, hold_samples=total_samples, armd_state=armd_state, armd_holding=armd_holding,
        elapsed_s=round(time.monotonic() - t_start, 3),
        note=None if ok else f"armd done (holding={armd_holding}) but sim hold failed ({hold_code}, min_lifted={min_lifted})",
        variant=variant, height_evidence_m=height_ev, opening_reserve_m=opening_reserve_m,
        measurement_ref=measurement_ref, evidence_from=evidence_from, multiview_fallback_reason=mv_fallback,
    )


def summarize_results(
    trials: list[TrialResult],
    shapes: list[str],
    runs: list[str],
    variants: list[str] | None = None,
    wall_time_by_group: dict[tuple[str, str, str], float] | None = None,
) -> dict[str, Any]:
    """Aggregate per-(variant x shape x run) success rates, Wilson 95% CIs, routes, refusals,
    and per-shape dry-run rejection counts by code for chord candidates."""
    eff_variants = list(variants) if variants is not None else sorted({t.variant for t in trials} or {"single_view"})
    rows: list[dict[str, Any]] = []
    overall_refusals: collections.Counter[str] = collections.Counter()
    overall_rejections: collections.Counter[str] = collections.Counter()
    chord_rej_by_variant_shape: dict[str, dict[str, dict[str, int]]] = {}
    chord_rej_by_shape: dict[str, collections.Counter[str]] = {sh: collections.Counter() for sh in shapes}
    adaptive_rej_by_variant_shape: dict[str, dict[str, dict[str, int]]] = {}

    for variant in eff_variants:
        chord_rej_by_variant_shape[variant] = {}
        adaptive_rej_by_variant_shape[variant] = {}
        for shape in shapes:
            for run_type in runs:
                group = [
                    t for t in trials
                    if t.variant == variant and t.shape == shape and t.run_type == run_type
                ]
                n = len(group)
                succ = sum(1 for t in group if t.success)
                lo, hi = wilson_interval(succ, n)
                route_counts = collections.Counter(t.route_selected for t in group)
                outcome_counts = collections.Counter(t.outcome_code for t in group)
                refusal_counts = collections.Counter(t.outcome_code for t in group if not t.success)
                rej_totals: collections.Counter[str] = collections.Counter()
                reserves = [t.opening_reserve_m for t in group if t.opening_reserve_m is not None]
                for t in group:
                    for k, v in t.rejection_codes.items():
                        rej_totals[k] += int(v)
                        overall_rejections[k] += int(v)
                overall_refusals.update(refusal_counts)
                if run_type == "chord_only":
                    chord_rej_by_variant_shape[variant][shape] = dict(rej_totals.most_common())
                    chord_rej_by_shape[shape].update(rej_totals)
                elif run_type == "adaptive":
                    adaptive_rej_by_variant_shape[variant][shape] = dict(rej_totals.most_common())
                wall_s = (
                    wall_time_by_group.get((variant, shape, run_type))
                    if wall_time_by_group is not None
                    else sum(t.elapsed_s for t in group)
                )
                rows.append({
                    "variant": variant,
                    "shape": shape,
                    "run_type": run_type,
                    "successes": succ,
                    "trials": n,
                    "rate": round(succ / n, 4) if n else 0.0,
                    "wilson_95": [round(lo, 4), round(hi, 4)],
                    "routes": dict(sorted(route_counts.items())),
                    "outcomes": dict(outcome_counts.most_common()),
                    "top_refusals": [[k, v] for k, v in refusal_counts.most_common(5)],
                    "top_rejection_codes": [[k, v] for k, v in rej_totals.most_common(5)],
                    "all_rejection_codes": dict(rej_totals.most_common()),
                    "opening_reserve_min_mm": round(min(reserves) * 1000.0, 2) if reserves else None,
                    "opening_reserve_median_mm": round(float(np.median(reserves)) * 1000.0, 2) if reserves else None,
                    "wall_time_s": round(float(wall_s or 0.0), 2),
                })

    return {
        "rows": rows,
        "overall_top_refusals": [[k, v] for k, v in overall_refusals.most_common(12)],
        "overall_top_rejection_codes": [[k, v] for k, v in overall_rejections.most_common(12)],
        "chord_rejections_by_shape": {sh: dict(chord_rej_by_shape[sh].most_common()) for sh in shapes},
        "chord_rejections_by_variant_shape": chord_rej_by_variant_shape,
        "adaptive_rejections_by_variant_shape": adaptive_rej_by_variant_shape,
    }


def format_summary_table(summary: dict[str, Any]) -> str:
    """Format a Markdown summary table with Wilson 95 % CIs, route counts, and top refusal codes."""
    multi_variant = len({r.get("variant", "single_view") for r in summary["rows"]}) > 1
    if multi_variant:
        lines = [
            "| Variant | Shape | Run | Success / Trials | Rate | 95% Wilson CI | Routes (top_down / chord / none) | Top Refusal / Failure Codes | Wall (s) |",
            "| --- | --- | --- | ---: | ---: | --- | --- | --- | ---: |",
        ]
    else:
        lines = [
            "| Shape | Run | Success / Trials | Rate | 95% Wilson CI | Routes (top_down / chord / none) | Top Refusal / Failure Codes | Wall (s) |",
            "| --- | --- | ---: | ---: | --- | --- | --- | ---: |",
        ]
    for r in summary["rows"]:
        n = r["trials"]
        succ = r["successes"]
        rate_str = f"{(100.0 * succ / n):.1f}%" if n else "0.0%"
        lo, hi = r["wilson_95"]
        ci_str = f"[{100.0 * lo:.1f}%, {100.0 * hi:.1f}%]"
        routes = r["routes"]
        route_str = f"{routes.get('top_down', 0)} / {routes.get('chord', 0)} / {routes.get('none', 0)}"
        top_ref = ", ".join(f"{k}({v})" for k, v in r["top_refusals"][:3]) or "-"
        if multi_variant:
            lines.append(
                f"| {r['variant']} | {r['shape']} | {r['run_type']} | {succ}/{n} | {rate_str} | {ci_str} | {route_str} | {top_ref} | {r['wall_time_s']:.1f} |"
            )
        else:
            lines.append(
                f"| {r['shape']} | {r['run_type']} | {succ}/{n} | {rate_str} | {ci_str} | {route_str} | {top_ref} | {r['wall_time_s']:.1f} |"
            )
    return "\n".join(lines)


def format_chord_rejection_table(summary: dict[str, Any]) -> str:
    """Format per-(variant x shape) dry-run rejection counts by code for chord_only candidates."""
    by_vs = summary.get("chord_rejections_by_variant_shape") or {}
    lines = [
        "| Variant | Shape | Chord Dry-Run Rejection Counts by Code |",
        "| --- | --- | --- |",
    ]
    for variant, shape_map in by_vs.items():
        for shape, counts in shape_map.items():
            txt = ", ".join(f"{k}={v}" for k, v in counts.items()) or "-"
            lines.append(f"| {variant} | {shape} | {txt} |")
    return "\n".join(lines)


_PRINT_LOCK = threading.Lock()


def _trial_key(t: dict[str, Any] | TrialResult) -> tuple[str, str, str, int]:
    if isinstance(t, TrialResult):
        return (t.variant, t.shape, t.run_type, int(t.seed))
    return (str(t.get("variant", "single_view")), str(t["shape"]), str(t["run_type"]), int(t["seed"]))


def load_existing_trials(path: Path | None) -> dict[tuple[str, str, str, int], TrialResult]:
    """Load already-completed trials from an existing JSON output for resumable runs."""
    if path is None or not path.is_file():
        return {}
    try:
        raw = json.loads(path.read_text())
    except Exception:
        return {}
    out: dict[tuple[str, str, str, int], TrialResult] = {}
    for item in raw.get("trials") or []:
        try:
            tr = TrialResult(**item)
        except TypeError:
            continue
        out[_trial_key(tr)] = tr
    return out


def _load_existing_regions(path: Path | None) -> dict[str, dict[str, Any]] | None:
    if path is None or not path.is_file():
        return None
    try:
        raw = json.loads(path.read_text())
    except Exception:
        return None
    regs = (raw.get("meta") or {}).get("reachable_regions")
    return regs if isinstance(regs, dict) and regs else None


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.tmp.{os.getpid()}.{threading.get_ident()}")
    tmp.write_text(json.dumps(payload, indent=2) + "\n")
    os.replace(tmp, path)


def _build_payload(
    trials_map: dict[tuple[str, str, str, int], TrialResult],
    shapes: list[str],
    runs: list[str],
    seeds: list[int],
    workers: int,
    total_wall: float,
    variants: list[str] | None = None,
    reachable_regions: dict[str, dict[str, Any]] | None = None,
    wall_by_group: dict[tuple[str, str, str], float] | None = None,
) -> dict[str, Any]:
    eff_variants = list(variants) if variants is not None else ["single_view"]
    ordered: list[TrialResult] = []
    seen: set[tuple[str, str, str, int]] = set()
    for variant in eff_variants:
        for shape in shapes:
            for run_type in runs:
                for seed in seeds:
                    key = (variant, shape, run_type, seed)
                    if key in trials_map:
                        ordered.append(trials_map[key])
                        seen.add(key)
    for key in sorted(trials_map):
        if key not in seen:
            ordered.append(trials_map[key])

    summary = summarize_results(
        ordered, shapes, runs, variants=eff_variants, wall_time_by_group=wall_by_group
    )
    table = format_summary_table(summary)
    chord_table = format_chord_rejection_table(summary)
    sum_group_wall = (
        sum(wall_by_group.values())
        if wall_by_group is not None
        else sum(t.elapsed_s for t in ordered)
    )
    num_seeds = len(seeds)
    wall_per_30 = total_wall * (30.0 / num_seeds) if num_seeds > 0 else 0.0
    return {
        "meta": {
            "variants": eff_variants,
            "shapes": shapes,
            "runs": runs,
            "num_seeds": num_seeds,
            "seed_start": seeds[0] if seeds else 0,
            "seeds": seeds,
            "completed_trials": len(ordered),
            "expected_trials": len(eff_variants) * len(shapes) * len(runs) * num_seeds,
            "workers": workers,
            "profile": str(PROFILE),
            "camera_mount": {"rot_deg": DEFAULT_MOUNT_ROT_DEG, "tilt_deg": DEFAULT_MOUNT_TILT_DEG},
            "scan_posture": {"j2_rad": SCAN_J2_RAD, "j3_rad": SCAN_J3_RAD},
            "hold_lift_threshold_m": HOLD_LIFT_THRESHOLD_M,
            "hold_duration_s": HOLD_DURATION_S,
            "oracle_height_half_window_m": ORACLE_HEIGHT_HALF_WINDOW_M,
            "reachable_regions": reachable_regions,
            "width_margins": compute_width_margins(shapes),
            "total_wall_time_s": round(total_wall, 2),
            "sum_group_wall_time_s": round(sum_group_wall, 2),
            "wall_time_per_30_seeds_s": round(wall_per_30, 2),
        },
        "summary": summary,
        "summary_table": table,
        "chord_rejection_table": chord_table,
        "trials": [asdict(t) for t in ordered],
    }


def save_checkpoint_locked(
    out_path: Path,
    new_trial: TrialResult,
    shapes: list[str],
    runs: list[str],
    seeds: list[int],
    workers: int,
    t_run_start: float,
    variants: list[str] | None = None,
    reachable_regions: dict[str, dict[str, Any]] | None = None,
) -> None:
    """Atomically upsert `new_trial` into `out_path` under an inter-process advisory file lock."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    lock_path = out_path.with_name(f".{out_path.name}.lock")
    with open(lock_path, "a+") as lock_fh:
        fcntl.flock(lock_fh.fileno(), fcntl.LOCK_EX)
        try:
            existing = load_existing_trials(out_path)
            existing[_trial_key(new_trial)] = new_trial
            payload = _build_payload(
                existing,
                shapes=shapes,
                runs=runs,
                seeds=seeds,
                workers=workers,
                total_wall=max(0.0, time.time() - t_run_start),
                variants=variants,
                reachable_regions=reachable_regions,
                wall_by_group=None,
            )
            _atomic_write_json(out_path, payload)
        finally:
            fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)


def _group_schedule_priority(variant: str, shape: str, run_type: str) -> tuple[int, int, int]:
    """Longest-processing-time-first ordering so slow groups start first across workers."""
    run_prio = {"top_down": 0, "adaptive": 1, "chord_only": 2}.get(run_type, 3)
    shape_prio = {"banana": 0, "box": 1, "cup": 2, "bottle": 3}.get(shape, 4)
    var_prio = {"oracle_height": 0, "single_view": 1}.get(variant, 2)
    if run_type == "chord_only":
        return (2, var_prio, shape_prio)
    return (shape_prio // 2, var_prio, shape_prio * 3 + run_prio)


def _run_group(
    variant: str,
    shape: str,
    run_type: str,
    todo_seeds: list[int],
    binary_str: str,
    use_mesa: bool,
    verbose: bool,
    slot_idx: int = 0,
    out_path_str: str | None = None,
    all_variants: list[str] | None = None,
    all_shapes: list[str] | None = None,
    all_runs: list[str] | None = None,
    all_seeds: list[int] | None = None,
    workers: int = 1,
    t_run_start: float = 0.0,
    reachable_regions: dict[str, dict[str, Any]] | None = None,
) -> tuple[tuple[str, str, str], list[dict[str, Any]], float]:
    if not todo_seeds:
        return (variant, shape, run_type), [], 0.0
    scene_kind, label = BENCHMARK_SHAPES[shape]
    binary = Path(binary_str)
    out_path = Path(out_path_str) if out_path_str else None
    port_lo = 20000 + slot_idx * 1000
    port_hi = port_lo + 900
    t_grp = time.monotonic()
    group_trials: list[TrialResult] = []
    placement_region = reachable_regions.get(shape) if reachable_regions else None

    def make_rig() -> SimRig:
        last_exc: Exception | None = None
        for _ in range(4):
            r = SimRig(
                scene_kind=scene_kind,
                armd_bin=binary,
                chord_only=(run_type == "chord_only"),
                use_mesa=use_mesa,
                port_range=(port_lo, port_hi),
            )
            try:
                r.start()
                return r
            except Exception as exc:
                last_exc = exc
                r.close()
                time.sleep(0.2)
        assert last_exc is not None
        raise last_exc

    rig = make_rig()
    try:
        for seed in todo_seeds:
            res: TrialResult | None = None
            for attempt in range(2):
                try:
                    cand = run_single_trial(
                        rig, run_type, shape, scene_kind, label, seed,
                        variant=variant, placement_region=placement_region,
                    )
                except Exception as exc:
                    cand = TrialResult(
                        run_type=run_type, shape=shape, scene_kind=scene_kind, seed=seed,
                        object_xy=[0.0, 0.0], object_yaw_rad=0.0,
                        route_selected="none", outcome_code="HARNESS_ERROR",
                        success=False, holding=False, dry_run_reachable=False,
                        dry_run_code=None, selected_candidate_id=None,
                        approach_class=None, tilt_deg=None, rejection_codes={},
                        min_lifted_m=None, hold_ok_samples=0, hold_samples=0,
                        armd_state=None, armd_holding=None, elapsed_s=0.0,
                        note=str(exc), variant=variant,
                    )
                if cand.outcome_code in ("HARNESS_ERROR", "STOPPED", "VIEW_STOPPED") and attempt < 1:
                    rig.close()
                    rig = make_rig()
                    continue
                res = cand
                break
            assert res is not None
            group_trials.append(res)
            if out_path is not None and all_shapes is not None and all_runs is not None and all_seeds is not None:
                save_checkpoint_locked(
                    out_path, res, all_shapes, all_runs, all_seeds, workers, t_run_start,
                    variants=all_variants, reachable_regions=reachable_regions,
                )
            if verbose:
                print(
                    f"[{variant:13s} | {shape:6s} | {run_type:10s} | seed={seed:3d}] "
                    f"route={res.route_selected:8s} outcome={res.outcome_code:22s} "
                    f"ok={int(res.success)} lift={res.min_lifted_m} ({res.elapsed_s:.1f}s)",
                    flush=True,
                )
    finally:
        rig.close()
    return (variant, shape, run_type), [asdict(t) for t in group_trials], time.monotonic() - t_grp


def run_benchmark(
    shapes: list[str],
    runs: list[str],
    num_seeds: int,
    seed_start: int = 0,
    variants: list[str] | None = None,
    armd_bin: Path | None = None,
    out_path: Path | None = None,
    use_mesa: bool = True,
    workers: int = 1,
    resume: bool = True,
    reachable_sampling: bool = True,
    reachable_regions: dict[str, dict[str, Any]] | None = None,
    verbose: bool = True,
) -> dict[str, Any]:
    eff_variants = list(variants) if variants is not None else ["single_view"]
    for variant in eff_variants:
        if variant not in VARIANTS:
            raise ValueError(f"unknown variant {variant!r} (valid: {', '.join(VARIANTS)})")
    for shape in shapes:
        if shape not in BENCHMARK_SHAPES:
            raise ValueError(f"unknown shape {shape!r} (valid: {', '.join(BENCHMARK_SHAPES)})")
    for run_type in runs:
        if run_type not in RUN_TYPES:
            raise ValueError(f"unknown run type {run_type!r} (valid: {', '.join(RUN_TYPES)})")

    seeds = list(range(seed_start, seed_start + num_seeds))
    groups = [(variant, shape, run_type) for variant in eff_variants for shape in shapes for run_type in runs]
    existing_map = load_existing_trials(out_path) if resume else {}
    todo_by_group: dict[tuple[str, str, str], list[int]] = {
        (v, sh, rt): [s for s in seeds if (v, sh, rt, s) not in existing_map]
        for (v, sh, rt) in groups
    }
    pending_groups = [g for g in groups if todo_by_group[g]]
    pending_groups.sort(key=lambda g: _group_schedule_priority(g[0], g[1], g[2]))

    if verbose and existing_map:
        skipped = sum(len(seeds) - len(todo_by_group[g]) for g in groups)
        if skipped:
            print(f"Resuming from {out_path}: skipping {skipped} already-completed trial(s).", flush=True)

    regions = reachable_regions
    if regions is None and resume:
        regions = _load_existing_regions(out_path)

    effective_workers = max(1, min(int(workers), max(1, len(pending_groups))))
    trials_map: dict[tuple[str, str, str, int], TrialResult] = dict(existing_map)
    wall_by_group: dict[tuple[str, str, str], float] = {
        (v, sh, rt): sum(
            existing_map[(v, sh, rt, s)].elapsed_s
            for s in seeds
            if (v, sh, rt, s) in existing_map
        )
        for (v, sh, rt) in groups
    }
    t_all_mono = time.monotonic()
    t_run_start = time.time()

    if pending_groups:
        binary = resolve_armd_binary(armd_bin)
        if reachable_sampling and (regions is None or not all(sh in regions for sh in shapes)):
            if verbose:
                print(f"Precomputing top-down IK-reachable XY regions for {shapes}...", flush=True)
            regions = precompute_reachable_regions(
                shapes, armd_bin=binary, use_mesa=use_mesa, workers=min(effective_workers, len(shapes))
            )
            if verbose:
                for sh, reg in regions.items():
                    print(
                        f"  region[{sh:6s}]: probe_r_max={reg['probe_r_max_m']:.4f} m -> "
                        f"r={reg['r_range_m']} x={reg['x_range_m']} y={reg['y_range_m']} "
                        f"az={reg['azimuth_checks_at_r_max']}",
                        flush=True,
                    )
        out_str = str(out_path) if out_path is not None else None
        if effective_workers == 1:
            for slot_idx, (variant, shape, run_type) in enumerate(pending_groups):
                key, gt_dicts, wt = _run_group(
                    variant, shape, run_type, todo_by_group[(variant, shape, run_type)], str(binary),
                    use_mesa, verbose, slot_idx, out_str, eff_variants, shapes, runs, seeds,
                    effective_workers, t_run_start, regions,
                )
                for d in gt_dicts:
                    tr = TrialResult(**d)
                    trials_map[_trial_key(tr)] = tr
                wall_by_group[key] = wall_by_group.get(key, 0.0) + wt
        else:
            with concurrent.futures.ProcessPoolExecutor(max_workers=effective_workers) as pool:
                futs = [
                    pool.submit(
                        _run_group,
                        variant, shape, run_type, todo_by_group[(variant, shape, run_type)], str(binary),
                        use_mesa, verbose, slot_idx, out_str, eff_variants, shapes, runs, seeds,
                        effective_workers, t_run_start, regions,
                    )
                    for slot_idx, (variant, shape, run_type) in enumerate(pending_groups)
                ]
                for fut in concurrent.futures.as_completed(futs):
                    key, gt_dicts, wt = fut.result()
                    for d in gt_dicts:
                        tr = TrialResult(**d)
                        trials_map[_trial_key(tr)] = tr
                    wall_by_group[key] = wall_by_group.get(key, 0.0) + wt

    total_wall = time.monotonic() - t_all_mono
    payload = _build_payload(
        trials_map,
        shapes=shapes,
        runs=runs,
        seeds=seeds,
        workers=effective_workers,
        total_wall=total_wall,
        variants=eff_variants,
        reachable_regions=regions,
        wall_by_group=wall_by_group,
    )
    if out_path is not None:
        _atomic_write_json(out_path, payload)
        lock_path = out_path.with_name(f".{out_path.name}.lock")
        if lock_path.exists():
            try:
                lock_path.unlink()
            except OSError:
                pass
    return payload


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="MuJoCo grasp success-rate benchmark harness")
    ap.add_argument("--seeds", type=int, default=30, help="paired seeds per shape (default: 30)")
    ap.add_argument("--seed-start", type=int, default=0, help="first seed integer (default: 0)")
    ap.add_argument("--shapes", default=",".join(BENCHMARK_SHAPES), help="comma-separated shapes")
    ap.add_argument("--runs", default=",".join(RUN_TYPES), help="comma-separated runs")
    ap.add_argument("--variants", default="single_view,oracle_height", help="comma-separated variants (single_view,oracle_height,multiview)")
    ap.add_argument("--regions-from", type=Path, default=None, help="load reachable_regions JSON from baseline run")
    ap.add_argument("--workers", type=int, default=6, help="parallel workers (default: 6)")
    ap.add_argument("--armd-bin", type=Path, default=None, help="path to armd binary")
    ap.add_argument("--out", type=Path, default=Path("grasp_rate_results.json"), help="JSON output path")
    ap.add_argument("--no-resume", action="store_true", help="ignore existing trials in --out and run fresh")
    ap.add_argument("--legacy-sampling", action="store_true", help="use scene default XY box instead of IK-reachable sampling")
    ap.add_argument("--no-mesa", action="store_true", help="do not force Mesa EGL vendor file")
    ap.add_argument("--quiet", action="store_true", help="suppress per-trial progress lines")
    args = ap.parse_args(argv)

    shapes = [s.strip() for s in args.shapes.split(",") if s.strip()]
    runs = [r.strip() for r in args.runs.split(",") if r.strip()]
    variants = [v.strip() for v in args.variants.split(",") if v.strip()]
    from rebot_sim.grasp_rate_mview import load_regions_from_json
    payload = run_benchmark(
        shapes=shapes, runs=runs, num_seeds=args.seeds, seed_start=args.seed_start, variants=variants,
        armd_bin=args.armd_bin, out_path=args.out, use_mesa=not args.no_mesa, workers=args.workers,
        resume=not args.no_resume, reachable_sampling=not args.legacy_sampling,
        reachable_regions=load_regions_from_json(args.regions_from), verbose=not args.quiet,
    )
    print("\n" + payload["summary_table"])
    print("\n" + payload["chord_rejection_table"])
    print(f"\nTotal wall time ({payload['meta']['workers']} workers): {payload['meta']['total_wall_time_s']:.2f} s "
          f"(per 30 seeds: {payload['meta']['wall_time_per_30_seeds_s']:.2f} s; "
          f"sum of group wall times: {payload['meta']['sum_group_wall_time_s']:.2f} s)")
    print(f"JSON written to: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
