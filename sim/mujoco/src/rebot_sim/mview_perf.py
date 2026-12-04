"""Paired simulation study for `measure_multiview` speed vs accuracy (Task M1).

Runs `armd --follower sim` against `rebot-sim --camera` (MuJoCo, B601-DM profile, v8 mount)
across known-geometry objects:
  - box:    upright 50 x 50 x 120 mm
  - bottle: upright Ø65 x 200 mm
  - banana: lying curved 5-capsule arc (~171.7 x 55.7 x 34 mm OBB)

For each object x 10 paired seeds (XY/yaw), evaluates the full grid:
  baseline_m {0.08, 0.06, 0.05} x speed_scale {0.3, 0.5} x settle_dwell_s {1.0, 0.0}
  (views = 3, motion = "orbit", return_to_start = true)

Note on servo lag: `rebot-sim` uses MuJoCo velocity servos with KPOS = 25 1/s (tau ~ 0.04 s)
and does not support `ARMD_MOCK_SERVO_MODEL`-equivalent Damiao POS_VEL lag (J1-J3 tau ~ 0.70 s,
J4-J6 tau ~ 0.185 s); settle timings and settle-induced retry/MOVED rates are therefore optimistic.
"""
from __future__ import annotations

import argparse
import collections
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import queue
import random
import socket
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any
import urllib.error
import urllib.request

# Import rebot_sim before mujoco so headless EGL defaults apply cleanly.
from rebot_sim.camera import DETECTION_SIZE, CameraMount, project_points
from rebot_sim.model import Indexer, load_model
from rebot_sim.scene import BANANA_ARC_RADIUS_M, BANANA_HALF_ANGLE_RAD, BANANA_RADIUS_M

import mujoco
import numpy as np
from websockets.sync.client import connect

REPO = Path(__file__).resolve().parents[4]
PROFILE = REPO / "kits" / "recamera-b601dm" / "profile" / "rebot-b601dm.json"
MESA_EGL = Path("/usr/share/glvnd/egl_vendor.d/50_mesa.json")

FORBIDDEN_PORTS = frozenset({18765, 18001, 18990})
MIN_PORT = 19000
DEFAULT_MOUNT_ROT_DEG = 0.0
DEFAULT_MOUNT_TILT_DEG = 0.0
SCAN_J2_RAD = -1.25
SCAN_J3_RAD = -2.05
TALL_SCAN_J2_RAD = -0.35
TALL_SCAN_J3_RAD = -2.45
READY_POSE_Q = [0.0, SCAN_J2_RAD, SCAN_J3_RAD, 1.5, 0.0, 0.0, 0.0]

BASELINE_GRID: tuple[float, ...] = (0.08, 0.06, 0.05)
SPEED_GRID: tuple[float, ...] = (0.3, 0.5)
DWELL_GRID: tuple[float, ...] = (1.0, 0.0)
DEFAULT_VIEWS = 3
DEFAULT_MOTION = "orbit"

_PORT_LOCK = threading.Lock()
_ALLOCATED_PORTS: set[int] = set()


@dataclass(frozen=True)
class GroundTruthShape:
    name: str
    scene_kind: str
    label: str
    height_m: float
    width_m: float
    length_m: float
    yaw_determinate: bool


# Exact horizontal OBB dimensions for the 3 study objects in `rebot_sim.scene`.
_BANANA_LENGTH_M = 2.0 * BANANA_ARC_RADIUS_M * math.sin(BANANA_HALF_ANGLE_RAD) + 2.0 * BANANA_RADIUS_M
_BANANA_WIDTH_M = BANANA_ARC_RADIUS_M * (1.0 - math.cos(BANANA_HALF_ANGLE_RAD)) + 2.0 * BANANA_RADIUS_M

STUDY_OBJECTS: dict[str, GroundTruthShape] = {
    "box": GroundTruthShape(
        name="box",
        scene_kind="box",
        label="box",
        height_m=0.120,
        width_m=0.050,
        length_m=0.050,
        yaw_determinate=False,
    ),
    "bottle": GroundTruthShape(
        name="bottle",
        scene_kind="bottle",
        label="bottle",
        height_m=0.200,
        width_m=0.065,
        length_m=0.065,
        yaw_determinate=False,
    ),
    "banana": GroundTruthShape(
        name="banana",
        scene_kind="banana",
        label="banana",
        height_m=2.0 * BANANA_RADIUS_M,
        width_m=_BANANA_WIDTH_M,
        length_m=_BANANA_LENGTH_M,
        yaw_determinate=True,
    ),
}


@dataclass(frozen=True)
class GridConfig:
    baseline_m: float
    speed_scale: float
    settle_dwell_s: float
    views: int = DEFAULT_VIEWS
    motion: str = DEFAULT_MOTION

    @property
    def config_id(self) -> str:
        return f"B{int(round(self.baseline_m * 1000))}_S{int(round(self.speed_scale * 10))}_D{int(round(self.settle_dwell_s * 10))}"


def build_grid() -> list[GridConfig]:
    return [
        GridConfig(baseline_m=b, speed_scale=s, settle_dwell_s=d)
        for b in BASELINE_GRID
        for s in SPEED_GRID
        for d in DWELL_GRID
    ]


def wrap_yaw_deg_180(angle_deg: float) -> float:
    """Wrap angle to [-90, 90) degrees (undirected major axis convention of mview_stereo)."""
    w = ((angle_deg + 90.0) % 180.0) - 90.0
    return -90.0 if abs(w - 90.0) < 1e-9 else w


def yaw_error_deg(measured_deg: float, truth_deg: float) -> float:
    """Signed angular difference in [-90, 90) deg modulo 180 deg."""
    return wrap_yaw_deg_180(measured_deg - truth_deg)


def alloc_port(kind: int = socket.SOCK_STREAM, used: set[int] | None = None, min_port: int = MIN_PORT) -> int:
    """Allocate a free local port >= min_port, never in FORBIDDEN_PORTS or globally active."""
    rng = random.SystemRandom()
    with _PORT_LOCK:
        reserved = set(FORBIDDEN_PORTS) | _ALLOCATED_PORTS | (used or set())
        for _ in range(300):
            cand = rng.randint(max(min_port, 19500), 59000)
            if cand in reserved:
                continue
            with socket.socket(socket.AF_INET, kind) as s:
                try:
                    s.bind(("127.0.0.1", cand))
                    port = int(s.getsockname()[1])
                except OSError:
                    continue
            if port >= min_port and port not in reserved:
                _ALLOCATED_PORTS.add(port)
                if used is not None:
                    used.add(port)
                return port
    raise RuntimeError(f"failed to allocate a free port >= {min_port}")


def release_ports(ports: set[int]) -> None:
    with _PORT_LOCK:
        _ALLOCATED_PORTS.difference_update(ports)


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


def wait_http(url: str, proc: subprocess.Popen, log_path: Path, timeout: float = 40.0) -> None:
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
    """Minimal WebSocket client for armd lease, heartbeats, and commands."""

    def __init__(self, http_port: int):
        self.base = f"http://127.0.0.1:{http_port}"
        self.ws = connect(f"ws://127.0.0.1:{http_port}/api/v1/ws", max_size=None)
        self.replies: queue.Queue[dict] = queue.Queue()
        self.obs: dict | None = None
        self.request_id = 0
        self.generation = 0
        self.running = True
        self._send_lock = threading.Lock()
        threading.Thread(target=self._recv, daemon=True).start()
        self.send({"type": "acquire_lease", "client_id": "mview_perf_study"})
        self.generation = int(self.reply({"lease_granted"})["generation"])
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def _recv(self) -> None:
        try:
            for text in self.ws:
                msg = json.loads(text)
                if "type" in msg:
                    self.replies.put(msg)
                elif "positions" in msg:
                    self.obs = msg
        except Exception:
            pass

    def _heartbeat(self) -> None:
        while self.running:
            obs = self.obs
            if obs is not None:
                try:
                    self.send({
                        "type": "heartbeat",
                        "generation": self.generation,
                        "epoch_id": obs["epoch_id"],
                    })
                except Exception:
                    if not self.running:
                        return
            time.sleep(0.25)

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
        return payload

    def send_command(self, path: str, body: dict, timeout: float = 10.0) -> dict:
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
        return self.reply({"command_ack", "command_reject"}, timeout=timeout)

    def command(self, path: str, body: dict, timeout: float = 10.0) -> dict:
        msg = self.send_command(path, body, timeout=timeout)
        if msg["type"] != "command_ack":
            raise RuntimeError(f"command {path} rejected: {msg}")
        return msg

    def wait_action(self, action_id: int, timeout: float = 120.0) -> dict:
        deadline = time.time() + timeout
        while time.time() < deadline:
            obs = self.observation()
            for rec in (obs.get("action"), obs.get("previous_action")):
                if rec and rec["id"] == action_id and rec["state"] != "running":
                    return rec
            time.sleep(0.05)
        raise TimeoutError(f"action {action_id} did not finish within {timeout:.1f} s")

    def close(self) -> None:
        self.running = False
        try:
            self.ws.close()
        except Exception:
            pass


class ScanPoseSolver:
    """Computes collision-free scan joint angles `[j1, J2, J3, j4, 0, 0, 0]` that centre
    a target point `(x, y, z)` in the v8 wrist camera image with TCP z >= 0.39 m."""

    def __init__(self, mount: CameraMount):
        self.mount = mount
        self.model = load_model(devarm_dir="", camera=mount)
        self.data = mujoco.MjData(self.model)
        self.idx = Indexer(self.model)
        self.cam_id = self.model.camera("wrist").id

    def solve(self, target_pt: tuple[float, float, float], tall: bool = False) -> list[float]:
        j1 = math.atan2(target_pt[1], target_pt[0])
        j2, j3 = (TALL_SCAN_J2_RAD, TALL_SCAN_J3_RAD) if tall else (SCAN_J2_RAD, SCAN_J3_RAD)
        lo, hi = 0.2, 2.8
        for _ in range(20):
            mid = 0.5 * (lo + hi)
            self.idx.set_motor_positions(self.data, [j1, j2, j3, mid, 0.0, 0.0])
            mujoco.mj_forward(self.model, self.data)
            uv, dep = project_points(self.data, self.cam_id, [target_pt], mount=self.mount)
            if dep[0] <= 0.05 or float(uv[0, 1]) > DETECTION_SIZE[1] / 2.0:
                lo = mid
            else:
                hi = mid
        j4 = 0.5 * (lo + hi)
        return [float(j1), j2, j3, float(j4), 0.0, 0.0, 0.0]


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
    for rel in ("target/release/armd", "target/debug/armd"):
        cand = REPO / rel
        if cand.is_file():
            return cand
    subprocess.run(["cargo", "build", "--quiet", "--bin", "armd"], cwd=REPO, check=True)
    return REPO / "target" / "debug" / "armd"


class SimRig:
    """Manages one `rebot-sim` + `armd --follower sim` pair; kills only recorded PIDs."""

    def __init__(
        self,
        scene_kind: str,
        armd_bin: Path,
        rot_deg: float = DEFAULT_MOUNT_ROT_DEG,
        tilt_deg: float = DEFAULT_MOUNT_TILT_DEG,
        use_mesa: bool = True,
    ):
        self.scene_kind = scene_kind
        self.armd_bin = armd_bin
        self.rot_deg = rot_deg
        self.tilt_deg = tilt_deg
        self.use_mesa = use_mesa
        self._tmp = tempfile.TemporaryDirectory(prefix=f"mview_perf_{scene_kind}_")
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
        udp = alloc_port(socket.SOCK_DGRAM, self._ports)
        http_port = alloc_port(socket.SOCK_STREAM, self._ports)
        video = alloc_port(socket.SOCK_STREAM, self._ports)
        percep = alloc_port(socket.SOCK_STREAM, self._ports)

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
        # Align armd's camera intrinsics with the simulator's exact focal length.
        fx_px = float(self.cam["fx_px"])
        profile["grasp"]["fx_px"] = fx_px
        profile["grasp"]["fy_px"] = fx_px
        profile_path = self.tmp_path / "profile.json"
        profile_path.write_text(json.dumps(profile))

        armd_env = dict(
            os.environ,
            ARMD_POSES=str(self.tmp_path / "poses.json"),
            ARMD_KEEPOUT=str(self.tmp_path / "keepout.json"),
            ARMD_GRASP_SETUP=str(self.tmp_path / "grasp.json"),
            ARMD_DETECTOR_URL=self.sim_base,
            ARMD_SNAPSHOT_PORT=str(video),
            RUST_LOG="armd=warn",
        )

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
        # Lift the arm to a high standoff pose before any seeded measurement starts.
        self.move_to_joints(READY_POSE_Q)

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

    def move_to_joints(self, q: list[float]) -> None:
        assert self.client is not None
        last_rec: dict[str, Any] | None = None
        for attempt in range(3):
            ack = self.client.command("/api/v1/motion/jog", {"target_positions": q, "speed_scale": 0.6})
            rec = self.client.wait_action(ack["action_id"], timeout=45.0)
            if rec["state"] == "done":
                time.sleep(0.25)
                return
            last_rec = rec
            if rec.get("code") == "STOPPED" and attempt < 2:
                time.sleep(0.4)
                if q != READY_POSE_Q:
                    b_ack = self.client.send_command("/api/v1/motion/jog", {"target_positions": READY_POSE_Q, "speed_scale": 0.6})
                    if b_ack["type"] == "command_ack":
                        self.client.wait_action(b_ack["action_id"], timeout=45.0)
                    time.sleep(0.25)
                continue
            break
        raise RuntimeError(f"scan jog failed: {last_rec}")

    def reset_scene(self, seed: int) -> dict:
        status, state = http_json(self.sim_base + "/sim/reset", {"seed": seed}, timeout=10.0)
        if status != 200 or "error" in state:
            raise RuntimeError(f"/sim/reset failed ({status}): {state}")
        time.sleep(0.15)
        _, state = http_json(self.sim_base + "/sim/state", timeout=5.0)
        return state


def run_paired_seed(
    rig: SimRig,
    shape: GroundTruthShape,
    seed: int,
    configs: list[GridConfig],
) -> list[dict[str, Any]]:
    """Run all grid configs paired on the same `(shape, seed)` scene & starting pose."""
    assert rig.client is not None and rig._scan_solver is not None
    state = rig.reset_scene(seed)
    obj = next(o for o in state["objects"] if o["name"] == shape.scene_kind)
    obj_pos = [float(v) for v in obj["pos"]]
    quat = [float(v) for v in obj["quat"]]
    gt_yaw_deg = wrap_yaw_deg_180(math.degrees(2.0 * math.atan2(quat[3], quat[0])))
    target_z = min(shape.height_m * 0.5, 0.10)
    scan_q = rig._scan_solver.solve((obj_pos[0], obj_pos[1], target_z), tall=shape.height_m > 0.15)
    rig.move_to_joints(scan_q)
    # Re-reset the scene after positioning so the object is guaranteed upright and undisturbed.
    state = rig.reset_scene(seed)
    obj = next(o for o in state["objects"] if o["name"] == shape.scene_kind)
    obj_pos = [float(v) for v in obj["pos"]]
    quat = [float(v) for v in obj["quat"]]
    gt_yaw_deg = wrap_yaw_deg_180(math.degrees(2.0 * math.atan2(quat[3], quat[0])))

    results: list[dict[str, Any]] = []
    for cfg in configs:
        # Ensure exact paired start pose even if a prior run ended off-start.
        obs_q = rig.client.observation().get("positions") or []
        if len(obs_q) >= 6 and max(abs(obs_q[i] - scan_q[i]) for i in range(6)) > 0.015:
            rig.move_to_joints(scan_q)

        body = {
            "label": shape.label,
            "baseline_m": cfg.baseline_m,
            "speed_scale": cfg.speed_scale,
            "settle_dwell_s": cfg.settle_dwell_s,
            "views": cfg.views,
            "motion": cfg.motion,
            "return_to_start": True,
        }
        t0 = time.monotonic()
        reply = rig.client.send_command("/api/v1/action/measure_multiview", body, timeout=15.0)
        if reply["type"] != "command_ack":
            wall_s = time.monotonic() - t0
            results.append({
                "object": shape.name,
                "seed": seed,
                "config_id": cfg.config_id,
                "baseline_m": cfg.baseline_m,
                "speed_scale": cfg.speed_scale,
                "settle_dwell_s": cfg.settle_dwell_s,
                "views": cfg.views,
                "motion": cfg.motion,
                "ground_truth": {
                    "pos": obj_pos,
                    "quat": quat,
                    "yaw_deg": round(gt_yaw_deg, 2),
                    "height_m": round(shape.height_m, 5),
                    "width_m": round(shape.width_m, 5),
                    "length_m": round(shape.length_m, 5),
                    "yaw_determinate": shape.yaw_determinate,
                },
                "state": "rejected",
                "code": reply.get("code") or "COMMAND_REJECTED",
                "why": reply.get("message"),
                "success": False,
                "wall_s": round(wall_s, 4),
                "total_ms": None,
                "timings": None,
                "measured": None,
                "errors": None,
            })
            continue

        rec = rig.client.wait_action(reply["action_id"], timeout=120.0)
        wall_s = time.monotonic() - t0
        meas = rec.get("measurement") or {}
        timings = meas.get("timings") or meas.get("timing")
        objs = meas.get("objects") or []
        ok = rec.get("state") == "done" and len(objs) > 0
        code = None if ok else (rec.get("code") or meas.get("why") or "FAILED")
        why = meas.get("why") or rec.get("message")

        measured = None
        errors = None
        if ok:
            m0 = objs[0]
            mh = float(m0["height_m"])
            mw = float(m0["width_m"])
            ml = float(m0["length_m"])
            myaw = float(m0["yaw_deg"])
            h_err = (mh - shape.height_m) * 1000.0
            w_err = (mw - shape.width_m) * 1000.0
            l_err = (ml - shape.length_m) * 1000.0
            y_err = yaw_error_deg(myaw, gt_yaw_deg) if shape.yaw_determinate else None
            measured = {
                "height_m": mh,
                "width_m": mw,
                "length_m": ml,
                "yaw_deg": myaw,
                "n_points": m0.get("n_points"),
                "n_top_band_points": m0.get("n_top_band_points"),
                "reproj_rms_px": m0.get("reproj_rms_px"),
                "footprint_source": m0.get("footprint_source"),
                "footprint_method": m0.get("footprint_method"),
                "height_range_m": meas.get("height_range_m"),
            }
            errors = {
                "height_err_mm": round(h_err, 2),
                "abs_height_err_mm": round(abs(h_err), 2),
                "width_err_mm": round(w_err, 2),
                "abs_width_err_mm": round(abs(w_err), 2),
                "length_err_mm": round(l_err, 2),
                "abs_length_err_mm": round(abs(l_err), 2),
                "yaw_err_deg": round(y_err, 2) if y_err is not None else None,
                "abs_yaw_err_deg": round(abs(y_err), 2) if y_err is not None else None,
            }

        total_ms = timings.get("total_ms") if isinstance(timings, dict) else None
        results.append({
            "object": shape.name,
            "seed": seed,
            "config_id": cfg.config_id,
            "baseline_m": cfg.baseline_m,
            "speed_scale": cfg.speed_scale,
            "settle_dwell_s": cfg.settle_dwell_s,
            "views": cfg.views,
            "motion": cfg.motion,
            "ground_truth": {
                "pos": obj_pos,
                "quat": quat,
                "yaw_deg": round(gt_yaw_deg, 2),
                "height_m": round(shape.height_m, 5),
                "width_m": round(shape.width_m, 5),
                "length_m": round(shape.length_m, 5),
                "yaw_determinate": shape.yaw_determinate,
            },
            "state": rec.get("state"),
            "code": code,
            "why": why,
            "success": ok,
            "wall_s": round(wall_s, 4),
            "total_ms": total_ms,
            "timings": timings,
            "measured": measured,
            "errors": errors,
        })
    return results


def _percentile(vals: list[float], q: float) -> float | None:
    if not vals:
        return None
    return float(np.percentile(np.asarray(vals, dtype=np.float64), q))


def mark_pareto(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Mark the Pareto-optimal configs (minimizing p50_total_s, refusal_rate,
    abs_height_err_p50_mm, abs_width_err_p50_mm, and abs_yaw_err_p50_deg).

    A row A dominates B iff A is <= B on every objective and strictly < on at least one.
    Rows missing accuracy metrics (100 % refusal) cannot dominate rows with valid accuracy.
    """
    def vec(r: dict[str, Any]) -> tuple[float, ...]:
        def val(k: str) -> float:
            v = r.get(k)
            return float("inf") if v is None else float(v)
        return (
            val("p50_total_s"),
            val("refusal_rate"),
            val("abs_height_err_p50_mm"),
            val("abs_width_err_p50_mm"),
            val("abs_yaw_err_p50_deg"),
        )

    vecs = [vec(r) for r in rows]
    out: list[dict[str, Any]] = []
    for i, r in enumerate(rows):
        vi = vecs[i]
        dominated = False
        if r.get("successes", 0) == 0:
            dominated = any(rows[j].get("successes", 0) > 0 for j in range(len(rows)))
        else:
            for j, vj in enumerate(vecs):
                if i == j:
                    continue
                if all(a <= b + 1e-9 for a, b in zip(vj, vi)) and any(a < b - 1e-9 for a, b in zip(vj, vi)):
                    dominated = True
                    break
        row = dict(r)
        row["pareto"] = not dominated
        out.append(row)
    return out


def summarize_trials(trials: list[dict[str, Any]], configs: list[GridConfig]) -> list[dict[str, Any]]:
    """Aggregate per-config metrics across all objects and seeds, and mark the Pareto set."""
    by_cfg: dict[str, list[dict[str, Any]]] = collections.defaultdict(list)
    for tr in trials:
        by_cfg[tr["config_id"]].append(tr)

    rows: list[dict[str, Any]] = []
    for cfg in configs:
        group = by_cfg.get(cfg.config_id, [])
        n = len(group)
        succ = [t for t in group if t["success"]]
        refusals = [t for t in group if not t["success"]]
        refusal_codes = dict(collections.Counter(str(t["code"]) for t in refusals))

        total_s_vals = [
            float(t["total_ms"]) / 1000.0 if t.get("total_ms") is not None else float(t["wall_s"])
            for t in group
        ]
        motion_s_vals = [float(t["timings"]["motion_ms"]) / 1000.0 for t in succ if isinstance(t.get("timings"), dict) and t["timings"].get("motion_ms") is not None]
        settle_s_vals = [float(t["timings"]["settle_ms"]) / 1000.0 for t in succ if isinstance(t.get("timings"), dict) and t["timings"].get("settle_ms") is not None]
        return_s_vals = [float(t["timings"]["return_ms"]) / 1000.0 for t in succ if isinstance(t.get("timings"), dict) and t["timings"].get("return_ms") is not None]
        compute_ms_vals = [float(t["timings"]["compute_ms"]) for t in succ if isinstance(t.get("timings"), dict) and t["timings"].get("compute_ms") is not None]

        h_errs = [float(t["errors"]["abs_height_err_mm"]) for t in succ if t.get("errors")]
        w_errs = [float(t["errors"]["abs_width_err_mm"]) for t in succ if t.get("errors")]
        l_errs = [float(t["errors"]["abs_length_err_mm"]) for t in succ if t.get("errors")]
        y_errs = [
            float(t["errors"]["abs_yaw_err_deg"])
            for t in succ
            if t.get("errors") and t["errors"].get("abs_yaw_err_deg") is not None
        ]

        def r(v: float | None, nd: int = 2) -> float | None:
            return None if v is None else round(v, nd)

        rows.append({
            "config_id": cfg.config_id,
            "baseline_m": cfg.baseline_m,
            "speed_scale": cfg.speed_scale,
            "settle_dwell_s": cfg.settle_dwell_s,
            "views": cfg.views,
            "motion": cfg.motion,
            "trials": n,
            "successes": len(succ),
            "refusal_rate": round(len(refusals) / n, 4) if n else 0.0,
            "refusal_codes": refusal_codes,
            "p50_total_s": r(_percentile(total_s_vals, 50), 3),
            "p95_total_s": r(_percentile(total_s_vals, 95), 3),
            "p50_motion_s": r(_percentile(motion_s_vals, 50), 3),
            "p50_settle_s": r(_percentile(settle_s_vals, 50), 3),
            "p50_return_s": r(_percentile(return_s_vals, 50), 3),
            "p50_compute_ms": r(_percentile(compute_ms_vals, 50), 1),
            "abs_height_err_p50_mm": r(_percentile(h_errs, 50), 2),
            "abs_height_err_p95_mm": r(_percentile(h_errs, 95), 2),
            "abs_width_err_p50_mm": r(_percentile(w_errs, 50), 2),
            "abs_width_err_p95_mm": r(_percentile(w_errs, 95), 2),
            "abs_length_err_p50_mm": r(_percentile(l_errs, 50), 2),
            "abs_length_err_p95_mm": r(_percentile(l_errs, 95), 2),
            "abs_yaw_err_p50_deg": r(_percentile(y_errs, 50), 2),
            "abs_yaw_err_p95_deg": r(_percentile(y_errs, 95), 2),
        })
    return mark_pareto(rows)


def format_summary_table(rows: list[dict[str, Any]]) -> str:
    """Format the per-config summary Markdown table with Pareto markers."""
    header = (
        "| Config | B (m) | Speed | Dwell (s) | Total p50/p95 (s) | Refusal | "
        "|h err| p50/p95 (mm) | |w err| p50/p95 (mm) | |yaw err| p50/p95 (deg) | Pareto |"
    )
    sep = "|---|---:|---:|---:|---:|---:|---:|---:|---:|:---:|"
    lines = [header, sep]

    def fmt_pair(a: float | None, b: float | None, fmt: str = ".2f") -> str:
        if a is None or b is None:
            return "—"
        return f"{a:{fmt}} / {b:{fmt}}"

    for row in rows:
        ref_pct = f"{row['refusal_rate'] * 100.0:.1f}% ({row['trials'] - row['successes']}/{row['trials']})"
        pareto = "**YES**" if row.get("pareto") else ""
        lines.append(
            f"| {row['config_id']} | {row['baseline_m']:.2f} | {row['speed_scale']:.1f} | "
            f"{row['settle_dwell_s']:.1f} | {fmt_pair(row['p50_total_s'], row['p95_total_s'])} | "
            f"{ref_pct} | {fmt_pair(row['abs_height_err_p50_mm'], row['abs_height_err_p95_mm'], '.1f')} | "
            f"{fmt_pair(row['abs_width_err_p50_mm'], row['abs_width_err_p95_mm'], '.1f')} | "
            f"{fmt_pair(row['abs_yaw_err_p50_deg'], row['abs_yaw_err_p95_deg'], '.1f')} | {pareto} |"
        )
    return "\n".join(lines)


def _run_shard(
    shape: GroundTruthShape,
    seeds: list[int],
    configs: list[GridConfig],
    armd_bin: Path,
    use_mesa: bool,
) -> list[dict[str, Any]]:
    rig = SimRig(shape.scene_kind, armd_bin, use_mesa=use_mesa)
    out: list[dict[str, Any]] = []
    try:
        rig.start()
        for seed in seeds:
            for attempt in range(2):
                try:
                    seed_res = run_paired_seed(rig, shape, seed, configs)
                    out.extend(seed_res)
                    ok_n = sum(1 for r in seed_res if r["success"])
                    print(f"[progress] {shape.name} seed={seed} ok={ok_n}/{len(seed_res)}", flush=True)
                    break
                except Exception as exc:
                    if attempt == 0:
                        print(f"[warn] {shape.name} seed={seed} failed ({exc}); restarting rig and retrying", flush=True)
                        rig.close()
                        rig = SimRig(shape.scene_kind, armd_bin, use_mesa=use_mesa)
                        rig.start()
                    else:
                        raise
    finally:
        rig.close()
    return out


def run_study(
    object_names: list[str],
    seeds: list[int],
    workers: int,
    armd_bin: Path,
    output_path: Path,
    use_mesa: bool = True,
    config_ids: list[str] | None = None,
) -> dict[str, Any]:
    t_wall0 = time.monotonic()
    configs = build_grid()
    if config_ids:
        by_id = {c.config_id: c for c in configs}
        configs = [by_id[cid] for cid in config_ids]
    shapes = [STUDY_OBJECTS[name] for name in object_names]

    # Split (shape, seeds) into <= `workers` balanced shards so each worker keeps one live rig per shape.
    shards: list[tuple[GroundTruthShape, list[int]]] = []
    per_shape_workers = max(1, workers // max(1, len(shapes)))
    for shape in shapes:
        k = min(per_shape_workers, len(seeds))
        chunks = [seeds[i::k] for i in range(k)]
        for ch in chunks:
            if ch:
                shards.append((shape, ch))

    all_trials: list[dict[str, Any]] = []
    max_workers = min(max(1, workers), len(shards))
    if max_workers == 1:
        for shape, ch in shards:
            all_trials.extend(_run_shard(shape, ch, configs, armd_bin, use_mesa))
    else:
        with ThreadPoolExecutor(max_workers=max_workers) as pool:
            futs = [pool.submit(_run_shard, shape, ch, configs, armd_bin, use_mesa) for shape, ch in shards]
            for fut in as_completed(futs):
                all_trials.extend(fut.result())

    obj_order = {name: i for i, name in enumerate(object_names)}
    cfg_order = {c.config_id: i for i, c in enumerate(configs)}
    all_trials.sort(key=lambda t: (obj_order[t["object"]], t["seed"], cfg_order[t["config_id"]]))

    summary = summarize_trials(all_trials, configs)
    per_object_summary = {
        name: summarize_trials([t for t in all_trials if t["object"] == name], configs)
        for name in object_names
    }
    wall_s = round(time.monotonic() - t_wall0, 2)
    table = format_summary_table(summary)

    doc = {
        "meta": {
            "study": "measure_multiview_sim_perf",
            "objects": [asdict(s) for s in shapes],
            "seeds": seeds,
            "grid": [asdict(c) for c in configs],
            "workers": max_workers,
            "wall_time_s": wall_s,
            "armd_bin": str(armd_bin),
            "servo_lag_note": (
                "rebot-sim MuJoCo velocity servos use KPOS=25 1/s (tau~0.04 s) and do not support "
                "ARMD_MOCK_SERVO_MODEL-equivalent Damiao POS_VEL lag (J1-J3 tau~0.70 s, J4-J6 tau~0.185 s); "
                "settle timings and MOVED retry rates are optimistic relative to hardware."
            ),
            "pareto_objectives": [
                "min(p50_total_s)",
                "min(refusal_rate)",
                "min(abs_height_err_p50_mm)",
                "min(abs_width_err_p50_mm)",
                "min(abs_yaw_err_p50_deg)",
            ],
        },
        "summary": summary,
        "per_object_summary": per_object_summary,
        "summary_table_md": table,
        "trials": all_trials,
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(doc, indent=2) + "\n")
    return doc


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Paired sim performance study for measure_multiview")
    parser.add_argument("--objects", default="box,bottle,banana", help="Comma-separated objects from box,bottle,banana")
    parser.add_argument("--configs", default="", help="Optional comma-separated config IDs from the grid (default: all 12)")
    parser.add_argument("--seeds", type=int, default=10, help="Number of paired seeds per object (1..N)")
    parser.add_argument("--workers", type=int, default=6, help="Parallel (sim + armd) worker rigs")
    parser.add_argument("--armd-bin", type=Path, default=None, help="Path to armd binary")
    parser.add_argument("--output", type=Path, required=True, help="Output JSON path")
    parser.add_argument("--no-mesa", action="store_true", help="Disable Mesa EGL vendor override")
    args = parser.parse_args(argv)

    object_names = [o.strip() for o in args.objects.split(",") if o.strip()]
    for name in object_names:
        if name not in STUDY_OBJECTS:
            parser.error(f"unknown object {name!r} (expected one of {', '.join(STUDY_OBJECTS)})")
    if args.seeds < 1:
        parser.error("--seeds must be >= 1")
    config_ids: list[str] | None = None
    if args.configs.strip():
        valid_ids = {c.config_id for c in build_grid()}
        config_ids = [c.strip() for c in args.configs.split(",") if c.strip()]
        for cid in config_ids:
            if cid not in valid_ids:
                parser.error(f"unknown config {cid!r} (expected one of {', '.join(sorted(valid_ids))})")
    seeds = list(range(1, args.seeds + 1))
    armd_bin = resolve_armd_binary(args.armd_bin)

    doc = run_study(
        object_names=object_names,
        seeds=seeds,
        workers=args.workers,
        armd_bin=armd_bin,
        output_path=args.output,
        use_mesa=not args.no_mesa,
        config_ids=config_ids,
    )
    print(doc["summary_table_md"])
    print(f"\nWrote {len(doc['trials'])} trials to {args.output} in {doc['meta']['wall_time_s']} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
