"""End-to-end MuJoCo simulation tests for the SenseCAP ONE PCB + fixed dual-cup suction rig.

Verifies:
1. Dual-cup ray-verified suction physics (40 mm spacing, Ø14 mm cups, current full-length brackets):
   - Rejects sealing over the central locating pin, over the 12:00 2x10 header, and when hovering
     above `suction_range_m`.
   - Engages cleanly when both cups land coplanarly on the 10:00 <-> 2:00 flat zones.
2. Full `rebot-sim` + `armd --follower sim --tool electronic_sucker_dual --tool-url sim://...`
   pick-and-place round-trip cycle via `sequences` (`Step::ToolIo` + `repeat`):
   - Vertical extraction off Tray A's central locating pin (no pin jam),
   - Transit with live `vacuum_engaged == True` reported via `SimIoAdapter`,
   - Vertical re-insertion over Tray B's central locating pin + 800 ms vent release,
   - Stage evaluator reports `pcb_inserted_into_tray_b == True`,
   - Deterministic return leg Tray B -> Tray A completing a full repeat cycle.
"""

from __future__ import annotations

import json
import math
import os
import queue
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import mujoco
import numpy as np
import pytest
from websockets.sync.client import connect

from rebot_sim.model import Indexer, load_model
from rebot_sim.pack import PackScene, load_scene_pack, load_tool_pack

REPO = Path(__file__).resolve().parents[3]
PROFILE = REPO / "kits" / "recamera-b601dm" / "profile" / "rebot-b601dm.json"
TOOL_DIR = REPO / "sim" / "mujoco" / "packs" / "tools" / "electronic_sucker_dual"
TOOL_JSON = TOOL_DIR / "tool.json"
SCENE_DIR = REPO / "sim" / "mujoco" / "packs" / "scenes" / "sensecap_one_pcb"

TOOL_DOWN = {"rpy": [0.0, math.pi / 2, 0.0]}
TRAY_A_XY = (0.260, -0.105)
TRAY_B_XY = (0.260, 0.105)
# 10:00 <-> 2:00 flat dual-cup landing offset (+17 mm along +x clears central pin & 12:00 header)
SAFE_DX_M = 0.017
PICK_Z_M = 0.0065
PRE_PIN_Z_M = 0.028
CLEAR_Z_M = 0.075


def _free_port(kind: int = socket.SOCK_STREAM) -> int:
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _armd_binary() -> Path:
    if os.environ.get("ARMD_BIN"):
        return Path(os.environ["ARMD_BIN"])
    dbg = REPO / "target" / "debug" / "armd"
    if dbg.is_file():
        return dbg
    subprocess.run(
        ["cargo", "build", "--quiet", "--locked", "--features", "tool-io-experimental", "--bin", "armd"],
        cwd=REPO,
        check=True,
    )
    return dbg


def _http_get(url: str, timeout: float = 5.0) -> dict:
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def _solve_arm_ik_simple(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    idx: Indexer,
    target_tcp: np.ndarray,
    target_dir_x: np.ndarray = np.array([0.0, 0.0, -1.0]),
    target_dir_y: np.ndarray = np.array([0.0, 1.0, 0.0]),
    iters: int = 160,
) -> np.ndarray:
    """Damped least-squares IK for fast unit-level MuJoCo placement checks."""
    q = np.array([0.0, -0.8, -1.0, 0.0, -0.5, 0.0, 0.0], dtype=float)
    tcp_sid = model.site("tcp").id
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    arm_dofs = idx.qvel[:6]
    for _ in range(iters):
        idx.set_motor_positions(data, q)
        mujoco.mj_forward(model, data)
        p = data.site_xpos[tcp_sid]
        R = data.site_xmat[tcp_sid].reshape(3, 3)
        ep = target_tcp - p
        # Orientation error: align site +x with target_dir_x and site +y with target_dir_y
        er = 0.5 * (np.cross(R[:, 0], target_dir_x) + np.cross(R[:, 1], target_dir_y))
        err = np.concatenate([ep, er])
        if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er) < 2e-3:
            break
        mujoco.mj_jacSite(model, data, jacp, jacr, tcp_sid)
        J = np.vstack([jacp[:, arm_dofs], jacr[:, arm_dofs]])
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(6), err)
        q[:6] = np.clip(q[:6] + 0.5 * dq, -3.0, 3.0)
        q[1] = min(q[1], -0.05)
        q[2] = min(q[2], -0.05)
    idx.set_motor_positions(data, q)
    mujoco.mj_forward(model, data)
    return q


def test_sensecap_dual_cup_sealing_rejects_pin_and_header_accepts_10_2_axis():
    """Dual 14 mm cups spaced 40 mm apart only seal when BOTH hit flat PCB unobstructed."""
    sp = load_scene_pack("sensecap_one_pcb")
    tp = load_tool_pack("electronic_sucker_dual")
    assert sp is not None
    assert tp.id == "electronic_sucker_dual"
    assert tp.tcp_offset == [0.0472, 0.0, 0.0065]

    model = load_model(robot="b601dm", scene_pack=sp, tool_pack=tp)
    data = mujoco.MjData(model)
    idx = Indexer(model, tool_pack=tp)
    ps = PackScene(model, sp, tp)
    ps.reset(data)

    # 1) Aim directly over central locating pin -> rejected (pin blocks / hole underneath)
    _solve_arm_ik_simple(model, data, idx, np.array([TRAY_A_XY[0], TRAY_A_XY[1], 0.022]))
    io = ps.set_io({"vacuum": True}, data)
    assert io["vacuum_engaged"] is False, f"expected pin/high pose rejected, got {io}"
    ps.set_io({"vacuum": False}, data)

    # 2) Aim directly over 12:00 black shrouded pin header -> rejected (obstacle geom)
    _solve_arm_ik_simple(model, data, idx, np.array([TRAY_A_XY[0] + 0.0365, TRAY_A_XY[1], 0.011]))
    io = ps.set_io({"vacuum": True}, data)
    assert io["vacuum_engaged"] is False, f"expected 12:00 header rejected, got {io}"
    ps.set_io({"vacuum": False}, data)

    # 3) Hover 25 mm above safe 10:00<->2:00 zone -> rejected (outside 8 mm suction_range_m)
    _solve_arm_ik_simple(model, data, idx, np.array([TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], 0.030]))
    io = ps.set_io({"vacuum": True}, data)
    assert io["vacuum_engaged"] is False, f"expected hover rejected, got {io}"
    ps.set_io({"vacuum": False}, data)

    # 4) Land cleanly on 10:00<->2:00 flat zones (40 mm cup spacing, Ø14 mm cups) -> ENGAGED!
    _solve_arm_ik_simple(model, data, idx, np.array([TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PICK_Z_M]))
    io = ps.set_io({"vacuum": True}, data)
    assert io["vacuum_engaged"] is True, f"expected 10:00<->2:00 safe axis to seal, got {io}"
    ps.set_io({"vacuum": False}, data)
    assert ps.io_state(data)["vacuum_engaged"] is False


class _ArmdWsClient:
    """Minimal WebSocket client matching `test_armd_sim.py`."""

    def __init__(self, http_port: int):
        self.base = f"http://127.0.0.1:{http_port}"
        self.ws = connect(f"ws://127.0.0.1:{http_port}/api/v1/ws", max_size=None)
        self._send_lock = threading.Lock()
        self.replies: queue.Queue = queue.Queue()
        self.obs: dict | None = None
        self.request_id = 0
        self.generation = 0
        self.running = True
        threading.Thread(target=self._recv, daemon=True).start()
        self.send({"type": "acquire_lease", "client_id": "sensecap_sim_e2e"})
        self.generation = self.reply({"lease_granted"})["generation"]
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def _recv(self):
        try:
            for text in self.ws:
                msg = json.loads(text)
                if "type" in msg:
                    self.replies.put(msg)
                elif "positions" in msg:
                    self.obs = msg
        except Exception:
            pass

    def _heartbeat(self):
        while self.running:
            if self.obs is not None:
                try:
                    self.send(
                        {
                            "type": "heartbeat",
                            "generation": self.generation,
                            "epoch_id": self.obs["epoch_id"],
                        }
                    )
                except Exception:
                    return
            time.sleep(0.3)

    def send(self, msg: dict):
        with self._send_lock:
            self.ws.send(json.dumps(msg))

    def reply(self, kinds: set[str], timeout: float = 8.0) -> dict:
        deadline = time.time() + timeout
        while True:
            msg = self.replies.get(timeout=max(0.01, deadline - time.time()))
            if msg["type"] in kinds:
                return msg

    def observation(self) -> dict:
        return _http_get(self.base + "/api/v1/observation")

    def schema(self) -> dict:
        return _http_get(self.base + "/api/v1/observation/schema")

    def command(self, path: str, body: dict) -> dict:
        self.request_id += 1
        epoch = self.observation()["epoch_id"]
        self.send(
            {
                "type": "command",
                "request_id": self.request_id,
                "generation": self.generation,
                "epoch_id": epoch,
                "path": path,
                "body": body,
            }
        )
        msg = self.reply({"command_ack", "command_reject"})
        assert msg["type"] == "command_ack", f"{path} rejected: {msg}"
        return msg

    def wait_action(self, action_id: int, timeout: float = 60.0) -> dict:
        deadline = time.time() + timeout
        while time.time() < deadline:
            obs = self.observation()
            for rec in (obs.get("action"), obs.get("previous_action")):
                if rec and rec["id"] == action_id and rec["state"] != "running":
                    return rec
            time.sleep(0.08)
        raise TimeoutError(f"action {action_id} did not finish within {timeout}s")

    def move_to(self, xyz: tuple[float, float, float], speed: float = 0.08) -> dict:
        ack = self.command(
            "/api/v1/action/move_to",
            {
                "position": list(xyz),
                "orientation": TOOL_DOWN,
                "speed": {"linear": speed},
            },
        )
        res = self.wait_action(ack["action_id"])
        if res["state"] != "done":
            obs = self.observation()
            raise AssertionError(
                f"move_to {xyz} failed: {res} | safety={obs.get('safety_state')} "
                f"fault={obs.get('fault_code')}:{obs.get('fault_message')} "
                f"lease={obs.get('lease_holder')} tcp={obs.get('tcp_pose')}"
            )
        return res

    def close(self):
        self.running = False
        self.ws.close()


def test_sensecap_pick_place_roundtrip_sequence_e2e(tmp_path: Path):
    """Full armd + rebot-sim + SimIoAdapter round-trip Tray A -> Tray B -> Tray A via sequences."""
    armd_bin = _armd_binary()
    udp_port = _free_port(socket.SOCK_DGRAM)
    video_port = _free_port()
    perc_port = _free_port()
    armd_port = _free_port()

    sim_log = open(tmp_path / "sim.log", "w")
    armd_log = open(tmp_path / "armd.log", "w")

    sim = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "rebot_sim.server",
            "--port",
            str(udp_port),
            "--headless",
            "--hold-start-pose",
            "--scene",
            str(SCENE_DIR),
            "--tool",
            str(TOOL_DIR),
            "--camera",
            "--fps",
            "10",
            "--camera-size",
            "640x360",
            "--video-port",
            str(video_port),
            "--perception-port",
            str(perc_port),
        ],
        stdout=sim_log,
        stderr=subprocess.STDOUT,
    )

    armd = None
    client = None
    try:
        # Wait for rebot-sim HTTP /sim/io to become ready
        sim_base = f"http://127.0.0.1:{perc_port}"
        deadline = time.time() + 25.0
        while time.time() < deadline:
            assert sim.poll() is None, f"rebot-sim exited early:\n{(tmp_path / 'sim.log').read_text()}"
            try:
                io_st = _http_get(f"{sim_base}/sim/io", timeout=1.0)
                if "io" in io_st:
                    break
            except Exception:
                time.sleep(0.2)
        else:
            raise TimeoutError(f"rebot-sim /sim/io not ready:\n{(tmp_path / 'sim.log').read_text()}")

        env = dict(
            os.environ,
            ARMD_POSES=str(tmp_path / "poses.json"),
            ARMD_SEQUENCES=str(tmp_path / "sequences.json"),
            ARMD_KEEPOUT=str(tmp_path / "keepout.json"),
            ARMD_GRASP_SETUP=str(tmp_path / "grasp.json"),
            ARMD_TOOL_COMMISSIONING=str(tmp_path / "commissioning.json"),
            ARMD_DETECTOR_URL=sim_base,
        )
        armd = subprocess.Popen(
            [
                str(armd_bin),
                "--follower",
                "sim",
                "--follower-port",
                f"udp://127.0.0.1:{udp_port}",
                "--config",
                str(PROFILE),
                "--tool",
                str(TOOL_JSON),
                "--tool-url",
                f"sim://127.0.0.1:{perc_port}",
                "--port",
                str(armd_port),
                "--log-dir",
                "off",
                "--blackbox-dir",
                "off",
            ],
            env=env,
            stdout=armd_log,
            stderr=subprocess.STDOUT,
        )

        # Wait for armd HTTP + SimIoAdapter Ready
        deadline = time.time() + 20.0
        while time.time() < deadline:
            assert armd.poll() is None, f"armd exited early:\n{(tmp_path / 'armd.log').read_text()}"
            try:
                obs = _http_get(f"http://127.0.0.1:{armd_port}/api/v1/observation", timeout=1.0)
                if obs.get("tool_io", {}).get("link") == "ready":
                    break
            except Exception:
                time.sleep(0.15)
        else:
            raise TimeoutError(f"armd / SimIoAdapter not ready:\n{(tmp_path / 'armd.log').read_text()}")

        client = _ArmdWsClient(armd_port)
        schema = client.schema()
        active_tool = schema["active_tool"]
        assert active_tool["id"] == "electronic_sucker_dual"
        assert active_tool["kind"] == "suction"

        # 1) Confirm tool commissioning & enable arm
        if active_tool.get("commissioning_required"):
            client.command(
                "/api/v1/tool/commissioning/confirm",
                {
                    "confirm": True,
                    "tool_id": active_tool["id"],
                    "tool_config_digest": active_tool["config_digest"],
                },
            )
        client.command("/api/v1/torque", {"enable": True})
        home_res = client.wait_action(client.command("/api/v1/motion/home", {})["action_id"])
        assert home_res["state"] == "done", f"home failed: {home_res}"

        # 2) Move to each clean vertical waypoint and teach/save poses in armd
        # Including pre_a / pre_b just above the 20 mm locating pin tip eliminates joint-space
        # XY arc curvature while threading the Ø15 mm PCB bore over the Ø11 mm central pin.
        waypoints = [
            ("above_a", (TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], CLEAR_Z_M)),
            ("pre_a", (TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PRE_PIN_Z_M)),
            ("pick_a", (TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PICK_Z_M)),
            ("above_b", (TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], CLEAR_Z_M)),
            ("pre_b", (TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], PRE_PIN_Z_M)),
            ("place_b", (TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], PICK_Z_M)),
        ]
        pose_ids: dict[str, str] = {}
        for name, xyz in waypoints:
            # Always travel via safe height between trays
            if name == "above_b":
                client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PRE_PIN_Z_M), speed=0.14)
                client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], CLEAR_Z_M), speed=0.15)
            client.move_to(xyz, speed=0.14)
            time.sleep(0.25)
            ack = client.command("/api/v1/poses/save", {"name": name})
            pose_ids[name] = ack["pose"]["id"]
        # Return to above_b then above_a cleanly before running sequence
        client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], PRE_PIN_Z_M), speed=0.14)
        client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], CLEAR_Z_M), speed=0.15)
        client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], CLEAR_Z_M), speed=0.15)

        # 3) Save deterministic Tray A -> Tray B transfer sequence with Step::ToolIo
        seq_ab_ack = client.command(
            "/api/v1/sequences/save",
            {
                "name": "sensecap_a_to_b",
                "steps": [
                    {"type": "pose", "pose_id": pose_ids["above_a"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["pre_a"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["pick_a"], "gripper": "keep", "speed_scale": 0.6},
                    {"type": "tool_io", "action": "engage", "zone": "all"},
                    {"type": "wait", "s": 0.25},
                    {"type": "pose", "pose_id": pose_ids["pre_a"], "gripper": "keep", "speed_scale": 0.6},
                    {"type": "pose", "pose_id": pose_ids["above_a"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["above_b"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["pre_b"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["place_b"], "gripper": "keep", "speed_scale": 0.5},
                    {"type": "tool_io", "action": "release", "zone": "all", "vent_ms": 800},
                    {"type": "pose", "pose_id": pose_ids["pre_b"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["above_b"], "gripper": "keep"},
                ],
            },
        )
        seq_ab_id = seq_ab_ack["sequence"]["id"]

        # Save full round-trip Tray B -> Tray A return sequence
        seq_ba_ack = client.command(
            "/api/v1/sequences/save",
            {
                "name": "sensecap_b_to_a",
                "steps": [
                    {"type": "pose", "pose_id": pose_ids["above_b"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["pre_b"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["place_b"], "gripper": "keep", "speed_scale": 0.6},
                    {"type": "tool_io", "action": "engage", "zone": "all"},
                    {"type": "wait", "s": 0.25},
                    {"type": "pose", "pose_id": pose_ids["pre_b"], "gripper": "keep", "speed_scale": 0.6},
                    {"type": "pose", "pose_id": pose_ids["above_b"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["above_a"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["pre_a"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["pick_a"], "gripper": "keep", "speed_scale": 0.5},
                    {"type": "tool_io", "action": "release", "zone": "all", "vent_ms": 800},
                    {"type": "pose", "pose_id": pose_ids["pre_a"], "gripper": "keep"},
                    {"type": "pose", "pose_id": pose_ids["above_a"], "gripper": "keep"},
                ],
            },
        )
        seq_ba_id = seq_ba_ack["sequence"]["id"]

        # 4) Execute Tray A -> Tray B via armd sequences engine while polling /sim/state for stage tracking
        run_ab = client.command("/api/v1/action/run_sequence", {"id": seq_ab_id, "repeat": 1})
        saw_engaged_midair = False
        deadline = time.time() + 90.0
        res_ab = None
        while time.time() < deadline:
            obs = client.observation()
            st_mid = _http_get(f"{sim_base}/sim/state")
            if obs.get("tool_io", {}).get("vacuum_engaged") and st_mid["objects"]["sensecap_pcb"]["pos"][2] > 0.045:
                saw_engaged_midair = True
            for rec in (obs.get("action"), obs.get("previous_action")):
                if rec and rec["id"] == run_ab["action_id"] and rec["state"] != "running":
                    res_ab = rec
                    break
            if res_ab is not None:
                break
            time.sleep(0.15)
        assert res_ab is not None and res_ab["state"] == "done", f"A->B sequence failed: {res_ab}"
        assert saw_engaged_midair, "expected live SimIoAdapter vacuum_engaged=True while PCB lifted > 45 mm"

        # Verify PCB physically seated cleanly over Tray B's central locating pin & stage passed!
        time.sleep(0.3)
        sim_state = _http_get(f"{sim_base}/sim/state")
        pcb_b = sim_state["objects"]["sensecap_pcb"]["pos"]
        print(f"After A->B: pcb_pos={pcb_b} task={sim_state['task']} tool_io={client.observation()['tool_io']['vacuum_engaged']}")
        assert abs(pcb_b[0] - TRAY_B_XY[0]) < 0.008, f"PCB X off Tray B center: {pcb_b}"
        assert abs(pcb_b[1] - TRAY_B_XY[1]) < 0.008, f"PCB Y off Tray B center: {pcb_b}"
        assert pcb_b[2] < 0.007, f"PCB did not seat flush on Tray B floor: {pcb_b}"
        assert sim_state["task"]["completed"] is True, f"Task stages not completed: {sim_state['task']}"
        assert client.observation()["tool_io"]["vacuum_engaged"] is False

        # 5) Execute return leg Tray B -> Tray A to verify full round-trip repeatability
        run_ba = client.command("/api/v1/action/run_sequence", {"id": seq_ba_id, "repeat": 1})
        res_ba = client.wait_action(run_ba["action_id"], timeout=90.0)
        assert res_ba["state"] == "done", f"B->A return sequence failed: {res_ba}"

        time.sleep(0.3)
        sim_state_ret = _http_get(f"{sim_base}/sim/state")
        pcb_a = sim_state_ret["objects"]["sensecap_pcb"]["pos"]
        print(f"After B->A return: pcb_pos={pcb_a}")
        assert abs(pcb_a[0] - TRAY_A_XY[0]) < 0.008, f"PCB X off Tray A center after return: {pcb_a}"
        assert abs(pcb_a[1] - TRAY_A_XY[1]) < 0.008, f"PCB Y off Tray A center after return: {pcb_a}"
        assert pcb_a[2] < 0.007, f"PCB did not seat flush on Tray A floor after return: {pcb_a}"
    finally:
        if client is not None:
            try:
                client.close()
            except Exception:
                pass
        for proc in (armd, sim):
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
        sim_log.close()
        armd_log.close()
