#!/usr/bin/env python3
"""Launch or capture a storyboard of the SenseCAP ONE dual-cup suction cell in MuJoCo + armd.

Usage (from sim/mujoco):
  # Capture a 6-panel physics-backed storyboard image (and verify Tray A -> B -> A):
  uv run python scripts/sensecap_sim_demo.py --storyboard /tmp/sensecap_storyboard.png

  # Run live interactive simulation + armd cockpit (pre-loaded with poses & sequences):
  uv run python scripts/sensecap_sim_demo.py --serve --armd-port 8765
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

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
SAFE_DX_M = 0.017
PICK_Z_M = 0.0065
PRE_PIN_Z_M = 0.028
CLEAR_Z_M = 0.075


def _free_port(kind: int = socket.SOCK_STREAM) -> int:
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _http_get(url: str, timeout: float = 5.0) -> dict:
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def _render_snapshot(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_motor: list[float],
    pcb_pos: list[float],
    pcb_quat: list[float],
    pass_led_green: bool,
    label: str,
) -> Image.Image:
    idx = Indexer(model, tool_pack=load_tool_pack("electronic_sucker_dual"))
    idx.set_motor_positions(data, np.asarray(q_motor[: idx.dof], dtype=float))
    pcb_bid = model.body("sensecap_pcb").id
    qadr = model.jnt_qposadr[model.body_jntadr[pcb_bid]]
    data.qpos[qadr : qadr + 3] = pcb_pos
    data.qpos[qadr + 3 : qadr + 7] = pcb_quat
    led_gid = model.geom("tray_b_pass_led").id
    model.geom_rgba[led_gid] = (
        np.array([0.15, 0.90, 0.35, 1.0], dtype=np.float32)
        if pass_led_green
        else np.array([0.35, 0.38, 0.40, 1.0], dtype=np.float32)
    )
    mujoco.mj_forward(model, data)

    r = mujoco.Renderer(model, 420, 560)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.25, 0.0, 0.05]
    cam.distance = 0.48
    cam.azimuth = 142
    cam.elevation = -32
    r.update_scene(data, camera=cam)
    img = Image.fromarray(r.render())
    r.close()

    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, 560, 34], fill=(18, 22, 28))
    draw.text((12, 9), label, fill=(240, 244, 248))
    return img


def _make_grid(panels: list[Image.Image], out_path: Path) -> None:
    cols, rows = 3, 2
    pw, ph = panels[0].size
    pad = 8
    canvas = Image.new("RGB", (cols * pw + (cols + 1) * pad, rows * ph + (rows + 1) * pad), (12, 14, 18))
    for i, im in enumerate(panels[: cols * rows]):
        c, r = i % cols, i // cols
        canvas.paste(im, (pad + c * (pw + pad), pad + r * (ph + pad)))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path)


def run_demo(storyboard_path: Path | None, serve: bool, armd_port: int, armd_host: str) -> None:
    sim_root = str(Path(__file__).resolve().parents[1])
    if sim_root not in sys.path:
        sys.path.insert(0, sim_root)
    from tests.test_sensecap_suction_e2e import _ArmdWsClient, _armd_binary

    armd_bin = _armd_binary()
    udp_port = _free_port(socket.SOCK_DGRAM)
    video_port = _free_port()
    perc_port = _free_port()
    tmp_dir = Path(tempfile.mkdtemp(prefix="sensecap_sim_"))

    sim_log = open(tmp_dir / "sim.log", "w")
    armd_log = open(tmp_dir / "armd.log", "w")
    sim_cmd = [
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
        "--scene-stream",
        "--fps",
        "15",
        "--camera-size",
        "640x360",
        "--video-port",
        str(video_port),
        "--perception-port",
        str(perc_port),
    ]
    sim = subprocess.Popen(sim_cmd, stdout=sim_log, stderr=subprocess.STDOUT)
    armd = None
    client = None
    try:
        sim_base = f"http://127.0.0.1:{perc_port}"
        for _ in range(120):
            if sim.poll() is not None:
                raise RuntimeError((tmp_dir / "sim.log").read_text())
            try:
                if "io" in _http_get(f"{sim_base}/sim/io", timeout=1.0):
                    break
            except Exception:
                time.sleep(0.2)
        else:
            raise TimeoutError("rebot-sim /sim/io timeout")

        env = dict(
            os.environ,
            ARMD_BIND_HOST=armd_host,
            ARMD_POSES=str(tmp_dir / "poses.json"),
            ARMD_SEQUENCES=str(tmp_dir / "sequences.json"),
            ARMD_KEEPOUT=str(tmp_dir / "keepout.json"),
            ARMD_GRASP_SETUP=str(tmp_dir / "grasp.json"),
            ARMD_TOOL_COMMISSIONING=str(tmp_dir / "commissioning.json"),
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

        for _ in range(120):
            if armd.poll() is not None:
                raise RuntimeError((tmp_dir / "armd.log").read_text())
            try:
                obs = _http_get(f"http://127.0.0.1:{armd_port}/api/v1/observation", timeout=1.0)
                if obs.get("tool_io", {}).get("link") == "ready":
                    break
            except Exception:
                time.sleep(0.15)
        else:
            raise TimeoutError("armd SimIoAdapter not ready")

        client = _ArmdWsClient(armd_port)
        active = client.schema()["active_tool"]
        if active.get("commissioning_required"):
            client.command(
                "/api/v1/tool/commissioning/confirm",
                {
                    "confirm": True,
                    "tool_id": active["id"],
                    "tool_config_digest": active["config_digest"],
                },
            )
        client.command("/api/v1/torque", {"enable": True})
        home_res = client.wait_action(client.command("/api/v1/motion/home", {})["action_id"])
        assert home_res["state"] == "done", f"home failed: {home_res}"

        # Teach the 6 clean vertical poses via armd IK (pre_a / pre_b clear the 20 mm pin tip)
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
            if name == "above_b":
                client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PRE_PIN_Z_M), speed=0.14)
                client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], CLEAR_Z_M), speed=0.15)
            client.move_to(xyz, speed=0.14)
            time.sleep(0.25)
            ack = client.command("/api/v1/poses/save", {"name": name})
            pose_ids[name] = ack["pose"]["id"]
        client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], PRE_PIN_Z_M), speed=0.14)
        client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], CLEAR_Z_M), speed=0.15)
        client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], CLEAR_Z_M), speed=0.15)

        # Save deterministic round-trip sequence into armd
        client.command(
            "/api/v1/sequences/save",
            {
                "name": "SenseCAP A to B Round-Trip",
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

        if storyboard_path is not None:
            sp = load_scene_pack("sensecap_one_pcb")
            tp = load_tool_pack("electronic_sucker_dual")
            rmodel = load_model(robot="b601dm", scene_pack=sp, tool_pack=tp)
            rdata = mujoco.MjData(rmodel)
            PackScene(rmodel, sp, tp).reset(rdata)
            panels: list[Image.Image] = []

            def snap(title: str):
                obs = client.observation()
                st = _http_get(f"{sim_base}/sim/state")
                pcb = st["objects"]["sensecap_pcb"]
                tio = obs["tool_io"]
                done = bool(st.get("task", {}).get("completed", False))
                sub = f"{title} | vac={int(tio['vacuum'])} seal={int(bool(tio['vacuum_engaged']))} z={pcb['pos'][2]*1000:.1f}mm"
                panels.append(_render_snapshot(rmodel, rdata, obs["positions"], pcb["pos"], pcb["quat"], done, sub))

            client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], CLEAR_Z_M), speed=0.14)
            snap("1. Hover Tray A (10:00<->2:00)")
            client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PRE_PIN_Z_M), speed=0.12)
            client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PICK_Z_M), speed=0.07)
            client.command("/api/v1/tool/io", {"action": "engage", "zone": "all"})
            time.sleep(0.30)
            snap("2. Land & Dual-Cup Seal (40mm/Ø14mm)")
            client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], PRE_PIN_Z_M), speed=0.07)
            client.move_to((TRAY_A_XY[0] + SAFE_DX_M, TRAY_A_XY[1], CLEAR_Z_M), speed=0.12)
            snap("3. Vertical Pin Extract (clear Ø11mm pin)")
            client.move_to((TRAY_A_XY[0] + SAFE_DX_M, 0.0, CLEAR_Z_M), speed=0.12)
            snap("4. Transit Tray A -> Tray B")
            client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], CLEAR_Z_M), speed=0.12)
            client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], PRE_PIN_Z_M), speed=0.10)
            client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], PICK_Z_M), speed=0.06)
            snap("5. Vertical Insert over Tray B Pin")
            client.command("/api/v1/tool/io", {"action": "release", "zone": "all", "vent_ms": 800})
            time.sleep(0.85)
            client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], PRE_PIN_Z_M), speed=0.10)
            client.move_to((TRAY_B_XY[0] + SAFE_DX_M, TRAY_B_XY[1], CLEAR_Z_M), speed=0.12)
            snap("6. Vent 800ms & Seated in Tray B")
            _make_grid(panels, storyboard_path)
            print(f"STORYBOARD_SAVED={storyboard_path}")

        if serve:
            client.close()
            client = None
            print(
                json.dumps(
                    {
                        "cockpit_url": f"http://{armd_host}:{armd_port}/",
                        "sim_http_url": sim_base,
                        "sim_udp_port": udp_port,
                        "video_ws_url": f"ws://127.0.0.1:{video_port}/",
                        "scene_ws_url": f"ws://127.0.0.1:{video_port}/scene",
                    }
                ),
                flush=True,
            )
            stop = False

            def _handle(_sig, _frame):
                nonlocal stop
                stop = True

            signal.signal(signal.SIGINT, _handle)
            signal.signal(signal.SIGTERM, _handle)
            while not stop and sim.poll() is None and armd.poll() is None:
                time.sleep(0.5)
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


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--storyboard", type=Path, default=None)
    ap.add_argument("--serve", action="store_true")
    ap.add_argument("--armd-port", type=int, default=None)
    ap.add_argument("--armd-host", default="127.0.0.1")
    args = ap.parse_args()
    armd_port = args.armd_port if args.armd_port is not None else (8765 if args.serve else _free_port())
    run_demo(args.storyboard, args.serve, armd_port, args.armd_host)


if __name__ == "__main__":
    main()
