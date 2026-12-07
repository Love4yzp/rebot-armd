"""Unit and physics tests for the realistic grasp-rate benchmark shapes in rebot_sim.scene."""
from __future__ import annotations

import math
import os
from pathlib import Path

# Import rebot_sim before mujoco so MUJOCO_GL is initialized for headless offscreen rendering.
from rebot_sim.camera import (
    DETECTION_SIZE,
    CameraMount,
    _is_simple_polygon,
    _mask_hull,
    detections,
    render_segmentation,
)
from rebot_sim.model import load_model
from rebot_sim.scene import KINDS, Scene, parse_objects, sample_poses

import mujoco
import numpy as np
import pytest

MESA_EGL = Path("/usr/share/glvnd/egl_vendor.d/50_mesa.json")


def _poly_area(pts: list[list[float]]) -> float:
    n = len(pts)
    return abs(sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))) * 0.5


def test_benchmark_shape_dimensions_and_labels():
    # Legacy cup stays Ø50x70 mm so existing tests are unaffected.
    legacy_cup = parse_objects("cup")[0]
    assert legacy_cup.label == "cup"
    assert legacy_cup.height_m == pytest.approx(0.070, abs=1e-6)

    # New realistic shapes: bottle Ø65x200, upright_cup Ø80x95, box 50x50x120, banana Ø34 lying.
    bottle = parse_objects("bottle")[0]
    assert bottle.label == "bottle"
    assert bottle.height_m == pytest.approx(0.200, abs=1e-6)
    assert KINDS["bottle"][1][:2] == pytest.approx((0.0325, 0.100))

    ucup = parse_objects("upright_cup")[0]
    assert ucup.label == "cup"
    assert ucup.height_m == pytest.approx(0.095, abs=1e-6)
    assert KINDS["upright_cup"][1][:2] == pytest.approx((0.040, 0.0475))

    box = parse_objects("box")[0]
    assert box.label == "box"
    assert box.height_m == pytest.approx(0.120, abs=1e-6)
    assert KINDS["box"][1] == pytest.approx((0.025, 0.025, 0.060))

    banana = parse_objects("banana")[0]
    assert banana.label == "banana"
    assert banana.height_m == pytest.approx(0.034, abs=1e-6)


def test_paired_seed_xy_identical_across_shapes_and_banana_full_yaw():
    for seed in range(5):
        b_pose = sample_poses(parse_objects("bottle"), seed)[0]
        c_pose = sample_poses(parse_objects("upright_cup"), seed)[0]
        x_pose = sample_poses(parse_objects("box"), seed)[0]
        n_pose = sample_poses(parse_objects("banana"), seed)[0]
        # Same seed places every single-object shape at the exact same (x, y)
        assert b_pose[:2] == c_pose[:2] == x_pose[:2] == n_pose[:2]
        assert 0.22 <= b_pose[0] <= 0.36
        assert -0.14 <= b_pose[1] <= 0.14
        assert -math.pi <= n_pose[2] <= math.pi
    yaws = [sample_poses(parse_objects("banana"), s)[0][2] for s in range(50)]
    assert any(abs(y) > math.pi / 2 for y in yaws)


@pytest.mark.parametrize("kind", ["bottle", "upright_cup", "box", "banana"])
def test_benchmark_shapes_settle_stably_on_table(kind: str):
    objs = parse_objects(kind)
    model = load_model(devarm_dir="", objects=objs)
    data = mujoco.MjData(model)
    scene = Scene(model, objs)
    scene.reset(data, seed=7)
    p0 = scene.state(data)[0]["pos"]

    # Step 1.0 s of physics (500 x 2 ms); object must remain resting on table without tipping/drifting.
    for _ in range(500):
        mujoco.mj_step(model, data)

    st = scene.state(data)[0]
    assert st["label"] == objs[0].label
    assert st["contacts"]["table"] is True
    assert not st["grasped"]
    assert abs(st["lifted_m"]) < 0.003
    assert math.hypot(st["pos"][0] - p0[0], st["pos"][1] - p0[1]) < 0.003

    # Verify upright orientation preserved (body local +z stays within 2 deg of world +z).
    z_world = np.zeros(3)
    mujoco.mju_rotVecQuat(z_world, [0.0, 0.0, 1.0], st["quat"])
    assert float(z_world[2]) > math.cos(math.radians(2.0)), st


@pytest.mark.parametrize("kind", ["bottle", "upright_cup", "box", "banana"])
def test_benchmark_shapes_render_detection_and_contour(kind: str):
    if MESA_EGL.is_file() and "__EGL_VENDOR_LIBRARY_FILENAMES" not in os.environ:
        os.environ["__EGL_VENDOR_LIBRARY_FILENAMES"] = str(MESA_EGL)
    objs = parse_objects(kind)
    mount = CameraMount(rot_deg=0.0, tilt_deg=-38.0)
    model = load_model(devarm_dir="", objects=objs, camera=mount)
    data = mujoco.MjData(model)
    scene = Scene(model, objs)
    scene.reset(data, seed=None)
    # Position arm looking down/oblique at the table (scene camera always sees the object cleanly).
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, height=DETECTION_SIZE[1], width=DETECTION_SIZE[0])
    try:
        renderer.update_scene(data, camera="scene")
        gids = render_segmentation(renderer)
    finally:
        renderer.close()

    dets = detections(gids, scene)
    assert len(dets) == 1, dets
    d = dets[0]
    assert d["class_name"] == objs[0].label
    assert "contour" in d
    contour = d["contour"]
    assert 3 <= len(contour) <= 128
    assert _is_simple_polygon([(p[0], p[1]) for p in contour])
    assert _poly_area(contour) > 1e-5

    if kind == "banana":
        # Non-convex outer contour must preserve concavity (strictly smaller area than convex hull).
        bid = scene.body_ids[0]
        ys, xs = np.nonzero(np.isin(gids, scene.body_geom_ids[bid]))
        hull = _mask_hull(xs, ys, DETECTION_SIZE[0], DETECTION_SIZE[1])
        assert _poly_area(contour) < _poly_area(hull) * 0.96


def test_scene_reset_explicit_poses_and_validation():
    objs = parse_objects("bottle")
    model = load_model(devarm_dir="", objects=objs)
    data = mujoco.MjData(model)
    scene = Scene(model, objs)
    scene.reset(data, seed=42, poses=[(0.275, -0.045, 0.35)])
    st = scene.state(data)[0]
    assert st["pos"][0] == pytest.approx(0.275, abs=1e-4)
    assert st["pos"][1] == pytest.approx(-0.045, abs=1e-4)
    assert st["pos"][2] == pytest.approx(objs[0].rest_z, abs=1e-4)
    assert scene.seed == 42

    with pytest.raises(ValueError):
        scene.reset(data, seed=0, poses=[])
    with pytest.raises(ValueError):
        scene.reset(data, seed=0, poses=[(0.25, 0.0, float("nan"))])
    with pytest.raises(ValueError):
        scene.reset(data, seed=0, poses=[(True, 0.0, 0.0)])
