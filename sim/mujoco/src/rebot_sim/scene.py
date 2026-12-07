"""Graspable scene objects: kinds, placement by seed, and the success query.

Each object is a free body with one geom, both named after the object (`cube`, `cup`,
`cube_2`, ...); its detection label is the kind. Without a seed the objects take the fixed
default layout (the first one at (0.30, 0) m, where the scene XML had its cube); with a seed
the poses are drawn from `numpy.random.default_rng(seed)`, so a seed always gives the same
layout.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

# kind: geom type, size (MuJoCo half-sizes, m), mass (kg), rgba
KINDS = {
    "cube": (mujoco.mjtGeom.mjGEOM_BOX, (0.02, 0.02, 0.02), 0.03, (0.92, 0.18, 0.12, 1)),
    "cup": (mujoco.mjtGeom.mjGEOM_CYLINDER, (0.025, 0.035, 0.0), 0.05, (0.15, 0.40, 0.85, 1)),
    "block": (mujoco.mjtGeom.mjGEOM_BOX, (0.03, 0.015, 0.02), 0.04, (0.20, 0.70, 0.25, 1)),
    "slab": (mujoco.mjtGeom.mjGEOM_BOX, (0.05, 0.05, 0.01), 0.05, (0.80, 0.60, 0.20, 1)),
    # Realistic grasp-benchmark shapes:
    # - bottle: upright Ø65 x 200 mm cylinder
    # - upright_cup: upright Ø80 x 95 mm cylinder (emits detection label "cup"; keeps legacy "cup" intact)
    # - box: upright 50 x 50 x 120 mm box
    # - banana: lying curved banana (5-capsule arc, radius 120 mm, +-35 deg, cross-section Ø34 mm)
    "bottle": (mujoco.mjtGeom.mjGEOM_CYLINDER, (0.0325, 0.100, 0.0), 0.08, (0.15, 0.65, 0.72, 1)),
    "upright_cup": (mujoco.mjtGeom.mjGEOM_CYLINDER, (0.040, 0.0475, 0.0), 0.08, (0.20, 0.45, 0.85, 1)),
    "box": (mujoco.mjtGeom.mjGEOM_BOX, (0.025, 0.025, 0.060), 0.08, (0.76, 0.56, 0.34, 1)),
    "banana": (mujoco.mjtGeom.mjGEOM_CAPSULE, (0.017, 0.070, 0.0), 0.08, (0.95, 0.82, 0.15, 1)),
}
# Detection class label overrides (defaults to kind).
KIND_LABELS = {
    "upright_cup": "cup",
}
# Curved lying banana geometry (matches grasp_select curved-banana tests & real toy banana):
# arc radius 0.12 m, +-35 deg, 5 segments, radius 0.017 m -> ~172 mm tip-to-tip, Ø34 mm cross-section.
BANANA_ARC_RADIUS_M = 0.12
BANANA_HALF_ANGLE_RAD = math.radians(35.0)
BANANA_RADIUS_M = 0.017
BANANA_SEGMENTS = 5
MAX_OBJECTS = 3
DEFAULT_XY = [(0.30, 0.0), (0.24, 0.12), (0.24, -0.12)]
# seeded placement region (base frame, m): in front of the arm, inside the reach at the
# approach height with the tool pointing down
X_RANGE, Y_RANGE = (0.22, 0.36), (-0.14, 0.14)
MIN_SEPARATION_M = 0.09
LIFTED_M = 0.02  # an object counts as lifted this far above its resting height
JAW_GEOMS = ("left_front", "left_mid", "left_rear", "right_front", "right_mid", "right_rear")


def _banana_segment_endpoints() -> list[tuple[list[float], list[float]]]:
    """Local-frame endpoints of the curved lying banana capsule segments, centred at (0, 0, 0)."""
    angles = np.linspace(-BANANA_HALF_ANGLE_RAD, BANANA_HALF_ANGLE_RAD, BANANA_SEGMENTS + 1)
    # Place arc in XY plane with its centre of mass near local origin (0, 0, 0).
    pts = np.column_stack([
        BANANA_ARC_RADIUS_M * np.sin(angles),
        BANANA_ARC_RADIUS_M * (np.cos(angles) - 1.0),
    ])
    pts[:, 1] -= float(pts[:, 1].mean())
    return [
        ([float(pts[i, 0]), float(pts[i, 1]), 0.0], [float(pts[i + 1, 0]), float(pts[i + 1, 1]), 0.0])
        for i in range(BANANA_SEGMENTS)
    ]


@dataclass(frozen=True)
class SceneObject:
    name: str
    kind: str

    @property
    def label(self) -> str:
        """Detection class label reported by the simulated detector."""
        return KIND_LABELS.get(self.kind, self.kind)

    @property
    def height_m(self) -> float:
        """Height of the object standing on the table (ground truth for depth / probe checks)."""
        return 2 * self.rest_z

    @property
    def rest_z(self) -> float:
        """Centre height when the object stands on the table (z = 0)."""
        if self.kind == "banana":
            return BANANA_RADIUS_M
        gtype, size, _, _ = KINDS[self.kind]
        return size[1] if gtype == mujoco.mjtGeom.mjGEOM_CYLINDER else size[2]


def parse_objects(text: str) -> list[SceneObject]:
    """`cube,cup` -> objects named cube, cup; repeated kinds get `_2`, `_3`."""
    kinds = [k.strip() for k in text.split(",") if k.strip()]
    if not 1 <= len(kinds) <= MAX_OBJECTS:
        raise ValueError(f"1..{MAX_OBJECTS} objects")
    out, seen = [], {}
    for k in kinds:
        if k not in KINDS:
            raise ValueError(f"unknown object {k!r} (kinds: {', '.join(KINDS)})")
        seen[k] = seen.get(k, 0) + 1
        out.append(SceneObject(k if seen[k] == 1 else f"{k}_{seen[k]}", k))
    return out


def _configure_object_geom(geom) -> None:
    geom.contype = geom.conaffinity = 1
    geom.condim = 6
    geom.friction = [1.2, 0.04, 0.01]
    geom.solref = [0.002, 1]
    geom.solimp = [0.98, 0.995, 0.0005, 0.5, 2]


def add_objects(spec: mujoco.MjSpec, objects: list[SceneObject]) -> None:
    """Replace the scene XML's cube with `objects` (contact parameters as the XML cube)."""
    spec.delete(spec.body("cube"))
    mat = spec.material("cube_mat")
    for i, obj in enumerate(objects):
        gtype, size, mass, rgba = KINDS[obj.kind]
        x, y = DEFAULT_XY[i]
        body = spec.worldbody.add_body(name=obj.name, pos=[x, y, obj.rest_z])
        body.add_freejoint(name=obj.name)
        if obj.kind == "banana":
            segs = _banana_segment_endpoints()
            seg_mass = mass / len(segs)
            for idx, (p0, p1) in enumerate(segs):
                gname = obj.name if idx == 0 else f"{obj.name}_seg{idx}"
                geom = body.add_geom(
                    name=gname,
                    type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                    fromto=p0 + p1,
                    size=[BANANA_RADIUS_M, 0.0, 0.0],
                    mass=seg_mass,
                    rgba=list(rgba),
                )
                _configure_object_geom(geom)
        else:
            geom = body.add_geom(name=obj.name, type=gtype, size=list(size), mass=mass, rgba=list(rgba))
            _configure_object_geom(geom)
            if obj.kind == "cube" and mat is not None:
                geom.material = "cube_mat"


def sample_poses(objects: list[SceneObject], seed: int | None) -> list[tuple[float, float, float]]:
    """(x, y, yaw) per object: the default layout without a seed, else seeded and separated."""
    if seed is None:
        return [(x, y, 0.0) for x, y in DEFAULT_XY[: len(objects)]]
    rng = np.random.default_rng(seed)
    poses: list[tuple[float, float, float]] = []
    for obj in objects:
        for _attempt in range(1000):
            x, y = rng.uniform(*X_RANGE), rng.uniform(*Y_RANGE)
            if all(math.hypot(x - px, y - py) >= MIN_SEPARATION_M for px, py, _ in poses):
                break
        yaw_bound = math.pi if obj.kind == "banana" else math.pi / 2
        poses.append((float(x), float(y), float(rng.uniform(-yaw_bound, yaw_bound))))
    return poses


def validate_poses(objects: list[SceneObject], poses) -> list[tuple[float, float, float]]:
    """Validate explicit `(x, y, yaw)` poses (one per object)."""
    if not isinstance(poses, (list, tuple)) or len(poses) != len(objects):
        raise ValueError(f"poses must have {len(objects)} [x, y, yaw] entries")
    out: list[tuple[float, float, float]] = []
    for item in poses:
        if not isinstance(item, (list, tuple)) or len(item) != 3:
            raise ValueError("each pose must be [x, y, yaw]")
        vals: list[float] = []
        for v in item:
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                raise ValueError("pose values must be finite numbers")
            vals.append(float(v))
        out.append((vals[0], vals[1], vals[2]))
    return out


class Scene:
    """Object poses in a model/data pair: reset by seed, report state."""

    def __init__(self, model: mujoco.MjModel, objects: list[SceneObject]):
        self.model, self.objects = model, objects
        self.qpos = [model.jnt_qposadr[model.joint(o.name).id] for o in objects]
        self.qvel = [model.jnt_dofadr[model.joint(o.name).id] for o in objects]
        self.body_ids = [model.body(o.name).id for o in objects]
        self.body_geom_ids = {
            bid: list(range(int(model.body_geomadr[bid]), int(model.body_geomadr[bid] + model.body_geomnum[bid])))
            for bid in self.body_ids
        }
        self.geom_ids = [self.body_geom_ids[bid][0] for bid in self.body_ids]
        so101_jaws = ("wrist_roll_follower_so101_v1", "moving_jaw_so101_v1")
        self.jaw_ids = {}
        for g in JAW_GEOMS:
            try:
                self.jaw_ids[model.geom(g).id] = g
            except (ValueError, KeyError):
                pass
        for g in so101_jaws:
            try:
                self.jaw_ids[model.geom(g).id] = g
            except (ValueError, KeyError):
                pass
        self.table_id = model.geom("table").id
        self.seed: int | None = None

    def reset(self, data: mujoco.MjData, seed: int | None, poses=None) -> None:
        """Place the objects for `seed` (or explicit `poses`) at rest; the arm is not touched."""
        resolved = validate_poses(self.objects, poses) if poses is not None else sample_poses(self.objects, seed)
        self.seed = seed
        for obj, qa, va, (x, y, yaw) in zip(self.objects, self.qpos, self.qvel, resolved):
            data.qpos[qa:qa + 7] = [x, y, obj.rest_z, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
            data.qvel[va:va + 6] = 0.0
        mujoco.mj_forward(self.model, data)

    def state(self, data: mujoco.MjData) -> list[dict]:
        out = []
        for obj, bid, qa in zip(self.objects, self.body_ids, self.qpos):
            gids = set(self.body_geom_ids[bid])
            jaws, on_table = set(), False
            for c in data.contact[: data.ncon]:
                g1, g2 = int(c.geom1), int(c.geom2)
                if g1 in gids and g2 not in gids:
                    other = g2
                elif g2 in gids and g1 not in gids:
                    other = g1
                else:
                    continue
                if other in self.jaw_ids:
                    name = self.jaw_ids[other]
                    if name in ("wrist_roll_follower_so101_v1", "moving_jaw_so101_v1"):
                        jaws.add("fixed" if "wrist_roll" in name else "moving")
                    else:
                        jaws.add("left" if name.startswith("left") else "right")
                elif other == self.table_id:
                    on_table = True
            z = float(data.qpos[qa + 2])
            lifted = z - obj.rest_z
            out.append({
                "name": obj.name, "label": obj.label,
                "pos": [round(float(v), 5) for v in data.qpos[qa:qa + 3]],
                "quat": [round(float(v), 5) for v in data.qpos[qa + 3:qa + 7]],
                "lifted_m": round(lifted, 5), "height_m": round(obj.height_m, 5), "contacts": {"jaws": sorted(jaws), "table": on_table},
                "grasped": len(jaws) == 2 and lifted > LIFTED_M,
            })
        return out
