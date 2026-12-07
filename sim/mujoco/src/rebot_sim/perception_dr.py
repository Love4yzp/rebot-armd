"""Domain randomization configuration and MuJoCo scene randomizer for rebot-sim perception."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

_SIM_DR_SALT = 0x5245424F545F4452  # "REBOT_DR"


def _is_bool(val: Any) -> bool:
    return isinstance(val, (bool, np.bool_))


def _is_real_scalar(val: Any) -> bool:
    return isinstance(val, (int, float, np.integer, np.floating)) and not _is_bool(val)


def _validate_dr_range(name: str, val: Any, *, min_val: float = 0.0, max_val: float | None = None) -> tuple[float, float]:
    if isinstance(val, (str, bytes, bytearray)) or not isinstance(val, (Sequence, np.ndarray)):
        raise ValueError(f"{name} must be a 2-element sequence of numbers")
    if len(val) != 2 or not _is_real_scalar(val[0]) or not _is_real_scalar(val[1]):
        raise ValueError(f"{name} must contain 2 finite real numbers")
    lo, hi = float(val[0]), float(val[1])
    if not (math.isfinite(lo) and math.isfinite(hi)):
        raise ValueError(f"{name} bounds must be finite")
    if lo < min_val or lo > hi or (max_val is not None and hi > max_val):
        raise ValueError(f"{name} bounds out of range: ({lo}, {hi})")
    return (lo, hi)


def _validate_dr_float(name: str, val: Any, *, min_val: float = 0.0, max_val: float | None = None) -> float:
    if not _is_real_scalar(val):
        raise ValueError(f"{name} must be a finite real number, got {type(val).__name__}")
    f = float(val)
    if not math.isfinite(f) or f < min_val or (max_val is not None and f > max_val):
        raise ValueError(f"{name} out of range: {f}")
    return f


_DR_RANGE_SPECS: tuple[tuple[str, float, float], ...] = (
    ("light_diffuse_range", 0.0, 10.0),
    ("light_specular_range", 0.0, 10.0),
    ("light_ambient_range", 0.0, 10.0),
)
_DR_FLOAT_SPECS: tuple[tuple[str, float, float], ...] = (
    ("light_ambient_delta", 0.0, 1.0),
    ("light_pos_jitter_m", 0.0, 5.0),
    ("camera_jitter_m", 0.0, 1.0),
    ("camera_jitter_deg", 0.0, 180.0),
    ("latency_ms", 0.0, 5000.0),
)


@dataclass(frozen=True)
class DomainRandomizationConfig:
    """Deterministic, seed-driven Domain Randomization config for rebot-sim (disabled by default)."""

    enabled: bool = False
    lighting: bool = False
    light_diffuse_range: tuple[float, float] = (0.6, 1.4)
    light_specular_range: tuple[float, float] = (0.5, 1.5)
    light_ambient_range: tuple[float, float] = (0.5, 1.5)
    light_ambient_delta: float = 0.12
    light_pos_jitter_m: float = 0.15
    camera_jitter_m: float = 0.0
    camera_jitter_deg: float = 0.0
    latency_ms: float = 0.0
    latency_ms_range: tuple[float, float] | None = None

    def __post_init__(self) -> None:
        for fname in ("enabled", "lighting"):
            val = getattr(self, fname)
            if not isinstance(val, bool):
                raise ValueError(f"{fname} must be a bool, got {type(val).__name__}")
        for fname, min_val, max_val in _DR_RANGE_SPECS:
            object.__setattr__(
                self, fname, _validate_dr_range(fname, getattr(self, fname), min_val=min_val, max_val=max_val)
            )
        for fname, min_val, max_val in _DR_FLOAT_SPECS:
            object.__setattr__(
                self, fname, _validate_dr_float(fname, getattr(self, fname), min_val=min_val, max_val=max_val)
            )
        if self.latency_ms_range is not None:
            object.__setattr__(
                self, "latency_ms_range",
                _validate_dr_range("latency_ms_range", self.latency_ms_range, min_val=0.0, max_val=5000.0),
            )

    def to_dict(self) -> dict[str, Any]:
        return {
            "enabled": self.enabled,
            "lighting": self.lighting,
            "light_diffuse_range": list(self.light_diffuse_range),
            "light_specular_range": list(self.light_specular_range),
            "light_ambient_range": list(self.light_ambient_range),
            "light_ambient_delta": self.light_ambient_delta,
            "light_pos_jitter_m": self.light_pos_jitter_m,
            "camera_jitter_m": self.camera_jitter_m,
            "camera_jitter_deg": self.camera_jitter_deg,
            "latency_ms": self.latency_ms,
            "latency_ms_range": list(self.latency_ms_range) if self.latency_ms_range is not None else None,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any] | None) -> "DomainRandomizationConfig":
        if raw is None:
            return cls(enabled=False)
        if not isinstance(raw, dict):
            raise ValueError("dr config must be a JSON object or null")
        known = {
            "enabled", "lighting", "light_diffuse_range", "light_specular_range",
            "light_ambient_range", "light_ambient_delta", "light_pos_jitter_m",
            "camera_jitter_m", "cam_pos_jitter_m", "camera_jitter_deg", "cam_rot_jitter_deg",
            "latency_ms", "latency_ms_range",
        }
        unknown = set(raw) - known
        if unknown:
            raise ValueError(f"unknown DR config keys: {sorted(unknown)}")
        kwargs: dict[str, Any] = {}
        for k in (
            "lighting", "light_diffuse_range", "light_specular_range",
            "light_ambient_range", "light_ambient_delta", "light_pos_jitter_m",
            "latency_ms", "latency_ms_range",
        ):
            if k in raw:
                kwargs[k] = raw[k]
        if "camera_jitter_m" in raw:
            kwargs["camera_jitter_m"] = raw["camera_jitter_m"]
        elif "cam_pos_jitter_m" in raw:
            kwargs["camera_jitter_m"] = raw["cam_pos_jitter_m"]
        if "camera_jitter_deg" in raw:
            kwargs["camera_jitter_deg"] = raw["camera_jitter_deg"]
        elif "cam_rot_jitter_deg" in raw:
            kwargs["camera_jitter_deg"] = raw["cam_rot_jitter_deg"]
        if "enabled" in raw:
            kwargs["enabled"] = raw["enabled"]
        else:
            # Enable automatically when any active DR field is specified in a partial update.
            has_active = bool(
                kwargs.get("lighting")
                or float(kwargs.get("camera_jitter_m", 0.0) or 0.0) > 0.0
                or float(kwargs.get("camera_jitter_deg", 0.0) or 0.0) > 0.0
                or float(kwargs.get("latency_ms", 0.0) or 0.0) > 0.0
                or kwargs.get("latency_ms_range") is not None
            )
            kwargs["enabled"] = has_active
        return cls(**kwargs)


def coerce_dr_config(cfg: DomainRandomizationConfig | dict | Any | None) -> DomainRandomizationConfig:
    """Coerce None, dict, or domain_rand.DomainRandomizationConfig into a perception DomainRandomizationConfig."""
    if cfg is None:
        return DomainRandomizationConfig(enabled=False)
    if isinstance(cfg, DomainRandomizationConfig):
        return cfg
    if isinstance(cfg, dict):
        return DomainRandomizationConfig.from_dict(cfg)
    # Support domain_rand.DomainRandomizationConfig instances cleanly.
    if hasattr(cfg, "enabled") and hasattr(cfg, "cam_pos_jitter_m"):
        return DomainRandomizationConfig(
            enabled=bool(cfg.enabled),
            lighting=True,
            light_diffuse_range=tuple(getattr(cfg, "light_intensity_scale_range", (0.6, 1.4))),
            light_ambient_range=tuple(getattr(cfg, "light_intensity_scale_range", (0.5, 1.5))),
            camera_jitter_m=float(getattr(cfg, "cam_pos_jitter_m", 0.0)),
            camera_jitter_deg=float(getattr(cfg, "cam_rot_jitter_deg", 0.0)),
        )
    raise TypeError(f"dr_config must be DomainRandomizationConfig, dict, or None, got {type(cfg).__name__}")


def _unit_vec3(rng: np.random.Generator) -> np.ndarray:
    v = rng.normal(size=3)
    norm = float(np.linalg.norm(v))
    if norm < 1e-12:
        return np.array([1.0, 0.0, 0.0], dtype=np.float64)
    return v / norm


class SimDomainRandomizer:
    """Snapshots MuJoCo lighting & camera extrinsics baseline and applies drift-free per-seed DR."""

    def __init__(self, model, config: DomainRandomizationConfig | None = None) -> None:
        self.config = coerce_dr_config(config)
        self._baseline: dict[str, np.ndarray] = {
            "light_diffuse": model.light_diffuse.copy(),
            "light_specular": model.light_specular.copy(),
            "light_ambient": model.light_ambient.copy(),
            "light_pos": model.light_pos.copy(),
            "cam_pos": model.cam_pos.copy(),
            "cam_quat": model.cam_quat.copy(),
        }
        self._dirty = False
        self.last_summary: dict[str, Any] | None = None

    def restore_baseline(self, model) -> None:
        """Restore exact nominal lighting & camera extrinsics back to baseline."""
        if self._dirty:
            model.light_diffuse[:] = self._baseline["light_diffuse"]
            model.light_specular[:] = self._baseline["light_specular"]
            model.light_ambient[:] = self._baseline["light_ambient"]
            model.light_pos[:] = self._baseline["light_pos"]
            model.cam_pos[:] = self._baseline["cam_pos"]
            model.cam_quat[:] = self._baseline["cam_quat"]
            self._dirty = False
        self.last_summary = None

    def apply(self, model, seed: int | None = None) -> dict[str, Any]:
        """Apply deterministic per-seed DR to `model` (or restore baseline if disabled)."""
        import mujoco

        if seed is not None:
            if _is_bool(seed) or not isinstance(seed, (int, np.integer)) or int(seed) < 0:
                raise ValueError(f"seed must be a non-negative int or None, got {seed!r}")
            seed = int(seed)
        cfg = self.config
        if not cfg.enabled:
            self.restore_baseline(model)
            return {"enabled": False, "seed": seed, "latency_ms": 0.0}

        rng = (
            np.random.default_rng(np.random.SeedSequence([seed, _SIM_DR_SALT]))
            if seed is not None
            else np.random.default_rng()
        )

        # Always start staged arrays from exact nominal baseline (zero drift across resets).
        light_diffuse_new = self._baseline["light_diffuse"].copy()
        light_specular_new = self._baseline["light_specular"].copy()
        light_ambient_new = self._baseline["light_ambient"].copy()
        light_pos_new = self._baseline["light_pos"].copy()
        cam_pos_new = self._baseline["cam_pos"].copy()
        cam_quat_new = self._baseline["cam_quat"].copy()

        diffuse_scales = np.ones_like(light_diffuse_new, dtype=np.float32)
        specular_scales = np.ones_like(light_specular_new, dtype=np.float32)
        light_pos_offsets = np.zeros_like(light_pos_new, dtype=np.float64)

        if cfg.lighting and model.nlight > 0:
            diffuse_scales = rng.uniform(
                *cfg.light_diffuse_range, size=(model.nlight, 3)
            ).astype(np.float32)
            specular_scales = rng.uniform(
                *cfg.light_specular_range, size=(model.nlight, 3)
            ).astype(np.float32)
            ambient_scales = rng.uniform(
                *cfg.light_ambient_range, size=(model.nlight, 3)
            ).astype(np.float32)
            ambient_deltas = rng.uniform(
                0.0, cfg.light_ambient_delta, size=(model.nlight, 3)
            ).astype(np.float32)
            light_diffuse_new = np.clip(light_diffuse_new * diffuse_scales, 0.05, 2.0)
            light_specular_new = np.clip(light_specular_new * specular_scales, 0.0, 2.0)
            light_ambient_new = np.clip(light_ambient_new * ambient_scales + ambient_deltas, 0.0, 0.5)
            if cfg.light_pos_jitter_m > 0.0:
                light_pos_offsets = rng.uniform(
                    -cfg.light_pos_jitter_m, cfg.light_pos_jitter_m, size=(model.nlight, 3)
                )
                light_pos_new = light_pos_new + light_pos_offsets
                light_pos_new[:, 2] = np.maximum(light_pos_new[:, 2], 0.01)
                light_pos_offsets = light_pos_new - self._baseline["light_pos"]

        cam_pos_offsets = np.zeros((model.ncam, 3), dtype=np.float64)
        cam_rot_angles_deg: list[float] = [0.0] * model.ncam
        if model.ncam > 0:
            q_delta = np.empty(4, dtype=np.float64)
            q_out = np.empty(4, dtype=np.float64)
            for i in range(model.ncam):
                if cfg.camera_jitter_m > 0.0:
                    u = _unit_vec3(rng)
                    r = float(rng.uniform(0.0, cfg.camera_jitter_m))
                    cam_pos_offsets[i] = u * r
                    cam_pos_new[i] = self._baseline["cam_pos"][i] + cam_pos_offsets[i]
                if cfg.camera_jitter_deg > 0.0:
                    axis = _unit_vec3(rng)
                    angle_deg = float(rng.uniform(0.0, cfg.camera_jitter_deg))
                    angle_rad = math.radians(angle_deg)
                    if angle_rad > 1e-12:
                        mujoco.mju_axisAngle2Quat(q_delta, axis, angle_rad)
                        mujoco.mju_mulQuat(q_out, self._baseline["cam_quat"][i], q_delta)
                        norm = float(np.linalg.norm(q_out))
                        if norm > 0.0:
                            q_out /= norm
                        cam_quat_new[i] = q_out
                    cam_rot_angles_deg[i] = round(angle_deg, 6)

        if cfg.latency_ms_range is not None:
            latency_ms = float(rng.uniform(*cfg.latency_ms_range))
        else:
            latency_ms = float(cfg.latency_ms)

        # Atomic commit to model
        model.light_diffuse[:] = light_diffuse_new
        model.light_specular[:] = light_specular_new
        model.light_ambient[:] = light_ambient_new
        model.light_pos[:] = light_pos_new
        model.cam_pos[:] = cam_pos_new
        model.cam_quat[:] = cam_quat_new
        self._dirty = True

        summary: dict[str, Any] = {
            "enabled": True,
            "seed": seed,
            "config": cfg.to_dict(),
            "lighting": cfg.lighting,
            "light_diffuse_scales": [[round(float(v), 6) for v in row] for row in diffuse_scales] if cfg.lighting else [],
            "light_specular_scales": [[round(float(v), 6) for v in row] for row in specular_scales] if cfg.lighting else [],
            "light_ambient_values": [[round(float(v), 6) for v in row] for row in light_ambient_new] if cfg.lighting else [],
            "light_pos_offsets_m": [[round(float(v), 6) for v in row] for row in light_pos_offsets] if cfg.lighting else [],
            "cam_pos_offsets_m": [[round(float(v), 6) for v in row] for row in cam_pos_offsets],
            "cam_rot_angles_deg": cam_rot_angles_deg,
            "latency_ms": round(latency_ms, 3),
        }
        self.last_summary = summary
        return summary
