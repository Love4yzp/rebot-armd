"""Unit tests for the paired measure_multiview sim study harness (`rebot_sim.mview_perf`)."""
from __future__ import annotations

import math

import pytest

from rebot_sim.mview_perf import (
    FORBIDDEN_PORTS,
    MIN_PORT,
    STUDY_OBJECTS,
    alloc_port,
    build_grid,
    format_summary_table,
    mark_pareto,
    release_ports,
    summarize_trials,
    wrap_yaw_deg_180,
    yaw_error_deg,
)


def test_grid_and_ground_truth_shapes():
    grid = build_grid()
    assert len(grid) == 12
    assert {c.baseline_m for c in grid} == {0.08, 0.06, 0.05}
    assert {c.speed_scale for c in grid} == {0.3, 0.5}
    assert {c.settle_dwell_s for c in grid} == {1.0, 0.0}
    assert all(c.views == 3 and c.motion == "orbit" for c in grid)

    assert STUDY_OBJECTS["box"].height_m == pytest.approx(0.120)
    assert STUDY_OBJECTS["box"].width_m == pytest.approx(0.050)
    assert STUDY_OBJECTS["bottle"].height_m == pytest.approx(0.200)
    assert STUDY_OBJECTS["bottle"].width_m == pytest.approx(0.065)
    assert STUDY_OBJECTS["banana"].height_m == pytest.approx(0.034)
    assert STUDY_OBJECTS["banana"].length_m == pytest.approx(0.17166, abs=1e-3)
    assert STUDY_OBJECTS["banana"].yaw_determinate is True
    assert STUDY_OBJECTS["box"].yaw_determinate is False
    assert STUDY_OBJECTS["bottle"].yaw_determinate is False


def test_yaw_wrapping_and_error():
    assert wrap_yaw_deg_180(90.0) == pytest.approx(-90.0)
    assert wrap_yaw_deg_180(-90.0) == pytest.approx(-90.0)
    assert abs(yaw_error_deg(89.0, -89.0)) == pytest.approx(2.0)
    assert abs(yaw_error_deg(10.0, 10.0)) == pytest.approx(0.0)
    assert abs(yaw_error_deg(45.0, -45.0)) == pytest.approx(90.0)


def test_alloc_port_respects_floor_and_forbidden():
    used: set[int] = set()
    try:
        ports = [alloc_port(used=used) for _ in range(10)]
        assert len(set(ports)) == 10
        assert all(p >= MIN_PORT and p not in FORBIDDEN_PORTS for p in ports)
    finally:
        release_ports(used)


def test_pareto_marking_and_summary_table():
    configs = build_grid()[:3]
    trials = [
        # cfg 0: fast, accurate -> Pareto
        {
            "object": "banana", "seed": 1, "config_id": configs[0].config_id,
            "success": True, "code": None, "wall_s": 5.0, "total_ms": 4800.0,
            "timings": {"motion_ms": 1500.0, "settle_ms": 600.0, "return_ms": 1000.0, "compute_ms": 20.0},
            "errors": {"abs_height_err_mm": 1.5, "abs_width_err_mm": 2.0, "abs_length_err_mm": 3.0, "abs_yaw_err_deg": 1.0},
        },
        # cfg 1: slower AND worse accuracy -> dominated by cfg 0
        {
            "object": "banana", "seed": 1, "config_id": configs[1].config_id,
            "success": True, "code": None, "wall_s": 7.0, "total_ms": 6800.0,
            "timings": {"motion_ms": 2500.0, "settle_ms": 2600.0, "return_ms": 1500.0, "compute_ms": 20.0},
            "errors": {"abs_height_err_mm": 2.5, "abs_width_err_mm": 3.0, "abs_length_err_mm": 4.0, "abs_yaw_err_deg": 2.0},
        },
        # cfg 2: slower than cfg 0, but strictly better height error -> Pareto
        {
            "object": "banana", "seed": 1, "config_id": configs[2].config_id,
            "success": True, "code": None, "wall_s": 6.0, "total_ms": 5900.0,
            "timings": {"motion_ms": 2000.0, "settle_ms": 2600.0, "return_ms": 1200.0, "compute_ms": 20.0},
            "errors": {"abs_height_err_mm": 0.5, "abs_width_err_mm": 2.0, "abs_length_err_mm": 3.0, "abs_yaw_err_deg": 1.0},
        },
    ]
    rows = summarize_trials(trials, configs)
    assert [r["pareto"] for r in rows] == [True, False, True]
    table = format_summary_table(rows)
    assert configs[0].config_id in table and "**YES**" in table
    # 100% refusal row is dominated by any row with successes
    marked = mark_pareto([
        {"p50_total_s": 1.0, "refusal_rate": 1.0, "successes": 0, "abs_height_err_p50_mm": None, "abs_width_err_p50_mm": None, "abs_yaw_err_p50_deg": None},
        {"p50_total_s": 5.0, "refusal_rate": 0.0, "successes": 1, "abs_height_err_p50_mm": 2.0, "abs_width_err_p50_mm": 2.0, "abs_yaw_err_p50_deg": 2.0},
    ])
    assert [r["pareto"] for r in marked] == [False, True]
