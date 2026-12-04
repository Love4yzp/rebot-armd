"""Unit tests for the grasp success-rate harness (statistics, port safety, route/rejection parsing)."""
from __future__ import annotations

import socket

import pytest

from rebot_sim.grasp_rate import (
    BENCHMARK_SHAPES,
    FORBIDDEN_PORTS,
    MIN_PORT,
    RUN_TYPES,
    VARIANTS,
    TrialResult,
    alloc_port,
    classify_dry_run_route,
    compute_width_margins,
    extract_rejection_codes,
    format_chord_rejection_table,
    format_summary_table,
    load_existing_trials,
    release_ports,
    run_benchmark,
    sample_reachable_pose,
    save_checkpoint_locked,
    summarize_results,
    wilson_interval,
)


def test_alloc_port_bounds_and_uniqueness():
    used: set[int] = set()
    try:
        tcp_ports = [alloc_port(socket.SOCK_STREAM, used) for _ in range(16)]
        udp_ports = [alloc_port(socket.SOCK_DGRAM, used) for _ in range(16)]
        all_ports = tcp_ports + udp_ports
        assert len(set(all_ports)) == len(all_ports)
        assert all(p >= MIN_PORT for p in all_ports)
        assert not (set(all_ports) & FORBIDDEN_PORTS)
    finally:
        release_ports(used)


def test_wilson_interval_known_values():
    assert wilson_interval(0, 0) == (0.0, 0.0)
    lo0, hi0 = wilson_interval(0, 30)
    assert lo0 == pytest.approx(0.0, abs=1e-12)
    assert hi0 == pytest.approx(0.1135, abs=0.002)

    lo1, hi1 = wilson_interval(30, 30)
    assert lo1 == pytest.approx(0.8865, abs=0.002)
    assert hi1 == pytest.approx(1.0, abs=1e-12)

    lo_mid, hi_mid = wilson_interval(15, 30)
    assert lo_mid == pytest.approx(0.3315, abs=0.002)
    assert hi_mid == pytest.approx(0.6685, abs=0.002)


def test_classify_dry_run_route_and_rejections():
    assert classify_dry_run_route("top_down", {"reachable": True, "tool_tilt_deg": 5.0}) == (
        "top_down", None, "vertical", 5.0
    )
    assert classify_dry_run_route(
        "adaptive",
        {"reachable": True, "tool_tilt_deg": 0.0, "selected_candidate": {"id": "abc-top", "pregrasp_mode": "legacy", "approach_class": "vertical"}},
    ) == ("top_down", "abc-top", "vertical", 0.0)
    assert classify_dry_run_route(
        "chord_only",
        {"reachable": True, "tool_tilt_deg": 25.0, "selected_candidate": {"id": "abc-004", "pregrasp_mode": "cartesian", "approach_class": "radial_outward"}},
    ) == ("chord", "abc-004", "radial_outward", 25.0)
    assert classify_dry_run_route("chord_only", {"reachable": False, "code": "TOO_WIDE"}) == (
        "none", None, None, None
    )

    assert extract_rejection_codes("adaptive", {"reachable": False, "rejection_codes": {"closure:TOO_WIDE": 12}}) == {
        "closure:TOO_WIDE": 12
    }
    assert extract_rejection_codes(
        "top_down",
        {"reachable": False, "failing_phase": "jaw", "code": "TOO_WIDE"},
    ) == {"jaw:TOO_WIDE": 1}


def test_summarize_and_format_table():
    trials = [
        TrialResult(
            run_type="top_down", shape="bottle", scene_kind="bottle", seed=0,
            object_xy=[0.3, 0.0], object_yaw_rad=0.0, route_selected="top_down",
            outcome_code="holding", success=True, holding=True, dry_run_reachable=True,
            dry_run_code=None, selected_candidate_id=None, approach_class="vertical",
            tilt_deg=0.0, rejection_codes={}, min_lifted_m=0.08, hold_ok_samples=10,
            hold_samples=10, armd_state="done", armd_holding=True, elapsed_s=5.0,
        ),
        TrialResult(
            run_type="top_down", shape="bottle", scene_kind="bottle", seed=1,
            object_xy=[0.32, 0.05], object_yaw_rad=0.2, route_selected="none",
            outcome_code="TOO_WIDE", success=False, holding=False, dry_run_reachable=False,
            dry_run_code="TOO_WIDE", selected_candidate_id=None, approach_class=None,
            tilt_deg=None, rejection_codes={"closure:TOO_WIDE": 4}, min_lifted_m=None,
            hold_ok_samples=0, hold_samples=0, armd_state="rejected", armd_holding=False,
            elapsed_s=2.0,
        ),
        TrialResult(
            run_type="chord_only", shape="bottle", scene_kind="bottle", seed=0,
            object_xy=[0.3, 0.0], object_yaw_rad=0.0, route_selected="chord",
            outcome_code="holding", success=True, holding=True, dry_run_reachable=True,
            dry_run_code=None, selected_candidate_id="s-001", approach_class="radial_outward",
            tilt_deg=30.0, rejection_codes={"endpoint_ik:IK_UNREACHABLE": 3}, min_lifted_m=0.07,
            hold_ok_samples=10, hold_samples=10, armd_state="done", armd_holding=True,
            elapsed_s=6.0,
        ),
    ]
    summary = summarize_results(trials, shapes=["bottle"], runs=["top_down", "chord_only"])
    assert len(summary["rows"]) == 2
    r0 = summary["rows"][0]
    assert r0["successes"] == 1 and r0["trials"] == 2
    assert r0["routes"] == {"none": 1, "top_down": 1}
    assert r0["top_refusals"] == [["TOO_WIDE", 1]]
    table = format_summary_table(summary)
    assert "| bottle | top_down | 1/2 | 50.0% |" in table
    assert "TOO_WIDE(1)" in table
    assert set(BENCHMARK_SHAPES) == {"bottle", "cup", "box", "banana"}
    assert RUN_TYPES == ("top_down", "adaptive", "chord_only")


def test_checkpoint_and_resume_skips_completed_trials(tmp_path):
    out_path = tmp_path / "results.json"
    t0 = TrialResult(
        run_type="top_down", shape="bottle", scene_kind="bottle", seed=0,
        object_xy=[0.3, 0.0], object_yaw_rad=0.0, route_selected="top_down",
        outcome_code="holding", success=True, holding=True, dry_run_reachable=True,
        dry_run_code=None, selected_candidate_id=None, approach_class="vertical",
        tilt_deg=0.0, rejection_codes={}, min_lifted_m=0.08, hold_ok_samples=10,
        hold_samples=10, armd_state="done", armd_holding=True, elapsed_s=5.0,
    )
    t1 = TrialResult(
        run_type="top_down", shape="bottle", scene_kind="bottle", seed=1,
        object_xy=[0.31, 0.02], object_yaw_rad=0.1, route_selected="none",
        outcome_code="OPENING", success=False, holding=False, dry_run_reachable=False,
        dry_run_code="OPENING", selected_candidate_id=None, approach_class=None,
        tilt_deg=None, rejection_codes={"geometry:OPENING": 1}, min_lifted_m=None,
        hold_ok_samples=0, hold_samples=0, armd_state="rejected", armd_holding=False,
        elapsed_s=2.0,
    )
    save_checkpoint_locked(out_path, t1, ["bottle"], ["top_down"], [0, 1], workers=2, t_run_start=0.0)
    save_checkpoint_locked(out_path, t0, ["bottle"], ["top_down"], [0, 1], workers=2, t_run_start=0.0)

    loaded = load_existing_trials(out_path)
    assert set(loaded) == {("single_view", "bottle", "top_down", 0), ("single_view", "bottle", "top_down", 1)}

    # Resuming when every requested trial is already present skips execution entirely (no armd needed).
    payload = run_benchmark(
        shapes=["bottle"],
        runs=["top_down"],
        variants=["single_view"],
        num_seeds=2,
        armd_bin=tmp_path / "nonexistent_armd",
        out_path=out_path,
        workers=2,
        resume=True,
        verbose=False,
    )
    assert payload["meta"]["completed_trials"] == 2
    assert [t["seed"] for t in payload["trials"]] == [0, 1]
    assert payload["summary"]["rows"][0]["successes"] == 1
    assert "| bottle | top_down | 1/2 | 50.0% |" in payload["summary_table"]


def test_sample_reachable_pose_width_margins_and_multi_variant_summary():
    import math

    region = {
        "x_range_m": [0.22, 0.31],
        "y_range_m": [-0.14, 0.14],
        "r_range_m": [0.22, 0.31],
    }
    p0_a = sample_reachable_pose("bottle", 7, region)
    p0_b = sample_reachable_pose("bottle", 7, region)
    assert p0_a == p0_b
    for seed in range(25):
        x, y, yaw = sample_reachable_pose("banana", seed, region)
        assert 0.22 <= x <= 0.31
        assert -0.14 <= y <= 0.14
        assert 0.22 <= math.hypot(x, y) <= 0.31 + 1e-4
        assert -math.pi <= yaw <= math.pi

    margins = compute_width_margins(list(BENCHMARK_SHAPES))
    assert margins["bottle"]["nominal_width_mm"] == pytest.approx(65.0)
    assert margins["bottle"]["max_grasp_width_mm"] == pytest.approx(75.0)
    assert margins["bottle"]["width_margin_mm"] == pytest.approx(10.0)
    assert margins["cup"]["width_margin_mm"] == pytest.approx(-5.0)

    trials = [
        TrialResult(
            run_type="chord_only", shape="bottle", scene_kind="bottle", seed=0,
            object_xy=[0.27, 0.0], object_yaw_rad=0.0, route_selected="none",
            outcome_code="PAD_OVERLAP", success=False, holding=False, dry_run_reachable=False,
            dry_run_code="PAD_OVERLAP", selected_candidate_id=None, approach_class=None,
            tilt_deg=None, rejection_codes={"geometry:PAD_OVERLAP": 12, "geometry:TOO_WIDE": 5},
            min_lifted_m=None, hold_ok_samples=0, hold_samples=0, armd_state="rejected",
            armd_holding=False, elapsed_s=2.0, variant="single_view",
        ),
        TrialResult(
            run_type="chord_only", shape="bottle", scene_kind="bottle", seed=0,
            object_xy=[0.27, 0.0], object_yaw_rad=0.0, route_selected="chord",
            outcome_code="holding", success=True, holding=True, dry_run_reachable=True,
            dry_run_code=None, selected_candidate_id="c-1", approach_class="radial_outward",
            tilt_deg=20.0, rejection_codes={"geometry:TOO_WIDE": 2},
            min_lifted_m=0.07, hold_ok_samples=10, hold_samples=10, armd_state="done",
            armd_holding=True, elapsed_s=4.0, variant="oracle_height",
            height_evidence_m=[0.195, 0.205], opening_reserve_m=0.01,
        ),
    ]
    summary = summarize_results(trials, shapes=["bottle"], runs=["chord_only"], variants=list(VARIANTS))
    assert summary["chord_rejections_by_shape"]["bottle"] == {
        "geometry:PAD_OVERLAP": 12,
        "geometry:TOO_WIDE": 7,
    }
    assert "| Variant | Shape | Run |" in format_summary_table(summary)
    chord_tbl = format_chord_rejection_table(summary)
    assert "geometry:PAD_OVERLAP=12" in chord_tbl
    assert "oracle_height" in chord_tbl

