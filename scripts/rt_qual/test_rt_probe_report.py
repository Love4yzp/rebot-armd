#!/usr/bin/env python3
"""Unit tests for scripts/rt_qual/rt_probe_report.py (qualification gating, boundaries, max unit)."""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rt_probe_report as rep  # noqa: E402
import so_stop_storm as storm  # noqa: E402


def _make_record(
    seq: int,
    event_class: str = "periodic",
    *,
    period_ns: int = 20_000_000,
    wake_ns: int = 1_000_000_000,
    urgent_offset_ns: int = 0,
    tx_offset_ns: int = 0,
    slot_offset_ns: int = 5_000_000,
    end_offset_ns: int = 6_000_000,
    next_planned_offset_ns: int = 20_000_000,
    next_wake_offset_ns: int = 20_100_000,
    shadow_ran: bool = False,
    reducer_items: int = 0,
    reducer_ns: int = 0,
    reducer_max_item_ns: int = 0,
    tap_items: int = 0,
    tap_ns: int = 0,
    feetech_shutdown_proof: bool = False,
    tx_flags: int = 1,
    overrun_skipped: int = 0,
    next_wake_skipped: int = 0,
    repeated_hold: bool = False,
) -> dict:
    return {
        "release_seq": seq,
        "period_ns": period_ns,
        "event_class": event_class,
        "skip_reason_bits": rep.SKIP_FEETECH_SHUTDOWN_PROOF if feetech_shutdown_proof else 0,
        "tx_flags": tx_flags,
        "repeated_hold": repeated_hold,
        "feetech_shutdown_proof": feetech_shutdown_proof,
        "shadow_ran": shadow_ran,
        "t_scheduled_ns": wake_ns,
        "t_wake_ns": wake_ns,
        "t_urgent_accepted_ns": (wake_ns + urgent_offset_ns) if urgent_offset_ns else 0,
        "t_last_tx_done_ns": (wake_ns + tx_offset_ns) if tx_offset_ns else 0,
        "t_sub_wake_enter_ns": 0,
        "t_sub_wake_done_ns": 0,
        "t_driver_tail_enter_ns": 0,
        "t_driver_tail_done_ns": 0,
        "t_slot_enter_ns": wake_ns + slot_offset_ns,
        "t_slot_done_ns": wake_ns + slot_offset_ns,
        "t_release_end_ns": wake_ns + end_offset_ns,
        "t_next_planned_ns": wake_ns + next_planned_offset_ns,
        "t_next_wake_ns": (wake_ns + next_wake_offset_ns) if next_wake_offset_ns else 0,
        "wake_skipped": 0,
        "overrun_skipped": overrun_skipped,
        "next_wake_skipped": next_wake_skipped,
        "shadow_queue_depth_before": reducer_items,
        "shadow_queue_depth_after": 0,
        "shadow_staging_drain_ns": 0,
        "shadow_staging_drain_items": 0,
        "shadow_tap_commit_ns": tap_ns,
        "shadow_tap_commit_items": tap_items,
        "shadow_latch_scan_ns": 0,
        "shadow_latch_scan_items": 0,
        "shadow_reducer_ns": reducer_ns,
        "shadow_reducer_cpu_ns": reducer_ns,
        "shadow_reducer_items": reducer_items,
        "shadow_reducer_max_item_ns": reducer_max_item_ns,
        "shadow_total_cpu_ns": reducer_ns,
    }


def _write_jsonl(
    path: Path,
    recs: list[dict],
    *,
    drops: int = 0,
    store_evicted: int = 0,
    boundary: dict | None = None,
) -> None:
    lines: list[str] = []
    if boundary is not None:
        lines.append(json.dumps({"type": "run_boundary", **boundary}))
    lines.append(
        json.dumps({
            "type": "meta",
            "enabled": True,
            "ring_capacity": 8192,
            "drops": drops,
            "store_evicted": store_evicted,
            "total_drained": len(recs),
            "count": len(recs),
        })
    )
    lines.extend(json.dumps(r) for r in recs)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def test_qualified_report_boundaries_and_budget_formula() -> None:
    with tempfile.TemporaryDirectory() as td:
        p1 = Path(td) / "load1.jsonl"
        p2 = Path(td) / "load2.jsonl"

        # Pre-run stale record (seq=0) must be excluded by run_boundary [1..6].
        load1 = [
            _make_record(0, "stop", urgent_offset_ns=100_000, tx_offset_ns=500_000, end_offset_ns=25_000_000),
            _make_record(1, "periodic", shadow_ran=True, reducer_items=4, reducer_ns=800_000, reducer_max_item_ns=250_000, tap_items=4, tap_ns=80_000),
            _make_record(2, "periodic", shadow_ran=True, reducer_items=2, reducer_ns=300_000, reducer_max_item_ns=180_000, tap_items=2, tap_ns=40_000),
            _make_record(3, "stop", urgent_offset_ns=200_000, tx_offset_ns=1_200_000, slot_offset_ns=7_500_000, end_offset_ns=8_000_000),
            _make_record(4, "stop", urgent_offset_ns=200_000, tx_offset_ns=1_500_000, slot_offset_ns=8_500_000, end_offset_ns=9_000_000),
            _make_record(5, "stop", urgent_offset_ns=200_000, tx_offset_ns=1_700_000, slot_offset_ns=7_000_000, end_offset_ns=7_500_000),
            # Repeated hold release: tracked as stop_hold, NOT stop event.
            _make_record(6, "stop_hold", repeated_hold=True, end_offset_ns=6_000_000),
            # Feetech shutdown-proof release: excluded from budget!
            _make_record(7, "stop", urgent_offset_ns=100_000, tx_offset_ns=500_000, end_offset_ns=19_500_000, feetech_shutdown_proof=True),
        ]
        load2 = [
            _make_record(10, "stop", urgent_offset_ns=100_000, tx_offset_ns=2_100_000, slot_offset_ns=9_500_000, end_offset_ns=10_000_000),
            _make_record(11, "stop_lease_loss", urgent_offset_ns=100_000, tx_offset_ns=1_100_000, end_offset_ns=19_500_000, next_planned_offset_ns=19_000_000),
        ]
        _write_jsonl(
            p1,
            load1,
            boundary={"run_id": "run-1", "load_tag": "vision_on_policy_off", "seq_start": 1, "seq_end": 7},
        )
        _write_jsonl(
            p2,
            load2,
            boundary={"run_id": "run-2", "load_tag": "vision_on_policy_shadow", "seq_start": 10, "seq_end": 11},
        )

        runs = [(str(p), *rep.load_jsonl(p)) for p in (p1, p2)]
        out = rep.analyze_runs(runs, probe_overhead_us=200.0)

        assert out["valid"] is True, out
        assert out["filtered_out_of_boundary"] == 1
        assert out["drops"] == 0
        assert out["store_evicted"] == 0
        assert out["excluded_feetech_shutdown_proof"] == 1
        assert out["load_tags"] == ["vision_on_policy_off", "vision_on_policy_shadow"]

        stop_cls = out["classes"]["stop"]
        assert stop_cls["count"] == 4
        assert out["classes"]["stop_hold"]["count"] == 1
        assert stop_cls["urgent_to_tx_us"]["max"] == 2000.0
        assert stop_cls["slack_us"]["min"] == 10000.0

        stop_b = out["candidate_budgets"]["stop"]
        assert stop_b["evaluated"] is True
        assert stop_b["min_d_minus_end_us"] == 10000.0
        assert stop_b["tail_spread_us"] == 1000.0
        assert stop_b["effective_reserve_us"] == 6000.0
        assert stop_b["budget_us"] == 4000.0
        assert stop_b["max_atomic_unit_us"] == 250.0
        assert stop_b["budget_units"] == 16

        sll_b = out["candidate_budgets"]["stop_lease_loss"]
        assert sll_b["budget_us"] == 0.0
        assert sll_b["budget_units"] == 0


def test_qualification_gate_zeros_budget_on_every_invalid_condition() -> None:
    base_recs = [
        _make_record(1, "periodic", shadow_ran=True, reducer_items=4, reducer_ns=800_000, reducer_max_item_ns=250_000),
        _make_record(2, "stop", urgent_offset_ns=200_000, tx_offset_ns=1_200_000, slot_offset_ns=7_500_000, end_offset_ns=8_000_000),
    ]
    good_b = {"run_id": "r1", "load_tag": "vision_on_policy_off", "seq_start": 1, "seq_end": 2}

    with tempfile.TemporaryDirectory() as td:
        cases = [
            # 1. Non-zero store eviction must invalidate AND zero budget_units
            ("evicted", base_recs, 0, 1, good_b),
            # 2. Missing run_boundary must invalidate AND zero budget_units
            ("no_boundary", base_recs, 0, 0, None),
            # 3. Missing load_tag must invalidate AND zero budget_units
            ("no_load_tag", base_recs, 0, 0, {"run_id": "r1", "load_tag": "", "seq_start": 1, "seq_end": 2}),
            # 4. Overrun / wake skip must invalidate AND zero budget_units
            (
                "skip",
                [
                    base_recs[0],
                    _make_record(2, "stop", urgent_offset_ns=200_000, tx_offset_ns=1_200_000, end_offset_ns=8_000_000, overrun_skipped=1),
                ],
                0,
                0,
                good_b,
            ),
            # 5. Unlinked event (t_next_wake_ns == 0) must invalidate AND zero budget_units
            (
                "unlinked",
                [
                    base_recs[0],
                    _make_record(2, "stop", urgent_offset_ns=200_000, tx_offset_ns=1_200_000, end_offset_ns=8_000_000, next_wake_offset_ns=0),
                ],
                0,
                0,
                good_b,
            ),
            # 6. Missing measured max atomic unit (reducer_max_item_ns == 0, only batch mean present) must NOT fall back to batch mean!
            (
                "no_max_atomic",
                [
                    _make_record(1, "periodic", shadow_ran=True, reducer_items=4, reducer_ns=800_000, reducer_max_item_ns=0),
                    base_recs[1],
                ],
                0,
                0,
                good_b,
            ),
        ]

        for name, recs, drops, evict, boundary in cases:
            p = Path(td) / f"{name}.jsonl"
            _write_jsonl(p, recs, drops=drops, store_evicted=evict, boundary=boundary)
            out = rep.analyze_runs([(str(p), *rep.load_jsonl(p))])
            assert out["valid"] is False, f"{name}: expected valid=False, got {out}"
            assert out["candidate_budgets"]["stop"]["evaluated"] is False, f"{name}: expected evaluated=False"
            assert out["candidate_budgets"]["stop"]["budget_units"] == 0, f"{name}: expected 0 units"
            if name == "no_max_atomic":
                assert out["candidate_budgets"]["stop"]["max_atomic_unit_us"] is None


def test_stop_storm_blocks_and_tick_deltas() -> None:
    on_blks = storm.build_probe_blocks(60, "on", 25)
    assert on_blks == [{"block_index": 0, "probe_enabled": True, "cycles": 60}]

    off_blks = storm.build_probe_blocks(60, "off", 25)
    assert off_blks == [{"block_index": 0, "probe_enabled": False, "cycles": 60}]

    inter = storm.build_probe_blocks(60, "interleave", 25)
    assert inter == [
        {"block_index": 0, "probe_enabled": False, "cycles": 25},
        {"block_index": 1, "probe_enabled": True, "cycles": 25},
        {"block_index": 2, "probe_enabled": False, "cycles": 10},
    ]

    before = {
        "releases_started": 100,
        "releases_total": 100,
        "releases_over_10ms": 1,
        "releases_over_20ms": 0,
        "skipped_releases": 0,
        "rt_probe": True,
        "release_us": {"p50": 5000, "p99": 9000, "max": 11000},
    }
    after = {
        "releases_started": 350,
        "releases_total": 350,
        "releases_over_10ms": 3,
        "releases_over_20ms": 0,
        "skipped_releases": 0,
        "rt_probe": True,
        "release_us": {"p50": 5100, "p99": 9200, "max": 11500},
    }
    summary = storm.summarize_tick_block(before, after)
    assert summary["has_cumulative_deltas"] is True
    assert summary["deltas"]["releases_total"] == 250
    assert summary["deltas"]["releases_over_10ms"] == 2
    assert summary["deltas"]["releases_over_20ms"] == 0
    assert summary["window_stats"]["rt_probe"] is True
    assert summary["window_stats"]["release_us"]["p99"] == 9200

    win_only = storm.summarize_tick_block({"release_us": {"p50": 100}}, {"release_us": {"p50": 120}, "window": 100})
    assert win_only["has_cumulative_deltas"] is False
    assert win_only["deltas"] == {}
    assert win_only["window_stats"]["window"] == 100


def run_all() -> None:
    test_qualified_report_boundaries_and_budget_formula()
    test_qualification_gate_zeros_budget_on_every_invalid_condition()
    test_stop_storm_blocks_and_tick_deltas()
    print("rt_probe_report.py unit tests PASSED (3/3)")


if __name__ == "__main__":
    run_all()
