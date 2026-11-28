#!/usr/bin/env python3
"""Self-tests for scripts/rt_qual/analyze.py."""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze import LoadRun, LoadSample, analyze  # noqa: E402


def _make_self_test_tick(rever: int, rmax: int, seal_us: int | None = 11) -> dict[str, Any]:
    pct = {"p50": 5000, "p99": 9000, "max": rmax}
    zero_pct = {"p50": 0, "p99": 0, "max": 0}
    return {
        "instance_id": "inst-1",
        "boot_id": "boot-1",
        "process_start_unix_ns": 1000,
        "window": 100,
        "tick_us": pct,
        "release_us": pct,
        "releases_started": 100,
        "releases_total": 100,
        "in_flight_release_us": 0,
        "release_us_max_ever": rever,
        "releases_over_10ms": 1,
        "releases_over_15ms": 1,
        "releases_over_20ms": 0,
        "wake_late_max_ever": 100,
        "lock_us": pct,
        "late_count": 0,
        "since_boot_ticks": 100,
        "wait_us": zero_pct,
        "post_us": zero_pct,
        "period_us": {"p50": 20000, "p99": 20050, "max": 20100},
        "wake_lateness_us": zero_pct,
        "wake_lateness_over_1ms": 0,
        "wake_lateness_over_5ms": 0,
        "wake_lateness_over_10ms": 0,
        "skipped_releases": 0,
        "diag_dropped": 0,
        "owner_mode": "executor",
        "effective_owner": "executor",
        "owner_reason": "auto_qualified",
        "loop_active": True,
        "reader_hold_us": zero_pct,
        "writer_hold_us": zero_pct,
        "stats_wait_us": zero_pct,
        "reader_acquire_us": zero_pct,
        "writer_acquire_us": zero_pct,
        "control_thread_lock_attempts": 0,
        "max_release": {
            "release_us": rmax,
            "lock_alloc_calls": 0,
            **({"post_phases_us": {"seal_us": seal_us}} if seal_us is not None else {}),
        },
        "max_tick": {"release_us": rmax, "lock_alloc_calls": 0},
        "max_lock": {"release_us": rmax, "lock_alloc_calls": 0},
    }


def _make_run(rever: int, rmax: int, seal_us: int | None = 11) -> LoadRun:
    s0 = LoadSample(
        index=0,
        ts_unix=1.0,
        ts_iso="2026-11-28T00:00:00Z",
        elapsed_s=0.0,
        phase="baseline",
        tick=_make_self_test_tick(rever, rmax, seal_us),
        rx_age_ms={"count": 1, "p50": 10.0, "p99": 10.0, "max": 10.0},
        fault=None,
        safety_state="Idle",
    )
    s1 = LoadSample(
        index=1,
        ts_unix=2.0,
        ts_iso="2026-11-28T00:00:01Z",
        elapsed_s=1.0,
        phase="final",
        tick={
            **_make_self_test_tick(rever, rmax, seal_us),
            "releases_started": 150,
            "releases_total": 150,
            "since_boot_ticks": 150,
        },
        rx_age_ms={"count": 1, "p50": 10.0, "p99": 10.0, "max": 10.0},
        fault=None,
        safety_state="Idle",
    )
    return LoadRun(
        source_format="jsonl",
        meta={"run_id": "self-test", "target": "http://127.0.0.1:8765", "armd_version": "1.6.2"},
        summary={
            "stop_reason": "completed",
            "terminal_safety_verified": True,
            "final_safety_state": "Idle",
            "final_fault": None,
            "elapsed_s": 1.0,
            "idle_tail_s": 1.0,
        },
        samples=[s0, s1],
        has_summary=True,
        final_sample_count=1,
        idle_tail_start_count=1,
    )


def run_self_tests() -> None:
    ok_report = analyze(_make_run(15850, 15853, seal_us=11), None)
    assert "contradictory telemetry: release_us_max_ever" not in ok_report, (
        f"post-seal 3us delta should be tolerated:\n{ok_report}"
    )

    bad_report = analyze(_make_run(15000, 15853, seal_us=11), None)
    assert "contradictory telemetry: release_us_max_ever (15000) < release_us.max (15853)" in bad_report, (
        f"large contradiction should still be INVALID:\n{bad_report}"
    )
    print("analyze.py self-tests PASSED (2/2)")


if __name__ == "__main__":
    run_self_tests()
