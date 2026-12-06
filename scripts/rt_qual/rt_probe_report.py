#!/usr/bin/env python3
"""Analyzer for PR4a-2 RT probe JSONL dumps (`GET /api/v1/diagnostics/rt-probe`).

Computes codex item-1/item-3 quantities per event class:
  - urgent -> TX latency: p50 / p95 / p99 / max (us)
  - TX -> release end latency: p50 / p95 / p99 / max (us)
  - slot enter -> release end necessary tail: p50 / p95 / p99 / max (us)
  - signed slack (t_next_planned - t_release_end): min / p1 / p5 / p50 (us) and non-positive share
  - bounded slack D - end where D = min(t_next_planned, t_wake + 20 ms): min / p1 / p5 / p50
  - shadow phase costs and cost per item (p50 / p95 / p99 / max us) on normal releases
  - SPSC ring drops + non-RT store evictions within run boundaries
  - qualification-gated candidate shadow budget per stop-class event:
        D = min(t_next_planned, t_wake + 20 ms)
        reserve = max(min(6 ms, period / 2), probe_overhead + run_to_run_tail_spread)
        budget_ns = max(0, min_observed(D - end) - reserve)
        budget_units = floor(budget_ns / max_observed_atomic_shadow_unit_ns)
    excluding Feetech shutdown-proof releases.

Positive budget units are emitted ONLY when qualification passes (`valid == True`):
  - zero drops and zero non-RT store evictions in the analysed window
  - zero releases >= 20 ms and zero overrun/wake skips in the analysed window
  - run-boundary metadata (`run_id`, `seq_start`, `seq_end`) present for every input run
  - non-empty `load_tag` present for every input run
  - every non-excluded stop-class event has complete begin -> finish timestamp linkage
  - measured per-item atomic max (`shadow_reducer_max_item_ns > 0`) present (never batch mean)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

SKIP_FEETECH_SHUTDOWN_PROOF = 1 << 12
TX_MISSING = 1 << 1
TX_REFUSED = 1 << 2

TWENTY_MS_NS = 20_000_000
SIX_MS_NS = 6_000_000
STOP_CLASSES = ("stop", "stop_lease_loss", "estop", "urgent", "safe_hold")
URGENT_ACCEPT_REQUIRED_CLASSES = frozenset(("stop", "stop_lease_loss", "estop"))
HOLD_CLASSES = ("stop_hold", "stop_lease_loss_hold", "estop_hold", "safe_hold_hold")
ALL_CLASSES = ("periodic",) + STOP_CLASSES + HOLD_CLASSES


def percentile(values: list[float], p: float) -> float | None:
    """Nearest-rank percentile over `values` (p in [0, 100])."""
    if not values:
        return None
    s = sorted(values)
    if p <= 0.0:
        return s[0]
    if p >= 100.0:
        return s[-1]
    idx = max(1, math.ceil(len(s) * p / 100.0)) - 1
    return s[min(idx, len(s) - 1)]


def latency_summary(values_us: list[float]) -> dict[str, Any]:
    if not values_us:
        return {"count": 0, "p50": None, "p95": None, "p99": None, "max": None}
    return {
        "count": len(values_us),
        "p50": round(percentile(values_us, 50.0), 3),  # type: ignore[arg-type]
        "p95": round(percentile(values_us, 95.0), 3),  # type: ignore[arg-type]
        "p99": round(percentile(values_us, 99.0), 3),  # type: ignore[arg-type]
        "max": round(max(values_us), 3),
    }


def slack_summary(values_us: list[float]) -> dict[str, Any]:
    if not values_us:
        return {
            "count": 0,
            "min": None,
            "p1": None,
            "p5": None,
            "p50": None,
            "non_positive_count": 0,
            "non_positive_share": None,
        }
    non_pos = sum(1 for v in values_us if v <= 0.0)
    return {
        "count": len(values_us),
        "min": round(min(values_us), 3),
        "p1": round(percentile(values_us, 1.0), 3),  # type: ignore[arg-type]
        "p5": round(percentile(values_us, 5.0), 3),  # type: ignore[arg-type]
        "p50": round(percentile(values_us, 50.0), 3),  # type: ignore[arg-type]
        "non_positive_count": non_pos,
        "non_positive_share": round(non_pos / len(values_us), 6),
    }


def is_feetech_shutdown_proof(rec: dict[str, Any]) -> bool:
    if rec.get("feetech_shutdown_proof"):
        return True
    bits = int(rec.get("skip_reason_bits") or 0)
    return (bits & SKIP_FEETECH_SHUTDOWN_PROOF) != 0


def is_event_linked(ev_class: str, rec: dict[str, Any]) -> bool:
    """Verify complete begin -> finish timestamp linkage for a stop-class event."""
    t_wake = int(rec.get("t_wake_ns") or 0)
    t_slot = int(rec.get("t_slot_enter_ns") or 0)
    t_end = int(rec.get("t_release_end_ns") or 0)
    t_next = int(rec.get("t_next_planned_ns") or 0)
    t_nwake = int(rec.get("t_next_wake_ns") or 0)
    if not (t_wake > 0 and t_slot > 0 and t_end >= t_slot and t_next > 0 and t_nwake > 0):
        return False
    if ev_class in URGENT_ACCEPT_REQUIRED_CLASSES:
        t_urg = int(rec.get("t_urgent_accepted_ns") or 0)
        if not (0 < t_urg <= t_end):
            return False
    return True


def load_jsonl(path: Path) -> tuple[dict[str, Any], dict[str, Any] | None, list[dict[str, Any]]]:
    """Load `meta`, optional `run_boundary`, and `ProbeRecord` rows from a JSONL file."""
    meta: dict[str, Any] = {}
    boundary: dict[str, Any] | None = None
    records: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as fp:
        for line_no, raw in enumerate(fp, 1):
            line = raw.strip()
            if not line:
                continue
            obj = json.loads(line)
            kind = obj.get("type")
            if kind == "meta":
                meta = obj
            elif kind == "run_boundary":
                boundary = obj
            else:
                if "release_seq" not in obj:
                    raise ValueError(f"{path}:{line_no}: expected ProbeRecord with release_seq")
                records.append(obj)
    return meta, boundary, records


def _extract_valid_boundary(
    label: str,
    boundary: dict[str, Any] | None,
    validity_issues: list[str],
    run_id_filter: str | None = None,
) -> tuple[str | None, str | None, int | None, int | None, int, int]:
    if not isinstance(boundary, dict):
        validity_issues.append(f"{label}: missing run_boundary header")
        return None, None, None, None, 0, 0
    run_id = boundary.get("run_id")
    load_tag = boundary.get("load_tag")
    seq_start = boundary.get("seq_start")
    seq_end = boundary.get("seq_end")
    drops_start = int(boundary.get("drops_start") or 0)
    evicted_start = int(boundary.get("store_evicted_start") or 0)

    if not isinstance(run_id, str) or not run_id.strip():
        validity_issues.append(f"{label}: run_boundary missing non-empty run_id")
        run_id = None
    elif run_id_filter is not None and run_id != run_id_filter:
        validity_issues.append(f"{label}: run_id {run_id!r} != expected {run_id_filter!r}")

    if not isinstance(load_tag, str) or not load_tag.strip():
        validity_issues.append(f"{label}: run_boundary missing non-empty load_tag")
        load_tag = None

    valid_seq = (
        isinstance(seq_start, int)
        and not isinstance(seq_start, bool)
        and isinstance(seq_end, int)
        and not isinstance(seq_end, bool)
        and seq_start >= 0
        and seq_end >= seq_start
    )
    if not valid_seq:
        validity_issues.append(f"{label}: run_boundary missing valid seq_start..seq_end")
        return run_id, load_tag, None, None, drops_start, evicted_start
    return run_id, load_tag, int(seq_start), int(seq_end), drops_start, evicted_start


def analyze_runs(
    runs: list[tuple[str, dict[str, Any], dict[str, Any] | None, list[dict[str, Any]]]],
    probe_overhead_us: float = 0.0,
    tail_spread_us_override: float | None = None,
    run_id_filter: str | None = None,
) -> dict[str, Any]:
    validity_issues: list[str] = []
    total_drops = 0
    total_store_evicted = 0
    total_records = 0
    filtered_out_of_boundary = 0
    excluded_feetech_proof = 0
    releases_ge_20ms = 0
    overrun_skips_total = 0
    next_wake_skips_total = 0
    unlinked_events = 0

    run_ids: list[str] = []
    load_tags: list[str] = []

    by_class: dict[str, list[dict[str, Any]]] = defaultdict(list)
    per_run_d_slack_min_ns: dict[str, list[int]] = defaultdict(list)

    # Shadow cost accumulators across normal releases
    shadow_runs = 0
    staging_total_us: list[float] = []
    staging_per_item_us: list[float] = []
    tap_total_us: list[float] = []
    tap_per_item_us: list[float] = []
    latch_total_us: list[float] = []
    latch_per_item_us: list[float] = []
    reducer_total_us: list[float] = []
    reducer_cpu_us: list[float] = []
    reducer_per_item_us: list[float] = []
    reducer_max_item_ns_values: list[int] = []
    shadow_combined_per_item_us: list[float] = []

    periods_ns: list[int] = []

    for label, meta, boundary, records in runs:
        run_id, load_tag, seq_start, seq_end, drops_start, evicted_start = _extract_valid_boundary(
            label, boundary, validity_issues, run_id_filter=run_id_filter
        )
        if run_id is not None:
            run_ids.append(run_id)
        if load_tag is not None:
            load_tags.append(load_tag)

        run_drops = max(0, int(meta.get("drops") or 0) - drops_start)
        run_evicted = max(0, int(meta.get("store_evicted") or 0) - evicted_start)
        total_drops += run_drops
        total_store_evicted += run_evicted
        run_class_d_min: dict[str, int] = {}

        for rec in records:
            seq = int(rec.get("release_seq") or 0)
            if seq_start is not None and seq_end is not None:
                if seq < seq_start or seq > seq_end:
                    filtered_out_of_boundary += 1
                    continue

            total_records += 1
            period_ns = int(rec.get("period_ns") or 0)
            if period_ns > 0:
                periods_ns.append(period_ns)
            t_wake = int(rec.get("t_wake_ns") or 0)
            t_end = int(rec.get("t_release_end_ns") or 0)
            t_next = int(rec.get("t_next_planned_ns") or 0)
            if t_end > 0 and t_wake > 0 and (t_end - t_wake) >= TWENTY_MS_NS:
                releases_ge_20ms += 1
            overrun_skips_total += int(rec.get("overrun_skipped") or 0)
            next_wake_skips_total += int(rec.get("next_wake_skipped") or 0)

            if is_feetech_shutdown_proof(rec):
                excluded_feetech_proof += 1
                continue

            ev_class = str(rec.get("event_class") or "periodic")
            by_class[ev_class].append(rec)

            if ev_class in STOP_CLASSES and not is_event_linked(ev_class, rec):
                unlinked_events += 1

            if t_end > 0 and t_next > 0 and t_wake > 0:
                d_ns = min(t_next, t_wake + TWENTY_MS_NS)
                d_slack_ns = d_ns - t_end
                prev_min = run_class_d_min.get(ev_class)
                if prev_min is None or d_slack_ns < prev_min:
                    run_class_d_min[ev_class] = d_slack_ns

            if rec.get("shadow_ran"):
                shadow_runs += 1
                st_ns = int(rec.get("shadow_staging_drain_ns") or 0)
                st_n = int(rec.get("shadow_staging_drain_items") or 0)
                if st_ns > 0 or st_n > 0:
                    staging_total_us.append(st_ns / 1000.0)
                    if st_n > 0:
                        staging_per_item_us.append((st_ns / st_n) / 1000.0)

                tp_ns = int(rec.get("shadow_tap_commit_ns") or 0)
                tp_n = int(rec.get("shadow_tap_commit_items") or 0)
                if tp_ns > 0 or tp_n > 0:
                    tap_total_us.append(tp_ns / 1000.0)
                    if tp_n > 0:
                        tap_per_item_us.append((tp_ns / tp_n) / 1000.0)

                la_ns = int(rec.get("shadow_latch_scan_ns") or 0)
                la_n = int(rec.get("shadow_latch_scan_items") or 0)
                if la_ns > 0 or la_n > 0:
                    latch_total_us.append(la_ns / 1000.0)
                    if la_n > 0:
                        latch_per_item_us.append((la_ns / la_n) / 1000.0)

                rd_ns = int(rec.get("shadow_reducer_ns") or 0)
                rd_cpu = int(rec.get("shadow_reducer_cpu_ns") or 0)
                rd_n = int(rec.get("shadow_reducer_items") or 0)
                rd_max = int(rec.get("shadow_reducer_max_item_ns") or 0)
                if rd_n > 0:
                    reducer_total_us.append(rd_ns / 1000.0)
                    reducer_cpu_us.append(rd_cpu / 1000.0)
                    reducer_per_item_us.append((rd_ns / rd_n) / 1000.0)
                    combined_ns = tp_ns + la_ns + rd_ns
                    shadow_combined_per_item_us.append((combined_ns / rd_n) / 1000.0)
                if rd_max > 0:
                    reducer_max_item_ns_values.append(rd_max)

        for ev_class, d_min in run_class_d_min.items():
            per_run_d_slack_min_ns[ev_class].append(d_min)

    if total_drops > 0:
        validity_issues.append(f"probe ring dropped {total_drops} record(s) in window")
    if total_store_evicted > 0:
        validity_issues.append(f"non-RT store evicted {total_store_evicted} record(s) in window")
    if releases_ge_20ms > 0:
        validity_issues.append(f"{releases_ge_20ms} release(s) reached >= 20 ms")
    if overrun_skips_total > 0 or next_wake_skips_total > 0:
        validity_issues.append(
            f"skipped releases observed (overrun={overrun_skips_total}, next_wake={next_wake_skips_total})"
        )
    if unlinked_events > 0:
        validity_issues.append(f"{unlinked_events} stop-class event(s) missing begin->finish linkage")

    # Measured per-item atomic max ONLY (never fall back to batch mean).
    if reducer_max_item_ns_values:
        max_atomic_unit_ns = max(reducer_max_item_ns_values)
        max_atomic_unit_us: float | None = round(max_atomic_unit_ns / 1000.0, 3)
    else:
        max_atomic_unit_ns = 0
        max_atomic_unit_us = None
        validity_issues.append("no measured per-item max shadow cost (shadow_reducer_max_item_ns)")

    valid = len(validity_issues) == 0

    nominal_period_ns = int(percentile([float(p) for p in periods_ns], 50.0) or TWENTY_MS_NS)
    base_reserve_ns = min(SIX_MS_NS, nominal_period_ns // 2)
    probe_overhead_ns = int(round(max(0.0, probe_overhead_us) * 1000.0))

    class_reports: dict[str, Any] = {}
    budgets: dict[str, Any] = {}

    for ev_class in ALL_CLASSES:
        recs = by_class.get(ev_class, [])
        urgent_to_tx_us: list[float] = []
        tx_to_end_us: list[float] = []
        slot_to_end_us: list[float] = []
        signed_slack_us: list[float] = []
        d_slack_us: list[float] = []
        next_wake_late_us: list[float] = []
        repeated_hold_count = 0
        tx_missing_count = 0
        tx_refused_count = 0
        skipped_after_total = 0

        for r in recs:
            if r.get("repeated_hold"):
                repeated_hold_count += 1
            tx_flags = int(r.get("tx_flags") or 0)
            if tx_flags & TX_MISSING:
                tx_missing_count += 1
            if tx_flags & TX_REFUSED:
                tx_refused_count += 1

            t_wake = int(r.get("t_wake_ns") or 0)
            t_urg = int(r.get("t_urgent_accepted_ns") or 0)
            t_tx = int(r.get("t_last_tx_done_ns") or 0)
            t_slot = int(r.get("t_slot_enter_ns") or 0)
            t_end = int(r.get("t_release_end_ns") or 0)
            t_next = int(r.get("t_next_planned_ns") or 0)
            t_nwake = int(r.get("t_next_wake_ns") or 0)

            if t_urg > 0 and t_tx >= t_urg:
                urgent_to_tx_us.append((t_tx - t_urg) / 1000.0)
            if t_tx > 0 and t_end >= t_tx:
                tx_to_end_us.append((t_end - t_tx) / 1000.0)
            if t_slot > 0 and t_end >= t_slot and not r.get("shadow_ran"):
                slot_to_end_us.append((t_end - t_slot) / 1000.0)
            if t_end > 0 and t_next > 0:
                signed_slack_us.append((t_next - t_end) / 1000.0)
                if t_wake > 0:
                    d_ns = min(t_next, t_wake + TWENTY_MS_NS)
                    d_slack_us.append((d_ns - t_end) / 1000.0)
            if t_nwake > 0 and t_next > 0:
                next_wake_late_us.append(max(0, t_nwake - t_next) / 1000.0)
            skipped_after_total += int(r.get("overrun_skipped") or 0) + int(r.get("next_wake_skipped") or 0)

        class_reports[ev_class] = {
            "count": len(recs),
            "sufficient_p99_samples": len(recs) >= 300,
            "repeated_hold_count": repeated_hold_count,
            "tx_missing_count": tx_missing_count,
            "tx_refused_count": tx_refused_count,
            "skipped_releases_after": skipped_after_total,
            "urgent_to_tx_us": latency_summary(urgent_to_tx_us),
            "tx_to_end_us": latency_summary(tx_to_end_us),
            "slot_to_end_tail_us": latency_summary(slot_to_end_us),
            "slack_us": slack_summary(signed_slack_us),
            "d_minus_end_us": slack_summary(d_slack_us),
            "next_wake_lateness_us": latency_summary(next_wake_late_us),
        }

        if ev_class in STOP_CLASSES:
            run_mins = per_run_d_slack_min_ns.get(ev_class, [])
            if tail_spread_us_override is not None:
                tail_spread_ns = int(round(max(0.0, tail_spread_us_override) * 1000.0))
            elif len(run_mins) >= 2:
                tail_spread_ns = max(run_mins) - min(run_mins)
            else:
                tail_spread_ns = 0

            reserve_ns = max(base_reserve_ns, probe_overhead_ns + tail_spread_ns)
            min_d_ns = int(round(min(d_slack_us) * 1000.0)) if d_slack_us else None
            if valid and min_d_ns is not None and max_atomic_unit_ns > 0:
                budget_ns = max(0, min_d_ns - reserve_ns)
                units = budget_ns // max_atomic_unit_ns
                evaluated = True
            else:
                budget_ns = 0
                units = 0
                evaluated = False

            budgets[ev_class] = {
                "evaluated": evaluated,
                "count": len(recs),
                "min_d_minus_end_us": round(min_d_ns / 1000.0, 3) if min_d_ns is not None else None,
                "base_reserve_us": round(base_reserve_ns / 1000.0, 3),
                "probe_overhead_us": round(probe_overhead_ns / 1000.0, 3),
                "tail_spread_us": round(tail_spread_ns / 1000.0, 3),
                "effective_reserve_us": round(reserve_ns / 1000.0, 3),
                "budget_us": round(budget_ns / 1000.0, 3),
                "max_atomic_unit_us": max_atomic_unit_us,
                "budget_units": int(units),
            }

    reducer_max_item_us = [v / 1000.0 for v in reducer_max_item_ns_values]
    return {
        "valid": valid,
        "validity_issues": validity_issues,
        "runs": len(runs),
        "run_ids": run_ids,
        "load_tags": load_tags,
        "total_records": total_records,
        "filtered_out_of_boundary": filtered_out_of_boundary,
        "excluded_feetech_shutdown_proof": excluded_feetech_proof,
        "drops": total_drops,
        "store_evicted": total_store_evicted,
        "unlinked_events": unlinked_events,
        "nominal_period_us": round(nominal_period_ns / 1000.0, 3),
        "releases_ge_20ms": releases_ge_20ms,
        "overrun_skips_total": overrun_skips_total,
        "next_wake_skips_total": next_wake_skips_total,
        "classes": class_reports,
        "shadow_costs_us": {
            "normal_shadow_releases": shadow_runs,
            "staging_drain_total": latency_summary(staging_total_us),
            "staging_drain_per_item": latency_summary(staging_per_item_us),
            "tap_commit_total": latency_summary(tap_total_us),
            "tap_commit_per_item": latency_summary(tap_per_item_us),
            "latch_scan_total": latency_summary(latch_total_us),
            "latch_scan_per_item": latency_summary(latch_per_item_us),
            "reducer_total": latency_summary(reducer_total_us),
            "reducer_cpu_total": latency_summary(reducer_cpu_us),
            "reducer_per_item": latency_summary(reducer_per_item_us),
            "reducer_max_item": latency_summary(reducer_max_item_us),
            "combined_per_item": latency_summary(shadow_combined_per_item_us),
        },
        "candidate_budgets": budgets,
    }


def format_text(report: dict[str, Any]) -> str:
    lines: list[str] = []
    lines.append(
        f"RT Probe Report | valid={report['valid']} runs={report['runs']} "
        f"records={report['total_records']} out_of_boundary={report['filtered_out_of_boundary']} "
        f"excluded_feetech_proof={report['excluded_feetech_shutdown_proof']} "
        f"drops={report['drops']} store_evicted={report['store_evicted']} "
        f"loads={report['load_tags']} period={report['nominal_period_us']:.1f} us"
    )
    if report["validity_issues"]:
        lines.append("VALIDITY ISSUES: " + "; ".join(report["validity_issues"]))
    lines.append("")
    lines.append("Per Event Class (us):")
    for cls in ALL_CLASSES:
        c = report["classes"][cls]
        if c["count"] == 0:
            continue
        utx = c["urgent_to_tx_us"]
        slk = c["slack_us"]
        tail = c["slot_to_end_tail_us"]
        lines.append(
            f"  {cls:20s} n={c['count']:5d} rep_hold={c['repeated_hold_count']:4d} "
            f"tx_miss={c['tx_missing_count']} tx_ref={c['tx_refused_count']} | "
            f"urg->tx p50={utx['p50']} p95={utx['p95']} p99={utx['p99']} max={utx['max']} | "
            f"slack min={slk['min']} p1={slk['p1']} p5={slk['p5']} p50={slk['p50']} nonpos={slk['non_positive_share']} | "
            f"tail p99={tail['p99']} max={tail['max']}"
        )
    sc = report["shadow_costs_us"]
    lines.append("")
    lines.append(f"Shadow Phase Costs on Normal Releases (n={sc['normal_shadow_releases']}, us):")
    for key in ("staging_drain_per_item", "tap_commit_per_item", "latch_scan_per_item", "reducer_per_item", "reducer_max_item", "combined_per_item"):
        s = sc[key]
        lines.append(f"  {key:24s} n={s['count']:5d} p50={s['p50']} p95={s['p95']} p99={s['p99']} max={s['max']}")
    lines.append("")
    lines.append("Candidate Budgets (D = min(next_planned, wake + 20ms)):")
    for cls in STOP_CLASSES:
        b = report["candidate_budgets"][cls]
        lines.append(
            f"  {cls:15s} eval={str(b['evaluated']):5s} n={b['count']:4d} "
            f"min(D-end)={b['min_d_minus_end_us']} us reserve={b['effective_reserve_us']} us "
            f"budget={b['budget_us']} us max_unit={b['max_atomic_unit_us']} us -> units={b['budget_units']}"
        )
    return "\n".join(lines)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Analyze PR4a-2 RT probe JSONL files and compute candidate budgets.")
    p.add_argument("jsonl", nargs="+", type=Path, help="One or more rt_probe.jsonl files (e.g. across loads/runs)")
    p.add_argument("--probe-overhead-us", type=float, default=0.0, help="Measured probe overhead (us)")
    p.add_argument("--tail-spread-us", type=float, default=None, help="Explicit run-to-run tail spread override (us)")
    p.add_argument("--run-id", default=None, help="Require every input file's run_boundary to match this run_id")
    p.add_argument("--json", action="store_true", help="Emit JSON report")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    runs = []
    for path in args.jsonl:
        meta, boundary, recs = load_jsonl(path)
        runs.append((str(path), meta, boundary, recs))
    report = analyze_runs(
        runs,
        probe_overhead_us=args.probe_overhead_us,
        tail_spread_us_override=args.tail_spread_us,
        run_id_filter=args.run_id,
    )
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(format_text(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
