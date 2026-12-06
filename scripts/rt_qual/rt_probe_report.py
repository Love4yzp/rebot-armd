#!/usr/bin/env python3
"""Analyzer for PR4a-2 RT probe JSONL dumps (`GET /api/v1/diagnostics/rt-probe`).

Computes codex item-1/item-3 quantities per event class:
  - urgent -> TX latency: p50 / p95 / p99 / max (us)
  - TX -> release end latency: p50 / p95 / p99 / max (us)
  - slot enter -> release end necessary tail: p50 / p95 / p99 / max (us)
  - signed slack (t_next_planned - t_release_end): min / p1 / p5 / p50 (us) and non-positive share
  - bounded slack D - end where D = min(t_next_planned, t_wake + 20 ms): min / p1 / p5 / p50
  - shadow phase costs and cost per item (p50 / p95 / p99 / max us) on normal releases
  - SPSC ring drops + non-RT store evictions
  - candidate shadow budget per stop-class event:
        D = min(t_next_planned, t_wake + 20 ms)
        reserve = max(min(6 ms, period / 2), probe_overhead + run_to_run_tail_spread)
        budget_ns = max(0, min_observed(D - end) - reserve)
        budget_units = floor(budget_ns / max_observed_atomic_shadow_unit_ns)
    excluding Feetech shutdown-proof releases.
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
ALL_CLASSES = ("periodic",) + STOP_CLASSES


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


def load_jsonl(path: Path) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    meta: dict[str, Any] = {}
    records: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as fp:
        for line_no, raw in enumerate(fp, 1):
            line = raw.strip()
            if not line:
                continue
            obj = json.loads(line)
            if obj.get("type") == "meta":
                meta = obj
            else:
                if "release_seq" not in obj:
                    raise ValueError(f"{path}:{line_no}: expected ProbeRecord with release_seq")
                records.append(obj)
    return meta, records


def analyze_runs(
    runs: list[tuple[str, dict[str, Any], list[dict[str, Any]]]],
    probe_overhead_us: float = 0.0,
    tail_spread_us_override: float | None = None,
) -> dict[str, Any]:
    total_drops = 0
    total_store_evicted = 0
    total_records = 0
    excluded_feetech_proof = 0
    releases_ge_20ms = 0
    overrun_skips_total = 0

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
    reducer_max_item_us: list[float] = []
    shadow_combined_per_item_us: list[float] = []

    periods_ns: list[int] = []

    for _label, meta, records in runs:
        total_drops += int(meta.get("drops") or 0)
        total_store_evicted += int(meta.get("store_evicted") or 0)
        run_class_d_min: dict[str, int] = {}

        for rec in records:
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

            if is_feetech_shutdown_proof(rec):
                excluded_feetech_proof += 1
                continue

            ev_class = str(rec.get("event_class") or "periodic")
            by_class[ev_class].append(rec)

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
                    reducer_max_item_us.append(rd_max / 1000.0)

        for ev_class, d_min in run_class_d_min.items():
            per_run_d_slack_min_ns[ev_class].append(d_min)

    nominal_period_ns = int(percentile([float(p) for p in periods_ns], 50.0) or TWENTY_MS_NS)
    base_reserve_ns = min(SIX_MS_NS, nominal_period_ns // 2)
    probe_overhead_ns = int(round(max(0.0, probe_overhead_us) * 1000.0))

    # Max observed atomic shadow work unit cost (ns)
    if reducer_max_item_us:
        max_atomic_unit_us = max(reducer_max_item_us)
    elif reducer_per_item_us:
        max_atomic_unit_us = max(reducer_per_item_us)
    else:
        max_atomic_unit_us = 0.0
    max_atomic_unit_ns = int(math.ceil(max_atomic_unit_us * 1000.0))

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
            if d_slack_us and total_drops == 0 and releases_ge_20ms == 0:
                min_d_ns = int(round(min(d_slack_us) * 1000.0))
                budget_ns = max(0, min_d_ns - reserve_ns)
                units = (budget_ns // max_atomic_unit_ns) if max_atomic_unit_ns > 0 else 0
                evaluated = True
            else:
                min_d_ns = int(round(min(d_slack_us) * 1000.0)) if d_slack_us else None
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
                "max_atomic_unit_us": round(max_atomic_unit_us, 3),
                "budget_units": int(units),
            }

    validity_issues: list[str] = []
    if total_drops > 0:
        validity_issues.append(f"probe ring dropped {total_drops} record(s)")
    if total_store_evicted > 0:
        validity_issues.append(f"non-RT store evicted {total_store_evicted} record(s)")
    if releases_ge_20ms > 0:
        validity_issues.append(f"{releases_ge_20ms} release(s) reached >= 20 ms")

    return {
        "valid": len(validity_issues) == 0,
        "validity_issues": validity_issues,
        "runs": len(runs),
        "total_records": total_records,
        "excluded_feetech_shutdown_proof": excluded_feetech_proof,
        "drops": total_drops,
        "store_evicted": total_store_evicted,
        "nominal_period_us": round(nominal_period_ns / 1000.0, 3),
        "releases_ge_20ms": releases_ge_20ms,
        "overrun_skips_total": overrun_skips_total,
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
        f"records={report['total_records']} excluded_feetech_proof={report['excluded_feetech_shutdown_proof']} "
        f"drops={report['drops']} store_evicted={report['store_evicted']} "
        f"period={report['nominal_period_us']:.1f} us"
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
            f"  {cls:15s} n={c['count']:5d} rep_hold={c['repeated_hold_count']:4d} "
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
    p.add_argument("--json", action="store_true", help="Emit JSON report")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    runs = []
    for path in args.jsonl:
        meta, recs = load_jsonl(path)
        runs.append((str(path), meta, recs))
    report = analyze_runs(
        runs,
        probe_overhead_us=args.probe_overhead_us,
        tail_spread_us_override=args.tail_spread_us,
    )
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(format_text(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
