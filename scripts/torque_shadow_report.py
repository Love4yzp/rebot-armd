#!/usr/bin/env python3
"""Pull torque_shadow diagnostics and shadow blackbox over SSH-less HTTP (or local files)
and print a per-event-kind comparison coverage report.

Stdlib only. Per-kind status distinguishes:
  - agrees:             comparisons >= min_comparisons and unexplained == 0
  - observed_unchecked: events > 0, comparisons == 0, unexplained == 0 (never "agrees")
  - not_observed:       events == 0 and comparisons == 0
  - DIVERGED:           unexplained > 0
"""

from __future__ import annotations

import argparse
import collections
import json
import os
import sys
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

CANONICAL_EVENT_KINDS: Tuple[str, ...] = (
    "release",
    "transition_wake",
    "causal_sample",
    "write_hold",
    "write_motion",
    "write_enable",
    "write_disable_requested",
    "write_disable_protective",
    "write_other",
    "handshake_result",
    "enable_start",
    "enable_cancelled_pre_tx",
    "disable_request",
    "stop",
    "estop",
    "stop_fault",
    "stop_watchdog",
    "stop_lease_loss",
    "fault_clear",
    "thermal",
    "mit_ownership_change",
    "mode_verified",
    "timeout_readback",
    "motion_command",
    "serial_timeout",
    "grasp_state_update",
    "park_accepted",
    "park_settled",
    "panic",
    "process_exit",
    "bus_loss",
    "live_hold_checkpoint",
    "other",
)

COUNTER_FIELDS: Tuple[str, ...] = (
    "events",
    "comparisons",
    "unexplained",
    "reviewed_pr2",
    "coverage_gaps",
)


def http_get_json(url: str, timeout: float, bearer: Optional[str] = None) -> Dict[str, Any]:
    req = urllib.request.Request(url, headers={"Accept": "application/json"})
    if bearer:
        req.add_header("Authorization", f"Bearer {bearer}")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8")
    obj = json.loads(raw)
    if not isinstance(obj, dict):
        raise ValueError(f"{url}: expected JSON object")
    return obj


def load_diagnostics(args: argparse.Namespace) -> Dict[str, Any]:
    if args.diagnostics_file:
        data = json.loads(Path(args.diagnostics_file).read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError(f"{args.diagnostics_file}: expected JSON object")
        return data
    base = args.url.rstrip("/")
    return http_get_json(f"{base}/api/v1/diagnostics", args.timeout, args.token)


def extract_torque_shadow(diag: Dict[str, Any]) -> Dict[str, Any]:
    ts = diag.get("torque_shadow")
    if isinstance(ts, dict):
        return ts
    if "events_processed" in diag and "comparisons_total" in diag:
        return diag
    raise ValueError("diagnostics payload has no 'torque_shadow' object")


def parse_jsonl_lines(lines: Iterable[str]) -> List[Dict[str, Any]]:
    records: List[Dict[str, Any]] = []
    for line in lines:
        s = line.strip()
        if not s or not s.startswith("{"):
            continue
        try:
            obj = json.loads(s)
        except json.JSONDecodeError:
            continue
        if isinstance(obj, dict):
            records.append(obj)
    return records


def load_blackbox_records(args: argparse.Namespace) -> Tuple[List[Dict[str, Any]], str]:
    if args.blackbox_file:
        p = Path(args.blackbox_file)
        return parse_jsonl_lines(p.read_text(encoding="utf-8").splitlines()), str(p)

    if args.blackbox_dir:
        d = Path(args.blackbox_dir)
        records: List[Dict[str, Any]] = []
        used: List[str] = []
        for suffix in (".2", ".1", ""):
            cand = d / f"bb_shadow.jsonl{suffix}"
            if cand.is_file():
                used.append(cand.name)
                records.extend(parse_jsonl_lines(cand.read_text(encoding="utf-8").splitlines()))
        return records, f"{d} ({', '.join(used) if used else 'none'})"

    if args.diagnostics_file:
        return [], "none (offline diagnostics only)"

    base = args.url.rstrip("/")
    params: Dict[str, str] = {}
    if args.prev:
        params["prev"] = "1"
    if args.all_boots:
        params["all_boots"] = "1"
    qs = f"?{urllib.parse.urlencode(params)}" if params else ""
    shadow_url = f"{base}/api/v1/diagnostics/shadow-blackbox{qs}"
    try:
        body = http_get_json(shadow_url, args.timeout, args.token)
        recs = body.get("records")
        if isinstance(recs, list):
            return [r for r in recs if isinstance(r, dict)], shadow_url
    except urllib.error.HTTPError as exc:
        if exc.code != 404:
            raise
    # Graceful fallback for older daemons without /shadow-blackbox.
    fallback_url = f"{base}/api/v1/diagnostics/blackbox?seconds={args.blackbox_seconds}" + (
        "&prev=1" if args.prev else ""
    )
    try:
        body = http_get_json(fallback_url, args.timeout, args.token)
        recs = body.get("records")
        if isinstance(recs, list):
            return [r for r in recs if isinstance(r, dict)], f"{fallback_url} (compact fallback)"
    except urllib.error.URLError:
        pass
    return [], "unavailable"


def normalize_kind_counts(ts: Dict[str, Any]) -> Dict[str, Dict[str, int]]:
    raw = ts.get("comparisons_by_kind")
    if not isinstance(raw, dict):
        raw = {}
    all_keys = list(CANONICAL_EVENT_KINDS)
    for k in sorted(raw.keys()):
        if k not in all_keys:
            all_keys.append(k)
    out: Dict[str, Dict[str, int]] = {}
    for k in all_keys:
        entry = raw.get(k) if isinstance(raw.get(k), dict) else {}
        out[k] = {f: int(entry.get(f, 0) or 0) for f in COUNTER_FIELDS}
    return out


def extract_start_identity(diag: Dict[str, Any]) -> Tuple[Optional[str], Optional[int]]:
    boot_id_raw = diag.get("boot_id")
    boot_id = str(boot_id_raw).strip() if isinstance(boot_id_raw, (str, int)) and str(boot_id_raw).strip() else None
    boot_raw = diag.get("boot")
    boot = int(boot_raw) if isinstance(boot_raw, int) and not isinstance(boot_raw, bool) else None
    return boot_id, boot


def verify_same_boot_identity(cur_diag: Dict[str, Any], base_diag: Dict[str, Any]) -> None:
    cur_bid, cur_boot = extract_start_identity(cur_diag)
    base_bid, base_boot = extract_start_identity(base_diag)
    cur_has_id = cur_bid is not None or (cur_boot is not None and cur_boot > 0)
    base_has_id = base_bid is not None or (base_boot is not None and base_boot > 0)
    if not cur_has_id or not base_has_id:
        raise ValueError(
            "cannot subtract baseline: missing boot_id / armd start identity "
            f"(baseline boot_id={base_bid!r} boot={base_boot!r}, "
            f"current boot_id={cur_bid!r} boot={cur_boot!r})"
        )
    if cur_bid is not None or base_bid is not None:
        if cur_bid != base_bid:
            raise ValueError(
                f"baseline boot_id mismatch: baseline={base_bid!r} != current={cur_bid!r} "
                "(refusing to diff across different armd starts)"
            )
    if cur_boot is not None and base_boot is not None and cur_boot != base_boot:
        raise ValueError(
            f"baseline boot mismatch: baseline={base_boot} != current={cur_boot} "
            "(refusing to diff across different armd starts)"
        )


def subtract_baseline(
    cur: Dict[str, Dict[str, int]],
    base: Dict[str, Dict[str, int]],
    cur_raw_keys: Optional[Iterable[str]] = None,
    base_raw_keys: Optional[Iterable[str]] = None,
) -> Dict[str, Dict[str, int]]:
    if cur_raw_keys is not None and base_raw_keys is not None:
        base_only_raw = sorted(set(base_raw_keys) - set(cur_raw_keys))
        if base_only_raw:
            raise ValueError(
                f"baseline-only event kinds missing from current snapshot: {base_only_raw}"
            )
    union_keys = list(dict.fromkeys(list(cur.keys()) + list(base.keys())))
    out: Dict[str, Dict[str, int]] = {}
    for k in union_keys:
        if k not in cur:
            raise ValueError(
                f"baseline-only event kind {k!r} missing from current snapshot"
            )
        vals = cur[k]
        bvals = base.get(k, {})
        row: Dict[str, int] = {}
        for f in COUNTER_FIELDS:
            b = int(bvals.get(f, 0) or 0)
            delta = vals[f] - b
            if delta < 0:
                raise ValueError(
                    f"negative delta for {k}.{f}: current={vals[f]} < baseline={b} "
                    "(counters regressed; refusing to clamp)"
                )
            row[f] = delta
        out[k] = row
    return out


def subtract_top_level(cur_ts: Dict[str, Any], base_ts: Dict[str, Any]) -> Tuple[int, int, int]:
    res: List[int] = []
    for field in ("events_processed", "comparisons_total", "unexplained_divergences_total"):
        c = int(cur_ts.get(field, 0) or 0)
        b = int(base_ts.get(field, 0) or 0)
        delta = c - b
        if delta < 0:
            raise ValueError(
                f"negative delta for torque_shadow.{field}: current={c} < baseline={b} "
                "(counters regressed; refusing to clamp)"
            )
        res.append(delta)
    return res[0], res[1], res[2]


def kind_status(counts: Dict[str, int], min_comparisons: int) -> str:
    if counts["unexplained"] > 0:
        return "DIVERGED"
    if counts["comparisons"] == 0:
        if counts["events"] > 0:
            return "observed_unchecked"
        return "not_observed"
    if counts["comparisons"] < min_comparisons:
        return f"insufficient (<{min_comparisons})"
    return "agrees"


def detail_prefix(detail: Any, max_len: int = 72) -> str:
    if not isinstance(detail, str) or not detail:
        return ""
    head = detail.split("(", 1)[0].split("event=", 1)[0].strip()
    if not head:
        head = detail.strip()
    return head[:max_len]


def summarize_blackbox(records: List[Dict[str, Any]]) -> Dict[str, Any]:
    div_groups: Dict[Tuple[str, str, str, str, str], int] = collections.Counter()
    overflow_count = 0
    summary_count = 0
    compact_unverifiable = 0
    compact_max_d = 0
    for rec in records:
        if rec.get("kind") == "torque_shadow":
            ev = rec.get("event")
            if ev == "divergence":
                key = (
                    str(rec.get("event_kind") or "-"),
                    str(rec.get("category") or "-"),
                    str(rec.get("reviewed_pr2") or "-"),
                    str(rec.get("coverage_gap") or "-"),
                    detail_prefix(rec.get("detail")),
                )
                div_groups[key] += 1
            elif ev == "overflow":
                overflow_count += 1
            elif ev == "summary":
                summary_count += 1
        elif isinstance(rec.get("torque_shadow"), dict):
            compact = rec["torque_shadow"]
            if compact.get("u"):
                compact_unverifiable += 1
            compact_max_d = max(compact_max_d, int(compact.get("d", 0) or 0))
    grouped = [
        {
            "event_kind": k[0],
            "category": k[1],
            "reviewed_pr2": k[2],
            "coverage_gap": k[3],
            "detail_prefix": k[4],
            "count": n,
        }
        for k, n in sorted(div_groups.items(), key=lambda kv: (-kv[1], kv[0]))
    ]
    return {
        "total_records": len(records),
        "overflow_events": overflow_count,
        "summary_events": summary_count,
        "compact_unverifiable_ticks": compact_unverifiable,
        "compact_max_unexplained": compact_max_d,
        "divergence_groups": grouped,
    }


def render_table(
    ts: Dict[str, Any],
    by_kind: Dict[str, Dict[str, int]],
    bb_summary: Dict[str, Any],
    bb_source: str,
    min_comparisons: int,
    show_all: bool,
    totals: Tuple[int, int, int],
    boot_id: Optional[str],
    boot: Optional[int],
) -> str:
    ring = ts.get("ring") if isinstance(ts.get("ring"), dict) else {}
    events_total, comparisons_total, unexplained_total = totals
    lines: List[str] = []
    lines.append("Torque Shadow Coverage Report")
    lines.append(
        f"  enabled={ts.get('enabled')} owner={ts.get('owner')} "
        f"boot_id={boot_id or '-'} boot={boot if boot is not None else '-'} "
        f"events={events_total} comparisons={comparisons_total} "
        f"unexplained={unexplained_total}"
    )
    lines.append(
        f"  interval_unverifiable={ring.get('interval_unverifiable', False)} "
        f"tail_unverifiable={ring.get('tail_unverifiable', False)} "
        f"ring_dropped={ring.get('ring_dropped_records', 0)} "
        f"staging_dropped={ring.get('staging_dropped_records', 0)} "
        f"driver_staging_undrained_at_exit={ring.get('driver_staging_undrained_at_exit', 0)} "
        f"short_staging_drain_dropped={ring.get('short_staging_drain_dropped', 0)} "
        f"short_staging_drain_events={ring.get('short_staging_drain_events', 0)} "
        f"bb_written={ring.get('blackbox_written', 0)} bb_dropped={ring.get('blackbox_dropped', 0)}"
    )
    lines.append(f"  blackbox_source={bb_source} (records={bb_summary['total_records']})")
    lines.append("")

    header = (
        f"{'event_kind':<26} {'events':>8} {'comp':>8} {'unexpl':>8} "
        f"{'rev_pr2':>8} {'gaps':>8}  status"
    )
    lines.append(header)
    lines.append("-" * len(header))

    agreed_kinds = 0
    unchecked_kinds = 0
    not_observed_kinds = 0
    diverged_kinds = 0
    insufficient_kinds = 0

    for k, c in by_kind.items():
        st = kind_status(c, min_comparisons)
        if st == "agrees":
            agreed_kinds += 1
        elif st == "observed_unchecked":
            unchecked_kinds += 1
        elif st == "not_observed":
            not_observed_kinds += 1
        elif st == "DIVERGED":
            diverged_kinds += 1
        else:
            insufficient_kinds += 1
        if not show_all and c["events"] == 0 and c["comparisons"] == 0:
            continue
        lines.append(
            f"{k:<26} {c['events']:>8} {c['comparisons']:>8} {c['unexplained']:>8} "
            f"{c['reviewed_pr2']:>8} {c['coverage_gaps']:>8}  {st}"
        )

    lines.append("")
    lines.append(
        f"Summary: agrees={agreed_kinds} observed_unchecked={unchecked_kinds} "
        f"not_observed={not_observed_kinds} diverged={diverged_kinds} "
        f"insufficient={insufficient_kinds} total={len(by_kind)} "
        f"(min_comparisons={min_comparisons})"
    )

    if bb_summary["overflow_events"] or bb_summary["divergence_groups"]:
        lines.append("")
        lines.append(
            f"Blackbox: overflows={bb_summary['overflow_events']} "
            f"summaries={bb_summary['summary_events']} "
            f"divergence_groups={len(bb_summary['divergence_groups'])}"
        )
        for g in bb_summary["divergence_groups"]:
            lines.append(
                f"  x{g['count']:<5} kind={g['event_kind']} cat={g['category']} "
                f"pr2={g['reviewed_pr2']} gap={g['coverage_gap']} detail={g['detail_prefix']!r}"
            )
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Summarise rebot-armd torque_shadow diagnostics and blackbox per event kind."
    )
    p.add_argument(
        "--url",
        default="http://127.0.0.1:8765",
        help="Base HTTP URL of armd (default: http://127.0.0.1:8765)",
    )
    p.add_argument("--token", default=None, help="Optional operator Bearer token")
    p.add_argument("--timeout", type=float, default=10.0, help="HTTP timeout seconds")
    p.add_argument("--diagnostics-file", default=None, help="Read diagnostics JSON from file")
    p.add_argument("--blackbox-file", default=None, help="Read bb_shadow.jsonl from file")
    p.add_argument("--blackbox-dir", default=None, help="Read bb_shadow.jsonl* from directory")
    p.add_argument("--prev", action="store_true", help="Query previous boot blackbox")
    p.add_argument("--all-boots", action="store_true", help="Query all retained boots in shadow-blackbox")
    p.add_argument("--blackbox-seconds", type=int, default=3600, help="Fallback blackbox window seconds")
    p.add_argument("--baseline-file", default=None, help="Subtract a saved baseline diagnostics JSON")
    p.add_argument("--save-baseline", default=None, help="Save fetched diagnostics JSON to file")
    p.add_argument(
        "--force",
        action="store_true",
        help="Allow --save-baseline to overwrite an existing file",
    )
    p.add_argument(
        "--min-comparisons",
        type=int,
        default=1,
        help="Minimum comparisons per kind required before reporting 'agrees' (default: 1)",
    )
    p.add_argument(
        "--observed-only",
        action="store_true",
        help="Hide kinds with 0 events and 0 comparisons from the text table",
    )
    p.add_argument("--json", action="store_true", help="Emit JSON report instead of text table")
    p.add_argument(
        "--strict",
        action="store_true",
        help="Exit non-zero if shadow is disabled, interval_unverifiable is true, or unexplained > 0",
    )
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.min_comparisons < 1:
        print("error: --min-comparisons must be >= 1", file=sys.stderr)
        return 2

    try:
        diag = load_diagnostics(args)
        ts = extract_torque_shadow(diag)
        boot_id, boot = extract_start_identity(diag)
        if args.save_baseline:
            save_path = Path(args.save_baseline)
            flags = os.O_WRONLY | os.O_CREAT | (os.O_TRUNC if args.force else os.O_EXCL)
            try:
                fd = os.open(str(save_path), flags, 0o644)
            except FileExistsError:
                raise ValueError(
                    f"baseline file already exists: {save_path} (pass --force to overwrite)"
                ) from None
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                fh.write(json.dumps(diag, indent=2) + "\n")
        by_kind = normalize_kind_counts(ts)
        totals = (
            int(ts.get("events_processed", 0) or 0),
            int(ts.get("comparisons_total", 0) or 0),
            int(ts.get("unexplained_divergences_total", 0) or 0),
        )
        if args.baseline_file:
            base_diag = json.loads(Path(args.baseline_file).read_text(encoding="utf-8"))
            if not isinstance(base_diag, dict):
                raise ValueError(f"{args.baseline_file}: expected JSON object")
            verify_same_boot_identity(diag, base_diag)
            base_ts = extract_torque_shadow(base_diag)
            cur_raw = ts.get("comparisons_by_kind") if isinstance(ts.get("comparisons_by_kind"), dict) else {}
            base_raw = base_ts.get("comparisons_by_kind") if isinstance(base_ts.get("comparisons_by_kind"), dict) else {}
            by_kind = subtract_baseline(
                by_kind,
                normalize_kind_counts(base_ts),
                cur_raw_keys=cur_raw.keys(),
                base_raw_keys=base_raw.keys(),
            )
            totals = subtract_top_level(ts, base_ts)
        bb_records, bb_source = load_blackbox_records(args)
    except (OSError, ValueError, urllib.error.URLError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    bb_summary = summarize_blackbox(bb_records)
    ring = ts.get("ring") if isinstance(ts.get("ring"), dict) else {}
    enabled = bool(ts.get("enabled", False))
    tail_unverifiable = bool(ring.get("tail_unverifiable", False))
    unverifiable = bool(ring.get("interval_unverifiable", False)) or tail_unverifiable
    driver_staging_undrained_at_exit = int(ring.get("driver_staging_undrained_at_exit", 0) or 0)
    short_staging_drain_dropped = int(ring.get("short_staging_drain_dropped", 0) or 0)
    short_staging_drain_events = int(ring.get("short_staging_drain_events", 0) or 0)
    events_total, comparisons_total, unexplained = totals

    if args.json:
        per_kind_out = {
            k: {**c, "status": kind_status(c, args.min_comparisons)}
            for k, c in by_kind.items()
        }
        status_counts = collections.Counter(v["status"] for v in per_kind_out.values())
        payload = {
            "enabled": enabled,
            "owner": ts.get("owner"),
            "boot_id": boot_id,
            "boot": boot,
            "events_processed": events_total,
            "comparisons_total": comparisons_total,
            "unexplained_divergences_total": unexplained,
            "interval_unverifiable": unverifiable,
            "tail_unverifiable": tail_unverifiable,
            "driver_staging_undrained_at_exit": driver_staging_undrained_at_exit,
            "short_staging_drain_dropped": short_staging_drain_dropped,
            "short_staging_drain_events": short_staging_drain_events,
            "ring": ring,
            "min_comparisons": args.min_comparisons,
            "summary": {
                "agrees": status_counts.get("agrees", 0),
                "observed_unchecked": status_counts.get("observed_unchecked", 0),
                "not_observed": status_counts.get("not_observed", 0),
                "diverged": status_counts.get("DIVERGED", 0),
                "total": len(per_kind_out),
            },
            "per_kind": per_kind_out,
            "blackbox_source": bb_source,
            "blackbox": bb_summary,
        }
        print(json.dumps(payload, indent=2))
    else:
        print(
            render_table(
                ts,
                by_kind,
                bb_summary,
                bb_source,
                args.min_comparisons,
                show_all=not args.observed_only,
                totals=totals,
                boot_id=boot_id,
                boot=boot,
            )
        )

    if args.strict and (not enabled or unverifiable or unexplained > 0):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
