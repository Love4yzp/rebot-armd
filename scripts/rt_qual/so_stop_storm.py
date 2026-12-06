#!/usr/bin/env python3
"""Office-Pi SO-ARM101 stop-storm scenario for PR4a-2 RT probe measurement (on `rebot.Arm`).

Targets armd over a loopback tunnel (`--host 127.0.0.1 --port 18852` by default).
`rebot.Arm` owns lease heartbeats, operator auth (`REBOT_OPERATOR_PIN` from env or one line on
non-tty stdin, never printed; `REBOT_ALLOW_INSECURE_OPERATOR_AUTH` only if set by caller),
terminal action matching, and park confirmation. Never clears faults; never kills processes.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import sys
import threading
import time
from collections import Counter
from pathlib import Path
from typing import Any

REQUIRED_PROFILE_ID, REQUIRED_DOF = "so_arm101", 6
J1_DELTA_RAD, LIMIT_MARGIN_RAD = 0.3, 0.02
STOP_PHASES_S = tuple(round(0.20 + 0.02 * i, 2) for i in range(21))  # 0.20 .. 0.60 s
DEFAULT_SDK_DIRS = ("~/a9/mv", "/home/harvest/project/rebot-companion")


def _ensure_rebot(sdk_dir: str | None = None) -> None:
    for raw in (sdk_dir, os.environ.get("REBOT_SDK_DIR"), *DEFAULT_SDK_DIRS):
        if raw and (Path(raw).expanduser() / "rebot").is_dir():
            p = str(Path(raw).expanduser())
            if p not in sys.path:
                sys.path.insert(0, p)
            return


def build_probe_blocks(total_cycles: int, mode: str, block_size: int) -> list[dict[str, Any]]:
    if block_size < 1 or mode not in ("on", "off", "interleave"):
        raise ValueError("invalid --block or --probe")
    if total_cycles <= 0:
        return []
    if mode != "interleave":
        return [{"block_index": 0, "probe_enabled": mode == "on", "cycles": total_cycles}]
    blocks, rem, idx = [], total_cycles, 0
    while rem > 0:
        n = min(block_size, rem)
        blocks.append({"block_index": idx, "probe_enabled": (idx % 2 == 1), "cycles": n})
        rem, idx = rem - n, idx + 1
    return blocks


def verify_preflight(schema: Any, state: Any) -> None:
    ft = getattr(schema, "feetech_joints", None)
    if getattr(schema, "profile_id", None) != REQUIRED_PROFILE_ID or getattr(schema, "dof", None) != REQUIRED_DOF:
        raise RuntimeError(f"refusing non-SO-ARM101 arm: profile_id={getattr(schema, 'profile_id', None)!r}, dof={getattr(schema, 'dof', None)!r}")
    if not isinstance(ft, list) or len(ft) != REQUIRED_DOF:
        raise RuntimeError("refusing arm schema without 6 feetech_joints")
    if getattr(state, "fault", None) is not None or getattr(state, "is_stopped", False) or getattr(state, "safety_state", None) != "Idle":
        raise RuntimeError(f"refusing start: safety_state={getattr(state, 'safety_state', None)!r}, fault={getattr(state, 'fault', None)!r}")


def _jog_target(positions: list[float], schema: Any) -> list[float]:
    q3 = list(positions)
    cand = q3[0] - J1_DELTA_RAD
    limits = getattr(schema, "limits", None) or []
    if limits:
        lo, hi = float(limits[0].min_position) + LIMIT_MARGIN_RAD, float(limits[0].max_position) - LIMIT_MARGIN_RAD
        cand = max(lo, min(hi, q3[0] + J1_DELTA_RAD if cand < lo else cand))
    q3[0] = cand
    return q3


_RECORD_LINES: list[str] = []


def _probe_meta(arm: Any) -> dict[str, Any]:
    # Drain with clear=1 so each fetch carries only records since the previous one: a growing
    # store (27 MB after 250 cycles) made armd serialise the whole JSONL on the device at every
    # block boundary, and the SDK lost its lease during one such fetch (2026-12-06 L1 run).
    res = arm.client.request("GET", "/api/v1/diagnostics/rt-probe", params={"clear": "1"}, timeout=30.0)
    res.raise_for_status()
    lines = res.text.splitlines() if res.text else []
    obj = json.loads(lines[0]) if lines else {}
    meta = obj if isinstance(obj, dict) and obj.get("type") == "meta" else {}
    _RECORD_LINES.extend(lines[1:] if meta else lines)
    return meta


def _set_rt_probe(arm: Any, enabled: bool) -> dict[str, Any]:
    res = arm.client.request("POST", "/api/v1/diagnostics/rt-probe", json={"enabled": bool(enabled)}, timeout=5.0)
    res.raise_for_status()
    return res.json()


def _is_stopped(exc: BaseException | None, action_failed_cls: type) -> bool:
    st = getattr(exc, "status", None)
    return isinstance(exc, action_failed_cls) and getattr(exc, "code", None) == "STOPPED" and (st is None or getattr(st, "state", None) in (None, "cancelled"))


def _run_jog_stop(arm: Any, target: list[float], phase_s: float) -> tuple[bool, BaseException | None]:
    jog_err: list[BaseException | None] = [None]

    def _jog() -> None:
        try:
            arm.move_joints(target)
        except BaseException as exc:  # noqa: BLE001
            jog_err[0] = exc

    t = threading.Thread(target=_jog, daemon=True)
    t.start()
    try:
        time.sleep(phase_s)
        arm.stop()
    finally:
        t.join(timeout=15.0)
    return t.is_alive(), jog_err[0]


def _save_diag(arm: Any, out_dir: Path, boundaries: list[dict[str, Any]]) -> None:
    try:
        (out_dir / "tick_final.json").write_text(json.dumps(arm.client.get_tick_stats(), indent=2) + "\n", encoding="utf-8")
        meta = _probe_meta(arm)
        prefix = "".join(json.dumps(b, separators=(",", ":")) + "\n" for b in boundaries)
        head = (json.dumps(meta, separators=(",", ":")) + "\n") if meta else ""
        body = "".join(line + "\n" for line in _RECORD_LINES)
        (out_dir / "rt_probe.jsonl").write_text(prefix + head + body, encoding="utf-8")
    except Exception:
        pass


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="SO-ARM101 stop-storm scenario on rebot.Arm.")
    for flags, kw in (
        (("--host",), {"default": "127.0.0.1"}),
        (("--port",), {"type": int, "default": 18852}),
        (("--sdk-dir",), {"default": None}),
        (("--cycles",), {"type": int, "default": 300}),
        (("--probe",), {"choices": ("on", "off", "interleave"), "default": "on"}),
        (("--block",), {"type": int, "default": 25}),
        (("--run-id",), {"default": None}),
        (("--load-tag",), {"default": "vision"}),
        (("--output-dir",), {"type": Path, "default": None}),
        (("--wait-s",), {"type": float, "default": 1.0}),
        (("--toggle-settle-s",), {"type": float, "default": 0.06}),
        (("--phase-scale",), {"type": float, "default": 1.0}),
    ):
        p.add_argument(*flags, **kw)
    return p.parse_args(argv)


def main(argv: list[str] | None = None, *, arm_cls: Any = None) -> int:
    args = parse_args(argv)
    if args.cycles < 0 or args.block < 1:
        print("Error: --cycles must be >= 0 and --block >= 1", file=sys.stderr)
        return 2
    _ensure_rebot(args.sdk_dir)
    _RECORD_LINES.clear()
    if not os.environ.get("REBOT_OPERATOR_PIN") and not sys.stdin.isatty():
        if pin := sys.stdin.readline().strip():
            os.environ["REBOT_OPERATOR_PIN"] = pin
    from rebot import Arm as SdkArm
    from rebot.errors import ActionFailed, ArmCommandRejected, ArmFaultError, LeaseError, RebotError

    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_id = args.run_id or f"so-stop-storm-{stamp}"
    out_dir = args.output_dir or Path(f"rt-probe-stop-storm-{stamp}")
    out_dir.mkdir(parents=True, exist_ok=True)
    block_plan = build_probe_blocks(args.cycles, args.probe, args.block)
    expected_on_blocks = [int(b["block_index"]) for b in block_plan if b["probe_enabled"]]

    boundaries: list[dict[str, Any]] = []
    outcomes: Counter[str] = Counter()
    stops_counted = cycles_attempted = global_cycle = 0
    stop_reason, park_error, final_st = "completed", None, None
    lease_lost = faulted = enabled = probe_touched = parked_ok = False

    def _note_fatal(exc: BaseException, *, is_park: bool = False) -> None:
        nonlocal lease_lost, faulted, stop_reason, park_error
        if is_park:
            park_error = str(exc)
        if isinstance(exc, LeaseError):
            lease_lost, stop_reason = True, f"lease_lost:{exc.code}"
        elif isinstance(exc, ArmFaultError):
            faulted, stop_reason = True, f"fault:{exc.code}"
        elif isinstance(exc, ArmCommandRejected):
            stop_reason = f"command_rejected:{exc.code}"
        elif is_park and stop_reason == "completed":
            stop_reason = f"park_failed:{getattr(exc, 'code', type(exc).__name__)}"

    try:
        with (arm_cls or SdkArm)(args.host, port=args.port, enable=False, park_on_exit=False) as arm:
            verify_preflight(arm.schema, arm.state())
            try:
                for blk in block_plan:
                    if stop_reason != "completed":
                        break
                    bidx, probe_on = int(blk["block_index"]), bool(blk["probe_enabled"])
                    _set_rt_probe(arm, probe_on)  # toggled at block boundaries while parked
                    probe_touched = True
                    if args.toggle_settle_s > 0:
                        time.sleep(args.toggle_settle_s)
                    seq_start = int(arm.client.get_tick_stats().get("releases_total") or 0) + 1
                    m0 = _probe_meta(arm)
                    drops_start, evict_start = int(m0.get("drops") or 0), int(m0.get("store_evicted") or 0)
                    session_id = int(m0.get("session_id") or 0) or None

                    arm.enable()
                    enabled = True
                    for _ in range(int(blk["cycles"])):
                        parked_ok = False
                        cycles_attempted += 1
                        arm.home()
                        phase_s = STOP_PHASES_S[global_cycle % len(STOP_PHASES_S)] * args.phase_scale
                        hung, exc = _run_jog_stop(arm, _jog_target(list(arm.state().positions), arm.schema), phase_s)
                        global_cycle += 1
                        if hung:
                            outcomes["jog_thread_timeout"] += 1
                            stop_reason = "jog_thread_timeout"
                            break
                        if _is_stopped(exc, ActionFailed):
                            stops_counted += 1
                            outcomes["STOPPED"] += 1
                        elif isinstance(exc, (LeaseError, ArmFaultError, ArmCommandRejected)):
                            _note_fatal(exc)
                            break
                        elif exc is None:
                            outcomes["completed_before_stop"] += 1
                        elif isinstance(exc, ActionFailed):
                            outcomes[f"action_failed:{exc.code}"] += 1
                        else:
                            raise exc
                        st = arm.state()
                        if st.is_stopped or st.fault is not None:
                            faulted, stop_reason = True, f"fault:{st.safety_state}"
                            break
                        if args.wait_s > 0:
                            time.sleep(args.wait_s)

                    if not lease_lost and not faulted:
                        try:
                            arm.park()
                            parked_ok = True
                        except RebotError as exc:
                            _note_fatal(exc, is_park=True)
                    if probe_on and args.toggle_settle_s > 0:
                        time.sleep(min(0.04, args.toggle_settle_s))
                    seq_end, m1 = int(arm.client.get_tick_stats().get("releases_total") or 0), _probe_meta(arm)
                    boundaries.append({
                        "type": "run_boundary", "run_id": run_id, "load_tag": args.load_tag,
                        "session_id": session_id or (int(m1.get("session_id") or 0) or None),
                        "block_id": bidx, "probe_enabled": probe_on, "expected_on_blocks": expected_on_blocks,
                        "seq_start": seq_start, "seq_end": seq_end,
                        "drops_start": drops_start, "drops_end": int(m1.get("drops") or 0),
                        "store_evicted_start": evict_start, "store_evicted_end": int(m1.get("store_evicted") or 0),
                    })
            except (LeaseError, ArmFaultError, ArmCommandRejected) as exc:
                _note_fatal(exc)
            except KeyboardInterrupt:
                stop_reason = "interrupted"
            finally:
                if enabled and not lease_lost and not faulted and not parked_ok:
                    try:
                        st_chk = arm.state()
                        if st_chk.is_stopped or st_chk.fault is not None:
                            faulted = True
                        else:
                            arm.park()
                            parked_ok = True
                    except BaseException as exc:  # noqa: BLE001
                        park_error = str(exc)
                if probe_touched:
                    try:
                        _set_rt_probe(arm, False)
                    except Exception:
                        pass
                _save_diag(arm, out_dir, boundaries)
                try:
                    final_st = arm.state()
                except Exception:
                    final_st = None
    except Exception as exc:
        print(f"Refusing to run: {exc}", file=sys.stderr)
        return 1

    park_confirmed = (parked_ok or not enabled) and park_error is None and final_st is not None and final_st.is_torqued is False and final_st.safety_state == "Idle" and final_st.fault is None and not final_st.is_stopped
    meta = {"run_id": run_id, "load_tag": args.load_tag, "cycles_requested": args.cycles, "cycles_attempted": cycles_attempted, "stops_counted": stops_counted, "outcomes": dict(outcomes), "stop_reason": stop_reason, "park_confirmed": park_confirmed, "park_error": park_error, "boundaries": boundaries}
    (out_dir / "run_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(meta, indent=2))
    return 0 if (stop_reason == "completed" and park_confirmed and not faulted and not lease_lost) else 1


if __name__ == "__main__":
    sys.exit(main())
