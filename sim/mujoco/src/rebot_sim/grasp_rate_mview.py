"""Multiview evidence trial step and paired-region loading for `rebot_sim.grasp_rate`."""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

from rebot_sim.grasp_rate import http_json

# Fast, high-accuracy sim multiview parameters (matching perf/mview-timing: 3-view orbit,
# stillness gate only, return_to_start=True so armd publishes measurement_ref).
MVIEW_VIEWS = 3
MVIEW_BASELINE_M = 0.08
MVIEW_SPEED_SCALE = 0.5
MVIEW_SETTLE_DWELL_S = 0.0


def load_regions_from_json(path: Path | None) -> dict[str, dict[str, Any]] | None:
    """Load `reachable_regions` from an existing benchmark JSON (e.g. baseline results-2)."""
    if path is None or not path.exists():
        return None
    data = json.loads(path.read_text())
    regs = data.get("meta", {}).get("reachable_regions")
    return regs if isinstance(regs, dict) and regs else None


def trigger_detection(
    base_url: str,
    label: str,
    retries: int = 3,
) -> tuple[dict[str, Any] | None, dict[str, Any] | None]:
    """Trigger YOLO once via armd proxy and return `(det_frame, best_det_match)`."""
    for _ in range(retries):
        status, det = http_json(
            base_url + "/api/v1/detection/trigger?wait_ms=2000",
            {"pipelines": ["yolo"]},
            timeout=10.0,
        )
        if status == 200:
            matches = [d for d in det.get("detections") or [] if d.get("class_name") == label]
            if matches:
                best = max(matches, key=lambda item: item.get("pixels", 0))
                return det, best
        time.sleep(0.1)
    return None, None


def det_to_box_norm(det_match: dict[str, Any]) -> list[float]:
    return [
        min(1.0, max(0.0, float(v)))
        for v in (
            det_match["x"] - det_match["w"] / 2.0,
            det_match["y"] - det_match["h"] / 2.0,
            det_match["x"] + det_match["w"] / 2.0,
            det_match["y"] + det_match["h"] / 2.0,
        )
    ]


def acquire_multiview_evidence(
    rig: Any,
    label: str,
    det_frame: dict[str, Any],
    box: list[float],
) -> tuple[str | None, dict[str, Any] | None, dict[str, Any] | None, str | None, str | None]:
    """Run `/api/v1/action/measure_multiview` with `return_to_start=True`, obtain `measurement_ref`,
    and capture a fresh settled detection at the return pose.

    Returns `(measurement_ref, fresh_det_frame, fresh_det_match, error_code, error_note)`.
    """
    mv_body = {
        "label": label,
        "target": {"box_norm": box, "frame_id": det_frame["frame_id"]},
        "views": MVIEW_VIEWS,
        "baseline_m": MVIEW_BASELINE_M,
        "speed_scale": MVIEW_SPEED_SCALE,
        "settle_dwell_s": MVIEW_SETTLE_DWELL_S,
        "motion": "orbit",
        "axes": "x",
        "return_to_start": True,
    }
    ack = rig.client.send_command("/api/v1/action/measure_multiview", mv_body, timeout=15.0)
    if ack["type"] != "command_ack":
        code = f"MVIEW_{ack.get('code', 'REJECTED')}"
        return None, None, None, code, f"measure_multiview rejected: {ack.get('message')}"
    rec = rig.client.wait_action(ack["action_id"], timeout=60.0)
    if rec.get("state") != "done":
        code = f"MVIEW_{rec.get('code', rec.get('state', 'FAILED'))}"
        return None, None, None, code, f"measure_multiview failed: {rec.get('message')}"
    meas = rec.get("measurement") if isinstance(rec.get("measurement"), dict) else {}
    mref = meas.get("measurement_ref")
    if not isinstance(mref, str) or not mref:
        reason = meas.get("measurement_ref_reason") or meas.get("why") or "no_measurement_ref"
        return None, None, None, "MVIEW_NO_REF", f"measure_multiview produced no measurement_ref: {reason}"

    time.sleep(0.15)
    fresh_frame, fresh_match = trigger_detection(rig.client.base, label, retries=3)
    if fresh_frame is None or fresh_match is None:
        return mref, None, None, "MVIEW_POST_NOT_DETECTED", f"no fresh detection for {label!r} after multiview return"
    return mref, fresh_frame, fresh_match, None, None
