#!/usr/bin/env python3
"""Office-Pi stop-storm scenario for PR4a-2 RT probe measurement (stdlib only).

Drives N cycles of:
    short joint move -> urgent /api/v1/motion/stop mid-motion (varied phase) -> 1 s wait
with `--probe on|off|interleave` runtime toggling via `POST /api/v1/diagnostics/rt-probe`
(blocks of `--block` cycles alternating off/on in interleave mode, default 25).
Captures before/after `GET /api/v1/diagnostics/tick` snapshots and cumulative counter deltas
per block, parks the arm via `/api/v1/motion/unload`, and fetches `/api/v1/diagnostics/rt-probe`
and `/api/v1/diagnostics/tick` into `--output-dir`.

Safety & auth invariants:
  - Refuses to start if the arm has any active fault or safety_state != "Idle".
  - NEVER clears faults (never calls /api/v1/safety/clear_fault).
  - Stops immediately on any fault/E-stop detected during the run, still collects diagnostics.
  - Parks the arm (/api/v1/motion/unload) at the end of a clean run before releasing the lease.
  - Reads operator PIN ONLY from env `REBOT_OPERATOR_PIN` and NEVER prints or persists it.
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import json
import os
import select
import signal
import socket
import struct
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
DEFAULT_J1_DELTA_RAD = 0.12
MAX_J1_DELTA_RAD = 0.30
HEARTBEAT_INTERVAL_S = 0.12
OPERATOR_PIN_ENV = "REBOT_OPERATOR_PIN"

CUMULATIVE_TICK_COUNTERS = (
    "releases_started",
    "releases_total",
    "releases_over_10ms",
    "releases_over_15ms",
    "releases_over_20ms",
    "wake_lateness_over_1ms",
    "wake_lateness_over_5ms",
    "wake_lateness_over_10ms",
    "skipped_releases",
    "diag_dropped",
    "late_count",
    "since_boot_ticks",
)


def utc_stamp() -> str:
    return dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def http_get_bytes(
    base_url: str,
    path: str,
    token: str | None = None,
    timeout: float = 10.0,
) -> tuple[bytes, dict[str, str]]:
    url = base_url.rstrip("/") + path
    headers: dict[str, str] = {}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    req = urllib.request.Request(url, headers=headers, method="GET")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        hdrs = {k.lower(): v for k, v in resp.headers.items()}
        return resp.read(), hdrs


def http_get_json(base_url: str, path: str, token: str | None = None, timeout: float = 10.0) -> Any:
    raw, _ = http_get_bytes(base_url, path, token=token, timeout=timeout)
    return json.loads(raw.decode("utf-8"))


def http_post_json(
    base_url: str,
    path: str,
    payload: dict[str, Any],
    token: str | None = None,
    timeout: float = 10.0,
) -> Any:
    url = base_url.rstrip("/") + path
    headers = {"Content-Type": "application/json"}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers=headers, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def unlock_operator_from_env(base_url: str) -> str | None:
    """Unlock operator session using env REBOT_OPERATOR_PIN only. Never prints the PIN."""
    pin = os.environ.get(OPERATOR_PIN_ENV, "")
    enforced = False
    try:
        auth_status = http_get_json(base_url, "/api/v1/auth/status", timeout=5.0)
        enforced = bool(auth_status.get("enforced"))
    except Exception:
        enforced = False

    if not pin:
        if enforced:
            raise RuntimeError(
                f"Operator auth is enforced on {base_url}; set {OPERATOR_PIN_ENV} in the environment."
            )
        return None

    try:
        resp = http_post_json(base_url, "/api/v1/auth/unlock", {"pin": pin}, timeout=5.0)
    except urllib.error.HTTPError as exc:
        raise RuntimeError(f"Operator unlock failed with HTTP {exc.code}") from None
    except Exception as exc:
        raise RuntimeError(f"Operator unlock request failed: {type(exc).__name__}") from None

    tok = resp.get("token")
    return str(tok) if isinstance(tok, str) and tok else None


def build_probe_blocks(total_cycles: int, mode: str, block_size: int) -> list[dict[str, Any]]:
    """Plan alternating or single-mode probe blocks covering `total_cycles`."""
    if block_size < 1:
        raise ValueError("--block must be >= 1")
    if mode not in ("on", "off", "interleave"):
        raise ValueError(f"unsupported --probe mode: {mode!r}")
    if total_cycles <= 0:
        return []
    if mode == "on":
        return [{"block_index": 0, "probe_enabled": True, "cycles": total_cycles}]
    if mode == "off":
        return [{"block_index": 0, "probe_enabled": False, "cycles": total_cycles}]

    blocks: list[dict[str, Any]] = []
    remaining = total_cycles
    idx = 0
    while remaining > 0:
        n = min(block_size, remaining)
        # Alternate off (baseline) then on (probed) across blocks.
        blocks.append({
            "block_index": idx,
            "probe_enabled": (idx % 2 == 1),
            "cycles": n,
        })
        remaining -= n
        idx += 1
    return blocks


def summarize_tick_block(
    tick_before: dict[str, Any] | None,
    tick_after: dict[str, Any] | None,
) -> dict[str, Any]:
    """Compute cumulative counter deltas when available, plus window stats for a block."""
    deltas: dict[str, int] = {}
    if isinstance(tick_before, dict) and isinstance(tick_after, dict):
        for key in CUMULATIVE_TICK_COUNTERS:
            b = tick_before.get(key)
            a = tick_after.get(key)
            if (
                isinstance(b, int)
                and not isinstance(b, bool)
                and isinstance(a, int)
                and not isinstance(a, bool)
            ):
                deltas[key] = a - b

    window_stats: dict[str, Any] = {}
    if isinstance(tick_after, dict):
        for key in (
            "window",
            "rt_probe",
            "release_us",
            "wake_lateness_us",
            "tick_us",
            "period_us",
            "release_us_max_ever",
            "wake_late_max_ever",
        ):
            if key in tick_after:
                window_stats[key] = tick_after[key]

    return {
        "has_cumulative_deltas": len(deltas) > 0,
        "deltas": deltas,
        "window_stats": window_stats,
    }


def extract_safety_and_fault(obs: dict[str, Any]) -> tuple[str, Any]:
    raw_state = obs.get("safety_state")
    if isinstance(raw_state, dict):
        state = next(iter(raw_state.keys()), str(raw_state))
    elif raw_state is None:
        state = "Unknown"
    else:
        state = str(raw_state)
    fault = obs.get("fault")
    if fault is None and state in ("Fault", "EStop", "E_STOP", "FAULT"):
        fault = f"safety_state={state}"
    return state, fault


class SimpleWsClient:
    """Minimal RFC 6455 text WebSocket client over stdlib socket (zero external deps)."""

    def __init__(self, base_url: str, path: str = "/api/v1/ws", timeout: float = 5.0) -> None:
        parsed = urllib.parse.urlparse(base_url)
        host = parsed.hostname or "127.0.0.1"
        port = parsed.port or (443 if parsed.scheme == "https" else 80)
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.settimeout(timeout)
        self._buf = bytearray()

        key = base64.b64encode(os.urandom(16)).decode("ascii")
        origin = f"{parsed.scheme or 'http'}://{host}:{port}"
        req = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            f"Origin: {origin}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self._sock.sendall(req.encode("ascii"))

        header_end = -1
        while header_end < 0:
            chunk = self._sock.recv(4096)
            if not chunk:
                raise RuntimeError("WebSocket handshake closed unexpectedly")
            self._buf.extend(chunk)
            header_end = self._buf.find(b"\r\n\r\n")
        raw_hdr = bytes(self._buf[:header_end]).decode("latin1")
        del self._buf[: header_end + 4]
        status_line = raw_hdr.splitlines()[0]
        if "101" not in status_line:
            raise RuntimeError(f"WebSocket upgrade rejected: {status_line}")
        expected_accept = base64.b64encode(
            hashlib.sha1((key + WS_GUID).encode("ascii")).digest()
        ).decode("ascii")
        if expected_accept not in raw_hdr:
            raise RuntimeError("WebSocket Sec-WebSocket-Accept mismatch")

    def close(self) -> None:
        try:
            self._send_frame(0x8, b"")
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass

    def close_abrupt(self) -> None:
        """Drop TCP socket immediately without sending release_lease (for stop_lease_loss runs)."""
        try:
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        mask = os.urandom(4)
        n = len(payload)
        hdr = bytearray([0x80 | opcode])
        if n < 126:
            hdr.append(0x80 | n)
        elif n < 65536:
            hdr.append(0x80 | 126)
            hdr.extend(struct.pack("!H", n))
        else:
            hdr.append(0x80 | 127)
            hdr.extend(struct.pack("!Q", n))
        hdr.extend(mask)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        self._sock.sendall(bytes(hdr) + masked)

    def send_json(self, obj: dict[str, Any]) -> None:
        self._send_frame(0x1, json.dumps(obj, separators=(",", ":")).encode("utf-8"))

    def _read_exact(self, n: int, deadline: float) -> bytes:
        while len(self._buf) < n:
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError("WebSocket read timed out")
            r, _, _ = select.select([self._sock], [], [], rem)
            if not r:
                raise TimeoutError("WebSocket read timed out")
            chunk = self._sock.recv(max(4096, n - len(self._buf)))
            if not chunk:
                raise EOFError("WebSocket closed by peer")
            self._buf.extend(chunk)
        out = bytes(self._buf[:n])
        del self._buf[:n]
        return out

    def recv_json(self, timeout_s: float = 2.0) -> dict[str, Any] | None:
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                head = self._read_exact(2, deadline)
            except TimeoutError:
                return None
            opcode = head[0] & 0x0F
            masked = (head[1] & 0x80) != 0
            length = head[1] & 0x7F
            if length == 126:
                length = struct.unpack("!H", self._read_exact(2, deadline))[0]
            elif length == 127:
                length = struct.unpack("!Q", self._read_exact(8, deadline))[0]
            mask = self._read_exact(4, deadline) if masked else b""
            payload = self._read_exact(length, deadline)
            if masked:
                payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
            if opcode == 0x9:  # Ping -> Pong
                self._send_frame(0xA, payload)
                continue
            if opcode == 0xA:  # Pong
                continue
            if opcode == 0x8:  # Close
                raise EOFError("WebSocket closed by peer")
            if opcode == 0x1:  # Text
                return json.loads(payload.decode("utf-8"))


class StopStormSession:
    def __init__(self, base_url: str, token: str | None) -> None:
        self.base_url = base_url
        self.token = token
        self.ws = SimpleWsClient(base_url)
        self.req_id = 0
        self.seq = 0
        self.generation = 0
        self.epoch_id = 0
        self.last_hb = 0.0
        self.last_fault: Any = None
        self.last_safety_state: str = "Unknown"

    def close(self, abrupt: bool = False) -> None:
        if abrupt:
            self.ws.close_abrupt()
        else:
            if self.generation > 0:
                try:
                    self.ws.send_json({"type": "release_lease", "generation": self.generation})
                except OSError:
                    pass
            self.ws.close()

    def authenticate_and_acquire(self) -> None:
        obs = http_get_json(self.base_url, "/api/v1/observation", token=self.token)
        self.epoch_id = int(obs.get("epoch_id", 1))
        if self.token:
            self.ws.send_json({"type": "auth", "token": self.token})
            self._wait_for(lambda m: m.get("type") in ("auth_ok", "auth_error"), timeout_s=3.0)
        self.seq += 1
        self.ws.send_json({"type": "acquire_lease", "client_id": "so_stop_storm", "seq": self.seq})
        msg = self._wait_for(lambda m: m.get("type") in ("lease_granted", "lease_denied"), timeout_s=3.0)
        if msg is None or msg.get("type") != "lease_granted":
            raise RuntimeError(f"Failed to acquire lease: {msg}")
        self.generation = int(msg["generation"])
        self.send_heartbeat()

    def send_heartbeat(self) -> None:
        if self.generation > 0:
            self.ws.send_json({
                "type": "heartbeat",
                "generation": self.generation,
                "epoch_id": self.epoch_id,
            })
            self.last_hb = time.monotonic()

    def _note_msg(self, msg: dict[str, Any]) -> None:
        if "epoch_id" in msg and isinstance(msg["epoch_id"], int):
            self.epoch_id = msg["epoch_id"]
        if msg.get("type") == "observation":
            st, flt = extract_safety_and_fault(msg)
            self.last_safety_state = st
            if flt is not None:
                self.last_fault = flt
        elif "safety_state" in msg:
            st, flt = extract_safety_and_fault(msg)
            self.last_safety_state = st
            if flt is not None:
                self.last_fault = flt

    def _wait_for(self, pred: Any, timeout_s: float) -> dict[str, Any] | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.generation > 0 and (time.monotonic() - self.last_hb) >= HEARTBEAT_INTERVAL_S:
                self.send_heartbeat()
            rem = min(0.05, max(0.005, deadline - time.monotonic()))
            msg = self.ws.recv_json(timeout_s=rem)
            if msg is None:
                continue
            self._note_msg(msg)
            if pred(msg):
                return msg
        return None

    def sleep_with_heartbeat(self, duration_s: float, stop_flag: list[bool]) -> bool:
        """Sleep `duration_s` while keeping lease alive and watching for faults/signals."""
        end = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < end:
            if stop_flag[0] or self.last_fault is not None:
                return False
            if self.generation > 0 and (time.monotonic() - self.last_hb) >= HEARTBEAT_INTERVAL_S:
                self.send_heartbeat()
            rem = min(0.04, max(0.002, end - time.monotonic()))
            msg = self.ws.recv_json(timeout_s=rem)
            if msg is not None:
                self._note_msg(msg)
        return self.last_fault is None and not stop_flag[0]

    def send_command(self, path: str, body: dict[str, Any], timeout_s: float = 5.0) -> dict[str, Any]:
        self.req_id += 1
        rid = self.req_id
        self.ws.send_json({
            "type": "command",
            "request_id": rid,
            "generation": self.generation,
            "epoch_id": self.epoch_id,
            "path": path,
            "body": body,
        })
        reply = self._wait_for(
            lambda m: m.get("type") in ("command_ack", "command_reject") and m.get("request_id") == rid,
            timeout_s=timeout_s,
        )
        if reply is None:
            raise RuntimeError(f"Timed out waiting for reply to {path} (request_id={rid})")
        return reply

    def wait_action_terminal(self, action_id: int, timeout_s: float = 15.0) -> dict[str, Any] | None:
        return self._wait_for(
            lambda m: m.get("type") == "action_terminal"
            and isinstance(m.get("action"), dict)
            and m["action"].get("id") == action_id,
            timeout_s=timeout_s,
        )


def set_rt_probe(base_url: str, enabled: bool, token: str | None) -> dict[str, Any]:
    """Toggle `POST /api/v1/diagnostics/rt-probe` and return the JSON status."""
    return http_post_json(
        base_url,
        "/api/v1/diagnostics/rt-probe",
        {"enabled": bool(enabled)},
        token=token,
        timeout=5.0,
    )


def collect_diagnostics(base_url: str, output_dir: Path, token: str | None, tag: str = "final") -> dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    result: dict[str, Any] = {}
    try:
        tick = http_get_json(base_url, "/api/v1/diagnostics/tick", token=token)
        (output_dir / f"tick_{tag}.json").write_text(json.dumps(tick, indent=2) + "\n", encoding="utf-8")
        result["tick_rt_probe"] = tick.get("rt_probe")
        result["tick_releases_total"] = tick.get("releases_total")
        result["tick_releases_over_20ms"] = tick.get("releases_over_20ms")
    except Exception as exc:
        result["tick_error"] = str(exc)

    if tag == "final":
        try:
            raw, hdrs = http_get_bytes(base_url, "/api/v1/diagnostics/rt-probe", token=token, timeout=20.0)
            (output_dir / "rt_probe.jsonl").write_bytes(raw)
            result["rt_probe_bytes"] = len(raw)
            result["rt_probe_drops_header"] = hdrs.get("x-rt-probe-drops")
        except urllib.error.HTTPError as exc:
            result["rt_probe_http_status"] = exc.code
            result["rt_probe_error"] = str(exc)
        except Exception as exc:
            result["rt_probe_error"] = str(exc)
    return result


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="SO-ARM101 stop-storm scenario for PR4a-2 RT probe measurement.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--url", default="http://127.0.0.1:8765", help="armd base URL")
    p.add_argument("--cycles", type=int, default=300, help="Total number of move -> stop -> wait cycles")
    p.add_argument(
        "--probe",
        choices=("on", "off", "interleave"),
        default="on",
        help="Runtime probe mode toggled via POST /api/v1/diagnostics/rt-probe",
    )
    p.add_argument(
        "--block",
        type=int,
        default=25,
        help="Cycles per alternating off/on block when --probe interleave is selected",
    )
    p.add_argument("--lease-loss-cycles", type=int, default=0, help="Optional exploratory stop_lease_loss cycles")
    p.add_argument("--output-dir", type=Path, default=None, help="Output directory for rt-probe and tick dumps")
    p.add_argument("--wait-s", type=float, default=1.0, help="Idle wait after each stop (seconds)")
    p.add_argument("--move-duration", type=float, default=1.2, help="Short joint move duration (seconds)")
    p.add_argument("--stop-delay", type=float, default=0.18, help="Base mid-motion delay before stop (seconds)")
    p.add_argument("--j1-delta", type=float, default=DEFAULT_J1_DELTA_RAD, help="J1 excursion radius (rad, capped at 0.30)")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.cycles < 0 or args.lease_loss_cycles < 0 or args.block < 1:
        print("Error: --cycles/--lease-loss-cycles must be >= 0 and --block must be >= 1", file=sys.stderr)
        return 2
    j1_delta = min(abs(args.j1_delta), MAX_J1_DELTA_RAD)
    out_dir = args.output_dir or Path(f"rt-probe-stop-storm-{utc_stamp()}")
    blocks_dir = out_dir / "blocks"
    out_dir.mkdir(parents=True, exist_ok=True)
    blocks_dir.mkdir(parents=True, exist_ok=True)

    # Hard pre-flight safety check: MUST be Idle with no fault. Never clear faults!
    obs0 = http_get_json(args.url, "/api/v1/observation")
    state0, fault0 = extract_safety_and_fault(obs0)
    if fault0 is not None or state0 != "Idle":
        print(
            f"Refusing to run: arm must be Idle with no fault at start "
            f"(got safety_state={state0!r}, fault={fault0!r}). Never clearing faults.",
            file=sys.stderr,
        )
        return 1

    base_positions = list(obs0.get("positions") or [])
    if not base_positions:
        print("Refusing to run: observation has empty positions", file=sys.stderr)
        return 1

    try:
        token = unlock_operator_from_env(args.url)
    except Exception as exc:
        print(f"Refusing to run: {exc}", file=sys.stderr)
        return 1

    start_diag = collect_diagnostics(args.url, out_dir, token, tag="start")
    interrupted = [False]

    def _sig_handler(_signum: int, _frame: Any) -> None:
        interrupted[0] = True

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    block_plan = build_probe_blocks(args.cycles, args.probe, args.block)
    blocks_summary: list[dict[str, Any]] = []
    cycles_done = 0
    lease_loss_done = 0
    stop_reason = "completed"
    session: StopStormSession | None = None
    probe_touched = False

    try:
        session = StopStormSession(args.url, token)
        session.authenticate_and_acquire()

        ack = session.send_command("/api/v1/torque", {"enable": True}, timeout_s=10.0)
        if ack.get("type") != "command_ack":
            raise RuntimeError(f"Torque enable rejected: {ack}")
        if not session.sleep_with_heartbeat(0.3, interrupted):
            stop_reason = "fault" if session.last_fault else "interrupted"

        obs_en = http_get_json(args.url, "/api/v1/observation", token=token)
        anchor = list(obs_en["positions"])

        global_cycle = 0
        for blk in block_plan:
            if stop_reason != "completed" or interrupted[0] or session.last_fault is not None:
                break
            bidx = int(blk["block_index"])
            probe_on = bool(blk["probe_enabled"])
            blk_cycles = int(blk["cycles"])
            tag = "on" if probe_on else "off"

            toggle_resp = set_rt_probe(args.url, probe_on, token)
            probe_touched = True
            if not session.sleep_with_heartbeat(0.06, interrupted):
                stop_reason = "fault" if session.last_fault else "interrupted"
                break

            tick_before = http_get_json(args.url, "/api/v1/diagnostics/tick", token=token)
            (blocks_dir / f"block_{bidx:03d}_{tag}_tick_before.json").write_text(
                json.dumps(tick_before, indent=2) + "\n",
                encoding="utf-8",
            )

            blk_done = 0
            for _ in range(blk_cycles):
                if interrupted[0] or session.last_fault is not None:
                    stop_reason = "fault" if session.last_fault else "interrupted"
                    break
                sign = 1.0 if (global_cycle % 2 == 0) else -1.0
                target = list(anchor)
                target[0] = anchor[0] + sign * j1_delta
                jog_ack = session.send_command(
                    "/api/v1/motion/jog",
                    {"target_positions": target, "duration_secs": args.move_duration},
                    timeout_s=5.0,
                )
                if jog_ack.get("type") != "command_ack":
                    stop_reason = f"jog_rejected:{jog_ack.get('code')}"
                    break
                action_id = jog_ack.get("action_id")

                phase_s = (global_cycle % 20) * 0.001
                if not session.sleep_with_heartbeat(args.stop_delay + phase_s, interrupted):
                    stop_reason = "fault" if session.last_fault else "interrupted"
                    break

                stop_ack = session.send_command("/api/v1/motion/stop", {}, timeout_s=5.0)
                if stop_ack.get("type") != "command_ack":
                    stop_reason = f"stop_rejected:{stop_ack.get('code')}"
                    break
                if isinstance(action_id, int):
                    session.wait_action_terminal(action_id, timeout_s=3.0)

                obs_chk = http_get_json(args.url, "/api/v1/observation", token=token)
                st_chk, flt_chk = extract_safety_and_fault(obs_chk)
                if flt_chk is not None or st_chk in ("Fault", "EStop"):
                    session.last_fault = flt_chk or st_chk
                    stop_reason = "fault"
                    break

                blk_done += 1
                cycles_done += 1
                global_cycle += 1
                if not session.sleep_with_heartbeat(args.wait_s, interrupted):
                    stop_reason = "fault" if session.last_fault else "interrupted"
                    break

            tick_after = http_get_json(args.url, "/api/v1/diagnostics/tick", token=token)
            (blocks_dir / f"block_{bidx:03d}_{tag}_tick_after.json").write_text(
                json.dumps(tick_after, indent=2) + "\n",
                encoding="utf-8",
            )
            tick_summary = summarize_tick_block(tick_before, tick_after)
            blocks_summary.append({
                "block_index": bidx,
                "probe_enabled": probe_on,
                "cycles_requested": blk_cycles,
                "cycles_done": blk_done,
                "toggle_response": toggle_resp,
                "tick_before_rt_probe": tick_before.get("rt_probe"),
                "tick_after_rt_probe": tick_after.get("rt_probe"),
                **tick_summary,
            })

        # Optional exploratory stop_lease_loss cycles: start jog, drop WS abruptly, reconnect.
        if args.lease_loss_cycles > 0 and stop_reason == "completed" and not interrupted[0]:
            if args.probe in ("on", "interleave"):
                set_rt_probe(args.url, True, token)
                probe_touched = True
            for j in range(args.lease_loss_cycles):
                if interrupted[0] or stop_reason != "completed":
                    break
                sign = 1.0 if (j % 2 == 0) else -1.0
                target = list(anchor)
                target[0] = anchor[0] + sign * j1_delta
                jog_ack = session.send_command(
                    "/api/v1/motion/jog",
                    {"target_positions": target, "duration_secs": args.move_duration},
                    timeout_s=5.0,
                )
                if jog_ack.get("type") != "command_ack":
                    stop_reason = f"lease_loss_jog_rejected:{jog_ack.get('code')}"
                    break
                phase_s = (j % 20) * 0.001
                if not session.sleep_with_heartbeat(args.stop_delay + phase_s, interrupted):
                    stop_reason = "fault" if session.last_fault else "interrupted"
                    break
                session.close(abrupt=True)
                session = None
                time.sleep(args.wait_s)
                obs_chk = http_get_json(args.url, "/api/v1/observation", token=token)
                st_chk, flt_chk = extract_safety_and_fault(obs_chk)
                if flt_chk is not None or st_chk in ("Fault", "EStop"):
                    stop_reason = "fault"
                    break
                lease_loss_done += 1
                session = StopStormSession(args.url, token)
                session.authenticate_and_acquire()

        # Park cleanly at the end if no fault occurred (never clear faults!)
        if session is not None and session.last_fault is None:
            park_ack = session.send_command("/api/v1/motion/unload", {}, timeout_s=10.0)
            if park_ack.get("type") == "command_ack" and isinstance(park_ack.get("action_id"), int):
                session.wait_action_terminal(park_ack["action_id"], timeout_s=20.0)
            session.sleep_with_heartbeat(0.5, [False])
    except Exception as exc:
        stop_reason = f"error:{exc}"
        print(f"Error during stop storm: {exc}", file=sys.stderr)
    finally:
        if probe_touched:
            try:
                set_rt_probe(args.url, False, token)
                time.sleep(0.06)
            except Exception:
                pass
        if session is not None:
            session.close(abrupt=False)

    final_diag = collect_diagnostics(args.url, out_dir, token, tag="final")
    final_obs = None
    try:
        final_obs = http_get_json(args.url, "/api/v1/observation", token=token)
    except Exception:
        pass
    final_state, final_fault = extract_safety_and_fault(final_obs or {})

    (out_dir / "blocks_summary.json").write_text(
        json.dumps(blocks_summary, indent=2) + "\n",
        encoding="utf-8",
    )
    meta = {
        "url": args.url,
        "probe_mode": args.probe,
        "block_size": args.block,
        "cycles_requested": args.cycles,
        "cycles_done": cycles_done,
        "lease_loss_requested": args.lease_loss_cycles,
        "lease_loss_done": lease_loss_done,
        "stop_reason": stop_reason,
        "final_safety_state": final_state,
        "final_fault": final_fault,
        "start_diag": start_diag,
        "final_diag": final_diag,
        "blocks": blocks_summary,
    }
    (out_dir / "run_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(meta, indent=2))
    return 0 if stop_reason == "completed" and final_fault is None else 1


if __name__ == "__main__":
    sys.exit(main())
