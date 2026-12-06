#!/usr/bin/env python3
"""Office-Pi / on-device SO-ARM101 stop-storm scenario for PR4a-2 RT probe measurement (stdlib only).

Recommended execution topology (operator transport contract):
  - Copy this script to the reCamera device (or invoke it over SSH on the device) targeting
    `--url http://127.0.0.1:8765`, OR use an SSH local port-forward from the office Pi to
    `http://127.0.0.1:8765`.
  - Plaintext `http://` / `ws://` to any non-loopback host is REFUSED whenever operator
    credentials (`REBOT_OPERATOR_PIN`) would be transmitted, unless the caller explicitly sets
    `REBOT_ALLOW_INSECURE_OPERATOR_AUTH=1`.

Drives N cycles of:
    short joint move (speed_scale <= 0.5, J1 delta <= 0.25 rad within armd limits)
    -> urgent /api/v1/motion/stop mid-motion (varied 0..19 ms phase)
    -> 1 s wait
with `--probe on|off|interleave` runtime toggling via `POST /api/v1/diagnostics/rt-probe`
(blocks of `--block` cycles alternating off/on in interleave mode, default 25).

Safety & auth invariants:
  - Verifies `GET /api/v1/observation/schema` is SO-ARM101 (Feetech, 6 DOF) BEFORE any torque enable
    (no `--allow-any-arm` override exists).
  - Refuses to start if the arm has any active fault or `safety_state != "Idle"`.
  - NEVER clears faults (never calls /api/v1/safety/clear_fault); never kills processes.
  - Stops immediately on any `lease_lost`, `command_reject`, fault, or E-stop; sends no further motion.
  - Parks (`/api/v1/motion/unload`) inside `try/finally` on every exit path where the lease is still
    held and the arm is not faulted; exits 0 ONLY on confirmed park (`done` terminal + `is_torqued == False`
    + `safety_state == "Idle"` in a fresh observation).
  - Reads operator PIN ONLY from env `REBOT_OPERATOR_PIN` and NEVER prints or persists it.
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import json
import math
import os
import select
import signal
import socket
import ssl
import struct
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
DEFAULT_SPEED_SCALE = 0.3
MAX_SPEED_SCALE = 0.5
DEFAULT_J1_DELTA_RAD = 0.12
MAX_J1_DELTA_RAD = 0.25
JOINT_LIMIT_MARGIN_RAD = 0.02
HEARTBEAT_INTERVAL_S = 0.12
OPERATOR_PIN_ENV = "REBOT_OPERATOR_PIN"
INSECURE_AUTH_ENV = "REBOT_ALLOW_INSECURE_OPERATOR_AUTH"
REQUIRED_PROFILE_ID = "so_arm101"
REQUIRED_DOF = 6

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


def is_loopback_url(url: str) -> bool:
    if not isinstance(url, str) or not url.strip():
        return False
    raw = url.strip()
    parsed = urllib.parse.urlsplit(raw if "://" in raw else f"http://{raw}")
    host = (parsed.hostname or "").strip().lower()
    return host in ("localhost", "127.0.0.1", "::1", "[::1]")


def allow_insecure_auth_from_env() -> bool:
    return os.environ.get(INSECURE_AUTH_ENV, "").strip().lower() in ("1", "true", "yes")


def require_secure_operator_transport(url: str) -> None:
    parsed = urllib.parse.urlsplit(url)
    scheme = (parsed.scheme or "http").lower()
    if scheme in ("http", "ws") and not is_loopback_url(url) and not allow_insecure_auth_from_env():
        raise RuntimeError(
            f"INSECURE_TRANSPORT: refusing to send operator credentials over plaintext non-loopback "
            f"URL ({url}). Run on the device against http://127.0.0.1:8765, use an SSH tunnel, or "
            f"set {INSECURE_AUTH_ENV}=1."
        )


def http_get_bytes(
    base_url: str,
    path: str,
    token: str | None = None,
    timeout: float = 10.0,
) -> tuple[bytes, dict[str, str]]:
    url = base_url.rstrip("/") + path
    headers: dict[str, str] = {}
    if token:
        require_secure_operator_transport(url)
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
    carries_credentials: bool = False,
) -> Any:
    url = base_url.rstrip("/") + path
    headers = {"Content-Type": "application/json"}
    if token or carries_credentials:
        require_secure_operator_transport(url)
    if token:
        headers["Authorization"] = f"Bearer {token}"
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers=headers, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def unlock_operator_from_env(base_url: str) -> tuple[str | None, bool]:
    """Check `auth_enforced` via GET /api/v1/auth/status and unlock using REBOT_OPERATOR_PIN only.
    Never prints the PIN. Refuses plaintext non-loopback HTTP unless REBOT_ALLOW_INSECURE_OPERATOR_AUTH=1.
    Returns `(token, auth_enforced)`."""
    pin = os.environ.get(OPERATOR_PIN_ENV, "").strip()
    auth_enforced = False
    try:
        auth_status = http_get_json(base_url, "/api/v1/auth/status", timeout=5.0)
        if isinstance(auth_status, dict):
            auth_enforced = bool(auth_status.get("auth_enforced"))
    except Exception:
        auth_enforced = False

    if not pin:
        if auth_enforced:
            raise RuntimeError(
                f"Operator auth is enforced on {base_url} (auth_enforced=true); "
                f"set {OPERATOR_PIN_ENV} in the environment."
            )
        return None, auth_enforced

    require_secure_operator_transport(base_url)
    try:
        resp = http_post_json(
            base_url,
            "/api/v1/auth/unlock",
            {"pin": pin},
            timeout=5.0,
            carries_credentials=True,
        )
    except urllib.error.HTTPError as exc:
        raise RuntimeError(f"Operator unlock failed with HTTP {exc.code}") from None
    except Exception as exc:
        raise RuntimeError(f"Operator unlock request failed: {type(exc).__name__}") from None

    tok = resp.get("token") if isinstance(resp, dict) else None
    if auth_enforced and not (isinstance(tok, str) and tok):
        raise RuntimeError("Operator unlock succeeded without returning a bearer token")
    return (str(tok) if isinstance(tok, str) and tok else None), auth_enforced


def verify_so_arm101_schema(schema: Any) -> list[tuple[float, float]]:
    """Refuse unless the arm schema is SO-ARM101 (Feetech, 6 DOF) with valid joint limits.
    Returns list of `(min_position, max_position)` tuples."""
    if not isinstance(schema, dict):
        raise RuntimeError("Refusing to run: /api/v1/observation/schema did not return a JSON object")
    profile_id = schema.get("profile_id")
    if profile_id != REQUIRED_PROFILE_ID:
        raise RuntimeError(
            f"Refusing to run: hardware profile must be {REQUIRED_PROFILE_ID!r} (SO-ARM101 Feetech), "
            f"got profile_id={profile_id!r}"
        )
    dof = schema.get("dof")
    if dof != REQUIRED_DOF:
        raise RuntimeError(
            f"Refusing to run: SO-ARM101 requires dof={REQUIRED_DOF}, got dof={dof!r}"
        )
    feetech_joints = schema.get("feetech_joints")
    if not isinstance(feetech_joints, list) or len(feetech_joints) != REQUIRED_DOF:
        raise RuntimeError(
            f"Refusing to run: SO-ARM101 requires {REQUIRED_DOF} feetech_joints in schema "
            f"(got {type(feetech_joints).__name__}, len={len(feetech_joints) if isinstance(feetech_joints, list) else 0})"
        )
    raw_limits = schema.get("limits")
    if not isinstance(raw_limits, list) or len(raw_limits) < REQUIRED_DOF:
        raise RuntimeError("Refusing to run: schema missing joint limits for SO-ARM101")
    limits: list[tuple[float, float]] = []
    for idx in range(REQUIRED_DOF):
        item = raw_limits[idx]
        if not isinstance(item, dict):
            raise RuntimeError(f"Refusing to run: invalid limit entry at joint {idx}")
        lo = item.get("min_position")
        hi = item.get("max_position")
        if (
            not isinstance(lo, (int, float))
            or not isinstance(hi, (int, float))
            or not math.isfinite(lo)
            or not math.isfinite(hi)
            or lo >= hi
        ):
            raise RuntimeError(f"Refusing to run: invalid min/max position limits at joint {idx}")
        limits.append((float(lo), float(hi)))
    return limits


def compute_safe_j1_target(
    anchor: list[float],
    limits: list[tuple[float, float]],
    sign: float,
    delta: float,
) -> list[float]:
    """Compute a bounded J1 target inside `limits[0]` with margin and `<= MAX_J1_DELTA_RAD` from `anchor`."""
    if not anchor or not limits:
        raise RuntimeError("Missing anchor positions or joint limits")
    d = min(abs(delta), MAX_J1_DELTA_RAD)
    lo, hi = limits[0]
    safe_lo = lo + JOINT_LIMIT_MARGIN_RAD
    safe_hi = hi - JOINT_LIMIT_MARGIN_RAD
    if safe_lo >= safe_hi:
        raise RuntimeError(f"J1 joint limits [{lo}, {hi}] have no safe motion margin")
    base = float(anchor[0])
    if base < safe_lo or base > safe_hi:
        raise RuntimeError(f"Anchor J1 position {base:.4f} rad is outside safe limits [{safe_lo:.4f}, {safe_hi:.4f}]")
    candidate = base + sign * d
    if candidate < safe_lo or candidate > safe_hi:
        alt = base - sign * d
        if safe_lo <= alt <= safe_hi:
            candidate = alt
        else:
            candidate = max(safe_lo, min(safe_hi, candidate))
    if abs(candidate - base) < 1e-3:
        raise RuntimeError("No safe J1 excursion headroom inside joint limits")
    target = list(anchor)
    target[0] = candidate
    return target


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
            "rt_probe_compiled",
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


def _extract_terminal_action(msg: dict[str, Any], action_id: int) -> dict[str, Any] | None:
    """Match terminal action status from armd's untyped observation frames (`action` / `previous_action`)
    or explicit `action_terminal` frames."""
    if msg.get("type") == "action_terminal":
        act = msg.get("action")
        if isinstance(act, dict) and act.get("id") == action_id:
            return act
    if "type" not in msg or msg.get("type") == "observation":
        for key in ("action", "previous_action"):
            act = msg.get(key)
            if (
                isinstance(act, dict)
                and act.get("id") == action_id
                and act.get("state") in ("done", "failed", "cancelled")
            ):
                return act
    return None


class SimpleWsClient:
    """Minimal RFC 6455 text WebSocket client over stdlib socket (zero external deps)."""

    def __init__(self, base_url: str, path: str = "/api/v1/ws", timeout: float = 5.0) -> None:
        parsed = urllib.parse.urlparse(base_url)
        scheme = (parsed.scheme or "http").lower()
        use_tls = scheme in ("https", "wss")
        host = parsed.hostname or "127.0.0.1"
        port = parsed.port or (443 if use_tls else 80)
        raw_sock = socket.create_connection((host, port), timeout=timeout)
        raw_sock.settimeout(timeout)
        if use_tls:
            ctx = ssl.create_default_context()
            self._sock: socket.socket = ctx.wrap_socket(raw_sock, server_hostname=host)
        else:
            self._sock = raw_sock
        self._buf = bytearray()

        key = base64.b64encode(os.urandom(16)).decode("ascii")
        origin_scheme = "https" if use_tls else "http"
        origin = f"{origin_scheme}://{host}:{port}"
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
    def __init__(self, base_url: str, token: str | None, auth_enforced: bool = False) -> None:
        self.base_url = base_url
        self.token = token
        self.auth_enforced = auth_enforced
        self.ws = SimpleWsClient(base_url)
        self.req_id = 0
        self.seq = 0
        self.generation = 0
        self.epoch_id = 0
        self.last_hb = 0.0
        self.last_fault: Any = None
        self.last_safety_state: str = "Unknown"
        self.last_is_torqued: bool | None = None
        self.lease_lost: bool = False
        self.lease_lost_reason: str | None = None
        self.terminal_actions: dict[int, dict[str, Any]] = {}

    def close(self, abrupt: bool = False) -> None:
        if abrupt:
            self.ws.close_abrupt()
        else:
            if self.generation > 0 and not self.lease_lost:
                try:
                    self.ws.send_json({"type": "release_lease", "generation": self.generation})
                except OSError:
                    pass
            self.ws.close()

    def authenticate_and_acquire(self) -> None:
        obs = http_get_json(self.base_url, "/api/v1/observation", token=self.token)
        self.epoch_id = int(obs.get("epoch_id", 1))
        if self.token:
            require_secure_operator_transport(self.base_url)
            self.seq += 1
            auth_seq = self.seq
            self.ws.send_json({"type": "auth", "seq": auth_seq, "token": self.token})
            ack = self._wait_for(lambda m: m.get("type") == "auth_ack", timeout_s=3.0)
            if ack is None:
                raise RuntimeError("WebSocket operator auth timed out waiting for auth_ack")
            if self.auth_enforced and ack.get("role") != "operator":
                raise RuntimeError(
                    f"WebSocket operator auth failed: auth_ack returned role={ack.get('role')!r}"
                )
        self.seq += 1
        self.ws.send_json({"type": "acquire_lease", "client_id": "so_stop_storm", "seq": self.seq})
        msg = self._wait_for(
            lambda m: m.get("type") in ("lease_granted", "lease_rejected", "lease_denied"),
            timeout_s=3.0,
        )
        if msg is None or msg.get("type") != "lease_granted":
            raise RuntimeError(f"Failed to acquire lease: {msg}")
        self.generation = int(msg["generation"])
        self.send_heartbeat()

    def send_heartbeat(self) -> None:
        if self.generation > 0 and not self.lease_lost:
            self.ws.send_json({
                "type": "heartbeat",
                "generation": self.generation,
                "epoch_id": self.epoch_id,
            })
            self.last_hb = time.monotonic()

    def _note_msg(self, msg: dict[str, Any]) -> None:
        if "epoch_id" in msg and isinstance(msg["epoch_id"], int):
            self.epoch_id = msg["epoch_id"]
        mtype = msg.get("type")
        if mtype == "lease_lost":
            self.lease_lost = True
            self.lease_lost_reason = str(msg.get("reason") or "lease_lost")
            self.generation = 0
            return
        if mtype == "command_reject" and str(msg.get("code") or "").upper() == "LEASE_LOST":
            self.lease_lost = True
            self.lease_lost_reason = "command_reject:LEASE_LOST"
            self.generation = 0
        if "is_torqued" in msg and isinstance(msg["is_torqued"], bool):
            self.last_is_torqued = msg["is_torqued"]
        if "safety_state" in msg:
            st, flt = extract_safety_and_fault(msg)
            self.last_safety_state = st
            if flt is not None:
                self.last_fault = flt
        # Record terminal actions carried in untyped observations (`action` / `previous_action`)
        if mtype in (None, "observation", "action_terminal"):
            for key in ("action", "previous_action"):
                act = msg.get(key)
                if (
                    isinstance(act, dict)
                    and isinstance(act.get("id"), int)
                    and act.get("state") in ("done", "failed", "cancelled")
                ):
                    self.terminal_actions[act["id"]] = act

    def _wait_for(self, pred: Any, timeout_s: float, abort_on_lease_loss: bool = False) -> dict[str, Any] | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if abort_on_lease_loss and self.lease_lost:
                return None
            if self.generation > 0 and not self.lease_lost and (time.monotonic() - self.last_hb) >= HEARTBEAT_INTERVAL_S:
                self.send_heartbeat()
            rem = min(0.05, max(0.005, deadline - time.monotonic()))
            msg = self.ws.recv_json(timeout_s=rem)
            if msg is None:
                continue
            self._note_msg(msg)
            if pred(msg):
                return msg
            if abort_on_lease_loss and self.lease_lost:
                return None
        return None

    def sleep_with_heartbeat(self, duration_s: float, stop_flag: list[bool]) -> bool:
        """Sleep `duration_s` while keeping lease alive and watching for lease loss/faults/signals."""
        end = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < end:
            if stop_flag[0] or self.last_fault is not None or self.lease_lost:
                return False
            if self.generation > 0 and (time.monotonic() - self.last_hb) >= HEARTBEAT_INTERVAL_S:
                self.send_heartbeat()
            rem = min(0.04, max(0.002, end - time.monotonic()))
            msg = self.ws.recv_json(timeout_s=rem)
            if msg is not None:
                self._note_msg(msg)
        return self.last_fault is None and not self.lease_lost and not stop_flag[0]

    def send_command(self, path: str, body: dict[str, Any], timeout_s: float = 5.0) -> dict[str, Any]:
        if self.lease_lost or self.generation <= 0:
            raise RuntimeError(f"Cannot send {path}: lease not held ({self.lease_lost_reason or 'no_lease'})")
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
            abort_on_lease_loss=True,
        )
        if reply is None:
            if self.lease_lost:
                raise RuntimeError(f"Lease lost while awaiting {path}: {self.lease_lost_reason}")
            raise RuntimeError(f"Timed out waiting for reply to {path} (request_id={rid})")
        return reply

    def wait_action_terminal(self, action_id: int, timeout_s: float = 15.0) -> dict[str, Any] | None:
        if action_id in self.terminal_actions:
            return self.terminal_actions[action_id]
        msg = self._wait_for(
            lambda m: _extract_terminal_action(m, action_id) is not None,
            timeout_s=timeout_s,
            abort_on_lease_loss=True,
        )
        if action_id in self.terminal_actions:
            return self.terminal_actions[action_id]
        if msg is not None:
            return _extract_terminal_action(msg, action_id)
        return None


def set_rt_probe(base_url: str, enabled: bool, token: str | None) -> dict[str, Any]:
    return http_post_json(
        base_url,
        "/api/v1/diagnostics/rt-probe",
        {"enabled": bool(enabled)},
        token=token,
        timeout=5.0,
    )


def fetch_rt_probe_meta(base_url: str, token: str | None) -> dict[str, Any]:
    """Read the first metadata line of GET /api/v1/diagnostics/rt-probe without clearing."""
    try:
        raw, _ = http_get_bytes(base_url, "/api/v1/diagnostics/rt-probe", token=token, timeout=10.0)
        first = raw.decode("utf-8", errors="replace").splitlines()[0]
        obj = json.loads(first)
        if isinstance(obj, dict) and obj.get("type") == "meta":
            return obj
    except Exception:
        pass
    return {}


def collect_diagnostics(
    base_url: str,
    output_dir: Path,
    token: str | None,
    tag: str = "final",
    boundary: dict[str, Any] | None = None,
) -> dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    result: dict[str, Any] = {}
    try:
        tick = http_get_json(base_url, "/api/v1/diagnostics/tick", token=token)
        (output_dir / f"tick_{tag}.json").write_text(json.dumps(tick, indent=2) + "\n", encoding="utf-8")
        result["tick_rt_probe_compiled"] = tick.get("rt_probe_compiled")
        result["tick_rt_probe"] = tick.get("rt_probe")
        result["tick_releases_total"] = tick.get("releases_total")
        result["tick_releases_over_20ms"] = tick.get("releases_over_20ms")
    except Exception as exc:
        result["tick_error"] = str(exc)

    if tag == "final":
        try:
            raw, hdrs = http_get_bytes(base_url, "/api/v1/diagnostics/rt-probe", token=token, timeout=20.0)
            payload = raw
            if boundary is not None:
                bline = (json.dumps({"type": "run_boundary", **boundary}, separators=(",", ":")) + "\n").encode("utf-8")
                payload = bline + raw
            (output_dir / "rt_probe.jsonl").write_bytes(payload)
            result["rt_probe_bytes"] = len(payload)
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
    p.add_argument("--url", default="http://127.0.0.1:8765", help="armd base URL (use 127.0.0.1 with operator auth)")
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
    p.add_argument("--speed-scale", type=float, default=DEFAULT_SPEED_SCALE, help="Motion speed_scale (0 < s <= 0.5)")
    p.add_argument("--j1-delta", type=float, default=DEFAULT_J1_DELTA_RAD, help="J1 excursion radius (0 < d <= 0.25 rad)")
    p.add_argument("--lease-loss-cycles", type=int, default=0, help="Optional exploratory stop_lease_loss cycles")
    p.add_argument("--run-id", default=None, help="Run identifier written to run_boundary / run_meta.json")
    p.add_argument("--load-tag", default="", help="Load tag written to run_boundary (e.g. vision_on_policy_off)")
    p.add_argument("--output-dir", type=Path, default=None, help="Output directory for rt-probe and tick dumps")
    p.add_argument("--wait-s", type=float, default=1.0, help="Idle wait after each stop (seconds)")
    p.add_argument("--move-duration", type=float, default=1.2, help="Short joint move duration (seconds)")
    p.add_argument("--stop-delay", type=float, default=0.18, help="Base mid-motion delay before stop (seconds)")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.cycles < 0 or args.lease_loss_cycles < 0 or args.block < 1:
        print("Error: --cycles/--lease-loss-cycles must be >= 0 and --block must be >= 1", file=sys.stderr)
        return 2
    if not (0.0 < args.speed_scale <= MAX_SPEED_SCALE):
        print(f"Error: --speed-scale must be in (0, {MAX_SPEED_SCALE}], got {args.speed_scale}", file=sys.stderr)
        return 2
    if not (0.0 < args.j1_delta <= MAX_J1_DELTA_RAD):
        print(f"Error: --j1-delta must be in (0, {MAX_J1_DELTA_RAD}], got {args.j1_delta}", file=sys.stderr)
        return 2

    run_id = args.run_id or f"so-stop-storm-{utc_stamp()}"
    out_dir = args.output_dir or Path(f"rt-probe-stop-storm-{utc_stamp()}")
    blocks_dir = out_dir / "blocks"
    out_dir.mkdir(parents=True, exist_ok=True)
    blocks_dir.mkdir(parents=True, exist_ok=True)

    # 1. Hard pre-flight hardware profile check BEFORE any torque enable (SO-ARM101 Feetech ONLY).
    try:
        schema = http_get_json(args.url, "/api/v1/observation/schema")
        joint_limits = verify_so_arm101_schema(schema)
    except Exception as exc:
        print(f"Refusing to run: {exc}", file=sys.stderr)
        return 1

    # 2. Hard pre-flight arm safety check: MUST be Idle with no fault. Never clear faults!
    try:
        obs0 = http_get_json(args.url, "/api/v1/observation")
    except Exception as exc:
        print(f"Refusing to run: cannot read /api/v1/observation: {exc}", file=sys.stderr)
        return 1
    state0, fault0 = extract_safety_and_fault(obs0)
    if fault0 is not None or state0 != "Idle":
        print(
            f"Refusing to run: arm must be Idle with no fault at start "
            f"(got safety_state={state0!r}, fault={fault0!r}). Never clearing faults.",
            file=sys.stderr,
        )
        return 1

    base_positions = list(obs0.get("positions") or [])
    if len(base_positions) < REQUIRED_DOF:
        print(f"Refusing to run: observation positions length {len(base_positions)} < {REQUIRED_DOF}", file=sys.stderr)
        return 1

    # 3. Operator unlock (REBOT_OPERATOR_PIN env only; refuses non-loopback plaintext HTTP).
    try:
        token, auth_enforced = unlock_operator_from_env(args.url)
    except Exception as exc:
        print(f"Refusing to run: {exc}", file=sys.stderr)
        return 1

    start_diag = collect_diagnostics(args.url, out_dir, token, tag="start")
    start_probe_meta = fetch_rt_probe_meta(args.url, token)
    raw_seq_start = start_diag.get("tick_releases_total")
    seq_start = (int(raw_seq_start) + 1) if isinstance(raw_seq_start, int) else None
    drops_start = int(start_probe_meta.get("drops") or 0)
    evicted_start = int(start_probe_meta.get("store_evicted") or 0)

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
    torque_enabled = False
    park_attempted = False
    park_terminal_done = False
    park_error: str | None = None

    try:
        session = StopStormSession(args.url, token, auth_enforced=auth_enforced)
        session.authenticate_and_acquire()

        ack = session.send_command("/api/v1/torque", {"enable": True}, timeout_s=10.0)
        if ack.get("type") != "command_ack":
            stop_reason = f"torque_enable_rejected:{ack.get('code') or ack.get('error')}"
            raise RuntimeError(f"Torque enable rejected: {stop_reason}")
        torque_enabled = True
        if not session.sleep_with_heartbeat(0.3, interrupted):
            if session.lease_lost:
                stop_reason = f"lease_lost:{session.lease_lost_reason}"
            elif session.last_fault is not None:
                stop_reason = f"fault:{session.last_fault}"
            else:
                stop_reason = "interrupted"

        obs_en = http_get_json(args.url, "/api/v1/observation", token=token)
        anchor = list(obs_en["positions"])

        global_cycle = 0
        for blk in block_plan:
            if stop_reason != "completed" or interrupted[0] or session.last_fault is not None or session.lease_lost:
                break
            bidx = int(blk["block_index"])
            probe_on = bool(blk["probe_enabled"])
            blk_cycles = int(blk["cycles"])
            tag = "on" if probe_on else "off"

            toggle_resp = set_rt_probe(args.url, probe_on, token)
            probe_touched = True
            if not session.sleep_with_heartbeat(0.06, interrupted):
                stop_reason = (
                    f"lease_lost:{session.lease_lost_reason}"
                    if session.lease_lost
                    else (f"fault:{session.last_fault}" if session.last_fault else "interrupted")
                )
                break

            tick_before = http_get_json(args.url, "/api/v1/diagnostics/tick", token=token)
            (blocks_dir / f"block_{bidx:03d}_{tag}_tick_before.json").write_text(
                json.dumps(tick_before, indent=2) + "\n",
                encoding="utf-8",
            )

            blk_done = 0
            for _ in range(blk_cycles):
                if interrupted[0] or session.last_fault is not None or session.lease_lost:
                    stop_reason = (
                        f"lease_lost:{session.lease_lost_reason}"
                        if session.lease_lost
                        else (f"fault:{session.last_fault}" if session.last_fault else "interrupted")
                    )
                    break
                sign = 1.0 if (global_cycle % 2 == 0) else -1.0
                target = compute_safe_j1_target(anchor, joint_limits, sign, args.j1_delta)
                jog_ack = session.send_command(
                    "/api/v1/motion/jog",
                    {
                        "target_positions": target,
                        "duration_secs": args.move_duration,
                        "speed_scale": args.speed_scale,
                    },
                    timeout_s=5.0,
                )
                if jog_ack.get("type") != "command_ack":
                    stop_reason = (
                        f"lease_lost:{session.lease_lost_reason}"
                        if session.lease_lost
                        else f"jog_rejected:{jog_ack.get('code') or jog_ack.get('error')}"
                    )
                    break
                action_id = jog_ack.get("action_id")

                phase_s = (global_cycle % 20) * 0.001
                if not session.sleep_with_heartbeat(args.stop_delay + phase_s, interrupted):
                    stop_reason = (
                        f"lease_lost:{session.lease_lost_reason}"
                        if session.lease_lost
                        else (f"fault:{session.last_fault}" if session.last_fault else "interrupted")
                    )
                    break

                stop_ack = session.send_command("/api/v1/motion/stop", {}, timeout_s=5.0)
                if stop_ack.get("type") != "command_ack":
                    stop_reason = (
                        f"lease_lost:{session.lease_lost_reason}"
                        if session.lease_lost
                        else f"stop_rejected:{stop_ack.get('code') or stop_ack.get('error')}"
                    )
                    break
                if isinstance(action_id, int):
                    session.wait_action_terminal(action_id, timeout_s=3.0)
                    if session.lease_lost:
                        stop_reason = f"lease_lost:{session.lease_lost_reason}"
                        break

                obs_chk = http_get_json(args.url, "/api/v1/observation", token=token)
                st_chk, flt_chk = extract_safety_and_fault(obs_chk)
                if flt_chk is not None or st_chk in ("Fault", "EStop"):
                    session.last_fault = flt_chk or st_chk
                    stop_reason = f"fault:{session.last_fault}"
                    break

                blk_done += 1
                cycles_done += 1
                global_cycle += 1
                if not session.sleep_with_heartbeat(args.wait_s, interrupted):
                    stop_reason = (
                        f"lease_lost:{session.lease_lost_reason}"
                        if session.lease_lost
                        else (f"fault:{session.last_fault}" if session.last_fault else "interrupted")
                    )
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
        if (
            args.lease_loss_cycles > 0
            and stop_reason == "completed"
            and not interrupted[0]
            and session is not None
            and not session.lease_lost
        ):
            if args.probe in ("on", "interleave"):
                set_rt_probe(args.url, True, token)
                probe_touched = True
            for j in range(args.lease_loss_cycles):
                if interrupted[0] or stop_reason != "completed":
                    break
                sign = 1.0 if (j % 2 == 0) else -1.0
                target = compute_safe_j1_target(anchor, joint_limits, sign, args.j1_delta)
                jog_ack = session.send_command(
                    "/api/v1/motion/jog",
                    {
                        "target_positions": target,
                        "duration_secs": args.move_duration,
                        "speed_scale": args.speed_scale,
                    },
                    timeout_s=5.0,
                )
                if jog_ack.get("type") != "command_ack":
                    stop_reason = f"lease_loss_jog_rejected:{jog_ack.get('code') or jog_ack.get('error')}"
                    break
                phase_s = (j % 20) * 0.001
                if not session.sleep_with_heartbeat(args.stop_delay + phase_s, interrupted):
                    stop_reason = (
                        f"lease_lost:{session.lease_lost_reason}"
                        if session.lease_lost
                        else (f"fault:{session.last_fault}" if session.last_fault else "interrupted")
                    )
                    break
                session.close(abrupt=True)
                session = None
                time.sleep(args.wait_s)
                obs_chk = http_get_json(args.url, "/api/v1/observation", token=token)
                st_chk, flt_chk = extract_safety_and_fault(obs_chk)
                if flt_chk is not None or st_chk in ("Fault", "EStop"):
                    stop_reason = f"fault:{flt_chk or st_chk}"
                    break
                lease_loss_done += 1
                session = StopStormSession(args.url, token, auth_enforced=auth_enforced)
                session.authenticate_and_acquire()
    except Exception as exc:
        if stop_reason == "completed":
            if session is not None and session.lease_lost:
                stop_reason = f"lease_lost:{session.lease_lost_reason}"
            else:
                stop_reason = f"error:{exc}"
        print(f"Error during stop storm: {exc}", file=sys.stderr)
    finally:
        # Guaranteed park on every exit path where we still hold the lease and the arm is not faulted.
        if session is not None and not session.lease_lost and session.generation > 0 and session.last_fault is None:
            can_park = torque_enabled
            if not can_park:
                try:
                    pre_park_obs = http_get_json(args.url, "/api/v1/observation", token=token)
                    pst, pflt = extract_safety_and_fault(pre_park_obs)
                    if pflt is None and pre_park_obs.get("is_torqued") is True and pst != "Idle":
                        can_park = True
                except Exception:
                    pass
            if can_park:
                park_attempted = True
                try:
                    park_ack = session.send_command("/api/v1/motion/unload", {}, timeout_s=10.0)
                    if park_ack.get("type") != "command_ack":
                        park_error = f"park_rejected:{park_ack.get('code') or park_ack.get('error')}"
                    else:
                        park_action_id = park_ack.get("action_id")
                        if isinstance(park_action_id, int):
                            term = session.wait_action_terminal(park_action_id, timeout_s=20.0)
                            if term is None:
                                park_error = (
                                    f"park_lease_lost:{session.lease_lost_reason}"
                                    if session.lease_lost
                                    else "park_terminal_timeout"
                                )
                            elif term.get("state") != "done":
                                park_error = f"park_terminal_{term.get('state')}:{term.get('code')}"
                            else:
                                park_terminal_done = True
                        else:
                            # Synchronous unload without action_id: final fresh observation confirms Idle + untorqued.
                            park_terminal_done = True
                except Exception as exc:
                    park_error = f"park_exception:{exc}"

        if probe_touched:
            try:
                set_rt_probe(args.url, False, token)
                time.sleep(0.06)
            except Exception:
                pass
        if session is not None:
            session.close(abrupt=False)

    # Fresh final observation check: required for confirmed park and exit 0.
    final_obs: dict[str, Any] | None = None
    final_obs_error: str | None = None
    try:
        final_obs = http_get_json(args.url, "/api/v1/observation", token=token)
    except Exception as exc:
        final_obs_error = str(exc)

    if final_obs is not None:
        final_state, final_fault = extract_safety_and_fault(final_obs)
        final_is_torqued = final_obs.get("is_torqued")
    else:
        final_state, final_fault, final_is_torqued = "Unavailable", None, None

    park_confirmed = False
    park_confirm_reason = "ok"
    if final_obs is None:
        park_confirm_reason = f"final_observation_unavailable:{final_obs_error}"
    elif final_fault is not None:
        park_confirm_reason = f"final_fault:{final_fault}"
    elif park_error is not None:
        park_confirm_reason = park_error
    elif torque_enabled and not (park_attempted and park_terminal_done):
        park_confirm_reason = "park_not_completed"
    elif final_is_torqued is not False or final_state != "Idle":
        park_confirm_reason = f"final_state_not_idle_untorqued:state={final_state},is_torqued={final_is_torqued}"
    else:
        park_confirmed = True

    # Collect final tick + rt-probe with explicit run_boundary header for rt_probe_report.py.
    tick_final_preview = None
    try:
        tick_final_preview = http_get_json(args.url, "/api/v1/diagnostics/tick", token=token)
    except Exception:
        pass
    seq_end = tick_final_preview.get("releases_total") if isinstance(tick_final_preview, dict) else None
    boundary: dict[str, Any] = {
        "run_id": run_id,
        "load_tag": args.load_tag,
        "seq_start": seq_start,
        "seq_end": seq_end,
        "drops_start": drops_start,
        "store_evicted_start": evicted_start,
    }
    final_diag = collect_diagnostics(args.url, out_dir, token, tag="final", boundary=boundary)

    (out_dir / "blocks_summary.json").write_text(
        json.dumps(blocks_summary, indent=2) + "\n",
        encoding="utf-8",
    )
    meta = {
        "run_id": run_id,
        "load_tag": args.load_tag,
        "url": args.url,
        "probe_mode": args.probe,
        "block_size": args.block,
        "speed_scale": args.speed_scale,
        "j1_delta": args.j1_delta,
        "cycles_requested": args.cycles,
        "cycles_done": cycles_done,
        "lease_loss_requested": args.lease_loss_cycles,
        "lease_loss_done": lease_loss_done,
        "stop_reason": stop_reason,
        "park_attempted": park_attempted,
        "park_terminal_done": park_terminal_done,
        "park_confirmed": park_confirmed,
        "park_confirm_reason": park_confirm_reason,
        "final_safety_state": final_state,
        "final_is_torqued": final_is_torqued,
        "final_fault": final_fault,
        "boundary": boundary,
        "start_diag": start_diag,
        "final_diag": final_diag,
        "blocks": blocks_summary,
    }
    (out_dir / "run_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(meta, indent=2))

    ok = stop_reason == "completed" and park_confirmed and final_fault is None
    if not ok:
        print(
            f"Run failed: stop_reason={stop_reason}, park_confirmed={park_confirmed} ({park_confirm_reason})",
            file=sys.stderr,
        )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
