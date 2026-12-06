#!/usr/bin/env python3
"""Fake-armd HTTP + WebSocket stub tests for scripts/rt_qual/so_stop_storm.py (B1, M3, M4)."""

from __future__ import annotations

import base64
import hashlib
import io
import json
import os
import socket
import struct
import sys
import tempfile
import threading
from contextlib import redirect_stderr, redirect_stdout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rt_probe_report as rep  # noqa: E402
import so_stop_storm as storm  # noqa: E402

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def _ws_send_text(sock: socket.socket, obj: dict[str, Any]) -> None:
    payload = json.dumps(obj, separators=(",", ":")).encode("utf-8")
    n = len(payload)
    hdr = bytearray([0x81])
    if n < 126:
        hdr.append(n)
    elif n < 65536:
        hdr.append(126)
        hdr.extend(struct.pack("!H", n))
    else:
        hdr.append(127)
        hdr.extend(struct.pack("!Q", n))
    sock.sendall(bytes(hdr) + payload)


def _ws_recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise EOFError("closed")
        buf.extend(chunk)
    return bytes(buf)


def _ws_recv_json(sock: socket.socket) -> dict[str, Any] | None:
    head = _ws_recv_exact(sock, 2)
    opcode = head[0] & 0x0F
    masked = (head[1] & 0x80) != 0
    length = head[1] & 0x7F
    if length == 126:
        length = struct.unpack("!H", _ws_recv_exact(sock, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", _ws_recv_exact(sock, 8))[0]
    mask = _ws_recv_exact(sock, 4) if masked else b""
    payload = _ws_recv_exact(sock, length)
    if masked:
        payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
    if opcode == 0x8:
        return None
    if opcode == 0x1:
        return json.loads(payload.decode("utf-8"))
    return {}


class FakeArmdState:
    def __init__(
        self,
        *,
        profile_id: str = "so_arm101",
        dof: int = 6,
        feetech_joints: int = 6,
        auth_enforced: bool = True,
        pin: str = "987654",
        lease_loss_on_jog: int | None = None,
        park_fail_mode: str | None = None,
    ) -> None:
        self.profile_id = profile_id
        self.dof = dof
        self.feetech_joints = feetech_joints
        self.auth_enforced = auth_enforced
        self.pin = pin
        self.valid_token = "tok-secret-op-123"
        self.lease_loss_on_jog = lease_loss_on_jog
        self.park_fail_mode = park_fail_mode  # "reject" | "terminal_failed" | "stays_torqued" | None

        self.lock = threading.Lock()
        self.safety_state = "Idle"
        self.is_torqued = False
        self.fault: Any = None
        self.epoch_id = 1
        self.positions = [0.0] * dof
        self.rt_probe_enabled = False
        self.releases_total = 100
        self.next_action_id = 1
        self.jog_count = 0
        self.torque_enable_calls = 0
        self.jogs_after_lease_loss = 0
        self.lease_lost_emitted = False
        self.probe_records: list[dict[str, Any]] = []
        self.last_jog_body: dict[str, Any] | None = None
        self.unlock_calls = 0

    def schema(self) -> dict[str, Any]:
        return {
            "profile_id": self.profile_id,
            "dof": self.dof,
            "feetech_joints": [{"id": i + 1, "zero_step": 2048} for i in range(self.feetech_joints)],
            "limits": [
                {"name": f"j{i}", "min_position": -1.5, "max_position": 1.5, "max_velocity": 2.0, "max_acceleration": 5.0}
                for i in range(self.dof)
            ],
        }

    def emit_probe_record(self, ev_class: str, *, shadow_ran: bool = False) -> None:
        self.releases_total += 1
        seq = self.releases_total
        wake = seq * 20_000_000
        self.probe_records.append({
            "release_seq": seq,
            "period_ns": 20_000_000,
            "event_class": ev_class,
            "skip_reason_bits": 4 if ev_class == "stop" else 0,
            "tx_flags": (1 | 32) if ev_class == "stop" else (1 | 64),
            "repeated_hold": False,
            "feetech_shutdown_proof": False,
            "shadow_ran": shadow_ran,
            "t_scheduled_ns": wake,
            "t_wake_ns": wake,
            "t_urgent_accepted_ns": (wake + 200_000) if ev_class == "stop" else 0,
            "t_last_tx_done_ns": (wake + 1_200_000) if ev_class == "stop" else 0,
            "t_sub_wake_enter_ns": 0,
            "t_sub_wake_done_ns": 0,
            "t_driver_tail_enter_ns": 0,
            "t_driver_tail_done_ns": 0,
            "t_slot_enter_ns": wake + 5_000_000,
            "t_slot_done_ns": wake + 5_200_000,
            "t_release_end_ns": wake + 6_000_000,
            "t_next_planned_ns": wake + 20_000_000,
            "t_next_wake_ns": wake + 20_050_000,
            "wake_skipped": 0,
            "overrun_skipped": 0,
            "next_wake_skipped": 0,
            "shadow_queue_depth_before": 2 if shadow_ran else 0,
            "shadow_queue_depth_after": 0,
            "shadow_staging_drain_ns": 0,
            "shadow_staging_drain_items": 0,
            "shadow_tap_commit_ns": 40_000 if shadow_ran else 0,
            "shadow_tap_commit_items": 2 if shadow_ran else 0,
            "shadow_latch_scan_ns": 0,
            "shadow_latch_scan_items": 0,
            "shadow_reducer_ns": 400_000 if shadow_ran else 0,
            "shadow_reducer_cpu_ns": 400_000 if shadow_ran else 0,
            "shadow_reducer_items": 2 if shadow_ran else 0,
            "shadow_reducer_max_item_ns": 220_000 if shadow_ran else 0,
            "shadow_total_cpu_ns": 400_000 if shadow_ran else 0,
        })


class FakeArmdServer:
    def __init__(self, state: FakeArmdState) -> None:
        self.state = state
        outer = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, _fmt: str, *_args: Any) -> None:
                pass

            def _send_json(self, code: int, obj: Any) -> None:
                raw = json.dumps(obj).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def _is_op(self) -> bool:
                if not outer.state.auth_enforced:
                    return True
                return self.headers.get("Authorization") == f"Bearer {outer.state.valid_token}"

            def do_GET(self) -> None:  # noqa: N802
                st = outer.state
                if self.path == "/api/v1/ws":
                    key = self.headers.get("Sec-WebSocket-Key", "")
                    accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
                    self.send_response(101, "Switching Protocols")
                    self.send_header("Upgrade", "websocket")
                    self.send_header("Connection", "Upgrade")
                    self.send_header("Sec-WebSocket-Accept", accept)
                    self.end_headers()
                    outer._handle_ws(self.connection)
                    return

                if self.path == "/api/v1/observation/schema":
                    self._send_json(200, st.schema())
                    return
                if self.path == "/api/v1/auth/status":
                    self._send_json(200, {"auth_enforced": st.auth_enforced, "role": "operator" if self._is_op() else "program", "expires_in_s": 1800 if self._is_op() else None})
                    return
                if self.path == "/api/v1/observation":
                    with st.lock:
                        self._send_json(200, {
                            "positions": list(st.positions),
                            "safety_state": st.safety_state,
                            "is_torqued": st.is_torqued,
                            "fault": st.fault,
                            "epoch_id": st.epoch_id,
                        })
                    return
                if self.path == "/api/v1/diagnostics/tick":
                    with st.lock:
                        st.releases_total += 1
                        self._send_json(200, {
                            "releases_started": st.releases_total,
                            "releases_total": st.releases_total,
                            "releases_over_10ms": 0,
                            "releases_over_20ms": 0,
                            "skipped_releases": 0,
                            "rt_probe_compiled": True,
                            "rt_probe": st.rt_probe_enabled,
                            "window": 100,
                            "release_us": {"p50": 5000, "p99": 8000, "max": 9000},
                        })
                    return
                if self.path.startswith("/api/v1/diagnostics/rt-probe"):
                    with st.lock:
                        meta = {
                            "type": "meta",
                            "enabled": st.rt_probe_enabled,
                            "ring_capacity": 8192,
                            "drops": 0,
                            "store_evicted": 0,
                            "total_drained": len(st.probe_records),
                            "count": len(st.probe_records),
                        }
                        lines = [json.dumps(meta)] + [json.dumps(r) for r in st.probe_records]
                        body = ("\n".join(lines) + "\n").encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/x-ndjson; charset=utf-8")
                    self.send_header("X-RT-Probe-Drops", "0")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                self._send_json(404, {"error": "not_found"})

            def do_POST(self) -> None:  # noqa: N802
                st = outer.state
                length = int(self.headers.get("Content-Length") or "0")
                raw = self.rfile.read(length) if length > 0 else b"{}"
                body = json.loads(raw.decode("utf-8"))
                if self.path == "/api/v1/auth/unlock":
                    st.unlock_calls += 1
                    if body.get("pin") == st.pin:
                        self._send_json(200, {"role": "operator", "token": st.valid_token, "expires_in_s": 1800})
                    else:
                        self._send_json(403, {"code": "INVALID_PIN", "error": "invalid_pin"})
                    return
                if self.path == "/api/v1/diagnostics/rt-probe":
                    if not self._is_op():
                        self._send_json(403, {"code": "OPERATOR_REQUIRED", "error": "operator_required"})
                        return
                    with st.lock:
                        st.rt_probe_enabled = bool(body.get("enabled"))
                        self._send_json(200, {"enabled": st.rt_probe_enabled, "drops": 0, "records": len(st.probe_records)})
                    return
                self._send_json(404, {"error": "not_found"})

        self._srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.port = self._srv.server_address[1]
        self.url = f"http://127.0.0.1:{self.port}"
        self._thread = threading.Thread(target=self._srv.serve_forever, daemon=True)

    def __enter__(self) -> FakeArmdServer:
        self._thread.start()
        return self

    def __exit__(self, *_exc: Any) -> None:
        self._srv.shutdown()
        self._srv.server_close()

    def _handle_ws(self, sock: socket.socket) -> None:
        st = self.state
        ws_role = "program" if st.auth_enforced else "operator"
        lease_gen = 0
        try:
            while True:
                msg = _ws_recv_json(sock)
                if msg is None:
                    break
                mtype = msg.get("type")
                if mtype == "auth":
                    tok = msg.get("token")
                    if not st.auth_enforced or tok == st.valid_token:
                        ws_role = "operator"
                    _ws_send_text(sock, {
                        "type": "auth_ack",
                        "seq": msg.get("seq"),
                        "auth_enforced": st.auth_enforced,
                        "role": ws_role,
                        "expires_in_s": 1800 if ws_role == "operator" else None,
                    })
                elif mtype == "acquire_lease":
                    lease_gen = 1
                    _ws_send_text(sock, {
                        "type": "lease_granted",
                        "generation": lease_gen,
                        "seq": msg.get("seq"),
                        "client_id": msg.get("client_id"),
                    })
                elif mtype == "heartbeat":
                    pass
                elif mtype == "release_lease":
                    lease_gen = 0
                elif mtype == "command":
                    rid = msg.get("request_id")
                    path = msg.get("path")
                    body = msg.get("body") or {}
                    with st.lock:
                        if path == "/api/v1/torque":
                            if body.get("enable"):
                                st.torque_enable_calls += 1
                                st.is_torqued = True
                                st.safety_state = "Armed"
                            else:
                                st.is_torqued = False
                                st.safety_state = "Idle"
                            _ws_send_text(sock, {
                                "type": "command_ack",
                                "request_id": rid,
                                "epoch_id": st.epoch_id,
                                "safety_state": st.safety_state,
                                "is_torqued": st.is_torqued,
                            })
                        elif path == "/api/v1/motion/jog":
                            if st.lease_lost_emitted:
                                st.jogs_after_lease_loss += 1
                            st.jog_count += 1
                            st.last_jog_body = dict(body)
                            if st.lease_loss_on_jog == st.jog_count:
                                st.lease_lost_emitted = True
                                _ws_send_text(sock, {
                                    "type": "lease_lost",
                                    "generation": lease_gen,
                                    "reason": "preempted",
                                })
                                continue
                            aid = st.next_action_id
                            st.next_action_id += 1
                            st.safety_state = "Moving"
                            if st.rt_probe_enabled:
                                st.emit_probe_record("periodic", shadow_ran=True)
                            _ws_send_text(sock, {
                                "type": "command_ack",
                                "request_id": rid,
                                "action_id": aid,
                                "epoch_id": st.epoch_id,
                                "safety_state": "Moving",
                                "is_torqued": True,
                            })
                        elif path == "/api/v1/motion/stop":
                            st.safety_state = "Armed"
                            if st.rt_probe_enabled:
                                st.emit_probe_record("stop", shadow_ran=False)
                                st.emit_probe_record("periodic", shadow_ran=True)
                            _ws_send_text(sock, {
                                "type": "command_ack",
                                "request_id": rid,
                                "epoch_id": st.epoch_id,
                                "safety_state": "Armed",
                                "is_torqued": True,
                            })
                            # Real armd sends an UNTYPED observation frame with terminal `action`!
                            _ws_send_text(sock, {
                                "positions": list(st.positions),
                                "safety_state": "Armed",
                                "is_torqued": True,
                                "epoch_id": st.epoch_id,
                                "action": {"id": st.next_action_id - 1, "state": "cancelled", "code": "STOPPED"},
                            })
                        elif path == "/api/v1/motion/unload":
                            if st.park_fail_mode == "reject":
                                _ws_send_text(sock, {
                                    "type": "command_reject",
                                    "request_id": rid,
                                    "code": "PARK_REFUSED",
                                    "error": "PARK_REFUSED",
                                    "status": 409,
                                })
                                continue
                            aid = st.next_action_id
                            st.next_action_id += 1
                            _ws_send_text(sock, {
                                "type": "command_ack",
                                "request_id": rid,
                                "action_id": aid,
                                "epoch_id": st.epoch_id,
                                "safety_state": "Moving",
                                "is_torqued": True,
                            })
                            if st.park_fail_mode == "terminal_failed":
                                _ws_send_text(sock, {
                                    "positions": list(st.positions),
                                    "safety_state": "Armed",
                                    "is_torqued": True,
                                    "epoch_id": st.epoch_id,
                                    "action": {"id": aid, "state": "failed", "code": "PARK_FAILED"},
                                })
                            elif st.park_fail_mode == "stays_torqued":
                                _ws_send_text(sock, {
                                    "positions": list(st.positions),
                                    "safety_state": "Armed",
                                    "is_torqued": True,
                                    "epoch_id": st.epoch_id,
                                    "action": {"id": aid, "state": "done", "code": None},
                                })
                            else:
                                st.is_torqued = False
                                st.safety_state = "Idle"
                                _ws_send_text(sock, {
                                    "positions": list(st.positions),
                                    "safety_state": "Idle",
                                    "is_torqued": False,
                                    "epoch_id": st.epoch_id,
                                    "action": {"id": aid, "state": "done", "code": None},
                                })
        except (EOFError, OSError):
            pass


def _run_storm(argv: list[str], env_patch: dict[str, str | None]) -> tuple[int, str, str]:
    saved = {k: os.environ.get(k) for k in env_patch}
    try:
        for k, v in env_patch.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        out_buf, err_buf = io.StringIO(), io.StringIO()
        with redirect_stdout(out_buf), redirect_stderr(err_buf):
            rc = storm.main(argv)
        return rc, out_buf.getvalue(), err_buf.getvalue()
    finally:
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


def test_wrong_arm_refused_before_enable() -> None:
    st = FakeArmdState(profile_id="rebot_dm", dof=7, feetech_joints=0)
    with FakeArmdServer(st) as srv, tempfile.TemporaryDirectory() as td:
        rc, _out, err = _run_storm(
            ["--url", srv.url, "--cycles", "2", "--output-dir", td],
            {"REBOT_OPERATOR_PIN": st.pin},
        )
        assert rc != 0, "wrong arm must fail"
        assert "so_arm101" in err
        assert st.torque_enable_calls == 0, "wrong arm must never enable torque"


def test_lease_loss_mid_cycle_stops_motion_and_exits_nonzero() -> None:
    st = FakeArmdState(lease_loss_on_jog=2)
    with FakeArmdServer(st) as srv, tempfile.TemporaryDirectory() as td:
        rc, out, _err = _run_storm(
            [
                "--url", srv.url,
                "--cycles", "5",
                "--probe", "on",
                "--wait-s", "0.01",
                "--stop-delay", "0.01",
                "--output-dir", td,
            ],
            {"REBOT_OPERATOR_PIN": st.pin},
        )
        assert rc != 0, f"lease loss must exit non-zero, stdout={out}"
        assert st.jogs_after_lease_loss == 0, "no further motion commands allowed after lease_lost"
        meta = json.loads((Path(td) / "run_meta.json").read_text(encoding="utf-8"))
        assert "lease_lost" in meta["stop_reason"], meta
        assert meta["cycles_done"] == 1


def test_park_failure_exits_nonzero() -> None:
    for mode in ("reject", "terminal_failed", "stays_torqued"):
        st = FakeArmdState(park_fail_mode=mode)
        with FakeArmdServer(st) as srv, tempfile.TemporaryDirectory() as td:
            rc, _out, _err = _run_storm(
                [
                    "--url", srv.url,
                    "--cycles", "1",
                    "--probe", "on",
                    "--wait-s", "0.01",
                    "--stop-delay", "0.01",
                    "--output-dir", td,
                ],
                {"REBOT_OPERATOR_PIN": st.pin},
            )
            assert rc != 0, f"park_fail_mode={mode} must exit non-zero"
            meta = json.loads((Path(td) / "run_meta.json").read_text(encoding="utf-8"))
            assert meta["park_confirmed"] is False, f"{mode}: {meta}"


def test_non_loopback_plaintext_http_refuses_sending_pin() -> None:
    try:
        storm.require_secure_operator_transport("http://192.168.1.50:8765")
        raise AssertionError("expected INSECURE_TRANSPORT")
    except RuntimeError as exc:
        assert "INSECURE_TRANSPORT" in str(exc)


def test_happy_path_confirmed_park_auth_and_report_integration() -> None:
    st = FakeArmdState(auth_enforced=True, pin="654321")
    with FakeArmdServer(st) as srv, tempfile.TemporaryDirectory() as td:
        rc, out, err = _run_storm(
            [
                "--url", srv.url,
                "--cycles", "2",
                "--probe", "interleave",
                "--block", "1",
                "--speed-scale", "0.3",
                "--j1-delta", "0.10",
                "--load-tag", "vision_on_policy_off",
                "--run-id", "stub-run-1",
                "--wait-s", "0.01",
                "--stop-delay", "0.01",
                "--output-dir", td,
            ],
            {"REBOT_OPERATOR_PIN": st.pin, "REBOT_ALLOW_INSECURE_OPERATOR_AUTH": None},
        )
        assert rc == 0, f"expected rc=0, got {rc}\nstdout={out}\nstderr={err}"
        assert st.pin not in out and st.pin not in err, "PIN must never be printed"
        assert st.last_jog_body is not None and st.last_jog_body.get("speed_scale") == 0.3
        meta = json.loads((Path(td) / "run_meta.json").read_text(encoding="utf-8"))
        assert st.pin not in json.dumps(meta), "PIN must never be written to run_meta.json"
        assert meta["park_confirmed"] is True
        assert meta["final_safety_state"] == "Idle"
        assert meta["final_is_torqued"] is False
        assert len(meta["blocks"]) == 2
        assert meta["blocks"][0]["probe_enabled"] is False
        assert meta["blocks"][1]["probe_enabled"] is True

        # Verify generated rt_probe.jsonl parses cleanly with run_boundary and passes qualification!
        jsonl_path = Path(td) / "rt_probe.jsonl"
        meta_j, boundary, recs = rep.load_jsonl(jsonl_path)
        assert boundary is not None and boundary["run_id"] == "stub-run-1"
        assert boundary["load_tag"] == "vision_on_policy_off"
        report = rep.analyze_runs([(str(jsonl_path), meta_j, boundary, recs)], run_id_filter="stub-run-1")
        assert report["valid"] is True, report
        assert report["candidate_budgets"]["stop"]["evaluated"] is True
        assert report["candidate_budgets"]["stop"]["budget_units"] > 0


def run_all() -> None:
    test_wrong_arm_refused_before_enable()
    test_lease_loss_mid_cycle_stops_motion_and_exits_nonzero()
    test_park_failure_exits_nonzero()
    test_non_loopback_plaintext_http_refuses_sending_pin()
    test_happy_path_confirmed_park_auth_and_report_integration()
    print("so_stop_storm.py fake-armd stub tests PASSED (5/5)")


if __name__ == "__main__":
    run_all()
