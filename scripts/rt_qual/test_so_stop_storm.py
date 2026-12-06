#!/usr/bin/env python3
"""Tests for redesigned `scripts/rt_qual/so_stop_storm.py` using real `rebot` SDK types + minimal `Arm` double."""

from __future__ import annotations

import json
import sys
import tempfile
import threading
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import rt_probe_report as rep  # noqa: E402
import so_stop_storm as storm  # noqa: E402

COMPANION_DIR = Path("/home/harvest/project/rebot-companion")
if not (COMPANION_DIR / "rebot").is_dir():
    print(f"SKIP: companion SDK checkout not found at {COMPANION_DIR}")
    sys.exit(0)
sys.path.insert(0, str(COMPANION_DIR))

from rebot.client import ActionStatus, ArmStatus, JointLimit, ObservationSchema  # noqa: E402
from rebot.errors import ActionFailed, ArmFaultError, LeaseError, UnloadFailed  # noqa: E402


class _FakeHttpResp:
    def __init__(self, status: int, payload: Any) -> None:
        self.status = status
        self.status_code = status
        self._payload = payload
        self.text = payload if isinstance(payload, str) else json.dumps(payload)

    def raise_for_status(self) -> None:
        if self.status >= 400:
            raise RuntimeError(f"HTTP {self.status}")

    def json(self) -> Any:
        return json.loads(self.text) if isinstance(self._payload, str) else self._payload


class _FakeClient:
    def __init__(self, arm: _FakeArm) -> None:
        self._arm = arm
        self.toggles: list[bool] = []
        self.releases_total = 100
        self.probe_records: list[dict[str, Any]] = []

    def get_tick_stats(self) -> dict[str, Any]:
        return {"releases_total": self.releases_total, "rt_probe_compiled": True, "rt_probe": self._arm.probe_enabled}

    def request(self, method: str, path: str, json: Any = None, params: Any = None, timeout: float = 5.0) -> _FakeHttpResp:  # noqa: A002
        if method == "POST" and path == "/api/v1/diagnostics/rt-probe":
            self._arm.probe_enabled = bool(json["enabled"])
            self.toggles.append((self._arm.probe_enabled, self._arm.torqued, self._arm.safety_state))
            return _FakeHttpResp(200, {"enabled": self._arm.probe_enabled, "drops": 0, "records": len(self.probe_records)})
        if method == "GET" and path == "/api/v1/diagnostics/rt-probe":
            meta = {
                "type": "meta",
                "enabled": self._arm.probe_enabled,
                "session_id": 1,
                "ring_capacity": 8192,
                "drops": 0,
                "store_evicted": 0,
                "total_drained": len(self.probe_records),
                "count": len(self.probe_records),
            }
            lines = [__import__("json").dumps(meta)] + [__import__("json").dumps(r) for r in self.probe_records]
            if params and params.get("clear") == "1":
                self.probe_records = []
            return _FakeHttpResp(200, "\n".join(lines) + "\n")
        return _FakeHttpResp(404, {"error": "not_found"})


class _FakeArm:
    """Minimal SDK-faithful `Arm` double sharing real `rebot` types & exceptions."""

    def __init__(
        self,
        *,
        profile_id: str = "so_arm101",
        dof: int = 6,
        feetech: bool = True,
        lease_loss_on_cycle: int | None = None,
        park_mode: str = "ok",
        jog_outcomes: list[str] | None = None,
    ) -> None:
        self.schema = ObservationSchema(
            dof=dof,
            joint_names=[f"j{i}" for i in range(dof)],
            limits=[
                JointLimit(name=f"j{i}", min_position=-2.0, max_position=2.0, max_velocity=1.0, max_acceleration=2.0)
                for i in range(dof)
            ],
            fields=[],
            profile_id=profile_id,
            feetech_joints=[{"id": i + 1} for i in range(dof)] if feetech else None,
        )
        self.client = _FakeClient(self)
        self.probe_enabled = False
        self.enabled = False
        self.torqued = False
        self.safety_state = "Idle"
        self.fault: dict | None = None
        self.positions = [0.0] * dof
        self.enable_calls = 0
        self.home_calls = 0
        self.jog_calls = 0
        self.stop_calls = 0
        self.park_calls = 0
        self.lease_loss_on_cycle = lease_loss_on_cycle
        self.park_mode = park_mode
        self.jog_outcomes = list(jog_outcomes or [])
        self._stop_ev = threading.Event()
        self._cycle = 0

    def __enter__(self) -> _FakeArm:
        return self

    def __exit__(self, *exc: Any) -> None:
        pass

    def state(self) -> ArmStatus:
        return ArmStatus(
            timestamp=1.0,
            positions=list(self.positions),
            velocities=[0.0] * self.schema.dof,
            torques=[0.0] * self.schema.dof,
            temperatures=[30.0] * self.schema.dof,
            is_torqued=self.torqued,
            safety_state=self.safety_state,
            epoch_id=1,
            fault=self.fault,
        )

    def enable(self) -> None:
        self.enable_calls += 1
        self.enabled = True
        self.torqued = True
        self.safety_state = "Armed"

    def home(self) -> None:
        self.home_calls += 1
        self._stop_ev.clear()
        self.positions = [0.0] * self.schema.dof

    def move_joints(self, positions: list[float]) -> ArmStatus:
        self.jog_calls += 1
        self._cycle += 1
        outcome = self.jog_outcomes[self._cycle - 1] if self._cycle <= len(self.jog_outcomes) else "STOPPED"
        if self.lease_loss_on_cycle == self._cycle:
            raise LeaseError("lease preempted", reason="preempted")
        self._stop_ev.wait(timeout=0.5)
        if outcome == "STOPPED":
            if self.probe_enabled:
                self._append_probe_records(with_stop=True)
            act = ActionStatus(id=self._cycle, kind="joint_move", state="cancelled", code="STOPPED", message="stopped")
            raise ActionFailed("STOPPED", "stopped by operator", act, self.state())
        if outcome == "COMPLETED":
            if self.probe_enabled:
                self._append_probe_records(with_stop=False)
            return self.state()
        if outcome == "TORQUE_LIMIT":
            act = ActionStatus(id=self._cycle, kind="joint_move", state="failed", code="TORQUE_LIMIT", message="limit")
            raise ActionFailed("TORQUE_LIMIT", "torque limit", act, self.state())
        if outcome == "FAULT":
            self.safety_state = "Fault"
            self.fault = {"code": "SERVO_FAULT", "message": "fault", "recoverable": False}
            raise ArmFaultError(self.state())
        raise RuntimeError(f"unknown outcome {outcome}")

    def stop(self) -> None:
        self.stop_calls += 1
        self._stop_ev.set()

    def park(self) -> None:
        self.park_calls += 1
        if self.park_mode == "unload_failed":
            raise UnloadFailed(self.state())
        if self.park_mode == "stays_torqued":
            self.torqued = True
            self.safety_state = "Armed"
            return
        self.torqued = False
        self.safety_state = "Idle"

    def _append_probe_records(self, *, with_stop: bool) -> None:
        self.client.releases_total += 1
        seq1 = self.client.releases_total
        self.client.probe_records.append(
            {
                "session_id": 1,
                "release_seq": seq1,
                "period_ns": 20_000_000,
                "event_class": "periodic",
                "skip_reason_bits": 0,
                "tx_flags": 1,
                "repeated_hold": False,
                "feetech_shutdown_proof": False,
                "shadow_ran": True,
                "t_scheduled_ns": seq1 * 20_000_000,
                "t_wake_ns": seq1 * 20_000_000,
                "t_urgent_accepted_ns": 0,
                "t_last_tx_done_ns": 0,
                "t_slot_enter_ns": seq1 * 20_000_000 + 5_000_000,
                "t_slot_done_ns": seq1 * 20_000_000 + 5_000_000,
                "t_release_end_ns": seq1 * 20_000_000 + 6_000_000,
                "t_next_planned_ns": (seq1 + 1) * 20_000_000,
                "t_next_wake_ns": (seq1 + 1) * 20_000_000 + 100_000,
                "wake_skipped": 0,
                "overrun_skipped": 0,
                "next_wake_skipped": 0,
                "shadow_reducer_ns": 400_000,
                "shadow_reducer_cpu_ns": 400_000,
                "shadow_reducer_items": 4,
                "shadow_reducer_max_item_ns": 150_000,
            }
        )
        if with_stop:
            self.client.releases_total += 1
            seq2 = self.client.releases_total
            self.client.probe_records.append(
                {
                    "session_id": 1,
                    "release_seq": seq2,
                    "period_ns": 20_000_000,
                    "event_class": "stop",
                    "skip_reason_bits": 0,
                    "tx_flags": 1 | (1 << 8),
                    "repeated_hold": False,
                    "feetech_shutdown_proof": False,
                    "shadow_ran": False,
                    "t_scheduled_ns": seq2 * 20_000_000,
                    "t_wake_ns": seq2 * 20_000_000,
                    "t_urgent_accepted_ns": seq2 * 20_000_000 + 200_000,
                    "t_last_tx_done_ns": seq2 * 20_000_000 + 1_200_000,
                    "t_slot_enter_ns": seq2 * 20_000_000 + 7_500_000,
                    "t_slot_done_ns": seq2 * 20_000_000 + 7_500_000,
                    "t_release_end_ns": seq2 * 20_000_000 + 8_000_000,
                    "t_next_planned_ns": (seq2 + 1) * 20_000_000,
                    "t_next_wake_ns": (seq2 + 1) * 20_000_000 + 100_000,
                    "wake_skipped": 0,
                    "overrun_skipped": 0,
                    "next_wake_skipped": 0,
                    "shadow_reducer_max_item_ns": 0,
                }
            )


def _run_with(fake: _FakeArm, out_dir: Path, extra_args: list[str]) -> int:
    def ctor(host: str, port: int = 18852, enable: bool = True, park_on_exit: bool = True) -> _FakeArm:
        assert enable is False, "must construct Arm with enable=False for preflight before torque enable"
        assert park_on_exit is False, "must not let Arm.__exit__ auto-recover faults"
        return fake

    return storm.main(
        [
            "--host",
            "127.0.0.1",
            "--port",
            "18852",
            "--wait-s",
            "0",
            "--toggle-settle-s",
            "0",
            "--phase-scale",
            "0.01",
            "--output-dir",
            str(out_dir),
            *extra_args,
        ],
        arm_cls=ctor,
    )


def test_wrong_arm_refused_before_enable() -> None:
    fake = _FakeArm(profile_id="rebot_b601_dm", dof=7, feetech=False)
    with tempfile.TemporaryDirectory() as td:
        rc = _run_with(fake, Path(td), ["--cycles", "2"])
    assert rc != 0
    assert fake.enable_calls == 0
    assert fake.home_calls == 0
    assert fake.jog_calls == 0


def test_lease_loss_mid_cycle_stops_motion_and_exits_nonzero() -> None:
    fake = _FakeArm(lease_loss_on_cycle=2)
    with tempfile.TemporaryDirectory() as td:
        rc = _run_with(fake, Path(td), ["--cycles", "5", "--probe", "on"])
        meta = json.loads((Path(td) / "run_meta.json").read_text())
    assert rc != 0
    assert fake.jog_calls == 2, f"must stop immediately on lease loss; got {fake.jog_calls} jogs"
    assert fake.park_calls == 0, "must not park after lease loss"
    assert "lease_lost" in meta["stop_reason"]


def test_park_failure_exits_nonzero() -> None:
    for mode in ("unload_failed", "stays_torqued"):
        fake = _FakeArm(park_mode=mode)
        with tempfile.TemporaryDirectory() as td:
            rc = _run_with(fake, Path(td), ["--cycles", "1", "--probe", "on"])
            meta = json.loads((Path(td) / "run_meta.json").read_text())
        assert rc != 0, f"park_mode={mode} must exit non-zero"
        assert meta["park_confirmed"] is False


def test_stop_counted_only_on_stopped_and_report_integration() -> None:
    # Cycle 1: STOPPED (counted), Cycle 2: COMPLETED before stop (NOT counted),
    # Cycle 3: TORQUE_LIMIT (NOT counted), Cycle 4: STOPPED (counted).
    fake = _FakeArm(jog_outcomes=["STOPPED", "COMPLETED", "TORQUE_LIMIT", "STOPPED"])
    with tempfile.TemporaryDirectory() as td:
        out_dir = Path(td)
        rc = _run_with(fake, out_dir, ["--cycles", "4", "--probe", "on", "--run-id", "r-ok", "--load-tag", "vision"])
        meta = json.loads((out_dir / "run_meta.json").read_text())
        assert rc == 0, meta
        assert meta["stops_counted"] == 2, meta
        assert meta["outcomes"]["STOPPED"] == 2
        assert meta["outcomes"]["completed_before_stop"] == 1
        assert meta["outcomes"]["action_failed:TORQUE_LIMIT"] == 1
        assert meta["park_confirmed"] is True

        # Check rt_probe.jsonl integrates cleanly with rt_probe_report.py (required_loads=("vision",), min_stops=2)
        pmeta, pbounds, precs = rep.load_jsonl(out_dir / "rt_probe.jsonl")
        report = rep.analyze_runs(
            [(str(out_dir / "rt_probe.jsonl"), pmeta, pbounds, precs)],
            required_loads=("vision",),
            min_stops=2,
        )
        assert report["valid"] is True, report
        assert report["seq_gap_count"] == 0
        assert report["stops_by_load"]["vision"] == 2
        assert report["candidate_budgets"]["stop"]["budget_units"] > 0


def test_interleave_toggles_while_parked_and_fault_never_cleared() -> None:
    fake = _FakeArm()
    with tempfile.TemporaryDirectory() as td:
        rc = _run_with(fake, Path(td), ["--cycles", "4", "--probe", "interleave", "--block", "2"])
        meta = json.loads((Path(td) / "run_meta.json").read_text())
    assert rc == 0, meta
    assert fake.park_calls == 2, f"expected park after each block, got {fake.park_calls}"
    # Every probe toggle (block 0 off, block 1 on, final off) happened while parked (untorqued + Idle)
    assert fake.client.toggles == [(False, False, "Idle"), (True, False, "Idle"), (False, False, "Idle")], fake.client.toggles

    fake_fault = _FakeArm(jog_outcomes=["STOPPED", "FAULT"])
    with tempfile.TemporaryDirectory() as td:
        rc = _run_with(fake_fault, Path(td), ["--cycles", "4", "--probe", "on"])
        meta = json.loads((Path(td) / "run_meta.json").read_text())
    assert rc != 0
    assert fake_fault.jog_calls == 2
    assert fake_fault.park_calls == 0, "must never park or clear faults after ArmFaultError"
    assert "fault:" in meta["stop_reason"]


def run_all() -> None:
    test_wrong_arm_refused_before_enable()
    test_lease_loss_mid_cycle_stops_motion_and_exits_nonzero()
    test_park_failure_exits_nonzero()
    test_stop_counted_only_on_stopped_and_report_integration()
    test_interleave_toggles_while_parked_and_fault_never_cleared()
    print("so_stop_storm.py SDK double tests PASSED (5/5)")


if __name__ == "__main__":
    run_all()
