"""Malformed command datagrams are ignored and counted; valid ones are applied whole."""
import json
import socket

import numpy as np

from rebot_sim.server import DOF, PROTOCOL_VERSION, Simulator


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def hello(sim, addr, nonce=1):
    sim.handle(json.dumps({"v": PROTOCOL_VERSION, "type": "hello", "seq": nonce}).encode(), addr)


def cmd(sim, **kw) -> bytes:
    msg = {"v": PROTOCOL_VERSION, "type": "cmd", "session": sim.session, "writer_id": sim.writer_id, "seq": 1, "enable": True}
    msg.update(kw)
    return json.dumps(msg).encode()


def pos(q: float) -> dict:
    return {"mode": "pos_vel", "q": q, "vlim": 1.0}


def test_malformed_commands_change_nothing():
    sim = Simulator(free_udp_port())
    try:
        hello(sim, ("127.0.0.1", 1))
        good = [pos(0.1 * i) for i in range(DOF)]
        sim.handle(cmd(sim, seq=5, targets=good), ("127.0.0.1", 1))
        assert sim.ack == 5 and sim.motors.enabled
        q_before = sim.motors.q_t.copy()
        bad_targets = [pos(0.5)] * (DOF - 1) + [{"mode": "pos_vel", "q": "x"}]
        nan = [pos(0.5)] * (DOF - 1) + [{"mode": "pos_vel", "q": 1e400}]
        mit_bad = [{"mode": "mit", "q": 0.2, "kp": [1]}] * DOF
        bad = [
            b"\xff\xfe", b"[1, 2]", b"null", b"\"cmd\"", b"{\"v\": 1, \"type\": \"cmd\", \"targets\": [",
            cmd(sim, targets="abc"), cmd(sim, targets=[1] * DOF), cmd(sim, targets=[pos(0.5)] * (DOF + 1)),
            cmd(sim, targets=bad_targets), cmd(sim, targets=nan), cmd(sim, targets=mit_bad),
            cmd(sim, enable="false", targets=good), cmd(sim, seq="7", targets=good), cmd(sim, seq=True), cmd(sim, seq=-1),
            json.dumps({"v": PROTOCOL_VERSION, "type": "cmd", "session": sim.session, "writer_id": sim.writer_id, "seq": 9, "enable": False, "targets": [{"mode": "x"}] * DOF}).encode(),
        ]
        for i, payload in enumerate(bad):
            sim.handle(payload, ("127.0.0.1", 1))
            assert sim.rejected == i + 1, payload
        assert np.array_equal(sim.motors.q_t, q_before), "a malformed packet changed targets"
        assert sim.ack == 5 and sim.motors.enabled, "a malformed packet changed ack or enable"
        sim.handle(cmd(sim, seq=6, enable=False), ("127.0.0.1", 1))
        assert sim.ack == 6 and not sim.motors.enabled
    finally:
        sim.sock.close()


def test_target_only_command_preserves_torque_state():
    sim = Simulator(free_udp_port())
    try:
        hello(sim, ("127.0.0.1", 1))
        good = [pos(0.2 * i) for i in range(DOF)]
        # Disabled peer stays disabled on target-only packet (no `enable` field or `enable: null`).
        assert not sim.motors.enabled
        sim.handle(
            json.dumps({"v": PROTOCOL_VERSION, "type": "cmd", "session": sim.session, "writer_id": sim.writer_id, "seq": 1, "targets": good}).encode(),
            ("127.0.0.1", 1),
        )
        assert sim.ack == 1 and not sim.motors.enabled and sim.rejected == 0
        sim.handle(
            json.dumps({"v": PROTOCOL_VERSION, "type": "cmd", "session": sim.session, "writer_id": sim.writer_id, "seq": 2, "enable": None, "targets": good}).encode(),
            ("127.0.0.1", 1),
        )
        assert sim.ack == 2 and not sim.motors.enabled and sim.rejected == 0

        # Explicit enable energizes; subsequent target-only packet preserves enabled state.
        sim.handle(cmd(sim, seq=3, enable=True), ("127.0.0.1", 1))
        assert sim.ack == 3 and sim.motors.enabled
        sim.handle(
            json.dumps({"v": PROTOCOL_VERSION, "type": "cmd", "session": sim.session, "writer_id": sim.writer_id, "seq": 4, "targets": good}).encode(),
            ("127.0.0.1", 1),
        )
        assert sim.ack == 4 and sim.motors.enabled

        # Empty cmd (neither enable nor targets) is rejected.
        sim.handle(
            json.dumps({"v": PROTOCOL_VERSION, "type": "cmd", "session": sim.session, "writer_id": sim.writer_id, "seq": 5}).encode(),
            ("127.0.0.1", 1),
        )
        assert sim.ack == 4 and sim.rejected == 1
    finally:
        sim.sock.close()


def test_j2_j3_rest_on_their_stops_at_home():
    # at q = 0 (J2 / J3 upper stops) gravity pushes both into the stop: it carries the load
    # and the motor torque stays near 0, as on the real arm; off the stop the motor holds it
    sim = Simulator(free_udp_port())
    sim.motors.set_enabled(True)
    for _ in range(1000):
        sim.step()
    tau = sim.motors.reported_torque()
    bias = sim.data.qfrc_bias[sim.motors.dofs[:6]]
    assert bias[2] < -5.0 and bias[1] < -0.5, bias
    assert abs(tau[1]) < 0.5 and abs(tau[2]) < 1.0, tau
    q = sim.motors.idx.motor_positions(sim.data)
    assert 0.0 <= q[2] < 0.005 and 0.0 <= q[1] < 0.005, q
    sim.motors.q_t[2] = -0.3
    for _ in range(1500):
        sim.step()
    q = sim.motors.idx.motor_positions(sim.data)
    tau = sim.motors.reported_torque()
    assert abs(q[2] + 0.3) < 0.01 and tau[2] < -3.0, (q, tau)
    sim.sock.close()


def test_command_requires_session():
    sim = Simulator(free_udp_port())
    try:
        hello(sim, ("127.0.0.1", 1))
        sim.handle(
            json.dumps({"v": PROTOCOL_VERSION, "type": "cmd", "writer_id": sim.writer_id, "seq": 1, "enable": True}).encode(),
            ("127.0.0.1", 1),
        )
        assert sim.rejected == 1
        assert sim.applied_seq == sim.enable_seq == 0
        assert not sim.motors.enabled
    finally:
        sim.sock.close()


def test_v2_orders_commands_and_attributes_applied_state():
    addr = ("127.0.0.1", 1)
    sim = Simulator(free_udp_port())
    restarted = Simulator(free_udp_port())
    try:
        hello(sim, addr)
        hello(restarted, addr)
        # Command 1 (enable) was lost. A later target establishes no enable evidence.
        sim.handle(cmd(sim, seq=2, enable=None, targets=[pos(0.1)] * DOF), addr)
        state = json.loads(sim.state_datagram())
        assert state["applied_seq"] == 2 and state["enable_seq"] == 0
        assert state["mode_seq"] == [2] * DOF
        assert not state["enabled"]

        sim.handle(cmd(sim, seq=1, enable=True), addr)
        sim.handle(cmd(sim, seq=3, session=0, enable=True), addr)
        assert sim.rejected == 2 and not sim.motors.enabled
        assert sim.applied_seq == 2

        stale_enable = cmd(sim, seq=3, enable=True)
        restarted.handle(stale_enable, addr)
        state = json.loads(restarted.state_datagram())
        assert restarted.rejected == 1 and state["session"] != sim.session
        assert state["applied_seq"] == state["enable_seq"] == 0 and not state["enabled"]

        restarted.handle(cmd(restarted, seq=4, enable=True), addr)
        mit = {"mode": "mit", "q": 0.2}
        restarted.handle(cmd(restarted, seq=5, enable=None, hold_targets=[mit] + [None] * (DOF - 1)), addr)
        state = json.loads(restarted.state_datagram())
        assert state["enabled"] and state["enable_seq"] == 4 and state["applied_seq"] == 5
        assert state["modes"] == ["mit"] + ["pos_vel"] * (DOF - 1)
        assert state["mode_seq"] == [5] + [4] * (DOF - 1)
    finally:
        sim.sock.close()
        restarted.sock.close()


def test_reconnecting_writer_cannot_inherit_a_delayed_enable():
    sim = Simulator(free_udp_port())
    old_addr = ("127.0.0.1", 1)
    new_addr = ("127.0.0.1", 2)
    try:
        hello(sim, old_addr, nonce=11)
        old_writer = sim.writer_id
        old_enable = cmd(sim, seq=1, enable=True)
        hello(sim, new_addr, nonce=12)
        new_writer = sim.writer_id
        assert new_writer > old_writer
        hello(sim, new_addr, nonce=12)  # Retry is idempotent.
        hello(sim, old_addr, nonce=11)  # Delayed hello cannot reclaim the writer.
        sim.handle(old_enable, old_addr)
        sim.handle(old_enable, new_addr)
        state = json.loads(sim.state_datagram())
        assert state["writer_id"] == new_writer and state["hello_nonce"] == 12
        assert state["applied_seq"] == state["enable_seq"] == 0
        assert not state["enabled"]

        sim.handle(cmd(sim, seq=1, enable=True), new_addr)
        state = json.loads(sim.state_datagram())
        assert state["writer_id"] == new_writer
        assert state["applied_seq"] == state["enable_seq"] == 1
        assert state["enabled"]
    finally:
        sim.sock.close()
