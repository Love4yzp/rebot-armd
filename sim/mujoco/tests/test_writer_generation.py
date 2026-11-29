"""Writer handoffs through the production hello handler, without opening a socket."""
import json
from types import SimpleNamespace

from rebot_sim.server import PROTOCOL_VERSION, Simulator


def peer():
    sim = Simulator.__new__(Simulator)
    sim.peer = None
    sim.writer_id = 0
    sim.hello_nonce = None
    sim.hello_generation = (0, 0)
    sim.rejected = 0
    sim.motors = SimpleNamespace(dof=1)
    return sim


def hello(sim, addr, timestamp, nonce):
    packet = {
        "v": PROTOCOL_VERSION,
        "type": "hello",
        "seq": nonce,
        "hello_timestamp_ns": timestamp,
    }
    sim.handle(json.dumps(packet).encode(), addr)


def test_hello_replay_cannot_reclaim_writer_after_65_handoffs():
    sim = peer()
    old_addr = ("127.0.0.1", 10000)
    addr = ("127.0.0.1", 10001)
    hello(sim, old_addr, 100, 1)
    for timestamp in range(101, 166):
        hello(sim, addr, timestamp, timestamp)
    assert sim.writer_id == 66
    sim.applied_seq = sim.enable_seq = 12

    hello(sim, old_addr, 100, 1)
    hello(sim, addr, 165, 165)  # Current writer's retry.
    assert (sim.peer, sim.writer_id, sim.hello_generation) == (addr, 66, (165, 165))
    assert sim.applied_seq == sim.enable_seq == 12


def test_clock_older_hello_rejected_even_with_higher_random_nonce():
    sim = peer()
    addr = ("127.0.0.1", 10001)
    other = ("127.0.0.1", 10002)
    hello(sim, addr, 300, 20)
    hello(sim, other, 299, (1 << 64) - 1)
    hello(sim, other, 300, 20)
    assert (sim.peer, sim.writer_id) == (addr, 1)

    hello(sim, other, 300, 21)
    assert (sim.peer, sim.writer_id, sim.hello_nonce) == (other, 2, 21)
    hello(sim, addr, None, 1000)
    assert sim.rejected == 1
    assert (sim.peer, sim.writer_id) == (other, 2)
