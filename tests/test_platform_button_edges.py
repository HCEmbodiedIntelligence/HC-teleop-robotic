"""Offline edge validation. These tests have no control sink or middleware service."""
import pytest

from middleware.platform_device.button_edges import ButtonEdges
from middleware.platform_device.input import ClockBounds


def sample(button, edge, seq, seconds):
    return dict(button=button, edge=edge, seq=seq, time_ms=seconds * 1000)


def clock_and_edges():
    proof = ClockBounds()
    proof.record(10, 10.002, 10_001)
    edges = ButtonEdges()
    edges.started = 10
    return proof, edges


def test_requires_observed_release_and_ignores_duplicate_or_reordered_inputs():
    proof, edges = clock_and_edges()
    with pytest.raises(ValueError, match="release"):
        edges.accept(sample("A", "down", 1, 10.02), proof, 100, 10.04)
    assert edges.accept(sample("B", "up", 1, 10.02), proof, 100, 10.04) is None
    assert edges.accept(sample("A", "up", 2, 10.03), proof, 100, 10.04) is None
    assert edges.accept(sample("A", "down", 3, 10.04), proof, 100, 10.06) > 10.06
    for frame in (sample("A", "down", 3, 10.04), sample("A", "up", 2, 10.05)):
        with pytest.raises(ValueError, match="Duplicate"):
            edges.accept(frame, proof, 100, 10.06)


def test_clock_proof_and_connection_freshness():
    proof, edges = clock_and_edges()
    frame = sample("A", "up", 1, 10.02)
    with pytest.raises(ValueError, match="proof"):
        edges.accept(frame, ClockBounds(), 100, 10.05)
    with pytest.raises(ValueError, match="expired"):
        edges.accept(frame, proof, 100, 10.5)
    edges.started = 10.04
    with pytest.raises(ValueError, match="predates"):
        edges.accept(frame, proof, 100, 10.05)


def test_b_blocks_simultaneous_a():
    proof, edges = clock_and_edges()
    for key in ("A", "B"):
        assert edges.accept(sample(key, "up", 1, 10.02), proof, 100, 10.03) is None
    assert edges.accept(sample("B", "down", 2, 10.04), proof, 100, 10.05) > 10.05
    with pytest.raises(ValueError, match="release"):
        edges.accept(sample("A", "down", 2, 10.04), proof, 100, 10.05)


def test_reliable_edges_require_verified_relay_and_b_closes_existing_motion_window():
    import asyncio
    import json
    import time
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock
    from uuid import uuid4
    from middleware.platform_device.peer import Peer

    async def exercise():
        now = time.monotonic()
        peer = Peer.__new__(Peer)
        peer.id = str(uuid4())
        peer.pc = SimpleNamespace(connectionState="connected")
        peer.events = SimpleNamespace(readyState="open")
        peer.closed = False
        peer.profile = "hc-pico-v2"
        peer.timing = "bounded-v1"
        peer.remote_relays = {("127.0.0.1", 9999)}
        peer.route_ready = lambda: True
        peer.lease_valid = lambda: True
        peer.operator_buttons = AsyncMock(return_value=(True, ""))
        peer.button_edges = ButtonEdges()
        peer.button_edges.started = now-1
        peer.button_tasks = set()
        peer.button_generation = 0
        peer.button_lock = asyncio.Lock()
        peer.reply = Mock()
        peer.sink = SimpleNamespace(stop=Mock())
        peer.pico = None
        peer.window = SimpleNamespace(clock=ClockBounds(), limit=100, enabled=True,
                                      base_stamp=1, start=now-.02, last=now, last_age_upper_ms=5.)
        peer.window.clock.record(now-.02, now, (now-.01)*1000)
        peer.enable_id = "old"
        peer.pending = peer.flush_handle = None
        peer.first_motion_ms = 10
        peer.motion_messages = peer.enable_message_count = 1

        async def send(button, edge, seq):
            msg = dict(version=1, type="safety_button", session_id=peer.id, request_id=str(uuid4()),
                       input_profile=peer.profile, button=button, edge=edge, seq=seq, time_ms=time.monotonic()*1000)
            peer.command(json.dumps(msg))
            await asyncio.gather(*peer.button_tasks)
            return peer.reply.call_args.kwargs["accepted"]
        assert await send("B", "up", 1)
        peer.route_ready = lambda: False
        assert not await send("B", "down", 2)
        assert peer.window.enabled
        peer.route_ready = lambda: True
        assert await send("B", "down", 2)
        assert not peer.window.enabled and peer.enable_id is None
        peer.sink.stop.assert_not_called()
        assert not await send("B", "down", 2)
        assert peer.operator_buttons.await_count == 2
        peer.lease_valid = lambda: False
        assert not await send("A", "up", 3)
        assert peer.operator_buttons.await_count == 2

    asyncio.run(exercise())
