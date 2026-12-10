"""Tests for WebSocketBroadcaster bounded scheduling and slow-client timeout."""
from __future__ import annotations

import asyncio

from middleware.core.media.ws_broadcaster import WebSocketBroadcaster


class _SlowWS:
    async def send_str(self, _msg: str) -> None:
        await asyncio.sleep(5.0)


class _HealthyWS:
    def __init__(self) -> None:
        self.messages: list[str] = []

    async def send_str(self, msg: str) -> None:
        self.messages.append(msg)


def test_slow_client_times_out_and_is_evicted_without_blocking_sibling():
    async def scenario():
        broadcaster = WebSocketBroadcaster(send_timeout=0.05)
        slow = _SlowWS()
        healthy = _HealthyWS()
        broadcaster.clients.add(slow)
        broadcaster.clients.add(healthy)

        started = asyncio.get_running_loop().time()
        await broadcaster.broadcast({"kind": "status", "ok": True})
        elapsed = asyncio.get_running_loop().time() - started

        assert elapsed < 0.4
        assert len(healthy.messages) == 1
        assert slow not in broadcaster.clients
        assert healthy in broadcaster.clients

    asyncio.run(scenario())


def test_state_events_drain_via_single_bounded_worker():
    async def scenario():
        seen: list[str] = []

        async def record_send(event: dict) -> None:
            seen.append(str(event.get("kind")))

        broadcaster = WebSocketBroadcaster(send_event=record_send)
        broadcaster.schedule({"kind": "a"})
        broadcaster.schedule({"kind": "b"})
        broadcaster.schedule({"kind": "vr_pose", "seq": 1})
        await asyncio.sleep(0.05)
        await broadcaster.stop()

        assert "a" in seen and "b" in seen and "vr_pose" in seen

    asyncio.run(scenario())
