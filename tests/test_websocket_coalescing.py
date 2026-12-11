import asyncio
from pathlib import Path

from middleware.core.app import MiddlewareRuntime
from middleware.core.config import validate_config


def test_high_rate_websocket_events_keep_latest_without_dropping_state_events(tmp_path: Path):
    async def exercise():
        runtime = MiddlewareRuntime(validate_config({}), tmp_path)
        delivered = []

        async def capture(event):
            delivered.append(event)

        runtime._broadcast = capture
        for sequence in range(100):
            runtime._schedule_broadcast(
                {"kind": "vr_pose", "payload": {"sequence": sequence}}
            )
        runtime._schedule_broadcast(
            {"kind": "safety_stop", "payload": {"reason": "test"}}
        )
        await asyncio.sleep(0)
        await asyncio.sleep(0)

        poses = [event for event in delivered if event["kind"] == "vr_pose"]
        stops = [event for event in delivered if event["kind"] == "safety_stop"]
        assert len(poses) == 1
        assert poses[0]["payload"]["sequence"] == 99
        assert len(stops) == 1

    asyncio.run(exercise())



def test_slow_client_times_out_and_disconnects_without_blocking_fast_clients():
    from middleware.core.media.ws_broadcaster import WebSocketBroadcaster

    class FastClient:
        def __init__(self) -> None:
            self.messages: list[str] = []
            self.closed = False

        async def send_str(self, msg: str) -> None:
            self.messages.append(msg)

        async def close(self, **_kwargs) -> None:
            self.closed = True

    class HungClient:
        def __init__(self) -> None:
            self.closed = False

        async def send_str(self, _msg: str) -> None:
            await asyncio.sleep(5.0)

        async def close(self, **_kwargs) -> None:
            self.closed = True

    async def exercise():
        broadcaster = WebSocketBroadcaster(send_timeout=0.05)
        fast = FastClient()
        hung = HungClient()
        broadcaster.clients.add(fast)  # type: ignore[arg-type]
        broadcaster.clients.add(hung)  # type: ignore[arg-type]

        loop = asyncio.get_running_loop()
        t0 = loop.time()
        await broadcaster.broadcast({"kind": "safety_stop", "payload": {"reason": "test"}})
        elapsed = loop.time() - t0

        assert elapsed < 0.35
        assert len(fast.messages) == 1
        assert hung.closed is True
        assert fast in broadcaster.clients
        assert hung not in broadcaster.clients

    asyncio.run(exercise())


def test_discrete_state_events_use_single_worker_and_bounded_queue():
    from middleware.core.media.ws_broadcaster import WebSocketBroadcaster

    async def exercise():
        delivered: list[int] = []
        started = asyncio.Event()
        gate = asyncio.Event()

        async def slow_sender(event):
            delivered.append(event["seq"])
            started.set()
            await gate.wait()

        broadcaster = WebSocketBroadcaster(send_event=slow_sender, max_queue_size=4)
        broadcaster.schedule({"kind": "state", "seq": 0})
        await asyncio.sleep(0)
        await started.wait()
        worker = broadcaster._drain_task
        assert worker is not None

        for seq in range(1, 11):
            broadcaster.schedule({"kind": "state", "seq": seq})
            assert broadcaster._drain_task is worker

        assert broadcaster.dropped_events == 6
        assert [item["seq"] for item in broadcaster._state_queue] == [7, 8, 9, 10]

        gate.set()
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        assert delivered == [0, 7, 8, 9, 10]
        await broadcaster.stop()

    asyncio.run(exercise())
