import asyncio
import time
import unittest
from unittest.mock import AsyncMock, Mock, patch
from uuid import uuid4

from middleware.platform_device.agent import Agent
from middleware.platform_device.operator import operator_peer
from middleware.platform_device.peer import Peer
from middleware.platform_device.sink import Observe
from middleware.platform_sessions import (
    OperatorPlatform,
    PlatformHTTPError,
    RobotPlatform,
)


class DeviceAssignmentTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.sink = Mock(spec=Observe)
        self.sink.capabilities.return_value = {}
        self.sink.receipt.return_value = None
        with patch.dict("os.environ", HC_TELEOP_ROBOT_TOKEN="fixture"):
            self.agent = Agent(
                {"name": "bench", "base_url": "http://localhost"}, None, self.sink
            )
        self.agent.platform = AsyncMock(spec=RobotPlatform)

    async def test_release_closes_capture_even_before_peer_negotiation(self):
        sid = str(uuid4())
        command = {"session_id": sid}
        self.agent.platform.sync.side_effect = [
            {"session_id": sid, "capture_command": command},
            {},
        ]
        await self.agent.poll()
        self.sink.command.assert_called_once_with(command)
        await self.agent.poll()
        self.sink.end.assert_awaited_once_with(sid)
        self.assertIsNone(self.agent.session_id)

    async def test_instance_conflict_does_not_ack_local_receipt(self):
        self.sink.receipt.return_value = (str(uuid4()), {"request_id": str(uuid4())})
        self.agent.platform.sync.side_effect = PlatformHTTPError(409)
        with self.assertRaises(PlatformHTTPError):
            await self.agent.poll()
        self.sink.ack.assert_not_awaited()

    async def test_superseded_receipt_does_not_block_next_session(self):
        receipt = (str(uuid4()), {"request_id": str(uuid4())})
        self.sink.receipt.return_value = receipt
        sid = str(uuid4())
        self.agent.platform.sync.side_effect = [
            PlatformHTTPError(409),
            {"session_id": sid},
        ]
        await self.agent.poll()
        self.sink.ack.assert_awaited_once_with(receipt)
        self.assertEqual(self.agent.session_id, sid)

    async def test_negotiation_timeout_releases_peer_and_keeps_polling(self):
        sid = str(uuid4())
        recovered = asyncio.Event()
        requests = []

        async def sync(instance, name, **fields):
            requests.append(fields)
            if len(requests) == 1:
                return {"session_id": sid, "offer": "fixture"}
            if not fields:
                recovered.set()
            return {}

        async def timeout_answer(peer, offer):
            await asyncio.wait_for(asyncio.Future(), timeout=0)

        self.agent.cfg.update(video_source="gateway", max_lag_ms=100, watchdog_ms=180)
        self.agent.platform.sync.side_effect = sync
        with patch.object(Peer, "answer", timeout_answer):
            job = asyncio.create_task(self.agent.run())
            try:
                await asyncio.wait_for(recovered.wait(), 4)
                self.assertFalse(job.done())
                self.assertIn({"session_id": sid, "release": True}, requests)
                self.sink.end.assert_awaited_once_with(sid)
            finally:
                job.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await job

    async def test_brief_timeout_preserves_recent_lease_and_release_timeout_still_closes_sink(self):
        sid = str(uuid4())
        self.agent.session_id = sid
        self.agent.confirmed = time.monotonic()
        recovered = asyncio.Event()

        async def sync(instance, name, **fields):
            if self.agent.platform.sync.await_count == 1 or fields.get("release"):
                await asyncio.wait_for(asyncio.Future(), timeout=0)
            recovered.set()
            return {"session_id": sid}

        self.agent.platform.sync.side_effect = sync
        job = asyncio.create_task(self.agent.run())
        try:
            await asyncio.wait_for(recovered.wait(), 4)
            self.assertEqual(self.agent.session_id, sid)
            self.sink.end.assert_not_awaited()
        finally:
            job.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await job
        self.sink.end.assert_awaited_once_with(sid)
        self.sink.close.assert_awaited_once()
        self.assertTrue(self.agent.platform.sync.call_args.kwargs["release"])

    async def test_expired_lease_on_async_timeout_stops_enabled_peer_and_recovers(self):
        sid = str(uuid4())
        self.agent.cfg.update(video_source="gateway", max_lag_ms=100, watchdog_ms=180)
        peer = Peer(sid, [], None, self.sink, self.agent.cfg)
        peer.window.arm()
        self.agent.session_id, self.agent.peer = sid, peer
        self.agent.confirmed = time.monotonic() - 5
        recovered = asyncio.Event()

        async def sync(instance, name, **fields):
            if self.agent.platform.sync.await_count == 1:
                await asyncio.wait_for(asyncio.Future(), timeout=0)
            recovered.set()
            return {}

        self.agent.platform.sync.side_effect = sync
        job = asyncio.create_task(self.agent.run())
        try:
            await asyncio.wait_for(recovered.wait(), 4)
            self.assertTrue(peer.closed)
            self.assertFalse(peer.window.enabled)
            self.sink.stop.assert_called_once()
            self.sink.end.assert_awaited_once_with(sid)
            self.assertFalse(job.done())
        finally:
            job.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await job


class OperatorLeaseTests(unittest.IsolatedAsyncioTestCase):
    async def test_media_setup_failure_releases_reservation(self):
        platform = AsyncMock(spec=OperatorPlatform)
        platform.reserve.return_value = {"session_id": "sid", "ice_servers": []}
        configure = Mock(side_effect=ValueError("unsupported media"))
        with self.assertRaisesRegex(ValueError, "unsupported media"):
            async with operator_peer(platform, "robot", configure):
                self.fail("must not yield an unusable peer")
        peer, _ = configure.call_args.args
        self.assertEqual(peer.connectionState, "closed")
        platform.release.assert_awaited_once_with("robot", "sid")


class RobotUnixTransportTests(unittest.IsolatedAsyncioTestCase):
    async def test_heartbeat_uses_only_configured_unix_socket(self):
        import os
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from aiohttp import web
        from middleware.platform_device.agent import Agent
        from middleware.platform_device.sink import Observe

        received = []

        async def sync(request):
            self.assertEqual(request.headers["Authorization"], "Bearer unit-test-token")
            received.append(await request.json())
            return web.json_response({})

        app = web.Application()
        app.router.add_post("/api/v1/robot-ingest/teleoperation/sync", sync)
        runner = web.AppRunner(app)
        await runner.setup()
        try:
            with TemporaryDirectory() as directory:
                path = str(Path(directory) / "platform.sock")
                await web.UnixSite(runner, path).start()
                cfg = dict(name="robot", base_url="http://127.0.0.1:1", api_unix_socket=path)
                with patch.dict(os.environ, HC_TELEOP_ROBOT_TOKEN="unit-test-token"):
                    agent = Agent(cfg, None, Observe())
                async with agent.platform:
                    self.assertEqual(await agent.sync(), {})
                self.assertEqual(received[0]["name"], "robot")
        finally:
            await runner.cleanup()

    def test_socket_requires_absolute_path_and_disallows_public_plain_http(self):
        from middleware.platform_sessions import RobotPlatform

        for base, path in [
            ("https://platform.example", "api.sock"),
            ("http://platform.example", "/run/api.sock"),
            ("http://127.0.0.1", "api.sock"),
        ]:
            with self.subTest(base=base, path=path), self.assertRaises(ValueError):
                RobotPlatform(base, "unit-test-token", api_unix_socket=path)
