"""Regression tests for camera WebRTC signaling and status routes."""
from __future__ import annotations

import asyncio
from unittest.mock import patch

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from middleware.core.media.camera_api import register_camera_routes


class _FakeCamera:
    def __init__(self, stream_id: str, state: str = "running") -> None:
        self._id = stream_id
        self._state = state

    def status(self) -> dict[str, object]:
        return {"id": self._id, "state": self._state}

    async def offer(self, _body: dict[str, object]) -> dict[str, str]:
        return {"sdp": "v=0\r\n", "type": "answer"}


class _FakeRuntime:
    def __init__(self, camera_config: dict[str, object], cameras: dict[str, _FakeCamera]) -> None:
        self.config = {"camera": camera_config}
        self.cameras = cameras
        self.logs: list[tuple[str, str]] = []

    def _log(self, level: str, message: str) -> None:
        self.logs.append((level, message))


def _run(coro):
    return asyncio.run(coro)


def test_disabled_camera_offer_returns_reason_header_and_rate_limits_info_logs():
    async def scenario():
        runtime = _FakeRuntime({"enabled": False}, {})
        app = web.Application()
        register_camera_routes(app, runtime)

        clock = [100.0]
        with patch("middleware.core.media.camera_api.time.monotonic", side_effect=lambda: clock[0]):
            async with TestClient(TestServer(app)) as client:
                for _ in range(3):
                    resp = await client.post("/offer/head", json={"sdp": "v=0\r\n", "type": "offer"})
                    assert resp.status == 503
                    assert resp.headers.get("X-Camera-Reason") == "disabled"
                    assert await resp.text() == "camera projection is disabled"

                # Must not spam error logs on repeated headset retries.
                assert len(runtime.logs) == 1
                assert runtime.logs[0][0] == "info"
                assert "head" in runtime.logs[0][1]
                assert "disabled" in runtime.logs[0][1]

                # After cooldown expires, a single summary entry includes suppressed count.
                clock[0] += 61.0
                resp = await client.post("/offer/head", json={"sdp": "v=0\r\n", "type": "offer"})
                assert resp.status == 503
                assert len(runtime.logs) == 2
                assert runtime.logs[1][0] == "info"
                assert "suppressed 2 repeated offers" in runtime.logs[1][1]

                status_resp = await client.get("/api/camera/status")
                assert status_resp.status == 200
                payload = await status_resp.json()
                assert payload == {"state": "disabled", "enabled": False, "streams": []}

    _run(scenario())


def test_enabled_camera_without_active_streams_reports_disabled_reason():
    async def scenario():
        runtime = _FakeRuntime({"enabled": True, "streams": []}, {})
        app = web.Application()
        register_camera_routes(app, runtime)

        async with TestClient(TestServer(app)) as client:
            resp = await client.post("/api/webrtc/offer", json={"sdp": "v=0\r\n", "type": "offer"})
            assert resp.status == 503
            assert resp.headers.get("X-Camera-Reason") == "disabled"
            assert "no enabled streams" in await resp.text()
            assert len(runtime.logs) == 1
            assert runtime.logs[0][0] == "info"

    _run(scenario())


def test_missing_stream_when_other_stream_enabled_warns_once_and_reports_stream_disabled():
    async def scenario():
        runtime = _FakeRuntime({"enabled": True}, {"head": _FakeCamera("head")})
        app = web.Application()
        register_camera_routes(app, runtime)

        async with TestClient(TestServer(app)) as client:
            for _ in range(2):
                resp = await client.post("/offer/overhead", json={"sdp": "v=0\r\n", "type": "offer"})
                assert resp.status == 503
                assert resp.headers.get("X-Camera-Reason") == "stream_disabled"
                assert "overhead" in await resp.text()

            assert len(runtime.logs) == 1
            assert runtime.logs[0][0] == "warning"
            assert "overhead" in runtime.logs[0][1]

            status_resp = await client.get("/api/camera/status")
            assert status_resp.status == 200
            payload = await status_resp.json()
            assert payload["state"] == "running"
            assert payload["enabled"] is True
            assert len(payload["streams"]) == 1

    _run(scenario())



def test_snapshot_and_mjpeg_prefer_latest_jpeg_passthrough_without_reencoding():
    async def scenario():
        class _PassthroughCamera(_FakeCamera):
            def __init__(self) -> None:
                super().__init__("head")
                self.calls: list[int] = []

            def latest_jpeg(self, quality: int = 80) -> bytes:
                self.calls.append(quality)
                return b"\xff\xd8\xff\xe0fake-jpeg-" + str(quality).encode("ascii")

            def latest(self):
                raise AssertionError("latest() fallback must not be called when latest_jpeg exists")

        cam = _PassthroughCamera()
        runtime = _FakeRuntime({"enabled": True}, {"head": cam})
        app = web.Application()
        register_camera_routes(app, runtime)

        with patch("cv2.imencode", side_effect=AssertionError("main loop cv2.imencode forbidden")):
            async with TestClient(TestServer(app)) as client:
                snap = await client.get("/api/camera/snapshot/head")
                assert snap.status == 200
                assert snap.content_type == "image/jpeg"
                assert await snap.read() == b"\xff\xd8\xff\xe0fake-jpeg-85"

                stream = await client.get("/api/camera/stream/head")
                assert stream.status == 200
                chunk = await asyncio.wait_for(stream.content.readuntil(b"\r\n\r\n"), timeout=2.0)
                assert b"Content-Type: image/jpeg" in chunk
                body = await asyncio.wait_for(stream.content.readuntil(b"\r\n"), timeout=2.0)
                assert body == b"\xff\xd8\xff\xe0fake-jpeg-80\r\n"
                stream.close()
        assert cam.calls[:2] == [85, 80]

    _run(scenario())


def test_snapshot_and_mjpeg_fallback_latest_offloads_cv2_imencode_from_event_loop():
    import threading
    import numpy as np

    async def scenario():
        loop_thread_id = threading.get_ident()
        encode_threads: list[int] = []

        class _LatestOnlyCamera(_FakeCamera):
            def latest(self):
                return np.zeros((16, 16, 3), dtype=np.uint8)

        def fake_imencode(_ext, _frame, _params):
            encode_threads.append(threading.get_ident())
            return True, np.frombuffer(b"\xff\xd8\xff\xd9", dtype=np.uint8)

        runtime = _FakeRuntime({"enabled": True}, {"head": _LatestOnlyCamera("head")})
        app = web.Application()
        register_camera_routes(app, runtime)

        with patch("cv2.imencode", side_effect=fake_imencode):
            async with TestClient(TestServer(app)) as client:
                snap = await client.get("/api/camera/snapshot/head")
                assert snap.status == 200
                assert await snap.read() == b"\xff\xd8\xff\xd9"

                stream = await client.get("/api/camera/stream/head")
                assert stream.status == 200
                await asyncio.wait_for(stream.content.readuntil(b"\r\n\r\n"), timeout=2.0)
                body = await asyncio.wait_for(stream.content.readuntil(b"\r\n"), timeout=2.0)
                assert body == b"\xff\xd8\xff\xd9\r\n"
                stream.close()

        assert len(encode_threads) >= 2
        assert all(tid != loop_thread_id for tid in encode_threads)

    _run(scenario())
