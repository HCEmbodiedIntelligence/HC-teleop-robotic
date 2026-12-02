"""Exercise the ordinary aiohttp startup and shutdown, with physical devices replaced."""
import asyncio
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
from aiohttp import web
from aiohttp.test_utils import TestServer

from middleware.core.app import MiddlewareRuntime, create_app
from middleware.core.config import ConfigStore
from middleware.platform_device.__main__ import camera_task
from middleware.platform_device.gateway_video import CAMERA_IDS


def configure_runtime(monkeypatch, tmp_path):
    async def start(runtime):
        runtime.cameras.update({name: object() for name in CAMERA_IDS})

    monkeypatch.setattr(MiddlewareRuntime, "start", start)
    monkeypatch.setattr(MiddlewareRuntime, "stop", AsyncMock())
    monkeypatch.setenv("HC_MIDDLEWARE_LOG_DIR", str(tmp_path / "logs"))
    monkeypatch.setenv("HC_TELEOP_ROBOT_TOKEN", "test-only-token")
    return ConfigStore(tmp_path / "config.yaml")


@pytest.mark.parametrize("mode", ["observe", "live"])
def test_gateway_heartbeats_from_one_managed_agent_and_releases_on_shutdown(tmp_path, monkeypatch, mode):
    store = configure_runtime(monkeypatch, tmp_path)
    calls = []
    launch = asyncio.create_subprocess_exec

    async def record_launch(*args, **kwargs):
        child = await launch(*args, **kwargs)
        calls.append((args, child))
        return child

    monkeypatch.setattr(asyncio, "create_subprocess_exec", record_launch)

    async def run():
        online, released = asyncio.Event(), asyncio.Event()
        identities = set()
        heartbeats = []
        # The live sink may contact only a temporary Unix service for this test.
        monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
        async def stop_runtime(runtime):
            assert released.is_set()

        monkeypatch.setattr(MiddlewareRuntime, "stop", stop_runtime)


        async def sync(request):
            assert request.headers["Authorization"] == "Bearer test-only-token"
            body = await request.json()
            identities.add(body["instance_id"])
            if body.get("release"):
                released.set()
            else:
                heartbeats.append(body)
                if len(heartbeats) >= 2:
                    online.set()
            return web.json_response({"session_id": "06b7dc12-666e-41b1-9066-4ae4053049a5"})

        platform = web.Application()
        platform.router.add_post("/api/v1/robot-ingest/teleoperation/sync", sync)
        async with TestServer(platform) as api:
            path = tmp_path / "device.json"
            path.write_text(json.dumps(dict(name="test gateway", base_url=str(api.make_url("/")),
                                            mode=mode, video_source="gateway")))
            monkeypatch.setenv("HC_TELEOP_DEVICE_CONFIG", str(path))
            for name in CAMERA_IDS:
                assert camera_task(SimpleNamespace(config={"id": name})) is None
            async with TestServer(create_app(store, listen_port=17786)):
                await asyncio.wait_for(online.wait(), 8)
                assert len(calls) == 1
                assert calls[0][0][-2:] == ("--gateway-port", "17786")
            assert released.is_set()
            assert calls[0][1].returncode == 0
            assert len(identities) == 1

    asyncio.run(run())


@pytest.mark.parametrize("camera_worker", [False, True])
def test_legacy_modes_do_not_start_a_parent_agent(tmp_path, monkeypatch, camera_worker):
    store = configure_runtime(monkeypatch, tmp_path)
    if camera_worker:
        path = tmp_path / "device.json"
        path.write_text(json.dumps(dict(name="single camera", camera_id="head",
                                        base_url="http://127.0.0.1")))
        monkeypatch.setenv("HC_TELEOP_DEVICE_CONFIG", str(path))
    else:
        monkeypatch.delenv("HC_TELEOP_DEVICE_CONFIG", raising=False)
    launch = AsyncMock(side_effect=AssertionError("unexpected gateway subprocess"))
    monkeypatch.setattr(asyncio, "create_subprocess_exec", launch)

    async def run():
        async with TestServer(create_app(store)):
            launch.assert_not_called()

    asyncio.run(run())
