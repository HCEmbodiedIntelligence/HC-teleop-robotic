"""Tests for ROS-free WebSocket jog control, chassis dead-man watchdog, and cross-platform packaging."""
from __future__ import annotations

import asyncio
import json
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import pytest
from aiohttp import WSMsgType, web
from aiohttp.test_utils import TestClient, TestServer

from middleware.core.app import MiddlewareRuntime, create_app
from middleware.core.config import ConfigStore
from middleware.core.control.ros_bridge import RosBridge
from tools.jog import discovery, presets, profiles
from tools.jog.client import MiddlewareHttpClient
from tools.jog.session import JogSession
from tools.jog.telemetry import ws_telemetry_worker
from tools.jog.ws_bridge import WaistJogWsBridge
from tools.waist_jog_panel import ROBOT_WAIST_PROFILES, parse_args


def _make_minimal_ros_bridge(state: str = "AUTO", session_id: str = "sess-1", epoch: int = 3) -> RosBridge:
    bridge = object.__new__(RosBridge)
    bridge._lock = threading.RLock()
    bridge._command_output_enabled = True
    bridge._legacy_enabled = True
    bridge._enqueued = []
    bridge._enqueue = lambda kind, item: bridge._enqueued.append((kind, item)) or True
    bridge.ownership = SimpleNamespace(
        active=(state in ("AUTO", "HOLD", "MANUAL")),
        state=state,
        session=session_id,
        epoch=epoch,
    )
    bridge._boundary = SimpleNamespace(
        clock_now_ns=lambda: 123456789000,
        calls=[],
        program=lambda msg, ch: bridge._boundary.calls.append((ch, list(msg.name), list(msg.position), int(msg.header.stamp.sec))),
    )
    return bridge


def test_ros_bridge_submit_jog_command_authority_and_channels(monkeypatch):
    import sys

    class FakeJointState:
        def __init__(self, name=(), position=()):
            self.name = list(name)
            self.position = list(position)
            self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")

    monkeypatch.setitem(sys.modules, "sensor_msgs", SimpleNamespace(msg=SimpleNamespace(JointState=FakeJointState)))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(JointState=FakeJointState))

    bridge = _make_minimal_ros_bridge(state="HOLD")
    assert bridge.submit_jog_command({"op": "joints", "names": ["leg_1"], "positions": [0.1]}) is False
    assert bridge.submit_jog_command({"op": "base", "data": [0.0, 0.2, 0.0]}) is False
    assert bridge.submit_jog_command({"op": "drag", "cmd_json": '{"left":true}'}) is False
    # Zero base stop and disabling drag remain permitted safely even outside AUTO
    assert bridge.submit_jog_command({"op": "base_stop"}) is True
    assert bridge.submit_jog_command({"op": "drag", "cmd_json": '{"both":false}'}) is True

    bridge.ownership.state = "AUTO"
    assert bridge.submit_jog_command(
        {"op": "joints", "names": ["leg_1"], "positions": [0.1], "session_id": "wrong", "epoch": 3}
    ) is False
    assert bridge.submit_jog_command(
        {"op": "joints", "names": ["leg_1"], "positions": [0.1], "session_id": "sess-1", "epoch": 2}
    ) is False

    assert bridge.submit_jog_command(
        {"op": "joints", "names": ["leg_1", "zhi"], "positions": [0.1, 0.2], "session_id": "sess-1", "epoch": 3}
    ) is True
    assert bridge.submit_jog_command(
        {"op": "hand", "side": "right", "names": ["gripper", "gripper_bin"], "positions": [0.5, 1.0], "session_id": "sess-1", "epoch": 3}
    ) is True
    assert bridge._boundary.calls == [
        ("arms", ["leg_1", "zhi"], [0.1, 0.2], 123),
        ("right", ["gripper", "gripper_bin"], [0.5, 1.0], 123),
    ]
    assert bridge.submit_jog_command({"op": "clear_arms", "cmd_json": '{"side":"right"}'}) is True
    assert bridge._enqueued[-1] == (
        "jog_publish",
        ("/control/arms/clear_errors", "std_msgs/msg/String", {"data": '{"side":"right"}'}),
    )


def test_ros_bridge_submit_jog_command_real_ownership(monkeypatch):
    import sys
    from middleware.core.control.control_ownership import ControlOwnership

    class FakeJointState:
        def __init__(self, name=(), position=()):
            self.name = list(name)
            self.position = list(position)
            self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")

    monkeypatch.setitem(sys.modules, "sensor_msgs", SimpleNamespace(msg=SimpleNamespace(JointState=FakeJointState)))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(JointState=FakeJointState))

    bridge = _make_minimal_ros_bridge(state="AUTO")
    owner = ControlOwnership()
    owner.state = "AUTO"
    owner.session = "sess-real"
    owner.epoch = 4
    bridge.ownership = owner

    assert bridge.submit_jog_command(
        {"op": "joints", "names": ["leg_1"], "positions": [0.1], "session_id": "sess-real", "epoch": 4}
    ) is True
    assert bridge.submit_jog_command(
        {"op": "joints", "names": ["leg_1"], "positions": [0.1], "session_id": "sess-wrong", "epoch": 4}
    ) is False


def test_ws_jog_command_watchdog_and_disconnect_brake(tmp_path: Path):
    async def scenario():
        cfg_path = tmp_path / "config.yaml"
        cfg_path.write_text("ros:\n  enabled: false\nvr:\n  enabled: false\nserver:\n  host: 127.0.0.1\n  port: 7876\n", encoding="utf-8")
        store = ConfigStore(cfg_path)
        calls: list[dict] = []
        estop_reasons: list[str] = []

        async def fake_start(self):
            self.ros = SimpleNamespace(
                status=lambda: {"state": "running", "topic_health": {}},
                submit_jog_command=lambda payload: calls.append(dict(payload)) or True,
                get_topic_health=lambda: {},
            )
            self._on_safety_event = lambda reason, **_kw: estop_reasons.append(str(reason))

        with patch.object(MiddlewareRuntime, "start", fake_start), patch.object(
            MiddlewareRuntime, "stop", AsyncMock()
        ):
            app = create_app(store)
            async with TestClient(TestServer(app)) as client:
                status_resp = await client.get("/api/status")
                assert (await status_resp.json())["jog_ws_control"] is True

                async with client.ws_connect("/ws") as ws:
                    hello = await ws.receive_json()
                    assert hello["kind"] == "connected"
                    assert hello["payload"]["jog_ws_control"] is True

                    await ws.send_json(
                        {"kind": "jog_command", "want_ack": True, "payload": {"op": "base", "data": [0.0, 0.25, 0.0]}}
                    )
                    ack = await ws.receive_json()
                    assert ack == {"kind": "jog_ack", "accepted": True}

                    # Stop sending -> server dead-man watchdog emits base_stop automatically within ~0.35s
                    await asyncio.sleep(0.45)
                    assert any(c.get("op") == "base_stop" for c in calls), calls

                    # Non-zero base followed by immediate close -> finally block also sends base_stop
                    calls.clear()
                    await ws.send_json(
                        {"kind": "jog_command", "want_ack": True, "payload": {"op": "base", "data": [0.3, 0.0, 0.0]}}
                    )
                    assert (await ws.receive_json())["accepted"] is True

                await asyncio.sleep(0.05)
                assert any(c.get("op") == "base_stop" for c in calls), calls

                async with client.ws_connect("/ws") as ws2:
                    await ws2.receive_json()
                    await ws2.send_json({"kind": "jog_command", "want_ack": True, "payload": {"op": "estop"}})
                    assert (await ws2.receive_json()) == {"kind": "jog_ack", "accepted": True}
                    assert estop_reasons == ["waist_jog_panel_ws_estop"]

    asyncio.run(scenario())


def test_ws_bridge_end_to_end_without_rclpy():
    received_cmds: list[dict] = []

    async def serve():
        async def api_status(_req):
            return web.json_response({"status": "ok", "jog_ws_control": True, "ros": {"domain_id": 13}})

        async def api_ownership(_req):
            return web.json_response(
                {
                    "state": "AUTO",
                    "phase": "grant",
                    "source": "motion",
                    "session_id": "s-ws",
                    "epoch": 5,
                    "published_stamp_ns": 1000,
                    "controller_instance_id": "robot-x1",
                }
            )

        async def ws_handler(req):
            ws = web.WebSocketResponse()
            await ws.prepare(req)
            await ws.send_json({"kind": "connected", "payload": {"jog_ws_control": True}})
            await ws.send_json({"kind": "ros_message", "topic": "/status/hardware/ready", "payload": {"data": True}})
            await ws.send_json(
                {
                    "kind": "ros_message",
                    "topic": "/observation/waist/joint_states",
                    "payload": {"header": {"stamp": {"sec": 10, "nanosec": 0}}, "name": ["leg_1", "leg_2", "zhi"], "position": [0.0, 0.0, 0.0]},
                }
            )
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    pkt = json.loads(msg.data)
                    if pkt.get("kind") == "jog_command":
                        received_cmds.append(pkt["payload"])
            return ws

        app = web.Application()
        app.router.add_get("/api/status", api_status)
        app.router.add_get("/api/control/ownership", api_ownership)
        app.router.add_get("/ws", ws_handler)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        return runner, port

    loop = asyncio.new_event_loop()
    runner, port = loop.run_until_complete(serve())
    server_stop = threading.Event()

    def _run_srv():
        asyncio.set_event_loop(loop)
        while not server_stop.is_set():
            loop.run_until_complete(asyncio.sleep(0.02))
        loop.run_until_complete(runner.cleanup())
        loop.close()

    srv_thread = threading.Thread(target=_run_srv, daemon=True)
    srv_thread.start()

    prof = ROBOT_WAIST_PROFILES["x1"]
    args = parse_args(["--http-port", str(port), "--transport", "ws"])
    session = JogSession(args, prof, "127.0.0.1", 13, MiddlewareHttpClient("127.0.0.1", port), "robot-x1")
    bridge = WaistJogWsBridge(session)
    bg_stop = threading.Event()
    ws_thread = threading.Thread(target=ws_telemetry_worker, args=(session, bridge, bg_stop), daemon=True)
    ws_thread.start()

    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if bridge.dds_control_connected() and session.engine.feedback_fresh(time.monotonic()) and bridge.guard.refresh(time.monotonic()):
                break
            time.sleep(0.02)
        assert bridge.dds_control_connected()
        assert session.engine.ownership_state == "AUTO"

        with bridge.lock:
            ok, reason = session.engine.press("zhi", 1, time.monotonic())
        assert ok, reason
        bridge.send_tick(0.02)
        bridge.publish_base_command(0.0, 0.15, 0.0)
        bridge.publish_base_command(0.0, 0.0, 0.0)
        bridge.publish_clear_arm_errors('{"side":"both"}')

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not any(c.get("op") == "clear_arms" for c in received_cmds):
            time.sleep(0.02)
        ops = [c.get("op") for c in received_cmds]
        assert "joints" in ops
        assert "base_stop" in ops
        assert "clear_arms" in ops
    finally:
        bg_stop.set()
        ws_thread.join(timeout=1.5)
        bridge.destroy_node()
        server_stop.set()
        srv_thread.join(timeout=1.5)


def test_windows_paths_frozen_assets_and_psutil_network_discovery(monkeypatch, tmp_path: Path):
    import psutil

    monkeypatch.delenv("HC_WAIST_PRESETS_PATH", raising=False)
    monkeypatch.setattr(presets.sys, "platform", "win32")
    monkeypatch.setenv("APPDATA", r"C:\Users\Robot\AppData\Roaming")
    assert presets.default_waist_presets_path() == Path(r"C:\Users\Robot\AppData\Roaming") / "HCTeleop" / "waist_presets.json"

    fake_bundle = tmp_path / "meipass"
    (fake_bundle / "adapters" / "robots" / "x1").mkdir(parents=True)
    asset = fake_bundle / "adapters" / "robots" / "x1" / "arm_teleop.yaml"
    asset.write_text("robot:\n  initial_joints: {}\n", encoding="utf-8")
    monkeypatch.setattr(profiles, "RESOURCE_ROOT", fake_bundle)
    assert profiles.resolve_resource_path("adapters/robots/x1/arm_teleop.yaml") == asset

    class FakeSock:
        def __init__(self, *_a, **_kw):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_a):
            pass

        def connect(self, _addr):
            pass

        def getsockname(self):
            return ("192.168.8.66", 12345)

    fake_addrs = {
        "以太网": [SimpleNamespace(family=socket.AF_INET, address="192.168.8.66", netmask="255.255.255.0", broadcast=None)],
        "WLAN": [SimpleNamespace(family=socket.AF_INET, address="192.168.10.55", netmask="255.255.255.0", broadcast=None)],
    }
    monkeypatch.setattr(discovery.socket, "socket", FakeSock)
    monkeypatch.setattr(psutil, "net_if_addrs", lambda: fake_addrs)
    local_ip, iface, is_wired = discovery.detect_route_interface("192.168.8.7")
    assert (local_ip, iface, is_wired) == ("192.168.8.66", "以太网", True)
    brds = discovery.enumerate_broadcast_targets()
    assert "192.168.8.255" in brds
    assert "192.168.10.255" in brds


def test_smoke_test_and_null_std_streams(monkeypatch):
    from tools import waist_jog_panel

    monkeypatch.setattr(waist_jog_panel.sys, "stdout", None)
    monkeypatch.setattr(waist_jog_panel.sys, "stderr", None)
    waist_jog_panel._ensure_std_streams()
    try:
        assert waist_jog_panel.sys.stdout is not None
        assert waist_jog_panel.sys.stderr is not None
        assert waist_jog_panel.parse_args(["--smoke-test"]).smoke_test is True
        assert waist_jog_panel._run_smoke_test() == 0
    finally:
        for stream in (waist_jog_panel.sys.stdout, waist_jog_panel.sys.stderr):
            if stream is not None and not getattr(stream, "closed", False):
                stream.close()
