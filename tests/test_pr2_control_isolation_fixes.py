"""Regression tests for isolated control process lifecycle, partial-reply watermarks, and crash recovery."""
from __future__ import annotations

import asyncio
import queue
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from middleware.core.control.control_process import CoreProcessClient
from middleware.core.control.control_proxies import IsolatedRosBridge
from middleware.core.control.teleop_api import register_teleop_routes


def _make_stub_client():
    client = CoreProcessClient({"enabled": True}, on_event=lambda *_a: None)
    return client


def test_partial_rpc_reply_does_not_starve_full_status_snapshot():
    client = _make_stub_client()
    try:
        client._cache_snapshot(
            {
                "state": "running",
                "command_mux": {"output_enabled": True},
                "ownership": {"state": "MANUAL"},
                "snapshot_monotonic_ns": 100,
            }
        )
        # Simulate a newer partial RPC reply (e.g. 50Hz jog) arriving before a slightly earlier full status snapshot.
        client.channels["replies"].put(
            {
                "id": 7,
                "ownership": {"state": "AUTO"},
                "recovery_pending": False,
                "snapshot_monotonic_ns": 200,
            }
        )
        client.channels["status"].put(
            {
                "state": "running",
                "command_mux": {"output_enabled": False},
                "ownership": {"state": "MANUAL"},
                "qos_events": {"mismatch_total": 1},
                "snapshot_monotonic_ns": 150,
            }
        )

        t = threading.Thread(target=client._receive, daemon=True)
        t.start()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            snap = client.snapshot()
            if snap.get("qos_events", {}).get("mismatch_total") == 1:
                break
            time.sleep(0.01)
        client._stopped.set()
        t.join(1.0)

        snap = client.snapshot()
        # Full snapshot fields from T=150 MUST NOT be dropped by partial reply T=200
        assert snap["command_mux"]["output_enabled"] is False
        assert snap["qos_events"]["mismatch_total"] == 1
        # Newer partial ownership from T=200 MUST still be preserved
        assert snap["ownership"]["state"] == "AUTO"
    finally:
        for val in client.channels.values():
            if hasattr(val, "close"):
                val.close()


def test_core_process_client_stop_escalates_to_sigkill_and_closes_queues():
    client = _make_stub_client()
    fake_proc = MagicMock()
    alive_state = {"alive": True}
    fake_proc.is_alive.side_effect = lambda: alive_state["alive"]

    def do_kill():
        alive_state["alive"] = False

    fake_proc.kill.side_effect = do_kill
    client.process = fake_proc
    client._failure = "already failed"

    client.stop()

    fake_proc.terminate.assert_called_once()
    fake_proc.kill.assert_called_once()
    assert client.process is None


def test_core_process_client_snapshot_overrides_ownership_to_estop_on_failure():
    client = _make_stub_client()
    try:
        client._cache_snapshot(
            {
                "state": "running",
                "command_mux": {"output_enabled": True},
                "ownership": {"state": "AUTO"},
                "snapshot_monotonic_ns": 100,
            }
        )
        client._failure = "worker crashed"
        snap = client.snapshot()
        assert snap["state"] == "error"
        assert snap["command_mux"]["output_enabled"] is False
        assert snap["ownership"]["state"] == "ESTOP"
        assert "worker crashed" in snap["ownership"]["reason"]
    finally:
        for val in client.channels.values():
            if hasattr(val, "close"):
                val.close()


def test_isolated_ros_bridge_skips_worker_when_disabled_and_invokes_estop_hook_on_fallback():
    events = []
    bridge = IsolatedRosBridge({"enabled": False}, on_event=lambda ev, outs: events.append((ev, outs)))
    bridge.start()
    assert bridge._client.process is None
    st = bridge.status()
    assert st["state"] == "disabled"
    assert st["isolated_control_process"] is True

    hook_reasons = []
    done = threading.Event()

    def hook(reason: str):
        hook_reasons.append(reason)
        done.set()

    bridge._external_estop_hook = hook
    bridge._fallback_stop("worker crashed")
    assert done.wait(2.0)
    assert hook_reasons == ["worker crashed"]
    bridge.stop()


def test_restart_control_endpoint_unblocks_recovery_when_control_core_crashed():
    async def exercise():
        restarted = []
        ros_state = {"state": "error"}
        runtime = SimpleNamespace(
            ros=SimpleNamespace(
                status=lambda: dict(ros_state),
                ownership=SimpleNamespace(state="AUTO"),
            ),
            recorder=SimpleNamespace(
                is_recording=lambda: False,
                status=lambda: {"recording": False, "corrections": {"active": True}},
            ),
            player=SimpleNamespace(status=lambda: {"is_active": False}),
            control_runtime=SimpleNamespace(enabled=False, status=lambda: {"state": "unmanaged"}),
            _restart_lock=asyncio.Lock(),
        )

        async def do_restart(cfg):
            restarted.append(cfg)
            ros_state["state"] = "running"

        runtime.restart = do_restart
        store = SimpleNamespace(value={"ros": {"enabled": True}})
        app = web.Application()
        register_teleop_routes(app, store, runtime)

        client = TestClient(TestServer(app))
        await client.start_server()
        try:
            resp = await client.post("/api/control/restart", json={})
            body = await resp.json()
            assert resp.status == 200, body
            assert body["ok"] is True
            assert len(restarted) == 1
        finally:
            await client.close()

    asyncio.run(exercise())
