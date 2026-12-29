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


def test_drag_disable_payload_with_mode_classified_as_negative_across_layers():
    from middleware.core.control.command_dispatcher import (
        CommandDispatcher,
        is_drag_disable_payload,
    )
    from middleware.core.control.control_worker import ControlWorkerHost
    from middleware.core.control.teleop_api import _is_safe_negative_publish

    # Valid disable payloads (including real Marvin {"mode": 1, "both": false})
    for good in (
        {"mode": 1, "both": False},
        {"mode": 1, "left": False},
        {"mode": "gravity", "right": False},
        {"left": False, "right": False},
    ):
        assert is_drag_disable_payload(good) is True, good

    # Unsafe / enabling / ambiguous payloads must NOT be classified as disable
    for bad in (
        {"mode": 1, "both": True},
        {"left": True, "right": False},
        {"mode": 1},
        {},
        {"enable": False},
        {"mode": True, "both": False},
        {"mode": 1, "both": 0},
    ):
        assert is_drag_disable_payload(bad) is False, bad

    assert ControlWorkerHost._is_non_motion_jog_payload(
        {"op": "drag", "cmd_json": '{"mode":1,"both":false}'}
    ) is True
    assert ControlWorkerHost._is_non_motion_jog_payload(
        {"op": "drag", "cmd_json": '{"mode":1,"both":true}'}
    ) is False
    assert ControlWorkerHost._is_non_motion_jog_payload(
        {"op": "drag", "cmd_json": '{"mode":1}'}
    ) is False

    stub_bridge = SimpleNamespace(config={"stop_topic": "/control/emergency_stop"})
    assert CommandDispatcher.actor_negative_command(
        stub_bridge,
        "jog_publish",
        ("/control/arms/drag", "std_msgs/msg/String", {"data": '{"mode":1,"both":false}'}),
    ) is True
    assert CommandDispatcher.actor_negative_command(
        stub_bridge,
        "jog_publish",
        ("/control/arms/drag", "std_msgs/msg/String", {"data": '{"mode":1,"both":true}'}),
    ) is False
    assert CommandDispatcher.actor_negative_command(
        stub_bridge,
        "publish",
        ("/control/arms/drag", "std_msgs/msg/String", {"data": '{"mode":1,"both":false}'}),
    ) is True
    assert CommandDispatcher.actor_negative_command(
        stub_bridge,
        "publish",
        ("/control/arms/drag", "std_msgs/msg/String", {"data": '{"mode":1}'}),
    ) is False

    assert _is_safe_negative_publish(
        "/control/arms/drag",
        "std_msgs/msg/String",
        {"data": '{"mode":1,"both":false}'},
        stop_topic="/control/emergency_stop",
    ) is True
    assert _is_safe_negative_publish(
        "/control/arms/drag",
        "std_msgs/msg/String",
        {"data": '{"mode":1,"both":true}'},
        stop_topic="/control/emergency_stop",
    ) is False


def test_disabled_isolated_bridge_guards_ownership_publish_and_jog():
    bridge = IsolatedRosBridge({"enabled": False}, on_event=lambda *_a: None)
    bridge.start()
    try:
        assert bridge.ownership.active is False
        assert bridge.ownership.disable() is False
        assert bridge.ownership.hold() is False
        assert bridge.submit_jog_command({"op": "base_stop"}) is False
        # Delegating to _telemetry matches non-isolated RosBridge without touching or failing _client.
        assert bridge.publish(
            "/control/arms/clear_errors", "std_msgs/msg/String", {"data": "{}"}
        ) is True
        assert bridge.publish(
            "/control/emergency_stop", "std_msgs/msg/Bool", {"data": True}
        ) is True
        assert bridge.publish(
            "/control/arms/drag", "std_msgs/msg/String", {"data": '{"mode":1,"both":true}'}
        ) is False
        assert bridge.publish_raw(
            "/action/joint_states", "sensor_msgs/msg/JointState", b"\x00"
        ) is False
        assert bridge._client._failure == ""
    finally:
        bridge.stop()


def test_clean_shutdown_does_not_mark_failure_or_fire_external_estop_hook():
    bridge = IsolatedRosBridge({"enabled": True}, on_event=lambda *_a: None)
    hook_calls = []
    bridge._external_estop_hook = lambda reason: hook_calls.append(reason)

    fake_proc = MagicMock()
    fake_proc.is_alive.side_effect = [True, False, False, False]
    bridge._client.process = fake_proc

    def failing_call(op, *_a, **_kw):
        if op == "shutdown":
            raise RuntimeError("child already exited")
        return None

    bridge._client.call = failing_call
    bridge._client.stop()
    assert bridge._client._failure == ""

    # Fallback stop triggered while _closing is True must not fire _external_estop_hook
    bridge._fallback_stop("late teardown message")
    time.sleep(0.05)
    assert hook_calls == []


def test_per_key_partial_watermarks_and_pure_vr_off_crash_state():
    client = _make_stub_client()
    try:
        client._cache_snapshot(
            {
                "state": "running",
                "ownership": {"state": "OFF"},
                "recovery_pending": False,
                "authorization_fence": ("boot", 1, 1),
                "snapshot_monotonic_ns": 100,
            }
        )
        # Partial reply at T=200 updates ONLY ownership; authorization_fence stays at T=100.
        client.channels["replies"].put(
            {
                "id": 9,
                "ownership": {"state": "AUTO"},
                "snapshot_monotonic_ns": 200,
            }
        )
        # Full snapshot at T=150 has newer authorization_fence & recovery_pending than T=100.
        client.channels["status"].put(
            {
                "state": "running",
                "ownership": {"state": "HOLD"},
                "recovery_pending": True,
                "authorization_fence": ("boot", 2, 5),
                "snapshot_monotonic_ns": 150,
            }
        )
        t = threading.Thread(target=client._receive, daemon=True)
        t.start()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            snap = client.snapshot()
            if snap.get("recovery_pending") is True:
                break
            time.sleep(0.01)
        client._stopped.set()
        t.join(1.0)

        snap = client.snapshot()
        assert snap["ownership"]["state"] == "AUTO"
        assert snap["recovery_pending"] is True
        assert snap["authorization_fence"] == ("boot", 2, 5)
    finally:
        for val in client.channels.values():
            if hasattr(val, "close"):
                val.close()

    # Pure-VR OFF state must NOT be overwritten to fake ESTOP on crash
    client2 = _make_stub_client()
    try:
        client2._cache_snapshot(
            {
                "state": "running",
                "ownership": {"state": "OFF"},
                "snapshot_monotonic_ns": 100,
            }
        )
        client2._failure = "worker crashed"
        snap2 = client2.snapshot()
        assert snap2["state"] == "error"
        assert snap2["ownership"]["state"] == "OFF"
    finally:
        for val in client2.channels.values():
            if hasattr(val, "close"):
                val.close()


def test_restart_control_endpoint_checks_ros_state_in_managed_mode():
    async def exercise():
        ros_state = {"state": "error", "error": "control child failed to boot"}
        runtime = SimpleNamespace(
            config={"ros": {"enabled": True}},
            ros=SimpleNamespace(
                status=lambda: dict(ros_state),
                ownership=SimpleNamespace(state="OFF"),
            ),
            recorder=SimpleNamespace(is_recording=lambda: False, status=lambda: {"recording": False}),
            player=SimpleNamespace(status=lambda: {"is_active": False}),
            control_runtime=SimpleNamespace(
                enabled=True, status=lambda: {"state": "running"}
            ),
            _restart_lock=asyncio.Lock(),
        )

        async def do_restart(_cfg):
            # Managed controller claims running, but isolated ROS core stays in error
            pass

        runtime.restart = do_restart
        store = SimpleNamespace(value={"ros": {"enabled": True}})
        app = web.Application()
        register_teleop_routes(app, store, runtime)
        client = TestClient(TestServer(app))
        await client.start_server()
        try:
            resp = await client.post("/api/control/restart", json={})
            body = await resp.json()
            assert resp.status == 503, body
            assert body["ok"] is False
            assert "control child failed to boot" in body["error"]
        finally:
            await client.close()

    asyncio.run(exercise())


def test_safety_controller_emits_safety_generation_on_stop():
    from middleware.core.control.safety_controller import SafetyController

    emitted = []
    runtime = SimpleNamespace(
        config={"safety": {"enabled": True, "stop_topic": "/control/emergency_stop"}},
        _safety_event_lock=threading.Lock(),
        _safety_event_generation=4,
        _vr_release_receipt=("x",),
        _operator_button_claim=("y",),
        _safety_reason="",
        ros=SimpleNamespace(emergency_stop=lambda *_a: True),
        emit=lambda ev, outs: emitted.append((ev, outs)),
    )
    SafetyController.trigger_stop(runtime, "test estop", force=True)
    stop_events = [ev for ev, outs in emitted if ev.get("kind") == "safety_stop" and "websocket" in outs]
    assert len(stop_events) == 1
    assert stop_events[0]["payload"]["safety_generation"] == 5


def test_submit_jog_base_stop_uses_urgent_and_telemetry_fallback():
    bridge = IsolatedRosBridge({"enabled": True}, on_event=lambda *_a: None)
    try:
        recorded_calls = []

        def fake_call(op, *args, **kwargs):
            recorded_calls.append((op, args, kwargs))
            raise RuntimeError("control process unavailable")

        fallback_pubs = []
        bridge._client.call = fake_call
        bridge._telemetry.publish = lambda topic, kind, data: (
            fallback_pubs.append((topic, kind, data)) or True
        )

        ok = bridge.submit_jog_command({"op": "base_stop"})
        assert ok is True
        assert recorded_calls[0][2].get("urgent") is True
        assert fallback_pubs == [
            ("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [0.0, 0.0, 0.0]})
        ]
    finally:
        bridge._client.stop()


def test_topic_player_release_interlock_survives_dead_control_core(tmp_path):
    from middleware.core.recording.topic_player import TopicPlayer

    class DeadRos:
        def end_replay(self, require_reset=True):
            raise RuntimeError("control process unavailable")

    player = TopicPlayer(
        tmp_path,
        lambda: DeadRos(),
        lambda *_a: None,
    )
    player._replay_interlock_armed = True
    player._release_replay_interlock(require_reset=False)
    assert player._replay_interlock_armed is False


def test_correction_session_force_stop_and_parent_guard():
    import os
    from middleware.core.recording.correction_recording import (
        CorrectionSession,
        _parent_exited,
    )
    from middleware.core.recording.correction_support import CorrectionSupport

    # Parent exit guard
    dead_parent = SimpleNamespace(is_alive=lambda: False)
    alive_parent = SimpleNamespace(is_alive=lambda: True)
    assert _parent_exited(dead_parent, os.getppid()) is True
    assert _parent_exited(alive_parent, os.getppid()) is False
    assert _parent_exited(None, os.getppid() + 9999) is True

    # CorrectionSession.stop(force=False) rejects active session; force=True tears it down cleanly.
    session = CorrectionSession.__new__(CorrectionSession)
    session.full_session = False
    session.lock = threading.RLock()
    session.manual_token = None
    session.active = (0, "tok")
    session.closing = False
    session.state = "CAPTURING"
    session.stopped = threading.Event()
    session.worker = SimpleNamespace(ident=None)
    session.process = None
    session.task_managed = False
    saved_jobs = []
    session._save = lambda job: saved_jobs.append(job)

    fake_writer = SimpleNamespace(
        save_format="mcap",
        stop=lambda start_export=True: {"messages": 0},
        close_writer=lambda: None,
        _artifacts=SimpleNamespace(shutdown=lambda: None),
        _process=None,
    )
    session.slots = [
        {
            "recorder": fake_writer,
            "job": {"recording_id": "r1", "state": "recording", "capture_state": "capturing"},
            "state": "capturing",
        }
    ]

    try:
        session.stop()
        assert False, "expected ValueError without force=True"
    except ValueError:
        pass

    support = CorrectionSupport()
    support.correction_lock = threading.RLock()
    support.corrections = session
    support.stop_corrections(force=True)
    assert support.corrections is None
    assert session.active is None
    assert session.state == "STOPPED"
    assert session.slots[0]["state"] == "interrupted"
    assert saved_jobs and saved_jobs[0]["capture_state"] == "failed"


def test_topic_recorder_stop_tolerates_takeover_clock_error_and_shutdown_stops_export(tmp_path):
    from middleware.core.recording.topic_recorder import TopicRecorder

    rec = TopicRecorder({"directory": str(tmp_path), "format": "lerobot"}, tmp_path)
    try:
        fake_proc = MagicMock()
        fake_proc.is_alive.return_value = False
        fake_proc.exitcode = 0
        rec._process = fake_proc
        rec.path = tmp_path / "demo.mcap"
        rec.takeovers = SimpleNamespace(
            finish=lambda _p: (_ for _ in ()).throw(RuntimeError("control clock unavailable")),
            shutdown=lambda: None,
        )
        exported = []
        rec._start_lerobot_export = lambda: exported.append(True)

        status = rec.stop(start_export=False)
        assert rec._finish_event.is_set() is True
        assert exported == []
        assert "control clock unavailable" in (status.get("error") or "")

        # Verify shutdown terminates an active export subprocess cleanly
        fake_export = MagicMock()
        fake_export.poll.return_value = None
        rec._export_process = fake_export
        rec.shutdown()
        fake_export.terminate.assert_called_once()
        assert rec._export_process is None
    finally:
        rec._artifacts.shutdown()


def test_qos_graph_inspector_scanned_topics_and_policy_safe_pruning():
    from middleware.core.control.qos_event_observer import QosEventObserver
    from middleware.core.control.qos_graph_inspector import (
        inspect_node_qos_mismatches_with_scanned,
    )

    class FlakyNode:
        def get_publishers_info_by_topic(self, topic):
            if topic == "/flaky":
                raise RuntimeError("dds graph transient failure")
            return []

        def get_subscriptions_info_by_topic(self, topic):
            return []

    findings, scanned = inspect_node_qos_mismatches_with_scanned(
        FlakyNode(), topics={"/flaky", "/healthy"}
    )
    assert findings == []
    assert scanned == {"/healthy"}

    # Verify non-graph policy native record (DEADLINE) and failed-query topic (/flaky) are NOT pruned,
    # while graph-checked RELIABILITY record on /healthy IS pruned once monotonic age >= 2.5s.
    obs = QosEventObserver([], enabled=False)
    obs._observer = FlakyNode()
    obs._owner_topics = {object(): {"/flaky", "/healthy", "/deadline_topic"}}
    old_mono = time.monotonic() - 10.0
    now_wall = time.time()
    obs._mismatches = {
        ("/flaky", "subscription", "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS"): {
            "topic": "/flaky",
            "endpoint_kind": "subscription",
            "event_type": "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS",
            "count": 1,
            "first_seen": now_wall,
            "last_seen": now_wall,
            "last_seen_mono": old_mono,
        },
        ("/healthy", "subscription", "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS"): {
            "topic": "/healthy",
            "endpoint_kind": "subscription",
            "event_type": "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS",
            "last_policy_kind": "RELIABILITY",
            "count": 1,
            "first_seen": now_wall,
            "last_seen": now_wall,
            "last_seen_mono": old_mono,
        },
        ("/deadline_topic", "subscription", "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS"): {
            "topic": "/deadline_topic",
            "endpoint_kind": "subscription",
            "event_type": "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS",
            "last_policy_kind": "DEADLINE",
            "count": 1,
            "first_seen": now_wall,
            "last_seen": now_wall,
            "last_seen_mono": old_mono,
        },
    }
    obs.inspect_graph()
    remaining_topics = {k[0] for k in obs._mismatches}
    assert "/healthy" not in remaining_topics
    assert "/flaky" in remaining_topics
    assert "/deadline_topic" in remaining_topics


def test_legacy_control_boundary_program_returns_bool():
    from collections import Counter
    from middleware.core.control.legacy_control import LegacyTopicControl

    forwarded = []
    ownership = SimpleNamespace(active=True, state="AUTO", token="tok")
    bridge = SimpleNamespace(
        _lock=threading.RLock(),
        ownership=ownership,
        forward_live_command=lambda src, msg, pub, tok: (forwarded.append((src, msg, tok)) or True),
    )
    boundary = LegacyTopicControl.__new__(LegacyTopicControl)
    boundary.bridge = bridge
    boundary.hands = ()
    boundary.gripper_mode = False
    boundary.arm_fields = ("j1", "j2")
    boundary.model_only_joints = frozenset()
    boundary.diagnostics = Counter()
    boundary.publish_selected = lambda *_a: None
    boundary.clock_now_ns = lambda: 1000
    boundary.values = lambda msg, allow_missing=False: dict(zip(msg.name, msg.position))
    boundary.select = lambda msg, names: SimpleNamespace(name=list(names), position=[0.0] * len(names))

    good_msg = SimpleNamespace(name=["j1", "j2"], position=[0.1, 0.2])
    bad_msg = SimpleNamespace(name=["unknown_joint"], position=[0.1])

    # 1. Valid AUTO command returns True and forwards
    assert boundary.program(good_msg, "arms") is True
    assert len(forwarded) == 1

    # 2. Unsupported joint returns False and records rejection
    assert boundary.program(bad_msg, "arms") is False
    assert boundary.last_rejection == "unsupported own command joints"

    # 3. Authority block returns False
    ownership.state = "HOLD"
    assert boundary.program(good_msg, "arms") is False
    assert boundary.diagnostics["program_blocked_authority_arms"] == 1


def test_runtime_stop_after_intervention_continues_when_player_stop_fails():
    from middleware.core.app import MiddlewareRuntime

    events = []
    rt = MiddlewareRuntime.__new__(MiddlewareRuntime)
    rt.control_runtime = None
    rt._control_watch_task = None
    rt._safety_sync_task = None
    rt.broadcaster = SimpleNamespace(stop=lambda: asyncio.sleep(0))
    rt.ros = SimpleNamespace(
        isolated_control_process=True,
        ownership=SimpleNamespace(active=False),
        stop=lambda: events.append("ros.stop"),
    )
    rt.player = SimpleNamespace(
        stop=lambda *_a: (_ for _ in ()).throw(RuntimeError("control process unavailable"))
    )
    rt.vr = SimpleNamespace(stop=lambda: events.append("vr.stop"))
    rt._control_commands = None
    rt.cameras = {}
    rt._cameras_by_topic = {}
    rt.camera = None
    rt._record_commands = None
    rt.recorder = SimpleNamespace(
        stop=lambda start_export=True: events.append(f"recorder.stop({start_export})"),
        shutdown=lambda: events.append("recorder.shutdown"),
    )
    rt.recording_ros = SimpleNamespace(stop=lambda: events.append("recording_ros.stop"))
    rt.storage_uploads = None
    rt.platform = None
    rt.uploads = None
    rt._log = lambda level, msg: events.append(f"log:{level}:{msg}")

    asyncio.run(rt._stop_after_intervention(already_stopped=True))
    assert "vr.stop" in events
    assert "recorder.stop(False)" in events
    assert "recording_ros.stop" in events
    assert "ros.stop" in events
    assert "recorder.shutdown" in events


def test_ws_jog_estop_dispatches_base_stop_and_rejected_base_preserves_deadman(tmp_path, monkeypatch):
    import copy as _copy
    import yaml
    from middleware.core import app as app_mod
    from middleware.core.config import DEFAULT_CONFIG, ConfigStore

    monkeypatch.setenv("HC_DIAGNOSTIC_JOURNALD", "0")
    captured = {}
    orig_cls = app_mod.MiddlewareRuntime

    class CapturingRuntime(orig_cls):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            captured["rt"] = self

    monkeypatch.setattr(app_mod, "MiddlewareRuntime", CapturingRuntime)

    async def exercise():
        cfg_path = tmp_path / "middleware.yaml"
        cfg = _copy.deepcopy(DEFAULT_CONFIG)
        cfg["ros"]["enabled"] = False
        cfg["camera"]["enabled"] = False
        cfg["vr"]["enabled"] = False
        cfg["safety"]["stop_on_startup"] = False
        cfg["server"]["auth_required"] = False
        cfg_path.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
        store = ConfigStore(cfg_path)
        app = app_mod.create_app(store)
        runtime = captured["rt"]

        jog_calls = []
        estop_reasons = []
        allow_base = {"ok": True}

        def fake_submit(payload):
            jog_calls.append(dict(payload))
            if payload.get("op") == "base":
                return allow_base["ok"]
            return True

        server = TestServer(app)
        client = TestClient(server)
        await client.start_server()
        try:
            orig_ros = runtime.ros
            fake_ros = SimpleNamespace(
                status=lambda: {"state": "running", "command_mux": {"output_enabled": True}},
                submit_jog_command=fake_submit,
                ownership=SimpleNamespace(active=False, state="OFF"),
                emergency_stop=lambda *_a: True,
                get_topic_health=lambda: {},
                stop=lambda: orig_ros.stop() if orig_ros is not None else None,
            )
            runtime.ros = fake_ros
            runtime._on_safety_event = lambda reason, **_kw: estop_reasons.append(reason)

            async with client.ws_connect("/ws") as ws:
                # Consume initial connected frame
                init_msg = await ws.receive_json(timeout=2.0)
                assert init_msg["kind"] == "connected"

                # 1. Accepted non-zero base command arms deadman
                await ws.send_json({"kind": "jog_command", "payload": {"op": "base", "data": [0.2, 0.0, 0.0]}, "want_ack": True})
                ack1 = await ws.receive_json(timeout=2.0)
                assert ack1 == {"kind": "jog_ack", "accepted": True}

                # 2. Repeated rejected non-zero base commands every 0.12s MUST NOT reset deadman timer
                allow_base["ok"] = False
                for _ in range(3):
                    await asyncio.sleep(0.12)
                    await ws.send_json({"kind": "jog_command", "payload": {"op": "base", "data": [0.2, 0.0, 0.0]}, "want_ack": True})
                    ack_rej = await ws.receive_json(timeout=2.0)
                    assert ack_rej == {"kind": "jog_ack", "accepted": False}

                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline:
                    if any(c.get("op") == "base_stop" for c in jog_calls):
                        break
                    await asyncio.sleep(0.03)
                assert any(c.get("op") == "base_stop" for c in jog_calls), jog_calls

                # 3. WS jog estop triggers _on_safety_event AND immediately dispatches base_stop
                jog_calls.clear()
                allow_base["ok"] = True
                await ws.send_json({"kind": "jog_command", "payload": {"op": "base", "data": [0.2, 0.0, 0.0]}, "want_ack": True})
                assert (await ws.receive_json(timeout=2.0))["accepted"] is True
                await ws.send_json({"kind": "jog_command", "payload": {"op": "estop"}, "want_ack": True})
                assert (await ws.receive_json(timeout=2.0))["accepted"] is True
                assert estop_reasons == ["waist_jog_panel_ws_estop"]
                assert any(c.get("op") == "base_stop" for c in jog_calls), jog_calls
        finally:
            await client.close()

    asyncio.run(exercise())


def test_mcap_writer_ready_timeout_defaults_to_15s_and_supports_overrides(monkeypatch, tmp_path):
    import pytest
    from middleware.core.recording.topic_recorder import (
        TopicRecorder,
        _resolve_writer_ready_timeout_sec,
    )

    monkeypatch.delenv("HC_MCAP_WRITER_READY_TIMEOUT_SEC", raising=False)
    assert _resolve_writer_ready_timeout_sec({}) == 15.0
    assert _resolve_writer_ready_timeout_sec({"writer_ready_timeout_sec": 22.5}) == 22.5
    assert _resolve_writer_ready_timeout_sec({"writer_ready_timeout_sec": True}) == 15.0
    assert _resolve_writer_ready_timeout_sec({"writer_ready_timeout_sec": 0}) == 15.0
    assert _resolve_writer_ready_timeout_sec({"writer_ready_timeout_sec": -3}) == 15.0
    assert _resolve_writer_ready_timeout_sec({"writer_ready_timeout_sec": float("nan")}) == 15.0
    assert _resolve_writer_ready_timeout_sec({"writer_ready_timeout_sec": "bad"}) == 15.0

    monkeypatch.setenv("HC_MCAP_WRITER_READY_TIMEOUT_SEC", "18")
    assert _resolve_writer_ready_timeout_sec({}) == 18.0
    assert _resolve_writer_ready_timeout_sec({"writer_ready_timeout_sec": 9}) == 9.0

    recorder = TopicRecorder({"directory": str(tmp_path), "writer_ready_timeout_sec": 0.05}, tmp_path)
    assert recorder._writer_ready_timeout_sec == 0.05

    class _NeverReadyProc:
        def __init__(self, **_kwargs):
            self.alive = True
            self.terminated = False
            self.killed = False

        def start(self):
            pass

        def terminate(self):
            self.terminated = True

        def join(self, timeout=None):
            pass

        def is_alive(self):
            return self.alive

        def kill(self):
            self.killed = True
            self.alive = False

    spawned = []

    def _fake_process(**kwargs):
        proc = _NeverReadyProc(**kwargs)
        spawned.append(proc)
        return proc

    monkeypatch.setattr(recorder._mp, "Process", _fake_process)
    t0 = time.monotonic()
    with pytest.raises(TimeoutError, match=r"within 0\.05 seconds"):
        recorder.start()
    elapsed = time.monotonic() - t0
    assert elapsed < 1.5
    assert len(spawned) == 1 and spawned[0].terminated and spawned[0].killed


def test_dataset_worker_ready_timeout_defaults_to_15s_and_supports_overrides(monkeypatch):
    import io
    import pytest
    import subprocess
    from middleware.core.recording.dataset_worker import (
        DatasetTopicProcess,
        _resolve_ready_timeout_sec,
    )

    monkeypatch.delenv("HC_DATASET_WORKER_READY_TIMEOUT_SEC", raising=False)
    assert _resolve_ready_timeout_sec({}) == 15.0
    assert _resolve_ready_timeout_sec({"ready_timeout_sec": 25}) == 25.0
    assert _resolve_ready_timeout_sec({"ready_timeout_sec": False}) == 15.0
    assert _resolve_ready_timeout_sec({"ready_timeout_sec": -1}) == 15.0
    assert _resolve_ready_timeout_sec({"ready_timeout_sec": float("inf")}) == 15.0

    monkeypatch.setenv("HC_DATASET_WORKER_READY_TIMEOUT_SEC", "20")
    assert _resolve_ready_timeout_sec({}) == 20.0
    assert _resolve_ready_timeout_sec({"ready_timeout_sec": 12}) == 12.0

    closed = threading.Event()

    class _HangingStdout:
        def __iter__(self):
            closed.wait(timeout=2.0)
            return iter(())

        def close(self):
            closed.set()

    class _FakePopen:
        def __init__(self, *_a, **_kw):
            self.stdin = io.StringIO()
            self.stdout = _HangingStdout()
            self.terminated = False

        def poll(self):
            return 0 if closed.is_set() else None

        def wait(self, timeout=None):
            closed.set()
            return 0

        def terminate(self):
            self.terminated = True
            closed.set()

        def kill(self):
            closed.set()

    monkeypatch.setattr(subprocess, "Popen", _FakePopen)
    worker = DatasetTopicProcess({"ready_timeout_sec": 0.05}, 214, "test_dataset_timeout")
    assert worker.ready_timeout_sec == 0.05
    t0 = time.monotonic()
    with pytest.raises(RuntimeError, match=r"did not become ready within 0\.05 seconds"):
        worker.start()
    assert time.monotonic() - t0 < 1.5
    assert worker.process is None



