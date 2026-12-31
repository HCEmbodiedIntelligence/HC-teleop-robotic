"""Cold boot and recovery without real hardware, real DDS or an RTC viewer."""
import asyncio
import json
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from middleware.core.control import startup_readiness as startup
from middleware.core.control.active_blockers import evaluate_active_blockers
from middleware.core.control.control_ownership import ControlOwnership
from middleware.core.control.intervention_api import register_intervention_routes
from middleware.core.control.ros_bridge import RosBridge
from middleware.core.control.safety_controller import SafetyController
from middleware.core.control.teleop_api import register_teleop_routes


def rig(gate):
    mux = dict(enabled=True, hardware_ready=False, hardware_ready_age=0.05,
               output_enabled=False, feedback_ready=True, feedback_generation=0)
    ros = dict(state="running", command_mux=mux, legacy_control=dict(feedback_ready=True),
               topic_health={}, ownership=dict(state="OFF"))
    runtime = NS(
        startup_readiness=gate, _stopping=False, _safety_reason="startup",
        _safety_event_lock=threading.RLock(), _safety_event_generation=0,
        _on_safety_event=Mock(), _on_safety_resume=Mock(), _log=Mock(),
        config=dict(ros=dict(legacy_control_profile="x1", command_mux={}), safety={}),
        ros=NS(status=lambda: ros, ownership=ControlOwnership(), publish=Mock(), set_control_source=Mock(),
               set_command_output_enabled=Mock(), recover_intervention=Mock()),
        control_runtime=NS(enabled=True, status=Mock(return_value=dict(state="running"))),
        vr=NS(status=Mock(return_value=dict(state="running", peer=None)), send_event=Mock(),
              while_platform_slot_free=lambda fn: fn()),
        cameras=dict(head=NS(status=Mock(return_value=dict(state="running", peers=0, receiver_stale=True)))),
        recording_ros=NS(status=Mock(return_value=dict(state="monitoring", readers=[
            dict(group="control", pid=315, state="standby", reported_at=time.time())]))),
        recorder=None, player=None, emit=Mock(),
    )
    return runtime


@pytest.fixture
def clock(monkeypatch):
    tick = NS(now=100.0)
    monkeypatch.setattr(startup, "time", NS(monotonic=lambda: tick.now, time=time.time))
    return tick


def drive(runtime, clock, duration):
    for _ in range(int(duration * 2)):
        clock.now += 0.5
        runtime.startup_readiness.sample(runtime)


def test_waits_for_last_enabled_process_before_counting_ten_seconds(monkeypatch, clock):
    monkeypatch.setenv("HC_RUNTIME_MODE", "teleop")
    monkeypatch.delenv("HC_STARTUP_STABLE_SEC", raising=False)
    monkeypatch.delenv("HC_REQUIRED_SENSOR_TOPICS", raising=False)
    gate = startup.StartupReadiness.from_environment()
    runtime = rig(gate)
    mux = runtime.ros.status()["command_mux"]
    mux["hardware_ready_age"] = None
    runtime.cameras["head"].status.return_value.update(state="starting")
    reader = runtime.recording_ros.status()["readers"][0]
    reader["state"] = "starting"
    runtime.control_runtime.status.return_value.update(state="starting")
    drive(runtime, clock, 12)
    assert gate.status()["phase"] == "waiting" and len(gate.status()["blockers"]) == 4
    mux["hardware_ready_age"] = 0.02
    runtime.control_runtime.status.return_value.update(state="running")
    reader["state"] = "standby"
    drive(runtime, clock, 8)
    assert "相机服务 head" in startup.readiness_denial(runtime)
    runtime.cameras["head"].status.return_value.update(state="running")
    gate.sample(runtime)
    drive(runtime, clock, 9.5)
    assert gate.status()["remaining_sec"] == 0.5 and not gate.status()["ready"]
    drive(runtime, clock, 0.5)
    assert gate.status()["ready"] and not startup.readiness_denial(runtime)
    assert not mux["hardware_ready"] and not mux["output_enabled"]
    runtime.ros.set_command_output_enabled.assert_not_called()
    runtime.ros.publish.assert_not_called()
    assert SafetyController.resume(runtime, "explicit")
    runtime.ros.set_command_output_enabled.assert_called_once_with(True)


@pytest.mark.parametrize("value", ["nan", "0", "-1", "inf", "invalid"])
def test_invalid_stable_time_holds_lock_without_restarting(monkeypatch, clock, value):
    monkeypatch.setenv("HC_RUNTIME_MODE", "simulation")
    monkeypatch.setenv("HC_STARTUP_STABLE_SEC", value)
    assert startup.StartupReadiness.from_environment() is None
    monkeypatch.setenv("HC_RUNTIME_MODE", "teleop")
    gate = startup.StartupReadiness.from_environment()
    runtime = rig(gate)
    gate.sample(runtime)
    assert "HC_STARTUP_STABLE_SEC" in startup.readiness_denial(runtime)
    json.dumps(gate.status(), allow_nan=False)


def test_disabled_vr_unmanaged_control_and_recording_prepare_are_independent(monkeypatch, clock):
    monkeypatch.setenv("HC_RUNTIME_MODE", "teleop")
    monkeypatch.setenv("HC_REQUIRED_SENSOR_TOPICS", " /head, , /head ")
    monkeypatch.setenv("HC_STARTUP_STABLE_SEC", "1")
    gate = startup.StartupReadiness.from_environment()
    runtime = rig(gate)
    runtime.cameras.clear()
    runtime.config["vr"] = dict(enabled=False)
    runtime.vr = None
    runtime.control_runtime.enabled = False
    runtime.control_runtime.status.return_value.update(state="unmanaged")
    assert gate.status()["required_sensor_topics"] == ["/head"]
    gate.sample(runtime)
    assert "/head" in startup.readiness_denial(runtime)
    runtime.ros.status()["topic_health"]["/head"] = dict(state="ok")
    drive(runtime, clock, 1.5)
    assert gate.status()["ready"]
    runtime.recording_ros.status().update(state="ready", topic_health={"/head": dict(state="no_data")})
    drive(runtime, clock, 1)
    assert gate.status()["ready"]
    runtime.ros.status()["topic_health"]["/head"]["state"] = "low_rate"
    drive(runtime, clock, 1)
    assert "low_rate" in startup.readiness_denial(runtime)
    runtime._on_safety_event.assert_called_once()


@pytest.mark.parametrize("failure", ["lost", "brief_loss", "heartbeat", "core", "stale", "reader_then_feedback"])
def test_failure_locks_once_and_recovery_needs_stable_feedback_and_new_intent(clock, failure):
    gate = startup.StartupReadiness(2.0, ())
    runtime = rig(gate)
    ros, mux = runtime.ros.status(), runtime.ros.status()["command_mux"]
    gate.sample(runtime)
    drive(runtime, clock, 2)
    assert gate.status()["ready"]
    if failure == "reader_then_feedback":
        runtime.recording_ros.status()["readers"][0].update(reported_at=1)
        drive(runtime, clock, 0.5)
        assert not gate.status()["ready"]
        runtime._on_safety_event.assert_not_called()
    if failure in {"lost", "reader_then_feedback"}:
        ros["legacy_control"].update(feedback_ready=False)
    elif failure == "brief_loss":
        mux["feedback_generation"] += 1
    elif failure == "heartbeat":
        mux["hardware_ready_age"] = 2
    elif failure == "core":
        ros.update(isolated_control_process=True, snapshot_monotonic_ns=1)
    elif failure == "stale":
        clock.now += 1.1
        assert not gate.status()["ready"]
    gate.sample(runtime)
    assert not gate.status()["ready"]
    assert not SafetyController.resume(runtime, "explicit", origin="vr")
    runtime._on_safety_event.assert_called_once()
    assert runtime._on_safety_event.call_args.kwargs == dict(force=True)
    ros.update(isolated_control_process=False)
    mux["hardware_ready_age"] = 0.05
    ros["legacy_control"].update(feedback_ready=True)
    runtime.recording_ros.status()["readers"][0].update(reported_at=time.time())
    gate.sample(runtime)
    drive(runtime, clock, 1.5)
    assert not gate.status()["ready"]
    drive(runtime, clock, 0.5)
    assert gate.status()["ready"]
    runtime._on_safety_event.assert_called_once()
    runtime.ros.set_command_output_enabled.assert_not_called()
    runtime.ros.publish.assert_not_called()


def test_late_observer_from_old_config_cannot_stop_new_control(clock):
    gate = startup.StartupReadiness(1, ())
    runtime = rig(gate)
    drive(runtime, clock, 2)
    runtime.startup_readiness = startup.StartupReadiness(1, ())
    runtime.ros.status()["state"] = "error"
    gate.sample(runtime)
    runtime._on_safety_event.assert_not_called()


def test_partial_prepare_preserves_only_same_reader_fresh_heartbeat(clock):
    gate = startup.StartupReadiness(1, ())
    runtime = rig(gate)
    recording = runtime.recording_ros.status()
    readers = recording["readers"]
    readers.append(dict(group="camera_meta", pid=317, state="monitoring", reported_at=time.time()))
    drive(runtime, clock, 2)
    assert gate.status()["ready"]
    recording.update(state="starting")
    readers[0]["state"] = "ready"
    readers[1] = dict(group="camera_meta", pid=317, state="starting")
    drive(runtime, clock, 0.5)
    assert gate.status()["ready"]
    assert not startup.StartupReadiness(1, ())._readers_live(recording)
    readers[1]["pid"] = 318
    drive(runtime, clock, 0.5)
    assert not gate.status()["ready"]
    readers[1]["pid"] = 317
    gate._reader_reports["camera_meta", 317] = time.time() - 4
    assert not gate._readers_live(recording)
    readers[1].update(state="error", error="reader exited")
    assert not gate._readers_live(recording)
    runtime._on_safety_event.assert_not_called()


def test_never_acknowledged_enable_needs_a_new_user_request(clock):
    gate = startup.StartupReadiness(1, ())
    runtime = rig(gate)
    drive(runtime, clock, 2)
    mux = runtime.ros.status()["command_mux"]
    mux["output_enabled"] = True
    drive(runtime, clock, 1.5)
    assert "未收到硬件就绪确认" in startup.readiness_denial(runtime)
    runtime._on_safety_event.assert_called_once()


def test_crash_is_actionable_and_no_auto_resume_after_new_core(clock):
    gate = startup.StartupReadiness(1, ())
    runtime = rig(gate)
    drive(runtime, clock, 2)
    ros = runtime.ros.status()
    ros.update(state="error", error="core process exited")
    drive(runtime, clock, 1)
    assert "手动重启" in startup.readiness_denial(runtime)
    items = evaluate_active_blockers(dict(ros=ros, startup_readiness=gate.status()))["items"]
    assert any(a["id"] == "restart_control" for item in items for a in item.get("actions", []))
    ros.update(state="running", control_process=dict(boot_id="replacement"))
    drive(runtime, clock, 1)
    assert not gate.status()["ready"]
    drive(runtime, clock, 1)
    assert gate.status()["ready"]
    runtime._on_safety_event.assert_called_once()
    runtime.ros.set_command_output_enabled.assert_not_called()


def test_first_core_error_snapshot_denies_status_recording_and_control(monkeypatch, clock):
    from middleware.core.app import MiddlewareRuntime

    monkeypatch.setenv("HC_RUNTIME_MODE", "teleop")
    monkeypatch.setenv("HC_RECORDING_READINESS", "1")
    gate = startup.StartupReadiness(10, ())
    runtime = rig(gate)
    runtime._build_hardware_manifest = lambda: {}
    runtime.recording_input_status = MiddlewareRuntime.recording_input_status.__get__(runtime)
    runtime.storage_status = lambda: {}
    runtime._perf_sampler = NS(sample=lambda **kwargs: {})
    runtime.session_profile_metadata = {}
    runtime.started_at, runtime.websockets = time.time(), set()
    topic = "/observation/joint_states"
    item = dict(topic=topic, type="sensor_msgs/msg/JointState", outputs=["record"])
    runtime.config["ros"]["subscriptions"] = [item]
    executor = runtime.recording_ros.status()
    executor["readers"][0]["state"] = "ready"
    executor.update(state="ready", topic_health={topic: dict(
        **item, state="ok", messages=10, has_data=True, hz=100, min_hz=5, clock_ok=True,
        last_received_age=.01, header_stamp_sec=time.time())})
    ros = runtime.ros.status()
    ros["control_process"] = dict(boot_id="original")
    gate.sample(runtime)
    drive(runtime, clock, 10)
    assert MiddlewareRuntime.status(runtime)["recording_readiness"]["ready"]
    ros.update(state="error", error="control process exited")
    # No watcher tick between detecting the crash and serving these reads.
    status = MiddlewareRuntime.status(runtime)
    assert status["ros"]["state"] == "error"
    readiness = status["startup_readiness"]
    assert not readiness["ready"] and readiness["phase"] == "waiting"
    assert readiness["observed_sec"] == 0 and readiness["remaining_sec"] == 10
    assert "手动重启" in readiness["reason"]
    assert not status["recording_readiness"]["ready"]
    assert status["recording_readiness"]["reason"] == readiness["reason"]
    assert startup.readiness_denial(runtime) == readiness["reason"]
    assert not SafetyController.resume(runtime, "explicit")
    runtime._on_safety_event.assert_not_called()
    # Even a replacement that arrived before the next sample cannot inherit readiness.
    ros.update(state="running", control_process=dict(boot_id="replacement"))
    assert not MiddlewareRuntime.status(runtime)["startup_readiness"]["ready"]
    assert startup.readiness_denial(runtime)
    gate.sample(runtime)
    runtime._on_safety_event.assert_called_once()
    drive(runtime, clock, 10)
    for _ in range(3):
        assert MiddlewareRuntime.status(runtime)["startup_readiness"]["observed_sec"] == 9.5
        assert startup.readiness_denial(runtime)
    drive(runtime, clock, .5)
    assert MiddlewareRuntime.status(runtime)["startup_readiness"]["ready"]
    assert not startup.readiness_denial(runtime)
    runtime.ros.set_command_output_enabled.assert_not_called()


def test_unreadable_live_control_state_cannot_reuse_cached_grant(clock):
    gate = startup.StartupReadiness(1, ())
    runtime = rig(gate)
    drive(runtime, clock, 2)
    assert gate.status()["ready"]
    runtime.ros.status = Mock(side_effect=[None, RuntimeError("bridge closed")])
    assert not SafetyController.resume(runtime, "explicit")
    assert "控制状态读取失败" in startup.readiness_denial(runtime)
    runtime.ros.set_command_output_enabled.assert_not_called()


def test_blocked_routes_reject_resume_source_and_model_but_never_stop():
    gate = startup.StartupReadiness(1, ())
    runtime = rig(gate)
    # Isolate readiness from both the software latch and automatic recording.
    runtime._safety_reason = ""
    runtime.ros.ownership.recording_enabled = False
    webapp = web.Application()
    register_teleop_routes(webapp, NS(), runtime)
    register_intervention_routes(webapp, runtime)
    async def check():
        async with TestClient(TestServer(webapp)) as client:
            for path, body in [
                ("/api/safety/resume", {}),
                ("/api/teleop/source", {"source": "motion"}),
                ("/api/teleop/home", {}),
                ("/api/control/intervention/enable", {}),
                ("/api/control/intervention/enable_dagger", {}),
                ("/api/control/intervention/start_model", {}),
                ("/api/control/intervention/recover", {}),
            ]:
                response = await client.post(path, json=body)
                assert response.status == 409, (path, await response.text())
            assert (await client.post("/api/safety/stop", json={})).status == 202
    asyncio.run(check())
    runtime.ros.set_control_source.assert_not_called()
    runtime._on_safety_resume.assert_not_called()
    runtime._on_safety_event.assert_called_once()
    allowed, reason = SafetyController.operator_button(runtime, "A", time.monotonic() + 1,
                                                        lambda: True, earliest=time.monotonic())
    assert not allowed and reason == gate.status()["reason"]
    SafetyController.dispatch_resume(runtime, "vr", origin="vr")
    runtime._on_safety_resume.assert_not_called()
    blocked = evaluate_active_blockers(dict(startup_readiness=gate.status(), safety_stop_active=True))
    assert blocked["items"][0]["code"] == "startup_readiness"
    assert not any(a["id"] == "resume_safety" for item in blocked["items"] for a in item.get("actions", []))


def test_watch_progresses_without_status_clients(monkeypatch):
    monkeypatch.setattr(startup, "_SAMPLE_PERIOD", 0.01)
    gate = startup.StartupReadiness(0.02, ())
    runtime = rig(gate)
    async def run():
        task = asyncio.create_task(gate.watch(runtime))
        try:
            deadline = time.monotonic() + 1
            while runtime.recording_ros.status.call_count < 5 and time.monotonic() < deadline:
                await asyncio.sleep(0.01)
            assert gate.status()["ready"]
        finally:
            runtime._stopping = True
            await task
    asyncio.run(run())


def test_watch_keeps_sampling_and_detects_feedback_loss_during_web_stall(monkeypatch):
    monkeypatch.setattr(startup, "_SAMPLE_PERIOD", 0.01)
    gate = startup.StartupReadiness(0.02, ())
    runtime = rig(gate)
    mux = runtime.ros.status()["command_mux"]
    mux.update(output_enabled=True, hardware_ready=True)
    stopped = threading.Event()
    runtime._on_safety_event.side_effect = lambda *args, **kwargs: stopped.set()

    async def run():
        task = asyncio.create_task(gate.watch(runtime))
        try:
            deadline = time.monotonic() + 1
            while not gate.status()["ready"] and time.monotonic() < deadline:
                await asyncio.sleep(0.01)
            assert gate.status()["ready"]
            before = runtime.recording_ros.status.call_count
            # Block the dashboard loop beyond the real watchdog deadline.
            # Neither healthy sampling nor a genuine stop may wait for asyncio.
            time.sleep(startup._MAX_SAMPLE_GAP + 0.1)
            assert runtime.recording_ros.status.call_count >= before + 2
            assert gate.status()["ready"]
            runtime._on_safety_event.assert_not_called()
            mux["feedback_ready"] = False
            assert stopped.wait(0.75)
            assert not gate.status()["ready"]
            runtime._on_safety_event.assert_called_once()
            assert "必要关节反馈缺失或过期" in runtime._on_safety_event.call_args.args[0]
            assert runtime._on_safety_event.call_args.kwargs == {"force": True}
        finally:
            runtime._stopping = True
            await asyncio.wait_for(task, timeout=1)

    asyncio.run(run())


@pytest.mark.parametrize("end", ["cancel", "reload", "shutdown"])
def test_watch_retires_its_sampler_before_returning(monkeypatch, end):
    monkeypatch.setattr(startup, "_SAMPLE_PERIOD", 0.01)
    gate = startup.StartupReadiness(0.02, ())
    runtime = rig(gate)
    ros = runtime.ros.status()
    samplers = set()
    release = threading.Event()

    async def run():
        loop = asyncio.get_running_loop()
        in_flight = asyncio.Event()

        def observe():
            samplers.add(threading.current_thread())
            if gate.status()["ready"] and not release.is_set():
                loop.call_soon_threadsafe(in_flight.set)
                release.wait(2)
            return ros

        runtime.ros.status = observe
        task = asyncio.create_task(gate.watch(runtime))
        try:
            await asyncio.wait_for(in_flight.wait(), timeout=1)
            if end == "cancel":
                task.cancel()
                release.set()
                with pytest.raises(asyncio.CancelledError):
                    await asyncio.wait_for(task, timeout=1)
            else:
                # An in-flight read from a retired generation must never
                # propagate its error to the new configuration.
                ros["state"] = "error"
                if end == "reload":
                    runtime.startup_readiness = startup.StartupReadiness(1, ())
                else:
                    runtime._stopping = True
                release.set()
                await asyncio.wait_for(task, timeout=1)
            assert len(samplers) == 1
            assert not next(iter(samplers)).is_alive()
            runtime._on_safety_event.assert_not_called()
        finally:
            release.set()
            runtime._stopping = True

    asyncio.run(run())


def test_real_feedback_guard_latches_and_keeps_a_short_interruption_visible():
    bridge = RosBridge({"_startup_feedback_guard": True, "_initial_safety_latched": True,
                        "_startup_stable_sec": 10.0,
                        "legacy_control_profile": "x1", "intervention": {"legacy_topics": True}},
                       lambda *_: None)
    bridge._boundary = NS(feedback_fresh=Mock(return_value=True))
    bridge.receive_hardware_ready(False)
    with bridge._lock:
        bridge._observe_feedback_locked(True)
        assert set(bridge._missing_control_peers) == {"solver", "teleop"}
        with pytest.raises(ValueError, match="heartbeat"):
            bridge.set_command_output_enabled(True)
        for peer in ("solver", "teleop"):
            bridge.ownership.peer(peer, peer)
        bridge._observe_feedback_locked(True)
        bridge.set_command_output_enabled(True)
        bridge._observe_feedback_locked(False)
        bridge._observe_feedback_locked(True)
        assert bridge._feedback_generation == 1
        assert bridge._estop_latched and not bridge._command_output_enabled
        with pytest.raises(ValueError, match="wait for stable feedback"):
            bridge.set_command_output_enabled(True)
        bridge._boundary.feedback_fresh.return_value = False
        with pytest.raises(ValueError, match="feedback"):
            bridge.set_command_output_enabled(True)
        assert bridge._estop_latched and not bridge._command_output_enabled
