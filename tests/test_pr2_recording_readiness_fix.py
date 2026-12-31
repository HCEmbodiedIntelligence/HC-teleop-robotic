"""Regression tests for recording warmup readiness reset, warm-only fast readiness, stop/start lifecycle, and orphan guard."""
from __future__ import annotations

import queue
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from middleware.core.recording import reader_affinity
from middleware.core.recording import ros_recording_executor as rec_mod


REPO_ROOT = Path(__file__).resolve().parents[1]


def test_ros_recording_executor_clears_seen_in_prepared_with_warmup_reset():
    src = (REPO_ROOT / "middleware/core/recording/ros_recording_executor.py").read_text(encoding="utf-8")
    anchor = "if not accepting_event.is_set():"
    idx = src.index(anchor)
    snippet = src[idx : idx + 350]
    assert "timestamps[t].clear()" in snippet
    assert "message_counts[t] = 0" in snippet
    assert "seen_in_prepared.clear()" in snippet


def test_apply_dataset_affinity_returns_true_when_slice_entered(monkeypatch):
    monkeypatch.delenv("HC_DATASET_CPUS", raising=False)
    monkeypatch.setattr(
        reader_affinity,
        "apply_process_role",
        lambda role, apply_nice=False: SimpleNamespace(applied_slice=True, applied_affinity=False),
    )
    assert reader_affinity.apply_dataset_affinity() is True

    monkeypatch.setattr(
        reader_affinity,
        "apply_process_role",
        lambda role, apply_nice=False: SimpleNamespace(applied_slice=False, applied_affinity=False),
    )
    assert reader_affinity.apply_dataset_affinity() is False


@pytest.mark.parametrize("recovering", [False, True])
def test_warm_only_worker_reports_fast_ready_and_publishes_before_ready_event(monkeypatch, recovering):
    statuses: queue.Queue = queue.Queue()
    stop = threading.Event()
    accepting = threading.Event()
    reset = threading.Event()
    ready = threading.Event()
    event_order: list[str] = []

    orig_ready_set = ready.set

    def tracked_ready_set():
        event_order.append(f"ready_set:qsize={statuses.qsize()}")
        orig_ready_set()

    ready.set = tracked_ready_set  # type: ignore[method-assign]

    callbacks: dict[str, object] = {}

    class _FakeSub:
        def __init__(self, topic: str):
            self.topic_name = topic

    class _FakeNode:
        def __init__(self):
            self.subscriptions = []
            self.publishers = []

        def create_subscription(self, _msg_type, topic, cb, _qos, raw=False):
            callbacks[topic] = cb
            sub = _FakeSub(topic)
            self.subscriptions.append(sub)
            return sub

        def destroy_subscription(self, sub):
            if sub in self.subscriptions:
                self.subscriptions.remove(sub)

        def count_publishers(self, _topic):
            return 1

        def destroy_node(self):
            pass

    spin_count = {"n": 0}

    class _FakeExecutor:
        def add_node(self, _node):
            pass

        def spin_once(self, timeout_sec=0.01):
            if ready.is_set() and "/cam/color" in callbacks:
                spin_count["n"] += 1
                if recovering and spin_count["n"] == 2:
                    # Two frames are not enough if the measured rate is still low.
                    time.sleep(.06)
                if spin_count["n"] <= (6 if recovering else 3):
                    callbacks["/cam/color"](b"\x00" * 16)
            time.sleep(0.005)

        def shutdown(self):
            pass

    class _FakeQosObserver:
        def __init__(self, _nodes):
            pass

        def start(self):
            pass

        def refresh(self):
            pass

        def detach_endpoint(self, _sub):
            pass

        def status(self):
            return {"mismatches": []}

        def stop(self):
            pass

    modules = {
        "rclpy": SimpleNamespace(init=lambda **kw: None, create_node=lambda *a, **kw: _FakeNode()),
        "rclpy.context": SimpleNamespace(Context=lambda: SimpleNamespace(try_shutdown=lambda: None)),
        "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=_FakeExecutor),
        "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
        "rosidl_runtime_py.utilities": SimpleNamespace(get_message=lambda _t: bytes),
        "middleware.core.control.ros_executor": SimpleNamespace(create_single_threaded_executor=lambda *_a, **_kw: _FakeExecutor()),
        "middleware.core.control.qos_event_observer": SimpleNamespace(QosEventObserver=_FakeQosObserver),
        "middleware.core.control.ros_qos": SimpleNamespace(
            recording_subscription_qos=lambda _i: object(),
            warm_recording_subscription_qos=lambda _i: object(),
        ),
    }

    subs = [{"topic": "/cam/color", "type": "sensor_msgs/msg/Image", "outputs": ["record"]}]
    if recovering:
        subs[0]["min_hz"] = 20
    # Enable capture_window so /cam/color is an idle warm sensor topic (has_capture_subscriptions == False).
    capture_window = SimpleNamespace(enabled=lambda: True, bounds=lambda: (0, 0), id=lambda: None, snapshot=lambda: None)

    worker_thread = threading.Thread(
        target=lambda: (
            rec_mod._raw_recording_process(
                {"enabled": True, "subscriptions": subs},
                subs,
                queue.Queue(),
                accepting,
                SimpleNamespace(get_lock=lambda: threading.Lock(), get_obj=lambda: SimpleNamespace(value=0)),
                stop,
                reset,
                ready,
                statuses,
                None,
                capture_window,
            )
        ),
        daemon=True,
    )
    with patch.dict(sys.modules, modules), patch.object(rec_mod, "_lower_recording_priority"), patch.object(
        rec_mod, "_parent_exited", return_value=False
    ):
        worker_thread.start()
        try:
            # Wait for initial monitoring status
            deadline = time.monotonic() + 2.0
            while statuses.empty() and time.monotonic() < deadline:
                time.sleep(0.01)
            while not statuses.empty():
                statuses.get_nowait()

            reset.set()
            assert ready.wait(timeout=2.0)
            # publish_status("ready") MUST have been enqueued BEFORE subscriptions_ready_event.set()
            assert event_order and not event_order[0].endswith("qsize=0")

            # Admission needs two samples. Reporting only the first before
            # the normal 500 ms refresh delays an otherwise ready camera.
            seen_data = False
            seen_low_rate = False
            deadline = time.monotonic() + 0.35
            while time.monotonic() < deadline:
                try:
                    snap = statuses.get(timeout=0.02)
                except queue.Empty:
                    continue
                camera = snap.get("topic_health", {}).get("/cam/color", {})
                if snap.get("prepare_gen") == 1 and camera.get("has_data") and camera["messages"] >= 2:
                    if recovering and camera["state"] == "low_rate":
                        seen_low_rate = True
                        continue
                    seen_data = True
                    break
            assert seen_data is True
            if recovering:
                assert seen_low_rate and camera["state"] == "ok"
        finally:
            stop.set()
            worker_thread.join(timeout=2.0)


def test_preflight_wakes_on_another_reader_without_consuming_its_status():
    executor = rec_mod.RosRecordingExecutor({"subscriptions": []}, SimpleNamespace())
    other = executor._mp.Queue(maxsize=4)
    executor._workers.append({"status_queue": other})
    try:
        updated = threading.Event()
        waiter = threading.Thread(target=lambda: (executor.wait_for_reader_update(2.), updated.set()))
        waiter.start()
        assert not updated.wait(.02)
        status = {"state": "ready", "prepare_gen": 3, "topic_health": {}}
        other.put(status)
        assert updated.wait(.5)
        assert other.get_nowait() == status
    finally:
        waiter.join(2.5)
        for worker in executor._workers:
            worker["status_queue"].close()
            worker["status_queue"].join_thread()


def test_prepare_recording_clears_stale_topic_health_and_filters_old_prepare_gen():
    recorder = SimpleNamespace(is_recording=lambda: False)
    executor = rec_mod.RosRecordingExecutor({"enabled": True, "subscriptions": []}, recorder)
    q1: queue.Queue = queue.Queue()
    ready_ev = threading.Event()
    reset_ev = threading.Event()
    alive_proc = SimpleNamespace(is_alive=lambda: True, exitcode=None)
    executor._process = alive_proc
    executor._workers = [
        {
            "name": "all",
            "subscriptions": [],
            "process": alive_proc,
            "status_queue": q1,
            "status": {
                "state": "monitoring",
                "prepare_gen": 1,
                "topic_health": {"/cam/color": {"messages": 42, "has_data": True}},
            },
            "expected_prepare_gen": 1,
            "last_prepare_gen": 1,
            "reset": reset_ev,
            "ready": ready_ev,
        }
    ]
    executor._status["topic_health"] = {"/cam/color": {"messages": 42, "has_data": True}}

    # Push a stale pre-prepare snapshot that arrives late after prepare_recording resets state
    q1.put({"state": "monitoring", "prepare_gen": 1, "topic_health": {"/cam/color": {"messages": 99, "has_data": True}}})

    def _sim_worker():
        while not reset_ev.is_set():
            time.sleep(0.005)
        # Enqueue an outdated gen=1 snapshot followed by the real gen=2 reset snapshot
        q1.put({"state": "monitoring", "prepare_gen": 1, "topic_health": {"/cam/color": {"messages": 100, "has_data": True}}})
        q1.put({"state": "ready", "prepare_gen": 2, "topic_health": {"/cam/color": {"messages": 0, "has_data": False}}})
        ready_ev.set()

    t = threading.Thread(target=_sim_worker, daemon=True)
    t.start()
    try:
        executor.prepare_recording()
    finally:
        t.join(timeout=2.0)

    health = executor.get_topic_health()
    assert health["/cam/color"]["messages"] == 0
    assert health["/cam/color"]["has_data"] is False


def test_stop_does_not_revert_to_recording_and_restart_does_not_mask_immediate_crash():
    recorder = SimpleNamespace(
        is_recording=lambda: False,
        status=lambda: {"error": None},
        ipc_resources=lambda: (queue.Queue(), threading.Event(), None),
    )
    executor = rec_mod.RosRecordingExecutor({"enabled": True, "subscriptions": []}, recorder)
    q1: queue.Queue = queue.Queue()
    dead_proc = SimpleNamespace(is_alive=lambda: False, exitcode=0, join=lambda timeout=None: None)
    executor._process = dead_proc
    executor._workers = [
        {
            "name": "all",
            "subscriptions": [],
            "process": dead_proc,
            "status_queue": q1,
            "status": {"state": "recording", "active": True, "received": 10},
            "expected_prepare_gen": 0,
            "last_prepare_gen": 0,
            "reset": threading.Event(),
            "ready": threading.Event(),
        }
    ]
    executor.stop()
    st = executor.status()
    assert st["state"] == "stopped"
    assert st["active"] is False

    # Simulate restart where new worker crashes immediately with exitcode=137 before sending any status
    class _CrashProc:
        exitcode = 137

        def start(self):
            pass

        def is_alive(self):
            return False

    executor._mp = SimpleNamespace(Process=lambda **kw: _CrashProc())
    executor.start()
    st2 = executor.status()
    assert st2["state"] == "error"
    assert "137" in (st2["error"] or "")


def test_x1l_single_category_worker_receives_normal_recording_priority():
    captured_configs: list[dict] = []

    class _FakeProc:
        exitcode = None

        def __init__(self, *, target, args, name, daemon):
            captured_configs.append(args[0])

        def start(self):
            pass

        def is_alive(self):
            return True

    recorder = SimpleNamespace(
        is_recording=lambda: False,
        ipc_resources=lambda: (queue.Queue(), threading.Event(), None),
    )
    cfg = {
        "enabled": True,
        "legacy_control_profile": "/profiles/x1l",
        "subscriptions": [{"topic": "/observation/joint_states", "type": "sensor_msgs/msg/JointState"}],
    }
    executor = rec_mod.RosRecordingExecutor(cfg, recorder)
    executor._mp = SimpleNamespace(Process=_FakeProc)
    executor.start()
    assert len(captured_configs) == 1
    assert captured_configs[0]["_normal_recording_priority"] is True
    assert captured_configs[0]["_recording_reader_group"] == "all"


def test_raw_recording_process_exits_when_parent_process_dies():
    statuses: queue.Queue = queue.Queue()
    stop = threading.Event()
    accepting = threading.Event()
    reset = threading.Event()
    ready = threading.Event()

    class _FakeNode:
        subscriptions = []
        publishers = []

        def destroy_node(self):
            pass

    class _FakeExecutor:
        def add_node(self, _node):
            pass

        def spin_once(self, timeout_sec=0.01):
            time.sleep(0.005)

        def shutdown(self):
            pass

    class _FakeQosObserver:
        def __init__(self, _nodes):
            pass

        def start(self):
            pass

        def status(self):
            return {"mismatches": []}

        def stop(self):
            pass

    modules = {
        "rclpy": SimpleNamespace(init=lambda **kw: None, create_node=lambda *a, **kw: _FakeNode()),
        "rclpy.context": SimpleNamespace(Context=lambda: SimpleNamespace(try_shutdown=lambda: None)),
        "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=_FakeExecutor),
        "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
        "rosidl_runtime_py.utilities": SimpleNamespace(get_message=lambda _t: bytes),
        "middleware.core.control.ros_executor": SimpleNamespace(create_single_threaded_executor=lambda *_a, **_kw: _FakeExecutor()),
        "middleware.core.control.qos_event_observer": SimpleNamespace(QosEventObserver=_FakeQosObserver),
        "middleware.core.control.ros_qos": SimpleNamespace(
            recording_subscription_qos=lambda _i: object(),
            warm_recording_subscription_qos=lambda _i: object(),
        ),
    }
    fake_parent = SimpleNamespace(pid=4242, is_alive=lambda: False)
    with patch.dict(sys.modules, modules), patch.object(rec_mod, "_lower_recording_priority"), patch.object(
        rec_mod.mp, "parent_process", return_value=fake_parent
    ):
        rec_mod._raw_recording_process(
            {"enabled": True, "subscriptions": []},
            [],
            queue.Queue(),
            accepting,
            None,
            stop,
            reset,
            ready,
            statuses,
            None,
        )
    assert not stop.is_set()
    assert not statuses.empty()


def test_prepare_recording_timeout_defaults_to_15s_and_supports_overrides(monkeypatch):
    import pytest

    monkeypatch.delenv("HC_RECORDING_PREPARE_TIMEOUT_SEC", raising=False)
    recorder = SimpleNamespace(is_recording=lambda: False)

    ex_default = rec_mod.RosRecordingExecutor({"enabled": True, "subscriptions": []}, recorder)
    assert ex_default._resolve_prepare_timeout_sec() == 15.0

    ex_bad = rec_mod.RosRecordingExecutor(
        {"enabled": True, "subscriptions": [], "prepare_ready_timeout_sec": float("nan")},
        recorder,
    )
    assert ex_bad._resolve_prepare_timeout_sec() == 15.0

    ex_bool = rec_mod.RosRecordingExecutor(
        {"enabled": True, "subscriptions": [], "prepare_ready_timeout_sec": True},
        recorder,
    )
    assert ex_bool._resolve_prepare_timeout_sec() == 15.0

    monkeypatch.setenv("HC_RECORDING_PREPARE_TIMEOUT_SEC", "22")
    assert ex_default._resolve_prepare_timeout_sec() == 22.0

    ex_short = rec_mod.RosRecordingExecutor(
        {"enabled": True, "subscriptions": [], "prepare_ready_timeout_sec": 0.05},
        recorder,
    )
    assert ex_short._resolve_prepare_timeout_sec() == 0.05
    alive_proc = SimpleNamespace(is_alive=lambda: True, exitcode=None)
    ex_short._process = alive_proc
    ex_short._workers = [
        {
            "name": "all",
            "subscriptions": [],
            "process": alive_proc,
            "status_queue": queue.Queue(),
            "status": {},
            "expected_prepare_gen": 0,
            "last_prepare_gen": 0,
            "reset": threading.Event(),
            "ready": threading.Event(),
        }
    ]
    t0 = time.monotonic()
    with pytest.raises(TimeoutError, match=r"within 0\.05 seconds"):
        ex_short.prepare_recording()
    assert time.monotonic() - t0 < 1.5
