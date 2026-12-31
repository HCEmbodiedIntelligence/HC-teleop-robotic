"""Bound avoidable work on the recording keys without weakening admission or sealing."""
import multiprocessing as mp
import queue
import threading
import time
from types import SimpleNamespace as NS

from mcap.reader import make_reader
import pytest

from middleware.core import storage_guard
from middleware.core.app import MiddlewareRuntime
from middleware.core.recording import mcap_writer_worker, recording_readiness, topic_recorder


def test_each_start_rechecks_capacity_without_rescanning_history(tmp_path, monkeypatch):
    walks = []
    free = iter((200, 100, 90, 1, 1))

    def usage(_):
        remaining = next(free) * 1024**3
        total = 500 * 1024**3
        return NS(total=total, free=remaining, used=total - remaining)

    def summarize(*_):
        walks.append(True)
        return {"teleop_logs": {"session_count": 17}}

    monkeypatch.setattr(storage_guard, "summarize_managed_directories", summarize)
    monitor = storage_guard.StorageMonitor(tmp_path, tmp_path, disk_usage_fn=usage)
    recoveries = []
    monkeypatch.setattr(monitor, "reclaim", lambda **kw: recoveries.append(kw["reason"]))
    assert monitor.status()["disk"]["free_gb"] == 200
    for remaining in (100, 90):
        snapshot = monitor.ensure_can_start_recording()
        assert snapshot["disk"]["free_gb"] == remaining
        assert snapshot["teleop_logs"]["session_count"] == 17
    assert len(walks) == 1
    with pytest.raises(storage_guard.DiskSpaceLowError):
        monitor.ensure_can_start_recording()
    assert recoveries == ["pre_start_low_disk"]


def test_resolved_preflight_reads_fresh_safety_and_reader_status_only(monkeypatch):
    monkeypatch.setattr(recording_readiness, "SETTLE_SEC", 0)
    runtime = object.__new__(MiddlewareRuntime)
    topic = "/observation/joint_states"
    item = dict(topic=topic, type="sensor_msgs/msg/JointState", outputs=["record"])
    runtime.config = {"ros": {"subscriptions": [item]}}
    runtime.session_profile_metadata = {}
    runtime.platform = object()
    runtime.recorder = NS(status=lambda: {"recording": False})
    runtime._safety_event_generation, runtime._safety_reason = 4, "locked"
    runtime._safety_event_lock = threading.Lock()
    runtime.cameras = {"head": NS(status=lambda: pytest.fail("queried unrelated RTC status"))}
    runtime.player = NS(status=lambda: {"is_active": False})
    runtime.startup_readiness = NS(status=lambda ros: {"ready": ros["state"] == "running"})
    states = iter(("error", "running", "error"))

    def ros_status():
        state = next(states)
        runtime._safety_event_generation = 5
        return {"state": state}

    runtime.ros = NS(status=ros_status)
    health = dict(**item, state="ok", messages=8, has_data=True, hz=100, min_hz=5,
                  last_received_age=.01, header_stamp_sec=time.time())
    runtime.recording_ros = NS(prepare_recording=lambda: None, status=lambda: dict(
        state="ready", readers=[dict(state="ready", reported_at=time.time())], topic_health={topic: health}
    ))
    summary = recording_readiness.prepare(runtime, {"mode": "local"})[-1]
    assert summary["safety_generation"] == 5 and summary["ready"]
    issues = recording_readiness.prepare(runtime, {"mode": "local"})[2]
    assert issues[0]["topic"] == "startup"


@pytest.mark.parametrize("initial", [b"prewarmed", b""])
def test_standby_reuses_only_resolved_schemas_and_retains_indexes(tmp_path, monkeypatch, initial):
    kind = "std_msgs/msg/String"
    lookups = []
    monkeypatch.setattr(topic_recorder, "_get_msg_def", lambda k: initial)
    monkeypatch.setattr(mcap_writer_worker, "_get_msg_def", lambda k: lookups.append(k) or b"fallback")
    for module in (topic_recorder, mcap_writer_worker):
        monkeypatch.setattr(module, "_lower_recording_priority", lambda: None)
    monkeypatch.setattr(mcap_writer_worker, "background_environment", lambda: {})
    events, commands, errors = queue.Queue(), queue.Queue(), queue.Queue()
    path = tmp_path / "warm.mcap"
    events.put(dict(topic="/one", msg_type=kind, _raw=b"one"))
    commands.put(dict(path=str(path), metadata={}, recording_topics=(("/one", kind),)))
    done = threading.Event()
    done.set()
    resources = dict(event_queue=events, messages=mp.Value("Q", 0), error_queue=errors,
                     ready_event=threading.Event(), finish_event=done, accepted=mp.Value("Q", 1),
                     queued_bytes=mp.Value("Q", 0), ingress_lock=threading.Lock())
    topic_recorder._standby_writer(commands, threading.Event(), resources, {kind})
    assert errors.empty() and resources["messages"].value == 1
    assert lookups == ([] if initial else [kind])
    with path.open("rb") as stream:
        reader = make_reader(stream, validate_crcs=True)
        assert [(s.data, m.data) for s, _, m in reader.iter_messages()] == [(initial or b"fallback", b"one")]


@pytest.mark.parametrize("fmt", ["mcap_mp4", "mcap"])
def test_stop_indexes_only_visible_mcap_and_keeps_sealed_source(tmp_path, fmt):
    recorder = topic_recorder.TopicRecorder({"directory": str(tmp_path / "data"), "format": fmt}, tmp_path)
    recorder.task_managed = True
    try:
        recorder.start("closed")
        assert recorder.record({"topic": "/events", "payload": {"step": 1}})
        status = recorder.stop(start_export=False)
        assert not status["error"] and status["messages"] == status["accepted"] == 1
        assert status.owns_file() and status["capture_window"]["raw_ingress_closed_ns"]
        assert recorder._inspection_cache_path(recorder.path).exists() == (fmt == "mcap")
    finally:
        recorder.shutdown()
