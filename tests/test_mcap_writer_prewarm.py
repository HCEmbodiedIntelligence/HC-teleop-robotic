"""Prewarming must never pre-open a capture or reuse its data or policy."""
import json
import os
import queue
import threading
import time

from mcap.reader import make_reader
import pytest

from middleware.core.recording import topic_recorder
from middleware.core.recording.recording_cdr import read_string, write_string
from middleware.core.recording.topic_recorder import TopicRecorder, read_recording_metadata


def _recorder(tmp_path, monkeypatch, **config):
    monkeypatch.setenv("HC_MCAP_PREWARM_WRITER", "1")
    recorder = TopicRecorder(
        {"directory": str(tmp_path / "data"), "format": "mcap_mp4", **config}, tmp_path
    )
    recorder.task_managed = True
    return recorder


def test_prewarm_reuses_process_only_and_preserves_start_boundary(tmp_path, monkeypatch):
    recorder = _recorder(tmp_path, monkeypatch)
    logs = []
    recorder.prewarm_writer(lambda level, message: logs.append(message))
    try:
        for trial in ("first", "second"):
            worker, _, primed = recorder._standby
            assert primed.wait(10)
            assert recorder.status()["writer_pid"] is None
            assert not recorder.is_recording()
            assert not recorder.record({"topic": "/events", "payload": {"trial": "idle"}})
            assert not list(tmp_path.rglob(trial + ".mcap"))
            recorder.start(trial, {"trial": trial})
            assert recorder._process.pid == worker.pid
            recorder.prewarm_writer()
            assert recorder._standby is None
            assert recorder.record({"topic": "/events", "payload": {"trial": trial}})
            closed = recorder.stop(start_export=False)
            assert closed["messages"] == closed["accepted"] == 1
            assert not closed["dropped"] and not closed["error"]
            assert worker.is_alive() and recorder._standby[0] is worker
            assert closed["writer_pid"] is None and closed.owns_file()
            assert read_recording_metadata(recorder.path)["trial"] == trial
            with recorder.path.open("rb") as stream:
                events = list(make_reader(stream).iter_messages())
            assert [json.loads(read_string(msg.data)) for _, _, msg in events] == [{"trial": trial}]
        idle, _, _ = recorder._standby
    finally:
        recorder.shutdown()
    assert not idle.is_alive()
    assert recorder._standby is None
    assert len(logs) == 4
    assert all("MCAP start mode=warm " in msg and "writer_ms=" in msg for msg in logs[::2])
    for message in logs[1::2]:
        assert message.startswith("MCAP stop ")
        parts = dict(pair.split("=") for pair in message.split()[2:])
        phases = ["wait_ms", "handoff_ms", "writer_ms", "seal_ms", "exit_ms", "post_ms"]
        assert all(float(parts[key]) >= 0 for key in phases)
        assert sum(float(parts[key]) for key in phases) == pytest.approx(float(parts["total_ms"]), abs=.4)


def test_dead_standby_falls_back_to_ordinary_spawn(tmp_path, monkeypatch):
    recorder = _recorder(tmp_path, monkeypatch)
    recorder.prewarm_writer()
    try:
        worker, _, primed = recorder._standby
        assert primed.wait(10)
        worker.terminate()
        worker.join(5)
        assert not worker.is_alive()
        recorder.start("fallback")
        assert recorder._process.pid != worker.pid
        assert recorder.record({"topic": "/events", "payload": {"fallback": True}})
        closed = recorder.stop(start_export=False)
        assert closed["accepted"] == closed["messages"] == 1
        assert not closed["error"]
    finally:
        recorder.shutdown()


def test_failed_preparation_does_not_activate_standby(tmp_path, monkeypatch):
    recorder = _recorder(tmp_path, monkeypatch)
    recorder.prewarm_writer()
    try:
        worker, _, primed = recorder._standby
        assert primed.wait(10)

        def fail():
            raise ValueError("prepare failed")

        recorder.prepare_capture_window = fail
        with pytest.raises(ValueError, match="prepare failed"):
            recorder.start("cancelled")
        assert recorder._standby[0] is worker and worker.is_alive()
        assert not recorder.is_recording() and not list(tmp_path.rglob("*.mcap"))
    finally:
        recorder.shutdown()
    assert not worker.is_alive()


def test_prewarm_opt_in_for_ordinary_bundle_only(tmp_path, monkeypatch):
    for config in ({"format": "mcap"}, {"reuse_writer_process": True}, {}):
        if config:
            recorder = _recorder(tmp_path, monkeypatch, **config)
        else:
            monkeypatch.delenv("HC_MCAP_PREWARM_WRITER", raising=False)
            recorder = TopicRecorder({"format": "mcap_mp4", "directory": str(tmp_path)}, tmp_path)
        try:
            recorder.prewarm_writer()
            assert recorder._standby is None
        finally:
            recorder.shutdown()


def test_start_during_prewarm_uses_current_metadata_and_drains_bulk(tmp_path, monkeypatch):
    recorder = _recorder(tmp_path, monkeypatch)
    recorder.prewarm_writer()
    try:
        worker, _, _ = recorder._standby
        trial = "a" * 100_000
        recorder.start("immediate", {"trial": trial})
        assert recorder._process is worker
        assert recorder.record({
            "topic": "/observation/cameras/head/color/compressed",
            "msg_type": "sensor_msgs/msg/CompressedImage", "_raw": b"x" * 24_000,
        })
        closed = recorder.stop(start_export=False)
        assert not closed["error"] and closed["messages"] == closed["accepted"] == 1
        assert read_recording_metadata(recorder.path)["trial"] == trial
    finally:
        recorder.shutdown()


def test_frozen_capture_bypasses_standby_and_preserves_selection(tmp_path, monkeypatch):
    monkeypatch.setenv("HC_MCAP_PREWARM_WRITER", "1")
    kind = "std_msgs/msg/String"
    recorder = TopicRecorder(
        {"directory": str(tmp_path), "format": "mcap_mp4"}, tmp_path,
        topics=[dict(topic="/common", type=kind), dict(topic="/ordinary", type=kind, ordinary_public=True)],
    )
    recorder.task_managed = True
    recorder.prewarm_writer()
    try:
        worker, _, primed = recorder._standby
        assert primed.wait(10)
        for frozen in (True, False):
            recorder.start("frozen" if frozen else "ordinary", {"capture_snapshot": "{}"} if frozen else {})
            assert (recorder._process is worker) == (not frozen)
            event = dict(topic="/ordinary", msg_type=kind, _raw=write_string("test"))
            assert recorder.record(event) == (not frozen)
            assert recorder.record({**event, "topic": "/common"})
            closed = recorder.stop(start_export=False)
            assert not closed["error"] and closed["messages"] == (1 if frozen else 2)
            with recorder.path.open("rb") as stream:
                channels = make_reader(stream).get_summary().channels.values()
                assert {c.topic for c in channels} == ({"/common"} if frozen else {"/ordinary", "/common"})
    finally:
        recorder.shutdown()


def test_parent_exit_between_dequeue_and_open_does_not_write(monkeypatch):
    parent_exit = iter((False, True))
    monkeypatch.setattr(topic_recorder, "_lower_recording_priority", lambda: None)
    monkeypatch.setattr(topic_recorder, "_parent_exited", lambda *_: next(parent_exit))
    monkeypatch.setattr(topic_recorder, "_mcap_writer_process", lambda **kw: pytest.fail("opened capture"))
    commands = queue.Queue()
    commands.put({"path": "cancelled"})
    topic_recorder._standby_writer(commands, threading.Event(), {}, set())


def _fail_second_seal(*args):
    from middleware.core.recording import mcap_writer_worker as worker

    class FailSecond(worker.McapWriter):
        attempts = 0

        def finish(self):
            type(self).attempts += 1
            if type(self).attempts == 2:
                if os.environ.get("TEST_SEAL_FAILURE") == "io":
                    raise OSError("injected footer failure")
                # Even a zero exit status cannot stand in for this file's footer.
                raise SystemExit(0)
            super().finish()

    worker.McapWriter = FailSecond
    topic_recorder._standby_writer(*args)


@pytest.mark.parametrize("reason", ["io", "exit"])
def test_previous_seal_cannot_acknowledge_an_early_exit(tmp_path, monkeypatch, reason):
    monkeypatch.setenv("TEST_SEAL_FAILURE", reason)
    recorder = _recorder(tmp_path, monkeypatch)
    monkeypatch.setattr(topic_recorder, "_standby_writer", _fail_second_seal)
    recorder.prewarm_writer()
    try:
        for index in (1, 2):
            recorder.start(f"trial-{index}")
            assert recorder.record({"topic": "/events", "payload": {"trial": index}})
            result = recorder.stop(start_export=False)
            assert result["accepted"] == result["messages"] == 1
            assert bool(result["error"]) == (index == 2)
        if reason == "io":
            assert "injected footer failure" in result["error"]
        assert recorder._standby is None and not recorder.is_recording()
    finally:
        recorder.shutdown()


def test_open_failure_never_becomes_a_live_capture(tmp_path, monkeypatch):
    recorder = _recorder(tmp_path, monkeypatch)
    recorder.prewarm_writer()
    # Simulate a destination error after the parent's initial path checks.
    recorder.prepare_capture_window = lambda: recorder.path.mkdir()
    try:
        with pytest.raises(RuntimeError, match="IsADirectoryError"):
            recorder.start("fail")
        assert not recorder.is_recording()
        assert recorder._standby is None
    finally:
        recorder.shutdown()


def test_shutdown_while_warm_writer_is_active_still_seals_and_reaps(tmp_path, monkeypatch):
    recorder = _recorder(tmp_path, monkeypatch)
    recorder.prewarm_writer()
    worker = recorder._standby[0]
    try:
        recorder.start("shutdown")
        assert recorder.record({"topic": "/events", "payload": {"final": True}})
    finally:
        closed = recorder.shutdown()
    assert not closed["error"] and closed.owns_file() and not worker.is_alive()
    with recorder.path.open("rb") as stream:
        assert len(list(make_reader(stream, validate_crcs=True).iter_messages())) == 1


def _missing_ready(commands, primed, *_):
    primed.set()
    commands.get(timeout=10)
    if os.environ.get("TEST_STALL_READY") == "1":
        time.sleep(10)


@pytest.mark.parametrize("stall", [False, True])
def test_missing_ready_fails_closed_and_reaps_boundedly(tmp_path, monkeypatch, stall):
    monkeypatch.setattr(topic_recorder, "_standby_writer", _missing_ready)
    monkeypatch.setenv("TEST_STALL_READY", str(int(stall)))
    recorder = _recorder(tmp_path, monkeypatch, writer_ready_timeout_sec=.2 if stall else 8.)
    recorder.prewarm_writer()
    try:
        worker, _, primed = recorder._standby
        assert primed.wait(5)
        started = time.monotonic()
        with pytest.raises(TimeoutError if stall else RuntimeError):
            recorder.start("no-ready")
        assert time.monotonic() - started < 4
        assert not recorder.is_recording() and not worker.is_alive()
        assert recorder._standby is None and recorder._active_standby is None
    finally:
        recorder.shutdown()
