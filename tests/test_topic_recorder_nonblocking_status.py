"""Regression tests ensuring TopicRecorder.status() never blocks on start()/stop()."""

from __future__ import annotations

import inspect
from pathlib import Path
import threading
import time

import pytest

from middleware.core.recording.topic_recorder import TopicRecorder


class _SlowReadyProcess:
    def __init__(self, target=None, args=(), name="", daemon=True, kwargs=None):
        self.pid = 99999
        self.exitcode = None
        self._alive = True
        self._args = args
        bound = inspect.signature(target).bind(*args, **(kwargs or {}))
        self._ready_event = bound.arguments["ready_event"]
        self._progress = bound.arguments["writer_progress"]
        self._generation = bound.arguments["writer_generation"]

    def start(self) -> None:
        def _signal_later() -> None:
            time.sleep(0.4)
            self._progress[0] = self._generation
            self._ready_event.set()

        threading.Thread(target=_signal_later, daemon=True).start()

    def is_alive(self) -> bool:
        return self._alive

    def terminate(self) -> None:
        self._alive = False
        self.exitcode = -15

    def join(self, timeout=None) -> None:
        self._alive = False
        if self.exitcode is None:
            self._progress[1] = self._generation
            self.exitcode = 0


def test_status_returns_immediately_while_start_waits_for_writer(tmp_path: Path, monkeypatch) -> None:
    cfg = {
        "directory": str(tmp_path / "recs"),
        "format": "mcap",
        "enabled": True,
    }
    rec = TopicRecorder(cfg, tmp_path)
    monkeypatch.setattr(rec._mp, "Process", _SlowReadyProcess)
    monkeypatch.setattr(rec._artifacts, "begin", lambda *a, **kw: None)
    monkeypatch.setattr(rec._artifacts, "mark_started", lambda *a, **kw: None)
    monkeypatch.setattr(rec._artifacts, "close", lambda *a, **kw: None)

    started = threading.Event()
    errors: list[BaseException] = []

    def _run_start() -> None:
        started.set()
        try:
            rec.start("test_nonblock.mcap", {})
        except BaseException as exc:  # pragma: no cover
            errors.append(exc)

    worker = threading.Thread(target=_run_start, daemon=True)
    worker.start()
    assert started.wait(timeout=1.0)
    time.sleep(0.08)

    t0 = time.monotonic()
    snap = rec.status()
    elapsed = time.monotonic() - t0
    assert elapsed < 0.1, f"status() blocked for {elapsed:.3f}s during start()"
    assert snap["recording"] is False

    worker.join(timeout=2.0)
    assert not worker.is_alive()
    assert not errors, f"start() raised: {errors}"
    assert rec.status()["recording"] is True
    rec.stop()


def test_start_failure_in_begin_generation_cleans_up_without_deadlock(tmp_path: Path, monkeypatch) -> None:
    cfg = {
        "directory": str(tmp_path / "recs"),
        "format": "mcap",
        "enabled": True,
    }
    rec = TopicRecorder(cfg, tmp_path)
    monkeypatch.setattr(rec._mp, "Process", _SlowReadyProcess)
    monkeypatch.setattr(rec._artifacts, "begin", lambda *a, **kw: None)
    monkeypatch.setattr(rec._artifacts, "mark_started", lambda *a, **kw: None)
    monkeypatch.setattr(rec._artifacts, "close", lambda *a, **kw: None)

    stop_called = threading.Event()

    class _FailingCapture:
        def begin_generation(self, **_kwargs):
            raise RuntimeError("boom begin_generation")

        def close_admission(self):
            return 0, 0

        def end_generation(self):
            stop_called.set()

        def status(self):
            return {"error": None, "dropped": 0}

    rec.publication_capture = _FailingCapture()
    with pytest.raises(RuntimeError, match="boom begin_generation"):
        rec.start("test_fail_cleanup.mcap", {})
    assert stop_called.is_set()
    assert rec._process is None
    assert rec.status()["recording"] is False


def _make_task_recorder(tmp_path: Path, monkeypatch):
    from middleware.core.uploads.platform_connection import PlatformConnection
    from middleware.core.uploads.task_recording import TaskRecorder

    rec_dir = tmp_path / "recs"
    cfg = {
        "ros": {"recording": {"format": "mcap", "directory": str(rec_dir)}},
        "uploads": {"queue_directory": str(tmp_path / "queue"), "enabled": False},
    }
    base_rec = TopicRecorder(cfg["ros"]["recording"], tmp_path)
    monkeypatch.setattr(base_rec._mp, "Process", _SlowReadyProcess)
    monkeypatch.setattr(base_rec._artifacts, "begin", lambda *a, **kw: None)
    monkeypatch.setattr(base_rec._artifacts, "mark_started", lambda *a, **kw: None)
    monkeypatch.setattr(base_rec._artifacts, "close", lambda *a, **kw: None)

    platform = PlatformConnection(
        cfg,
        tmp_path,
        rec_dir,
        identity_provider=lambda: {
            "local_robot_id": "test",
            "profile_id": "test-profile",
            "config_fingerprint": "0" * 64,
            "serial_no": None,
            "model_version_id": None,
        },
    )
    monkeypatch.setattr(platform.upload, "start", lambda: None)
    task_rec = TaskRecorder(base_rec, platform)
    return base_rec, platform, task_rec


def test_task_recorder_status_returns_immediately_during_slow_start_and_stop(
    tmp_path: Path, monkeypatch
) -> None:
    base_rec, _platform, task_rec = _make_task_recorder(tmp_path, monkeypatch)
    monkeypatch.setattr(task_rec, "submit", lambda _job: None)

    start_entered = threading.Event()
    start_errors: list[BaseException] = []

    def _run_start() -> None:
        start_entered.set()
        try:
            task_rec.start("task_nonblock.mcap", {}, selection={"mode": "local"})
        except BaseException as exc:  # pragma: no cover
            start_errors.append(exc)

    try:
        start_thread = threading.Thread(target=_run_start, daemon=True)
        start_thread.start()
        assert start_entered.wait(timeout=1.0)
        time.sleep(0.08)

        t0 = time.monotonic()
        snap_starting = task_rec.status()
        elapsed_start = time.monotonic() - t0
        assert elapsed_start < 0.05, f"status() blocked for {elapsed_start:.3f}s during start()"
        assert snap_starting["recording"] is False
        assert snap_starting["task_recording"] is None

        start_thread.join(timeout=2.0)
        assert not start_thread.is_alive()
        assert not start_errors, f"start() raised: {start_errors}"

        snap_recording = task_rec.status()
        assert snap_recording["recording"] is True
        assert snap_recording["task_recording"] is not None
        assert snap_recording["task_recording"]["state"] == "recording"

        # Block inside base_rec.stop() to verify TaskRecorder.status() returns 'stopping' immediately.
        stop_entered = threading.Event()
        allow_stop_finish = threading.Event()
        real_stop = base_rec.stop

        def _slow_stop(*, start_export=True):
            stop_entered.set()
            allow_stop_finish.wait(timeout=2.0)
            return real_stop(start_export=start_export)

        monkeypatch.setattr(base_rec, "stop", _slow_stop)
        stop_errors: list[BaseException] = []

        def _run_stop() -> None:
            try:
                task_rec.stop()
            except BaseException as exc:  # pragma: no cover
                stop_errors.append(exc)

        stop_thread = threading.Thread(target=_run_stop, daemon=True)
        stop_thread.start()
        assert stop_entered.wait(timeout=1.0)

        t1 = time.monotonic()
        snap_stopping = task_rec.status()
        elapsed_stop = time.monotonic() - t1
        assert elapsed_stop < 0.05, f"status() blocked for {elapsed_stop:.3f}s during stop()"
        assert snap_stopping["task_recording"] is not None
        assert snap_stopping["task_recording"]["state"] == "stopping"

        allow_stop_finish.set()
        stop_thread.join(timeout=2.0)
        assert not stop_thread.is_alive()
        assert not stop_errors, f"stop() raised: {stop_errors}"

        snap_stopped = task_rec.status()
        assert snap_stopped["recording"] is False
        assert snap_stopped["task_recording"] is None
    finally:
        task_rec.close()


def test_task_recorder_status_does_not_block_on_platform_lock(
    tmp_path: Path, monkeypatch
) -> None:
    _base_rec, platform, task_rec = _make_task_recorder(tmp_path, monkeypatch)
    held = threading.Event()
    release = threading.Event()

    def _hold_platform_lock() -> None:
        with platform._lock:
            held.set()
            release.wait(timeout=2.0)

    holder = threading.Thread(target=_hold_platform_lock, daemon=True)
    holder.start()
    try:
        assert held.wait(timeout=1.0)
        t0 = time.monotonic()
        snap = task_rec.status()
        elapsed = time.monotonic() - t0
        assert elapsed < 0.05, f"status() blocked for {elapsed:.3f}s on platform._lock"
        assert snap["recording_selection"] == {"mode": "local"}
    finally:
        release.set()
        holder.join(timeout=2.0)
        task_rec.close()


def test_task_recorder_local_start_skips_duplicate_prepare_recording(
    tmp_path: Path, monkeypatch
) -> None:
    base_rec, _platform, task_rec = _make_task_recorder(tmp_path, monkeypatch)
    monkeypatch.setattr(task_rec, "submit", lambda _job: None)
    calls: list[float] = []

    def _prep() -> None:
        calls.append(time.monotonic())

    try:
        # Shared callable on both TaskRecorder and base writer -> invoked once.
        task_rec.prepare_recording = _prep
        base_rec.prepare_capture_window = _prep
        task_rec.start("prep_once_shared.mcap", {}, selection={"mode": "local"})
        assert len(calls) == 1
        task_rec.stop()

        # When base writer has no prepare_capture_window -> still invoked once.
        calls.clear()
        base_rec.prepare_capture_window = None
        task_rec.start("prep_once_fallback.mcap", {}, selection={"mode": "local"})
        assert len(calls) == 1
        task_rec.stop()
    finally:
        task_rec.close()
