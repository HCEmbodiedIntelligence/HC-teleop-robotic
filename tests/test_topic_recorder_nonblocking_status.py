"""Regression tests ensuring TopicRecorder.status() never blocks on start()/stop()."""

from __future__ import annotations

from pathlib import Path
import threading
import time

import pytest

from middleware.core.recording.topic_recorder import TopicRecorder


class _SlowReadyProcess:
    def __init__(self, target=None, args=(), name="", daemon=True):
        self.pid = 99999
        self.exitcode = None
        self._alive = True
        self._args = args
        self._ready_event = args[4]

    def start(self) -> None:
        def _signal_later() -> None:
            time.sleep(0.4)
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
