"""Regression tests for P0 multi-episode recording contention & writer fixes."""
from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from mcap.writer import CompressionType

from middleware.core.recording.background_process import BackgroundProcess
from middleware.core.recording.mcap_writer_worker import (
    _resolve_mcap_compression,
    _resolve_recording_nice,
)
from middleware.core.recording.topic_recorder import TopicRecorder
from tools.runtime.process_policy import ROLE_TO_SLICE, resolve_role_slice


def _burn_ticks(flag_path: str, ticks: int = 30, sleep_sec: float = 0.01) -> int:
    count = 0
    for i in range(ticks):
        time.sleep(sleep_sec)
        count += 1
        Path(flag_path).write_text(str(count), encoding="utf-8")
    return count


@pytest.mark.skipif(sys.platform != "linux", reason="POSIX SIGSTOP/SIGCONT")
def test_background_process_pause_resume_and_close(tmp_path):
    worker = BackgroundProcess("test-pause-resume")
    flag = tmp_path / "ticks.txt"
    result_box = []
    err_box = []

    def _run():
        try:
            result_box.append(worker.call(_burn_ticks, str(flag), 25, 0.01))
        except BaseException as exc:
            err_box.append(exc)

    try:
        t = threading.Thread(target=_run)
        t.start()
        deadline = time.monotonic() + 3.0
        while not flag.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert flag.exists()

        worker.pause()
        assert worker.status()["paused"] is True
        time.sleep(0.05)
        snap1 = flag.read_text(encoding="utf-8")
        time.sleep(0.15)
        snap2 = flag.read_text(encoding="utf-8")
        assert snap1 == snap2, f"Worker kept running while paused: {snap1} -> {snap2}"

        worker.resume()
        assert worker.status()["paused"] is False
        t.join(timeout=5.0)
        assert not t.is_alive()
        assert not err_box
        assert result_box == [25]
    finally:
        worker.close()


@pytest.mark.skipif(sys.platform != "linux", reason="POSIX SIGSTOP/SIGCONT")
def test_background_process_close_while_paused_does_not_hang(tmp_path):
    worker = BackgroundProcess("test-close-paused")
    flag = tmp_path / "ticks2.txt"
    t = threading.Thread(target=lambda: _safe_call(worker, _burn_ticks, str(flag), 200, 0.02))
    t.start()
    deadline = time.monotonic() + 3.0
    while not flag.exists() and time.monotonic() < deadline:
        time.sleep(0.01)
    worker.pause()
    t0 = time.monotonic()
    worker.close(timeout=2)
    elapsed = time.monotonic() - t0
    t.join(timeout=3.0)
    assert elapsed < 3.5
    assert not worker.status()["running"]


def _safe_call(worker, fn, *args):
    try:
        worker.call(fn, *args)
    except Exception:
        pass


def test_topic_recorder_pauses_and_resumes_artifact_process(tmp_path):
    events = []

    class FakeArtifactProcess:
        def pause(self):
            events.append("pause")

        def resume(self):
            events.append("resume")

    rec = TopicRecorder(
        {"directory": str(tmp_path), "format": "mcap", "enabled": True},
        config_dir=tmp_path,
    )
    rec.upload_service = SimpleNamespace(artifact_process=FakeArtifactProcess())
    try:
        path = rec.start("pause_test.mcap")
        assert Path(path).exists()
        assert events == ["pause"]
        rec.stop(start_export=False)
        assert events == ["pause", "resume"]
    finally:
        rec.shutdown()


def test_mcap_compression_and_priority_and_slice_defaults(monkeypatch):
    monkeypatch.delenv("HC_MCAP_COMPRESSION", raising=False)
    assert _resolve_mcap_compression() == CompressionType.NONE
    monkeypatch.setenv("HC_MCAP_COMPRESSION", "lz4")
    assert _resolve_mcap_compression() == CompressionType.LZ4
    monkeypatch.setenv("HC_MCAP_COMPRESSION", "zstd")
    assert _resolve_mcap_compression() == CompressionType.ZSTD

    monkeypatch.delenv("HC_RECORDING_NICE", raising=False)
    monkeypatch.setattr("tools.runtime.cpu_topology.find_topology_env_file", lambda _r=None: None)
    assert _resolve_recording_nice() == 0

    assert ROLE_TO_SLICE["recording_writer"] == "hc-media.slice"
    assert ROLE_TO_SLICE["recording_reader_shared"] == "hc-media.slice"
    assert resolve_role_slice("recording_writer") == "hc-media.slice"
    assert resolve_role_slice("recording_reader_shared") == "hc-media.slice"
