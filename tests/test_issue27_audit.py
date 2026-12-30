"""Regression coverage for incomplete writer drains and export setup failures."""
import time
from types import SimpleNamespace

import pytest

from middleware.core.recording.topic_recorder import TopicRecorder
from middleware.core.uploads.task_recording import TaskRecorder


@pytest.mark.parametrize("reuse", [False, True])
def test_admitted_message_lost_before_feeder_flush(tmp_path, reuse):
    recorder = TopicRecorder(dict(directory=str(tmp_path), reuse_writer_process=reuse), tmp_path)
    try:
        recorder.start("lost", {})
        # Model the state left when a producer exits before flushing its feeder.
        recorder._accepted.value += 1
        before = time.monotonic()
        status = recorder.stop()
        assert time.monotonic() - before < 15
        assert status["error"]
        from mcap.reader import make_reader
        with recorder.path.open("rb") as stream:
            assert make_reader(stream).get_summary() is not None
        assert status["export_state"] != "exporting"
    finally:
        recorder.shutdown()


def test_export_log_failure_does_not_escape_stop(tmp_path):
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path)
    recorder.path = tmp_path / "test.mcap"
    recorder.path.with_suffix(".lerobot-export.log").mkdir()
    try:
        recorder._start_lerobot_export()
        assert recorder._export_state == "error"
        assert recorder._export_log is None
    finally:
        recorder.shutdown()


def test_task_stop_exception_clears_active():
    import threading

    def fail(**kwargs):
        raise OSError("failed drain")

    task = SimpleNamespace(lock=threading.Lock(), active="x", jobs={"x": {}},
                           recorder=SimpleNamespace(stop=fail), save=lambda job: None,
                           _sync_active_snapshot=lambda: None)
    with pytest.raises(OSError, match="failed drain"):
        TaskRecorder.stop(task)
    assert task.active is None
    assert task.jobs["x"]["state"] == "interrupted"
