"""Isolated fault injection for recording lifecycle and upload handoffs."""
import errno
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from middleware.core.recording.export_progress import ExportProgress, progress_path, read_progress
from middleware.core.recording.ros_recording_executor import RosRecordingExecutor
from middleware.core.recording.topic_recorder import TopicRecorder
from middleware.core.uploads.task_recording import TaskRecorder
from middleware.core.uploads.upload_service import UploadService


@pytest.mark.parametrize("failure", ["first", "last", "both"])
def test_stop_even_when_task_state_is_unwritable(failure):
    full = OSError(errno.ENOSPC, "no space")
    errors = {"first": [full, None], "last": [None, full], "both": [full, full]}
    rec = Mock()
    rec.request_capture_stop.return_value = {}
    rec.stop.return_value = {}
    task = SimpleNamespace(
        lock=threading.Lock(), active="id", jobs={"id": {}}, recorder=rec,
        _sync_active_snapshot=Mock(), save=Mock(side_effect=errors[failure]), submit=Mock(),
        _fail_pending_bundle_progress=Mock(),
    )
    with pytest.raises(OSError) as exc:
        TaskRecorder.stop(task)
    assert exc.value.errno == errno.ENOSPC
    rec.stop.assert_called_once_with(start_export=failure == "last")
    assert task.active is None
    assert task.jobs["id"]["state"] == "interrupted"
    task.submit.assert_not_called()


@pytest.mark.parametrize("terminal", ["completed", "error"])
def test_fast_export_child_keeps_its_terminal_state(tmp_path, monkeypatch, terminal):
    rec = TopicRecorder({"directory": str(tmp_path)}, tmp_path)
    rec.path = tmp_path / "fast.mcap"
    rec._active_metadata = {}
    path = progress_path(tmp_path / "lerobot" / "fast")

    def instant_exit(*args, **kwargs):
        assert read_progress(path)["pid"] is None
        ExportProgress(path).update("terminal", 100, state=terminal, force=True, pid=4321)
        return SimpleNamespace(pid=4321)

    monkeypatch.setattr("middleware.core.recording.topic_recorder.subprocess.Popen", instant_exit)
    monkeypatch.setattr(rec, "_register_export_subprocess", lambda proc: None)
    try:
        rec._start_lerobot_export()
        assert read_progress(path)["state"] == terminal
    finally:
        if rec._export_log:
            rec._export_log.close()
        rec._export_process = None
        rec.shutdown()


def test_upload_does_not_queue_behind_future_artifact_pause():
    artifact = Mock()
    artifact.status.return_value = {"paused": False}
    upload = SimpleNamespace(closed=False)
    service = SimpleNamespace(artifact_process=artifact, upload_process=upload)
    selected = UploadService._resolve_enqueue_process(service)
    artifact.status.return_value = {"paused": True}
    assert selected is upload


def test_one_shot_preflight_and_mode_change(tmp_path, monkeypatch):
    rec = TopicRecorder({"directory": str(tmp_path)}, tmp_path)
    ros = RosRecordingExecutor({"subscriptions": []}, rec)
    proc = SimpleNamespace(is_alive=lambda: True, exitcode=None)
    ros._process = proc
    worker = ros._workers[0]
    worker["process"] = proc
    calls = []

    def acknowledge():
        calls.append(True)
        worker["ready"].set()

    monkeypatch.setattr(worker["reset"], "set", acknowledge)
    monkeypatch.setattr(ros, "_refresh_status", lambda: None)
    try:
        ros.prepare_recording()
        rec.prepare_capture_window()
        assert len(calls) == 1
        rec.prepare_capture_window()
        assert len(calls) == 2
        ros.prepare_recording()
        rec._capture_window.reset(False)
        rec.prepare_capture_window()
        assert len(calls) == 4
        rec._capture_window.reset(True)
        ros.prepare_recording()
        worker["ready"].clear()
        rec.prepare_capture_window()
        assert len(calls) == 6
    finally:
        rec.shutdown()


@pytest.mark.parametrize("sealing,duration,aborted", [
    (True, 65, False), (True, 350, True), (False, 45, True),
])
def test_writer_drain_and_seal_have_separate_deadlines(tmp_path, monkeypatch, sealing, duration, aborted):
    from middleware.core.recording import topic_recorder as module

    rec = TopicRecorder({"directory": str(tmp_path)}, tmp_path)
    rec.path = tmp_path / "fake.mcap"
    clock = SimpleNamespace(now=0)
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(module, "read_capture_metadata", lambda path: {})
    monkeypatch.setattr(rec._artifacts, "close", Mock())
    process = Mock(pid=1234, exitcode=None)
    process.is_alive.side_effect = lambda: process.exitcode is None

    def join(timeout):
        clock.now += 5
        if clock.now >= duration and process.exitcode is None:
            process.exitcode = 0

    process.join.side_effect = join
    process.terminate.side_effect = lambda: setattr(process, "exitcode", -15)
    rec._process = process
    rec._sealing.value = sealing
    result = rec.stop()
    assert process.terminate.called is aborted
    assert bool(result["error"]) is aborted
    if aborted:
        assert ("seal" if sealing else "drain") in result["error"]
    rec.shutdown()


@pytest.mark.parametrize("disk_full", [False, True])
def test_http_stop_does_not_announce_incomplete_recording(disk_full):
    import asyncio
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    from middleware.core.recording.recording_api import register_recording_routes

    async def run():
        rec = Mock()
        rec.is_recording.return_value = False
        if disk_full:
            rec.stop.side_effect = OSError(errno.ENOSPC, "full")
        else:
            rec.stop.return_value = {"error": "incomplete", "path": "partial.mcap"}
        runtime = SimpleNamespace(recorder=rec, ros=None, storage_uploads=Mock(), emit=Mock())
        app = web.Application()
        register_recording_routes(app, None, runtime)
        async with TestClient(TestServer(app)) as client:
            response = await client.post("/api/recording/stop")
            assert response.status == (507 if disk_full else 500)
            assert (await response.json())["ok"] is False
        runtime.storage_uploads.enqueue_if_auto.assert_not_called()
        assert [call.args[0]["kind"] for call in runtime.emit.call_args_list] == ["recording_error"]

    asyncio.run(run())
