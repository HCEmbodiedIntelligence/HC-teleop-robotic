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


def _active_task(base, path):
    task = TaskRecorder.__new__(TaskRecorder)
    task.recorder, task.directory = base, base.directory
    task.lock, task._status_lock = threading.RLock(), threading.Lock()
    task.platform = SimpleNamespace(recording_selection=lambda: {"mode": "local"})
    task.active = "id"
    task.jobs = {"id": dict(recording_id="id", path=str(path), state="recording",
                            format=base.save_format)}
    task._sync_active_snapshot()
    task.submit = Mock()
    return task


@pytest.mark.parametrize("disk_full", [False, True])
def test_stop_retries_unfinished_drain_without_export(tmp_path, monkeypatch, disk_full):
    from middleware.core.recording.publication_capture import PublicationCapture

    base = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    base.task_managed = True
    capture = base.publication_capture = PublicationCapture(base, pre_roll_s=0)
    task = _active_task(base, base.start("inflight"))
    ticket = capture.reserve()
    end = capture.end_generation
    monkeypatch.setattr(capture, "end_generation", lambda: end(timeout=0))
    full = OSError(errno.ENOSPC, "no space")
    task.save = Mock(side_effect=[full, full, None] if disk_full else None)
    stop = Mock(wraps=base.stop)
    monkeypatch.setattr(base, "stop", stop)
    try:
        with pytest.raises(OSError) as exc:
            task.stop()
        if disk_full:
            assert exc.value.errno == errno.ENOSPC
            assert isinstance(exc.value.__cause__, TimeoutError)
        else:
            assert isinstance(exc.value, TimeoutError)
        assert not base.is_recording() and not base._finish_event.is_set()
        assert task.active == "id" and task.is_recording()
        assert task.status()["task_recording"]["stop_retry_pending"]
        with pytest.raises(TimeoutError):
            task.stop()
        assert task.status()["recording"] is True
        capture.complete(ticket)
        status = task.stop()
        assert status["error"] and not status["recording"]
        assert base._finish_event.is_set() and task.active is None
        assert task.jobs["id"]["state"] == "interrupted"
        assert not task.jobs["id"].get("stop_retry_pending")
        assert [c.kwargs["start_export"] for c in stop.call_args_list] == [not disk_full, False, False]
        task.submit.assert_not_called()
    finally:
        if not ticket.completed:
            capture.complete(ticket)
        base.shutdown()


def test_http_disk_error_still_allows_vr_stop_retry(tmp_path):
    import asyncio
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    from middleware.core.recording.recording_api import register_recording_routes
    from middleware.core.recording.recording_controller import RecordingController

    writer = Mock(directory=tmp_path, save_format="mcap_mp4", corrections=None)
    writer.request_capture_stop.return_value = {}
    writer.status.return_value = {"recording": False}
    writer.is_recording.return_value = False
    writer.stop.side_effect = [TimeoutError("drain"), {}]
    task = _active_task(writer, tmp_path / "retry.mcap")
    task.save = Mock(side_effect=[OSError(errno.ENOSPC, "full"), None, None])
    runtime = SimpleNamespace(recorder=task, ros=None, storage_uploads=Mock(), emit=Mock(), _log=Mock())

    async def request_stop():
        app = web.Application()
        register_recording_routes(app, None, runtime)
        async with TestClient(TestServer(app)) as client:
            response = await client.post("/api/recording/stop")
            assert response.status == 507
            assert (await response.json())["recording"] is True

    asyncio.run(request_stop())
    RecordingController(runtime).vr_stop()
    assert [c.kwargs["start_export"] for c in writer.stop.call_args_list] == [False, False]
    assert task.active is None and task.jobs["id"]["state"] == "interrupted"
    assert [c.args[0]["kind"] for c in runtime.emit.call_args_list] == ["recording_error"] * 2
    runtime.storage_uploads.enqueue_if_auto.assert_not_called()
    task.submit.assert_not_called()


@pytest.mark.parametrize("entry", ["http", "vr", "racing_stop", "during_status"])
def test_pending_stop_is_not_a_running_capture(tmp_path, entry):
    import asyncio
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    from middleware.core.recording.recording_api import register_recording_routes
    from middleware.core.recording.recording_controller import RecordingController

    path = str(tmp_path / "retry.mcap")
    writer = Mock(directory=tmp_path, save_format="mcap", corrections=None)
    writer.request_capture_stop.return_value = {}
    writer.status.return_value = {"recording": False, "path": path}
    writer.is_recording.return_value = False
    writer.stop.side_effect = TimeoutError("drain")
    task = _active_task(writer, path)
    task.jobs["id"].update(intent={"mode": "local"}, request_id="same", requested_filename="retry")
    task.save = Mock()
    runtime = SimpleNamespace(recorder=task, platform=task.platform, ros=None, recording_ros=None,
                              session_profile_metadata={}, emit=Mock(), _log=Mock())

    def timeout():
        with pytest.raises(TimeoutError):
            task.stop()

    async def replay():
        app = web.Application()
        register_recording_routes(app, None, runtime)
        body = {"force": True, "filename": "retry", "selection": {"mode": "local", "request_id": "same"}}
        async with TestClient(TestServer(app)) as client:
            response = await client.post("/api/recording/start", json=body)
            assert response.status in (400, 409)
            assert (await response.json())["ok"] is False

    if entry == "racing_stop":
        # A stop can also finish between the two HTTP to_thread calls.
        def start_then_stop(*args):
            timeout()
            return path

        task.start = start_then_stop
    elif entry == "during_status":
        # Same request ID returns the path before stop fails inside the
        # writer status read. Do not combine an old job with a new retry flag.
        def read_during_stop():
            writer.status.side_effect = None
            timeout()
            return writer.status.return_value

        writer.status.side_effect = read_during_stop
    else:
        timeout()
    if entry == "vr":
        RecordingController(runtime).vr_start()
        event = runtime.emit.call_args.args[0]
        assert event["kind"] == "recording_error" and event["payload"]["action"] == "stop_failed"
    else:
        asyncio.run(replay())
    assert all(c.args[0]["kind"] != "recording_started" for c in runtime.emit.call_args_list)
    assert task.is_recording() and not writer.is_recording()
    writer.start.assert_not_called()


def test_vr_start_rechecks_stop_failure_after_waiting_for_task_lock(tmp_path):
    from middleware.core.recording.recording_controller import RecordingController

    writer = Mock(directory=tmp_path, save_format="mcap", corrections=None)
    writer.request_capture_stop.return_value = {}
    writer.status.return_value = {"recording": False}
    writer.is_recording.return_value = False
    writer.stop.side_effect = TimeoutError("drain")
    task = _active_task(writer, tmp_path / "overlap.mcap")
    task.save = Mock()
    runtime = SimpleNamespace(recorder=task, platform=task.platform, emit=Mock(), _log=Mock(),
                              session_profile_metadata={}, ros=None)
    start = task.start

    def delayed_start(*args):
        # VR has already read the idle writer; the stop wins the lifecycle lock.
        with pytest.raises(TimeoutError):
            task.stop()
        return start(*args)

    task.start = delayed_start
    RecordingController(runtime).vr_start()
    writer.start.assert_not_called()
    runtime.emit.assert_called_once()
    payload = runtime.emit.call_args.args[0]["payload"]
    assert payload["recording"] is task.is_recording() is True
    assert payload["action"] == "stop_failed"


@pytest.mark.parametrize("outcome", ["timeout", "incomplete", "internal_type_error"])
def test_emergency_stop_never_announces_success_on_failure(tmp_path, outcome):
    import json
    from middleware.core.recording.recording_controller import RecordingController

    writer = Mock(directory=tmp_path, save_format="mcap", corrections=None)
    writer.request_capture_stop.return_value = {}
    writer.status.return_value = {"recording": False}
    writer.is_recording.return_value = True
    task = _active_task(writer, tmp_path / "low.mcap")
    task.save = Mock()

    def stop(*, start_export):
        assert start_export is False
        writer.is_recording.return_value = False
        if outcome == "timeout":
            raise TimeoutError("drain")
        if outcome == "internal_type_error":
            raise TypeError("internal stop failure")
        return {"error": "incomplete"}

    writer.stop.side_effect = stop
    runtime = SimpleNamespace(recorder=task, ros=Mock(), emit=Mock(), _log=Mock(), storage_uploads=Mock())
    snapshot = {"code": "DISK_SPACE_CRITICAL", "reason": "disk low"}
    task.stop = Mock(wraps=task.stop)
    RecordingController(runtime).emergency_stop_for_disk(snapshot)
    task.stop.assert_called_once()
    runtime.emit.assert_called_once()
    event = runtime.emit.call_args.args[0]
    payload = event["payload"]
    assert event["kind"] == "recording_error" and payload["action"] == "stop_failed"
    assert payload["recording"] is task.status()["recording"] is (outcome == "timeout")
    assert payload["storage"] == snapshot and payload["code"] == snapshot["code"]
    state = json.loads(runtime.ros.publish.call_args.args[2]["data"])
    assert state["recording"] == payload["recording"] and state["action"] == "stop_failed"
    runtime.storage_uploads.enqueue_if_auto.assert_not_called()
    task.submit.assert_not_called()


@pytest.mark.parametrize("failure", [False, True])
def test_bundle_queued_only_after_final_save(tmp_path, monkeypatch, failure):
    # Use a real MCAP writer and progress file, but never launch a video encoder.
    monkeypatch.setattr("middleware.core.recording.video_bundle.ensure_available", lambda: None)
    base = TopicRecorder({"directory": str(tmp_path), "format": "mcap_mp4"}, tmp_path)
    base.task_managed = True
    task = _active_task(base, base.start("sealed"))
    progress = progress_path(tmp_path / "bundles" / "sealed")
    at_save = []

    def save(job):
        at_save.append((job["state"], progress.exists()))
        if failure and job["state"] == "finalizing":
            raise OSError(errno.ENOSPC, "no space")

    task.save = save
    task.submit.side_effect = lambda job: read_progress(progress)["state"]
    try:
        if failure:
            with pytest.raises(OSError) as exc:
                task.stop()
            assert exc.value.errno == errno.ENOSPC
            assert task.jobs["id"]["state"] == "interrupted"
            assert base.status()["export_state"] != "exporting"
            assert not progress.exists()
            task.submit.assert_not_called()
        else:
            task.stop()
            task.submit.assert_called_once()
            assert read_progress(progress)["state"] == "exporting"
        assert at_save[:2] == [("stopping", False), ("finalizing", False)]
        assert base.path.is_file() and task.active is None
    finally:
        base.shutdown()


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


@pytest.fixture
def mcap_runtime(tmp_path):
    platform = SimpleNamespace(
        directory=tmp_path, state={}, identity_provider=lambda: {},
        recording_selection=lambda: {"mode": "local"},
        upload=SimpleNamespace(artifact_process=Mock(closed=False)),
    )
    writer = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    task = TaskRecorder(writer, platform)
    task.submit = Mock()  # Keep the real writer and task journal, not the background export.
    try:
        yield SimpleNamespace(recorder=task, platform=platform, ros=Mock(), recording_ros=None,
                              session_profile_metadata={}, emit=Mock(), _log=Mock())
    finally:
        task.close()


def test_http_replay_of_closed_task_during_next_start(mcap_runtime, tmp_path):
    import asyncio
    from concurrent.futures import ThreadPoolExecutor
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    from middleware.core.recording.recording_api import register_recording_routes

    runtime = mcap_runtime
    task = runtime.recorder
    a = str(tmp_path / "A.mcap")
    b = str(tmp_path / "B.mcap")
    body = {"force": True, "filename": "A", "selection": {"mode": "local", "request_id": "req-A"}}

    async def run():
        app = web.Application()
        register_recording_routes(app, None, runtime)
        async with TestClient(TestServer(app)) as client:
            async def start_a():
                response = await client.post("/api/recording/start", json=body)
                assert response.status == 200
                return await response.json()

            first = await start_a()
            assert first["ok"] and first["recording"] and first["path"] == a
            runtime.emit.assert_called_once()
            assert runtime.emit.call_args.args[0]["kind"] == "recording_started"
            repeated = await start_a()
            assert repeated["recording"] and repeated["path"] == a
            task.stop()
            runtime.emit.reset_mock()
            runtime.ros.publish.reset_mock()
            idle = await start_a()
            assert idle["replayed"] and idle["recording"] is False and idle["path"] == a

            with ThreadPoolExecutor(max_workers=1) as pool:
                selection = runtime.platform.recording_selection

                def start_b_during_selection():
                    runtime.platform.recording_selection = selection
                    request_b = {"mode": "local", "request_id": "req-B"}
                    pool.submit(task.start, "B", selection=request_b).result(timeout=20)
                    return selection()

                runtime.platform.recording_selection = start_b_during_selection
                replay = await start_a()

            live = task.status()
            assert live["recording"] and live["task_recording"]["request_id"] == "req-B"
            assert live["path"] == live["task_recording"]["path"] == b
            assert replay["ok"] and replay["recording"] is False
            assert replay["replayed"] and replay["path"] == a
            runtime.emit.assert_not_called()
            runtime.ros.publish.assert_not_called()

    asyncio.run(run())


def test_status_does_not_attach_previous_writer_path_to_new_task(mcap_runtime, tmp_path, monkeypatch):
    task = mcap_runtime.recorder
    task.start("A")
    task.stop()
    writer = task.recorder
    read = writer.status

    def switch_after_read():
        # Moving the selection read earlier cannot protect against this interleaving.
        previous = read()
        monkeypatch.setattr(writer, "status", read)
        task.start("B", selection={"mode": "local", "request_id": "req-B"})
        return previous

    monkeypatch.setattr(writer, "status", switch_after_read)
    snapshot = task.status()
    assert snapshot["recording"] and snapshot["task_recording"]["request_id"] == "req-B"
    assert snapshot["path"] == snapshot["task_recording"]["path"] == str(tmp_path / "B.mcap")
    assert snapshot["active_file"] == "B.mcap"


def test_same_path_different_task_cannot_publish_stale_start(tmp_path):
    from middleware.core.recording.recording_controller import RecordingController

    path = str(tmp_path / "reused.mcap")
    writer = Mock(directory=tmp_path, save_format="mcap", corrections=None)
    writer.status.return_value = {"recording": True, "path": path}
    writer.is_recording.return_value = True
    task = _active_task(writer, path)
    runtime = SimpleNamespace(recorder=task, ros=Mock(), emit=Mock())
    controller = RecordingController(runtime)
    original_status = task.status

    def rotate_before_confirmation():
        status = original_status()
        with task.lock:
            task.active = "next"
            task.jobs["next"] = dict(task.jobs["id"], recording_id="next")
            task._sync_active_snapshot()
        return status

    task.status = rotate_before_confirmation
    assert controller.confirm_started(task, "reused", path, "id") == "replayed"
    runtime.emit.assert_not_called()
    runtime.ros.publish.assert_not_called()


def test_status_retries_when_a_complete_capture_fits_inside_one_read(tmp_path):
    writer = Mock(directory=tmp_path, save_format="mcap", corrections=None)
    writer.is_recording.return_value = False
    task = _active_task(writer, tmp_path / "new.mcap")
    task.active = None
    task._sync_active_snapshot()

    def read_writer():
        writer.status.side_effect = None
        task.active = "id"
        task._sync_active_snapshot()
        task.active = None
        task._sync_active_snapshot()
        return {"path": "old.mcap", "recording": False}

    writer.status.side_effect = read_writer
    writer.status.return_value = {"path": "new.mcap", "recording": False}
    assert task.status()["path"] == "new.mcap"
    assert writer.status.call_count == 2


@pytest.mark.parametrize("interrupt_at", ["none", "start_return", "log"])
def test_vr_start_only_announces_a_running_capture(mcap_runtime, monkeypatch, interrupt_at):
    import json
    from middleware.core.recording.publication_capture import PublicationCapture
    from middleware.core.recording.recording_controller import RecordingController

    runtime = mcap_runtime
    task = runtime.recorder
    writer = task.recorder
    capture = writer.publication_capture = PublicationCapture(writer, pre_roll_s=0)
    end = capture.end_generation
    monkeypatch.setattr(capture, "end_generation", lambda: end(timeout=0))

    def stop_during_start(*args):
        runtime._log = Mock()
        ticket = capture.reserve()
        try:
            with pytest.raises(TimeoutError):
                task.stop()
        finally:
            capture.complete(ticket)

    if interrupt_at == "log":
        runtime._log = stop_during_start
    elif interrupt_at == "start_return":
        start = task.start

        def start_then_timeout(*args, **kwargs):
            path = start(*args, **kwargs)
            stop_during_start()
            return path

        monkeypatch.setattr(task, "start", start_then_timeout)

    RecordingController(runtime).vr_start()
    runtime.emit.assert_called_once()
    runtime.ros.publish.assert_called_once()
    event = runtime.emit.call_args.args[0]
    state = json.loads(runtime.ros.publish.call_args.args[2]["data"])
    status = task.status()
    assert state["recording"] is event["payload"]["recording"] is status["recording"] is True
    if interrupt_at == "none":
        assert writer.is_recording() and event["kind"] == "recording_started"
        assert event["payload"]["path"] == status["task_recording"]["path"] == status["path"]
    else:
        assert not writer.is_recording() and status["task_recording"]["stop_retry_pending"]
        assert event["kind"] == "recording_error"
        assert state["action"] == event["payload"]["action"] == "stop_failed"
