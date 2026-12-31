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


def _exiting_reader(recorder):
    reader = RosRecordingExecutor({"subscriptions": []}, recorder)
    proc = Mock(exitcode=0)
    proc.is_alive.return_value = True
    proc.join.side_effect = lambda timeout: setattr(proc.is_alive, "return_value", False)
    reader._process = reader._workers[0]["process"] = proc
    return reader


@pytest.mark.parametrize("sealed_messages", [0, 9])
def test_idle_control_crash_does_not_abort_reader_cleanup(tmp_path, sealed_messages):
    from middleware.core.control.control_proxies import RemotePublicationCapture

    rec = TopicRecorder({"directory": str(tmp_path)}, tmp_path)
    rec._accepted.value = rec._messages.value = sealed_messages
    client = SimpleNamespace(_failure="control process exited", snapshot=lambda: {})
    rec.publication_capture = RemotePublicationCapture(client, lambda: True)
    try:
        reader = _exiting_reader(rec)
        reader.stop()
        assert reader._process is None
        assert reader._workers[0]["process"] is None
        assert reader.status()["state"] == "stopped"
        assert rec.status()["error"] == client._failure
    finally:
        rec.publication_capture = None
        rec.shutdown()


@pytest.mark.parametrize("change", [
    {"control_process_failed": False},
    {"dropped": 1},
    {"failed": 1},
    {"inflight": 1},
    {"queued": 1},
    {"pending_ingress": 1},
    {"active": True},
])
def test_reader_drain_rejects_unconfirmed_or_incomplete_publication(change):
    capture = dict(error="capture failure", control_process_failed=True, dropped=0, failed=0,
                   active=False, queued=0, inflight=0, pending_ingress=0)
    capture.update(change)
    status = dict(error=capture["error"], source_error=None, recording=False, writer_pid=None,
                  queued_bytes=0, accepted=9, messages=9, publication_capture=capture)
    with pytest.raises(RuntimeError, match="source is incomplete"):
        _exiting_reader(SimpleNamespace(status=lambda: status)).stop()


@pytest.mark.parametrize("change", [
    {"source_error": "control process exited"},
    {"error": "disk full"},
    {"writer_pid": 123},
    {"recording": True},
    {"queued_bytes": 1},
    {"accepted": 10},
    {"publication_capture": {"active": True, "error": "control process exited"}},
])
def test_reader_drain_keeps_source_and_pending_data_failures(change):
    status = {
        "error": "control process exited", "source_error": None,
        "recording": False, "writer_pid": None, "queued_bytes": 0,
        "accepted": 9, "messages": 9,
        "publication_capture": {"active": False, "error": "control process exited",
                                "control_process_failed": True, "dropped": 0, "failed": 0,
                                "queued": 0, "inflight": 0, "pending_ingress": 0},
        **change,
    }
    reader = _exiting_reader(SimpleNamespace(status=lambda: status))
    with pytest.raises(RuntimeError, match="source is incomplete"):
        reader.stop()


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


def test_status_between_writer_start_and_task_publication(mcap_runtime, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor

    task = mcap_runtime.recorder
    writer = task.recorder
    old = task.start("A")
    task.stop()
    read, start = writer.status, writer.start
    idle_read, opened, resume_read, publish = (threading.Event() for _ in range(4))

    def read_idle():
        status = read()
        monkeypatch.setattr(writer, "status", read)
        idle_read.set()
        assert resume_read.wait(10)
        return status

    def open_writer(*args, **kwargs):
        path = start(*args, **kwargs)
        opened.set()
        assert publish.wait(10)
        return path

    monkeypatch.setattr(writer, "status", read_idle)
    monkeypatch.setattr(writer, "start", open_writer)
    with ThreadPoolExecutor(max_workers=2) as pool:
        try:
            reading = pool.submit(task.status)
            assert idle_read.wait(10)
            starting = pool.submit(task.start, "B")
            assert opened.wait(10) and writer.is_recording()
            resume_read.set()
            snapshot = reading.result(timeout=2)
            assert snapshot["path"] == old and not snapshot["recording"]
            assert snapshot["task_recording"] is None
        finally:
            resume_read.set()
            publish.set()
        assert starting.result(timeout=10) == task.status()["path"]


def test_continuous_task_changes_keep_stop_available(tmp_path):
    writer = Mock(directory=tmp_path, save_format="mcap", corrections=None)
    writer.is_recording.return_value = True
    task = _active_task(writer, tmp_path / "A.mcap")
    rotations = iter("BCD")

    def rotate():
        old = task.jobs[task.active]
        name = next(rotations)
        task.jobs[name] = dict(old, recording_id=name, path=str(tmp_path / (name + ".mcap")))
        task.active = name
        task._sync_active_snapshot()
        return {"recording": True, "path": old["path"], "messages": 42}

    writer.status.side_effect = rotate
    state = task.status()
    assert state["recording"] and state["task_recording"]["recording_id"] == "D"
    assert state["path"] == str(tmp_path / "D.mcap") and state["active_file"] == "D.mcap"
    assert "messages" not in state


def test_local_same_path_cannot_replay_old_start_or_stop(tmp_path):
    from middleware.core.recording.recording_controller import RecordingController, start_capture

    writer = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    runtime = SimpleNamespace(recorder=writer, ros=Mock(), emit=Mock(), storage_uploads=Mock())
    controller = RecordingController(runtime)
    try:
        path, original = start_capture(writer, "take", {})
        stopped = writer.stop()
        writer.delete_recording("take.mcap")
        new_path, current = start_capture(writer, "take.mcap", {})
        assert new_path == path
        assert controller.confirm_started(writer, "take.mcap", path, current) == "started"
        runtime.emit.reset_mock()
        runtime.ros.publish.reset_mock()
        assert controller.confirm_started(writer, "take", path, original) == "replayed"
        controller.notify_stopped(stopped)
        runtime.emit.assert_not_called()
        runtime.ros.publish.assert_not_called()
        runtime.storage_uploads.enqueue_if_auto.assert_not_called()
    finally:
        writer.shutdown()


@pytest.mark.parametrize("entry", ["http", "vr", "disk"])
def test_late_stop_does_not_override_next_recording(mcap_runtime, monkeypatch, entry):
    import asyncio
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    from middleware.core.recording.recording_api import register_recording_routes
    from middleware.core.recording.recording_controller import RecordingController, start_capture

    runtime = mcap_runtime
    task = runtime.recorder
    controller = runtime.recording_controller = RecordingController(runtime)
    old = task.start("A")
    real_stop = task.stop

    def stop_then_start(*args, **kwargs):
        stopped = real_stop(*args, **kwargs)
        monkeypatch.setattr(task, "stop", real_stop)
        path, identity = start_capture(task, "B", {})
        assert controller.confirm_started(task, "B", path, identity) == "started"
        return stopped

    async def http_stop():
        app = web.Application()
        register_recording_routes(app, None, runtime)
        async with TestClient(TestServer(app)) as client:
            response = await client.post("/api/recording/stop")
            data = await response.json()
            assert response.status == 200 and data["ok"] and data["status"]["path"] == old
            assert data["superseded"] is True

    monkeypatch.setattr(task, "stop", stop_then_start)
    if entry == "http":
        asyncio.run(http_stop())
    elif entry == "vr":
        controller.vr_stop()
    else:
        controller.emergency_stop_for_disk({"reason": "low disk"})
    assert task.status()["active_file"] == "B.mcap"
    assert [call.args[0]["kind"] for call in runtime.emit.call_args_list] == ["recording_started"]
    runtime.ros.publish.assert_called_once()


@pytest.mark.parametrize("replaced", [False, True])
def test_delayed_local_stop_only_queues_the_original_file(tmp_path, replaced):
    from middleware.core.recording.recording_controller import RecordingController

    writer = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    runtime = SimpleNamespace(recorder=writer, ros=Mock(), emit=Mock(), storage_uploads=Mock())
    controller = RecordingController(runtime)
    try:
        writer.start("A")
        first = writer.stop()
        if replaced:
            writer.delete_recording("A.mcap")
            writer.start("A")
            writer.stop()
        writer.start("B")
        second = writer.stop()
        assert controller.notify_stopped(first) is False
        runtime.emit.assert_not_called()
        runtime.ros.publish.assert_not_called()
        if replaced:
            runtime.storage_uploads.enqueue_if_auto.assert_not_called()
        else:
            runtime.storage_uploads.enqueue_if_auto.assert_called_once_with(
                ["A.mcap"], expected_files={"A.mcap": first.sealed_identity}
            )
        assert controller.notify_stopped(second) is True
        runtime.emit.assert_called_once()
        runtime.ros.publish.assert_called_once()
        assert runtime.storage_uploads.enqueue_if_auto.call_args.args == (["B.mcap"],)
    finally:
        writer.shutdown()


@pytest.mark.parametrize("replace_at", ["queue", "dispatch", "never"])
def test_auto_upload_checks_sealed_file_after_waiting(tmp_path, monkeypatch, replace_at):
    from pathlib import Path
    from middleware.core.recording.recording_controller import RecordingController
    from middleware.core.uploads.storage import GenericUploadManager

    writer = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    queue = GenericUploadManager(tmp_path / "storage", tmp_path)
    runtime = SimpleNamespace(recorder=writer, ros=None, emit=Mock(), storage_uploads=queue)
    controller = RecordingController(runtime)
    try:
        # Persist jobs without starting the dispatcher or contacting a target.
        queue.create_target({"name": "test", "provider": "webdav", "set_default": True,
                             "config": {"endpoint": "http://127.0.0.1:1"}})
        queue.update_settings({"enabled": True, "auto_upload": True})
        writer.start("A")
        stopped = writer.stop()
        path = Path(stopped["path"])

        def replace():
            replacement = path.with_suffix(".new")
            replacement.write_bytes(bytes(path.stat().st_size))
            replacement.replace(path)

        enqueue = queue.enqueue
        if replace_at == "queue":
            def delayed(*args, **kwargs):
                replace()
                return enqueue(*args, **kwargs)
            monkeypatch.setattr(queue, "enqueue", delayed)

        controller.notify_stopped(stopped)
        if replace_at == "queue":
            assert not queue.list_jobs()
            return
        job, = queue.list_jobs()
        queue.stop()
        queue = GenericUploadManager(tmp_path / "storage", tmp_path)
        if replace_at == "dispatch":
            replace()
        provider = Mock()
        monkeypatch.setattr(queue, "_build_provider", lambda _: provider)
        queue._run_job(job["id"], threading.Event(), threading.Event())
        result, = queue.list_jobs()
        if replace_at == "dispatch":
            provider.upload_file.assert_not_called()
            assert result["state"] == "failed" and result["error_code"] == "LOCAL_FILE_CHANGED"
        else:
            provider.upload_file.assert_called_once()
            assert result["state"] == "completed"
    finally:
        queue.stop()
        writer.shutdown()


@pytest.mark.parametrize("change", ["repeat", "before_queue", "after_queue", "lazy_read", "none"])
def test_local_auto_upload_binds_every_read_to_the_closed_capture(tmp_path, monkeypatch, change):
    from contextlib import nullcontext
    from pathlib import Path
    from middleware.core.recording.recording_controller import RecordingController
    from middleware.core.uploads.storage import GenericUploadManager

    writer = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    queue = GenericUploadManager(tmp_path / "storage", tmp_path)
    controller = RecordingController(SimpleNamespace(
        recorder=writer, ros=None, emit=Mock(), storage_uploads=queue,
    ))
    try:
        queue.create_target({"name": "test", "provider": "webdav", "set_default": True,
                             "config": {"endpoint": "http://127.0.0.1:1"}})
        queue.update_settings({"enabled": True, "auto_upload": True})
        path = Path(writer.start("take"))
        sidecar = path.with_suffix(".takeovers.json")
        sidecar.write_bytes(b'{"take":1}')
        closed = writer.stop()
        originals = {file.name: file.read_bytes() for file in (path, sidecar)}

        def replace(file):
            other = file.with_suffix(".new")
            other.write_bytes(b"X" * file.stat().st_size)
            other.replace(file)

        if change == "repeat":
            replace(path)
            controller.notify_stopped(writer.stop())
            assert not queue.list_jobs()
            return
        if change == "before_queue":
            replace(sidecar)
        controller.notify_stopped(closed)
        if change == "before_queue":
            assert not queue.list_jobs()
            return
        job, = queue.list_jobs()
        queue.stop()
        queue = GenericUploadManager(tmp_path / "storage", tmp_path)
        if change == "after_queue":
            replace(sidecar)
        received = {}
        provider = queue._build_provider(job["target_id"])

        def put(url, *, data, **kwargs):
            name = url.rsplit("/", 1)[-1]
            if change == "lazy_read":
                replace(tmp_path / name)
            received[name] = b"".join(data)
            # The provider may reopen the source for another pass.
            assert b"".join(data) == received[name]
            return SimpleNamespace(status_code=201, headers={})

        monkeypatch.setattr(provider, "ensure_dir", lambda *_: None)
        monkeypatch.setattr(provider, "_session", lambda: nullcontext(SimpleNamespace(put=put)))
        monkeypatch.setattr(queue, "_build_provider", lambda _: provider)
        queue._run_job(job["id"], threading.Event(), threading.Event())
        result, = queue.list_jobs()
        if change == "after_queue":
            assert not received
            assert result["state"] == "failed" and result["error_code"] == "LOCAL_FILE_CHANGED"
        else:
            assert received == originals
            assert result["state"] == "completed"
    finally:
        queue.stop()
        writer.shutdown()


def test_same_name_separate_captures_keep_both_remote_destinations(tmp_path, monkeypatch):
    from middleware.core.recording.recording_controller import RecordingController
    from middleware.core.uploads.storage import GenericUploadManager

    writer = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    queue = GenericUploadManager(tmp_path / "storage", tmp_path)
    controller = RecordingController(SimpleNamespace(
        recorder=writer, ros=None, emit=Mock(), storage_uploads=queue,
    ))
    try:
        queue.create_target({"name": "test", "provider": "webdav", "set_default": True,
                             "config": {"endpoint": "http://127.0.0.1:1"}})
        queue.update_settings({"enabled": True, "auto_upload": True})
        provider = Mock()
        monkeypatch.setattr(queue, "_build_provider", lambda _: provider)
        for i in range(2):
            if i:
                writer.delete_recording("same.mcap")
            writer.start("same")
            closed = writer.stop()
            controller.notify_stopped(closed)
            controller.notify_stopped(closed)
            job, = [job for job in queue.list_jobs() if job["state"] == "queued"]
            queue._run_job(job["id"], threading.Event(), threading.Event())
        assert provider.upload_file.call_count == 2
        remote = [call.args[1] for call in provider.upload_file.call_args_list]
        assert remote[0] != remote[1] and all(name.endswith("/same.mcap") for name in remote)
    finally:
        queue.stop()
        writer.shutdown()


@pytest.mark.parametrize("replace_at", ["before_ready", "after_ready", "never"])
def test_managed_mcap_handoff_keeps_the_writer_receipt(mcap_runtime, tmp_path, monkeypatch, replace_at):
    from pathlib import Path
    from middleware.core.uploads.storage import GenericUploadManager

    task = mcap_runtime.recorder
    queue = GenericUploadManager(tmp_path / "storage", tmp_path)
    try:
        queue.create_target({"name": "test", "provider": "webdav", "set_default": True,
                             "config": {"endpoint": "http://127.0.0.1:1"}})
        queue.update_settings({"enabled": True, "auto_upload": True})
        task.on_recording_ready = queue.enqueue_if_auto
        task.finish_artifact = Mock(return_value="ready")
        path = Path(task.start("managed"))
        identity = task.active
        task.stop()

        def replace():
            other = path.with_suffix(".new")
            other.write_bytes(b"X" * path.stat().st_size)
            other.replace(path)

        if replace_at == "before_ready":
            replace()
        task.finish(identity)
        assert task.jobs[identity]["state"] == "ready"
        if replace_at == "before_ready":
            assert not queue.list_jobs()
            return
        job, = queue.list_jobs()
        if replace_at == "after_ready":
            replace()
        provider = Mock()
        monkeypatch.setattr(queue, "_build_provider", lambda _: provider)
        queue._run_job(job["id"], threading.Event(), threading.Event())
        result, = queue.list_jobs()
        if replace_at == "after_ready":
            provider.upload_file.assert_not_called()
            assert result["error_code"] == "LOCAL_FILE_CHANGED"
        else:
            provider.upload_file.assert_called_once()
            assert result["state"] == "completed"
    finally:
        queue.stop()


@pytest.mark.parametrize("changed", [False, "size", "timestamp"])
def test_upgrade_queue_with_only_the_original_mcap_receipt(tmp_path, monkeypatch, changed):
    from middleware.core.recording.recording_datasets import file_identity
    from middleware.core.uploads.storage import GenericUploadManager

    source = tmp_path / "old.mcap"
    sidecar = source.with_suffix(".takeovers.json")
    source.write_bytes(b"original")
    sidecar.write_bytes(b"{}")
    queue = GenericUploadManager(tmp_path / "state", tmp_path)
    try:
        queue.create_target({"name": "test", "provider": "webdav", "set_default": True,
                             "config": {"endpoint": "http://127.0.0.1:1"}})
        queue.update_settings({"enabled": True, "auto_upload": True})
        job, = queue.enqueue([source.name])["jobs"]
        # The first release only persisted an identity for the MCAP itself.
        with queue._lock:
            old = queue._jobs[job["id"]]
            old["files"][0]["sealed_identity"] = file_identity(source.stat())
            if changed == "timestamp":
                # Use an earlier queue timestamp to avoid filesystem clock granularity.
                old["created_at"] = "2001-01-01T00:00:00+00:00"
            queue._save_job_locked(old)
        queue.stop()
        if changed:
            sidecar.write_bytes(b"[]" if changed == "timestamp" else b"replaced")
        queue = GenericUploadManager(tmp_path / "state", tmp_path)
        provider = Mock()
        monkeypatch.setattr(queue, "_build_provider", lambda _: provider)
        queue._run_job(job["id"], threading.Event(), threading.Event())
        result, = queue.list_jobs()
        if changed:
            provider.upload_file.assert_not_called()
            assert result["error_code"] == "LOCAL_FILE_CHANGED"
        else:
            assert result["state"] == "completed"
            assert provider.upload_file.call_count == 2
    finally:
        queue.stop()


@pytest.mark.parametrize("entry", ["vr", "replay", "precheck"])
def test_dead_writer_still_owns_task_until_interrupted_stop(mcap_runtime, entry):
    from humanoid_upload.common import UploadError
    from middleware.core.recording import recording_readiness
    from middleware.core.recording.recording_controller import RecordingController

    runtime = mcap_runtime
    task, writer = runtime.recorder, runtime.recorder.recorder
    selection = {"mode": "local", "request_id": "dead"}
    task.start("lost", selection=selection)
    identity = task.active
    writer._process.kill()
    writer._process.join(timeout=3)
    assert not writer._process.is_alive()
    if entry == "replay":
        with pytest.raises(UploadError) as exc:
            task.start("lost", selection=selection)
        assert exc.value.code == "RECORDING_INTERRUPTED"
    elif entry == "precheck":
        runtime.recording_ros = Mock()
        runtime.status = Mock(side_effect=AssertionError("dead writer must not reset readers"))
        with pytest.raises(RuntimeError, match="停录"):
            recording_readiness.prepare(runtime)
        runtime.recording_ros.prepare_recording.assert_not_called()
    else:
        controller = RecordingController(runtime)
        controller.vr_start()
        assert runtime.emit.call_args.args[0]["kind"] == "recording_error"
        assert task.status()["writer_needs_stop"] and task.is_recording()
        controller.vr_stop()
        assert task.active is None and not task.is_recording()
        assert task.jobs[identity]["state"] == "interrupted"
        assert runtime.emit.call_args.args[0]["kind"] == "recording_error"
        assert not task.status()["writer_needs_stop"] and task.status()["writer_faulted"]
        with pytest.raises(UploadError) as exc:
            task.start("next")
        assert exc.value.code == "RECORDING_INTERRUPTED" and "重启" in exc.value.action
        assert list(task.jobs) == [identity]
    task.submit.assert_not_called()


@pytest.mark.parametrize("managed", [True, False])
def test_faulted_writer_rejects_http_precheck_and_forced_start(mcap_runtime, monkeypatch, managed):
    import asyncio
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    from middleware.core.recording import recording_readiness
    from middleware.core.recording.recording_api import register_recording_routes

    runtime = mcap_runtime
    runtime.recording_ros = Mock()
    monkeypatch.setattr(recording_readiness, "enabled", lambda _: managed)
    runtime.recorder.recorder._quarantine_writer()

    async def check():
        app = web.Application()
        register_recording_routes(app, None, runtime)
        async with TestClient(TestServer(app)) as client:
            response = await client.get("/api/recording/precheck")
            result = await response.json()
            assert response.status == 503 and not result["ready"] and not result["can_force"]
            assert "重启" in result["reason"]
            response = await client.post("/api/recording/start", json={"force": True})
            result = await response.json()
            assert response.status == 409 and result["code"] == "RECORDING_INTERRUPTED"
            assert not result["ok"] and not result["can_force"]

    asyncio.run(check())
    runtime.recording_ros.prepare_recording.assert_not_called()
    assert not runtime.recorder.jobs
