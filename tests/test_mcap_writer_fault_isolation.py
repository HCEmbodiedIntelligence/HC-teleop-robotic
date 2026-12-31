"""A failed MCAP generation must never lend its queues to another capture."""
import multiprocessing as mp
from pathlib import Path
import time

from mcap.reader import make_reader
import pytest

from middleware.core.recording import mcap_writer_worker as worker
from middleware.core.recording import topic_recorder as tr
from middleware.core.recording.recording_cdr import read_string, write_string


def _recorder(root, mode, **overrides):
    cfg = dict(directory=str(root / "captures"), artifact_state_dir=str(root / "artifacts"),
               upload_job_state_dir=str(root / "jobs"),
               reuse_writer_process=mode == "correction",
               format="mcap_mp4" if mode in ("warm", "frozen") else "mcap")
    r = tr.TopicRecorder({**cfg, **overrides}, root)
    r.task_managed = True
    if mode in ("warm", "frozen"):
        r.prewarm_writer()
        assert r._standby[2].wait(8)
    return r


@pytest.fixture(autouse=True)
def _isolated(tmp_path, monkeypatch):
    monkeypatch.setenv("HC_MCAP_PREWARM_WRITER", "1")
    monkeypatch.setenv("HC_SYSTEMD_SLICE_ENTER", "0")
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(tmp_path))


def _metadata(mode):
    return {"capture_snapshot": "{}"} if mode == "frozen" else {}


def _sample(marker, n=1):
    return dict(topic="/probe", msg_type="std_msgs/msg/String", _raw=write_string(marker * n))


def _verify_single(r, name, mode):
    r.start(name, _metadata(mode))
    assert r.record(_sample(name))
    result = r.stop(start_export=False)
    assert not result["error"] and result["messages"] == result["accepted"] == 1
    assert result["queued_bytes"] == 0 and not result["dropped"]
    with r.path.open("rb") as stream:
        assert [read_string(msg.data) for _, _, msg in
                make_reader(stream, validate_crcs=True).iter_messages()] == [name]


def _close(r):
    try:
        r.close_writer()
    finally:
        r.shutdown()


@pytest.mark.parametrize("mode", ["cold", "warm", "frozen", "correction"])
def test_writer_exit_with_unflushed_feeder_requires_fresh_ipc(tmp_path, mode):
    r = _recorder(tmp_path, mode)
    data_queue = r._queue if mode == "correction" else r._bulk_queue
    try:
        r.start("lost", _metadata(mode))
        # An admitted message can be in a producer's feeder and invisible to
        # get_nowait(). Hold only the pipe write lock, never the ingress lock.
        with data_queue._wlock:
            assert r.record(_sample("A", 33000))
            r._process.kill()
            r._process.join(2)
            result = r.stop(start_export=False)
            assert result["error"] and result["accepted"] == 1 and result["messages"] == 0
            with pytest.raises(RuntimeError, match="restart"):
                r.start("contaminated", _metadata(mode))
        r.prewarm_writer()
        assert r._standby is None and not r.is_recording()
        assert not r.record(_sample("B"))
        # Even a stale producer with an admission signal cannot reopen this IPC.
        resources = r.ipc_resources()
        resources[1].set()
        try:
            assert not worker.enqueue_record(resources, _sample("B"))
            assert not worker.enqueue_records_batch(resources, [_sample("C"), _sample("D")])
        finally:
            resources[1].clear()
    finally:
        _close(r)
    fresh = _recorder(tmp_path, mode)
    try:
        assert fresh._queue is not r._queue and fresh._bulk_queue is not r._bulk_queue
        _verify_single(fresh, "fresh", mode)
        _verify_single(fresh, "again", mode)
    finally:
        _close(fresh)


@pytest.mark.parametrize("mode", ["cold", "frozen", "warm", "correction"])
def test_writer_must_acknowledge_open_before_admission(tmp_path, mode):
    r = _recorder(tmp_path, mode)
    r.prepare_capture_window = lambda: r.path.mkdir()
    try:
        with pytest.raises(RuntimeError, match="IsADirectoryError"):
            r.start("collision", _metadata(mode))
        assert not r.is_recording() and not r.record(_sample("denied"))
    finally:
        _close(r)


def _exit_without_footer(**kwargs):
    class BrokenWriter(worker.McapWriter):
        def finish(self):
            raise SystemExit(0)

    worker.McapWriter = BrokenWriter
    worker._mcap_writer_process(**kwargs)


def test_clean_process_exit_is_not_a_footer_ack(tmp_path, monkeypatch):
    monkeypatch.setattr(tr, "_mcap_writer_process", _exit_without_footer)
    r = _recorder(tmp_path, "cold")
    try:
        r.start("unsealed")
        assert r.record(_sample("A"))
        result = r.stop(start_export=False)
        assert result["error"] and result["accepted"] == result["messages"] == 1
        with pytest.raises(RuntimeError, match="restart"):
            r.start("next")
    finally:
        _close(r)


@pytest.mark.parametrize("counter", ["_messages", "_queued_bytes"])
def test_counters_must_balance_before_reusing_warm_writer(tmp_path, counter):
    r = _recorder(tmp_path, "warm")
    try:
        r.start("mismatch")
        getattr(r, counter).value = 1
        result = r.stop(start_export=False)
        assert result["error"] and not result.owns_file()
        with pytest.raises(RuntimeError, match="restart"):
            r.start("next")
        assert r._standby is None
    finally:
        _close(r)


def _no_open_ack(**kwargs):
    time.sleep(30)


def test_start_timeout_quarantines_writer_ipc(tmp_path, monkeypatch):
    monkeypatch.setattr(tr, "_mcap_writer_process", _no_open_ack)
    r = _recorder(tmp_path, "cold", writer_ready_timeout_sec=0.2)
    try:
        with pytest.raises(TimeoutError):
            r.start("timeout")
        with pytest.raises(RuntimeError, match="restart"):
            r.start("next")
    finally:
        _close(r)


def _faulted_process(root, done):
    r = _recorder(Path(root), "warm")
    r.start("blocked")
    with r._bulk_queue._wlock:
        assert r.record(_sample("A", 2 * 1024**2))
        r._process.kill()
        r._process.join(2)
    assert r.stop(start_export=False)["error"]
    r.shutdown()
    done.set()


def test_interpreter_exit_cannot_join_orphaned_feeder_forever(tmp_path):
    ctx = mp.get_context("spawn")
    done = ctx.Event()
    probe = ctx.Process(target=_faulted_process, args=(tmp_path, done))
    probe.start()
    try:
        assert done.wait(12)
        probe.join(3)
        assert not probe.is_alive() and probe.exitcode == 0
    finally:
        if probe.is_alive():
            probe.kill()
            probe.join(2)


def _blocked_reader(resources, admitted, release):
    assert worker.enqueue_record(resources, _sample("A", 2 * 1024**2))
    admitted.set()
    assert release.wait(10)
    worker._cancel_failed_feeders(resources)


def test_failed_writer_releases_another_process_feeder(tmp_path):
    r = _recorder(tmp_path, "warm")
    ctx = mp.get_context("spawn")
    admitted, release = ctx.Event(), ctx.Event()
    resources = r.ipc_resources()
    reader = ctx.Process(target=_blocked_reader, args=(resources, admitted, release))
    try:
        r.start("blocked_reader")
        with r._bulk_queue._wlock:
            reader.start()
            assert admitted.wait(8)
            r._process.kill()
            r._process.join(2)
        assert r.stop(start_export=False)["writer_faulted"]
        release.set()
        reader.join(3)
        assert not reader.is_alive() and reader.exitcode == 0
    finally:
        release.set()
        if reader.is_alive():
            reader.kill()
            reader.join(2)
        r.shutdown()


def test_healthy_feeders_keep_their_flush_guarantee(tmp_path, monkeypatch):
    r = _recorder(tmp_path, "cold")
    try:
        for channel in (r._queue, r._bulk_queue):
            monkeypatch.setattr(channel, "cancel_join_thread", lambda: pytest.fail("healthy pipe abandoned"))
        worker._cancel_failed_feeders(r.ipc_resources())
    finally:
        r.shutdown()


def test_dead_active_writer_is_visible_before_stop(tmp_path):
    r = _recorder(tmp_path, "cold")
    try:
        r.start("lost")
        r._process.kill()
        r._process.join(2)
        status = r.status()
        assert not status["recording"] and status["writer_faulted"] and status["writer_needs_stop"]
        assert status["error"] and r.writer_needs_stop()
        assert r.stop(start_export=False)["error"]
        assert not r.status()["writer_needs_stop"] and r.status()["writer_faulted"]
    finally:
        _close(r)


def test_writer_cannot_own_producer_locks_during_progress(tmp_path):
    r = _recorder(tmp_path, "cold")
    try:
        r.start("progress")
        # If SIGKILL could strand a producer lock here, stop() would hang before
        # it could quarantine anything. Only producers may take these locks.
        with r._ingress_lock, r._messages.get_lock(), r._accepted.get_lock():
            assert r.record(_sample("A"))
            deadline = time.monotonic() + 2
            while not r._messages.value and time.monotonic() < deadline:
                time.sleep(.01)
            assert r._messages.value == 1
        closed = r.stop(start_export=False)
        assert not closed["error"] and closed["queued_bytes"] == 0
    finally:
        _close(r)


def test_writer_does_not_lock_capture_window_during_seal(tmp_path):
    r = _recorder(tmp_path, "cold")
    try:
        r.start("seal")
        assert r.record(_sample("A"))
        # Hold the producer-side snapshot lock until the child either exits or
        # times out. A writer that can own this lock can strand it on SIGKILL.
        with r._capture_window._values.get_lock():
            r.request_capture_stop()
            with r._ingress_lock:
                r._capture_window.close_raw()
                r._accepting_event.clear()
                r._finish_event.set()
            r._process.join(2)
            assert r._process.exitcode == 0
        assert not r.stop(start_export=False)["error"]
    finally:
        _close(r)
