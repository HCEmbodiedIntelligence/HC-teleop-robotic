"""Bulk camera ingress tuning must preserve the recording and the small-event pipe."""
import multiprocessing as mp
import queue
import sys
import threading
from types import SimpleNamespace

import pytest
from mcap.reader import make_reader

from middleware.core.recording import mcap_writer_worker as worker


@pytest.mark.parametrize("capacity,denied", [(65536, False), (65536, True), (2**20, False), (2**21, False)])
def test_bulk_pipe_tuning_preserves_payloads_and_only_grows_small_pipes(
    tmp_path, monkeypatch, capacity, denied
):
    ctx = mp.get_context("spawn")
    small, bulk = ctx.Queue(4), ctx.Queue(4)
    calls = []

    def pipe_size(fd, op, *args):
        calls.append((fd, op, *args))
        if op == 1:
            return capacity
        if denied:
            raise PermissionError("pipe size limited by system policy")
        return args[0]

    monkeypatch.setitem(sys.modules, "fcntl", SimpleNamespace(
        F_GETPIPE_SZ=1, F_SETPIPE_SZ=2, fcntl=pipe_size,
    ))
    monkeypatch.setattr(worker, "_lower_recording_priority", lambda: None)
    monkeypatch.setattr(worker, "background_environment", lambda: {})
    accepting, ready, finish = threading.Event(), threading.Event(), threading.Event()
    lock, errors = threading.RLock(), queue.Queue()
    dropped, accepted, pending, written = (ctx.Value("Q", 0) for _ in range(4))
    resources = (small, accepting, dropped, lock, accepted, pending, 4 * 2**20, None, bulk)
    events = [
        dict(topic="/camera", msg_type="sensor_msgs/msg/CompressedImage",
             stamp_ns=1000 + i, _raw=bytes([i]) * 180000)
        for i in range(8)
    ]
    path = tmp_path / "bulk.mcap"
    fd = bulk._reader.fileno()
    try:
        accepting.set()
        assert worker.enqueue_records_batch(resources, events) == len(events)
        finish.set()
        worker._mcap_writer_process(str(path), small, written, errors, ready, {}, finish,
                                    accepted, pending, lock, bulk_queue=bulk)
        assert errors.empty() and ready.is_set()
        assert written.value == accepted.value == len(events)
        assert dropped.value == pending.value == 0
        with path.open("rb") as stream:
            reader = make_reader(stream, validate_crcs=True)
            assert reader.get_summary().statistics.chunk_count >= 1
            assert [(msg.log_time, msg.data) for _, _, msg in reader.iter_messages(log_time_order=False)] == [
                (ev["stamp_ns"], ev["_raw"]) for ev in events
            ]
        assert calls == [(fd, 1)] + ([(fd, 2, 2**20)] if capacity < 2**20 else [])
    finally:
        for q in (small, bulk):
            q.cancel_join_thread()
            q.close()
