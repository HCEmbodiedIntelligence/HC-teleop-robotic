"""Tests for batched recording ingress, C-handle drain, and adaptive stop drain."""
from __future__ import annotations

import multiprocessing as mp
import queue
import struct
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

from mcap.reader import make_reader

from middleware.core.recording import ros_recording_executor as executor_mod
from middleware.core.recording.capture_window import CaptureWindow
from middleware.core.recording.topic_recorder import (
    TopicRecorder,
    enqueue_records_batch,
)


def _cdr_header_event(topic: str, stamp_ns: int, *, msg_type: str = "geometry_msgs/msg/PoseStamped", payload: bytes = b"pose"):
    sec, nano = divmod(int(stamp_ns), 1_000_000_000)
    return {
        "kind": "ros_message",
        "topic": topic,
        "msg_type": msg_type,
        "stamp_ns": int(stamp_ns),
        "_raw": b"\x00\x01\x00\x00" + struct.pack("<iI", sec, nano) + payload,
    }


def test_enqueue_records_batch_unlocks_before_put_rolls_back_and_skips_post_stop():
    lock = threading.RLock()
    accepting = threading.Event()
    accepting.set()
    dropped = mp.Value("Q", 0)
    accepted = mp.Value("Q", 0)
    queued_bytes = mp.Value("Q", 0)
    stats = mp.Array("Q", 5, lock=False)
    lock_states: list[bool] = []

    class ProbeQueue:
        def __init__(self, *, full: bool = False):
            self.full = full
            self.items = []

        def put_nowait(self, item):
            acquired = lock.acquire(blocking=False)
            if acquired:
                lock.release()
            lock_states.append(acquired)
            if self.full:
                raise queue.Full
            self.items.append(item)

    window = CaptureWindow(mp.get_context("spawn"))
    window.reset(True)
    window.open(10_000_000_000)
    window.request_stop(10_050_000_000)

    small_q = ProbeQueue()
    bulk_q = ProbeQueue()
    resources = (small_q, accepting, dropped, lock, accepted, queued_bytes, 1024 * 1024, stats, bulk_q)
    events = [
        _cdr_header_event("/observation/left_arm/pose", 10_010_000_000),
        _cdr_header_event("/observation/left_arm/pose", 10_020_000_000),
        _cdr_header_event("/observation/left_arm/pose", 10_060_000_000),  # post-stop: skipped, not dropped
        _cdr_header_event("/observation/cameras/head/color/compressed", 10_015_000_000, msg_type="sensor_msgs/msg/CompressedImage", payload=b"x" * 20000),
        _cdr_header_event("/observation/cameras/head/color/compressed", 10_045_000_000, msg_type="sensor_msgs/msg/CompressedImage", payload=b"y" * 20000),
    ]
    count = enqueue_records_batch(resources, events, capture_window=window)
    assert count == 4
    assert lock_states == [True, True]
    assert accepted.value == 4
    assert dropped.value == 0
    assert stats[1] == 0
    assert len(small_q.items) == 1 and len(small_q.items[0]["_batch"]) == 2
    assert len(bulk_q.items) == 1 and len(bulk_q.items[0]["_batch"]) == 2

    before_bytes = queued_bytes.value
    full_small = ProbeQueue(full=True)
    full_bulk = ProbeQueue(full=True)
    full_resources = (full_small, accepting, dropped, lock, accepted, queued_bytes, 1024 * 1024, stats, full_bulk)
    assert enqueue_records_batch(full_resources, events[:2], capture_window=window) == 0
    assert accepted.value == 4
    assert queued_bytes.value == before_bytes
    assert dropped.value == 2
    assert stats[0] == 2


def test_enqueue_records_batch_end_to_end_mcap_writer_unpacks_batches(tmp_path):
    recorder = TopicRecorder({"directory": str(tmp_path), "queue_capacity": 32}, tmp_path)
    recorder.start("batched.mcap")
    try:
        base_ns = time.time_ns()
        small_events = [
            _cdr_header_event("/observation/left_arm/pose", base_ns + i * 1_000_000)
            for i in range(5)
        ]
        bulk_events = [
            _cdr_header_event(
                "/observation/cameras/head/color/compressed",
                base_ns + i * 1_000_000,
                msg_type="sensor_msgs/msg/CompressedImage",
                payload=b"z" * 20000,
            )
            for i in range(2)
        ]
        assert enqueue_records_batch(recorder.ipc_resources(), small_events + bulk_events) == 7
        status = recorder.stop()
        assert status["accepted"] == 7
        assert status["messages"] == 7
        assert status["queued_bytes"] == 0
        assert status["dropped"] == 0
        with recorder.path.open("rb") as stream:
            msgs = list(make_reader(stream).iter_messages())
        assert len(msgs) == 7
    finally:
        recorder.shutdown()


def test_raw_recording_process_drains_c_handle_burst_in_single_callback():
    topic = "/observation/left_arm/pose"
    items = [{"topic": topic, "type": "geometry_msgs/msg/PoseStamped"}]
    accepting, stop, reset, ready = [threading.Event() for _ in range(4)]
    window = CaptureWindow(mp.get_context("spawn"))
    window.reset(True)
    recorded = []
    clock = [100.0]

    def raw(stamp: float) -> bytes:
        sec, nano = divmod(round(stamp * 1e9), 1_000_000_000)
        return b"\x00\x01\x00\x00" + struct.pack("<iI", sec, nano) + b"p"

    class FakeHandle:
        def __init__(self, queued: list[bytes]):
            self.queued = queued

        def __enter__(self):
            return self

        def __exit__(self, exc_type, exc, tb):
            return False

        def take_message(self, msg_type, is_raw):
            assert is_raw is True
            if not self.queued:
                return None
            return (self.queued.pop(0), {})

    burst_extra = [raw(100.02), raw(100.03), raw(100.04)]
    callbacks = {}
    phase = [0]

    class FakeSub:
        def __init__(self):
            self.handle = FakeHandle(list(burst_extra))

    class FakeNode:
        def create_subscription(self, kind, src, callback, qos, **kwargs):
            callbacks[src] = callback
            return FakeSub()

        def destroy_subscription(self, sub):
            pass

        def destroy_node(self):
            pass

        def count_publishers(self, src):
            return 1

    class FakeExecutor:
        def __init__(self, **kwargs):
            self._cb_iter = None

        def add_node(self, node):
            pass

        def remove_node(self, node):
            pass

        def shutdown(self, **kwargs):
            pass

        def spin_once(self, **kwargs):
            n = phase[0]
            phase[0] += 1
            clock[0] = 100.0 + n * 0.01
            if n == 0:
                window.open(round(clock[0] * 1e9))
                accepting.set()
            elif n == 1:
                callbacks[topic](raw(100.01))
            elif n == 2:
                accepting.clear()
                stop.set()

    # /observation/left_arm/pose is not in idle_readers, so trigger prepare/reset up front.
    reset.set()

    fake_node = FakeNode()
    modules = {
        "middleware.core.control.qos_event_observer": SimpleNamespace(
            QosEventObserver=lambda nodes: SimpleNamespace(start=lambda: None, close=lambda: None)
        ),
        "rclpy": SimpleNamespace(init=lambda **kw: None, create_node=lambda *a, **kw: fake_node),
        "rclpy.context": SimpleNamespace(Context=lambda: SimpleNamespace(try_shutdown=lambda: None)),
        "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=FakeExecutor),
        "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
        "rosidl_runtime_py.utilities": SimpleNamespace(get_message=lambda kind: bytes),
        "middleware.core.control.ros_executor": SimpleNamespace(
            create_single_threaded_executor=lambda factory, **kw: factory(**kw)
        ),
        "middleware.core.control.ros_qos": SimpleNamespace(
            recording_subscription_qos=lambda item: "configured",
            warm_recording_subscription_qos=lambda item: "best_effort",
        ),
    }

    with patch.dict(sys.modules, modules), \
         patch.object(executor_mod, "_lower_recording_priority"), \
         patch.object(executor_mod, "_apply_recording_cpu_affinity"), \
         patch.object(executor_mod, "apply_dataset_affinity", return_value=True), \
         patch.object(executor_mod, "_health_snapshot", return_value={}), \
         patch(
             "middleware.core.recording.topic_recorder.enqueue_record",
             side_effect=lambda resources, event, **kw: recorded.append(event["_raw"]) or True,
         ), \
         patch.object(executor_mod.time, "monotonic", side_effect=lambda: clock[0]), \
         patch.object(executor_mod.time, "monotonic_ns", side_effect=lambda: round(clock[0] * 1e9)), \
         patch.object(executor_mod.time, "time_ns", side_effect=lambda: round(clock[0] * 1e9)):
        executor_mod._raw_recording_process(
            {"legacy_control_profile": "x1l", "_recording_reader_group": "poses"},
            items,
            None,
            accepting,
            None,
            stop,
            reset,
            ready,
            queue.Queue(),
            None,
            window,
        )

    assert recorded == [raw(100.01), raw(100.02), raw(100.03), raw(100.04)]


def test_topic_recorder_stop_adaptive_drain_quiescent_and_backlog(tmp_path):
    # Case 1: Quiescent — exits promptly around the 250 ms minimum window.
    rec_idle = TopicRecorder({"directory": str(tmp_path / "idle"), "max_stop_backlog_drain_sec": 0.40}, tmp_path / "idle")
    rec_idle.start("idle.mcap", metadata={})
    try:
        t0 = time.monotonic()
        rec_idle.stop()
        elapsed_idle = time.monotonic() - t0
        assert 0.22 <= elapsed_idle < 0.42
    finally:
        rec_idle.shutdown()

    # Case 2: Pre-stop backlog keeps arriving past 250 ms, post-stop is rejected.
    rec_busy = TopicRecorder({"directory": str(tmp_path / "busy"), "max_stop_backlog_drain_sec": 0.45}, tmp_path / "busy")
    rec_busy.start("busy.mcap", metadata={})
    try:
        snap = rec_busy.request_capture_stop()
        stop_ns = int(snap["stop_requested_ns"])
        done = threading.Event()
        post_stop_results = []

        def producer():
            for i in range(12):
                time.sleep(0.03)
                ev = _cdr_header_event("/observation/left_arm/pose", stop_ns - (12 - i) * 1_000_000)
                rec_busy.record(ev)
            # Post-stop packet must be rejected by capture window.
            post_stop_results.append(rec_busy.record(_cdr_header_event("/observation/left_arm/pose", stop_ns + 5_000_000)))
            done.set()

        th = threading.Thread(target=producer)
        th.start()
        t0 = time.monotonic()
        status = rec_busy.stop()
        elapsed_busy = time.monotonic() - t0
        th.join(timeout=2.0)
        assert done.is_set()
        assert post_stop_results == [False]
        assert elapsed_busy >= 0.36
        assert status["accepted"] == 12
        assert status["messages"] == 12
        assert status["dropped"] == 0
    finally:
        rec_busy.shutdown()
