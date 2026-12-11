"""Regression tests for Batch 1 recording hardening (D-1, D-3, D-5, S-5, R-4, P0-3)."""
from __future__ import annotations

import asyncio
import json
import os
import struct
import subprocess
import time
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import aiohttp
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import av
import numpy as np
import pytest
from mcap.writer import Writer

from middleware.core.config import ConfigStore
from middleware.core.control.topic_health import (
    TopicHealthTracker,
    evaluate_clock_offset,
    extract_header_stamp_sec,
)
from middleware.core.recording.lerobot_export import (
    ROOT,
    _normalize_json_value,
    encode_episode_mp4,
    resolve_export_video_threads,
    writer_python,
)
from middleware.core.recording.recording_api import register_recording_routes
from middleware.core.recording.recording_controller import (
    RecordingController,
    check_recording_topics,
    wait_for_recording_topics_ready,
)
from middleware.core.recording.ros_recording_executor import (
    RosRecordingExecutor,
    _cdr_header_stamp_sec,
    _health_snapshot,
    evaluate_required_topics_readiness,
)
from middleware.core.recording.topic_recorder import (
    TopicRecorder,
    _StartupTopicAligner,
    _lower_recording_priority,
    _resolve_recording_cpu_affinity,
)
from middleware.core.recording.video_bundle import resolve_encode_thread_count


def _build_valid_mcap_bytes(topic: str = "/test") -> bytes:
    import io

    buf = io.BytesIO()
    writer = Writer(buf)
    writer.start(profile="ros2")
    ch = writer.register_channel(topic=topic, message_encoding="cdr", schema_id=0)
    writer.add_message(channel_id=ch, log_time=1_700_000_000_000_000_000, data=b"\x00\x01\x00\x00", publish_time=1_700_000_000_000_000_000)
    writer.finish()
    return buf.getvalue()


def _cdr_header_bytes(stamp_sec: float) -> bytes:
    sec = int(stamp_sec)
    nano = round((stamp_sec - sec) * 1_000_000_000)
    if nano >= 1_000_000_000:
        sec += 1
        nano -= 1_000_000_000
    return b"\x00\x01\x00\x00" + struct.pack("<iI", sec, nano)


# ---------------------------------------------------------------------------
# [D-1] Priority & CPU affinity isolation
# ---------------------------------------------------------------------------

def test_d1_cpu_affinity_excludes_cpu0_and_control_cores():
    allowed = set(range(8))
    target = _resolve_recording_cpu_affinity(
        allowed,
        cpu_count=8,
        isolated_text="3",
        control_cpu_env="auto",
        recording_cpus_env="auto",
    )
    assert target == {1, 2, 4, 5, 6, 7}

    # When isolated is empty and HC_CONTROL_CPU=auto, control_worker pins to max(allowed) (CPU 7)
    target_no_iso = _resolve_recording_cpu_affinity(
        allowed,
        cpu_count=8,
        isolated_text="",
        control_cpu_env="auto",
        recording_cpus_env="auto",
    )
    assert target_no_iso == {1, 2, 3, 4, 5, 6}

    # When isolated lacks 3 (e.g. "6,7"), exclude isolated + max(isolated) + {0}
    target_other_iso = _resolve_recording_cpu_affinity(
        allowed,
        cpu_count=8,
        isolated_text="6,7",
        control_cpu_env="auto",
        recording_cpus_env="auto",
    )
    assert target_other_iso == {1, 2, 3, 4, 5}

    target_custom_ctrl = _resolve_recording_cpu_affinity(
        allowed,
        cpu_count=8,
        isolated_text="",
        control_cpu_env="2",
        recording_cpus_env="auto",
    )
    assert target_custom_ctrl == {1, 3, 4, 5, 6, 7}

    assert _resolve_recording_cpu_affinity(
        allowed,
        cpu_count=8,
        isolated_text="",
        control_cpu_env="auto",
        recording_cpus_env="4-6",
    ) == {4, 5, 6}

    assert _resolve_recording_cpu_affinity(
        allowed,
        cpu_count=8,
        isolated_text="",
        control_cpu_env="auto",
        recording_cpus_env="off",
    ) is None


def test_d1_cpu_affinity_degrades_gracefully_in_small_containers():
    assert _resolve_recording_cpu_affinity({0}, cpu_count=1, isolated_text="", control_cpu_env="auto", recording_cpus_env="auto") is None
    assert _resolve_recording_cpu_affinity({0, 1}, cpu_count=2, isolated_text="", control_cpu_env="auto", recording_cpus_env="auto") is None


def test_d1_lower_recording_priority_handles_errors_gracefully(monkeypatch):
    if os.name == "posix":
        monkeypatch.setattr(os, "nice", lambda _n: (_ for _ in ()).throw(PermissionError("denied")))
    monkeypatch.setattr("middleware.core.recording.topic_recorder._apply_recording_cpu_affinity", lambda: (_ for _ in ()).throw(OSError("denied")))
    _lower_recording_priority()


# ---------------------------------------------------------------------------
# [D-3] Required topics readiness gate & startup alignment trimming
# ---------------------------------------------------------------------------

def test_d3_wait_for_required_topics_succeeds_when_late_topic_arrives_at_250ms(tmp_path):
    recorder = TopicRecorder({"directory": str(tmp_path)}, tmp_path)
    try:
        executor = RosRecordingExecutor(
            {
                "enabled": True,
                "startup_ready_timeout_sec": 0.8,
                "subscriptions": [
                    {"topic": "/observation/cameras/head/color/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
                    {"topic": "/observation/left_arm/pose", "type": "geometry_msgs/msg/PoseStamped", "enabled": True, "outputs": ["record"]},
                    {"topic": "/optional/debug", "type": "std_msgs/msg/String", "enabled": True, "outputs": ["record"], "optional": True},
                ],
            },
            recorder,
        )
        t0 = time.monotonic()

        def fake_health():
            elapsed = time.monotonic() - t0
            health = {
                "/observation/cameras/head/color/compressed": {"messages": 10, "has_data": True},
            }
            if elapsed >= 0.22:
                health["/observation/left_arm/pose"] = {"messages": 1, "has_data": True}
            return health

        with patch.object(executor, "get_topic_health", side_effect=fake_health):
            result = executor.wait_for_required_topics(poll_interval=0.02)

        assert result["ready"] is True
        assert result["missing_topics"] == []
        assert result["required_count"] == 2
        assert result["waited_sec"] >= 0.18
    finally:
        recorder.shutdown()


def test_d3_wait_for_required_topics_times_out_with_diagnostic_reason(tmp_path):
    recorder = TopicRecorder({"directory": str(tmp_path)}, tmp_path)
    try:
        executor = RosRecordingExecutor(
            {
                "enabled": True,
                "startup_ready_timeout_sec": 0.08,
                "subscriptions": [
                    {"topic": "/observation/cameras/head/color/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
                    {"topic": "/observation/cameras/head/depth/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
                ],
            },
            recorder,
        )
        with patch.object(
            executor,
            "get_topic_health",
            return_value={"/observation/cameras/head/color/compressed": {"messages": 3, "has_data": True}},
        ):
            result = executor.wait_for_required_topics(poll_interval=0.01)

        assert result["ready"] is False
        assert result["missing_topics"] == ["/observation/cameras/head/depth/compressed"]
        assert "/observation/cameras/head/depth/compressed" in result["reason"]

        ready, missing = evaluate_required_topics_readiness(
            ["/a", "/b"], {"/a": {"messages": 1, "has_data": True}}
        )
        assert ready == ["/a"]
        assert missing == ["/b"]

        # Controller wrapper logs warning on timeout without blocking indefinitely
        logs = []
        rt = SimpleNamespace(recording_ros=executor, _log=lambda lvl, msg: logs.append((lvl, msg)))
        with patch.object(executor, "wait_for_required_topics", return_value=result):
            out = wait_for_recording_topics_ready(rt)
        assert out["ready"] is False
        assert logs and logs[0][0] == "warning"
    finally:
        recorder.shutdown()


def test_d3_startup_topic_aligner_trims_250ms_transition_frames_and_handles_timeout():
    required = {"/head/color", "/left_arm/pose"}
    aligner = _StartupTopicAligner(required, max_wait_sec=0.5)
    base_ns = 1_796_886_916_000_000_000

    # /head/color emits 5 frames before /left_arm/pose arrives at +250ms
    emitted = []
    for offset_ms in (0, 50, 100, 150, 200):
        out = aligner.offer(
            {"topic": "/head/color", "stamp_ns": base_ns + offset_ms * 1_000_000, "_raw": b"rgb"},
            now_mono=aligner.started_mono + offset_ms / 1000.0,
        )
        assert out == []
        emitted.extend(out)

    # Frame at +230ms (within default 35ms lead_tolerance_ns) is preserved alongside +250ms
    assert aligner.offer(
        {"topic": "/head/color", "stamp_ns": base_ns + 230_000_000, "_raw": b"rgb-230"},
        now_mono=aligner.started_mono + 0.23,
    ) == []
    assert aligner.offer(
        {"topic": "/head/color", "stamp_ns": base_ns + 250_000_000, "_raw": b"rgb-250"},
        now_mono=aligner.started_mono + 0.25,
    ) == []
    aligned = aligner.offer(
        {"topic": "/left_arm/pose", "stamp_ns": base_ns + 250_000_000, "_raw": b"pose-250"},
        now_mono=aligner.started_mono + 0.25,
    )
    assert aligner.released is True
    assert aligner.lead_tolerance_ns == 35_000_000
    assert aligner.summary["state"] == "aligned"
    assert aligner.summary["trimmed_events"] == 5
    assert aligner.summary["aligned_start_ns"] == base_ns + 250_000_000
    assert [(e["topic"], e["stamp_ns"]) for e in aligned] == [
        ("/head/color", base_ns + 230_000_000),
        ("/head/color", base_ns + 250_000_000),
        ("/left_arm/pose", base_ns + 250_000_000),
    ]

    # Timeout case retains all buffered events and reports missing topics
    timeout_aligner = _StartupTopicAligner({"/head/color", "/missing_depth"}, max_wait_sec=0.3)
    assert timeout_aligner.offer(
        {"topic": "/head/color", "stamp_ns": base_ns, "_raw": b"rgb"},
        now_mono=timeout_aligner.started_mono + 0.05,
    ) == []
    flushed = timeout_aligner.poll_timeout(now_mono=timeout_aligner.started_mono + 0.35)
    assert len(flushed) == 1
    assert timeout_aligner.summary["state"] == "timeout"
    assert timeout_aligner.summary["missing_topics"] == ["/missing_depth"]
    assert "/missing_depth" in timeout_aligner.summary["reason"]


def test_d3_topic_recorder_default_align_enabled_and_excludes_optional_topics(tmp_path):
    from mcap.reader import make_reader
    from middleware.core.recording.capture_window import read_capture_metadata

    topics = [
        {"topic": "/head/color", "type": "std_msgs/msg/String"},
        {"topic": "/left_arm/pose", "type": "std_msgs/msg/String"},
        {"topic": "/optional/diag", "type": "std_msgs/msg/String", "optional": True},
        {"topic": "/public/mirror", "type": "std_msgs/msg/String", "ordinary_public": True},
    ]
    rec = TopicRecorder({"directory": str(tmp_path)}, tmp_path, topics=topics)
    try:
        assert rec._startup_align_timeout_sec == 0.35
        assert rec._optional_align_topics == frozenset({"/optional/diag", "/public/mirror"})

        rec_off = TopicRecorder({"directory": str(tmp_path), "startup_align_timeout_sec": 0}, tmp_path, topics=topics)
        try:
            assert rec_off._startup_align_timeout_sec == 0.0
        finally:
            rec_off.shutdown()

        path = Path(rec.start("default_align.mcap"))
        t0 = time.time_ns()
        # Lead frames at t0 and t0+50ms before /left_arm/pose arrives at t0+250ms
        assert rec.record({"kind": "ros_message", "topic": "/head/color", "msg_type": "std_msgs/msg/String", "_raw": b"c0", "stamp_ns": t0})
        assert rec.record({"kind": "ros_message", "topic": "/head/color", "msg_type": "std_msgs/msg/String", "_raw": b"c50", "stamp_ns": t0 + 50_000_000})
        assert rec.record({"kind": "ros_message", "topic": "/head/color", "msg_type": "std_msgs/msg/String", "_raw": b"c240", "stamp_ns": t0 + 240_000_000})
        # Optional and ordinary_public never arrive; required /left_arm/pose arrives at t0+250ms
        assert rec.record({"kind": "ros_message", "topic": "/left_arm/pose", "msg_type": "std_msgs/msg/String", "_raw": b"p250", "stamp_ns": t0 + 250_000_000})
        rec.stop()

        with path.open("rb") as stream:
            reader = make_reader(stream)
            meta = {entry.name: entry.metadata for entry in reader.iter_metadata()}
            stream.seek(0)
            msgs = [(c.topic, m.data) for _, c, m in make_reader(stream).iter_messages()]
        align_meta = json.loads(meta["hc_teleop.startup_alignment"]["json"])
        assert align_meta["state"] == "aligned"
        assert align_meta["trimmed_events"] == 2
        assert msgs == [("/head/color", b"c240"), ("/left_arm/pose", b"p250")]
    finally:
        rec.shutdown()


# ---------------------------------------------------------------------------
# [D-5] Clock domain consistency & mandatory depth stream precheck
# ---------------------------------------------------------------------------

def test_d5_topic_health_and_cdr_detect_monotonic_7680_clock():
    wall_sec = 1_796_886_916.25
    tracker = TopicHealthTracker("/observation/cameras/left_wrist/color/compressed", "sensor_msgs/msg/CompressedImage")
    tracker.record_message(100.0, header_stamp_sec=7680.024, wall_time_sec=wall_sec)
    tracker.record_message(100.033, header_stamp_sec=7680.057, wall_time_sec=wall_sec + 0.033)
    status = tracker.status(100.05)
    assert status["state"] == "clock_skew"
    assert status["clock_ok"] is False
    assert abs(status["clock_offset_sec"]) > 1_000_000

    # Raw CDR extraction + _health_snapshot path
    from collections import deque

    bad_cdr = _cdr_header_bytes(7680.024)
    good_cdr = _cdr_header_bytes(wall_sec - 0.015)
    assert abs(_cdr_header_stamp_sec(bad_cdr, "sensor_msgs/msg/CompressedImage") - 7680.024) < 1e-6

    subs = [
        {"topic": "/observation/cameras/left_wrist/color/compressed", "type": "sensor_msgs/msg/CompressedImage"},
        {"topic": "/observation/cameras/head/depth/compressed", "type": "sensor_msgs/msg/CompressedImage"},
    ]
    ts = {
        "/observation/cameras/left_wrist/color/compressed": deque([10.0, 10.033]),
        "/observation/cameras/head/depth/compressed": deque([10.0, 10.033]),
    }
    counts = {k: 2 for k in ts}
    clock_info = {
        "/observation/cameras/left_wrist/color/compressed": (_cdr_header_stamp_sec(bad_cdr, "sensor_msgs/msg/CompressedImage"), wall_sec),
        "/observation/cameras/head/depth/compressed": (_cdr_header_stamp_sec(good_cdr, "sensor_msgs/msg/CompressedImage"), wall_sec),
    }
    snap = _health_snapshot(subs, ts, counts, 10.05, clock_info=clock_info)
    assert snap["/observation/cameras/left_wrist/color/compressed"]["state"] == "clock_skew"
    assert snap["/observation/cameras/left_wrist/color/compressed"]["clock_ok"] is False
    assert snap["/observation/cameras/head/depth/compressed"]["state"] == "ok"
    assert snap["/observation/cameras/head/depth/compressed"]["clock_ok"] is True

    # Helper checks
    msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=7680, nanosec=500_000_000)))
    assert extract_header_stamp_sec(msg) == 7680.5
    assert evaluate_clock_offset(7680.5, wall_sec)["clock_ok"] is False


def test_d5_check_recording_topics_blocks_monotonic_clock_and_missing_depth_streams():
    wall = 1_796_886_916.5
    subs = [
        {"topic": "/observation/cameras/head/color/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
        {"topic": "/observation/cameras/left_wrist/color/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
        {"topic": "/observation/cameras/head/depth/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
        {"topic": "/observation/cameras/left_wrist/depth/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
        {"topic": "/observation/cameras/right_wrist/depth/compressed", "type": "sensor_msgs/msg/CompressedImage", "enabled": True, "outputs": ["record"]},
    ]
    health = {
        "/observation/cameras/head/color/compressed": {
            "topic": "/observation/cameras/head/color/compressed",
            "state": "ok",
            "has_data": True,
            "hz": 30.0,
            "min_hz": 10.0,
            "header_stamp_sec": wall - 0.02,
            "wall_time_sec": wall,
        },
        "/observation/cameras/left_wrist/color/compressed": {
            "topic": "/observation/cameras/left_wrist/color/compressed",
            "state": "ok",
            "has_data": True,
            "hz": 30.0,
            "min_hz": 10.0,
            "header_stamp_sec": 7680.024,
            "wall_time_sec": wall,
        },
        "/observation/cameras/head/depth/compressed": {
            "topic": "/observation/cameras/head/depth/compressed",
            "state": "ok",
            "has_data": True,
            "hz": 30.0,
            "min_hz": 10.0,
            "header_stamp_sec": 7681.1,
            "wall_time_sec": wall,
        },
        # left_wrist and right_wrist depth streams missing completely
    }
    _, _, issues = check_recording_topics(subs, health, detailed=True, wall_time_sec=wall)
    by_topic = {item["topic"]: item for item in issues}
    assert "/observation/cameras/head/color/compressed" not in by_topic
    assert by_topic["/observation/cameras/left_wrist/color/compressed"]["state"] == "clock_skew"
    assert by_topic["/observation/cameras/head/depth/compressed"]["kind"] == "depth_clock_skew"
    assert by_topic["/observation/cameras/head/depth/compressed"]["is_depth"] is True
    assert by_topic["/observation/cameras/left_wrist/depth/compressed"]["kind"] == "depth_missing"
    assert by_topic["/observation/cameras/right_wrist/depth/compressed"]["kind"] == "depth_missing"

    # All healthy -> zero issues
    healthy = {
        item["topic"]: {
            "topic": item["topic"],
            "state": "ok",
            "has_data": True,
            "hz": 30.0,
            "min_hz": 10.0,
            "header_stamp_sec": wall - 0.01,
            "wall_time_sec": wall,
        }
        for item in subs
    }
    _, _, clean_issues = check_recording_topics(subs, healthy, detailed=False, wall_time_sec=wall)
    assert clean_issues == []


# ---------------------------------------------------------------------------
# [S-5] Hardened MCAP import API
# ---------------------------------------------------------------------------

def _make_import_test_app(tmp_path: Path) -> web.Application:
    cfg_path = tmp_path / "config.json"
    store = ConfigStore(cfg_path)
    rec_dir = tmp_path / "recordings"
    rec_dir.mkdir(parents=True, exist_ok=True)
    runtime = SimpleNamespace(
        recorder=SimpleNamespace(directory=rec_dir),
        recording_ros=None,
        platform=None,
        upload_error=None,
        session_profile_metadata={},
        topic_health=lambda: {},
    )
    app = web.Application()
    register_recording_routes(app, store, runtime)
    return app


def test_s5_import_mcap_valid_invalid_oversize_and_disconnect(tmp_path, monkeypatch):
    valid_bytes = _build_valid_mcap_bytes()

    async def scenario():
        app = _make_import_test_app(tmp_path)
        rec_dir = tmp_path / "recordings"
        async with TestClient(TestServer(app)) as client:
            # 1. Valid MCAP -> 201 and atomic placement with no leftover .part files
            form = aiohttp.FormData()
            form.add_field("file", valid_bytes, filename="good_capture.mcap")
            resp = await client.post("/api/recordings/upload", data=form)
            assert resp.status == 201
            payload = await resp.json()
            assert payload == {"ok": True, "filename": "good_capture.mcap"}
            assert (rec_dir / "good_capture.mcap").read_bytes() == valid_bytes
            assert not list(rec_dir.glob("*.part"))

            # 2. Invalid magic -> 400 and no file left
            bad_form = aiohttp.FormData()
            bad_form.add_field("file", b"NOT_AN_MCAP_FILE_AT_ALL", filename="fake.mcap")
            bad_resp = await client.post("/api/recordings/upload", data=bad_form)
            assert bad_resp.status == 400
            assert not (rec_dir / "fake.mcap").exists()
            assert not list(rec_dir.glob("*.part"))

            # 3. Valid 8-byte header but truncated/corrupted body -> 400 and cleaned up
            trunc_form = aiohttp.FormData()
            trunc_form.add_field("file", b"\x89MCAP0\r\n" + b"garbage-body-without-footer", filename="trunc.mcap")
            trunc_resp = await client.post("/api/recordings/upload", data=trunc_form)
            assert trunc_resp.status == 400
            assert not (rec_dir / "trunc.mcap").exists()
            assert not list(rec_dir.glob("*.part"))

            # 4. Oversized file -> 413 and cleaned up
            monkeypatch.setenv("HC_MAX_MCAP_IMPORT_BYTES", "64")
            big_form = aiohttp.FormData()
            big_form.add_field("file", valid_bytes, filename="too_big.mcap")
            big_resp = await client.post("/api/recordings/upload", data=big_form)
            assert big_resp.status == 413
            assert not (rec_dir / "too_big.mcap").exists()
            assert not list(rec_dir.glob("*.part"))
            monkeypatch.delenv("HC_MAX_MCAP_IMPORT_BYTES", raising=False)

            # 5. Simulated client disconnect mid-stream -> temp file cleaned up
            class BrokenField:
                name = "file"
                filename = "broken.mcap"
                calls = 0

                async def read_chunk(self, _size=262144):
                    self.calls += 1
                    if self.calls == 1:
                        return valid_bytes[:24]
                    raise ConnectionResetError("client disconnected")

            class BrokenMultipart:
                idx = 0

                async def next(self):
                    if self.idx == 0:
                        self.idx += 1
                        return BrokenField()
                    return None

            async def fake_multipart():
                return BrokenMultipart()

            route_handler = next(
                r.handler for r in app.router.routes()
                if r.resource and r.resource.canonical == "/api/recordings/upload" and r.method == "POST"
            )
            fake_req = SimpleNamespace(can_read_body=True, multipart=fake_multipart)
            with pytest.raises(ConnectionResetError):
                await route_handler(fake_req)
            assert not (rec_dir / "broken.mcap").exists()
            assert not list(rec_dir.glob("*.part"))

    asyncio.run(scenario())


# ---------------------------------------------------------------------------
# [R-4] & [P0-3] Encoder thread quota + in-memory MP4 export without frame-*.png
# ---------------------------------------------------------------------------

def test_r4_video_bundle_thread_quota(monkeypatch):
    monkeypatch.delenv("HC_VIDEO_ENCODE_THREADS", raising=False)
    monkeypatch.delenv("HC_DEPTH_ENCODE_THREADS", raising=False)
    assert resolve_encode_thread_count("rgb", cpu_count=16) == 4
    assert resolve_encode_thread_count("depth", cpu_count=16) == 2
    assert resolve_encode_thread_count("rgb", cpu_count=2) == 1
    assert resolve_encode_thread_count("depth", cpu_count=2) == 1
    assert resolve_encode_thread_count("rgb", {"video_encode_threads": 3}, cpu_count=16) == 3
    monkeypatch.setenv("HC_DEPTH_ENCODE_THREADS", "3")
    assert resolve_encode_thread_count("depth", cpu_count=16) == 3


def test_p0_3_helpers_and_in_memory_encode_episode_mp4(tmp_path, monkeypatch):
    monkeypatch.delenv("HC_LEROBOT_ENCODE_THREADS", raising=False)
    monkeypatch.delenv("HC_VIDEO_ENCODE_THREADS", raising=False)
    assert resolve_export_video_threads(cpu_count=16) == 4
    assert resolve_export_video_threads(cpu_count=1) == 1
    monkeypatch.setenv("HC_LEROBOT_ENCODE_THREADS", "2")
    assert resolve_export_video_threads(cpu_count=16) == 2

    features = {"obs": {"shape": (3, 4), "names": ("a", "b", "c")}}
    normalized = _normalize_json_value(features)
    assert normalized == {"obs": {"shape": [3, 4], "names": ["a", "b", "c"]}}
    assert isinstance(normalized["obs"]["shape"], list)

    frames = [np.full((32, 48, 3), (i * 30, 80, 120), dtype=np.uint8) for i in range(6)]
    dest = tmp_path / "episode.mp4"
    progress_calls = []
    encode_episode_mp4(
        (f for f in frames),
        dest,
        fps=10,
        on_frame=lambda cur, tot: progress_calls.append((cur, tot)),
        total_frames=len(frames),
    )
    assert dest.is_file()
    assert not list(tmp_path.glob("frame-*.png"))
    assert progress_calls == [(i, 6) for i in range(1, 7)]

    with av.open(str(dest), "r") as container:
        packets = [pkt for pkt in container.demux(video=0) if pkt.dts is not None]
    with av.open(str(dest), "r") as container:
        decoded = list(container.decode(video=0))
    assert len(packets) == 6
    assert len(decoded) == 6
    assert all(pkt.pts == pkt.dts for pkt in packets)
    assert packets[0].pts == 0


def test_p0_3_write_dataset_skips_frame_png_roundtrip_in_lerobot_env(tmp_path):
    executable = writer_python()
    if not executable.exists():
        pytest.skip("optional LeRobot environment is not installed")
    manifest = tmp_path / "manifest.json"
    script = """
import json, sys
from pathlib import Path
from PIL import Image
from middleware.core.recording.lerobot_export import write_dataset
from lerobot.datasets.lerobot_dataset import LeRobotDataset

p = Path(sys.argv[1])
img1 = p.parent / "cam0.png"
img2 = p.parent / "cam1.png"
Image.new("RGB", (32, 32), (240, 20, 10)).save(img1)
Image.new("RGB", (32, 32), (10, 220, 40)).save(img2)
rows = [
    {"values": {"observation.state": [1.0, 2.0], "action": [3.0, 4.0], "observation.images.eye": str(img1)}, "source_times": [0.0, 0.0, 0.0], "grid_time": 0.0},
    {"values": {"observation.state": [1.5, 2.5], "action": [3.5, 4.5], "observation.images.eye": str(img2)}, "source_times": [0.1, 0.1, 0.1], "grid_time": 0.1},
]
manifest_obj = {
    "fps": 10,
    "task": "p0-3-check",
    "robot_type": "x1",
    "joint_names": ["j1", "j2"],
    "dimensions": {"observation.images.eye": [32, 32, 3]},
    "source_keys": ["observation.state", "action", "observation.images.eye"],
    "source_topics": {},
    "origin_log_time_ns": 0,
    "episodes": [rows],
}
p.write_text(json.dumps(manifest_obj))
dest = p.parent / "dataset"

# Guard: _save_image must never be invoked for video features during write_dataset
orig_save_image = LeRobotDataset._save_image
def forbid_save_image(self, *args, **kwargs):
    raise AssertionError("_save_image should not be called when streaming video_paths")
LeRobotDataset._save_image = forbid_save_image
try:
    result = write_dataset(p, dest)
finally:
    LeRobotDataset._save_image = orig_save_image

assert result["frames"] == 2
assert result["episodes"] == 1
assert not list(dest.rglob("frame-*.png"))
loaded = LeRobotDataset("local/dataset", root=dest, video_backend="pyav")
assert len(loaded) == 2
assert loaded.meta.stats["observation.images.eye"]["count"].tolist() == [2]
assert loaded[0]["observation.images.eye"][0, 0, 0] > 0.8
assert loaded[1]["observation.images.eye"][1, 0, 0] > 0.7
"""
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME")}
    proc = subprocess.run(
        [str(executable), "-c", script, str(manifest)],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=180,
    )
    assert proc.returncode == 0, proc.stderr
