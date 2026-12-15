"""Tests for lossless 16-bit depth MKV (FFV1) support in CAPTURE_BUNDLE."""
import json
from pathlib import Path
from uuid import uuid4

import cv2
import numpy as np
import pytest
from mcap.writer import Writer

from humanoid_upload.bundle import finalized_mkv
from humanoid_upload.common import UploadError
from humanoid_upload.recording_bundle import manifest_for_recording
from middleware.core.recording.recording_datasets import dataset_video, inspect_bundle
from middleware.core.recording.video_bundle import (
    DEPTH_MKV_CODEC,
    DEPTH_MKV_PIX_FMT,
    iter_depth_mkv_frames,
    prepare,
)


def _encode_png16(arr: np.ndarray) -> bytes:
    ok, buf = cv2.imencode(".png", arr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    assert ok
    return buf.tobytes()


def _encode_jpeg(arr: np.ndarray) -> bytes:
    ok, buf = cv2.imencode(".jpg", arr)
    assert ok
    return buf.tobytes()


def test_compressed_depth_mkv_lossless_and_upload_manifest_valid(tmp_path):
    pytest.importorskip("av")
    source = tmp_path / "source.mcap"
    expected_head = []
    expected_wrist = []

    with source.open("wb") as stream:
        writer = Writer(stream)
        writer.start()
        schema = writer.register_schema("sensor_msgs/msg/CompressedImage", "jsonschema", b"{}")
        rgb_ch = writer.register_channel("/observation/cameras/head/color/compressed", "json", schema)
        head_depth_ch = writer.register_channel("/observation/cameras/head/depth/compressed", "json", schema)
        wrist_depth_ch = writer.register_channel("/observation/cameras/wrist/depth/compressed", "json", schema)
        joint_ch = writer.register_channel("/observation/joint_states", "json", 0)

        for idx in range(5):
            stamp = 1_700_000_000_000_000_000 + idx * 33_333_333
            rgb = np.full((32, 48, 3), (idx * 40, 80, 160), dtype=np.uint8)
            writer.add_message(
                rgb_ch,
                stamp,
                json.dumps({"format": "jpeg", "data": list(_encode_jpeg(rgb))}).encode(),
                stamp,
                idx,
            )

            # Full uint16 range including 0, typical mm values (299..2727), and 65535
            head_d = np.zeros((32, 48), dtype="<u2")
            head_d[:, :16] = 299 + idx * 10
            head_d[:, 16:32] = 2727 + idx * 5
            head_d[:, 32:] = 65535 - idx
            expected_head.append(head_d)
            writer.add_message(
                head_depth_ch,
                stamp,
                json.dumps({"format": "16UC1; png", "data": list(_encode_png16(head_d))}).encode(),
                stamp,
                idx,
            )

            # ROS compressedDepth has a 12-byte header before PNG payload
            wrist_d = (np.arange(32 * 48, dtype="<u2").reshape(32, 48) + idx * 37).astype("<u2")
            expected_wrist.append(wrist_d)
            compressed_depth_bytes = b"\x00" * 12 + _encode_png16(wrist_d)
            writer.add_message(
                wrist_depth_ch,
                stamp,
                json.dumps(
                    {"format": "16UC1; compressedDepth", "data": list(compressed_depth_bytes)}
                ).encode(),
                stamp,
                idx,
            )
            writer.add_message(joint_ch, stamp, json.dumps({"pos": [0.1 * idx]}).encode(), stamp, idx)
        writer.finish()

    bundle_dir = tmp_path / "data" / "bundles" / "ep_mkv_test"
    bundle_dir.parent.mkdir(parents=True)
    robot_id = str(uuid4())
    task_id = str(uuid4())
    local_robot_id = str(uuid4())
    job = {
        "recording_id": "ep_mkv_test",
        "started_at": "2026-11-30T02:00:00Z",
        "ended_at": "2026-11-30T02:00:05Z",
        "video_fps": 30,
        "binding": {"collection_task_id": task_id, "robot_id": robot_id},
        "local_robot": {"local_robot_id": local_robot_id},
    }

    target = prepare(source, bundle_dir, job)
    session = json.loads((target / "session.json").read_text(encoding="utf-8"))
    videos_by_topic = {v["topic"]: v for v in session["videos"]}
    assert set(videos_by_topic) == {
        "/observation/cameras/head/color/compressed",
        "/observation/cameras/head/depth/compressed",
        "/observation/cameras/wrist/depth/compressed",
    }

    # Verify RGB MP4 and both lossless FFV1 depth MKVs
    rgb_meta = videos_by_topic["/observation/cameras/head/color/compressed"]
    assert rgb_meta["path"].endswith(".mp4")
    assert rgb_meta["kind"] == "rgb"
    assert rgb_meta["frame_count"] == 5

    for topic, expected in (
        ("/observation/cameras/head/depth/compressed", expected_head),
        ("/observation/cameras/wrist/depth/compressed", expected_wrist),
    ):
        meta = videos_by_topic[topic]
        assert meta["path"].endswith(".mkv")
        assert meta["kind"] == "depth"
        assert meta["codec"] == DEPTH_MKV_CODEC
        assert meta["pix_fmt"] == DEPTH_MKV_PIX_FMT
        assert meta["frame_count"] == 5
        decoded = list(iter_depth_mkv_frames(target / meta["path"]))
        assert len(decoded) == len(expected)
        for exp, act in zip(expected, decoded):
            assert np.array_equal(exp, act), f"Lossless mismatch on {topic}"

    # Verify upload_client recording_bundle validation passes with MKV assets
    cfg = {
        "data_directory": str(tmp_path / "data"),
        "robot_id": robot_id,
        "local_robot_id": local_robot_id,
        "task_id": task_id,
        "read_bytes_per_second": 100 * 1024 * 1024,
    }
    _, _, manifest = manifest_for_recording(target, cfg, str(uuid4()))
    media_types = {a["path"]: a["media_type"] for a in manifest["assets"]}
    assert media_types[rgb_meta["path"]] == "video/mp4"
    assert media_types[videos_by_topic["/observation/cameras/head/depth/compressed"]["path"]] == "video/x-matroska"

    # Verify inspect_bundle & dataset_video metadata
    info = inspect_bundle(target)
    by_feature = {v["feature"]: v for v in info["videos"]}
    assert by_feature["/observation/cameras/head/color/compressed"]["playable"] is True
    assert by_feature["/observation/cameras/head/depth/compressed"]["playable"] is False
    assert by_feature["/observation/cameras/head/depth/compressed"]["kind"] == "depth"
    mkv_rel = videos_by_topic["/observation/cameras/head/depth/compressed"]["path"]
    assert dataset_video(target, mkv_rel) == target / mkv_rel


def test_finalized_mkv_rejects_corrupt_files(tmp_path):
    bad = tmp_path / "bad.mkv"
    bad.write_bytes(b"not an mkv file at all")
    with pytest.raises(UploadError, match="MKV_INCOMPLETE"):
        finalized_mkv(bad)


def test_read_dagger_info_and_bundle_flags(tmp_path):
    from middleware.core.recording.takeover_log import read_dagger_info

    # Plain non-DAgger bundle
    plain = tmp_path / "plain_bundle"
    plain.mkdir()
    assert read_dagger_info(plain) == {
        "is_dagger": False,
        "dagger_takeover_count": 0,
        "dagger_takeover_sec": 0.0,
        "dagger_intervals": [],
    }

    # DAgger bundle with takeovers.json
    dagger_bundle = tmp_path / "dagger_bundle"
    dagger_bundle.mkdir()
    (dagger_bundle / "takeovers.json").write_text(
        json.dumps(
            {
                "schema": "hc-dagger-takeovers/v1",
                "tag": "dagger",
                "intervals": [
                    {
                        "start_offset_s": 4.67,
                        "end_offset_s": 6.27,
                        "end_reason": "normal release",
                    }
                ],
            }
        ),
        encoding="utf-8",
    )
    info = read_dagger_info(dagger_bundle)
    assert info["is_dagger"] is True
    assert info["dagger_takeover_count"] == 1
    assert info["dagger_takeover_sec"] == 1.6
    assert info["dagger_intervals"][0]["start_offset_s"] == 4.67

    # Standalone MCAP with companion .takeovers.json
    mcap_file = tmp_path / "ep.mcap"
    mcap_file.write_bytes(b"")
    (tmp_path / "ep.takeovers.json").write_text(
        json.dumps({"schema": "hc-dagger-takeovers/v1", "tag": "dagger", "intervals": []}),
        encoding="utf-8",
    )
    mcap_info = read_dagger_info(mcap_file)
    assert mcap_info["is_dagger"] is True
    assert mcap_info["dagger_takeover_count"] == 0


def test_fast_crc64_parity_and_corrupt_so_rebuild(tmp_path):
    import os
    import platform
    import shutil
    from humanoid_upload import bundle as bundle_mod

    payload = (b"hc-x1l-crc64-parity-" * 5000) + bytes(range(256))
    sample = tmp_path / "payload.bin"
    sample.write_bytes(payload)

    py_crc = (1 << 64) - 1
    for b in payload:
        py_crc = bundle_mod.CRC_TABLE[(py_crc ^ b) & 255] ^ (py_crc >> 8)
    expected_crc = str(py_crc ^ ((1 << 64) - 1))

    facts = bundle_mod.checksum(sample)
    assert facts["crc64"] == expected_crc
    assert bundle_mod._fast_crc64 is not None

    if not shutil.which("gcc"):
        pytest.skip("gcc not installed")
    src_c = Path(bundle_mod.__file__).with_name("_crc64.c")
    copy_c = tmp_path / "_crc64.c"
    shutil.copy2(src_c, copy_c)
    arch_so = tmp_path / f"_crc64_{platform.machine().lower()}.so"
    arch_so.write_bytes(b"\x7fELF-corrupt-foreign-arch")
    old_mtime = copy_c.stat().st_mtime - 10
    os.utime(arch_so, (old_mtime, old_mtime))

    rebuilt = bundle_mod._load_fast_crc64(tmp_path)
    assert rebuilt is not None
    c_crc = rebuilt((1 << 64) - 1, payload, len(payload))
    assert str(c_crc ^ ((1 << 64) - 1)) == expected_crc


def test_concurrent_six_stream_bundle_prepare(tmp_path):
    pytest.importorskip("av")
    from mcap.reader import make_reader

    source = tmp_path / "six_streams.mcap"
    streams = [
        ("head", "rgb", (32, 48)),
        ("head", "depth", (32, 48)),
        ("left_wrist", "rgb", (48, 64)),
        ("left_wrist", "depth", (48, 64)),
        ("right_wrist", "rgb", (48, 64)),
        ("right_wrist", "depth", (48, 64)),
    ]
    expected_depths: dict[str, list[np.ndarray]] = {"head": [], "left_wrist": [], "right_wrist": []}

    with source.open("wb") as stream:
        writer = Writer(stream)
        writer.start()
        schema = writer.register_schema("sensor_msgs/msg/CompressedImage", "jsonschema", b"{}")
        chs = {}
        for cam, kind, _shape in streams:
            suffix = "color/compressed" if kind == "rgb" else "depth/compressed"
            topic = f"/observation/cameras/{cam}/{suffix}"
            chs[(cam, kind)] = writer.register_channel(topic, "json", schema)

        for idx in range(8):
            stamp = 1_700_000_000_000_000_000 + idx * 33_333_333
            for cam, kind, (h, w) in streams:
                if kind == "rgb":
                    rgb = np.full((h, w, 3), ((idx * 23) % 255, 60, 180), dtype=np.uint8)
                    msg = {"format": "jpeg", "data": list(_encode_jpeg(rgb))}
                else:
                    depth = (np.arange(h * w, dtype="<u2").reshape(h, w) + idx * 101).astype("<u2")
                    expected_depths[cam].append(depth)
                    msg = {"format": "16UC1; png", "data": list(_encode_png16(depth))}
                writer.add_message(chs[(cam, kind)], stamp, json.dumps(msg).encode(), stamp, idx)
        writer.finish()

    target = prepare(
        source,
        tmp_path / "bundles" / "ep_six",
        dict(recording_id="six-stream-id", started_at="2026-12-15T00:00:00Z", ended_at="2026-12-15T00:00:01Z", video_fps=30),
    )
    session = json.loads((target / "session.json").read_text(encoding="utf-8"))
    by_topic = {v["topic"]: v for v in session["videos"]}
    assert len(by_topic) == 6
    for cam in ("head", "left_wrist", "right_wrist"):
        rgb_meta = by_topic[f"/observation/cameras/{cam}/color/compressed"]
        dep_meta = by_topic[f"/observation/cameras/{cam}/depth/compressed"]
        assert rgb_meta["frame_count"] == 8 and (target / rgb_meta["path"]).is_file()
        assert dep_meta["frame_count"] == 8 and (target / dep_meta["path"]).is_file()
        decoded = list(iter_depth_mkv_frames(target / dep_meta["path"]))
        assert len(decoded) == 8
        for exp, act in zip(expected_depths[cam], decoded):
            assert np.array_equal(exp, act)

    with (target / "raw.mcap").open("rb") as stream:
        indices = {}
        for _schema, ch, msg in make_reader(stream, validate_crcs=True).iter_messages():
            indices.setdefault(ch.topic, []).append(json.loads(msg.data)["frame_index"])
        assert all(v == list(range(8)) for v in indices.values()) and len(indices) == 6


def test_concurrent_worker_layout_change_propagates_error(tmp_path):
    pytest.importorskip("av")
    source = tmp_path / "layout_change.mcap"
    with source.open("wb") as stream:
        writer = Writer(stream)
        writer.start()
        schema = writer.register_schema("sensor_msgs/msg/CompressedImage", "jsonschema", b"{}")
        ch = writer.register_channel("/observation/cameras/head/color/compressed", "json", schema)
        for idx, (h, w) in enumerate([(32, 48), (32, 48), (40, 48)]):
            stamp = 1_700_000_000_000_000_000 + idx * 33_333_333
            rgb = np.zeros((h, w, 3), dtype=np.uint8)
            writer.add_message(ch, stamp, json.dumps({"format": "jpeg", "data": list(_encode_jpeg(rgb))}).encode(), stamp, idx)
        writer.finish()

    with pytest.raises(UploadError, match="CAMERA_LAYOUT_CHANGED"):
        prepare(
            source,
            tmp_path / "bundle_bad",
            dict(recording_id="bad-layout", started_at="2026-12-15T00:00:00Z", ended_at="2026-12-15T00:00:01Z"),
        )


def test_cleanup_stale_exports_respects_active_flock_and_cleans_dead_dirs(tmp_path):
    import fcntl
    import os
    from middleware.core.recording.video_bundle import cleanup_stale_exports

    active = tmp_path / ".export-active"
    active.mkdir()
    lock_fd = os.open(active / ".export.lock", os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)

        dead_locked = tmp_path / ".export-dead"
        dead_locked.mkdir()
        (dead_locked / ".export.lock").write_text("", encoding="utf-8")

        legacy_old = tmp_path / ".export-legacy-old"
        (legacy_old / "videos").mkdir(parents=True)
        old_vid = legacy_old / "videos" / "a.mp4"
        old_vid.write_bytes(b"123")
        old_t = 1_000_000.0
        os.utime(old_vid, (old_t, old_t))
        os.utime(legacy_old / "videos", (old_t, old_t))
        os.utime(legacy_old, (old_t, old_t))

        legacy_fresh = tmp_path / ".export-legacy-fresh"
        legacy_fresh.mkdir()

        removed = cleanup_stale_exports(tmp_path, min_age_seconds=60.0)
        assert removed == 2
        assert active.exists()
        assert legacy_fresh.exists()
        assert not dead_locked.exists()
        assert not legacy_old.exists()
    finally:
        os.close(lock_fd)

