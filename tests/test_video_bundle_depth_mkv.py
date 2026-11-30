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

