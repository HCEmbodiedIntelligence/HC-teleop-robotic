"""Unit tests for hardware-aware recording metadata and dynamic QC gate."""
from __future__ import annotations

import json
from pathlib import Path
from unittest.mock import patch

import pytest
import yaml

from middleware.core.robot.profile_metadata import load_session_profile_metadata
from tools.diagnostics.qc_recording_gate import format_report, run_qc
from tools.diagnostics.recording_qc import checks
from tools.diagnostics.recording_qc.reader import RecordingScan
from tools.diagnostics.recording_qc.schema import (
    ALL_CAMERAS,
    CAMERA_MODULE_TOPICS,
    CORE_BODY_TOPICS,
    HAND_ACTION_TOPIC_BY_SIDE,
    HAND_OBS_TOPIC,
    LEFT_HAND_JOINTS,
    RIGHT_HAND_JOINTS,
    X1_JOINTS,
    X1L_JOINTS,
    resolve_hardware_spec,
)

ROOT = Path(__file__).resolve().parents[1]


def _make_synthetic_scan(
    *,
    profile: str,
    cameras: tuple[str, ...],
    hands: tuple[str, ...],
    hand_obs_sides: tuple[str, ...] = (),
    session_meta_extra: dict[str, str] | None = None,
    flip_hand_layout_mid_episode: bool = False,
) -> tuple[RecordingScan, dict]:
    """Build a synthetic clean RecordingScan + session_json matching given hardware modules."""
    scan = RecordingScan()
    scan.mcap_crc_ok = True
    body_joints = X1L_JOINTS if profile == "x1l" else X1_JOINTS
    t0_ns = 1_700_000_000_000_000_000
    dur_s = 2.0
    stop_ns = t0_ns + int(dur_s * 1e9)

    sess_meta = {"profile_id": profile, "robot_name": profile}
    if session_meta_extra:
        sess_meta.update(session_meta_extra)
    scan.metadata["hc_teleop.session"] = sess_meta
    scan.metadata["hc_teleop.capture_window"] = {
        "window_start_ns": str(t0_ns),
        "admission_start_ns": str(t0_ns),
        "stop_requested_ns": str(stop_ns),
        "raw_ingress_closed_ns": str(stop_ns + 10_000_000),
        "buffered_topics": "[]",
    }
    scan.metadata["hc_teleop.x1l_action_completion"] = {
        "synthesized_hold_frames": 0,
        "nan_filled_frames": 0,
        "unfilled_action_frames": 0,
        "synthesize_silent_holds": "false",
    }

    n100 = int(dur_s * 100) + 1
    stamps_100 = [t0_ns + i * 10_000_000 for i in range(n100)]
    n30 = int(dur_s * 30) + 1
    stamps_30 = [t0_ns + int(round(i * (1e9 / 30.0))) for i in range(n30)]

    def add_topic(topic: str, schema: str, stamps: list[int]) -> None:
        scan.msg_counts[topic] = len(stamps)
        scan.channel_schemas[topic] = schema
        scan.hdr_stamps[topic] = list(stamps)
        scan.log_stamps[topic] = list(stamps)

    for topic, schema in CORE_BODY_TOPICS.items():
        add_topic(topic, schema, stamps_100)

    scan.joint_names_seen["/observation/joint_states"][body_joints] = n100
    scan.joint_names_seen["/action/joint_states"][body_joints] = n100
    scan.joint_frame_ids["/action/joint_states"][""] = n100
    for i, ts in enumerate(stamps_100):
        pos = [0.05 * (i / max(1, n100 - 1)) for _ in body_joints]
        scan.obs_joint_ts.append(ts)
        scan.obs_joint_pos.append(pos)
        scan.act_joint_ts.append(ts)
        scan.act_joint_pos.append(pos)

    for side in hands:
        topic = HAND_ACTION_TOPIC_BY_SIDE[side]
        add_topic(topic, "sensor_msgs/msg/JointState", stamps_100)
        joints = RIGHT_HAND_JOINTS if side == "right" else LEFT_HAND_JOINTS
        scan.joint_names_seen[topic][(*joints, "gripper_bin")] = n100
        scan.hand_bin_values[topic]["0.0"] = n100

    if hand_obs_sides:
        add_topic(HAND_OBS_TOPIC, "sensor_msgs/msg/JointState", stamps_30)
        obs_names: tuple[str, ...] = ()
        if "right" in hand_obs_sides:
            obs_names += RIGHT_HAND_JOINTS
        if "left" in hand_obs_sides:
            obs_names += LEFT_HAND_JOINTS
        if flip_hand_layout_mid_episode:
            scan.joint_names_seen[HAND_OBS_TOPIC][RIGHT_HAND_JOINTS + LEFT_HAND_JOINTS] = n30 // 2
            scan.joint_names_seen[HAND_OBS_TOPIC][LEFT_HAND_JOINTS] = n30 - (n30 // 2)
        else:
            scan.joint_names_seen[HAND_OBS_TOPIC][obs_names] = n30

    videos = []
    for cam in cameras:
        for topic, schema in CAMERA_MODULE_TOPICS[cam].items():
            if topic.endswith("/compressed"):
                add_topic(topic, schema, stamps_30)
                scan.video_ref_indices[topic] = list(range(n30))
                dims = (640, 400) if cam == "head" else (640, 480)
                scan.video_ref_dims[topic].add(dims)
                videos.append(
                    {
                        "topic": topic,
                        "path": f"videos/{cam}_{'depth' if 'depth' in topic else 'color'}.mp4",
                        "kind": "depth" if "depth" in topic else "rgb",
                        "frame_count": n30,
                    }
                )
            else:
                add_topic(topic, schema, stamps_100)
                if topic.endswith("/camera_info"):
                    dims = (640, 400) if cam == "head" else (640, 480)
                    scan.camera_info_dims[topic].add(dims)

    session_json = {"schema_version": "hc-topic-video/v1", "videos": videos}
    return scan, session_json


def _run_qc_on_synthetic(
    tmp_path: Path,
    scan: RecordingScan,
    session_json: dict,
    *,
    profile: str = "auto",
    cameras: str = "auto",
    hands: str = "auto",
    hand_feedback: str = "auto",
) -> dict:
    bundle = tmp_path / "bundle"
    bundle.mkdir(exist_ok=True)
    mcap_path = bundle / "raw.mcap"
    mcap_path.write_bytes(b"fake-mcap")
    (bundle / "session.json").write_text(json.dumps(session_json), encoding="utf-8")
    (bundle / "manifest.json").write_text(
        json.dumps({"state": "completed", "committed": []}), encoding="utf-8"
    )
    with patch("tools.diagnostics.qc_recording_gate.read_recording", return_value=scan):
        return run_qc(
            bundle,
            profile=profile,
            cameras=cameras,
            hands=hands,
            hand_feedback=hand_feedback,
            verify_sha256=False,
            verify_videos=False,
        )


def test_standard_x1_single_head_camera_passes_without_wrist_cameras(tmp_path):
    """Regression: --profile x1 must align with x1/middleware.yaml (head camera only, 14 topics)."""
    scan, sess_json = _make_synthetic_scan(
        profile="x1",
        cameras=("head",),
        hands=("left", "right"),
        hand_obs_sides=(),
    )
    rep = _run_qc_on_synthetic(tmp_path, scan, sess_json, profile="x1")
    assert rep["verdict"] == "PASS", rep["failures"]
    assert rep["hardware_spec"]["source"] == "profile_middleware_yaml"
    assert rep["hardware_spec"]["enabled_cameras"] == ["head"]
    assert rep["hardware_spec"]["disabled_cameras"] == ["left_wrist", "right_wrist"]
    assert rep["gates"]["2_topic_completeness"]["details"]["required_count"] == 14
    txt = format_report(rep)
    assert "cameras=head" in txt


def test_full_x1l_three_cameras_dual_hand_passes(tmp_path):
    scan, sess_json = _make_synthetic_scan(
        profile="x1l",
        cameras=("head", "left_wrist", "right_wrist"),
        hands=("left", "right"),
        hand_obs_sides=("left", "right"),
    )
    rep = _run_qc_on_synthetic(tmp_path, scan, sess_json, profile="x1l")
    assert rep["verdict"] == "PASS", rep["failures"]
    assert rep["gates"]["2_topic_completeness"]["details"]["required_count"] == 23
    assert rep["gates"]["4_numeric_and_schema"]["details"]["hand_obs_joint_count"] == 20


def test_single_left_hand_10dof_passes_when_declared_in_session_or_cli(tmp_path):
    """Single-hand 10-DOF feedback (zero NaN) passes when declared via session metadata or --hands left."""
    scan, sess_json = _make_synthetic_scan(
        profile="x1l",
        cameras=("head",),
        hands=("left",),
        hand_obs_sides=("left",),
        session_meta_extra={
            "enabled_cameras": json.dumps(["head"]),
            "enabled_hands": json.dumps(["left"]),
            "hand_feedback_recorded": "true",
        },
    )
    rep = _run_qc_on_synthetic(tmp_path, scan, sess_json, profile="x1l")
    assert rep["verdict"] == "PASS", rep["failures"]
    assert rep["hardware_spec"]["source"] == "session_metadata"
    assert rep["hardware_spec"]["enabled_hands"] == ["left"]
    assert rep["gates"]["4_numeric_and_schema"]["details"]["hand_obs_joint_count"] == 10

    # Strict production CLI override requiring both hands + 3 cameras MUST fail this partial recording.
    rep_strict = _run_qc_on_synthetic(
        tmp_path,
        scan,
        sess_json,
        profile="x1l",
        cameras="head,left_wrist,right_wrist",
        hands="both",
    )
    assert rep_strict["verdict"] == "FAIL"
    assert any("left_wrist" in f for f in rep_strict["failures"])
    assert any("right_hand" in f or "20-DOF" in f for f in rep_strict["failures"])


def test_no_hands_no_wrist_cameras_passes_with_explicit_contract(tmp_path):
    scan, sess_json = _make_synthetic_scan(
        profile="x1",
        cameras=("head",),
        hands=(),
        hand_obs_sides=(),
    )
    rep = _run_qc_on_synthetic(
        tmp_path, scan, sess_json, profile="x1", cameras="head", hands="none", hand_feedback="none"
    )
    assert rep["verdict"] == "PASS", rep["failures"]
    assert rep["hardware_spec"]["enabled_hands"] == []
    assert rep["gates"]["2_topic_completeness"]["details"]["required_count"] == 12


def test_mid_episode_hand_layout_drop_fails_gate4(tmp_path):
    scan, sess_json = _make_synthetic_scan(
        profile="x1l",
        cameras=("head", "left_wrist", "right_wrist"),
        hands=("left", "right"),
        hand_obs_sides=("left", "right"),
        flip_hand_layout_mid_episode=True,
    )
    rep = _run_qc_on_synthetic(tmp_path, scan, sess_json, profile="x1l")
    assert rep["verdict"] == "FAIL"
    assert any("layout changed mid-recording" in f for f in rep["failures"])


def test_load_session_profile_metadata_emits_recording_contract():
    x1_cfg = yaml.safe_load((ROOT / "adapters/robots/x1/middleware.yaml").read_text(encoding="utf-8"))
    x1_cfg["robot_profiles"] = {"active": "x1"}
    x1_meta = load_session_profile_metadata(x1_cfg, ROOT / "middleware")
    assert json.loads(x1_meta["enabled_cameras"]) == ["head"]
    assert json.loads(x1_meta["enabled_hands"]) == ["left", "right"]
    assert x1_meta["hand_feedback_recorded"] == "false"
    assert len(json.loads(x1_meta["expected_record_topics"])) == 14

    x1l_cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text(encoding="utf-8"))
    x1l_cfg["robot_profiles"] = {"active": "x1l"}
    x1l_cfg.setdefault("ros", {}).setdefault("recording", {})["record_hands"] = "left"
    x1l_meta = load_session_profile_metadata(x1l_cfg, ROOT / "middleware")
    assert json.loads(x1l_meta["enabled_cameras"]) == ["head", "left_wrist", "right_wrist"]
    # `record_hands` only filters LeRobot export; raw MCAP contract stays ["left", "right"]
    assert json.loads(x1l_meta["enabled_hands"]) == ["left", "right"]
    assert x1l_meta["lerobot_record_hands"] == "left"
    assert x1l_meta["hand_feedback_recorded"] == "true"

    # Disabling the right-hand subscription in ros.subscriptions DOES narrow enabled_hands to ["left"]
    for sub in x1l_cfg.get("ros", {}).get("subscriptions", []):
        if isinstance(sub, dict) and sub.get("topic") == "/action/right_hand/joint_states":
            sub["enabled"] = False
    x1l_left_only = load_session_profile_metadata(x1l_cfg, ROOT / "middleware")
    assert json.loads(x1l_left_only["enabled_hands"]) == ["left"]


def test_resolve_hardware_spec_enforces_core_body_floor():
    spec = resolve_hardware_spec(
        {"hc_teleop.session": {"expected_record_topics": json.dumps({"/observation/cameras/head/color/compressed": "sensor_msgs/msg/CompressedImage"})}},
        "x1",
        project_root=ROOT,
    )
    for topic in CORE_BODY_TOPICS:
        assert topic in spec.required_topics
