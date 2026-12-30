"""加载运行时会话所需的机器人 Profile 元数据。"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

import yaml

from adapters.core.runtime_config import unified_profile
from ..recording.recording_grips import hand_selection, hand_selection_label
from ..recording.x1_recording import X1_JOINT_CONTRACT_KEY, native_joint_contract
from .robot_api import RobotApiProfile, selected_profile

_KNOWN_CAMERA_IDS = ("head", "left_wrist", "right_wrist")


def _extract_recording_contract_metadata(config: dict[str, Any]) -> dict[str, str]:
    ros_cfg = config.get("ros") if isinstance(config, dict) else None
    if not isinstance(ros_cfg, dict):
        return {}
    subs = ros_cfg.get("subscriptions") or []
    expected_topics: dict[str, str] = {}
    for item in subs:
        if not isinstance(item, dict) or not item.get("enabled", True):
            continue
        outputs = item.get("outputs") or []
        if "record" not in outputs:
            continue
        topic = str(item.get("topic") or "").strip()
        msg_type = str(item.get("type") or "").strip()
        if topic and msg_type:
            expected_topics[topic] = msg_type
    if not expected_topics:
        return {}

    enabled_cameras = [
        cam
        for cam in _KNOWN_CAMERA_IDS
        if f"/observation/cameras/{cam}/color/compressed" in expected_topics
    ]
    # `enabled_hands` describes the actual raw MCAP ROS topic contract (`expected_topics`),
    # NOT `ros.recording.record_hands` (which only filters downstream LeRobot export and
    # never prunes raw hand topics or X1L's 20-DOF `/observation/hands/joint_states`).
    enabled_hands: list[str] = []
    if "/action/left_hand/joint_states" in expected_topics:
        enabled_hands.append("left")
    if "/action/right_hand/joint_states" in expected_topics:
        enabled_hands.append("right")

    lerobot_hands: str | None = None
    rec_cfg = ros_cfg.get("recording")
    if isinstance(rec_cfg, dict) and rec_cfg.get("record_hands") is not None:
        try:
            lerobot_hands = hand_selection_label(hand_selection(rec_cfg.get("record_hands")))
        except ValueError:
            lerobot_hands = None

    hand_feedback = "/observation/hands/joint_states" in expected_topics and bool(enabled_hands)
    result = {
        "expected_record_topics": json.dumps(
            expected_topics, ensure_ascii=False, separators=(",", ":")
        ),
        "enabled_cameras": json.dumps(
            enabled_cameras, ensure_ascii=False, separators=(",", ":")
        ),
        "enabled_hands": json.dumps(
            enabled_hands, ensure_ascii=False, separators=(",", ":")
        ),
        "hand_feedback_recorded": "true" if hand_feedback else "false",
    }
    if lerobot_hands is not None:
        result["lerobot_record_hands"] = lerobot_hands
    return result


def load_session_profile_metadata(
    config: dict[str, Any], config_dir: Path
) -> dict[str, str]:
    """描述当前运行时启动时实际选中的机器人 Profile 元数据。"""
    profile_config = config.get("robot_profiles", {})
    profile_id = str(
        os.environ.get("HC_ROBOT_NAME") or profile_config.get("active", "")
    ).strip()
    if not profile_id:
        return {}

    metadata: dict[str, str] = {
        "profile_id": profile_id,
        "profile_display_name": profile_id,
        "robot_name": profile_id,
        "controller_config": "",
        "free_joints": "[]",
        "ros_domain_id": str(config.get("ros", {}).get("domain_id", 14)),
    }
    profile_dir = selected_profile(config, config_dir)
    try:
        profile = (
            yaml.safe_load((profile_dir / "profile.yaml").read_text(encoding="utf-8"))
            or {}
        )
        metadata["profile_display_name"] = str(profile.get("display_name") or profile_id)
        metadata["robot_name"] = str(profile.get("robot_name") or profile_id)
        controller_name = str(profile.get("primary_config") or "controller_v23.yml")
        metadata["controller_config"] = controller_name
        controller = (
            yaml.safe_load((profile_dir / controller_name).read_text(encoding="utf-8"))
            or {}
        )
        free_joints = controller.get("model", {}).get("free_joints", [])
        if isinstance(free_joints, list):
            metadata["free_joints"] = json.dumps(
                [str(name) for name in free_joints],
                ensure_ascii=False,
                separators=(",", ":"),
            )
    except (OSError, TypeError, yaml.YAMLError):
        pass
    if unified_profile(profile_dir):
        api = RobotApiProfile(profile_dir)
        metadata.update(
            robot_api_schema="hc-robot-api/v1",
            robot_api_revision=api.revision,
            robot_api_info=json.dumps(api.describe_motion(config.get('ros')), separators=(",", ":")),
            free_joints=json.dumps([j["public_name"] for j in api.joints.values()]),
        )
    elif (profile_dir / "robot_api.yaml").is_file():
        # Existing v23 recordings and replay continue to use model joint names.
        api = RobotApiProfile(profile_dir)
        info = api.describe_servo_j(config.get("ros"))
        metadata["robot_api_info"] = json.dumps(info, separators=(",", ":"))
        if profile_id == "x1":
            metadata[X1_JOINT_CONTRACT_KEY] = json.dumps(
                native_joint_contract(api.teleop), separators=(",", ":")
            )
    metadata.update(_extract_recording_contract_metadata(config))
    return metadata

