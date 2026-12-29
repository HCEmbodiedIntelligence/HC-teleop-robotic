"""Required topics, atomic hardware modules, and joint layouts for X1 and X1L."""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

import yaml

VIDEO_ENCODING = "hc-topic-video/v1"

X1L_JOINTS: tuple[str, ...] = (
    *(f"Joint{i}_R" for i in range(1, 8)),
    *(f"Joint{i}_L" for i in range(1, 8)),
    "JGJ_Joint",
    "QGJ_Joint",
    "YGJ_Joint",
    "QG_Joint",
)

X1_JOINTS: tuple[str, ...] = (
    *(f"Joint{i}_R" for i in range(1, 8)),
    *(f"Joint{i}_L" for i in range(1, 8)),
    "leg_1",
    "leg_2",
    "zhi",
)

RIGHT_HAND_JOINTS: tuple[str, ...] = (
    "R_thumb_roll_joint",
    "R_thumb_abad_joint",
    "R_thumb_mcp_joint",
    "R_index_abad_joint",
    "R_index_pip_joint",
    "R_middle_pip_joint",
    "R_ring_abad_joint",
    "R_ring_pip_joint",
    "R_pinky_abad_joint",
    "R_pinky_pip_joint",
)

LEFT_HAND_JOINTS: tuple[str, ...] = (
    "L_thumb_roll_joint",
    "L_thumb_abad_joint",
    "L_thumb_mcp_joint",
    "L_index_abad_joint",
    "L_index_pip_joint",
    "L_middle_pip_joint",
    "L_ring_abad_joint",
    "L_ring_pip_joint",
    "L_pinky_abad_joint",
    "L_pinky_pip_joint",
)

ALL_CAMERAS: tuple[str, ...] = ("head", "left_wrist", "right_wrist")
ALL_HANDS: tuple[str, ...] = ("left", "right")

CORE_BODY_TOPICS: dict[str, str] = {
    "/observation/joint_states": "sensor_msgs/msg/JointState",
    "/observation/left_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/observation/right_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/observation/left_arm/twist": "geometry_msgs/msg/TwistStamped",
    "/observation/right_arm/twist": "geometry_msgs/msg/TwistStamped",
    "/action/left_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/action/right_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/action/joint_states": "sensor_msgs/msg/JointState",
}

HAND_ACTION_TOPIC_BY_SIDE: dict[str, str] = {
    "left": "/action/left_hand/joint_states",
    "right": "/action/right_hand/joint_states",
}
HAND_JOINTS_BY_SIDE: dict[str, tuple[str, ...]] = {
    "left": LEFT_HAND_JOINTS,
    "right": RIGHT_HAND_JOINTS,
}

CAMERA_MODULE_TOPICS: dict[str, dict[str, str]] = {
    cam: {
        f"/observation/cameras/{cam}/color/compressed": "sensor_msgs/msg/CompressedImage",
        f"/observation/cameras/{cam}/depth/compressed": "sensor_msgs/msg/CompressedImage",
        f"/observation/cameras/{cam}/camera_info": "sensor_msgs/msg/CameraInfo",
        f"/observation/cameras/{cam}/extrinsics": "geometry_msgs/msg/TransformStamped",
    }
    for cam in ALL_CAMERAS
}

CAMERA_VIDEO_TOPICS_BY_CAM: dict[str, tuple[str, str]] = {
    cam: (
        f"/observation/cameras/{cam}/color/compressed",
        f"/observation/cameras/{cam}/depth/compressed",
    )
    for cam in ALL_CAMERAS
}

ALL_OPTIONAL_CAMERA_TOPICS: frozenset[str] = frozenset(
    topic for mapping in CAMERA_MODULE_TOPICS.values() for topic in mapping
)
ALL_OPTIONAL_HAND_TOPICS: frozenset[str] = frozenset(
    (*HAND_ACTION_TOPIC_BY_SIDE.values(), "/observation/hands/joint_states")
)

BASE_REQUIRED_TOPICS: dict[str, str] = {
    **CORE_BODY_TOPICS,
    "/action/right_hand/joint_states": "sensor_msgs/msg/JointState",
    "/action/left_hand/joint_states": "sensor_msgs/msg/JointState",
    **CAMERA_MODULE_TOPICS["head"],
    **CAMERA_MODULE_TOPICS["left_wrist"],
    **CAMERA_MODULE_TOPICS["right_wrist"],
}

X1_DEFAULT_TOPICS: dict[str, str] = {
    **CORE_BODY_TOPICS,
    "/action/right_hand/joint_states": "sensor_msgs/msg/JointState",
    "/action/left_hand/joint_states": "sensor_msgs/msg/JointState",
    **CAMERA_MODULE_TOPICS["head"],
}

X1L_REQUIRED_TOPICS: dict[str, str] = {
    **BASE_REQUIRED_TOPICS,
    "/observation/hands/joint_states": "sensor_msgs/msg/JointState",
}

HEAD_COLOR_TOPIC = "/observation/cameras/head/color/compressed"
CAMERA_TOPICS: tuple[str, ...] = (
    "/observation/cameras/head/color/compressed",
    "/observation/cameras/head/depth/compressed",
    "/observation/cameras/left_wrist/color/compressed",
    "/observation/cameras/left_wrist/depth/compressed",
    "/observation/cameras/right_wrist/color/compressed",
    "/observation/cameras/right_wrist/depth/compressed",
)
CAMERA_INFO_FOR_COLOR: dict[str, str] = {
    "/observation/cameras/head/color/compressed": "/observation/cameras/head/camera_info",
    "/observation/cameras/left_wrist/color/compressed": "/observation/cameras/left_wrist/camera_info",
    "/observation/cameras/right_wrist/color/compressed": "/observation/cameras/right_wrist/camera_info",
}
CAMERA_INFO_FOR_DEPTH: dict[str, str] = {
    "/observation/cameras/head/depth/compressed": "/observation/cameras/head/camera_info",
    "/observation/cameras/left_wrist/depth/compressed": "/observation/cameras/left_wrist/camera_info",
    "/observation/cameras/right_wrist/depth/compressed": "/observation/cameras/right_wrist/camera_info",
}

CORE_100HZ_TOPICS: frozenset[str] = frozenset(CORE_BODY_TOPICS.keys())
HAND_ACTION_TOPICS: frozenset[str] = frozenset(HAND_ACTION_TOPIC_BY_SIDE.values())
HAND_OBS_TOPIC = "/observation/hands/joint_states"
CAMERA_META_TOPICS: frozenset[str] = frozenset(
    {
        "/observation/cameras/head/camera_info",
        "/observation/cameras/head/extrinsics",
        "/observation/cameras/left_wrist/camera_info",
        "/observation/cameras/left_wrist/extrinsics",
        "/observation/cameras/right_wrist/camera_info",
        "/observation/cameras/right_wrist/extrinsics",
    }
)


@dataclass(frozen=True)
class QcHardwareSpec:
    profile: str
    spec_source: str
    required_topics: dict[str, str]
    enabled_cameras: tuple[str, ...]
    disabled_cameras: tuple[str, ...]
    video_topics: tuple[str, ...]
    enabled_hands: tuple[str, ...]
    disabled_hands: tuple[str, ...]
    hand_feedback_required: bool
    reference_camera_topic: str


def parse_cameras_arg(value: str | None) -> tuple[str, ...] | None:
    raw = str(value or "auto").strip().lower()
    if raw in ("", "auto"):
        return None
    if raw == "none":
        return ()
    parts = [p.strip() for p in raw.split(",") if p.strip()]
    unknown = [p for p in parts if p not in ALL_CAMERAS]
    if unknown:
        raise ValueError(
            f"Unsupported camera(s) in --cameras={value!r}: {unknown}; expected subset of {list(ALL_CAMERAS)} or 'none'/'auto'"
        )
    return tuple(cam for cam in ALL_CAMERAS if cam in parts)


def parse_hands_arg(value: str | None) -> tuple[str, ...] | None:
    raw = str(value or "auto").strip().lower()
    if raw in ("", "auto"):
        return None
    if raw == "both":
        return ALL_HANDS
    if raw == "none":
        return ()
    parts = [p.strip().removesuffix("_hand") for p in raw.split(",") if p.strip()]
    unknown = [p for p in parts if p not in ALL_HANDS]
    if unknown:
        raise ValueError(
            f"Unsupported hand spec --hands={value!r}: {unknown}; expected auto|both|left|right|none"
        )
    return tuple(side for side in ALL_HANDS if side in parts)


def load_middleware_record_topics(yaml_path: Path) -> dict[str, str]:
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    subs = (data.get("ros") or {}).get("subscriptions") or []
    topics: dict[str, str] = {}
    for item in subs:
        if not isinstance(item, dict) or not item.get("enabled", True):
            continue
        if "record" not in (item.get("outputs") or []):
            continue
        topic = str(item.get("topic") or "").strip()
        msg_type = str(item.get("type") or "").strip()
        if topic and msg_type:
            topics[topic] = msg_type
    return topics


def _parse_json_list(raw: Any, allowed: tuple[str, ...]) -> tuple[str, ...] | None:
    if raw is None or raw == "":
        return None
    try:
        parsed = json.loads(raw) if isinstance(raw, str) else raw
    except (TypeError, ValueError):
        return None
    if not isinstance(parsed, list):
        return None
    cleaned = [str(v).strip().lower() for v in parsed]
    return tuple(item for item in allowed if item in cleaned)


def _parse_json_topics(raw: Any) -> dict[str, str] | None:
    if not raw:
        return None
    try:
        parsed = json.loads(raw) if isinstance(raw, str) else raw
    except (TypeError, ValueError):
        return None
    if not isinstance(parsed, dict):
        return None
    out = {
        str(k).strip(): str(v).strip()
        for k, v in parsed.items()
        if str(k).strip() and str(v).strip()
    }
    return out or None


def resolve_hardware_spec(
    scan_metadata: dict[str, dict[str, Any]],
    resolved_profile: str,
    *,
    cameras: str = "auto",
    hands: str = "auto",
    hand_feedback: str = "auto",
    middleware_config: Path | None = None,
    project_root: Path | None = None,
) -> QcHardwareSpec:
    """Resolve expected topics, cameras, and hand modules with 3-tier precedence.

    1. Explicit CLI overrides (--middleware-config, --cameras, --hands, --hand-feedback)
    2. Self-describing session metadata embedded in hc_teleop.session
    3. Profile adapters/robots/<profile>/middleware.yaml (falls back to built-in default)
    Always enforces CORE_BODY_TOPICS as an irreducible baseline floor.
    """
    profile = str(resolved_profile or "x1l").lower()
    root = project_root or Path(__file__).resolve().parents[3]
    sess_meta = (scan_metadata or {}).get("hc_teleop.session") or {}

    base_topics: dict[str, str] | None = None
    spec_source = "builtin_default"
    meta_cameras: tuple[str, ...] | None = None
    meta_hands: tuple[str, ...] | None = None
    meta_hand_obs: bool | None = None

    if middleware_config is not None:
        base_topics = load_middleware_record_topics(Path(middleware_config))
        spec_source = "middleware_config"
    else:
        meta_topics = _parse_json_topics(sess_meta.get("expected_record_topics"))
        meta_cameras = _parse_json_list(sess_meta.get("enabled_cameras"), ALL_CAMERAS)
        meta_hands = _parse_json_list(sess_meta.get("enabled_hands"), ALL_HANDS)
        raw_hfb = sess_meta.get("hand_feedback_recorded")
        if raw_hfb is not None and str(raw_hfb).strip() != "":
            meta_hand_obs = str(raw_hfb).strip().lower() in ("true", "1", "yes")
        if meta_topics is not None or meta_cameras is not None or meta_hands is not None:
            base_topics = meta_topics
            spec_source = "session_metadata"

    if base_topics is None:
        profile_yaml = root / "adapters" / "robots" / profile / "middleware.yaml"
        if profile_yaml.is_file():
            loaded = load_middleware_record_topics(profile_yaml)
            if loaded:
                base_topics = loaded
                if spec_source == "builtin_default":
                    spec_source = "profile_middleware_yaml"
    if base_topics is None:
        base_topics = dict(X1L_REQUIRED_TOPICS if profile == "x1l" else X1_DEFAULT_TOPICS)

    enabled_cameras = (
        meta_cameras
        if meta_cameras is not None
        else tuple(
            cam
            for cam in ALL_CAMERAS
            if f"/observation/cameras/{cam}/color/compressed" in base_topics
        )
    )
    enabled_hands = (
        meta_hands
        if meta_hands is not None
        else tuple(
            side
            for side in ALL_HANDS
            if HAND_ACTION_TOPIC_BY_SIDE[side] in base_topics
        )
    )
    hand_feedback_required = (
        meta_hand_obs
        if meta_hand_obs is not None
        else (HAND_OBS_TOPIC in base_topics and bool(enabled_hands))
    )

    cli_cameras = parse_cameras_arg(cameras)
    cli_hands = parse_hands_arg(hands)
    hf_raw = str(hand_feedback or "auto").strip().lower()
    if hf_raw not in ("auto", "required", "none"):
        raise ValueError(
            f"Unsupported --hand-feedback={hand_feedback!r}; expected auto|required|none"
        )

    cli_overridden = False
    if cli_cameras is not None:
        enabled_cameras = cli_cameras
        cli_overridden = True
    if cli_hands is not None:
        enabled_hands = cli_hands
        if not enabled_hands:
            hand_feedback_required = False
        cli_overridden = True
    if hf_raw == "required":
        hand_feedback_required = True
        cli_overridden = True
    elif hf_raw == "none":
        hand_feedback_required = False
        cli_overridden = True

    if cli_overridden and spec_source != "cli":
        spec_source = f"cli+{spec_source}"

    # Rebuild required_topics cleanly from irreducible core + active atomic modules + extra non-module topics
    required_topics: dict[str, str] = dict(CORE_BODY_TOPICS)
    for topic, msg_type in base_topics.items():
        if topic in ALL_OPTIONAL_CAMERA_TOPICS or topic in ALL_OPTIONAL_HAND_TOPICS:
            continue
        required_topics.setdefault(topic, msg_type)

    for side in enabled_hands:
        required_topics[HAND_ACTION_TOPIC_BY_SIDE[side]] = "sensor_msgs/msg/JointState"
    if hand_feedback_required:
        required_topics[HAND_OBS_TOPIC] = "sensor_msgs/msg/JointState"
    for cam in enabled_cameras:
        required_topics.update(CAMERA_MODULE_TOPICS[cam])

    video_topics = tuple(
        topic
        for cam in enabled_cameras
        for topic in CAMERA_VIDEO_TOPICS_BY_CAM[cam]
        if topic in required_topics
    )
    if HEAD_COLOR_TOPIC in required_topics:
        ref_cam_topic = HEAD_COLOR_TOPIC
    else:
        color_candidates = [t for t in video_topics if "/color/" in t]
        ref_cam_topic = color_candidates[0] if color_candidates else ""

    return QcHardwareSpec(
        profile=profile,
        spec_source=spec_source,
        required_topics=required_topics,
        enabled_cameras=enabled_cameras,
        disabled_cameras=tuple(c for c in ALL_CAMERAS if c not in enabled_cameras),
        video_topics=video_topics,
        enabled_hands=enabled_hands,
        disabled_hands=tuple(h for h in ALL_HANDS if h not in enabled_hands),
        hand_feedback_required=hand_feedback_required,
        reference_camera_topic=ref_cam_topic,
    )
