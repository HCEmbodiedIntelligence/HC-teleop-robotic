"""Required topics and joint layouts for X1 and X1L."""
from __future__ import annotations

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

BASE_REQUIRED_TOPICS: dict[str, str] = {
    "/observation/joint_states": "sensor_msgs/msg/JointState",
    "/observation/left_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/observation/right_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/observation/left_arm/twist": "geometry_msgs/msg/TwistStamped",
    "/observation/right_arm/twist": "geometry_msgs/msg/TwistStamped",
    "/action/left_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/action/right_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/action/joint_states": "sensor_msgs/msg/JointState",
    "/action/right_hand/joint_states": "sensor_msgs/msg/JointState",
    "/action/left_hand/joint_states": "sensor_msgs/msg/JointState",
    "/observation/cameras/head/color/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/head/depth/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/head/camera_info": "sensor_msgs/msg/CameraInfo",
    "/observation/cameras/head/extrinsics": "geometry_msgs/msg/TransformStamped",
    "/observation/cameras/left_wrist/color/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/left_wrist/depth/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/left_wrist/camera_info": "sensor_msgs/msg/CameraInfo",
    "/observation/cameras/left_wrist/extrinsics": "geometry_msgs/msg/TransformStamped",
    "/observation/cameras/right_wrist/color/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/right_wrist/depth/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/right_wrist/camera_info": "sensor_msgs/msg/CameraInfo",
    "/observation/cameras/right_wrist/extrinsics": "geometry_msgs/msg/TransformStamped",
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

CORE_100HZ_TOPICS: frozenset[str] = frozenset(
    {
        "/observation/joint_states",
        "/action/joint_states",
        "/observation/left_arm/pose",
        "/observation/right_arm/pose",
        "/observation/left_arm/twist",
        "/observation/right_arm/twist",
        "/action/left_arm/pose",
        "/action/right_arm/pose",
    }
)
HAND_ACTION_TOPICS: frozenset[str] = frozenset(
    {
        "/action/left_hand/joint_states",
        "/action/right_hand/joint_states",
    }
)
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
