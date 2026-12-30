"""Verify X1 and X1L MCAP recording spec alignment across config, kinematics, and control."""
from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import math
import time

import numpy as np
import pytest
import yaml

pytest.importorskip("sensor_msgs.msg")
from builtin_interfaces.msg import Time
from sensor_msgs.msg import JointState

from middleware.core.control.legacy_control import LegacyTopicControl
from middleware.core.control.ros_bridge import RosBridge
from middleware.core.recording.arm_kinematics import (
    UrdfArmKinematics,
    load_arm_kinematics_config,
)
from middleware.core.recording.dataset_topics import DatasetTopics, load_joint_groups
from middleware.core.recording.ros_recording_executor import recording_subscriptions

ROOT = Path(__file__).resolve().parents[1]

EXPECTED_22_TOPICS = {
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


class _Pub:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)

    def get_subscription_count(self) -> int:
        return 1


class _Node:
    def __init__(self) -> None:
        self.subs = {}

    def create_publisher(self, *args):
        return _Pub()

    def create_subscription(self, cls, topic, callback, qos):
        self.subs[topic] = callback
        return topic, callback

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=100)))


@pytest.mark.parametrize("profile_name", ["x1", "x1l"])
def test_middleware_recording_subscriptions_match_22_spec_topics(profile_name):
    middleware_cfg = yaml.safe_load(
        (ROOT / "adapters/robots" / profile_name / "middleware.yaml").read_text()
    )
    arm_teleop_cfg = yaml.safe_load(
        (ROOT / "adapters/robots" / profile_name / "arm_teleop.yaml").read_text()
    )
    assert arm_teleop_cfg["grippers"]["include_sim_joints"] is False
    assert arm_teleop_cfg["grippers"].get("hand_command_mode") != "gripper"
    for side in ("left", "right"):
        assert arm_teleop_cfg["grippers"][side]["binary_state_joint"] == "gripper_bin"

    subs_by_topic = {item["topic"]: item for item in middleware_cfg["ros"]["subscriptions"]}
    hands_sub = subs_by_topic["/observation/hands/joint_states"]
    if profile_name == "x1l":
        assert hands_sub["enabled"] is True
        assert hands_sub["outputs"] == ["websocket", "record"]
        expected_topics = {
            **EXPECTED_22_TOPICS,
            "/observation/hands/joint_states": "sensor_msgs/msg/JointState",
        }
    else:
        assert hands_sub["enabled"] is False
        # Standard X1 only ships with the head RGBD camera; wrist camera topics stay disabled by default.
        expected_topics = {
            topic: mtype
            for topic, mtype in EXPECTED_22_TOPICS.items()
            if not topic.startswith(
                (
                    "/observation/cameras/left_wrist/",
                    "/observation/cameras/right_wrist/",
                )
            )
        }
        assert len(expected_topics) == 14

    selected = recording_subscriptions(middleware_cfg["ros"])
    actual = {item["topic"]: item["type"] for item in selected}
    assert actual == expected_topics

    # Even with runtime servo_j/robot_api injection fields populated, non-spec motion topics stay excluded.
    ros_with_public = {
        **middleware_cfg["ros"],
        "servo_j_profile": str(ROOT / "adapters/robots" / profile_name),
        "robot_api_profile": str(ROOT / "adapters/robots" / profile_name),
        "grip_targets": "/status/motion/grip_targets",
        "grip_states": "/status/motion/grip_states",
        "public_servo_recording_topics": {
            "/control/motion/whole_body/servo_j": "sensor_msgs/msg/JointState",
            "/control/motion/left_arm/servo_j": "sensor_msgs/msg/JointState",
            "/control/motion/right_arm/servo_j": "sensor_msgs/msg/JointState",
            "/control/motion/left_hand/servo_j": "sensor_msgs/msg/JointState",
            "/control/motion/right_hand/servo_j": "sensor_msgs/msg/JointState",
        },
    }
    actual_with_public = {item["topic"]: item["type"] for item in recording_subscriptions(ros_with_public)}
    assert actual_with_public == expected_topics

    # Dashboard topics must remain websocket-only and never enter MCAP recording.
    by_topic = {item["topic"]: item for item in middleware_cfg["ros"]["subscriptions"]}
    for status_topic in ("/status/base", "/status/hardware/ready", "/status/teleop"):
        assert by_topic[status_topic]["enabled"] is True
        assert by_topic[status_topic]["outputs"] == ["websocket"]

    # Standard non-spec topics stay monitored (enabled + websocket-only, unchecked in Table 1).
    for topic in (
        "/action/base/command",
        "/vrdata",
        "/control/solver/joint_targets",
        "/control/solver/ee_targets",
        "/action/ee_poses",
        "/observation/ee_poses",
    ):
        assert by_topic[topic]["enabled"] is True
        assert by_topic[topic]["outputs"] == ["websocket"]
        assert topic not in actual

    # Controllable/observable non-spec topics stay in catalogue unchecked (enabled:false + websocket/record).
    for topic in (
        "/action/base/velocity",
        "/observation/waist/joint_states",
        "/action/waist/joint_states",
        "/observation/left_arm/joint_states",
        "/observation/right_arm/joint_states",
        "/action/left_arm/joint_states",
        "/action/right_arm/joint_states",
        *(("/observation/hands/joint_states",) if profile_name == "x1" else ()),
        "/observation/head/pose",
        "/action/head/pose",
        "/observation/headset/pose",
        "/control/joint_cmd",
        "/control/vr/joint_states",
        "/observation/ee_wrenches",
    ):
        assert by_topic[topic]["enabled"] is False
        assert "websocket" in by_topic[topic]["outputs"]
        assert "record" in by_topic[topic]["outputs"]
        assert topic not in actual

    # Controllable topics across base, waist, arms, hands, head, and control all expose websocket monitoring.
    for topic in (
        "/status/base",
        "/action/base/command",
        "/action/base/velocity",
        "/observation/waist/joint_states",
        "/action/waist/joint_states",
        "/observation/left_arm/joint_states",
        "/observation/right_arm/joint_states",
        "/action/left_arm/joint_states",
        "/action/right_arm/joint_states",
        "/observation/hands/joint_states",
        "/action/left_hand/joint_states",
        "/action/right_hand/joint_states",
        "/observation/head/pose",
        "/action/head/pose",
        "/control/joint_cmd",
        "/control/solver/joint_targets",
    ):
        assert "websocket" in by_topic[topic]["outputs"]


def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


@pytest.mark.parametrize("profile_name", ["x1", "x1l"])
def test_urdf_arm_kinematics_fk_and_jacobian_twist_match_numerical_derivative(profile_name):
    teleop = yaml.safe_load(
        (ROOT / "adapters/robots" / profile_name / "arm_teleop.yaml").read_text()
    )
    urdf_path = ROOT / "adapters/robots" / profile_name / teleop["robot"]["urdf_path"]
    kin = UrdfArmKinematics(
        urdf_path,
        "base_link",
        {
            "left": teleop["arms"]["left"]["ee_link"],
            "right": teleop["arms"]["right"]["ee_link"],
        },
    )
    q = {k: float(v) for k, v in teleop["robot"]["initial_joints"].items()}
    dq = {name: 0.1 * ((idx % 3) - 1) for idx, name in enumerate(q)}
    eps = 1e-6
    q_plus = {k: v + eps * dq[k] for k, v in q.items()}
    q_minus = {k: v - eps * dq[k] for k, v in q.items()}

    for side in ("left", "right"):
        (p, quat), (v_lin, w_ang) = kin.fk_and_twist(side, q, dq)
        p_plus, quat_plus = kin.fk(side, q_plus)
        p_minus, quat_minus = kin.fk(side, q_minus)

        v_num = (np.array(p_plus) - np.array(p_minus)) / (2.0 * eps)
        np.testing.assert_allclose(v_lin, v_num, atol=1e-7)

        rot = _quat_to_rot(*quat)
        rot_dot = (_quat_to_rot(*quat_plus) - _quat_to_rot(*quat_minus)) / (2.0 * eps)
        skew_w = rot_dot @ rot.T
        w_num = np.array([skew_w[2, 1], skew_w[0, 2], skew_w[1, 0]])
        np.testing.assert_allclose(w_ang, w_num, atol=1e-7)


def test_dataset_topics_publishes_base_link_arm_pose_and_twist():
    cfg = yaml.safe_load((ROOT / "middleware/config.yaml").read_text())
    cfg["robot_profiles"]["active"] = "x1"
    node = _Node()
    dt = DatasetTopics(
        node,
        {
            "joint_groups": load_joint_groups(cfg, ROOT / "middleware"),
            "arm_kinematics": load_arm_kinematics_config(cfg, ROOT / "middleware"),
        },
    )
    teleop = yaml.safe_load((ROOT / "adapters/robots/x1/arm_teleop.yaml").read_text())
    names = (
        teleop["arms"]["right"]["joint_names"]
        + teleop["arms"]["left"]["joint_names"]
        + teleop["body"]["waist_joint_names"]
    )
    q0 = [float(teleop["robot"]["initial_joints"][n]) for n in names]
    q1 = [v + (0.01 if idx == 0 else 0.0) for idx, v in enumerate(q0)]
    v1 = [0.5 if idx == 0 else 0.0 for idx in range(len(names))]

    m0 = JointState(name=names, position=q0, velocity=[0.0] * len(names))
    m0.header.stamp = Time(sec=1, nanosec=0)
    m1 = JointState(name=names, position=q1, velocity=v1)
    m1.header.stamp = Time(sec=1, nanosec=10_000_000)

    node.subs["/observation/joint_states"](m0)
    node.subs["/observation/joint_states"](m1)
    node.subs["/action/joint_states"](m1)

    for topic in (
        "/observation/left_arm/pose",
        "/observation/right_arm/pose",
        "/action/left_arm/pose",
        "/action/right_arm/pose",
    ):
        assert len(dt.publishers[topic].messages) >= 1
        assert dt.publishers[topic].messages[-1].header.frame_id == "base_link"

    for topic in ("/observation/left_arm/twist", "/observation/right_arm/twist"):
        assert len(dt.publishers[topic].messages) >= 1
        assert dt.publishers[topic].messages[-1].header.frame_id == "base_link"

    right_twist = dt.publishers["/observation/right_arm/twist"].messages[-1].twist
    assert math.isfinite(right_twist.linear.x)
    assert np.linalg.norm([right_twist.angular.x, right_twist.angular.y, right_twist.angular.z]) > 0.1


def test_legacy_control_fingers_with_gripper_bin_isolates_left_and_right():
    wire = []
    node = Mock()
    node.get_clock.return_value.now.side_effect = lambda: SimpleNamespace(
        nanoseconds=time.time_ns()
    )
    node.create_publisher.side_effect = lambda kind, topic, qos: SimpleNamespace(
        publish=lambda msg: wire.append((topic, msg))
    )
    bridge = RosBridge(
        {
            "legacy_control_profile": str(ROOT / "adapters/robots/x1"),
            "intervention": {"automatic_recording": False},
        },
        lambda *a: None,
    )
    bridge._command_callback_group = bridge._telemetry_callback_group = None
    with patch("adapters.core.collision_safety.ModelCollisionGuard") as guard:
        guard.return_value.check.return_value = (True, None, False)
        boundary = LegacyTopicControl(
            node, bridge, node.create_publisher(JointState, "/action/joint_states", 10)
        )
        boundary.collision = guard.return_value
    bridge._boundary = boundary
    owner = bridge.ownership
    for peer in owner.required_peers:
        owner.peer(peer, peer)
    owner.enable()
    owner.input(device_instance="vr", sequence=1, valid=True, gripped=False, stamp_ns=time.time_ns())
    ns = time.time_ns()
    positions = {n: float(boundary.teleop["robot"]["initial_joints"][n]) for n in boundary.feedback_order}
    obs = JointState(name=list(positions), position=list(positions.values()))
    obs.header.stamp.sec, obs.header.stamp.nanosec = divmod(ns, 1_000_000_000)
    obs.velocity = [0.0] * len(obs.name)
    boundary.state(obs)
    bridge.receive_hardware_ready(True)
    owner.start_auto(recording_ready=False, control_ready=bridge.control_ready())
    for _ in range(2):
        for peer in owner.required_peers:
            owner.acknowledge(owner.token, owner.phase, peer, peer)
        owner.advance(control_ready=True, manual_ready=True)
    bridge._command_source = owner.token.source
    bridge._source_cutoff = owner.cutoff_ns * 1e-9
    bridge._command_output_enabled = True

    def make_msg(vals, stamp_ns):
        msg = JointState(name=list(vals), position=list(vals.values()))
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        return msg

    # Both left and right publish 10 physical finger joints + gripper_bin without collision.
    ts = time.time_ns()
    left_vals = dict(zip(boundary.hands["left"], boundary.teleop["grippers"]["left"]["finger_open"]))
    left_vals["gripper_bin"] = 0.0
    right_vals = dict(zip(boundary.hands["right"], boundary.teleop["grippers"]["right"]["finger_closed"]))
    right_vals["gripper_bin"] = 1.0
    boundary.program(make_msg(left_vals, ts), "left")
    boundary.program(make_msg(right_vals, ts), "right")
    assert [t for t, _ in wire] == [
        "/action/left_hand/joint_states",
        "/action/right_hand/joint_states",
    ]
    assert list(wire[0][1].name) == list(boundary.hands["left"]) + ["gripper_bin"]
    np.testing.assert_allclose(wire[0][1].position, list(left_vals.values()))
    assert list(wire[1][1].name) == list(boundary.hands["right"]) + ["gripper_bin"]
    np.testing.assert_allclose(wire[1][1].position, list(right_vals.values()))

    # Combined receive_owned with side-prefixed right_gripper_bin / left_gripper_bin splits cleanly.
    owner.input(device_instance="vr", sequence=2, valid=True, gripped=True, stamp_ns=time.time_ns())
    for _ in range(2):
        for peer in owner.required_peers:
            owner.acknowledge(owner.token, owner.phase, peer, peer)
        owner.advance(control_ready=True, manual_ready=True)
    assert owner.state == "MANUAL"
    bridge._command_source = owner.token.source
    bridge._source_cutoff = owner.cutoff_ns * 1e-9
    bridge._command_output_enabled = True
    wire.clear()
    combined = {}
    combined.update(zip(boundary.hands["right"], boundary.teleop["grippers"]["right"]["finger_open"]))
    combined.update(zip(boundary.hands["left"], boundary.teleop["grippers"]["left"]["finger_closed"]))
    combined["right_gripper_bin"] = 0.0
    combined["left_gripper_bin"] = 1.0
    boundary.receive_owned(make_msg(combined, time.time_ns()), owner.token)
    assert {t for t, _ in wire} == {
        "/action/right_hand/joint_states",
        "/action/left_hand/joint_states",
    }
    by_topic = dict(wire)
    assert by_topic["/action/right_hand/joint_states"].name[-1] == "gripper_bin"
    assert by_topic["/action/right_hand/joint_states"].position[-1] == 0.0
    assert by_topic["/action/left_hand/joint_states"].name[-1] == "gripper_bin"
    assert by_topic["/action/left_hand/joint_states"].position[-1] == 1.0

    # Reject non-binary gripper_bin or gripper-only payloads lacking physical finger joints.
    count = len(wire)
    bad_bin = dict(right_vals)
    bad_bin["gripper_bin"] = 0.5
    boundary.program(make_msg(bad_bin, time.time_ns()), "right")
    boundary.program(make_msg({"gripper": 0.5, "gripper_bin": 1.0}, time.time_ns()), "right")
    assert len(wire) == count


def test_ros_bridge_runner_monitors_unchecked_websocket_topics_only():
    from middleware.core.control.ros_bridge_runner import RosBridgeRunner

    created = []

    class _MockNode:
        def create_subscription(self, cls, topic, callback, qos, **kwargs):
            created.append((cls, topic, callback, qos))
            return topic

    fake_bridge = SimpleNamespace(
        _control_actor_mode=False,
        _telemetry_callback_group=None,
        on_frame=None,
        on_event=lambda *a, **kw: None,
        camera_topics=set(),
        config={
            "subscriptions": [
                {
                    "topic": "/action/waist/joint_states",
                    "type": "sensor_msgs/msg/JointState",
                    "enabled": False,
                    "outputs": ["websocket", "record"],
                },
                {
                    "topic": "/observation/hands/vibration_feedback",
                    "type": "std_msgs/msg/Float64MultiArray",
                    "enabled": False,
                    "outputs": ["record"],
                },
            ]
        },
        _timed_callback=lambda name, fn: fn,
        _count_telemetry_message=lambda: None,
    )
    runner = RosBridgeRunner(fake_bridge)
    runner.telemetry_node = _MockNode()
    runner.camera_node = None
    runner._setup_telemetry_subscriptions(lambda _kind: JointState, lambda _msg: {})

    subscribed_topics = [topic for _, topic, _, _ in created]
    assert "/action/waist/joint_states" in subscribed_topics
    assert "/observation/hands/vibration_feedback" not in subscribed_topics
    assert "/action/waist/joint_states" in runner.trackers
    assert runner.trackers["/action/waist/joint_states"].record_enabled is False
    assert "/observation/hands/vibration_feedback" not in runner.trackers
