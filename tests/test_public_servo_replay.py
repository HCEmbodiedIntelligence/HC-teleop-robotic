"""Fenced v23 replay of a marked public Servo MCAP, without robot hardware."""
import json
from pathlib import Path
from unittest.mock import Mock

import pytest
from mcap.writer import Writer
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState

from middleware.core.recording.public_servo import RECORDING_KEY
from middleware.core.recording.recording_cdr import serialize_joint_state
from middleware.core.recording.topic_player import TopicPlayer
from middleware.core.robot.robot_api import RobotApiProfile

ROOT = Path(__file__).resolve().parents[1]
ARM = "/control/motion/left_arm/servo_j"
HAND = "/control/motion/right_hand/servo_j"
POSE = "/control/motion/left_arm/servo_p"
NATIVE = "/action/joint_states"


def fixture(tmp_path, records, *, motion=False, different_revision=False, marker="v1"):
    profile = RobotApiProfile(ROOT / "adapters/robots/HC_REALMAN")
    info = profile.describe_motion() if motion else profile.describe_servo_j()
    active = {"robot_api_info": json.dumps(info)}
    if motion:
        active.update(robot_api_schema=info["schema"], robot_api_revision=info["revision"])
    session = dict(active, profile_id=info["profile_id"], **{RECORDING_KEY: marker})
    if different_revision:
        session["robot_api_info"] = json.dumps(dict(info, revision="old"))
    path = tmp_path / "public.mcap"
    with path.open("wb") as file:
        w = Writer(file)
        w.start(profile="ros2")
        w.add_metadata("hc_teleop.session", session)
        schema = w.register_schema("sensor_msgs/msg/JointState", "ros2msg", b"")
        pose = w.register_schema("geometry_msgs/msg/PoseStamped", "ros2msg", b"")
        channels = {}
        for i, (topic, names, target, velocity, effort) in enumerate(records):
            if topic not in channels:
                channels[topic] = w.register_channel(topic, "cdr", pose if topic == POSE else schema)
            raw = serialize_joint_state(7, i, "", names, target, velocity, effort)
            w.add_message(channels[topic], i + 1, raw, i + 1)
        w.finish()
    bridge = Mock()
    bridge.publish_replay_servo.return_value = True
    bridge.supports_replay_alignment = True
    bridge.begin_replay.return_value = True
    bridge.replay_delivery_complete.return_value = True
    bridge.start_replay_alignment.return_value = {"state": "aligned"}
    player = TopicPlayer(tmp_path, lambda: bridge, active_profile_provider=lambda: info["profile_id"],
                         active_api_metadata_provider=lambda: active)
    return player, bridge


BODY_COMMAND = (ARM, ["left_joint_1"], [.1], [.2], [.3])
HAND_COMMAND = (HAND, ["right_grip"], [1.], [], [])


def test_v23_replays_only_canonical_group_requests(tmp_path):
    player, bridge = fixture(tmp_path, [BODY_COMMAND, (NATIVE, ["left_joint1"], [.8], [], []), HAND_COMMAND])
    try:
        player.play("public.mcap")
        player._thread.join(3)
        assert player.status()["state"] == "completed", player.status()
        calls = [call.args for call in bridge.publish_replay_servo.call_args_list]
        assert [call[0] for call in calls] == ["left_arm", "right_hand"]
        bridge.publish_raw.assert_not_called()
        body, hand = [deserialize_message(call[1], JointState) for call in calls]
        assert list(body.name) == ["left_joint1"]
        assert list(body.position) == [.1] and list(body.velocity) == [.2] and list(body.effort) == [.3]
        assert list(hand.name) == ["right_grip"] and list(hand.position) == [1.]
        bridge.begin_replay.assert_called_once()
        bridge.start_replay_alignment.assert_called_once()
        assert bridge.start_replay_alignment.call_args.args[1] == {}
    finally:
        player.stop(require_reset=False)


@pytest.mark.parametrize("case,match", [
    ("mixed_pose", "Servo replay route"), ("invalid_hand", "0 \\(open\\)"),
    ("wrong_group", "Invalid public ServoJ"), ("revision", "revision"),
    ("motion", "isolated replay solver"), ("remap", "cannot remap"),
    ("downstream", "recorded public Servo channels"),
])
def test_reject_before_arming(tmp_path, case, match):
    records = [BODY_COMMAND, HAND_COMMAND]
    if case == "mixed_pose":
        records.append((POSE, [], [], [], []))
    if case == "invalid_hand":
        records.append((HAND, ["right_grip"], [.5], [], []))
    if case == "wrong_group":
        records.append((ARM, ["right_joint_1"], [.1], [], []))
    if case == "downstream":
        records = [(NATIVE, ["left_joint1"], [.1], [], [])]
    player, bridge = fixture(tmp_path, records, motion=case == "motion", different_revision=case == "revision")
    with pytest.raises(ValueError, match=match):
        player.play("public.mcap", topic_remap={ARM: NATIVE} if case == "remap" else None)
    bridge.begin_replay.assert_not_called()
    bridge.publish_raw.assert_not_called()

def test_explicit_motion_published_targets_do_not_replay_pose_requests(tmp_path):
    records = [(POSE, [], [], [], []),
               ("/status/motion/commanded_joint_states", ["left_joint_1"], [.1], [], []),
               ("/status/motion/grip_targets", ["right_grip.action"], [1.], [], [])]
    player, bridge = fixture(tmp_path, records, motion=True)
    try:
        player.play("public.mcap", mode="published")
        player._thread.join(3)
        assert player.status()["state"] == "completed", player.status()
        assert [call.args[0] for call in bridge.publish_raw.call_args_list] == [NATIVE, "/action/right_hand/joint_states"]
    finally:
        player.stop(require_reset=False)


@pytest.mark.parametrize("mode", ["drive", "published"])
def test_partial_capture_cannot_fall_back_to_downstream(tmp_path, mode):
    player, bridge = fixture(tmp_path, [BODY_COMMAND], marker="partial")
    with pytest.raises(ValueError):
        player.play("public.mcap", mode=mode)
    bridge.begin_replay.assert_not_called()

def test_live_v23_owner_resolves_custom_hand_port_and_checks_fence():
    from builtin_interfaces.msg import Time
    from rosidl_runtime_py.set_message import set_message_fields
    from rosidl_runtime_py.utilities import get_message
    from middleware.core.control.ros_bridge import RosBridge

    profile = RobotApiProfile(ROOT / "adapters/robots/HC_REALMAN")
    custom = "/control/vendor/tool/target"
    profile.teleop["grippers"]["right"]["finger_topic"] = custom
    sink = Mock()
    bridge = RosBridge({"enabled": True, "subscriptions": [], "legacy_control_profile": str(profile.directory)},
                       lambda *_: None)
    boundary = bridge._boundary = Mock(servo_j=Mock(api=profile), teleop=profile.teleop,
                                       hands={"right"}, hand_pubs={"right": sink})
    boundary.prepare.side_effect = lambda msg: (msg,)
    boundary.prepare_publication.side_effect = lambda msg, publish: (publish, None)
    node = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=29)
    raw = serialize_joint_state(3, 0, "", ["right_grip"], [1.])
    bridge.receive_hardware_ready(True)
    assert not bridge.publish_replay_servo("right_hand", raw)
    assert bridge.begin_replay()
    try:
        assert not bridge.publish_raw(custom, "sensor_msgs/msg/JointState", raw)
        assert not bridge.publish_replay_servo("left_hand", raw)
        assert not bridge.publish_replay_servo("/control/injected", raw)
        assert bridge.publish_replay_servo("right_hand", raw)
        assert not bridge.replay_delivery_complete()
        bridge._drain_commands(node, {}, get_message, set_message_fields)
        assert bridge.replay_delivery_complete()
        assert sink.publish.call_count == 1
        msg, = sink.publish.call_args.args
        assert list(msg.name) == ["right_gripper"] and list(msg.position) == [0.]
        assert msg.header.stamp.sec == 29
    finally:
        bridge.end_replay()
    assert not bridge.publish_replay_servo("right_hand", raw)
