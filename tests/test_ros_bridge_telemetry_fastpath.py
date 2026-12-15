"""Verify RosBridgeRunner fast JointState telemetry conversion matches OrderedDict."""
import math

from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from middleware.core.control.ros_bridge_runner import _telemetry_message_payload


def test_joint_state_fastpath_matches_message_to_ordereddict():
    msg = JointState()
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456789
    msg.header.frame_id = "base_link"
    msg.name = ["j1", "j2", "j3"]
    msg.position = [0.25, math.nan, -1.5]
    msg.velocity = [0.0, math.inf, -math.inf]
    msg.effort = []

    expected = dict(message_to_ordereddict(msg))
    expected["header"] = {
        "stamp": dict(expected["header"]["stamp"]),
        "frame_id": expected["header"]["frame_id"],
    }
    for field in ("position", "velocity", "effort"):
        expected[field] = [v if math.isfinite(v) else None for v in expected[field]]

    actual = _telemetry_message_payload(msg, "sensor_msgs/msg/JointState", message_to_ordereddict)
    assert actual == expected


def test_non_joint_state_uses_to_ordereddict():
    msg = String(data="hello")
    actual = _telemetry_message_payload(msg, "std_msgs/msg/String", message_to_ordereddict)
    assert dict(actual) == {"data": "hello"}
