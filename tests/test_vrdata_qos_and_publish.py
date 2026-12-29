"""Unit tests for /vrdata high-load telemetry QoS isolation and low-jitter direct publish."""
from __future__ import annotations

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

from middleware.core.control.command_dispatcher import CommandDispatcher
from middleware.core.control.ros_bridge import RosBridge
from middleware.core.control.ros_bridge_runner import (
    RosBridgeRunner,
    _telemetry_message_payload,
)
from middleware.core.control.ros_qos import subscription_qos


def test_vrdata_and_headset_subscription_qos_are_reliable_deep_buffers():
    for topic in ("/vrdata", "/vrhand"):
        qos = subscription_qos({"topic": topic, "type": "std_msgs/msg/String"})
        assert qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.depth == 32
        qos_rel = subscription_qos(
            {"topic": topic, "type": "std_msgs/msg/String", "qos_reliability": "reliable"}
        )
        assert qos_rel.reliability == ReliabilityPolicy.RELIABLE
        assert qos_rel.depth == 32
        qos_be = subscription_qos(
            {"topic": topic, "type": "std_msgs/msg/String", "qos_reliability": "best_effort"}
        )
        assert qos_be.reliability == ReliabilityPolicy.BEST_EFFORT
        assert qos_be.depth == 32

    hs_qos = subscription_qos(
        {
            "topic": "/observation/headset/pose",
            "type": "geometry_msgs/msg/PoseStamped",
            "qos_reliability": "reliable",
        }
    )
    assert hs_qos.reliability == ReliabilityPolicy.RELIABLE
    assert hs_qos.depth == 32


def test_command_dispatcher_vrdata_publisher_uses_reliable_depth_32():
    created = []
    node = Mock()
    node.create_publisher.side_effect = lambda msg_cls, topic, qos: created.append((topic, qos)) or object()
    pubs = {}
    CommandDispatcher.publisher(node, pubs, "/vrdata", "std_msgs/msg/String", object)
    assert len(created) == 1
    topic, qos = created[0]
    assert topic == "/vrdata"
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.VOLATILE
    assert qos.depth == 32


def test_ros_bridge_direct_string_publish_bypasses_command_queue():
    bridge = RosBridge({"enabled": True}, lambda *a: None)
    published = []

    class _FakeString:
        def __init__(self, data: str = "") -> None:
            self.data = data

    pub = SimpleNamespace(publish=lambda msg: published.append(msg.data))
    with bridge._direct_publish_lock:
        bridge._direct_string_publishers["/vrdata"] = (pub, _FakeString)

    ok = bridge.publish("/vrdata", "std_msgs/msg/String", {"data": '{"seq":42}'})
    assert ok is True
    assert published == ['{"seq":42}']
    assert bridge._commands.empty()


def test_ros_bridge_runner_routes_vr_topics_to_dedicated_vr_node():
    vr_subs = []
    tel_subs = []

    class _MockNode:
        def __init__(self, bucket):
            self.bucket = bucket

        def create_subscription(self, cls, topic, callback, qos, **kwargs):
            self.bucket.append((topic, qos))
            return topic

    fake_bridge = SimpleNamespace(
        _control_actor_mode=False,
        _telemetry_callback_group="tel-group",
        on_frame=None,
        on_event=lambda *a, **kw: None,
        camera_topics=set(),
        config={
            "subscriptions": [
                {
                    "topic": "/vrdata",
                    "type": "std_msgs/msg/String",
                    "enabled": True,
                    "outputs": ["websocket"],
                    "qos_reliability": "reliable",
                },
                {
                    "topic": "/observation/headset/pose",
                    "type": "geometry_msgs/msg/PoseStamped",
                    "enabled": False,
                    "outputs": ["websocket", "record"],
                    "qos_reliability": "reliable",
                },
                {
                    "topic": "/observation/joint_states",
                    "type": "sensor_msgs/msg/JointState",
                    "enabled": True,
                    "outputs": ["websocket", "record"],
                    "qos_reliability": "reliable",
                },
            ]
        },
        _timed_callback=lambda name, fn: fn,
        _count_telemetry_message=lambda: None,
    )
    runner = RosBridgeRunner(fake_bridge)
    runner.telemetry_node = _MockNode(tel_subs)
    runner.vr_node = _MockNode(vr_subs)
    runner.camera_node = None
    runner._setup_telemetry_subscriptions(lambda _kind: object, lambda _msg: {})

    assert [t for t, _ in vr_subs] == ["/vrdata", "/observation/headset/pose"]
    assert all(q.reliability == ReliabilityPolicy.RELIABLE and q.depth == 32 for _, q in vr_subs)
    tel_topics = [t for t, _ in tel_subs]
    assert "/observation/joint_states" in tel_topics
    assert "/vrdata" not in tel_topics
    assert "/observation/headset/pose" not in tel_topics


def test_telemetry_message_payload_fast_paths_avoid_reflection():
    called = []

    def _forbidden(_msg):
        called.append(True)
        return {}

    assert _telemetry_message_payload(SimpleNamespace(data="abc"), "std_msgs/msg/String", _forbidden) == {"data": "abc"}
    assert _telemetry_message_payload(SimpleNamespace(data=1), "std_msgs/msg/Bool", _forbidden) == {"data": True}
    assert _telemetry_message_payload(
        SimpleNamespace(data=[1.5, math.nan]), "std_msgs/msg/Float64MultiArray", _forbidden
    ) == {"data": [1.5, None]}
    pose_msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2), frame_id="base"),
        pose=SimpleNamespace(
            position=SimpleNamespace(x=1.0, y=2.0, z=3.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
    )
    pose_dict = _telemetry_message_payload(pose_msg, "geometry_msgs/msg/PoseStamped", _forbidden)
    assert pose_dict["header"] == {"stamp": {"sec": 1, "nanosec": 2}, "frame_id": "base"}
    assert pose_dict["pose"]["position"] == {"x": 1.0, "y": 2.0, "z": 3.0}
    assert called == []


def test_vr_gateway_elevate_thread_nice_runs_without_error():
    from middleware.core.media.vr_gateway import VrGateway

    # Calling with current/lower priority must execute cleanly with os imported.
    VrGateway._elevate_vr_thread_nice(19)
