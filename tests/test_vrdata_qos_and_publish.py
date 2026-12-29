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


def test_control_pipeline_topics_use_reliable_depth_32_and_route_to_vr_node():
    for topic, msg_type in (
        ("/control/solver/joint_targets", "sensor_msgs/msg/JointState"),
        ("/control/vr/joint_states", "sensor_msgs/msg/JointState"),
        ("/status/hardware/ready", "std_msgs/msg/Bool"),
    ):
        qos = subscription_qos({"topic": topic, "type": msg_type})
        assert qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.depth == 32

    vr_subs = []
    tel_subs = []

    class _MockNode:
        def __init__(self, bucket):
            self.bucket = bucket

        def create_subscription(self, cls, topic, callback, qos, **kwargs):
            self.bucket.append((topic, qos, kwargs.get("raw", False)))
            return topic

    fake_bridge = SimpleNamespace(
        _control_actor_mode=False,
        _telemetry_callback_group="tel-group",
        on_frame=None,
        on_event=lambda *a, **kw: None,
        camera_topics=set(),
        config={
            "subscriptions": [
                {"topic": "/control/solver/joint_targets", "type": "sensor_msgs/msg/JointState", "enabled": True, "outputs": ["websocket"], "event_max_hz": 10.0},
                {"topic": "/control/vr/joint_states", "type": "sensor_msgs/msg/JointState", "enabled": False, "outputs": ["websocket"], "event_max_hz": 10.0},
                {"topic": "/status/hardware/ready", "type": "std_msgs/msg/Bool", "enabled": True, "outputs": ["websocket"], "event_max_hz": 20.0},
                {"topic": "/status/arms/drag", "type": "std_msgs/msg/String", "enabled": True, "outputs": ["websocket"], "event_max_hz": 10.0},
                {"topic": "/observation/ee_wrenches", "type": "geometry_msgs/msg/WrenchStamped", "enabled": False, "outputs": ["websocket"], "event_max_hz": 10.0},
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

    vr_topics = {t: raw for t, _, raw in vr_subs}
    assert "/control/solver/joint_targets" in vr_topics and vr_topics["/control/solver/joint_targets"] is True
    assert "/control/vr/joint_states" in vr_topics and vr_topics["/control/vr/joint_states"] is True
    assert "/status/hardware/ready" in vr_topics and vr_topics["/status/hardware/ready"] is True
    tel_map = {t: raw for t, _, raw in tel_subs}
    assert tel_map["/observation/ee_wrenches"] is True
    assert tel_map["/status/arms/drag"] is False


def test_live_raw_telemetry_lazy_deserialization_with_cached_waitset_executor():
    import time
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import JointState
    from middleware.core.control.ros_executor import create_single_threaded_executor

    context = Context()
    rclpy.init(context=context, domain_id=198)
    node = rclpy.create_node("raw_lazy_telemetry_test", context=context)
    executor = create_single_threaded_executor(SingleThreadedExecutor, context=context)
    executor.add_node(node)
    events = []
    fake_bridge = SimpleNamespace(
        _control_actor_mode=False,
        _telemetry_callback_group=None,
        on_frame=None,
        on_event=lambda ev, _outs: events.append(ev),
        camera_topics=set(),
        config={
            "subscriptions": [
                {
                    "topic": "/control/solver/joint_targets",
                    "type": "sensor_msgs/msg/JointState",
                    "enabled": True,
                    "outputs": ["websocket"],
                    "event_max_hz": 5.0,
                }
            ]
        },
        _timed_callback=lambda name, fn: fn,
        _count_telemetry_message=lambda: None,
    )
    runner = RosBridgeRunner(fake_bridge)
    runner.telemetry_node = node
    runner.vr_node = node
    runner.camera_node = None
    pub = node.create_publisher(JointState, "/control/solver/joint_targets", QoSProfile(depth=64))
    try:
        runner._setup_telemetry_subscriptions(lambda _k: JointState, lambda _m: {})
        deadline = time.monotonic() + 5.0
        while pub.get_subscription_count() < 1 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert pub.get_subscription_count() >= 1
        for i in range(20):
            msg = JointState()
            msg.name = ["Joint1_R"]
            msg.position = [float(i) * 0.1]
            pub.publish(msg)
            executor.spin_once(timeout_sec=0.005)
        deadline = time.monotonic() + 1.0
        tracker = runner.trackers["/control/solver/joint_targets"]
        while tracker.status(time.monotonic())["messages"] < 20 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
        assert tracker.status(time.monotonic())["messages"] == 20
        assert 1 <= len(events) <= 3
        assert events[0]["payload"]["name"] == ["Joint1_R"]
        assert events[0]["payload"]["position"] == [0.0]
    finally:
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
