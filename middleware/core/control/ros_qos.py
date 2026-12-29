"""Explicit per-topic transport policy for large local image samples."""
from typing import Any


def subscription_qos(item: dict[str, Any]):
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data

    if item.get("topic") == "/tf_static":
        # Each recording creates a new subscriber. Retrieve the retained tree
        # from all static broadcasters, including those started before recording.
        return QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)

    topic = str(item.get("topic") or "").strip()
    if topic in {
        "/vrdata",
        "/vrhand",
        "/control/solver/joint_targets",
        "/control/vr/joint_states",
        "/status/hardware/ready",
    }:
        # 60-100 Hz VR and control-pipeline telemetry streams must survive short GIL
        # or media scheduling pauses without overflowing a shallow BEST_EFFORT depth=5 queue.
        reliability = (
            ReliabilityPolicy.BEST_EFFORT
            if item.get("qos_reliability") == "best_effort"
            else ReliabilityPolicy.RELIABLE
        )
        return QoSProfile(depth=32, reliability=reliability)

    if item.get("qos_reliability") == "reliable":
        # A single latest sample avoids building a stale-video backlog.
        # State telemetry topics need a modest buffer to prevent dropping during JSON/WS dispatch.
        if topic == "/observation/headset/pose":
            depth = 32
        elif item.get("type") in {
            "sensor_msgs/msg/JointState",
            "geometry_msgs/msg/PoseArray",
            "geometry_msgs/msg/PoseStamped",
        }:
            depth = 10
        else:
            depth = 1
        return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)
    return qos_profile_sensor_data


def recording_subscription_qos(item: dict[str, Any]):
    """Buffer small state samples across a short recorder scheduling pause.

    Live control and images retain their latest-sample policies. Recording a
    100 Hz state stream with the sensor profile's depth of five loses history
    after only 50 ms, before the capture's existing freshness checks can run.
    This bounded history does not change reliability or freshness checks.
    """
    qos = subscription_qos(item)
    if item.get('type') not in {
        'sensor_msgs/msg/JointState', 'geometry_msgs/msg/PoseArray',
        'geometry_msgs/msg/PoseStamped', 'geometry_msgs/msg/TwistStamped',
        'geometry_msgs/msg/WrenchStamped', 'nav_msgs/msg/Odometry',
        'sensor_msgs/msg/CameraInfo', 'geometry_msgs/msg/TransformStamped',
    }:
        return qos
    # Across a 230 ms scheduling pause a 500 Hz state or a multiplexed
    # commanded-state stream loses samples at depth 64. Only increase the
    # archive history for the three high-rate joint streams used in alignment.
    depth = 256 if item.get('type') == 'sensor_msgs/msg/JointState' and item.get('topic') in {
        '/observation/joint_states', '/action/joint_states', '/status/motion/commanded_joint_states',
    } else 64
    from rclpy.qos import QoSProfile
    return QoSProfile(depth=max(depth, qos.depth), history=qos.history,
                      reliability=qos.reliability, durability=qos.durability)


def warm_recording_subscription_qos(item: dict[str, Any]):
    """Persistent ordinary sensor readers avoid back-pressure on live camera and robot publishers.

    Keep the configured recording depth, but explicitly use BEST_EFFORT for
    this limited set of warm sensor streams. Snapshot/correction readers keep
    their configured policy through recording_subscription_qos.
    """
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    qos = recording_subscription_qos(item)
    if item.get('public_servo') or item.get('topic') in {'/status/motion/grip_targets', '/status/motion/grip_states'}:
        # These recording mirrors and logical samples use reliable publishers.
        return qos
    return QoSProfile(depth=qos.depth, history=qos.history,
                      reliability=ReliabilityPolicy.BEST_EFFORT, durability=qos.durability)
