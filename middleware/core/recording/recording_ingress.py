"""DDS subscription planning, pre-roll and capture admission for the recording readers."""
from __future__ import annotations

from collections import deque
import threading
from typing import Any

from ..config import isolated_control_process_enabled
from .capture_window import buffered_sensor
from .public_servo import RECORDING_VERSION
from .x1_recording import is_x1


def recording_subscriptions(config: dict[str, Any], *, include_public=True) -> list[dict[str, Any]]:
    """Select native MCAP channels and the matching public publication evidence."""
    selected = [
        dict(item)
        for item in config.get("subscriptions", [])
        if item.get("enabled", True) and "record" in item.get("outputs", [])
    ]
    # New ordinary native-body captures also retain the exact public grip
    # feedback and selected targets that the independent live recorder sees.
    # Explicitly excluded streams stay excluded; a custom single-topic capture
    # and frozen snapshots keep their original selection.
    if include_public and (config.get('servo_j_profile') or
                           config.get('robot_api_profile') and config.get('grip_targets')):
        from ..robot.robot_api import SERVO_J_COMMANDED_STATE, SERVO_J_HAND_STATE
        names = {item['topic'] for item in selected}
        configured = {item['topic'] for item in config.get('subscriptions', [])}
        if {'/action/joint_states', '/observation/joint_states'} <= names:
            topics = [SERVO_J_COMMANDED_STATE]
            if config.get('servo_j_profile'):
                topics.append(SERVO_J_HAND_STATE)
            if config.get('grip_targets'):
                topics.append(config['grip_targets'])
            if config.get('grip_states'):
                topics.append(config['grip_states'])
            for topic in topics:
                if topic not in configured:
                    selected.append(dict(topic=topic, type='sensor_msgs/msg/JointState',
                                         enabled=True, outputs=['record'], max_hz=0., ordinary_public=True))
                    if topic == config.get('grip_states'):
                        selected[-1]['public_grip_state'] = True
                    if topic in (config.get('grip_targets'), config.get('grip_states')):
                        selected[-1]['qos_reliability'] = 'reliable'
    servo_topics = config.get('public_servo_recording_topics', {})
    by_topic = {item['topic']: item for item in selected}
    if include_public and servo_topics and {'/action/joint_states', '/observation/joint_states'} <= by_topic.keys():
        configured = {item['topic'] for item in config.get('subscriptions', ())}
        complete = True
        for topic, kind in servo_topics.items():
            item = by_topic.get(topic)
            if item is None:
                if topic in configured:  # Explicitly disabled or not an archive output.
                    complete = False
                    continue
                item = dict(topic=topic, type=kind, enabled=True, outputs=['record'])
                selected.append(item)
            if item.get('type') != kind:
                raise ValueError(f'Public Servo recording {topic} requires {kind}')
            item.update(public_servo=True, ordinary_public=True, qos_reliability='reliable', max_hz=0.)
        by_topic['/action/joint_states']['public_servo_contract'] = RECORDING_VERSION if complete else 'partial'
    from .recording_action_labels import action_label_policy, OWNERSHIP_TOPIC
    if action_label_policy(config) and not any(item['topic'] == OWNERSHIP_TOPIC for item in selected):
        # Required provenance for derived labels, never an actuator input.
        selected.append(dict(topic=OWNERSHIP_TOPIC, type='std_msgs/msg/String',
                             enabled=True, outputs=['record'], max_hz=0.))
    return selected


def recording_reader_groups(config, subscriptions):
    """Isolate bulk RGB-D, pose/twist, and camera metadata streams into dedicated readers."""
    profile = str(
        config.get('legacy_control_profile')
        or config.get('robot_api_profile')
        or config.get('active_profile_dir')
        or ''
    ).strip()
    if not profile:
        return [('all', subscriptions)]
    images, poses, camera_meta, small = [], [], [], []
    for item in subscriptions:
        msg_type = item.get('type')
        if msg_type in {
            'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
            'sensor_msgs/msg/PointCloud2',
        }:
            images.append(item)
        elif msg_type in {
            'geometry_msgs/msg/PoseStamped', 'geometry_msgs/msg/TwistStamped',
            'geometry_msgs/msg/PoseArray',
        }:
            poses.append(item)
        elif msg_type in {
            'sensor_msgs/msg/CameraInfo', 'geometry_msgs/msg/TransformStamped',
        }:
            camera_meta.append(item)
        else:
            small.append(item)
    non_images = small + poses + camera_meta
    if not (images and non_images) and not (is_x1(config) and isolated_control_process_enabled(config)):
        return [('all', subscriptions)]
    if not small and non_images:
        small = non_images
        poses, camera_meta = [], []
    return [
        (name, items)
        for name, items in [
            ('small', small),
            ('poses', poses),
            ('camera_meta', camera_meta),
            ('images', images),
        ]
        if items
    ] or [('small', [])]


def recording_inputs(topic: str, config: dict[str, Any]) -> tuple[str, ...]:
    if topic in config.get('public_servo_recording_topics', {}):
        return ('/internal/recording' + topic,)
    if is_x1(config) and topic in (
        '/observation/ee_poses', '/observation/left_arm/ee_pose', '/observation/right_arm/ee_pose'
    ):
        return ('/internal/recording' + topic,)
    # Public messages still arrive during ordinary teleoperation. The X1 v23
    # ownership path produces separate recording copies during interventions.
    if config.get("legacy_control_profile") and topic in (
        "/action/ee_poses", "/control/solver/ee_targets", "/control/solver/joint_targets"
    ):
        return topic, "/internal/recording" + topic
    return (topic,)


_IDLE_MONITOR_TOPICS = {
    # The dashboard needs the solver stage while capture is inactive.
    "/control/solver/joint_targets",
    # Camera frames arriving at capture start were exposed tens of ms earlier.
    # Keep the small state and grip-target streams warm for pre-roll.
    "/observation/joint_states",
    "/observation/hands/joint_states",
    "/status/motion/grip_targets",
}

_STATE_PREROLL_TOPICS = {
    "/observation/joint_states", "/observation/hands/joint_states", "/status/motion/grip_targets",
}


class StatePreroll:
    """Bounded real raw-CDR state history; never interpolate or modify stamps.

    The raw recording process owns this object on its single executor thread.
    Snapshots may overlap consecutive recordings by design: those are actual
    samples from the 250 ms immediately preceding each capture.
    """

    def __init__(self, seconds: float = .25, byte_budget: int = 1_048_576):
        self.seconds = seconds
        self.byte_budget = byte_budget
        self.samples: deque[tuple[float, dict[str, Any]]] = deque()
        self.buffered_bytes = 0

    def _trim(self, now: float) -> None:
        while self.samples and (
            now - self.samples[0][0] > self.seconds
            or self.buffered_bytes > self.byte_budget
            or len(self.samples) > 128
        ):
            _, old = self.samples.popleft()
            self.buffered_bytes -= len(old['_raw'])

    def remember(self, now: float, event: dict[str, Any]) -> None:
        if event['topic'] not in _STATE_PREROLL_TOPICS:
            return
        self.samples.append((now, event))
        self.buffered_bytes += len(event['_raw'])
        self._trim(now)

    def snapshot(self, now: float) -> list[tuple[float, dict[str, Any]]]:
        self._trim(now)
        return list(self.samples)


def idle_monitoring_subscriptions(
    subscriptions: list[dict[str, Any]],
    *, buffer_sensors: bool = False,
) -> list[dict[str, Any]]:
    """Keep the dashboard stage and selected bounded sensor history warm.

    Keeping every small recording topic subscribed while idle used almost one
    CPU core on X1.  More importantly, their reliable depth-64 queues could
    back-pressure publishers whenever this low-priority process was delayed.
    Ordinary source-window recording keeps selected cameras and timestamped
    evidence warm with bounded raw-byte history across capture boundaries.
    Snapshot and correction captures retain their configured recording QoS.
    """
    return [
        item
        for item in subscriptions
        if str(item.get("topic", "")) in _IDLE_MONITOR_TOPICS
        or buffer_sensors and buffered_sensor(item)
    ]


class RateGate:
    """Rate limit without halving a source that jitters around the configured cap."""

    def __init__(self) -> None:
        self._next_emit: dict[str, float] = {}
        self._lock = threading.Lock()

    def reset(self) -> None:
        with self._lock:
            self._next_emit.clear()

    def allow(self, topic: str, max_hz: float, now: float) -> bool:
        if max_hz <= 0:
            return True
        period = 1.0 / max_hz
        with self._lock:
            deadline = self._next_emit.get(topic)
            tolerance = min(0.002, period * 0.1)
            if deadline is not None and now + tolerance < deadline:
                return False
            self._next_emit[topic] = now + period
            return True


def admit_event(event, received_at, max_hz, window, gate, counters):
    """An excluded sample must not consume the next in-window rate slot."""
    if window is not None and window.enabled():
        allowed, clock = window.allows(event)
        if not allowed:
            counters["outside_capture_window"] = counters.get("outside_capture_window", 0) + 1
            return False
        if clock == "invalid_header":
            counters["invalid_header_fallbacks"] = counters.get("invalid_header_fallbacks", 0) + 1
    if not gate.allow(event["topic"], max_hz, received_at):
        counters["throttled"] += 1
        return False
    return True
