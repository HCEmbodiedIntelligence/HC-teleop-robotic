from __future__ import annotations

import multiprocessing as mp
import os
import queue
import struct
import threading
import time
import traceback
from collections import deque
from pathlib import Path
from typing import Any

from .public_servo import RECORDING_VERSION
from .topic_recorder import (
    TopicRecorder,
    _apply_recording_cpu_affinity,
    _lower_recording_priority,
    _parse_cpu_list,
)
from .x1_recording import is_x1
from .capture_window import SensorPreroll, buffered_sensor
from ..config import isolated_control_process_enabled
from ..control.topic_health import evaluate_clock_offset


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


from ..control.control_worker import _offer_latest as _put_latest


_CDR_HEADER_TYPES = {
    "sensor_msgs/msg/JointState",
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "sensor_msgs/msg/CameraInfo",
    "geometry_msgs/msg/PoseStamped",
    "geometry_msgs/msg/PoseArray",
    "geometry_msgs/msg/TwistStamped",
    "geometry_msgs/msg/WrenchStamped",
    "geometry_msgs/msg/TransformStamped",
    "nav_msgs/msg/Odometry",
    "std_msgs/msg/Header",
}


def _cdr_header_stamp_sec(raw_data: bytes, msg_type: str) -> float | None:
    """Extract leading ROS 2 CDR1 std_msgs/Header stamp in seconds, or None."""
    if msg_type not in _CDR_HEADER_TYPES or not isinstance(raw_data, bytes) or len(raw_data) < 12:
        return None
    representation = int.from_bytes(raw_data[:2], "big")
    if representation not in (0, 1):
        return None
    sec, nano = struct.unpack_from("<iI" if representation == 1 else ">iI", raw_data, 4)
    if sec < 0 or nano >= 1_000_000_000 or (sec == 0 and nano == 0):
        return None
    return sec + nano * 1e-9


def evaluate_required_topics_readiness(
    required_topics: list[str] | tuple[str, ...] | set[str],
    topic_health: dict[str, Any],
) -> tuple[list[str], list[str]]:
    """Split required topics into (ready_topics, missing_topics) based on first-frame receipt."""
    ready: list[str] = []
    missing: list[str] = []
    for topic in required_topics:
        info = topic_health.get(topic)
        if isinstance(info, dict) and (info.get("messages", 0) > 0 or info.get("has_data", False)):
            ready.append(topic)
        else:
            missing.append(topic)
    return ready, missing


def _health_snapshot(
    subscriptions: list[dict[str, Any]],
    timestamps: dict[str, deque[float]],
    message_counts: dict[str, int],
    now: float,
    active_topics: set[str] | None = None,
    clock_info: dict[str, tuple[float, float]] | None = None,
    max_clock_skew_sec: float | None = None,
) -> dict[str, dict[str, Any]]:
    from ..control.ros_bridge import DEFAULT_TOPIC_STANDARDS

    result: dict[str, dict[str, Any]] = {}
    for item in subscriptions:
        topic = str(item["topic"])
        if active_topics is not None and topic not in active_topics:
            continue
        samples = timestamps[topic]
        sample_times = list(samples)
        last_stamp = samples[-1] if samples else 0.0
        default = DEFAULT_TOPIC_STANDARDS.get(
            topic, {"target_hz": 10.0, "min_hz": 1.0}
        )
        target_hz = float(item.get("target_hz", 0.0) or default["target_hz"])
        min_hz = float(item.get("min_hz", 0.0) or default["min_hz"])
        if len(samples) >= 2 and now - last_stamp <= 1.8:
            elapsed = samples[-1] - samples[0]
            hz = (len(samples) - 1) / elapsed if elapsed > 0.0001 else 0.0
        else:
            hz = 0.0
        intervals = [
            later - earlier
            for earlier, later in zip(sample_times, sample_times[1:])
        ]
        max_gap_ms = round(max(intervals) * 1000.0, 1) if intervals else None
        if intervals:
            ordered = sorted(intervals)
            p95_gap_ms = round(
                ordered[int((len(ordered) - 1) * 0.95)] * 1000.0,
                1,
            )
        else:
            p95_gap_ms = None
        has_data = bool(samples) and now - last_stamp <= 1.8
        hdr_wall = clock_info.get(topic) if clock_info else None
        clock_eval = (
            evaluate_clock_offset(hdr_wall[0], hdr_wall[1], max_skew_sec=max_clock_skew_sec)
            if hdr_wall is not None
            else {"clock_ok": True, "header_stamp_sec": None, "clock_offset_sec": None, "max_clock_skew_sec": 1.0}
        )
        clock_ok = True if not has_data else bool(clock_eval["clock_ok"])
        if not has_data:
            state = "no_data"
            message = "未检测到消息发布 (0 Hz)"
        elif not clock_ok:
            state = "clock_skew"
            message = (
                f"时钟域异常 (header.stamp={clock_eval['header_stamp_sec']:.3f}s, "
                f"墙钟偏差 {clock_eval['clock_offset_sec']:+.3f}s, 阈值 ±{clock_eval['max_clock_skew_sec']:.1f}s)"
            )
        elif min_hz > 0 and hz < min_hz:
            state = "low_rate"
            message = f"频率偏低 ({hz:.1f} Hz < 标准 {min_hz:.1f} Hz)"
        else:
            state = "ok"
            message = f"正常 ({hz:.1f} Hz)"
        result[topic] = {
            "topic": topic,
            "type": str(item["type"]),
            "messages": message_counts[topic],
            "hz": round(hz, 1),
            "target_hz": target_hz,
            "min_hz": min_hz,
            "record_enabled": True,
            "has_data": has_data,
            "state": state,
            "message": message,
            "last_received_age": round(now - last_stamp, 2) if last_stamp else None,
            "max_gap_ms": max_gap_ms,
            "p95_gap_ms": p95_gap_ms,
            "header_stamp_sec": clock_eval["header_stamp_sec"],
            "clock_offset_sec": clock_eval["clock_offset_sec"],
            "clock_ok": clock_ok,
        }
    return result


def _should_release_subscriptions(
    *,
    has_subscriptions: bool,
    capture_seen: bool,
    accepting: bool,
    now: float,
    prepared_until: float,
) -> bool:
    """Release idle inputs after capture, or after an abandoned precheck."""
    return bool(
        has_subscriptions
        and not accepting
        and (capture_seen or now >= prepared_until)
    )


def _raw_recording_process(
    config: dict[str, Any],
    subscriptions: list[dict[str, Any]],
    event_queue: Any,
    accepting_event: Any,
    dropped_counter: Any,
    stop_event: Any,
    reset_event: Any,
    subscriptions_ready_event: Any,
    status_queue: Any,
    ingress_resources: Any,
    capture_window: Any = None,
) -> None:
    """Receive serialized ROS messages without deserializing them."""
    normal_priority = bool(config.get('_normal_recording_priority', False))
    reader_group = str(config.get('_recording_reader_group', 'all'))
    if not normal_priority:
        _lower_recording_priority()
    else:
        pinned_dataset = False
        if reader_group in {'small', 'poses', 'camera_meta'} and hasattr(os, "sched_setaffinity"):
            try:
                online = _parse_cpu_list(
                    Path("/sys/devices/system/cpu/online").read_text(encoding="utf-8")
                )
                spec = os.environ.get("HC_DATASET_CPUS", "").strip().lower()
                if spec and spec not in {"auto", "off", "none", "false"}:
                    target = _parse_cpu_list(spec) & online
                elif len(online) >= 12 and 7 in online:
                    target = {7}
                else:
                    target = set()
                if target:
                    os.sched_setaffinity(0, (target | {8, 9, 10, 11}) & online)
                    pinned_dataset = True
            except (OSError, ValueError):
                pass
        if not pinned_dataset:
            _apply_recording_cpu_affinity()
    # A custom capture may explicitly select a raw program input. Only inferred
    # ordinary Servo items use accepted-command mirrors.
    config = {**config, 'public_servo_recording_topics': {
        item['topic']: item['type'] for item in subscriptions if item.get('public_servo')}}
    context = None
    executor = None
    node = None
    qos_observer = None
    from .recording_frame_log import RecordingFrameLog
    frame_log = RecordingFrameLog('dds_'+str(config.get('_recording_reader_group', 'all')))
    counters = {
        "received": 0,
        "recorded": 0,
        "throttled": 0,
        "rejected": 0,
        "serialization_errors": 0,
        "preroll_recorded": 0,
        "outside_capture_window": 0,
        "invalid_header_fallbacks": 0,
    }
    timestamps = {str(item["topic"]): deque(maxlen=120) for item in subscriptions}
    message_counts = {str(item["topic"]): 0 for item in subscriptions}
    latest_clock_info: dict[str, tuple[float, float]] = {}
    seen_in_prepared: set[str] = set()
    gate = RateGate()
    sensor_window = capture_window is not None
    # A publication-owned action already has its own pre-roll. Its DDS copy is
    # subscribed only during capture for health reporting and never recorded twice.
    idle_candidates = [item for item in subscriptions
                       if item['topic'] != '/action/joint_states' or not config.get('record_action_at_publication')]
    idle_subscriptions = idle_monitoring_subscriptions(idle_candidates, buffer_sensors=sensor_window)
    warm_topics = {item['topic'] for item in idle_subscriptions if sensor_window and buffered_sensor(item)}
    preroll = SensorPreroll(warm_topics) if sensor_window else StatePreroll()
    capture_active = False
    max_rates = {str(item['topic']): float(item.get('max_hz', 0.))
                 for item in subscriptions}

    def record_event(event, received_at, *, historical=False):
        if sensor_window and capture_window.enabled():
            allowed, clock = capture_window.allows(event)
            if not allowed:
                counters['outside_capture_window'] += 1
                return
            if clock == 'invalid_header':
                counters['invalid_header_fallbacks'] += 1
        if not gate.allow(event['topic'], max_rates[event['topic']], received_at):
            counters['throttled'] += 1
            return
        if enqueue(event):
            counters['recorded'] += 1
            if historical:
                counters['preroll_recorded'] += 1
        else:
            # enqueue_record owns the shared drop counts and returns False
            # on rejection. Count the reader outcome without counting it twice.
            counters['rejected'] += 1

    def begin_capture():
        nonlocal capture_active
        if capture_active:
            return
        capture_active = True
        # Historical receive times also drive configured limits. Applying one
        # current time to the whole batch would incorrectly discard all but one.
        for received_at, event in preroll.snapshot(time.monotonic()):
            if sensor_window and not capture_window.enabled():
                if capture_window.motion_snapshot.value:
                    # Only pre-start evidence for the first live state row. Earlier
                    # state messages would create artificial leading snapshot rows.
                    from .motion_capture_projection import COMMAND, GRIPS
                    evidence = (event['topic'] in (COMMAND, GRIPS)
                                or event['msg_type'] in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'))
                    if not evidence or time.monotonic()-received_at > .25:
                        continue
                elif event['topic'] not in _STATE_PREROLL_TOPICS or time.monotonic()-received_at > .25:
                    continue
            record_event(event, received_at, historical=True)

    def enqueue(event):
        from .topic_recorder import enqueue_record
        if sensor_window:
            return enqueue_record(ingress_resources, event, capture_window=capture_window)
        return enqueue_record(ingress_resources, event)

    # The dictionary of ROS handles is keyed by DDS source, not by MCAP channel.
    idle_readers = [(item, source) for item in idle_subscriptions
                    for source in (recording_inputs(item['topic'], config) if item.get('public_servo')
                                   else (item['topic'],))]
    reliable_warm_sources = {source for item, source in idle_readers if item.get('public_servo')
                             or item['topic'] in {'/status/motion/grip_targets', '/status/motion/grip_states'}}
    idle_topics = {source for _, source in idle_readers}
    ros_subscriptions: dict[str, Any] = {}
    subscription_modes: dict[str, str] = {}
    prepared_until = 0.0
    capture_seen = False
    has_capture_subscriptions = False

    def publish_status(state: str, error: str | None = None) -> None:
        now = time.monotonic()
        _put_latest(
            status_queue,
            {
                "state": state,
                "active": accepting_event.is_set(),
                "active_subscriptions": len(ros_subscriptions),
                "idle_monitor_subscriptions": len(
                    idle_topics.intersection(ros_subscriptions)
                ),
                "capture_subscriptions": len(
                    set(ros_subscriptions).difference(idle_topics)
                ),
                "subscriptions": [str(item["topic"]) for item in subscriptions],
                "topic_health": _health_snapshot(
                    subscriptions,
                    timestamps,
                    message_counts,
                    now,
                    {source.removeprefix('/internal/recording') for source in ros_subscriptions},
                    clock_info=latest_clock_info,
                ),
                "pid": __import__("os").getpid(),
                "priority": "normal" if normal_priority else "low",
                "reader_group": config.get('_recording_reader_group', 'all'),
                "frame_interval_log": frame_log.status(),
                "state_preroll_ms": 250. if sensor_window else preroll.seconds * 1000,
                "history_retention_ms": preroll.seconds * 1000,
                "capture_window": capture_window.snapshot() if sensor_window else {},
                "preroll_byte_budget": preroll.byte_budget,
                "preroll_budget_evicted_bytes": getattr(preroll, 'evicted_bytes', 0),
                "warm_qos_override": {
                    'reliability': 'BEST_EFFORT',
                    'topics': sorted(source for source, mode in subscription_modes.items()
                                     if mode == 'warm' and source not in reliable_warm_sources),
                    'scope': 'ordinary warm sensors excluding reliable Servo events and logical grip samples',
                } if sensor_window else None,
                "preroll_buffered_messages": len(preroll.samples),
                "error": error,
                **counters,
            },
        )

    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from ..control.ros_executor import create_single_threaded_executor
        from ..control.qos_event_observer import QosEventObserver
        from rclpy.qos import qos_profile_sensor_data
        from ..control.ros_qos import recording_subscription_qos
        if sensor_window:
            from ..control.ros_qos import warm_recording_subscription_qos
        from rosidl_runtime_py.utilities import get_message

        import fcntl
        domain_id = int(config.get("domain_id", 14))
        context = Context()
        node_name = f"{config.get('node_name', 'hc_teleop_middleware')}_recorder"
        with open("/tmp/hc_fastrtps_participant.lock", "a+") as _participant_lock:
            fcntl.flock(_participant_lock.fileno(), fcntl.LOCK_EX)
            rclpy.init(args=[], context=context, domain_id=domain_id)
            node = rclpy.create_node(
                node_name,
                context=context,
                enable_rosout=False,
                start_parameter_services=False,
            )
        executor = create_single_threaded_executor(SingleThreadedExecutor, context=context)
        executor.add_node(node)
        qos_observer = QosEventObserver([node])
        qos_observer.start()

        def create_subscription(item: dict[str, Any], source: str, *, recording: bool,
                                warm: bool = False) -> None:
            topic = str(item["topic"])
            mode = 'warm' if warm else 'recording' if recording else 'idle'
            if source in ros_subscriptions:
                if subscription_modes[source] == mode:
                    return
                node.destroy_subscription(ros_subscriptions.pop(source))
                subscription_modes.pop(source, None)
            msg_type = str(item["type"])
            max_hz = float(item.get("max_hz", 0.0))
            message_type = get_message(msg_type)

            def callback(
                raw_data: bytes,
                *,
                topic: str = topic,
                msg_type: str = msg_type,
                max_hz: float = max_hz,
            ) -> None:
                nonlocal capture_active
                entry_mono_ns, entry_wall_ns = time.monotonic_ns(), time.time_ns()
                now = entry_mono_ns/1e9
                if accepting_event.is_set() or has_capture_subscriptions:
                    frame_log.offer(topic, source, msg_type, raw_data, entry_wall_ns, entry_mono_ns,
                                    active=accepting_event.is_set())
                counters["received"] += 1
                message_counts[topic] += 1
                timestamps[topic].append(now)
                if isinstance(raw_data, bytes):
                    hdr_sec = _cdr_header_stamp_sec(raw_data, msg_type)
                    if hdr_sec is not None:
                        latest_clock_info[topic] = (hdr_sec, entry_wall_ns / 1e9)
                if has_capture_subscriptions and not accepting_event.is_set() and topic not in seen_in_prepared:
                    seen_in_prepared.add(topic)
                    if len(seen_in_prepared) >= len(subscriptions):
                        publish_status("ready")
                if (topic == '/action/joint_states'
                        and config.get('record_action_at_publication', False)):
                    return  # Publication capture owns data; retain DDS health.
                if not isinstance(raw_data, bytes):
                    counters["serialization_errors"] += 1
                    return
                event = {
                    "kind": "ros_message",
                    "topic": topic,
                    "msg_type": msg_type,
                    "_raw": raw_data,
                    "record_only": source != topic,
                    "stamp_ns": entry_wall_ns,
                }
                if accepting_event.is_set():
                    begin_capture()
                    # Append after taking the start snapshot, so this live
                    # packet cannot be emitted twice in the current capture.
                    if sensor_window:
                        preroll.remember(now, event, allow_extra=has_capture_subscriptions)
                    else:
                        preroll.remember(now, event)
                    record_event(event, now)
                else:
                    capture_active = False
                    if sensor_window:
                        preroll.remember(now, event, allow_extra=has_capture_subscriptions)
                    else:
                        preroll.remember(now, event)

            sub_qos = (
                qos_profile_sensor_data
                if (topic == '/action/joint_states' and config.get('record_action_at_publication', False))
                else (
                    warm_recording_subscription_qos(item) if warm else recording_subscription_qos(item)
                    if recording
                    else qos_profile_sensor_data
                )
            )
            ros_subscriptions[source] = node.create_subscription(
                message_type,
                source,
                callback,
                sub_qos,
                raw=True,
            )
            subscription_modes[source] = mode

        def destroy_subscriptions() -> None:
            for subscription in ros_subscriptions.values():
                node.destroy_subscription(subscription)
            ros_subscriptions.clear()
            subscription_modes.clear()

        def activate_subscriptions() -> None:
            nonlocal prepared_until, capture_seen, capture_active, has_capture_subscriptions
            prepared_until = time.monotonic() + 30.0
            capture_seen = accepting_event.is_set()
            gate.reset()
            capture_active = False
            latest_clock_info.clear()
            seen_in_prepared.clear()
            for topic in timestamps:
                timestamps[topic].clear()
                message_counts[topic] = 0
            for key in counters:
                counters[key] = 0
            # Ordinary recording reuses its persistent warm readers with
            # unchanged DDS identity across capture boundaries. Other streams
            # and snapshot/correction modes use configured recording QoS.
            existing_sources = set(ros_subscriptions)
            newly_created: list[tuple[str, str]] = []
            ordinary = sensor_window and capture_window.enabled()
            for item in subscriptions:
                topic_name = str(item["topic"])
                for source in recording_inputs(topic_name, config):
                    was_new = source not in existing_sources
                    create_subscription(item, source, recording=True,
                                        warm=ordinary and item['topic'] in warm_topics)
                    if was_new:
                        newly_created.append((source, topic_name))
            # Even an all-camera worker needs to restore its warm QoS after a
            # frozen capture that subscribed to the same topics with different QoS.
            has_capture_subscriptions = any(source not in idle_topics or mode == 'recording'
                                            for source, mode in subscription_modes.items())
            # Wait briefly (up to 0.45s) for newly-added capture subscriptions that
            # already have active publishers to complete DDS discovery and receive a
            # first sample before opening the recording gate, then pre-fill SensorPreroll.
            if newly_created and not stop_event.is_set():
                try:
                    pending_topics = {
                        topic_name
                        for source, topic_name in newly_created
                        if node.count_publishers(source) > 0 and message_counts.get(topic_name, 0) == 0
                    }
                except Exception:
                    pending_topics = set()
                if pending_topics:
                    wait_deadline = time.monotonic() + 0.45
                    while (
                        not stop_event.is_set()
                        and not accepting_event.is_set()
                        and time.monotonic() < wait_deadline
                        and any(message_counts.get(t, 0) == 0 for t in pending_topics)
                    ):
                        executor.spin_once(timeout_sec=0.01)
                if sensor_window and capture_window.enabled():
                    preroll_deadline = time.monotonic() + 0.26
                    while (
                        not stop_event.is_set()
                        and not accepting_event.is_set()
                        and time.monotonic() < preroll_deadline
                    ):
                        executor.spin_once(timeout_sec=0.01)
                if not accepting_event.is_set():
                    for t in timestamps:
                        timestamps[t].clear()
                        message_counts[t] = 0
                    for k in counters:
                        counters[k] = 0
            subscriptions_ready_event.set()
            publish_status("ready")

        def deactivate_capture_subscriptions() -> None:
            nonlocal capture_seen, has_capture_subscriptions
            for source in list(ros_subscriptions):
                if source not in idle_topics:
                    node.destroy_subscription(ros_subscriptions.pop(source))
                    subscription_modes.pop(source, None)
            for item, source in idle_readers:
                create_subscription(item, source, recording=False,
                                    warm=item['topic'] in warm_topics)
            capture_seen = False
            has_capture_subscriptions = False
            subscriptions_ready_event.clear()
            publish_status("monitoring")

        for item, source in idle_readers:
            create_subscription(item, source, recording=False,
                                warm=item['topic'] in warm_topics)
        import gc

        gc.collect()
        if hasattr(gc, "freeze"):
            gc.freeze()
        gc.set_threshold(50000, 20, 20)
        publish_status("monitoring" if ros_subscriptions else "standby")
        last_status = time.monotonic()
        while not stop_event.is_set():
            if reset_event.is_set():
                reset_event.clear()
                activate_subscriptions()
            accepting = accepting_event.is_set()
            if accepting:
                capture_seen = True
                begin_capture()
            elif _should_release_subscriptions(
                has_subscriptions=has_capture_subscriptions,
                capture_seen=capture_seen,
                accepting=accepting,
                now=time.monotonic(),
                prepared_until=prepared_until,
            ):
                deactivate_capture_subscriptions()
            if not accepting:
                capture_active = False
            if ros_subscriptions:
                before = counters["received"]
                executor.spin_once(timeout_sec=0.02)
                if counters["received"] != before:
                    for _ in range(128):
                        if (
                            stop_event.is_set()
                            or accepting_event.is_set() != accepting
                            or reset_event.is_set()
                        ):
                            break
                        step_before = counters["received"]
                        executor.spin_once(timeout_sec=0.0)
                        if counters["received"] == step_before:
                            break
            else:
                stop_event.wait(0.05)
            now = time.monotonic()
            status_interval = (
                0.05
                if (has_capture_subscriptions and not accepting and len(seen_in_prepared) < len(subscriptions))
                else 0.5
            )
            if now - last_status >= status_interval:
                publish_status(
                    "recording"
                    if accepting
                    else "ready"
                    if has_capture_subscriptions
                    else "monitoring"
                    if ros_subscriptions
                    else "standby"
                )
                last_status = now
    except Exception as exc:
        publish_status(
            "error",
            f"{type(exc).__name__}: {exc}\n{traceback.format_exc(limit=8)}",
        )
    finally:
        frame_log.close()
        if qos_observer is not None:
            try:
                qos_observer.close()
            except Exception:
                pass
        if executor is not None:
            try:
                if node is not None:
                    executor.remove_node(node)
                executor.shutdown(timeout_sec=2.0)
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if context is not None:
            try:
                context.try_shutdown()
            except Exception:
                pass
        publish_status("stopped")


class RosRecordingExecutor:
    """Independent raw readers share one immutable recording window/ingress."""

    def __init__(self, config: dict[str, Any], recorder: TopicRecorder):
        self.config = config
        self.recorder = recorder
        # The mode is known only after TaskRecorder freezes its capture plan.
        # Reconcile readers before opening ingress, never at the first frame.
        base = getattr(recorder, 'recorder', recorder)
        base.prepare_capture_window = self.prepare_recording
        self._capture_window = None if getattr(base, '_reusable', False) else getattr(base, '_capture_window', None)
        if self._capture_window is not None:
            # First ordinary preflight must not briefly replace the warm
            # readers with configured ones and then recreate them again when
            # the first writer freezes its ordinary capture metadata. Snapshot
            # metadata explicitly changes the mode before its final preflight.
            self._capture_window.reset(True)
        self.domain_id = int(config.get("domain_id", 14))
        self.subscriptions = recording_subscriptions(config)
        self._mp = mp.get_context("spawn")
        self._stop_event = self._mp.Event()
        self._reset_event = self._mp.Event()
        self._subscriptions_ready_event = self._mp.Event()
        self._status_queue = self._mp.Queue(maxsize=4)
        self._process: Any = None
        groups = recording_reader_groups(config, self.subscriptions)
        self._isolated_readers = groups[0][0] != 'all'
        legacy_profile_name = Path(config.get('legacy_control_profile') or '').name
        self._normal_priority = (
            legacy_profile_name in {'x1', 'x1l'} and isolated_control_process_enabled(config)
        )
        self._workers = []
        for index, (name, items) in enumerate(groups):
            self._workers.append(dict(name=name, subscriptions=items, process=None, status={},
                reset=self._reset_event if index == 0 else self._mp.Event(),
                ready=self._subscriptions_ready_event if index == 0 else self._mp.Event(),
                status_queue=self._status_queue if index == 0 else self._mp.Queue(maxsize=4)))
        self._gate = RateGate()
        self._lock = threading.Lock()
        self._status: dict[str, Any] = {
            "state": "disabled" if not config.get("enabled", True) else "starting",
            "domain_id": self.domain_id,
            "node_name": f"{config.get('node_name', 'hc_teleop_middleware')}_recorder",
            "subscriptions": [item["topic"] for item in self.subscriptions],
            "received": 0,
            "recorded": 0,
            "throttled": 0,
            "rejected": 0,
            "serialization_errors": 0,
            "preroll_recorded": 0,
            "state_preroll_ms": 250.0,
            "topic_health": {},
            "priority": "normal" if self._normal_priority else "low",
            "error": None,
        }

    def start(self) -> None:
        if not self.config.get("enabled", True) or self._process is not None:
            return
        resources = self.recorder.ipc_resources()
        event_queue, accepting_event, dropped_counter = resources[:3]
        self._stop_event.clear()
        for worker in self._workers:
            worker['ready'].clear()
            worker_config = self.config
            if self._isolated_readers:
                worker_config = {**self.config,
                    'node_name': self.config.get('node_name', 'hc_teleop_middleware')+'_'+worker['name'],
                    '_normal_recording_priority': self._normal_priority, '_recording_reader_group': worker['name']}
            worker['process'] = self._mp.Process(
                target=_raw_recording_process,
                args=(worker_config, worker['subscriptions'], event_queue, accepting_event,
                    dropped_counter, self._stop_event, worker['reset'], worker['ready'],
                    worker['status_queue'], resources, self._capture_window),
                name='ros-cdr-recorder-'+worker['name'] if self._isolated_readers else 'ros-cdr-recorder',
                daemon=True)
            worker['process'].start()
            if self._process is None:
                self._process = worker['process']  # Existing primary-reader diagnostics.

    def stop(self) -> None:
        processes = [worker['process'] for worker in self._workers if worker['process'] is not None]
        if not processes:
            return
        self._stop_event.set()
        while any(process.is_alive() for process in processes):
            for process in processes:
                process.join(timeout=.05)
            self._refresh_status()
            # A multiprocessing feeder can still be flushing accepted image
            # bytes. Normal stop must not kill it and silently truncate them.
            with self._lock:
                self._status.update(state='draining', active=False)
            if self.recorder.status().get('error'):
                raise RuntimeError('writer failed while ROS input was draining; source is incomplete')
        self._process = None
        for worker in self._workers:
            worker['process'] = None
        with self._lock:
            self._status.update(state="stopped", active=False)

    def _refresh_status(self) -> None:
        for worker in self._workers:
            while True:
                try:
                    worker['status'] = worker['status_queue'].get_nowait()
                except queue.Empty:
                    break
            process = worker['process']
            if process is not None and not process.is_alive() and worker['status'].get('state') not in {'error', 'stopped'}:
                if self._stop_event.is_set() and process.exitcode == 0:
                    worker['status'].update(state='stopped', active=False)
                else:
                    worker['status'].update(state='error', error=(
                        f"{worker['name']} recording process exited with code {process.exitcode}"))
        states = [worker['status'] for worker in self._workers if worker['status']]
        if not states:
            return
        if len(self._workers) == 1:
            combined = dict(states[0])
        else:
            combined = dict(states[0])
            for key in ('received', 'recorded', 'throttled', 'rejected', 'serialization_errors',
                        'preroll_recorded', 'outside_capture_window', 'invalid_header_fallbacks',
                        'active_subscriptions', 'idle_monitor_subscriptions', 'capture_subscriptions',
                        'preroll_buffered_messages', 'preroll_budget_evicted_bytes'):
                combined[key] = sum(state.get(key, 0) for state in states)
            combined['topic_health'] = {topic: health for state in states for topic, health in state.get('topic_health', {}).items()}
            combined['subscriptions'] = [item['topic'] for item in self.subscriptions]
            errors = [state['error'] for state in states if state.get('error')]
            combined['error'] = '; '.join(errors) or None
            if errors:
                combined['state'] = 'error'
            elif all(state.get('state') == 'stopped' for state in states):
                combined['state'] = 'stopped'
            elif any(state.get('active') for state in states):
                combined['state'] = 'recording'
            elif len(states) != len(self._workers):
                combined['state'] = 'starting'
            elif all(state.get('state') == 'ready' for state in states):
                combined['state'] = 'ready'
            else:
                combined['state'] = 'monitoring'
            combined['active'] = any(state.get('active') for state in states)
            combined['warm_qos_override'] = (dict(reliability='BEST_EFFORT',
                topics=[topic for state in states for topic in (state.get('warm_qos_override') or {}).get('topics', [])],
                scope='ordinary warm sensors excluding reliable Servo events and logical grip samples')
                if any(state.get('warm_qos_override') is not None for state in states) else None)
        combined['readers'] = [{**worker['status'], 'group': worker['name']} for worker in self._workers]
        with self._lock:
            self._status.update(combined)

    def status(self) -> dict[str, Any]:
        self._refresh_status()
        with self._lock:
            result = dict(self._status)
            result["topic_health"] = dict(self._status.get("topic_health", {}))
            return result

    def get_topic_health(self) -> dict[str, Any]:
        return dict(self.status().get("topic_health", {}))

    def prepare_recording(self) -> None:
        if not self.config.get("enabled", True):
            return
        if self._process is None:
            self.start()
        self._gate.reset()
        for worker in self._workers:
            worker['ready'].clear()
            worker['reset'].set()
        with self._lock:
            self._status.update(
                received=0,
                recorded=0,
                throttled=0,
                rejected=0,
                serialization_errors=0,
                preroll_recorded=0,
            )
        deadline = time.monotonic()+5.
        for worker in self._workers:
            if not worker['ready'].wait(timeout=max(0., deadline-time.monotonic())):
                self._refresh_status()
                error = self._status.get('error')
                raise TimeoutError(f"ROS {worker['name']} recording subscriptions did not become ready within 5 seconds"
                    + (f": {error}" if error else ''))

    def _resolve_ready_timeout_sec(self, override: float | None = None) -> float:
        if override is not None:
            return max(0.0, float(override))
        raw = self.config.get("startup_ready_timeout_sec")
        if raw is None:
            raw = os.environ.get("HC_RECORDING_READY_TIMEOUT_SEC", "0.5")
        try:
            return max(0.0, float(raw))
        except (TypeError, ValueError):
            return 0.5

    def wait_for_required_topics(
        self,
        required_topics: list[str] | set[str] | tuple[str, ...] | None = None,
        *,
        timeout: float | None = None,
        poll_interval: float = 0.02,
    ) -> dict[str, Any]:
        """Wait boundedly for all required recording topics to receive at least one frame."""
        if required_topics is None:
            required = [
                str(item["topic"])
                for item in self.subscriptions
                if not item.get("optional", False) and not item.get("ordinary_public", False)
            ]
        else:
            required = list(dict.fromkeys(str(t) for t in required_topics))

        timeout_sec = self._resolve_ready_timeout_sec(timeout)
        if not required:
            return {
                "ready": True,
                "waited_sec": 0.0,
                "timeout_sec": timeout_sec,
                "required_count": 0,
                "ready_topics": [],
                "missing_topics": [],
                "reason": "",
            }

        start = time.monotonic()
        deadline = start + timeout_sec
        step = max(0.005, float(poll_interval))
        while True:
            health = self.get_topic_health()
            ready, missing = evaluate_required_topics_readiness(required, health)
            now = time.monotonic()
            if not missing or now >= deadline:
                waited = round(max(0.0, now - start), 3)
                reason = (
                    ""
                    if not missing
                    else f"录制启动就绪等待超时 ({timeout_sec:.2f}s)，以下必选话题未收到首帧: {', '.join(missing)}"
                )
                return {
                    "ready": not missing,
                    "waited_sec": waited,
                    "timeout_sec": timeout_sec,
                    "required_count": len(required),
                    "ready_topics": ready,
                    "missing_topics": missing,
                    "reason": reason,
                }
            time.sleep(min(step, max(0.0, deadline - now)))

    def _handle_message(
        self,
        raw_data: bytes,
        *,
        topic: str,
        msg_type: str,
        max_hz: float,
    ) -> None:
        """Exercise immediate live CDR ingress; pre-roll runs in the child."""
        if not self.recorder.is_recording():
            return
        now = time.monotonic()
        with self._lock:
            self._status["received"] += 1
        if not self._gate.allow(topic, max_hz, now):
            with self._lock:
                self._status["throttled"] += 1
            return
        if not isinstance(raw_data, bytes):
            with self._lock:
                self._status["serialization_errors"] += 1
            return
        event = {
                "kind": "ros_message",
                "topic": topic,
                "msg_type": msg_type,
                "_raw": raw_data,
                "stamp_ns": time.time_ns(),
            }
        window = getattr(self.recorder, '_capture_window', None)
        if window is not None and window.enabled():
            allowed, clock = window.allows(event)
            if not allowed:
                with self._lock:
                    self._status['outside_capture_window'] = self._status.get('outside_capture_window', 0)+1
                return
        accepted = self.recorder.record(event)
        with self._lock:
            self._status["recorded" if accepted else "rejected"] += 1
