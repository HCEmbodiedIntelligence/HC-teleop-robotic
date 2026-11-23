from __future__ import annotations

import copy
import logging
import queue
import math
import re
import sys
import threading
import time
import traceback
from collections import Counter, deque
from dataclasses import dataclass
from typing import Any, Callable

from .control_ownership import ControlToken
from ..protocol import envelope
from ..recording.replay_alignment import HandAlignmentTrack, ReplayAlignmentPlanner
from ..robot.robot_api import SERVO_J_COMMANDED_STATE


EventCallback = Callable[[dict[str, Any], list[str]], None]

@dataclass
class _GripReturnHold:
    token: ControlToken
    output_epoch: int
    deadline_ns: int
    positions: dict[str, float]
    mode: str = 'return'
    next_send_ns: int = 0
    sent: bool = False


_HANDOVER_HOLD_SPEC = {
    'return': dict(
        attr='_return_hold',
        begin_state='RETURNING',
        states=frozenset({'RETURNING', 'AUTO'}),
        source='motion',
        frame_id='hc-dagger/return-hold',
        open_event='grip_return_hold_open',
        close_event='grip_return_hold_closed',
        close_reason='first model arm command published',
        require_grip=False,
        fault_on_deadline=True,
        deadline_reason='Grip return timed out waiting for the first model arm command',
        feedback_fault='Grip return hold requires fresh arm feedback',
        pose_fault='Grip return hold pose is outside the joint limits',
        stale_fault='Grip return hold feedback stale or outside the arm safety envelope',
    ),
    'takeover': dict(
        attr='_takeover_hold',
        begin_state='TAKEOVER',
        states=frozenset({'TAKEOVER', 'MANUAL'}),
        source='vr',
        frame_id='hc-dagger/takeover-hold',
        open_event='grip_takeover_hold_open',
        close_event='grip_takeover_hold_closed',
        close_reason='first manual arm command published',
        require_grip=True,
        fault_on_deadline=False,
        deadline_reason='Grip takeover timed out waiting for the first manual arm command',
        feedback_fault='Grip takeover hold requires fresh arm feedback',
        pose_fault='Grip takeover hold pose is outside the joint limits',
        stale_fault='Grip takeover hold feedback stale or outside the arm safety envelope',
    ),
}
_HOLD_ATTR_BY_SOURCE = {'motion': '_return_hold', 'vr': '_takeover_hold'}


DEFAULT_TOPIC_STANDARDS: dict[str, dict[str, float]] = {
    "/status/hardware/ready": {"target_hz": 100.0, "min_hz": 10.0},
    "/observation/joint_states": {"target_hz": 100.0, "min_hz": 20.0},
    "/action/joint_states": {"target_hz": 100.0, "min_hz": 20.0},
    "/control/solver/joint_targets": {"target_hz": 100.0, "min_hz": 20.0},
    "/status/solver/joint_states": {"target_hz": 100.0, "min_hz": 20.0},
    "/control/solver/ee_targets": {"target_hz": 60.0, "min_hz": 20.0},
    "/action/ee_poses": {"target_hz": 60.0, "min_hz": 20.0},
    "/observation/ee_poses": {"target_hz": 60.0, "min_hz": 20.0},
    "/action/base/command": {"target_hz": 60.0, "min_hz": 10.0},
    "/action/left_hand/joint_states": {"target_hz": 10.0, "min_hz": 1.0},
    "/action/right_hand/joint_states": {"target_hz": 10.0, "min_hz": 1.0},
    "/observation/hands/joint_states": {"target_hz": 10.0, "min_hz": 1.0},
    "/observation/hands/triggers": {"target_hz": 10.0, "min_hz": 1.0},
    "/observation/hands/vibration_feedback": {"target_hz": 10.0, "min_hz": 1.0},
    "/observation/ee_wrenches": {"target_hz": 100.0, "min_hz": 20.0},
    "/observation/cameras/head/color/compressed": {"target_hz": 30.0, "min_hz": 10.0},
    "/observation/cameras/head/depth/compressed": {"target_hz": 30.0, "min_hz": 10.0},
    "/observation/cameras/head/calibration": {"target_hz": 2.0, "min_hz": 0.2},
    "/observation/cameras/head/extrinsics": {"target_hz": 2.0, "min_hz": 0.2},
    "/observation/head/pose": {"target_hz": 60.0, "min_hz": 20.0},
    "/action/head/pose": {"target_hz": 60.0, "min_hz": 20.0},
    "/observation/cameras/overhead/color/compressed": {"target_hz": 30.0, "min_hz": 10.0},
    "/observation/cameras/d405_left/color/compressed": {"target_hz": 30.0, "min_hz": 10.0},
    "/observation/cameras/d405_right/color/compressed": {"target_hz": 30.0, "min_hz": 10.0},
    "/observation/cameras/d405_left/depth/compressed": {"target_hz": 30.0, "min_hz": 10.0},
    "/observation/cameras/d405_right/depth/compressed": {"target_hz": 30.0, "min_hz": 10.0},
    "/status/teleop": {"target_hz": 10.0, "min_hz": 2.0},
    "/vrdata": {"target_hz": 60.0, "min_hz": 30.0},
    "/tf": {"target_hz": 20.0, "min_hz": 5.0},
}


def _copy_actor_message(message: Any) -> Any:
    """Copy incoming JointState targets without deep-copy traversal overhead."""
    name = getattr(message, 'name', None)
    position = getattr(message, 'position', None)
    header = getattr(message, 'header', None)
    stamp = getattr(header, 'stamp', None)
    velocity = getattr(message, 'velocity', None)
    effort = getattr(message, 'effort', None)
    if (header is None or stamp is None or name is None or position is None
            or velocity is None or effort is None):
        return copy.deepcopy(message)
    try:
        cloned = type(message)()
        cloned.header.stamp.sec = stamp.sec
        cloned.header.stamp.nanosec = stamp.nanosec
        cloned.header.frame_id = header.frame_id
        cloned.name = list(name)
        cloned.position = list(position)
        cloned.velocity = list(velocity)
        cloned.effort = list(effort)
        return cloned
    except (AttributeError, TypeError, ValueError):
        return copy.deepcopy(message)


class TopicHealthTracker:
    """Track message rate and quality for a subscribed ROS topic."""

    def __init__(
        self,
        topic: str,
        msg_type: str,
        target_hz: float = 0.0,
        min_hz: float = 0.0,
        record_enabled: bool = False,
    ):
        self.topic = topic
        self.msg_type = msg_type
        default_std = DEFAULT_TOPIC_STANDARDS.get(topic, {"target_hz": 10.0, "min_hz": 1.0})
        self.target_hz = float(target_hz or default_std["target_hz"])
        self.min_hz = float(min_hz or default_std["min_hz"])
        self.record_enabled = record_enabled
        self.messages = 0
        self.last_stamp = 0.0
        self._timestamps: deque[float] = deque(maxlen=40)
        self._lock = threading.Lock()

    def record_message(self, now: float) -> None:
        with self._lock:
            self.messages += 1
            self.last_stamp = now
            self._timestamps.append(now)

    def compute_hz(self, now: float) -> float:
        with self._lock:
            if not self._timestamps or (now - self.last_stamp > 1.8):
                return 0.0
            if len(self._timestamps) < 2:
                return 0.0
            dt = self._timestamps[-1] - self._timestamps[0]
            if dt <= 0.0001:
                return 0.0
            return (len(self._timestamps) - 1) / dt

    def status(self, now: float) -> dict[str, Any]:
        with self._lock:
            messages = self.messages
            last_stamp = self.last_stamp
            timestamps = list(self._timestamps)
            timestamps_len = len(timestamps)
            dt = (timestamps[-1] - timestamps[0]) if timestamps_len >= 2 else 0.0

        if not timestamps_len or (now - last_stamp > 1.8):
            hz = 0.0
        elif timestamps_len < 2 or dt <= 0.0001:
            hz = 0.0
        else:
            hz = round((timestamps_len - 1) / dt, 1)

        has_data = messages > 0 and (now - last_stamp <= 1.8)
        if not has_data:
            state = "no_data"
            message = "未检测到消息发布 (0 Hz)"
        elif self.min_hz > 0 and hz < self.min_hz:
            state = "low_rate"
            message = f"频率偏低 ({hz:.1f} Hz < 标准 {self.min_hz:.1f} Hz)"
        else:
            state = "ok"
            message = f"正常 ({hz:.1f} Hz)"

        intervals = [later - earlier for earlier, later in zip(timestamps, timestamps[1:])]
        max_gap_ms = round(max(intervals) * 1000.0, 1) if intervals else None
        if intervals:
            ordered = sorted(intervals)
            p95_gap_ms = round(ordered[int((len(ordered) - 1) * 0.95)] * 1000.0, 1)
        else:
            p95_gap_ms = None

        return {
            "topic": self.topic,
            "type": self.msg_type,
            "messages": messages,
            "hz": hz,
            "target_hz": self.target_hz,
            "min_hz": self.min_hz,
            "record_enabled": self.record_enabled,
            "has_data": has_data,
            "state": state,
            "message": message,
            "last_received_age": round(now - last_stamp, 2) if last_stamp > 0 else None,
            "max_gap_ms": max_gap_ms,
            "p95_gap_ms": p95_gap_ms,
        }


class RosBridge:
    """Run rclpy in its own thread and expose thread-safe bridge operations."""
    COMMAND_CHANNELS = ('arms', 'right_hand', 'left_hand', 'other')
    supports_replay_alignment = True

    def __init__(
        self,
        config: dict[str, Any],
        on_event: EventCallback,
        on_frame: Callable[[str, Any], None] | None = None,
        camera_topic: str = "",
        camera_topics: list[str] | None = None,
    ):
        self.config = config
        # The isolated host enables this private path; default behaviour stays
        # compatible with deployments that have not enabled the control actor.
        self._control_actor_mode = config.get('_control_actor_mode') is True
        self._actor_thread_ident = None
        self._actor_dispatching = False
        self._actor_dispatch_epoch = None
        self._actor_dispatch_gripper_revision = None
        self._actor_pumping = False
        self._actor_callback_count = 0
        self._actor_targets = {}
        self._actor_replay = {}
        self._actor_urgent = deque(maxlen=8)
        self._actor_counts = Counter()
        self._actor_flush_commands = None
        self._actor_wake = None
        self._qos_event_observer = None
        self._public_api = None
        self._legacy_enabled = bool(config.get("legacy_control_profile"))
        self._command_channels = self.COMMAND_CHANNELS
        if config.get("servo_j_profile"):
            self._command_channels += ('left_arm', 'right_arm')
        if config.get("robot_api_profile"):
            from ..robot.robot_api import RobotApiProfile
            self._public_api = RobotApiProfile(config["robot_api_profile"])
        self.on_event = on_event
        self.on_frame = on_frame
        self.camera_topic = str(camera_topic)
        self.camera_topics = {
            str(topic) for topic in (camera_topics or []) if str(topic)
        }
        if self.camera_topic:
            self.camera_topics.add(self.camera_topic)
        self._stop = threading.Event()
        self._commands: queue.Queue[tuple[str, Any]] = queue.Queue(maxsize=1000)
        self._thread: threading.Thread | None = None
        self._lock = threading.RLock()
        self._callback_timing_lock = threading.Lock()
        self._telemetry_count_lock = threading.Lock()
        self._telemetry_messages = 0
        self._callback_timings = {}
        self._slow_callbacks = deque(maxlen=32)
        self._command_timing_sequence = 0
        self._command_stage_timings = {}
        self._slow_command_stages = deque(maxlen=32)
        self._control_contention = deque(maxlen=64)
        self._command_contention_last_ns = 0
        self._contention_thread = None
        self._boundary = None
        self._return_hold = None
        self._takeover_hold = None
        self._permit_sender = None
        self._action_sink = lambda evidence: None
        from .control_ownership import ControlOwnership
        self.ownership = ControlOwnership(
            lock=self._lock, ros_clock=lambda: int(self._ros_now() * 1e9),
            revoke=self._ownership_revoke, permit=self._ownership_permit,
            required_peers=("solver", "teleop") if self._legacy_enabled else ("motion", "teleop"),
            recording_enabled=config.get("intervention", {}).get("automatic_recording", True),
            right_gripper_override=self._legacy_enabled, begin_return_hold=self._begin_return_hold,
            begin_takeover_hold=self._begin_takeover_hold)
        self._trackers: dict[str, TopicHealthTracker] = {}
        mux_config = config.get("command_mux", {})
        self._mux_enabled = bool(mux_config.get("enabled", True))
        self._command_source = str(mux_config.get("source", "vr"))
        self._mux_output_topic = str(mux_config.get("output_topic", "/action/joint_states"))
        self._command_output_enabled = True
        self._hardware_ready = False
        self._hardware_ready_last = -math.inf
        self._ready_timeout = float(mux_config.get('hardware_ready_timeout_sec', 0.5))
        if not math.isfinite(self._ready_timeout) or self._ready_timeout <= 0:
            raise ValueError('hardware_ready_timeout_sec must be positive and finite')
        self._ros_now = time.time
        self._control_clock = None
        self._source_cutoff = -math.inf
        self._source_stamps = {}
        self._output_epoch = 0
        self._hardware_enable_sent_epoch = None
        self._replay_active = False
        self._replay_home_available = False
        self._replay_home_publisher = None
        self._replay_alignment: ReplayAlignmentPlanner | None = None
        self._replay_alignment_status: dict[str, Any] = {
            "state": "idle",
            "error": "",
            "max_diff_rad": 0.0,
        }
        self._mux_received = {"vr": 0, "exoskeleton": 0, "motion": 0}
        self._mux_last_received = {"vr": 0.0, "exoskeleton": 0.0, "motion": 0.0}
        self._mux_received_times = {
            "vr": deque(maxlen=300), "exoskeleton": deque(maxlen=300), "motion": deque(maxlen=300)
        }
        self._mux_forwarded_times: deque[float] = deque(maxlen=300)
        self._mux_channel_received = dict.fromkeys(self._command_channels, 0)
        self._mux_channel_forwarded = dict.fromkeys(self._command_channels, 0)
        self._mux_channel_received_times = {channel: deque(maxlen=300) for channel in self._command_channels}
        self._mux_channel_forwarded_times = {channel: deque(maxlen=300) for channel in self._command_channels}
        self._command_channel_boundary = object()
        self._command_channel_cache = {}
        self._mux_forwarded = 0
        self._mux_rejected = 0
        self._mux_rejection_reasons = Counter()
        domain_id = int(config.get("domain_id", 0))
        self._status: dict[str, Any] = {
            "state": "disabled" if not config.get("enabled", True) else "starting",
            "domain_id": domain_id,
            "error": None,
            "subscriptions": [],
            "discovered_topics": [],
            "messages": 0,
            "dropped_commands": 0,
            "topic_health": {},
        }

    def start(self) -> None:
        if not self.config.get("enabled", True):
            return
        self._thread = threading.Thread(target=self._run, name="ros-bridge", daemon=True)
        self._thread.start()
        if self._control_actor_mode:
            return
        self._contention_thread = threading.Thread(
            target=self._watch_control_contention, name='ros-latency-diagnostic', daemon=True)
        self._contention_thread.start()

    def stop(self) -> None:
        self._stop.set()
        wake = getattr(self, '_actor_wake', None)
        if callable(wake):
            wake()
        if self._thread is not None:
            self._thread.join(timeout=5)
        if self._contention_thread is not None:
            self._contention_thread.join(timeout=1)

    def status(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._telemetry_count_lock:
            telemetry_messages = self._telemetry_messages
        # ROS clock reads may release the GIL and wait in C. Never perform
        # them while holding the lock used by the final actuator send.
        ownership = self.ownership.snapshot()
        boundary = self._boundary if self._legacy_enabled else None
        boundary_wall_ns = None
        if boundary is not None:
            read_clock = getattr(boundary, 'clock_now_ns', None)
            boundary_wall_ns = (read_clock() if callable(read_clock)
                                else boundary.node.get_clock().now().nanoseconds)
        with self._lock:
            def recent_rate(samples: deque[float]) -> float:
                recent = [stamp for stamp in samples if now - stamp <= 2.0]
                if len(recent) < 2 or now - recent[-1] > 1.0:
                    return 0.0
                return round((len(recent) - 1) / (recent[-1] - recent[0]), 1)

            result = dict(self._status)
            result['messages'] = telemetry_messages
            if self._control_actor_mode:
                result['control_actor'] = dict(enabled=True, thread_id=self._actor_thread_ident,
                    pending_targets=len(self._actor_targets), pending_replay=len(self._actor_replay),
                    qos_events=(self._qos_event_observer.status()
                                if self._qos_event_observer is not None else None),
                    **self._actor_counts)
            with self._callback_timing_lock:
                result['callback_timings'] = {name:dict(value) for name,value in self._callback_timings.items()}
                result['slow_callbacks'] = list(self._slow_callbacks)
                result['command_stage_timings'] = {name:dict(value) for name,value in self._command_stage_timings.items()}
                result['slow_command_stages'] = list(self._slow_command_stages)
                result['control_contention_samples'] = list(self._control_contention)
            result['ownership'] = ownership
            if self._legacy_enabled and self._boundary:
                result['legacy_control'] = self._boundary.status(wall_ns=boundary_wall_ns)
            trackers = list(self._trackers.items())
            mux_config = self.config.get("command_mux", {})
            ready = self._ready_locked(now)
            result["command_mux"] = {
                "enabled": self._mux_enabled,
                "output_enabled": self._command_output_enabled,
                "hardware_ready": ready,
                "hardware_ready_age": (now - self._hardware_ready_last
                                       if math.isfinite(self._hardware_ready_last) else None),
                "replay_active": self._replay_active,
                "source": self._command_source,
                "vr_topic": mux_config.get("vr_topic", "/control/vr/joint_states"),
                "exoskeleton_topic": mux_config.get(
                    "exoskeleton_topic", "/control/exoskeleton/joint_states"
                ),
                "output_topic": mux_config.get(
                    "output_topic", "/action/joint_states"
                ),
                "control_source_topic": mux_config.get(
                    "control_source_topic", "/control/source"
                ),
                "received": dict(self._mux_received),
                "received_hz": {
                    source: recent_rate(samples)
                    for source, samples in self._mux_received_times.items()
                },
                "last_received_age": {
                    source: round(now - stamp, 2) if stamp else None
                    for source, stamp in self._mux_last_received.items()
                },
                "forwarded": self._mux_forwarded,
                "forwarded_hz": recent_rate(self._mux_forwarded_times),
                "rate_scope": {
                    "received_hz": "per_source_combined_joint_channels",
                    "forwarded_hz": "all_sources_combined_joint_channels",
                    "channels": "per_joint_channel_all_sources",
                },
                "rejected": self._mux_rejected,
                "rejection_reasons": dict(self._mux_rejection_reasons),
            }
            # Snapshot only; rate/gap scans never occupy the authority lock.
            channel_samples = {
                channel: (self._mux_channel_received[channel], self._mux_channel_forwarded[channel],
                          list(self._mux_channel_received_times[channel]),
                          list(self._mux_channel_forwarded_times[channel]))
                for channel in self._command_channels
            }
        result['command_mux']['channels'] = {}
        for channel, (received, forwarded, receives, publishes) in channel_samples.items():
            recent_publishes = [stamp for stamp in publishes if now-stamp <= 2.0]
            gaps = [(later-earlier)*1000 for earlier,later in zip(recent_publishes,recent_publishes[1:])]
            result['command_mux']['channels'][channel] = dict(
                received=received, forwarded=forwarded,
                received_hz=recent_rate(receives), forwarded_hz=recent_rate(publishes),
                max_publication_gap_ms=round(max(gaps), 3) if gaps else None,
                publication_gap_window_sec=2.0,
                last_received_age=round(now-receives[-1], 3) if receives else None,
                last_forwarded_age=round(now-publishes[-1], 3) if publishes else None)
        result["topic_health"] = {
            topic: tracker.status(now) for topic, tracker in trackers
        }
        return result

    def get_topic_health(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            trackers = list(self._trackers.items())
        # Each tracker protects its own history. A slow health snapshot must
        # not hold the actuator authority/publication lock while waiting for it.
        return {topic: tracker.status(now) for topic, tracker in trackers}

    def publish(self, topic: str, msg_type: str, data: dict[str, Any]) -> bool:
        if str(topic) in ("/control/joint_cmd", SERVO_J_COMMANDED_STATE) or "/msg/" not in str(msg_type):
            return False
        if self.ownership.active and self._ownership_control_topic(topic):
            return False
        if self._is_final_joint_command(topic):
            # Final actuator commands must come through the mux, or through the
            # explicitly armed replay path below.  The generic HTTP publisher
            # must never bypass source selection and hardware readiness.
            return False
        return self._enqueue("publish", (topic, msg_type, data))

    def request_manual_home(self) -> bool:
        with self._lock:
            if (not self._legacy_enabled or self.ownership.state != 'MANUAL'
                    or self.ownership.token.source != 'vr' or not self._command_output_enabled
                    or not self._ready_locked(time.monotonic())):
                return False
            return self._enqueue('manual_home', self.ownership.token)

    def _raw_replay_destination_allowed(self, topic: str) -> bool:
        topic = str(topic)
        return not (
            topic == "/vrdata"
            or topic.startswith(("/control/", "/status/", "/events/", "/internal/"))
            or (topic.startswith("/observation/") and topic.endswith("/joint_states"))
        )

    def publish_raw(self, topic: str, msg_type: str, raw_data: bytes) -> bool:
        if not self._raw_replay_destination_allowed(topic):
            return False
        if str(topic) == "/control/joint_cmd" or "/msg/" not in str(msg_type):
            return False
        if self.ownership.active and self._ownership_control_topic(topic):
            return False
        if self._is_final_joint_command(topic):
            with self._lock:
                epoch = self._output_epoch
                if not self._replay_allowed_locked(epoch):
                    return False
            return self._enqueue("replay_raw", (topic, msg_type, raw_data, epoch))
        return self._enqueue("publish_raw", (topic, msg_type, raw_data))

    def _replay_allowed_locked(self, epoch: int) -> bool:
        return (not (self._control_actor_mode and self._stop.is_set())
                and epoch == self._output_epoch and self._replay_active and not self.ownership.active
                and self._command_output_enabled and not self._actor_output_blocked()
                and self._ready_locked(time.monotonic()))

    def begin_replay(self) -> bool:
        """Exclusively arm replay while retaining the normal safety gates."""
        with self._lock:
            if self.ownership.active:
                return False
            if not self.config.get("enabled", True):
                self._replay_active = True
                return True
            if (not self._command_output_enabled or self._actor_output_blocked()
                    or not self._ready_locked(time.monotonic())):
                return False
            self._actor_targets.clear()
            self._replay_home_available = False
            self._replay_active = True
            return True

    def end_replay(self, require_reset: bool = True) -> None:
        with self._lock:
            can_return_home = self._replay_active and require_reset and self._ready_locked(time.monotonic())
            self._revoke_locked()
            self._replay_active = False
            if require_reset:
                # A deliberate dashboard/VR resume is required before any live
                # source can regain ownership of the actuator topic.
                self._command_output_enabled = False
            self._replay_home_available = can_return_home

    def _clear_replay_alignment_locked(self, reason: str = "") -> None:
        planner = self._replay_alignment
        self._replay_alignment = None
        if planner is not None and planner.state in {"aligning", "paused"}:
            if reason:
                planner.abort(reason)
            self._replay_alignment_status = planner.status_dict()

    def start_replay_alignment(
        self,
        arm_raw: bytes,
        hand_raws: dict[str, bytes] | None = None,
    ) -> dict[str, Any]:
        """Validate first replay pose and start smooth alignment if not already there."""
        with self._lock:
            epoch = self._output_epoch
            if not self._replay_allowed_locked(epoch):
                raise ValueError("replay output is not active or hardware is not ready")
            boundary = self._boundary
            legacy = self._legacy_enabled
        if not legacy or boundary is None:
            with self._lock:
                self._replay_alignment = None
                self._replay_alignment_status = {"state": "aligned", "error": "", "max_diff_rad": 0.0}
                return dict(self._replay_alignment_status)

        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import JointState

        arm_msg = deserialize_message(arm_raw, JointState)
        if self._public_api is not None:
            self._public_api.convert_message(arm_msg, to_model=True)

        wall_ns = boundary.clock_now_ns()
        with self._lock:
            last_stamp = max((boundary.last_command_stamp.get(n, 0) for n in boundary.limits), default=0)
        stamp_ns = max(wall_ns, last_stamp + 1)
        arm_msg.header.stamp.sec, arm_msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        prepared_arm = boundary.prepare(arm_msg)
        if prepared_arm is None:
            raise ValueError(f"replay initial pose rejected: {boundary.last_rejection or 'invalid pose'}")
        arm_target_msg = prepared_arm[0]
        arm_names = tuple(arm_target_msg.name)
        goal_positions = {name: float(pos) for name, pos in zip(arm_target_msg.name, arm_target_msg.position)}

        control = boundary.teleop.get("control", {})
        configured_home = control.get("home_joint_names")
        candidates = list(configured_home) if configured_home is not None else list(boundary.arms)
        align_joints = tuple(
            n for n in candidates if n in goal_positions and math.isfinite(goal_positions[n])
        )
        if not align_joints:
            align_joints = tuple(
                n for n in boundary.arms if n in goal_positions and math.isfinite(goal_positions[n])
            )

        hand_tracks: dict[str, HandAlignmentTrack] = {}
        grippers = boundary.teleop.get("grippers", {})
        topic_to_side = {
            str(grippers[s]["finger_topic"]): s
            for s in boundary.hands
            if s in grippers and "finger_topic" in grippers[s]
        }
        for h_topic, h_raw in (hand_raws or {}).items():
            side = topic_to_side.get(str(h_topic))
            if side is None:
                continue
            h_msg = deserialize_message(h_raw, JointState)
            if self._public_api is not None:
                self._public_api.convert_message(h_msg, to_model=True)
            h_msg.header.stamp.sec, h_msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            prepared_hand = boundary.prepare(h_msg)
            if prepared_hand is None:
                raise ValueError(
                    f"replay initial {side} hand pose rejected: {boundary.last_rejection or 'invalid pose'}"
                )
            hand_target = prepared_hand[0]
            h_names = tuple(hand_target.name)
            hand_set = set(boundary.hands[side])
            h_goal: dict[str, float] = {}
            h_extras: dict[str, float] = {}
            for name, pos in zip(h_names, hand_target.position):
                val = float(pos)
                if name in hand_set and math.isfinite(val):
                    h_goal[name] = val
                else:
                    h_extras[name] = val
            with self._lock:
                h_cur = {}
                for name, g_val in h_goal.items():
                    last_cmd = boundary.last_command.get(name)
                    if last_cmd is not None and math.isfinite(float(last_cmd)):
                        h_cur[name] = float(last_cmd)
                    elif name in boundary.positions and boundary.fresh((name,), now=time.monotonic(), wall_ns=boundary.clock_now_ns()):
                        h_cur[name] = float(boundary.positions[name])
                    else:
                        h_cur[name] = g_val
            hand_tracks[side] = HandAlignmentTrack(
                side=side,
                topic=str(h_topic),
                joint_names=h_names,
                goal=h_goal,
                current=h_cur,
                extras=h_extras,
            )

        now_mono = time.monotonic()
        with self._lock:
            if not self._replay_allowed_locked(epoch):
                raise ValueError("replay output revoked while preparing alignment")
            if not boundary.fresh(set(align_joints), now=now_mono, wall_ns=boundary.clock_now_ns()):
                raise ValueError("required feedback missing/stale for replay alignment")
            start_positions = {n: float(boundary.positions[n]) for n in align_joints}
            home_vel = float(control.get("home_joint_velocity", 0.5))
            home_acc = float(control.get("home_joint_acceleration", 1.0))
            settle_tol = float(control.get("home_tolerance", 0.05))
            planner = ReplayAlignmentPlanner(
                epoch=epoch,
                arm_topic=self._mux_output_topic,
                arm_joint_names=arm_names,
                goal_positions=goal_positions,
                align_joints=align_joints,
                start_positions=start_positions,
                hand_tracks=hand_tracks,
                max_velocity=min(home_vel, 0.5),
                max_acceleration=min(home_acc, 1.0),
                hand_velocity=min(float(grippers.get("max_velocity", 3.5)), 2.5),
                start_tolerance=min(settle_tol, 0.03),
                settle_tolerance=settle_tol,
                max_tracking_error=boundary.max_error,
                settle_timeout=float(control.get("home_feedback_timeout", 2.0)),
                now_mono=now_mono,
            )
            self._replay_alignment_status = planner.status_dict()
            self._replay_alignment = None if planner.state == "aligned" else planner
            wake = self._actor_wake if self._replay_alignment is not None else None
        if callable(wake):
            wake()
        return dict(self._replay_alignment_status)

    def replay_alignment_status(self) -> dict[str, Any]:
        with self._lock:
            if self._replay_alignment is not None:
                return self._replay_alignment.status_dict()
            return dict(self._replay_alignment_status)

    def pause_replay_alignment(self) -> dict[str, Any]:
        with self._lock:
            if self._replay_alignment is not None:
                self._replay_alignment.pause()
                self._replay_alignment_status = self._replay_alignment.status_dict()
            return dict(self._replay_alignment_status)

    def resume_replay_alignment(self) -> dict[str, Any]:
        with self._lock:
            if self._replay_alignment is not None:
                self._replay_alignment.resume(time.monotonic())
                self._replay_alignment_status = self._replay_alignment.status_dict()
                wake = self._actor_wake
            else:
                wake = None
        if callable(wake):
            wake()
        return dict(self._replay_alignment_status)

    def cancel_replay_alignment(self) -> dict[str, Any]:
        with self._lock:
            self._clear_replay_alignment_locked("replay alignment cancelled")
            return dict(self._replay_alignment_status)

    def _replay_home_allowed_locked(self, *, output_resumed: bool) -> bool:
        return (not self._stop.is_set() and not self._actor_output_blocked()
                and not self._replay_active and not self.ownership.active
                and self._command_output_enabled == output_resumed and self._command_source == 'vr'
                and self._ready_locked(time.monotonic())
                and (not self._legacy_enabled or self._boundary is not None and self._boundary.feedback_fresh()))

    def request_replay_home(self, *, output_resumed: bool = False) -> bool:
        """Queue the VR home action after replay under the current output fence."""
        with self._lock:
            if not self._replay_home_allowed_locked(output_resumed=output_resumed):
                raise ValueError('回初始位姿需要 VR/IK 控制源、可用的控制权限和新鲜的硬件反馈')
            if not output_resumed and not self._replay_home_available:
                raise ValueError('回放已结束，请先人工恢复控制，再回初始位姿')
            if self._replay_home_publisher is None or not self._replay_home_publisher.get_subscription_count():
                raise ValueError('回零控制节点尚未连接，请稍后重试')
            if not self._enqueue('replay_home', (self._output_epoch, output_resumed)):
                return False
            self._replay_home_available = False
            return True

    def _is_final_joint_command(self, topic: str) -> bool:
        mux_config = self.config.get("command_mux", {})
        if self._legacy_enabled and self._boundary:
            hands = self._boundary.teleop['grippers']
            if str(topic) in {hands[s]['finger_topic'] for s in ('right', 'left')}:
                return True
        return str(topic) in {
            str(mux_config.get("output_topic", "/action/joint_states")),
            "/io_teleop/joint_cmd",
        }

    def emergency_stop(self, topic: str, reason: str) -> bool:
        with self._lock:
            self.ownership.fault(reason, estop=True)
            self._revoke_locked()
            self._command_output_enabled = False
        return self._enqueue("stop", (topic, reason))

    def set_control_source(self, source: str) -> bool:
        source = str(source).strip().lower()
        if source not in {"vr", "exoskeleton", "motion"}:
            raise ValueError("control source must be vr, exoskeleton or motion")
        with self._lock:
            if self.ownership.active:
                raise ValueError('intervention session owns source selection')
            if self._command_source != source:
                self._revoke_locked()
                self._command_output_enabled = False
            self._command_source = source
        return self._enqueue("control_source", source)

    def set_command_output_enabled(self, enabled: bool) -> bool:
        with self._lock:
            if self.ownership.active:
                if enabled:
                    raise ValueError('intervention resume must return to HOLD')
                self.ownership.hold()
            self._revoke_locked()
            self._command_output_enabled = bool(enabled)
            epoch = self._output_epoch
        return self._enqueue("command_output", (bool(enabled), epoch))

    def _actor_clear_targets(self, reason='revoked'):
        with self._lock:
            self._actor_counts['revoked_targets'] += len(self._actor_targets) + len(self._actor_replay)
            self._actor_targets.clear()
            self._actor_replay.clear()

    def _revoke_locked(self, *, keep_replay: bool = False) -> None:
        self._return_hold = None
        self._takeover_hold = None
        self._replay_home_available = False
        self._clear_replay_alignment_locked("replay alignment aborted by safety or revoke")
        if not keep_replay:
            self._replay_active = False
        self._source_cutoff = self._ros_now()
        self._output_epoch += 1
        if self._control_actor_mode:
            self._actor_clear_targets()

    @staticmethod
    def _ownership_control_topic(topic):
        return (str(topic) != '/teleop/recording_state'
                and str(topic).startswith(('/control/', '/internal/', '/teleop/', '/action/', '/hc_teleop/')))

    def _ownership_revoke(self):
        self._command_output_enabled = False
        self._revoke_locked()

    def _begin_handover_hold(self, mode):
        """Latch one fresh measured arm pose across a DAgger ownership handover."""
        owner, boundary = self.ownership, self._boundary
        spec = _HANDOVER_HOLD_SPEC[mode]
        if (not self._legacy_enabled or boundary is None or not owner.dagger_enabled
                or self._actor_output_blocked() or not self._ready_locked(time.monotonic())
                or owner.state != spec['begin_state'] or not owner._input_fresh()
                or (spec['require_grip'] and not owner.gripped)):
            return
        if not boundary.feedback_fresh():
            owner.fault(spec['feedback_fault'])
            return
        positions = {name: boundary.positions[name] for name in boundary.arms}
        if not boundary.return_hold_valid(positions):
            owner.fault(spec['pose_fault'])
            return
        setattr(self, spec['attr'], _GripReturnHold(
            owner.token, self._output_epoch, owner.deadline_ns, positions, mode=mode))

    def _begin_return_hold(self):
        """Latch one fresh measured arm pose after a normal DAgger release."""
        self._begin_handover_hold('return')

    def _begin_takeover_hold(self):
        """Latch one fresh measured arm pose after a DAgger manual takeover request."""
        self._begin_handover_hold('takeover')

    def _return_hold_allowed_locked(self, hold):
        """Authorize only the locally latched pose, for this handover's epoch."""
        owner, boundary = self.ownership, self._boundary
        spec = _HANDOVER_HOLD_SPEC[hold.mode]
        attr = spec['attr']
        if (hold is not getattr(self, attr) or self._stop.is_set()
                or hold.token != owner.token or hold.output_epoch != self._output_epoch
                or owner.state not in spec['states'] or not owner.dagger_enabled
                or self._replay_active or self._actor_output_blocked()
                or not self._ready_locked(time.monotonic())):
            return False
        if owner.clock() >= hold.deadline_ns:
            if spec['fault_on_deadline'] or owner.state == spec['begin_state']:
                owner.fault(spec['deadline_reason'])
            else:
                setattr(self, attr, None)
                if hold.sent:
                    owner._event(spec['close_event'], end_reason=spec['deadline_reason'])
            return False
        if (not owner._input_fresh() or (spec['require_grip'] and not owner.gripped) or any(
                owner.clock()-owner.peer_times.get(peer, 0) > owner.input_timeout_ns
                for peer in owner.required_peers)):
            setattr(self, attr, None)
            return False
        if not boundary.return_hold_valid(hold.positions):
            owner.fault(spec['stale_fault'])
            return False
        return True

    def _tick_handover_hold(self, attr):
        """Feed the existing smoother at 50 Hz across handover until first arm command."""
        hold = getattr(self, attr)
        if hold is None or self.ownership.clock() < hold.next_send_ns:
            return
        boundary = self._boundary
        spec = _HANDOVER_HOLD_SPEC[hold.mode]
        message = boundary.return_hold_message(hold.positions, frame_id=spec['frame_id'])
        send, wire_cdr = boundary.prepare_publication(message, boundary.output.publish)
        capture = getattr(self, '_publication_capture', None)
        ticket = capture.reserve() if capture is not None else None
        published_ns = published_mono = None
        try:
            with self._lock:
                if not self._return_hold_allowed_locked(hold) or self.ownership.clock() < hold.next_send_ns:
                    return
                send(message)
                published_ns, published_mono = time.time_ns(), time.monotonic()
                hold.next_send_ns = self.ownership.clock() + 19_000_000
                boundary._arm_published()
                self._mux_channel_forwarded['arms'] += 1
                self._mux_channel_forwarded_times['arms'].append(published_mono)
                if not hold.sent:
                    hold.sent = True
                    self.ownership._event(spec['open_event'])
        finally:
            if published_ns is not None:
                self._report_commanded(message)
            self._complete_publication_capture(
                capture,
                ticket,
                message if published_ns is not None else None,
                wire_cdr if published_ns is not None else None,
                published_ns,
                published_mono,
            )

    def _tick_return_hold(self):
        self._tick_handover_hold('_return_hold')

    def _tick_takeover_hold(self):
        self._tick_handover_hold('_takeover_hold')

    def _tick_handover_holds(self):
        self._tick_return_hold()
        self._tick_takeover_hold()

    def _ownership_permit(self, token, phase, cutoff_ns, active):
        if not active:
            self._command_source = 'vr'
            self._enqueue('control_source', 'vr')
            self._enqueue('publish', ('/control/teleop/enabled', 'std_msgs/msg/Bool', {'data': True}))
        if self._permit_sender is not None:
            self._permit_sender(token, phase, cutoff_ns, active)

    def control_ready(self):
        with self._lock:
            return bool(self._ready_locked(time.monotonic()) and self._boundary and
                        self._boundary.handover_ready())

    def _handover_control_ready_locked(self):
        """Online DAgger takeover/return requires ready hardware and fresh feedback.

        Explicit start from HOLD and FAULT/ESTOP recovery still call
        ``control_ready()`` so they enforce a stopped arm (<= 0.02 rad/s).
        During active DAgger motion, waiting for all joints to brake to a dead
        stop stretches every Grip handover to 250-600 ms; downstream command
        smoothing bounds velocity/acceleration continuously across the ~15-30 ms
        ownership switch.
        """
        if not (self._ready_locked(time.monotonic()) and self._boundary):
            return False
        if self.ownership.dagger_enabled and self.ownership.state in {'TAKEOVER', 'RETURNING'}:
            return bool(self._boundary.feedback_fresh())
        return bool(self._boundary.handover_ready())

    def recover_intervention(self):
        """An explicit reset may rearm hardware, but can only return to HOLD."""
        with self._lock:
            control = self.ownership
            if control.state not in {'FAULT', 'ESTOP'}:
                control.recover(control_ready=self.control_ready())
                return
            if ((control.input_valid and control.gripped) or
                    not self._boundary or not self._boundary.handover_ready()):
                raise ValueError('恢复前需要新鲜静止反馈，并松开正在使用的 Grip')
            if not getattr(self, '_recovery', None):
                self._recovery = (control.token, time.monotonic())
                self._enqueue('ownership_recover', self._recovery)

    def _timed_callback(self, name, callback):
        """Measure callback wall time without changing its scheduling or lock."""
        def measured(*args, **kwargs):
            if self._control_actor_mode:
                self._actor_callback_count += 1
            started = time.monotonic_ns()
            try:
                return callback(*args, **kwargs)
            finally:
                elapsed_ms = (time.monotonic_ns()-started)/1e6
                with self._callback_timing_lock:
                    value = self._callback_timings.setdefault(name, dict(count=0, max_ms=0.))
                    value.update(count=value['count']+1, last_ms=elapsed_ms,
                                 max_ms=max(value['max_ms'], elapsed_ms))
                    if elapsed_ms >= 20.:
                        self._slow_callbacks.append(dict(name=name, elapsed_ms=elapsed_ms,
                            finished_ns=time.time_ns(), thread=threading.current_thread().name))
        measured._hc_timing_name = name
        return measured

    def _sample_control_contention(self):
        """Inspect the current lock owner; never acquire or replace control locks."""
        diagnostic = self.ownership.input_diagnostics
        now = time.time_ns()
        input_slow = (diagnostic.get('last_age_ms', 0) >= 100. and
                      now-diagnostic.get('last_callback_ns', 0) <= 2_000_000_000)
        recent_command = self._slow_command_stages[-1] if self._slow_command_stages else None
        command_slow = bool(recent_command and now-recent_command['stamp_ns'] <= 2_000_000_000)
        if not input_slow and not command_slow:
            return None
        if not input_slow:
            if now-self._command_contention_last_ns < 1_000_000_000:
                return None
            self._command_contention_last_ns = now
        # CPython's RLock repr exposes its owner without taking that lock.
        # This is diagnostic-only: an unavailable owner is never a control fact.
        match = re.search(r'owner=(\d+)', repr(self._lock))
        owner = int(match.group(1)) if match else 0
        # A free lock cannot explain a slow command. Keep the bounded owner
        # history useful instead of flushing it with idle samples every 10 ms.
        if not owner and not input_slow:
            return None
        frame = sys._current_frames().get(owner) if owner else None
        stack = []
        while frame is not None and len(stack) < 8:
            stack.append(dict(file=frame.f_code.co_filename, function=frame.f_code.co_name,
                              line=frame.f_lineno))
            frame = frame.f_back
        group = getattr(self, '_ownership_callback_group', None)
        entity = getattr(group, '_active_entity', None)
        callback = getattr(entity, 'callback', None)
        return dict(stamp_ns=now, input_age_ms=diagnostic.get('last_age_ms'),
            trigger='slow_command' if command_slow else 'input_age',
            owner_thread=next((t.name for t in threading.enumerate() if t.ident==owner), None),
            owner_stack=stack,
            active_ownership_callback=getattr(callback, '_hc_timing_name',
                                               type(entity).__name__ if entity is not None else None))

    def _watch_control_contention(self):
        while not self._stop.wait(.01):
            sample = self._sample_control_contention()
            if sample is not None:
                with self._callback_timing_lock:
                    self._control_contention.append(sample)

    def receive_intervention_input(self, value, *, callback_entry_ns=None):
        """Apply one semantic frame atomically, including B pause and A return."""
        if (not isinstance(value['device_instance'], str) or not value['device_instance']
                or type(value['sequence']) is not int or value['sequence'] < 0
                or type(value['stamp_ns']) is not int or value['stamp_ns'] <= 0):
            raise ValueError('invalid semantic input identity, sequence or timestamp')
        before_lock_ns = time.monotonic_ns()
        gripper_target = None
        with self._lock:
            acquired_ns = time.monotonic_ns()
            control = self.ownership
            pause = value.get('pause_requested') is True
            resume = value.get('resume_requested') is True
            trigger = value.get('right_gripper_trigger')
            accepted = control.input(device_instance=value['device_instance'], sequence=value['sequence'],
                valid=value['valid'] is True, gripped=value['gripped'] is True, stamp_ns=value['stamp_ns'],
                pause_requested=pause, resume_requested=resume, right_gripper_trigger=trigger)
            if callback_entry_ns is not None:
                control.input_diagnostics.update(
                    callback_entry_source_ns=value['stamp_ns'],
                    callback_entry_age_ms=(callback_entry_ns-value['stamp_ns'])/1e6,
                    callback_lock_wait_ms=(acquired_ns-before_lock_ns)/1e6,
                    callback_input_work_ms=(time.monotonic_ns()-acquired_ns)/1e6)
            if accepted and resume and not pause and control.active:
                if control.state == 'HOLD' and not self._actor_output_blocked():
                    control.start_auto(recording_ready=control.capture_ready(), control_ready=self.control_ready())
                elif control.state in {'FAULT', 'ESTOP'} and not self._actor_output_blocked():
                    # Hardware recovery only returns to HOLD. A subsequent
                    # released-then-pressed A is needed to start AUTO.
                    self.recover_intervention()
            if (accepted and self._legacy_enabled and control.right_gripper_token is not None
                    and self._boundary is not None
                    and value['stamp_ns'] > control.right_gripper_cutoff_ns):
                gripper_target = (trigger, value['stamp_ns'], control.right_gripper_token)
        if gripper_target is not None:
            self._boundary.send_right_gripper(*gripper_target)
        return accepted

    def _ready_locked(self, now: float) -> bool:
        if self._hardware_ready and now - self._hardware_ready_last > self._ready_timeout:
            self._hardware_ready = False
            self._command_output_enabled = False
            self._revoke_locked()
            self.ownership.fault('hardware ready timeout')
        return self._hardware_ready

    def receive_hardware_ready(self, ready: bool, now: float | None = None) -> None:
        with self._lock:
            current = time.monotonic() if now is None else now
            self._ready_locked(current)
            if not ready and self._hardware_ready:
                self._command_output_enabled = False
                self._revoke_locked()
                self.ownership.fault('hardware ready lost')
            self._hardware_ready = bool(ready)
            self._hardware_ready_last = current

    def _actor_checkpoint(self, *, allow_snapshot: bool = True):
        """Process bounded urgent IPC and original watchdogs, without ROS spin."""
        if not self._control_actor_mode or self._actor_pumping:
            return
        self._actor_pumping = True
        try:
            pump = getattr(self, '_actor_pump_checkpoint', None) if not allow_snapshot else None
            if callable(pump):
                pump(allow_snapshot)
            else:
                pump = getattr(self, '_actor_pump', None)
                if callable(pump):
                    pump()
            with self._lock:
                self._ready_locked(time.monotonic())
                self.ownership.watchdog()
                if (self.ownership.state in {'AUTO', 'MANUAL'} and self._boundary
                        and not self._boundary.feedback_fresh()):
                    self.ownership.fault('necessary robot feedback lost')
        finally:
            self._actor_pumping = False

    def _actor_output_blocked(self):
        hook = getattr(self, '_actor_authority_blocked', None)
        return self._control_actor_mode and callable(hook) and hook()

    def _spin_actor_callbacks(self, executor):
        # Callbacks only admit latest targets. Check urgent negative intent
        # between callbacks, then run the original complete safety checkpoint
        # before any queued DDS output or target is drained.
        urgent = getattr(self, '_actor_urgent_check', None)
        wait_sec = .01 if callable(getattr(self, '_actor_wake', None)) else .001
        planner = self._replay_alignment
        if planner is not None:
            wait_sec = planner.wait_sec(time.monotonic(), wait_sec)
        for attr in ('_return_hold', '_takeover_hold'):
            hold = getattr(self, attr)
            if hold is not None:
                wait_sec = min(wait_sec, max(0.0, (hold.next_send_ns - self.ownership.clock()) * 1e-9))
        for index in range(32):
            before = self._actor_callback_count
            executor.spin_once(timeout_sec=wait_sec if index == 0 else 0.)
            if callable(urgent):
                urgent()
            if self._stop.is_set() or self._actor_callback_count == before:
                break
        self._actor_checkpoint(allow_snapshot=False)

    def _count_live_input_locked(self, source, channel, now):
        self._mux_received[source] += 1
        self._mux_last_received[source] = now
        self._mux_received_times[source].append(now)
        self._mux_channel_received[channel] += 1
        self._mux_channel_received_times[channel].append(now)

    def _live_target_allowed_locked(self, source, channel, token, stamp):
        owner = self.ownership
        if self._legacy_enabled and channel == 'right_hand' and owner.state == 'AUTO':
            if stamp <= owner.right_gripper_cutoff_ns * 1e-9:
                return False
            if owner.right_gripper_source != 'motion':
                return (self._command_source == 'motion' and source == 'vr'
                        and token is not None and token == owner.right_gripper_token
                        and owner.dagger_enabled and owner._input_fresh())
        return self._command_source == source and (not owner.active or owner.allows(token))

    def _report_commanded(self, message):
        reporter = getattr(self._boundary, 'servo_j', None)
        if reporter is not None:
            try:
                reporter.commanded(message)
            except Exception:
                # The actuator has already accepted publication. Telemetry failures
                # must not change that result or suppress recording bookkeeping.
                logging.getLogger(__name__).exception("Failed to publish the v23 commanded joint state")

    @staticmethod
    def _complete_publication_capture(
        capture: Any,
        ticket: Any,
        published: Any,
        wire_cdr: bytes | None,
        publication_ns: int | None,
        publication_monotonic: float | None,
    ) -> None:
        if ticket is None or capture is None:
            return
        if publication_ns is not None and wire_cdr is not None:
            capture.complete(
                ticket,
                serialized_cdr=wire_cdr,
                publication_ns=publication_ns,
                publication_monotonic=publication_monotonic,
            )
        else:
            capture.complete(
                ticket,
                published,
                publication_ns=publication_ns,
                publication_monotonic=publication_monotonic,
            )

    def _record_forwarded_metrics_locked(self, message: Any, publication_monotonic: float) -> None:
        channel = self._command_channel(getattr(message, 'name', ()))
        self._mux_forwarded += 1
        self._mux_forwarded_times.append(publication_monotonic)
        self._mux_channel_forwarded[channel] += 1
        self._mux_channel_forwarded_times[channel].append(publication_monotonic)

    def _select_replay_publisher(
        self,
        node: Any,
        publishers: dict[tuple[str, str], Any],
        topic: str,
        msg_type_name: str,
        message_type: Any,
    ) -> Any:
        boundary = self._boundary
        if self._legacy_enabled and boundary is not None:
            if topic == self._mux_output_topic and getattr(boundary, 'output', None) is not None:
                return boundary.output
            hand_pubs = getattr(boundary, 'hand_pubs', None)
            grippers = getattr(boundary, 'teleop', {}).get('grippers', {})
            if isinstance(hand_pubs, dict):
                for side in boundary.hands:
                    cfg = grippers.get(side)
                    if isinstance(cfg, dict) and str(cfg.get('finger_topic', '')) == str(topic) and hand_pubs.get(side) is not None:
                        return hand_pubs[side]
        return self._publisher(node, publishers, topic, msg_type_name, message_type)

    def _publish_replay_joint_message(
        self,
        node: Any,
        publishers: dict[tuple[str, str], Any],
        topic: str,
        msg_type_name: str,
        message_type: Any,
        message: Any,
        *,
        epoch: int,
        convert_public: bool = True,
    ) -> bool:
        if convert_public and self._public_api is not None:
            self._public_api.convert_message(message, to_model=True)
        boundary = self._boundary
        if node is not None:
            clock_now = node.get_clock().now()
            if hasattr(clock_now, 'to_msg'):
                message.header.stamp = clock_now.to_msg()
            else:
                ns = int(getattr(clock_now, 'nanoseconds', time.time_ns()))
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        elif boundary is not None:
            wall_ns = boundary.clock_now_ns()
            with self._lock:
                last_stamp = max((boundary.last_command_stamp.get(n, 0) for n in boundary.limits), default=0)
            stamp_ns = max(wall_ns, last_stamp + 1)
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)

        publisher = self._select_replay_publisher(node, publishers, topic, msg_type_name, message_type)
        prepared = boundary.prepare(message) if boundary else message
        out_msg = (prepared[0] if (self._legacy_enabled and boundary is not None) else prepared) if prepared is not None else None

        send, wire_cdr = publisher.publish, None
        prepare_publication = getattr(boundary, 'prepare_publication', None)
        if self._legacy_enabled and out_msg is not None and callable(prepare_publication):
            try:
                send, wire_cdr = prepare_publication(out_msg, publisher.publish)
            except Exception as exc:
                boundary.reject('command serialization failed: ' + str(exc))
                prepared = out_msg = None

        capture = getattr(self, '_publication_capture', None)
        capture_target = (
            capture is not None
            and out_msg is not None
            and (
                str(topic) == getattr(capture, 'TOPIC', '/action/joint_states')
                or (
                    self._legacy_enabled
                    and boundary is not None
                    and bool(set(getattr(out_msg, 'name', ())).intersection(boundary.arms))
                )
            )
        )
        if capture_target and wire_cdr is None:
            try:
                from rclpy.serialization import serialize_message
                wire_cdr = serialize_message(out_msg)
            except Exception:
                wire_cdr = None

        self._actor_checkpoint(allow_snapshot=False)
        ticket = capture.reserve() if capture_target else None
        published, publication_ns, publication_monotonic = None, None, None
        try:
            with self._lock:
                if prepared is None or not self._replay_allowed_locked(epoch):
                    return False
                if boundary and not boundary.commit(prepared):
                    return False
                send(out_msg)
                published = out_msg
                publication_ns = time.time_ns()
                publication_monotonic = time.monotonic()
                self._record_forwarded_metrics_locked(out_msg, publication_monotonic)
                return True
        finally:
            if published is not None:
                self._report_commanded(published)
            self._complete_publication_capture(
                capture, ticket, published, wire_cdr, publication_ns, publication_monotonic
            )

    def _tick_replay_alignment(
        self,
        node: Any,
        publishers: dict[tuple[str, str], Any],
        get_message: Callable[[str], Any] | None = None,
    ) -> None:
        with self._lock:
            planner = self._replay_alignment
            if planner is None:
                return
            boundary = self._boundary
            now_mono = time.monotonic()
            measured = dict(boundary.positions) if boundary is not None else {}
            feedback_fresh = bool(
                boundary is not None
                and boundary.fresh(set(planner.align_joints), now=now_mono, wall_ns=boundary.clock_now_ns())
            )
            replay_allowed = self._replay_allowed_locked(planner.epoch)
            result = planner.step(
                now_mono,
                measured,
                feedback_fresh=feedback_fresh,
                replay_allowed=replay_allowed,
            )
            self._replay_alignment_status = planner.status_dict()
            if planner.state in {"aligned", "error"}:
                self._replay_alignment = None
        if not result.get("publish"):
            return
        from sensor_msgs.msg import JointState

        arm_msg = JointState(
            name=list(planner.arm_joint_names),
            position=[float(v) for v in result["arm_positions"]],
        )
        self._publish_replay_joint_message(
            node,
            publishers,
            planner.arm_topic,
            "sensor_msgs/msg/JointState",
            JointState,
            arm_msg,
            epoch=planner.epoch,
            convert_public=False,
        )
        for hand_topic, (hand_names, hand_pos) in result.get("hand_commands", {}).items():
            hand_msg = JointState(
                name=list(hand_names),
                position=[float(v) for v in hand_pos],
            )
            self._publish_replay_joint_message(
                node,
                publishers,
                hand_topic,
                "sensor_msgs/msg/JointState",
                JointState,
                hand_msg,
                epoch=planner.epoch,
                convert_public=False,
            )

    def _queue_actor_target(self, source, message, publish, token, *, transfer=False):
        # Fixed source/channel keys prevent arbitrary identities from growing a
        # queue or an unselected producer from evicting the selected source.
        if source not in self._mux_received:
            return False
        now = time.monotonic()
        channel = self._command_channel(getattr(message, 'name', ()))
        with self._lock:
            self._count_live_input_locked(source, channel, now)
        try:
            target = message if transfer else _copy_actor_message(message)
            names = tuple(target.name)
            stamp = target.header.stamp.sec + target.header.stamp.nanosec * 1e-9
            valid = (bool(names) and len(names) == len(target.position)
                     and len(set(names)) == len(names) and all(names)
                     and all(math.isfinite(float(v)) for v in target.position)
                     and math.isfinite(stamp) and stamp > 0
                     and -.05 <= self._ros_now()-stamp <= .3)
        except (AttributeError, TypeError, ValueError):
            return False
        key = source, channel
        stream = (source, names) if self._legacy_enabled else source
        with self._lock:
            self._actor_counts['offered'] += 1
            revision = self.ownership.right_gripper_revision if channel == 'right_hand' else None
            pending = self._actor_targets.get(key)
            if pending is not None and pending[5] != revision:
                pending = None
            if (not valid or self._stop.is_set() or not self._ready_locked(time.monotonic())
                    or not self._command_output_enabled or self._actor_output_blocked() or self._replay_active
                    or stamp <= max(self._source_cutoff, self._source_stamps.get(stream, 0))
                    or (pending is not None and stamp <= pending[0])
                    or not self._live_target_allowed_locked(source, channel, token, stamp)):
                self._actor_counts['discarded'] += 1
                return False
            if pending is not None:
                self._actor_counts['coalesced'] += 1
            self._actor_targets[key] = stamp, self._output_epoch, target, publish, token, revision
            self._actor_callback_count += 1
            return True

    def _drain_actor_targets(self):
        if not self._control_actor_mode:
            return
        with self._lock:
            if not self._actor_targets or self._stop.is_set():
                return
            ready = []
            for source in ('vr', 'exoskeleton', 'motion'):
                for channel in self._command_channels:
                    pending = self._actor_targets.pop((source, channel), None)
                    if pending is not None and pending[1] == self._output_epoch:
                        ready.append((source, pending))
        for source, pending in ready:
            with self._lock:
                if pending[1] != self._output_epoch or self._stop.is_set():
                    continue
            _, _, target, publish, token, revision = pending
            self._actor_dispatching = True
            self._actor_dispatch_epoch = pending[1]
            self._actor_dispatch_gripper_revision = revision
            try:
                self.forward_live_command(source, target, publish, token)
            finally:
                self._actor_dispatching = False
                self._actor_dispatch_epoch = None
                self._actor_dispatch_gripper_revision = None

    def forward_live_command(self, source: str, message: Any, publish: Callable, token=None, *, transfer=False) -> bool:
        if (self._control_actor_mode and not (self._actor_dispatching
                and self._actor_thread_ident == threading.get_ident())):
            return self._queue_actor_target(source, message, publish, token, transfer=transfer)
        # Sample one in eight callbacks. Clock/serialization waits need wall
        # and thread CPU time to distinguish native/GIL waiting from compute.
        # Aggregation happens after all final-send locks have been released.
        self._command_timing_sequence += 1
        if self._command_timing_sequence % 8 != 1:
            return self._forward_live_command(source, message, publish, token)
        started = time.monotonic_ns(), time.thread_time_ns()
        timing = {'_previous': started}
        boundary = self._boundary
        channel = ('arms' if boundary is not None and
                   set(getattr(message, 'name', ())).intersection(getattr(boundary, 'arms', ())) else 'hands')
        try:
            return self._forward_live_command(source, message, publish, token, timing=timing)
        finally:
            finished = time.monotonic_ns(), time.thread_time_ns()
            timing.pop('_previous', None)
            timing['total'] = dict(wall_ms=(finished[0]-started[0])/1e6,
                                   cpu_ms=(finished[1]-started[1])/1e6)
            with self._callback_timing_lock:
                for stage, elapsed in timing.items():
                    # Preserve aggregate API keys and expose independent arm/
                    # hand samples; their callbacks have different rates.
                    for key in (source+':'+stage, source+':'+channel+':'+stage):
                        value = self._command_stage_timings.setdefault(key, dict(samples=0, max_ms=0., max_cpu_ms=0.))
                        value.update(samples=value['samples']+1, last_ms=elapsed['wall_ms'],
                                     last_cpu_ms=elapsed['cpu_ms'],
                                     max_ms=max(value['max_ms'], elapsed['wall_ms']),
                                     max_cpu_ms=max(value['max_cpu_ms'], elapsed['cpu_ms']))
                if timing['total']['wall_ms'] >= 10.:
                    self._slow_command_stages.append(dict(source=source, channel=channel,
                        stamp_ns=time.time_ns(), stages=timing))

    @staticmethod
    def _command_checkpoint(timing, stage):
        if timing is not None:
            now = time.monotonic_ns(), time.thread_time_ns()
            previous = timing['_previous']
            timing[stage] = dict(wall_ms=(now[0]-previous[0])/1e6,
                                 cpu_ms=(now[1]-previous[1])/1e6)
            timing['_previous'] = now

    @staticmethod
    def _command_instant(timing):
        # Reading two integer clocks is the only diagnostic work performed
        # inside the final gate. Formatting/aggregation remains outside it.
        return (time.monotonic_ns(), time.thread_time_ns()) if timing is not None else None

    @staticmethod
    def _command_interval(timing, stage, before, after):
        if timing is not None and before is not None and after is not None:
            timing[stage] = dict(wall_ms=(after[0]-before[0])/1e6,
                                 cpu_ms=(after[1]-before[1])/1e6)

    def _count_telemetry_message(self):
        # This statistic has no authority meaning. A dashboard callback must
        # never wait for or occupy the final actuator gate just to count it.
        with self._telemetry_count_lock:
            self._telemetry_messages += 1

    def _command_channel(self, names):
        """Classify a stable joint layout once, independently of control policy."""
        if self._command_channel_boundary is not self._boundary:
            self._command_channel_boundary = self._boundary
            self._command_channel_cache.clear()
        try:
            key = names if isinstance(names, tuple) else tuple(names or ())
            cached = self._command_channel_cache.get(key)
            if cached is not None:
                return cached
            boundary = self._boundary
            arms, hands = getattr(boundary, 'arms', ()), getattr(boundary, 'hands', {})
            if not isinstance(arms, (tuple, list, set, frozenset)):
                arms = ()
            if not isinstance(hands, dict):
                hands = {}
            if any(name in arms for name in key):
                channel = 'arms'
                server = getattr(boundary, 'servo_j', None)
                if server is not None:
                    for arm in ('left_arm', 'right_arm'):
                        if all(name in server.members.get(arm, ()) for name in key):
                            channel = arm
                            break
            else:
                sides = [side for side in ('right', 'left')
                         if any(name in hands.get(side, ()) for name in key)]
                channel = sides[0]+'_hand' if len(sides) == 1 else 'other'
            # Command layouts are few and fixed. Unknown layouts must not
            # turn malformed traffic into an unbounded diagnostic cache.
            if len(self._command_channel_cache) < 64:
                self._command_channel_cache[key] = channel
            return channel
        except (TypeError, ValueError):
            return 'other'

    def _forward_live_command(self, source: str, message: Any, publish: Callable, token=None, *, timing=None) -> bool:
        """Keep authority across slow conversion and recheck at actuator send."""
        self._actor_checkpoint(allow_snapshot=False)
        now = time.monotonic()
        stream = source
        try:
            names, positions = message.name, message.position
            stream = (source, tuple(names)) if self._legacy_enabled else source
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            valid = (bool(names) and len(names) == len(positions)
                     and len(set(names)) == len(names) and all(names)
                     and all(math.isfinite(float(v)) for v in positions)
                     and math.isfinite(stamp) and stamp > 0
                     and -.05 <= self._ros_now() - stamp <= .3)
            if valid and self._public_api is not None:
                # Only validation is needed here; copying an entire ROS message
                # just to discard the converted result adds control latency.
                self._public_api.convert(message.name, message.position,
                                         message.velocity, message.effort, to_model=True)
        except (AttributeError, TypeError, ValueError):
            valid, stamp = False, 0.0
        channel = self._command_channel(stream[1] if isinstance(stream, tuple)
                                        else getattr(message, 'name', ()))
        initial_attempt = self._command_instant(timing)
        with self._lock:
            initial_acquired = self._command_instant(timing)
            if not self._control_actor_mode:
                self._count_live_input_locked(source, channel, now)
            ready = self._ready_locked(now)
            revision = self.ownership.right_gripper_revision if channel == 'right_hand' else None
            receipt_epoch_changed = (self._control_actor_mode
                and (self._actor_dispatch_epoch != self._output_epoch
                     or self._actor_dispatch_gripper_revision != revision))
            if (not valid or receipt_epoch_changed
                    or stamp <= max(self._source_cutoff, self._source_stamps.get(stream, 0))
                    or not ready or not self._command_output_enabled or self._actor_output_blocked()
                    or self._replay_active
                    or not self._live_target_allowed_locked(source, channel, token, stamp)):
                self._mux_rejected += 1
                reason = ('invalid_target' if not valid else
                    'receipt_epoch_changed' if receipt_epoch_changed else
                    'stale_or_reordered' if stamp <= max(self._source_cutoff, self._source_stamps.get(stream, 0)) else
                    'hardware_not_ready' if not ready else 'output_closed' if not self._command_output_enabled else
                    'replay_active' if self._replay_active else 'source_mismatch' if self._command_source != source else 'ownership_denied')
                self._mux_rejection_reasons[source+':'+reason] += 1
                return False
            epoch = self._output_epoch
        self._command_interval(timing, 'initial_lock_wait', initial_attempt, initial_acquired)
        self._command_checkpoint(timing, 'initial_gate')
        prepared = self._boundary.prepare(message) if self._boundary else message
        self._command_checkpoint(timing, 'prepare')
        send, wire_cdr = publish, None
        prepare_publication = getattr(self._boundary, 'prepare_publication', None)
        if self._legacy_enabled and prepared is not None and callable(prepare_publication):
            try:
                send, wire_cdr = prepare_publication(prepared[0], publish)
            except Exception as exc:
                self._boundary.reject('command serialization failed: '+str(exc))
                prepared = None
        self._command_checkpoint(timing, 'prepare_publication')
        # A slow collision/serialization step must not delay a newly arrived
        # revoke. Reuse the host pump and original freshness/watchdog checks.
        self._actor_checkpoint(allow_snapshot=False)
        capture = getattr(self, '_publication_capture', None)
        arm_target = (self._legacy_enabled and self._boundary and prepared is not None
                      and set(prepared[0].name).intersection(self._boundary.arms))
        ticket = capture.reserve() if capture is not None and arm_target else None
        self._command_checkpoint(timing, 'capture_reserve')
        published, publication_ns, publication_monotonic = None, None, None
        evidence = None
        send_attempt = self._command_instant(timing)
        send_acquired = commit_done = publish_done = None
        try:
            with self._lock:
                send_acquired = self._command_instant(timing)
                if (prepared is None or epoch != self._output_epoch or not self._command_output_enabled
                        or self._actor_output_blocked()
                        or (self._control_actor_mode and (self._stop.is_set() or
                            self._actor_targets.get((source, channel), (0,))[0] > stamp))
                        or (revision is not None and revision != self.ownership.right_gripper_revision)
                        or not self._ready_locked(time.monotonic())
                        or self._replay_active or stamp <= self._source_stamps.get(stream, 0)
                        or not self._live_target_allowed_locked(source, channel, token, stamp)):
                    self._mux_rejected += 1
                    self._mux_rejection_reasons[source+(':boundary_rejected' if prepared is None else ':authority_changed_during_prepare')] += 1
                    return False
                hold_attr = _HOLD_ATTR_BY_SOURCE.get(source)
                hold = getattr(self, hold_attr) if hold_attr is not None else None
                closes_hold = (
                    hold is not None and hold.token == token and arm_target
                    and source == _HANDOVER_HOLD_SPEC[hold.mode]['source']
                )
                if (closes_hold and _HANDOVER_HOLD_SPEC[hold.mode]['fault_on_deadline']
                        and self.ownership.clock() >= hold.deadline_ns):
                    self.ownership.fault(_HANDOVER_HOLD_SPEC[hold.mode]['deadline_reason'])
                    return False
                if self._boundary and not (self._boundary.commit(prepared, intervention=True)
                        if self.ownership.active else self._boundary.commit(prepared)):
                    self._mux_rejected += 1
                    self._mux_rejection_reasons[source+':commit_rejected'] += 1
                    return False
                self._source_stamps[stream] = stamp
                if self._legacy_enabled and self._boundary:
                    message = prepared[0]
                commit_done = self._command_instant(timing)
                send(message)
                if closes_hold:
                    setattr(self, hold_attr, None)
                    if hold.sent:
                        spec = _HANDOVER_HOLD_SPEC[hold.mode]
                        self.ownership._event(spec['close_event'], end_reason=spec['close_reason'])
                publish_done = self._command_instant(timing)
                published, publication_ns = message, time.time_ns()
                publication_monotonic = time.monotonic()
                if self.ownership.active and token != self.ownership.right_gripper_token:
                    evidence = self.ownership.sent(token, message, int(self._ros_now()*1e9),
                                                   arm_command=not self._legacy_enabled or arm_target)
                    if evidence is not None:
                        # This exact integer stamp links evidence to the original
                        # action in a continuous recording without guessing age.
                        evidence['command_stamp_ns'] = message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec
                        if not self._control_actor_mode:
                            self._action_sink(evidence)
                self._mux_forwarded += 1
                self._mux_forwarded_times.append(time.monotonic())
                self._mux_channel_forwarded[channel] += 1
                self._mux_channel_forwarded_times[channel].append(publication_monotonic)
                return True
        finally:
            # No snapshot copy, serialization, queue IPC or capture bookkeeping
            # executes while holding the final send/authority lock.
            released = self._command_instant(timing)
            self._command_interval(timing, 'send_lock_wait', send_attempt, send_acquired)
            self._command_interval(timing, 'commit_validate', send_acquired, commit_done)
            self._command_interval(timing, 'dds_publish', commit_done, publish_done)
            self._command_interval(timing, 'send_accounting', publish_done, released)
            self._command_checkpoint(timing, 'commit_publish')
            if published is not None:
                self._report_commanded(published)
            self._complete_publication_capture(
                capture, ticket, published, wire_cdr, publication_ns, publication_monotonic
            )
            self._command_checkpoint(timing, 'capture_complete')
            if self._control_actor_mode and evidence is not None:
                # The host supplies a bounded, nonblocking FIFO ingress. Keep
                # action evidence before any subsequent manual-close hook, but
                # never invoke this ingress while holding the final send gate.
                self._action_sink(evidence)

    def _enqueue(self, command: str, data: Any) -> bool:
        item = (command, data)
        if self._control_actor_mode:
            fence_hook = getattr(self, '_actor_command_fence', None)
            item = (command, data, fence_hook() if callable(fence_hook) else self._output_epoch)
            with self._lock:
                if command == 'stop':
                    self._actor_urgent.append(item)
                    wake = self._actor_wake
                    if callable(wake):
                        wake()
                    return True
                if command == 'replay_raw':
                    # Each final channel is a latest slot, never a replay FIFO.
                    self._actor_replay[(data[0], data[1])] = item
                    wake = self._actor_wake
                    if callable(wake):
                        wake()
                    return True
        try:
            self._commands.put_nowait(item)
            wake = self._actor_wake
            if callable(wake):
                wake()
            return True
        except queue.Full:
            with self._lock:
                self._status["dropped_commands"] += 1
            return False

    def _set_status(self, **changes: Any) -> None:
        with self._lock:
            self._status.update(changes)

    def _run(self) -> None:
        rclpy = None
        node = None
        executor = None
        camera_node = None
        camera_executor = None
        camera_executor_thread = None
        telemetry_node = None
        telemetry_executor = None
        telemetry_executor_thread = None
        control_node = None
        control_executor = None
        control_executor_thread = None
        command_node = None
        command_executor = None
        command_executor_thread = None
        hand_node = None
        hand_executor = None
        hand_executor_thread = None
        context = None
        robot_api_boundary = None
        dataset_process = None
        try:
            import os
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from .ros_executor import create_single_threaded_executor
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                QoSProfile,
                ReliabilityPolicy,
                qos_profile_sensor_data,
            )
            from .ros_qos import subscription_qos
            from rosidl_runtime_py.convert import message_to_ordereddict
            from rosidl_runtime_py.set_message import set_message_fields
            from rosidl_runtime_py.utilities import get_message

            domain_id = int(self.config.get("domain_id", int(os.environ.get("ROS_DOMAIN_ID", 14))))
            os.environ["ROS_DOMAIN_ID"] = str(domain_id)

            setup_affinity = getattr(self, '_actor_setup_affinity', None)
            if self._control_actor_mode and callable(setup_affinity):
                try:
                    setup_affinity(False)
                except OSError:
                    pass
            context = Context()
            rclpy.init(args=[], context=context, domain_id=domain_id)
            node_options = ({'enable_rosout': False, 'start_parameter_services': False}
                            if self._control_actor_mode else {})
            node = rclpy.create_node(self.config.get("node_name", "hc_teleop_middleware"),
                                     context=context, **node_options)
            def control_node_for(suffix):
                # One actor has one wait-set owner. Extra nodes would add six
                # unused parameter services and guard conditions on every spin.
                if self._control_actor_mode:
                    return node
                return rclpy.create_node(
                    self.config.get("node_name", "hc_teleop_middleware")+suffix,
                    context=context)
            # These short callbacks ran on a single executor before DAgger.
            # Humble's shared thread pool adds wait-set/GIL contention here.
            # Keep authority/feedback on their own executor so a slow command
            # preparation cannot prevent Grip from revoking the final gate.
            executor = create_single_threaded_executor(SingleThreadedExecutor, context=context)
            self._ownership_callback_group = MutuallyExclusiveCallbackGroup()
            # The node's default callback group is mutually exclusive.  Keep
            # actuator commands out of that group so status/recording traffic
            # cannot reduce a 100 Hz control stream to a sporadic output.
            self._command_callback_group = MutuallyExclusiveCallbackGroup()
            self._hand_command_callback_group = MutuallyExclusiveCallbackGroup()
            from rclpy.callback_groups import ReentrantCallbackGroup
            self._telemetry_callback_group = ReentrantCallbackGroup()
            executor.add_node(node)
            # Dashboard callbacks must not queue behind collision checking and
            # command preparation. Count actual received messages independently.
            telemetry_node = control_node_for("_telemetry")
            telemetry_executor = (executor if self._control_actor_mode
                                  else create_single_threaded_executor(SingleThreadedExecutor, context=context))
            if telemetry_node is not node:
                telemetry_executor.add_node(telemetry_node)
            if self._mux_enabled:
                control_node = control_node_for("_control")
                control_executor = (executor if self._control_actor_mode
                                    else create_single_threaded_executor(SingleThreadedExecutor, context=context))
                if control_node is not node:
                    control_executor.add_node(control_node)
                # MutuallyExclusiveCallbackGroup alone does not isolate work
                # on a SingleThreadedExecutor. Drain actuator targets on their
                # own wait-set, independently of dataset projection/metadata.
                # Authority and feedback remain on the control executor; the
                # existing final gate still rechecks them immediately at send.
                command_node = control_node_for("_commands")
                command_executor = (executor if self._control_actor_mode
                                    else create_single_threaded_executor(SingleThreadedExecutor, context=context))
                if command_node is not node:
                    command_executor.add_node(command_node)
                # Finger targets are independent overwriteable streams. Keep
                # their callbacks from consuming the arm's depth-one reader.
                hand_node = control_node_for("_hands")
                hand_executor = (executor if self._control_actor_mode
                                 else create_single_threaded_executor(SingleThreadedExecutor, context=context))
                if hand_node is not node:
                    hand_executor.add_node(hand_node)
            if self.camera_topics and not self._control_actor_mode:
                # BEST_EFFORT camera frames must not wait behind 100 Hz control,
                # status and command callbacks.  A separate node/wait-set keeps
                # DDS draining at the publisher rate while control remains on
                # its existing executor and frequency.
                camera_node = rclpy.create_node(
                    self.config.get("node_name", "hc_teleop_middleware") + "_camera",
                    context=context,
                )
                camera_executor = create_single_threaded_executor(SingleThreadedExecutor, context=context)
                camera_executor.add_node(camera_node)
            publishers: dict[tuple[str, str], Any] = {}
            subscriptions = []
            subscription_names = []
            trackers: dict[str, TopicHealthTracker] = {}
            last_emit: dict[str, float] = {}

            if self.config.get("robot_api_profile"):
                from ..robot.robot_api_boundary import RobotApiBoundary
                robot_api_boundary = RobotApiBoundary(node, self._public_api, subscribe_commands=False)
                self._boundary = robot_api_boundary

            dataset_config = self.config.get("dataset_topics", {})
            if dataset_config.get("enabled", False) and not self._control_actor_mode:
                from ..recording.dataset_worker import DatasetTopicProcess
                dataset_process = DatasetTopicProcess(
                    dataset_config, domain_id,
                    self.config.get("node_name", "hc_teleop_middleware") + "_dataset",
                )
                dataset_process.start()
                self._set_status(dataset_process=dict(pid=dataset_process.process.pid, state='ready'))


            mux_config = self.config.get("command_mux", {})
            if self._mux_enabled:
                from sensor_msgs.msg import JointState
                from std_msgs.msg import Bool, String

                # Discover the home subscriber before a one-shot request arrives.
                self._replay_home_publisher = self._publisher(
                    node, publishers, '/teleop/arm/home', 'std_msgs/msg/Bool', Bool)

                hardware_ready_topic = str(
                    mux_config.get(
                        "hardware_ready_topic", "/status/hardware/ready"
                    )
                )
                def hardware_ready_cb(msg: Any) -> None:
                    ready = bool(getattr(msg, "data", False))
                    self.receive_hardware_ready(ready)

                subscriptions.append(
                    control_node.create_subscription(
                        Bool, hardware_ready_topic, self._timed_callback('hardware_ready', hardware_ready_cb),
                        QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
                        callback_group=self._ownership_callback_group,
                    )
                )
                subscription_names.append(hardware_ready_topic)

                output_topic = str(
                    mux_config.get("output_topic", "/action/joint_states")
                )
                output_publisher = self._publisher(
                    command_node,
                    publishers,
                    output_topic,
                    "sensor_msgs/msg/JointState",
                    JointState,
                )

                from .control_clock import ControlClock
                self._control_clock = ControlClock(node.get_clock())
                self._ros_now = lambda: self._control_clock.now_ns() * 1e-9
                from std_msgs.msg import Header
                permit_pub = node.create_publisher(Header,
                    str(mux_config.get('motion_permit_topic', '/control/motion/permit')), 1)
                def publish_motion_permit():
                    with self._lock:
                        if self.ownership.active:
                            self._ownership_permit(self.ownership.token, self.ownership.phase,
                                                   self.ownership.cutoff_ns, True)
                            return
                        if (self._ready_locked(time.monotonic()) and self._command_output_enabled
                                and not self._actor_output_blocked()
                                and not self._replay_active and self._command_source in {'vr', 'motion'}):
                            header = Header()
                            header.stamp = node.get_clock().now().to_msg()
                            header.frame_id = f'{self._command_source}:{self._output_epoch}'
                            permit_pub.publish(header)
                control_node.create_timer(.05, self._timed_callback('ownership_permit', publish_motion_permit), callback_group=self._ownership_callback_group)
                if self._legacy_enabled:
                    from .legacy_control import LegacyTopicControl
                    robot_api_boundary = LegacyTopicControl(
                        command_node, self, output_publisher, feedback_node=control_node,
                        hand_node=hand_node)
                    self._boundary = robot_api_boundary
                self._setup_ownership_ros(control_node, publishers, permit_pub, output_publisher,
                                          subscriptions, command_node=command_node, status_node=telemetry_node)
                # Actuator targets are overwriteable setpoints, not a FIFO.
                # If the Python executor is briefly descheduled, retain only
                # the newest target instead of replaying a stale burst later.
                command_qos = QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=4,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                )
                for source, topic in (
                    ("motion", str(mux_config.get("motion_topic", "/control/motion/joint_targets"))),
                    ("vr", str(mux_config.get("vr_topic", "/control/vr/joint_states"))),
                    (
                        "exoskeleton",
                        str(
                            mux_config.get(
                                "exoskeleton_topic",
                                "/control/exoskeleton/joint_states",
                            )
                        ),
                    ),
                ):
                    if self._legacy_enabled and source == "motion":
                        continue
                    def mux_callback(
                        message: Any,
                        *,
                        source: str = source,
                    ) -> None:
                        self.forward_live_command(source, message, output_publisher.publish)

                    subscriptions.append(
                        command_node.create_subscription(
                            JointState,
                            topic,
                            self._timed_callback('mux:'+source, mux_callback),
                            command_qos,
                            callback_group=self._command_callback_group,
                        )
                    )
                    subscription_names.append(topic)

            for item in ([] if self._control_actor_mode else self.config.get("subscriptions", [])):
                # Recording enablement is independent of a headset projection.
                if not item.get("enabled", True) and item["topic"] not in self.camera_topics:
                    continue
                topic = item["topic"]
                msg_type_name = item["type"]
                outputs = list(item.get("outputs", ["websocket"]))
                event_outputs = [output for output in outputs if output != "record"]
                is_webrtc_color = bool(
                    self.on_frame is not None
                    and topic in self.camera_topics
                )
                # Pure recording topics are owned exclusively by the isolated
                # raw-CDR process. The main bridge retains only UI/control topics
                # and the exact Color topic consumed by WebRTC.
                if not event_outputs and not is_webrtc_color:
                    continue
                max_hz = float(item.get("max_hz", 0))
                event_max_hz = float(item.get("event_max_hz", max_hz))
                message_type = get_message(msg_type_name)
                tracker = TopicHealthTracker(
                    topic,
                    msg_type_name,
                    target_hz=float(item.get("target_hz", 0)),
                    min_hz=float(item.get("min_hz", 0)),
                    record_enabled="record" in outputs,
                )
                trackers[topic] = tracker

                def callback(
                    message: Any,
                    *,
                    topic: str = topic,
                    msg_type_name: str = msg_type_name,
                    outputs: list[str] = outputs,
                    event_outputs: list[str] = event_outputs,
                    is_webrtc_color: bool = is_webrtc_color,
                    max_hz: float = event_max_hz,
                    tracker: TopicHealthTracker = tracker,
                ) -> None:
                    now = time.monotonic()
                    tracker.record_message(now)
                    if self.on_frame is not None and is_webrtc_color:
                        try:
                            self.on_frame(topic, message)
                        except Exception:
                            pass
                    # ROS recording is handled by RosRecordingExecutor. Keeping
                    # it out of this callback prevents image serialization from
                    # starving dashboard health and WebRTC work.
                    if not event_outputs:
                        self._count_telemetry_message()
                        return
                    if max_hz and now - last_emit.get(topic, 0.0) < 1.0 / max_hz:
                        return
                    last_emit[topic] = now
                    payload = {}
                    if "CompressedImage" not in msg_type_name and "Image" not in msg_type_name:
                        try:
                            payload = message_to_ordereddict(message)
                            if msg_type_name == 'sensor_msgs/msg/JointState':
                                # JSON has no NaN. Keep gaps empty in the UI;
                                # the independent raw-CDR recorder retains NaN.
                                for field in ('position', 'velocity', 'effort'):
                                    payload[field] = [v if math.isfinite(v) else None
                                                      for v in payload[field]]
                        except Exception:
                            payload = {}
                    else:
                        # Image bytes use on_frame/WebRTC and the raw-CDR recorder.
                        # Even when websocket is selected, never expand pixels into
                        # JSON here: this executor also forwards joint commands.
                        payload = {}
                    event = envelope(
                        "ros_message",
                        "ros2",
                        payload,
                        topic=topic,
                        msg_type=msg_type_name,
                        stamp_ns=time.time_ns(),
                    )
                    self.on_event(event, event_outputs)
                    self._count_telemetry_message()

                subscriptions.append(
                    (camera_node if is_webrtc_color and camera_node is not None else telemetry_node).create_subscription(
                        message_type, topic, self._timed_callback('telemetry:'+topic, callback), subscription_qos(item),
                        callback_group=self._telemetry_callback_group if not is_webrtc_color else None,
                    )
                )
                subscription_names.append(topic)

            # Keep the standard VR frame health visible even before recording
            # is selected. This subscriber only counts messages; raw-CDR recording
            # remains owned by RosRecordingExecutor.
            if not self._control_actor_mode and "/vrdata" not in trackers:
                from std_msgs.msg import String

                vr_tracker = TopicHealthTracker("/vrdata", "std_msgs/msg/String")
                trackers["/vrdata"] = vr_tracker
                subscriptions.append(telemetry_node.create_subscription(
                    String, "/vrdata",
                    lambda message: vr_tracker.record_message(time.monotonic()),
                    qos_profile_sensor_data,
                    callback_group=self._telemetry_callback_group,
                ))
                subscription_names.append("/vrdata")

            # Observe remote ROS 2 /rosout logs (e.g. inference clients running on
            # another host) on the telemetry executor only, never on the real-time
            # control actor, so inference faults/clipping surface in runtime logs.
            if not self._control_actor_mode and self.config.get("rosout_diagnostics", True):
                try:
                    from rcl_interfaces.msg import Log as RosoutLog
                    from ..diagnostic_logs import RosoutLogFilter

                    rosout_filter = RosoutLogFilter()

                    def rosout_cb(message: Any) -> None:
                        stamp = getattr(message, "stamp", None)
                        sec = getattr(stamp, "sec", None)
                        nsec = getattr(stamp, "nanosec", 0)
                        for ev in rosout_filter.process(
                            name=getattr(message, "name", ""),
                            level=getattr(message, "level", 0),
                            msg=getattr(message, "msg", ""),
                            stamp_sec=sec,
                            stamp_nanosec=nsec,
                            file=getattr(message, "file", ""),
                            function=getattr(message, "function", ""),
                            line=getattr(message, "line", 0),
                        ):
                            self.on_event(ev, [])

                    subscriptions.append(telemetry_node.create_subscription(
                        RosoutLog, "/rosout", rosout_cb,
                        QoSProfile(
                            depth=50,
                            history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE,
                        ),
                        callback_group=self._telemetry_callback_group,
                    ))
                except Exception:
                    pass

            with self._lock:
                self._trackers = trackers
            self._set_status(state="running", subscriptions=subscription_names, error=None)
            if self._control_actor_mode:
                # Keep the original endpoint's default QoS mismatch warning,
                # but scan its read-only native event on the low-rate observer.
                # Custom/liveliness/deadline events remain on the actor node.
                from .qos_event_observer import QosEventObserver
                self._qos_event_observer = QosEventObserver([node])
                self._qos_event_observer.start()
                self._actor_thread_ident = threading.get_ident()
                self._actor_flush_commands = lambda: self._drain_commands(
                    node, publishers, get_message, set_message_fields, wait=0.)
                wake_guard = None
                if hasattr(node, 'create_guard_condition'):
                    wake_guard = node.create_guard_condition(lambda: None)
                    self._actor_wake = wake_guard.trigger
                setup_affinity = getattr(self, '_actor_setup_affinity', None)
                if callable(setup_affinity):
                    try:
                        setup_affinity(True)
                    except OSError:
                        pass
                ready_hook = getattr(self, '_actor_ready', None)
                if callable(ready_hook):
                    ready_hook()
                while not self._stop.is_set():
                    self._actor_checkpoint(allow_snapshot=False)
                    if self._stop.is_set():
                        break
                    self._actor_flush_commands()
                    self._tick_handover_holds()
                    self._tick_replay_alignment(node, publishers, get_message)
                    # Drain a bounded batch of ready callbacks before sending
                    # latest channel targets. No nested spin inside preparation.
                    self._spin_actor_callbacks(executor)
                    if self._stop.is_set():
                        break
                    self._actor_flush_commands()
                    self._drain_actor_targets()
                    self._tick_handover_holds()
                    self._tick_replay_alignment(node, publishers, get_message)
                    if not self._actor_targets:
                        self._actor_checkpoint(allow_snapshot=True)
            else:
                from .qos_event_observer import QosEventObserver
                unique_nodes = []
                seen_node_ids = set()
                for candidate in (node, telemetry_node, control_node, command_node, hand_node, camera_node):
                    if candidate is not None and id(candidate) not in seen_node_ids:
                        seen_node_ids.add(id(candidate))
                        unique_nodes.append(candidate)
                if unique_nodes:
                    self._qos_event_observer = QosEventObserver(unique_nodes)
                    self._qos_event_observer.start()
                telemetry_executor_thread = threading.Thread(
                    target=telemetry_executor.spin, name="ros-telemetry-executor", daemon=True)
                telemetry_executor_thread.start()
                if control_executor is not None:
                    control_executor_thread = threading.Thread(
                        target=control_executor.spin, name="ros-control-executor", daemon=True,
                    )
                    control_executor_thread.start()
                if command_executor is not None:
                    command_executor_thread = threading.Thread(
                        target=command_executor.spin, name="ros-command-executor", daemon=True,
                    )
                    command_executor_thread.start()
                if hand_executor is not None:
                    hand_executor_thread = threading.Thread(
                        target=hand_executor.spin, name="ros-hand-command-executor", daemon=True,
                    )
                    hand_executor_thread.start()
                if camera_executor is not None:
                    camera_executor_thread = threading.Thread(
                        target=camera_executor.spin,
                        name="ros-camera-executor",
                        daemon=True,
                    )
                    camera_executor_thread.start()
                executor_thread = threading.Thread(target=executor.spin, name="ros-bridge-executor", daemon=True)
                executor_thread.start()
                last_discovery = 0.0
                while not self._stop.is_set():
                    # Wake on enqueue: a fixed sleep added up to 10 ms to every /vrdata frame.
                    self._drain_commands(node, publishers, get_message, set_message_fields, wait=0.01)
                    self._tick_replay_alignment(node, publishers, get_message)
                    now = time.monotonic()
                    if now - last_discovery >= 2.0:
                        if dataset_process is not None:
                            dataset_process.check()
                        discovered = [
                            {"topic": name, "types": types}
                            for name, types in node.get_topic_names_and_types()
                        ]
                        self._set_status(discovered_topics=discovered)
                        last_discovery = now
        except Exception as exc:
            self._set_status(
                state="error",
                error=f"{type(exc).__name__}: {exc}",
                traceback=traceback.format_exc(limit=8),
            )
        finally:
            if self._control_actor_mode:
                with self._lock:
                    self._command_output_enabled = False
                    self._revoke_locked()
                    if node is not None and 'publishers' in locals():
                        try:
                            self._publish_hardware_enable_locked(node, publishers, False)
                        except Exception:
                            pass
                self._actor_wake = None
                self._actor_flush_commands = None
                if self._qos_event_observer is not None:
                    # Restore each native event to its original owner before
                    # rclpy destroys any publisher/subscription on that node.
                    self._qos_event_observer.close()
                if executor is not None:
                    executor.shutdown(timeout_sec=5.)
                    seen_nodes = set()
                    for actor_node in (telemetry_node, control_node, command_node, hand_node, camera_node, node):
                        if actor_node is not None and id(actor_node) not in seen_nodes:
                            executor.remove_node(actor_node)
                            seen_nodes.add(id(actor_node))
                if 'wake_guard' in locals() and wake_guard is not None and hasattr(node, 'destroy_guard_condition'):
                    try:
                        node.destroy_guard_condition(wake_guard)
                    except Exception:
                        pass
                # Release shared clock/collision resources before destroying the
                # single node in the normal main-node cleanup below.
                telemetry_node = None if telemetry_node is node else telemetry_node
                control_node = None if control_node is node else control_node
                command_node = None if command_node is node else command_node
                hand_node = None if hand_node is node else hand_node
                # Old cleanup still owns each distinct node, but the shared
                # executor must only be stopped and removed once.
                executor = telemetry_executor = control_executor = command_executor = hand_executor = camera_executor = None
            self._permit_sender = None
            if not self._control_actor_mode and self._qos_event_observer is not None:
                self._qos_event_observer.close()
            if telemetry_executor is not None:
                telemetry_executor.shutdown(timeout_sec=5.0)
            if telemetry_executor_thread is not None:
                telemetry_executor_thread.join(timeout=5.0)
            if telemetry_executor is not None and telemetry_node is not None:
                telemetry_executor.remove_node(telemetry_node)
            if telemetry_node is not None:
                telemetry_node.destroy_node()
            if control_executor is not None:
                control_executor.shutdown(timeout_sec=5.0)
            if control_executor_thread is not None:
                control_executor_thread.join(timeout=5.0)
            if command_executor is not None:
                command_executor.shutdown(timeout_sec=5.0)
            if command_executor_thread is not None:
                command_executor_thread.join(timeout=5.0)
            if hand_executor is not None:
                hand_executor.shutdown(timeout_sec=5.0)
            if hand_executor_thread is not None:
                hand_executor_thread.join(timeout=5.0)
            if camera_executor is not None:
                camera_executor.shutdown(timeout_sec=5.0)
            if camera_executor_thread is not None:
                camera_executor_thread.join(timeout=5.0)
            if camera_executor is not None and camera_node is not None:
                camera_executor.remove_node(camera_node)
            if camera_node is not None:
                camera_node.destroy_node()
            if executor is not None:
                executor.shutdown(timeout_sec=5.)
            if 'executor_thread' in locals() and executor_thread is not None:
                executor_thread.join(timeout=5.0)
            if dataset_process is not None:
                dataset_process.close()
                self._set_status(dataset_process=dict(state='stopped'))
            if robot_api_boundary is not None:
                robot_api_boundary.close()
            if self._control_clock is not None:
                self._control_clock.close()
            if command_executor is not None and command_node is not None:
                command_executor.remove_node(command_node)
            if command_node is not None:
                command_node.destroy_node()
            if hand_executor is not None and hand_node is not None:
                hand_executor.remove_node(hand_node)
            if hand_node is not None:
                hand_node.destroy_node()
            if control_executor is not None and control_node is not None:
                control_executor.remove_node(control_node)
            if control_node is not None:
                control_node.destroy_node()
            if executor is not None and node is not None:
                executor.remove_node(node)
            if node is not None:
                node.destroy_node()
            if context is not None:
                try:
                    context.try_shutdown()
                except Exception:
                    pass
            if self.status()["state"] != "error":
                self._set_status(state="stopped")

    def _setup_ownership_ros(self, node, publishers, permit_pub, output_pub, subscriptions,
                             *, command_node=None, status_node=None):
        """Reuse Header/String/JointState on the private HC control chain.

        Public Servo inputs keep their existing header contract. The identity in
        a *private* target's frame_id is removed before the public projection.
        """
        import copy
        import json
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Header, String
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from .control_ownership import ControlToken

        mux_config = self.config.get("command_mux", {})
        source_topic = str(mux_config.get("control_source_topic", "/control/source"))
        source_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        control_source_publisher = node.create_publisher(String, source_topic, source_qos)
        publishers[(source_topic, "std_msgs/msg/String")] = control_source_publisher
        control_source_publisher.publish(String(data=self._command_source))

        observer_hook = (getattr(self, '_observer_ros_publish', None)
                         if self._control_actor_mode else None)
        observer_hook = observer_hook if callable(observer_hook) else None
        state_pub = events_pub = action_pub = None
        if observer_hook is None:
            state_pub = node.create_publisher(String, '/status/control/ownership', QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            events_pub = node.create_publisher(String, '/events/control/intervention', 100)
            action_pub = node.create_publisher(String, '/internal/control/action_evidence', 100)

        def publish_observer(topic, payload, publisher):
            if observer_hook is not None:
                # The host supplies a bounded nonblocking outbox. It owns JSON
                # encoding and these read-only DDS projections in the parent.
                if observer_hook(topic, payload) is False:
                    self._actor_counts['observer_ros_dropped'] += 1
            else:
                publisher.publish(String(data=json.dumps(payload, allow_nan=False)))
        previous_sink = self._action_sink
        actor_evidence = deque(maxlen=128)
        def evidence_sink(evidence):
            if self._control_actor_mode:
                previous_sink(evidence)
                if len(actor_evidence) == actor_evidence.maxlen:
                    self._actor_counts['dds_evidence_dropped'] += 1
                actor_evidence.append(evidence)
            else:
                previous_sink(evidence)
                publish_observer('/internal/control/action_evidence', evidence, action_pub)
        self._action_sink = evidence_sink

        def send(token, phase, cutoff_ns, active):
            # Publish the revoke immediately, independently of the general HTTP
            # command queue and the 50 ms heartbeat. Keep-last heartbeats repeat
            # the transaction until both receivers confirm it.
            if self._control_actor_mode and self._actor_thread_ident != threading.get_ident():
                self._enqueue('_actor_permit', (token, phase, cutoff_ns, active))
                return
            if active and phase == 'grant' and self._actor_output_blocked():
                return
            peers = self.ownership.peers
            key = '#'.join((token.key(), phase if active else 'off',
                            peers.get('solver' if self._legacy_enabled else 'motion', ''), peers.get('teleop', '')))
            permit_pub.publish(Header(stamp=node.get_clock().now().to_msg(), frame_id=key))
            if phase == 'revoke' and self.ownership.state in {'OFF', 'FAULT', 'ESTOP'}:
                self._publish_hardware_enable_locked(node, publishers, False)
        self._permit_sender = send

        def ack(msg):
            try:
                value = json.loads(msg.data)
                participant, instance = value['participant'], value['instance']
                if participant not in self.ownership.required_peers or not isinstance(instance, str) or not instance:
                    return
                age = node.get_clock().now().nanoseconds-int(value['stamp_ns'])
                if not -50_000_000 <= age <= 300_000_000:
                    return
                self.ownership.peer(participant, instance)
                if value.get('token'):
                    self.ownership.acknowledge(ControlToken.from_key(value['token']), value['phase'],
                        participant, instance, value.get('success') is True, value.get('reason', ''))
                tick()
            except (ValueError, KeyError, TypeError):
                return

        def semantic_input(msg):
            entered_ns = node.get_clock().now().nanoseconds
            try:
                value = json.loads(msg.data)
                self.receive_intervention_input(value, callback_entry_ns=entered_ns)
                tick()
            except (ValueError, KeyError, TypeError) as error:
                with self._lock:
                    self._status['last_input_callback_error'] = dict(
                        stamp_ns=node.get_clock().now().nanoseconds,
                        error=f'{type(error).__name__}: {error}')
                return

        def owned_target(msg):
            try:
                key, frame = msg.header.frame_id.split('#', 1)
                token = ControlToken.from_key(key)
            except (ValueError, AttributeError):
                return
            if self._legacy_enabled:
                # The legacy router constructs independent group targets and
                # strips the private frame there; do not clone all joints first.
                self._boundary.receive_owned(msg, token, frame_id=frame)
                return
            target = copy.deepcopy(msg)
            target.header.frame_id = frame
            # First version opens arms and measured grippers only. Other axes
            # remain held, even if an internal producer sends a mixed command.
            if self._public_api:
                allowed = {self._public_api.joints[n]['public_name']
                           for group, names in self._public_api.groups.items()
                           if group.endswith(('_arm', '_gripper')) for n in names}
                if self._boundary:
                    allowed.update(self._public_api.joints[n]['public_name']
                                   for n in self._boundary.gripper_publishers)
                if not set(target.name) <= allowed:
                    return
            self.forward_live_command(token.source, target, output_pub.publish, token)

        def tick():
            with self._lock:
                ownership = self.ownership
                ownership.watchdog()
                recovery = getattr(self, '_recovery', None)
                if recovery:
                    if ownership.token != recovery[0] or time.monotonic()-recovery[1] > 2.:
                        self._recovery = None
                        self._hardware_enable_sent_epoch = None
                        self._publish_hardware_enable_locked(node, publishers, False)
                    elif self._hardware_ready_last > recovery[1] and self.control_ready():
                        self._recovery = None
                        ownership.recover(control_ready=True)
                if ownership.state in {'AUTO', 'MANUAL'} and self._boundary and not self._boundary.feedback_fresh():
                    if self._legacy_enabled:
                        self._status['last_feedback_failure'] = dict(
                            stamp_ns=node.get_clock().now().nanoseconds,
                            **self._boundary.status())
                    ownership.fault('necessary robot feedback lost')
                ownership.advance(control_ready=self._handover_control_ready_locked(),
                                  manual_ready=ownership.input_valid and ownership.gripped)
                if (ownership.state in {'AUTO', 'MANUAL'} and not self._command_output_enabled
                        and not self._actor_output_blocked()):
                    if self._command_source != ownership.token.source:
                        self._command_source = ownership.token.source
                        control_source_publisher.publish(String(data=self._command_source))
                    self._source_cutoff = ownership.cutoff_ns * 1e-9
                    self._command_output_enabled = True
                    # Normal handover fences Motion and this final sender.
                    # Hardware enable is a separate explicit safety operation;
                    # toggling it here would latch a driver stop on every Grip.
            self._tick_handover_holds()
        event_cursor = 0
        state_last = 0.
        state_sequence = -1
        diagnostic_last = time.monotonic()

        def rejection_counts():
            # Source switches and closed authority routinely reject commands.
            # Report invalid commands and boundary failures separately.
            counts = Counter({reason: count for reason, count in self._mux_rejection_reasons.items()
                              if reason.partition(':')[2] in {
                                  'invalid_target', 'stale_or_reordered', 'boundary_rejected', 'commit_rejected'}})
            if self._legacy_enabled and self._boundary:
                counts.update({reason: count for reason, count in self._boundary.diagnostics.items()
                               if reason.startswith('rejected:')})
            return counts

        with self._lock:
            diagnostic_previous = rejection_counts()
            clip_previous = (self._boundary.diagnostics.get('arm_velocity_clipped', 0)
                             if self._legacy_enabled and self._boundary else 0)
        def publish_status():
            """Snapshot authority briefly; DDS/JSON work never holds its lock.

            One telemetry executor serializes publication. Events retain their
            order; current state is coalesced at the existing 10 Hz cadence.
            This observer never advances, grants or revokes robot authority.
            """
            nonlocal event_cursor, state_last, state_sequence, diagnostic_last, diagnostic_previous, clip_previous
            # snapshot() also takes this same RLock. Its internal timestamp
            # lookup would therefore still run under the outer publication
            # lock unless the observational clock is sampled here first.
            wall_ns = self.ownership.ros_clock()
            with self._lock:
                ownership = self.ownership
                events = [event for event in ownership.events
                          if event['sequence'] > event_cursor]
                now = time.monotonic()
                state = (ownership.snapshot(wall_ns=wall_ns)
                         if now-state_last >= .1 or state_sequence != ownership.event_seq
                         else None)
                sequence = ownership.event_seq
                if state is not None:
                    # Recording-only evidence, sampled under the existing
                    # observer lock. It never grants hardware authority.
                    state['recording_output'] = dict(
                        allowed=bool(self._command_output_enabled
                            and not self._actor_output_blocked()
                            and self._hardware_ready and not self._replay_active
                            and self._command_source == 'vr'
                            and ownership.state not in {'FAULT', 'ESTOP'}),
                        output_epoch=self._output_epoch,
                        source=self._command_source,
                        stamp_ns=wall_ns)
                diagnostic = None
                clip_diagnostic = None
                if now-diagnostic_last >= 1.0:
                    counts = rejection_counts()
                    delta = counts-diagnostic_previous
                    if delta:
                        diagnostic = dict(state=ownership.state, epoch=ownership.epoch, counts=dict(delta))
                        if any(key.startswith('rejected:') for key in delta):
                            diagnostic.update(recent_rejection=self._boundary.recent_rejection,
                                              rejection_stamp_ns=self._boundary.last_rejection_ns)
                    diagnostic_previous, diagnostic_last = counts, now
                    if self._legacy_enabled and self._boundary:
                        arm_clips = int(self._boundary.diagnostics.get('arm_velocity_clipped', 0))
                        if arm_clips > clip_previous:
                            clip_diagnostic = dict(
                                state=ownership.state, epoch=ownership.epoch,
                                count=arm_clips - clip_previous, total=arm_clips,
                                last_clip=dict(self._boundary.last_clip))
                            clip_previous = arm_clips
                        self._boundary.arm_publish_gap_max_ms = 0.0
            while actor_evidence:
                evidence = actor_evidence.popleft()
                publish_observer('/internal/control/action_evidence', evidence, action_pub)
            errors = []
            for event in events:
                # This loop is outside the actuator/authority lock. Persist
                # every transition, including the precursor ACKs and handover,
                # instead of retaining only the final FAULT log line.
                self.on_event(envelope('control_event', 'ros_bridge', event), [])
                publish_observer('/events/control/intervention', event, events_pub)
                if (event['kind'] in {'recording_failed', 'heartbeat_timeout', 'manual_input_timeout'} or
                        (event['kind'] == 'revoked' and event['state'] in {'FAULT', 'ESTOP'})):
                    errors.append(event)
                event_cursor = event['sequence']
            if errors and not self._control_actor_mode:
                node.get_logger().error('[control-event] '+json.dumps(errors, allow_nan=False))
            if diagnostic is not None:
                self.on_event(envelope('control_diagnostic', 'ros_bridge', diagnostic), [])
                if not self._control_actor_mode:
                    node.get_logger().error('[control-diag] '+json.dumps(diagnostic, allow_nan=False))
            if clip_diagnostic is not None:
                self.on_event(envelope('control_clip', 'ros_bridge', clip_diagnostic), [])
            if state is not None:
                publish_observer('/status/control/ownership', state, state_pub)
                state_last = now
                state_sequence = sequence

        status_executor_node = status_node if status_node is not None else node
        # State is intentionally coalesced to 10 Hz above. Polling that
        # observer at 100 Hz only contends with the shared final-command lock
        # and has caused >150 ms action gaps under CPU load. 20 Hz preserves
        # prompt event/status delivery while halving lock pressure.
        status_executor_node.create_timer(.1 if self._control_actor_mode else .05,
            self._timed_callback('ownership_status', publish_status),
            callback_group=(self._telemetry_callback_group if status_node is not None
                            else self._ownership_callback_group))

        subscriptions.extend([
            node.create_subscription(String, '/status/control/ack', self._timed_callback('ownership_ack', ack), 100, callback_group=self._ownership_callback_group),
            node.create_subscription(String, '/events/teleop/clutch', self._timed_callback('ownership_input', semantic_input), 100, callback_group=self._ownership_callback_group),
            # Motion and the gripper adapter are independent producers. Keep
            # a bounded burst so neither overwrites the other before dispatch;
            # source age and immutable authority are still checked on receipt.
            (command_node or node).create_subscription(JointState, '/internal/control/joint_targets', self._timed_callback('owned_target', owned_target), 10,
                                     callback_group=self._command_callback_group),
        ])
        node.create_timer(.02, self._timed_callback('ownership_tick', tick), callback_group=self._ownership_callback_group)

    def _actor_negative_command(self, command, args):
        if (command == 'stop' or command == 'command_output' and not args[0] or
                command == '_actor_permit' and (not args[3] or args[1] == 'revoke')):
            return True
        if command != 'publish':
            return False
        topic, kind, data = args
        return (kind == 'std_msgs/msg/Bool' and
            ((topic == self.config.get('stop_topic', '/control/emergency_stop') and data.get('data') is True) or
             (topic in {'/control/teleop/enabled', self.config.get('command_mux', {}).get(
                 'hardware_enable_topic', '/control/hardware/enabled')} and data.get('data') is False)))

    def _actor_queue_item_allowed(self, item):
        if not self._control_actor_mode:
            return True
        if self._stop.is_set() and item[0] != 'stop':
            return False
        if self._actor_output_blocked() and not self._actor_negative_command(*item[:2]):
            return False
        if len(item) != 3:
            return False  # An unfenced pre-actor command cannot acquire authority.
        allowed = getattr(self, '_actor_command_allowed', None)
        return (allowed(item[2], item[0], item[1]) if callable(allowed)
                else item[2] == self._output_epoch)

    def _drain_commands(
        self,
        node: Any,
        publishers: dict[tuple[str, str], Any],
        get_message: Callable[[str], Any],
        set_message_fields: Callable[[Any, dict[str, Any]], None],
        wait: float = 0.0,
    ) -> None:
        if (self._control_actor_mode and
                self._actor_thread_ident != threading.get_ident()):
            raise RuntimeError('control DDS commands must be drained by the actor thread')
        for index in range(16 if self._control_actor_mode else 100):
            try:
                if self._control_actor_mode and self._actor_urgent:
                    item = self._actor_urgent.popleft()
                elif index == 0 and wait > 0:
                    item = self._commands.get(timeout=wait)
                else:
                    try:
                        item = self._commands.get_nowait()
                    except queue.Empty:
                        if not self._control_actor_mode or not self._actor_replay:
                            raise
                        _, item = self._actor_replay.popitem()
                command, args = item[:2]
                if self._control_actor_mode:
                    if not self._actor_queue_item_allowed(item):
                        self._actor_counts['discarded_commands'] += 1
                        continue
            except queue.Empty:
                break
            try:
                if command == '_actor_permit':
                    if self._permit_sender is not None:
                        self._permit_sender(*args)
                elif command == 'manual_home':
                    with self._lock:
                        if (args != self.ownership.token or self.ownership.state != 'MANUAL'
                                or not self._command_output_enabled or not self._ready_locked(time.monotonic())):
                            continue
                        from std_msgs.msg import Header
                        message = Header(stamp=node.get_clock().now().to_msg(), frame_id=args.key())
                        self._publisher(node, publishers, '/internal/vr/home_request',
                                        'std_msgs/msg/Header', Header).publish(message)
                elif command == 'replay_home':
                    with self._lock:
                        epoch, output_resumed = args
                        if epoch != self._output_epoch or not self._replay_home_allowed_locked(
                                output_resumed=output_resumed):
                            continue
                        from std_msgs.msg import Bool
                        self._publisher(node, publishers, '/teleop/arm/home',
                                        'std_msgs/msg/Bool', Bool).publish(Bool(data=True))
                        self._command_output_enabled = True
                elif command == 'ownership_recover':
                    with self._lock:
                        if args != getattr(self, '_recovery', None) or args[0] != self.ownership.token:
                            continue
                        from std_msgs.msg import Bool
                        self._publisher(node, publishers, '/control/emergency_stop', 'std_msgs/msg/Bool', Bool).publish(Bool(data=False))
                        self._hardware_enable_sent_epoch = None
                        self._publish_hardware_enable_locked(node, publishers, True)
                elif command == "publish":
                    topic, msg_type_name, data = args
                    if str(topic) == "/control/joint_cmd" or "/msg/" not in str(msg_type_name):
                        continue
                    if self.ownership.active and self._ownership_control_topic(topic):
                        continue
                    message_type = get_message(msg_type_name)
                    publisher = self._publisher(
                        node, publishers, topic, msg_type_name, message_type
                    )
                    message = message_type()
                    set_message_fields(message, data)
                    self._actor_checkpoint()
                    if not self._actor_queue_item_allowed(item):
                        continue
                    publisher.publish(message)
                elif command in {"publish_raw", "replay_raw"}:
                    topic, msg_type_name, raw_bytes = args[:3]
                    if str(topic) == "/control/joint_cmd" or "/msg/" not in str(msg_type_name):
                        continue
                    if not self._raw_replay_destination_allowed(topic):
                        continue
                    if self.ownership.active and self._ownership_control_topic(topic):
                        continue
                    if command == "replay_raw":
                        with self._lock:
                            if not self._replay_allowed_locked(args[3]):
                                continue
                    message_type = get_message(msg_type_name)
                    from rclpy.serialization import deserialize_message

                    message = deserialize_message(raw_bytes, message_type)
                    if command == "replay_raw":
                        self._publish_replay_joint_message(
                            node,
                            publishers,
                            topic,
                            msg_type_name,
                            message_type,
                            message,
                            epoch=args[3],
                            convert_public=True,
                        )
                    else:
                        publisher = self._publisher(
                            node, publishers, topic, msg_type_name, message_type
                        )
                        self._actor_checkpoint()
                        if self._actor_queue_item_allowed(item):
                            publisher.publish(message)
                elif command == "stop":
                    topic, reason = args
                    from std_msgs.msg import Bool

                    publisher = self._publisher(
                        node, publishers, topic, "std_msgs/msg/Bool", Bool
                    )
                    message = Bool(data=True)
                    publisher.publish(message)
                    # emergency_stop() already revoked permission synchronously.
                    # Do not overwrite a later explicit resume queued after it.
                    if not self._control_actor_mode:
                        node.get_logger().warning(f"Emergency stop: {reason}")
                elif command == "control_source":
                    if self.ownership.active:
                        continue
                    mux_config = self.config.get("command_mux", {})
                    topic = str(
                        mux_config.get(
                            "control_source_topic", "/control/source"
                        )
                    )
                    from std_msgs.msg import String

                    publisher = self._publisher(
                        node, publishers, topic, "std_msgs/msg/String", String
                    )
                    publisher.publish(String(data=str(args)))
                    if not self._control_actor_mode:
                        node.get_logger().info(f"Joint command source: {args}")
                elif command == "command_output":
                    if self.ownership.active:
                        continue
                    enabled, epoch = args
                    with self._lock:
                        if (epoch != self._output_epoch or
                                enabled != self._command_output_enabled):
                            continue  # A subsequent stop/source change revoked this request.
                        self._publish_hardware_enable_locked(node, publishers, enabled)
                    if not self._control_actor_mode:
                        node.get_logger().info(
                            "Joint command output %s"
                            % ("enabled" if enabled else "disabled")
                        )
            except Exception as exc:
                self._set_status(error=f"publish failed: {type(exc).__name__}: {exc}")

        # Source changes, ready loss and replay completion can revoke output
        # without a queued enable request. Propagate their stop to hardware.
        # True is an explicit resume event only; never periodically re-arm a
        # stopped/restarted adapter, or replay a queued pre-stop enable.
        with self._lock:
            self._ready_locked(time.monotonic())
            if not getattr(self, '_recovery', None) and not self._command_output_enabled and (not self.ownership.active or
                    self.ownership.state in {'FAULT', 'ESTOP'}):
                self._publish_hardware_enable_locked(node, publishers, False)

    def _publish_hardware_enable_locked(self, node, publishers, enabled):
        if enabled and self._actor_output_blocked():
            return
        now = time.monotonic()
        if self._hardware_enable_sent_epoch == self._output_epoch and (
                enabled or now-getattr(self, '_hardware_enable_last_sent', float('-inf')) < .1):
            return
        from std_msgs.msg import Bool

        topic = str(self.config.get("command_mux", {}).get(
            "hardware_enable_topic", "/control/hardware/enabled"))
        publisher = self._publisher(node, publishers, topic, "std_msgs/msg/Bool", Bool)
        publisher.publish(Bool(data=enabled))
        self._hardware_enable_sent_epoch = self._output_epoch
        # Reassert a stop across DDS discovery/restarts. Enabling remains an
        # explicit one-shot action and is never repeated by this heartbeat.
        self._hardware_enable_last_sent = now

    @staticmethod
    def _publisher(
        node: Any,
        publishers: dict[tuple[str, str], Any],
        topic: str,
        msg_type_name: str,
        message_type: Any,
    ) -> Any:
        key = (topic, msg_type_name)
        if key not in publishers:
            qos = 10
            if topic in {'/status/control/ownership', '/events/control/intervention',
                         '/internal/control/action_evidence'}:
                from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
                qos = QoSProfile(depth=1 if topic == '/status/control/ownership' else 100,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=(DurabilityPolicy.TRANSIENT_LOCAL if topic == '/status/control/ownership'
                                else DurabilityPolicy.VOLATILE))
            publishers[key] = node.create_publisher(message_type, topic, qos)
        return publishers[key]
