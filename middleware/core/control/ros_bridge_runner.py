"""RosBridge 后台 ROS 2 运行循环（节点/执行器创建、订阅接线、自旋与安全回收）。"""
from __future__ import annotations

import json
import math
import os
import threading
import time
import traceback
from typing import Any

from ..protocol import envelope
from .topic_health import TopicHealthTracker

_VR_TELEMETRY_TOPICS = frozenset(
    {
        "/vrdata",
        "/vrhand",
        "/observation/headset/pose",
        "/control/solver/joint_targets",
        "/control/vr/joint_states",
        "/status/hardware/ready",
    }
)


def _create_telemetry_subscription(
    node: Any,
    message_type: Any,
    topic: str,
    callback: Any,
    qos: Any,
    *,
    callback_group: Any = None,
    raw: bool = False,
) -> Any:
    """Create a ROS 2 subscription with optional raw=True, falling back for simple test mocks."""
    if raw:
        try:
            return node.create_subscription(
                message_type,
                topic,
                callback,
                qos,
                callback_group=callback_group,
                raw=True,
            )
        except TypeError:
            pass
    return node.create_subscription(
        message_type,
        topic,
        callback,
        qos,
        callback_group=callback_group,
    )


def _elevate_thread_nice(target_nice: int) -> None:
    """Best-effort per-thread CFS priority boost on Linux (never raises)."""
    if not hasattr(os, "setpriority") or not hasattr(threading, "get_native_id"):
        return
    try:
        tid = threading.get_native_id()
        current = os.getpriority(os.PRIO_PROCESS, tid)
        if current > target_nice:
            os.setpriority(os.PRIO_PROCESS, tid, target_nice)
    except OSError:
        pass


def _ingest_observed_joints(
    bridge: Any, message: Any, now: float | None = None
) -> None:
    names = getattr(message, "name", None)
    if names is None:
        return
    filtered = [str(n) for n in names if n]
    if filtered:
        bridge._latest_observed_joints_mono = (
            time.monotonic() if now is None else now
        )
        if filtered != getattr(bridge, "_latest_observed_joint_names", None):
            bridge._latest_observed_joint_names = filtered


def _ingest_drag_status(bridge: Any, message: Any) -> None:
    try:
        parsed = json.loads(getattr(message, "data", "") or "")
        if isinstance(parsed, dict):
            bridge._latest_drag_status = parsed
            bridge._latest_drag_status_mono = time.monotonic()
    except (ValueError, TypeError):
        pass


def _ingest_teleop_caps(bridge: Any, message: Any) -> None:
    try:
        parsed = json.loads(getattr(message, "data", "") or "")
    except (ValueError, TypeError):
        return
    if not isinstance(parsed, dict):
        return
    gc = parsed.get("generic_controller")
    caps = (
        parsed.get("hardware_capabilities")
        or (gc.get("hardware_capabilities") if isinstance(gc, dict) else None)
        or (gc.get("hardware_group_enabled") if isinstance(gc, dict) else None)
    )
    if isinstance(caps, dict):
        bridge._latest_teleop_capabilities = caps
        bridge._latest_teleop_capabilities_mono = time.monotonic()


def _safe_float(value: Any) -> float | None:
    val = float(value)
    return val if math.isfinite(val) else None


def _header_dict(header: Any) -> dict[str, Any]:
    stamp = header.stamp
    return {
        "stamp": {"sec": int(stamp.sec), "nanosec": int(stamp.nanosec)},
        "frame_id": str(header.frame_id),
    }


def _pose_dict(pose: Any) -> dict[str, Any]:
    p = pose.position
    o = pose.orientation
    return {
        "position": {"x": _safe_float(p.x), "y": _safe_float(p.y), "z": _safe_float(p.z)},
        "orientation": {
            "x": _safe_float(o.x),
            "y": _safe_float(o.y),
            "z": _safe_float(o.z),
            "w": _safe_float(o.w),
        },
    }


def _telemetry_message_payload(
    message: Any, msg_type_name: str, to_ordereddict: Any
) -> dict[str, Any]:
    """Build telemetry JSON dicts without expensive rosidl_runtime_py reflection on hot topics."""
    if msg_type_name == "sensor_msgs/msg/JointState":
        return {
            "header": _header_dict(message.header),
            "name": list(message.name),
            "position": [_safe_float(v) for v in message.position],
            "velocity": [_safe_float(v) for v in message.velocity],
            "effort": [_safe_float(v) for v in message.effort],
        }
    if msg_type_name == "std_msgs/msg/String":
        return {"data": str(message.data)}
    if msg_type_name == "std_msgs/msg/Bool":
        return {"data": bool(message.data)}
    if msg_type_name == "std_msgs/msg/Float64MultiArray":
        return {"data": [_safe_float(v) for v in message.data]}
    if msg_type_name == "geometry_msgs/msg/PoseStamped":
        return {"header": _header_dict(message.header), "pose": _pose_dict(message.pose)}
    if msg_type_name == "geometry_msgs/msg/PoseArray":
        return {
            "header": _header_dict(message.header),
            "poses": [_pose_dict(pose) for pose in message.poses],
        }
    if msg_type_name == "geometry_msgs/msg/TwistStamped":
        lin = message.twist.linear
        ang = message.twist.angular
        return {
            "header": _header_dict(message.header),
            "twist": {
                "linear": {"x": _safe_float(lin.x), "y": _safe_float(lin.y), "z": _safe_float(lin.z)},
                "angular": {"x": _safe_float(ang.x), "y": _safe_float(ang.y), "z": _safe_float(ang.z)},
            },
        }
    if msg_type_name == "geometry_msgs/msg/WrenchStamped":
        frc = message.wrench.force
        trq = message.wrench.torque
        return {
            "header": _header_dict(message.header),
            "wrench": {
                "force": {"x": _safe_float(frc.x), "y": _safe_float(frc.y), "z": _safe_float(frc.z)},
                "torque": {"x": _safe_float(trq.x), "y": _safe_float(trq.y), "z": _safe_float(trq.z)},
            },
        }
    return to_ordereddict(message)


class RosBridgeRunner:
    """将原 619 行 RosBridge._run() 拆解为清晰的分阶段生命周期执行器。"""

    def __init__(self, bridge: Any) -> None:
        self.bridge = bridge
        self.node: Any = None
        self.executor: Any = None
        self.camera_node: Any = None
        self.camera_executor: Any = None
        self.camera_executor_thread: threading.Thread | None = None
        self.telemetry_node: Any = None
        self.telemetry_executor: Any = None
        self.telemetry_executor_thread: threading.Thread | None = None
        self.vr_node: Any = None
        self.vr_executor: Any = None
        self.vr_executor_thread: threading.Thread | None = None
        self.control_node: Any = None
        self.control_executor: Any = None
        self.control_executor_thread: threading.Thread | None = None
        self.command_node: Any = None
        self.command_executor: Any = None
        self.command_executor_thread: threading.Thread | None = None
        self.hand_node: Any = None
        self.hand_executor: Any = None
        self.hand_executor_thread: threading.Thread | None = None
        self.executor_thread: threading.Thread | None = None
        self.diagnostics_thread: threading.Thread | None = None
        self.discovery_thread: threading.Thread | None = None
        self._diagnostics_stop = threading.Event()
        self.context: Any = None
        self.robot_api_boundary: Any = None
        self.dataset_process: Any = None
        self.wake_guard: Any = None
        self.publishers: dict[tuple[str, str], Any] = {}
        self.subscriptions: list[Any] = []
        self.subscription_names: list[str] = []
        self._joint_obs_ingested: bool = False
        self.trackers: dict[str, TopicHealthTracker] = {}
        self.last_emit: dict[str, float] = {}

    def _init_nodes_and_executors(self, domain_id: int) -> None:
        import rclpy
        from rclpy.callback_groups import (
            MutuallyExclusiveCallbackGroup,
            ReentrantCallbackGroup,
        )
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from .ros_executor import create_single_threaded_executor

        bridge = self.bridge
        setup_affinity = getattr(bridge, "_actor_setup_affinity", None)
        if bridge._control_actor_mode and callable(setup_affinity):
            try:
                setup_affinity(False)
            except OSError:
                pass
        self.context = Context()
        rclpy.init(args=[], context=self.context, domain_id=domain_id)
        node_options = (
            {"enable_rosout": False, "start_parameter_services": False}
            if bridge._control_actor_mode
            else {}
        )
        base_name = bridge.config.get("node_name", "hc_teleop_middleware")
        self.node = rclpy.create_node(base_name, context=self.context, **node_options)

        def control_node_for(suffix: str) -> Any:
            if bridge._control_actor_mode:
                return self.node
            return rclpy.create_node(
                base_name + suffix,
                context=self.context,
                enable_rosout=False,
                start_parameter_services=False,
            )

        self.executor = create_single_threaded_executor(
            SingleThreadedExecutor, context=self.context
        )
        bridge._ownership_callback_group = MutuallyExclusiveCallbackGroup()
        bridge._command_callback_group = MutuallyExclusiveCallbackGroup()
        bridge._hand_command_callback_group = MutuallyExclusiveCallbackGroup()
        bridge._telemetry_callback_group = ReentrantCallbackGroup()
        self.executor.add_node(self.node)

        self.telemetry_node = control_node_for("_telemetry")
        self.telemetry_executor = (
            self.executor
            if bridge._control_actor_mode
            else create_single_threaded_executor(
                SingleThreadedExecutor, context=self.context
            )
        )
        if self.telemetry_node is not self.node:
            self.telemetry_executor.add_node(self.telemetry_node)

        if bridge._mux_enabled:
            for attr_node, attr_exec, suffix in (
                ("control_node", "control_executor", "_control"),
                ("command_node", "command_executor", "_commands"),
                ("hand_node", "hand_executor", "_hands"),
            ):
                n = control_node_for(suffix)
                ex = (
                    self.executor
                    if bridge._control_actor_mode
                    else create_single_threaded_executor(
                        SingleThreadedExecutor, context=self.context
                    )
                )
                if n is not self.node:
                    ex.add_node(n)
                setattr(self, attr_node, n)
                setattr(self, attr_exec, ex)

        if not bridge._control_actor_mode:
            self.vr_node = rclpy.create_node(
                base_name + "_vr_telemetry",
                context=self.context,
                enable_rosout=False,
                start_parameter_services=False,
            )
            self.vr_executor = create_single_threaded_executor(
                SingleThreadedExecutor, context=self.context
            )
            self.vr_executor.add_node(self.vr_node)
            try:
                from std_msgs.msg import String as _VrString

                vr_pub = bridge._publisher(
                    self.node, self.publishers, "/vrdata", "std_msgs/msg/String", _VrString
                )
                with bridge._direct_publish_lock:
                    bridge._direct_string_publishers["/vrdata"] = (vr_pub, _VrString)
            except Exception:
                pass

            relay = getattr(bridge, "_ownership_relay", None)
            if relay is not None:
                from std_msgs.msg import String
                from .ownership_relay import OWNERSHIP_TOPIC

                publisher = bridge._publisher(
                    self.node, self.publishers, OWNERSHIP_TOPIC, "std_msgs/msg/String", String
                )
                clock = self.node.get_clock()
                relay.bind(publisher, String, lambda: clock.now().nanoseconds)

        if bridge.camera_topics and not bridge._control_actor_mode:
            self.camera_node = rclpy.create_node(
                base_name + "_camera",
                context=self.context,
                enable_rosout=False,
                start_parameter_services=False,
            )
            self.camera_executor = create_single_threaded_executor(
                SingleThreadedExecutor, context=self.context
            )
            self.camera_executor.add_node(self.camera_node)

    def _setup_command_mux(self) -> None:
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
            qos_profile_sensor_data,
        )
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool, Header, String
        from .command_dispatcher import CommandDispatcher
        from .control_clock import ControlClock

        bridge = self.bridge
        mux_config = bridge.config.get("command_mux", {})
        bridge._replay_home_publisher = bridge._publisher(
            self.node, self.publishers, "/teleop/arm/home", "std_msgs/msg/Bool", Bool
        )

        hardware_ready_topic = str(
            mux_config.get("hardware_ready_topic", "/status/hardware/ready")
        )

        def hardware_ready_cb(msg: Any) -> None:
            bridge.receive_hardware_ready(bool(getattr(msg, "data", False)))

        self.subscriptions.append(
            self.control_node.create_subscription(
                Bool,
                hardware_ready_topic,
                bridge._timed_callback("hardware_ready", hardware_ready_cb),
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
                callback_group=bridge._ownership_callback_group,
            )
        )
        self.subscription_names.append(hardware_ready_topic)

        output_topic = str(mux_config.get("output_topic", "/action/joint_states"))
        output_publisher = bridge._publisher(
            self.command_node,
            self.publishers,
            output_topic,
            "sensor_msgs/msg/JointState",
            JointState,
        )

        bridge._control_clock = ControlClock(self.node.get_clock())
        bridge._ros_now = lambda: bridge._control_clock.now_ns() * 1e-9
        permit_pub = self.node.create_publisher(
            Header,
            str(mux_config.get("motion_permit_topic", "/control/motion/permit")),
            1,
        )

        def publish_motion_permit() -> None:
            with bridge._lock:
                if bridge.ownership.active:
                    bridge._ownership_permit(
                        bridge.ownership.token,
                        bridge.ownership.phase,
                        bridge.ownership.cutoff_ns,
                        True,
                    )
                    return
                if (
                    bridge._ready_locked(time.monotonic())
                    and bridge._command_output_enabled
                    and not getattr(bridge, "_estop_latched", False)
                    and not bridge._actor_output_blocked()
                    and not bridge._replay_active
                    and bridge._command_source in {"vr", "motion"}
                ):
                    header = Header()
                    header.stamp = self.node.get_clock().now().to_msg()
                    header.frame_id = f"{bridge._command_source}:{bridge._output_epoch}"
                    permit_pub.publish(header)

        self.control_node.create_timer(
            0.05,
            bridge._timed_callback("ownership_permit", publish_motion_permit),
            callback_group=bridge._ownership_callback_group,
        )

        def reset_rt_metrics_cb(msg: Any) -> None:
            if not bool(getattr(msg, "data", False)):
                return
            with bridge._callback_timing_lock:
                bridge._callback_timings.clear()
                bridge._command_stage_timings.clear()
                bridge._slow_callbacks.clear()
                bridge._slow_command_stages.clear()
            bridge._action_gap_over_50ms_total = 0
            bridge._action_gap_max_ms = 0.0
            actor_counts = getattr(bridge, "_actor_counts", None)
            if isinstance(actor_counts, dict) and "action_gap_over_50ms" in actor_counts:
                actor_counts["action_gap_over_50ms"] = 0

        self.subscriptions.append(
            self.control_node.create_subscription(
                Bool,
                "/control/solver/reset_rt_metrics",
                reset_rt_metrics_cb,
                QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE),
                callback_group=bridge._ownership_callback_group,
            )
        )
        self.subscription_names.append("/control/solver/reset_rt_metrics")
        if bridge._legacy_enabled:
            from .legacy_control import LegacyTopicControl

            self.robot_api_boundary = LegacyTopicControl(
                self.command_node,
                bridge,
                output_publisher,
                feedback_node=self.control_node,
                hand_node=self.hand_node,
            )
            bridge._boundary = self.robot_api_boundary
        elif bridge._public_api is not None and bridge._public_api.grip_sample_rate_hz is not None:
            from .motion_grips import MotionGrips

            bridge._motion_grips = MotionGrips(self.hand_node, self.control_node, bridge, bridge._public_api)
        bridge._setup_ownership_ros(
            self.control_node,
            self.publishers,
            permit_pub,
            output_publisher,
            self.subscriptions,
            command_node=self.command_node,
            status_node=self.telemetry_node,
        )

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
                        "exoskeleton_topic", "/control/exoskeleton/joint_states"
                    )
                ),
            ),
        ):
            if bridge._legacy_enabled and source == "motion":
                continue

            def mux_callback(message: Any, *, source: str = source) -> None:
                bridge.forward_live_command(source, message, output_publisher.publish)

            self.subscriptions.append(
                self.command_node.create_subscription(
                    JointState,
                    topic,
                    bridge._timed_callback("mux:" + source, mux_callback),
                    command_qos,
                    callback_group=bridge._command_callback_group,
                )
            )
            self.subscription_names.append(topic)

        # Both paths validate the schema under the final send lock. Resolve it
        # before spinning so the first legacy command never has to parse YAML.
        expected_joints = CommandDispatcher.expected_action_joints(bridge)
        if not bridge._legacy_enabled and expected_joints:
            observation_topic = str(
                mux_config.get("observation_topic", "/observation/joint_states")
            )
            ingest_mux_joint_obs = observation_topic == "/observation/joint_states"
            if ingest_mux_joint_obs:
                self._joint_obs_ingested = True

            def observation_callback(
                message: Any, *, _ingest_obs: bool = ingest_mux_joint_obs
            ) -> None:
                if _ingest_obs:
                    _ingest_observed_joints(bridge, message)
                CommandDispatcher.observe_joint_state(bridge, message)

            self.subscriptions.append(
                self.control_node.create_subscription(
                    JointState,
                    observation_topic,
                    bridge._timed_callback("mux:observation", observation_callback),
                    qos_profile_sensor_data,
                    callback_group=bridge._ownership_callback_group,
                )
            )
            self.subscription_names.append(observation_topic)

    def _setup_telemetry_subscriptions(self, get_message: Any, message_to_ordereddict: Any) -> None:
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
            qos_profile_sensor_data,
        )
        from .ros_qos import subscription_qos

        try:
            from rclpy.serialization import deserialize_message as _deserialize_message
        except Exception:
            _deserialize_message = None

        bridge = self.bridge
        if bridge._control_actor_mode:
            return

        for item in bridge.config.get("subscriptions", []):
            topic = item["topic"]
            msg_type_name = item["type"]
            outputs = list(item.get("outputs", ["websocket"]))
            event_outputs = [output for output in outputs if output != "record"]
            is_webrtc_color = bool(
                bridge.on_frame is not None and topic in bridge.camera_topics
            )
            if (
                not item.get("enabled", True)
                and not is_webrtc_color
                and "websocket" not in event_outputs
            ):
                continue
            # Recording readers reset their statistics on prepare. A required
            # sensor needs an independent, continuous observation through that reset.
            required_sensor = topic in bridge.config.get("_required_sensor_topics", ())
            # A generic mux has no robot API boundary tracking feedback. Its
            # observation remains mandatory even without dashboard consumers.
            if (bridge.config.get("_startup_feedback_guard")
                    and not bridge.config.get("legacy_control_profile")
                    and not bridge.config.get("robot_api_profile")
                    and topic == bridge.config.get("command_mux", {}).get(
                        "observation_topic", "/observation/joint_states")):
                required_sensor = True
            if not event_outputs and not is_webrtc_color and not required_sensor:
                continue
            max_hz = float(item.get("max_hz", 0))
            event_max_hz = float(item.get("event_max_hz", max_hz))
            message_type = get_message(msg_type_name)
            tracker = TopicHealthTracker(
                topic,
                msg_type_name,
                target_hz=float(item.get("target_hz", 0)),
                min_hz=float(item.get("min_hz", 0)),
                record_enabled=bool(item.get("enabled", True)) and "record" in outputs,
            )
            self.trackers[topic] = tracker

            use_raw = (
                _deserialize_message is not None
                and not is_webrtc_color
                and topic not in {"/status/arms/drag", "/status/teleop"}
            )

            def callback(
                message: Any,
                *,
                topic: str = topic,
                msg_type_name: str = msg_type_name,
                message_type: Any = message_type,
                event_outputs: list[str] = event_outputs,
                is_webrtc_color: bool = is_webrtc_color,
                max_hz: float = event_max_hz,
                tracker: TopicHealthTracker = tracker,
            ) -> None:
                now = time.monotonic()
                tracker.record_message(now)
                is_raw_bytes = isinstance(message, (bytes, bytearray, memoryview))
                if topic == "/observation/joint_states":
                    if is_raw_bytes:
                        bridge._latest_observed_joints_mono = now
                        if (
                            _deserialize_message is not None
                            and not getattr(bridge, "_latest_observed_joint_names", None)
                        ):
                            try:
                                message = _deserialize_message(bytes(message), message_type)
                                is_raw_bytes = False
                                _ingest_observed_joints(bridge, message, now)
                            except Exception:
                                pass
                    else:
                        _ingest_observed_joints(bridge, message, now)
                elif topic == "/status/arms/drag":
                    _ingest_drag_status(bridge, message)
                elif topic == "/status/teleop":
                    _ingest_teleop_caps(bridge, message)
                if bridge.on_frame is not None and is_webrtc_color:
                    try:
                        bridge.on_frame(topic, message)
                    except Exception:
                        pass
                if not event_outputs:
                    bridge._count_telemetry_message()
                    return
                if max_hz and now - self.last_emit.get(topic, 0.0) < 1.0 / max_hz:
                    return
                self.last_emit[topic] = now
                has_ws_fn = getattr(bridge, "_has_ws_clients", None)
                ws_only = all(out == "websocket" for out in event_outputs)
                if ws_only and callable(has_ws_fn) and not has_ws_fn():
                    if (
                        topic == "/observation/joint_states"
                        and is_raw_bytes
                        and _deserialize_message is not None
                    ):
                        try:
                            msg_obj = _deserialize_message(bytes(message), message_type)
                            _ingest_observed_joints(bridge, msg_obj, now)
                        except Exception:
                            pass
                    bridge._count_telemetry_message()
                    return
                payload: dict[str, Any] = {}
                if "CompressedImage" not in msg_type_name and "Image" not in msg_type_name:
                    try:
                        if is_raw_bytes and _deserialize_message is not None:
                            message = _deserialize_message(bytes(message), message_type)
                            if topic == "/observation/joint_states":
                                _ingest_observed_joints(bridge, message, now)
                        payload = _telemetry_message_payload(
                            message, msg_type_name, message_to_ordereddict
                        )
                    except Exception:
                        payload = {}
                event = envelope(
                    "ros_message",
                    "ros2",
                    payload,
                    topic=topic,
                    msg_type=msg_type_name,
                    stamp_ns=time.time_ns(),
                )
                bridge.on_event(event, event_outputs)
                bridge._count_telemetry_message()

            if is_webrtc_color and self.camera_node is not None:
                target_node = self.camera_node
                cb_group = None
            elif topic in _VR_TELEMETRY_TOPICS and self.vr_node is not None:
                target_node = self.vr_node
                cb_group = None
            else:
                target_node = self.telemetry_node
                cb_group = bridge._telemetry_callback_group
            self.subscriptions.append(
                _create_telemetry_subscription(
                    target_node,
                    message_type,
                    topic,
                    bridge._timed_callback("telemetry:" + topic, callback),
                    subscription_qos(item),
                    callback_group=cb_group,
                    raw=use_raw,
                )
            )
            self.subscription_names.append(topic)
            if topic == "/observation/joint_states":
                self._joint_obs_ingested = True

        if "/vrdata" not in self.trackers:
            from std_msgs.msg import String

            vr_tracker = TopicHealthTracker("/vrdata", "std_msgs/msg/String")
            self.trackers["/vrdata"] = vr_tracker
            vr_target_node = self.vr_node if self.vr_node is not None else self.telemetry_node
            self.subscriptions.append(
                _create_telemetry_subscription(
                    vr_target_node,
                    String,
                    "/vrdata",
                    lambda _message: vr_tracker.record_message(time.monotonic()),
                    subscription_qos(
                        {"topic": "/vrdata", "type": "std_msgs/msg/String", "qos_reliability": "reliable"}
                    ),
                    callback_group=(
                        None if vr_target_node is self.vr_node else bridge._telemetry_callback_group
                    ),
                    raw=_deserialize_message is not None,
                )
            )
            self.subscription_names.append("/vrdata")

        # Passive fallback subscriptions for profiles omitting /observation/joint_states,
        # /status/arms/drag, or /status/teleop (or configuring them with outputs: [] / enabled: false).
        # Do NOT register them in self.trackers (avoids false no_data/low_rate health alerts on
        # robots that do not publish them), and use BEST_EFFORT + VOLATILE QoS so DDS never raises
        # incompatible-QoS warnings against either RELIABLE or BEST_EFFORT publishers.
        if (
            not self._joint_obs_ingested
            or "/status/arms/drag" not in self.subscription_names
            or "/status/teleop" not in self.subscription_names
        ):
            fallback_qos = QoSProfile(
                depth=10,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            if not self._joint_obs_ingested:
                from sensor_msgs.msg import JointState as _FallbackJointState

                def _fallback_joint_obs_cb(msg: Any) -> None:
                    _ingest_observed_joints(bridge, msg)

                self.subscriptions.append(
                    self.telemetry_node.create_subscription(
                        _FallbackJointState,
                        "/observation/joint_states",
                        bridge._timed_callback("telemetry:/observation/joint_states", _fallback_joint_obs_cb),
                        fallback_qos,
                        callback_group=bridge._telemetry_callback_group,
                    )
                )
                self.subscription_names.append("/observation/joint_states")
                self._joint_obs_ingested = True

            if (
                "/status/arms/drag" not in self.subscription_names
                or "/status/teleop" not in self.subscription_names
            ):
                from std_msgs.msg import String

                for fallback_topic, ingest_fn in (
                    ("/status/arms/drag", _ingest_drag_status),
                    ("/status/teleop", _ingest_teleop_caps),
                ):
                    if fallback_topic in self.subscription_names:
                        continue

                    def _fallback_cb(
                        msg: Any,
                        *,
                        _ingest: Any = ingest_fn,
                    ) -> None:
                        _ingest(bridge, msg)

                    self.subscriptions.append(
                        self.telemetry_node.create_subscription(
                            String,
                            fallback_topic,
                            bridge._timed_callback("telemetry:" + fallback_topic, _fallback_cb),
                            fallback_qos,
                            callback_group=bridge._telemetry_callback_group,
                        )
                    )
                    self.subscription_names.append(fallback_topic)

        if bridge.config.get("rosout_diagnostics", True):
            try:
                from rcl_interfaces.msg import Log as RosoutLog
                from ..diagnostic_logs import RosoutLogFilter

                rosout_filter = RosoutLogFilter()

                def rosout_cb(message: Any) -> None:
                    stamp = getattr(message, "stamp", None)
                    for ev in rosout_filter.process(
                        name=getattr(message, "name", ""),
                        level=getattr(message, "level", 0),
                        msg=getattr(message, "msg", ""),
                        stamp_sec=getattr(stamp, "sec", None),
                        stamp_nanosec=getattr(stamp, "nanosec", 0),
                        file=getattr(message, "file", ""),
                        function=getattr(message, "function", ""),
                        line=getattr(message, "line", 0),
                    ):
                        bridge.on_event(ev, [])

                self.subscriptions.append(
                    self.telemetry_node.create_subscription(
                        RosoutLog,
                        "/rosout",
                        rosout_cb,
                        QoSProfile(
                            depth=50,
                            history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE,
                        ),
                        callback_group=bridge._telemetry_callback_group,
                    )
                )
            except Exception:
                pass

    def _make_qos_mismatch_callback(self) -> Any:
        bridge = self.bridge

        def _on_qos_mismatch(record: dict[str, Any]) -> None:
            topic = str(record.get("topic") or "<unknown>")
            kind = str(record.get("endpoint_kind") or "unknown")
            node = str(record.get("node") or "")
            ev_type = str(record.get("event_type") or "INCOMPATIBLE_QOS")
            bridge.on_event(
                envelope(
                    "qos_mismatch",
                    "dds/qos",
                    {
                        "level": "error",
                        "message": f"QoS 协议不匹配 话题 {topic} ({kind} on {node}, event={ev_type})",
                        **record,
                    },
                    subsystem="ros",
                    stamp_ns=time.time_ns(),
                ),
                ["websocket"],
            )

        return _on_qos_mismatch

    def _spin_actor_loop(self, get_message: Any, set_message_fields: Any) -> None:
        from .qos_event_observer import QosEventObserver

        bridge = self.bridge
        bridge._qos_event_observer = QosEventObserver(
            [self.node], on_mismatch=self._make_qos_mismatch_callback()
        )
        bridge._qos_event_observer.start()
        bridge._actor_thread_ident = threading.get_ident()
        bridge._actor_flush_commands = lambda: bridge._drain_commands(
            self.node, self.publishers, get_message, set_message_fields, wait=0.0
        )
        if hasattr(self.node, "create_guard_condition"):
            self.wake_guard = self.node.create_guard_condition(lambda: None)
            bridge._actor_wake = self.wake_guard.trigger
        setup_affinity = getattr(bridge, "_actor_setup_affinity", None)
        if callable(setup_affinity):
            try:
                setup_affinity(True)
            except OSError:
                pass
        ready_hook = getattr(bridge, "_actor_ready", None)
        if callable(ready_hook):
            ready_hook()
        while not bridge._stop.is_set():
            bridge._actor_checkpoint(allow_snapshot=False)
            if bridge._stop.is_set():
                break
            bridge._actor_flush_commands()
            bridge._tick_handover_holds()
            bridge._tick_replay_alignment(self.node, self.publishers, get_message)
            bridge._spin_actor_callbacks(self.executor)
            if bridge._stop.is_set():
                break
            bridge._actor_flush_commands()
            bridge._drain_actor_targets()
            bridge._tick_handover_holds()
            bridge._tick_replay_alignment(self.node, self.publishers, get_message)
            if not bridge._actor_targets:
                bridge._actor_checkpoint(allow_snapshot=True)

    def _diagnostics_publish_loop(self, diag_pub: Any) -> None:
        from .ros_diagnostics_publisher import publish_diagnostic_array

        bridge = self.bridge
        while not self._diagnostics_stop.is_set() and not bridge._stop.is_set():
            try:
                provider = getattr(bridge, "_diagnostics_status_provider", None)
                payload = provider() if callable(provider) else bridge.status()
                if self._diagnostics_stop.is_set() or bridge._stop.is_set():
                    break
                publish_diagnostic_array(self.telemetry_node, diag_pub, payload)
            except Exception:
                pass
            if self._diagnostics_stop.wait(2.0):
                break

    def _spin_normal_loop(self, get_message: Any, set_message_fields: Any) -> None:
        from .qos_event_observer import QosEventObserver

        bridge = self.bridge
        diag_pub = None
        if bridge.config.get("publish_ros_diagnostics", True):
            try:
                from diagnostic_msgs.msg import DiagnosticArray as _DiagnosticArray

                diag_pub = self.telemetry_node.create_publisher(
                    _DiagnosticArray, "/diagnostics", 10
                )
            except Exception:
                diag_pub = None

        unique_nodes = []
        seen_node_ids = set()
        for candidate in (
            self.node,
            self.telemetry_node,
            self.vr_node,
            self.control_node,
            self.command_node,
            self.hand_node,
            self.camera_node,
        ):
            if candidate is not None and id(candidate) not in seen_node_ids:
                seen_node_ids.add(id(candidate))
                unique_nodes.append(candidate)
        if unique_nodes:
            bridge._qos_event_observer = QosEventObserver(
                unique_nodes, on_mismatch=self._make_qos_mismatch_callback()
            )
            bridge._qos_event_observer.start()

        self.telemetry_executor_thread = threading.Thread(
            target=self.telemetry_executor.spin,
            name="ros-telemetry-executor",
            daemon=True,
        )
        self.telemetry_executor_thread.start()
        if self.vr_executor is not None:
            def _spin_vr_telemetry() -> None:
                _elevate_thread_nice(-4)
                self.vr_executor.spin()

            self.vr_executor_thread = threading.Thread(
                target=_spin_vr_telemetry,
                name="ros-vr-telemetry-executor",
                daemon=True,
            )
            self.vr_executor_thread.start()
        for ex, thread_attr, name in (
            (self.control_executor, "control_executor_thread", "ros-control-executor"),
            (self.command_executor, "command_executor_thread", "ros-command-executor"),
            (self.hand_executor, "hand_executor_thread", "ros-hand-command-executor"),
            (self.camera_executor, "camera_executor_thread", "ros-camera-executor"),
        ):
            if ex is not None:
                t = threading.Thread(target=ex.spin, name=name, daemon=True)
                setattr(self, thread_attr, t)
                t.start()
        self.executor_thread = threading.Thread(
            target=self.executor.spin, name="ros-bridge-executor", daemon=True
        )
        self.executor_thread.start()
        self._diagnostics_stop.clear()
        if diag_pub is not None:
            self.diagnostics_thread = threading.Thread(
                target=self._diagnostics_publish_loop,
                args=(diag_pub,),
                name="ros-diagnostics-publisher",
                daemon=True,
            )
            self.diagnostics_thread.start()

        discovery_node = self.telemetry_node if self.telemetry_node is not None else self.node

        def _discovery_loop() -> None:
            last_discovered: list[dict[str, Any]] | None = None
            while not self._diagnostics_stop.is_set() and not bridge._stop.is_set():
                try:
                    discovered = [
                        {"topic": name, "types": types}
                        for name, types in discovery_node.get_topic_names_and_types()
                    ]
                    if discovered != last_discovered:
                        bridge._set_status(discovered_topics=discovered)
                        last_discovered = discovered
                except Exception:
                    pass
                self._diagnostics_stop.wait(2.0)

        self.discovery_thread = threading.Thread(
            target=_discovery_loop,
            name="ros-discovery-monitor",
            daemon=True,
        )
        self.discovery_thread.start()

        last_dataset_check = 0.0
        try:
            while not bridge._stop.is_set():
                bridge._drain_commands(
                    self.node, self.publishers, get_message, set_message_fields, wait=0.01
                )
                bridge._tick_replay_alignment(self.node, self.publishers, get_message)
                now = time.monotonic()
                if now - last_dataset_check >= 2.0:
                    if self.dataset_process is not None:
                        self.dataset_process.check()
                    last_dataset_check = now
        finally:
            self._diagnostics_stop.set()

    def _teardown(self) -> None:
        bridge = self.bridge
        relay = getattr(bridge, "_ownership_relay", None)
        if relay is not None:
            relay.unbind()
        direct_lock = getattr(bridge, "_direct_publish_lock", None)
        direct_pubs = getattr(bridge, "_direct_string_publishers", None)
        if direct_lock is not None and direct_pubs is not None:
            with direct_lock:
                direct_pubs.clear()
        elif direct_pubs is not None:
            direct_pubs.clear()
        self._diagnostics_stop.set()
        if getattr(self, "discovery_thread", None) is not None:
            self.discovery_thread.join(timeout=3.0)
            self.discovery_thread = None
        if getattr(self, "diagnostics_thread", None) is not None:
            self.diagnostics_thread.join(timeout=5.0)
            self.diagnostics_thread = None
        obs_still_alive = False
        actor_mode = bool(getattr(bridge, "_control_actor_mode", False))
        qos_observer = getattr(bridge, "_qos_event_observer", None)
        if actor_mode:
            with bridge._lock:
                bridge._command_output_enabled = False
                bridge._revoke_locked()
                if self.node is not None:
                    try:
                        bridge._publish_hardware_enable_locked(
                            self.node, self.publishers, False
                        )
                    except Exception:
                        pass
            bridge._actor_wake = None
            bridge._actor_flush_commands = None
            if self.executor is not None:
                try:
                    self.executor.shutdown(timeout_sec=5.0)
                except Exception:
                    pass
            if qos_observer is not None:
                try:
                    qos_observer.close()
                except Exception:
                    status_fn = getattr(qos_observer, "status", None)
                    if callable(status_fn):
                        try:
                            obs_still_alive = bool((status_fn() or {}).get("thread_alive"))
                        except Exception:
                            obs_still_alive = False
            if self.executor is not None:
                seen_nodes = set()
                for actor_node in (
                    self.telemetry_node,
                    self.control_node,
                    self.command_node,
                    self.hand_node,
                    self.camera_node,
                    self.node,
                ):
                    if actor_node is not None and id(actor_node) not in seen_nodes:
                        try:
                            self.executor.remove_node(actor_node)
                        except Exception:
                            pass
                        seen_nodes.add(id(actor_node))
            if self.wake_guard is not None and hasattr(
                self.node, "destroy_guard_condition"
            ):
                try:
                    self.node.destroy_guard_condition(self.wake_guard)
                except Exception:
                    pass
            self.telemetry_node = None if self.telemetry_node is self.node else self.telemetry_node
            self.control_node = None if self.control_node is self.node else self.control_node
            self.command_node = None if self.command_node is self.node else self.command_node
            self.hand_node = None if self.hand_node is self.node else self.hand_node
            self.executor = self.telemetry_executor = self.control_executor = None
            self.command_executor = self.hand_executor = self.camera_executor = None

        bridge._permit_sender = None
        # Shut down and join all spinning executor threads BEFORE restoring QoS waitables
        # onto node callback_groups/waitables, and before removing or destroying nodes.
        for ex_attr, th_attr in (
            ("telemetry_executor", "telemetry_executor_thread"),
            ("vr_executor", "vr_executor_thread"),
            ("control_executor", "control_executor_thread"),
            ("command_executor", "command_executor_thread"),
            ("hand_executor", "hand_executor_thread"),
            ("camera_executor", "camera_executor_thread"),
            ("executor", "executor_thread"),
        ):
            ex = getattr(self, ex_attr, None)
            thread = getattr(self, th_attr, None)
            if ex is not None:
                try:
                    ex.shutdown(timeout_sec=5.0)
                except Exception:
                    pass
            if thread is not None:
                thread.join(timeout=5.0)
        if not actor_mode and qos_observer is not None:
            try:
                qos_observer.close()
            except Exception:
                status_fn = getattr(qos_observer, "status", None)
                if callable(status_fn):
                    try:
                        obs_still_alive = bool((status_fn() or {}).get("thread_alive"))
                    except Exception:
                        obs_still_alive = False
        if getattr(self, "dataset_process", None) is not None:
            try:
                self.dataset_process.close()
            except Exception:
                pass
            if callable(getattr(bridge, "_set_status", None)):
                bridge._set_status(dataset_process=dict(state="stopped"))
        if getattr(self, "robot_api_boundary", None) is not None:
            try:
                self.robot_api_boundary.close()
            except Exception:
                pass
        control_clock = getattr(bridge, "_control_clock", None)
        if control_clock is not None:
            try:
                control_clock.close()
            except Exception:
                pass
        from ..recording.ros_recording_executor import _salvage_node_waitables

        destroyed_nodes: set[int] = set()
        for ex_attr, n_attr in (
            ("telemetry_executor", "telemetry_node"),
            ("vr_executor", "vr_node"),
            ("camera_executor", "camera_node"),
            ("command_executor", "command_node"),
            ("hand_executor", "hand_node"),
            ("control_executor", "control_node"),
            ("executor", "node"),
        ):
            ex = getattr(self, ex_attr, None)
            n = getattr(self, n_attr, None)
            if ex is not None and n is not None:
                try:
                    ex.remove_node(n)
                except Exception:
                    pass
            if n is not None and id(n) not in destroyed_nodes and not obs_still_alive:
                destroyed_nodes.add(id(n))
                try:
                    _salvage_node_waitables(n, qos_observer)
                except Exception:
                    pass
                try:
                    n.destroy_node()
                except Exception:
                    # Fallback: destroy remaining publishers/subscriptions individually so
                    # one orphaned endpoint cannot leak the rest of the node's handles.
                    for pub in list(getattr(n, "publishers", ()) or ()):
                        try:
                            n.destroy_publisher(pub)
                        except Exception:
                            pass
                    for sub in list(getattr(n, "subscriptions", ()) or ()):
                        try:
                            n.destroy_subscription(sub)
                        except Exception:
                            pass
        if getattr(self, "context", None) is not None:
            try:
                self.context.try_shutdown()
            except Exception:
                pass
        status_fn = getattr(bridge, "status", None)
        set_status_fn = getattr(bridge, "_set_status", None)
        if callable(status_fn) and callable(set_status_fn):
            if (status_fn() or {}).get("state") != "error":
                set_status_fn(state="stopped")

    def run(self) -> None:
        bridge = self.bridge
        try:
            from rosidl_runtime_py.convert import message_to_ordereddict
            from rosidl_runtime_py.set_message import set_message_fields
            from rosidl_runtime_py.utilities import get_message

            domain_id = int(
                bridge.config.get("domain_id", int(os.environ.get("ROS_DOMAIN_ID", 14)))
            )
            os.environ["ROS_DOMAIN_ID"] = str(domain_id)
            self._init_nodes_and_executors(domain_id)

            if bridge.config.get("robot_api_profile"):
                from ..robot.robot_api_boundary import RobotApiBoundary

                self.robot_api_boundary = RobotApiBoundary(
                    self.node, bridge._public_api, subscribe_commands=False, ros_config=bridge.config
                )
                bridge._boundary = self.robot_api_boundary

            dataset_config = bridge.config.get("dataset_topics", {})
            if dataset_config.get("enabled", False) and not bridge._control_actor_mode:
                from ..recording.dataset_worker import DatasetTopicProcess

                self.dataset_process = DatasetTopicProcess(
                    dataset_config,
                    domain_id,
                    bridge.config.get("node_name", "hc_teleop_middleware") + "_dataset",
                )
                self.dataset_process.start()
                bridge._set_status(
                    dataset_process=dict(
                        pid=self.dataset_process.process.pid, state="ready"
                    )
                )

            if bridge._mux_enabled:
                self._setup_command_mux()
            self._setup_telemetry_subscriptions(get_message, message_to_ordereddict)

            with bridge._lock:
                bridge._trackers = self.trackers
            bridge._set_status(
                state="running", subscriptions=self.subscription_names, error=None
            )
            if bridge._control_actor_mode:
                self._spin_actor_loop(get_message, set_message_fields)
            else:
                self._spin_normal_loop(get_message, set_message_fields)
        except Exception as exc:
            bridge._set_status(
                state="error",
                error=f"{type(exc).__name__}: {exc}",
                traceback=traceback.format_exc(limit=8),
            )
        finally:
            self._teardown()

