"""控制权状态机（ControlOwnership）与 ROS 2 话题/定时器的接线模块。"""
from __future__ import annotations

from collections import Counter, deque
import json
import threading
import time
from typing import Any

from ..protocol import envelope
from .command_dispatcher import _copy_actor_message
from .ownership_relay import OWNERSHIP_TOPIC


class OwnershipRosWiring:
    """将 ControlOwnership 状态机绑定到 ROS 2 发布器、订阅器与定时器。"""

    def __init__(
        self,
        bridge: Any,
        node: Any,
        publishers: dict[tuple[str, str], Any],
        permit_pub: Any,
        output_pub: Any,
        subscriptions: list[Any],
        *,
        command_node: Any = None,
        status_node: Any = None,
    ) -> None:
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from .control_ownership import ControlToken

        self._ControlToken = ControlToken
        self._String = String
        self.bridge = bridge
        self.node = node
        self.publishers = publishers
        self.permit_pub = permit_pub
        self.output_pub = output_pub

        mux_config = bridge.config.get("command_mux", {})
        source_topic = str(mux_config.get("control_source_topic", "/control/source"))
        source_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.control_source_publisher = node.create_publisher(String, source_topic, source_qos)
        publishers[(source_topic, "std_msgs/msg/String")] = self.control_source_publisher
        self.control_source_publisher.publish(String(data=bridge._command_source))

        observer_hook = (
            getattr(bridge, "_observer_ros_publish", None)
            if bridge._control_actor_mode
            else None
        )
        self.observer_hook = observer_hook if callable(observer_hook) else None
        self.state_pub = self.events_pub = self.action_pub = None
        if self.observer_hook is None:
            status_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.state_pub = node.create_publisher(String, OWNERSHIP_TOPIC, status_qos)
            self.events_pub = node.create_publisher(String, "/events/control/intervention", 100)
            self.action_pub = node.create_publisher(
                String, "/internal/control/action_evidence", 100
            )

        self.previous_sink = bridge._action_sink
        self.actor_evidence: deque[dict[str, Any]] = deque(maxlen=128)
        bridge._action_sink = self.evidence_sink
        bridge._permit_sender = self.send_permit

        self._allowed_cache_key = (bridge._public_api, bridge._boundary)
        self._allowed_public_names = self._build_allowed_public_names()
        self._event_cursor = 0
        self._state_last = 0.0
        self._state_sequence = -1
        self._diagnostic_last = time.monotonic()

        with bridge._lock:
            self._diagnostic_previous = self._rejection_counts()
            self._clip_previous = (
                bridge._boundary.diagnostics.get("arm_velocity_clipped", 0)
                if bridge._legacy_enabled and bridge._boundary
                else 0
            )

        status_executor_node = status_node if status_node is not None else node
        status_executor_node.create_timer(
            0.1 if bridge._control_actor_mode else 0.05,
            bridge._timed_callback("ownership_status", self.publish_status),
            callback_group=(
                bridge._telemetry_callback_group
                if status_node is not None
                else bridge._ownership_callback_group
            ),
        )

        subscriptions.extend(
            [
                node.create_subscription(
                    String,
                    "/status/control/ack",
                    bridge._timed_callback("ownership_ack", self.on_ack),
                    100,
                    callback_group=bridge._ownership_callback_group,
                ),
                node.create_subscription(
                    String,
                    "/events/teleop/clutch",
                    bridge._timed_callback("ownership_input", self.on_semantic_input),
                    100,
                    callback_group=bridge._ownership_callback_group,
                ),
                (command_node or node).create_subscription(
                    JointState,
                    "/internal/control/joint_targets",
                    bridge._timed_callback("owned_target", self.on_owned_target),
                    10,
                    callback_group=bridge._command_callback_group,
                ),
            ]
        )
        node.create_timer(
            0.02,
            bridge._timed_callback("ownership_tick", self.tick),
            callback_group=bridge._ownership_callback_group,
        )

    def publish_observer(self, topic: str, payload: dict[str, Any], publisher: Any) -> bool:
        if self.observer_hook is not None:
            if self.observer_hook(topic, payload) is False:
                self.bridge._actor_counts["observer_ros_dropped"] += 1
                return False
        else:
            publisher.publish(self._String(data=json.dumps(payload, allow_nan=False)))
        return True

    def evidence_sink(self, evidence: dict[str, Any]) -> None:
        self.previous_sink(evidence)
        if self.bridge._control_actor_mode:
            if len(self.actor_evidence) == self.actor_evidence.maxlen:
                self.bridge._actor_counts["dds_evidence_dropped"] += 1
            self.actor_evidence.append(evidence)
        else:
            self.publish_observer("/internal/control/action_evidence", evidence, self.action_pub)

    def send_permit(self, token: Any, phase: str, cutoff_ns: int, active: bool) -> None:
        from std_msgs.msg import Header

        bridge = self.bridge
        if (
            bridge._control_actor_mode
            and bridge._actor_thread_ident != threading.get_ident()
        ):
            bridge._enqueue("_actor_permit", (token, phase, cutoff_ns, active))
            return
        if active and phase == "grant" and (
            getattr(bridge, "_estop_latched", False) or bridge._actor_output_blocked()
        ):
            return
        peers = bridge.ownership.peers
        key = "#".join(
            (
                token.key(),
                phase if active else "off",
                peers.get("solver" if bridge._legacy_enabled else "motion", ""),
                peers.get("teleop", ""),
            )
        )
        self.permit_pub.publish(
            Header(stamp=self.node.get_clock().now().to_msg(), frame_id=key)
        )
        recovery = getattr(bridge, "_recovery", None)
        recovering = bool(
            recovery
            and bridge.ownership.token == recovery[0]
            and not bridge._actor_output_blocked()
        )
        if (
            phase == "revoke"
            and bridge.ownership.state in {"OFF", "FAULT", "ESTOP"}
            and not recovering
        ):
            bridge._publish_hardware_enable_locked(self.node, self.publishers, False)

    def tick(self, *, periodic: bool = True) -> None:
        bridge = self.bridge
        recovery_settled = False
        # Only the 20 ms timer needs this additional check. Do not perform an
        # extra ROS clock lookup under the actuator lock on every input / ACK.
        watch_feedback = periodic and getattr(bridge, "_feedback_guard", False)
        boundary = bridge._boundary
        wall_ns = (boundary.clock_now_ns()
                   if watch_feedback and bridge._legacy_enabled and boundary else None)
        with bridge._lock:
            ownership = bridge.ownership
            ownership.watchdog()
            recovery = getattr(bridge, "_recovery", None)
            if recovery:
                if (
                    ownership.token != recovery[0]
                    or time.monotonic() - recovery[1] > 2.0
                    or bridge._actor_output_blocked()
                ):
                    was_from_estop = bool(getattr(bridge, "_recovery_from_estop", False))
                    bridge._recovery = None
                    bridge._recovery_from_estop = False
                    bridge._hardware_enable_sent_epoch = None
                    bridge._publish_hardware_enable_locked(self.node, self.publishers, False)
                    if was_from_estop or getattr(bridge, "_estop_latched", False):
                        bridge._estop_latched = True
                        from std_msgs.msg import Bool

                        stop_topic = str(
                            getattr(bridge, "_recovery_stop_topic", "")
                            or getattr(bridge, "_stop_topic", "")
                            or "/control/emergency_stop"
                        )
                        bridge._publisher(
                            self.node,
                            self.publishers,
                            stop_topic,
                            "std_msgs/msg/Bool",
                            Bool,
                        ).publish(Bool(data=True))
                    recovery_settled = True
                elif bridge._hardware_ready_last > recovery[1] and bridge.control_ready():
                    bridge._recovery = None
                    bridge._recovery_from_estop = False
                    bridge._estop_latched = False
                    ownership.recover(control_ready=True)
                    recovery_settled = True
            watch_owned = ownership.state in {"AUTO", "MANUAL"}
            fresh = True
            if bridge._boundary and (watch_owned or watch_feedback):
                if not watch_owned and wall_ns is not None and bridge._boundary is boundary:
                    fresh = boundary.fresh(boundary.feedback_order, wall_ns=wall_ns)
                else:
                    fresh = bridge._boundary.feedback_fresh()
            if watch_feedback or (watch_owned and not fresh and getattr(bridge, "_feedback_guard", False)):
                bridge._observe_feedback_locked(fresh)
            if watch_owned and not fresh:
                if bridge._legacy_enabled:
                    bridge._status["last_feedback_failure"] = dict(
                        stamp_ns=self.node.get_clock().now().nanoseconds,
                        **bridge._boundary.status(),
                    )
                ownership.fault("necessary robot feedback lost")
            ownership.advance(
                control_ready=bridge._handover_control_ready_locked(),
                manual_ready=ownership.input_valid and ownership.gripped,
            )
            if (
                ownership.state in {"AUTO", "MANUAL"}
                and not bridge._command_output_enabled
                and not getattr(bridge, "_estop_latched", False)
                and not bridge._actor_output_blocked()
            ):
                if bridge._command_source != ownership.token.source:
                    bridge._command_source = ownership.token.source
                    self.control_source_publisher.publish(
                        self._String(data=bridge._command_source)
                    )
                bridge._source_cutoff = ownership.cutoff_ns * 1e-9
                bridge._command_output_enabled = True
                bridge._publish_hardware_enable_locked(self.node, self.publishers, True)
        if recovery_settled:
            dirty_cb = getattr(bridge, "_on_state_snapshot_dirty", None)
            if callable(dirty_cb):
                dirty_cb()
        bridge._tick_handover_holds()

    def on_ack(self, msg: Any) -> None:
        bridge = self.bridge
        try:
            value = json.loads(msg.data)
            participant, instance = value["participant"], value["instance"]
            if (
                participant not in bridge.ownership.required_peers
                or not isinstance(instance, str)
                or not instance
            ):
                return
            age = self.node.get_clock().now().nanoseconds - int(value["stamp_ns"])
            max_ack_age_ns = max(
                300_000_000,
                int(getattr(bridge.ownership, "peer_heartbeat_timeout_ns", 300_000_000)),
            )
            if not -50_000_000 <= age <= max_ack_age_ns:
                return
            bridge.ownership.peer(participant, instance)
            if value.get("token"):
                bridge.ownership.acknowledge(
                    self._ControlToken.from_key(value["token"]),
                    value["phase"],
                    participant,
                    instance,
                    value.get("success") is True,
                    value.get("reason", ""),
                )
            self.tick(periodic=False)
        except (ValueError, KeyError, TypeError):
            return

    def on_semantic_input(self, msg: Any) -> None:
        bridge = self.bridge
        entered_ns = self.node.get_clock().now().nanoseconds
        try:
            value = json.loads(msg.data)
            bridge.receive_intervention_input(value, callback_entry_ns=entered_ns)
            self.tick(periodic=False)
        except (ValueError, KeyError, TypeError) as error:
            with bridge._lock:
                bridge._status["last_input_callback_error"] = dict(
                    stamp_ns=self.node.get_clock().now().nanoseconds,
                    error=f"{type(error).__name__}: {error}",
                )

    def _build_allowed_public_names(self) -> frozenset[str] | None:
        bridge = self.bridge
        if not bridge._public_api:
            return None
        allowed = {
            bridge._public_api.joints[n]["public_name"]
            for group, names in bridge._public_api.groups.items()
            if group.endswith(("_arm", "_gripper"))
            for n in names
        }
        if bridge._boundary:
            allowed.update(
                bridge._public_api.joints[n]["public_name"]
                for n in bridge._boundary.gripper_publishers
            )
        return frozenset(allowed)

    def on_owned_target(self, msg: Any) -> None:
        bridge = self.bridge
        try:
            key, frame = msg.header.frame_id.split("#", 1)
            token = self._ControlToken.from_key(key)
        except (ValueError, AttributeError):
            return
        if bridge._legacy_enabled:
            bridge._boundary.receive_owned(msg, token, frame_id=frame)
            return
        target = _copy_actor_message(msg)
        target.header.frame_id = frame
        if bridge._public_api:
            cache_key = (bridge._public_api, bridge._boundary)
            if cache_key != self._allowed_cache_key:
                self._allowed_cache_key = cache_key
                self._allowed_public_names = self._build_allowed_public_names()
            if self._allowed_public_names is not None and not all(
                name in self._allowed_public_names for name in target.name
            ):
                return
        bridge.forward_live_command(token.source, target, self.output_pub.publish, token)

    def _rejection_counts(self) -> Counter:
        bridge = self.bridge
        counts = Counter(
            {
                reason: count
                for reason, count in bridge._mux_rejection_reasons.items()
                if reason.partition(":")[2]
                in {
                    "invalid_target",
                    "stale_or_reordered",
                    "boundary_rejected",
                    "commit_rejected",
                }
            }
        )
        if bridge._legacy_enabled and bridge._boundary:
            counts.update(
                {
                    reason: count
                    for reason, count in bridge._boundary.diagnostics.items()
                    if reason.startswith("rejected:")
                }
            )
        return counts

    def _publish_state(self, state: dict[str, Any], now: float, sequence: int) -> None:
        if self.publish_observer(OWNERSHIP_TOPIC, state, self.state_pub):
            self._state_last = now
            self._state_sequence = sequence

    def publish_status(self) -> None:
        bridge = self.bridge
        wall_ns = bridge.ownership.ros_clock()
        with bridge._lock:
            ownership = bridge.ownership
            events = [
                event for event in ownership.events if event["sequence"] > self._event_cursor
            ]
            now = time.monotonic()
            state = (
                ownership.snapshot(wall_ns=wall_ns)
                if now - self._state_last >= 0.1 or self._state_sequence != ownership.event_seq
                else None
            )
            sequence = ownership.event_seq
            if state is not None:
                interv = bridge.config.get("intervention") or {}
                state["motion_limits"] = dict(
                    first_point_jump_rad=float(interv.get("first_point_jump_rad", 0.50)),
                    max_target_error_rad=float(interv.get("max_target_error_rad", 0.30)),
                    max_arm_velocity_rad_s=float(interv.get("max_arm_velocity_rad_s", 2.0)),
                    max_arm_acceleration_rad_s2=float(interv.get("max_arm_acceleration_rad_s2", 3.0)),
                )
                state["recording_output"] = dict(
                    allowed=bool(
                        bridge._command_output_enabled
                        and not bridge._actor_output_blocked()
                        and bridge._hardware_ready
                        and not bridge._replay_active
                        and bridge._command_source == "vr"
                        and ownership.state not in {"FAULT", "ESTOP"}
                    ),
                    output_epoch=bridge._output_epoch,
                    source=bridge._command_source,
                    stamp_ns=wall_ns,
                )
            diagnostic = None
            clip_diagnostic = None
            if now - self._diagnostic_last >= 1.0:
                counts = self._rejection_counts()
                delta = counts - self._diagnostic_previous
                if delta:
                    diagnostic = dict(
                        state=ownership.state,
                        epoch=ownership.epoch,
                        counts=dict(delta),
                    )
                    if any(key.startswith("rejected:") for key in delta):
                        diagnostic.update(
                            recent_rejection=bridge._boundary.recent_rejection,
                            rejection_stamp_ns=bridge._boundary.last_rejection_ns,
                        )
                self._diagnostic_previous, self._diagnostic_last = counts, now
                if bridge._legacy_enabled and bridge._boundary:
                    arm_clips = int(
                        bridge._boundary.diagnostics.get("arm_velocity_clipped", 0)
                    )
                    if arm_clips > self._clip_previous:
                        clip_diagnostic = dict(
                            state=ownership.state,
                            epoch=ownership.epoch,
                            count=arm_clips - self._clip_previous,
                            total=arm_clips,
                            last_clip=dict(bridge._boundary.last_clip),
                        )
                        self._clip_previous = arm_clips
                    bridge._boundary.arm_publish_gap_max_ms = 0.0

        # Only the isolated observer has a non-blocking ownership channel.
        if state is not None and self.observer_hook is not None:
            self._publish_state(state, now, sequence)

        while self.actor_evidence:
            evidence = self.actor_evidence.popleft()
            self.publish_observer("/internal/control/action_evidence", evidence, self.action_pub)

        errors = []
        for event in events:
            bridge.on_event(envelope("control_event", "ros_bridge", event), [])
            self.publish_observer("/events/control/intervention", event, self.events_pub)
            if event["kind"] in {
                "recording_failed",
                "heartbeat_timeout",
                "manual_input_timeout",
            } or (event["kind"] == "revoked" and event["state"] in {"FAULT", "ESTOP"}):
                errors.append(event)
            self._event_cursor = event["sequence"]

        if errors and not bridge._control_actor_mode:
            self.node.get_logger().error(
                "[control-event] " + json.dumps(errors, allow_nan=False)
            )
        if diagnostic is not None:
            bridge.on_event(envelope("control_diagnostic", "ros_bridge", diagnostic), [])
            if not bridge._control_actor_mode:
                self.node.get_logger().error(
                    "[control-diag] " + json.dumps(diagnostic, allow_nan=False)
                )
        if clip_diagnostic is not None:
            bridge.on_event(envelope("control_clip", "ros_bridge", clip_diagnostic), [])
        # Direct DDS writes may block or fail. Deliver events first as before.
        if state is not None and self.observer_hook is None:
            self._publish_state(state, now, sequence)


def setup_ownership_ros(
    bridge: Any,
    node: Any,
    publishers: dict[tuple[str, str], Any],
    permit_pub: Any,
    output_pub: Any,
    subscriptions: list[Any],
    *,
    command_node: Any = None,
    status_node: Any = None,
) -> OwnershipRosWiring:
    """在私有 HC 控制链路上挂载控制权许可、确认、语义输入、受控目标和状态观测。"""
    return OwnershipRosWiring(
        bridge,
        node,
        publishers,
        permit_pub,
        output_pub,
        subscriptions,
        command_node=command_node,
        status_node=status_node,
    )
