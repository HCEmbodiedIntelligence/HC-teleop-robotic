"""ROS publishers and subscriptions for one jog session."""
from __future__ import annotations

from tools.jog.safety import PanelInterlock, sample_positions
from typing import Any
import json
import threading
import time
import uuid
from .session import JogSession


from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String


class WaistJogRosBridge(Node):
    def __init__(self, session: JogSession) -> None:
        super().__init__(f"waist_jog_panel_{uuid.uuid4().hex[:6]}")
        self.session = session
        self.lock = threading.RLock()
        self.guard = PanelInterlock(
            self.session.engine, self.session.hand_engine, self.session.chassis_engine,
            session.instance_id,
        )
        self.published_frames = 0
        self.published_hand_frames = 0
        self.published_base_frames = 0
        self.feedback_count = 0
        self.hand_feedback_count = 0
        self.feedback_transport = ""
        self.safety_stop_active: bool | None = None
        self.safety_stop_reason: str = ""

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cmd_pub = self.create_publisher(JointState, "/hc_teleop/joint_cmd", 10)
        self.left_hand_pub = self.create_publisher(
            JointState, "/hc_teleop/joint_cmd_finger_left", 10
        )
        self.right_hand_pub = self.create_publisher(
            JointState, "/hc_teleop/joint_cmd_finger_right", 10
        )
        self.base_pub = self.create_publisher(Float64MultiArray, "/action/base/command", 10)
        self.drag_pub = self.create_publisher(String, "/control/arms/drag", 10)
        self.clear_arms_pub = self.create_publisher(String, "/control/arms/clear_errors", 10)
        self.estop_pub = self.create_publisher(Bool, "/control/emergency_stop", 10)

        self.create_subscription(
            JointState,
            "/observation/joint_states",
            self._on_joint_states,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            JointState,
            "/observation/hands/joint_states",
            self._on_hand_joint_states,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            String,
            "/status/base",
            self._on_base_status,
            10,
        )
        self.create_subscription(
            String,
            "/status/arms/drag",
            self._on_drag_status,
            10,
        )
        hw_ready_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            String,
            "/status/control/ownership",
            self._on_ownership,
            latched_qos,
        )
        self.create_subscription(
            Bool,
            "/status/hardware/ready",
            self._on_hw_ready,
            hw_ready_qos,
        )
        self.create_subscription(
            JointState,
            "/action/left_hand/joint_states",
            lambda msg: self._on_hand_action("left", msg),
            10,
        )
        self.create_subscription(
            JointState,
            "/action/right_hand/joint_states",
            lambda msg: self._on_hand_action("right", msg),
            10,
        )

    def ingest_feedback_sample(
        self,
        positions: dict[str, float],
        stamp_ns: int,
        transport: str,
    ) -> None:
        if not positions or stamp_ns <= 0:
            return
        now_mono = time.monotonic()
        now_mono_ns = time.monotonic_ns()
        with self.lock:
            if self.session.engine.update_feedback(positions, now_mono, stamp_ns):
                self.feedback_count += 1
                self.feedback_transport = transport
                if stamp_ns > 0:
                    self.session.clock_anchor.observe_robot_stamp(stamp_ns, now_mono_ns)

    def ingest_hand_feedback_sample(
        self,
        positions: dict[str, float],
        stamp_ns: int,
    ) -> None:
        if not positions or stamp_ns <= 0:
            return
        now_mono = time.monotonic()
        now_mono_ns = time.monotonic_ns()
        with self.lock:
            if self.session.hand_engine.update_feedback(positions, now_mono, stamp_ns):
                self.hand_feedback_count += 1
                if stamp_ns > 0:
                    self.session.clock_anchor.observe_robot_stamp(stamp_ns, now_mono_ns)

    def _on_joint_states(self, msg: JointState) -> None:
        positions = sample_positions(msg.name, msg.position)
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        self.ingest_feedback_sample(positions, stamp_ns, "DDS")

    def _on_hand_joint_states(self, msg: JointState) -> None:
        positions = sample_positions(msg.name, msg.position)
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        self.ingest_hand_feedback_sample(positions, stamp_ns)

    def _on_hand_action(self, side: str, msg: JointState) -> None:
        positions = sample_positions(msg.name, msg.position)
        if not positions:
            return
        with self.lock:
            self.session.hand_engine.observe_external_command(side, positions)

    def _on_ownership(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.apply_ownership_dict(data)

    def _on_base_status(self, msg: String) -> None:
        now_mono = time.monotonic()
        with self.lock:
            self.session.chassis_engine.update_status_json(msg.data, now_mono)

    def _on_drag_status(self, msg: String) -> None:
        self.ingest_drag_status_raw(msg.data)

    def publish_drag_command(self, cmd_json: str) -> None:
        msg = String()
        msg.data = cmd_json
        self.drag_pub.publish(msg)

    def publish_clear_arm_errors(self, cmd_json: str) -> None:
        msg = String()
        msg.data = cmd_json
        self.clear_arms_pub.publish(msg)

    def ingest_base_status_raw(self, raw_json: str) -> None:
        now_mono = time.monotonic()
        with self.lock:
            self.session.chassis_engine.update_status_json(raw_json, now_mono)

    def ingest_drag_status_raw(self, raw_json: str) -> None:
        with self.lock:
            self.session.drag_tracker.update_status_json(raw_json, time.monotonic())

    def apply_ownership_dict(self, data: dict[str, Any]) -> None:
        with self.lock:
            if self.guard.ownership(data, time.monotonic()):
                self.session.clock_anchor.observe_robot_stamp(data["published_stamp_ns"])

    def ingest_hardware_ready(self, ready: bool) -> None:
        with self.lock:
            self.guard.hardware(bool(ready), time.monotonic())

    def ingest_safety_state(self, active: bool | None, reason: str = "") -> None:
        with self.lock:
            self.safety_stop_active = active
            if reason or active is False:
                self.safety_stop_reason = str(reason or "")

    def _on_hw_ready(self, msg: Bool) -> None:
        self.ingest_hardware_ready(bool(msg.data))

    def dds_control_connected(self) -> bool:
        try:
            return int(self.cmd_pub.get_subscription_count()) > 0
        except Exception:
            return False

    def send_tick(self, dt: float) -> None:
        # The stop callback and generation changes use this same lock.
        with self.lock:
            now = time.monotonic()
            self.guard.refresh(now)
            cmd = self.session.engine.step(dt, now)
            if cmd is not None:
                self.publish_waist_targets(*cmd)
            for side, hand_cmd in self.session.hand_engine.step(dt, now).items():
                self.publish_hand_targets(side, *hand_cmd)
            base_cmd = self.session.chassis_engine.step()
            if base_cmd is not None:
                self.publish_base_command(*base_cmd)

    def publish_waist_targets(self, names: list[str], positions_rad: list[float]) -> None:
        fallback_ns = self.get_clock().now().nanoseconds
        with self.lock:
            stamp_ns = self.session.clock_anchor.next_command_stamp_ns(fallback_ns)
        msg = JointState()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.header.frame_id = "waist_jog_panel"
        msg.name = names
        msg.position = positions_rad
        self.cmd_pub.publish(msg)
        self.published_frames += 1

    def publish_hand_targets(
        self, side: str, names: list[str], positions_rad: list[float]
    ) -> None:
        fallback_ns = self.get_clock().now().nanoseconds
        with self.lock:
            stamp_ns = self.session.clock_anchor.next_command_stamp_ns(fallback_ns)
        msg = JointState()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.header.frame_id = "waist_jog_panel"
        msg.name = names
        msg.position = positions_rad
        pub = self.left_hand_pub if side == "left" else self.right_hand_pub
        pub.publish(msg)
        self.published_hand_frames += 1

    def publish_base_command(self, yaw_rad_s: float, forward_m_s: float, lateral_m_s: float) -> None:
        msg = Float64MultiArray()
        msg.data = [float(yaw_rad_s), float(forward_m_s), float(lateral_m_s)]
        self.base_pub.publish(msg)
        self.published_base_frames += 1

    def publish_estop(self) -> None:
        msg = Bool()
        msg.data = True
        self.estop_pub.publish(msg)
