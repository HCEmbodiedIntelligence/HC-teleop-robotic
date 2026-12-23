from __future__ import annotations

from contextlib import nullcontext
import json
import math
import time
from typing import Any

from geometry_msgs.msg import PoseStamped
import numpy as np
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger

from .body_base_controller import clear_body_reference, yaw_from_quaternion
from .teleop_state import ArmRuntime, get_state_field
from .teleop_tick_pipeline import (
    build_full_schema_joint_state,
    record_action_publish_gap,
    should_enforce_full_joint_schema,
)
from .vr_input import decode_vr_frame


class TeleopRosCallbacksMixin:
    """VR/ROS subscription callbacks, source switching, feedback gates, and trigger services."""

    @staticmethod
    def _monotonic() -> float:
        return time.monotonic()

    @staticmethod
    def _read_pose(message: PoseStamped) -> tuple[np.ndarray, np.ndarray] | None:
        pose = message.pose
        pos = pose.position
        orn = pose.orientation
        px, py, pz = float(pos.x), float(pos.y), float(pos.z)
        qx, qy, qz, qw = float(orn.x), float(orn.y), float(orn.z), float(orn.w)
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if not math.isfinite(px + py + pz + norm) or norm < 1e-8:
            return None
        inv = 1.0 / norm
        return (
            np.array((px, py, pz), dtype=float),
            np.array((qx * inv, qy * inv, qz * inv, qw * inv), dtype=float),
        )

    def _input_source_stamp(self, message, timeout: float) -> float | None:
        now = self._monotonic()
        stamp = message.header.stamp
        source_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        if not source_ns:  # Typed legacy ROS inputs without a source timestamp.
            return now
        age = (self.get_clock().now().nanoseconds - source_ns) / 1e9
        if not -0.05 <= age <= timeout:
            return None
        return now - max(0.0, age)

    def _arm_pose_callback(
        self, arm: ArmRuntime, message: PoseStamped, *, sample_time=None
    ) -> None:
        pose = self._read_pose(message)
        stamp = self._input_source_stamp(message, float(self.control["pose_timeout"]))
        source_ns = (
            message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        )
        if pose is None:
            arm.pose = None
            arm.pose_stamp = float("-inf")
            arm.predictor.reset()
            return
        if stamp is None:
            return
        if source_ns and source_ns <= arm.pose_source_ns:
            return
        arm.pose_source_ns = source_ns
        arm.pose = pose
        arm.pose_stamp = stamp
        if bool(self.control.get("pose_prediction_enabled", False)):
            arm.predictor.observe(pose, stamp, sample_time)

    def _base_pose_callback(self, message: PoseStamped) -> None:
        pose = self._read_pose(message)
        if pose is None or not message.header.frame_id:
            self.base_pose_stamp = float("-inf")
            return
        if self.base_pose_frame and self.base_pose_frame != message.header.frame_id:
            self.head_base_follower.reset()
        self.base_pose_frame = message.header.frame_id
        position, q = pose
        yaw = yaw_from_quaternion(q)
        self.base_pose_feedback = (float(position[0]), float(position[1]), yaw)
        self.base_pose_stamp = self._monotonic()

    def _head_pose_callback(self, message: PoseStamped) -> None:
        pose = self._read_pose(message)
        if pose is not None:
            self.body.head_pose = pose
            self.body.head_stamp = self._monotonic()
            if self.neck_reference_head is None:
                self.neck_reference_head = pose
            if self.body.reference_head is None and not self.body.active:
                self.body.reference_head = pose

    def _joy_callback(self, arm: ArmRuntime, message: Joy, *, trigger_present=True) -> None:
        if all(math.isfinite(float(value)) for value in message.axes):
            stamp = self._input_source_stamp(
                message, float(self.control["input_timeout"])
            )
            if stamp is None:
                return
            old_ns = (
                arm.joy.header.stamp.sec * 1_000_000_000 + arm.joy.header.stamp.nanosec
                if arm.joy
                else 0
            )
            new_ns = (
                message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            )
            if new_ns and new_ns <= old_ns:
                return
            with (getattr(self, "_hand_publish_lock", None) or nullcontext()):
                arm.trigger_present = trigger_present
                arm.joy_stamp = stamp
                arm.joy = message

    def _vr_data_callback(self, message: String) -> None:
        raw_payload = message.data
        parsed_payload: Any = raw_payload
        if isinstance(raw_payload, str):
            try:
                parsed_payload = json.loads(raw_payload)
            except ValueError:
                parsed_payload = raw_payload
        if getattr(self, "intervention", None):
            self.intervention.observe(parsed_payload)
        if not isinstance(parsed_payload, dict):
            return
        grippers_cfg = (getattr(self, "config", None) or {}).get("grippers") or {}
        trigger_axis = int(grippers_cfg.get("trigger_axis", 0))
        frame = decode_vr_frame(
            parsed_payload,
            trigger_axis=trigger_axis,
            tag_right_grip=getattr(self, "tag_right_grip", False),
        )
        if frame is None:
            return
        if frame.input_mode == "controller":
            hand_lock = getattr(self, "_vr_hand_targets_lock", None) or nullcontext()
            vr_targets = get_state_field(self, "hand", "vr_targets", "_vr_hand_targets", None)
            smoothed = get_state_field(
                self, "hand", "smoothed_fingers", "_smoothed_hand_fingers", None
            )
            with hand_lock:
                if isinstance(vr_targets, dict):
                    vr_targets.clear()
                if isinstance(smoothed, dict):
                    smoothed.clear()
        head = frame.poses.get("head")
        if getattr(self, "head_planar_follower", None) is not None and (
            head is None or self._read_pose(head) is None
        ):
            # Unified frames explicitly report tracking loss: do not retain a
            # previous moving target until the timestamp timeout expires.
            self.body.head_pose = None
            self.body.head_stamp = float("-inf")
            self.head_planar_follower.reset()
            self.head_base_state = "waiting_head_pose"
            self._stop_base_if_pending()
        if head is not None:
            self._head_pose_callback(head)
        arms = getattr(self, "arms", None)
        if not isinstance(arms, dict):
            return
        for side in ("left", "right"):
            arm = arms.get(side)
            if arm is None:
                continue
            pose = frame.poses.get(side)
            if pose is not None:
                self._arm_pose_callback(arm, pose, sample_time=frame.sample_time)
            else:
                arm.pose = None
                arm.pose_stamp = float("-inf")
                arm.predictor.reset()
            joy = frame.inputs.get(side)
            if joy is not None:
                self._joy_callback(arm, joy, trigger_present=side in frame.trigger_present)
        self._publish_hand_triggers(frame.inputs, frame.trigger_present)
        resume_rising = frame.resume_requested and not getattr(self, "_prev_resume_requested", False)
        self._prev_resume_requested = frame.resume_requested
        if (
            frame.resume_requested
            and not (getattr(self, "intervention", None) and self.intervention.active)
            and (not self.enabled or self.stop_reason or resume_rising)
        ):
            self._resume_teleop("VR controller A button pressed")

    def _vr_hand_callback(self, message: String) -> None:
        if not getattr(self, "_hand_retarget_sides", None):
            return
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        hands = payload.get("hands")
        if not isinstance(hands, dict):
            return
        from . import arm_teleop_node as _teleop_node

        now = self._monotonic()
        computed: dict[str, tuple[np.ndarray, float, float]] = {}
        for side in list(self._hand_retarget_sides):
            hand_data = hands.get(side)
            if not isinstance(hand_data, dict):
                continue
            cfg = self.config["grippers"][side]
            opened, closed = self._gripper_open_closed[side]
            result = _teleop_node.retarget_hand_to_joint_targets(
                side,
                hand_data,
                cfg["finger_joint_names"],
                opened,
                closed,
                joint_limits=self._hand_finger_limits.get(side),
                retarget_config=getattr(self, "_hand_retarget_config", None),
            )
            if result is not None:
                targets, closure = result
                computed[side] = (targets, closure, now)
        if computed:
            with self._vr_hand_targets_lock:
                self._vr_hand_targets.update(computed)

    def _resume_teleop(self, reason: str = "VR controller A button pressed") -> None:
        if self.control_source == "vr" and (not self.enabled or not self.homing):
            # Replay can move the robot without changing the selected VR source.
            # Resume at the next measured pose, even if both A and Grip are down.
            self._reset_control_references()
            if not self.enabled:
                self.initial_homing_done = True
            self.home_gesture_latched = True
        self.enabled = True
        self.stop_reason = ""
        self.waist_output_enabled = False
        self.waist_clutch_rearm_required = True
        if self.body.active:
            clear_body_reference(self, clear_smoothed=True)
        with (getattr(self, "_command_state_lock", None) or nullcontext()):
            for name in self.body.joint_names:
                if name in self.joint_state:
                    self.last_command[name] = float(self.joint_state[name])
                self.generic_aux_command.pop(name, None)
        now = self._monotonic()
        left_input_fresh = self._input_fresh(self.arms["left"], now)
        self._prev_left_grip = bool(
            left_input_fresh and self._clutch_pressed(self.arms["left"])
        )
        self.get_logger().info(
            f"{reason}: teleop re-enabled, waist output disabled until new left Grip edge"
        )
        if getattr(self, "cpp_full_body_active", False):
            self._sync_cpp_low_rate_state(force=True)

    def _control_source_callback(self, message: String) -> None:
        source = message.data.strip().lower()
        if source not in {"vr", "motion", "exoskeleton"} or source == self.control_source:
            return
        self.control_source = source
        if getattr(self, "intervention", None) and self.intervention.active:
            return  # The ownership permit handles DAgger resets and references.
        self._reset_control_references()
        self.get_logger().info(
            f"control source changed to {source}; old VR state discarded"
        )

    def _reset_control_references(self) -> None:
        self.idle_holds.clear()
        self._cancel_solver_clutch()
        with (getattr(self, "_command_state_lock", None) or nullcontext()):
            self._solver_overtake_pending = False
            self._action_last_published_monotonic_ns = 0
            self._release_all(send_base_zero=True)
            with (getattr(self, "_hand_publish_lock", None) or nullcontext()):
                self.arms["right"].joy = None  # A cached release cannot rearm the solver.
                for arm in self.arms.values():
                    arm.grip_target = None
                    arm.trigger_present = False
            self.body.smoothed_head_pose = None
            self.homing = False
            self.generic_aux_command.clear()
            self.body.target_base = None
            self.waist_output_enabled = False
            self.waist_clutch_rearm_required = True
            self.source_feedback_pending = True
            self.source_cutoff_ns = int(self.get_clock().now().nanoseconds)
            if self.external_ik:
                self.solver_rearm.start_homing()
                if self.control_source == "vr":
                    self.solver_rearm.homing_complete()
        if getattr(self, "cpp_full_body_active", False):
            self._sync_cpp_low_rate_state(clear_hands=True, force=True)

    def _joint_state_callback(self, message: JointState) -> None:
        if len(message.name) != len(message.position) or len(set(message.name)) != len(
            message.name
        ):
            return
        stamp_ns = (
            message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        )
        if self.backend in {"v23", "generic"}:
            now_ns = self.get_clock().now().nanoseconds
            if (
                not -50_000_000 <= now_ns - stamp_ns <= 250_000_000
                or stamp_ns <= self.joint_state_source_ns <= now_ns + 50_000_000
            ):
                return
        values = dict(zip(message.name, message.position))
        if not all(math.isfinite(float(value)) for value in values.values()):
            return
        state_lock = getattr(self, "_command_state_lock", None) or nullcontext()
        joint_state_next = {name: float(value) for name, value in values.items()}
        with state_lock:
            self.joint_state = joint_state_next
            self.joint_state_stamp = self._monotonic()
            self.joint_state_source_ns = stamp_ns
            pending_check = self.source_feedback_pending
            if pending_check:
                if (
                    not self.hardware_ready
                    or self.joint_state_source_ns <= self.source_cutoff_ns
                    or not self._complete_feedback_fresh()
                ):
                    return
                self.last_command = dict(self.joint_state)
                self.generic_aux_command.clear()
            if not self.last_command:
                self.last_command = dict(self.joint_state)
        if pending_check:
            with (getattr(self, "_model_lock", None) or nullcontext()):
                for arm in self.arms.values():
                    arm.target_local = None
                self.body.target_base = None
                self._sync_model()
                self._ensure_generic_targets()
            with state_lock:
                self.source_feedback_pending = False
            if (self.backend == "generic" and self.enabled and self.control_source == "vr"
                    and not (self.intervention and self.intervention.active)):
                # Hold the arms at measured positions while waiting for the IK reset/Grip.
                names = self.arms["right"].joint_names + self.arms["left"].joint_names
                hold_stamp = self.get_clock().now().to_msg()
                publish_lock = getattr(self, "_command_publish_lock", None) or nullcontext()
                pending_holds: dict[str, float] | None = None
                if should_enforce_full_joint_schema(self):
                    pending_holds = {}
                    with state_lock:
                        hold, _ = build_full_schema_joint_state(
                            self,
                            {name: joint_state_next[name] for name in names},
                            hold_stamp,
                            out_latched_holds=pending_holds,
                        )
                else:
                    hold = JointState(
                        name=list(names),
                        position=[joint_state_next[name] for name in names],
                    )
                    hold.header.stamp = hold_stamp
                if hold is not None:
                    with publish_lock:
                        publish_started_ns = time.monotonic_ns()
                        self.command_pub.publish(hold)
                        record_action_publish_gap(self, publish_started_ns)
                    if pending_holds is not None:
                        with state_lock:
                            self._release_latched_holds = dict(pending_holds)
        if (
            not self.initial_homing_done
            and self.hardware_ready
            and self.control_source == "vr"
        ):
            self._check_initial_homing()
        if self.backend == "v23" and not getattr(self, "cpp_full_body_active", False):
            with state_lock:
                if not self.homing and not self._can_retain_arm_hold():
                    self.idle_holds.clear_latched()
                self.idle_holds.pending = message
            self._flush_measured_arm_hold()
        if self.external_ik and self.solver_rearm.observe_feedback():
            cutoff_ns = int(self.get_clock().now().nanoseconds)
            self.solver_reset_pub.publish(Bool(data=True))
            self.solver_rearm.reset_published(cutoff_ns)
            self._last_solver_reset_retry_ns = cutoff_ns
            self.get_logger().info(
                "post-home joint feedback received; solver reset requested"
            )
        elif (
            self.external_ik
            and self.solver_rearm.state == self.solver_rearm.WAIT_ACK
            and self._complete_feedback_fresh()
        ):
            now_ns = int(self.get_clock().now().nanoseconds)
            last_retry_ns = getattr(
                self, "_last_solver_reset_retry_ns", self.solver_rearm.reset_cutoff_ns
            )
            if now_ns - last_retry_ns >= 500_000_000:
                self._last_solver_reset_retry_ns = now_ns
                if self._clutch_resume_pending:
                    self.solver_clutch_pub.publish(
                        Header(stamp=self.get_clock().now().to_msg(), frame_id="resume")
                    )
                else:
                    self.solver_reset_pub.publish(Bool(data=True))

    def _complete_feedback_fresh(self) -> bool:
        age_ns = self.get_clock().now().nanoseconds - self.joint_state_source_ns
        return (
            -50_000_000 <= age_ns <= 250_000_000
            and self._monotonic() - self.joint_state_stamp
            <= float(self.control["joint_state_timeout"])
            and all(name in self.joint_state for name in self._homing_joint_names())
        )

    def _ensure_vr_feedback(self) -> bool:
        if self._complete_feedback_fresh():
            return True
        self._reset_control_references()
        return False

    def _solver_callback(self, message: JointState | bytes) -> None:
        if isinstance(message, (bytes, bytearray, memoryview)):
            if len(message) < 24:
                return
            if self.backend != "motion" and not (
                getattr(self, "cpp_full_body_active", False)
                and self.solver_rearm.blocked
            ):
                self.solver_stamp = self._monotonic()
                self.solver_message_count += 1
                return
            from middleware.core.recording.capture_window import header_stamp_ns
            from middleware.core.recording.recording_cdr import read_joint_state

            raw = message if isinstance(message, bytes) else bytes(message)
            try:
                fields = read_joint_state(raw)
            except ValueError:
                return
            if len(fields.name) != len(fields.position):
                return
            if not all(math.isfinite(float(value)) for value in fields.position):
                return
            self.solver_stamp = self._monotonic()
            self.solver_message_count += 1
            if self.hardware_ready:
                stamp_ns = header_stamp_ns(raw, "sensor_msgs/msg/JointState") or 0
                is_hold_frame = b"solver_clutch_hold" in fields.header_prefix
                if not is_hold_frame:
                    self.solver_rearm.observe_solver_output(stamp_ns)
            return
        if len(message.name) != len(message.position):
            return
        if not all(math.isfinite(float(value)) for value in message.position):
            return
        self.solver_stamp = self._monotonic()
        self.solver_message_count += 1
        if (
            self.backend == "motion" or getattr(self, "cpp_full_body_active", False)
        ) and self.hardware_ready:
            if getattr(message.header, "frame_id", "") != "solver_clutch_hold":
                stamp_ns = (
                    message.header.stamp.sec * 1_000_000_000
                    + message.header.stamp.nanosec
                )
                self.solver_rearm.observe_solver_output(stamp_ns)

    def _solver_reset_ack_callback(self, message: Header) -> None:
        if (message.frame_id == "clutch") != self._clutch_resume_pending:
            return
        stamp_ns = int(message.stamp.sec) * 1_000_000_000 + int(message.stamp.nanosec)
        if self.solver_rearm.observe_reset_ack(stamp_ns):
            self.get_logger().info(
                "solver reset acknowledged; waiting for fresh IK output"
            )

    def _hardware_ready_callback(self, message: Bool) -> None:
        ready = bool(message.data)
        was_ready = self.hardware_ready
        self.hardware_ready = ready

        if not ready:
            self.idle_holds.clear()
            self._cancel_solver_clutch()
            if any(arm.active for arm in self.arms.values()) or self.body.active:
                self._release_all(send_base_zero=True)
            if self.external_ik:
                self.solver_rearm.start_homing()
            if getattr(self, "cpp_full_body_active", False):
                self._sync_cpp_low_rate_state(clear_hands=True, force=True)
            return

        if ready and not was_ready:
            self.idle_holds.clear()
            if self.source_feedback_pending:
                if self.external_ik and self.control_source == "vr":
                    self.solver_rearm.homing_complete()
                return
            self.get_logger().info(
                "hardware ready confirmed: resetting IK, recapturing pose, and enabling joint output"
            )
            self._release_all(send_base_zero=True)
            if self.joint_state:
                for name in self.controlled_names:
                    if name in self.joint_state:
                        self.last_command[name] = float(self.joint_state[name])
            self._sync_model()
            self._ensure_generic_targets()
            for arm in self.arms.values():
                arm.target_local = self._relative_pose(
                    self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
                )
                arm.reference_local_ee = arm.target_local
                arm.reference_vr = None

            if self.external_ik:
                self.solver_rearm.homing_complete()
                if self.joint_state:
                    cutoff_ns = int(self.get_clock().now().nanoseconds)
                    if self.solver_rearm.observe_feedback():
                        self.solver_reset_pub.publish(Bool(data=True))
                        self.solver_rearm.reset_published(cutoff_ns)
                        self.get_logger().info(
                            "hardware ready: solver reset published to feedback"
                        )
            if not self.initial_homing_done:
                self._check_initial_homing()

    def _apply_hardware_capabilities(
        self, updates: dict[str, bool], *, source: str
    ) -> None:
        caps = getattr(self, "hardware_group_enabled", None)
        if not isinstance(caps, dict):
            caps = {"right": True, "left": True, "waist": True}
            self.hardware_group_enabled = caps
        before = dict(caps)
        for key in ("right", "left", "waist"):
            if key in updates:
                caps[key] = bool(updates[key])
        observed = bool(getattr(self, "_hardware_capabilities_observed", False))
        if not observed or caps != before:
            self._hardware_capabilities_observed = True
            self.get_logger().info(
                f"hardware control capabilities ({source}): "
                f"right_arm={caps['right']}, left_arm={caps['left']}, waist={caps['waist']}"
            )
        if not self.is_waist_control_enabled():
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                self.body.active = False
                for name in getattr(self.body, "joint_names", ()) or ():
                    self.generic_aux_command.pop(name, None)
            clear_body_reference(self, clear_smoothed=True)
        for side in ("right", "left"):
            if (
                side in self.arms
                and not self.is_arm_control_enabled(side)
                and self.arms[side].active
            ):
                self._release_arm(self.arms[side])

    def _hardware_manifest_callback(self, message: String) -> None:
        from middleware.core.robot.hardware_manifest import parse_hardware_manifest

        parsed = parse_hardware_manifest(getattr(message, "data", ""))
        if parsed is None:
            return
        self._hardware_manifest = parsed
        cg = parsed.get("controllable_groups") or {}
        updates: dict[str, bool] = {}
        if isinstance(cg.get("right_arm"), bool):
            updates["right"] = cg["right_arm"]
        if isinstance(cg.get("left_arm"), bool):
            updates["left"] = cg["left_arm"]
        if isinstance(cg.get("waist"), bool):
            updates["waist"] = cg["waist"]
            self._waist_capability_resolved = True
        if updates:
            self._apply_hardware_capabilities(updates, source="hardware_manifest")

    def _drag_status_callback(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        updates: dict[str, bool] = {}
        left_obj = payload.get("left")
        if isinstance(left_obj, dict) and isinstance(
            left_obj.get("control_enabled"), bool
        ):
            updates["left"] = left_obj["control_enabled"]
        right_obj = payload.get("right")
        if isinstance(right_obj, dict) and isinstance(
            right_obj.get("control_enabled"), bool
        ):
            updates["right"] = right_obj["control_enabled"]
        if isinstance(payload.get("waist_control_enabled"), bool):
            w_en = payload.get("waist_enabled", True)
            updates["waist"] = bool(w_en) and payload["waist_control_enabled"]
            self._waist_capability_resolved = True
        if updates:
            self._apply_hardware_capabilities(updates, source="drag_status")
        if not getattr(self, "_waist_capability_resolved", False):
            self._poll_bridge_waist_capability()

    def _poll_bridge_waist_capability(self) -> None:
        client = getattr(self, "_bridge_param_client", None)
        if client is None:
            return
        if getattr(self, "_bridge_param_future", None) is not None:
            return
        now = self._monotonic()
        last = float(getattr(self, "_last_bridge_param_query_mono", -math.inf))
        if now - last < 2.0:
            return
        try:
            if not client.service_is_ready():
                return
            from rcl_interfaces.srv import GetParameters

            req = GetParameters.Request()
            req.names = ["enable_waist", "enable_waist_control"]
            future = client.call_async(req)
        except Exception:
            return
        self._last_bridge_param_query_mono = now
        self._bridge_param_future = future
        future.add_done_callback(self._on_bridge_param_response)

    def _on_bridge_param_response(self, future: Any) -> None:
        self._bridge_param_future = None
        try:
            res = future.result()
        except Exception:
            return
        values = list(getattr(res, "values", ()) or ())
        if len(values) < 2:
            return

        def _bool_param(val: Any) -> bool:
            ptype = int(getattr(val, "type", 0))
            if ptype == 1:
                return bool(getattr(val, "bool_value", True))
            if ptype == 0:
                return True
            return bool(getattr(val, "bool_value", True))

        waist_on = _bool_param(values[0]) and _bool_param(values[1])
        self._waist_capability_resolved = True
        self._apply_hardware_capabilities({"waist": waist_on}, source="bridge_params")

    def _shared_collision_status(self, message: String) -> None:
        try:
            status = json.loads(message.data)
            if status.get("blocked") and self.enabled:
                self._block_colliding_command(
                    tuple(status["collision"]),
                    self._monotonic(),
                    escape_mode=bool(status.get("escape_mode")),
                )
        except (ValueError, KeyError, TypeError):
            return

    def _disable_teleop(self, reason: str) -> None:
        with (getattr(self, "_command_state_lock", None) or nullcontext()):
            self.idle_holds.clear()
            self.enabled = False
            self.stop_reason = reason
            self.waist_output_enabled = False
            self.waist_clutch_rearm_required = True
            for name in self.body.joint_names:
                self.generic_aux_command.pop(name, None)
            self._release_all(send_base_zero=True)
        if getattr(self, "cpp_full_body_active", False):
            self._sync_cpp_low_rate_state(clear_hands=True, force=True)

    def _stop_callback(self, message: Bool) -> None:
        if message.data:
            self._disable_teleop("emergency stop topic")
            self.get_logger().error("Teleop disabled by emergency stop")

    def _enabled_callback(self, message: Bool) -> None:
        if getattr(self, "intervention", None) and self.intervention.active:
            return
        if message.data and not self.enabled:
            self._resume_teleop("teleoperation enabled by command topic")
        elif not message.data:
            self._disable_teleop("disabled by command topic")
            self.get_logger().info("Teleop disabled by command topic")

    def _enable_service(self, _request: Trigger.Request, response: Trigger.Response):
        if getattr(self, "intervention", None) and self.intervention.active:
            response.success, response.message = (
                False,
                "intervention session owns enable and reference changes",
            )
            return response
        self._resume_teleop("teleoperation enabled by service")
        response.success = True
        response.message = "teleop enabled; use left/right Grip clutches"
        return response

    def _disable_service(self, _request: Trigger.Request, response: Trigger.Response):
        if getattr(self, "intervention", None) and self.intervention.active:
            response.success, response.message = (
                False,
                "use intervention pause or emergency stop",
            )
            return response
        self.enabled = False
        self.stop_reason = "disabled by service"
        self._release_all(send_base_zero=True)
        if getattr(self, "cpp_full_body_active", False):
            self._sync_cpp_low_rate_state(clear_hands=True, force=True)
        response.success = True
        response.message = "teleop disabled"
        return response

    def _home_service(self, _request: Trigger.Request, response: Trigger.Response):
        if getattr(self, "intervention", None) and self.intervention.active:
            response.success, response.message = (
                False,
                "use the DAgger home button during takeover",
            )
            return response
        if not self._home_allowed():
            response.success = False
            response.message = (
                "home requires ordinary VR mode and fresh post-switch feedback"
            )
            return response
        if self.backend == "motion":
            response.success = self._request_motion_home()
            response.message = (
                "MoveJ home requested"
                if response.success
                else "enable VR and hardware before home"
            )
            return response
        self.enabled = True
        self.stop_reason = ""
        if self.backend in {"generic", "v23"}:
            self._set_generic_home_targets()
        else:
            self._start_homing()
        response.success = True
        response.message = "arms and waist homing sequence started"
        return response

    def _home_topic_callback(self, message: Bool):
        if getattr(self, "intervention", None) and self.intervention.active:
            return  # Session home arrives with an immutable ownership token.
        if message.data and not self._home_allowed():
            self.get_logger().warning(
                "home ignored: ordinary VR mode and fresh post-switch feedback required"
            )
            return
        if message.data:
            if self.backend == "motion":
                self._request_motion_home()
                return
            self.enabled = True
            self.stop_reason = ""
            if self.backend in {"generic", "v23"}:
                self._set_generic_home_targets()
            else:
                self._start_homing()

    def _reset_reference_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ):
        if getattr(self, "intervention", None) and self.intervention.active:
            response.success, response.message = (
                False,
                "references are anchored by the next Grip transaction",
            )
            return response
        self._release_all(send_base_zero=True)
        response.success = True
        response.message = "references cleared; release both Grip controls"
        return response
