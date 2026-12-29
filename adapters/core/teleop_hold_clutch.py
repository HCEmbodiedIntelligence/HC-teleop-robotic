from __future__ import annotations

from contextlib import nullcontext
import math
import time

import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Header

from .body_base_controller import clear_body_reference
from .teleop_state import (
    MEASURED_ARM_HOLD_MAX_AGE_NS,
    ArmRuntime,
    measured_arm_feedback_fresh,
)
from .teleop_tick_pipeline import (
    build_full_schema_joint_state,
    record_action_publish_gap,
    should_enforce_full_joint_schema,
)


class TeleopHoldClutchMixin:
    """Two-clutch state machine, release primitives, and measured arm hold flushing."""

    def _release_arm(self, arm: ArmRuntime) -> None:
        arm.active = False
        arm.clutch_latched = False
        arm.predictor.reset()
        arm.reference_vr = None
        arm.reference_local_ee = None
        arm.target_local = None
        arm.target_world = None
        arm.recovery_solution = None
        arm.recovery_seed = ""
        arm.reseed_target_position = None
        arm.reseed_target_orientation = None

    def _release_all(self, *, send_base_zero: bool, discard_pending_hold: bool = True) -> None:
        self._solver_overtake_pending = False
        self._action_last_published_monotonic_ns = 0
        if discard_pending_hold:
            self.idle_holds.pending = None
            self.idle_holds.clear_latched()
        self.home_gesture_armed = False
        self.home_gesture_started_at = None
        self.head_velocity_reference = None
        self.last_head_velocity_time = None
        self.head_base_state = "idle"
        if getattr(self, "head_base_follower", None) is not None:
            self.head_base_follower.reset()
            self.head_base_state = "idle"
        if getattr(self, "head_planar_follower", None) is not None:
            self.head_planar_follower.reset()
        for arm in self.arms.values():
            self._release_arm(arm)
        clear_body_reference(self)
        self.neck_reference_head = None
        self.base_yaw_alignment_offset = 0.0
        self.waist_output_enabled = False
        self.waist_clutch_rearm_required = True
        with (getattr(self, "_command_state_lock", None) or nullcontext()):
            for name in self.body.joint_names:
                self.generic_aux_command.pop(name, None)
        if send_base_zero:
            self.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))

    def _axis(self, arm: ArmRuntime, index: int) -> float:
        if arm.joy is None or len(arm.joy.axes) <= index:
            return 0.0
        return float(arm.joy.axes[index])

    def _joy_input_fresh(self, arm: ArmRuntime, now: float) -> bool:
        return (
            arm.joy is not None
            and now - arm.joy_stamp <= float(self.control["input_timeout"])
        )

    def _input_fresh(self, arm: ArmRuntime, now: float) -> bool:
        fresh = (
            arm.joy is not None
            and now - arm.joy_stamp <= float(self.control["input_timeout"])
        )
        if not fresh:
            arm.clutch_latched = False
            arm.predictor.reset()
        return fresh

    def _can_retain_arm_hold(self) -> bool:
        return (
            self.enabled
            and self.hardware_ready
            and not self.stop_reason
            and not self.collision_blocked
            and self.control_source == "vr"
            and not self.source_feedback_pending
            and not (self.intervention and self.intervention.active)
        )

    def _ordinary_vr_arm_output_allowed(self) -> bool:
        return (
            self._can_retain_arm_hold()
            and not self.homing
            and self._complete_feedback_fresh()
            and all(name in self.joint_state for name in self.arm_joint_names)
        )

    def _latched_arm_hold_values(self) -> dict[str, float]:
        # Latch a fixed target once per idle interval so soft impedance arms
        # keep holding stiffness instead of chasing gravity sag at 100 Hz.
        # Ramp smoothly from last_command toward the latched measured pose
        # (<= 0.08 rad / 10 ms tick) to avoid >0.15 rad single-step jumps on
        # clutch release when command lagged or saturated at a joint limit.
        max_step = 0.08
        held: dict[str, float] = {}
        for side, arm in self.arms.items():
            held.update(self.idle_holds.hold_for(side, arm.joint_names, self.joint_state))
        last_cmd = getattr(self, "last_command", None) or {}
        out: dict[str, float] = {}
        for name in self.arm_joint_names:
            target = float(held[name])
            prev = last_cmd.get(name)
            if prev is not None and math.isfinite(float(prev)):
                diff = target - float(prev)
                if abs(diff) > max_step:
                    target = float(prev) + (max_step if diff > 0.0 else -max_step)
            out[name] = target
        return out

    def _measured_arm_hold_max_age_ns(self) -> int:
        raw_ms = self.control.get("measured_arm_hold_max_age_ms")
        if raw_ms is None:
            return MEASURED_ARM_HOLD_MAX_AGE_NS
        return int(round(float(raw_ms) * 1_000_000))

    def _measured_arm_hold_solver_stall_sec(self) -> float:
        raw_ms = self.control.get("measured_arm_hold_solver_stall_ms")
        if raw_ms is None:
            return 0.040
        return float(raw_ms) * 1e-3

    def _hold_sample_fresh(self, stamp_ns: int) -> bool:
        return measured_arm_feedback_fresh(
            self.get_clock().now().nanoseconds,
            stamp_ns,
            max_age_ns=self._measured_arm_hold_max_age_ns(),
        )

    def _manual_arm_sides(self, now: float) -> set[str]:
        right = self.arms["right"]
        if (
            self.solver_rearm.blocked
            or now - right.joy_stamp > self.control["input_timeout"]
            or not self._clutch_value_pressed(right)
        ):
            return set()
        return {
            side
            for side, arm in self.arms.items()
            if arm.active
            and (
                self.is_arm_control_enabled(side)
                if callable(getattr(self, "is_arm_control_enabled", None))
                else True
            )
            and arm.pose is not None
            and now - arm.pose_stamp <= self.control["pose_timeout"]
        }

    def _measured_hold_due(self, stamp_ns: int) -> bool:
        if not self.homing and not self._can_retain_arm_hold():
            self.idle_holds.clear_latched()
        if (
            not self._ordinary_vr_arm_output_allowed()
            or stamp_ns != self.joint_state_source_ns
            or stamp_ns <= self._last_arm_output_stamp_ns
            or not self._hold_sample_fresh(self.joint_state_source_ns)
        ):
            return False
        now = self._monotonic()
        # Require a real solver stall (not a single-tick 20 ms scheduling jitter)
        # before overriding an actively moving clutched arm with measured feedback.
        return (
            not self._manual_arm_sides(now)
            or now - self._manual_solver_seen >= self._measured_arm_hold_solver_stall_sec()
        )

    def _hold_auxiliary_targets(self) -> dict[str, float]:
        # Waist targets disappear on clutch release. Neck and virtual gripper
        # targets come from their own controllers, never from arm feedback.
        if not all(name in self.joint_state for name in self.body.joint_names):
            return {}  # The regular body controller also requires a complete pose.
        return {
            name: value
            for name, value in self.generic_aux_command.items()
            if name not in self.arm_joint_names
            and (self.body.active or name not in self.body.joint_names)
            and (name not in self.neck_joint_names or name in self.joint_state)
        }

    def _flush_measured_arm_hold(self) -> None:
        with self._command_state_lock:
            take_now = self._monotonic()
            feedback = self.idle_holds.take(take_now)
            if feedback is None:
                return
            stamp = feedback.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if not self._measured_hold_due(stamp_ns):
                return
            values = self._latched_arm_hold_values()
            auxiliary = self._hold_auxiliary_targets()
            values.update(auxiliary)
            check_motion = any(
                n in self.body.joint_names or n in self.neck_joint_names for n in auxiliary
            )
        # Use the same model guard as a solver target when an independent joint
        # is moving. Model collision queries execute outside the command lock.
        if check_motion and not self._collision_command_allowed(values, self._monotonic()):
            return
        publish_lock = getattr(self, "_command_publish_lock", None) or nullcontext()
        with publish_lock:
            pending_holds: dict[str, float] | None = None
            with self._command_state_lock:
                if (
                    not self._measured_hold_due(stamp_ns)
                    or auxiliary != self._hold_auxiliary_targets()
                ):
                    return
                if should_enforce_full_joint_schema(self):
                    pending_holds = {}
                    target, published_values = build_full_schema_joint_state(
                        self, values, stamp, out_latched_holds=pending_holds
                    )
                    if target is None or published_values is None:
                        return
                else:
                    target = JointState(name=list(values), position=list(values.values()))
                    target.header.stamp = stamp
                    published_values = values
            publish_started_ns = time.monotonic_ns()
            self.command_pub.publish(target)
            with self._command_state_lock:
                record_action_publish_gap(self, publish_started_ns)
                self.idle_holds.sent(take_now)
                self._last_arm_output_stamp_ns = stamp_ns
                self._solver_overtake_pending = False
                self.last_command.update(published_values)
                if pending_holds is not None:
                    self._release_latched_holds = dict(pending_holds)

    def _publish_independent_body(self, values: dict[str, float], now: float) -> None:
        # These are new waist/neck targets from this control tick. They retain
        # the ordinary feedback window even when the arms have no 30 ms sample.
        with self._command_state_lock:
            if (
                not self._ordinary_vr_arm_output_allowed()
                or self._hold_sample_fresh(self.joint_state_source_ns)
                or not all(name in self.joint_state for name in values)
            ):
                return
            if (
                len(self._manual_arm_sides(now)) == len(self.arms)
                and now - self._manual_solver_seen < 0.020
            ):
                return  # The normal solver output already carries these joints.
        if not self._collision_command_allowed(values, now):
            return
        publish_lock = getattr(self, "_command_publish_lock", None) or nullcontext()
        with publish_lock:
            pending_holds: dict[str, float] | None = None
            with self._command_state_lock:
                if not self._ordinary_vr_arm_output_allowed() or self._hold_sample_fresh(
                    self.joint_state_source_ns
                ):
                    return
                stamp = self.get_clock().now().to_msg()
                if should_enforce_full_joint_schema(self):
                    pending_holds = {}
                    target, published_values = build_full_schema_joint_state(
                        self, values, stamp, out_latched_holds=pending_holds
                    )
                    if target is None or published_values is None:
                        return
                else:
                    target = JointState(name=list(values), position=list(values.values()))
                    target.header.stamp = stamp
                    published_values = values
            publish_started_ns = time.monotonic_ns()
            self.command_pub.publish(target)
            with self._command_state_lock:
                record_action_publish_gap(self, publish_started_ns)
                self.last_command.update(published_values)
                if pending_holds is not None:
                    self._release_latched_holds = dict(pending_holds)

    def _clutch_value_pressed(self, arm: ArmRuntime) -> bool:
        index = int(self.control["clutch_axis"])
        joy = arm.joy
        if joy is None or len(joy.axes) <= index:
            return False
        press = float(self.control["clutch_threshold"])
        release = float(self.control.get("clutch_release_threshold", press))
        value = float(joy.axes[index])
        if not math.isfinite(value):
            return False
        if arm.clutch_latched and release < press:
            return value > float(np.float32(release))
        return value >= press

    def _clutch_pressed(self, arm: ArmRuntime) -> bool:
        arm.clutch_latched = self._clutch_value_pressed(arm)
        return arm.clutch_latched

    def _cancel_solver_clutch(self) -> None:
        if getattr(self, "_clutch_solver_held", False) or getattr(
            self, "_clutch_resume_pending", False
        ):
            self.solver_clutch_pub.publish(
                Header(stamp=self.get_clock().now().to_msg(), frame_id="clear")
            )
        self._clutch_solver_held = False
        self._clutch_resume_pending = False

    def _update_solver_clutch(self, requested: bool, *, input_fresh: bool) -> None:
        if self.backend != "v23" or not self.control.get(
            "clutch_reset_on_release", False
        ):
            return
        if not requested and (
            any(a.active for a in self.arms.values()) or self._clutch_resume_pending
        ):
            with self._command_state_lock:
                for arm in self.arms.values():
                    self._release_arm(arm)
                self.solver_rearm.start_homing()
                if input_fresh:
                    self.solver_rearm.observe_clutch(False)
                self._clutch_solver_held = True
                self._clutch_resume_pending = False
            self.solver_clutch_pub.publish(
                Header(stamp=self.get_clock().now().to_msg(), frame_id="hold")
            )
            self.get_logger().info(
                "right Grip released: arm integrators held; awaiting new press and feedback reset"
            )
        elif (
            requested
            and self._clutch_solver_held
            and self.solver_rearm.release_observed
            and self._complete_feedback_fresh()
        ):
            with (getattr(self, "_model_lock", None) or nullcontext()):
                if callable(getattr(self, "_sync_model", None)) and getattr(
                    self, "joint_state", None
                ):
                    self._sync_model()
                for arm in self.arms.values():
                    arm.target_local = self._relative_pose(
                        self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
                    )
                    arm.predictor.reset()
            with self._command_state_lock:
                self.solver_rearm.restart_for_clutch_resume()
                self.solver_rearm.homing_complete()
                self.solver_rearm.observe_feedback()
                cutoff = int(self.get_clock().now().nanoseconds)
                self.solver_rearm.reset_published(cutoff)
                self._last_solver_reset_retry_ns = cutoff
                self._clutch_solver_held = False
                self._clutch_resume_pending = True
            self.solver_clutch_pub.publish(
                Header(stamp=self.get_clock().now().to_msg(), frame_id="resume")
            )
            self.get_logger().info(
                "right Grip re-pressed: awaiting fresh arm feedback, reset ACK and new IK output"
            )
        if self._clutch_resume_pending and not self.solver_rearm.blocked:
            self._clutch_resume_pending = False

    def _update_waist_clutch(self, now: float) -> bool:
        left_input_fresh = self._input_fresh(self.arms["left"], now)
        left_grip = left_input_fresh and self._clutch_pressed(self.arms["left"])
        rising_edge = left_grip and not self._prev_left_grip
        self._prev_left_grip = left_grip

        if self.waist_clutch_rearm_required:
            if rising_edge:
                self.waist_clutch_rearm_required = False
                self.waist_output_enabled = True
                self.get_logger().info(
                    "new left Grip rising edge detected: waist output rearmed and enabled"
                )
            else:
                self.waist_output_enabled = False
        else:
            self.waist_output_enabled = left_grip

        return self.waist_output_enabled
