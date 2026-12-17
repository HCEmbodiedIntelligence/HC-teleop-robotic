from __future__ import annotations

from contextlib import nullcontext
from typing import Any

from geometry_msgs.msg import Pose
import numpy as np
from sensor_msgs.msg import Joy
from std_msgs.msg import Empty, String

from .body_base_controller import (
    camera_heading_yaw,
    compute_hands_reach_assist_velocity,
    compute_head_orientation_velocity,
    compute_user_base_velocity,
    engage_body,
    left_stick_active,
    publish_base_command,
    publish_head_base_pose,
    publish_head_planar_velocity,
    right_stick_yaw_active,
    stop_base_if_pending,
    update_body,
    update_body_target,
    update_neck_joints,
    wrap_angle,
    yaw_from_quaternion,
)
from .collision_guard import (
    apply_collision_latch,
    block_colliding_command,
    clear_collision_block,
    collision_command_allowed,
    collision_for_command,
    initialize_collision_safety,
)
from .homing_controller import (
    begin_joint_home_trajectory,
    check_initial_homing,
    home_allowed,
    home_gesture_triggered,
    homing_joint_names,
    motion_home_result,
    motion_home_tick,
    request_motion_home,
    set_generic_home_targets,
    start_homing,
    update_homing,
)
from .pybullet_kinematics import (
    all_dof_positions,
    jacobian,
    link_pose,
    relative_pose,
    reset_model_joint_states as _reset_model_joint_states,
    root_pose,
    set_group,
    solve_waist,
    world_pose,
)
from .teleop_publishers import (
    arm_base_frame,
    pose_from_tuple,
    publish_actual_poses,
    publish_hand_triggers,
    publish_head_tracking_poses,
    publish_status,
    publish_target_poses,
)
from .teleop_state import ArmRuntime
from .teleop_tick_pipeline import (
    command_seed,
    engage_arm,
    ensure_generic_targets,
    generic_control_tick,
    gripper_position,
    publish_generic_grippers,
    publish_motion_aux,
    trigger_value,
    update_arm_target,
    update_grippers,
)


class TeleopNodeDelegatesMixin:
    """Delegating facade methods preserving SimpleNamespace and unit-test contracts."""

    def _sync_model(self) -> None:
        with (getattr(self, "_model_lock", None) or nullcontext()):
            _reset_model_joint_states(self)

    def _initialize_collision_safety(self) -> None:
        initialize_collision_safety(self)

    def _collision_for_command(
        self, command: dict[str, float]
    ) -> tuple[str, str, float, float] | None:
        return collision_for_command(self, command)

    def _block_colliding_command(
        self,
        collision: tuple[str, str, float, float],
        now: float,
        *,
        escape_mode: bool = False,
    ) -> None:
        block_colliding_command(self, collision, now, escape_mode=escape_mode)

    def _collision_command_allowed(self, command: dict[str, float], now: float) -> bool:
        return collision_command_allowed(self, command, now)

    def _clear_collision_block(self) -> None:
        clear_collision_block(self)

    def _apply_collision_latch(
        self, base_requested: bool, arms_requested: bool
    ) -> tuple[bool, bool]:
        return apply_collision_latch(self, base_requested, arms_requested)

    def _set_group(self, indices: list[int], values: np.ndarray) -> None:
        set_group(self, indices, values)

    def _link_pose(self, index: int) -> tuple[np.ndarray, np.ndarray]:
        return link_pose(self, index)

    def _root_pose(self) -> tuple[np.ndarray, np.ndarray]:
        return root_pose(self)

    def _relative_pose(
        self, parent: tuple[np.ndarray, np.ndarray], child: tuple[np.ndarray, np.ndarray]
    ) -> tuple[np.ndarray, np.ndarray]:
        return relative_pose(parent, child)

    def _world_pose(
        self, parent: tuple[np.ndarray, np.ndarray], local: tuple[np.ndarray, np.ndarray]
    ) -> tuple[np.ndarray, np.ndarray]:
        return world_pose(parent, local)

    def _all_dof_positions(self) -> list[float]:
        return all_dof_positions(self)

    def _jacobian(
        self, link_index: int, dof_positions: list[float] | None = None
    ) -> tuple[np.ndarray, np.ndarray]:
        return jacobian(self, link_index, dof_positions=dof_positions)

    def _solve_waist(
        self,
        target_position: np.ndarray,
        target_orientation: np.ndarray,
        seed: np.ndarray,
    ) -> np.ndarray:
        return solve_waist(self, target_position, target_orientation, seed)

    @staticmethod
    def _yaw(quaternion: np.ndarray) -> float:
        return yaw_from_quaternion(quaternion)

    @staticmethod
    def _wrap_angle(value: float) -> float:
        return wrap_angle(value)

    def _engage_body(self) -> None:
        engage_body(self)

    def _update_body(self, command: dict[str, float]) -> None:
        update_body(self, command)

    def _update_body_target(self) -> None:
        update_body_target(self)

    def _camera_heading_yaw(self) -> float:
        return camera_heading_yaw(self)

    def _update_neck_joints(self, command: dict[str, float], now: float) -> None:
        update_neck_joints(self, command, now)

    def _left_stick_active(self) -> bool:
        return left_stick_active(self)

    def _right_stick_yaw_active(self) -> bool:
        return right_stick_yaw_active(self)

    def _compute_user_base_velocity(
        self, now: float, left_clutch_active: bool = False
    ) -> tuple[float, float, float]:
        return compute_user_base_velocity(
            self, now, left_clutch_active=left_clutch_active
        )

    def _compute_head_orientation_velocity(
        self,
        now: float,
        *,
        forward_velocity: float = 0.0,
        lateral_velocity: float = 0.0,
        track_head_yaw: bool = True,
    ) -> float:
        return compute_head_orientation_velocity(
            self,
            now,
            forward_velocity=forward_velocity,
            lateral_velocity=lateral_velocity,
            track_head_yaw=track_head_yaw,
        )

    def _compute_hands_reach_assist_velocity(self, now: float) -> tuple[float, float]:
        return compute_hands_reach_assist_velocity(self, now)

    def _publish_head_base_pose(self, now: float, engaged: bool) -> None:
        publish_head_base_pose(self, now, engaged)

    def _publish_head_planar_velocity(self, now: float, engaged: bool) -> None:
        publish_head_planar_velocity(self, now, engaged)

    def _publish_base_command(
        self,
        now: float,
        *,
        track_head_yaw: bool = True,
        left_clutch_active: bool = False,
    ) -> None:
        publish_base_command(
            self,
            now,
            track_head_yaw=track_head_yaw,
            left_clutch_active=left_clutch_active,
        )

    def _stop_base_if_pending(self) -> None:
        stop_base_if_pending(self)

    def _home_allowed(self) -> bool:
        return home_allowed(self)

    def _home_gesture_triggered(self, now: float) -> bool:
        return home_gesture_triggered(self, now)

    def _request_home_gesture_reset(self) -> bool:
        publisher = self._home_gesture_reset_pub
        if publisher is None:
            return False
        if not publisher.get_subscription_count():
            self.get_logger().warning("scene reset skipped: no subscriber")
            return True

        self._cancel_solver_clutch()
        with self._command_state_lock:
            self.homing = False
            self.solver_rearm.start_homing()
            self._release_all(send_base_zero=True)
        publisher.publish(Empty())
        self.get_logger().info("both sticks outward: scene reset requested")
        return True

    def _homing_joint_names(self) -> list[str]:
        return homing_joint_names(self)

    def _begin_joint_home_trajectory(self) -> None:
        begin_joint_home_trajectory(self)

    def _check_initial_homing(self) -> None:
        check_initial_homing(self)

    def _start_homing(self) -> None:
        start_homing(self)

    def _update_homing(self, command: dict[str, float]) -> None:
        update_homing(self, command)

    def _set_generic_home_targets(self) -> None:
        set_generic_home_targets(self)

    def _request_motion_home(self) -> bool:
        return request_motion_home(self)

    def _motion_home_result(self, message: String) -> None:
        motion_home_result(self, message)

    def _motion_home_tick(self, now: float, feedback_fresh: bool) -> None:
        motion_home_tick(self, now, feedback_fresh)

    def _engage_arm(self, arm: ArmRuntime) -> None:
        engage_arm(self, arm)

    def _update_arm_target(self, arm: ArmRuntime) -> None:
        update_arm_target(self, arm)

    def _trigger(self, side: str) -> float:
        return trigger_value(self, side)

    def _gripper_position(self, side: str, trigger: float) -> float:
        return gripper_position(self, side, trigger)

    def _update_grippers(self, command: dict[str, float], now: float) -> None:
        update_grippers(self, command, now)

    def _command_seed(self) -> dict[str, float] | None:
        return command_seed(self)

    def _ensure_generic_targets(self) -> None:
        ensure_generic_targets(self)

    def _publish_motion_aux(self) -> None:
        publish_motion_aux(self)

    def _command_seed_ready(self) -> bool:
        required = (
            self.arms["right"].joint_names
            + self.arms["left"].joint_names
            + self.body.joint_names
        )
        return all(name in self.joint_state for name in required)

    def _aux_hand_tick(self) -> None:
        if not self.enabled or not self.hardware_ready:
            return
        if self.control_source != "vr" or self.source_feedback_pending:
            return
        intervention = getattr(self, "intervention", None)
        if intervention and intervention.active:
            return
        if self.homing and self.backend == "motion":
            return
        now = self._monotonic()
        if now - self.joint_state_stamp > float(self.control["joint_state_timeout"]):
            return
        if not self._command_seed_ready():
            return
        if (
            self.backend != "motion"
            and not self.homing
            and not self._complete_feedback_fresh()
        ):
            return
        self._publish_generic_grippers(now)

    def _publish_generic_grippers(self, now: float) -> None:
        publish_generic_grippers(self, now)

    def _generic_control_tick(
        self, now: float, feedback_fresh: bool, command: dict[str, float] | None
    ) -> None:
        generic_control_tick(self, now, feedback_fresh, command)

    def _arm_base_frame(self) -> str:
        return arm_base_frame(self)

    @staticmethod
    def _pose_from_tuple(position: Any, orientation: Any) -> Pose:
        return pose_from_tuple(position, orientation)

    def _publish_hand_triggers(self, inputs: dict[str, Joy], present: frozenset[str]) -> None:
        publish_hand_triggers(self, inputs, present)

    def _publish_target_poses(self) -> None:
        publish_target_poses(self)

    def _publish_actual_poses(self) -> None:
        publish_actual_poses(self)

    def _publish_head_tracking_poses(self, stamp: Any = None) -> None:
        publish_head_tracking_poses(self, stamp=stamp)

    def _publish_status(self, now: float, feedback_fresh: bool) -> None:
        publish_status(self, now, feedback_fresh)
