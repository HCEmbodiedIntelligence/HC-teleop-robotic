from __future__ import annotations

import inspect
import math
import os
from pathlib import Path
import threading
import time
from typing import Any

from geometry_msgs.msg import PoseArray, PoseStamped
import numpy as np
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, Header, String
from std_srvs.srv import Trigger
import yaml

from middleware.core.robot.binary_grip import configured_grippers

from ._pinocchio_cpp import require_pinocchio_kinematics_cls
from .arm_teleop_config import (
    _generic_pipeline_metrics,
    _generic_pipeline_snapshot,
    _measure_clocks,
    _record_elapsed,
    _timing_metric,
    create_arm_runtime,
    create_body_runtime,
    joint_group,
    validate_teleop_config,
)
from .hand_retargeting import (
    retarget_hand_to_joint_targets,
    supports_hand_retargeting,
)
from .head_base_pose import HeadBasePoseFollower, HeadBaseVelocityFollower
from .joint_feedback import feedback_qos_mode
from .pybullet_kinematics import reset_named_joints
from .solver_rearm import SolverRearmGate
from .teleop_hold_clutch import TeleopHoldClutchMixin
from .teleop_node_delegates import TeleopNodeDelegatesMixin
from .teleop_ros_callbacks import TeleopRosCallbacksMixin
from .teleop_state import (
    ArmRuntime,
    BodyRuntime,
    MeasuredHoldCadence,
    StateAlias,
    TeleopState,
)
from .teleop_tick_pipeline import (
    control_tick,
    control_tick_body,
    forward_generic_command,
    generic_command_callback,
)


def is_cpp_full_body_mode_enabled(
    config: dict[str, Any],
    *,
    backend: str | None = None,
) -> bool:
    control = config.get("control") or {}
    grippers = config.get("grippers") or {}
    resolved_backend = str(backend or control.get("backend", "v23")).lower()
    if resolved_backend != "v23":
        return False
    if not bool(control.get("cpp_full_body_output", False)):
        return False
    if bool(grippers.get("include_sim_joints", True)):
        return False
    env_flag = os.environ.get("HC_CPP_FULL_BODY_OUTPUT", "0").strip().lower()
    return env_flag in {"1", "true", "on"}


def _supports_raw_subscription(target_node: Any) -> bool:
    try:
        from rclpy.node import Node as _RclpyNode
    except ImportError:
        return False
    if not isinstance(target_node, _RclpyNode):
        return False
    create_sub = getattr(target_node, "create_subscription", None)
    if getattr(create_sub, "__func__", None) is _RclpyNode.create_subscription:
        return True
    try:
        params = inspect.signature(create_sub).parameters.values()
        return any(
            p.kind == inspect.Parameter.VAR_KEYWORD or p.name == "raw"
            for p in params
        )
    except (TypeError, ValueError):
        return False


class RobotArmTeleopNode(
    TeleopRosCallbacksMixin,
    TeleopHoldClutchMixin,
    TeleopNodeDelegatesMixin,
    Node,
):
    """Profile-driven bimanual teleop node with a two-clutch state machine."""

    # Backward-compatible attribute aliases backed by self.state.
    _last_arm_output_stamp_ns = StateAlias("command", "last_arm_output_stamp_ns")
    _manual_solver_stamp_ns = StateAlias("command", "manual_solver_stamp_ns")
    _manual_solver_seen = StateAlias("command", "manual_solver_seen")
    _solver_overtake_pending = StateAlias("command", "solver_overtake_pending")
    _action_last_published_monotonic_ns = StateAlias(
        "command", "action_last_published_monotonic_ns"
    )
    _action_publish_gap_over_50ms_total = StateAlias(
        "command", "action_publish_gap_over_50ms_total"
    )
    _action_publish_gap_max_ms = StateAlias("command", "action_publish_gap_max_ms")
    _last_action_gap_warn_ns = StateAlias("command", "last_action_gap_warn_ns")
    _control_tick_sample = StateAlias("command", "control_tick_sample")
    _arm_base_frame_id = StateAlias("command", "arm_base_frame_id")
    _last_status_transition_key = StateAlias("command", "last_status_transition_key")

    _clutch_solver_held = StateAlias("clutch_homing", "clutch_solver_held")
    _clutch_resume_pending = StateAlias("clutch_homing", "clutch_resume_pending")
    _prev_left_grip = StateAlias("clutch_homing", "prev_left_grip")
    _prev_resume_requested = StateAlias("clutch_homing", "prev_resume_requested")
    home_gesture_latched = StateAlias("clutch_homing", "home_gesture_latched")
    home_gesture_armed = StateAlias("clutch_homing", "home_gesture_armed")
    home_gesture_started_at = StateAlias("clutch_homing", "home_gesture_started_at")
    homing = StateAlias("clutch_homing", "homing")
    homing_velocity = StateAlias("clutch_homing", "homing_velocity")
    homing_last_time = StateAlias("clutch_homing", "homing_last_time")
    homing_target_reached_time = StateAlias(
        "clutch_homing", "homing_target_reached_time"
    )
    initial_homing_done = StateAlias("clutch_homing", "initial_homing_done")
    motion_home_request_ns = StateAlias("clutch_homing", "motion_home_request_ns")
    motion_home_done = StateAlias("clutch_homing", "motion_home_done")

    _cpp_collision_guard = StateAlias("collision", "cpp_guard")
    collision_enabled = StateAlias("collision", "enabled")
    collision_min_distance = StateAlias("collision", "min_distance")
    collision_home_tolerance = StateAlias("collision", "home_tolerance")
    collision_latch_until_release = StateAlias("collision", "latch_until_release")
    collision_check_intra_arm = StateAlias("collision", "check_intra_arm")
    collision_check_inter_arm = StateAlias("collision", "check_inter_arm")
    collision_check_arm_body = StateAlias("collision", "check_arm_body")
    collision_escape_epsilon = StateAlias("collision", "escape_epsilon")
    collision_pairs = StateAlias("collision", "pairs")
    collision_clearances = StateAlias("collision", "clearances")
    collision_links = StateAlias("collision", "links")
    collision_blocked = StateAlias("collision", "blocked")
    collision_pair = StateAlias("collision", "pair")
    collision_distance = StateAlias("collision", "distance")
    collision_rejections = StateAlias("collision", "rejections")
    collision_escape_mode = StateAlias("collision", "escape_mode")
    collision_wait_right_release = StateAlias("collision", "wait_right_release")
    collision_wait_left_release = StateAlias("collision", "wait_left_release")
    last_collision_log = StateAlias("collision", "last_log")
    last_collision_reset = StateAlias("collision", "last_reset")

    _hand_retarget_sides = StateAlias("hand", "retarget_sides")
    _hand_retarget_config = StateAlias("hand", "retarget_config")
    _hand_finger_limits = StateAlias("hand", "finger_limits")
    _gripper_open_closed = StateAlias("hand", "open_closed")
    _vr_hand_targets = StateAlias("hand", "vr_targets")
    _smoothed_hand_fingers = StateAlias("hand", "smoothed_fingers")
    _hand_last_publish_time = StateAlias("hand", "last_publish_time")
    _hand_last_binary_state = StateAlias("hand", "last_binary_state")

    def __init__(
        self,
        config_path: str,
        backend: str | None = None,
        *,
        command_node: Node | None = None,
        aux_node: Node | None = None,
        enable_rosout: bool = True,
        start_parameter_services: bool = True,
        start_control_services: bool = True,
    ):
        super().__init__(
            "hc_robot_vr_teleop",
            enable_rosout=enable_rosout,
            start_parameter_services=start_parameter_services,
        )
        self._start_control_services = bool(start_control_services)
        self._command_node = command_node
        self._aux_node = aux_node
        self._command_state_lock = threading.RLock()
        self._model_lock = threading.RLock()
        self._vr_hand_targets_lock = threading.Lock()
        self._hand_publish_lock = threading.Lock()
        self._command_publish_lock = threading.Lock()
        self._aux_hand_timer = None
        self.config_path = Path(config_path).expanduser().resolve()
        with self.config_path.open(encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream)
        # Simulation and external drivers share the same body parameters.
        self.control = self.config.get("control", {})
        self.body_config = self.config.get("body", {})
        self.backend = str(backend or self.control.get("backend", "v23")).lower()
        if self.backend not in {"v23", "generic", "motion"}:
            raise ValueError("control.backend must be v23, generic, or motion")
        self.cpp_full_body_active = is_cpp_full_body_mode_enabled(
            self.config, backend=self.backend
        )
        self._last_cpp_state_key: tuple[Any, ...] | None = None
        self._last_cpp_state_mono = 0.0
        self.low_rate_state_pub = None
        self.low_rate_hands_pub = None
        self.external_ik = True
        self.robot_api = None
        if self.backend == "motion":
            from middleware.core.robot.robot_api import INTERNAL_STATE, RobotApiProfile

            self.robot_api = RobotApiProfile(self.config_path.parent)
            self.control["joint_state_topic"] = INTERNAL_STATE
            self.control["command_topic"] = "/internal/vr/aux_joint_targets"
        grippers = self.config["grippers"]
        if "logical_grip_targets" not in grippers:
            if self.robot_api is not None:
                grippers["logical_grip_targets"] = bool(self.robot_api.binary_grips)
            elif self.backend == "v23":
                api_file = self.config_path.parent / "robot_api.yaml"
                if api_file.is_file():
                    api_config = yaml.safe_load(api_file.read_text()) or {}
                    grippers["logical_grip_targets"] = bool(api_config.get("hand_servo_j"))
        self._validate_config()
        self.tag_right_grip = os.getenv("HC_PLATFORM_RIGHT_GRIPPER_ONLY") == "1"
        if self.tag_right_grip and (
            self.config_path.parent.name != "HC_REALMAN"
            or self.backend != "v23"
            or not self.config["grippers"].get("logical_grip_targets")
            or not self.control.get("legacy_intervention")
        ):
            raise ValueError(
                "right-gripper output requires the native HC_REALMAN v23 logical gripper profile"
            )
        grips = self.config["grippers"]
        self.grip_controllers = {}
        for hand, cfg in configured_grippers(grips).items():
            controller = cfg.get("vr_controller", hand if hand in ("left", "right") else None)
            if controller is not None:
                if controller not in ("left", "right"):
                    raise ValueError(f"{hand}.vr_controller must be left, right or null")
                self.grip_controllers[hand] = controller
        self.motion_grips = (
            {
                side: self.robot_api.binary_grips[side + "_hand"]
                for side in self.grip_controllers
                if side + "_hand" in self.robot_api.binary_grips
            }
            if self.backend == "motion" and grips.get("logical_grip_targets")
            else {}
        )
        if grips.get("logical_grip_targets") and not (
            0
            <= grips.get("grip_open_threshold", 0.4)
            < grips.get("grip_close_threshold", 0.6)
            <= 1
        ):
            raise ValueError(
                "grip_open_threshold must be below grip_close_threshold, both in [0, 1]"
            )

        self._init_runtime_state()
        self._init_pybullet_model()
        pose_base_config = self._init_head_base_followers()
        if self.collision_enabled and self.backend != "motion":
            self._initialize_collision_safety()
        self._init_ros_interfaces(pose_base_config)
        self._init_intervention_and_diagnostics()

    def _init_runtime_state(self) -> None:
        self.state = TeleopState()
        self.enabled = bool(self.control.get("enabled_on_start", True))
        if os.environ.get("HC_CONTROL_START_DISABLED") == "1":
            self.enabled = False
            self.control["home_on_start"] = False
        self.stop_reason = ""
        self.control_source = "vr"
        self.source_feedback_pending = False
        self.source_cutoff_ns = 0
        self.joint_state: dict[str, float] = {}
        self.joint_state_stamp = 0.0
        self.joint_state_source_ns = 0
        self.last_command: dict[str, float] = {}
        self.last_status_publish = 0.0
        self.base_zero_pending = False
        self.home_gesture_latched = False
        self.home_gesture_armed = False
        self.home_gesture_started_at: float | None = None
        self.homing = False
        self.homing_velocity: dict[str, float] = {}
        self.homing_last_time = 0.0
        self.homing_target_reached_time: float | None = None
        self.motion_home_request_ns = 0
        self.motion_home_done = False
        self.initial_homing_done = False
        self.solver_stamp = 0.0
        self.solver_message_count = 0
        self.generic_command_stamp = 0.0
        self.generic_command_count = 0
        self.idle_holds = MeasuredHoldCadence(float(self.control["rate_hz"]))
        self._last_arm_output_stamp_ns = 0
        self._manual_solver_stamp_ns = 0
        self._manual_solver_seen = -math.inf
        self._solver_overtake_pending = False
        self._action_last_published_monotonic_ns = 0
        self._action_publish_gap_over_50ms_total = 0
        self._action_publish_gap_max_ms = 0.0
        self._last_action_gap_warn_ns = 0
        self.generic_command_pipeline = _generic_pipeline_metrics()
        self.control_tick_metrics = dict(
            ticks=0,
            sampled_ticks=0,
            sample_every_ticks=16,
            stages={
                name: _timing_metric()
                for name in ("sync_model", "actual_head_fk", "remainder", "total")
            },
        )
        self._control_tick_sample = None
        self.generic_aux_command: dict[str, float] = {}
        self.waist_output_enabled = False
        self.waist_clutch_rearm_required = False
        self._prev_left_grip = False
        self._prev_resume_requested = False
        self.solver_rearm = SolverRearmGate()
        self._clutch_solver_held = False
        self._clutch_resume_pending = False
        self.hardware_ready = False
        self.hardware_group_enabled: dict[str, bool] = {
            "right": True,
            "left": True,
            "waist": True,
        }
        self._hardware_capabilities_observed = False
        self._waist_capability_resolved = False
        self._last_bridge_param_query_mono = -math.inf
        self._bridge_param_future = None
        self.collision_enabled = bool(
            self.control.get("collision_avoidance_enabled", True)
        )
        self.collision_min_distance = float(
            self.control.get("collision_min_distance", 0.02)
        )
        self.collision_home_tolerance = float(
            self.control.get("collision_home_tolerance", 0.008)
        )
        self.collision_latch_until_release = bool(
            self.control.get("collision_latch_until_release", True)
        )
        self.collision_check_intra_arm = bool(
            self.control.get("collision_check_intra_arm", False)
        )
        self.collision_check_inter_arm = bool(
            self.control.get("collision_check_inter_arm", True)
        )
        self.collision_check_arm_body = bool(
            self.control.get("collision_check_arm_body", True)
        )
        self.collision_escape_epsilon = float(
            self.control.get("collision_escape_epsilon", 1.0e-5)
        )
        self.collision_pairs: list[tuple[int, int]] = []
        self.collision_clearances: dict[tuple[int, int], float] = {}
        self.collision_links: set[int] = set()
        self.collision_blocked = False
        self.collision_pair = ""
        self.collision_distance = math.inf
        self.collision_rejections = 0
        self.collision_escape_mode = False
        self.collision_wait_right_release = False
        self.collision_wait_left_release = False
        self.last_collision_log = 0.0
        self.last_collision_reset = 0.0

    def _init_pybullet_model(self) -> None:
        self.physics_client = None
        self.robot_id = 0
        robot = self.config["robot"]
        self.initial_joints = {
            name: float(value) for name, value in robot.get("initial_joints", {}).items()
        }
        urdf_path = Path(robot["urdf_path"]).expanduser()
        if not urdf_path.is_absolute():
            urdf_path = self.config_path.parent / urdf_path
        urdf_path = urdf_path.resolve()
        self.urdf_path = urdf_path

        kin_cls = require_pinocchio_kinematics_cls()
        self._pinocchio_kinematics = kin_cls(
            str(urdf_path),
            np.asarray(robot["base_position"], dtype=float),
            np.asarray(robot["base_orientation"], dtype=float),
        )

        self.joint_by_name: dict[str, int] = {}
        self.link_by_name: dict[str, int] = {}
        self.link_name_by_index: dict[int, str] = {}
        self.parent_by_link: dict[int, int] = {}
        self.dof_by_joint: dict[int, int] = {}
        self.dof_joint_indices: list[int] = []
        self.joint_bounds_by_index: dict[int, tuple[float, float]] = {}

        base_name = self._pinocchio_kinematics.base_link_name
        if base_name:
            self.link_by_name[base_name] = -1
            self.link_name_by_index[-1] = base_name

        for meta in self._pinocchio_kinematics.joints:
            idx = int(meta.index)
            self.joint_by_name[meta.joint_name] = idx
            self.link_by_name[meta.child_link_name] = idx
            self.link_name_by_index[idx] = meta.child_link_name
            self.parent_by_link[idx] = int(meta.parent_link_index)
            self.joint_bounds_by_index[idx] = (float(meta.lower), float(meta.upper))
            if not meta.is_fixed:
                self.dof_by_joint[idx] = int(meta.dof_index)
                self.dof_joint_indices.append(idx)

        self.urdf_collision_links = {
            int(idx) for idx in self._pinocchio_kinematics.collision_link_indices
        }
        reset_named_joints(self, self.initial_joints.keys(), self.initial_joints)

        self.arms = {
            side: self._create_arm(side, arm_config)
            for side, arm_config in self.config["arms"].items()
        }
        self.generic_task_base_indices = {
            side: self.link_by_name[arm_config["generic_task_base_link"]]
            for side, arm_config in self.config["arms"].items()
        }
        base_links = {config["base_link"] for config in self.config["arms"].values()}
        self._arm_base_frame_id = (
            next(iter(base_links)) if len(base_links) == 1 else "hc_tj_arm_bases"
        )
        self.body = self._create_body(self.body_config)
        self.neck_enabled = bool(self.body_config.get("neck_tracking_enabled", True))
        raw_neck_names = self.body_config.get("neck_joint_names", ["head_1", "head_2"])
        self.neck_joint_names = [
            str(name) for name in raw_neck_names if str(name) in self.joint_by_name
        ]
        self.neck_indices = [self.joint_by_name[name] for name in self.neck_joint_names]
        for name in self.neck_joint_names:
            self.initial_joints.setdefault(name, 0.0)
        self.neck_reference_head: (
            tuple[tuple[float, float, float], tuple[float, float, float, float]] | None
        ) = None
        self.base_yaw_alignment_offset: float = 0.0
        self.zeros = [0.0] * len(self.dof_joint_indices)
        self.arm_joint_names = self.arms["right"].joint_names + self.arms["left"].joint_names
        self.controlled_names = (
            self.arm_joint_names + self.body.joint_names + self.neck_joint_names
        )
        if self.config["grippers"].get("include_sim_joints", True):
            self.controlled_names += [
                self.config["grippers"][side]["sim_joint"] for side in self.grip_controllers
            ]

    def _init_head_base_followers(self) -> dict[str, Any]:
        pose_base_config = self.body_config.get("head_pose_base", {})
        teleop_head_base_mode = pose_base_config.get("teleop_mode", "pose")
        if teleop_head_base_mode not in {"pose", "yaw_velocity", "planar_velocity"}:
            raise ValueError(
                "body.head_pose_base.teleop_mode must be pose, yaw_velocity or planar_velocity"
            )
        self.head_base_mode = (
            teleop_head_base_mode
            if os.environ.get("HC_TELEOP_MODE") == "teleop"
            and pose_base_config.get("enabled", False)
            else "pose"
        )
        self.head_velocity_max_angular = float(
            pose_base_config.get("velocity_max_angular_velocity", 0.2)
        )
        if (
            not math.isfinite(self.head_velocity_max_angular)
            or self.head_velocity_max_angular <= 0
        ):
            raise ValueError(
                "head_pose_base.velocity_max_angular_velocity must be positive and finite"
            )
        self.head_velocity_reference = None
        self.last_head_velocity_time = None
        head_axis_mapping = self.control.get(
            "head_axis_mapping", self.control["axis_mapping"]
        )
        self.head_base_follower = (
            HeadBasePoseFollower(
                pose_base_config,
                head_axis_mapping,
                self.body_config.get("yaw_direction", 1.0),
            )
            if pose_base_config.get("enabled", False) and self.head_base_mode == "pose"
            else None
        )
        self.head_planar_follower = (
            HeadBaseVelocityFollower(
                pose_base_config,
                head_axis_mapping,
                self.body_config.get("yaw_direction", 1.0),
            )
            if self.head_base_mode == "planar_velocity"
            else None
        )
        self.head_velocity_max_linear = float(
            pose_base_config.get("velocity_max_linear_velocity", 0.05)
        )
        self.head_velocity_max_lateral = float(
            pose_base_config.get("velocity_max_lateral_velocity", 0.05)
        )
        for value in (self.head_velocity_max_linear, self.head_velocity_max_lateral):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("head planar velocity limits must be positive and finite")
        self.base_pose_feedback = None
        self.base_pose_stamp = float("-inf")
        self.base_pose_frame = ""
        self.head_base_state = "idle"
        return pose_base_config

    def _init_ros_interfaces(self, pose_base_config: dict[str, Any]) -> None:
        feedback_mode = feedback_qos_mode(self.backend, self.cpp_full_body_active)
        latest_reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        command_pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=4,
        )
        solver_sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=4,
        )
        cmd_node = self._command_node if self._command_node is not None else self
        aux_node = self._aux_node if self._aux_node is not None else self
        self.command_pub = cmd_node.create_publisher(
            JointState, self.control["command_topic"], command_pub_qos
        )
        if self.cpp_full_body_active:
            state_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.low_rate_state_pub = self.create_publisher(
                JointState,
                self.control.get("low_rate_state_topic", "/control/vr/low_rate_state"),
                state_qos,
            )
            self.low_rate_hands_pub = self.create_publisher(
                JointState,
                self.control.get("low_rate_hands_topic", "/control/vr/low_rate_hands"),
                latest_reliable_qos,
            )
        self._home_gesture_reset_pub = None
        reset_topic = self.control.get("home_gesture_reset_topic")
        if reset_topic:
            if self.backend not in {"v23", "generic"}:
                raise ValueError("control.home_gesture_reset_topic requires v23 or generic")
            self._home_gesture_reset_pub = self.create_publisher(Empty, reset_topic, 1)
        if self.backend == "motion":
            self.motion_home_pub = self.create_publisher(Header, "/internal/vr/home", 1)
            self.motion_home_cancel_pub = self.create_publisher(
                Bool, "/internal/vr/home_cancel", 1
            )
            self.create_subscription(
                String, "/internal/vr/home_result", self._motion_home_result, 1
            )
            self.create_subscription(
                String, "/status/robot/collision", self._shared_collision_status, 1
            )
        self.solver_reset_pub = self.create_publisher(
            Bool,
            self.control.get("solver_reset_topic", "/control/solver/reset"),
            solver_sub_qos,
        )
        self.create_subscription(
            String,
            self.control.get("control_source_topic", "/control/source"),
            self._control_source_callback,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.solver_clutch_pub = self.create_publisher(
            Header, "/control/solver/clutch", solver_sub_qos
        )
        self.solver_reset_ack_sub = None
        self.target_pub = self.create_publisher(
            PoseArray, self.control["target_pose_topic"], command_pub_qos
        )
        self.controller_target_pub = self.create_publisher(
            PoseArray,
            self.control.get(
                "controller_target_pose_topic",
                "/control/solver/ee_targets",
            ),
            command_pub_qos,
        )
        self.actual_pub = None
        self.record_actual_pub = None
        if self.config_path.parent.name == "x1" and self.control.get(
            "legacy_intervention"
        ):
            self.record_actual_pub = self.create_publisher(
                PoseArray, "/internal/recording/observation/ee_poses", command_pub_qos
            )
        if not (
            self.control.get("actual_pose_from_hardware", False)
            and os.environ.get("HC_RUNTIME_MODE") == "teleop"
        ):
            self.actual_pub = self.create_publisher(
                PoseArray,
                self.control.get("actual_pose_topic", "/observation/ee_poses"),
                command_pub_qos,
            )
        self.base_pub = self.create_publisher(
            Float64MultiArray, self.body_config["base_command_topic"], 10
        )
        if self.head_base_follower is not None:
            self.base_pose_sub = self.create_subscription(
                PoseStamped,
                pose_base_config.get("feedback_topic", "/observation/base/pose"),
                self._base_pose_callback,
                qos_profile_sensor_data,
            )
        self.head_visualization_pub = self.create_publisher(
            PoseArray, "/status/head/tracking_poses", latest_reliable_qos
        )
        self.status_pub = self.create_publisher(
            String, self.control["status_topic"], 10
        )
        self._gripper_open_closed = {
            side: (
                np.asarray(self.config["grippers"][side]["finger_open"], dtype=float),
                np.asarray(self.config["grippers"][side]["finger_closed"], dtype=float),
            )
            for side in self.grip_controllers
        }
        self._hand_finger_limits = {}
        self._hand_retarget_sides = set()
        raw_retarget_cfg = self.config["grippers"].get("hand_retargeting")
        self._hand_retarget_config = (
            dict(raw_retarget_cfg) if isinstance(raw_retarget_cfg, dict) else None
        )
        for side in self.grip_controllers:
            g_cfg = self.config["grippers"][side]
            joint_names = list(g_cfg.get("finger_joint_names", ()))
            if supports_hand_retargeting(joint_names):
                self._hand_retarget_sides.add(side)
            explicit_limits = g_cfg.get("finger_joint_limits")
            if isinstance(explicit_limits, list) and len(explicit_limits) == len(joint_names):
                self._hand_finger_limits[side] = [
                    (float(pair[0]), float(pair[1])) for pair in explicit_limits
                ]
        self._vr_hand_targets: dict[str, tuple[np.ndarray, float, float]] = {}
        self._smoothed_hand_fingers: dict[str, np.ndarray] = {}
        self.finger_pubs = {}
        for side in self.grip_controllers:
            topic = self.config["grippers"][side]["finger_topic"]
            if side in self.motion_grips:
                topic = f"/internal/vr/{side}_hand/grip_target"
            elif self.backend == "v23" and self.control.get("legacy_intervention", False):
                topic = f"/control/vr/{side}_hand/joint_states"
            self.finger_pubs[side] = self.create_publisher(JointState, topic, 10)
        self.hand_trigger_pub = self.create_publisher(
            PoseArray, "/observation/hands/triggers", 10
        )
        feedback_qos = qos_profile_sensor_data if self.backend == "motion" else latest_reliable_qos
        if feedback_mode == "best_effort":
            feedback_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
        cmd_node.create_subscription(
            JointState,
            self.control["joint_state_topic"],
            self._joint_state_callback,
            feedback_qos,
        )
        if feedback_mode is not None:
            self.get_logger().info(
                f"V23 joint feedback QoS={feedback_mode} history=keep_last depth=1"
            )
        if self.external_ik:
            solver_sub_node = self if self.backend == "motion" else aux_node
            solver_status_qos = (
                solver_sub_qos
                if self.backend == "motion"
                else QoSProfile(
                    depth=1,
                    history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                )
            )
            solver_raw_kwargs = (
                {"raw": True} if _supports_raw_subscription(solver_sub_node) else {}
            )
            solver_sub_node.create_subscription(
                JointState,
                self.control.get("solver_topic", "/status/solver/joint_states"),
                self._solver_callback,
                solver_status_qos,
                **solver_raw_kwargs,
            )
            self.solver_reset_ack_sub = self.create_subscription(
                Header,
                self.control.get(
                    "solver_reset_ack_topic", "/status/solver/reset_ack"
                ),
                self._solver_reset_ack_callback,
                solver_sub_qos,
            )
            if not self.cpp_full_body_active:
                cmd_raw_kwargs = (
                    {"raw": True}
                    if (cmd_node is not self and _supports_raw_subscription(cmd_node))
                    else {}
                )
                cmd_node.create_subscription(
                    JointState,
                    self.control.get(
                        "generic_command_topic", "/control/solver/joint_targets"
                    ),
                    self._generic_command_callback,
                    solver_sub_qos,
                    **cmd_raw_kwargs,
                )
        self.create_subscription(
            Bool,
            self.control["safety_stop_topic"],
            self._stop_callback,
            10,
        )
        self.create_subscription(
            Bool,
            self.control["enable_topic"],
            self._enabled_callback,
            10,
        )
        self.hardware_ready_topic = self.control.get(
            "hardware_ready_topic", "/status/hardware/ready"
        )
        self.create_subscription(
            Bool,
            self.hardware_ready_topic,
            self._hardware_ready_callback,
            latest_reliable_qos,
        )
        self.create_subscription(
            String,
            self.control.get("drag_status_topic", "/status/arms/drag"),
            self._drag_status_callback,
            10,
        )
        self._bridge_param_client = None
        if self._start_control_services:
            try:
                from rcl_interfaces.srv import GetParameters

                self._bridge_param_client = self.create_client(
                    GetParameters,
                    self.control.get(
                        "hardware_bridge_param_service",
                        "/hc_tj_marvin_bridge/get_parameters",
                    ),
                )
            except Exception:
                self._bridge_param_client = None
        vr_latest_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.create_subscription(
            String,
            self.control.get("vr_data_topic", "/vrdata"),
            self._vr_data_callback,
            vr_latest_qos,
        )
        aux_node.create_subscription(
            String,
            self.control.get("vr_hand_topic", "/vrhand"),
            self._vr_hand_callback,
            vr_latest_qos,
        )
        # O(1) non-blocking service handlers stay serialized on this executor with _control_tick so ArmRuntime stays lock-free.
        if self._start_control_services:
            self.create_service(Trigger, "/teleop/arm/enable", self._enable_service)
            self.create_service(Trigger, "/teleop/arm/disable", self._disable_service)
            self.create_service(Trigger, "/teleop/arm/home", self._home_service)
            self.create_service(
                Trigger, "/teleop/arm/reset_reference", self._reset_reference_service
            )
        self.create_subscription(
            Bool, "/teleop/arm/home", self._home_topic_callback, 10
        )
        tick_rate_hz = (
            float(self.control.get("low_rate_python_hz", 50.0))
            if self.cpp_full_body_active
            else float(self.control["rate_hz"])
        )
        self.timer = self.create_timer(1.0 / max(10.0, tick_rate_hz), self._control_tick)
        if (
            not self.cpp_full_body_active
            and self._aux_node is not None
            and not bool(
                self.config.get("grippers", {}).get("include_sim_joints", True)
            )
        ):
            self._aux_hand_timer = self._aux_node.create_timer(
                1.0 / float(self.control["rate_hz"]), self._aux_hand_tick
            )
        if self.cpp_full_body_active:
            self._sync_cpp_low_rate_state(force=True)

    def _init_intervention_and_diagnostics(self) -> None:
        self.intervention = None
        if self.backend == "motion" or (
            self.backend == "v23" and self.control.get("legacy_intervention", False)
        ):
            from .intervention import InterventionTeleop

            self.intervention = InterventionTeleop(self)
        self.get_logger().info(
            "HC-TJ teleop ready: left Grip=base+waist, right Grip=both arms+grippers, "
            f"backend={self.backend}, command={self.control['command_topic']}, "
            f"enabled={self.enabled}"
        )
        from middleware.core.control.qos_event_observer import QosEventObserver

        observed_nodes = [
            n for n in (self, self._command_node, self._aux_node) if n is not None
        ]
        self._qos_event_observer = QosEventObserver(
            observed_nodes,
            enabled=(
                None
                if self.backend == "v23" and self.config_path.parent.name in {"x1", "x1l"}
                else False
            ),
        )
        self._qos_event_observer.start()

    # ── Config & runtime builders ────────────────────────────────────────────

    def _validate_config(self) -> None:
        validate_teleop_config(
            self.config, self.config_path, external_ik=self.external_ik
        )

    def _joint_group(
        self, names: list[str]
    ) -> tuple[list[int], list[int], np.ndarray, np.ndarray]:
        return joint_group(self, names)

    def _create_arm(self, side: str, config: dict[str, Any]) -> ArmRuntime:
        return create_arm_runtime(self, side, config)

    def _create_body(self, config: dict[str, Any]) -> BodyRuntime:
        return create_body_runtime(self, config)

    # ── Clocks-bound pipeline entrypoints (preserve module-level monkeypatch) ─

    def is_arm_control_enabled(self, side: str) -> bool:
        return bool(
            (getattr(self, "hardware_group_enabled", None) or {}).get(side, True)
        )

    def is_waist_control_enabled(self) -> bool:
        return bool(
            (getattr(self, "hardware_group_enabled", None) or {}).get("waist", True)
        )

    def _generic_command_callback(self, message: JointState) -> None:
        generic_command_callback(self, message, measure_clocks=_measure_clocks)

    def _forward_generic_command(self, message: JointState) -> str | None:
        return forward_generic_command(self, message, measure_clocks=_measure_clocks)

    def _control_tick(self) -> None:
        control_tick(self, measure_clocks=_measure_clocks)

    def _control_tick_body(self) -> None:
        control_tick_body(self, measure_clocks=_measure_clocks)

    def _sync_cpp_low_rate_state(
        self,
        *,
        clear_hands: bool = False,
        aux_targets: dict[str, float] | None = None,
        force: bool = False,
    ) -> None:
        pub = getattr(self, "low_rate_state_pub", None)
        if pub is None or not getattr(self, "cpp_full_body_active", False):
            return
        now = self._monotonic()
        manual_sides = self._manual_arm_sides(now) if not self.homing else set()
        flags = (
            int(bool(self.enabled)),
            int(bool(self.stop_reason)),
            int(bool(self.homing)),
            int("right" in manual_sides),
            int("left" in manual_sides),
            int(bool(self.body.active)),
            int(bool(self.collision_blocked)),
            int(bool(self.solver_rearm.blocked)),
            int(bool(self.source_feedback_pending)),
            int(bool(clear_hands)),
        )
        payload = aux_targets or {}
        has_aux = bool(payload)
        if (
            not force
            and not clear_hands
            and not has_aux
            and flags == self._last_cpp_state_key
            and (now - self._last_cpp_state_mono) < 0.05
        ):
            return
        self._last_cpp_state_key = flags
        self._last_cpp_state_mono = now
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = (
            f"enabled={flags[0]};stop={flags[1]};homing={flags[2]};"
            f"right={flags[3]};left={flags[4]};body={flags[5]};"
            f"collision={flags[6]};rearm_blocked={flags[7]};"
            f"src_pending={flags[8]};clear_hands={flags[9]}"
        )
        if has_aux:
            msg.name = list(payload.keys())
            msg.position = [float(v) for v in payload.values()]
        pub.publish(msg)

    def destroy_node(self):
        try:
            self.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))
        except Exception:
            pass
        if getattr(self, "_qos_event_observer", None) is not None:
            self._qos_event_observer.close()
        self._pinocchio_kinematics = None
        if getattr(self, "physics_client", None) is not None:
            try:
                import pybullet as _bullet

                if _bullet.isConnected(self.physics_client):
                    _bullet.disconnect(self.physics_client)
            except Exception:
                pass
        return super().destroy_node()


# Compatibility alias for downstream imports made before the generic rename.
HcTjArmTeleopNode = RobotArmTeleopNode

__all__ = [
    "HcTjArmTeleopNode",
    "RobotArmTeleopNode",
    "_generic_pipeline_metrics",
    "_generic_pipeline_snapshot",
    "_measure_clocks",
    "_record_elapsed",
    "_supports_raw_subscription",
    "_timing_metric",
    "is_cpp_full_body_mode_enabled",
    "retarget_hand_to_joint_targets",
    "time",
]
