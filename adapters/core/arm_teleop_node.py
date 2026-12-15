from __future__ import annotations

from contextlib import nullcontext
import inspect
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any

from geometry_msgs.msg import Pose, PoseArray, PoseStamped
import numpy as np
import pybullet as bullet
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Empty, Float64MultiArray, Header, String
from std_srvs.srv import Trigger
import yaml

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
from .body_base_controller import (
    camera_heading_yaw,
    clear_body_reference,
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
from .head_base_pose import HeadBasePoseFollower, HeadBaseVelocityFollower
from .hand_retargeting import (
    retarget_hand_to_joint_targets,
    supports_hand_retargeting,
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
    reset_named_joints,
    root_pose,
    set_group,
    solve_waist,
    world_pose,
)
from .solver_rearm import SolverRearmGate
from .teleop_publishers import (
    arm_base_frame,
    pose_from_tuple,
    publish_actual_poses,
    publish_hand_triggers,
    publish_head_tracking_poses,
    publish_status,
    publish_target_poses,
)
from .teleop_state import (
    MEASURED_ARM_HOLD_MAX_AGE_NS,
    ArmRuntime,
    BodyRuntime,
    MeasuredHoldCadence,
    StateAlias,
    TeleopState,
    get_state_field,
    measured_arm_feedback_fresh,
)
from middleware.core.robot.binary_grip import configured_grippers
from .teleop_tick_pipeline import (
    build_full_schema_joint_state,
    command_seed,
    control_tick,
    control_tick_body,
    engage_arm,
    ensure_generic_targets,
    forward_generic_command,
    generic_command_callback,
    generic_control_tick,
    gripper_position,
    publish_generic_grippers,
    publish_motion_aux,
    record_action_publish_gap,
    should_enforce_full_joint_schema,
    trigger_value,
    update_arm_target,
    update_grippers,
)
from .vr_input import decode_vr_frame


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


class RobotArmTeleopNode(Node):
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
    ):
        super().__init__("hc_robot_vr_teleop")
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
        self.external_ik = True
        self.robot_api = None
        if self.backend == "motion":
            from middleware.core.robot.robot_api import INTERNAL_STATE, RobotApiProfile

            self.robot_api = RobotApiProfile(self.config_path.parent)
            self.control["joint_state_topic"] = INTERNAL_STATE
            self.control["command_topic"] = "/internal/vr/aux_joint_targets"
        grippers = self.config['grippers']
        if 'logical_grip_targets' not in grippers:
            if self.robot_api is not None:
                grippers['logical_grip_targets'] = bool(self.robot_api.binary_grips)
            elif self.backend == 'v23':
                api_file = self.config_path.parent / 'robot_api.yaml'
                if api_file.is_file():
                    api_config = yaml.safe_load(api_file.read_text()) or {}
                    grippers['logical_grip_targets'] = bool(api_config.get('hand_servo_j'))
        self._validate_config()
        self.tag_right_grip = os.getenv("HC_PLATFORM_RIGHT_GRIPPER_ONLY") == "1"
        if self.tag_right_grip and (self.config_path.parent.name != "HC_REALMAN" or self.backend != "v23"
                                    or not self.config["grippers"].get("logical_grip_targets")
                                    or not self.control.get("legacy_intervention")):
            raise ValueError("right-gripper output requires the native HC_REALMAN v23 logical gripper profile")
        grips = self.config["grippers"]
        self.grip_controllers = {}
        for hand, cfg in configured_grippers(grips).items():
            controller = cfg.get("vr_controller", hand if hand in ("left", "right") else None)
            if controller is not None:
                if controller not in ("left", "right"):
                    raise ValueError(f"{hand}.vr_controller must be left, right or null")
                self.grip_controllers[hand] = controller
        self.motion_grips = ({side: self.robot_api.binary_grips[side + '_hand']
                              for side in self.grip_controllers if side + '_hand' in self.robot_api.binary_grips}
                             if self.backend == 'motion' and grips.get('logical_grip_targets') else {})
        if grips.get("logical_grip_targets") and not (
            0 <= grips.get("grip_open_threshold", 0.4) < grips.get("grip_close_threshold", 0.6) <= 1
        ):
            raise ValueError("grip_open_threshold must be below grip_close_threshold, both in [0, 1]")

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
        self.physics_client = bullet.connect(bullet.DIRECT)
        if self.physics_client < 0:
            raise RuntimeError("unable to start the PyBullet IK model")
        robot = self.config["robot"]
        self.initial_joints = {
            name: float(value) for name, value in robot.get("initial_joints", {}).items()
        }
        urdf_path = Path(robot["urdf_path"]).expanduser()
        if not urdf_path.is_absolute():
            urdf_path = self.config_path.parent / urdf_path
        urdf_path = urdf_path.resolve()
        self.urdf_path = urdf_path
        self.robot_id = bullet.loadURDF(
            str(urdf_path),
            robot["base_position"],
            robot["base_orientation"],
            useFixedBase=True,
            flags=bullet.URDF_USE_INERTIA_FROM_FILE,
            physicsClientId=self.physics_client,
        )
        self.joint_by_name: dict[str, int] = {}
        self.link_by_name: dict[str, int] = {}
        self.link_name_by_index: dict[int, str] = {}
        self.parent_by_link: dict[int, int] = {}
        self.dof_by_joint: dict[int, int] = {}
        self.dof_joint_indices: list[int] = []
        dof = 0
        base_info = bullet.getBodyInfo(
            self.robot_id, physicsClientId=self.physics_client
        )
        if base_info:
            base_name = base_info[0].decode()
            self.link_by_name[base_name] = -1
            self.link_name_by_index[-1] = base_name
        for index in range(
            bullet.getNumJoints(self.robot_id, physicsClientId=self.physics_client)
        ):
            info = bullet.getJointInfo(
                self.robot_id, index, physicsClientId=self.physics_client
            )
            self.joint_by_name[info[1].decode()] = index
            self.link_by_name[info[12].decode()] = index
            self.link_name_by_index[index] = info[12].decode()
            self.parent_by_link[index] = int(info[16])
            if info[2] != bullet.JOINT_FIXED:
                self.dof_by_joint[index] = dof
                self.dof_joint_indices.append(index)
                dof += 1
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
            self.arm_joint_names + self.body.joint_names
            + self.neck_joint_names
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
        cmd_node.create_subscription(
            JointState,
            self.control["joint_state_topic"],
            self._joint_state_callback,
            qos_profile_sensor_data
            if self.backend == "motion"
            else latest_reliable_qos,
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
        self.create_service(Trigger, "/teleop/arm/enable", self._enable_service)
        self.create_service(Trigger, "/teleop/arm/disable", self._disable_service)
        self.create_service(Trigger, "/teleop/arm/home", self._home_service)
        self.create_subscription(
            Bool, "/teleop/arm/home", self._home_topic_callback, 10
        )
        self.create_service(
            Trigger, "/teleop/arm/reset_reference", self._reset_reference_service
        )
        self.timer = self.create_timer(
            1.0 / float(self.control["rate_hz"]), self._control_tick
        )
        if self._aux_node is not None and not bool(
            self.config.get("grippers", {}).get("include_sim_joints", True)
        ):
            self._aux_hand_timer = self._aux_node.create_timer(
                1.0 / float(self.control["rate_hz"]), self._aux_hand_tick
            )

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

    # ── Input parsing & ROS callbacks ────────────────────────────────────────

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
        now = self._monotonic()
        computed: dict[str, tuple[np.ndarray, float, float]] = {}
        for side in list(self._hand_retarget_sides):
            hand_data = hands.get(side)
            if not isinstance(hand_data, dict):
                continue
            cfg = self.config["grippers"][side]
            opened, closed = self._gripper_open_closed[side]
            result = retarget_hand_to_joint_targets(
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
        if self.backend == "v23":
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
            if self.backend != "motion":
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
                self.solver_rearm.observe_solver_output(stamp_ns)
            return
        if len(message.name) != len(message.position):
            return
        if not all(math.isfinite(float(value)) for value in message.position):
            return
        self.solver_stamp = self._monotonic()
        self.solver_message_count += 1
        if self.backend == "motion" and self.hardware_ready:
            stamp_ns = (
                message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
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

    # ── Clutch & release primitives ──────────────────────────────────────────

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
        return (self.enabled and self.hardware_ready and not self.stop_reason
                and not self.collision_blocked and self.control_source == "vr"
                and not self.source_feedback_pending
                and not (self.intervention and self.intervention.active))

    def _ordinary_vr_arm_output_allowed(self) -> bool:
        return (self._can_retain_arm_hold() and not self.homing and self._complete_feedback_fresh()
                and all(name in self.joint_state for name in self.arm_joint_names))

    def _latched_arm_hold_values(self) -> dict[str, float]:
        # Latch a fixed target once per idle interval so soft impedance arms
        # keep holding stiffness instead of chasing gravity sag at 100 Hz.
        held: dict[str, float] = {}
        for side, arm in self.arms.items():
            held.update(self.idle_holds.hold_for(side, arm.joint_names, self.joint_state))
        return {name: held[name] for name in self.arm_joint_names}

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
        if (self.solver_rearm.blocked or now - right.joy_stamp > self.control["input_timeout"]
                or not self._clutch_value_pressed(right)):
            return set()
        return {side for side, arm in self.arms.items() if arm.active and arm.pose is not None
                and now - arm.pose_stamp <= self.control["pose_timeout"]}

    def _measured_hold_due(self, stamp_ns: int) -> bool:
        if not self.homing and not self._can_retain_arm_hold():
            self.idle_holds.clear_latched()
        if (not self._ordinary_vr_arm_output_allowed() or stamp_ns != self.joint_state_source_ns
                or stamp_ns <= self._last_arm_output_stamp_ns or not self._hold_sample_fresh(self.joint_state_source_ns)):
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
        return {name: value for name, value in self.generic_aux_command.items()
                if name not in self.arm_joint_names and (self.body.active or name not in self.body.joint_names)
                and (name not in self.neck_joint_names or name in self.joint_state)}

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
            check_motion = any(n in self.body.joint_names or n in self.neck_joint_names for n in auxiliary)
        # Use the same model guard as a solver target when an independent joint
        # is moving. Model collision queries execute outside the command lock.
        if check_motion and not self._collision_command_allowed(values, self._monotonic()):
            return
        publish_lock = getattr(self, "_command_publish_lock", None) or nullcontext()
        with publish_lock:
            pending_holds: dict[str, float] | None = None
            with self._command_state_lock:
                if not self._measured_hold_due(stamp_ns) or auxiliary != self._hold_auxiliary_targets():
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
            if (not self._ordinary_vr_arm_output_allowed() or self._hold_sample_fresh(self.joint_state_source_ns)
                    or not all(name in self.joint_state for name in values)):
                return
            if len(self._manual_arm_sides(now)) == len(self.arms) and now - self._manual_solver_seen < 0.020:
                return  # The normal solver output already carries these joints.
        if not self._collision_command_allowed(values, now):
            return
        publish_lock = getattr(self, "_command_publish_lock", None) or nullcontext()
        with publish_lock:
            pending_holds: dict[str, float] | None = None
            with self._command_state_lock:
                if not self._ordinary_vr_arm_output_allowed() or self._hold_sample_fresh(self.joint_state_source_ns):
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
            for arm in self.arms.values():
                arm.target_local = self._relative_pose(
                    self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
                )
                arm.predictor.reset()
            with self._command_state_lock:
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

    # ── Delegating facade methods (preserving SimpleNamespace/test contracts) ─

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

    def _generic_command_callback(self, message: JointState) -> None:
        generic_command_callback(self, message, measure_clocks=_measure_clocks)

    def _forward_generic_command(self, message: JointState) -> str | None:
        return forward_generic_command(self, message, measure_clocks=_measure_clocks)

    def _generic_control_tick(
        self, now: float, feedback_fresh: bool, command: dict[str, float] | None
    ) -> None:
        generic_control_tick(self, now, feedback_fresh, command)

    def _control_tick(self) -> None:
        control_tick(self, measure_clocks=_measure_clocks)

    def _control_tick_body(self) -> None:
        control_tick_body(self, measure_clocks=_measure_clocks)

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

    def destroy_node(self):
        try:
            self.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))
        except Exception:
            pass
        if getattr(self, "_qos_event_observer", None) is not None:
            self._qos_event_observer.close()
        if bullet.isConnected(self.physics_client):
            bullet.disconnect(self.physics_client)
        return super().destroy_node()


# Compatibility alias for downstream imports made before the generic rename.
HcTjArmTeleopNode = RobotArmTeleopNode
