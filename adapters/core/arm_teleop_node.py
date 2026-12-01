from __future__ import annotations

from contextlib import nullcontext
import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

import numpy as np
import pybullet as bullet
import yaml
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped, Quaternion
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Float64MultiArray, Header, String
from std_srvs.srv import Trigger

from .arm_teleop_math import (
    adaptive_damping,
    binary_trigger_state,
    grip_target,
    blend_three_layer_base_velocity,
    clamp_step,
    clutch_base_axis_mapping,
    hands_reach_assist_velocity,
    head_yaw_orientation_velocity,
    joystick_base_velocity,
    joystick_yaw_velocity,
    joint_limit_avoidance,
    mapped_relative_pitch,
    mapped_relative_yaw,
    ordered_homing_joint_names,
    orientation_error,
    project_displacement_to_heading_frame,
    quaternion_from_axis_angle,
    quaternion_multiply,
    relative_target,
    rotate_velocity_to_base_frame,
    stabilize_pose,
    sticks_outward,
)
from .collision_safety import (
    aabb_distance,
    build_protected_pairs,
    calibrated_clearance,
    improves_collision_clearance,
)
from .head_base_pose import HeadBasePoseFollower, HeadBaseVelocityFollower
from .solver_rearm import SolverRearmGate
from .teleop_state import (
    MEASURED_ARM_HOLD_MAX_AGE_NS, ArmRuntime, BodyRuntime, IkCandidate, MeasuredHoldCadence, measured_arm_feedback_fresh,
)
from .vr_input import decode_vr_frame
from middleware.core.binary_grip import configured_grippers


LEGACY_IK_DEFAULTS = {
    "ik_iterations": 16,
    "ik_position_tolerance": 0.01,
    "ik_orientation_tolerance": 0.06,
    "ik_damping_min": 0.05,
    "ik_damping_max": 0.45,
    "ik_singularity_threshold": 0.08,
    "ik_limit_margin": 0.12,
    "ik_reseed_limit_margin": 0.08,
    "ik_failure_retry_interval": 0.2,
    "ik_reseed_interval": 0.5,
    "ik_reseed_target_position_delta": 0.005,
    "ik_reseed_target_orientation_delta": 0.035,
    "ik_reseed_perturbation": 0.3,
    "ik_limit_avoidance_gain": 0.035,
    "ik_posture_gain": 0.02,
    "ik_home_posture_weight": 0.8,
    "ik_candidate_home_weight": 0.5,
    "ik_solution_limit_weight": 4.0,
    "ik_min_progress_ratio": 0.001,
    "ik_min_progress_absolute": 0.0001,
    "ik_reseed_escape_progress_ratio": 0.05,
    "ik_reseed_escape_max_regression": 0.25,
    "ik_max_update": 0.08,
    "max_joint_velocity": 1.8,
    "max_joint_velocity_norm": 3.2,
}


def _timing_metric() -> dict[str, float | int]:
    return dict(samples=0, last_wall_ms=0., last_cpu_ms=0., max_wall_ms=0., max_cpu_ms=0.)


def _measure_clocks() -> tuple[int, int]:
    return time.monotonic_ns(), time.thread_time_ns()


def _record_elapsed(metric, wall_ns: int, cpu_ns: int) -> None:
    wall_ms, cpu_ms = wall_ns / 1e6, cpu_ns / 1e6
    metric.update(samples=metric['samples']+1, last_wall_ms=wall_ms, last_cpu_ms=cpu_ms,
                  max_wall_ms=max(metric['max_wall_ms'], wall_ms),
                  max_cpu_ms=max(metric['max_cpu_ms'], cpu_ms))


def _generic_pipeline_metrics() -> dict[str, Any]:
    return dict(received_total=0, published_total=0, publish_errors=0, callback_errors=0,
                rejected={reason: 0 for reason in (
                    'intervention_active', 'source_not_vr', 'source_feedback_pending', 'measured_arm_hold', 'stale_solver_target',
                    'motion_backend', 'length_mismatch', 'nonfinite_position', 'disabled',
                    'hardware_not_ready', 'homing', 'stale_feedback', 'collision')},
                last_received_source_stamp_ns=0, last_received_monotonic_ns=0, last_received_wall_ns=0,
                receive_source_age_basis='wall_receive_minus_original_header_diagnostic_only',
                last_receive_source_age_comparable=False, source_age_incomparable_total=0,
                last_receive_source_age_ms=None, max_receive_source_age_ms=None,
                last_published_source_stamp_ns=0, last_published_monotonic_ns=0,
                last_publication_gap_ms=None, max_publication_gap_ms=0.,
                publication_gap_basis='successful_publish_call_start_monotonic',
                callback=_timing_metric(), publish=_timing_metric(),
                _publication_gaps=deque(maxlen=256), _source_ages=deque(maxlen=256))


def _generic_pipeline_snapshot(metrics, lock=None):
    if metrics is None:
        return None
    now = time.monotonic_ns()
    with (lock if lock is not None else nullcontext()):
        result = {key: value for key, value in metrics.items() if not key.startswith('_')}
        pub_gaps = list(metrics['_publication_gaps'])
        src_ages = list(metrics['_source_ages'])
    result['recent_window_seconds'] = 2.
    result['max_publication_gap_ms_recent'] = max(
        (value for stamp, value in pub_gaps if now-stamp <= 2_000_000_000), default=None)
    result['max_receive_source_age_ms_recent'] = max(
        (value for stamp, value in src_ages if now-stamp <= 2_000_000_000), default=None)
    return result


def _reset_model_joint_states(node) -> None:
    """Synchronize the same selected scalar joints in one PyBullet call."""
    selected = []
    for name, value in node.joint_state.items():
        index = node.joint_by_name.get(name)
        if index is not None and index in node.dof_by_joint:
            selected.append((index, value))
    if not selected:
        return
    bulk = getattr(bullet, 'resetJointStatesMultiDof', None)
    if callable(bulk) and getattr(node, '_model_sync_bulk_supported', True) is not False:
        try:
            bulk(node.robot_id, [index for index, _value in selected],
                 [[value] for _index, value in selected],
                 targetVelocities=[[0.]] * len(selected), physicsClientId=node.physics_client)
            return
        except (TypeError, NotImplementedError, bullet.error):
            # Older/custom PyBullet builds may expose an unsupported batch API.
            # Reapply the entire original selection, then retain the scalar
            # path so an unsupported call never repeats on every control tick.
            node._model_sync_bulk_supported = False
    for index, value in selected:
        bullet.resetJointState(node.robot_id, index, value, physicsClientId=node.physics_client)


class RobotArmTeleopNode(Node):
    """Profile-driven bimanual teleop node with a two-clutch state machine."""

    def __init__(self, config_path: str, backend: str | None = None, *, command_node: Node | None = None):
        super().__init__("hc_robot_vr_teleop")
        self._command_node = command_node
        self._command_state_lock = threading.RLock()
        self._model_lock = threading.RLock()
        self.config_path = Path(config_path).expanduser().resolve()
        with self.config_path.open(encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream)
        # Simulation and external drivers share the same body parameters.
        self.control = self.config.get("control", {})
        self.body_config = self.config.get("body", {})
        self.backend = str(backend or self.control.get("backend", "v23")).lower()
        if self.backend not in {"v23", "generic", "motion", "legacy"}:
            raise ValueError("control.backend must be v23, generic, motion or legacy")
        self.external_ik = self.backend in {"v23", "generic", "motion"}
        self.robot_api = None
        if self.backend == "motion":
            from middleware.core.robot_api import RobotApiProfile, INTERNAL_STATE
            self.robot_api = RobotApiProfile(self.config_path.parent)
            self.control["joint_state_topic"] = INTERNAL_STATE
            self.control["command_topic"] = "/internal/vr/aux_joint_targets"
        if not self.external_ik:
            for k, v in LEGACY_IK_DEFAULTS.items():
                self.control.setdefault(k, v)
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
        self.generic_command_pipeline = _generic_pipeline_metrics()
        self.control_tick_metrics = dict(ticks=0, sampled_ticks=0, sample_every_ticks=16,
            stages={name: _timing_metric() for name in ('sync_model', 'actual_head_fk', 'remainder', 'total')})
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
        for name, position in self.initial_joints.items():
            index = self.joint_by_name.get(name)
            if index is not None:
                bullet.resetJointState(
                    self.robot_id,
                    index,
                    position,
                    physicsClientId=self.physics_client,
                )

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
        self.neck_reference_head: tuple[tuple[float, float, float], tuple[float, float, float, float]] | None = None
        self.base_yaw_alignment_offset: float = 0.0
        pose_base_config = self.body_config.get("head_pose_base", {})
        teleop_head_base_mode = pose_base_config.get("teleop_mode", "pose")
        if teleop_head_base_mode not in {"pose", "yaw_velocity", "planar_velocity"}:
            raise ValueError("body.head_pose_base.teleop_mode must be pose, yaw_velocity or planar_velocity")
        self.head_base_mode = (
            teleop_head_base_mode if os.environ.get("HC_TELEOP_MODE") == "teleop"
            and pose_base_config.get("enabled", False) else "pose"
        )
        self.head_velocity_max_angular = float(
            pose_base_config.get("velocity_max_angular_velocity", 0.2)
        )
        if not math.isfinite(self.head_velocity_max_angular) or self.head_velocity_max_angular <= 0:
            raise ValueError("head_pose_base.velocity_max_angular_velocity must be positive and finite")
        self.head_velocity_reference = None
        self.last_head_velocity_time = None
        self.head_base_follower = (
            HeadBasePoseFollower(
                pose_base_config,
                self.control.get("head_axis_mapping", self.control["axis_mapping"]),
                self.body_config.get("yaw_direction", 1.0),
            ) if pose_base_config.get("enabled", False) and self.head_base_mode == "pose" else None
        )
        self.head_planar_follower = (
            HeadBaseVelocityFollower(
                pose_base_config,
                self.control.get("head_axis_mapping", self.control["axis_mapping"]),
                self.body_config.get("yaw_direction", 1.0),
            ) if self.head_base_mode == "planar_velocity" else None
        )
        self.head_velocity_max_linear = float(pose_base_config.get("velocity_max_linear_velocity", 0.05))
        self.head_velocity_max_lateral = float(pose_base_config.get("velocity_max_lateral_velocity", 0.05))
        for value in (self.head_velocity_max_linear, self.head_velocity_max_lateral):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("head planar velocity limits must be positive and finite")
        self.base_pose_feedback = None
        self.base_pose_stamp = float("-inf")
        self.base_pose_frame = ""
        self.head_base_state = "idle"

        if self.collision_enabled and self.backend != "motion":
            self._initialize_collision_safety()
        self.zeros = [0.0] * len(self.dof_joint_indices)
        self.arm_joint_names = self.arms["right"].joint_names + self.arms["left"].joint_names
        self.controlled_names = (
            self.arm_joint_names + self.body.joint_names
            + self.neck_joint_names
        )
        if self.config["grippers"].get("include_sim_joints", True):
            self.controlled_names += [
                grips[side]["sim_joint"] for side in self.grip_controllers
            ]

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
        self.command_pub = cmd_node.create_publisher(
            JointState, self.control["command_topic"], command_pub_qos
        )
        if self.backend == "motion":
            self.motion_home_pub = self.create_publisher(Header, "/internal/vr/home", 1)
            self.motion_home_cancel_pub = self.create_publisher(Bool, "/internal/vr/home_cancel", 1)
            self.create_subscription(String, "/internal/vr/home_result", self._motion_home_result, 1)
            self.create_subscription(String, "/status/robot/collision", self._shared_collision_status, 1)
        self.solver_reset_pub = self.create_publisher(
            Bool,
            self.control.get("solver_reset_topic", "/control/solver/reset"),
            solver_sub_qos,
        )
        self.create_subscription(
            String, self.control.get("control_source_topic", "/control/source"),
            self._control_source_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.solver_clutch_pub = self.create_publisher(Header, "/control/solver/clutch", solver_sub_qos)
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
        if self.config_path.parent.name == 'x1' and self.control.get('legacy_intervention'):
            self.record_actual_pub = self.create_publisher(
                PoseArray, '/internal/recording/observation/ee_poses', command_pub_qos)
        if not (self.control.get("actual_pose_from_hardware", False)
                and os.environ.get("HC_RUNTIME_MODE") == "teleop"):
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
                self._base_pose_callback, qos_profile_sensor_data,
            )
        self.head_visualization_pub = self.create_publisher(
            PoseArray, "/status/head/tracking_poses", command_pub_qos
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
        self.create_subscription(
            JointState,
            self.control["joint_state_topic"],
            self._joint_state_callback,
            qos_profile_sensor_data
            if self.backend == "motion"
            else (solver_sub_qos if self.backend in {"v23", "generic"} else latest_reliable_qos),
        )
        if self.external_ik:
            self.create_subscription(
                JointState,
                self.control.get("solver_topic", "/status/solver/joint_states"),
                self._solver_callback,
                solver_sub_qos,
            )
            self.solver_reset_ack_sub = self.create_subscription(
                Header,
                self.control.get(
                    "solver_reset_ack_topic", "/status/solver/reset_ack"
                ),
                self._solver_reset_ack_callback,
                solver_sub_qos,
            )
            cmd_node.create_subscription(
                JointState,
                self.control.get(
                    "generic_command_topic", "/control/solver/joint_targets"
                ),
                self._generic_command_callback,
                solver_sub_qos,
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
            self.control.get("vr_data_topic", "/vrdata"),
            self._vr_data_callback,
            qos_profile_sensor_data,
        )
        self.create_service(Trigger, "/teleop/arm/enable", self._enable_service)
        self.create_service(Trigger, "/teleop/arm/disable", self._disable_service)
        self.create_service(Trigger, "/teleop/arm/home", self._home_service)
        self.create_subscription(Bool, "/teleop/arm/home", self._home_topic_callback, 10)
        self.create_service(
            Trigger, "/teleop/arm/reset_reference", self._reset_reference_service
        )
        self.timer = self.create_timer(
            1.0 / float(self.control["rate_hz"]), self._control_tick
        )
        self.intervention = None
        if self.backend == 'motion' or (self.backend == 'v23' and self.control.get('legacy_intervention', False)):
            from .intervention import InterventionTeleop
            self.intervention = InterventionTeleop(self)
        self.get_logger().info(
            "HC-TJ teleop ready: left Grip=base+waist, right Grip=both arms+grippers, "
            f"backend={self.backend}, command={self.control['command_topic']}, "
            f"enabled={self.enabled}"
        )
        from middleware.core.qos_event_observer import QosEventObserver
        observed_nodes = [self, self._command_node] if self._command_node is not None else [self]
        self._qos_event_observer = QosEventObserver(observed_nodes, enabled=(
            None if self.backend == 'v23' and self.config_path.parent.name == 'x1' else False))
        self._qos_event_observer.start()

    def _validate_config(self) -> None:
        if not isinstance(self.config, dict):
            raise ValueError("teleop config must be a YAML object")
        for section in ("robot", "control", "arms", "body", "grippers"):
            if section not in self.config:
                raise ValueError(f"missing config section: {section}")
        if set(self.config["arms"]) != {"left", "right"}:
            raise ValueError("arms must contain exactly left and right")
        rate = float(self.config["control"].get("rate_hz", 0.0))
        if not math.isfinite(rate) or rate <= 0.0:
            raise ValueError("control.rate_hz must be positive")
        press = float(self.config["control"].get("clutch_threshold", 0.55))
        release = float(self.config["control"].get("clutch_release_threshold", press))
        if not (math.isfinite(press) and math.isfinite(release) and 0 <= release <= press <= 1):
            raise ValueError("clutch thresholds must satisfy 0 <= release <= press <= 1")
        horizon = float(self.config["control"].get("pose_prediction_horizon", 0.10))
        if not math.isfinite(horizon) or not 0 < horizon < 0.15:
            raise ValueError("pose_prediction_horizon must be in (0, 0.15) seconds")
        vr_data_topic = self.config["control"].get("vr_data_topic", "/vrdata")
        if not isinstance(vr_data_topic, str) or not vr_data_topic.startswith("/"):
            raise ValueError("control.vr_data_topic must start with /")
        for key in ("axis_mapping", "head_axis_mapping"):
            mapping = np.asarray(
                self.config["control"].get(
                    key, self.config["control"]["axis_mapping"]
                ),
                dtype=float,
            )
            if mapping.shape != (3, 3) or not np.all(np.isfinite(mapping)):
                raise ValueError(f"control.{key} must be finite 3x3")
        for key in (
            "target_position_deadband",
            "target_orientation_deadband",
            "command_joint_deadband",
        ):
            value = float(self.config["control"].get(key, 0.0))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"control.{key} must be finite and non-negative")
        filter_alpha = float(self.config["control"].get("target_filter_alpha", 1.0))
        if not math.isfinite(filter_alpha) or not 0.0 < filter_alpha <= 1.0:
            raise ValueError("control.target_filter_alpha must be in (0, 1]")
        collision_distance = float(
            self.config["control"].get("collision_min_distance", 0.02)
        )
        if not math.isfinite(collision_distance) or collision_distance <= 0.0:
            raise ValueError("control.collision_min_distance must be finite and positive")
        collision_tolerance = float(
            self.config["control"].get("collision_home_tolerance", 0.008)
        )
        if (
            not math.isfinite(collision_tolerance)
            or collision_tolerance < 0.0
            or collision_tolerance >= collision_distance
        ):
            raise ValueError(
                "control.collision_home_tolerance must be non-negative and below "
                "collision_min_distance"
            )
        collision_graph_distance = self.config["control"].get(
            "collision_ignore_graph_distance", 2
        )
        if (
            isinstance(collision_graph_distance, bool)
            or not isinstance(collision_graph_distance, int)
            or collision_graph_distance < 1
        ):
            raise ValueError(
                "control.collision_ignore_graph_distance must be a positive integer"
            )
        collision_latch = self.config["control"].get(
            "collision_latch_until_release", True
        )
        if not isinstance(collision_latch, bool):
            raise ValueError("control.collision_latch_until_release must be boolean")
        for key, default in (
            ("collision_check_intra_arm", False),
            ("collision_check_inter_arm", True),
            ("collision_check_arm_body", True),
        ):
            value = self.config["control"].get(key, default)
            if not isinstance(value, bool):
                raise ValueError(f"control.{key} must be boolean")
        collision_escape_epsilon = float(
            self.config["control"].get("collision_escape_epsilon", 1.0e-5)
        )
        if (
            not math.isfinite(collision_escape_epsilon)
            or collision_escape_epsilon < 0.0
        ):
            raise ValueError(
                "control.collision_escape_epsilon must be finite and non-negative"
            )
        for key in (
            "stick_forward_direction",
            "stick_lateral_direction",
            "yaw_direction",
            "height_direction",
            "pitch_direction",
        ):
            value = float(self.config["body"].get(key, 1.0))
            if value not in (-1.0, 1.0):
                raise ValueError(f"body.{key} must be -1 or 1")
        for key in ("stick_x_axis", "stick_y_axis"):
            value = self.config["body"].get(key)
            if isinstance(value, bool) or not isinstance(value, int) or value < 0:
                raise ValueError(f"body.{key} must be a non-negative integer")
        stick_deadzone = float(self.config["body"].get("stick_deadzone", -1.0))
        if not math.isfinite(stick_deadzone) or not 0.0 <= stick_deadzone < 1.0:
            raise ValueError("body.stick_deadzone must be finite and in [0, 1)")
        for key in ("max_linear_velocity", "max_lateral_velocity"):
            value = float(self.config["body"].get(key, -1.0))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"body.{key} must be finite and non-negative")
        if self.config["body"].get("base_command_mode", "delta") not in {
            "delta",
            "velocity",
        }:
            raise ValueError("body.base_command_mode must be delta or velocity")
        if not self.external_ik:
            for key in (
                "ik_position_tolerance",
                "ik_orientation_tolerance",
                "ik_damping_min",
                "ik_damping_max",
                "ik_singularity_threshold",
                "ik_max_update",
                "ik_reseed_interval",
                "ik_reseed_perturbation",
                "ik_failure_retry_interval",
                "max_joint_velocity",
                "max_joint_velocity_norm",
                "ik_reseed_target_position_delta",
                "ik_reseed_target_orientation_delta",
            ):
                value = float(self.config["control"].get(key, 0.0))
                if not math.isfinite(value) or value <= 0.0:
                    raise ValueError(f"control.{key} must be finite and positive")
            if float(self.config["control"]["ik_damping_max"]) < float(
                self.config["control"]["ik_damping_min"]
            ):
                raise ValueError("control.ik_damping_max must be >= ik_damping_min")
            for key in ("ik_limit_margin", "ik_reseed_limit_margin"):
                value = float(self.config["control"].get(key, 0.0))
                if not math.isfinite(value) or not 0.0 < value < 0.5:
                    raise ValueError(f"control.{key} must be in (0, 0.5)")
            for key in (
                "ik_limit_avoidance_gain",
                "ik_posture_gain",
                "ik_solution_limit_weight",
                "ik_min_progress_ratio",
                "ik_min_progress_absolute",
                "ik_reseed_escape_progress_ratio",
                "ik_reseed_escape_max_regression",
            ):
                value = float(self.config["control"].get(key, -1.0))
                if not math.isfinite(value) or value < 0.0:
                    raise ValueError(f"control.{key} must be finite and non-negative")
            for key in (
                "ik_home_posture_weight",
                "ik_candidate_home_weight",
            ):
                if key in self.config["control"]:
                    value = float(self.config["control"][key])
                    if not math.isfinite(value) or value < 0.0:
                        raise ValueError(f"control.{key} must be finite and non-negative")
            if int(self.config["control"].get("ik_iterations", 0)) <= 0:
                raise ValueError("control.ik_iterations must be positive")
        home_threshold = float(self.config["control"].get("home_gesture_threshold", 0.8))
        home_release = float(
            self.config["control"].get("home_gesture_release_threshold", 0.35)
        )
        if not 0.0 < home_threshold <= 1.0:
            raise ValueError("control.home_gesture_threshold must be in (0, 1]")
        if not 0.0 <= home_release < home_threshold:
            raise ValueError(
                "control.home_gesture_release_threshold must be non-negative "
                "and below home_gesture_threshold"
            )
        home_defaults = {
            "home_joint_velocity": 0.0,
            "home_joint_acceleration": 2.0 * float(self.config["control"].get("home_joint_velocity", 0.0)),
            "home_tolerance": 0.0,
        }
        for key, default in home_defaults.items():
            value = float(self.config["control"].get(key, default))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"control.{key} must be finite and positive")
            self.config["control"][key] = value
        available_homing_names = [
            name
            for arm_config in self.config["arms"].values()
            for name in arm_config["joint_names"]
        ] + list(self.config["body"]["waist_joint_names"]) + list(
            self.config["body"].get("neck_joint_names", [])
        )
        homing_names = self.config["control"].get("home_joint_names", available_homing_names)
        if (not isinstance(homing_names, list) or not homing_names
                or len(set(homing_names)) != len(homing_names)
                or not all(isinstance(name, str) and name in available_homing_names for name in homing_names)):
            raise ValueError(
                "control.home_joint_names must be a non-empty unique subset of controllable joints"
            )
        self.config["control"]["home_joint_names"] = homing_names
        missing_home = [
            name
            for name in homing_names
            if name not in self.config["robot"].get("initial_joints", {})
        ]
        if missing_home:
            raise ValueError(
                "robot.initial_joints lacks arm/waist home targets: "
                + ", ".join(missing_home)
            )
        urdf_path = Path(self.config["robot"]["urdf_path"]).expanduser()
        if not urdf_path.is_absolute():
            urdf_path = self.config_path.parent / urdf_path
        if not urdf_path.is_file():
            raise ValueError("robot.urdf_path does not exist")

    def _joint_group(self, names: list[str]) -> tuple[list[int], list[int], np.ndarray, np.ndarray]:
        try:
            indices = [self.joint_by_name[name] for name in names]
        except KeyError as exc:
            raise ValueError(f"joint not found in URDF: {exc}") from exc
        lower, upper = [], []
        for index in indices:
            info = bullet.getJointInfo(
                self.robot_id, index, physicsClientId=self.physics_client
            )
            lower.append(float(info[8]))
            upper.append(float(info[9]))
        return (
            indices,
            [self.dof_by_joint[index] for index in indices],
            np.asarray(lower),
            np.asarray(upper),
        )

    def _create_arm(self, side: str, config: dict[str, Any]) -> ArmRuntime:
        names = list(config["joint_names"])
        indices, dofs, lower, upper = self._joint_group(names)
        try:
            ee_index = self.link_by_name[config["ee_link"]]
            base_index = self.link_by_name[config["base_link"]]
        except KeyError as exc:
            raise ValueError(f"{side} link not found in URDF: {exc}") from exc
        return ArmRuntime(
            side, names, indices, dofs, lower, upper, ee_index, base_index
        )

    def _create_body(self, config: dict[str, Any]) -> BodyRuntime:
        names = list(config["waist_joint_names"])
        indices, dofs, lower, upper = self._joint_group(names)
        if "joint_lower" in config:
            lower = np.asarray(config["joint_lower"], dtype=float)
        if "joint_upper" in config:
            upper = np.asarray(config["joint_upper"], dtype=float)
        target_link_name = config.get(
            "target_link",
            config.get("visualization_head_link", config.get("torso_link")),
        )
        target_link_index = self.link_by_name.get(
            target_link_name, self.link_by_name[config["torso_link"]]
        )
        return BodyRuntime(
            names,
            indices,
            dofs,
            lower,
            upper,
            self.link_by_name[config["torso_link"]],
            target_link_index=target_link_index,
        )

    @staticmethod
    def _monotonic() -> float:
        return time.monotonic()

    @staticmethod
    def _read_pose(message: PoseStamped) -> tuple[np.ndarray, np.ndarray] | None:
        pose = message.pose
        values = np.asarray(
            [
                pose.position.x,
                pose.position.y,
                pose.position.z,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ],
            dtype=float,
        )
        norm = float(np.linalg.norm(values[3:]))
        if not np.all(np.isfinite(values)) or norm < 1e-8:
            return None
        return values[:3], values[3:] / norm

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

    def _arm_pose_callback(self, arm: ArmRuntime, message: PoseStamped, *, sample_time=None) -> None:
        pose = self._read_pose(message)
        stamp = self._input_source_stamp(message, float(self.control["pose_timeout"]))
        source_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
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
        x, y, z, w = q
        yaw = math.atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z))
        self.base_pose_feedback = (float(position[0]), float(position[1]), yaw)
        self.base_pose_stamp = self._monotonic()

    def _publish_head_base_pose(self, now: float, engaged: bool) -> None:
        follower = self.head_base_follower
        valid_head = self.body.head_pose is not None and now - self.body.head_stamp <= float(self.control["pose_timeout"])
        valid_base = self.base_pose_feedback is not None and now - self.base_pose_stamp <= follower.feedback_timeout
        if not engaged or not valid_head or not valid_base:
            follower.reset()
            self.head_base_state = ("idle" if not engaged else
                                    "waiting_head_pose" if not valid_head else "waiting_base_pose")
            self._stop_base_if_pending()
            return
        self.head_base_state = "tracking"
        limits = tuple(float(self.body_config.get(k, v)) for k, v in (
            ("max_linear_velocity", .35), ("max_lateral_velocity", .25),
            ("max_angular_velocity", .45)))
        yaw, forward, lateral = follower.update(self.body.head_pose, self.base_pose_feedback, limits)
        if self.body_config.get("base_command_mode", "velocity") == "delta":
            dt = 1.0 / float(self.control["rate_hz"])
            yaw, forward, lateral = yaw * dt, forward * dt, lateral * dt
        self.base_pub.publish(Float64MultiArray(data=[yaw, forward, lateral]))
        self.base_zero_pending = any(abs(v) > 1e-6 for v in (yaw, forward, lateral))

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
            stamp = self._input_source_stamp(message, float(self.control["input_timeout"]))
            if stamp is None:
                return
            old_ns = (arm.joy.header.stamp.sec * 1_000_000_000 + arm.joy.header.stamp.nanosec) if arm.joy else 0
            new_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            if new_ns and new_ns <= old_ns:
                return
            arm.joy = message
            arm.joy_stamp = stamp
            arm.trigger_present = trigger_present

    def _publish_hand_triggers(self, inputs: dict[str, Joy], present: frozenset[str]) -> None:
        message = PoseArray()
        message.header.stamp = self.get_clock().now().to_msg()
        # Every Joy from this envelope carries the same gateway receipt stamp.
        joy = next(iter(inputs.values()), None)
        if joy is not None and (joy.header.stamp.sec or joy.header.stamp.nanosec):
            message.header.stamp = joy.header.stamp
        message.header.frame_id = "vr_hand_triggers_left_right"
        message.poses = [Pose(), Pose()]
        threshold = float(
            self.config["grippers"].get("binary_trigger_threshold", 0.5)
        )
        for index, side in enumerate(("left", "right")):
            joy = inputs.get(side)
            pose = message.poses[index]
            if side not in present:
                # Positions are always left/right. -1 is outside both the
                # normalized input and the binary label domains.
                pose.position.x = pose.position.y = -1.0
                pose.orientation.w = 0.0
                continue
            trigger = joy.axes[int(self.config["grippers"]["trigger_axis"])]
            pose.position.x = float(trigger)
            pose.position.y = binary_trigger_state(trigger, threshold)
            pose.orientation.w = 1.0
        self.hand_trigger_pub.publish(message)

    def _vr_data_callback(self, message: String) -> None:
        if getattr(self, 'intervention', None):
            self.intervention.observe(message.data)
        frame = decode_vr_frame(message.data, trigger_axis=int(self.config["grippers"]["trigger_axis"]),
                                tag_right_grip=getattr(self, "tag_right_grip", False))
        if frame is None:
            return
        head = frame.poses.get("head")
        if (getattr(self, "head_planar_follower", None) is not None and
                (head is None or self._read_pose(head) is None)):
            # Unified frames explicitly report tracking loss: do not retain a
            # previous moving target until the timestamp timeout expires.
            self.body.head_pose = None
            self.body.head_stamp = float("-inf")
            self.head_planar_follower.reset()
            self.head_base_state = "waiting_head_pose"
            self._stop_base_if_pending()
        if head is not None:
            self._head_pose_callback(head)
        for side in ("left", "right"):
            pose = frame.poses.get(side)
            if pose is not None:
                self._arm_pose_callback(self.arms[side], pose, sample_time=frame.sample_time)
            else:
                self.arms[side].pose = None
                self.arms[side].pose_stamp = float("-inf")
                self.arms[side].predictor.reset()
            joy = frame.inputs.get(side)
            if joy is not None:
                self._joy_callback(self.arms[side], joy, trigger_present=side in frame.trigger_present)
        self._publish_hand_triggers(frame.inputs, frame.trigger_present)
        resume_rising = frame.resume_requested and not self._prev_resume_requested
        self._prev_resume_requested = frame.resume_requested
        if frame.resume_requested and not (getattr(self, 'intervention', None) and self.intervention.active) and (not self.enabled or self.stop_reason or resume_rising):
            self._resume_teleop("VR controller A button pressed")

    def _resume_teleop(self, reason: str = "VR controller A button pressed") -> None:
        if self.control_source == "vr" and (not self.enabled or not self.homing):
            # Replay can move the robot without changing the selected VR source.
            # Resume at the next measured pose, even if both A and Grip are down.
            self._reset_control_references()
            if not self.enabled:
                self.initial_homing_done = True
            self.home_gesture_latched = True  # Observe centered sticks before a new home gesture.
        self.enabled = True
        self.stop_reason = ""
        self.waist_output_enabled = False
        self.waist_clutch_rearm_required = True
        if self.body.active:
            self.body.active = False
            self.body.reference_head = None
            self.body.reference_torso = None
            self.body.reference_target_link = None
            self.body.target_head_local = None
            self.body.smoothed_head_pose = None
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
        self.get_logger().info(f"control source changed to {source}; old VR state discarded")

    def _reset_control_references(self) -> None:
        self.idle_holds.clear()
        self._cancel_solver_clutch()
        with (getattr(self, "_command_state_lock", None) or nullcontext()):
            self._release_all(send_base_zero=True)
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
        if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
            return
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self.backend in {"v23", "generic"}:
            now_ns = self.get_clock().now().nanoseconds
            if (not -50_000_000 <= now_ns - stamp_ns <= 250_000_000
                    or stamp_ns <= self.joint_state_source_ns <= now_ns + 50_000_000):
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
                if (not self.hardware_ready or self.joint_state_source_ns <= self.source_cutoff_ns
                        or not self._complete_feedback_fresh()):
                    return
                self.last_command = dict(self.joint_state)
                self.generic_aux_command.clear()
            if not self.last_command:
                self.last_command = dict(self.joint_state)
        if pending_check:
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
                hold = JointState(name=list(names), position=[joint_state_next[name] for name in names])
                hold.header.stamp = self.get_clock().now().to_msg()
                self.command_pub.publish(hold)
        if not self.initial_homing_done and self.hardware_ready and self.control_source == "vr":
            self._check_initial_homing()
        if self.backend == "v23":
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
                    self.solver_clutch_pub.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id="resume"))
                else:
                    self.solver_reset_pub.publish(Bool(data=True))

    def _ordinary_vr_arm_output_allowed(self) -> bool:
        return (self.enabled and self.hardware_ready and not self.homing and not self.stop_reason
                and not self.collision_blocked and self.control_source == "vr" and not self.source_feedback_pending
                and not (self.intervention and self.intervention.active) and self._complete_feedback_fresh()
                and all(name in self.joint_state for name in self.arm_joint_names))

    def _hold_sample_fresh(self, stamp_ns: int) -> bool:
        return measured_arm_feedback_fresh(self.get_clock().now().nanoseconds, stamp_ns)

    def _manual_arm_sides(self, now: float) -> set[str]:
        right = self.arms["right"]
        if (self.solver_rearm.blocked or now - right.joy_stamp > self.control["input_timeout"]
                or not self._clutch_value_pressed(right)):
            return set()
        return {side for side, arm in self.arms.items() if arm.active and arm.pose is not None
                and now - arm.pose_stamp <= self.control["pose_timeout"]}

    def _measured_hold_due(self, stamp_ns: int) -> bool:
        if (not self._ordinary_vr_arm_output_allowed() or stamp_ns != self.joint_state_source_ns
                or stamp_ns <= self._last_arm_output_stamp_ns or not self._hold_sample_fresh(self.joint_state_source_ns)):
            return False
        now = self._monotonic()
        # Allow two nominal 100 Hz solver periods before feedback takes over.
        return not self._manual_arm_sides(now) or now - self._manual_solver_seen >= 0.020

    def _hold_auxiliary_targets(self) -> dict[str, float]:
        # Waist targets disappear on clutch release. Neck and virtual gripper
        # targets come from their own controllers, never from arm feedback.
        if not all(name in self.joint_state for name in self.body.joint_names):
            return {}  # The regular body controller also requires a complete pose.
        return {name: value for name, value in self.generic_aux_command.items()
                if name not in self.arm_joint_names and (self.body.active or name not in self.body.joint_names)
                and (name not in self.neck_joint_names or name in self.joint_state)}

    def _flush_measured_arm_hold(self) -> None:
        feedback = self.idle_holds.take(self._monotonic())
        if feedback is None:
            return
        stamp = feedback.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        with self._command_state_lock:
            if not self._measured_hold_due(stamp_ns):
                return
            values = {name: self.joint_state[name] for name in self.arm_joint_names}
            auxiliary = self._hold_auxiliary_targets()
            values.update(auxiliary)
            check_motion = any(n in self.body.joint_names or n in self.neck_joint_names for n in auxiliary)
        # Use the same model guard as a solver target when an independent joint
        # is moving. Model collision queries execute outside the command lock.
        if check_motion and not self._collision_command_allowed(values, self._monotonic()):
            return
        with self._command_state_lock:
            if not self._measured_hold_due(stamp_ns) or auxiliary != self._hold_auxiliary_targets():
                return
            target = JointState(name=list(values), position=list(values.values()))
            target.header.stamp = stamp
            self.command_pub.publish(target)
            self.idle_holds.sent(self._monotonic())
            self._last_arm_output_stamp_ns = stamp_ns
            self.last_command.update(values)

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
        with self._command_state_lock:
            if not self._ordinary_vr_arm_output_allowed() or self._hold_sample_fresh(self.joint_state_source_ns):
                return
            target = JointState(name=list(values), position=list(values.values()))
            target.header.stamp = self.get_clock().now().to_msg()
            self.command_pub.publish(target)
            self.last_command.update(values)

    def _complete_feedback_fresh(self) -> bool:
        age_ns = self.get_clock().now().nanoseconds - self.joint_state_source_ns
        return (-50_000_000 <= age_ns <= 250_000_000
                and self._monotonic() - self.joint_state_stamp <= float(self.control["joint_state_timeout"])
                and all(name in self.joint_state for name in self._homing_joint_names()))

    def _ensure_vr_feedback(self) -> bool:
        if self._complete_feedback_fresh():
            return True
        self._reset_control_references()
        return False

    def _solver_callback(self, message: JointState) -> None:
        if len(message.name) != len(message.position):
            return
        if not all(math.isfinite(float(value)) for value in message.position):
            return
        self.solver_stamp = self._monotonic()
        self.solver_message_count += 1
        if self.backend == "motion" and self.hardware_ready:
            stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            self.solver_rearm.observe_solver_output(stamp_ns)

    def _solver_reset_ack_callback(self, message: Header) -> None:
        if (message.frame_id == "clutch") != self._clutch_resume_pending:
            return
        stamp_ns = int(message.stamp.sec) * 1_000_000_000 + int(
            message.stamp.nanosec
        )
        if self.solver_rearm.observe_reset_ack(stamp_ns):
            self.get_logger().info(
                "solver reset acknowledged; waiting for fresh IK output"
            )

    def _hardware_ready_callback(self, message: Bool) -> None:
        ready = bool(message.data)
        was_ready = self.hardware_ready
        self.hardware_ready = ready

        if not ready:
            self._cancel_solver_clutch()
            if any(arm.active for arm in self.arms.values()) or self.body.active:
                self._release_all(send_base_zero=True)
            if self.external_ik:
                self.solver_rearm.start_homing()
            return

        if ready and not was_ready:
            if self.source_feedback_pending:
                if self.external_ik and self.control_source == "vr":
                    self.solver_rearm.homing_complete()
                return  # The next complete feedback frame anchors the pose and starts the reset.
            self.get_logger().info(
                "hardware ready confirmed: resetting IK, recapturing pose, and enabling joint output"
            )
            # 1. 重新捕获当前姿态并清除旧参考点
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

            # 2. 重置 IK：触发 solver_rearm 与求解器重置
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

    def _generic_command_callback(self, message: JointState) -> None:
        metrics = getattr(self, 'generic_command_pipeline', None)
        if metrics is None:
            RobotArmTeleopNode._forward_generic_command(self, message)
            return
        started = _measure_clocks()
        source_ns = int(message.header.stamp.sec)*1_000_000_000 + int(message.header.stamp.nanosec)
        received_wall_ns = time.time_ns()
        # This is observation only. Avoid an additional native ROS Clock.now()
        # read on the forwarding path. Simulated/foreign epoch headers cannot
        # be compared to wall time and must not masquerade as control latency.
        comparable = source_ns > 0 and abs(received_wall_ns-source_ns) <= 86_400_000_000_000
        source_age = (received_wall_ns-source_ns)/1e6 if comparable else None
        state_lock = getattr(self, "_command_state_lock", None) or nullcontext()
        with state_lock:
            metrics['received_total'] += 1
            metrics['last_received_monotonic_ns'] = started[0]
            metrics['last_received_source_stamp_ns'] = source_ns
            metrics['last_received_wall_ns'] = received_wall_ns
            metrics['last_receive_source_age_comparable'] = comparable
            metrics['source_age_incomparable_total'] += not comparable
            metrics['last_receive_source_age_ms'] = source_age
            previous_max = metrics['max_receive_source_age_ms']
            if source_age is not None:
                metrics['max_receive_source_age_ms'] = source_age if previous_max is None else max(previous_max, source_age)
                metrics['_source_ages'].append((started[0], source_age))
        try:
            rejected = RobotArmTeleopNode._forward_generic_command(self, message)
            if rejected is not None:
                with state_lock:
                    metrics['rejected'][rejected] += 1
        except Exception:
            with state_lock:
                metrics['callback_errors'] += 1
            raise
        finally:
            finished = _measure_clocks()
            with state_lock:
                _record_elapsed(metrics['callback'], finished[0]-started[0], finished[1]-started[1])

    def _forward_generic_command(self, message: JointState) -> str | None:
        state_lock = getattr(self, "_command_state_lock", None) or nullcontext()
        with state_lock:
            if getattr(self, "intervention", None) and self.intervention.active:
                return 'intervention_active'
            if self.control_source != "vr":
                return 'source_not_vr'
            if self.source_feedback_pending:
                return 'source_feedback_pending'
            if self.backend == "motion":
                return 'motion_backend'  # Shared RTC output goes directly to the selected boundary.
            if len(message.name) != len(message.position):
                return 'length_mismatch'
            if not all(math.isfinite(float(value)) for value in message.position):
                return 'nonfinite_position'
            measured_hold = self.backend == "v23"
            if measured_hold:
                stamp = message.header.stamp
                stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                if stamp_ns <= 0 or not -50_000_000 <= self.get_clock().now().nanoseconds - stamp_ns <= 250_000_000:
                    return 'stale_solver_target'
            now = self._monotonic()
            self.generic_command_stamp = now
            self.generic_command_count += 1
            if not self.enabled:
                return 'disabled'
            if not self.hardware_ready:
                return 'hardware_not_ready'
            if self.homing:
                return 'homing'
            if not self._ensure_vr_feedback():
                return 'stale_feedback'
            if self.solver_rearm.blocked:
                stamp_ns = (
                    int(message.header.stamp.sec) * 1_000_000_000
                    + int(message.header.stamp.nanosec)
                )
                if (self.hardware_ready and message.header.frame_id != "solver_clutch_hold"
                        and self.solver_rearm.observe_solver_output(stamp_ns)):
                    self.get_logger().info(
                        "fresh post-reset IK output received; release and press right Grip to resume"
                    )
            merged = dict(zip(message.name, (float(value) for value in message.position)))
            if measured_hold:
                manual_sides = self._manual_arm_sides(now)
                if self.stop_reason or not manual_sides:
                    return 'measured_arm_hold'
                # An independently tracked arm keeps its normal IK. Its untracked
                # partner holds measured angles on the shared dual-arm command.
                held_feedback_ns = None
                for side, arm in self.arms.items():
                    if side not in manual_sides:
                        held_feedback_ns = self.joint_state_source_ns
                        if not all(name in self.joint_state for name in arm.joint_names):
                            return 'stale_feedback'
                        merged.update((name, self.joint_state[name]) for name in arm.joint_names)
            arms_active = (
                not self.solver_rearm.blocked
                and any(self.arms[side].active for side in ("right", "left"))
            )
            body_active = self.body.active
            if not arms_active:
                for arm in self.arms.values():
                    for name in arm.joint_names:
                        merged[name] = float(
                            self.last_command.get(
                                name, self.joint_state.get(name, self.initial_joints.get(name, 0.0))
                            )
                        )
            merged.update(self.generic_aux_command)
            if not body_active:
                for name in self.body.joint_names:
                    merged.pop(name, None)
        if arms_active or body_active:
            if not self._collision_command_allowed(merged, now):
                return 'collision'
        output = JointState()
        output.header = message.header
        output.name = list(merged)
        output.position = [merged[name] for name in output.name]
        with (state_lock if measured_hold else nullcontext()):
            if measured_hold:
                age_ns = self.get_clock().now().nanoseconds - stamp_ns
                if not -50_000_000 <= age_ns <= 250_000_000:
                    return 'stale_solver_target'
                now = self._monotonic()
                if held_feedback_ns is not None and not self._hold_sample_fresh(held_feedback_ns):
                    return 'stale_feedback'
                if not self._ordinary_vr_arm_output_allowed() or self._manual_arm_sides(now) != manual_sides:
                    return 'measured_arm_hold'
                if stamp_ns <= self._manual_solver_stamp_ns:
                    return 'measured_arm_hold'
                if stamp_ns <= self._last_arm_output_stamp_ns:
                    # A recovering solver can arrive just behind a feedback hold.
                    # Let its next fresh sample overtake that stamp without ever
                    # publishing a command out of order or extending stale input.
                    if age_ns <= MEASURED_ARM_HOLD_MAX_AGE_NS:
                        self._manual_solver_stamp_ns = stamp_ns
                        self._manual_solver_seen = now
                    return 'measured_arm_hold'
            metrics = getattr(self, 'generic_command_pipeline', None)
            if metrics is None:
                self.command_pub.publish(output)
            else:
                started = _measure_clocks()
                try:
                    self.command_pub.publish(output)
                except Exception:
                    with state_lock:
                        metrics['publish_errors'] += 1
                    raise
                finally:
                    finished = _measure_clocks()
                    with state_lock:
                        _record_elapsed(metrics['publish'], finished[0]-started[0], finished[1]-started[1])
                with state_lock:
                    previous = metrics['last_published_monotonic_ns']
                    if previous:
                        gap = (started[0]-previous)/1e6
                        metrics['last_publication_gap_ms'] = gap
                        metrics['max_publication_gap_ms'] = max(metrics['max_publication_gap_ms'], gap)
                        metrics['_publication_gaps'].append((started[0], gap))
                    metrics['published_total'] += 1
                    metrics['last_published_monotonic_ns'] = started[0]
                    metrics['last_published_source_stamp_ns'] = (
                        int(message.header.stamp.sec)*1_000_000_000 + int(message.header.stamp.nanosec))
            with state_lock:
                self.last_command.update(merged)
            if measured_hold:
                self._last_arm_output_stamp_ns = stamp_ns
                self._manual_solver_stamp_ns = stamp_ns
                self._manual_solver_seen = self._monotonic()

    def _stop_callback(self, message: Bool) -> None:
        if message.data:
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                self.enabled = False
                self.stop_reason = "emergency stop topic"
                self.waist_output_enabled = False
                self.waist_clutch_rearm_required = True
                for name in self.body.joint_names:
                    self.generic_aux_command.pop(name, None)
                self._release_all(send_base_zero=True)
            self.get_logger().error("Teleop disabled by emergency stop")

    def _enabled_callback(self, message: Bool) -> None:
        if getattr(self, 'intervention', None) and self.intervention.active:
            return
        if message.data and not self.enabled:
            self._resume_teleop("teleoperation enabled by command topic")
        elif not message.data:
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                self.enabled = False
                self.stop_reason = "disabled by command topic"
                self.waist_output_enabled = False
                self.waist_clutch_rearm_required = True
                for name in self.body.joint_names:
                    self.generic_aux_command.pop(name, None)
                self._release_all(send_base_zero=True)
            self.get_logger().info("Teleop disabled by command topic")

    def _enable_service(self, _request: Trigger.Request, response: Trigger.Response):
        if getattr(self, 'intervention', None) and self.intervention.active:
            response.success, response.message = False, 'intervention session owns enable and reference changes'
            return response
        self._resume_teleop("teleoperation enabled by service")
        response.success = True
        response.message = "teleop enabled; use left/right Grip clutches"
        return response

    def _disable_service(self, _request: Trigger.Request, response: Trigger.Response):
        if getattr(self, 'intervention', None) and self.intervention.active:
            response.success, response.message = False, 'use intervention pause or emergency stop'
            return response
        self.enabled = False
        self.stop_reason = "disabled by service"
        self._release_all(send_base_zero=True)
        response.success = True
        response.message = "teleop disabled"
        return response

    def _home_allowed(self) -> bool:
        return (self.control_source == "vr" and not self.source_feedback_pending
                and (not (getattr(self, "intervention", None) and self.intervention.active)
                     or self.intervention.can_home())
                and self._monotonic() - self.joint_state_stamp <= float(self.control["joint_state_timeout"])
                and all(name in self.joint_state for name in self._homing_joint_names()))

    def _home_service(self, _request: Trigger.Request, response: Trigger.Response):
        if getattr(self, "intervention", None) and self.intervention.active:
            response.success, response.message = False, "use the DAgger home button during takeover"
            return response
        if not self._home_allowed():
            response.success = False
            response.message = "home requires ordinary VR mode and fresh post-switch feedback"
            return response
        if self.backend == "motion":
            response.success = self._request_motion_home()
            response.message = "MoveJ home requested" if response.success else "enable VR and hardware before home"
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
            self.get_logger().warning("home ignored: ordinary VR mode and fresh post-switch feedback required")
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
        if getattr(self, 'intervention', None) and self.intervention.active:
            response.success, response.message = False, 'references are anchored by the next Grip transaction'
            return response
        self._release_all(send_base_zero=True)
        response.success = True
        response.message = "references cleared; release both Grip controls"
        return response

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
        if discard_pending_hold:
            self.idle_holds.pending = None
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
        self.body.active = False
        self.body.reference_head = None
        self.neck_reference_head = None
        self.base_yaw_alignment_offset = 0.0
        self.body.reference_torso = None
        self.body.reference_target_link = None
        self.body.target_head_local = None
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

    def _home_gesture_triggered(self, now: float) -> bool:
        if not all(self._input_fresh(self.arms[side], now) for side in ("left", "right")):
            return False
        axis = int(self.control.get("home_gesture_axis", 2))
        left_x = self._axis(self.arms["left"], axis)
        right_x = self._axis(self.arms["right"], axis)
        threshold = float(self.control.get("home_gesture_threshold", 0.8))
        release = float(self.control.get("home_gesture_release_threshold", 0.35))
        if self.home_gesture_latched:
            if abs(left_x) <= release and abs(right_x) <= release:
                self.home_gesture_latched = False
            return False
        if sticks_outward(left_x, right_x, threshold):
            self.home_gesture_latched = True
            return True
        return False

    def _homing_joint_names(self) -> list[str]:
        configured = self.control.get("home_joint_names")
        if configured is not None:
            return list(configured)
        return ordered_homing_joint_names(
            self.arms["right"].joint_names,
            self.arms["left"].joint_names,
            self.body.joint_names,
        ) + self.neck_joint_names

    def _begin_joint_home_trajectory(self) -> None:
        now = self._monotonic()
        self.homing_velocity = dict.fromkeys(self._homing_joint_names(), 0.0)
        self.homing_last_time = now
        self.homing_target_reached_time = None
        self.homing_start_time = now

    def _check_initial_homing(self) -> None:
        if self.initial_homing_done:
            return
        if self.backend == "motion":
            # Enabling hardware never implicitly starts a MoveJ.
            self.initial_homing_done = True
            return
        if not self.control.get("home_on_start", True):
            self.initial_homing_done = True
            return
        homing_names = self._homing_joint_names()
        if not homing_names or not all(name in self.joint_state for name in homing_names):
            return
        tolerance = float(self.control.get("home_tolerance", 0.08))
        needs_homing = any(
            abs(self.joint_state[name] - self.initial_joints.get(name, 0.0)) > tolerance
            for name in homing_names
        )
        self.initial_homing_done = True
        if needs_homing:
            self.get_logger().info(
                "joint feedback deviates from initial_joints on startup; triggering initial homing"
            )
            if self.backend in {"generic", "v23"}:
                self._set_generic_home_targets()
            else:
                self._start_homing()

    def _start_homing(self) -> None:
        self._release_all(send_base_zero=True)
        self.base_zero_pending = False
        for name in self._homing_joint_names():
            if name in self.joint_state:
                self.last_command[name] = self.joint_state[name]
        self.homing = True
        self._begin_joint_home_trajectory()
        self.get_logger().info(
            "both sticks outward: homing "
            f"{', '.join(self._homing_joint_names())} to initial_joints"
        )

    def _update_homing(self, command: dict[str, float]) -> None:
        names = self._homing_joint_names()
        target = np.asarray([self.initial_joints[name] for name in names], dtype=float)
        previous = np.asarray(
            [self.last_command.get(name, self.joint_state.get(name, self.initial_joints[name])) for name in names],
            dtype=float,
        )
        now = self._monotonic()
        nominal_dt = 1.0 / float(self.control["rate_hz"])
        dt = min(0.05, max(0.001, now - self.homing_last_time))
        if not self.homing_velocity or set(self.homing_velocity) != set(names):
            self.homing_velocity = dict.fromkeys(names, 0.0)
            dt = nominal_dt
        self.homing_last_time = now
        maximum_velocity = float(self.control["home_joint_velocity"])
        maximum_acceleration = float(
            self.control.get("home_joint_acceleration", 2.0 * maximum_velocity)
        )
        next_values = previous.copy()
        for index, name in enumerate(names):
            error = target[index] - previous[index]
            old_velocity = float(self.homing_velocity.get(name, 0.0))
            # Start discrete braking one acceleration step before the
            # continuous stopping-distance boundary, so the final sample can
            # reach zero velocity without snapping.
            stopping_velocity = max(
                0.0,
                math.sqrt(max(0.0, 2.0 * maximum_acceleration * abs(error)))
                - maximum_acceleration * dt,
            )
            desired_velocity = math.copysign(
                min(maximum_velocity, stopping_velocity), error
            ) if error else 0.0
            velocity_delta = float(np.clip(
                desired_velocity - old_velocity,
                -maximum_acceleration * dt,
                maximum_acceleration * dt,
            ))
            new_velocity = old_velocity + velocity_delta
            step = 0.5 * (old_velocity + new_velocity) * dt
            settled_distance = 0.5 * maximum_acceleration * dt * dt
            if (not error or abs(step) >= abs(error) or step * error < 0.0
                    or (abs(error) <= settled_distance
                        and abs(old_velocity) <= maximum_acceleration * dt)):
                next_values[index] = target[index]
                new_velocity = 0.0
            else:
                next_values[index] = previous[index] + step
            self.homing_velocity[name] = new_velocity
        with (getattr(self, "_command_state_lock", None) or nullcontext()):
            for name, value in zip(names, next_values):
                command[name] = float(value)
                if name in self.body.joint_names or name in self.neck_joint_names:
                    self.generic_aux_command[name] = float(value)

        feedback_error = max(
            abs(self.joint_state.get(name, self.initial_joints[name]) - self.initial_joints[name]) for name in names
        )
        reached = np.max(np.abs(next_values - target)) <= 1e-9 and all(
            abs(self.homing_velocity[name]) <= 1e-9 for name in names
        )
        if reached and self.homing_target_reached_time is None:
            self.homing_target_reached_time = now
        feedback_close = feedback_error <= float(self.control.get("home_tolerance", 0.08))
        feedback_requirement_met = feedback_close or (
            self.homing_target_reached_time is not None
            and now - self.homing_target_reached_time
            >= float(self.control.get("home_feedback_timeout", 2.0))
        )
        if reached and feedback_requirement_met:
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                for name, value in zip(names, target):
                    command[name] = float(value)
                    if name in self.body.joint_names or name in self.neck_joint_names:
                        self.generic_aux_command[name] = float(value)
                self.homing = False
            self.homing_velocity.clear()
            for name in names:
                bullet.resetJointState(
                    self.robot_id,
                    self.joint_by_name[name],
                    self.initial_joints[name],
                    physicsClientId=self.physics_client,
                )
            for arm in self.arms.values():
                arm.target_local = self._relative_pose(
                    self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
                )
                arm.reference_local_ee = arm.target_local
                arm.active = False
            self.body.target_base = self._relative_pose(
                self._root_pose(), self._link_pose(self.body.torso_index)
            )
            self.body.active = False
            self.body.reference_head = None
            self.neck_reference_head = None
            self.base_yaw_alignment_offset = 0.0
            self.body.reference_torso = None
            self.body.reference_target_link = None
            self.body.target_head_local = None
            if self.external_ik:
                self.solver_rearm.homing_complete()
            self.get_logger().info(
                f"{self.backend} controller homing complete: {', '.join(names)}"
            )

    def _input_fresh(self, arm: ArmRuntime, now: float) -> bool:
        fresh = arm.joy is not None and now - arm.joy_stamp <= float(self.control["input_timeout"])
        if not fresh:
            arm.clutch_latched = False
            arm.predictor.reset()
        return fresh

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
        if getattr(self, "_clutch_solver_held", False) or getattr(self, "_clutch_resume_pending", False):
            self.solver_clutch_pub.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id="clear"))
        self._clutch_solver_held = False
        self._clutch_resume_pending = False

    def _update_solver_clutch(self, requested: bool, *, input_fresh: bool) -> None:
        if self.backend != "v23" or not self.control.get("clutch_reset_on_release", False):
            return
        if not requested and (any(a.active for a in self.arms.values()) or self._clutch_resume_pending):
            # Freeze only the arm integrators. Body/waist retain their own control.
            with self._command_state_lock:
                for arm in self.arms.values():
                    self._release_arm(arm)
                self.solver_rearm.start_homing()  # Block until an actual new press.
                if input_fresh:
                    self.solver_rearm.observe_clutch(False)
                self._clutch_solver_held = True
                self._clutch_resume_pending = False
            self.solver_clutch_pub.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id="hold"))
            self.get_logger().info("right Grip released: arm integrators held; awaiting new press and feedback reset")
        elif (requested and self._clutch_solver_held and self.solver_rearm.release_observed
                and self._complete_feedback_fresh()):
            # These targets must match the fresh measured anchor, not the pre-release pose.
            for arm in self.arms.values():
                arm.target_local = self._relative_pose(self._link_pose(arm.base_index), self._link_pose(arm.ee_index))
                arm.predictor.reset()
            with self._command_state_lock:
                self.solver_rearm.homing_complete()
                self.solver_rearm.observe_feedback()
                cutoff = int(self.get_clock().now().nanoseconds)
                self.solver_rearm.reset_published(cutoff)
                self._last_solver_reset_retry_ns = cutoff
                self._clutch_solver_held = False
                self._clutch_resume_pending = True
            self.solver_clutch_pub.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id="resume"))
            self.get_logger().info("right Grip re-pressed: awaiting fresh arm feedback, reset ACK and new IK output")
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

    def _sync_model(self) -> None:
        with (getattr(self, "_model_lock", None) or nullcontext()):
            _reset_model_joint_states(self)

    def _initialize_collision_safety(self) -> None:
        collision_links = {
            index
            for index in set(self.parent_by_link) | {-1}
            if bullet.getCollisionShapeData(
                self.robot_id, index, physicsClientId=self.physics_client
            )
        }
        right_root = self.generic_task_base_indices["right"]
        left_root = self.generic_task_base_indices["left"]
        _, _, self.collision_pairs = build_protected_pairs(
            collision_links,
            self.parent_by_link,
            right_root,
            left_root,
            int(self.control.get("collision_ignore_graph_distance", 2)),
            check_intra_arm=self.collision_check_intra_arm,
            check_inter_arm=self.collision_check_inter_arm,
            check_arm_body=self.collision_check_arm_body,
        )
        self.collision_links = {
            index for pair in self.collision_pairs for index in pair
        }
        aabbs = {
            index: bullet.getAABB(
                self.robot_id, index, physicsClientId=self.physics_client
            )
            for index in self.collision_links
        }
        adjusted = 0
        for pair in self.collision_pairs:
            home_distance = None
            if aabb_distance(aabbs[pair[0]], aabbs[pair[1]]) <= (
                self.collision_min_distance
            ):
                points = bullet.getClosestPoints(
                    self.robot_id,
                    self.robot_id,
                    self.collision_min_distance,
                    linkIndexA=pair[0],
                    linkIndexB=pair[1],
                    physicsClientId=self.physics_client,
                )
                if points:
                    home_distance = min(float(point[8]) for point in points)
            clearance = calibrated_clearance(
                self.collision_min_distance,
                home_distance,
                self.collision_home_tolerance,
            )
            self.collision_clearances[pair] = clearance
            if clearance < self.collision_min_distance:
                adjusted += 1
        self.get_logger().info(
            "collision avoidance ready: "
            f"{len(self.collision_pairs)} protected pairs, "
            f"minimum_distance={self.collision_min_distance:.3f} m, "
            f"home_adjusted_pairs={adjusted}, "
            f"intra_arm={self.collision_check_intra_arm}, "
            f"inter_arm={self.collision_check_inter_arm}, "
            f"arm_body={self.collision_check_arm_body}"
        )

    def _collision_for_command(
        self, command: dict[str, float]
    ) -> tuple[str, str, float, float] | None:
        if not self.collision_enabled or not self.collision_pairs:
            return None
        previous: list[tuple[int, float]] = []
        updated: set[int] = set()
        with (getattr(self, "_model_lock", None) or nullcontext()):
            try:
                for name, value in command.items():
                    index = self.joint_by_name.get(name)
                    if index is None or index not in self.dof_by_joint or index in updated:
                        continue
                    previous.append(
                        (
                            index,
                            float(
                                bullet.getJointState(
                                    self.robot_id,
                                    index,
                                    physicsClientId=self.physics_client,
                                )[0]
                            ),
                        )
                    )
                    updated.add(index)
                    bullet.resetJointState(
                        self.robot_id,
                        index,
                        float(value),
                        physicsClientId=self.physics_client,
                    )

                aabbs = {
                    index: bullet.getAABB(
                        self.robot_id, index, physicsClientId=self.physics_client
                    )
                    for index in self.collision_links
                }
                closest: tuple[str, str, float, float] | None = None
                for pair in self.collision_pairs:
                    clearance = self.collision_clearances[pair]
                    if aabb_distance(aabbs[pair[0]], aabbs[pair[1]]) > clearance:
                        continue
                    points = bullet.getClosestPoints(
                        self.robot_id,
                        self.robot_id,
                        clearance,
                        linkIndexA=pair[0],
                        linkIndexB=pair[1],
                        physicsClientId=self.physics_client,
                    )
                    if not points:
                        continue
                    distance = min(float(point[8]) for point in points)
                    if distance >= clearance:
                        continue
                    candidate = (
                        self.link_name_by_index[pair[0]],
                        self.link_name_by_index[pair[1]],
                        distance,
                        clearance,
                    )
                    if closest is None or distance - clearance < closest[2] - closest[3]:
                        closest = candidate
                return closest
            finally:
                for index, value in previous:
                    bullet.resetJointState(
                        self.robot_id,
                        index,
                        value,
                        physicsClientId=self.physics_client,
                    )

    def _block_colliding_command(
        self,
        collision: tuple[str, str, float, float],
        now: float,
        *,
        escape_mode: bool = False,
    ) -> None:
        first, second, distance, clearance = collision
        self.collision_blocked = True
        self.collision_pair = f"{first}<->{second}"
        self.collision_distance = distance
        self.collision_rejections += 1
        self.collision_escape_mode = escape_mode
        if self.collision_latch_until_release and not escape_mode:
            self.collision_wait_right_release |= self.homing or any(
                arm.active for arm in self.arms.values()
            )
            self.collision_wait_left_release |= self.body.active
        if self.homing and self.external_ik:
            self.solver_rearm.homing_complete()
        self.homing = False
        if not escape_mode:
            self._release_all(send_base_zero=False)
        if now - self.last_collision_reset >= 0.2:
            self.solver_reset_pub.publish(Bool(data=True))
            self.last_collision_reset = now
        if now - self.last_collision_log >= 1.0:
            if escape_mode:
                self.get_logger().warning(
                    "arm feedback is inside the protected zone: "
                    f"{self.collision_pair}, distance={distance:.4f} m, "
                    f"required={clearance:.4f} m; only commands that increase "
                    "clearance are allowed"
                )
            else:
                self.get_logger().warning(
                    "collision avoidance blocked arm command: "
                    f"{self.collision_pair}, distance={distance:.4f} m, "
                    f"required={clearance:.4f} m; holding last safe command, "
                    "release the active Grip once to resume"
                )
            self.last_collision_log = now

    def _collision_command_allowed(
        self, command: dict[str, float], now: float
    ) -> bool:
        candidate = self._collision_for_command(command)
        if candidate is None:
            self._clear_collision_block()
            return True

        current = (
            self._collision_for_command(self.joint_state)
            if self.joint_state
            else None
        )
        if improves_collision_clearance(
            current,
            candidate,
            self.collision_escape_epsilon,
        ):
            self.collision_blocked = False
            self.collision_escape_mode = True
            self.collision_pair = f"{candidate[0]}<->{candidate[1]}"
            self.collision_distance = candidate[2]
            self.collision_wait_right_release = False
            self.collision_wait_left_release = False
            return True

        self._block_colliding_command(
            candidate,
            now,
            escape_mode=current is not None,
        )
        return False

    def _clear_collision_block(self) -> None:
        self.collision_blocked = False
        self.collision_pair = ""
        self.collision_distance = math.inf
        self.collision_escape_mode = False
        self.collision_wait_right_release = False
        self.collision_wait_left_release = False

    def _apply_collision_latch(
        self, base_requested: bool, arms_requested: bool
    ) -> tuple[bool, bool]:
        if self.collision_escape_mode:
            return base_requested, arms_requested
        if not self.collision_blocked or not self.collision_latch_until_release:
            return base_requested, arms_requested

        if self.collision_wait_right_release and not arms_requested:
            self.collision_wait_right_release = False
        if self.collision_wait_left_release and not base_requested:
            self.collision_wait_left_release = False

        if not (
            self.collision_wait_right_release or self.collision_wait_left_release
        ):
            self._clear_collision_block()
            self.get_logger().info(
                "collision hold cleared after Grip release; teleop can re-engage"
            )
            return base_requested, arms_requested

        if self.collision_wait_right_release:
            arms_requested = False
        if self.collision_wait_left_release:
            base_requested = False
        return base_requested, arms_requested

    def _set_group(self, indices: list[int], values: np.ndarray) -> None:
        for index, value in zip(indices, values):
            bullet.resetJointState(
                self.robot_id,
                index,
                float(value),
                physicsClientId=self.physics_client,
            )

    def _link_pose(self, index: int) -> tuple[np.ndarray, np.ndarray]:
        if index == -1:
            # PyBullet's base pose is the inertial frame; task frames refer to
            # the URDF root link, which may have a nonzero inertial offset.
            position, orientation = self._root_pose()
            dynamics = bullet.getDynamicsInfo(
                self.robot_id, -1, physicsClientId=self.physics_client
            )
            inverse = bullet.invertTransform(dynamics[3], dynamics[4])
            link = bullet.multiplyTransforms(position, orientation, *inverse)
            return np.asarray(link[0], dtype=float), np.asarray(link[1], dtype=float)
        state = bullet.getLinkState(
            self.robot_id,
            index,
            computeForwardKinematics=True,
            physicsClientId=self.physics_client,
        )
        return np.asarray(state[4], dtype=float), np.asarray(state[5], dtype=float)

    def _root_pose(self) -> tuple[np.ndarray, np.ndarray]:
        position, orientation = bullet.getBasePositionAndOrientation(
            self.robot_id, physicsClientId=self.physics_client
        )
        return np.asarray(position, dtype=float), np.asarray(orientation, dtype=float)


    def _relative_pose(
        self, parent: tuple[np.ndarray, np.ndarray], child: tuple[np.ndarray, np.ndarray]
    ) -> tuple[np.ndarray, np.ndarray]:
        inverse = bullet.invertTransform(parent[0], parent[1])
        result = bullet.multiplyTransforms(inverse[0], inverse[1], child[0], child[1])
        return np.asarray(result[0]), np.asarray(result[1])

    def _world_pose(
        self, parent: tuple[np.ndarray, np.ndarray], local: tuple[np.ndarray, np.ndarray]
    ) -> tuple[np.ndarray, np.ndarray]:
        result = bullet.multiplyTransforms(parent[0], parent[1], local[0], local[1])
        return np.asarray(result[0]), np.asarray(result[1])

    def _all_dof_positions(self) -> list[float]:
        return [
            float(
                bullet.getJointState(
                    self.robot_id, index, physicsClientId=self.physics_client
                )[0]
            )
            for index in self.dof_joint_indices
        ]

    def _jacobian(self, link_index: int) -> tuple[np.ndarray, np.ndarray]:
        value = bullet.calculateJacobian(
            self.robot_id,
            link_index,
            [0.0, 0.0, 0.0],
            self._all_dof_positions(),
            self.zeros,
            self.zeros,
            physicsClientId=self.physics_client,
        )
        return np.asarray(value[0], dtype=float), np.asarray(value[1], dtype=float)

    def _evaluate_arm_candidate(
        self,
        arm: ArmRuntime,
        target_position: np.ndarray,
        target_orientation: np.ndarray,
        joints: np.ndarray,
        reference: np.ndarray,
        seed_name: str,
        damping: float,
    ) -> IkCandidate:
        q = np.clip(np.asarray(joints, dtype=float), arm.lower, arm.upper)
        self._set_group(arm.joint_indices, q)
        current_position, current_orientation = self._link_pose(arm.ee_index)
        position_error = float(np.linalg.norm(target_position - current_position))
        rotation_error = float(
            np.linalg.norm(orientation_error(target_orientation, current_orientation))
        )
        if not bool(self.control["orientation_enabled"]):
            rotation_error = 0.0
        position_tolerance = float(self.control["ik_position_tolerance"])
        orientation_tolerance = float(self.control["ik_orientation_tolerance"])
        span = arm.upper - arm.lower
        normalized_margin = np.minimum(
            (q - arm.lower) / span, (arm.upper - q) / span
        )
        minimum_margin = float(np.min(normalized_margin))
        transition = float(np.linalg.norm((q - reference) / span))
        preferred_margin = float(self.control["ik_reseed_limit_margin"])
        limit_cost = float(
            np.sum(np.maximum(preferred_margin - normalized_margin, 0.0) ** 2)
        )
        arm_home = np.asarray(
            [self.initial_joints.get(name, 0.0) for name in arm.joint_names],
            dtype=float,
        )
        home_distance = float(np.linalg.norm((q - arm_home) / span))
        candidate_home_weight = float(
            self.control.get("ik_candidate_home_weight", 0.5)
        )
        score = (
            transition
            + candidate_home_weight * home_distance
            + float(self.control.get("ik_solution_limit_weight", 4.0)) * limit_cost
        )
        return IkCandidate(
            q,
            position_error,
            rotation_error,
            position_error <= position_tolerance
            and rotation_error <= orientation_tolerance,
            position_error <= position_tolerance
            and rotation_error <= orientation_tolerance,
            minimum_margin,
            damping,
            seed_name,
            score,
        )

    def _solve_arm_seed(
        self,
        arm: ArmRuntime,
        target_position: np.ndarray,
        target_orientation: np.ndarray,
        seed: np.ndarray,
        reference: np.ndarray,
        seed_name: str,
    ) -> IkCandidate:
        q = np.clip(np.asarray(seed, dtype=float), arm.lower, arm.upper)
        minimum_damping = float(self.control["ik_damping_min"])
        maximum_damping = float(self.control["ik_damping_max"])
        singularity_threshold = float(self.control["ik_singularity_threshold"])
        max_update = float(self.control["ik_max_update"])
        orientation_enabled = bool(self.control["orientation_enabled"])
        orientation_weight = float(self.control["orientation_weight"])
        position_tolerance = float(self.control["ik_position_tolerance"])
        orientation_tolerance = float(self.control["ik_orientation_tolerance"])
        limit_margin = float(self.control["ik_limit_margin"])
        limit_gain = float(self.control["ik_limit_avoidance_gain"])
        posture_gain = float(self.control["ik_posture_gain"])
        best = self._evaluate_arm_candidate(
            arm,
            target_position,
            target_orientation,
            q,
            reference,
            seed_name,
            minimum_damping,
        )
        largest_damping = minimum_damping
        for _ in range(int(self.control["ik_iterations"])):
            self._set_group(arm.joint_indices, q)
            current_position, current_orientation = self._link_pose(arm.ee_index)
            position_delta = target_position - current_position
            rotation_delta = orientation_error(target_orientation, current_orientation)
            position_norm = float(np.linalg.norm(position_delta))
            orientation_norm = (
                float(np.linalg.norm(rotation_delta)) if orientation_enabled else 0.0
            )
            if (
                position_norm <= position_tolerance
                and orientation_norm <= orientation_tolerance
            ):
                break
            error = np.concatenate(
                [
                    position_delta,
                    rotation_delta * orientation_weight
                    if orientation_enabled
                    else np.zeros(3),
                ]
            )
            linear, angular = self._jacobian(arm.ee_index)
            matrix = np.vstack(
                [
                    linear[:, arm.dof_indices],
                    angular[:, arm.dof_indices] * orientation_weight,
                ]
            )
            singular_values = np.linalg.svd(matrix, compute_uv=False)
            damping = adaptive_damping(
                float(np.min(singular_values)),
                minimum_damping,
                maximum_damping,
                singularity_threshold,
            )
            largest_damping = max(largest_damping, damping)
            regularized = matrix @ matrix.T + np.eye(6) * damping * damping
            solved_error = np.linalg.solve(regularized, error)
            pseudo_inverse = matrix.T @ np.linalg.solve(regularized, np.eye(6))
            update = matrix.T @ solved_error
            nullspace = np.eye(len(q)) - pseudo_inverse @ matrix
            avoidance = joint_limit_avoidance(
                q, arm.lower, arm.upper, limit_margin
            )
            arm_home = np.asarray(
                [self.initial_joints.get(name, 0.0) for name in arm.joint_names],
                dtype=float,
            )
            home_weight = float(self.control.get("ik_home_posture_weight", 0.8))
            posture_home = arm_home - q
            posture_prev = reference - q
            posture = posture_home * home_weight + posture_prev * (1.0 - home_weight)
            update += nullspace @ (
                avoidance * limit_gain + posture * posture_gain
            )
            norm = float(np.linalg.norm(update))
            if norm > max_update:
                update *= max_update / norm
            q = np.clip(q + update, arm.lower, arm.upper)
            candidate = self._evaluate_arm_candidate(
                arm,
                target_position,
                target_orientation,
                q,
                reference,
                seed_name,
                largest_damping,
            )
            candidate_error = (
                candidate.position_error / position_tolerance
                + candidate.orientation_error / orientation_tolerance
            )
            best_error = (
                best.position_error / position_tolerance
                + best.orientation_error / orientation_tolerance
            )
            if candidate.converged or candidate_error < best_error:
                best = candidate
            if candidate.converged:
                break
        return best

    def _solve_arm_ik(
        self,
        arm: ArmRuntime,
        target_position: np.ndarray,
        target_orientation: np.ndarray,
        previous: np.ndarray,
    ) -> IkCandidate:
        reference = np.clip(np.asarray(previous, dtype=float), arm.lower, arm.upper)
        now = self._monotonic()
        if (
            arm.recovery_solution is None
            and arm.ik_rejections > 0
            and now - arm.last_ik_attempt < float(
                self.control["ik_failure_retry_interval"]
            )
        ):
            held = self._evaluate_arm_candidate(
                arm,
                target_position,
                target_orientation,
                reference,
                reference,
                "hold_last_valid",
                max(arm.ik_damping, float(self.control["ik_damping_min"])),
            )
            held.converged = False
            held.accepted = False
            return held
        arm.last_ik_attempt = now
        primary = self._solve_arm_seed(
            arm,
            target_position,
            target_orientation,
            reference,
            reference,
            "previous",
        )
        preferred_margin = float(self.control["ik_reseed_limit_margin"])
        candidates = [primary]
        if arm.recovery_solution is not None:
            candidates.append(
                self._evaluate_arm_candidate(
                    arm,
                    target_position,
                    target_orientation,
                    arm.recovery_solution,
                    reference,
                    f"recovery_{arm.recovery_seed}",
                    max(primary.damping, arm.ik_damping),
                )
            )
        needs_reseed = (
            not primary.converged
            or primary.minimum_limit_margin < preferred_margin
        )
        target_changed_since_reseed = (
            arm.reseed_target_position is None
            or arm.reseed_target_orientation is None
            or float(np.linalg.norm(target_position - arm.reseed_target_position))
            >= float(self.control["ik_reseed_target_position_delta"])
            or float(
                np.linalg.norm(
                    orientation_error(
                        target_orientation, arm.reseed_target_orientation
                    )
                )
            )
            >= float(self.control["ik_reseed_target_orientation_delta"])
        )
        reseed_due = target_changed_since_reseed and now - arm.last_reseed_attempt >= float(
            self.control["ik_reseed_interval"]
        )
        if needs_reseed and reseed_due:
            arm.last_reseed_attempt = now
            arm.reseed_target_position = target_position.copy()
            arm.reseed_target_orientation = target_orientation.copy()
            feedback = np.asarray(
                [self.joint_state[name] for name in arm.joint_names], dtype=float
            )
            home = np.asarray(
                [self.initial_joints[name] for name in arm.joint_names], dtype=float
            )
            perturbation = float(self.control["ik_reseed_perturbation"])
            branch_positive = reference.copy()
            branch_negative = reference.copy()
            branch_positive[[0, 2, 3]] += np.asarray(
                [perturbation, -perturbation, 0.5 * perturbation]
            )
            branch_negative[[0, 2, 3]] -= np.asarray(
                [perturbation, -perturbation, 0.5 * perturbation]
            )
            seed_options = (
                ("feedback", feedback),
                ("home_blend", 0.5 * (reference + home)),
                ("home", home),
                ("branch_positive", branch_positive),
                ("branch_negative", branch_negative),
            )
            for seed_name, seed in seed_options:
                if any(
                    np.linalg.norm(np.asarray(seed) - candidate.joints) < 1e-6
                    for candidate in candidates
                ):
                    continue
                candidates.append(
                    self._solve_arm_seed(
                        arm,
                        target_position,
                        target_orientation,
                        seed,
                        reference,
                        seed_name,
                    )
                )
        held = self._evaluate_arm_candidate(
            arm,
            target_position,
            target_orientation,
            reference,
            reference,
            "hold_last_valid",
            max(candidate.damping for candidate in candidates),
        )
        held.converged = bool(held.converged)

        # The hardware controller solves a velocity-level tracking problem every
        # 10 ms.  Requiring an absolute pose solution to be fully converged in a
        # single tick turns normal tracking lag into a permanent rejection: the
        # target keeps moving while the last command is held.  Evaluate the
        # velocity-limited *next command* instead.  A partial solution is safe to
        # publish when it measurably reduces the normalized task error; genuine
        # failures still fall through to hold_last_valid.
        max_step = float(self.control["max_joint_velocity"]) / float(
            self.control["rate_hz"]
        )
        position_tolerance = float(self.control["ik_position_tolerance"])
        orientation_tolerance = float(self.control["ik_orientation_tolerance"])

        def task_error(candidate: IkCandidate) -> float:
            return math.hypot(
                candidate.position_error / position_tolerance,
                candidate.orientation_error / orientation_tolerance,
            )

        held_error = task_error(held)
        minimum_ratio = float(self.control.get("ik_min_progress_ratio", 0.001))
        minimum_absolute = float(
            self.control.get("ik_min_progress_absolute", 0.0001)
        )
        required_progress = max(minimum_absolute, held_error * minimum_ratio)
        safe_steps: list[tuple[IkCandidate, IkCandidate, bool]] = []
        for candidate in candidates:
            limited_joints = clamp_step(
                candidate.joints,
                reference,
                arm.lower,
                arm.upper,
                max_step,
            )
            step = limited_joints - reference
            step_norm = float(np.linalg.norm(step))
            max_norm_step = float(
                self.control.get(
                    "max_joint_velocity_norm", self.control["max_joint_velocity"]
                )
            ) / float(self.control["rate_hz"])
            if step_norm > max_norm_step:
                limited_joints = reference + step * (max_norm_step / step_norm)
            limited = self._evaluate_arm_candidate(
                arm,
                target_position,
                target_orientation,
                limited_joints,
                reference,
                candidate.seed_name,
                candidate.damping,
            )
            progress = held_error - task_error(limited)
            candidate_progress = held_error - task_error(candidate)
            escape_progress = max(
                required_progress,
                held_error
                * float(
                    self.control.get("ik_reseed_escape_progress_ratio", 0.05)
                ),
            )
            escape_regression = float(
                self.control.get("ik_reseed_escape_max_regression", 0.25)
            )
            reseed_escape = bool(
                candidate.seed_name not in {"previous", "feedback"}
                and candidate_progress >= escape_progress
                and task_error(limited) <= held_error + escape_regression
            )
            limited.accepted = bool(
                limited.converged
                or (
                    np.all(np.isfinite(limited.joints))
                    and (progress >= required_progress or reseed_escape)
                )
            )
            if limited.accepted:
                # Prefer actual tracking progress first.  The transition/limit
                # score remains a deterministic tie-breaker between IK branches.
                limited.score = task_error(limited) + 1e-3 * candidate.score
                safe_steps.append((limited, candidate, reseed_escape))

        if safe_steps:
            def continuity_rank(item: tuple[IkCandidate, IkCandidate, bool]):
                seed_name = item[1].seed_name
                rank = (
                    0
                    if seed_name == "previous"
                    else 1
                    if seed_name.startswith("recovery_")
                    else 2
                )
                return rank, item[0].score

            selected, full_candidate, _used_escape = min(
                safe_steps, key=continuity_rank
            )
            if full_candidate.seed_name == "previous":
                # A local DLS step can be temporarily better than the cached
                # nonlinear branch.  Keep that branch available until the task
                # is actually reached, otherwise the arm stalls again as soon
                # as the local Jacobian loses the axial direction.
                if selected.converged:
                    arm.recovery_solution = None
                    arm.recovery_seed = ""
            elif full_candidate.seed_name.startswith("recovery_"):
                if selected.converged:
                    arm.recovery_solution = None
                    arm.recovery_seed = ""
            elif not selected.converged:
                # Follow the selected nonlinear branch at the control rate.  The
                # expensive multi-seed search only refreshes this waypoint at
                # ik_reseed_interval, matching the hardware split between its
                # optimizer (sol_q) and smooth joint controller.
                arm.recovery_solution = full_candidate.joints.copy()
                arm.recovery_seed = full_candidate.seed_name
            self._set_group(arm.joint_indices, selected.joints)
            return selected

        arm.recovery_solution = None
        arm.recovery_seed = ""
        held.converged = False
        held.accepted = False
        self._set_group(arm.joint_indices, reference)
        return held

    def _solve_waist(
        self,
        target_position: np.ndarray,
        target_orientation: np.ndarray,
        seed: np.ndarray,
    ) -> np.ndarray:
        body = self.body
        q = np.clip(np.asarray(seed, dtype=float), body.lower, body.upper)
        q_home = np.array(
            [self.initial_joints.get(name, 0.0) for name in body.joint_names],
            dtype=float,
        )
        pitch_axis = np.asarray(self.body_config["pitch_axis_world"], dtype=float)
        pitch_axis /= np.linalg.norm(pitch_axis)
        damping = float(self.body_config["ik_damping"])
        posture_gain = float(self.body_config.get("ik_posture_gain", 0.5))
        # PyBullet Jacobians are expressed in the base frame; FK errors below
        # are world-frame quantities. Rotate both linear and angular rows.
        base_rotation = np.asarray(
            bullet.getMatrixFromQuaternion(self._root_pose()[1]), dtype=float
        ).reshape(3, 3)
        fwd_axis = base_rotation[:, 0]
        up_axis = np.array([0.0, 0.0, 1.0])
        ik_mode = str(
            self.body_config.get(
                "ik_mode",
                "2dof" if bool(self.body_config.get("unconstrained", False)) else "2dof",
            )
        )
        link_index = (
            body.target_link_index
            if body.target_link_index is not None
            else body.torso_index
        )

        for _ in range(int(self.body_config["ik_iterations"])):
            self._set_group(body.joint_indices, q)
            position, orientation = self._link_pose(link_index)
            rotation_delta = orientation_error(target_orientation, orientation)
            linear, angular = self._jacobian(link_index)
            linear_world = (base_rotation @ linear)[:, body.dof_indices]
            angular_world = (base_rotation @ angular)[:, body.dof_indices]

            if ik_mode == "3dof":
                fwd_error = float(fwd_axis @ (target_position - position))
                height_error = float(up_axis @ (target_position - position))
                pitch_error = float(pitch_axis @ rotation_delta)
                if (
                    abs(fwd_error) < 0.002
                    and abs(height_error) < 0.002
                    and abs(pitch_error) < 0.002
                ):
                    break
                fwd_weight = float(self.body_config.get("ik_forward_weight", 0.5))
                error = np.array([fwd_error * fwd_weight, height_error, pitch_error], dtype=float)
                matrix = np.vstack(
                    [
                        (fwd_axis @ linear_world).reshape(1, -1) * fwd_weight,
                        (up_axis @ linear_world).reshape(1, -1),
                        (pitch_axis @ angular_world).reshape(1, -1),
                    ]
                )
                if posture_gain > 0.0:
                    posture = q_home - q
                    reg = matrix.T @ matrix + (damping * damping + posture_gain) * np.eye(3)
                    update = np.linalg.solve(reg, matrix.T @ error + posture_gain * posture)
                else:
                    update = matrix.T @ np.linalg.solve(
                        matrix @ matrix.T + np.eye(3) * damping * damping, error
                    )
            elif ik_mode == "2dof":
                height_error = float(target_position[2] - position[2])
                pitch_error = float(pitch_axis @ rotation_delta)
                error = np.array([height_error, pitch_error], dtype=float)
                if abs(height_error) < 0.002 and abs(pitch_error) < 0.002:
                    break
                matrix = np.vstack(
                    [
                        linear_world[2:3, :],
                        (pitch_axis @ angular_world).reshape(1, -1),
                    ]
                )
                update = matrix.T @ np.linalg.solve(
                    matrix @ matrix.T + np.eye(2) * damping * damping, error
                )
                reg = matrix @ matrix.T + np.eye(2) * damping * damping
                pseudo_inverse = matrix.T @ np.linalg.solve(reg, np.eye(2))
                update = pseudo_inverse @ error
                if posture_gain > 0.0:
                    nullspace = np.eye(len(q)) - pseudo_inverse @ matrix
                    posture = q_home - q
                    update += nullspace @ (posture * posture_gain)
            else:
                error = np.r_[target_position - position, float(pitch_axis @ rotation_delta)]
                if np.linalg.norm(error) < 0.002:
                    break
                matrix = np.vstack(
                    [
                        linear_world,
                        (pitch_axis @ angular_world).reshape(1, -1),
                    ]
                )
                update = matrix.T @ np.linalg.solve(
                    matrix @ matrix.T + np.eye(4) * damping * damping, error
                )
            norm = float(np.linalg.norm(update))
            max_update = float(self.body_config["ik_max_update"])
            if norm > max_update:
                update *= max_update / norm
            q = np.clip(q + update, body.lower, body.upper)
        self._set_group(body.joint_indices, q)
        position, orientation = self._link_pose(link_index)
        body.forward_error = abs(float(fwd_axis @ (target_position - position)))
        body.lift_error = abs(float(target_position[2] - position[2]))
        body.pitch_error = abs(float(pitch_axis @ orientation_error(target_orientation, orientation)))
        return q

    @staticmethod
    def _yaw(quaternion: np.ndarray) -> float:
        x, y, z, w = quaternion
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    @staticmethod
    def _wrap_angle(value: float) -> float:
        return (value + math.pi) % (2.0 * math.pi) - math.pi

    def _engage_body(self) -> None:
        body = self.body
        body.active = True
        body.reference_head = body.head_pose
        body.smoothed_head_pose = body.head_pose
        target_link_idx = (
            body.target_link_index
            if body.target_link_index is not None
            else body.torso_index
        )
        body.reference_target_link = self._relative_pose(
            self._root_pose(), self._link_pose(target_link_idx)
        )
        body.reference_torso = self._link_pose(body.torso_index)
        body.last_solution = np.asarray(
            [self.joint_state[name] for name in body.joint_names], dtype=float
        )
        self.get_logger().info("left clutch engaged: base + waist")

    def _update_body(self, command: dict[str, float]) -> None:
        self._update_body_target()
        body = self.body
        assert body.target_base is not None
        target_position, target_orientation = self._world_pose(
            self._root_pose(), body.target_base
        )
        solution = self._solve_waist(
            target_position, target_orientation, body.last_solution
        )
        previous = np.asarray(
            [self.last_command.get(name, self.joint_state[name]) for name in body.joint_names]
        )
        solution = clamp_step(
            solution,
            previous,
            body.lower,
            body.upper,
            float(self.body_config["max_joint_velocity"])
            / float(self.control["rate_hz"]),
        )
        body.last_solution = solution
        self._set_group(body.joint_indices, solution)
        for name, value in zip(body.joint_names, solution):
            command[name] = float(value)

    def _update_body_target(self) -> None:
        """Update the body task without solving joints in the VR adapter."""
        body = self.body
        assert body.head_pose is not None
        assert body.reference_head is not None
        assert body.reference_torso is not None

        pos_deadband = float(self.body_config.get("target_position_deadband", 0.0))
        orn_deadband = float(self.body_config.get("target_orientation_deadband", 0.0))
        filter_alpha = float(self.body_config.get("target_filter_alpha", 1.0))
        if body.smoothed_head_pose is None:
            body.smoothed_head_pose = body.head_pose
        elif pos_deadband > 0.0 or orn_deadband > 0.0 or filter_alpha < 1.0:
            body.smoothed_head_pose = stabilize_pose(
                *body.head_pose,
                *body.smoothed_head_pose,
                pos_deadband,
                orn_deadband,
                filter_alpha,
            )
        else:
            body.smoothed_head_pose = body.head_pose

        effective_head = body.smoothed_head_pose

        if bool(self.body_config.get("unconstrained", False)):
            axis_mapping = self.body_config.get(
                "head_axis_mapping",
                self.control.get("head_axis_mapping", self.control["axis_mapping"]),
            )
            ref_target = (
                body.reference_target_link
                if body.reference_target_link is not None
                else self._relative_pose(
                    self._root_pose(), self._link_pose(body.torso_index)
                )
            )
            target_head_local = relative_target(
                *effective_head,
                *body.reference_head,
                *ref_target,
                axis_mapping,
                position_scale=float(self.body_config.get("head_position_scale", 1.0)),
                max_displacement=float(self.body_config.get("head_max_displacement", 0.0)),
                orientation_enabled=bool(self.body_config.get("head_orientation_enabled", True)),
            )
            body.target_base = target_head_local
            body.target_head_local = target_head_local
            return

        delta_height = float(
            effective_head[0][int(self.body_config["head_height_axis"])]
            - body.reference_head[0][int(self.body_config["head_height_axis"])]
        )
        pitch_source = str(self.body_config.get("pitch_source", "auto"))
        if pitch_source == "orientation":
            delta_pitch = mapped_relative_pitch(
                effective_head[1],
                body.reference_head[1],
                self.control.get(
                    "head_axis_mapping", self.control["axis_mapping"]
                ),
            )
        elif pitch_source == "position":
            delta_pitch = float(
                effective_head[0][int(self.body_config["head_pitch_position_axis"])]
                - body.reference_head[0][int(self.body_config["head_pitch_position_axis"])]
            )
        elif pitch_source == "combined":
            ori_pitch = mapped_relative_pitch(
                effective_head[1],
                body.reference_head[1],
                self.control.get(
                    "head_axis_mapping", self.control["axis_mapping"]
                ),
            )
            pos_axis = int(self.body_config.get("head_pitch_position_axis", 2))
            pos_delta = float(effective_head[0][pos_axis] - body.reference_head[0][pos_axis])
            delta_pitch = ori_pitch + pos_delta * float(self.body_config.get("pitch_pos_gain", 1.0))
        else:  # "auto"
            ori_pitch = mapped_relative_pitch(
                effective_head[1],
                body.reference_head[1],
                self.control.get(
                    "head_axis_mapping", self.control["axis_mapping"]
                ),
            )
            if abs(ori_pitch) > 1e-4:
                delta_pitch = ori_pitch
            elif "head_pitch_position_axis" in self.body_config:
                delta_pitch = float(
                    effective_head[0][int(self.body_config.get("head_pitch_position_axis", 2))]
                    - body.reference_head[0][int(self.body_config.get("head_pitch_position_axis", 2))]
                )
            else:
                delta_pitch = 0.0
        head_forward_axis = int(
            self.body_config.get(
                "head_forward_axis", self.body_config.get("head_pitch_position_axis", 2)
            )
        )
        delta_forward = float(
            effective_head[0][head_forward_axis]
            - body.reference_head[0][head_forward_axis]
        )
        lift = (
            delta_height
            * float(self.body_config.get("height_direction", 1.0))
            * float(self.body_config["height_scale"])
        )
        max_height = float(self.body_config.get("max_height_delta", 0.18))
        if max_height > 0.0:
            lift = float(np.clip(lift, -max_height, max_height))

        pitch = (
            delta_pitch
            * float(self.body_config.get("pitch_direction", 1.0))
            * float(self.body_config["pitch_scale"])
        )
        max_pitch = float(self.body_config.get("max_pitch_delta", 0.35))
        if max_pitch > 0.0:
            pitch = float(np.clip(pitch, -max_pitch, max_pitch))

        forward = (
            delta_forward
            * float(self.body_config.get("forward_direction", 1.0))
            * float(self.body_config.get("forward_scale", 0.0))
        )
        max_fwd = float(self.body_config.get("max_forward_delta", 0.15))
        if max_fwd > 0.0:
            forward = float(np.clip(forward, -max_fwd, max_fwd))

        if "forward_axis_world" in self.body_config:
            forward_axis = np.asarray(self.body_config["forward_axis_world"], dtype=float)
        else:
            base_rotation = np.asarray(
                bullet.getMatrixFromQuaternion(self._root_pose()[1]), dtype=float
            ).reshape(3, 3)
            forward_axis = base_rotation[:, 0]
        norm = float(np.linalg.norm(forward_axis))
        if norm > 1e-6:
            forward_axis = forward_axis / norm

        target_position = np.array(body.reference_torso[0], dtype=float, copy=True)
        target_position += forward_axis * forward
        target_position[2] += lift
        target_orientation = quaternion_multiply(
            quaternion_from_axis_angle(self.body_config["pitch_axis_world"], pitch),
            body.reference_torso[1],
        )
        body.target_base = self._relative_pose(
            self._root_pose(), (target_position, target_orientation)
        )
        head_link = self.body_config.get("visualization_head_link")
        if head_link in self.link_by_name:
            actual_world = self._link_pose(self.link_by_name[head_link])
            head_in_torso = self._relative_pose(
                self._link_pose(body.torso_index), actual_world
            )
            body.target_head_local = self._world_pose(body.target_base, head_in_torso)
        else:
            body.target_head_local = body.target_base

    def _camera_heading_yaw(self) -> float:
        if not bool(self.body_config.get("camera_heading_relative_base", True)):
            return 0.0
        # Translation and yaw assist must use the same headset-to-chassis map.
        # The neck's FK uses joint/optical-axis conventions and can have the
        # opposite yaw sign; it is not the headset's movement reference.
        velocity_mode = getattr(self, "head_base_mode", "pose") == "yaw_velocity"
        reference = (self.head_velocity_reference if velocity_mode else
                     self.neck_reference_head or self.body.reference_head)
        if velocity_mode and reference is None:
            return 0.0
        if self.body.head_pose is not None and reference is not None:
            if self._monotonic() - self.body.head_stamp > float(self.control["pose_timeout"]):
                return 0.0
            head_yaw = mapped_relative_yaw(
                self.body.head_pose[1], reference[1],
                self.control.get("head_axis_mapping", self.control["axis_mapping"]),
            )
            return self._wrap_angle(
                (head_yaw - self.base_yaw_alignment_offset)
                * float(self.body_config.get("yaw_direction", 1.0))
            )
        link_name = self.body_config.get("camera_link", "camera_head")
        if link_name in self.link_by_name:
            cam_idx = self.link_by_name[link_name]
            cam_world = self._link_pose(cam_idx)
            root_world = self._root_pose()
            cam_in_base = self._relative_pose(root_world, cam_world)
            rot = np.asarray(
                bullet.getMatrixFromQuaternion(cam_in_base[1]), dtype=float
            ).reshape(3, 3)
            # Optical forward axis of camera_head is [0, 0, 1] in camera frame
            opt_forward = rot @ np.array([0.0, 0.0, 1.0], dtype=float)
            if opt_forward[0] ** 2 + opt_forward[1] ** 2 >= 1e-4:
                yaw = float(math.atan2(opt_forward[1], opt_forward[0]))
                return 0.0 if abs(yaw) < 1e-4 else yaw

        yaw_joint = self.body_config.get("neck_yaw_joint", "head_1")
        if yaw_joint in self.last_command:
            return float(self.last_command[yaw_joint])
        if yaw_joint in self.joint_state:
            return float(self.joint_state[yaw_joint])
        return 0.0

    def _update_neck_joints(self, command: dict[str, float], now: float) -> None:
        if not self.neck_enabled or not self.neck_joint_names:
            return
        body = self.body
        if body.head_pose is None:
            return
        if now - body.head_stamp > float(self.control["pose_timeout"]):
            return

        ref_pose = self.neck_reference_head or body.reference_head
        if ref_pose is None:
            return

        raw_relative_yaw = self._wrap_angle(
            mapped_relative_yaw(
                body.head_pose[1],
                ref_pose[1],
                self.control.get("head_axis_mapping", self.control["axis_mapping"]),
            )
        )
        # Neck targets follow only headset motion relative to its reference.
        # Chassis alignment remains part of base following, never neck feedback.
        relative_yaw = raw_relative_yaw
        relative_pitch = mapped_relative_pitch(
            body.head_pose[1],
            ref_pose[1],
            self.control.get("head_axis_mapping", self.control["axis_mapping"]),
        )

        yaw_joint = self.body_config.get("neck_yaw_joint", "head_1")
        pitch_joint = self.body_config.get("neck_pitch_joint", "head_2")

        yaw_scale = float(self.body_config.get("neck_yaw_scale", 1.0))
        pitch_scale = float(self.body_config.get("neck_pitch_scale", 1.0))
        yaw_dir = float(self.body_config.get("neck_yaw_direction", 1.0))
        pitch_dir = float(self.body_config.get("neck_pitch_direction", 1.0))

        max_yaw = float(self.body_config.get("neck_max_yaw", 1.57))
        max_pitch = float(self.body_config.get("neck_max_pitch", 0.8))

        target_yaw = float(np.clip(relative_yaw * yaw_scale * yaw_dir, -max_yaw, max_yaw))
        target_pitch = float(np.clip(relative_pitch * pitch_scale * pitch_dir, -max_pitch, max_pitch))

        dt = 1.0 / float(self.control["rate_hz"])
        max_v = float(self.body_config.get("neck_max_velocity", 1.5))
        max_step = max_v * dt

        targets = {yaw_joint: target_yaw, pitch_joint: target_pitch}
        for name in self.neck_joint_names:
            if name not in targets:
                continue
            prev_val = float(
                self.last_command.get(
                    name,
                    self.joint_state.get(name, self.initial_joints.get(name, 0.0)),
                )
            )
            step = float(np.clip(targets[name] - prev_val, -max_step, max_step))
            cmd_val = prev_val + step
            command[name] = cmd_val
            self.last_command[name] = cmd_val
            joint_idx = self.joint_by_name.get(name)
            if joint_idx is not None:
                bullet.resetJointState(
                    self.robot_id,
                    joint_idx,
                    cmd_val,
                    physicsClientId=self.physics_client,
                )

    def _left_stick_active(self) -> bool:
        left = self.arms["left"]
        if left.joy is None:
            return False
        axes = left.joy.axes
        x_index = int(self.body_config.get("stick_x_axis", 2))
        y_index = int(self.body_config.get("stick_y_axis", 3))
        deadzone = float(self.body_config.get("stick_deadzone", 0.08))
        x_val = axes[x_index] if len(axes) > x_index else 0.0
        y_val = axes[y_index] if len(axes) > y_index else 0.0
        return abs(float(x_val)) > deadzone or abs(float(y_val)) > deadzone

    def _right_stick_yaw_active(self) -> bool:
        right = self.arms["right"]
        if right.joy is None:
            return False
        axes = right.joy.axes
        yaw_axis = int(self.body_config.get("right_stick_yaw_axis", 2))
        if len(axes) <= yaw_axis:
            return False
        deadzone = float(
            self.body_config.get(
                "right_stick_yaw_deadzone",
                self.body_config.get("stick_deadzone", 0.08),
            )
        )
        return abs(float(axes[yaw_axis])) > deadzone

    def _compute_user_base_velocity(
        self, now: float, left_clutch_active: bool = False
    ) -> tuple[float, float, float]:
        left = self.arms["left"]
        right = self.arms["right"]
        left_input_fresh = self._input_fresh(left, now)
        right_input_fresh = self._input_fresh(right, now)

        forward, lateral = 0.0, 0.0
        allow_left_stick = left_clutch_active or bool(
            self.body_config.get("left_stick_independent_base", True)
        )
        if left_input_fresh and allow_left_stick and left.joy is not None:
            axes = left.joy.axes
            x_index = int(self.body_config.get("stick_x_axis", 2))
            y_index = int(self.body_config.get("stick_y_axis", 3))
            stick_x = axes[x_index] if len(axes) > x_index else 0.0
            stick_y = axes[y_index] if len(axes) > y_index else 0.0
            forward, lateral = joystick_base_velocity(
                stick_x,
                stick_y,
                float(self.body_config.get("stick_deadzone", 0.08)),
                float(self.body_config.get("max_linear_velocity", 0.35)),
                float(self.body_config.get("max_lateral_velocity", 0.25)),
                float(self.body_config.get("stick_forward_direction", 1.0)),
                float(self.body_config.get("stick_lateral_direction", -1.0)),
            )

        stick_yaw = 0.0
        if (
            bool(self.body_config.get("right_stick_yaw_enabled", True))
            and right_input_fresh
            and right.joy is not None
        ):
            r_axes = right.joy.axes
            yaw_axis = int(self.body_config.get("right_stick_yaw_axis", 2))
            if len(r_axes) > yaw_axis:
                r_deadzone = float(
                    self.body_config.get(
                        "right_stick_yaw_deadzone",
                        self.body_config.get("stick_deadzone", 0.08),
                    )
                )
                r_direction = float(
                    self.body_config.get("right_stick_yaw_direction", -1.0)
                )
                max_ang = float(
                    self.body_config.get("max_angular_velocity", 0.45)
                )
                stick_yaw = joystick_yaw_velocity(
                    r_axes[yaw_axis],
                    r_deadzone,
                    max_ang,
                    r_direction,
                )

        return (forward, lateral, stick_yaw)

    def _compute_head_orientation_velocity(
        self,
        now: float,
        *,
        forward_velocity: float = 0.0,
        lateral_velocity: float = 0.0,
        track_head_yaw: bool = True,
    ) -> float:
        if not track_head_yaw:
            return 0.0
        if not bool(self.body_config.get("head_orientation_assist_enabled", True)):
            return 0.0

        velocity_mode = getattr(self, "head_base_mode", "pose") == "yaw_velocity"
        align_on_move_only = not velocity_mode and bool(
            self.body_config.get("head_orientation_align_on_move_only", True)
        )
        move_threshold = float(
            self.body_config.get("head_orientation_move_threshold", 0.02)
        )
        linear_speed = math.hypot(forward_velocity, lateral_velocity)
        if align_on_move_only and linear_speed <= move_threshold:
            return 0.0

        body = self.body
        ref_head = (self.head_velocity_reference if velocity_mode else
                    self.neck_reference_head or body.reference_head)
        if body.head_pose is None or ref_head is None:
            return 0.0
        if now - body.head_stamp > float(self.control["pose_timeout"]):
            return 0.0

        raw_relative_yaw = self._wrap_angle(
            mapped_relative_yaw(
                body.head_pose[1],
                ref_head[1],
                self.control.get(
                    "head_axis_mapping", self.control["axis_mapping"]
                ),
            )
        )
        relative_yaw = self._wrap_angle(
            raw_relative_yaw - self.base_yaw_alignment_offset
        )

        deadzone_deg = float(self.body_config.get("head_yaw_deadzone_deg", 3.0))
        active_deg = float(self.body_config.get("head_yaw_active_deg", 25.0))
        slow_gain = float(self.body_config.get("head_yaw_slow_gain", 0.50))
        fast_gain = float(self.body_config.get("head_yaw_fast_gain", 0.90))
        slow_max_vel = float(self.body_config.get("head_yaw_slow_max_vel", 0.20))
        max_angular_velocity = float(
            self.body_config.get("max_angular_velocity", 0.45)
        )
        if velocity_mode:
            max_angular_velocity = min(max_angular_velocity, self.head_velocity_max_angular)
        yaw_direction = float(self.body_config.get("yaw_direction", 1.0))

        return head_yaw_orientation_velocity(
            relative_yaw=relative_yaw,
            deadzone_rad=math.radians(deadzone_deg),
            active_threshold_rad=math.radians(active_deg),
            slow_gain=slow_gain,
            fast_gain=fast_gain,
            slow_max_velocity=slow_max_vel,
            max_angular_velocity=max_angular_velocity,
            yaw_direction=yaw_direction,
        )

    def _compute_hands_reach_assist_velocity(self, now: float) -> tuple[float, float]:
        if not bool(self.body_config.get("reach_assist_enabled", True)):
            return (0.0, 0.0)

        cam_yaw = self._camera_heading_yaw()
        hand_offsets: list[tuple[float, float]] = []
        for side in ("left", "right"):
            arm = self.arms[side]
            if not arm.active:
                continue
            if arm.target_local is None or arm.reference_local_ee is None:
                continue
            if now - arm.pose_stamp > float(self.control["pose_timeout"]):
                continue

            pos = np.asarray(arm.target_local[0], dtype=float)
            ref = np.asarray(arm.reference_local_ee[0], dtype=float)
            dx = float(pos[0] - ref[0])
            dy = float(pos[1] - ref[1])
            dx_cam, dy_cam = project_displacement_to_heading_frame(dx, dy, cam_yaw)
            hand_offsets.append((dx_cam, dy_cam))

        if not hand_offsets:
            return (0.0, 0.0)

        return hands_reach_assist_velocity(
            hand_offsets=hand_offsets,
            deadzone_forward=float(self.body_config.get("reach_deadzone_forward", 0.08)),
            deadzone_backward=float(self.body_config.get("reach_deadzone_backward", 0.06)),
            deadzone_lateral=float(self.body_config.get("reach_deadzone_lateral", 0.06)),
            gain_forward=float(self.body_config.get("reach_gain_forward", 0.6)),
            gain_backward=float(self.body_config.get("reach_gain_backward", 0.5)),
            gain_lateral=float(self.body_config.get("reach_gain_lateral", 0.6)),
            max_linear_velocity=float(
                self.body_config.get("reach_max_linear_velocity", 0.20)
            ),
            max_lateral_velocity=float(
                self.body_config.get("reach_max_lateral_velocity", 0.18)
            ),
        )

    def _publish_head_planar_velocity(self, now: float, engaged: bool) -> None:
        follower = self.head_planar_follower
        manual = self._compute_user_base_velocity(now, left_clutch_active=engaged)
        if any(abs(v) > 1e-6 for v in manual):
            follower.reset()
            self.head_base_state = "manual_stick"
            forward, lateral, yaw = manual
        elif (not engaged or self.body.head_pose is None or
              now - self.body.head_stamp > float(self.control["pose_timeout"])):
            follower.reset()
            self.head_base_state = "idle" if not engaged else "waiting_head_pose"
            self._stop_base_if_pending()
            return
        else:
            self.head_base_state = "planar_velocity_estimated"
            limits = (
                min(self.head_velocity_max_linear, float(self.body_config.get("max_linear_velocity", .35))),
                min(self.head_velocity_max_lateral, float(self.body_config.get("max_lateral_velocity", .25))),
                min(self.head_velocity_max_angular, float(self.body_config.get("max_angular_velocity", .45))),
            )
            yaw, forward, lateral = follower.update_velocity(
                self.body.head_pose, now, limits, float(self.control["pose_timeout"]))
        if max(abs(yaw), abs(forward), abs(lateral)) > 1e-4:
            if self.body_config.get("base_command_mode", "velocity") == "delta":
                period = 1. / float(self.control["rate_hz"])
                yaw, forward, lateral = yaw * period, forward * period, lateral * period
            self.base_pub.publish(Float64MultiArray(data=[yaw, forward, lateral]))
            self.base_zero_pending = True
        else:
            self._stop_base_if_pending()

    def _publish_base_command(
        self,
        now: float,
        *,
        track_head_yaw: bool = True,
        left_clutch_active: bool = False,
    ) -> None:
        if getattr(self, "head_planar_follower", None) is not None:
            self._publish_head_planar_velocity(now, left_clutch_active and track_head_yaw)
            return
        if getattr(self, "head_base_follower", None) is not None:
            forward, lateral, _ = self._compute_user_base_velocity(
                now, left_clutch_active=left_clutch_active
            )
            if abs(forward) > 1e-6 or abs(lateral) > 1e-6:
                # Manual translation owns the base while the left stick is held.
                # Discard the pose target so releasing it cannot pull us back.
                self.head_base_follower.reset()
                self.head_base_state = "manual_stick"
                # Joystick mapping already produces command-frame velocities.
                # The headset displacement offset must not rotate these again.
                if self.body_config.get("base_command_mode", "velocity") == "delta":
                    dt = 1.0 / float(self.control["rate_hz"])
                    forward, lateral = forward * dt, lateral * dt
                self.base_pub.publish(Float64MultiArray(data=[0.0, forward, lateral]))
                self.base_zero_pending = True
            else:
                self._publish_head_base_pose(now, left_clutch_active)
            return
        velocity_mode = getattr(self, "head_base_mode", "pose") == "yaw_velocity"
        if velocity_mode:
            head_fresh = (self.body.head_pose is not None and
                          now - self.body.head_stamp <= float(self.control["pose_timeout"]))
            if not left_clutch_active or not head_fresh or not track_head_yaw:
                self.head_velocity_reference = None
                self.last_head_velocity_time = None
                self.base_yaw_alignment_offset = 0.0
                self.head_base_state = "idle" if not left_clutch_active else "waiting_head_pose"
                track_head_yaw = False
            elif self.head_velocity_reference is None:
                # Reference only the new clutch press; never reuse an old neck zero.
                self.head_velocity_reference = self.body.head_pose
                self.base_yaw_alignment_offset = 0.0
                self.last_head_velocity_time = now
                self.head_base_state = "yaw_velocity"
        cmd_vel_user = self._compute_user_base_velocity(
            now, left_clutch_active=left_clutch_active
        )
        cmd_vel_assist = self._compute_hands_reach_assist_velocity(now)

        alpha_reach = float(self.body_config.get("reach_assist_alpha", 1.0))
        fwd_intent = cmd_vel_user[0] + alpha_reach * cmd_vel_assist[0]
        lat_intent = cmd_vel_user[1] + alpha_reach * cmd_vel_assist[1]

        cmd_vel_head = self._compute_head_orientation_velocity(
            now,
            forward_velocity=fwd_intent,
            lateral_velocity=lat_intent,
            track_head_yaw=track_head_yaw,
        )

        alpha_reach = float(self.body_config.get("reach_assist_alpha", 1.0))
        alpha_head = float(self.body_config.get("head_orientation_alpha", 1.0))
        max_linear = float(self.body_config.get("max_linear_velocity", 0.35))
        max_lateral = float(self.body_config.get("max_lateral_velocity", 0.25))
        max_angular = float(self.body_config.get("max_angular_velocity", 0.45))
        if velocity_mode:
            max_angular = min(max_angular, self.head_velocity_max_angular)

        yaw, forward, lateral = blend_three_layer_base_velocity(
            cmd_vel_user=cmd_vel_user,
            cmd_vel_assist=cmd_vel_assist,
            cmd_vel_head=cmd_vel_head,
            alpha_reach=alpha_reach,
            alpha_head=alpha_head,
            max_linear_velocity=max_linear,
            max_lateral_velocity=max_lateral,
            max_angular_velocity=max_angular,
        )

        dt = 1.0 / float(self.control["rate_hz"])
        if velocity_mode:
            dt = (min(max(now - self.last_head_velocity_time, 0.0), float(self.control["pose_timeout"]))
                  if self.last_head_velocity_time is not None else 0.0)
            self.last_head_velocity_time = now if self.head_velocity_reference is not None else None
        if abs(yaw) > 1e-4:
            # Command-integrated alignment is only an estimate, never measured odometry.
            # Store it in mapped-head coordinates, not chassis coordinates.
            self.base_yaw_alignment_offset = self._wrap_angle(
                self.base_yaw_alignment_offset
                + yaw * dt * float(self.body_config.get("yaw_direction", 1.0))
            )

        cam_yaw = self._camera_heading_yaw()
        forward, lateral = rotate_velocity_to_base_frame(forward, lateral, cam_yaw)

        is_moving = abs(yaw) > 1e-4 or abs(forward) > 1e-4 or abs(lateral) > 1e-4
        if is_moving:
            if self.body_config.get("base_command_mode", "delta") == "delta":
                period = 1.0 / float(self.control["rate_hz"])
                yaw, forward, lateral = yaw * period, forward * period, lateral * period
            self.base_pub.publish(Float64MultiArray(data=[yaw, forward, lateral]))
            self.base_zero_pending = True
        else:
            self._stop_base_if_pending()

    def _stop_base_if_pending(self) -> None:
        if self.base_zero_pending:
            self.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))
            self.base_zero_pending = False

    def _engage_arm(self, arm: ArmRuntime) -> None:
        arm.reference_axis_mapping = None
        if self.control.get("arm_reference_frame", "fixed") == "base_at_clutch":
            if self.body.head_pose is None or self._monotonic() - self.body.head_stamp > float(self.control["pose_timeout"]):
                arm.active = False
                return
            try:
                arm.reference_axis_mapping = clutch_base_axis_mapping(
                    self.control["axis_mapping"], self.body.head_pose[1],
                    self._root_pose()[1], self._link_pose(arm.base_index)[1],
                )
            except ValueError:
                arm.active = False
                return
        arm.active = True
        arm.predictor.reset()
        arm.reference_vr = arm.pose
        arm.target_local = self._relative_pose(
            self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
        )
        arm.reference_local_ee = arm.target_local
        arm.last_solution = np.asarray(
            [self.joint_state.get(name, self.initial_joints.get(name, 0.0)) for name in arm.joint_names], dtype=float
        )
        arm.ik_converged = True
        arm.ik_within_tolerance = True
        arm.ik_rejections = 0
        arm.ik_seed = "feedback"
        arm.last_ik_attempt = 0.0
        arm.last_reseed_attempt = 0.0
        arm.recovery_solution = None
        arm.recovery_seed = ""
        arm.reseed_target_position = None
        arm.reseed_target_orientation = None

    def _update_arm(self, arm: ArmRuntime, command: dict[str, float]) -> None:
        if not arm.active:
            return
        assert arm.pose is not None
        assert arm.reference_vr is not None
        assert arm.reference_local_ee is not None
        raw_target_local = relative_target(
            *arm.pose,
            *arm.reference_vr,
            *arm.reference_local_ee,
            arm.reference_axis_mapping if arm.reference_axis_mapping is not None else self.control["axis_mapping"],
            float(self.control["position_scale"]),
            float(self.control["max_displacement"]),
            bool(self.control["orientation_enabled"]),
        )
        rate_hz = float(self.control.get("rate_hz", 100.0))
        max_v = float(self.control.get("target_max_linear_velocity", 0.0))
        max_w = float(self.control.get("target_max_angular_velocity", 0.0))
        max_linear_step = (max_v / rate_hz) if max_v > 0.0 else None
        max_angular_step = (max_w / rate_hz) if max_w > 0.0 else None
        if arm.target_local is None:
            arm.target_local = raw_target_local
        else:
            arm.target_local = stabilize_pose(
                *raw_target_local,
                *arm.target_local,
                float(self.control.get("target_position_deadband", 0.0)),
                float(self.control.get("target_orientation_deadband", 0.0)),
                float(self.control.get("target_filter_alpha", 1.0)),
                max_linear_step=max_linear_step,
                max_angular_step=max_angular_step,
            )
        arm.target_world = self._world_pose(
            self._link_pose(arm.base_index), arm.target_local
        )
        previous = np.asarray(
            [self.last_command.get(name, self.joint_state[name]) for name in arm.joint_names]
        )
        result = self._solve_arm_ik(arm, *arm.target_world, previous)
        was_converged = arm.ik_converged
        arm.position_error = result.position_error
        arm.orientation_error = result.orientation_error
        arm.ik_converged = result.accepted
        arm.ik_within_tolerance = result.converged
        arm.ik_seed = result.seed_name
        arm.ik_damping = result.damping
        if not result.accepted:
            arm.ik_rejections += 1
            arm.ik_rejection_total += 1
            self._set_group(arm.joint_indices, previous)
            for name, value in zip(arm.joint_names, previous):
                command[name] = float(value)
            now = self._monotonic()
            if now - arm.last_ik_log >= 1.0:
                arm.last_ik_log = now
                self.get_logger().warning(
                    f"{arm.name} IK rejected; holding last valid command "
                    f"(position_error={result.position_error:.4f} m, "
                    f"orientation_error={result.orientation_error:.3f} rad, "
                    f"damping={result.damping:.3f})"
                )
            return

        if not was_converged:
            self.get_logger().info(
                f"{arm.name} IK recovered using {result.seed_name} seed"
            )
        arm.ik_rejections = 0
        # _solve_arm_ik has already evaluated and returned the velocity-limited
        # command.  Clamping it again is harmless but would hide solver mistakes,
        # so publish that exact validated step.
        solution = result.joints
        joint_deadband = float(self.control.get("command_joint_deadband", 0.0))
        solution = np.where(np.abs(solution - previous) <= joint_deadband, previous, solution)
        arm.last_solution = solution
        self._set_group(arm.joint_indices, solution)
        for name, value in zip(arm.joint_names, solution):
            command[name] = float(value)

    def _update_arm_target(self, arm: ArmRuntime) -> None:
        """Convert VR motion into the chest-relative task consumed by sol_q."""
        assert arm.pose is not None
        assert arm.reference_vr is not None
        assert arm.reference_local_ee is not None
        pose = arm.pose
        if self.control.get("pose_prediction_enabled", False):
            predicted = arm.predictor.predict(
                self._monotonic(), horizon=float(self.control.get("pose_prediction_horizon", 0.10))
            )
            if predicted is not None:
                pose = predicted
        raw_target_local = relative_target(
            *pose,
            *arm.reference_vr,
            *arm.reference_local_ee,
            arm.reference_axis_mapping if arm.reference_axis_mapping is not None else self.control["axis_mapping"],
            float(self.control["position_scale"]),
            float(self.control["max_displacement"]),
            bool(self.control["orientation_enabled"]),
        )
        rate_hz = float(self.control.get("rate_hz", 100.0))
        max_v = float(self.control.get("target_max_linear_velocity", 0.0))
        max_w = float(self.control.get("target_max_angular_velocity", 0.0))
        max_linear_step = (max_v / rate_hz) if max_v > 0.0 else None
        max_angular_step = (max_w / rate_hz) if max_w > 0.0 else None
        if arm.target_local is None:
            arm.target_local = raw_target_local
        else:
            arm.target_local = stabilize_pose(
                *raw_target_local,
                *arm.target_local,
                float(self.control.get("target_position_deadband", 0.0)),
                float(self.control.get("target_orientation_deadband", 0.0)),
                float(self.control.get("target_filter_alpha", 1.0)),
                max_linear_step=max_linear_step,
                max_angular_step=max_angular_step,
            )

    def _gripper_position(self, side: str, trigger: float) -> float:
        cfg = self.config['grippers'][side]
        previous = self.last_command.get(cfg['sim_joint'], self.joint_state.get(cfg['sim_joint'], 0.0))
        step = float(self.config['grippers']['max_velocity']) / float(self.control['rate_hz'])
        return float(np.clip(trigger * float(cfg['sim_closed_position']), previous-step, previous+step))

    def _update_grippers(self, command: dict[str, float], now: float) -> None:
        for side, controller in self.grip_controllers.items():
            cfg = self.config["grippers"][side]
            arm = self.arms[controller]
            axis = int(self.config["grippers"]["trigger_axis"])
            trigger = None
            joy = getattr(arm, "joy", None)
            if (self._input_fresh(arm, now) and arm.trigger_present and joy is not None
                    and 0 <= axis < len(joy.axes) and 0 <= joy.axes[axis] <= 1):
                trigger = float(joy.axes[axis])
            proof = ""
            if (getattr(self, "tag_right_grip", False) and side == "right" and trigger is not None
                    and grip_target(trigger, None, self.config["grippers"]) is not None):
                # Only a decisive current sample can authorize the hardware-domain transfer.
                # Cached/deadband targets remain valid only inside the control domain.
                proof = joy.header.frame_id
            motion_grip = self.motion_grips.get(side) if self.backend == "motion" else None
            if motion_grip or self.backend == "v23" and self.config["grippers"].get("logical_grip_targets"):
                if trigger is not None:
                    arm.grip_target = grip_target(trigger, arm.grip_target, self.config["grippers"])
                trigger = arm.grip_target
            if trigger is None:
                continue
            if motion_grip:
                finger = JointState(name=[motion_grip.name], position=[trigger])
                finger.header.stamp = self.get_clock().now().to_msg()
                self.finger_pubs[side].publish(finger)
                continue
            if self.config["grippers"].get("include_sim_joints", True):
                command[cfg['sim_joint']] = self._gripper_position(side, trigger)
            finger = JointState()
            finger.header.stamp = self.get_clock().now().to_msg()
            finger.header.frame_id = proof
            finger.name = list(cfg["finger_joint_names"])
            cached = getattr(self, "_gripper_open_closed", None)
            if cached is not None and side in cached:
                opened, closed = cached[side]
            else:
                opened = np.asarray(cfg["finger_open"], dtype=float)
                closed = np.asarray(cfg["finger_closed"], dtype=float)
            finger.position = (opened + trigger * (closed - opened)).tolist()
            binary_state_joint = cfg.get("binary_state_joint")
            if binary_state_joint:
                finger.name.append(str(binary_state_joint))
                finger.position.append(
                    binary_trigger_state(
                        trigger,
                        float(
                            self.config["grippers"].get(
                                "binary_trigger_threshold", 0.5
                            )
                        ),
                    )
                )
            self.finger_pubs[side].publish(finger)

    def _command_seed(self) -> dict[str, float] | None:
        required = self.arms["right"].joint_names + self.arms["left"].joint_names + self.body.joint_names
        if any(name not in self.joint_state for name in required):
            return None
        return {
            name: self.joint_state.get(
                name, self.last_command.get(name, self.initial_joints.get(name, 0.0))
            )
            for name in self.controlled_names
        }

    def _ensure_generic_targets(self) -> None:
        for arm in self.arms.values():
            if arm.target_local is None:
                arm.target_local = self._relative_pose(
                    self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
                )
        if self.body.target_base is None:
            self.body.target_base = self._relative_pose(
                self._root_pose(), self._link_pose(self.body.torso_index)
            )

    def _set_generic_home_targets(self) -> None:
        """Capture the configured arm and waist home as Cartesian tasks."""
        if self.backend == "motion":
            self._request_motion_home()
            return
        self._cancel_solver_clutch()
        self._release_all(send_base_zero=True)
        self.solver_rearm.start_homing()
        self.base_zero_pending = False
        for name in self._homing_joint_names():
            bullet.resetJointState(
                self.robot_id,
                self.joint_by_name[name],
                self.initial_joints[name],
                physicsClientId=self.physics_client,
            )
        for arm in self.arms.values():
            arm.target_local = self._relative_pose(
                self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
            )
            arm.reference_local_ee = arm.target_local
        self.body.target_base = self._relative_pose(
            self._root_pose(), self._link_pose(self.body.torso_index)
        )
        self._sync_model()
        self.body.active = False
        self.body.reference_head = None
        self.body.reference_torso = None
        self.body.reference_target_link = None
        self.body.target_head_local = None
        self.homing = True
        for name in self.controlled_names:
            if name in self.joint_state:
                self.last_command[name] = float(self.joint_state[name])
        self._begin_joint_home_trajectory()
        self.get_logger().info(
            f"homing triggered: {self.backend} controller moving "
            f"{', '.join(self._homing_joint_names())} to initial_joints"
        )
    def _request_motion_home(self) -> bool:
        if getattr(self, 'intervention', None) and self.intervention.active:
            return False
        if not self.enabled or not self.hardware_ready or self.stop_reason or self.homing:
            return False
        self._release_all(send_base_zero=True)
        self.solver_rearm.start_homing()
        self.homing = True
        self.motion_home_done = False
        self.homing_start_time = self._monotonic()
        stamp = self.get_clock().now()
        self.motion_home_request_ns = stamp.nanoseconds
        self.motion_home_pub.publish(Header(stamp=stamp.to_msg()))
        return True

    def _motion_home_result(self, message: String) -> None:
        try:
            result = json.loads(message.data)
            if result["request_ns"] != self.motion_home_request_ns or not self.homing:
                return
            self.motion_home_done = result["success"] is True
            if not self.motion_home_done:
                self.homing = False
                self.solver_rearm.homing_complete()
                self._release_all(send_base_zero=True)
                self.get_logger().warning("MoveJ home failed or canceled; release and re-engage Grip")
        except (ValueError, KeyError, TypeError):
            return

    def _shared_collision_status(self, message: String) -> None:
        try:
            status = json.loads(message.data)
            if status.get("blocked") and self.enabled:
                self._block_colliding_command(tuple(status["collision"]), self._monotonic(),
                                              escape_mode=bool(status.get("escape_mode")))
        except (ValueError, KeyError, TypeError):
            return

    def _publish_motion_aux(self) -> None:
        arm_names = {n for arm in self.arms.values() for n in arm.joint_names}
        # One coherent sample survives keep-last QoS. Optional simulated
        # grippers are included only when the current hardware state has them;
        # separate real finger topics are published independently.
        values = {n: q for n, q in self.generic_aux_command.items()
                  if n not in arm_names and n in self.joint_state}
        if values:
            msg = JointState(name=list(values), position=list(values.values()))
            msg.header.stamp = self.get_clock().now().to_msg()
            self.command_pub.publish(msg)

    def _motion_home_tick(self, now: float, feedback_fresh: bool) -> None:
        # Arms are owned exclusively by MoveJ. Existing auxiliary body home
        # remains independent of arm IK and goes through the common boundary.
        names = self.body.joint_names + self.neck_joint_names
        step = float(self.control["home_joint_velocity"]) / float(self.control["rate_hz"])
        for name in names:
            previous = self.last_command.get(name, self.joint_state.get(name, self.initial_joints[name]))
            value = previous + float(np.clip(self.initial_joints[name] - previous, -step, step))
            self.generic_aux_command[name] = self.last_command[name] = value
        self._publish_motion_aux()
        tolerance = float(self.control.get("home_tolerance", .08))
        if self.motion_home_done and feedback_fresh and all(
                abs(self.joint_state.get(n, math.inf) - self.initial_joints[n]) <= tolerance for n in names):
            self.homing = False
            self._release_all(send_base_zero=True)
            self.solver_rearm.homing_complete()
        self._publish_status(now, feedback_fresh)

    def _publish_generic_grippers(self, now: float) -> None:
        command: dict[str, float] = {}
        self._update_grippers(command, now)
        if command:
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                self.generic_aux_command.update(command)
                self.last_command.update(command)

    def _generic_control_tick(
        self, now: float, feedback_fresh: bool, command: dict[str, float] | None
    ) -> None:
        if not self.enabled or command is None:
            if self.homing:
                if self.backend == "motion":
                    self.motion_home_cancel_pub.publish(Bool(data=True))
                self.solver_rearm.homing_complete()
            # A missing waist sample can release the body controller while a
            # complete, fresh arm-only hold is waiting for the next tick.
            self._release_all(send_base_zero=self.base_zero_pending,
                              discard_pending_hold=not self.enabled or self.homing)
            self.homing = False
            self.base_zero_pending = False
            self._publish_status(now, feedback_fresh)
            return

        self._ensure_generic_targets()
        if self._home_gesture_triggered(now):
            self._set_generic_home_targets()
        if self.homing:
            if self.backend == "motion":
                self._motion_home_tick(now, feedback_fresh)
                return
            self._update_homing(command)
            command.update(self.generic_aux_command)
            if not self._collision_command_allowed(command, now):
                self._publish_status(now, feedback_fresh)
                return
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = self._homing_joint_names()
            message.position = [
                float(command.get(name, self.last_command.get(name, 0.0)))
                for name in message.name
            ]
            self.command_pub.publish(message)
            self.last_command.update(command)
            self._publish_target_poses()
            self._publish_generic_grippers(now)
            self._publish_status(now, feedback_fresh)
            return

        left_input_fresh = self._input_fresh(self.arms["left"], now)
        right_input_fresh = self._input_fresh(self.arms["right"], now)
        left_base_requested = left_input_fresh and self._clutch_pressed(
            self.arms["left"]
        )
        waist_active = self._update_waist_clutch(now)
        left_stick_active = (
            left_input_fresh
            and bool(self.body_config.get("left_stick_independent_base", True))
            and self._left_stick_active()
        )
        right_stick_active = (
            right_input_fresh
            and bool(self.body_config.get("right_stick_yaw_enabled", True))
            and self._right_stick_yaw_active()
        )
        arms_requested = right_input_fresh and self._clutch_pressed(
            self.arms["right"]
        )
        self._update_solver_clutch(arms_requested, input_fresh=right_input_fresh)
        if self.solver_rearm.blocked:
            if right_input_fresh and self.solver_rearm.observe_clutch(arms_requested):
                self.get_logger().info(
                    "right Grip pressed after release; post-home IK control rearmed"
                )
            if self.solver_rearm.blocked:
                arms_requested = False

        right_stick_base = right_stick_active and (
            left_base_requested
            or not arms_requested
            or bool(self.body_config.get("right_stick_with_arms", True))
        ) and bool(self.body_config.get("right_stick_independent_base", True))
        base_requested = left_base_requested or left_stick_active or right_stick_base

        base_allowed, arms_requested = self._apply_collision_latch(
            base_requested, arms_requested
        )
        body_requested = (
            waist_active
            and base_allowed
            and bool(self.body_config.get("enabled", True))
            and now - self.body.head_stamp <= float(self.control["pose_timeout"])
        )

        body_command: dict[str, float] = {}
        if body_requested:
            with (getattr(self, "_model_lock", None) or nullcontext()):
                if not self.body.active:
                    self._engage_body()
                self._update_body(body_command)
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                self.generic_aux_command.update(body_command)
                self.last_command.update(body_command)
        elif self.body.active:
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                self.body.active = False
                for name in self.body.joint_names:
                    self.generic_aux_command.pop(name, None)
            self.body.reference_head = None
            self.body.reference_torso = None
            self.body.reference_target_link = None
            self.body.target_head_local = None
            self.body.smoothed_head_pose = None
            self.get_logger().info("head/left clutch released: waist + yaw hold")
        else:
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                for name in self.body.joint_names:
                    self.generic_aux_command.pop(name, None)

        neck_command: dict[str, float] = {}
        self._update_neck_joints(neck_command, now)
        if neck_command:
            with (getattr(self, "_command_state_lock", None) or nullcontext()):
                self.generic_aux_command.update(neck_command)
                self.last_command.update(neck_command)

        if not base_allowed and self.collision_blocked:
            self.head_velocity_reference = None
            self.last_head_velocity_time = None
            if getattr(self, "head_base_follower", None) is not None:
                self.head_base_follower.reset()
                self.head_base_state = "collision_blocked"
            self._stop_base_if_pending()
        else:
            self._publish_base_command(
                now,
                track_head_yaw=True,
                left_clutch_active=left_base_requested,
            )

        arm_was_active = any(arm.active for arm in self.arms.values())
        with (getattr(self, "_model_lock", None) or nullcontext()):
            for side in ("right", "left"):
                arm = self.arms[side]
                pose_fresh = now - arm.pose_stamp <= float(self.control["pose_timeout"])
                if arms_requested and pose_fresh:
                    if not arm.active:
                        self._engage_arm(arm)
                    if arm.active:
                        self._update_arm_target(arm)
                elif arm.active:
                    arm.active = False
                    arm.reference_vr = None
                    arm.reference_local_ee = None
                    arm.target_world = None
                elif not arms_requested:
                    if arm.target_local is None:
                        arm.target_local = self._relative_pose(
                            self._link_pose(arm.base_index), self._link_pose(arm.ee_index)
                        )
        if arms_requested and not arm_was_active and any(
            arm.active for arm in self.arms.values()
        ):
            self.get_logger().info(
                f"right clutch engaged: {self.backend} controller owns both arms"
            )
        # 灵巧手指令始终常驻下发，食指扳机按压即可实时连续开合（无需持续按住 Grip 离合）
        self._publish_generic_grippers(now)

        if self.backend == "motion":
            self._publish_motion_aux()
        elif self.backend == "v23" and (body_command or neck_command):
            self._publish_independent_body(body_command | neck_command, now)

        # Always publish all three finite tasks. The copied solver otherwise sees
        # an uninitialised target at startup and CasADi can produce NaN.
        self._publish_target_poses()
        self._publish_status(now, feedback_fresh)

    def _control_tick(self) -> None:
        metrics = getattr(self, 'control_tick_metrics', None)
        if metrics is None:
            RobotArmTeleopNode._control_tick_body(self)
            return
        metrics['ticks'] += 1
        if metrics['ticks'] % metrics['sample_every_ticks']:
            RobotArmTeleopNode._control_tick_body(self)
            return
        started = _measure_clocks()
        sample = self._control_tick_sample = dict(sync_model=(0, 0), actual_head_fk=(0, 0))
        try:
            RobotArmTeleopNode._control_tick_body(self)
        finally:
            finished = _measure_clocks()
            total = finished[0]-started[0], finished[1]-started[1]
            sample['remainder'] = tuple(total[i]-sample['sync_model'][i]-sample['actual_head_fk'][i]
                                        for i in (0, 1))
            sample['total'] = total
            for name, elapsed in sample.items():
                _record_elapsed(metrics['stages'][name], *elapsed)
            metrics['sampled_ticks'] += 1
            self._control_tick_sample = None

    def _control_tick_body(self) -> None:
        now = self._monotonic()
        feedback_fresh = now - self.joint_state_stamp <= float(
            self.control["joint_state_timeout"]
        )
        command = self._command_seed() if feedback_fresh else None
        if command is not None:
            sample = getattr(self, '_control_tick_sample', None)
            if sample is None:
                self._sync_model()
                self._publish_actual_poses()
            else:
                started = _measure_clocks()
                self._sync_model()
                finished = _measure_clocks()
                sample['sync_model'] = finished[0]-started[0], finished[1]-started[1]
                started = _measure_clocks()
                self._publish_actual_poses()
                finished = _measure_clocks()
                sample['actual_head_fk'] = finished[0]-started[0], finished[1]-started[1]
        if self.solver_rearm.blocked and self._input_fresh(self.arms["right"], now):
            right_grip = self._clutch_pressed(self.arms["right"])
            if self.solver_rearm.observe_clutch(right_grip):
                self.get_logger().info(
                    "right Grip pressed after post-home reset; IK control rearmed"
                )
        if getattr(self, 'intervention', None) and self.intervention.active:
            self.intervention.tick(now, feedback_fresh and self.hardware_ready)
            return
        if self.control_source != "vr" or self.source_feedback_pending:
            self._publish_status(now, feedback_fresh)
            return
        if not self.hardware_ready:
            if getattr(self, "head_base_follower", None) is not None:
                self.head_base_follower.reset()
                self.head_base_state = "hardware_not_ready"
                self._stop_base_if_pending()
            if any(arm.active for arm in self.arms.values()) or self.body.active:
                self._release_all(send_base_zero=self.base_zero_pending)
                self.base_zero_pending = False
            self._publish_status(now, feedback_fresh)
            return
        if self.external_ik:
            if self.backend == "v23" and self.idle_holds.pending is not None:
                self._flush_measured_arm_hold()
            if self.backend != "motion" and self.enabled and not self.homing and not self._ensure_vr_feedback():
                return
            self._generic_control_tick(now, feedback_fresh, command)
            return
        if not self.enabled or command is None:
            self.homing = False
            self._release_all(send_base_zero=self.base_zero_pending)
            self.base_zero_pending = False
            self._publish_status(now, feedback_fresh)
            return
        if self._home_gesture_triggered(now):
            self._start_homing()
        if self.homing:
            self._update_homing(command)
            if not self._collision_command_allowed(command, now):
                self._publish_status(now, feedback_fresh)
                return
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = self._homing_joint_names()
            message.position = [float(command[name]) for name in message.name]
            self.command_pub.publish(message)
            self.last_command.update(command)
            self._publish_status(now, feedback_fresh)
            return
        if self.home_gesture_latched:
            self._publish_status(now, feedback_fresh)
            return
        left_input_fresh = self._input_fresh(self.arms["left"], now)
        right_input_fresh = self._input_fresh(self.arms["right"], now)
        left_base_requested = left_input_fresh and self._clutch_pressed(
            self.arms["left"]
        )
        waist_active = self._update_waist_clutch(now)
        left_stick_active = (
            left_input_fresh
            and bool(self.body_config.get("left_stick_independent_base", True))
            and self._left_stick_active()
        )
        right_stick_active = (
            right_input_fresh
            and bool(self.body_config.get("right_stick_yaw_enabled", True))
            and self._right_stick_yaw_active()
        )
        arms_requested = right_input_fresh and self._clutch_pressed(self.arms["right"])

        right_stick_base = right_stick_active and (
            left_base_requested
            or not arms_requested
            or bool(self.body_config.get("right_stick_with_arms", True))
        ) and bool(self.body_config.get("right_stick_independent_base", True))
        base_requested = left_base_requested or left_stick_active or right_stick_base

        base_allowed, arms_requested = self._apply_collision_latch(
            base_requested, arms_requested
        )
        body_requested = (
            waist_active
            and base_allowed
            and bool(self.body_config.get("enabled", True))
            and now - self.body.head_stamp <= float(self.control["pose_timeout"])
        )
        any_active = False

        if body_requested:
            if not self.body.active:
                self._engage_body()
            self._update_body(command)
            any_active = True
        elif self.body.active:
            self.body.active = False
            self.body.reference_head = None
            self.body.reference_torso = None
            self.body.reference_target_link = None
            self.body.target_head_local = None
            self.get_logger().info("head/left clutch released: waist + yaw hold")

        neck_command: dict[str, float] = {}
        self._update_neck_joints(neck_command, now)
        if neck_command:
            command.update(neck_command)
            any_active = True

        if not base_allowed and self.collision_blocked:
            self.head_velocity_reference = None
            self.last_head_velocity_time = None
            if getattr(self, "head_base_follower", None) is not None:
                self.head_base_follower.reset()
                self.head_base_state = "collision_blocked"
            self._stop_base_if_pending()
        else:
            self._publish_base_command(
                now,
                track_head_yaw=True,
                left_clutch_active=left_base_requested,
            )

        arm_was_active = any(arm.active for arm in self.arms.values())
        for side in ("right", "left"):
            arm = self.arms[side]
            pose_fresh = now - arm.pose_stamp <= float(self.control["pose_timeout"])
            if arms_requested and pose_fresh:
                if not arm.active:
                    self._engage_arm(arm)
                self._update_arm(arm, command)
                any_active = True
            elif arm.active:
                self._release_arm(arm)
        if arms_requested and not arm_was_active and any(arm.active for arm in self.arms.values()):
            self.get_logger().info("right clutch engaged: both arms + grippers")
        if not arms_requested and arm_was_active:
            right_joy = self.arms["right"].joy
            grip_index = int(self.control["clutch_axis"])
            grip_value = (
                right_joy.axes[grip_index]
                if right_joy is not None and len(right_joy.axes) > grip_index
                else float("nan")
            )
            self.get_logger().info(
                "right clutch released: both arms + grippers hold "
                f"(grip={grip_value:.3f}, input_age={now - self.arms['right'].joy_stamp:.3f}s)"
            )
        if arms_requested:
            self._update_grippers(command, now)

        if any_active:
            if not self._collision_command_allowed(command, now):
                self._publish_status(now, feedback_fresh)
                return
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            if self.body.active:
                message.name = list(self.controlled_names)
            else:
                waist_names = set(self.body.joint_names)
                message.name = [name for name in self.controlled_names if name not in waist_names]
            message.position = [float(command[name]) for name in message.name]
            self.command_pub.publish(message)
            self.last_command.update({name: command[name] for name in message.name})
            if arms_requested:
                self._publish_target_poses()
        self._publish_status(now, feedback_fresh)

    def _arm_base_frame(self) -> str:
        cached = getattr(self, "_arm_base_frame_id", None)
        if cached is not None:
            return cached
        base_links = {config["base_link"] for config in self.config["arms"].values()}
        cached = next(iter(base_links)) if len(base_links) == 1 else "hc_tj_arm_bases"
        self._arm_base_frame_id = cached
        return cached

    @staticmethod
    def _pose_from_tuple(position: Any, orientation: Any) -> Pose:
        return Pose(
            position=Point(x=float(position[0]), y=float(position[1]), z=float(position[2])),
            orientation=Quaternion(
                x=float(orientation[0]),
                y=float(orientation[1]),
                z=float(orientation[2]),
                w=float(orientation[3]),
            ),
        )

    def _publish_target_poses(self) -> None:
        stamp = self.get_clock().now().to_msg()
        frame_id = self._arm_base_frame()
        message = PoseArray()
        message.header.stamp = stamp
        message.header.frame_id = frame_id
        controller_message = PoseArray()
        controller_message.header.stamp = stamp
        controller_message.header.frame_id = (
            "generic_task_bases" if self.external_ik else frame_id
        )
        link_poses: dict[int, Any] = {}
        def link_pose(index: int) -> Any:
            pose = link_poses.get(index)
            if pose is None:
                pose = self._link_pose(index)
                link_poses[index] = pose
            return pose
        for side in ("right", "left"):
            arm = self.arms[side]
            local = arm.target_local or self._relative_pose(
                link_pose(arm.base_index), link_pose(arm.ee_index)
            )
            message.poses.append(self._pose_from_tuple(local[0], local[1]))
            controller_local = local
            if self.external_ik:
                target_world = self._world_pose(link_pose(arm.base_index), local)
                controller_local = self._relative_pose(
                    link_pose(self.generic_task_base_indices[side]),
                    target_world,
                )

            # Do not impose an artificial Cartesian reach limit here.  The v23
            # solver already enforces the robot's real joint limits and applies
            # singularity damping; clipping this target used to create a false
            # wall at 0.62-0.65 m and made otherwise reachable poses impossible.
            controller_message.poses.append(
                self._pose_from_tuple(controller_local[0], controller_local[1])
            )
        if self.external_ik and bool(self.body_config.get("include_in_controller_tasks", False)):
            torso = self.body.target_base or self._relative_pose(
                self._root_pose(), link_pose(self.body.torso_index)
            )
            controller_message.poses.append(self._pose_from_tuple(torso[0], torso[1]))
        if getattr(self, 'intervention', None) and self.intervention.active:
            if self.backend == "v23":
                self.intervention.poses(controller_message, action_pose=message)
            else:
                self.intervention.poses(message)
            return
        self.target_pub.publish(message)
        self.controller_target_pub.publish(controller_message)

    def _publish_actual_poses(self) -> None:
        stamp = self.get_clock().now().to_msg()
        if self.actual_pub is None and self.record_actual_pub is None:
            with (getattr(self, "_model_lock", None) or nullcontext()):
                self._publish_head_tracking_poses(stamp=stamp)
            return
        message = PoseArray()
        message.header.stamp = stamp
        message.header.frame_id = self._arm_base_frame()
        link_poses: dict[int, Any] = {}
        with (getattr(self, "_model_lock", None) or nullcontext()):
            for side in ("right", "left"):
                arm = self.arms[side]
                base_pose = link_poses.get(arm.base_index)
                if base_pose is None:
                    base_pose = self._link_pose(arm.base_index)
                    link_poses[arm.base_index] = base_pose
                ee_pose = link_poses.get(arm.ee_index)
                if ee_pose is None:
                    ee_pose = self._link_pose(arm.ee_index)
                    link_poses[arm.ee_index] = ee_pose
                local = self._relative_pose(base_pose, ee_pose)
                message.poses.append(self._pose_from_tuple(local[0], local[1]))
        if self.actual_pub:
            self.actual_pub.publish(message)
        if self.record_actual_pub:
            self.record_actual_pub.publish(message)
        with (getattr(self, "_model_lock", None) or nullcontext()):
            self._publish_head_tracking_poses(stamp=stamp)

    def _publish_head_tracking_poses(self, stamp: Any = None) -> None:
        """Feedback and mapped head target, relative to the model base pose."""
        head_link = self.body_config.get("visualization_head_link")
        if head_link not in self.link_by_name:
            return
        root = self._root_pose()
        actual_world = self._link_pose(self.link_by_name[head_link])
        actual = self._relative_pose(root, actual_world)
        target = actual
        body = self.body
        if (
            body.active
            and self.enabled
            and self.hardware_ready
            and self._monotonic() - body.head_stamp <= float(self.control["pose_timeout"])
        ):
            if body.target_head_local is not None:
                target = body.target_head_local
            elif body.target_base is not None:
                head_in_torso = self._relative_pose(
                    self._link_pose(body.torso_index), actual_world
                )
                target = self._world_pose(body.target_base, head_in_torso)
        message = PoseArray()
        message.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        message.header.frame_id = "robot_base"
        message.poses.extend((
            self._pose_from_tuple(actual[0], actual[1]),
            self._pose_from_tuple(target[0], target[1]),
        ))
        self.head_visualization_pub.publish(message)

    def _publish_status(self, now: float, feedback_fresh: bool) -> None:
        status_key = (self.enabled, self.hardware_ready, feedback_fresh,
                      self.solver_rearm.state, self.homing, self.control_source,
                      self.source_feedback_pending, self.stop_reason, self.collision_blocked,
                      tuple(arm.active for arm in self.arms.values()))
        if (now - self.last_status_publish < 0.2
                and status_key == getattr(self, '_last_status_transition_key', None)):
            return
        self._last_status_transition_key = status_key
        self.last_status_publish = now
        left_clutch = self._input_fresh(self.arms["left"], now) and self._clutch_pressed(
            self.arms["left"]
        )
        right_clutch = self._input_fresh(self.arms["right"], now) and self._clutch_pressed(
            self.arms["right"]
        )
        payload = {
            "stamp_ns": time.time_ns(),
            "enabled": self.enabled,
            "control_source": self.control_source,
            "source_feedback_pending": self.source_feedback_pending,
            "backend": self.backend,
            "generic_controller": {
                "solver_fresh": not self.external_ik
                or now - self.solver_stamp
                <= float(self.control["joint_state_timeout"]),
                "solver_messages": self.solver_message_count,
                "command_fresh": not self.external_ik
                or now - self.generic_command_stamp
                <= float(self.control["joint_state_timeout"]),
                "command_messages": self.generic_command_count,
                # Bounded counters/timings; formatting stays in this existing
                # low-rate status publication, outside the command callback.
                "pipeline": _generic_pipeline_snapshot(
                    getattr(self, 'generic_command_pipeline', None),
                    getattr(self, '_command_state_lock', None),
                ),
                "rearm_state": self.solver_rearm.state,
                "clutch_hold": self._clutch_solver_held,
                "clutch_resume_pending": self._clutch_resume_pending,
                "hardware_ready": self.hardware_ready,
                "emits_measured_arm_holds": self.backend == "v23",
            },
            "control_tick_timing": getattr(self, 'control_tick_metrics', None),
            "qos_events": (self._qos_event_observer.status()
                           if getattr(self, '_qos_event_observer', None) is not None else None),
            "head_base_pose": {
                "mode": getattr(self, "head_base_mode", "pose"),
                "enabled": (getattr(self, "head_base_follower", None) is not None or
                            getattr(self, "head_base_mode", "pose") in {"yaw_velocity", "planar_velocity"}),
                "state": getattr(self, "head_base_state", "idle"),
                "target": (self.head_base_follower.target if getattr(self, "head_base_follower", None)
                           else self.head_planar_follower.target if getattr(self, "head_planar_follower", None) else None),
                "feedback_source": "measured_pose" if self.head_base_mode == "pose" else "command_estimate",
            },
            "stop_reason": self.stop_reason,
            "feedback_fresh": feedback_fresh,
            "collision_avoidance": {
                "enabled": self.collision_enabled,
                "blocked": self.collision_blocked,
                "escape_mode": self.collision_escape_mode,
                "pair": self.collision_pair,
                "distance": (
                    round(self.collision_distance, 5)
                    if math.isfinite(self.collision_distance)
                    else None
                ),
                "minimum_distance": self.collision_min_distance,
                "rejections": self.collision_rejections,
                "policy": {
                    "intra_arm": self.collision_check_intra_arm,
                    "inter_arm": self.collision_check_inter_arm,
                    "arm_body": self.collision_check_arm_body,
                },
                "waiting_for_grip_release": {
                    "right": self.collision_wait_right_release,
                    "left": self.collision_wait_left_release,
                },
            },
            "mode": (
                "homing"
                if self.homing
                else "both"
                if left_clutch and right_clutch and not self.solver_rearm.blocked
                else "base_waist"
                if left_clutch
                else "ik_rearming"
                if self.solver_rearm.blocked
                else "arms_grippers"
                if right_clutch
                else "hold"
            ),
            "home_gesture_latched": self.home_gesture_latched,
            "left_clutch": left_clutch,
            "right_clutch": right_clutch,
            "body": {
                "active": self.body.active,
                "lift_error": round(self.body.lift_error, 5),
                "pitch_error": round(self.body.pitch_error, 5),
            },
            "arms": {
                side: {
                    "active": arm.active,
                    "pose_fresh": now - arm.pose_stamp
                    <= float(self.control["pose_timeout"]),
                    "position_error": round(arm.position_error, 5),
                    "orientation_error": round(arm.orientation_error, 5),
                    "ik_converged": arm.ik_converged
                    if self.backend == "legacy"
                    else None,
                    "ik_within_tolerance": arm.ik_within_tolerance,
                    "ik_rejections": arm.ik_rejections,
                    "ik_rejection_total": arm.ik_rejection_total,
                    "ik_seed": arm.ik_seed,
                    "ik_damping": round(arm.ik_damping, 5),
                }
                for side, arm in self.arms.items()
            },
        }
        self.status_pub.publish(
            String(data=json.dumps(payload, separators=(",", ":")))
        )

    def destroy_node(self):
        try:
            self.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))
        except Exception:
            pass
        if getattr(self, '_qos_event_observer', None) is not None:
            self._qos_event_observer.close()
        if bullet.isConnected(self.physics_client):
            bullet.disconnect(self.physics_client)
        return super().destroy_node()


# Compatibility alias for downstream imports made before the generic rename.
HcTjArmTeleopNode = RobotArmTeleopNode
