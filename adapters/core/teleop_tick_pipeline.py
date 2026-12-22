"""Control tick pipeline, arm/gripper updates, and generic command forwarding."""

from __future__ import annotations

from contextlib import nullcontext
import logging
import math
import struct
import time
from typing import Any, Callable

try:
    from builtin_interfaces.msg import Time as RosTimeMsg
except ImportError:
    RosTimeMsg = None  # type: ignore[misc,assignment]

import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from middleware.core.robot.action_hold import resolve_action_positions

from .arm_teleop_config import _measure_clocks, _record_elapsed
from .arm_teleop_math import (
    binary_trigger_state,
    grip_target,
    clutch_base_axis_mapping,
    relative_target,
    stabilize_pose,
)
from .body_base_controller import clear_body_reference
from .hand_retargeting import smooth_finger_targets
from .homing_controller import publish_homing_command
from .teleop_state import (
    ArmRuntime,
    MEASURED_ARM_HOLD_MAX_AGE_NS,
    get_state_field,
    set_state_field,
    state_group,
)


_DEFAULT_HAND_PUBLISH_MAX_HZ = 30.0
_ACTION_PUBLISH_GAP_WARN_NS = 50_000_000
_ACTION_GAP_LOG_INTERVAL_NS = 2_000_000_000
_NOOP_LOCK = nullcontext()
_UNSET = object()


def _lock_for(node: Any, attr: str) -> Any:
    """Fetch an existing lock on node or reuse the shared no-op context."""
    lock = getattr(node, attr, None)
    return _NOOP_LOCK if lock is None else lock


def should_enforce_full_joint_schema(node: Any) -> bool:
    """Return whether command_pub must emit the fixed full-joint schema."""
    control = getattr(node, "control", None) or {}
    if str(control.get("command_topic", "")) == "/control/vr/joint_states":
        # The mux validates finite source values before latching uncommanded slots.
        return False
    if "fixed_joint_schema" in control:
        return bool(control["fixed_joint_schema"])
    return str(control.get("command_topic", "")) == "/action/joint_states"


def build_full_schema_joint_state(
    node: Any,
    values: dict[str, float],
    stamp: Any,
    *,
    frame_id: str = "",
    out_latched_holds: dict[str, float] | None = None,
) -> tuple[JointState | None, dict[str, float] | None]:
    """Build fixed-order output, latching uncommanded axes once at release."""
    expected = tuple(dict.fromkeys(getattr(node, "controlled_names", ()) or ()))
    if not expected:
        return None, None
    expected_set = set(expected)
    for name, value in values.items():
        if name not in expected_set:
            return None, None
        try:
            if not math.isfinite(float(value)):
                return None, None
        except (TypeError, ValueError):
            return None, None
    joint_state = getattr(node, "joint_state", None) or {}
    active_ok = (
        bool(getattr(node, "enabled", True))
        and bool(getattr(node, "hardware_ready", True))
        and not getattr(node, "stop_reason", "")
    )
    prior_holds = getattr(node, "_release_latched_holds", None) if active_ok else {}
    res = resolve_action_positions(expected, values, joint_state, prior_holds)
    if res is None:
        return None, None
    positions, next_holds = res
    if out_latched_holds is not None:
        out_latched_holds.clear()
        out_latched_holds.update(next_holds)
    msg = JointState(name=list(expected), position=positions)
    msg.header.stamp = stamp
    if frame_id:
        msg.header.frame_id = frame_id
    return msg, dict(values)


def record_action_publish_gap(
    node: Any,
    publish_start_ns: int,
    *,
    metrics: dict[str, Any] | None = None,
) -> float | None:
    """Track /action/joint_states publication intervals and emit rate-limited >50 ms warnings."""
    cmd_state = state_group(node, "command")
    prev_ns = (
        cmd_state.action_last_published_monotonic_ns
        if cmd_state is not None
        else getattr(node, "_action_last_published_monotonic_ns", 0)
    )
    if cmd_state is not None:
        cmd_state.action_last_published_monotonic_ns = publish_start_ns
    else:
        node._action_last_published_monotonic_ns = publish_start_ns
    if not prev_ns or publish_start_ns < prev_ns:
        return None
    gap_ns = publish_start_ns - prev_ns
    gap_ms = gap_ns / 1e6
    if gap_ns > _ACTION_PUBLISH_GAP_WARN_NS:
        if cmd_state is not None:
            over_total = int(cmd_state.action_publish_gap_over_50ms_total) + 1
            cmd_state.action_publish_gap_over_50ms_total = over_total
            max_ms = max(float(cmd_state.action_publish_gap_max_ms), gap_ms)
            cmd_state.action_publish_gap_max_ms = max_ms
            last_warn = int(cmd_state.last_action_gap_warn_ns)
        else:
            over_total = int(getattr(node, "_action_publish_gap_over_50ms_total", 0)) + 1
            node._action_publish_gap_over_50ms_total = over_total
            max_ms = max(float(getattr(node, "_action_publish_gap_max_ms", 0.0)), gap_ms)
            node._action_publish_gap_max_ms = max_ms
            last_warn = int(getattr(node, "_last_action_gap_warn_ns", 0))
        if metrics is not None:
            metrics["publication_gap_over_50ms_total"] = (
                int(metrics.get("publication_gap_over_50ms_total", 0)) + 1
            )
        if not last_warn or publish_start_ns - last_warn >= _ACTION_GAP_LOG_INTERVAL_NS:
            if cmd_state is not None:
                cmd_state.last_action_gap_warn_ns = publish_start_ns
            else:
                node._last_action_gap_warn_ns = publish_start_ns
            topic = (getattr(node, "control", None) or {}).get(
                "command_topic", "/action/joint_states"
            )
            msg = (
                f"[action-gap] topic={topic} gap_ms={gap_ms:.1f} "
                f"over_50ms_total={over_total} max_gap_ms={max_ms:.1f}"
            )
            get_logger = getattr(node, "get_logger", None)
            if callable(get_logger):
                get_logger().warning(msg)
            else:
                logging.getLogger(__name__).warning(msg)
    return gap_ms


def _should_publish_hand_command(
    node: Any,
    side: str,
    now: float,
    *,
    binary_state: float | None,
    bypass: bool = False,
) -> bool:
    """Rate-limit continuous finger publishing to max_hz while passing binary transitions."""
    grippers_cfg = (getattr(node, "config", None) or {}).get("grippers", {})
    raw_max_hz = grippers_cfg.get("publish_max_hz", grippers_cfg.get("max_hz"))
    if raw_max_hz is None:
        max_hz = 0.0 if bypass else _DEFAULT_HAND_PUBLISH_MAX_HZ
    else:
        max_hz = float(raw_max_hz)
    hand_state = state_group(node, "hand")
    if hand_state is not None:
        last_times = hand_state.last_publish_time
        last_bins = hand_state.last_binary_state
    else:
        last_times = getattr(node, "_hand_last_publish_time", None)
        if not isinstance(last_times, dict):
            last_times = {}
            node._hand_last_publish_time = last_times
        last_bins = getattr(node, "_hand_last_binary_state", None)
        if not isinstance(last_bins, dict):
            last_bins = {}
            node._hand_last_binary_state = last_bins
    if max_hz > 0.0 and math.isfinite(max_hz):
        prev_time = last_times.get(side)
        prev_bin = last_bins.get(side)
        binary_changed = (
            binary_state is not None
            and prev_bin is not None
            and binary_state != prev_bin
        )
        period = 1.0 / max_hz
        tolerance = min(0.002, period * 0.1)
        if (
            prev_time is not None
            and not binary_changed
            and (now - prev_time) < period - tolerance
        ):
            return False
    last_times[side] = now
    if binary_state is not None:
        last_bins[side] = binary_state
    return True


def _compute_arm_target_local(
    node: Any,
    arm: ArmRuntime,
    pose: tuple[np.ndarray, np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    """Compute rate-limited, filtered arm target in the arm base frame."""
    assert arm.reference_vr is not None
    assert arm.reference_local_ee is not None
    raw_target_local = relative_target(
        *pose,
        *arm.reference_vr,
        *arm.reference_local_ee,
        arm.reference_axis_mapping
        if arm.reference_axis_mapping is not None
        else node.control["axis_mapping"],
        float(node.control["position_scale"]),
        float(node.control["max_displacement"]),
        bool(node.control["orientation_enabled"]),
    )
    rate_hz = float(node.control.get("rate_hz", 100.0))
    max_v = float(node.control.get("target_max_linear_velocity", 0.0))
    max_w = float(node.control.get("target_max_angular_velocity", 0.0))
    max_linear_step = (max_v / rate_hz) if max_v > 0.0 else None
    max_angular_step = (max_w / rate_hz) if max_w > 0.0 else None
    if arm.target_local is None:
        return raw_target_local
    return stabilize_pose(
        *raw_target_local,
        *arm.target_local,
        float(node.control.get("target_position_deadband", 0.0)),
        float(node.control.get("target_orientation_deadband", 0.0)),
        float(node.control.get("target_filter_alpha", 1.0)),
        max_linear_step=max_linear_step,
        max_angular_step=max_angular_step,
    )


def evaluate_clutch_and_base_gates(
    node: Any,
    now: float,
    *,
    use_solver_clutch: bool = False,
) -> tuple[bool, bool, bool, bool]:
    """Evaluate left/right grip, stick overrides, collision latch, and body gate."""
    left_input_fresh = node._input_fresh(node.arms["left"], now)
    right_input_fresh = node._input_fresh(node.arms["right"], now)
    left_base_requested = left_input_fresh and node._clutch_pressed(node.arms["left"])
    waist_active = node._update_waist_clutch(now)
    left_stick_active = (
        left_input_fresh
        and bool(node.body_config.get("left_stick_independent_base", True))
        and node._left_stick_active()
    )
    right_stick_active = (
        right_input_fresh
        and bool(node.body_config.get("right_stick_yaw_enabled", True))
        and node._right_stick_yaw_active()
    )
    arms_requested = right_input_fresh and node._clutch_pressed(node.arms["right"])

    if use_solver_clutch:
        node._update_solver_clutch(arms_requested, input_fresh=right_input_fresh)
        if node.solver_rearm.blocked:
            if right_input_fresh and node.solver_rearm.observe_clutch(arms_requested):
                node.get_logger().info(
                    "right Grip pressed after release; post-home IK control rearmed"
                )
            if node.solver_rearm.blocked:
                arms_requested = False

    right_stick_base = (
        right_stick_active
        and (
            left_base_requested
            or not arms_requested
            or bool(node.body_config.get("right_stick_with_arms", True))
        )
        and bool(node.body_config.get("right_stick_independent_base", True))
    )
    base_requested = left_base_requested or left_stick_active or right_stick_base

    base_allowed, arms_requested = node._apply_collision_latch(
        base_requested, arms_requested
    )
    waist_hw_enabled = (
        node.is_waist_control_enabled()
        if callable(getattr(node, "is_waist_control_enabled", None))
        else bool((getattr(node, "hardware_group_enabled", None) or {}).get("waist", True))
    )
    body_requested = (
        waist_active
        and waist_hw_enabled
        and base_allowed
        and bool(node.body_config.get("enabled", True))
        and now - node.body.head_stamp <= float(node.control["pose_timeout"])
    )
    return left_base_requested, arms_requested, base_allowed, body_requested


def _publish_or_block_base(
    node: Any,
    now: float,
    *,
    base_allowed: bool,
    left_base_requested: bool,
) -> None:
    if not base_allowed and node.collision_blocked:
        node.head_velocity_reference = None
        node.last_head_velocity_time = None
        if getattr(node, "head_base_follower", None) is not None:
            node.head_base_follower.reset()
            node.head_base_state = "collision_blocked"
        node._stop_base_if_pending()
    else:
        node._publish_base_command(
            now,
            track_head_yaw=True,
            left_clutch_active=left_base_requested,
        )


def engage_arm(node: Any, arm: ArmRuntime) -> None:
    if getattr(node, "cpp_full_body_active", False):
        node._sync_model()
    arm.reference_axis_mapping = None
    if node.control.get("arm_reference_frame", "fixed") == "base_at_clutch":
        if (
            node.body.head_pose is None
            or node._monotonic() - node.body.head_stamp
            > float(node.control["pose_timeout"])
        ):
            arm.active = False
            return
        try:
            arm.reference_axis_mapping = clutch_base_axis_mapping(
                node.control["axis_mapping"],
                node.body.head_pose[1],
                node._root_pose()[1],
                node._link_pose(arm.base_index)[1],
            )
        except ValueError:
            arm.active = False
            return
    arm.active = True
    arm.predictor.reset()
    arm.reference_vr = arm.pose
    arm.target_local = node._relative_pose(
        node._link_pose(arm.base_index), node._link_pose(arm.ee_index)
    )
    arm.reference_local_ee = arm.target_local
    arm.last_solution = np.asarray(
        [
            node.joint_state.get(name, node.initial_joints.get(name, 0.0))
            for name in arm.joint_names
        ],
        dtype=float,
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


def update_arm_target(node: Any, arm: ArmRuntime) -> None:
    """Convert VR motion into the chest-relative task consumed by sol_q."""
    assert arm.pose is not None
    pose = arm.pose
    if node.control.get("pose_prediction_enabled", False):
        predicted = arm.predictor.predict(
            node._monotonic(),
            horizon=float(node.control.get("pose_prediction_horizon", 0.10)),
        )
        if predicted is not None:
            pose = predicted
    arm.target_local = _compute_arm_target_local(node, arm, pose)


def trigger_value(node: Any, side: str) -> float:
    joy = node.arms[side].joy
    index = int(node.config["grippers"]["trigger_axis"])
    if joy is None or len(joy.axes) <= index:
        return 0.0
    return float(np.clip(joy.axes[index], 0.0, 1.0))


def gripper_position(node: Any, side: str, trigger: float) -> float:
    cfg = node.config["grippers"][side]
    previous = node.last_command.get(
        cfg["sim_joint"], node.joint_state.get(cfg["sim_joint"], 0.0)
    )
    step = float(node.config["grippers"]["max_velocity"]) / float(
        node.control["rate_hz"]
    )
    return float(
        np.clip(
            trigger * float(cfg["sim_closed_position"]),
            previous - step,
            previous + step,
        )
    )


def update_grippers(node: Any, command: dict[str, float], now: float) -> None:
    grippers_cfg = node.config["grippers"]
    axis = int(grippers_cfg["trigger_axis"])
    control_cfg = getattr(node, "control", None) or {}
    hand_timeout = float(control_cfg.get("pose_timeout", 0.5))
    rate_hz = max(1.0, float(control_cfg.get("rate_hz", 100.0)))
    tag_right_grip = bool(getattr(node, "tag_right_grip", False))
    hand_state = state_group(node, "hand")
    if hand_state is not None:
        hand_targets_map = hand_state.vr_targets
        smoothed_map = hand_state.smoothed_fingers
        hand_limits_map = hand_state.finger_limits
        cached_open_closed = hand_state.open_closed
    else:
        hand_targets_map = getattr(node, "_vr_hand_targets", None)
        smoothed_map = getattr(node, "_smoothed_hand_fingers", None)
        hand_limits_map = getattr(node, "_hand_finger_limits", None)
        cached_open_closed = getattr(node, "_gripper_open_closed", None)
    hand_lock = _lock_for(node, "_vr_hand_targets_lock")
    hand_command_mode = grippers_cfg.get("hand_command_mode")
    include_sim_joints = grippers_cfg.get("include_sim_joints", True)
    logical_grip_targets = grippers_cfg.get("logical_grip_targets")
    binary_threshold = float(grippers_cfg.get("binary_trigger_threshold", 0.5))
    retarget_alpha = float(grippers_cfg.get("finger_retarget_alpha", 0.35))
    retarget_max_vel = float(
        grippers_cfg.get(
            "finger_retarget_max_velocity",
            max(float(grippers_cfg.get("max_velocity", 3.5)), 8.0),
        )
    )
    max_step = retarget_max_vel / rate_hz
    shared_stamp_msg = None

    def get_stamp_msg():
        nonlocal shared_stamp_msg
        if shared_stamp_msg is None:
            shared_stamp_msg = node.get_clock().now().to_msg()
        return shared_stamp_msg

    for side, controller in node.grip_controllers.items():
        cfg = grippers_cfg[side]
        arm = node.arms[controller]
        trigger = None
        joy = getattr(arm, "joy", None)
        if "_input_fresh" in getattr(node, "__dict__", {}):
            joy_fresh = bool(node._input_fresh(arm, now))
        elif callable(getattr(node, "_joy_input_fresh", None)):
            joy_fresh = bool(node._joy_input_fresh(arm, now))
        else:
            joy_fresh = bool(node._input_fresh(arm, now))
        if (joy_fresh and arm.trigger_present and joy is not None
                and 0 <= axis < len(joy.axes) and 0 <= joy.axes[axis] <= 1):
            trigger = float(joy.axes[axis])
        proof = ""
        if (tag_right_grip and side == "right" and trigger is not None
                and grip_target(trigger, None, grippers_cfg) is not None):
            # Only a decisive current sample can authorize the hardware-domain transfer.
            # Cached/deadband targets remain valid only inside the control domain.
            proof = joy.header.frame_id
        raw_trigger = trigger
        motion_grip = node.motion_grips.get(side) if node.backend == "motion" else None

        with hand_lock:
            hand_entry = (
                hand_targets_map.get(side) if isinstance(hand_targets_map, dict) else None
            )
            prev_smoothed = (
                smoothed_map.get(side) if isinstance(smoothed_map, dict) else None
            )
        bypass_hand_rate = bool(motion_grip or tag_right_grip)
        if (
            hand_entry is not None
            and (now - float(hand_entry[2])) <= hand_timeout
            and not motion_grip
            and hand_command_mode != "gripper"
            and len(cfg.get("finger_joint_names", ())) == len(hand_entry[0])
        ):
            hand_targets, closure, _ = hand_entry
            limits = hand_limits_map.get(side) if hand_limits_map else None
            if limits is None:
                if cached_open_closed is not None and side in cached_open_closed:
                    opened, closed = cached_open_closed[side]
                else:
                    opened = np.asarray(cfg["finger_open"], dtype=float)
                    closed = np.asarray(cfg["finger_closed"], dtype=float)
                limits = list(zip(opened.tolist(), closed.tolist()))
            smoothed = smooth_finger_targets(
                prev_smoothed,
                hand_targets,
                alpha=retarget_alpha,
                max_step=max_step,
                limits=limits,
            )
            if isinstance(smoothed_map, dict):
                with hand_lock:
                    if not isinstance(hand_targets_map, dict) or hand_targets_map.get(side) is hand_entry:
                        smoothed_map[side] = smoothed
            if node.backend == "v23" and logical_grip_targets:
                arm.grip_target = grip_target(closure, arm.grip_target, grippers_cfg)
                bin_trigger = arm.grip_target if arm.grip_target is not None else closure
            else:
                arm.grip_target = closure
                bin_trigger = closure
            if include_sim_joints and cfg.get("sim_joint"):
                command[cfg["sim_joint"]] = node._gripper_position(side, float(bin_trigger))
            binary_state_joint = cfg.get("binary_state_joint")
            binary_val = (
                binary_trigger_state(float(bin_trigger), binary_threshold)
                if binary_state_joint
                else None
            )
            rate_binary_state = (
                binary_val
                if binary_state_joint
                else (float(bin_trigger) if logical_grip_targets else None)
            )
            if _should_publish_hand_command(
                node, side, now, binary_state=rate_binary_state, bypass=bypass_hand_rate
            ):
                finger = JointState()
                finger.header.stamp = get_stamp_msg()
                finger.header.frame_id = proof
                finger.name = list(cfg["finger_joint_names"])
                finger.position = smoothed.tolist()
                if binary_state_joint and binary_val is not None:
                    finger.name.append(str(binary_state_joint))
                    finger.position.append(binary_val)
                if getattr(node, "cpp_full_body_active", False) and getattr(
                    node, "low_rate_hands_pub", None
                ) is not None:
                    finger.header.frame_id = f"{side}#{proof}"
                    node.low_rate_hands_pub.publish(finger)
                else:
                    node.finger_pubs[side].publish(finger)
            continue
        if isinstance(smoothed_map, dict):
            with hand_lock:
                smoothed_map.pop(side, None)

        if motion_grip or node.backend == "v23" and node.config["grippers"].get("logical_grip_targets"):
            if trigger is not None:
                arm.grip_target = grip_target(trigger, arm.grip_target, node.config["grippers"])
            trigger = arm.grip_target
        if trigger is None:
            continue
        if motion_grip:
            if _should_publish_hand_command(
                node, side, now, binary_state=float(trigger), bypass=True
            ):
                finger = JointState(name=[motion_grip.name], position=[trigger])
                finger.header.stamp = get_stamp_msg()
                node.finger_pubs[side].publish(finger)
            continue
        if node.config["grippers"].get("hand_command_mode") == "gripper":
            continuous = float(trigger if raw_trigger is None else raw_trigger)
            binary = binary_trigger_state(
                trigger,
                float(node.config["grippers"].get("binary_trigger_threshold", 0.5)),
            )
            if _should_publish_hand_command(
                node, side, now, binary_state=binary, bypass=bypass_hand_rate
            ):
                finger = JointState(name=["gripper", "gripper_bin"], position=[continuous, binary])
                finger.header.stamp = get_stamp_msg()
                finger.header.frame_id = proof
                node.finger_pubs[side].publish(finger)
            continue
        if node.config["grippers"].get("include_sim_joints", True):
            command[cfg["sim_joint"]] = node._gripper_position(side, trigger)
        binary_state_joint = cfg.get("binary_state_joint")
        binary_val = (
            binary_trigger_state(trigger, binary_threshold)
            if binary_state_joint
            else None
        )
        rate_binary_state = (
            binary_val
            if binary_state_joint
            else (float(trigger) if logical_grip_targets else None)
        )
        if _should_publish_hand_command(
            node, side, now, binary_state=rate_binary_state, bypass=bypass_hand_rate
        ):
            finger = JointState()
            finger.header.stamp = get_stamp_msg()
            finger.header.frame_id = proof
            finger.name = list(cfg["finger_joint_names"])
            cached = cached_open_closed
            if cached is not None and side in cached:
                opened, closed = cached[side]
            else:
                opened = np.asarray(cfg["finger_open"], dtype=float)
                closed = np.asarray(cfg["finger_closed"], dtype=float)
            finger.position = (opened + trigger * (closed - opened)).tolist()
            if binary_state_joint and binary_val is not None:
                finger.name.append(str(binary_state_joint))
                finger.position.append(binary_val)
            if getattr(node, "cpp_full_body_active", False) and getattr(
                node, "low_rate_hands_pub", None
            ) is not None:
                finger.header.frame_id = f"{side}#{proof}"
                node.low_rate_hands_pub.publish(finger)
            else:
                node.finger_pubs[side].publish(finger)


def command_seed(node: Any) -> dict[str, float] | None:
    required = (
        node.arms["right"].joint_names
        + node.arms["left"].joint_names
        + node.body.joint_names
    )
    if any(name not in node.joint_state for name in required):
        return None
    return {
        name: node.joint_state.get(
            name, node.last_command.get(name, node.initial_joints.get(name, 0.0))
        )
        for name in node.controlled_names
    }


def ensure_generic_targets(node: Any) -> None:
    for arm in node.arms.values():
        if arm.target_local is None:
            arm.target_local = node._relative_pose(
                node._link_pose(arm.base_index), node._link_pose(arm.ee_index)
            )
    if node.body.target_base is None:
        node.body.target_base = node._relative_pose(
            node._root_pose(), node._link_pose(node.body.torso_index)
        )


def publish_motion_aux(node: Any) -> None:
    arm_names = {n for arm in node.arms.values() for n in arm.joint_names}
    # One coherent sample survives keep-last QoS. Optional simulated
    # grippers are included only when the current hardware state has them;
    # separate real finger topics are published independently.
    values = {
        n: q
        for n, q in node.generic_aux_command.items()
        if n not in arm_names and n in node.joint_state
    }
    if values:
        msg = JointState(name=list(values), position=list(values.values()))
        msg.header.stamp = node.get_clock().now().to_msg()
        node.command_pub.publish(msg)


def publish_generic_grippers(node: Any, now: float) -> None:
    command: dict[str, float] = {}
    with _lock_for(node, "_hand_publish_lock"):
        node._update_grippers(command, now)
    if command:
        with _lock_for(node, "_command_state_lock"):
            node.generic_aux_command.update(command)
            node.last_command.update(command)


def _unpack_solver_command_input(
    message: JointState | bytes | bytearray | memoryview,
) -> tuple[int, int, int, str, Any, Any] | None:
    if isinstance(message, (bytes, bytearray, memoryview)):
        from middleware.core.recording.recording_cdr import read_joint_state

        raw = message if isinstance(message, bytes) else bytes(message)
        if len(raw) < 16 or raw[:2] not in (b"\x00\x00", b"\x00\x01"):
            return None
        try:
            fields = read_joint_state(raw)
        except ValueError:
            return None
        endian = "<" if raw[1] else ">"
        sec, nanosec, flen = struct.unpack_from(endian + "iII", fields.header_prefix, 4)
        frame_id = (
            fields.header_prefix[16 : 16 + flen - 1].decode("utf-8", errors="replace")
            if flen > 1
            else ""
        )
        stamp_ns = int(sec) * 1_000_000_000 + int(nanosec)
        return sec, nanosec, stamp_ns, frame_id, fields.name, fields.position
    sec = int(message.header.stamp.sec)
    nanosec = int(message.header.stamp.nanosec)
    stamp_ns = sec * 1_000_000_000 + nanosec
    frame_id = getattr(message.header, "frame_id", "") or ""
    return sec, nanosec, stamp_ns, frame_id, message.name, message.position


def generic_command_callback(
    node: Any,
    message: JointState | bytes,
    *,
    measure_clocks: Callable[[], tuple[int, int]] = _measure_clocks,
) -> None:
    metrics = getattr(node, "generic_command_pipeline", None)
    if metrics is None:
        forward_generic_command(node, message, measure_clocks=measure_clocks)
        return
    started = measure_clocks()
    if isinstance(message, (bytes, bytearray, memoryview)):
        raw_view = message if isinstance(message, bytes) else bytes(message)
        if len(raw_view) >= 12 and raw_view[:2] in (b"\x00\x00", b"\x00\x01"):
            s_sec, s_nsec = struct.unpack_from(
                "<iI" if raw_view[1] else ">iI", raw_view, 4
            )
            source_ns = int(s_sec) * 1_000_000_000 + int(s_nsec)
        else:
            source_ns = 0
    else:
        source_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
    received_wall_ns = time.time_ns()
    # This is observation only. Avoid an additional native ROS Clock.now()
    # read on the forwarding path. Simulated/foreign epoch headers cannot
    # be compared to wall time and must not masquerade as control latency.
    comparable = (
        source_ns > 0 and abs(received_wall_ns - source_ns) <= 86_400_000_000_000
    )
    source_age = (received_wall_ns - source_ns) / 1e6 if comparable else None
    state_lock = _lock_for(node, "_command_state_lock")
    with state_lock:
        metrics["received_total"] += 1
        metrics["last_received_monotonic_ns"] = started[0]
        metrics["last_received_source_stamp_ns"] = source_ns
        metrics["last_received_wall_ns"] = received_wall_ns
        metrics["last_receive_source_age_comparable"] = comparable
        metrics["source_age_incomparable_total"] += not comparable
        metrics["last_receive_source_age_ms"] = source_age
        previous_max = metrics["max_receive_source_age_ms"]
        if source_age is not None:
            metrics["max_receive_source_age_ms"] = (
                source_age if previous_max is None else max(previous_max, source_age)
            )
            metrics["_source_ages"].append((started[0], source_age))
    try:
        rejected = forward_generic_command(
            node, message, measure_clocks=measure_clocks
        )
        if rejected is not None:
            with state_lock:
                metrics["rejected"][rejected] = metrics["rejected"].get(rejected, 0) + 1
    except Exception:
        with state_lock:
            metrics["callback_errors"] += 1
        raise
    finally:
        finished = measure_clocks()
        with state_lock:
            _record_elapsed(
                metrics["callback"],
                finished[0] - started[0],
                finished[1] - started[1],
            )


def forward_generic_command(
    node: Any,
    message: JointState | bytes,
    *,
    measure_clocks: Callable[[], tuple[int, int]] = _measure_clocks,
) -> str | None:
    unpacked = _unpack_solver_command_input(message)
    if unpacked is None:
        return 'length_mismatch'
    msg_sec, msg_nanosec, stamp_ns, msg_frame_id, msg_names, msg_positions = unpacked
    state_lock = _lock_for(node, "_command_state_lock")
    with state_lock:
        if getattr(node, "intervention", None) and node.intervention.active:
            return 'intervention_active'
        if node.control_source != "vr":
            return 'source_not_vr'
        if node.source_feedback_pending:
            return 'source_feedback_pending'
        if node.backend == "motion":
            return 'motion_backend'  # Shared RTC output goes directly to the selected boundary.
        if len(msg_names) != len(msg_positions):
            return 'length_mismatch'
        if not all(math.isfinite(float(value)) for value in msg_positions):
            return 'nonfinite_position'
        measured_hold = node.backend == "v23"
        if measured_hold:
            if stamp_ns <= 0 or not -50_000_000 <= node.get_clock().now().nanoseconds - stamp_ns <= 250_000_000:
                return 'stale_solver_target'
        now = node._monotonic()
        node.generic_command_stamp = now
        node.generic_command_count += 1
        if not node.enabled:
            return 'disabled'
        if not node.hardware_ready:
            return 'hardware_not_ready'
        if node.homing:
            return 'homing'
        if not node._ensure_vr_feedback():
            return 'stale_feedback'
        if node.solver_rearm.blocked:
            if (node.hardware_ready and msg_frame_id != "solver_clutch_hold"
                    and node.solver_rearm.observe_solver_output(stamp_ns)):
                node.get_logger().info(
                    "fresh post-reset IK output received; release and press right Grip to resume"
                )
        merged = dict(zip(msg_names, (float(value) for value in msg_positions)))
        if measured_hold:
            if node.stop_reason:
                node.idle_holds.clear_latched()
                return 'measured_arm_hold'
            manual_sides = node._manual_arm_sides(now)
            if not manual_sides:
                return 'measured_arm_hold'
            # An independently tracked arm keeps its normal IK. Its untracked
            # partner holds its latched pose on the shared dual-arm command.
            held_feedback_ns = None
            for side, arm in node.arms.items():
                if side not in manual_sides:
                    held_feedback_ns = node.joint_state_source_ns
                    if not all(name in node.joint_state for name in arm.joint_names):
                        return 'stale_feedback'
                    merged.update(node.idle_holds.hold_for(side, arm.joint_names, node.joint_state))
        arms_active = (
            not node.solver_rearm.blocked
            and any(node.arms[side].active for side in ("right", "left"))
        )
        body_active = node.body.active
        if not arms_active:
            for arm in node.arms.values():
                for name in arm.joint_names:
                    merged[name] = float(
                        node.last_command.get(
                            name, node.joint_state.get(name, node.initial_joints.get(name, 0.0))
                        )
                    )
        merged.update(node.generic_aux_command)
        if not body_active:
            for name in node.body.joint_names:
                merged.pop(name, None)
    if arms_active or body_active:
        if not node._collision_command_allowed(merged, now):
            return 'collision'
    publish_lock = _lock_for(node, "_command_publish_lock")
    enforce_schema = should_enforce_full_joint_schema(node)
    pending_latched_holds: dict[str, float] | None = {} if enforce_schema else None
    with publish_lock:
        with (state_lock if (measured_hold or enforce_schema) else nullcontext()):
            if isinstance(message, (bytes, bytearray, memoryview)):
                stamp_msg = RosTimeMsg(sec=msg_sec, nanosec=msg_nanosec)
            else:
                stamp_msg = message.header.stamp
            if enforce_schema:
                output, output_values = build_full_schema_joint_state(
                    node,
                    merged,
                    stamp_msg,
                    frame_id=msg_frame_id,
                    out_latched_holds=pending_latched_holds,
                )
                if output is None or output_values is None:
                    return 'incomplete_joint_schema'
            else:
                output = JointState()
                output.header.stamp = stamp_msg
                output.header.frame_id = msg_frame_id
                output.name = list(merged)
                output.position = [merged[name] for name in output.name]
                output_values = merged
            if measured_hold:
                age_ns = node.get_clock().now().nanoseconds - stamp_ns
                if not -50_000_000 <= age_ns <= 250_000_000:
                    return 'stale_solver_target'
                now = node._monotonic()
                if held_feedback_ns is not None and not node._hold_sample_fresh(held_feedback_ns):
                    return 'stale_feedback'
                if not node._ordinary_vr_arm_output_allowed() or node._manual_arm_sides(now) != manual_sides:
                    return 'measured_arm_hold'
                cmd_state = state_group(node, "command")
                manual_solver_stamp = (
                    cmd_state.manual_solver_stamp_ns
                    if cmd_state is not None
                    else node._manual_solver_stamp_ns
                )
                last_arm_output_stamp = (
                    cmd_state.last_arm_output_stamp_ns
                    if cmd_state is not None
                    else node._last_arm_output_stamp_ns
                )
                overtake_pending = (
                    cmd_state.solver_overtake_pending
                    if cmd_state is not None
                    else getattr(node, "_solver_overtake_pending", False)
                )
                if stamp_ns <= manual_solver_stamp:
                    return 'measured_arm_hold'
                if stamp_ns <= last_arm_output_stamp:
                    # A recovering solver can arrive just behind a feedback hold.
                    # Bump overtake state once per transition so repeated older
                    # samples cannot endlessly reset manual_solver_seen and
                    # starve both solver output and feedback holds.
                    hold_max_age_ns = (
                        node._measured_arm_hold_max_age_ns()
                        if hasattr(node, "_measured_arm_hold_max_age_ns")
                        else MEASURED_ARM_HOLD_MAX_AGE_NS
                    )
                    if age_ns <= hold_max_age_ns and not overtake_pending:
                        if cmd_state is not None:
                            cmd_state.solver_overtake_pending = True
                            cmd_state.manual_solver_stamp_ns = stamp_ns
                            cmd_state.manual_solver_seen = now
                        else:
                            node._solver_overtake_pending = True
                            node._manual_solver_stamp_ns = stamp_ns
                            node._manual_solver_seen = now
                    return 'measured_arm_hold'
            metrics = getattr(node, 'generic_command_pipeline', None)

        if metrics is None:
            publish_started_ns = time.monotonic_ns()
            node.command_pub.publish(output)
            record_action_publish_gap(node, publish_started_ns)
        else:
            started = measure_clocks()
            try:
                node.command_pub.publish(output)
            except Exception:
                with state_lock:
                    metrics['publish_errors'] += 1
                raise
            finally:
                finished = measure_clocks()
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
                metrics['last_published_source_stamp_ns'] = stamp_ns
                record_action_publish_gap(node, started[0], metrics=metrics)
        with state_lock:
            node.last_command.update(output_values)
            if pending_latched_holds is not None:
                node._release_latched_holds = dict(pending_latched_holds)
            if measured_hold:
                seen_now = node._monotonic()
                cmd_state = state_group(node, "command")
                if cmd_state is not None:
                    cmd_state.solver_overtake_pending = False
                    cmd_state.last_arm_output_stamp_ns = stamp_ns
                    cmd_state.manual_solver_stamp_ns = stamp_ns
                    cmd_state.manual_solver_seen = seen_now
                else:
                    node._solver_overtake_pending = False
                    node._last_arm_output_stamp_ns = stamp_ns
                    node._manual_solver_stamp_ns = stamp_ns
                    node._manual_solver_seen = seen_now
                node.idle_holds.clear_latched(manual_sides)
    return None


def generic_control_tick(
    node: Any,
    now: float,
    feedback_fresh: bool,
    command: dict[str, float] | None,
) -> None:
    if not node.enabled or command is None:
        if node.homing:
            if node.backend == "motion":
                node.motion_home_cancel_pub.publish(Bool(data=True))
            node.solver_rearm.homing_complete()
        # A missing waist sample can release the body controller while a
        # complete, fresh arm-only hold is waiting for the next tick.
        node._release_all(send_base_zero=node.base_zero_pending,
                          discard_pending_hold=not node.enabled or node.homing)
        node.homing = False
        node.base_zero_pending = False
        if getattr(node, "cpp_full_body_active", False):
            node._sync_cpp_low_rate_state()
        node._publish_status(now, feedback_fresh)
        return

    node._ensure_generic_targets()
    if node._home_gesture_triggered(now):
        if node._request_home_gesture_reset():
            node._publish_status(now, feedback_fresh)
            return
        node._set_generic_home_targets()
    if node.homing:
        if node.backend == "motion":
            node._motion_home_tick(now, feedback_fresh)
            return
        node._update_homing(command)
        command.update(node.generic_aux_command)
        if not node._collision_command_allowed(command, now):
            if getattr(node, "cpp_full_body_active", False):
                node._sync_cpp_low_rate_state()
            node._publish_status(now, feedback_fresh)
            return
        if getattr(node, "cpp_full_body_active", False):
            homing_names = node._homing_joint_names()
            homing_payload = {
                name: float(command[name]) for name in homing_names if name in command
            }
            with _lock_for(node, "_command_state_lock"):
                node.last_command.update(homing_payload)
            node._sync_cpp_low_rate_state(aux_targets=homing_payload, force=True)
        else:
            publish_homing_command(node, command, fallback_to_last=True)
        node._publish_target_poses()
        if getattr(node, "_aux_hand_timer", None) is None:
            node._publish_generic_grippers(now)
        node._publish_status(now, feedback_fresh)
        return

    (
        left_base_requested,
        arms_requested,
        base_allowed,
        body_requested,
    ) = evaluate_clutch_and_base_gates(node, now, use_solver_clutch=True)

    model_lock = _lock_for(node, "_model_lock")
    state_lock = _lock_for(node, "_command_state_lock")
    body_command: dict[str, float] = {}
    if body_requested:
        with model_lock:
            if not node.body.active:
                if getattr(node, "cpp_full_body_active", False):
                    node._sync_model()
                node._engage_body()
            node._update_body(body_command)
        with state_lock:
            node.generic_aux_command.update(body_command)
            node.last_command.update(body_command)
    elif node.body.active:
        with state_lock:
            node.body.active = False
            for name in node.body.joint_names:
                node.generic_aux_command.pop(name, None)
        clear_body_reference(node, clear_smoothed=True)
        node.get_logger().info("head/left clutch released: waist + yaw hold")
    else:
        with state_lock:
            for name in node.body.joint_names:
                node.generic_aux_command.pop(name, None)

    neck_command: dict[str, float] = {}
    node._update_neck_joints(neck_command, now)
    if neck_command:
        with state_lock:
            node.generic_aux_command.update(neck_command)
            node.last_command.update(neck_command)

    _publish_or_block_base(
        node,
        now,
        base_allowed=base_allowed,
        left_base_requested=left_base_requested,
    )

    arm_was_active = any(arm.active for arm in node.arms.values())
    with model_lock:
        for side in ("right", "left"):
            arm = node.arms[side]
            pose_fresh = now - arm.pose_stamp <= float(node.control["pose_timeout"])
            arm_hw_enabled = (
                node.is_arm_control_enabled(side)
                if callable(getattr(node, "is_arm_control_enabled", None))
                else bool((getattr(node, "hardware_group_enabled", None) or {}).get(side, True))
            )
            if arms_requested and pose_fresh and arm_hw_enabled:
                if not arm.active:
                    node._engage_arm(arm)
                if arm.active:
                    node._update_arm_target(arm)
            elif arm.active:
                arm.active = False
                arm.reference_vr = None
                arm.reference_local_ee = None
                arm.target_world = None
            elif not arms_requested:
                if arm.target_local is None or (node.body.active and node.external_ik):
                    arm.target_local = node._relative_pose(
                        node._link_pose(arm.base_index), node._link_pose(arm.ee_index)
                    )
    if (
        arms_requested
        and not arm_was_active
        and any(arm.active for arm in node.arms.values())
    ):
        node.get_logger().info(
            f"right clutch engaged: {node.backend} controller owns both arms"
        )
    # 灵巧手指令始终常驻下发，食指扳机按压即可实时连续开合（无需持续按住 Grip 离合）
    if getattr(node, "_aux_hand_timer", None) is None:
        node._publish_generic_grippers(now)

    # Always publish all three finite tasks before syncing C++ clutch/rearm flags
    # so the solver never enables tracking on a stale pre-press ee_targets pose.
    node._publish_target_poses()
    if node.backend == "motion":
        node._publish_motion_aux()
    elif getattr(node, "cpp_full_body_active", False):
        node._sync_cpp_low_rate_state(aux_targets=body_command | neck_command)
    elif node.backend == "v23" and (body_command or neck_command):
        node._publish_independent_body(body_command | neck_command, now)

    node._publish_status(now, feedback_fresh)


def control_tick(
    node: Any,
    *,
    measure_clocks: Callable[[], tuple[int, int]] = _measure_clocks,
) -> None:
    metrics = getattr(node, "control_tick_metrics", None)
    if metrics is None:
        control_tick_body(node, measure_clocks=measure_clocks)
        return
    metrics["ticks"] += 1
    if metrics["ticks"] % metrics["sample_every_ticks"]:
        control_tick_body(node, measure_clocks=measure_clocks)
        return
    started = measure_clocks()
    sample = dict(sync_model=(0, 0), actual_head_fk=(0, 0))
    set_state_field(node, "command", "control_tick_sample", "_control_tick_sample", sample)
    try:
        control_tick_body(node, measure_clocks=measure_clocks)
    finally:
        finished = measure_clocks()
        total = finished[0] - started[0], finished[1] - started[1]
        sample["remainder"] = tuple(
            total[i] - sample["sync_model"][i] - sample["actual_head_fk"][i]
            for i in (0, 1)
        )
        sample["total"] = total
        for name, elapsed in sample.items():
            _record_elapsed(metrics["stages"][name], *elapsed)
        metrics["sampled_ticks"] += 1
        set_state_field(node, "command", "control_tick_sample", "_control_tick_sample", None)


def _publisher_has_subscribers(publisher: Any) -> bool:
    if publisher is None:
        return False
    count_fn = getattr(publisher, "get_subscription_count", None)
    if not callable(count_fn):
        return True
    try:
        return int(count_fn()) > 0
    except (TypeError, ValueError):
        return True


def _should_sync_and_publish_actual(
    node: Any, intervention: Any = _UNSET
) -> bool:
    """Skip idle 100 Hz PyBullet sync/FK during non-VR intervention or C++ full-body mode if unobserved."""
    if intervention is _UNSET:
        intervention = getattr(node, "intervention", None)
    if getattr(node, "cpp_full_body_active", False) and not (
        intervention and getattr(intervention, "granted", False)
    ):
        if any(arm.active for arm in node.arms.values()) or node.body.active or node.homing:
            return True
        return any(
            _publisher_has_subscribers(getattr(node, attr, None))
            for attr in ("actual_pub", "record_actual_pub", "head_visualization_pub")
        )
    if not (intervention and getattr(intervention, "active", False)):
        return True
    if getattr(intervention, "granted", False):
        return True
    return any(
        _publisher_has_subscribers(getattr(node, attr, None))
        for attr in ("actual_pub", "record_actual_pub", "head_visualization_pub")
    )


def control_tick_body(
    node: Any,
    *,
    measure_clocks: Callable[[], tuple[int, int]] = _measure_clocks,
) -> None:
    now = node._monotonic()
    feedback_fresh = now - node.joint_state_stamp <= float(
        node.control["joint_state_timeout"]
    )
    intervention = getattr(node, "intervention", None)
    command = node._command_seed() if feedback_fresh else None
    if command is not None and _should_sync_and_publish_actual(node, intervention=intervention):
        sample = get_state_field(node, "command", "control_tick_sample", "_control_tick_sample", None)
        if sample is None:
            node._sync_model()
            node._publish_actual_poses()
        else:
            started = measure_clocks()
            node._sync_model()
            finished = measure_clocks()
            sample["sync_model"] = finished[0] - started[0], finished[1] - started[1]
            started = measure_clocks()
            node._publish_actual_poses()
            finished = measure_clocks()
            sample["actual_head_fk"] = (
                finished[0] - started[0],
                finished[1] - started[1],
            )
    if node.solver_rearm.blocked and node._input_fresh(node.arms["right"], now):
        right_grip = node._clutch_pressed(node.arms["right"])
        if node.solver_rearm.observe_clutch(right_grip):
            node.get_logger().info(
                "right Grip pressed after post-home reset; IK control rearmed"
            )
    if intervention and intervention.active:
        intervention.tick(now, feedback_fresh and node.hardware_ready)
        return
    if node.control_source != "vr" or node.source_feedback_pending:
        node._publish_status(now, feedback_fresh)
        return
    if not node.hardware_ready:
        if getattr(node, "head_base_follower", None) is not None:
            node.head_base_follower.reset()
            node.head_base_state = "hardware_not_ready"
            node._stop_base_if_pending()
        if any(arm.active for arm in node.arms.values()) or node.body.active:
            node._release_all(send_base_zero=node.base_zero_pending)
            node.base_zero_pending = False
        node._publish_status(now, feedback_fresh)
        return
    if node.backend == "v23" and not getattr(node, "cpp_full_body_active", False):
        with _lock_for(node, "_command_state_lock"):
            has_pending_hold = node.idle_holds.pending is not None
        if has_pending_hold:
            node._flush_measured_arm_hold()
    if node.backend != "motion" and node.enabled and not node.homing and not node._ensure_vr_feedback():
        return
    node._generic_control_tick(now, feedback_fresh, command)

