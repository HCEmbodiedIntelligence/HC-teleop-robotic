from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any

import numpy as np
try:
    from sensor_msgs.msg import JointState, Joy
except ModuleNotFoundError:
    JointState = object  # type: ignore[misc,assignment]
    Joy = object  # type: ignore[misc,assignment]

from .pose_prediction import BoundedPosePredictor


MEASURED_ARM_HOLD_MAX_AGE_NS = 30_000_000


def measured_arm_feedback_fresh(
    now_ns: int,
    stamp_ns: int,
    max_age_ns: int = MEASURED_ARM_HOLD_MAX_AGE_NS,
) -> bool:
    # Match the allowed ROS clock lead while preserving the original sample stamp.
    return stamp_ns > 0 and -20_000_000 <= now_ns - stamp_ns <= max_age_ns


class MeasuredHoldCadence:
    """One pending feedback sample and per-arm latched hold targets."""
    def __init__(self, rate_hz: float):
        self.period = 1.0 / rate_hz
        self.latched: dict[str, dict[str, float]] = {}
        self.clear()

    def clear(self) -> None:
        self.pending: JointState | None = None
        self.next_due = float("-inf")
        self.latched.clear()

    def clear_latched(self, sides=None) -> None:
        if sides is None:
            self.latched.clear()
            return
        for side in sides:
            self.latched.pop(side, None)

    def latch(self, side: str, values: dict[str, float]) -> None:
        self.latched[side] = {name: float(value) for name, value in values.items()}

    def hold_for(self, side: str, names, measured: dict[str, float]) -> dict[str, float]:
        names = tuple(names)
        cached = self.latched.get(side)
        if cached is not None and all(name in cached for name in names):
            return {name: cached[name] for name in names}
        latched = {name: float(measured[name]) for name in names}
        self.latched[side] = latched
        return dict(latched)

    def take(self, now: float) -> JointState | None:
        # Phase-locked jitter window: admit 100 Hz hardware streams across normal
        # +-4.5 ms DDS transport jitter while still capping >100 Hz sources to rate_hz.
        if now + self.period * .45 < self.next_due:
            return None
        sample, self.pending = self.pending, None
        return sample

    def sent(self, now: float) -> None:
        # Advance the phase-locked deadline by one period in steady state, but
        # earn no burst credit after a >0.5-period scheduling stall.
        if self.next_due < now - self.period * .5:
            self.next_due = now + self.period
        else:
            self.next_due += self.period


@dataclass
class ArmRuntime:
    name: str
    joint_names: list[str]
    joint_indices: list[int]
    dof_indices: list[int]
    lower: np.ndarray
    upper: np.ndarray
    ee_index: int
    base_index: int
    pose: tuple[np.ndarray, np.ndarray] | None = None
    pose_stamp: float = 0.0
    joy: Joy | None = None
    joy_stamp: float = 0.0
    trigger_present: bool = False
    grip_target: float | None = None
    active: bool = False
    clutch_latched: bool = False
    pose_source_ns: int = 0
    predictor: BoundedPosePredictor = field(default_factory=BoundedPosePredictor)
    reference_vr: tuple[np.ndarray, np.ndarray] | None = None
    reference_axis_mapping: np.ndarray | None = None
    reference_local_ee: tuple[np.ndarray, np.ndarray] | None = None
    target_local: tuple[np.ndarray, np.ndarray] | None = None
    target_world: tuple[np.ndarray, np.ndarray] | None = None
    last_solution: np.ndarray | None = None
    position_error: float = 0.0
    orientation_error: float = 0.0
    ik_converged: bool = True
    ik_within_tolerance: bool = True
    ik_rejections: int = 0
    ik_rejection_total: int = 0
    ik_seed: str = "feedback"
    ik_damping: float = 0.0
    last_ik_log: float = 0.0
    last_ik_attempt: float = 0.0
    last_reseed_attempt: float = 0.0
    recovery_solution: np.ndarray | None = None
    recovery_seed: str = ""
    reseed_target_position: np.ndarray | None = None
    reseed_target_orientation: np.ndarray | None = None


@dataclass
class BodyRuntime:
    joint_names: list[str]
    joint_indices: list[int]
    dof_indices: list[int]
    lower: np.ndarray
    upper: np.ndarray
    torso_index: int
    head_pose: tuple[np.ndarray, np.ndarray] | None = None
    head_stamp: float = 0.0
    active: bool = False
    reference_head: tuple[np.ndarray, np.ndarray] | None = None
    reference_torso: tuple[np.ndarray, np.ndarray] | None = None
    target_base: tuple[np.ndarray, np.ndarray] | None = None
    last_solution: np.ndarray | None = None
    lift_error: float = 0.0
    pitch_error: float = 0.0
    forward_error: float = 0.0
    target_link_index: int | None = None
    reference_target_link: tuple[np.ndarray, np.ndarray] | None = None
    target_head_local: tuple[np.ndarray, np.ndarray] | None = None
    smoothed_head_pose: tuple[np.ndarray, np.ndarray] | None = None
    yaw_offset: int | None = None
    reference_yaw: float | None = None


@dataclass
class CommandPipelineState:
    """Command timing, solver overtake tracking, and status/frame caches."""

    action_last_published_monotonic_ns: int = 0
    action_publish_gap_over_50ms_total: int = 0
    action_publish_gap_max_ms: float = 0.0
    last_action_gap_warn_ns: int = 0
    last_arm_output_stamp_ns: int = 0
    manual_solver_stamp_ns: int = 0
    manual_solver_seen: float = -math.inf
    solver_overtake_pending: bool = False
    control_tick_sample: dict[str, tuple[int, int]] | None = None
    arm_base_frame_id: str | None = None
    last_status_transition_key: tuple[Any, ...] | None = None


@dataclass
class ClutchHomingState:
    """Clutch transition edge tracking and startup/gesture homing state."""

    clutch_solver_held: bool = False
    clutch_resume_pending: bool = False
    prev_left_grip: bool = False
    prev_resume_requested: bool = False
    home_gesture_latched: bool = False
    home_gesture_armed: bool = False
    home_gesture_started_at: float | None = None
    homing: bool = False
    homing_velocity: dict[str, float] = field(default_factory=dict)
    homing_last_time: float = 0.0
    homing_target_reached_time: float | None = None
    initial_homing_done: bool = False
    motion_home_request_ns: int = 0
    motion_home_done: bool = False


@dataclass
class CollisionState:
    """Self-collision guard configuration, calibrated pairs, and latch status."""

    cpp_guard: Any | None = None
    enabled: bool = True
    min_distance: float = 0.02
    home_tolerance: float = 0.008
    latch_until_release: bool = True
    check_intra_arm: bool = False
    check_inter_arm: bool = True
    check_arm_body: bool = True
    escape_epsilon: float = 1.0e-5
    pairs: list[tuple[int, int]] = field(default_factory=list)
    clearances: dict[tuple[int, int], float] = field(default_factory=dict)
    links: set[int] = field(default_factory=set)
    blocked: bool = False
    pair: str = ""
    distance: float = math.inf
    rejections: int = 0
    escape_mode: bool = False
    wait_right_release: bool = False
    wait_left_release: bool = False
    last_log: float = 0.0
    last_reset: float = 0.0


@dataclass
class HandRetargetState:
    """Dexterous hand retargeting cache, VR targets, and publish rate state."""

    retarget_sides: set[str] = field(default_factory=set)
    retarget_config: dict[str, Any] | None = None
    finger_limits: dict[str, list[tuple[float, float]]] = field(default_factory=dict)
    open_closed: dict[str, tuple[np.ndarray, np.ndarray]] = field(default_factory=dict)
    vr_targets: dict[str, tuple[np.ndarray, float, float]] = field(default_factory=dict)
    smoothed_fingers: dict[str, np.ndarray] = field(default_factory=dict)
    last_publish_time: dict[str, float] = field(default_factory=dict)
    last_binary_state: dict[str, float] = field(default_factory=dict)


@dataclass
class TeleopState:
    """Composed explicit runtime state attached at RobotArmTeleopNode.state."""

    command: CommandPipelineState = field(default_factory=CommandPipelineState)
    clutch_homing: ClutchHomingState = field(default_factory=ClutchHomingState)
    collision: CollisionState = field(default_factory=CollisionState)
    hand: HandRetargetState = field(default_factory=HandRetargetState)


def _ensure_node_state(obj: Any) -> TeleopState:
    state = obj.__dict__.get("state")
    if not isinstance(state, TeleopState):
        state = TeleopState()
        obj.__dict__["state"] = state
    return state


class StateAlias:
    """Backward-compatible property descriptor forwarding to node.state.<group>.<attr>."""

    def __init__(self, group: str, attr: str) -> None:
        self.group = group
        self.attr = attr

    def __get__(self, obj: Any, objtype: Any = None) -> Any:
        if obj is None:
            return self
        return getattr(getattr(_ensure_node_state(obj), self.group), self.attr)

    def __set__(self, obj: Any, value: Any) -> None:
        setattr(getattr(_ensure_node_state(obj), self.group), self.attr, value)


def state_group(node: Any, group: str) -> Any | None:
    """Return composed state sub-group if present on node, else None for stubs."""
    state = getattr(node, "state", None)
    return getattr(state, group, None) if isinstance(state, TeleopState) else None


def get_state_field(
    node: Any, group: str, attr: str, legacy_attr: str, default: Any = None
) -> Any:
    """Read state field from node.state.<group>.<attr> with SimpleNamespace fallback."""
    sub = state_group(node, group)
    if sub is not None:
        return getattr(sub, attr)
    return getattr(node, legacy_attr, default)


def set_state_field(
    node: Any, group: str, attr: str, legacy_attr: str, value: Any
) -> None:
    """Write state field into node.state.<group>.<attr> with SimpleNamespace fallback."""
    sub = state_group(node, group)
    if sub is not None:
        setattr(sub, attr, value)
        return
    setattr(node, legacy_attr, value)
