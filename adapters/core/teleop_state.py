from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
try:
    from sensor_msgs.msg import JointState, Joy
except ModuleNotFoundError:
    JointState = object  # type: ignore[misc,assignment]
    Joy = object  # type: ignore[misc,assignment]

from .pose_prediction import BoundedPosePredictor


MEASURED_ARM_HOLD_MAX_AGE_NS = 30_000_000


def measured_arm_feedback_fresh(now_ns: int, stamp_ns: int) -> bool:
    # Match the allowed ROS clock lead while preserving the original sample stamp.
    return stamp_ns > 0 and -20_000_000 <= now_ns - stamp_ns <= MEASURED_ARM_HOLD_MAX_AGE_NS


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
        # Allow normal arrival jitter near the deadline. An early send still
        # spends its full period, so it cannot raise the sustained output rate.
        if now + self.period * .25 < self.next_due:
            return None
        sample, self.pending = self.pending, None
        return sample

    def sent(self, now: float) -> None:
        # A scheduling stall earns no credit to send a burst on recovery.
        self.next_due = max(now, self.next_due) + self.period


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
class IkCandidate:
    joints: np.ndarray
    position_error: float
    orientation_error: float
    converged: bool
    accepted: bool
    minimum_limit_margin: float
    damping: float
    seed_name: str
    score: float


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
