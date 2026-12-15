"""Backward-compatible re-export shim; use ``middleware.core.robot.action_hold`` instead."""

from .action_hold import (
    action_positions as x1l_action_positions,
    resolve_action_positions as resolve_x1l_action_positions,
)

X1L_WAIST_JOINTS = frozenset(("JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"))
X1L_ACTION_JOINTS = X1L_WAIST_JOINTS.union(
    f"Joint{i}_{side}" for side in ("R", "L") for i in range(1, 8)
)

__all__ = [
    "X1L_ACTION_JOINTS",
    "X1L_WAIST_JOINTS",
    "resolve_x1l_action_positions",
    "x1l_action_positions",
]
