"""X1L fixed-order action frames. Only explicitly requested axes are commands."""

import math


# Match the deployed model by its complete schema. The ROS mux also runs in
# processes which receive just the ROS configuration, without a profile ID.
X1L_WAIST_JOINTS = frozenset(("JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"))
X1L_ACTION_JOINTS = X1L_WAIST_JOINTS.union(
    f"Joint{i}_{side}" for side in ("R", "L") for i in range(1, 8)
)


def x1l_action_positions(
    order: tuple[str, ...],
    requested: dict[str, float],
    observed: dict[str, float],
) -> list[float] | None:
    """Gate missing axes on feedback, without turning feedback into targets."""
    if not requested:
        return None
    positions = []
    try:
        for name in order:
            if name in requested:
                positions.append(float(requested[name]))
            elif name in observed and math.isfinite(float(observed[name])):
                positions.append(math.nan)
            else:
                return None
    except (TypeError, ValueError):
        return None
    return positions
