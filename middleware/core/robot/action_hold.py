"""Universal fixed-order action schema and release-latched measured hold."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import yaml


_PROFILE_SCHEMA_CACHE: dict[tuple[str, int], tuple[tuple[str, ...], frozenset[str], str | None]] = {}


def resolve_action_positions(
    order: tuple[str, ...],
    requested: dict[str, float],
    observed: dict[str, float],
    latched_holds: dict[str, float] | None = None,
) -> tuple[list[float], dict[str, float]] | None:
    """Gate missing axes on fresh feedback and latch one constant hold per release.

    Actively requested axes clear their hold entry. Uncommanded axes require
    finite measured feedback in ``observed`` (preventing dead-sensor fills),
    latch the first finite measured value on transition, and keep that constant
    hold until re-commanded or reset (preventing both stale pre-release targets
    and per-tick gravity creep).
    """
    if not requested:
        return None
    prev_holds = latched_holds or {}
    next_holds = dict(prev_holds)
    positions: list[float] = []
    try:
        for name in order:
            if name in requested:
                val = float(requested[name])
                if not math.isfinite(val):
                    return None
                positions.append(val)
                next_holds.pop(name, None)
            elif name in observed:
                obs_val = float(observed[name])
                if not math.isfinite(obs_val):
                    return None
                prior = prev_holds.get(name)
                if prior is not None and math.isfinite(float(prior)):
                    hold_val = float(prior)
                else:
                    hold_val = obs_val
                    next_holds[name] = hold_val
                positions.append(hold_val)
            else:
                return None
    except (TypeError, ValueError):
        return None
    return positions, next_holds


def action_positions(
    order: tuple[str, ...],
    requested: dict[str, float],
    observed: dict[str, float],
    latched_holds: dict[str, float] | None = None,
) -> list[float] | None:
    """Convenience wrapper returning ordered finite action positions only."""
    resolved = resolve_action_positions(order, requested, observed, latched_holds)
    return None if resolved is None else resolved[0]


def profile_arm_joints(teleop: dict[str, Any]) -> tuple[str, ...]:
    """Return ordered arm joint names from ``arm_teleop.yaml`` (right, left, then any extras)."""
    arms = teleop.get("arms") or {}
    if not isinstance(arms, dict):
        return ()
    ordered_sides = list(dict.fromkeys(["right", "left", *arms.keys()]))
    names: list[str] = []
    for side in ordered_sides:
        cfg = arms.get(side)
        if isinstance(cfg, dict):
            for name in cfg.get("joint_names") or ():
                if name:
                    names.append(str(name))
    return tuple(dict.fromkeys(names))


def profile_action_joints(teleop: dict[str, Any]) -> tuple[str, ...]:
    """Derive the full controlled joint schema for any existing or future robot profile."""
    names: list[str] = list(profile_arm_joints(teleop))
    body = teleop.get("body") or {}
    if isinstance(body, dict):
        if body.get("enabled", False):
            for name in body.get("waist_joint_names") or ():
                if name:
                    names.append(str(name))
        if body.get("neck_tracking_enabled", True):
            for name in body.get("neck_joint_names") or ():
                if name:
                    names.append(str(name))
    grippers = teleop.get("grippers") or {}
    if isinstance(grippers, dict) and grippers.get("include_sim_joints", True):
        ordered_sides = list(dict.fromkeys(["right", "left", *grippers.keys()]))
        for side in ordered_sides:
            cfg = grippers.get(side)
            if isinstance(cfg, dict):
                sim_joint = cfg.get("sim_joint")
                if isinstance(sim_joint, str) and sim_joint:
                    names.append(sim_joint)
    return tuple(dict.fromkeys(names))


def load_profile_action_schema(
    profile_dir: str | Path,
) -> tuple[tuple[str, ...], frozenset[str], str | None]:
    """Load and cache ``(action_joints, arm_joints, arm_command_layout)`` from a profile dir."""
    teleop_path = Path(profile_dir) / "arm_teleop.yaml"
    try:
        mtime_ns = teleop_path.stat().st_mtime_ns
    except OSError:
        return (), frozenset(), None
    key = (str(teleop_path), mtime_ns)
    cached = _PROFILE_SCHEMA_CACHE.get(key)
    if cached is not None:
        return cached
    from adapters.core.profile_inheritance import load_profile_yaml

    teleop = load_profile_yaml(teleop_path)
    result = (
        profile_action_joints(teleop),
        frozenset(profile_arm_joints(teleop)),
        (teleop.get("control") or {}).get("arm_command_layout"),
    )
    _PROFILE_SCHEMA_CACHE[key] = result
    return result
