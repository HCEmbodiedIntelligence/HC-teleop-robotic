"""Live hardware manifest inference and profile-vs-hardware mismatch detection from ROS observations."""
from __future__ import annotations

import time
from typing import Any


MANIFEST_SCHEMA = "hc-hardware-manifest/v1"

_X1_WAIST_SIGNATURE = frozenset(("leg_1", "leg_2", "zhi"))
_X1L_WAIST_SIGNATURE = frozenset(("JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"))

_GROUP_ALIASES = {
    "right": "right_arm",
    "right_arm": "right_arm",
    "left": "left_arm",
    "left_arm": "left_arm",
    "waist": "waist",
    "chassis": "chassis",
    "hands": "hands",
}


def _detect_model_from_joints(joint_names: list[str] | tuple[str, ...] | set[str]) -> str | None:
    jset = {str(n) for n in joint_names if n}
    if _X1L_WAIST_SIGNATURE <= jset:
        return "x1l"
    if _X1_WAIST_SIGNATURE <= jset:
        return "x1"
    return None


def _detect_profile_mismatch(
    *,
    active_profile_id: str,
    expected_arm_joints: list[str],
    expected_waist_joints: list[str],
    observed_joint_names: list[str],
) -> dict[str, Any] | None:
    profile = str(active_profile_id or "").strip().lower()
    expected_model = _detect_model_from_joints(expected_waist_joints) or (
        profile if profile in {"x1", "x1l"} else None
    )
    observed_model = _detect_model_from_joints(observed_joint_names)
    if (
        expected_model in {"x1", "x1l"}
        and observed_model in {"x1", "x1l"}
        and expected_model != observed_model
    ):
        return {
            "kind": "model_signature_mismatch",
            "expected_profile": profile or expected_model,
            "expected_model": expected_model,
            "observed_model": observed_model,
            "message": (
                f"当前激活配置为 {profile or expected_model}，但实机硬件特征为 {observed_model}，"
                "请切换对应机器人配置后再控制"
            ),
        }
    if expected_arm_joints and observed_joint_names:
        obs_set = set(observed_joint_names)
        missing_arms = [j for j in expected_arm_joints if j not in obs_set]
        if missing_arms:
            left_group = [j for j in expected_arm_joints if j.endswith("_L") or "left" in j.lower()]
            right_group = [j for j in expected_arm_joints if j.endswith("_R") or "right" in j.lower()]
            complete_arm = (
                (bool(left_group) and all(j in obs_set for j in left_group))
                or (bool(right_group) and all(j in obs_set for j in right_group))
            )
            matched_arms = len(expected_arm_joints) - len(missing_arms)
            # Allow full single-arm bringup/debugging when an entire side group is present;
            # flag partial/wrong-robot observations (e.g. only 3/14 joints matching).
            enough_partial = (
                complete_arm
                if (left_group or right_group)
                else matched_arms >= max(1, (len(expected_arm_joints) + 1) // 2)
            )
            if not enough_partial:
                return {
                    "kind": "missing_expected_arm_joints",
                    "expected_profile": profile,
                    "missing_joints": missing_arms[:14],
                    "message": (
                        f"实机关节反馈缺少配置 {profile} 期望的 {len(missing_arms)} 个手臂关节，"
                        f"例如 {', '.join(missing_arms[:4])}"
                    ),
                }
    return None


def infer_manifest_from_observations(
    *,
    active_profile_id: str = "",
    expected_arm_joints: list[str] | tuple[str, ...] = (),
    expected_waist_joints: list[str] | tuple[str, ...] = (),
    observed_joint_names: list[str] | tuple[str, ...] = (),
    drag_status: dict[str, Any] | None = None,
    teleop_capabilities: dict[str, Any] | None = None,
    ros_domain_id: int | None = None,
    observed_joint_age_s: float | None = None,
    max_joint_age_s: float = 5.0,
    drag_status_age_s: float | None = None,
    teleop_capabilities_age_s: float | None = None,
    max_status_age_s: float = 10.0,
) -> dict[str, Any]:
    """Synthesize live hardware status from real joint_states, drag_status, and teleop topics."""
    joints_stale = (
        observed_joint_age_s is not None
        and float(observed_joint_age_s) > float(max_joint_age_s)
    )
    drag_stale = (
        drag_status_age_s is not None
        and float(drag_status_age_s) > float(max_status_age_s)
    )
    caps_stale = (
        teleop_capabilities_age_s is not None
        and float(teleop_capabilities_age_s) > float(max_status_age_s)
    )
    obs_joints = [] if joints_stale else list(dict.fromkeys(str(n) for n in observed_joint_names if n))
    live_drag = None if drag_stale else drag_status
    live_caps = None if caps_stale else teleop_capabilities
    exp_arms = [str(n) for n in expected_arm_joints if n]
    exp_waist = [str(n) for n in expected_waist_joints if n]

    controllable: dict[str, bool] = {}
    enabled: dict[str, bool] = {}
    sources: list[str] = []

    if isinstance(live_drag, dict):
        left_obj = live_drag.get("left")
        right_obj = live_drag.get("right")
        if isinstance(left_obj, dict) and isinstance(left_obj.get("control_enabled"), bool):
            l_en = bool(left_obj.get("enabled", True))
            enabled["left_arm"] = l_en
            controllable["left_arm"] = l_en and left_obj["control_enabled"]
        if isinstance(right_obj, dict) and isinstance(right_obj.get("control_enabled"), bool):
            r_en = bool(right_obj.get("enabled", True))
            enabled["right_arm"] = r_en
            controllable["right_arm"] = r_en and right_obj["control_enabled"]
        if isinstance(live_drag.get("waist_control_enabled"), bool):
            w_en = bool(live_drag.get("waist_enabled", True))
            enabled["waist"] = w_en
            controllable["waist"] = w_en and live_drag["waist_control_enabled"]
        if controllable:
            sources.append("drag_status")

    if isinstance(live_caps, dict):
        for raw_key, value in live_caps.items():
            if raw_key == "source":
                continue
            if isinstance(value, bool):
                canon = _GROUP_ALIASES.get(str(raw_key), str(raw_key))
                # Never allow static/configured teleop capabilities to override a live
                # hardware driver disabled or read-only report from /status/arms/drag.
                if canon in enabled and not enabled[canon]:
                    controllable[canon] = False
                elif canon in controllable:
                    controllable[canon] = bool(controllable[canon] and value)
                else:
                    controllable[canon] = value
        src = str(live_caps.get("source") or "teleop_status")
        if src not in sources:
            sources.append(src)

    robot_model = _detect_model_from_joints(obs_joints)
    mismatch = _detect_profile_mismatch(
        active_profile_id=active_profile_id,
        expected_arm_joints=exp_arms,
        expected_waist_joints=exp_waist,
        observed_joint_names=obs_joints,
    )

    return {
        "schema": MANIFEST_SCHEMA,
        "source": sources[0] if sources else "none",
        "sources": sources,
        "active_profile_id": str(active_profile_id or ""),
        "robot_model": robot_model,
        "domain_id": ros_domain_id,
        "enabled_groups": enabled,
        "controllable_groups": controllable,
        "joint_names": obs_joints,
        "joint_observation_stale": joints_stale,
        "drag_status_stale": drag_stale,
        "teleop_capabilities_stale": caps_stale,
        "profile_mismatch": mismatch,
        "updated_at": time.time(),
    }
