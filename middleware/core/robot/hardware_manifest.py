"""Live hardware manifest inference and profile-vs-hardware mismatch detection from ROS observations."""
from __future__ import annotations

import re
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


_PUBLIC_ARM_JOINT_RE = re.compile(r"^(?:left|right)_joint_\d+$")


def _arm_joints_satisfied(
    expected_joints: list[str],
    obs_set: set[str],
    *,
    reject_extra_public_arms: bool = False,
) -> tuple[bool, list[str]]:
    missing_arms = [j for j in expected_joints if j not in obs_set]
    if not missing_arms:
        if reject_extra_public_arms:
            exp_set = set(expected_joints)
            extra = [j for j in sorted(obs_set) if _PUBLIC_ARM_JOINT_RE.fullmatch(j) and j not in exp_set]
            if extra:
                return False, extra
        return True, []
    left_group = [j for j in expected_joints if j.endswith("_L") or "left" in j.lower()]
    right_group = [j for j in expected_joints if j.endswith("_R") or "right" in j.lower()]
    complete_arm = (
        (bool(left_group) and all(j in obs_set for j in left_group))
        or (bool(right_group) and all(j in obs_set for j in right_group))
    )
    if complete_arm and reject_extra_public_arms:
        exp_set = set(expected_joints)
        extra = [j for j in sorted(obs_set) if _PUBLIC_ARM_JOINT_RE.fullmatch(j) and j not in exp_set]
        if extra:
            return False, extra
    matched_arms = len(expected_joints) - len(missing_arms)
    enough_partial = (
        complete_arm
        if (left_group or right_group)
        else matched_arms >= max(1, (len(expected_joints) + 1) // 2)
    )
    return enough_partial, missing_arms


def _detect_profile_mismatch(
    *,
    active_profile_id: str,
    expected_arm_joints: list[str],
    expected_waist_joints: list[str],
    observed_joint_names: list[str],
    expected_public_arm_joints: list[str] = (),  # type: ignore[assignment]
    expected_public_waist_joints: list[str] = (),  # type: ignore[assignment]
) -> dict[str, Any] | None:
    profile = str(active_profile_id or "").strip().lower()
    expected_model = _detect_model_from_joints(expected_waist_joints) or (
        profile if profile in {"x1", "x1l"} else None
    )
    observed_model = _detect_model_from_joints(observed_joint_names)
    if (
        observed_model in {"x1", "x1l"}
        and (expected_model is not None or bool(profile))
        and expected_model != observed_model
    ):
        return {
            "kind": "model_signature_mismatch",
            "expected_profile": profile or (expected_model or ""),
            "expected_model": expected_model or profile,
            "observed_model": observed_model,
            "message": (
                f"当前激活配置为 {profile or expected_model}，但实机硬件特征为 {observed_model}，"
                "请切换对应机器人配置后再控制"
            ),
        }
    if (expected_arm_joints or expected_public_arm_joints) and observed_joint_names:
        obs_set = set(observed_joint_names)
        model_ok = False
        missing_model: list[str] = []
        if expected_arm_joints:
            model_ok, missing_model = _arm_joints_satisfied(expected_arm_joints, obs_set)
        if not model_ok and expected_public_arm_joints:
            pub_ok, pub_diff = _arm_joints_satisfied(
                list(expected_public_arm_joints),
                obs_set,
                reject_extra_public_arms=True,
            )
            if pub_ok:
                return None
            if not expected_arm_joints:
                missing_model = pub_diff
        if not model_ok:
            return {
                "kind": "missing_expected_arm_joints",
                "expected_profile": profile,
                "missing_joints": missing_model[:14],
                "message": (
                    f"实机关节反馈缺少配置 {profile} 期望的 {len(missing_model)} 个手臂关节，"
                    f"例如 {', '.join(missing_model[:4])}"
                ),
            }
    return None


def infer_manifest_from_observations(
    *,
    active_profile_id: str = "",
    expected_arm_joints: list[str] | tuple[str, ...] = (),
    expected_waist_joints: list[str] | tuple[str, ...] = (),
    expected_public_arm_joints: list[str] | tuple[str, ...] = (),
    expected_public_waist_joints: list[str] | tuple[str, ...] = (),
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
    pub_arms = [str(n) for n in expected_public_arm_joints if n]
    pub_waist = [str(n) for n in expected_public_waist_joints if n]

    controllable: dict[str, bool] = {}
    enabled: dict[str, bool] = {}
    sources: list[str] = []

    if isinstance(live_drag, dict):
        robot_connected = live_drag.get("robot_connected")
        if robot_connected is False:
            for grp in ("left_arm", "right_arm"):
                enabled[grp] = False
                controllable[grp] = False
            if (
                isinstance(live_drag.get("waist_enabled"), bool)
                or isinstance(live_drag.get("waist_control_enabled"), bool)
            ):
                enabled["waist"] = False
                controllable["waist"] = False
        for key, grp in (("left", "left_arm"), ("right", "right_arm")):
            obj = live_drag.get(key)
            if isinstance(obj, dict):
                has_en = isinstance(obj.get("enabled"), bool)
                has_ctrl = isinstance(obj.get("control_enabled"), bool)
                if has_en or has_ctrl:
                    g_en = bool(obj.get("enabled", True)) and (robot_connected is not False)
                    g_ctrl = (bool(obj["control_enabled"]) if has_ctrl else g_en) and g_en
                    enabled[grp] = g_en
                    controllable[grp] = g_ctrl
        has_w_en = isinstance(live_drag.get("waist_enabled"), bool)
        has_w_ctrl = isinstance(live_drag.get("waist_control_enabled"), bool)
        if has_w_en or has_w_ctrl:
            w_en = bool(live_drag.get("waist_enabled", True)) and (robot_connected is not False)
            w_ctrl = (bool(live_drag["waist_control_enabled"]) if has_w_ctrl else w_en) and w_en
            enabled["waist"] = w_en
            controllable["waist"] = w_ctrl
        if controllable:
            sources.append("drag_status")

    if isinstance(live_caps, dict):
        drag_disconnected = isinstance(live_drag, dict) and live_drag.get("robot_connected") is False
        for raw_key, value in live_caps.items():
            if raw_key == "source":
                continue
            if isinstance(value, bool):
                canon = _GROUP_ALIASES.get(str(raw_key), str(raw_key))
                # Never allow static/configured teleop capabilities to override a live
                # hardware driver disabled, disconnected, or read-only report from /status/arms/drag.
                if drag_disconnected and canon in {"left_arm", "right_arm", "waist"}:
                    controllable[canon] = False
                elif canon in enabled and not enabled[canon]:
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
        expected_public_arm_joints=pub_arms,
        expected_public_waist_joints=pub_waist,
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
