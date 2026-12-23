"""Unified hardware self-description manifest parsing, inference, and mismatch detection."""
from __future__ import annotations

import json
import math
import time
from typing import Any


MANIFEST_TOPIC = "/status/hardware/manifest"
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


def parse_hardware_manifest(raw_json: str | dict[str, Any] | None) -> dict[str, Any] | None:
    """Validate and normalize an authoritative `/status/hardware/manifest` payload."""
    if raw_json is None:
        return None
    if isinstance(raw_json, dict):
        data = raw_json
    else:
        try:
            data = json.loads(str(raw_json))
        except (ValueError, TypeError):
            return None
    if not isinstance(data, dict):
        return None
    schema = str(data.get("schema") or data.get("schema_version") or MANIFEST_SCHEMA)
    if schema and not schema.startswith("hc-hardware-manifest/"):
        return None

    def _normalize_bool_map(obj: Any) -> dict[str, bool]:
        out: dict[str, bool] = {}
        if not isinstance(obj, dict):
            return out
        for k, v in obj.items():
            if isinstance(v, bool):
                out[_GROUP_ALIASES.get(str(k), str(k))] = v
        return out

    joint_names = [
        str(n) for n in (data.get("joint_names") or ()) if isinstance(n, str) and n.strip()
    ]
    raw_limits = data.get("kinematic_limits")
    kinematic_limits: dict[str, dict[str, float]] = {}
    if isinstance(raw_limits, dict):
        for jname, lim in raw_limits.items():
            if not isinstance(lim, dict):
                continue
            parsed: dict[str, float] = {}
            for key in ("lower", "upper", "max_velocity", "max_acceleration"):
                val = lim.get(key)
                if isinstance(val, (int, float)) and math.isfinite(float(val)):
                    parsed[key] = float(val)
            if parsed:
                kinematic_limits[str(jname)] = parsed

    domain_id = data.get("domain_id")
    if not (isinstance(domain_id, int) and not isinstance(domain_id, bool)):
        domain_id = None

    return {
        "schema": schema or MANIFEST_SCHEMA,
        "source": "explicit_manifest",
        "robot_model": str(data.get("robot_model") or "").strip().lower() or None,
        "urdf_digest": str(data.get("urdf_digest") or "").strip() or None,
        "domain_id": domain_id,
        "enabled_groups": _normalize_bool_map(data.get("enabled_groups")),
        "controllable_groups": _normalize_bool_map(data.get("controllable_groups")),
        "joint_names": joint_names,
        "kinematic_limits": kinematic_limits,
        "updated_at": time.time(),
    }


def _detect_model_from_joints(joint_names: list[str] | tuple[str, ...] | set[str]) -> str | None:
    jset = {str(n) for n in joint_names if n}
    if _X1L_WAIST_SIGNATURE and _X1L_WAIST_SIGNATURE <= jset:
        return "x1l"
    if _X1_WAIST_SIGNATURE and _X1_WAIST_SIGNATURE <= jset:
        return "x1"
    return None


def _detect_profile_mismatch(
    *,
    active_profile_id: str,
    expected_arm_joints: list[str],
    expected_waist_joints: list[str],
    observed_joint_names: list[str],
    explicit_model: str | None,
) -> dict[str, Any] | None:
    profile = str(active_profile_id or "").strip().lower()
    expected_model = _detect_model_from_joints(expected_waist_joints) or (
        profile if profile in {"x1", "x1l"} else None
    )
    observed_model = explicit_model or _detect_model_from_joints(observed_joint_names)
    if expected_model in {"x1", "x1l"} and observed_model in {"x1", "x1l"} and expected_model != observed_model:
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
        if len(missing_arms) >= max(4, len(expected_arm_joints) // 2):
            return {
                "kind": "missing_expected_arm_joints",
                "expected_profile": profile,
                "missing_joints": missing_arms[:14],
                "message": (
                    f"实机关节反馈缺少配置 {profile} 期望的 {len(missing_arms)} 个手臂关节"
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
    explicit_manifest: dict[str, Any] | None = None,
    ros_domain_id: int | None = None,
) -> dict[str, Any]:
    """Synthesize a unified live hardware manifest from explicit and observed sources."""
    obs_joints = list(dict.fromkeys(str(n) for n in observed_joint_names if n))
    exp_arms = [str(n) for n in expected_arm_joints if n]
    exp_waist = [str(n) for n in expected_waist_joints if n]

    controllable: dict[str, bool] = {}
    enabled: dict[str, bool] = {}
    sources: list[str] = []
    robot_model: str | None = None
    kinematic_limits: dict[str, dict[str, float]] = {}
    urdf_digest: str | None = None
    manifest_domain: int | None = ros_domain_id

    if isinstance(drag_status, dict):
        left_obj = drag_status.get("left")
        right_obj = drag_status.get("right")
        if isinstance(left_obj, dict) and isinstance(left_obj.get("control_enabled"), bool):
            controllable["left_arm"] = left_obj["control_enabled"]
            enabled["left_arm"] = bool(left_obj.get("enabled", True))
        if isinstance(right_obj, dict) and isinstance(right_obj.get("control_enabled"), bool):
            controllable["right_arm"] = right_obj["control_enabled"]
            enabled["right_arm"] = bool(right_obj.get("enabled", True))
        if isinstance(drag_status.get("waist_control_enabled"), bool):
            w_en = bool(drag_status.get("waist_enabled", True))
            enabled["waist"] = w_en
            controllable["waist"] = w_en and drag_status["waist_control_enabled"]
        if controllable:
            sources.append("drag_status")

    if isinstance(teleop_capabilities, dict):
        for raw_key, value in teleop_capabilities.items():
            if raw_key == "source":
                continue
            if isinstance(value, bool):
                canon = _GROUP_ALIASES.get(str(raw_key), str(raw_key))
                controllable[canon] = value
        src = str(teleop_capabilities.get("source") or "teleop_status")
        if src not in sources:
            sources.append(src)

    explicit_model: str | None = None
    if isinstance(explicit_manifest, dict):
        explicit_model = explicit_manifest.get("robot_model")
        if explicit_model:
            robot_model = str(explicit_model)
        if explicit_manifest.get("urdf_digest"):
            urdf_digest = str(explicit_manifest["urdf_digest"])
        if explicit_manifest.get("domain_id") is not None:
            manifest_domain = explicit_manifest["domain_id"]
        if explicit_manifest.get("joint_names"):
            obs_joints = list(dict.fromkeys([*explicit_manifest["joint_names"], *obs_joints]))
        enabled.update(explicit_manifest.get("enabled_groups") or {})
        controllable.update(explicit_manifest.get("controllable_groups") or {})
        kinematic_limits.update(explicit_manifest.get("kinematic_limits") or {})
        sources.insert(0, "explicit_manifest")

    if robot_model is None:
        robot_model = _detect_model_from_joints(obs_joints)

    mismatch = _detect_profile_mismatch(
        active_profile_id=active_profile_id,
        expected_arm_joints=exp_arms,
        expected_waist_joints=exp_waist,
        observed_joint_names=obs_joints,
        explicit_model=explicit_model,
    )

    return {
        "schema": MANIFEST_SCHEMA,
        "source": sources[0] if sources else "none",
        "sources": sources,
        "active_profile_id": str(active_profile_id or ""),
        "robot_model": robot_model,
        "urdf_digest": urdf_digest,
        "domain_id": manifest_domain,
        "enabled_groups": enabled,
        "controllable_groups": controllable,
        "joint_names": obs_joints,
        "kinematic_limits": kinematic_limits,
        "profile_mismatch": mismatch,
        "updated_at": time.time(),
    }
