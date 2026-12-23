"""Capability-driven feature flags replacing hardcoded 'x1' / 'x1l' profile name checks."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any


_DEFAULT_ACTION_ORDER_X1L: tuple[str, ...] = (
    *(f"Joint{i}_R" for i in range(1, 8)),
    *(f"Joint{i}_L" for i in range(1, 8)),
    "JGJ_Joint",
    "QGJ_Joint",
    "YGJ_Joint",
    "QG_Joint",
)


def _extract_profile_id(obj: Any) -> str:
    if isinstance(obj, str):
        return obj.strip()
    if not isinstance(obj, dict):
        return ""
    for key in ("profile_id", "robot_name"):
        val = obj.get(key)
        if isinstance(val, str) and val.strip():
            return val.strip()
    legacy = obj.get("legacy_control_profile")
    if isinstance(legacy, str) and legacy.strip():
        return Path(legacy).name
    active_dir = obj.get("active_profile_dir")
    if isinstance(active_dir, str) and active_dir.strip():
        return Path(active_dir).name
    local_robot = obj.get("local_robot")
    if isinstance(local_robot, dict):
        val = local_robot.get("profile_id")
        if isinstance(val, str) and val.strip():
            return val.strip()
    return ""


def _extract_capabilities(obj: Any) -> dict[str, Any]:
    if not isinstance(obj, dict):
        return {}
    caps = obj.get("capabilities")
    if isinstance(caps, dict):
        return dict(caps)
    raw_json = obj.get("capabilities_json")
    if isinstance(raw_json, str) and raw_json.strip():
        try:
            parsed = json.loads(raw_json)
            if isinstance(parsed, dict):
                return parsed
        except ValueError:
            pass
    local_robot = obj.get("local_robot")
    if isinstance(local_robot, dict):
        return _extract_capabilities(local_robot)
    # Try loading from explicit profile directory if present.
    for dir_key in ("legacy_control_profile", "active_profile_dir"):
        pdir = obj.get(dir_key)
        if isinstance(pdir, str) and pdir.strip():
            teleop_path = Path(pdir) / "arm_teleop.yaml"
            if teleop_path.is_file():
                try:
                    from adapters.core.profile_inheritance import load_profile_yaml

                    data = load_profile_yaml(teleop_path)
                    if isinstance(data.get("capabilities"), dict):
                        return dict(data["capabilities"])
                except Exception:
                    pass
    return {}


def build_profile_capabilities(teleop_config: dict[str, Any] | None, profile_id: str = "") -> dict[str, Any]:
    """Compute normalized capability dict to embed in session metadata and runtime configs."""
    cfg = teleop_config if isinstance(teleop_config, dict) else {}
    explicit = cfg.get("capabilities") if isinstance(cfg.get("capabilities"), dict) else {}
    pid = str(profile_id or "").strip().lower()
    body = cfg.get("body") if isinstance(cfg.get("body"), dict) else {}
    arms = cfg.get("arms") if isinstance(cfg.get("arms"), dict) else {}
    right_names = list((arms.get("right") or {}).get("joint_names") or ())
    left_names = list((arms.get("left") or {}).get("joint_names") or ())
    waist_names = list(body.get("waist_joint_names") or ())
    joint_order = list(explicit.get("action_completion_joint_order") or ())
    if not joint_order and (right_names or left_names or waist_names):
        joint_order = [*right_names, *left_names, *waist_names]

    return {
        "action_label_provenance": bool(
            explicit.get("action_label_provenance", pid == "x1")
        ),
        "recorder_action_completion": bool(
            explicit.get("recorder_action_completion", pid == "x1l")
        ),
        "normal_recording_priority": bool(
            explicit.get("normal_recording_priority", pid in {"x1", "x1l"})
        ),
        "parallel_bundle_transcode": bool(
            explicit.get("parallel_bundle_transcode", True)
        ),
        "v23_legacy_intervention_topics": bool(
            explicit.get(
                "v23_legacy_intervention_topics",
                bool((cfg.get("control") or {}).get("legacy_intervention")) or pid in {"x1", "x1l"},
            )
        ),
        "action_completion_joint_order": joint_order,
    }


def uses_action_label_provenance(config_or_metadata: dict[str, Any] | None) -> bool:
    """Whether ordinary captures record action provenance labels."""
    if not isinstance(config_or_metadata, dict):
        return False
    caps = _extract_capabilities(config_or_metadata)
    if "action_label_provenance" in caps:
        return bool(caps["action_label_provenance"])
    return _extract_profile_id(config_or_metadata) == "x1"


def uses_recorder_action_completion(
    metadata: dict[str, Any] | None,
    recording_topics: Any = None,
) -> bool:
    """Whether ordinary captures run NaN-waist completion buffering."""
    if not isinstance(metadata, dict) or metadata.get("capture_mode"):
        return False
    caps = _extract_capabilities(metadata)
    if "recorder_action_completion" in caps:
        enabled = bool(caps["recorder_action_completion"])
    else:
        enabled = _extract_profile_id(metadata) == "x1l"
    if not enabled:
        return False
    if recording_topics is not None:
        topics_set = set(recording_topics)
        if ("/action/joint_states", "sensor_msgs/msg/JointState") not in topics_set or (
            "/observation/joint_states",
            "sensor_msgs/msg/JointState",
        ) not in topics_set:
            return False
    return True


def resolve_action_completion_joint_order(metadata: dict[str, Any] | None) -> tuple[str, ...]:
    """Return configured body joint order for recorder action completion."""
    caps = _extract_capabilities(metadata)
    order = caps.get("action_completion_joint_order")
    if isinstance(order, (list, tuple)) and order:
        return tuple(str(name) for name in order if name)
    return _DEFAULT_ACTION_ORDER_X1L


def uses_normal_recording_priority(config: dict[str, Any] | None) -> bool:
    """Whether recording readers run at elevated media priority instead of nice=5."""
    from ..config import isolated_control_process_enabled

    if not isinstance(config, dict) or not isolated_control_process_enabled(config):
        return False
    caps = _extract_capabilities(config)
    if "normal_recording_priority" in caps:
        return bool(caps["normal_recording_priority"])
    return _extract_profile_id(config) in {"x1", "x1l"}


def allows_parallel_bundle_transcode(job_or_profile: dict[str, Any] | str | None) -> bool:
    """Whether background bundle encoders may use unused cores under SCHED_IDLE."""
    if isinstance(job_or_profile, dict):
        caps = _extract_capabilities(job_or_profile)
        if "parallel_bundle_transcode" in caps:
            return bool(caps["parallel_bundle_transcode"])
    pid = _extract_profile_id(job_or_profile).lower()
    if not pid:
        return False
    return pid in {"x1", "x1l"} or pid.startswith("x1")


def uses_v23_legacy_intervention_topics(
    teleop_config: dict[str, Any] | None,
    profile_name: str = "",
) -> bool:
    """Whether v23 teleop subscribes/publishes legacy intervention ownership topics."""
    cfg = teleop_config if isinstance(teleop_config, dict) else {}
    caps = cfg.get("capabilities") if isinstance(cfg.get("capabilities"), dict) else {}
    if "v23_legacy_intervention_topics" in caps:
        return bool(caps["v23_legacy_intervention_topics"])
    if (cfg.get("control") or {}).get("legacy_intervention"):
        return True
    return str(profile_name or "").strip().lower() in {"x1", "x1l"}
