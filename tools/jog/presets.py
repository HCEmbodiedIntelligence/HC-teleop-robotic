"""按机型隔离存储与加载自定义腰部预设姿态。"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from typing import Any

from .profiles import RobotWaistProfile, WaistPreset, clamp


def default_waist_presets_path() -> Path:
    """Return the JSON path used to store per-robot custom waist presets."""
    env_path = str(os.environ.get("HC_WAIST_PRESETS_PATH") or "").strip()
    if env_path:
        return Path(env_path)
    if sys.platform == "win32":
        appdata = Path(os.environ.get("APPDATA") or (Path.home() / "AppData" / "Roaming"))
        return appdata / "HCTeleop" / "waist_presets.json"
    return Path.home() / ".config" / "hc_teleop" / "waist_presets.json"


def _read_presets_store(path: Path) -> dict[str, Any]:
    if not path.is_file():
        return {"version": 1, "robots": {}}
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return {"version": 1, "robots": {}}
    if not isinstance(raw, dict):
        return {"version": 1, "robots": {}}
    robots = raw.get("robots")
    if not isinstance(robots, dict):
        robots = {}
    return {"version": 1, "robots": dict(robots)}


def _write_presets_store(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=".waist_presets_", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(data, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
        os.replace(tmp_name, path)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def _validate_joint_map(profile: RobotWaistProfile, raw_joints: Any) -> dict[str, float] | None:
    if not isinstance(raw_joints, dict) or not profile.joints:
        return None
    clamped: dict[str, float] = {}
    for spec in profile.joints:
        val = raw_joints.get(spec.name)
        if not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            return None
        clamped[spec.name] = round(clamp(float(val), spec.lower_rad, spec.upper_rad), 6)
    return clamped


def _builtin_presets_for_profile(profile: RobotWaistProfile) -> list[WaistPreset]:
    if profile.waist_presets:
        return list(profile.waist_presets)
    if profile.recorded_waist_rad:
        return [
            WaistPreset(
                preset_id=f"{profile.robot_id}_recorded",
                label="腰部慢速去记录位",
                joints_rad=dict(profile.recorded_waist_rad),
                builtin=True,
            )
        ]
    return []


def load_waist_presets_for_profile(
    profile: RobotWaistProfile,
    path: Path | None = None,
) -> list[WaistPreset]:
    """Load built-in presets followed by validated custom presets for this robot_id."""
    presets = _builtin_presets_for_profile(profile)
    store = _read_presets_store(path or default_waist_presets_path())
    entries = store["robots"].get(profile.robot_id)
    if not isinstance(entries, list):
        return presets
    for idx, item in enumerate(entries):
        if not isinstance(item, dict):
            continue
        label = str(item.get("label") or "").strip()
        if not label:
            continue
        joints = _validate_joint_map(profile, item.get("joints_rad"))
        if joints is None:
            continue
        preset_id = str(item.get("preset_id") or "").strip() or f"custom_{idx}"
        presets.append(
            WaistPreset(
                preset_id=preset_id,
                label=label,
                joints_rad=joints,
                builtin=False,
            )
        )
    return presets


def save_custom_waist_preset(
    profile: RobotWaistProfile,
    label: str,
    joints_rad: dict[str, float],
    path: Path | None = None,
) -> WaistPreset:
    """Validate and atomically save a custom waist preset isolated under profile.robot_id."""
    clean_label = str(label or "").strip()
    if not clean_label:
        raise ValueError("预设名称不能为空")
    validated = _validate_joint_map(profile, joints_rad)
    if validated is None:
        raise ValueError("腰部实测关节数据不完整或无效")

    target_path = path or default_waist_presets_path()
    store = _read_presets_store(target_path)
    raw_list = store["robots"].get(profile.robot_id)
    entries: list[dict[str, Any]] = [dict(x) for x in raw_list if isinstance(x, dict)] if isinstance(raw_list, list) else []

    existing_ids = {str(e.get("preset_id") or "").strip() for e in entries}
    base_id = f"custom_{int(time.time() * 1000)}"
    preset_id = base_id
    suffix = 1
    while preset_id in existing_ids:
        preset_id = f"{base_id}_{suffix}"
        suffix += 1
    updated = False
    for entry in entries:
        if str(entry.get("label") or "").strip() == clean_label:
            preset_id = str(entry.get("preset_id") or "").strip() or preset_id
            entry["preset_id"] = preset_id
            entry["label"] = clean_label
            entry["joints_rad"] = validated
            updated = True
            break
    if not updated:
        entries.append(
            {
                "preset_id": preset_id,
                "label": clean_label,
                "joints_rad": validated,
            }
        )
    store["robots"][profile.robot_id] = entries
    _write_presets_store(target_path, store)
    return WaistPreset(
        preset_id=preset_id,
        label=clean_label,
        joints_rad=validated,
        builtin=False,
    )


def delete_custom_waist_preset(
    profile: RobotWaistProfile,
    preset_id: str,
    path: Path | None = None,
) -> bool:
    """Remove a custom waist preset for profile.robot_id and return True if removed."""
    target_path = path or default_waist_presets_path()
    if not target_path.is_file():
        return False
    store = _read_presets_store(target_path)
    raw_list = store["robots"].get(profile.robot_id)
    if not isinstance(raw_list, list):
        return False
    kept = [
        entry
        for entry in raw_list
        if isinstance(entry, dict) and str(entry.get("preset_id") or "").strip() != preset_id
    ]
    if len(kept) == len(raw_list):
        return False
    store["robots"][profile.robot_id] = kept
    _write_presets_store(target_path, store)
    return True
