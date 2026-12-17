"""Lightweight loader/diff helper for Git-tracked middleware/config.yaml + runtime/local_state.yaml."""

from __future__ import annotations

import copy
import os
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
REPO_DEFAULT_CONFIG_PATH = (REPO_ROOT / "middleware" / "config.yaml").resolve()


def deep_merge_dicts(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    """Recursively merge *override* onto *base* without mutating either input."""
    merged = copy.deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = deep_merge_dicts(merged[key], value)
        else:
            merged[key] = copy.deepcopy(value)
    return merged


def compute_dict_override_diff(base: dict[str, Any], target: dict[str, Any]) -> dict[str, Any]:
    """Return minimal nested dict of keys in *target* that differ from *base*."""
    diff: dict[str, Any] = {}
    for key, target_val in target.items():
        if key not in base:
            diff[key] = copy.deepcopy(target_val)
            continue
        base_val = base[key]
        if isinstance(target_val, dict) and isinstance(base_val, dict):
            # If target omits keys that existed in base, store full target dict to preserve exact shape
            if set(base_val.keys()) - set(target_val.keys()):
                if target_val != base_val:
                    diff[key] = copy.deepcopy(target_val)
            else:
                sub = compute_dict_override_diff(base_val, target_val)
                if sub:
                    diff[key] = sub
        elif target_val != base_val:
            diff[key] = copy.deepcopy(target_val)
    return diff


def resolve_local_state_path(config_path: str | Path) -> Path | None:
    """Return gitignored runtime/local_state.yaml when operating on tracked middleware/config.yaml."""
    env_override = os.environ.get("HC_LOCAL_STATE_FILE", "").strip()
    if env_override.lower() in {"off", "none", "false", "0"}:
        return None
    if env_override:
        return Path(env_override).expanduser().resolve()
    resolved = Path(config_path).expanduser().resolve()
    if resolved == REPO_DEFAULT_CONFIG_PATH:
        runtime_dir = os.environ.get("HC_TELEOP_RUNTIME_DIR", "").strip()
        base_runtime = Path(runtime_dir).expanduser().resolve() if runtime_dir else (REPO_ROOT / "runtime")
        return (base_runtime / "local_state.yaml").resolve()
    return None


def load_host_config_raw(config_path: str | Path) -> dict[str, Any]:
    """Read host config YAML and overlay runtime/local_state.yaml when applicable."""
    resolved = Path(config_path).expanduser().resolve()
    base: dict[str, Any] = {}
    if resolved.is_file():
        loaded = yaml.safe_load(resolved.read_text(encoding="utf-8"))
        if isinstance(loaded, dict):
            base = loaded
        elif loaded is not None:
            raise ValueError(f"host config {resolved} root must be a YAML mapping")
    local_path = resolve_local_state_path(resolved)
    if local_path is not None and local_path.is_file():
        overlay = yaml.safe_load(local_path.read_text(encoding="utf-8"))
        if isinstance(overlay, dict):
            base = deep_merge_dicts(base, overlay)
        elif overlay is not None:
            raise ValueError(f"local state {local_path} root must be a YAML mapping")
    return base
