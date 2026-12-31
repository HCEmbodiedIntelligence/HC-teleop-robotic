"""Lightweight loader/diff helper for Git-tracked middleware/config.yaml + runtime/local_state.yaml."""

from __future__ import annotations

import copy
import os
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
REPO_DEFAULT_CONFIG_PATH = (REPO_ROOT / "middleware" / "config.yaml").resolve()
_REPO_RUNTIME_ROOTS = (
    (REPO_ROOT / "runtime").resolve(),
    (REPO_ROOT / "middleware" / "runtime").resolve(),
)


def site_root() -> Path:
    return Path(os.environ.get("HC_TELEOP_CONFIG_DIR") or Path.home() / "HC-teleop-config").expanduser().resolve()


def default_config_path() -> Path:
    explicit = os.environ.get("HC_MIDDLEWARE_CONFIG")
    if explicit:
        return Path(explicit).expanduser().resolve()
    site = site_root() / "middleware/config.yaml"
    return site if site.is_file() else REPO_DEFAULT_CONFIG_PATH


def _path_is_writable_or_creatable(path: Path) -> bool:
    try:
        probe = path
        while not probe.exists() and probe != probe.parent:
            probe = probe.parent
        st = probe.stat()
        return (st.st_mode & 0o222) != 0 and os.access(probe, os.W_OK)
    except OSError:
        return False


def resolve_runtime_root() -> Path:
    """Return writable runtime directory, respecting HC_TELEOP_RUNTIME_DIR and read-only .deb installs."""
    runtime_env = os.environ.get("HC_TELEOP_RUNTIME_DIR", "").strip()
    if runtime_env:
        return Path(runtime_env).expanduser().resolve()
    default_runtime = (REPO_ROOT / "runtime").resolve()
    if _path_is_writable_or_creatable(default_runtime):
        return default_runtime
    geteuid = getattr(os, "geteuid", None)
    if callable(geteuid) and geteuid() == 0:
        return Path("/var/lib/hc-teleop-robotic")
    xdg = os.environ.get("XDG_STATE_HOME", "").strip()
    base = Path(xdg).expanduser() if xdg else (Path.home() / ".local" / "state")
    return (base / "hc-teleop-robotic").resolve()


def resolve_runtime_path(raw: str | Path, config_dir: Path) -> Path:
    """Resolve a config path, remapping repo-local runtime/* defaults onto HC_TELEOP_RUNTIME_DIR."""
    path = Path(str(raw)).expanduser()
    if path.is_absolute():
        return path.resolve()
    candidate = (Path(config_dir) / path).resolve()
    runtime_root = resolve_runtime_root()
    site = site_root()
    if Path(config_dir).resolve() == site / "middleware":
        for prefix in (site / "runtime", site / "middleware/runtime"):
            if candidate.is_relative_to(prefix):
                return runtime_root / candidate.relative_to(prefix)
    if runtime_root != _REPO_RUNTIME_ROOTS[0]:
        for repo_rt in _REPO_RUNTIME_ROOTS:
            if candidate == repo_rt:
                return runtime_root
            if candidate.is_relative_to(repo_rt):
                return (runtime_root / candidate.relative_to(repo_rt)).resolve()
    return candidate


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
    if resolved == site_root() / "middleware/config.yaml":
        return site_root() / "state/local_state.yaml"
    if resolved == REPO_DEFAULT_CONFIG_PATH:
        return (resolve_runtime_root() / "local_state.yaml").resolve()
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
