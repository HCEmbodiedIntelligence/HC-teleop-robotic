"""Locate and load compiled C++17 Pinocchio extensions and executables."""

from __future__ import annotations

import importlib
import os
from pathlib import Path
import sys
from types import ModuleType


_REPO_ROOT = Path(__file__).resolve().parents[2]
_CACHED_MODULE: ModuleType | None = None
_LOAD_ATTEMPTED = False


def _candidate_python_dirs(repo_root: Path = _REPO_ROOT) -> list[Path]:
    py_ver = f"python{sys.version_info.major}.{sys.version_info.minor}"
    roots: list[Path] = []
    env_install = os.environ.get("HC_MOTION_INSTALL")
    if env_install:
        roots.append(Path(env_install))
    roots.extend(
        [
            repo_root / "runtime" / "motion" / "install",
            repo_root / "install_motion",
        ]
    )
    candidates: list[Path] = []
    for base in roots:
        for rel in (
            Path("humanoid_motion_server") / "local" / "lib" / py_ver / "dist-packages",
            Path("humanoid_motion_server") / "lib" / py_ver / "site-packages",
            Path("local") / "lib" / py_ver / "dist-packages",
            Path("lib") / py_ver / "site-packages",
        ):
            cand = base / rel
            if cand.is_dir():
                candidates.append(cand)
    return candidates


def load_v23_ik_cpp() -> ModuleType | None:
    """Import ``humanoid_motion_server._v23_ik_cpp`` if built and enabled."""
    global _CACHED_MODULE, _LOAD_ATTEMPTED
    if os.environ.get("HC_NATIVE_EXT", "1") == "0":
        return None
    if _CACHED_MODULE is not None:
        return _CACHED_MODULE
    if _LOAD_ATTEMPTED:
        return None
    _LOAD_ATTEMPTED = True

    try:
        mod = importlib.import_module("humanoid_motion_server._v23_ik_cpp")
        if hasattr(mod, "PinocchioKinematicsModel"):
            _CACHED_MODULE = mod
            return mod
    except ImportError:
        pass

    for path in _candidate_python_dirs():
        path_str = str(path)
        if path_str not in sys.path:
            sys.path.insert(0, path_str)
    importlib.invalidate_caches()
    sys.modules.pop("humanoid_motion_server", None)
    sys.modules.pop("humanoid_motion_server._v23_ik_cpp", None)
    try:
        mod = importlib.import_module("humanoid_motion_server._v23_ik_cpp")
        if hasattr(mod, "PinocchioKinematicsModel"):
            _CACHED_MODULE = mod
            return mod
    except ImportError:
        return None
    return None


def require_pinocchio_kinematics_cls():
    mod = load_v23_ik_cpp()
    if mod is None or not hasattr(mod, "PinocchioKinematicsModel"):
        raise RuntimeError(
            "C++ PinocchioKinematicsModel (_v23_ik_cpp) is not built; run ./bootstrap_colcon.sh build"
        )
    return mod.PinocchioKinematicsModel


def find_pinocchio_sim_binary(repo_root: Path = _REPO_ROOT) -> Path | None:
    """Return path to compiled ``hc_pinocchio_sim_node`` C++ executable if available."""
    env_bin = os.environ.get("HC_PINOCCHIO_SIM_BIN")
    if env_bin:
        cand = Path(env_bin)
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand

    roots: list[Path] = []
    env_install = os.environ.get("HC_MOTION_INSTALL")
    if env_install:
        roots.append(Path(env_install))
    roots.extend(
        [
            repo_root / "runtime" / "motion" / "install",
            repo_root / "install_motion",
        ]
    )
    for base in roots:
        for rel in (
            Path("humanoid_motion_server") / "lib" / "humanoid_motion_server" / "hc_pinocchio_sim_node",
            Path("lib") / "humanoid_motion_server" / "hc_pinocchio_sim_node",
        ):
            cand = base / rel
            if cand.is_file() and os.access(cand, os.X_OK):
                return cand
    return None
