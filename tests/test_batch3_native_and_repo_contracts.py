"""Contracts for native single-path loading [G-2], requirements completeness [G-3],
and unified 4-profile robot contracts [G-4].
"""
from __future__ import annotations

import importlib
import importlib.util
import re
from pathlib import Path
from xml.etree import ElementTree

import pytest
import yaml

from adapters.core import collision_safety
from middleware.core.robot.robot_api import RobotApiProfile

ROOT = Path(__file__).resolve().parents[1]


def test_collision_guard_single_path_local_load():
    """[G-2] collision_safety must load native _collision_guard_cpp only from local adapters/core."""
    src = (ROOT / "adapters" / "core" / "collision_safety.py").read_text(encoding="utf-8")
    assert "humanoid_motion_server" not in src

    if collision_safety._native_collision is not None:
        assert collision_safety.USING_NATIVE_EXT is True
        native_file = Path(collision_safety._native_collision.__file__).resolve()
        local_dir = (ROOT / "adapters" / "core").resolve()
        assert native_file.parent == local_dir, f"unexpected native ext path: {native_file}"


def test_requirements_txt_complete_and_importable():
    """[G-3] requirements.txt declares all runtime dependencies and preserves ABI pins."""
    req_file = ROOT / "requirements.txt"
    lines = [
        line.strip()
        for line in req_file.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    parsed: dict[str, str] = {}
    name_re = re.compile(r"^([A-Za-z0-9_.-]+)(.*)$")
    for line in lines:
        m = name_re.match(line)
        assert m, f"invalid requirement line: {line!r}"
        parsed[m.group(1).lower()] = line

    expected_packages = {
        "aiohttp",
        "pyyaml",
        "mcap",
        "numpy",
        "opencv-python",
        "pybullet",
        "jsonschema",
        "aiortc",
        "av",
        "cryptography",
        "paramiko",
        "requests",
        "pillow",
        "zstandard",
        "lz4",
    }
    missing = sorted(expected_packages - set(parsed))
    assert not missing, f"missing runtime dependencies in requirements.txt: {missing}"
    assert "numpy>=1.24,<2" == parsed["numpy"]
    assert "opencv-python>=4.8,<4.12" == parsed["opencv-python"]

    for mod_name in (
        "aiohttp",
        "yaml",
        "mcap",
        "numpy",
        "cv2",
        "jsonschema",
        "aiortc",
        "av",
        "cryptography",
        "paramiko",
        "requests",
        "PIL",
    ):
        assert importlib.import_module(mod_name) is not None
    for optional_ci_mod in ("pybullet", "zstandard", "lz4"):
        if importlib.util.find_spec(optional_ci_mod) is not None:
            assert importlib.import_module(optional_ci_mod) is not None


@pytest.mark.parametrize(
    "profile_id,has_robot_api",
    [
        ("openarmx", True),
        ("x1", True),
        ("HC_REALMAN", True),
        ("x1l", False),
    ],
)
def test_builtin_robot_profile_core_contracts(profile_id: str, has_robot_api: bool):
    """[G-4] All 4 builtin robot profiles satisfy core teleop/URDF/mesh contracts."""
    pdir = ROOT / "adapters" / "robots" / profile_id
    assert pdir.is_dir()
    assert list(pdir.rglob("*.zip")) == []

    for rel in (
        "profile.yaml",
        "arm_teleop.yaml",
        "middleware.yaml",
        "controller_v23.yml",
        "vr_configs.yml",
    ):
        assert (pdir / rel).is_file(), f"{profile_id}: missing {rel}"
    assert (pdir / "urdf").is_dir()
    assert (pdir / "meshes").is_dir()

    profile_meta = yaml.safe_load((pdir / "profile.yaml").read_text(encoding="utf-8"))
    vr_cfg = yaml.safe_load((pdir / "vr_configs.yml").read_text(encoding="utf-8"))
    arm_cfg = yaml.safe_load((pdir / "arm_teleop.yaml").read_text(encoding="utf-8"))
    v23_cfg = yaml.safe_load((pdir / "controller_v23.yml").read_text(encoding="utf-8"))
    assert profile_meta["id"] == profile_id

    urdf_rel = vr_cfg["urdf_path"]
    assert urdf_rel == profile_meta["urdf"]
    urdf_file = (pdir / urdf_rel).resolve()
    assert urdf_file.is_file(), f"{profile_id}: missing URDF {urdf_rel}"

    doc = ElementTree.parse(urdf_file)
    mesh_refs = {m.get("filename", "") for m in doc.findall(".//mesh")}
    assert mesh_refs
    for ref in mesh_refs:
        resolved = (urdf_file.parent / ref).resolve()
        assert resolved.is_file(), f"{profile_id}: missing mesh referenced by URDF: {ref}"

    if has_robot_api:
        assert (pdir / "robot_api.yaml").is_file()
        for motion_file in ("channels.yaml", "motion.yaml", "sdk.yaml", "tools.yaml"):
            assert (pdir / "motion" / motion_file).is_file(), f"{profile_id}: missing motion/{motion_file}"
        api = RobotApiProfile(pdir)
        assert api.directory == pdir
        assert api.profile_id == profile_id
        ros = yaml.safe_load((pdir / "middleware.yaml").read_text(encoding="utf-8"))["ros"]
        assert api.describe_servo_j(ros)["recording"]["schema"] == "hc-servoj-recording/v1"
    else:
        assert profile_id == "x1l"
        assert not (pdir / "robot_api.yaml").exists()
        assert not (pdir / "motion").exists()
        assert profile_meta["schema"] == "arm-teleop-v1"
        assert len(arm_cfg["robot"]["initial_joints"]) == 18
        assert len(v23_cfg["model"]["free_joints"]) == 14
        assert len(v23_cfg["task"]["pose"]) == 2
