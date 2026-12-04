"""URDF forward kinematics and geometric Jacobian twist in base_link."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any
from xml.etree import ElementTree

import numpy as np


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    c = math.cos(angle)
    s = math.sin(angle)
    t = 1.0 - c
    x, y, z = float(axis[0]), float(axis[1]), float(axis[2])
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ],
        dtype=np.float64,
    )


def _matrix_to_quaternion_xyzw(rot: np.ndarray) -> np.ndarray:
    trace = float(rot[0, 0] + rot[1, 1] + rot[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rot[2, 1] - rot[1, 2]) / s
        y = (rot[0, 2] - rot[2, 0]) / s
        z = (rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2.0
        w = (rot[2, 1] - rot[1, 2]) / s
        x = 0.25 * s
        y = (rot[0, 1] + rot[1, 0]) / s
        z = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2.0
        w = (rot[0, 2] - rot[2, 0]) / s
        x = (rot[0, 1] + rot[1, 0]) / s
        y = 0.25 * s
        z = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2.0
        w = (rot[1, 0] - rot[0, 1]) / s
        x = (rot[0, 2] + rot[2, 0]) / s
        y = (rot[1, 2] + rot[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    norm = float(np.linalg.norm(q))
    if norm <= 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    return q / norm


class UrdfArmKinematics:
    """Compute exact URDF FK and Jacobian twist from base_link to each arm EE link."""

    def __init__(
        self,
        urdf_path: str | Path,
        base_link: str,
        arm_ee_links: dict[str, str],
    ) -> None:
        root = ElementTree.fromstring(Path(urdf_path).read_bytes())
        by_child = {j.find("child").attrib["link"]: j for j in root.findall("joint")}
        self.base_link = str(base_link)
        self.chains: dict[str, list[tuple[str, str, np.ndarray, np.ndarray, np.ndarray]]] = {}
        self.required_joints: dict[str, tuple[str, ...]] = {}

        for side, ee_link in arm_ee_links.items():
            chain = []
            visited = set()
            cursor = str(ee_link)
            while cursor != self.base_link:
                if cursor in visited or cursor not in by_child:
                    raise ValueError(f"{ee_link} is not a descendant of {self.base_link}")
                visited.add(cursor)
                joint = by_child[cursor]
                kind = joint.attrib["type"]
                if kind not in {"fixed", "revolute", "continuous", "prismatic"} or joint.find("mimic") is not None:
                    raise ValueError(f"unsupported joint in arm chain: {joint.attrib['name']}")
                origin = joint.find("origin")
                xyz = np.array(
                    [float(v) for v in (origin.attrib.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()],
                    dtype=np.float64,
                )
                rpy = [float(v) for v in (origin.attrib.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
                axis_elem = joint.find("axis")
                axis = np.array(
                    [float(v) for v in (axis_elem.attrib.get("xyz", "1 0 0") if axis_elem is not None else "1 0 0").split()],
                    dtype=np.float64,
                )
                if xyz.shape != (3,) or len(rpy) != 3 or axis.shape != (3,):
                    raise ValueError(f"invalid origin/axis on joint {joint.attrib['name']}")
                if kind != "fixed":
                    norm = float(np.linalg.norm(axis))
                    if norm <= 1e-12:
                        raise ValueError(f"zero joint axis on {joint.attrib['name']}")
                    axis = axis / norm
                chain.append((joint.attrib["name"], kind, xyz, _rpy_matrix(*rpy), axis))
                cursor = joint.find("parent").attrib["link"]
            chain.reverse()
            self.chains[side] = chain
            self.required_joints[side] = tuple(
                name for name, kind, _, _, _ in chain if kind != "fixed"
            )

    def _evaluate(
        self, side: str, positions: dict[str, float]
    ) -> tuple[np.ndarray, np.ndarray, list[tuple[str, str, np.ndarray, np.ndarray]]] | None:
        chain = self.chains.get(side)
        if chain is None:
            return None
        rot = np.eye(3, dtype=np.float64)
        pos = np.zeros(3, dtype=np.float64)
        jacobian_entries: list[tuple[str, str, np.ndarray, np.ndarray]] = []
        for name, kind, xyz, origin_rot, axis in chain:
            pos = pos + rot @ xyz
            rot = rot @ origin_rot
            if kind == "fixed":
                continue
            q = positions.get(name)
            if q is None or not math.isfinite(q):
                return None
            z_world = rot @ axis
            jacobian_entries.append((name, kind, pos.copy(), z_world))
            if kind == "prismatic":
                pos = pos + z_world * q
            else:
                rot = rot @ _axis_angle_matrix(axis, q)
        return pos, rot, jacobian_entries

    def fk(
        self, side: str, positions: dict[str, float]
    ) -> tuple[tuple[float, float, float], tuple[float, float, float, float]] | None:
        evaluated = self._evaluate(side, positions)
        if evaluated is None:
            return None
        pos, rot, _ = evaluated
        q = _matrix_to_quaternion_xyzw(rot)
        return (
            (float(pos[0]), float(pos[1]), float(pos[2])),
            (float(q[0]), float(q[1]), float(q[2]), float(q[3])),
        )

    def fk_and_twist(
        self,
        side: str,
        positions: dict[str, float],
        velocities: dict[str, float] | None = None,
    ) -> tuple[
        tuple[tuple[float, float, float], tuple[float, float, float, float]],
        tuple[tuple[float, float, float], tuple[float, float, float]],
    ] | None:
        evaluated = self._evaluate(side, positions)
        if evaluated is None:
            return None
        pos, rot, entries = evaluated
        q = _matrix_to_quaternion_xyzw(rot)
        v_lin = np.zeros(3, dtype=np.float64)
        w_ang = np.zeros(3, dtype=np.float64)
        vel_map = velocities or {}
        for name, kind, origin_pos, z_world in entries:
            dq = vel_map.get(name, 0.0)
            if not math.isfinite(dq):
                dq = 0.0
            if kind == "prismatic":
                v_lin += dq * z_world
            else:
                v_lin += dq * np.cross(z_world, pos - origin_pos)
                w_ang += dq * z_world
        pose = (
            (float(pos[0]), float(pos[1]), float(pos[2])),
            (float(q[0]), float(q[1]), float(q[2]), float(q[3])),
        )
        twist = (
            (float(v_lin[0]), float(v_lin[1]), float(v_lin[2])),
            (float(w_ang[0]), float(w_ang[1]), float(w_ang[2])),
        )
        return pose, twist


def load_arm_kinematics_config(config: dict[str, Any], config_dir: Path) -> dict[str, Any]:
    """Load URDF path and EE links for the active robot profile."""
    import yaml
    from ..robot.robot_api import selected_profile

    directory = selected_profile(config, config_dir)
    teleop_path = directory / "arm_teleop.yaml"
    if not teleop_path.is_file():
        return {}
    teleop = yaml.safe_load(teleop_path.read_text())
    urdf_rel = (teleop.get("robot") or {}).get("urdf_path")
    arms = teleop.get("arms") or {}
    if not urdf_rel or not arms:
        return {}
    urdf_path = (directory / urdf_rel).resolve()
    if not urdf_path.is_file():
        return {}
    ee_links = {
        side: str(arm_cfg["ee_link"])
        for side, arm_cfg in arms.items()
        if side in ("left", "right") and isinstance(arm_cfg, dict) and arm_cfg.get("ee_link")
    }
    if not ee_links:
        return {}
    return {
        "urdf_path": str(urdf_path),
        "base_link": "base_link",
        "arm_ee_links": ee_links,
    }
