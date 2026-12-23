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
    q = _rot9_to_quat_xyzw(
        float(rot[0, 0]), float(rot[0, 1]), float(rot[0, 2]),
        float(rot[1, 0]), float(rot[1, 1]), float(rot[1, 2]),
        float(rot[2, 0]), float(rot[2, 1]), float(rot[2, 2]),
    )
    return np.array(q, dtype=np.float64)


def _rot9_to_quat_xyzw(
    r00: float, r01: float, r02: float,
    r10: float, r11: float, r12: float,
    r20: float, r21: float, r22: float,
) -> tuple[float, float, float, float]:
    trace = r00 + r11 + r22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r21 - r12) / s
        y = (r02 - r20) / s
        z = (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        w = (r21 - r12) / s
        x = 0.25 * s
        y = (r01 + r10) / s
        z = (r02 + r20) / s
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        w = (r02 - r20) / s
        x = (r01 + r10) / s
        y = 0.25 * s
        z = (r12 + r21) / s
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        w = (r10 - r01) / s
        x = (r02 + r20) / s
        y = (r12 + r21) / s
        z = 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    inv = 1.0 / norm
    return (x * inv, y * inv, z * inv, w * inv)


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
        self._fast_chains: dict[str, tuple[tuple[Any, ...], ...]] = {}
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
            fast_entries = []
            for jname, jkind, xyz_arr, r_arr, axis_arr in chain:
                x, y, z = float(xyz_arr[0]), float(xyz_arr[1]), float(xyz_arr[2])
                r00, r01, r02 = float(r_arr[0, 0]), float(r_arr[0, 1]), float(r_arr[0, 2])
                r10, r11, r12 = float(r_arr[1, 0]), float(r_arr[1, 1]), float(r_arr[1, 2])
                r20, r21, r22 = float(r_arr[2, 0]), float(r_arr[2, 1]), float(r_arr[2, 2])
                ax, ay, az = float(axis_arr[0]), float(axis_arr[1]), float(axis_arr[2])
                is_id = (
                    abs(r00 - 1.0) <= 1e-15 and abs(r11 - 1.0) <= 1e-15 and abs(r22 - 1.0) <= 1e-15
                    and abs(r01) <= 1e-15 and abs(r02) <= 1e-15 and abs(r10) <= 1e-15
                    and abs(r12) <= 1e-15 and abs(r20) <= 1e-15 and abs(r21) <= 1e-15
                )
                is_zero_xyz = (x == 0.0 and y == 0.0 and z == 0.0)
                fast_entries.append((
                    jname, jkind, x, y, z,
                    r00, r01, r02, r10, r11, r12, r20, r21, r22,
                    ax, ay, az, is_id, is_zero_xyz,
                ))
            self._fast_chains[side] = tuple(fast_entries)
            self.required_joints[side] = tuple(
                name for name, kind, _, _, _ in chain if kind != "fixed"
            )

        self._cpp_kin = None
        try:
            from adapters.core._pinocchio_cpp import load_v23_ik_cpp

            cpp_mod = load_v23_ik_cpp()
            if cpp_mod is not None and hasattr(cpp_mod, "PinocchioArmKinematics"):
                self._cpp_kin = cpp_mod.PinocchioArmKinematics(
                    str(Path(urdf_path).resolve()),
                    self.base_link,
                    {str(s): str(e) for s, e in arm_ee_links.items()},
                )
        except Exception:
            self._cpp_kin = None

    def _evaluate_fast(
        self,
        side: str,
        positions: dict[str, float],
        *,
        collect_jacobian: bool,
    ) -> tuple[
        tuple[float, float, float],
        tuple[float, float, float, float],
        list[tuple[str, str, float, float, float, float, float, float]] | None,
    ] | None:
        chain = self._fast_chains.get(side)
        if chain is None:
            return None
        px = py = pz = 0.0
        r00 = r11 = r22 = 1.0
        r01 = r02 = r10 = r12 = r20 = r21 = 0.0
        entries: list[tuple[str, str, float, float, float, float, float, float]] | None = (
            [] if collect_jacobian else None
        )
        pos_get = positions.get
        cos = math.cos
        sin = math.sin
        isfinite = math.isfinite
        for (
            name, kind, x, y, z,
            o00, o01, o02, o10, o11, o12, o20, o21, o22,
            ax, ay, az, is_id, is_zero_xyz,
        ) in chain:
            if not is_zero_xyz:
                px += r00 * x + r01 * y + r02 * z
                py += r10 * x + r11 * y + r12 * z
                pz += r20 * x + r21 * y + r22 * z
            if not is_id:
                n00 = r00 * o00 + r01 * o10 + r02 * o20
                n01 = r00 * o01 + r01 * o11 + r02 * o21
                n02 = r00 * o02 + r01 * o12 + r02 * o22
                n10 = r10 * o00 + r11 * o10 + r12 * o20
                n11 = r10 * o01 + r11 * o11 + r12 * o21
                n12 = r10 * o02 + r11 * o12 + r12 * o22
                n20 = r20 * o00 + r21 * o10 + r22 * o20
                n21 = r20 * o01 + r21 * o11 + r22 * o21
                n22 = r20 * o02 + r21 * o12 + r22 * o22
                r00, r01, r02 = n00, n01, n02
                r10, r11, r12 = n10, n11, n12
                r20, r21, r22 = n20, n21, n22
            if kind == "fixed":
                continue
            q = pos_get(name)
            if q is None or not isfinite(q):
                return None
            zx = r00 * ax + r01 * ay + r02 * az
            zy = r10 * ax + r11 * ay + r12 * az
            zz = r20 * ax + r21 * ay + r22 * az
            if entries is not None:
                entries.append((name, kind, px, py, pz, zx, zy, zz))
            if kind == "prismatic":
                px += zx * q
                py += zy * q
                pz += zz * q
            else:
                c = cos(q)
                s = sin(q)
                t = 1.0 - c
                a00 = t * ax * ax + c
                a01 = t * ax * ay - s * az
                a02 = t * ax * az + s * ay
                a10 = t * ax * ay + s * az
                a11 = t * ay * ay + c
                a12 = t * ay * az - s * ax
                a20 = t * ax * az - s * ay
                a21 = t * ay * az + s * ax
                a22 = t * az * az + c
                n00 = r00 * a00 + r01 * a10 + r02 * a20
                n01 = r00 * a01 + r01 * a11 + r02 * a21
                n02 = r00 * a02 + r01 * a12 + r02 * a22
                n10 = r10 * a00 + r11 * a10 + r12 * a20
                n11 = r10 * a01 + r11 * a11 + r12 * a21
                n12 = r10 * a02 + r11 * a12 + r12 * a22
                n20 = r20 * a00 + r21 * a10 + r22 * a20
                n21 = r20 * a01 + r21 * a11 + r22 * a21
                n22 = r20 * a02 + r21 * a12 + r22 * a22
                r00, r01, r02 = n00, n01, n02
                r10, r11, r12 = n10, n11, n12
                r20, r21, r22 = n20, n21, n22
        quat = _rot9_to_quat_xyzw(r00, r01, r02, r10, r11, r12, r20, r21, r22)
        return (px, py, pz), quat, entries

    def fk(
        self, side: str, positions: dict[str, float]
    ) -> tuple[tuple[float, float, float], tuple[float, float, float, float]] | None:
        if self._cpp_kin is not None:
            return self._cpp_kin.fk(side, positions)
        evaluated = self._evaluate_fast(side, positions, collect_jacobian=False)
        if evaluated is None:
            return None
        return evaluated[0], evaluated[1]

    def fk_and_twist(
        self,
        side: str,
        positions: dict[str, float],
        velocities: dict[str, float] | None = None,
    ) -> tuple[
        tuple[tuple[float, float, float], tuple[float, float, float, float]],
        tuple[tuple[float, float, float], tuple[float, float, float]],
    ] | None:
        if self._cpp_kin is not None:
            return self._cpp_kin.fk_and_twist(side, positions, velocities)
        evaluated = self._evaluate_fast(side, positions, collect_jacobian=True)
        if evaluated is None:
            return None
        (px, py, pz), quat, entries = evaluated
        assert entries is not None
        vx = vy = vz = 0.0
        wx = wy = wz = 0.0
        vel_map = velocities or {}
        vel_get = vel_map.get
        isfinite = math.isfinite
        for name, kind, ox, oy, oz, zx, zy, zz in entries:
            dq = vel_get(name, 0.0)
            if not isfinite(dq):
                dq = 0.0
            if kind == "prismatic":
                vx += dq * zx
                vy += dq * zy
                vz += dq * zz
            else:
                rx = px - ox
                ry = py - oy
                rz = pz - oz
                vx += dq * (zy * rz - zz * ry)
                vy += dq * (zz * rx - zx * rz)
                vz += dq * (zx * ry - zy * rx)
                wx += dq * zx
                wy += dq * zy
                wz += dq * zz
        return ((px, py, pz), quat), ((vx, vy, vz), (wx, wy, wz))


def load_arm_kinematics_config(config: dict[str, Any], config_dir: Path) -> dict[str, Any]:
    """Load URDF path and EE links for the active robot profile."""
    import yaml
    from ..robot.robot_api import selected_profile

    directory = selected_profile(config, config_dir)
    teleop_path = directory / "arm_teleop.yaml"
    if not teleop_path.is_file():
        return {}
    from adapters.core.profile_inheritance import load_profile_yaml

    teleop = load_profile_yaml(teleop_path)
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
