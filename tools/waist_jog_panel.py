#!/usr/bin/env python3
"""腰部单关节点动控制上位机（按下即动，松开立停）。

功能特性：
1. 独立控制 X1L（4 轴：JGJ_Joint / QGJ_Joint / YGJ_Joint / QG_Joint）或 X1（3 轴：leg_1 / leg_2 / zhi）的每一个腰部关节；
2. 严格点动（Jog）语义：
   - 按住「- / +」按钮（或对应键盘快捷键）时，目标关节按设定角速度平滑递增/递减，其余腰部关节锁定当前角不变；
   - 松开瞬间立即将目标角对齐至当前实测角并连发短促制动帧（消除 P 控制/平滑器超前量，实现 <40ms 立停），随后停止发包释放底层驱动；
   - 窗口失焦、按下空格/Esc、反馈超时或权限离开 AUTO 时自动触发全轴立停保护；
3. 自动探测机器人 ROS_DOMAIN_ID（X1L 默认 0，X1 默认 13），自动绑定通往机器人的有线网卡生成 FastDDS 单播发现配置；
4. 双路状态同步（ROS 2 DDS + 中间件 WebSocket /ws）并自动锚定机器人侧 ROS 时钟，彻底消除上位机与机器人系统时钟偏差导致的 stale command；
5. 内置带 Origin 头的中间件 HTTP 客户端，一键「开启程序控制 (AUTO) / 暂停 (HOLD) / 切回 VR / 急停」。
"""

from __future__ import annotations

import argparse
import asyncio
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import http.cookiejar
import json
import math
import os
from pathlib import Path
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
import uuid
import xml.etree.ElementTree as ET
from typing import Any

import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class WaistJointSpec:
    """单个腰部关节的命名、说明、URDF 限位（弧度精准值）与快捷键定义。"""

    name: str
    label: str
    lower_rad: float
    upper_rad: float
    key_minus: str
    key_plus: str

    @property
    def lower_deg(self) -> float:
        return math.degrees(self.lower_rad)

    @property
    def upper_deg(self) -> float:
        return math.degrees(self.upper_rad)


@dataclass(frozen=True)
class RobotWaistProfile:
    """机型腰部配置参数。"""

    robot_id: str
    display_name: str
    default_ip: str
    default_domain_id: int
    max_speed_deg_s: float
    default_speed_deg_s: float
    urdf_relpath: str
    teleop_relpath: str
    joints: tuple[WaistJointSpec, ...]
    home_joints_rad: dict[str, float]
    recorded_waist_rad: dict[str, float]


ARM_JOINT_ORDER: tuple[str, ...] = (
    "Joint1_R",
    "Joint2_R",
    "Joint3_R",
    "Joint4_R",
    "Joint5_R",
    "Joint6_R",
    "Joint7_R",
    "Joint1_L",
    "Joint2_L",
    "Joint3_L",
    "Joint4_L",
    "Joint5_L",
    "Joint6_L",
    "Joint7_L",
)

RIGHT_ARM_JOINTS: tuple[str, ...] = ARM_JOINT_ORDER[:7]
LEFT_ARM_JOINTS: tuple[str, ...] = ARM_JOINT_ORDER[7:]

ARM_JOINT_LABELS: dict[str, str] = {
    "Joint1_R": "右肩旋转 J1",
    "Joint2_R": "右肩侧摆 J2",
    "Joint3_R": "右大臂旋转 J3",
    "Joint4_R": "右肘屈伸 J4",
    "Joint5_R": "右前臂旋转 J5",
    "Joint6_R": "右腕俯仰 J6",
    "Joint7_R": "右腕滚转 J7",
    "Joint1_L": "左肩旋转 J1",
    "Joint2_L": "左肩侧摆 J2",
    "Joint3_L": "左大臂旋转 J3",
    "Joint4_L": "左肘屈伸 J4",
    "Joint5_L": "左前臂旋转 J5",
    "Joint6_L": "左腕俯仰 J6",
    "Joint7_L": "左腕滚转 J7",
}

_FINGER_SUFFIX_LABELS: dict[str, str] = {
    "thumb_roll_joint": "拇指滚转",
    "thumb_abad_joint": "拇指对掌",
    "thumb_mcp_joint": "拇指弯曲",
    "index_abad_joint": "食指侧摆",
    "index_pip_joint": "食指弯曲",
    "middle_pip_joint": "中指弯曲",
    "ring_abad_joint": "无名指侧摆",
    "ring_pip_joint": "无名指弯曲",
    "pinky_abad_joint": "小指侧摆",
    "pinky_pip_joint": "小指弯曲",
}


@dataclass(frozen=True)
class FingerJointSpec:
    """单个灵巧手关节的命名、左右归属、说明、限位与张开/握拳标定位（弧度）。"""

    name: str
    side: str
    label: str
    lower_rad: float
    upper_rad: float
    open_rad: float
    closed_rad: float

    @property
    def lower_deg(self) -> float:
        return math.degrees(self.lower_rad)

    @property
    def upper_deg(self) -> float:
        return math.degrees(self.upper_rad)

    @property
    def open_deg(self) -> float:
        return math.degrees(self.open_rad)

    @property
    def closed_deg(self) -> float:
        return math.degrees(self.closed_rad)


def _finger_label_for_name(joint_name: str, side: str) -> str:
    prefix = "左手" if side == "left" else "右手"
    for suffix, cn in _FINGER_SUFFIX_LABELS.items():
        if joint_name.endswith(suffix):
            return f"{prefix}·{cn}"
    return f"{prefix}·{joint_name}"


def _load_hand_specs(teleop_relpath: str) -> dict[str, tuple[FingerJointSpec, ...]]:
    """直接从 arm_teleop.yaml 读取左右灵巧手 10 轴定义与限位（与 LegacyTopicControl 完全对齐）。"""
    result: dict[str, tuple[FingerJointSpec, ...]] = {"left": (), "right": ()}
    path = PROJECT_ROOT / teleop_relpath
    if not path.is_file():
        return result
    try:
        cfg = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        grippers = cfg.get("grippers") or {}
        for side in ("left", "right"):
            side_cfg = grippers.get(side)
            if not isinstance(side_cfg, dict):
                continue
            names = list(side_cfg.get("finger_joint_names") or ())
            opens = list(side_cfg.get("finger_open") or ())
            closeds = list(side_cfg.get("finger_closed") or ())
            explicit_limits = list(side_cfg.get("finger_joint_limits") or ())
            if not (names and len(names) == len(opens) == len(closeds)):
                continue
            specs: list[FingerJointSpec] = []
            for idx, (jname, opened_raw, closed_raw) in enumerate(zip(names, opens, closeds)):
                opened = float(opened_raw)
                closed = float(closed_raw)
                lo, hi = min(opened, closed), max(opened, closed)
                if (
                    idx < len(explicit_limits)
                    and isinstance(explicit_limits[idx], (list, tuple))
                    and len(explicit_limits[idx]) == 2
                ):
                    exp_a, exp_b = float(explicit_limits[idx][0]), float(explicit_limits[idx][1])
                    lo = min(lo, exp_a, exp_b)
                    hi = max(hi, exp_a, exp_b)
                specs.append(
                    FingerJointSpec(
                        name=str(jname),
                        side=side,
                        label=_finger_label_for_name(str(jname), side),
                        lower_rad=lo,
                        upper_rad=hi,
                        open_rad=clamp(opened, lo, hi),
                        closed_rad=clamp(closed, lo, hi),
                    )
                )
            result[side] = tuple(specs)
    except Exception:
        pass
    return result


def _load_home_joints(teleop_relpath: str, fallback: dict[str, float]) -> dict[str, float]:
    """直接从 arm_teleop.yaml 读取 initial_joints（单一事实源）。"""
    homes = dict(fallback)
    path = PROJECT_ROOT / teleop_relpath
    if not path.is_file():
        return homes
    try:
        cfg = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        init = (cfg.get("robot") or {}).get("initial_joints") or {}
        if isinstance(init, dict):
            for k, v in init.items():
                if isinstance(v, (int, float)) and math.isfinite(float(v)):
                    homes[str(k)] = float(v)
    except Exception:
        pass
    return homes


def _load_urdf_limits(urdf_relpath: str, fallback: dict[str, tuple[float, float]]) -> dict[str, tuple[float, float]]:
    """直接从机型 URDF 读取关节上下限（单一事实源），保证与中间件 LegacyTopicControl 精度完全一致。"""
    limits = dict(fallback)
    urdf_path = PROJECT_ROOT / urdf_relpath
    if not urdf_path.is_file():
        return limits
    try:
        for joint in ET.parse(urdf_path).getroot().findall("joint"):
            jname = joint.attrib.get("name", "")
            if jname not in limits:
                continue
            lim = joint.find("limit")
            if lim is not None and "lower" in lim.attrib and "upper" in lim.attrib:
                limits[jname] = (float(lim.attrib["lower"]), float(lim.attrib["upper"]))
    except Exception:
        pass
    return limits


_X1L_URDF_LIMITS = _load_urdf_limits(
    "adapters/robots/x1l/urdf/x1l.urdf",
    {
        "JGJ_Joint": (-1.1344, 0.6632),
        "QGJ_Joint": (-0.7854, 2.4084),
        "YGJ_Joint": (-1.9023, 1.1693),
        "QG_Joint": (-1.7452, 3.3159),
    },
)

_X1_URDF_LIMITS = _load_urdf_limits(
    "adapters/robots/x1/urdf/hc_tj_robot.urdf",
    {
        "leg_1": (-0.6632, 1.1345),
        "leg_2": (-0.4712, 2.4085),
        "zhi": (-1.9024, 1.1693),
    },
)


_X1L_HOME_JOINTS = _load_home_joints(
    "adapters/robots/x1l/arm_teleop.yaml",
    {
        "Joint1_R": -1.074573,
        "Joint2_R": -0.364084,
        "Joint3_R": 1.290048,
        "Joint4_R": -2.183085,
        "Joint5_R": -0.562646,
        "Joint6_R": -0.203907,
        "Joint7_R": 0.322579,
        "Joint1_L": 1.074573,
        "Joint2_L": -0.364084,
        "Joint3_L": -1.290048,
        "Joint4_L": -2.183085,
        "Joint5_L": 0.562646,
        "Joint6_L": -0.203907,
        "Joint7_L": -0.322579,
        "JGJ_Joint": -0.45,
        "QGJ_Joint": 0.90,
        "YGJ_Joint": -0.45,
        "QG_Joint": 0.0,
    },
)

# 2026-12-17 实机采样记录的腰部姿态（不改动原腰部 Home，单独作为上位机慢速预设位方便一键往返）
_X1L_RECORDED_WAIST_JOINTS: dict[str, float] = {
    "JGJ_Joint": -0.154487,
    "QGJ_Joint": 0.154658,
    "YGJ_Joint": 0.559774,
    "QG_Joint": 0.002321,
}

_X1_HOME_JOINTS = _load_home_joints(
    "adapters/robots/x1/arm_teleop.yaml",
    {
        "leg_1": 0.5,
        "leg_2": 1.2,
        "zhi": -0.6,
    },
)


ROBOT_WAIST_PROFILES: dict[str, RobotWaistProfile] = {
    "x1l": RobotWaistProfile(
        robot_id="x1l",
        display_name="X1L (4 轴腰部)",
        default_ip="192.168.8.10",
        default_domain_id=0,
        max_speed_deg_s=20.0,
        default_speed_deg_s=8.0,
        urdf_relpath="adapters/robots/x1l/urdf/x1l.urdf",
        teleop_relpath="adapters/robots/x1l/arm_teleop.yaml",
        joints=(
            WaistJointSpec("JGJ_Joint", "下折叠关节 (踝俯仰)", *_X1L_URDF_LIMITS["JGJ_Joint"], "Q", "W"),
            WaistJointSpec("QGJ_Joint", "中折叠关节 (膝俯仰)", *_X1L_URDF_LIMITS["QGJ_Joint"], "A", "S"),
            WaistJointSpec("YGJ_Joint", "上折叠关节 (腰俯仰)", *_X1L_URDF_LIMITS["YGJ_Joint"], "Z", "X"),
            WaistJointSpec("QG_Joint", "腰部旋转关节 (左右转腰)", *_X1L_URDF_LIMITS["QG_Joint"], "E", "R"),
        ),
        home_joints_rad=_X1L_HOME_JOINTS,
        recorded_waist_rad=_X1L_RECORDED_WAIST_JOINTS,
    ),
    "x1": RobotWaistProfile(
        robot_id="x1",
        display_name="X1 (3 轴腰部)",
        default_ip="192.168.8.7",
        default_domain_id=13,
        max_speed_deg_s=18.0,
        default_speed_deg_s=8.0,
        urdf_relpath="adapters/robots/x1/urdf/hc_tj_robot.urdf",
        teleop_relpath="adapters/robots/x1/arm_teleop.yaml",
        joints=(
            WaistJointSpec("leg_1", "下腿折叠关节 (leg_1)", *_X1_URDF_LIMITS["leg_1"], "Q", "W"),
            WaistJointSpec("leg_2", "上腿折叠关节 (leg_2)", *_X1_URDF_LIMITS["leg_2"], "A", "S"),
            WaistJointSpec("zhi", "腰部俯仰关节 (zhi)", *_X1_URDF_LIMITS["zhi"], "Z", "X"),
        ),
        home_joints_rad=_X1_HOME_JOINTS,
        recorded_waist_rad={},
    ),
}


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


class RobotClockAnchor:
    """跨机时钟锚定器：根据机器人侧消息时间戳对齐下发指令的 header.stamp，消除主机间 NTP 偏差。"""

    def __init__(self) -> None:
        self._robot_stamp_ns: int | None = None
        self._local_mono_ns: int = 0
        self._last_emitted_ns: int = 0

    def observe_robot_stamp(self, stamp_ns: int, local_mono_ns: int | None = None) -> None:
        if stamp_ns <= 0:
            return
        mono = time.monotonic_ns() if local_mono_ns is None else int(local_mono_ns)
        # 始终记录最新采样锚点（忽略乱序旧包）
        if self._robot_stamp_ns is None or stamp_ns >= self._robot_stamp_ns:
            self._robot_stamp_ns = int(stamp_ns)
            self._local_mono_ns = mono

    def next_command_stamp_ns(
        self, fallback_ros_now_ns: int, local_mono_ns: int | None = None
    ) -> int:
        mono = time.monotonic_ns() if local_mono_ns is None else int(local_mono_ns)
        if self._robot_stamp_ns is not None:
            elapsed = max(0, mono - self._local_mono_ns)
            candidate = self._robot_stamp_ns + elapsed
        else:
            candidate = int(fallback_ros_now_ns)
        if candidate <= self._last_emitted_ns:
            candidate = self._last_emitted_ns + 1_000
        self._last_emitted_ns = candidate
        return candidate


class WaistJogEngine:
    """纯数学与状态机核心：负责按住平滑步进、防积分饱和、松开立停与失联保护。"""

    FEEDBACK_TIMEOUT_S = 0.6
    STOP_BURST_FRAMES = 5  # 50Hz 下连发 100ms 实测对齐帧，使平滑器与 P 控制器迅速归零
    HOME_WAIST_SPEED_DEG_S = 4.0  # 腰部慢速回初始位角速度 (4 °/s)
    HOME_ARM_SPEED_DEG_S = 8.0    # 双臂慢速回初始位角速度 (8 °/s ≈ 0.14 rad/s)
    HOME_ARM_MAX_LEAD_RAD = 0.16  # 远小于中间件 0.30 rad 跟踪误差门限
    HOME_TOLERANCE_DEG = 0.45

    def __init__(self, profile: RobotWaistProfile) -> None:
        self.profile = profile
        self.specs: dict[str, WaistJointSpec] = {j.name: j for j in profile.joints}
        self.joint_order: tuple[str, ...] = tuple(j.name for j in profile.joints)
        self.arm_urdf_limits: dict[str, tuple[float, float]] = _load_urdf_limits(
            profile.urdf_relpath,
            {name: (-math.pi, math.pi) for name in ARM_JOINT_ORDER},
        )
        self.arm_specs: dict[str, WaistJointSpec] = {
            name: WaistJointSpec(
                name=name,
                label=ARM_JOINT_LABELS.get(name, name),
                lower_rad=self.arm_urdf_limits[name][0],
                upper_rad=self.arm_urdf_limits[name][1],
                key_minus="",
                key_plus="",
            )
            for name in ARM_JOINT_ORDER
        }
        self.all_specs: dict[str, WaistJointSpec] = {**self.specs, **self.arm_specs}
        self.full_body_order: tuple[str, ...] = ARM_JOINT_ORDER + self.joint_order
        self.jog_speed_deg_s: float = profile.default_speed_deg_s

        self.measured_rad: dict[str, float] = {}
        self.last_feedback_monotonic: float = -math.inf
        self.last_arm_feedback_monotonic: float = -math.inf
        self.ownership_state: str = "UNKNOWN"
        self.ownership_source: str = ""
        self.hardware_ready: bool = False

        self.latched_targets_rad: dict[str, float] = {}
        self.active_directions: dict[str, int] = {}
        self.stop_burst_remaining: int = 0
        self._stop_joint_names: tuple[str, ...] = self.joint_order

        # 慢速运动到预设/初始位置状态
        self.homing_active: bool = False
        self.homing_label: str = ""
        self.homing_joint_order: tuple[str, ...] = ()
        self.homing_goals_rad: dict[str, float] = {}
        self.homing_max_error_deg: float = 0.0
        self.homing_just_completed: bool = False

    def set_jog_speed_deg_s(self, speed_deg_s: float) -> None:
        self.jog_speed_deg_s = clamp(float(speed_deg_s), 0.5, self.profile.max_speed_deg_s)

    def update_feedback(self, positions_by_name: dict[str, float], now_monotonic: float) -> bool:
        """更新腰部与双臂关节实测角（当整组腰部或整组双臂关节均有效时刷新对应新鲜度时间戳）。"""
        updated_waist = False
        updated_arm = False
        for name, val in positions_by_name.items():
            if name in self.all_specs and val is not None and math.isfinite(val):
                self.measured_rad[name] = float(val)
                if name in self.specs:
                    updated_waist = True
                elif name in self.arm_specs:
                    updated_arm = True
        waist_ok = False
        arm_ok = False
        if updated_waist and all(name in self.measured_rad for name in self.joint_order):
            self.last_feedback_monotonic = float(now_monotonic)
            waist_ok = True
        if updated_arm and all(name in self.measured_rad for name in ARM_JOINT_ORDER):
            self.last_arm_feedback_monotonic = float(now_monotonic)
            arm_ok = True
        return waist_ok or arm_ok

    def update_ownership(self, state: str, source: str = "") -> None:
        prev_allowed = self.can_output_commands()
        self.ownership_state = str(state or "UNKNOWN").upper()
        self.ownership_source = str(source or "")
        if prev_allowed and not self.can_output_commands():
            self.abort_immediately()

    def feedback_fresh(self, now_monotonic: float) -> bool:
        return (
            all(name in self.measured_rad for name in self.joint_order)
            and (now_monotonic - self.last_feedback_monotonic) <= self.FEEDBACK_TIMEOUT_S
        )

    def arm_feedback_fresh(self, now_monotonic: float) -> bool:
        return (
            all(name in self.measured_rad for name in ARM_JOINT_ORDER)
            and (now_monotonic - self.last_arm_feedback_monotonic) <= self.FEEDBACK_TIMEOUT_S
        )

    def can_output_commands(self) -> bool:
        return self.ownership_state == "AUTO"

    def ready_to_jog(self, now_monotonic: float) -> tuple[bool, str]:
        if not self.feedback_fresh(now_monotonic):
            return False, "未收到新鲜的腰部关节反馈 (/observation/joint_states)"
        if not self.can_output_commands():
            return False, f"当前控制权状态为 {self.ownership_state}，请先开启「程序控制 (AUTO)」"
        return True, "就绪"

    def ready_to_jog_arms(self, now_monotonic: float) -> tuple[bool, str]:
        if not self.arm_feedback_fresh(now_monotonic):
            return False, "未收到新鲜的双臂关节反馈 (/observation/joint_states)"
        if not self.feedback_fresh(now_monotonic):
            return False, "未收到新鲜的全身关节反馈 (/observation/joint_states)"
        if not self.can_output_commands():
            return False, f"当前控制权状态为 {self.ownership_state}，请先开启「程序控制 (AUTO)」"
        return True, "就绪"

    def _seed_group_latched_from_measured(self, names: tuple[str, ...]) -> None:
        for name in names:
            lo, hi = self._joint_limits_rad(name)
            self.latched_targets_rad[name] = clamp(self.measured_rad[name], lo, hi)

    def _seed_all_latched_from_measured(self) -> None:
        self._seed_group_latched_from_measured(self.joint_order)

    def _joint_limits_rad(self, name: str) -> tuple[float, float]:
        if name in self.specs:
            s = self.specs[name]
            return (s.lower_rad, s.upper_rad)
        return self.arm_urdf_limits.get(name, (-math.pi, math.pi))

    def start_preset_motion(
        self,
        target_map_rad: dict[str, float],
        joint_order: tuple[str, ...],
        *,
        label: str,
        now_monotonic: float,
    ) -> tuple[bool, str]:
        """启动慢速平滑移动到指定预设角（腰部 4°/s，双臂 8°/s）。"""
        ok, reason = self.ready_to_jog(now_monotonic)
        if not ok:
            self.abort_immediately()
            return False, reason
        missing_fb = [n for n in joint_order if n not in self.measured_rad]
        if missing_fb:
            return False, f"缺少关节实测反馈: {', '.join(missing_fb[:4])}"
        missing_goal = [n for n in joint_order if n not in target_map_rad]
        if missing_goal:
            return False, f"未配置目标角度: {', '.join(missing_goal[:4])}"

        self.active_directions.clear()
        self.stop_burst_remaining = 0
        self.homing_just_completed = False
        self.homing_active = True
        self.homing_label = label
        self.homing_joint_order = joint_order
        self.homing_goals_rad = {}
        for name in joint_order:
            lo, hi = self._joint_limits_rad(name)
            self.latched_targets_rad[name] = clamp(self.measured_rad[name], lo, hi)
            self.homing_goals_rad[name] = clamp(float(target_map_rad[name]), lo, hi)
        self.homing_max_error_deg = max(
            abs(math.degrees(self.homing_goals_rad[n] - self.measured_rad[n])) for n in joint_order
        )
        return True, f"正在慢速运动到{label}"

    def start_homing(
        self,
        *,
        include_arms: bool,
        now_monotonic: float,
    ) -> tuple[bool, str]:
        """启动慢速平滑回初始位置（include_arms=False 仅回腰部原 Home，True 同时回双臂新 Home + 腰部原 Home）。"""
        order = (ARM_JOINT_ORDER + self.joint_order) if include_arms else self.joint_order
        label = "全身初始位 (双臂8°/s+腰4°/s)" if include_arms else "腰部初始位 (4°/s)"
        return self.start_preset_motion(
            self.profile.home_joints_rad,
            order,
            label=label,
            now_monotonic=now_monotonic,
        )

    def start_arm_homing(
        self,
        *,
        side: str = "both",
        now_monotonic: float,
    ) -> tuple[bool, str]:
        """仅慢速回双臂（或单侧左/右臂）初始位置 (8°/s)，腰部与未选中手臂锁定当前实测角不动。"""
        ok, reason = self.ready_to_jog_arms(now_monotonic)
        if not ok:
            self.abort_immediately()
            return False, reason
        if side == "left":
            moving = set(LEFT_ARM_JOINTS)
            label = "左臂初始位 (8°/s)"
        elif side == "right":
            moving = set(RIGHT_ARM_JOINTS)
            label = "右臂初始位 (8°/s)"
        else:
            moving = set(ARM_JOINT_ORDER)
            label = "双臂初始位 (8°/s)"
        goals: dict[str, float] = {}
        for name in self.full_body_order:
            if name in moving:
                if name not in self.profile.home_joints_rad:
                    return False, f"未配置手臂初始角: {name}"
                goals[name] = self.profile.home_joints_rad[name]
            else:
                goals[name] = self.measured_rad[name]
        return self.start_preset_motion(
            goals,
            self.full_body_order,
            label=label,
            now_monotonic=now_monotonic,
        )

    def start_recorded_waist(self, *, now_monotonic: float) -> tuple[bool, str]:
        """慢速运动到实机记录的腰部姿态。"""
        if not self.profile.recorded_waist_rad:
            return False, "当前机型未配置记录腰部姿态"
        return self.start_preset_motion(
            self.profile.recorded_waist_rad,
            self.joint_order,
            label="记录腰部位置 (4°/s)",
            now_monotonic=now_monotonic,
        )

    def stop_homing(self) -> bool:
        """随时中断预设运动：所有受控轴立即对齐当前实测角并连发制动帧。"""
        if not self.homing_active:
            return False
        order = self.homing_joint_order or self.joint_order
        self.homing_active = False
        self.homing_goals_rad.clear()
        for name in order:
            if name in self.measured_rad:
                lo, hi = self._joint_limits_rad(name)
                self.latched_targets_rad[name] = clamp(self.measured_rad[name], lo, hi)
        self._stop_joint_names = order
        self.stop_burst_remaining = self.STOP_BURST_FRAMES
        return True

    def press(self, joint_name: str, direction: int, now_monotonic: float) -> tuple[bool, str]:
        """按下腰部或手臂某个关节的 -1 / +1 点动键（若正在预设移动则先自动打断）。"""
        if self.homing_active:
            self.stop_homing()
        if joint_name not in self.all_specs:
            return False, f"未知关节: {joint_name}"
        if direction not in (-1, 1):
            return False, "点动方向必须为 -1 或 +1"
        is_arm = joint_name in self.arm_specs
        ok, reason = (
            self.ready_to_jog_arms(now_monotonic) if is_arm else self.ready_to_jog(now_monotonic)
        )
        if not ok:
            self.abort_immediately()
            return False, reason

        required_group = (
            self.full_body_order
            if (is_arm or any(n in self.arm_specs for n in self.active_directions))
            else self.joint_order
        )
        if not self.active_directions and self.stop_burst_remaining == 0:
            self._seed_group_latched_from_measured(required_group)
        else:
            for name in required_group:
                if name not in self.latched_targets_rad:
                    lo, hi = self._joint_limits_rad(name)
                    self.latched_targets_rad[name] = clamp(self.measured_rad[name], lo, hi)

        lo, hi = self._joint_limits_rad(joint_name)
        self.latched_targets_rad[joint_name] = clamp(self.measured_rad[joint_name], lo, hi)
        self.active_directions[joint_name] = direction
        self._stop_joint_names = required_group
        self.stop_burst_remaining = 0
        return True, "点动中"

    def release(self, joint_name: str) -> None:
        """松开单个关节点动键：立即将该轴目标对齐当前实测角，消除超前跟随余量。"""
        was_active = self.active_directions.pop(joint_name, None) is not None
        if joint_name in self.measured_rad and joint_name in self.all_specs:
            lo, hi = self._joint_limits_rad(joint_name)
            self.latched_targets_rad[joint_name] = clamp(self.measured_rad[joint_name], lo, hi)
        if was_active and not self.active_directions:
            if joint_name in self.arm_specs:
                self._stop_joint_names = self.full_body_order
            self.stop_burst_remaining = self.STOP_BURST_FRAMES

    def release_all(self) -> None:
        """松开全部关节或中断回零（如空格急刹、窗口失焦）：所有轴立即对齐实测角并发送立停帧。"""
        if self.homing_active:
            self.stop_homing()
            return
        had_active = bool(self.active_directions)
        had_arm = any(n in self.arm_specs for n in self.active_directions)
        self.active_directions.clear()
        stop_group = self.full_body_order if had_arm else self.joint_order
        for name in stop_group:
            if name in self.measured_rad:
                lo, hi = self._joint_limits_rad(name)
                self.latched_targets_rad[name] = clamp(self.measured_rad[name], lo, hi)
        if had_active:
            self._stop_joint_names = stop_group
            self.stop_burst_remaining = self.STOP_BURST_FRAMES

    def abort_immediately(self) -> None:
        """权限丢失或反馈超时时立即清空所有输出，不再发包。"""
        self.active_directions.clear()
        self.homing_active = False
        self.homing_goals_rad.clear()
        self.stop_burst_remaining = 0

    def max_lead_rad(self) -> float:
        """动态最大允许超前角（兼顾 X1L speed_j Kp=2.0 所需稳态误差与遇阻防积分饱和）。"""
        lead_deg = max(1.5, self.jog_speed_deg_s / 1.8 + 1.5)
        return math.radians(lead_deg)

    def step(self, dt_s: float, now_monotonic: float) -> tuple[list[str], list[float]] | None:
        """周期步进（建议 50Hz, dt=0.02s）。返回本拍需发布的 (names, positions_rad) 或 None。"""
        if not self.feedback_fresh(now_monotonic) or not self.can_output_commands():
            self.abort_immediately()
            return None

        dt = clamp(float(dt_s), 0.002, 0.05)

        if self.homing_active:
            order = self.homing_joint_order
            if any(n not in self.measured_rad for n in order):
                self.abort_immediately()
                return None
            waist_step = math.radians(self.HOME_WAIST_SPEED_DEG_S) * dt
            arm_step = math.radians(self.HOME_ARM_SPEED_DEG_S) * dt
            waist_lead = math.radians(max(2.0, self.HOME_WAIST_SPEED_DEG_S / 1.8 + 2.0))
            max_err_deg = 0.0
            all_cmd_at_goal = True
            for name in order:
                goal = self.homing_goals_rad[name]
                measured = self.measured_rad[name]
                prev = self.latched_targets_rad.get(name, measured)
                is_waist = name in self.specs
                step_lim = waist_step if is_waist else arm_step
                lead_lim = waist_lead if is_waist else self.HOME_ARM_MAX_LEAD_RAD
                delta = clamp(goal - prev, -step_lim, step_lim)
                cand = prev + delta
                cand = clamp(cand, measured - lead_lim, measured + lead_lim)
                lo, hi = self._joint_limits_rad(name)
                cand = clamp(cand, lo, hi)
                self.latched_targets_rad[name] = cand
                err_deg = abs(math.degrees(goal - measured))
                if err_deg > max_err_deg:
                    max_err_deg = err_deg
                if abs(goal - cand) > 1e-4:
                    all_cmd_at_goal = False
            self.homing_max_error_deg = max_err_deg
            out = (list(order), [self.latched_targets_rad[n] for n in order])
            if all_cmd_at_goal and max_err_deg <= self.HOME_TOLERANCE_DEG:
                self.homing_active = False
                self.homing_goals_rad.clear()
                self.homing_just_completed = True
                self._stop_joint_names = order
                self.stop_burst_remaining = self.STOP_BURST_FRAMES
            return out

        if self.active_directions:
            has_arm = any(n in self.arm_specs for n in self.active_directions)
            if has_arm and not self.arm_feedback_fresh(now_monotonic):
                self.abort_immediately()
                return None
            out_order = self.full_body_order if has_arm else self.joint_order
            for name in out_order:
                if name not in self.latched_targets_rad:
                    lo, hi = self._joint_limits_rad(name)
                    self.latched_targets_rad[name] = clamp(self.measured_rad[name], lo, hi)
            step_rad = math.radians(self.jog_speed_deg_s) * dt
            waist_lead = self.max_lead_rad()
            arm_lead = min(waist_lead, self.HOME_ARM_MAX_LEAD_RAD)
            for name, direction in list(self.active_directions.items()):
                lo, hi = self._joint_limits_rad(name)
                measured = self.measured_rad[name]
                prev_target = self.latched_targets_rad.get(name, measured)
                lead_limit = arm_lead if name in self.arm_specs else waist_lead
                candidate = prev_target + direction * step_rad
                candidate = clamp(candidate, measured - lead_limit, measured + lead_limit)
                candidate = clamp(candidate, lo, hi)
                self.latched_targets_rad[name] = candidate
            return (
                list(out_order),
                [self.latched_targets_rad[name] for name in out_order],
            )

        if self.stop_burst_remaining > 0:
            self.stop_burst_remaining -= 1
            stop_order = self._stop_joint_names or self.joint_order
            if any(n not in self.measured_rad for n in stop_order):
                self.stop_burst_remaining = 0
                return None
            for name in stop_order:
                if name not in self.latched_targets_rad and name in self.measured_rad:
                    lo, hi = self._joint_limits_rad(name)
                    self.latched_targets_rad[name] = clamp(self.measured_rad[name], lo, hi)
            return (
                list(stop_order),
                [self.latched_targets_rad[name] for name in stop_order],
            )

        return None


class HandJogEngine:
    """灵巧手单关节点动与张开/握拳慢速预设核心（左右手各 10 轴独立下发，按下即动、松开立停）。"""

    FEEDBACK_TIMEOUT_S = 0.8
    STOP_BURST_FRAMES = 5
    MAX_SPEED_DEG_S = 90.0
    DEFAULT_SPEED_DEG_S = 25.0
    PRESET_SPEED_DEG_S = 35.0
    PRESET_TOLERANCE_DEG = 0.8

    def __init__(self, teleop_relpath: str) -> None:
        self.hand_specs_by_side: dict[str, tuple[FingerJointSpec, ...]] = _load_hand_specs(
            teleop_relpath
        )
        self.specs: dict[str, FingerJointSpec] = {
            spec.name: spec
            for side in ("left", "right")
            for spec in self.hand_specs_by_side.get(side, ())
        }
        self.joint_order_by_side: dict[str, tuple[str, ...]] = {
            side: tuple(s.name for s in self.hand_specs_by_side.get(side, ()))
            for side in ("left", "right")
        }
        self.jog_speed_deg_s: float = self.DEFAULT_SPEED_DEG_S
        self.ownership_state: str = "UNKNOWN"

        self.measured_rad: dict[str, float] = {}
        self.last_feedback_by_side: dict[str, float] = {"left": -math.inf, "right": -math.inf}

        self.latched_targets_rad: dict[str, float] = {}
        self.active_directions: dict[str, int] = {}
        self.stop_burst_by_side: dict[str, int] = {"left": 0, "right": 0}

        # 单手慢速张开/握拳预设
        self.preset_active_by_side: dict[str, bool] = {"left": False, "right": False}
        self.preset_goals_rad: dict[str, float] = {}
        self.preset_label_by_side: dict[str, str] = {"left": "", "right": ""}

    def set_jog_speed_deg_s(self, speed_deg_s: float) -> None:
        self.jog_speed_deg_s = clamp(float(speed_deg_s), 1.0, self.MAX_SPEED_DEG_S)

    def update_ownership(self, state: str) -> None:
        prev_ok = self.can_output_commands()
        self.ownership_state = str(state or "UNKNOWN").upper()
        if prev_ok and not self.can_output_commands():
            self.abort_immediately()

    def can_output_commands(self) -> bool:
        return self.ownership_state == "AUTO"

    def update_feedback(self, positions_by_name: dict[str, float], now_monotonic: float) -> bool:
        updated_sides: set[str] = set()
        for name, val in positions_by_name.items():
            spec = self.specs.get(name)
            if spec is not None and val is not None and math.isfinite(val):
                self.measured_rad[name] = float(val)
                updated_sides.add(spec.side)
        any_fresh = False
        for side in updated_sides:
            order = self.joint_order_by_side.get(side, ())
            if order and all(n in self.measured_rad for n in order):
                self.last_feedback_by_side[side] = float(now_monotonic)
                any_fresh = True
        return any_fresh

    def side_feedback_fresh(self, side: str, now_monotonic: float) -> bool:
        order = self.joint_order_by_side.get(side, ())
        return bool(
            order
            and all(n in self.measured_rad for n in order)
            and (now_monotonic - self.last_feedback_by_side.get(side, -math.inf))
            <= self.FEEDBACK_TIMEOUT_S
        )

    def any_feedback_fresh(self, now_monotonic: float) -> bool:
        return self.side_feedback_fresh("left", now_monotonic) or self.side_feedback_fresh(
            "right", now_monotonic
        )

    def _seed_side(self, side: str, now_monotonic: float, *, force_from_measured: bool = False) -> None:
        fresh = self.side_feedback_fresh(side, now_monotonic)
        for name in self.joint_order_by_side.get(side, ()):
            spec = self.specs[name]
            if fresh and (force_from_measured or name not in self.latched_targets_rad):
                self.latched_targets_rad[name] = clamp(
                    self.measured_rad[name], spec.lower_rad, spec.upper_rad
                )
            elif name not in self.latched_targets_rad:
                base = self.measured_rad.get(name, spec.open_rad)
                self.latched_targets_rad[name] = clamp(base, spec.lower_rad, spec.upper_rad)

    def ready_to_jog(self, side: str) -> tuple[bool, str]:
        if not self.joint_order_by_side.get(side):
            return False, f"当前机型未配置 {side} 灵巧手关节"
        if not self.can_output_commands():
            return False, f"当前控制权状态为 {self.ownership_state}，请先开启「程序控制 (AUTO)」"
        return True, "就绪"

    def start_hand_preset(
        self, side: str, mode: str, now_monotonic: float
    ) -> tuple[bool, str]:
        """单手慢速平滑全张开 (mode='open') 或全握拳 (mode='closed')。"""
        if side not in ("left", "right") or mode not in ("open", "closed"):
            return False, "无效的灵巧手预设参数"
        ok, reason = self.ready_to_jog(side)
        if not ok:
            return False, reason
        # 取消该侧正在进行的单指点动
        for name in list(self.active_directions):
            if self.specs[name].side == side:
                self.active_directions.pop(name, None)
        self._seed_side(side, now_monotonic, force_from_measured=True)
        for spec in self.hand_specs_by_side[side]:
            self.preset_goals_rad[spec.name] = (
                spec.open_rad if mode == "open" else spec.closed_rad
            )
        self.preset_active_by_side[side] = True
        self.stop_burst_by_side[side] = 0
        cn_side = "左手" if side == "left" else "右手"
        cn_mode = "全张开" if mode == "open" else "全握拳"
        self.preset_label_by_side[side] = f"{cn_side}{cn_mode}"
        return True, f"正在慢速执行 {cn_side}{cn_mode}"

    def stop_hand_preset(self, side: str, now_monotonic: float) -> bool:
        if not self.preset_active_by_side.get(side, False):
            return False
        self.preset_active_by_side[side] = False
        if self.side_feedback_fresh(side, now_monotonic):
            for name in self.joint_order_by_side[side]:
                spec = self.specs[name]
                self.latched_targets_rad[name] = clamp(
                    self.measured_rad[name], spec.lower_rad, spec.upper_rad
                )
        self.stop_burst_by_side[side] = self.STOP_BURST_FRAMES
        return True

    def press(self, joint_name: str, direction: int, now_monotonic: float) -> tuple[bool, str]:
        spec = self.specs.get(joint_name)
        if spec is None:
            return False, f"未知手指关节: {joint_name}"
        if direction not in (-1, 1):
            return False, "点动方向必须为 -1 或 +1"
        side = spec.side
        if self.preset_active_by_side.get(side, False):
            self.stop_hand_preset(side, now_monotonic)
        ok, reason = self.ready_to_jog(side)
        if not ok:
            self.abort_immediately()
            return False, reason

        side_active = any(self.specs[n].side == side for n in self.active_directions)
        self._seed_side(
            side,
            now_monotonic,
            force_from_measured=(not side_active and self.stop_burst_by_side[side] == 0),
        )
        if self.side_feedback_fresh(side, now_monotonic):
            self.latched_targets_rad[joint_name] = clamp(
                self.measured_rad[joint_name], spec.lower_rad, spec.upper_rad
            )
        self.active_directions[joint_name] = direction
        self.stop_burst_by_side[side] = 0
        return True, "手指点动中"

    def release(self, joint_name: str, now_monotonic: float) -> None:
        spec = self.specs.get(joint_name)
        was_active = self.active_directions.pop(joint_name, None) is not None
        if spec is None:
            return
        side = spec.side
        if self.side_feedback_fresh(side, now_monotonic) and joint_name in self.measured_rad:
            self.latched_targets_rad[joint_name] = clamp(
                self.measured_rad[joint_name], spec.lower_rad, spec.upper_rad
            )
        side_still_active = any(self.specs[n].side == side for n in self.active_directions)
        if was_active and not side_still_active:
            self.stop_burst_by_side[side] = self.STOP_BURST_FRAMES

    def release_all(self, now_monotonic: float | None = None) -> None:
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        active_sides = {self.specs[n].side for n in self.active_directions if n in self.specs}
        self.active_directions.clear()
        for side in ("left", "right"):
            was_preset = self.stop_hand_preset(side, now)
            if side in active_sides or was_preset:
                if self.side_feedback_fresh(side, now):
                    for name in self.joint_order_by_side[side]:
                        spec = self.specs[name]
                        self.latched_targets_rad[name] = clamp(
                            self.measured_rad[name], spec.lower_rad, spec.upper_rad
                        )
                self.stop_burst_by_side[side] = self.STOP_BURST_FRAMES

    def abort_immediately(self) -> None:
        self.active_directions.clear()
        for side in ("left", "right"):
            self.preset_active_by_side[side] = False
            self.stop_burst_by_side[side] = 0
        self.preset_goals_rad.clear()

    def max_lead_rad(self) -> float:
        lead_deg = max(12.0, self.jog_speed_deg_s * 0.65)
        return math.radians(lead_deg)

    def step(
        self, dt_s: float, now_monotonic: float
    ) -> dict[str, tuple[list[str], list[float]]]:
        """返回 {'left': (names, positions), 'right': (names, positions)} 中本拍需下发的手侧。"""
        if not self.can_output_commands():
            self.abort_immediately()
            return {}
        dt = clamp(float(dt_s), 0.002, 0.05)
        outputs: dict[str, tuple[list[str], list[float]]] = {}
        step_rad = math.radians(self.jog_speed_deg_s) * dt
        preset_step_rad = math.radians(self.PRESET_SPEED_DEG_S) * dt
        lead_rad = self.max_lead_rad()

        for side in ("left", "right"):
            order = self.joint_order_by_side.get(side, ())
            if not order:
                continue
            fresh = self.side_feedback_fresh(side, now_monotonic)

            if self.preset_active_by_side.get(side, False):
                self._seed_side(side, now_monotonic, force_from_measured=False)
                all_done = True
                for name in order:
                    spec = self.specs[name]
                    goal = self.preset_goals_rad.get(name, spec.open_rad)
                    prev = self.latched_targets_rad[name]
                    delta = clamp(goal - prev, -preset_step_rad, preset_step_rad)
                    cand = clamp(prev + delta, spec.lower_rad, spec.upper_rad)
                    if fresh:
                        m_val = self.measured_rad[name]
                        cand = clamp(cand, m_val - math.radians(24.0), m_val + math.radians(24.0))
                        cand = clamp(cand, spec.lower_rad, spec.upper_rad)
                    self.latched_targets_rad[name] = cand
                    if abs(goal - cand) > 1e-4:
                        all_done = False
                    if fresh and abs(math.degrees(goal - self.measured_rad[name])) > self.PRESET_TOLERANCE_DEG:
                        all_done = False
                outputs[side] = (list(order), [self.latched_targets_rad[n] for n in order])
                if all_done:
                    self.preset_active_by_side[side] = False
                    self.stop_burst_by_side[side] = self.STOP_BURST_FRAMES
                continue

            side_active = [
                (n, d) for n, d in self.active_directions.items() if self.specs[n].side == side
            ]
            if side_active:
                self._seed_side(side, now_monotonic, force_from_measured=False)
                for name, direction in side_active:
                    spec = self.specs[name]
                    prev = self.latched_targets_rad[name]
                    cand = prev + direction * step_rad
                    if fresh:
                        m_val = self.measured_rad[name]
                        cand = clamp(cand, m_val - lead_rad, m_val + lead_rad)
                    cand = clamp(cand, spec.lower_rad, spec.upper_rad)
                    self.latched_targets_rad[name] = cand
                outputs[side] = (list(order), [self.latched_targets_rad[n] for n in order])
                continue

            if self.stop_burst_by_side.get(side, 0) > 0:
                self.stop_burst_by_side[side] -= 1
                self._seed_side(side, now_monotonic, force_from_measured=False)
                outputs[side] = (list(order), [self.latched_targets_rad[n] for n in order])

        return outputs


class ArmDragStateTracker:
    """Marvin 双臂末端物理按钮 (m_TipDI) 与零力拖拽模式 (/status/arms/drag) 状态跟踪器。"""

    STATUS_TIMEOUT_S = 1.5

    def __init__(self) -> None:
        self.last_status_monotonic: float = -math.inf
        self.supported: bool = True
        self.last_error: str = ""
        self.sides: dict[str, dict[str, Any]] = {
            "left": {
                "control_enabled": True,
                "drag_enabled": False,
                "sdk_drag_type": 0,
                "tip_button_pressed": False,
                "stationary": True,
            },
            "right": {
                "control_enabled": True,
                "drag_enabled": False,
                "sdk_drag_type": 0,
                "tip_button_pressed": False,
                "stationary": True,
            },
        }

    def update_status_json(self, raw_json: str, now_monotonic: float) -> bool:
        try:
            data = json.loads(raw_json)
        except (TypeError, ValueError):
            return False
        if not isinstance(data, dict):
            return False
        self.last_status_monotonic = float(now_monotonic)
        self.supported = bool(data.get("supported", True))
        self.last_error = str(data.get("last_error") or "")
        for side in ("left", "right"):
            sub = data.get(side)
            if isinstance(sub, dict):
                self.sides[side] = {
                    "control_enabled": bool(sub.get("control_enabled", True)),
                    "drag_enabled": bool(sub.get("drag_enabled", False)),
                    "sdk_drag_type": int(sub.get("sdk_drag_type", 0) or 0),
                    "tip_button_pressed": bool(sub.get("tip_button_pressed", False)),
                    "stationary": bool(sub.get("stationary", True)),
                }
        return True

    def status_online(self, now_monotonic: float) -> bool:
        return (now_monotonic - self.last_status_monotonic) <= self.STATUS_TIMEOUT_S

    def is_drag_enabled(self, side: str) -> bool:
        return bool(self.sides.get(side, {}).get("drag_enabled", False))

    def any_drag_enabled(self) -> bool:
        return self.is_drag_enabled("left") or self.is_drag_enabled("right")

    def is_tip_pressed(self, side: str) -> bool:
        return bool(self.sides.get(side, {}).get("tip_button_pressed", False))

    @staticmethod
    def build_command_json(
        *, left: bool | None = None, right: bool | None = None, both: bool | None = None
    ) -> str:
        payload: dict[str, Any] = {"mode": 1}
        if both is not None:
            payload["both"] = bool(both)
        if left is not None:
            payload["left"] = bool(left)
        if right is not None:
            payload["right"] = bool(right)
        return json.dumps(payload, ensure_ascii=False, separators=(",", ":"))


class ChassisJogEngine:
    """底盘六向点动与松开零速急刹核心（输出 /action/base/command: [yaw_rad_s, forward_m_s, lateral_m_s]）。"""

    MAX_LINEAR_M_S = 0.10
    MAX_LATERAL_M_S = 0.10
    MAX_ANGULAR_RAD_S = 0.20
    DEFAULT_LINEAR_M_S = 0.06
    DEFAULT_ANGULAR_RAD_S = 0.12
    STOP_BURST_FRAMES = 6  # 松手瞬间连发 6 帧 [0, 0, 0]，确保底盘桥接立即归零不溜车
    STATUS_TIMEOUT_S = 1.5
    VALID_ACTIONS = frozenset(
        {"forward", "backward", "left", "right", "turn_left", "turn_right"}
    )

    def __init__(self) -> None:
        self.linear_speed_m_s: float = self.DEFAULT_LINEAR_M_S
        self.angular_speed_rad_s: float = self.DEFAULT_ANGULAR_RAD_S
        self.ownership_state: str = "UNKNOWN"
        self.hardware_ready: bool = False

        self.active_actions: set[str] = set()
        self.stop_burst_remaining: int = 0
        self.last_commanded: tuple[float, float, float] = (0.0, 0.0, 0.0)

        self.last_status_monotonic: float = -math.inf
        self.battery_pct: int | None = None
        self.chassis_fault: bool = False

    def set_linear_speed(self, speed_m_s: float) -> None:
        self.linear_speed_m_s = clamp(float(speed_m_s), 0.01, self.MAX_LINEAR_M_S)

    def set_angular_speed(self, speed_rad_s: float) -> None:
        self.angular_speed_rad_s = clamp(float(speed_rad_s), 0.02, self.MAX_ANGULAR_RAD_S)

    def update_status_json(self, raw_json: str, now_monotonic: float) -> None:
        try:
            data = json.loads(raw_json)
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        self.last_status_monotonic = float(now_monotonic)
        self.chassis_fault = bool(data.get("fault", False))
        bat = data.get("battery")
        if isinstance(bat, dict):
            pwr = bat.get("power", bat.get("current"))
            if isinstance(pwr, (int, float)) and math.isfinite(pwr):
                pct = pwr * 100.0 if pwr <= 1.05 else float(pwr)
                self.battery_pct = int(round(clamp(pct, 0.0, 100.0)))

    def status_online(self, now_monotonic: float) -> bool:
        return (now_monotonic - self.last_status_monotonic) <= self.STATUS_TIMEOUT_S

    def update_ownership(self, state: str) -> None:
        prev_ok = self.can_output_commands()
        self.ownership_state = str(state or "UNKNOWN").upper()
        if prev_ok and not self.can_output_commands():
            self.abort_immediately(emit_zero_burst=True)

    def can_output_commands(self) -> bool:
        return self.ownership_state == "AUTO" and self.hardware_ready

    def ready_to_jog(self) -> tuple[bool, str]:
        if not self.hardware_ready:
            return False, "硬件未就绪 (/status/hardware/ready=false)"
        if self.ownership_state != "AUTO":
            return False, f"当前控制权状态为 {self.ownership_state}，请先开启「程序控制 (AUTO)」"
        if self.chassis_fault:
            return False, "底盘上报故障 (agvState.fault=true)"
        return True, "就绪"

    def press(self, action: str) -> tuple[bool, str]:
        if action not in self.VALID_ACTIONS:
            return False, f"未知底盘动作: {action}"
        ok, reason = self.ready_to_jog()
        if not ok:
            self.abort_immediately(emit_zero_burst=False)
            return False, reason
        self.active_actions.add(action)
        self.stop_burst_remaining = 0
        return True, "底盘点动中"

    def release(self, action: str) -> None:
        was_present = action in self.active_actions
        self.active_actions.discard(action)
        if was_present and not self.active_actions:
            self.stop_burst_remaining = self.STOP_BURST_FRAMES

    def release_all(self) -> None:
        had_active = bool(self.active_actions)
        self.active_actions.clear()
        if had_active:
            self.stop_burst_remaining = self.STOP_BURST_FRAMES

    def abort_immediately(self, *, emit_zero_burst: bool = True) -> None:
        had_active = bool(self.active_actions)
        self.active_actions.clear()
        self.stop_burst_remaining = 3 if (had_active and emit_zero_burst) else 0
        self.last_commanded = (0.0, 0.0, 0.0)

    def step(self) -> tuple[float, float, float] | None:
        """返回 (yaw_rad_s, forward_m_s, lateral_m_s) 或 None。"""
        if not self.can_output_commands() or self.chassis_fault:
            if self.active_actions:
                self.active_actions.clear()
                self.stop_burst_remaining = 3
            if self.stop_burst_remaining > 0:
                self.stop_burst_remaining -= 1
                self.last_commanded = (0.0, 0.0, 0.0)
                return self.last_commanded
            self.last_commanded = (0.0, 0.0, 0.0)
            return None

        if self.active_actions:
            fwd_sign = (1 if "forward" in self.active_actions else 0) - (
                1 if "backward" in self.active_actions else 0
            )
            lat_sign = (1 if "left" in self.active_actions else 0) - (
                1 if "right" in self.active_actions else 0
            )
            yaw_sign = (1 if "turn_left" in self.active_actions else 0) - (
                1 if "turn_right" in self.active_actions else 0
            )
            vx = clamp(fwd_sign * self.linear_speed_m_s, -self.MAX_LINEAR_M_S, self.MAX_LINEAR_M_S)
            vy = clamp(lat_sign * self.linear_speed_m_s, -self.MAX_LATERAL_M_S, self.MAX_LATERAL_M_S)
            vw = clamp(
                yaw_sign * self.angular_speed_rad_s,
                -self.MAX_ANGULAR_RAD_S,
                self.MAX_ANGULAR_RAD_S,
            )
            self.last_commanded = (vw, vx, vy)
            return self.last_commanded

        if self.stop_burst_remaining > 0:
            self.stop_burst_remaining -= 1
            self.last_commanded = (0.0, 0.0, 0.0)
            return self.last_commanded

        self.last_commanded = (0.0, 0.0, 0.0)
        return None

def detect_route_interface(peer_ip: str) -> tuple[str | None, str, bool]:
    """探测通往目标机器人 IP 的本机出口 IP、网卡名及是否为有线网卡。"""
    clean_ip = str(peer_ip or "").strip()
    if not clean_ip:
        return None, "", False
    if clean_ip == "localhost" or clean_ip.startswith("127."):
        return "127.0.0.1", "lo", True

    local_ip: str | None = None
    iface = ""
    try:
        out = subprocess.check_output(
            ["ip", "-4", "route", "get", clean_ip],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=0.5,
        )
        tokens = out.split()
        if "dev" in tokens:
            idx = tokens.index("dev")
            if idx + 1 < len(tokens):
                iface = tokens[idx + 1]
        if "src" in tokens:
            idx = tokens.index("src")
            if idx + 1 < len(tokens):
                local_ip = tokens[idx + 1]
    except Exception:
        pass

    if not local_ip:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect((clean_ip, 7876))
                cand = sock.getsockname()[0]
                if cand and not cand.startswith("127."):
                    local_ip = cand
        except OSError:
            pass

    if iface:
        sys_net = Path("/sys/class/net") / iface
        is_wireless = (
            (sys_net / "wireless").exists()
            or (sys_net / "phy80211").exists()
            or iface.startswith(("wl", "wlan", "wifi"))
        )
        is_wired = not is_wireless
    else:
        is_wired = False
    return local_ip, iface, is_wired


def detect_local_ip_for_peer(peer_ip: str) -> str | None:
    """探测本机通往机器人 IP 所使用的网卡地址，避免多网卡下 FastDDS 走错接口。"""
    local_ip, _iface, _wired = detect_route_interface(peer_ip)
    if local_ip and not local_ip.startswith("127."):
        return local_ip
    return None


def build_fastdds_unicast_xml(local_ip: str, peer_ips: list[str]) -> str:
    """生成限定本机有线网卡 + 组播/单播双发现的 FastDDS 配置（覆盖目标主机全部 Participant ID）。"""
    unique_peers = list(
        dict.fromkeys([ip for ip in ["239.255.0.1", *peer_ips, local_ip] if ip])
    )
    peers_xml = "\n".join(
        f"          <locator><udpv4><address>{ip}</address></udpv4></locator>"
        for ip in unique_peers
    )
    return f"""<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>waist_jog_udp_transport</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList>
        <address>{local_ip}</address>
      </interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="waist_jog_participant" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>waist_jog_udp_transport</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
      <builtin>
        <initialPeersList>
{peers_xml}
        </initialPeersList>
      </builtin>
    </rtps>
  </participant>
</profiles>
"""


def configure_fastdds_environment(robot_ip: str, domain_id: int) -> str | None:
    """在导入 rclpy 之前设置 ROS_DOMAIN_ID 与 FastDDS 单播发现文件。"""
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    existing = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "")
    if existing and not Path(existing).name.startswith("hc_waist_jog_fastdds_"):
        return existing
    if not robot_ip or robot_ip.startswith("127.") or robot_ip == "localhost":
        if existing and Path(existing).name.startswith("hc_waist_jog_fastdds_"):
            Path(existing).unlink(missing_ok=True)
            os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
        return None

    local_ip = detect_local_ip_for_peer(robot_ip)
    if not local_ip or local_ip == robot_ip:
        return None

    xml_content = build_fastdds_unicast_xml(local_ip, [robot_ip])
    xml_path = Path(tempfile.gettempdir()) / f"hc_waist_jog_fastdds_{os.getpid()}.xml"
    xml_path.write_text(xml_content, encoding="utf-8")
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(xml_path)
    return str(xml_path)


PICO_DISCOVERY_PROBE = b"PICO_DISCOVER_V1"
PANEL_DISCOVERY_PROBE = b"HC_PANEL_DISCOVER_V1"
DEFAULT_DISCOVERY_PORT = 5006


def parse_pico_discovery_reply(raw: bytes | str) -> dict[str, Any] | None:
    """解析头显同款 UDP 5006 广播发现回包 (PICO_RECEIVER_V1|port 或 PICO_RECEIVER_BUSY|port|owner_ip)。"""
    text = raw.decode("utf-8", errors="replace").strip() if isinstance(raw, (bytes, bytearray)) else str(raw).strip()
    if text.startswith("PICO_RECEIVER_V1|"):
        parts = text.split("|")
        port = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 5005
        return {"pose_port": port, "vr_busy": False, "vr_peer_ip": ""}
    if text.startswith("PICO_RECEIVER_BUSY|"):
        parts = text.split("|")
        port = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 5005
        owner = parts[2].strip() if len(parts) > 2 else ""
        return {"pose_port": port, "vr_busy": True, "vr_peer_ip": owner}
    return None


def ensure_robot_profile(profile_key: str, display_name: str = "") -> RobotWaistProfile:
    """按 profile_id 查找或动态构建机型配置（支持 x1l / x1 及 adapters/robots 下任意扩展机型）。"""
    raw = str(profile_key or "").strip()
    low = raw.lower()
    if low in ROBOT_WAIST_PROFILES:
        return ROBOT_WAIST_PROFILES[low]
    if "x1l" in low:
        return ROBOT_WAIST_PROFILES["x1l"]
    if low in ("x1", "hc_tj", "hc_tj_x1") or low.startswith("x1"):
        return ROBOT_WAIST_PROFILES["x1"]

    robots_root = PROJECT_ROOT / "adapters" / "robots"
    if raw and robots_root.is_dir():
        matched_dir = next(
            (d for d in robots_root.iterdir() if d.is_dir() and d.name.lower() == low),
            None,
        )
        if matched_dir is not None and (matched_dir / "arm_teleop.yaml").is_file():
            teleop_rel = f"adapters/robots/{matched_dir.name}/arm_teleop.yaml"
            try:
                cfg = yaml.safe_load((PROJECT_ROOT / teleop_rel).read_text(encoding="utf-8")) or {}
            except Exception:
                cfg = {}
            urdf_sub = str((cfg.get("robot") or {}).get("urdf_path") or "")
            urdf_rel = f"adapters/robots/{matched_dir.name}/{urdf_sub}" if urdf_sub else ""
            waist_names = list(((cfg.get("body") or {}).get("waist_joint_names")) or ())
            lowers = list(((cfg.get("body") or {}).get("joint_lower")) or ())
            uppers = list(((cfg.get("body") or {}).get("joint_upper")) or ())
            fallback_lims = {
                wname: (
                    float(lowers[idx]) if idx < len(lowers) else -1.57,
                    float(uppers[idx]) if idx < len(uppers) else 1.57,
                )
                for idx, wname in enumerate(waist_names)
            }
            urdf_lims = _load_urdf_limits(urdf_rel, fallback_lims) if urdf_rel else fallback_lims
            key_pairs = (("Q", "W"), ("A", "S"), ("Z", "X"), ("E", "R"))
            joints = tuple(
                WaistJointSpec(
                    wname,
                    f"腰部关节 {idx + 1} ({wname})",
                    urdf_lims.get(wname, (-1.57, 1.57))[0],
                    urdf_lims.get(wname, (-1.57, 1.57))[1],
                    key_pairs[idx][0] if idx < len(key_pairs) else "",
                    key_pairs[idx][1] if idx < len(key_pairs) else "",
                )
                for idx, wname in enumerate(waist_names)
            )
            dyn_profile = RobotWaistProfile(
                robot_id=low,
                display_name=display_name or matched_dir.name,
                default_ip="127.0.0.1",
                default_domain_id=0,
                max_speed_deg_s=18.0,
                default_speed_deg_s=8.0,
                urdf_relpath=urdf_rel or "adapters/robots/x1l/urdf/x1l.urdf",
                teleop_relpath=teleop_rel,
                joints=joints,
                home_joints_rad=_load_home_joints(teleop_rel, {}),
                recorded_waist_rad={},
            )
            ROBOT_WAIST_PROFILES[low] = dyn_profile
            return dyn_profile
    return ROBOT_WAIST_PROFILES["x1l"]


def resolve_profile_id_from_status(status: dict[str, Any], fallback: str = "x1l") -> str:
    """从机器人中间件 /api/status 返回值自动识别机型 profile_id。"""
    rp = status.get("runtime_profile") if isinstance(status, dict) else None
    candidates: list[str] = []
    if isinstance(rp, dict):
        for key in ("profile_id", "robot_name", "profile_display_name"):
            val = str(rp.get(key) or "").strip()
            if val:
                candidates.append(val)
    for cand in candidates:
        low = cand.lower()
        if low in ROBOT_WAIST_PROFILES:
            return low
        if "x1l" in low:
            return "x1l"
        if low in ("x1", "hc_tj", "hc_tj_x1"):
            return "x1"
    if candidates:
        prof = ensure_robot_profile(candidates[0], candidates[-1])
        return prof.robot_id
    return fallback if fallback in ROBOT_WAIST_PROFILES else "x1l"


@dataclass
class DiscoveredRobot:
    """局域网发现的单台在线机器人摘要（支持同机多网卡自动聚合与有线优先排序）。"""

    robot_ip: str
    http_port: int = 7876
    scheme: str = "http"
    profile_id: str = "x1l"
    raw_profile_id: str = "x1l"
    display_name: str = "X1L"
    domain_id: int = 0
    is_wired: bool = True
    local_iface: str = ""
    hardware_ready: bool | None = None
    ownership_state: str = "OFF"
    control_source: str = "vr"
    vr_busy: bool = False
    vr_peer_ip: str = ""
    instance_id: str = ""
    alternate_ips: list[str] = field(default_factory=list)
    latency_ms: float = 0.0

    @property
    def nic_badge(self) -> str:
        if self.robot_ip == "localhost" or self.robot_ip.startswith("127."):
            return "本机回环"
        if self.is_wired:
            return f"有线({self.local_iface})" if self.local_iface else "有线网卡"
        return f"Wi-Fi({self.local_iface})" if self.local_iface else "无线/其他"

    @property
    def hw_badge(self) -> str:
        if self.hardware_ready is True:
            return "硬件就绪"
        if self.hardware_ready is False:
            return "硬件未就绪"
        return "状态未知"

    @property
    def control_badge(self) -> str:
        if self.ownership_state and self.ownership_state != "OFF":
            return f"程序接管({self.ownership_state})"
        src_map = {"vr": "VR模式", "motion": "程序模式", "exoskeleton": "外骨骼"}
        base = src_map.get(self.control_source, self.control_source or "VR模式")
        if self.vr_peer_ip:
            return f"{base}·头显({self.vr_peer_ip})"
        return base

    def summary_label(self) -> str:
        alt = f" (备:{','.join(self.alternate_ips)})" if self.alternate_ips else ""
        icon = "🟢" if self.hardware_ready is True else ("🟡" if self.hardware_ready is False else "⚪")
        return (
            f"{icon} {self.display_name} [{self.robot_ip}{alt}]  —  "
            f"{self.nic_badge} · Domain {self.domain_id} · {self.hw_badge} · {self.control_badge}"
        )


def deduplicate_discovered_robots(candidates: list[DiscoveredRobot]) -> list[DiscoveredRobot]:
    """将同一台机器人的有线与 Wi-Fi 多网卡响应合并为单条，严格优先选用有线网卡 IP（保证 FastDDS 连通）。"""

    def _iface_rank(item: DiscoveredRobot) -> tuple[int, int, float, str]:
        is_loopback = item.robot_ip == "localhost" or item.robot_ip.startswith("127.")
        return (
            0 if (item.is_wired and not is_loopback) else (1 if is_loopback else 2),
            0 if item.hardware_ready is True else 1,
            float(item.latency_ms),
            item.robot_ip,
        )

    by_instance: dict[str, list[DiscoveredRobot]] = {}
    standalone: list[DiscoveredRobot] = []
    seen_ip: set[str] = set()
    for item in sorted(candidates, key=_iface_rank):
        if item.robot_ip in seen_ip:
            continue
        seen_ip.add(item.robot_ip)
        if item.instance_id:
            by_instance.setdefault(item.instance_id, []).append(item)
        else:
            standalone.append(item)

    merged: list[DiscoveredRobot] = list(standalone)
    for group in by_instance.values():
        group_sorted = sorted(group, key=_iface_rank)
        primary = group_sorted[0]
        alts = [g.robot_ip for g in group_sorted[1:] if g.robot_ip != primary.robot_ip]
        primary.alternate_ips = list(dict.fromkeys([*primary.alternate_ips, *alts]))
        merged.append(primary)

    merged.sort(
        key=lambda r: (
            0 if r.hardware_ready is True else (1 if r.hardware_ready is False else 2),
            0 if r.is_wired else 1,
            r.display_name.lower(),
            r.robot_ip,
        )
    )
    return merged


def enumerate_broadcast_targets() -> list[str]:
    """枚举本机所有活跃 IPv4 网段的广播地址，用于像 VR 头显一样跨子网发现全部在线机器人。"""
    targets: set[str] = {"255.255.255.255", "127.0.0.1"}
    try:
        out = subprocess.check_output(
            ["ip", "-4", "-o", "addr", "show"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=0.5,
        )
        for line in out.splitlines():
            parts = line.split()
            if "brd" in parts:
                idx = parts.index("brd")
                if idx + 1 < len(parts):
                    targets.add(parts[idx + 1])
    except Exception:
        pass
    return sorted(targets)


def probe_robot_endpoint(
    ip: str,
    http_port: int = 7876,
    udp_hint: dict[str, Any] | None = None,
    timeout: float = 0.75,
) -> DiscoveredRobot | None:
    """探测单个机器人 IP 的中间件 /api/status 元信息（机型、Domain ID、硬件就绪度、控制源与网卡属性）。"""
    clean_ip = str(ip or "").strip()
    if not clean_ip:
        return None
    if udp_hint is None:
        try:
            with socket.create_connection((clean_ip, int(http_port)), timeout=min(0.28, timeout)):
                pass
        except OSError:
            return None
    client = MiddlewareHttpClient(clean_ip, http_port)
    t0 = time.monotonic()
    try:
        status = client._request("GET", "/api/status", timeout=timeout)
    except Exception:
        return None
    latency_ms = round((time.monotonic() - t0) * 1000.0, 1)
    if not isinstance(status, dict) or status.get("status") != "ok":
        return None

    rp = status.get("runtime_profile") if isinstance(status.get("runtime_profile"), dict) else {}
    ros_info = status.get("ros") if isinstance(status.get("ros"), dict) else {}
    mux = ros_info.get("command_mux") if isinstance(ros_info.get("command_mux"), dict) else {}
    own = ros_info.get("ownership") if isinstance(ros_info.get("ownership"), dict) else {}
    vr_info = status.get("vr") if isinstance(status.get("vr"), dict) else {}

    profile_id = resolve_profile_id_from_status(status)
    raw_pid = str(rp.get("profile_id") or rp.get("robot_name") or profile_id)
    disp = str(
        rp.get("profile_display_name")
        or ROBOT_WAIST_PROFILES.get(profile_id, ROBOT_WAIST_PROFILES["x1l"]).display_name
    )
    ensure_robot_profile(profile_id, disp)

    raw_dom = ros_info.get("domain_id")
    if not isinstance(raw_dom, int):
        rp_dom = str(rp.get("ros_domain_id") or "").strip()
        raw_dom = (
            int(rp_dom)
            if rp_dom.lstrip("-").isdigit()
            else ROBOT_WAIST_PROFILES[profile_id].default_domain_id
        )

    _local_ip, iface, is_wired = detect_route_interface(clean_ip)
    vr_peer = str(
        vr_info.get("active_peer")
        or (udp_hint or {}).get("vr_peer_ip")
        or ""
    ).strip()
    vr_busy = bool(vr_info.get("is_locked") or (udp_hint or {}).get("vr_busy") or vr_peer)
    inst_id = str(own.get("controller_instance_id") or "").strip()
    hw_ready = mux.get("hardware_ready") if isinstance(mux.get("hardware_ready"), bool) else None

    return DiscoveredRobot(
        robot_ip=clean_ip,
        http_port=http_port,
        scheme=client.scheme,
        profile_id=profile_id,
        raw_profile_id=raw_pid,
        display_name=disp,
        domain_id=int(raw_dom),
        is_wired=is_wired,
        local_iface=iface,
        hardware_ready=hw_ready,
        ownership_state=str(own.get("state") or "OFF").upper(),
        control_source=str(mux.get("source") or "vr").lower(),
        vr_busy=vr_busy,
        vr_peer_ip=vr_peer,
        instance_id=inst_id,
        latency_ms=latency_ms,
    )


def discover_robots(
    http_port: int = 7876,
    discovery_port: int = DEFAULT_DISCOVERY_PORT,
    timeout_s: float = 0.28,
    extra_ips: list[str] | None = None,
) -> list[DiscoveredRobot]:
    """像 VR 头显一样通过 UDP 5006 广播发现局域网内全部在线机器人，并并发拉取 /api/status 元信息。"""
    udp_found: dict[str, dict[str, Any]] = {}
    bcasts = enumerate_broadcast_targets()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.settimeout(0.05)
            for burst in range(2):
                for target in bcasts:
                    try:
                        # 兼容新旧全部中间件版本（含 X1 与 X1L）的头显发现报文
                        sock.sendto(PICO_DISCOVERY_PROBE, (target, int(discovery_port)))
                    except OSError:
                        continue
                deadline = time.monotonic() + (timeout_s * 0.5)
                while time.monotonic() < deadline:
                    try:
                        packet, sender = sock.recvfrom(512)
                    except socket.timeout:
                        break
                    except OSError:
                        break
                    parsed = parse_pico_discovery_reply(packet)
                    if parsed is not None:
                        udp_found[sender[0]] = parsed
    except OSError:
        pass

    candidate_ips: list[str] = list(udp_found.keys())
    for prof in ROBOT_WAIST_PROFILES.values():
        if prof.default_ip and prof.default_ip not in candidate_ips:
            candidate_ips.append(prof.default_ip)
    for ip in ("127.0.0.1", *(extra_ips or ())):
        clean = str(ip or "").strip()
        if clean and clean not in candidate_ips:
            candidate_ips.append(clean)

    discovered: list[DiscoveredRobot] = []
    if not candidate_ips:
        return discovered

    with ThreadPoolExecutor(max_workers=min(8, len(candidate_ips))) as pool:
        futures = [
            pool.submit(probe_robot_endpoint, ip, http_port, udp_found.get(ip))
            for ip in candidate_ips
        ]
        for fut in futures:
            try:
                item = fut.result()
                if item is not None:
                    discovered.append(item)
            except Exception:
                continue

    return deduplicate_discovered_robots(discovered)


class MiddlewareHttpClient:
    """带 Origin 校验头的中间件 HTTP(S) 客户端：支持查询配置与一键切换程序控制状态。"""

    def __init__(self, robot_ip: str, port: int = 7876) -> None:
        self.robot_ip = robot_ip
        self.port = port
        self._scheme: str | None = None
        self._cookies = http.cookiejar.CookieJar()
        self.ssl_context = ssl.create_default_context()
        self.ssl_context.check_hostname = False
        self.ssl_context.verify_mode = ssl.CERT_NONE
        self._opener = urllib.request.build_opener(
            urllib.request.HTTPSHandler(context=self.ssl_context),
            urllib.request.HTTPCookieProcessor(self._cookies),
        )

    @property
    def scheme(self) -> str:
        return self._scheme or "http"

    def origin_for(self, scheme: str) -> str:
        return f"{scheme}://{self.robot_ip}:{self.port}"

    def _request(
        self,
        method: str,
        path: str,
        payload: dict[str, Any] | None = None,
        timeout: float = 2.5,
    ) -> dict[str, Any]:
        schemes = [self._scheme] if self._scheme else ["http", "https"]
        body = json.dumps(payload).encode("utf-8") if payload is not None else None
        last_err: Exception | None = None
        for scheme in schemes:
            origin = self.origin_for(scheme)
            url = f"{origin}{path}"
            req = urllib.request.Request(url, data=body, method=method)
            # 满足中间件非回环请求 CSRF Origin 同源保护校验
            req.add_header("Origin", origin)
            req.add_header("Referer", f"{origin}/")
            if body is not None:
                req.add_header("Content-Type", "application/json")
            try:
                with self._opener.open(req, timeout=timeout) as resp:
                    self._scheme = scheme
                    raw = resp.read().decode("utf-8", errors="replace")
                    return json.loads(raw) if raw.strip() else {}
            except urllib.error.HTTPError as exc:
                self._scheme = scheme
                detail = exc.read().decode("utf-8", errors="replace").strip()
                if exc.code == 401:
                    raise RuntimeError(
                        "中间件开启了网页登录鉴权，请在下方填入中间件密码登录，或直接在已登录的浏览器后台点击「开始模型控制」"
                    ) from exc
                raise RuntimeError(f"HTTP {exc.code}: {detail or exc.reason}") from exc
            except (urllib.error.URLError, ssl.SSLError, OSError) as exc:
                last_err = exc
                continue
        raise RuntimeError(f"无法连接中间件 {self.robot_ip}:{self.port} ({last_err})")

    def detect_remote_domain_id(self) -> int | None:
        """启动前尝试从机器人中间件读取实际生效的 ros.domain_id，避免域号不匹配。"""
        for path in ("/api/config", "/api/system/status"):
            try:
                data = self._request("GET", path, timeout=1.2)
                ros_cfg = data.get("ros")
                if isinstance(ros_cfg, dict) and isinstance(ros_cfg.get("domain_id"), int):
                    return int(ros_cfg["domain_id"])
            except Exception:
                continue
        return None


    def cookie_header(self) -> str:
        return "; ".join(f"{c.name}={c.value}" for c in self._cookies)

    def login(self, username: str, password: str) -> None:
        self._request(
            "POST",
            "/api/auth/login",
            {"username": username.strip(), "password": password},
        )

    def get_ownership(self) -> dict[str, Any]:
        return self._request("GET", "/api/control/ownership", timeout=1.5)

    def safety_resume(self) -> dict[str, Any]:
        return self._request("POST", "/api/safety/resume", {"reason": "waist_jog_panel_resume"})

    def intervention_action(self, action: str) -> dict[str, Any]:
        snap = self.get_ownership()
        state = str(snap.get("state", "")).upper()
        # 若处于 OFF / FAULT / ESTOP，启动前自动恢复硬件使能并在 FAULT/ESTOP 时先执行 recover
        if action == "start_model" and state in ("OFF", "FAULT", "ESTOP"):
            try:
                self.safety_resume()
                time.sleep(0.35)
                snap = self.get_ownership()
                state = str(snap.get("state", "")).upper()
            except Exception:
                pass
            if state in ("FAULT", "ESTOP"):
                for _ in range(10):
                    try:
                        self._request(
                            "POST",
                            "/api/control/intervention/recover",
                            {
                                "request_id": uuid.uuid4().hex,
                                "session_id": str(snap.get("session_id") or ""),
                                "expected_epoch": int(snap.get("epoch") or 0),
                            },
                        )
                        break
                    except RuntimeError as exc:
                        if "not ready" in str(exc):
                            time.sleep(0.04)
                            snap = self.get_ownership()
                            continue
                        raise
                snap = self.get_ownership()
                state = str(snap.get("state", "")).upper()
        if action == "start_model" and state == "HOLD":
            action = "return"
        last_exc: Exception | None = None
        res: dict[str, Any] = {}
        # X1L 第 7 轴静止编码器瞬时微分速度偶有 ±0.08 rad/s 抖动，短间隔重试即可命中稳态窗口
        attempts = 10 if action in ("start_model", "return") else 1
        for attempt in range(attempts):
            payload = {
                "request_id": uuid.uuid4().hex,
                "session_id": str(snap.get("session_id") or ""),
                "expected_epoch": int(snap.get("epoch") or 0),
            }
            try:
                res = self._request("POST", f"/api/control/intervention/{action}", payload)
                last_exc = None
                break
            except RuntimeError as exc:
                last_exc = exc
                if "not ready" in str(exc) and attempt + 1 < attempts:
                    time.sleep(0.04)
                    snap = self.get_ownership()
                    continue
                raise
        if last_exc is not None:
            raise last_exc
        # 退出程序控制切回 VR 后，同步恢复常规控制输出使能，避免 VR 处于关闭态
        if action == "disable":
            try:
                self.safety_resume()
            except Exception:
                pass
        return res

    def emergency_stop(self) -> dict[str, Any]:
        return self._request("POST", "/api/safety/stop", {"reason": "waist_jog_panel_estop"})

    def publish_ros_string(self, topic: str, data_str: str) -> None:
        self._request(
            "POST",
            "/api/ros/publish",
            {
                "topic": topic,
                "type": "std_msgs/msg/String",
                "data": {"data": data_str},
            },
            timeout=1.5,
        )


def _select_robot_via_discovery_dialog(
    app: Any,
    args: argparse.Namespace,
) -> DiscoveredRobot | None:
    """启动时弹出与头显一致的局域网机器人自动发现选择窗口（支持双击连接、刷新扫描与手动输入 IP）。"""
    from PyQt5 import QtCore, QtGui, QtWidgets

    class RobotDiscoveryDialog(QtWidgets.QDialog):
        scan_finished = QtCore.pyqtSignal(object)

        def __init__(self) -> None:
            super().__init__()
            self.setWindowTitle("HC 上位机 — 局域网机器人自动发现与选择（头显同款 UDP 5006 广播）")
            self.setMinimumSize(980, 440)
            self.selected_robot: DiscoveredRobot | None = None
            self._robots: list[DiscoveredRobot] = []
            self._scanning = False

            self.setStyleSheet(
                """
                QDialog, QWidget {
                    background-color: #111827;
                    color: #F3F4F6;
                    font-family: "Noto Sans CJK SC", "Microsoft YaHei", sans-serif;
                    font-size: 13px;
                }
                QGroupBox {
                    border: 1px solid #374151;
                    border-radius: 8px;
                    margin-top: 8px;
                    padding: 10px;
                    background-color: #1F2937;
                    font-weight: bold;
                }
                QGroupBox::title {
                    subcontrol-origin: margin;
                    left: 10px;
                    padding: 0 5px;
                    color: #93C5FD;
                }
                QTableWidget {
                    background-color: #111827;
                    border: 1px solid #374151;
                    border-radius: 6px;
                    gridline-color: #1F2937;
                    selection-background-color: #1D4ED8;
                    selection-color: #FFFFFF;
                }
                QHeaderView::section {
                    background-color: #1F2937;
                    color: #93C5FD;
                    padding: 6px 8px;
                    border: 1px solid #374151;
                    font-weight: bold;
                }
                QPushButton {
                    background-color: #374151;
                    border: 1px solid #4B5563;
                    border-radius: 6px;
                    padding: 7px 14px;
                    font-weight: bold;
                }
                QPushButton:hover {
                    background-color: #4B5563;
                }
                QLineEdit, QComboBox {
                    background-color: #111827;
                    border: 1px solid #4B5563;
                    border-radius: 5px;
                    padding: 5px 8px;
                    color: #F9FAFB;
                }
                """
            )

            layout = QtWidgets.QVBoxLayout(self)
            layout.setSpacing(10)

            header_row = QtWidgets.QHBoxLayout()
            self.lbl_status = QtWidgets.QLabel("正在通过 UDP 5006 广播扫描局域网在线机器人...")
            self.lbl_status.setStyleSheet("color: #93C5FD; font-weight: bold; font-size: 14px;")
            header_row.addWidget(self.lbl_status, stretch=1)

            self.btn_rescan = QtWidgets.QPushButton("🔍 重新扫描局域网")
            self.btn_rescan.clicked.connect(self.start_scan)
            header_row.addWidget(self.btn_rescan)
            layout.addLayout(header_row)

            self.table = QtWidgets.QTableWidget(0, 7)
            self.table.setHorizontalHeaderLabels(
                ["机型", "连接 IP (优先有线)", "网络链路", "ROS Domain", "硬件状态", "当前控制源 / 头显", "延迟"]
            )
            self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
            self.table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
            self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
            self.table.verticalHeader().setVisible(False)
            hdr = self.table.horizontalHeader()
            hdr.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
            hdr.setSectionResizeMode(1, QtWidgets.QHeaderView.Stretch)
            hdr.setSectionResizeMode(2, QtWidgets.QHeaderView.ResizeToContents)
            hdr.setSectionResizeMode(3, QtWidgets.QHeaderView.ResizeToContents)
            hdr.setSectionResizeMode(4, QtWidgets.QHeaderView.ResizeToContents)
            hdr.setSectionResizeMode(5, QtWidgets.QHeaderView.Stretch)
            hdr.setSectionResizeMode(6, QtWidgets.QHeaderView.ResizeToContents)
            self.table.cellDoubleClicked.connect(lambda _r, _c: self.accept_selected())
            layout.addWidget(self.table, stretch=1)

            manual_box = QtWidgets.QGroupBox("手动指定 IP 连接（跨网段或机器人未开启广播时使用）")
            manual_row = QtWidgets.QHBoxLayout(manual_box)
            manual_row.addWidget(QtWidgets.QLabel("机器人 IP:"))
            self.edit_manual_ip = QtWidgets.QLineEdit()
            self.edit_manual_ip.setPlaceholderText("例如: 192.168.8.10 或 192.168.8.7")
            manual_row.addWidget(self.edit_manual_ip, stretch=2)

            manual_row.addWidget(QtWidgets.QLabel("机型:"))
            self.combo_manual_robot = QtWidgets.QComboBox()
            self.combo_manual_robot.addItem("自动探测 (/api/status)", "")
            for pid, prof in sorted(ROBOT_WAIST_PROFILES.items()):
                self.combo_manual_robot.addItem(f"{prof.display_name} ({pid})", pid)
            if args.robot and args.robot in ROBOT_WAIST_PROFILES:
                idx = self.combo_manual_robot.findData(args.robot)
                if idx >= 0:
                    self.combo_manual_robot.setCurrentIndex(idx)
            manual_row.addWidget(self.combo_manual_robot, stretch=1)

            btn_manual = QtWidgets.QPushButton("连接手动 IP")
            btn_manual.clicked.connect(self.accept_manual)
            manual_row.addWidget(btn_manual)
            layout.addWidget(manual_box)

            bottom_row = QtWidgets.QHBoxLayout()
            lbl_tip = QtWidgets.QLabel("提示: 双击表格任意一行或按 Enter 即可直接连接；同机有线与 Wi-Fi 双网卡已自动优先选择有线网卡。")
            lbl_tip.setStyleSheet("color: #9CA3AF; font-size: 12px;")
            bottom_row.addWidget(lbl_tip, stretch=1)

            btn_cancel = QtWidgets.QPushButton("取消")
            btn_cancel.clicked.connect(self.reject)
            bottom_row.addWidget(btn_cancel)

            self.btn_connect = QtWidgets.QPushButton("🔗 连接选中机器人")
            self.btn_connect.setDefault(True)
            self.btn_connect.setStyleSheet("background-color: #059669; border-color: #10B981; color: white;")
            self.btn_connect.clicked.connect(self.accept_selected)
            bottom_row.addWidget(self.btn_connect)
            layout.addLayout(bottom_row)

            self.scan_finished.connect(self._on_scan_done)
            QtCore.QTimer.singleShot(30, self.start_scan)

        def start_scan(self) -> None:
            if self._scanning:
                return
            self._scanning = True
            self.btn_rescan.setEnabled(False)
            self.lbl_status.setText("正在通过 UDP 5006 广播扫描局域网在线机器人...")

            def _worker() -> None:
                found = discover_robots(
                    http_port=args.http_port,
                    discovery_port=args.discovery_port,
                )
                self.scan_finished.emit(found)

            threading.Thread(target=_worker, daemon=True).start()

        def _on_scan_done(self, found_obj: object) -> None:
            self._scanning = False
            self.btn_rescan.setEnabled(True)
            robots: list[DiscoveredRobot] = list(found_obj) if isinstance(found_obj, list) else []
            if args.robot:
                # 若命令行指定了 --robot x1 / x1l，把匹配机型排到最前以便一键回车
                robots.sort(key=lambda r: (0 if r.profile_id == args.robot.lower() else 1))
            self._robots = robots
            self.table.setRowCount(len(robots))
            for row_idx, r in enumerate(robots):
                ip_txt = (
                    f"{r.robot_ip}  (备: {', '.join(r.alternate_ips)})"
                    if r.alternate_ips
                    else r.robot_ip
                )
                cells = [
                    f"{r.display_name} ({r.profile_id})",
                    ip_txt,
                    r.nic_badge,
                    f"Domain {r.domain_id}",
                    r.hw_badge,
                    r.control_badge,
                    f"{r.latency_ms:.0f} ms",
                ]
                for col_idx, text in enumerate(cells):
                    item = QtWidgets.QTableWidgetItem(text)
                    if col_idx == 2 and r.is_wired:
                        item.setForeground(QtGui.QColor("#93C5FD"))
                    elif col_idx == 4:
                        item.setForeground(
                            QtGui.QColor("#A7F3D0" if r.hardware_ready is True else "#FDE68A")
                        )
                    self.table.setItem(row_idx, col_idx, item)
                self.table.setRowHeight(row_idx, 36)

            if robots:
                self.table.selectRow(0)
                self.btn_connect.setEnabled(True)
                self.lbl_status.setText(f"已发现 {len(robots)} 台在线机器人，请选择要连接的目标：")
            else:
                self.btn_connect.setEnabled(False)
                self.lbl_status.setText("未扫描到在线机器人中间件，请检查网线/电源后点击「重新扫描」，或在下方手动输入 IP。")

        def accept_selected(self) -> None:
            row = self.table.currentRow()
            if 0 <= row < len(self._robots):
                self.selected_robot = self._robots[row]
                self.accept()
            elif self.edit_manual_ip.text().strip():
                self.accept_manual()

        def accept_manual(self) -> None:
            ip = self.edit_manual_ip.text().strip()
            if not ip:
                self.lbl_status.setText("请先填写要连接的机器人 IP 地址！")
                return
            forced_pid = str(self.combo_manual_robot.currentData() or "").strip()
            probed = probe_robot_endpoint(ip, http_port=args.http_port, timeout=1.2)
            if probed is not None:
                if forced_pid:
                    prof = ensure_robot_profile(forced_pid)
                    probed.profile_id = prof.robot_id
                    probed.display_name = prof.display_name
                self.selected_robot = probed
                self.accept()
                return
            pid = forced_pid or (args.robot if args.robot in ROBOT_WAIST_PROFILES else "x1l")
            prof = ensure_robot_profile(pid)
            _lip, iface, is_wired = detect_route_interface(ip)
            self.selected_robot = DiscoveredRobot(
                robot_ip=ip,
                http_port=args.http_port,
                profile_id=prof.robot_id,
                raw_profile_id=prof.robot_id,
                display_name=prof.display_name,
                domain_id=args.domain_id if args.domain_id is not None else prof.default_domain_id,
                is_wired=is_wired,
                local_iface=iface,
            )
            self.accept()

    dlg = RobotDiscoveryDialog()
    if dlg.exec_() == QtWidgets.QDialog.Accepted and dlg.selected_robot is not None:
        return dlg.selected_robot
    return None


def run_gui(args: argparse.Namespace) -> int:
    from PyQt5 import QtCore, QtGui, QtWidgets

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)

    selected_discovery: DiscoveredRobot | None = None
    explicit_ip = str(args.robot_ip or "").strip()
    explicit_robot = str(args.robot or "").strip().lower()
    if explicit_robot == "auto":
        explicit_robot = ""

    if not explicit_ip and not getattr(args, "no_discover", False):
        selected_discovery = _select_robot_via_discovery_dialog(app, args)
        if selected_discovery is None:
            return 0
        robot_ip = selected_discovery.robot_ip
        resolved_robot_id = explicit_robot or selected_discovery.profile_id
        profile = ensure_robot_profile(resolved_robot_id, selected_discovery.display_name)
        http_client = MiddlewareHttpClient(robot_ip, args.http_port)
        domain_id = (
            args.domain_id
            if args.domain_id is not None
            else selected_discovery.domain_id
        )
    else:
        if explicit_ip:
            probed = probe_robot_endpoint(explicit_ip, http_port=args.http_port, timeout=1.0)
            resolved_robot_id = explicit_robot or (
                probed.profile_id if probed is not None else "x1l"
            )
            profile = ensure_robot_profile(
                resolved_robot_id,
                probed.display_name if probed is not None else "",
            )
            robot_ip = explicit_ip
            http_client = MiddlewareHttpClient(robot_ip, args.http_port)
            if args.domain_id is not None:
                domain_id = args.domain_id
            elif probed is not None:
                domain_id = probed.domain_id
            else:
                detected = (
                    None
                    if robot_ip in ("127.0.0.1", "localhost")
                    else http_client.detect_remote_domain_id()
                )
                domain_id = detected if detected is not None else profile.default_domain_id
        else:
            profile = ensure_robot_profile(explicit_robot or "x1l")
            robot_ip = profile.default_ip
            http_client = MiddlewareHttpClient(robot_ip, args.http_port)
            if args.domain_id is not None:
                domain_id = args.domain_id
            else:
                detected = (
                    None
                    if robot_ip in ("127.0.0.1", "localhost")
                    else http_client.detect_remote_domain_id()
                )
                domain_id = detected if detected is not None else profile.default_domain_id

    fastdds_xml = configure_fastdds_environment(robot_ip, domain_id)

    import aiohttp
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Float64MultiArray, String

    engine = WaistJogEngine(profile)
    engine.set_jog_speed_deg_s(args.speed_deg_s or profile.default_speed_deg_s)
    hand_engine = HandJogEngine(profile.teleop_relpath)
    drag_tracker = ArmDragStateTracker()
    chassis_engine = ChassisJogEngine()
    clock_anchor = RobotClockAnchor()

    class WaistJogRosBridge(Node):
        def __init__(self) -> None:
            super().__init__(f"waist_jog_panel_{uuid.uuid4().hex[:6]}")
            self.lock = threading.Lock()
            self.published_frames = 0
            self.published_hand_frames = 0
            self.published_base_frames = 0
            self.feedback_count = 0
            self.hand_feedback_count = 0
            self.feedback_transport = ""

            latched_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.cmd_pub = self.create_publisher(JointState, "/hc_teleop/joint_cmd", 10)
            self.left_hand_pub = self.create_publisher(
                JointState, "/hc_teleop/joint_cmd_finger_left", 10
            )
            self.right_hand_pub = self.create_publisher(
                JointState, "/hc_teleop/joint_cmd_finger_right", 10
            )
            self.base_pub = self.create_publisher(Float64MultiArray, "/action/base/command", 10)
            self.drag_pub = self.create_publisher(String, "/control/arms/drag", 10)
            self.estop_pub = self.create_publisher(Bool, "/control/emergency_stop", 10)

            self.create_subscription(
                JointState,
                "/observation/joint_states",
                self._on_joint_states,
                qos_profile_sensor_data,
            )
            self.create_subscription(
                JointState,
                "/observation/hands/joint_states",
                self._on_hand_joint_states,
                qos_profile_sensor_data,
            )
            self.create_subscription(
                String,
                "/status/base",
                self._on_base_status,
                10,
            )
            self.create_subscription(
                String,
                "/status/arms/drag",
                self._on_drag_status,
                10,
            )
            self.create_subscription(
                String,
                "/status/control/ownership",
                self._on_ownership,
                latched_qos,
            )
            self.create_subscription(
                Bool,
                "/status/hardware/ready",
                self._on_hw_ready,
                latched_qos,
            )

        def ingest_feedback_sample(
            self,
            positions: dict[str, float],
            stamp_ns: int,
            transport: str,
        ) -> None:
            now_mono = time.monotonic()
            now_mono_ns = time.monotonic_ns()
            with self.lock:
                if engine.update_feedback(positions, now_mono):
                    self.feedback_count += 1
                    self.feedback_transport = transport
                    if stamp_ns > 0:
                        clock_anchor.observe_robot_stamp(stamp_ns, now_mono_ns)

        def ingest_hand_feedback_sample(
            self,
            positions: dict[str, float],
            stamp_ns: int,
        ) -> None:
            now_mono = time.monotonic()
            now_mono_ns = time.monotonic_ns()
            with self.lock:
                if hand_engine.update_feedback(positions, now_mono):
                    self.hand_feedback_count += 1
                    if stamp_ns > 0:
                        clock_anchor.observe_robot_stamp(stamp_ns, now_mono_ns)

        def _on_joint_states(self, msg: JointState) -> None:
            positions = dict(zip(msg.name, msg.position))
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            self.ingest_feedback_sample(positions, stamp_ns, "DDS")

        def _on_hand_joint_states(self, msg: JointState) -> None:
            positions = dict(zip(msg.name, msg.position))
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            self.ingest_hand_feedback_sample(positions, stamp_ns)

        def _on_ownership(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            self.apply_ownership_dict(data)

        def _on_base_status(self, msg: String) -> None:
            now_mono = time.monotonic()
            with self.lock:
                chassis_engine.update_status_json(msg.data, now_mono)

        def _on_drag_status(self, msg: String) -> None:
            now_mono = time.monotonic()
            with self.lock:
                drag_tracker.update_status_json(msg.data, now_mono)

        def publish_drag_command(self, cmd_json: str) -> None:
            msg = String()
            msg.data = cmd_json
            self.drag_pub.publish(msg)

        def ingest_base_status_raw(self, raw_json: str) -> None:
            now_mono = time.monotonic()
            with self.lock:
                chassis_engine.update_status_json(raw_json, now_mono)

        def apply_ownership_dict(self, data: dict[str, Any]) -> None:
            pub_ns = int(data.get("published_stamp_ns") or 0)
            now_mono_ns = time.monotonic_ns()
            with self.lock:
                if pub_ns > 0:
                    clock_anchor.observe_robot_stamp(pub_ns, now_mono_ns)
                state_str = str(data.get("state", "UNKNOWN"))
                engine.update_ownership(
                    state_str,
                    str(data.get("source", "")),
                )
                hand_engine.update_ownership(state_str)
                chassis_engine.update_ownership(state_str)
                legacy = data.get("legacy_control")
                if isinstance(legacy, dict) and isinstance(legacy.get("feedback_ready"), bool):
                    if legacy["feedback_ready"]:
                        engine.hardware_ready = True
                        chassis_engine.hardware_ready = True

        def _on_hw_ready(self, msg: Bool) -> None:
            with self.lock:
                ready = bool(msg.data)
                engine.hardware_ready = ready
                chassis_engine.hardware_ready = ready

        def publish_waist_targets(self, names: list[str], positions_rad: list[float]) -> None:
            fallback_ns = self.get_clock().now().nanoseconds
            with self.lock:
                stamp_ns = clock_anchor.next_command_stamp_ns(fallback_ns)
            msg = JointState()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            msg.header.frame_id = "waist_jog_panel"
            msg.name = names
            msg.position = positions_rad
            self.cmd_pub.publish(msg)
            self.published_frames += 1

        def publish_hand_targets(
            self, side: str, names: list[str], positions_rad: list[float]
        ) -> None:
            fallback_ns = self.get_clock().now().nanoseconds
            with self.lock:
                stamp_ns = clock_anchor.next_command_stamp_ns(fallback_ns)
            msg = JointState()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            msg.header.frame_id = "waist_jog_panel"
            msg.name = names
            msg.position = positions_rad
            pub = self.left_hand_pub if side == "left" else self.right_hand_pub
            pub.publish(msg)
            self.published_hand_frames += 1

        def publish_base_command(self, yaw_rad_s: float, forward_m_s: float, lateral_m_s: float) -> None:
            msg = Float64MultiArray()
            msg.data = [float(yaw_rad_s), float(forward_m_s), float(lateral_m_s)]
            self.base_pub.publish(msg)
            self.published_base_frames += 1

        def publish_estop(self) -> None:
            self.publish_base_command(0.0, 0.0, 0.0)
            msg = Bool()
            msg.data = True
            self.estop_pub.publish(msg)

    rclpy.init()
    ros_node = WaistJogRosBridge()
    bg_stop = threading.Event()

    def _spin_worker() -> None:
        while not bg_stop.is_set() and rclpy.ok():
            rclpy.spin_once(ros_node, timeout_sec=0.01)

    def _ws_telemetry_worker() -> None:
        """通过中间件 WebSocket + Ownership 轮询同步实时全身/灵巧手关节角与机器人时钟。"""
        if robot_ip in ("127.0.0.1", "localhost"):
            return

        async def _loop() -> None:
            last_poll = 0.0
            while not bg_stop.is_set():
                now_s = time.monotonic()
                if now_s - last_poll >= 0.5:
                    last_poll = now_s
                    try:
                        snap = await asyncio.to_thread(http_client.get_ownership)
                        ros_node.apply_ownership_dict(snap)
                    except Exception:
                        pass

                schemes = (
                    [("wss" if http_client.scheme == "https" else "ws", http_client.scheme)]
                    if http_client._scheme
                    else [("ws", "http"), ("wss", "https")]
                )
                connected = False
                for ws_scheme, http_scheme in schemes:
                    if bg_stop.is_set():
                        return
                    ws_url = f"{ws_scheme}://{robot_ip}:{args.http_port}/ws"
                    headers = {"Origin": f"{http_scheme}://{robot_ip}:{args.http_port}"}
                    cookie = http_client.cookie_header()
                    if cookie:
                        headers["Cookie"] = cookie
                    ssl_arg: Any = http_client.ssl_context if ws_scheme == "wss" else False
                    try:
                        async with aiohttp.ClientSession() as session:
                            async with session.ws_connect(
                                ws_url,
                                headers=headers,
                                ssl=ssl_arg,
                                heartbeat=5.0,
                                timeout=2.5,
                            ) as ws:
                                connected = True
                                while not bg_stop.is_set():
                                    if time.monotonic() - last_poll >= 0.5:
                                        last_poll = time.monotonic()
                                        try:
                                            snap = await asyncio.to_thread(
                                                http_client.get_ownership
                                            )
                                            ros_node.apply_ownership_dict(snap)
                                        except Exception:
                                            pass
                                    try:
                                        msg = await asyncio.wait_for(ws.receive(), timeout=0.25)
                                    except asyncio.TimeoutError:
                                        continue
                                    if msg.type in (
                                        aiohttp.WSMsgType.CLOSED,
                                        aiohttp.WSMsgType.ERROR,
                                    ):
                                        break
                                    if msg.type != aiohttp.WSMsgType.TEXT:
                                        continue
                                    try:
                                        pkt = json.loads(msg.data)
                                    except ValueError:
                                        continue
                                    topic = pkt.get("topic")
                                    payload = pkt.get("payload")
                                    if (
                                        pkt.get("kind") == "ros_message"
                                        and topic
                                        in (
                                            "/observation/joint_states",
                                            "/observation/waist/joint_states",
                                        )
                                        and isinstance(payload, dict)
                                    ):
                                        names = payload.get("name") or []
                                        pos = payload.get("position") or []
                                        if len(names) == len(pos) and names:
                                            hdr = payload.get("header") or {}
                                            st = hdr.get("stamp") or {}
                                            stamp_ns = (
                                                int(st.get("sec") or 0) * 1_000_000_000
                                                + int(st.get("nanosec") or 0)
                                            )
                                            ros_node.ingest_feedback_sample(
                                                dict(zip(names, pos)), stamp_ns, "WS"
                                            )
                                    elif (
                                        pkt.get("kind") == "ros_message"
                                        and topic == "/observation/hands/joint_states"
                                        and isinstance(payload, dict)
                                    ):
                                        names = payload.get("name") or []
                                        pos = payload.get("position") or []
                                        if len(names) == len(pos) and names:
                                            hdr = payload.get("header") or {}
                                            st = hdr.get("stamp") or {}
                                            stamp_ns = (
                                                int(st.get("sec") or 0) * 1_000_000_000
                                                + int(st.get("nanosec") or 0)
                                            )
                                            ros_node.ingest_hand_feedback_sample(
                                                dict(zip(names, pos)), stamp_ns
                                            )
                                    elif (
                                        pkt.get("kind") == "ros_message"
                                        and topic == "/status/base"
                                        and isinstance(payload, dict)
                                        and isinstance(payload.get("data"), str)
                                    ):
                                        ros_node.ingest_base_status_raw(payload["data"])
                                    elif pkt.get("kind") == "control_ownership" and isinstance(
                                        payload, dict
                                    ):
                                        ros_node.apply_ownership_dict(payload)
                        break
                    except Exception:
                        continue
                if not connected:
                    await asyncio.sleep(0.6)

        asyncio.run(_loop())

    spin_thread = threading.Thread(target=_spin_worker, daemon=True)
    ws_thread = threading.Thread(target=_ws_telemetry_worker, daemon=True)
    spin_thread.start()
    ws_thread.start()

    class WaistJogWindow(QtWidgets.QWidget):
        discovery_finished = QtCore.pyqtSignal(object)

        def __init__(self) -> None:
            super().__init__()
            self.setWindowTitle(
                f"HC 全身单关节点动上位机 (双臂/灵巧手/腰部/底盘) — {profile.display_name} ({robot_ip}, Domain {domain_id})"
            )
            self.setMinimumSize(1120, 780)
            self.setFocusPolicy(QtCore.Qt.StrongFocus)
            self._held_buttons: dict[tuple[str, int], QtWidgets.QPushButton] = {}
            self._held_hand_buttons: dict[tuple[str, int], QtWidgets.QPushButton] = {}
            self._held_keys: set[tuple[str, int]] = set()
            self._key_map: dict[int, tuple[str, int]] = {}
            self._chassis_buttons: dict[str, QtWidgets.QPushButton] = {}
            self._held_chassis_keys: dict[int, str] = {}
            self._chassis_key_map: dict[int, str] = {}
            self._joint_widgets: dict[str, dict[str, Any]] = {}
            self._hand_widgets: dict[str, dict[str, Any]] = {}
            self._waist_tab_index = 2
            self._chassis_tab_index = 3
            self._last_tick_s = time.monotonic()
            self._discovered_robots: list[DiscoveredRobot] = []
            self._discovering = False
            self.pending_switch_target: tuple[str, str, int | None, int] | None = None

            self._apply_dark_theme()
            self._build_ui()
            self.discovery_finished.connect(self._on_discovery_finished)
            QtCore.QTimer.singleShot(120, self._refresh_robot_discovery)

            self._timer = QtCore.QTimer(self)
            self._timer.setInterval(20)  # 50 Hz 控制与界面刷新
            self._timer.timeout.connect(self._on_tick)
            self._timer.start()

        def _apply_dark_theme(self) -> None:
            self.setStyleSheet(
                """
                QWidget {
                    background-color: #111827;
                    color: #F3F4F6;
                    font-family: "Noto Sans CJK SC", "Microsoft YaHei", sans-serif;
                    font-size: 13px;
                }
                QGroupBox {
                    border: 1px solid #374151;
                    border-radius: 8px;
                    margin-top: 8px;
                    padding: 10px;
                    background-color: #1F2937;
                    font-weight: bold;
                }
                QGroupBox::title {
                    subcontrol-origin: margin;
                    left: 12px;
                    padding: 0 6px;
                    color: #93C5FD;
                }
                QTabWidget::pane {
                    border: 1px solid #374151;
                    border-radius: 8px;
                    background-color: #1F2937;
                    padding: 6px;
                }
                QTabBar::tab {
                    background-color: #1F2937;
                    color: #9CA3AF;
                    border: 1px solid #374151;
                    border-bottom: none;
                    border-top-left-radius: 6px;
                    border-top-right-radius: 6px;
                    padding: 8px 18px;
                    margin-right: 4px;
                    font-weight: bold;
                }
                QTabBar::tab:selected {
                    background-color: #2563EB;
                    color: #FFFFFF;
                    border-color: #3B82F6;
                }
                QTabBar::tab:hover:!selected {
                    background-color: #374151;
                    color: #F3F4F6;
                }
                QScrollArea {
                    border: none;
                    background-color: transparent;
                }
                QPushButton {
                    background-color: #374151;
                    border: 1px solid #4B5563;
                    border-radius: 6px;
                    padding: 6px 12px;
                    font-weight: bold;
                }
                QPushButton:hover {
                    background-color: #4B5563;
                }
                QPushButton:pressed {
                    background-color: #2563EB;
                    border-color: #60A5FA;
                }
                QLineEdit, QDoubleSpinBox, QComboBox {
                    background-color: #111827;
                    border: 1px solid #4B5563;
                    border-radius: 5px;
                    padding: 4px 8px;
                    color: #F9FAFB;
                }
                QComboBox QAbstractItemView {
                    background-color: #1F2937;
                    color: #F9FAFB;
                    selection-background-color: #1D4ED8;
                }
                QProgressBar {
                    border: 1px solid #374151;
                    border-radius: 5px;
                    background-color: #111827;
                    text-align: center;
                    height: 16px;
                }
                QProgressBar::chunk {
                    background-color: #3B82F6;
                    border-radius: 4px;
                }
                """
            )

        def _make_joint_card(
            self,
            spec: WaistJointSpec,
            *,
            compact: bool = False,
        ) -> QtWidgets.QFrame:
            card = QtWidgets.QFrame()
            card.setStyleSheet(
                "QFrame { background-color: #111827; border: 1px solid #374151; border-radius: 6px; padding: 4px; }"
            )
            row = QtWidgets.QHBoxLayout(card)
            row.setContentsMargins(8, 4, 8, 4)
            row.setSpacing(8)

            info_col = QtWidgets.QVBoxLayout()
            info_col.setSpacing(2)
            lbl_title = QtWidgets.QLabel(f"{spec.name}  —  {spec.label}")
            lbl_title.setStyleSheet(
                f"font-size: {'13px' if compact else '14px'}; font-weight: bold; color: #F9FAFB; border: none;"
            )
            home_val = profile.home_joints_rad.get(spec.name)
            home_txt = f" | 初始: {math.degrees(home_val):+.1f}°" if home_val is not None else ""
            key_txt = (
                f" | 键: [{spec.key_minus}]/[{spec.key_plus}]"
                if (spec.key_minus and spec.key_plus)
                else ""
            )
            lbl_lim = QtWidgets.QLabel(
                f"限位: [{spec.lower_deg:+.1f}°, {spec.upper_deg:+.1f}°]{home_txt}{key_txt}"
            )
            lbl_lim.setStyleSheet("font-size: 11px; color: #9CA3AF; border: none;")
            info_col.addWidget(lbl_title)
            info_col.addWidget(lbl_lim)
            row.addLayout(info_col, stretch=3)

            gauge_col = QtWidgets.QVBoxLayout()
            gauge_col.setSpacing(2)
            bar = QtWidgets.QProgressBar()
            bar.setRange(0, 1000)
            bar.setValue(500)
            bar.setFormat("--.-°")
            lbl_angles = QtWidgets.QLabel("实测: --.--° | 目标: --.--°")
            lbl_angles.setStyleSheet(
                "font-family: monospace; font-size: 11px; color: #D1D5DB; border: none;"
            )
            gauge_col.addWidget(bar)
            gauge_col.addWidget(lbl_angles)
            row.addLayout(gauge_col, stretch=3)

            minus_txt = f"◀ - ({spec.key_minus})" if spec.key_minus else "◀ 按住 -"
            plus_txt = f"+ ({spec.key_plus}) ▶" if spec.key_plus else "按住 + ▶"
            btn_minus = QtWidgets.QPushButton(minus_txt)
            btn_plus = QtWidgets.QPushButton(plus_txt)
            for btn, direction in ((btn_minus, -1), (btn_plus, 1)):
                btn.setAutoRepeat(False)
                btn.setFocusPolicy(QtCore.Qt.NoFocus)
                btn.setMinimumHeight(36 if compact else 42)
                btn.setMinimumWidth(84 if compact else 116)
                btn.pressed.connect(lambda j=spec.name, d=direction: self._start_jog(j, d))
                btn.released.connect(lambda j=spec.name: self._stop_jog(j))
                self._held_buttons[(spec.name, direction)] = btn

            row.addWidget(btn_minus)
            row.addWidget(btn_plus)
            self._joint_widgets[spec.name] = {
                "spec": spec,
                "bar": bar,
                "angles": lbl_angles,
                "btn_minus": btn_minus,
                "btn_plus": btn_plus,
            }
            return card

        def _make_finger_card(self, spec: FingerJointSpec) -> QtWidgets.QFrame:
            card = QtWidgets.QFrame()
            card.setStyleSheet(
                "QFrame { background-color: #111827; border: 1px solid #374151; border-radius: 6px; padding: 3px; }"
            )
            row = QtWidgets.QHBoxLayout(card)
            row.setContentsMargins(8, 3, 8, 3)
            row.setSpacing(6)

            info_col = QtWidgets.QVBoxLayout()
            info_col.setSpacing(1)
            lbl_title = QtWidgets.QLabel(f"{spec.label}  ({spec.name})")
            lbl_title.setStyleSheet(
                "font-size: 12px; font-weight: bold; color: #F9FAFB; border: none;"
            )
            lbl_lim = QtWidgets.QLabel(
                f"限位 [{spec.lower_deg:+.1f}°, {spec.upper_deg:+.1f}°] | 张 {spec.open_deg:+.1f}° / 握 {spec.closed_deg:+.1f}°"
            )
            lbl_lim.setStyleSheet("font-size: 11px; color: #9CA3AF; border: none;")
            info_col.addWidget(lbl_title)
            info_col.addWidget(lbl_lim)
            row.addLayout(info_col, stretch=3)

            gauge_col = QtWidgets.QVBoxLayout()
            gauge_col.setSpacing(1)
            bar = QtWidgets.QProgressBar()
            bar.setRange(0, 1000)
            bar.setValue(500)
            bar.setFormat("--.-°")
            lbl_angles = QtWidgets.QLabel("实测: --.--° | 目标: --.--°")
            lbl_angles.setStyleSheet(
                "font-family: monospace; font-size: 11px; color: #D1D5DB; border: none;"
            )
            gauge_col.addWidget(bar)
            gauge_col.addWidget(lbl_angles)
            row.addLayout(gauge_col, stretch=3)

            btn_minus = QtWidgets.QPushButton("◀ -")
            btn_plus = QtWidgets.QPushButton("+ ▶")
            for btn, direction in ((btn_minus, -1), (btn_plus, 1)):
                btn.setAutoRepeat(False)
                btn.setFocusPolicy(QtCore.Qt.NoFocus)
                btn.setMinimumHeight(32)
                btn.setMinimumWidth(68)
                btn.pressed.connect(lambda j=spec.name, d=direction: self._start_hand_jog(j, d))
                btn.released.connect(lambda j=spec.name: self._stop_hand_jog(j))
                self._held_hand_buttons[(spec.name, direction)] = btn

            row.addWidget(btn_minus)
            row.addWidget(btn_plus)
            self._hand_widgets[spec.name] = {
                "spec": spec,
                "bar": bar,
                "angles": lbl_angles,
                "btn_minus": btn_minus,
                "btn_plus": btn_plus,
            }
            return card

        def _build_ui(self) -> None:
            root = QtWidgets.QVBoxLayout(self)
            root.setSpacing(8)

            status_box = QtWidgets.QGroupBox("连接与控制权状态")
            status_layout = QtWidgets.QVBoxLayout(status_box)

            discover_row = QtWidgets.QHBoxLayout()
            lbl_target = QtWidgets.QLabel("在线机器人:")
            lbl_target.setStyleSheet("font-weight: bold; color: #93C5FD;")
            discover_row.addWidget(lbl_target)

            self.robot_combo = QtWidgets.QComboBox()
            self.robot_combo.setFocusPolicy(QtCore.Qt.NoFocus)
            self.robot_combo.addItem(
                f"● 当前连接: {profile.display_name} [{robot_ip}] (Domain {domain_id})",
                {"kind": "current", "ip": robot_ip, "profile_id": profile.robot_id, "domain_id": domain_id},
            )
            self.robot_combo.addItem("➕ 手动输入机器人 IP...", {"kind": "manual"})
            self.robot_combo.currentIndexChanged.connect(self._on_robot_combo_changed)
            discover_row.addWidget(self.robot_combo, stretch=1)

            self.manual_ip_edit = QtWidgets.QLineEdit()
            self.manual_ip_edit.setPlaceholderText("输入目标机器人 IP，如 192.168.8.7")
            self.manual_ip_edit.setFixedWidth(210)
            self.manual_ip_edit.setVisible(False)
            discover_row.addWidget(self.manual_ip_edit)

            self.btn_rescan_robots = QtWidgets.QPushButton("🔍 扫描发现")
            self.btn_rescan_robots.setFocusPolicy(QtCore.Qt.NoFocus)
            self.btn_rescan_robots.clicked.connect(self._refresh_robot_discovery)
            discover_row.addWidget(self.btn_rescan_robots)

            self.btn_switch_robot = QtWidgets.QPushButton("🔗 切换机器人")
            self.btn_switch_robot.setFocusPolicy(QtCore.Qt.NoFocus)
            self.btn_switch_robot.setStyleSheet("background-color: #1D4ED8; border-color: #3B82F6;")
            self.btn_switch_robot.clicked.connect(self._switch_selected_robot)
            discover_row.addWidget(self.btn_switch_robot)
            status_layout.addLayout(discover_row)

            badges_row = QtWidgets.QHBoxLayout()
            self.lbl_feedback = QtWidgets.QLabel("关节反馈: 等待连接...")
            self.lbl_hands = QtWidgets.QLabel("灵巧手: 等待状态...")
            self.lbl_chassis = QtWidgets.QLabel("底盘: 等待状态...")
            self.lbl_hw = QtWidgets.QLabel("硬件: 未知")
            self.lbl_auth = QtWidgets.QLabel("控制权: UNKNOWN")
            for lbl in (
                self.lbl_feedback,
                self.lbl_hands,
                self.lbl_chassis,
                self.lbl_hw,
                self.lbl_auth,
            ):
                lbl.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #374151; font-weight: bold;"
                )
                badges_row.addWidget(lbl)
            status_layout.addLayout(badges_row)

            net_hint = (
                f"FastDDS 单播绑定: {fastdds_xml}"
                if fastdds_xml
                else "FastDDS: 默认局域网发现 (本机模式或外部已指定 XML)"
            )
            lbl_hint = QtWidgets.QLabel(
                f"目标机器人: {robot_ip} (ROS_DOMAIN_ID={domain_id})  |  {net_hint}\n"
                "提示: 点击「开启程序控制 (AUTO)」后，即可在下方各标签页单独点动手臂每个关节、灵巧手每个手指关节、腰部或底盘。"
            )
            lbl_hint.setStyleSheet("color: #9CA3AF; font-size: 12px;")
            status_layout.addWidget(lbl_hint)

            ctrl_row = QtWidgets.QHBoxLayout()
            btn_auto = QtWidgets.QPushButton("开启程序控制 (AUTO)")
            btn_auto.setStyleSheet("background-color: #059669; border-color: #10B981;")
            btn_auto.clicked.connect(
                lambda: self._call_http_action("start_model", "已开启程序控制 (AUTO)，可以按住单关节点动")
            )

            btn_hold = QtWidgets.QPushButton("暂停控制 (HOLD)")
            btn_hold.setStyleSheet("background-color: #D97706; border-color: #F59E0B;")
            btn_hold.clicked.connect(lambda: self._call_http_action("hold", "已暂停控制 (HOLD)"))

            btn_vr = QtWidgets.QPushButton("退出并切回 VR")
            btn_vr.clicked.connect(
                lambda: self._call_http_action("disable", "已退出程序控制，恢复 VR 控制源")
            )

            btn_estop = QtWidgets.QPushButton("紧急停止 (Space)")
            btn_estop.setStyleSheet("background-color: #DC2626; border-color: #EF4444; color: white;")
            btn_estop.clicked.connect(self._trigger_estop)

            for b in (btn_auto, btn_hold, btn_vr, btn_estop):
                b.setFocusPolicy(QtCore.Qt.NoFocus)
                ctrl_row.addWidget(b)
            status_layout.addLayout(ctrl_row)

            auth_row = QtWidgets.QHBoxLayout()
            auth_row.addWidget(QtWidgets.QLabel("中间件登录(若开启鉴权): 账号"))
            self.edit_user = QtWidgets.QLineEdit("admin")
            self.edit_user.setFixedWidth(90)
            auth_row.addWidget(self.edit_user)
            auth_row.addWidget(QtWidgets.QLabel("密码"))
            self.edit_pass = QtWidgets.QLineEdit()
            self.edit_pass.setEchoMode(QtWidgets.QLineEdit.Password)
            self.edit_pass.setPlaceholderText("未开鉴权无需填写")
            self.edit_pass.setFixedWidth(140)
            auth_row.addWidget(self.edit_pass)
            btn_login = QtWidgets.QPushButton("登录中间件")
            btn_login.clicked.connect(self._login_middleware)
            auth_row.addWidget(btn_login)
            auth_row.addStretch(1)
            status_layout.addLayout(auth_row)
            root.addWidget(status_box)

            # 全局角速度 + 慢速回初始位快捷栏
            top_bar = QtWidgets.QHBoxLayout()
            speed_box = QtWidgets.QGroupBox("手臂/腰部点动角速度（按下即动，松开立停）")
            speed_layout = QtWidgets.QHBoxLayout(speed_box)
            self.speed_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            self.speed_slider.setFocusPolicy(QtCore.Qt.NoFocus)
            self.speed_slider.setRange(10, int(profile.max_speed_deg_s * 10))
            self.speed_slider.setValue(int(engine.jog_speed_deg_s * 10))
            self.speed_spin = QtWidgets.QDoubleSpinBox()
            self.speed_spin.setRange(1.0, profile.max_speed_deg_s)
            self.speed_spin.setSingleStep(1.0)
            self.speed_spin.setSuffix(" °/s")
            self.speed_spin.setValue(engine.jog_speed_deg_s)
            self.speed_slider.valueChanged.connect(lambda v: self.speed_spin.setValue(v / 10.0))
            self.speed_spin.valueChanged.connect(self._on_speed_changed)

            speed_layout.addWidget(QtWidgets.QLabel("角速度:"))
            speed_layout.addWidget(self.speed_slider, stretch=1)
            speed_layout.addWidget(self.speed_spin)
            for label, val in (("微调 3°/s", 3.0), ("标准 8°/s", 8.0), ("快速 15°/s", 15.0)):
                if val <= profile.max_speed_deg_s:
                    btn_p = QtWidgets.QPushButton(label)
                    btn_p.setFocusPolicy(QtCore.Qt.NoFocus)
                    btn_p.clicked.connect(lambda _=False, s=val: self.speed_spin.setValue(s))
                    speed_layout.addWidget(btn_p)
            top_bar.addWidget(speed_box, stretch=5)

            preset_box = QtWidgets.QGroupBox("慢速回初始位置（双臂 8°/s · 腰 4°/s · Space 随时立停）")
            preset_layout = QtWidgets.QHBoxLayout(preset_box)

            btn_home_arms = QtWidgets.QPushButton("双臂慢速回初始位")
            btn_home_arms.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_home_arms.setStyleSheet("background-color: #0284C7; border-color: #38BDF8;")
            btn_home_arms.clicked.connect(lambda: self._start_arm_home("both"))
            preset_layout.addWidget(btn_home_arms)

            btn_home_waist = QtWidgets.QPushButton("腰部回初始位")
            btn_home_waist.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_home_waist.setStyleSheet("background-color: #1D4ED8; border-color: #3B82F6;")
            btn_home_waist.clicked.connect(lambda: self._start_home(include_arms=False))
            preset_layout.addWidget(btn_home_waist)

            btn_home_all = QtWidgets.QPushButton("全身回初始位")
            btn_home_all.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_home_all.setStyleSheet("background-color: #4338CA; border-color: #6366F1;")
            btn_home_all.clicked.connect(lambda: self._start_home(include_arms=True))
            preset_layout.addWidget(btn_home_all)

            btn_home_stop = QtWidgets.QPushButton("停止预设运动")
            btn_home_stop.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_home_stop.setStyleSheet("background-color: #B45309; border-color: #F59E0B;")
            btn_home_stop.clicked.connect(
                lambda: self._stop_all_jogs("已手动中止预设运动，保持当前角度。")
            )
            preset_layout.addWidget(btn_home_stop)
            top_bar.addWidget(preset_box, stretch=6)
            root.addLayout(top_bar)

            # 主控制区：4 标签页（双臂 14 轴 / 灵巧手 20 轴 / 腰部 / 底盘）
            self.tabs = QtWidgets.QTabWidget()
            self.tabs.currentChanged.connect(
                lambda _: self._stop_all_jogs("切换控制页，已自动松开当前活动点动。")
            )

            # --- Tab 0: 双臂单关节控制 (左臂 7 轴 + 右臂 7 轴 + 末端按钮拖拽示教模式) ---
            arms_tab = QtWidgets.QWidget()
            arms_tab_v = QtWidgets.QVBoxLayout(arms_tab)
            arms_tab_v.setSpacing(8)

            drag_bar = QtWidgets.QGroupBox(
                "末端物理按钮零力拖拽示教（开启后按住手臂末端法兰物理按钮即可直接手拖，松开按钮即锁住；退出拖拽自动零跳变对齐）"
            )
            drag_row = QtWidgets.QHBoxLayout(drag_bar)
            self.btn_both_drag_on = QtWidgets.QPushButton("双臂开启拖拽模式")
            self.btn_both_drag_on.setFocusPolicy(QtCore.Qt.NoFocus)
            self.btn_both_drag_on.setStyleSheet("background-color: #0D9488; border-color: #2DD4BF;")
            self.btn_both_drag_on.clicked.connect(lambda: self._set_arm_drag(both=True))
            drag_row.addWidget(self.btn_both_drag_on)

            self.btn_both_drag_off = QtWidgets.QPushButton("双臂退出拖拽模式")
            self.btn_both_drag_off.setFocusPolicy(QtCore.Qt.NoFocus)
            self.btn_both_drag_off.setStyleSheet("background-color: #475569; border-color: #94A3B8;")
            self.btn_both_drag_off.clicked.connect(lambda: self._set_arm_drag(both=False))
            drag_row.addWidget(self.btn_both_drag_off)

            btn_copy_pose = QtWidgets.QPushButton("复制当前双臂关节角 (rad/°)")
            btn_copy_pose.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_copy_pose.setStyleSheet("background-color: #1E40AF; border-color: #60A5FA;")
            btn_copy_pose.clicked.connect(self._copy_current_arm_angles)
            drag_row.addWidget(btn_copy_pose)
            drag_row.addStretch(1)
            arms_tab_v.addWidget(drag_bar)

            arms_outer = QtWidgets.QHBoxLayout()
            arms_outer.setSpacing(12)
            self._drag_toggle_btns: dict[str, QtWidgets.QPushButton] = {}
            self._tip_badges: dict[str, QtWidgets.QLabel] = {}

            for side_key, title, joint_list in (
                ("left", "左臂 7 轴单关节点动 (Joint1_L ~ Joint7_L)", LEFT_ARM_JOINTS),
                ("right", "右臂 7 轴单关节点动 (Joint1_R ~ Joint7_R)", RIGHT_ARM_JOINTS),
            ):
                col_box = QtWidgets.QGroupBox(title)
                col_layout = QtWidgets.QVBoxLayout(col_box)
                col_layout.setSpacing(6)
                hdr_row = QtWidgets.QHBoxLayout()
                side_cn = "左臂" if side_key == "left" else "右臂"
                btn_side_home = QtWidgets.QPushButton(f"{side_cn}慢速回初始位")
                btn_side_home.setFocusPolicy(QtCore.Qt.NoFocus)
                btn_side_home.setStyleSheet("background-color: #0369A1; border-color: #38BDF8;")
                btn_side_home.clicked.connect(lambda _=False, s=side_key: self._start_arm_home(s))
                hdr_row.addWidget(btn_side_home)

                btn_side_drag = QtWidgets.QPushButton(f"开启{side_cn}拖拽")
                btn_side_drag.setFocusPolicy(QtCore.Qt.NoFocus)
                btn_side_drag.setStyleSheet("background-color: #0F766E; border-color: #14B8A6;")
                btn_side_drag.clicked.connect(lambda _=False, s=side_key: self._toggle_side_drag(s))
                hdr_row.addWidget(btn_side_drag)
                self._drag_toggle_btns[side_key] = btn_side_drag

                lbl_tip = QtWidgets.QLabel("末端按钮: 待命")
                lbl_tip.setStyleSheet(
                    "padding: 4px 8px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-size: 12px; font-weight: bold;"
                )
                hdr_row.addWidget(lbl_tip)
                self._tip_badges[side_key] = lbl_tip

                hdr_row.addStretch(1)
                col_layout.addLayout(hdr_row)
                for jname in joint_list:
                    col_layout.addWidget(
                        self._make_joint_card(engine.arm_specs[jname], compact=True)
                    )
                col_layout.addStretch(1)
                arms_outer.addWidget(col_box, stretch=1)

            arms_tab_v.addLayout(arms_outer, stretch=1)
            self.tabs.addTab(arms_tab, "双臂单关节与拖拽 (14 轴)")

            # --- Tab 1: 灵巧手单关节控制 (左手 10 轴 + 右手 10 轴) ---
            hands_tab = QtWidgets.QWidget()
            hands_v = QtWidgets.QVBoxLayout(hands_tab)
            hands_v.setSpacing(8)

            h_speed_row = QtWidgets.QHBoxLayout()
            h_speed_row.addWidget(QtWidgets.QLabel("手指点动角速度:"))
            self.hand_speed_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            self.hand_speed_slider.setFocusPolicy(QtCore.Qt.NoFocus)
            self.hand_speed_slider.setRange(10, int(HandJogEngine.MAX_SPEED_DEG_S * 10))
            self.hand_speed_slider.setValue(int(hand_engine.jog_speed_deg_s * 10))
            self.hand_speed_spin = QtWidgets.QDoubleSpinBox()
            self.hand_speed_spin.setRange(1.0, HandJogEngine.MAX_SPEED_DEG_S)
            self.hand_speed_spin.setSingleStep(2.0)
            self.hand_speed_spin.setSuffix(" °/s")
            self.hand_speed_spin.setValue(hand_engine.jog_speed_deg_s)
            self.hand_speed_slider.valueChanged.connect(
                lambda v: self.hand_speed_spin.setValue(v / 10.0)
            )
            self.hand_speed_spin.valueChanged.connect(self._on_hand_speed_changed)
            h_speed_row.addWidget(self.hand_speed_slider, stretch=1)
            h_speed_row.addWidget(self.hand_speed_spin)
            for label, val in (("微调 10°/s", 10.0), ("标准 25°/s", 25.0), ("快速 50°/s", 50.0)):
                btn_hp = QtWidgets.QPushButton(label)
                btn_hp.setFocusPolicy(QtCore.Qt.NoFocus)
                btn_hp.clicked.connect(lambda _=False, s=val: self.hand_speed_spin.setValue(s))
                h_speed_row.addWidget(btn_hp)

            btn_both_open = QtWidgets.QPushButton("双手全张开")
            btn_both_open.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_both_open.setStyleSheet("background-color: #059669; border-color: #10B981;")
            btn_both_open.clicked.connect(lambda: self._start_both_hands_preset("open"))
            h_speed_row.addWidget(btn_both_open)

            btn_both_close = QtWidgets.QPushButton("双手全握拳")
            btn_both_close.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_both_close.setStyleSheet("background-color: #7C3AED; border-color: #A78BFA;")
            btn_both_close.clicked.connect(lambda: self._start_both_hands_preset("closed"))
            h_speed_row.addWidget(btn_both_close)
            hands_v.addLayout(h_speed_row)

            hands_scroll = QtWidgets.QScrollArea()
            hands_scroll.setWidgetResizable(True)
            hands_container = QtWidgets.QWidget()
            hands_cols = QtWidgets.QHBoxLayout(hands_container)
            hands_cols.setSpacing(12)

            for side_key, title in (
                ("left", "左手灵巧手 10 轴单关节点动 (L_thumb ~ L_pinky)"),
                ("right", "右手灵巧手 10 轴单关节点动 (R_thumb ~ R_pinky)"),
            ):
                hbox = QtWidgets.QGroupBox(title)
                hlayout = QtWidgets.QVBoxLayout(hbox)
                hlayout.setSpacing(5)
                h_hdr = QtWidgets.QHBoxLayout()
                cn_s = "左手" if side_key == "left" else "右手"
                b_open = QtWidgets.QPushButton(f"{cn_s}全张开")
                b_open.setFocusPolicy(QtCore.Qt.NoFocus)
                b_open.setStyleSheet("background-color: #047857; border-color: #10B981;")
                b_open.clicked.connect(
                    lambda _=False, s=side_key: self._start_hand_preset(s, "open")
                )
                b_close = QtWidgets.QPushButton(f"{cn_s}全握拳")
                b_close.setFocusPolicy(QtCore.Qt.NoFocus)
                b_close.setStyleSheet("background-color: #6D28D9; border-color: #8B5CF6;")
                b_close.clicked.connect(
                    lambda _=False, s=side_key: self._start_hand_preset(s, "closed")
                )
                h_hdr.addWidget(b_open)
                h_hdr.addWidget(b_close)
                h_hdr.addStretch(1)
                hlayout.addLayout(h_hdr)
                for fspec in hand_engine.hand_specs_by_side.get(side_key, ()):
                    hlayout.addWidget(self._make_finger_card(fspec))
                hlayout.addStretch(1)
                hands_cols.addWidget(hbox, stretch=1)

            hands_scroll.setWidget(hands_container)
            hands_v.addWidget(hands_scroll, stretch=1)
            self.tabs.addTab(hands_tab, "灵巧手单关节控制 (20 轴)")

            # --- Tab 2: 腰部单关节控制 ---
            waist_tab = QtWidgets.QWidget()
            waist_v = QtWidgets.QVBoxLayout(waist_tab)
            waist_hdr = QtWidgets.QHBoxLayout()
            btn_w_home = QtWidgets.QPushButton("腰部慢速回初始位 (原 Home · 4°/s)")
            btn_w_home.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_w_home.setStyleSheet("background-color: #1D4ED8; border-color: #3B82F6;")
            btn_w_home.clicked.connect(lambda: self._start_home(include_arms=False))
            waist_hdr.addWidget(btn_w_home)
            if profile.recorded_waist_rad:
                btn_rec_waist = QtWidgets.QPushButton("腰部慢速去记录位 (-8.9°/+8.9°/+32.1°)")
                btn_rec_waist.setFocusPolicy(QtCore.Qt.NoFocus)
                btn_rec_waist.setStyleSheet("background-color: #0F766E; border-color: #14B8A6;")
                btn_rec_waist.clicked.connect(self._start_recorded_waist)
                waist_hdr.addWidget(btn_rec_waist)
            waist_hdr.addStretch(1)
            waist_v.addLayout(waist_hdr)

            joints_box = QtWidgets.QGroupBox(
                "腰部单关节点动面板（需机器人端开启 waist_control:=true · 支持鼠标按住或本页快捷键）"
            )
            joints_layout = QtWidgets.QVBoxLayout(joints_box)
            joints_layout.setSpacing(8)
            for spec in profile.joints:
                joints_layout.addWidget(self._make_joint_card(spec, compact=False))
                self._key_map[getattr(QtCore.Qt, f"Key_{spec.key_minus}")] = (spec.name, -1)
                self._key_map[getattr(QtCore.Qt, f"Key_{spec.key_plus}")] = (spec.name, 1)
            waist_v.addWidget(joints_box)
            waist_v.addStretch(1)
            self._waist_tab_index = self.tabs.addTab(waist_tab, f"腰部单关节控制 ({len(profile.joints)} 轴)")

            # --- Tab 3: 底盘点动控制 ---
            chassis_tab = QtWidgets.QWidget()
            chassis_v = QtWidgets.QVBoxLayout(chassis_tab)
            chassis_box = QtWidgets.QGroupBox(
                "底盘六向点动控制面板（需机器人端开启 chassis_control:=true · 按住即走，松开立停 · 本页快捷键 U/I/O/J/K/L 或 ↑↓←→）"
            )
            chassis_outer = QtWidgets.QHBoxLayout(chassis_box)
            chassis_outer.setSpacing(16)

            c_cfg_col = QtWidgets.QVBoxLayout()
            lin_row = QtWidgets.QHBoxLayout()
            lin_row.addWidget(QtWidgets.QLabel("平移速度:"))
            self.lin_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            self.lin_slider.setFocusPolicy(QtCore.Qt.NoFocus)
            self.lin_slider.setRange(1, int(round(ChassisJogEngine.MAX_LINEAR_M_S * 100)))
            self.lin_slider.setValue(int(round(chassis_engine.linear_speed_m_s * 100)))
            self.lin_spin = QtWidgets.QDoubleSpinBox()
            self.lin_spin.setRange(0.01, ChassisJogEngine.MAX_LINEAR_M_S)
            self.lin_spin.setDecimals(2)
            self.lin_spin.setSingleStep(0.01)
            self.lin_spin.setSuffix(" m/s")
            self.lin_spin.setValue(chassis_engine.linear_speed_m_s)
            self.lin_slider.valueChanged.connect(lambda v: self.lin_spin.setValue(v / 100.0))
            self.lin_spin.valueChanged.connect(self._on_chassis_lin_changed)
            lin_row.addWidget(self.lin_slider, stretch=1)
            lin_row.addWidget(self.lin_spin)
            c_cfg_col.addLayout(lin_row)

            ang_row = QtWidgets.QHBoxLayout()
            ang_row.addWidget(QtWidgets.QLabel("旋转速度:"))
            self.ang_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            self.ang_slider.setFocusPolicy(QtCore.Qt.NoFocus)
            self.ang_slider.setRange(2, int(round(ChassisJogEngine.MAX_ANGULAR_RAD_S * 100)))
            self.ang_slider.setValue(int(round(chassis_engine.angular_speed_rad_s * 100)))
            self.ang_spin = QtWidgets.QDoubleSpinBox()
            self.ang_spin.setRange(0.02, ChassisJogEngine.MAX_ANGULAR_RAD_S)
            self.ang_spin.setDecimals(2)
            self.ang_spin.setSingleStep(0.02)
            self.ang_spin.setSuffix(" rad/s")
            self.ang_spin.setValue(chassis_engine.angular_speed_rad_s)
            self.ang_slider.valueChanged.connect(lambda v: self.ang_spin.setValue(v / 100.0))
            self.ang_spin.valueChanged.connect(self._on_chassis_ang_changed)
            ang_row.addWidget(self.ang_slider, stretch=1)
            ang_row.addWidget(self.ang_spin)
            c_cfg_col.addLayout(ang_row)

            self.lbl_chassis_cmd = QtWidgets.QLabel(
                "当前底盘速度指令: vx = +0.00 m/s  |  vy = +0.00 m/s  |  vw = +0.00 rad/s"
            )
            self.lbl_chassis_cmd.setStyleSheet(
                "font-family: monospace; font-size: 12px; color: #93C5FD; padding-top: 4px;"
            )
            c_cfg_col.addWidget(self.lbl_chassis_cmd)
            c_cfg_col.addStretch(1)
            chassis_outer.addLayout(c_cfg_col, stretch=3)

            grid = QtWidgets.QGridLayout()
            grid.setSpacing(8)
            pad_specs = (
                (0, 0, "turn_left", "↶ 左转 (U)", (QtCore.Qt.Key_U,)),
                (0, 1, "forward", "▲ 前进 (I / ↑)", (QtCore.Qt.Key_I, QtCore.Qt.Key_Up)),
                (0, 2, "turn_right", "右转 (O) ↷", (QtCore.Qt.Key_O,)),
                (1, 0, "left", "◀ 左移 (J / ←)", (QtCore.Qt.Key_J, QtCore.Qt.Key_Left)),
                (1, 1, "backward", "▼ 后退 (K / ↓)", (QtCore.Qt.Key_K, QtCore.Qt.Key_Down)),
                (1, 2, "right", "右移 (L / →) ▶", (QtCore.Qt.Key_L, QtCore.Qt.Key_Right)),
            )
            for r_idx, c_idx, act, text, keys in pad_specs:
                cbtn = QtWidgets.QPushButton(text)
                cbtn.setAutoRepeat(False)
                cbtn.setFocusPolicy(QtCore.Qt.NoFocus)
                cbtn.setMinimumHeight(48)
                cbtn.setMinimumWidth(136)
                cbtn.pressed.connect(lambda a=act: self._start_chassis_jog(a))
                cbtn.released.connect(lambda a=act: self._stop_chassis_jog(a))
                grid.addWidget(cbtn, r_idx, c_idx)
                self._chassis_buttons[act] = cbtn
                for qt_key in keys:
                    self._chassis_key_map[qt_key] = act
            chassis_outer.addLayout(grid, stretch=4)
            chassis_v.addWidget(chassis_box)
            chassis_v.addStretch(1)
            self._chassis_tab_index = self.tabs.addTab(chassis_tab, "底盘点动控制")

            root.addWidget(self.tabs, stretch=1)

            self.lbl_msg = QtWidgets.QLabel(
                "就绪：先点击「开启程序控制 (AUTO)」，然后按住任意手臂关节、手指关节、腰部或底盘按钮即可单独点动，松手立停。"
            )
            self.lbl_msg.setStyleSheet(
                "padding: 8px 10px; border-radius: 6px; background-color: #1F2937; color: #E5E7EB;"
            )
            self.lbl_msg.setWordWrap(True)
            root.addWidget(self.lbl_msg)

        def _set_message(self, text: str, error: bool = False) -> None:
            color = "#FCA5A5" if error else "#A7F3D0"
            self.lbl_msg.setStyleSheet(
                f"padding: 8px 10px; border-radius: 6px; background-color: #1F2937; color: {color};"
            )
            self.lbl_msg.setText(text)

        def _on_speed_changed(self, value: float) -> None:
            self.speed_slider.blockSignals(True)
            self.speed_slider.setValue(int(round(value * 10)))
            self.speed_slider.blockSignals(False)
            with ros_node.lock:
                engine.set_jog_speed_deg_s(value)

        def _on_hand_speed_changed(self, value: float) -> None:
            self.hand_speed_slider.blockSignals(True)
            self.hand_speed_slider.setValue(int(round(value * 10)))
            self.hand_speed_slider.blockSignals(False)
            with ros_node.lock:
                hand_engine.set_jog_speed_deg_s(value)

        def _on_chassis_lin_changed(self, value: float) -> None:
            self.lin_slider.blockSignals(True)
            self.lin_slider.setValue(int(round(value * 100)))
            self.lin_slider.blockSignals(False)
            with ros_node.lock:
                chassis_engine.set_linear_speed(value)

        def _on_chassis_ang_changed(self, value: float) -> None:
            self.ang_slider.blockSignals(True)
            self.ang_slider.setValue(int(round(value * 100)))
            self.ang_slider.blockSignals(False)
            with ros_node.lock:
                chassis_engine.set_angular_speed(value)

        def _on_robot_combo_changed(self, _index: int) -> None:
            data = self.robot_combo.currentData()
            is_manual = isinstance(data, dict) and data.get("kind") == "manual"
            self.manual_ip_edit.setVisible(is_manual)

        def _refresh_robot_discovery(self) -> None:
            if self._discovering:
                return
            self._discovering = True
            self.btn_rescan_robots.setEnabled(False)
            self.btn_rescan_robots.setText("扫描中...")

            def _worker() -> None:
                found = discover_robots(
                    http_port=args.http_port,
                    discovery_port=getattr(args, "discovery_port", DEFAULT_DISCOVERY_PORT),
                    extra_ips=[robot_ip],
                )
                self.discovery_finished.emit(found)

            threading.Thread(target=_worker, daemon=True).start()

        def _on_discovery_finished(self, found_obj: object) -> None:
            self._discovering = False
            self.btn_rescan_robots.setEnabled(True)
            self.btn_rescan_robots.setText("🔍 扫描发现")
            robots: list[DiscoveredRobot] = list(found_obj) if isinstance(found_obj, list) else []
            self._discovered_robots = robots

            self.robot_combo.blockSignals(True)
            self.robot_combo.clear()
            current_added = False
            selected_idx = 0
            for r in robots:
                is_cur = (r.robot_ip == robot_ip) or (robot_ip in r.alternate_ips)
                prefix = "● [当前连接] " if is_cur else ""
                if is_cur:
                    current_added = True
                    selected_idx = self.robot_combo.count()
                self.robot_combo.addItem(
                    f"{prefix}{r.summary_label()}",
                    {
                        "kind": "discovered",
                        "ip": r.robot_ip,
                        "profile_id": r.profile_id,
                        "domain_id": r.domain_id,
                        "display_name": r.display_name,
                        "is_current": is_cur,
                    },
                )
            if not current_added:
                selected_idx = 0
                self.robot_combo.insertItem(
                    0,
                    f"● [当前连接] {profile.display_name} [{robot_ip}] (Domain {domain_id})",
                    {
                        "kind": "current",
                        "ip": robot_ip,
                        "profile_id": profile.robot_id,
                        "domain_id": domain_id,
                        "is_current": True,
                    },
                )
            self.robot_combo.addItem("➕ 手动输入机器人 IP...", {"kind": "manual"})
            self.robot_combo.setCurrentIndex(selected_idx)
            self.robot_combo.blockSignals(False)
            self._on_robot_combo_changed(selected_idx)
            self._set_message(f"局域网广播发现完成：共检测到 {len(robots)} 台在线机器人。")

        def _switch_selected_robot(self) -> None:
            data = self.robot_combo.currentData()
            if not isinstance(data, dict):
                return
            kind = data.get("kind")
            if kind == "manual":
                target_ip = self.manual_ip_edit.text().strip()
                if not target_ip:
                    self._set_message("请先输入要切换的目标机器人 IP 地址！", error=True)
                    return
                probed = probe_robot_endpoint(target_ip, http_port=args.http_port, timeout=1.2)
                if probed is not None:
                    target_pid = probed.profile_id
                    target_dom: int | None = probed.domain_id
                else:
                    target_pid = ""
                    target_dom = None
            else:
                target_ip = str(data.get("ip") or "").strip()
                target_pid = str(data.get("profile_id") or "").strip()
                raw_dom = data.get("domain_id")
                target_dom = int(raw_dom) if isinstance(raw_dom, int) else None
                if data.get("is_current") and target_ip == robot_ip:
                    self._set_message(f"当前已连接在 {profile.display_name} ({robot_ip}, Domain {domain_id})。")
                    return

            if not target_ip:
                return
            self._stop_all_jogs("正在切换机器人，已先执行全轴立停保护...")
            with ros_node.lock:
                any_drag = drag_tracker.any_drag_enabled()
            if any_drag:
                ros_node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
                time.sleep(0.06)
            self.pending_switch_target = (target_pid, target_ip, target_dom, int(args.http_port))
            self.close()

        def _login_middleware(self) -> None:
            try:
                http_client.login(self.edit_user.text(), self.edit_pass.text())
                self._set_message("中间件登录成功，现在可直接使用上方按钮切换 AUTO / HOLD。")
            except Exception as exc:
                self._set_message(f"登录失败: {exc}", error=True)

        def _call_http_action(self, action: str, ok_text: str) -> None:
            now = time.monotonic()
            with ros_node.lock:
                engine.release_all()
                hand_engine.release_all(now)
                chassis_engine.release_all()
                any_drag = drag_tracker.any_drag_enabled()
            if action == "disable" and any_drag:
                ros_node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
                time.sleep(0.08)
            try:
                res = http_client.intervention_action(action)
                ros_node.apply_ownership_dict(res.get("ownership") or res)
                state = res.get("state") or (res.get("ownership") or {}).get("state", "")
                self._set_message(f"{ok_text} (当前状态: {state})")
            except Exception as exc:
                self._set_message(f"操作未完成: {exc}", error=True)

        def _toggle_side_drag(self, side: str) -> None:
            with ros_node.lock:
                cur = drag_tracker.is_drag_enabled(side)
            if side == "left":
                self._set_arm_drag(left=not cur)
            else:
                self._set_arm_drag(right=not cur)

        def _set_arm_drag(
            self,
            *,
            left: bool | None = None,
            right: bool | None = None,
            both: bool | None = None,
        ) -> None:
            self._stop_all_jogs()
            enabling = any(v is True for v in (left, right, both))
            with ros_node.lock:
                auth_state = engine.ownership_state
            # 开启拖拽前自动切入 AUTO 程序控制，冻结并清空 VR 侧历史姿态保持缓存，确保退出拖拽零回弹
            if enabling and auth_state != "AUTO":
                try:
                    res = http_client.intervention_action("start_model")
                    ros_node.apply_ownership_dict(res.get("ownership") or res)
                except Exception as exc:
                    self._set_message(f"开启拖拽前切换程序控制 (AUTO) 失败: {exc}", error=True)
                    return
            cmd_json = ArmDragStateTracker.build_command_json(left=left, right=right, both=both)
            ros_node.publish_drag_command(cmd_json)
            if both is True:
                self._set_message(
                    "已发送「双臂开启拖拽」：现在按住左/右臂末端物理按钮即可手拖摆姿态，松开末端按钮即锁住。"
                )
            elif both is False:
                self._set_message("已发送「双臂退出拖拽」，目标角已无缝对齐当前实测姿态。")
            elif left is not None:
                self._set_message(
                    "已开启左臂拖拽：按住左臂末端物理按钮即可手拖，松开即停。"
                    if left
                    else "已退出左臂拖拽，目标角已对齐当前实测姿态。"
                )
            elif right is not None:
                self._set_message(
                    "已开启右臂拖拽：按住右臂末端物理按钮即可手拖，松开即停。"
                    if right
                    else "已退出右臂拖拽，目标角已对齐当前实测姿态。"
                )

        def _copy_current_arm_angles(self) -> None:
            with ros_node.lock:
                measured = dict(engine.measured_rad)
            missing = [n for n in ARM_JOINT_ORDER if n not in measured]
            if missing:
                self._set_message(f"尚未收到完整双臂关节反馈，缺少: {', '.join(missing[:4])}", error=True)
                return
            lines = [
                f"{name}: {measured[name]:+.6f} rad ({math.degrees(measured[name]):+.2f}°)"
                for name in ARM_JOINT_ORDER
            ]
            QtWidgets.QApplication.clipboard().setText("\n".join(lines))
            r_preview = ", ".join(f"{math.degrees(measured[n]):+.1f}°" for n in RIGHT_ARM_JOINTS)
            l_preview = ", ".join(f"{math.degrees(measured[n]):+.1f}°" for n in LEFT_ARM_JOINTS)
            self._set_message(
                f"已复制当前双臂 14 轴关节角到剪贴板！右臂=[{r_preview}] | 左臂=[{l_preview}]"
            )

        def _trigger_estop(self) -> None:
            self._held_keys.clear()
            self._held_chassis_keys.clear()
            with ros_node.lock:
                engine.abort_immediately()
                hand_engine.abort_immediately()
                chassis_engine.abort_immediately(emit_zero_burst=True)
            ros_node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
            ros_node.publish_estop()
            try:
                http_client.emergency_stop()
            except Exception:
                pass
            self._set_message("已触发紧急停止 (E-STOP)！全部关节、拖拽、灵巧手与底盘点动已切断。", error=True)

        def _start_jog(self, joint_name: str, direction: int) -> None:
            now = time.monotonic()
            with ros_node.lock:
                if joint_name in LEFT_ARM_JOINTS and drag_tracker.is_drag_enabled("left"):
                    self._set_message(
                        "左臂当前处于末端按钮拖拽模式，请先点击「退出左臂拖拽」后再执行单关节点动。",
                        error=True,
                    )
                    return
                if joint_name in RIGHT_ARM_JOINTS and drag_tracker.is_drag_enabled("right"):
                    self._set_message(
                        "右臂当前处于末端按钮拖拽模式，请先点击「退出右臂拖拽」后再执行单关节点动。",
                        error=True,
                    )
                    return
                ok, reason = engine.press(joint_name, direction, now)
                label = engine.all_specs.get(joint_name).label if joint_name in engine.all_specs else joint_name
            if ok:
                arrow = "增大 (+)" if direction > 0 else "减小 (-)"
                self._set_message(f"正在点动 {joint_name} ({label}) {arrow}（松手即停）...")
            else:
                self._set_message(f"未启动点动: {reason}", error=True)

        def _stop_jog(self, joint_name: str) -> None:
            with ros_node.lock:
                engine.release(joint_name)
            self._set_message(f"{joint_name} 已松开立停。")

        def _start_hand_jog(self, joint_name: str, direction: int) -> None:
            now = time.monotonic()
            with ros_node.lock:
                ok, reason = hand_engine.press(joint_name, direction, now)
                spec = hand_engine.specs.get(joint_name)
            if ok:
                arrow = "增大 (+)" if direction > 0 else "减小 (-)"
                lbl = spec.label if spec else joint_name
                self._set_message(f"正在点动灵巧手 {lbl} ({joint_name}) {arrow}（松手即停）...")
            else:
                self._set_message(f"未启动手指点动: {reason}", error=True)

        def _stop_hand_jog(self, joint_name: str) -> None:
            now = time.monotonic()
            with ros_node.lock:
                hand_engine.release(joint_name, now)
                spec = hand_engine.specs.get(joint_name)
            lbl = spec.label if spec else joint_name
            self._set_message(f"灵巧手 {lbl} 已松开立停。")

        def _start_hand_preset(self, side: str, mode: str) -> None:
            now = time.monotonic()
            with ros_node.lock:
                ok, msg = hand_engine.start_hand_preset(side, mode, now)
            self._set_message(msg, error=not ok)

        def _start_both_hands_preset(self, mode: str) -> None:
            now = time.monotonic()
            with ros_node.lock:
                ok_l, msg_l = hand_engine.start_hand_preset("left", mode, now)
                ok_r, msg_r = hand_engine.start_hand_preset("right", mode, now)
            if ok_l and ok_r:
                cn_mode = "全张开" if mode == "open" else "全握拳"
                self._set_message(f"正在慢速执行双手{cn_mode}（按 Space 或「停止预设运动」随时立停）...")
            else:
                self._set_message(msg_l if not ok_l else msg_r, error=True)

        def _start_chassis_jog(self, action: str) -> None:
            with ros_node.lock:
                ok, reason = chassis_engine.press(action)
            if ok:
                self._set_message(f"正在点动底盘 [{action}]（松手即发零速立停）...")
            else:
                self._set_message(f"未启动底盘点动: {reason}", error=True)

        def _stop_chassis_jog(self, action: str) -> None:
            with ros_node.lock:
                chassis_engine.release(action)
            self._set_message(f"底盘 [{action}] 已松开立停。")

        def _start_arm_home(self, side: str = "both") -> None:
            now = time.monotonic()
            with ros_node.lock:
                if (side in ("both", "left") and drag_tracker.is_drag_enabled("left")) or (
                    side in ("both", "right") and drag_tracker.is_drag_enabled("right")
                ):
                    self._set_message("请先退出对应手臂的拖拽模式，再执行慢速回初始位置。", error=True)
                    return
                chassis_engine.release_all()
                ok, reason = engine.start_arm_homing(side=side, now_monotonic=now)
                err_deg = engine.homing_max_error_deg
                lbl = engine.homing_label
            if ok:
                self._set_message(
                    f"正在慢速运动到 [{lbl}]，当前最大偏差 {err_deg:.1f}°（按 Space / 停止预设运动 可随时立停）..."
                )
            else:
                self._set_message(f"无法启动手臂回初始位置: {reason}", error=True)

        def _start_home(self, *, include_arms: bool) -> None:
            now = time.monotonic()
            with ros_node.lock:
                chassis_engine.release_all()
                ok, reason = engine.start_homing(include_arms=include_arms, now_monotonic=now)
                err_deg = engine.homing_max_error_deg
                lbl = engine.homing_label
            if ok:
                self._set_message(
                    f"正在慢速运动到 [{lbl}]，当前最大偏差 {err_deg:.1f}°（按 Space / 停止预设运动 可随时立停）..."
                )
            else:
                self._set_message(f"无法启动回初始位置: {reason}", error=True)

        def _start_recorded_waist(self) -> None:
            now = time.monotonic()
            with ros_node.lock:
                chassis_engine.release_all()
                ok, reason = engine.start_recorded_waist(now_monotonic=now)
                err_deg = engine.homing_max_error_deg
                lbl = engine.homing_label
            if ok:
                self._set_message(
                    f"正在慢速运动到 [{lbl}]，当前最大偏差 {err_deg:.1f}°（按 Space / 停止预设运动 可随时立停）..."
                )
            else:
                self._set_message(f"无法启动运动到记录位: {reason}", error=True)

        def _stop_all_jogs(self, reason: str = "全部关节、灵巧手与底盘已松开立停。") -> None:
            now = time.monotonic()
            self._held_keys.clear()
            self._held_chassis_keys.clear()
            with ros_node.lock:
                had_active = bool(
                    engine.active_directions
                    or engine.homing_active
                    or hand_engine.active_directions
                    or any(hand_engine.preset_active_by_side.values())
                    or chassis_engine.active_actions
                )
                engine.release_all()
                hand_engine.release_all(now)
                chassis_engine.release_all()
            if had_active:
                self._set_message(reason)

        def keyPressEvent(self, event: QtGui.QKeyEvent) -> None:
            if event.isAutoRepeat():
                return
            if event.key() in (QtCore.Qt.Key_Space, QtCore.Qt.Key_Escape):
                self._stop_all_jogs("键盘触发全轴与灵巧手立停。")
                return
            cur_tab = self.tabs.currentIndex()
            if cur_tab == self._waist_tab_index:
                mapped = self._key_map.get(event.key())
                if mapped is not None:
                    self._held_keys.add(mapped)
                    self._start_jog(mapped[0], mapped[1])
                    return
            elif cur_tab == self._chassis_tab_index:
                c_act = self._chassis_key_map.get(event.key())
                if c_act is not None:
                    self._held_chassis_keys[event.key()] = c_act
                    self._start_chassis_jog(c_act)
                    return
            super().keyPressEvent(event)

        def keyReleaseEvent(self, event: QtGui.QKeyEvent) -> None:
            if event.isAutoRepeat():
                return
            mapped = self._key_map.get(event.key())
            if mapped is not None and mapped in self._held_keys:
                self._held_keys.discard(mapped)
                self._stop_jog(mapped[0])
                return
            c_act = self._held_chassis_keys.pop(event.key(), None)
            if c_act is not None:
                if c_act not in self._held_chassis_keys.values():
                    btn = self._chassis_buttons.get(c_act)
                    if btn is None or not btn.isDown():
                        self._stop_chassis_jog(c_act)
                return
            super().keyReleaseEvent(event)

        def changeEvent(self, event: QtCore.QEvent) -> None:
            if event.type() == QtCore.QEvent.ActivationChange and not self.isActiveWindow():
                self._stop_all_jogs("窗口失去焦点，已自动执行全轴松开立停保护。")
            super().changeEvent(event)

        def closeEvent(self, event: QtGui.QCloseEvent) -> None:
            self._stop_all_jogs()
            super().closeEvent(event)

        def _on_tick(self) -> None:
            now = time.monotonic()
            dt = now - self._last_tick_s
            self._last_tick_s = now

            with ros_node.lock:
                active_items = list(engine.active_directions.items())
                active_hands = list(hand_engine.active_directions.items())
                active_chassis = list(chassis_engine.active_actions)
            for jname, direction in active_items:
                btn = self._held_buttons.get((jname, direction))
                mouse_down = btn is not None and btn.isDown()
                key_down = (jname, direction) in self._held_keys
                if not mouse_down and not key_down:
                    self._stop_jog(jname)
            for hname, direction in active_hands:
                hbtn = self._held_hand_buttons.get((hname, direction))
                if hbtn is None or not hbtn.isDown():
                    self._stop_hand_jog(hname)
            for c_act in active_chassis:
                cbtn = self._chassis_buttons.get(c_act)
                c_mouse_down = cbtn is not None and cbtn.isDown()
                c_key_down = c_act in self._held_chassis_keys.values()
                if not c_mouse_down and not c_key_down:
                    self._stop_chassis_jog(c_act)

            cmd: tuple[list[str], list[float]] | None = None
            hand_cmds: dict[str, tuple[list[str], list[float]]] = {}
            base_cmd: tuple[float, float, float] | None = None
            with ros_node.lock:
                cmd = engine.step(dt, now)
                hand_cmds = hand_engine.step(dt, now)
                base_cmd = chassis_engine.step()
                fresh = engine.feedback_fresh(now)
                arm_fresh = engine.arm_feedback_fresh(now)
                l_hand_fresh = hand_engine.side_feedback_fresh("left", now)
                r_hand_fresh = hand_engine.side_feedback_fresh("right", now)
                hw_ready = engine.hardware_ready
                auth_state = engine.ownership_state
                measured_copy = dict(engine.measured_rad)
                targets_copy = dict(engine.latched_targets_rad)
                active_copy = dict(engine.active_directions)
                hand_measured_copy = dict(hand_engine.measured_rad)
                hand_targets_copy = dict(hand_engine.latched_targets_rad)
                hand_active_copy = dict(hand_engine.active_directions)
                transport = ros_node.feedback_transport
                c_online = chassis_engine.status_online(now)
                c_bat = chassis_engine.battery_pct
                c_fault = chassis_engine.chassis_fault
                c_last = chassis_engine.last_commanded
                homing_now = engine.homing_active
                homing_lbl = engine.homing_label
                homing_err = engine.homing_max_error_deg
                homing_done = engine.homing_just_completed
                if homing_done:
                    engine.homing_just_completed = False
                drag_online = drag_tracker.status_online(now)
                drag_sides_copy = {s: dict(drag_tracker.sides[s]) for s in ("left", "right")}
                drag_err = drag_tracker.last_error

            if cmd is not None:
                ros_node.publish_waist_targets(cmd[0], cmd[1])
            for side, (h_names, h_pos) in hand_cmds.items():
                ros_node.publish_hand_targets(side, h_names, h_pos)
            if base_cmd is not None:
                ros_node.publish_base_command(base_cmd[0], base_cmd[1], base_cmd[2])

            if homing_done:
                self._set_message(f"已平稳到达 [{homing_lbl}]！")
            elif homing_now:
                self._set_message(
                    f"正在慢速运动到 [{homing_lbl}]... 剩余最大偏差 {homing_err:.1f}°（按 Space 或「停止预设运动」随时立停）"
                )
            elif drag_err and getattr(self, "_last_shown_drag_err", "") != drag_err:
                self._last_shown_drag_err = drag_err
                self._set_message(f"拖拽模式提示: {drag_err}", error=True)
            elif not drag_err:
                self._last_shown_drag_err = ""

            for side_key in ("left", "right"):
                side_cn = "左臂" if side_key == "left" else "右臂"
                d_info = drag_sides_copy[side_key]
                d_on = bool(d_info.get("drag_enabled", False))
                tip_on = bool(d_info.get("tip_button_pressed", False))
                dbtn = self._drag_toggle_btns.get(side_key)
                if dbtn is not None:
                    if d_on:
                        dbtn.setText(f"● 退出{side_cn}拖拽 (已开启)")
                        dbtn.setStyleSheet(
                            "background-color: #D97706; border-color: #FBBF24; color: #FFFFFF;"
                        )
                    else:
                        dbtn.setText(f"开启{side_cn}拖拽")
                        dbtn.setStyleSheet("background-color: #0F766E; border-color: #14B8A6;")
                tbadge = self._tip_badges.get(side_key)
                if tbadge is not None:
                    if not drag_online:
                        tbadge.setText("末端按钮: 待连接")
                        tbadge.setStyleSheet(
                            "padding: 4px 8px; border-radius: 5px; background-color: #374151; color: #9CA3AF; font-size: 12px; font-weight: bold;"
                        )
                    elif tip_on and d_on:
                        tbadge.setText("● 末端按钮: 按下拖动中!")
                        tbadge.setStyleSheet(
                            "padding: 4px 8px; border-radius: 5px; background-color: #059669; color: #ECFDF5; font-size: 12px; font-weight: bold;"
                        )
                    elif tip_on:
                        tbadge.setText("● 末端按钮: 已按下(未开拖拽)")
                        tbadge.setStyleSheet(
                            "padding: 4px 8px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-size: 12px; font-weight: bold;"
                        )
                    elif d_on:
                        tbadge.setText("拖拽待命: 按末端键可拖")
                        tbadge.setStyleSheet(
                            "padding: 4px 8px; border-radius: 5px; background-color: #1E3A8A; color: #93C5FD; font-size: 12px; font-weight: bold;"
                        )
                    else:
                        tbadge.setText("末端按钮: 未按下")
                        tbadge.setStyleSheet(
                            "padding: 4px 8px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-size: 12px; font-weight: bold;"
                        )

            vw_cmd, vx_cmd, vy_cmd = c_last
            self.lbl_chassis_cmd.setText(
                f"当前底盘速度指令: vx = {vx_cmd:+.2f} m/s  |  vy = {vy_cmd:+.2f} m/s  |  vw = {vw_cmd:+.2f} rad/s"
            )

            if c_fault:
                self.lbl_chassis.setText("底盘: 故障 (FAULT)")
                self.lbl_chassis.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;"
                )
            elif c_online:
                bat_txt = f" (电量 {c_bat}%)" if c_bat is not None else ""
                self.lbl_chassis.setText(f"底盘: 在线{bat_txt}")
                self.lbl_chassis.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;"
                )
            else:
                self.lbl_chassis.setText("底盘: 无状态上报")
                self.lbl_chassis.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-weight: bold;"
                )

            if fresh and arm_fresh:
                self.lbl_feedback.setText(
                    f"双臂+腰反馈: 在线 [{transport}] ({ros_node.feedback_count} 帧)"
                )
                self.lbl_feedback.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;"
                )
            elif fresh or arm_fresh:
                part = "双臂" if arm_fresh else "腰部"
                self.lbl_feedback.setText(f"{part}反馈: 在线 [{transport}]")
                self.lbl_feedback.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;"
                )
            else:
                self.lbl_feedback.setText("关节反馈: 未连接 / 超时")
                self.lbl_feedback.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;"
                )

            if l_hand_fresh and r_hand_fresh:
                self.lbl_hands.setText(f"灵巧手: 双手在线 ({ros_node.hand_feedback_count} 帧)")
                self.lbl_hands.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;"
                )
            elif l_hand_fresh or r_hand_fresh:
                h_side = "左手在线" if l_hand_fresh else "右手在线"
                self.lbl_hands.setText(f"灵巧手: {h_side}")
                self.lbl_hands.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;"
                )
            else:
                self.lbl_hands.setText("灵巧手: 开环待命 (无反馈)")
                self.lbl_hands.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-weight: bold;"
                )

            if hw_ready:
                self.lbl_hw.setText("硬件状态: READY")
                self.lbl_hw.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;"
                )
            else:
                self.lbl_hw.setText("硬件状态: NOT READY")
                self.lbl_hw.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;"
                )

            if auth_state == "AUTO":
                self.lbl_auth.setText("控制权: AUTO (允许点动)")
                self.lbl_auth.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;"
                )
            else:
                self.lbl_auth.setText(f"控制权: {auth_state} (需切 AUTO)")
                self.lbl_auth.setStyleSheet(
                    "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;"
                )

            for jname, w in self._joint_widgets.items():
                spec: WaistJointSpec = w["spec"]
                bar: QtWidgets.QProgressBar = w["bar"]
                lbl_angles: QtWidgets.QLabel = w["angles"]
                if jname in measured_copy:
                    m_rad = measured_copy[jname]
                    m_deg = math.degrees(m_rad)
                    t_deg = math.degrees(targets_copy.get(jname, m_rad))
                    ratio = (m_deg - spec.lower_deg) / max(1e-6, spec.upper_deg - spec.lower_deg)
                    bar.setValue(int(round(clamp(ratio, 0.0, 1.0) * 1000)))
                    state_tag = ""
                    if active_copy.get(jname) == 1:
                        state_tag = " [▲+]"
                    elif active_copy.get(jname) == -1:
                        state_tag = " [▼-]"
                    bar.setFormat(f"{m_deg:+.2f}°{state_tag}")
                    lbl_angles.setText(
                        f"实测: {m_deg:+7.2f}° ({m_rad:+.3f} rad) | 目标: {t_deg:+7.2f}°"
                    )
                else:
                    bar.setFormat("等待数据")
                    lbl_angles.setText("实测: --.--° | 目标: --.--°")

            for hname, w in self._hand_widgets.items():
                fspec: FingerJointSpec = w["spec"]
                hbar: QtWidgets.QProgressBar = w["bar"]
                hlbl: QtWidgets.QLabel = w["angles"]
                has_m = hname in hand_measured_copy
                has_t = hname in hand_targets_copy
                if has_m or has_t:
                    disp_rad = hand_measured_copy[hname] if has_m else hand_targets_copy[hname]
                    disp_deg = math.degrees(disp_rad)
                    t_deg = math.degrees(hand_targets_copy.get(hname, disp_rad))
                    ratio = (disp_deg - fspec.lower_deg) / max(
                        1e-6, fspec.upper_deg - fspec.lower_deg
                    )
                    hbar.setValue(int(round(clamp(ratio, 0.0, 1.0) * 1000)))
                    state_tag = ""
                    if hand_active_copy.get(hname) == 1:
                        state_tag = " [▲+]"
                    elif hand_active_copy.get(hname) == -1:
                        state_tag = " [▼-]"
                    hbar.setFormat(f"{disp_deg:+.1f}°{state_tag}")
                    prefix = "实测" if has_m else "开环"
                    hlbl.setText(f"{prefix}: {disp_deg:+6.1f}° ({disp_rad:+.3f}) | 目标: {t_deg:+6.1f}°")
                else:
                    hbar.setFormat("待命")
                    hlbl.setText(f"张开默认: {fspec.open_deg:+6.1f}° | 目标: --.-°")

    switch_target: tuple[str, str, int | None, int] | None = None
    try:
        window = WaistJogWindow()
        window.show()
        exit_code = app.exec_()
        switch_target = window.pending_switch_target
    finally:
        bg_stop.set()
        spin_thread.join(timeout=0.5)
        ws_thread.join(timeout=0.5)
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if fastdds_xml and Path(fastdds_xml).name.startswith("hc_waist_jog_fastdds_"):
            Path(fastdds_xml).unlink(missing_ok=True)
            os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)

    if switch_target is not None:
        t_pid, t_ip, t_dom, t_port = switch_target
        new_argv = [sys.executable, str(Path(__file__).resolve()), "--robot-ip", t_ip, "--http-port", str(t_port)]
        if t_pid:
            new_argv.extend(["--robot", t_pid])
        if t_dom is not None:
            new_argv.extend(["--domain-id", str(t_dom)])
        if args.speed_deg_s and args.speed_deg_s > 0:
            new_argv.extend(["--speed-deg-s", str(args.speed_deg_s)])
        os.execv(sys.executable, new_argv)

    return int(exit_code)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="HC 全身单关节点动控制上位机（支持头显同款 UDP 5006 广播发现与多机器人切换）"
    )
    parser.add_argument(
        "--robot",
        default="",
        help="目标机型（留空或 auto 则按发现/连接的机器人自动识别 x1l / x1 等）",
    )
    parser.add_argument(
        "--robot-ip",
        default="",
        help="机器人 IP（留空则启动头显同款局域网广播发现窗口，自由选择在线机器人）",
    )
    parser.add_argument(
        "--domain-id",
        type=int,
        default=None,
        help="ROS_DOMAIN_ID（默认自动读取目标机器人中间件配置，x1l=0, x1=13）",
    )
    parser.add_argument(
        "--http-port",
        type=int,
        default=7876,
        help="机器人中间件 Web API 端口（默认 7876）",
    )
    parser.add_argument(
        "--discovery-port",
        type=int,
        default=DEFAULT_DISCOVERY_PORT,
        help="VR 头显同款 UDP 广播发现端口（默认 5006）",
    )
    parser.add_argument(
        "--no-discover",
        action="store_true",
        help="跳过启动发现选择弹窗，直接按 --robot 默认 IP 连接",
    )
    parser.add_argument(
        "--speed-deg-s",
        type=float,
        default=0.0,
        help="初始点动速度 (°/s，默认 8.0 °/s)",
    )
    return parser.parse_args(argv)


def _ensure_system_ros_python() -> None:
    """自动切换到带 PyQt5 + ROS 2 Humble 环境的系统 Python，避免 conda 环境缺包报错。"""
    if os.environ.get("_HC_WAIST_JOG_BOOTSTRAPPED") == "1":
        return
    sys_py = Path("/usr/bin/python3")
    ros_setup = Path("/opt/ros/humble/setup.bash")
    need_reexec = sys_py.is_file() and Path(sys.executable).resolve() != sys_py.resolve()
    need_ros = ros_setup.is_file() and "AMENT_PREFIX_PATH" not in os.environ
    if need_reexec or need_ros:
        import shlex

        py_bin = str(sys_py) if sys_py.is_file() else shlex.quote(sys.executable)
        script = shlex.quote(str(Path(__file__).resolve()))
        forwarded = " ".join(shlex.quote(a) for a in sys.argv[1:])
        bash_cmd = (
            "export _HC_WAIST_JOG_BOOTSTRAPPED=1; "
            "if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi; "
            f"exec {py_bin} {script} {forwarded}"
        )
        os.execv("/bin/bash", ["/bin/bash", "-c", bash_cmd])


def main() -> int:
    _ensure_system_ros_python()
    args = parse_args()
    return run_gui(args)


if __name__ == "__main__":
    raise SystemExit(main())
