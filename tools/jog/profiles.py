"""机型配置、URDF 限位与点动所需的关节顺序。"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any
import math
import sys
import xml.etree.ElementTree as ET
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[2]
RESOURCE_ROOT = Path(getattr(sys, "_MEIPASS", PROJECT_ROOT))


def resolve_resource_path(relpath: str) -> Path:
    """Resolve bundled PyInstaller assets first, falling back to repo root."""
    candidate = RESOURCE_ROOT / relpath
    if candidate.exists():
        return candidate
    return PROJECT_ROOT / relpath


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
class WaistPreset:
    """按机型隔离的腰部预设姿态（弧度）。builtin=True 为代码固化预设。"""

    preset_id: str
    label: str
    joints_rad: dict[str, float]
    builtin: bool = True


def format_waist_angles_deg(
    joints_rad: dict[str, float],
    specs: tuple[WaistJointSpec, ...],
) -> str:
    """按机型关节顺序将腰部弧度字典格式化为简要角度串。"""
    parts: list[str] = []
    for spec in specs:
        if spec.name in joints_rad:
            parts.append(f"{math.degrees(float(joints_rad[spec.name])):+.1f}°")
    return "/".join(parts)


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
    waist_presets: tuple[WaistPreset, ...] = ()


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
    path = resolve_resource_path(teleop_relpath)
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
    path = resolve_resource_path(teleop_relpath)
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
    urdf_path = resolve_resource_path(urdf_relpath)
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
        "Joint1_R": -0.922023,
        "Joint2_R": -0.599217,
        "Joint3_R": 1.522739,
        "Joint4_R": -1.473868,
        "Joint5_R": -0.494205,
        "Joint6_R": -0.108698,
        "Joint7_R": -0.092747,
        "Joint1_L": 0.922023,
        "Joint2_L": -0.599217,
        "Joint3_L": -1.522739,
        "Joint4_L": -1.473868,
        "Joint5_L": 0.494205,
        "Joint6_L": -0.108698,
        "Joint7_L": 0.092747,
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

# 2026-12-18 实机采样记录的 X1 3 轴腰部姿态（不改动原 Home，作为 X1 专属慢速预设位）
_X1_RECORDED_WAIST_JOINTS: dict[str, float] = {
    "leg_1": 0.012886,
    "leg_2": 0.159711,
    "zhi": 0.529443,
}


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
        waist_presets=(
            WaistPreset("x1l_recorded", "腰部慢速去记录位", _X1L_RECORDED_WAIST_JOINTS, builtin=True),
        ),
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
        recorded_waist_rad=_X1_RECORDED_WAIST_JOINTS,
        waist_presets=(
            WaistPreset("x1_recorded", "腰部慢速去记录位", _X1_RECORDED_WAIST_JOINTS, builtin=True),
        ),
    ),
}


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def ensure_robot_profile(profile_key: str, display_name: str = "") -> RobotWaistProfile:
    """按 profile_id 查找或动态构建机型配置（支持 x1l / x1 及 adapters/robots 下任意扩展机型）。"""
    raw = str(profile_key or "").strip()
    low = raw.lower()
    if low in ROBOT_WAIST_PROFILES:
        return ROBOT_WAIST_PROFILES[low]
    if low in {"hc_tj_x1l", "x1l_real", "hc_x1l"}:
        return ROBOT_WAIST_PROFILES["x1l"]
    if low in ("x1", "hc_tj", "hc_tj_x1", "x1_real", "hc_x1"):
        return ROBOT_WAIST_PROFILES["x1"]

    robots_root = resolve_resource_path("adapters/robots")
    if raw and robots_root.is_dir():
        matched_dir = next(
            (d for d in robots_root.iterdir() if d.is_dir() and d.name.lower() == low),
            None,
        )
        if matched_dir is not None and (matched_dir / "arm_teleop.yaml").is_file():
            teleop_rel = f"adapters/robots/{matched_dir.name}/arm_teleop.yaml"
            try:
                cfg = yaml.safe_load(resolve_resource_path(teleop_rel).read_text(encoding="utf-8")) or {}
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
    raise ValueError(f"未知机型 {profile_key!r}，请明确选择已配置的机型")


def resolve_profile_id_from_status(status: dict[str, Any], fallback: str = "") -> str:
    """从机器人中间件 /api/status 返回值自动识别机型 profile_id。"""
    rp = status.get("runtime_profile") if isinstance(status, dict) else None
    candidates: list[str] = []
    if isinstance(rp, dict):
        for key in ("profile_id", "robot_name", "profile_display_name"):
            val = str(rp.get(key) or "").strip()
            if val:
                candidates.append(val)
    for cand in candidates:
        try:
            return ensure_robot_profile(cand).robot_id
        except ValueError:
            continue
    return ensure_robot_profile(fallback).robot_id if fallback else ""


def resolve_target(profile_id: str, domain: int | None, discovered):
    """Validate CLI overrides against a single discovered endpoint, before DDS init."""
    explicit = profile_id.strip().lower()
    if explicit == "auto":
        explicit = ""
    if discovered is None and not explicit:
        raise ValueError("无法识别目标机型，请指定 --robot 或在手动连接时选择机型")
    profile = ensure_robot_profile(explicit or discovered.profile_id)
    if discovered is not None:
        if profile.robot_id != discovered.profile_id:
            raise ValueError(f"机型冲突，选择了 {profile.robot_id}，目标上报 {discovered.profile_id}")
        if domain is not None and domain != discovered.domain_id:
            raise ValueError(f"域号冲突，指定 {domain}，目标上报 {discovered.domain_id}")
        domain = discovered.domain_id
    return profile, profile.default_domain_id if domain is None else domain
