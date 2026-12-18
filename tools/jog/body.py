"""腰部和手臂点动、回零与制动。"""
from __future__ import annotations

import math
from .profiles import (
    ARM_JOINT_LABELS,
    ARM_JOINT_ORDER,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    RobotWaistProfile,
    WaistJointSpec,
    _load_urdf_limits,
    clamp,
)
from .feedback import JointFeedback
from .safety import describe_ownership_block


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

        self.feedback = JointFeedback(self.all_specs, self.FEEDBACK_TIMEOUT_S)
        self.measured_rad = self.feedback.values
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

    def update_feedback(self, positions_by_name: dict[str, float], now_monotonic: float,
                        stamp_ns: int = 0) -> bool:
        return self.feedback.ingest(positions_by_name, now_monotonic, stamp_ns)

    def update_ownership(self, state: str, source: str = "") -> None:
        prev_allowed = self.can_output_commands()
        self.ownership_state = str(state or "UNKNOWN").upper()
        self.ownership_source = str(source or "")
        if prev_allowed and not self.can_output_commands():
            self.abort_immediately()

    def feedback_fresh(self, now_monotonic: float) -> bool:
        return self.feedback.fresh(self.joint_order, now_monotonic)

    def arm_feedback_fresh(self, now_monotonic: float) -> bool:
        return self.feedback.fresh(ARM_JOINT_ORDER, now_monotonic)

    def can_output_commands(self) -> bool:
        return self.ownership_state == "AUTO" and self.ownership_source == "motion"

    def ready_to_jog(self, now_monotonic: float) -> tuple[bool, str]:
        if not self.feedback_fresh(now_monotonic):
            return False, "尚未收到腰部关节实时反馈，请检查机器人驱动是否运行"
        if not self.can_output_commands():
            return False, describe_ownership_block(self.ownership_state)
        return True, "就绪"

    def ready_to_jog_arms(self, now_monotonic: float) -> tuple[bool, str]:
        if not self.arm_feedback_fresh(now_monotonic):
            return False, "尚未收到双臂关节实时反馈，请检查机器人驱动是否运行"
        if not self.feedback_fresh(now_monotonic):
            return False, "尚未收到全身关节实时反馈，请检查机器人驱动是否运行"
        if not self.can_output_commands():
            return False, describe_ownership_block(self.ownership_state)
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
        if not self.feedback.fresh(joint_order, now_monotonic):
            self.abort_immediately()
            return False, "目标关节实测反馈缺失或超时"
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

    def start_waist_preset(
        self,
        target_waist_rad: dict[str, float],
        *,
        label: str = "记录腰部位置 (4°/s)",
        now_monotonic: float,
    ) -> tuple[bool, str]:
        """慢速运动到指定腰部预设姿态 (4°/s)。"""
        if not target_waist_rad:
            return False, "当前机型未配置记录腰部姿态"
        return self.start_preset_motion(
            target_waist_rad,
            self.joint_order,
            label=label,
            now_monotonic=now_monotonic,
        )

    def start_recorded_waist(self, *, now_monotonic: float) -> tuple[bool, str]:
        """慢速运动到实机记录的腰部姿态。"""
        return self.start_waist_preset(
            self.profile.recorded_waist_rad,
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

    def release(self, joint_name: str) -> bool:
        """松开单个关节点动键：立即将该轴目标对齐当前实测角，消除超前跟随余量。"""
        was_active = self.active_directions.pop(joint_name, None) is not None
        if joint_name in self.measured_rad and joint_name in self.all_specs:
            lo, hi = self._joint_limits_rad(joint_name)
            self.latched_targets_rad[joint_name] = clamp(self.measured_rad[joint_name], lo, hi)
        if was_active and not self.active_directions:
            if joint_name in self.arm_specs:
                self._stop_joint_names = self.full_body_order
            self.stop_burst_remaining = self.STOP_BURST_FRAMES
        return was_active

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
        self.latched_targets_rad.clear()
        self.homing_just_completed = False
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
            if not self.feedback.fresh(order, now_monotonic):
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
            if not self.feedback.fresh(stop_order, now_monotonic):
                self.abort_immediately()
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
