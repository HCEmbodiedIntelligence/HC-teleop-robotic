"""左右手关节与预设动作。"""
from __future__ import annotations

import math
import time
from .profiles import FingerJointSpec, _load_hand_specs, clamp
from .feedback import JointFeedback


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

        self.feedback = JointFeedback(self.specs, self.FEEDBACK_TIMEOUT_S)
        self.measured_rad = self.feedback.values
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

    def update_feedback(self, positions_by_name: dict[str, float], now_monotonic: float,
                        stamp_ns: int = 0) -> bool:
        return self.feedback.ingest(positions_by_name, now_monotonic, stamp_ns)

    def side_feedback_fresh(self, side: str, now_monotonic: float) -> bool:
        return self.feedback.fresh(self.joint_order_by_side.get(side, ()), now_monotonic)

    def _abort_side(self, side: str) -> None:
        self.preset_active_by_side[side] = False
        self.stop_burst_by_side[side] = 0
        for name in self.joint_order_by_side.get(side, ()):
            self.active_directions.pop(name, None)
            self.latched_targets_rad.pop(name, None)
            self.preset_goals_rad.pop(name, None)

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
        if self.side_feedback_fresh(side, now_monotonic):
            self._seed_side(side, now_monotonic, force_from_measured=True)
        else:
            self._abort_side(side)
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

        if not self.side_feedback_fresh(side, now_monotonic):
            self._abort_side(side)
            return False, "灵巧手反馈缺失或超时"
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

    def release(self, joint_name: str, now_monotonic: float) -> bool:
        spec = self.specs.get(joint_name)
        was_active = self.active_directions.pop(joint_name, None) is not None
        if spec is None:
            return was_active
        side = spec.side
        if self.side_feedback_fresh(side, now_monotonic) and joint_name in self.measured_rad:
            self.latched_targets_rad[joint_name] = clamp(
                self.measured_rad[joint_name], spec.lower_rad, spec.upper_rad
            )
        side_still_active = any(self.specs[n].side == side for n in self.active_directions)
        if was_active and not side_still_active:
            self.stop_burst_by_side[side] = self.STOP_BURST_FRAMES
        return was_active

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
        self.latched_targets_rad.clear()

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
            if not fresh:
                self._abort_side(side)
                continue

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
