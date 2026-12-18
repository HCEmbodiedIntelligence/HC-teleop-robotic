"""底盘与双臂拖拽的状态和指令。"""
from __future__ import annotations

from typing import Any
import json
import math
from .safety import describe_ownership_block
from .profiles import clamp


class ArmDragStateTracker:
    """Marvin 双臂末端物理按钮 (m_TipDI)、报错诊断与零力拖拽模式 (/status/arms/drag) 状态跟踪器。"""

    STATUS_TIMEOUT_S = 1.5

    def __init__(self) -> None:
        self.last_status_monotonic: float = -math.inf
        self.supported: bool = True
        self.robot_connected: bool = True
        self.hw_control_mode: str = "impedance"
        self.any_fault: bool = False
        self.last_error: str = ""
        self.clear_seq: int = 0
        self.clear_ok: bool = True
        self.clear_message: str = ""
        self.sides: dict[str, dict[str, Any]] = {
            "left": {
                "control_enabled": True,
                "drag_enabled": False,
                "sdk_drag_type": 0,
                "tip_button_pressed": False,
                "stationary": True,
                "cur_state": -1,
                "state_label": "未连接",
                "err_code": 0,
                "err_label": "",
                "imp_type": 0,
                "has_error": False,
                "mode_ok": True,
                "servo_errs": [0] * 7,
            },
            "right": {
                "control_enabled": True,
                "drag_enabled": False,
                "sdk_drag_type": 0,
                "tip_button_pressed": False,
                "stationary": True,
                "cur_state": -1,
                "state_label": "未连接",
                "err_code": 0,
                "err_label": "",
                "imp_type": 0,
                "has_error": False,
                "mode_ok": True,
                "servo_errs": [0] * 7,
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
        self.robot_connected = bool(data.get("robot_connected", True))
        self.hw_control_mode = str(data.get("hw_control_mode") or "impedance")
        self.any_fault = bool(data.get("any_fault", False))
        self.last_error = str(data.get("last_error") or "")
        self.clear_seq = int(data.get("clear_seq", self.clear_seq) or 0)
        self.clear_ok = bool(data.get("clear_ok", True))
        self.clear_message = str(data.get("clear_message") or "")
        for side in ("left", "right"):
            sub = data.get(side)
            if isinstance(sub, dict):
                raw_servo = sub.get("servo_errs")
                servo_list = (
                    [int(x or 0) for x in raw_servo[:7]]
                    if isinstance(raw_servo, list)
                    else [0] * 7
                )
                self.sides[side] = {
                    "control_enabled": bool(sub.get("control_enabled", True)),
                    "drag_enabled": bool(sub.get("drag_enabled", False)),
                    "sdk_drag_type": int(sub.get("sdk_drag_type", 0) or 0),
                    "tip_button_pressed": bool(sub.get("tip_button_pressed", False)),
                    "stationary": bool(sub.get("stationary", True)),
                    "cur_state": int(sub.get("cur_state", -1) if sub.get("cur_state") is not None else -1),
                    "state_label": str(sub.get("state_label") or ""),
                    "err_code": int(sub.get("err_code", 0) or 0),
                    "err_label": str(sub.get("err_label") or ""),
                    "imp_type": int(sub.get("imp_type", 0) or 0),
                    "has_error": bool(sub.get("has_error", False)),
                    "mode_ok": bool(sub.get("mode_ok", True)),
                    "servo_errs": servo_list,
                }
        return True

    def status_online(self, now_monotonic: float) -> bool:
        return (now_monotonic - self.last_status_monotonic) <= self.STATUS_TIMEOUT_S

    def has_arm_fault(self, now_monotonic: float) -> bool:
        if not self.status_online(now_monotonic):
            return False
        return bool(
            self.any_fault
            or not self.robot_connected
            or any(
                bool(self.sides[s].get("has_error", False))
                or (
                    bool(self.sides[s].get("control_enabled", True))
                    and not bool(self.sides[s].get("mode_ok", True))
                )
                for s in ("left", "right")
            )
        )

    def fault_summary(self, now_monotonic: float) -> str:
        if not self.status_online(now_monotonic):
            return ""
        if not self.robot_connected:
            return "Marvin 控制器未连接"
        parts: list[str] = []
        for s, label in (("left", "左臂"), ("right", "右臂")):
            sub = self.sides[s]
            err_code = int(sub.get("err_code", 0) or 0)
            err_label = str(sub.get("err_label") or "").strip()
            has_err = bool(sub.get("has_error", False))
            ctrl_on = bool(sub.get("control_enabled", True))
            mode_ok = bool(sub.get("mode_ok", True))
            st_lbl = str(sub.get("state_label") or f"State={sub.get('cur_state', -1)}")
            if has_err:
                parts.append(f"{label}: {err_label or f'报错 ERR={err_code}'}")
            elif ctrl_on and not mode_ok:
                parts.append(f"{label}: 模式异常({st_lbl})")
        return " | ".join(parts)

    def side_diag_badge(self, side: str, now_monotonic: float) -> tuple[str, str]:
        if not self.status_online(now_monotonic):
            return "状态: 等待驱动", "idle"
        sub = self.sides.get(side, {})
        ctrl_on = bool(sub.get("control_enabled", True))
        has_err = bool(sub.get("has_error", False))
        mode_ok = bool(sub.get("mode_ok", True))
        st_lbl = str(sub.get("state_label") or "未知")
        err_lbl = str(sub.get("err_label") or "").strip()
        if not self.robot_connected or int(sub.get("cur_state", -1)) < 0:
            return "未连接", "fault"
        if has_err:
            return f"报错: {err_lbl or st_lbl}", "fault"
        if not ctrl_on:
            return f"只读: {st_lbl}", "readonly"
        if not mode_ok:
            return f"模式未就绪: {st_lbl}", "fault"
        return f"正常: {st_lbl}", "ok"

    def is_drag_enabled(self, side: str) -> bool:
        return bool(self.sides.get(side, {}).get("drag_enabled", False))

    def any_drag_enabled(self) -> bool:
        return self.is_drag_enabled("left") or self.is_drag_enabled("right")

    def is_tip_pressed(self, side: str) -> bool:
        return bool(self.sides.get(side, {}).get("tip_button_pressed", False))

    @staticmethod
    def build_clear_errors_json(side: str = "both") -> str:
        clean = side if side in ("both", "left", "right") else "both"
        return json.dumps({"side": clean}, ensure_ascii=False, separators=(",", ":"))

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
            return False, "当前处于安全锁定或硬件未就绪，请先点击上方「① 解除安全锁」"
        if self.ownership_state != "AUTO":
            return False, describe_ownership_block(self.ownership_state)
        if self.chassis_fault:
            return False, "底盘存在故障报警（请检查底盘急停或底盘状态，双臂/腰部不受影响）"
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

    def release(self, action: str) -> bool:
        was_present = action in self.active_actions
        self.active_actions.discard(action)
        if was_present and not self.active_actions:
            self.stop_burst_remaining = self.STOP_BURST_FRAMES
        return was_present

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
