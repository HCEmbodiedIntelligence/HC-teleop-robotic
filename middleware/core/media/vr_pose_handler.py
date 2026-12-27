"""VR 位姿与手柄按键语义处理器。"""
from __future__ import annotations

import json
import time
from typing import Any

from ..control.safety_controller import SafetyController
from ..protocol import encode_vrhand_payload, envelope


class VrPoseHandler:
    """解码 VR 姿态与手柄按键边沿事件，协调安全恢复、录制触发、重放回传与 ROS 发布。"""

    def __init__(self, runtime: Any) -> None:
        self._runtime = runtime
        self.last_x_held = False
        self.last_y_held = False
        self.last_a_held = False
        self.last_both_sticks_held = False
        self.last_replay_status_sent_at = 0.0
        self.last_denied_notice_sent_at = 0.0
        self._suppress_intervention_a_until_release = False
        self._suppress_a_this_frame = False

    def _send_denied_notice(
        self,
        denied_reason: str,
        *,
        force: bool = False,
    ) -> None:
        vr = getattr(self._runtime, "vr", None)
        if vr is None:
            return
        now = time.monotonic()
        if not force and (now - self.last_denied_notice_sent_at) < 0.25:
            return
        vr.send_event(
            envelope(
                "safety_stop",
                "middleware",
                {
                    "reason": denied_reason,
                    "control_locked": True,
                },
            )
        )
        self.last_denied_notice_sent_at = now

    def handle(self, packet: Any, pose_dict: dict[str, Any] | None = None) -> None:
        left_input = getattr(packet, "left_input", None)
        right_input = getattr(packet, "right_input", None)
        left_held = int(getattr(left_input, "held_mask", 0))
        left_pressed = int(getattr(left_input, "pressed_mask", 0))
        right_held = int(getattr(right_input, "held_mask", 0))
        right_pressed = int(getattr(right_input, "pressed_mask", 0))
        input_mode = pose_dict.get("input_mode") if isinstance(pose_dict, dict) else None
        denied_reason = SafetyController.runtime_vr_denied_reason(self._runtime)

        self._handle_safety_button(
            right_held,
            right_pressed,
            input_mode=input_mode,
            denied_reason=denied_reason,
        )
        self._handle_mark_gesture(left_held, left_pressed, right_held, right_pressed)
        self._sync_replay_status()
        if left_input is not None:
            self._handle_recording_buttons(left_held, left_pressed)
        if denied_reason:
            self._send_denied_notice(denied_reason)
            return
        self._publish_pose(packet, pose_dict)

    def _handle_safety_button(
        self,
        right_held: int,
        right_pressed: int,
        *,
        input_mode: str | None = None,
        denied_reason: str | None = None,
    ) -> None:
        # 右手柄 A 键 (bit 0) 上升沿，或裸手 UDP 会话首帧虚拟 A：非人工介入模式下解除软急停 / 恢复遥操作。
        self._suppress_a_this_frame = False
        a_held = bool(right_held & 1)
        if not a_held:
            self._suppress_intervention_a_until_release = False
        a_down = bool(right_pressed & 1) or (a_held and not self.last_a_held)
        self.last_a_held = a_held

        if a_down and denied_reason:
            self._send_denied_notice(denied_reason, force=True)
            return

        ros = self._runtime.ros
        intervention_active = bool(
            ros is not None and getattr(ros, "ownership", None) and ros.ownership.active
        )
        safety_latched = bool(getattr(self._runtime, "_safety_reason", ""))
        is_hand_mode = str(input_mode or "").strip().lower() == "hand"
        if is_hand_mode and intervention_active and (a_down or a_held):
            # 裸手模式首帧会合成虚拟 A (pressed_mask=1, held_mask=0)；在 DAgger/模型介入期间必须剥离，
            # 绝不能泄漏到 /vrdata 被下游解析成 resume_requested=True 而跳过人工确认从 HOLD 切进 AUTO。
            self._suppress_a_this_frame = True
            if a_held:
                self._suppress_intervention_a_until_release = True
            return
        if a_down and (
            not intervention_active
            or (safety_latched and not is_hand_mode)
        ):
            if intervention_active and safety_latched:
                # 防止同一帧 /vrdata 的 A 键同时被下游解析为 resume_requested=True 而一步跨越 HOLD 直接进入 AUTO。
                self._suppress_a_this_frame = True
                if a_held:
                    self._suppress_intervention_a_until_release = True
            reason = (
                "VR hand tracking session started"
                if is_hand_mode
                else "VR controller A button pressed"
            )
            self._runtime._dispatch_safety_resume(reason, origin="vr")

    def _handle_mark_gesture(
        self,
        left_held: int,
        left_pressed: int,
        right_held: int,
        right_pressed: int,
    ) -> None:
        # 双摇杆下压 (bit 5 = 32) 上升沿：给当前或最近一条录制打标。
        stick_bit = 1 << 5
        both_sticks_held = bool(left_held & stick_bit) and bool(right_held & stick_bit)
        both_sticks_pressed = bool(left_pressed & stick_bit) and bool(right_pressed & stick_bit)
        mark_down = both_sticks_pressed or (
            both_sticks_held and not self.last_both_sticks_held
        )
        self.last_both_sticks_held = both_sticks_held
        if mark_down:
            self._runtime._dispatch_recording(self._runtime._handle_vr_record_mark)

    def _sync_replay_status(self) -> None:
        # UDP 可能丢包；重放期间或等待 A 键确认时每秒向 VR 回传一次状态快照。
        player = self._runtime.player
        vr = self._runtime.vr
        if player is None or vr is None:
            return
        replay = player.status()
        now = time.monotonic()
        if (replay.get("is_active") or replay.get("requires_reset")) and (
            now - self.last_replay_status_sent_at >= 1.0
        ):
            replay_message = (
                "重放结束；请按 A 恢复遥操作"
                if replay.get("requires_reset")
                else "正在重放"
            )
            vr.send_event(
                envelope(
                    "replay_status",
                    "middleware",
                    {**replay, "message": replay_message},
                )
            )
            self.last_replay_status_sent_at = now

    def _handle_recording_buttons(self, left_held: int, left_pressed: int) -> None:
        # 左手柄 X 键 (bit 0) 开始录制，Y 键 (bit 1) 停止录制。
        x_down = bool(left_pressed & 1) or (bool(left_held & 1) and not self.last_x_held)
        self.last_x_held = bool(left_held & 1)
        y_down = bool(left_pressed & 2) or (bool(left_held & 2) and not self.last_y_held)
        self.last_y_held = bool(left_held & 2)

        if x_down:
            self._runtime._dispatch_recording(self._runtime._handle_vr_record_start)
        elif y_down:
            self._runtime._dispatch_recording(self._runtime._handle_vr_record_stop)

    def _publish_pose(self, packet: Any, pose_dict: dict[str, Any] | None) -> None:
        ros = self._runtime.ros
        if ros is None or not self._runtime.config["vr"].get("publish_to_ros", True):
            return
        frame = pose_dict if pose_dict is not None else packet.as_dict()
        suppress_a = self._suppress_a_this_frame or self._suppress_intervention_a_until_release
        self._suppress_a_this_frame = False
        if suppress_a and isinstance(frame, dict):
            inputs = frame.get("inputs")
            right_in = inputs.get("right") if isinstance(inputs, dict) else None
            if isinstance(right_in, dict):
                stripped_right = dict(right_in)
                stripped_right["held_mask"] = int(stripped_right.get("held_mask", 0)) & ~1
                stripped_right["pressed_mask"] = int(stripped_right.get("pressed_mask", 0)) & ~1
                if isinstance(stripped_right.get("held"), list):
                    stripped_right["held"] = [
                        b for b in stripped_right["held"] if str(b).lower() != "a"
                    ]
                if isinstance(stripped_right.get("pressed"), list):
                    stripped_right["pressed"] = [
                        b for b in stripped_right["pressed"] if str(b).lower() != "a"
                    ]
                frame = {**frame, "inputs": {**inputs, "right": stripped_right}}
        ros.publish(
            self._runtime.config["vr"]["data_topic"],
            "std_msgs/msg/String",
            {
                "data": json.dumps(
                    {**frame, "hc_received_ns": frame.get("hc_received_ns", time.time_ns())},
                    ensure_ascii=False,
                    separators=(",", ":"),
                )
            },
        )

    def handle_hand(self, hand_snapshot: dict[str, Any]) -> None:
        denied_reason = SafetyController.runtime_vr_denied_reason(self._runtime)
        if denied_reason:
            self._send_denied_notice(denied_reason)
            return
        ros = self._runtime.ros
        if ros is None or not self._runtime.config["vr"].get("publish_to_ros", True):
            return
        topic = self._runtime.config["vr"].get("hand_data_topic", "/vrhand")
        ros.publish(
            topic,
            "std_msgs/msg/String",
            {"data": encode_vrhand_payload(hand_snapshot)},
        )

