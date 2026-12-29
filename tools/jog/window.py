"""Qt event handlers and status rendering. HTTP actions run off the timer thread."""
from __future__ import annotations

from typing import Any
import math
import threading
import time
from PyQt5 import QtCore, QtGui, QtWidgets
from .profiles import (
    ARM_JOINT_ORDER,
    FingerJointSpec,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    WaistJointSpec,
    WaistPreset,
    clamp,
    format_waist_angles_deg,
)
from .chassis import ArmDragStateTracker
from .discovery import DEFAULT_DISCOVERY_PORT, DiscoveredRobot, discover_robots
from .presets import (
    delete_custom_waist_preset,
    load_waist_presets_for_profile,
    save_custom_waist_preset,
)
from .session import JogSession
from .layout import JogPanelLayout


def format_ownership_badge(auth_state: str, hw_ready: bool) -> tuple[str, str]:
    """Map raw ownership state codes into beginner-friendly Chinese badge text and stylesheet."""
    state = str(auth_state or "UNKNOWN").upper()
    if state == "AUTO":
        return (
            "控制模式: 面板控制中 (AUTO)",
            "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;",
        )
    if state == "OFF":
        return (
            "控制模式: 待机中 (未接管)",
            "padding: 5px 10px; border-radius: 5px; background-color: #374151; color: #E5E7EB; font-weight: bold;",
        )
    if state == "HOLD":
        return (
            "控制模式: 已暂停 (HOLD)",
            "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
        )
    if state == "RETURNING":
        return (
            "控制模式: 正在切换...",
            "padding: 5px 10px; border-radius: 5px; background-color: #1E3A8A; color: #BFDBFE; font-weight: bold;",
        )
    if state in ("TAKEOVER", "MANUAL"):
        return (
            "控制模式: VR 手动接管中",
            "padding: 5px 10px; border-radius: 5px; background-color: #1E3A8A; color: #BFDBFE; font-weight: bold;",
        )
    if state == "ESTOP":
        return (
            "控制模式: 急停锁定",
            "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
        )
    if state == "FAULT":
        return (
            "控制模式: 故障保护",
            "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
        )
    if state == "NOT_READY":
        return (
            "控制模式: 等待安全解锁",
            "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
        )
    if state in ("UNKNOWN", "STALE"):
        return (
            "控制模式: 等待连接...",
            "padding: 5px 10px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-weight: bold;",
        )
    if state == "BLOCKED":
        return (
            "控制模式: 未授权已拦截",
            "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
        )
    return (
        f"控制模式: {state}",
        "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
    )


class WaistJogWindow(JogPanelLayout):
    discovery_finished = QtCore.pyqtSignal(object)
    action_finished = QtCore.pyqtSignal(object)

    def __init__(self, session: JogSession, ros_node) -> None:
        super().__init__()
        self.session = session
        self.ros_node = ros_node
        self.setWindowTitle(
            f"HC 全身单关节点动上位机 (双臂/灵巧手/腰部/底盘) — {self.session.profile.display_name} ({self.session.robot_ip}, Domain {self.session.domain_id})"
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
        self._widget_style_cache: dict[Any, tuple[str, str]] = {}
        self._last_active_motion: tuple[bool, bool, bool, bool, bool, bool] = (
            False,
            False,
            False,
            False,
            False,
            False,
        )

        self._pending_action: threading.Event | None = None
        self.action_finished.connect(self._finish_action)
        self._apply_dark_theme()
        self._build_ui()
        self.discovery_finished.connect(self._on_discovery_finished)
        QtCore.QTimer.singleShot(120, self._refresh_robot_discovery)

        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(20)  # 50 Hz 控制与界面刷新
        self._timer.timeout.connect(self._on_tick)
        self._timer.start()

    def _update_styled_widget(self, widget: Any, text: str, style: str) -> None:
        prev = self._widget_style_cache.get(widget)
        if prev is None or prev[1] != style:
            widget.setStyleSheet(style)
        if prev is None or prev[0] != text:
            widget.setText(text)
        if prev != (text, style):
            self._widget_style_cache[widget] = (text, style)

    def _set_message(self, text: str, error: bool = False) -> None:
        color = "#FCA5A5" if error else "#A7F3D0"
        style = (
            f"padding: 8px 10px; border-radius: 6px; background-color: #1F2937; color: {color};"
        )
        self._update_styled_widget(self.lbl_msg, text, style)

    def _snapshot_motion_locked(self) -> tuple[bool, bool, bool, bool, bool, bool]:
        eng = self.session.engine
        hend = self.session.hand_engine
        cend = self.session.chassis_engine
        body_active = bool(eng.homing_active or eng.active_directions)
        arm_active = bool(
            (eng.homing_active and any(n in eng.arm_specs for n in eng.homing_joint_order))
            or any(n in eng.arm_specs for n in eng.active_directions)
        )
        l_hand = bool(
            hend.preset_active_by_side.get("left", False)
            or any(
                hend.specs[n].side == "left"
                for n in hend.active_directions
                if n in hend.specs
            )
        )
        r_hand = bool(
            hend.preset_active_by_side.get("right", False)
            or any(
                hend.specs[n].side == "right"
                for n in hend.active_directions
                if n in hend.specs
            )
        )
        hand_preset = any(hend.preset_active_by_side.values())
        any_active = body_active or l_hand or r_hand or bool(cend.active_actions)
        return (any_active, body_active, arm_active, l_hand, r_hand, hand_preset)

    def _on_speed_changed(self, value: float) -> None:
        self.speed_slider.blockSignals(True)
        self.speed_slider.setValue(int(round(value * 10)))
        self.speed_slider.blockSignals(False)
        with self.ros_node.lock:
            self.session.engine.set_jog_speed_deg_s(value)

    def _on_hand_speed_changed(self, value: float) -> None:
        self.hand_speed_slider.blockSignals(True)
        self.hand_speed_slider.setValue(int(round(value * 10)))
        self.hand_speed_slider.blockSignals(False)
        with self.ros_node.lock:
            self.session.hand_engine.set_jog_speed_deg_s(value)

    def _on_chassis_lin_changed(self, value: float) -> None:
        self.lin_slider.blockSignals(True)
        self.lin_slider.setValue(int(round(value * 100)))
        self.lin_slider.blockSignals(False)
        with self.ros_node.lock:
            self.session.chassis_engine.set_linear_speed(value)

    def _on_chassis_ang_changed(self, value: float) -> None:
        self.ang_slider.blockSignals(True)
        self.ang_slider.setValue(int(round(value * 100)))
        self.ang_slider.blockSignals(False)
        with self.ros_node.lock:
            self.session.chassis_engine.set_angular_speed(value)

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
                http_port=self.session.args.http_port,
                discovery_port=getattr(self.session.args, "discovery_port", DEFAULT_DISCOVERY_PORT),
                extra_ips=[self.session.robot_ip],
            )
            self.discovery_finished.emit(found)

        threading.Thread(target=_worker, daemon=True).start()

    def _dds_control_connected(self) -> bool:
        fn = getattr(self.ros_node, "dds_control_connected", None)
        return bool(fn()) if callable(fn) else True

    def _dds_missing_message(self, prefix: str = "未启动点动") -> str:
        if getattr(self.ros_node, "is_ws_transport", False):
            if not getattr(self.ros_node, "ws_connected", False):
                return (
                    f"{prefix}：WebSocket 控制通道尚未连上机器人 ({self.session.robot_ip}:{self.session.args.http_port})，"
                    "请稍候重连或检查网络。"
                )
            if not getattr(self.ros_node, "remote_supports_ws_control", True):
                return (
                    f"{prefix}：目标机器人 ({self.session.robot_ip}) 运行中的中间件版本较旧，尚未开启免 ROS WebSocket 控制，"
                    "请在机器人端重启一次 ./run.sh teleop。"
                )
        return (
            f"{prefix}：DDS 控制链路未连上机器人（当前 IP: {self.session.robot_ip} "
            "仅收到网页预览反馈，无法下发控制）。请在顶部「在线机器人」切换为有线网卡 IP（如 192.168.8.10）重新连接。"
        )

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
            exact_cur = r.robot_ip == self.session.robot_ip
            alt_cur = self.session.robot_ip in r.alternate_ips
            is_cur = exact_cur or alt_cur
            prefix = "● [当前连接] " if exact_cur else ("⚡ [推荐切换有线] " if alt_cur else "")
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
                    "is_current": exact_cur,
                },
            )
        if not current_added:
            selected_idx = 0
            self.robot_combo.insertItem(
                0,
                f"● [当前连接] {self.session.profile.display_name} [{self.session.robot_ip}] (Domain {self.session.domain_id})",
                {
                    "kind": "current",
                    "ip": self.session.robot_ip,
                    "profile_id": self.session.profile.robot_id,
                    "domain_id": self.session.domain_id,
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
            target_pid = ""
            target_dom = None
        else:
            target_ip = str(data.get("ip") or "").strip()
            target_pid = str(data.get("profile_id") or "").strip()
            raw_dom = data.get("domain_id")
            target_dom = int(raw_dom) if isinstance(raw_dom, int) else None
            if data.get("is_current") and target_ip == self.session.robot_ip:
                self._set_message(f"当前已连接在 {self.session.profile.display_name} ({self.session.robot_ip}, Domain {self.session.domain_id})。")
                return

        if not target_ip:
            return
        if self._pending_action is not None or self.ros_node.guard.latched:
            self._set_message("请求未完成或急停已锁定，暂不能切换目标", error=True)
            return
        self._stop_all_jogs("正在停止点动并切换机器人")
        with self.ros_node.lock:
            any_drag = self.session.drag_tracker.any_drag_enabled()
        if any_drag:
            self.ros_node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
        self.pending_switch_target = (target_pid, target_ip, target_dom, int(self.session.args.http_port))
        self.close()

    def _login_middleware(self) -> None:
        self._call_http_action("login", "中间件登录成功")

    @staticmethod
    def _normalize_safety_generation(value: Any) -> int | None:
        if isinstance(value, int) and not isinstance(value, bool):
            return value
        return None

    def _read_observed_safety_generation(self) -> int | None:
        return self._normalize_safety_generation(
            getattr(self.session.http_client, "observed_safety_generation", None)
        )

    def _sync_observed_safety_generation(self) -> int | None:
        observed_gen = self._read_observed_safety_generation()
        if observed_gen is not None:
            return observed_gen
        snap_fn = getattr(self.session.http_client, "get_safety_snapshot", None)
        if callable(snap_fn):
            try:
                snap = snap_fn()
            except Exception:
                snap = None
            observed_gen = self._read_observed_safety_generation()
            if observed_gen is None and isinstance(snap, dict):
                observed_gen = self._normalize_safety_generation(snap.get("safety_generation"))
                if observed_gen is not None:
                    obs_fn = getattr(self.session.http_client, "observe_safety_generation", None)
                    if callable(obs_fn):
                        try:
                            obs_fn(observed_gen)
                        except Exception:
                            pass
        return observed_gen

    def _request_resume(self) -> None:
        observed_gen = self._sync_observed_safety_generation()
        if observed_gen is None:
            self._set_message("尚未同步中间件安全状态代次，请等待连接就绪后再解除安全锁", error=True)
            return
        attr_before = self._read_observed_safety_generation()
        answer = QtWidgets.QMessageBox.question(
            self,
            "确认解除安全锁",
            f"请确认 {self.session.profile.display_name} ({self.session.robot_ip}) 周围无障碍且急停原因已排除，\n"
            "解除安全锁后还需点击「② 开启面板控制 (AUTO)」才会开始响应点动。是否继续？",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No,
        )
        if answer == QtWidgets.QMessageBox.Yes:
            current_gen = self._read_observed_safety_generation()
            if current_gen != attr_before or (
                current_gen is not None and current_gen != observed_gen
            ):
                self._set_message("弹窗确认期间发生了新的急停事件，已取消解除，请重新确认现场安全", error=True)
                return
            self._call_http_action(
                "resume",
                "安全锁已解除！请等待上方变为「硬件输出: 已允许 ✓」后，点击「② 开启面板控制 (AUTO)」。",
                observed_safety_generation=observed_gen,
                use_explicit_safety_generation=True,
            )

    def _call_http_action(
        self,
        action: str,
        ok_text: str,
        *,
        observed_safety_generation: int | None = None,
        use_explicit_safety_generation: bool = False,
    ) -> None:
        if self._pending_action is not None:
            self._set_message("上一请求尚未结束，仍可随时急停", error=True)
            return
        if action == "start_model" and self.ros_node.guard.latched:
            self._set_message(
                "当前处于急停锁定状态，请先确认现场安全，点击「① 解除急停锁定」，再点「② 开启面板控制 (AUTO)」。",
                error=True,
            )
            return
        if action not in ("estop", "login"):
            self._stop_all_jogs()
        if action == "disable":
            with self.ros_node.lock:
                any_drag = self.session.drag_tracker.any_drag_enabled()
            if any_drag:
                self.ros_node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
        token = self.edit_pass.text() if action == "login" else ""
        if use_explicit_safety_generation:
            observed_gen = self._normalize_safety_generation(observed_safety_generation)
        else:
            observed_gen = self._normalize_safety_generation(
                observed_safety_generation
                if observed_safety_generation is not None
                else getattr(self.session.http_client, "observed_safety_generation", None)
            )
        if action == "resume" and observed_gen is None:
            self._set_message("尚未同步中间件安全状态代次，请等待连接就绪后再解除安全锁", error=True)
            return
        self._pending_action = cancelled = threading.Event()

        def work():
            result = {}
            error = ""
            try:
                if cancelled.is_set():
                    return
                if action == "login":
                    self.session.http_client.login("", token)
                elif action == "estop":
                    result = self.session.http_client.emergency_stop()
                elif action == "resume":
                    result = self.session.http_client.safety_resume(safety_generation=observed_gen)
                else:
                    result = self.session.http_client.intervention_action(action, cancelled)
                if action != "login" and result.get("accepted") is not True:
                    error = str(result.get("error") or "请求未被接受")
            except Exception as exc:
                error = str(exc)
            if not cancelled.is_set():
                self.action_finished.emit((cancelled, action, ok_text, result, error))

        threading.Thread(target=work, daemon=True).start()

    def _finish_action(self, response) -> None:
        cancelled, action, ok_text, result, error = response
        if cancelled is not self._pending_action or cancelled.is_set():
            return
        self._pending_action = None
        if error:
            if action == "estop":
                self._set_message(f"急停未确认，面板已锁定，请检查现场：{error}", error=True)
            elif error.startswith(("无法", "请", "当前", "机器人", "中间件", "检测到")):
                self._set_message(error, error=True)
            else:
                self._set_message(f"操作未完成：{error}", error=True)
            return
        if action == "resume" or (action == "clear_arms" and isinstance(result, dict) and result.get("resume_accepted") is True):
            with self.ros_node.lock:
                self.ros_node.guard.resume_accepted()
            ingest_safety = getattr(self.ros_node, "ingest_safety_state", None)
            if callable(ingest_safety):
                ingest_safety(False, "")
        elif action == "login":
            self.edit_pass.clear()
        elif action not in ("estop", "clear_arms"):
            self.ros_node.apply_ownership_dict(result.get("ownership") or result)
        self._set_message(ok_text, error=action == "estop")

    def _request_clear_arm_errors(self, side: str = "both") -> None:
        if self._pending_action is not None:
            self._set_message("上一请求尚未结束，请稍候再执行清错", error=True)
            return
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法执行机械臂清错"), error=True)
            return
        pub_fn = getattr(self.ros_node, "publish_clear_arm_errors", None)
        if not callable(pub_fn):
            self._set_message("当前连接未启用机械臂清错发布接口", error=True)
            return
        label = {"left": "左臂", "right": "右臂", "both": "双臂"}.get(side, "双臂")
        observed_gen = self._sync_observed_safety_generation()
        attr_before = self._read_observed_safety_generation()
        answer = QtWidgets.QMessageBox.question(
            self,
            f"确认执行{label}清错",
            f"请确认 {self.session.profile.display_name} ({self.session.robot_ip}) 周围安全且实体急停按钮已旋出松开。\n"
            f"确定向{label}发送清错并恢复就绪模式吗？",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No,
        )
        if answer != QtWidgets.QMessageBox.Yes:
            return
        if self._pending_action is not None:
            self._set_message("上一请求尚未结束，请稍候再执行清错", error=True)
            return
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法执行机械臂清错"), error=True)
            return
        current_gen = self._read_observed_safety_generation()
        if current_gen != attr_before or (
            current_gen is not None and current_gen != observed_gen
        ):
            self._set_message("弹窗确认期间发生了新的急停事件，已取消清错与自动解除，请重新确认现场安全", error=True)
            return

        self._stop_all_jogs()
        with self.ros_node.lock:
            prev_seq = int(self.session.drag_tracker.clear_seq)
        payload_json = ArmDragStateTracker.build_clear_errors_json(side)
        self._pending_action = cancelled = threading.Event()
        self._set_message(f"正在向{label}发送清错并恢复指令，请稍候...")

        def work() -> None:
            error = ""
            resume_accepted = False
            clear_msg = ""
            ok_msg = f"{label}清错完成！请在上方确认「硬件输出: 已允许 ✓」后操作。"
            try:
                pub_fn(payload_json)
                deadline = time.monotonic() + 3.0
                got_reply = False
                while not cancelled.is_set() and time.monotonic() < deadline:
                    with self.ros_node.lock:
                        cur_seq = int(self.session.drag_tracker.clear_seq)
                        clear_ok = bool(self.session.drag_tracker.clear_ok)
                        clear_msg = str(self.session.drag_tracker.clear_message or "")
                    if cur_seq > prev_seq:
                        got_reply = True
                        if not clear_ok:
                            error = clear_msg or f"{label}清错失败，请检查实体急停"
                        elif clear_msg:
                            ok_msg = f"{clear_msg}，已自动同步尝试解除安全锁。"
                        break
                    time.sleep(0.05)
                if not got_reply and not cancelled.is_set():
                    error = "未收到机械臂驱动清错回执，请确认机器人端 HC_X1 已更新并运行"
                elif not error and not cancelled.is_set():
                    with self.ros_node.lock:
                        need_resume = bool(
                            self.ros_node.guard.latched
                            or getattr(self.ros_node, "safety_stop_active", None) is not False
                            or not self.session.engine.hardware_ready
                        )
                    if need_resume:
                        latest_gen = self._read_observed_safety_generation()
                        base_msg = clear_msg or f"{label}清错完成！"
                        if latest_gen != attr_before or (
                            latest_gen is not None and latest_gen != observed_gen
                        ):
                            ok_msg = f"{base_msg}（检测到新的急停事件，未自动解除安全锁，请人工确认后点击「① 解除安全锁」）"
                        elif observed_gen is None:
                            ok_msg = f"{base_msg}（未同步安全代次，请点击「① 解除安全锁」）"
                        else:
                            res = self.session.http_client.safety_resume(safety_generation=observed_gen)
                            if isinstance(res, dict) and res.get("accepted") is True:
                                resume_accepted = True
                            else:
                                ok_msg = f"{ok_msg}（请再点击「① 解除安全锁」）"
            except Exception as exc:
                error = str(exc)
            if not cancelled.is_set():
                self.action_finished.emit((cancelled, "clear_arms", ok_msg, {"resume_accepted": resume_accepted}, error))

        threading.Thread(target=work, daemon=True).start()

    def _toggle_side_drag(self, side: str) -> None:
        with self.ros_node.lock:
            cur = self.session.drag_tracker.is_drag_enabled(side)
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
        if enabling and not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法开启拖拽"), error=True)
            return
        with self.ros_node.lock:
            now = time.monotonic()
            if enabling and not self.ros_node.guard.refresh(now):
                self._set_message("请先完成「① 解除安全锁」和「② 开启面板控制 (AUTO)」后再开启拖拽模式。", error=True)
                return
            if enabling and not (self.session.drag_tracker.status_online(now) and self.session.engine.arm_feedback_fresh(now)):
                self._set_message("拖拽状态或双臂反馈已超时", error=True)
                return
            cmd_json = ArmDragStateTracker.build_command_json(left=left, right=right, both=both)
            self.ros_node.publish_drag_command(cmd_json)
        self._set_message("已发送拖拽切换请求，请以驱动状态为准")

    def _copy_current_arm_angles(self) -> None:
        with self.ros_node.lock:
            measured = dict(self.session.engine.measured_rad)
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
        if self._pending_action is not None:
            self._pending_action.set()
            self._pending_action = None
        with self.ros_node.lock:
            self.ros_node.guard.stop()
            self._last_active_motion = self._snapshot_motion_locked()
        ingest_safety = getattr(self.ros_node, "ingest_safety_state", None)
        if callable(ingest_safety):
            ingest_safety(True, "panel_estop")
        failures = []
        for name, send in (
            ("DDS", self.ros_node.publish_estop),
            ("底盘", lambda: self.ros_node.publish_base_command(0.0, 0.0, 0.0)),
            ("拖拽", lambda: self.ros_node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))),
        ):
            try:
                send()
            except Exception:
                failures.append(name)
        detail = f"；{'、'.join(failures)}发送失败" if failures else ""
        self._set_message(f"面板已锁定，急停执行尚未确认{detail}", error=True)
        self._call_http_action("estop", f"急停请求已受理，面板已锁定，请核实设备状态{detail}")

    def _start_jog(self, joint_name: str, direction: int) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("未启动点动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            if joint_name in LEFT_ARM_JOINTS and self.session.drag_tracker.is_drag_enabled("left"):
                self._set_message(
                    "左臂当前处于末端按钮拖拽模式，请先点击「退出左臂拖拽」后再执行单关节点动。",
                    error=True,
                )
                return
            if joint_name in RIGHT_ARM_JOINTS and self.session.drag_tracker.is_drag_enabled("right"):
                self._set_message(
                    "右臂当前处于末端按钮拖拽模式，请先点击「退出右臂拖拽」后再执行单关节点动。",
                    error=True,
                )
                return
            ok, reason = self.session.engine.press(joint_name, direction, now)
            self._last_active_motion = self._snapshot_motion_locked()
            label = self.session.engine.all_specs.get(joint_name).label if joint_name in self.session.engine.all_specs else joint_name
        if ok:
            arrow = "增大 (+)" if direction > 0 else "减小 (-)"
            self._set_message(f"正在点动 {joint_name} ({label}) {arrow}（松手即停）...")
        else:
            self._set_message(f"未启动点动: {reason}", error=True)

    def _stop_jog(self, joint_name: str) -> None:
        with self.ros_node.lock:
            was_active = self.session.engine.release(joint_name)
            self._last_active_motion = self._snapshot_motion_locked()
        if was_active:
            self._set_message(f"{joint_name} 已松开立停。")

    def _start_hand_jog(self, joint_name: str, direction: int) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("未启动手指点动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            ok, reason = self.session.hand_engine.press(joint_name, direction, now)
            self._last_active_motion = self._snapshot_motion_locked()
            spec = self.session.hand_engine.specs.get(joint_name)
        if ok:
            arrow = "增大 (+)" if direction > 0 else "减小 (-)"
            lbl = spec.label if spec else joint_name
            self._set_message(f"正在点动灵巧手 {lbl} ({joint_name}) {arrow}（松手即停）...")
        else:
            self._set_message(f"未启动手指点动: {reason}", error=True)

    def _stop_hand_jog(self, joint_name: str) -> None:
        now = time.monotonic()
        with self.ros_node.lock:
            was_active = self.session.hand_engine.release(joint_name, now)
            self._last_active_motion = self._snapshot_motion_locked()
            spec = self.session.hand_engine.specs.get(joint_name)
        if was_active:
            lbl = spec.label if spec else joint_name
            self._set_message(f"灵巧手 {lbl} 已松开立停。")

    def _start_hand_preset(self, side: str, mode: str) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法启动运动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            if not self.session.hand_engine.side_feedback_fresh(side, now):
                self._set_message("手部反馈缺失或超时，已取消预设", error=True)
                return
            ok, msg = self.session.hand_engine.start_hand_preset(side, mode, now)
            self._last_active_motion = self._snapshot_motion_locked()
        self._set_message(msg, error=not ok)

    def _start_both_hands_preset(self, mode: str) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法启动运动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            if not all(self.session.hand_engine.side_feedback_fresh(side, now) for side in ("left", "right")):
                self._set_message("双手反馈不完整，已取消预设", error=True)
                return
            ok_l, msg_l = self.session.hand_engine.start_hand_preset("left", mode, now)
            ok_r, msg_r = self.session.hand_engine.start_hand_preset("right", mode, now)
            self._last_active_motion = self._snapshot_motion_locked()
        if ok_l and ok_r:
            cn_mode = "全张开" if mode == "open" else "全握拳"
            self._set_message(f"正在慢速执行双手{cn_mode}（按 Space 或「停止预设运动」随时立停）...")
        else:
            self._set_message(msg_l if not ok_l else msg_r, error=True)

    def _start_chassis_jog(self, action: str) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("未启动底盘点动"), error=True)
            return
        with self.ros_node.lock:
            ok, reason = self.session.chassis_engine.press(action)
            self._last_active_motion = self._snapshot_motion_locked()
        if ok:
            self._set_message(f"正在点动底盘 [{action}]（松手即发零速立停）...")
        else:
            self._set_message(f"未启动底盘点动: {reason}", error=True)

    def _stop_chassis_jog(self, action: str) -> None:
        with self.ros_node.lock:
            was_active = self.session.chassis_engine.release(action)
            self._last_active_motion = self._snapshot_motion_locked()
        if was_active:
            self._set_message(f"底盘 [{action}] 已松开立停。")

    def _start_arm_home(self, side: str = "both") -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法启动运动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            if (side in ("both", "left") and self.session.drag_tracker.is_drag_enabled("left")) or (
                side in ("both", "right") and self.session.drag_tracker.is_drag_enabled("right")
            ):
                self._set_message("请先退出对应手臂的拖拽模式，再执行慢速回初始位置。", error=True)
                return
            self.session.chassis_engine.release_all()
            ok, reason = self.session.engine.start_arm_homing(side=side, now_monotonic=now)
            self._last_active_motion = self._snapshot_motion_locked()
            err_deg = self.session.engine.homing_max_error_deg
            lbl = self.session.engine.homing_label
        if ok:
            self._set_message(
                f"正在慢速运动到 [{lbl}]，当前最大偏差 {err_deg:.1f}°（按 Space / 停止预设运动 可随时立停）..."
            )
        else:
            self._set_message(f"无法启动手臂回初始位置: {reason}", error=True)

    def _start_home(self, *, include_arms: bool) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法启动运动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            if include_arms and self.session.drag_tracker.any_drag_enabled():
                self._set_message("请先退出手臂拖拽模式，再执行全身回初始位置。", error=True)
                return
            self.session.chassis_engine.release_all()
            ok, reason = self.session.engine.start_homing(include_arms=include_arms, now_monotonic=now)
            self._last_active_motion = self._snapshot_motion_locked()
            err_deg = self.session.engine.homing_max_error_deg
            lbl = self.session.engine.homing_label
        if ok:
            self._set_message(
                f"正在慢速运动到 [{lbl}]，当前最大偏差 {err_deg:.1f}°（按 Space / 停止预设运动 可随时立停）..."
            )
        else:
            self._set_message(f"无法启动回初始位置: {reason}", error=True)

    def _rebuild_waist_preset_buttons(self) -> None:
        while self._waist_presets_layout.count():
            item = self._waist_presets_layout.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.deleteLater()
        presets = load_waist_presets_for_profile(self.session.profile)
        self._loaded_waist_presets: list[WaistPreset] = presets
        self._waist_preset_buttons: list[QtWidgets.QPushButton] = []
        for preset in presets:
            deg_str = format_waist_angles_deg(preset.joints_rad, self.session.profile.joints)
            text = f"{preset.label} ({deg_str})" if deg_str else preset.label
            btn = QtWidgets.QPushButton(text)
            btn.setFocusPolicy(QtCore.Qt.NoFocus)
            if preset.builtin:
                btn.setStyleSheet("background-color: #0F766E; border-color: #14B8A6;")
                btn.setToolTip(f"{self.session.profile.display_name} 固化腰部预设（4°/s 慢速到达，随时可打断）")
            else:
                btn.setStyleSheet("background-color: #065F46; border-color: #10B981;")
                btn.setToolTip(f"{self.session.profile.display_name} 自定义腰部预设（4°/s 慢速到达）")
            btn.clicked.connect(lambda _=False, p=preset: self._start_waist_preset(p))
            self._waist_presets_layout.addWidget(btn)
            self._waist_preset_buttons.append(btn)
        self.btn_delete_waist_preset.setVisible(any(not p.builtin for p in presets))

    def _start_waist_preset(self, preset: WaistPreset) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法启动运动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            self.session.chassis_engine.release_all()
            ok, reason = self.session.engine.start_waist_preset(
                preset.joints_rad,
                label=f"{preset.label} (4°/s)",
                now_monotonic=now,
            )
            self._last_active_motion = self._snapshot_motion_locked()
            err_deg = self.session.engine.homing_max_error_deg
            lbl = self.session.engine.homing_label
        if ok:
            self._set_message(
                f"正在慢速运动到 [{lbl}]，当前最大偏差 {err_deg:.1f}°（按 Space / 停止预设运动 可随时立停）..."
            )
        else:
            self._set_message(f"无法启动运动到腰部预设: {reason}", error=True)

    def _start_recorded_waist(self) -> None:
        if not self._dds_control_connected():
            self._set_message(self._dds_missing_message("无法启动运动"), error=True)
            return
        now = time.monotonic()
        with self.ros_node.lock:
            self.session.chassis_engine.release_all()
            ok, reason = self.session.engine.start_recorded_waist(now_monotonic=now)
            self._last_active_motion = self._snapshot_motion_locked()
            err_deg = self.session.engine.homing_max_error_deg
            lbl = self.session.engine.homing_label
        if ok:
            self._set_message(
                f"正在慢速运动到 [{lbl}]，当前最大偏差 {err_deg:.1f}°（按 Space / 停止预设运动 可随时立停）..."
            )
        else:
            self._set_message(f"无法启动运动到记录位: {reason}", error=True)

    def _capture_current_waist_preset(self, preset_label: str | None = None) -> bool:
        now = time.monotonic()
        with self.ros_node.lock:
            if not self.session.engine.feedback_fresh(now):
                self._set_message("尚未收到腰部实时反馈，无法记录当前腰部位置。", error=True)
                return False
            measured = {
                spec.name: float(self.session.engine.measured_rad[spec.name])
                for spec in self.session.profile.joints
            }
        summary = format_waist_angles_deg(measured, self.session.profile.joints)
        if preset_label is None:
            custom_count = sum(1 for p in self._loaded_waist_presets if not p.builtin)
            default_name = f"自定义腰姿 {custom_count + 1}"
            text, ok = QtWidgets.QInputDialog.getText(
                self,
                f"记录 {self.session.profile.display_name} 腰部预设",
                f"当前腰部实测角度：{summary}\n请输入预设按钮名称（仅保存给 {self.session.profile.robot_id} 使用）：",
                QtWidgets.QLineEdit.Normal,
                default_name,
            )
            if not ok:
                return False
            label = str(text or "").strip()
        else:
            label = str(preset_label).strip()
        if not label:
            self._set_message("预设名称不能为空。", error=True)
            return False
        saved = save_custom_waist_preset(self.session.profile, label, measured)
        self._rebuild_waist_preset_buttons()
        saved_deg = format_waist_angles_deg(saved.joints_rad, self.session.profile.joints)
        self._set_message(
            f"已记录 {self.session.profile.display_name} 腰部预设 [{saved.label}] ({saved_deg})。"
        )
        return True

    def _delete_custom_waist_preset(self, preset_id: str | None = None) -> bool:
        customs = [p for p in getattr(self, "_loaded_waist_presets", []) if not p.builtin]
        if not customs:
            self._set_message("当前机型没有可删除的自定义腰部预设。", error=True)
            return False
        target_preset: WaistPreset | None = None
        if preset_id is not None:
            target_preset = next((p for p in customs if p.preset_id == preset_id), None)
        else:
            choices = [
                f"{p.label} ({format_waist_angles_deg(p.joints_rad, self.session.profile.joints)})"
                for p in customs
            ]
            item, ok = QtWidgets.QInputDialog.getItem(
                self,
                f"删除 {self.session.profile.display_name} 自定义腰部预设",
                "选择要删除的自定义预设（机型固化预设不会被删除）：",
                choices,
                0,
                False,
            )
            if not ok or item not in choices:
                return False
            target_preset = customs[choices.index(item)]
        if target_preset is None:
            self._set_message("未找到指定的自定义腰部预设。", error=True)
            return False
        if delete_custom_waist_preset(self.session.profile, target_preset.preset_id):
            self._rebuild_waist_preset_buttons()
            self._set_message(f"已删除 {self.session.profile.display_name} 预设 [{target_preset.label}]。")
            return True
        return False

    def _on_tab_changed(self) -> None:
        now = time.monotonic()
        self._held_keys.clear()
        self._held_chassis_keys.clear()
        with self.ros_node.lock:
            had_manual = bool(
                self.session.engine.active_directions
                or self.session.hand_engine.active_directions
                or self.session.chassis_engine.active_actions
            )
            for jname in list(self.session.engine.active_directions):
                self.session.engine.release(jname)
            for hname in list(self.session.hand_engine.active_directions):
                self.session.hand_engine.release(hname, now)
            self.session.chassis_engine.release_all()
            self._last_active_motion = self._snapshot_motion_locked()
        if had_manual:
            self.ros_node.send_tick(0.02)
            self._set_message("切换控制页，已自动松开当前活动点动。")

    def _stop_all_jogs(self, reason: str = "全部关节、灵巧手与底盘已松开立停。") -> None:
        now = time.monotonic()
        self._held_keys.clear()
        self._held_chassis_keys.clear()
        with self.ros_node.lock:
            had_active = bool(
                self.session.engine.active_directions
                or self.session.engine.homing_active
                or self.session.hand_engine.active_directions
                or any(self.session.hand_engine.preset_active_by_side.values())
                or self.session.chassis_engine.active_actions
            )
            self.session.engine.release_all()
            self.session.hand_engine.release_all(now)
            self.session.chassis_engine.release_all()
            self._last_active_motion = self._snapshot_motion_locked()
        # Close/switch can happen before another Qt timer tick.
        self.ros_node.send_tick(0.02)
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
        self._timer.stop()
        if self._pending_action is not None:
            self._pending_action.set()
        self._stop_all_jogs()
        with self.ros_node.lock:
            self.ros_node.guard.closed = True
            self.ros_node.guard.abort()
        super().closeEvent(event)

    def _on_tick(self) -> None:
        now = time.monotonic()
        dt = now - self._last_tick_s
        self._last_tick_s = now

        with self.ros_node.lock:
            active_items = list(self.session.engine.active_directions.items())
            active_hands = list(self.session.hand_engine.active_directions.items())
            active_chassis = list(self.session.chassis_engine.active_actions)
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

        with self.ros_node.lock:
            pre = self._snapshot_motion_locked()
            prev = self._last_active_motion
            had_any = prev[0] or pre[0]
            had_body = prev[1] or pre[1]
            had_arm = prev[2] or pre[2]
            had_l_hand = prev[3] or pre[3]
            had_r_hand = prev[4] or pre[4]
            had_hand_preset = prev[5] or pre[5]

        self.ros_node.send_tick(dt)
        with self.ros_node.lock:
            now = time.monotonic()
            post = self._snapshot_motion_locked()
            self._last_active_motion = post
            fresh = self.session.engine.feedback_fresh(now)
            arm_fresh = self.session.engine.arm_feedback_fresh(now)
            l_hand_fresh = self.session.hand_engine.side_feedback_fresh("left", now)
            r_hand_fresh = self.session.hand_engine.side_feedback_fresh("right", now)
            can_output = self.session.engine.can_output_commands()
            hw_ready = self.session.engine.hardware_ready
            auth_state = self.session.engine.ownership_state
            latched = bool(self.ros_node.guard.latched)
            safety_locked = getattr(self.ros_node, "safety_stop_active", None)
            measured_copy = dict(self.session.engine.measured_rad)
            targets_copy = dict(self.session.engine.latched_targets_rad)
            active_copy = dict(self.session.engine.active_directions)
            hand_measured_copy = dict(self.session.hand_engine.measured_rad)
            hand_targets_copy = dict(self.session.hand_engine.latched_targets_rad)
            hand_last_cmd_copy = dict(self.session.hand_engine.last_commanded_rad)
            hand_active_copy = dict(self.session.hand_engine.active_directions)
            transport = self.ros_node.feedback_transport
            c_online = self.session.chassis_engine.status_online(now)
            c_bat = self.session.chassis_engine.battery_pct
            c_fault = self.session.chassis_engine.chassis_fault
            c_last = self.session.chassis_engine.last_commanded
            homing_now = self.session.engine.homing_active
            homing_lbl = self.session.engine.homing_label
            homing_err = self.session.engine.homing_max_error_deg
            homing_done = self.session.engine.homing_just_completed
            if homing_done:
                self.session.engine.homing_just_completed = False
            drag_online = self.session.drag_tracker.status_online(now)
            drag_sides_copy = {s: dict(self.session.drag_tracker.sides[s]) for s in ("left", "right")}
            drag_err = self.session.drag_tracker.last_error
            arm_fault = self.session.drag_tracker.has_arm_fault(now)
            arm_fault_txt = self.session.drag_tracker.fault_summary(now)
            arm_side_diags = {
                s: self.session.drag_tracker.side_diag_badge(s, now) for s in ("left", "right")
            }

        aborted = (
            had_any
            and not post[0]
            and not homing_done
            and (
                not had_hand_preset
                or not can_output
                or (had_body and not fresh)
                or (had_arm and not arm_fresh)
                or (had_l_hand and not l_hand_fresh)
                or (had_r_hand and not r_hand_fresh)
            )
        )

        if homing_done:
            self._set_message(f"已平稳到达 [{homing_lbl}]！")
        elif homing_now:
            self._set_message(
                f"正在慢速运动到 [{homing_lbl}]... 剩余最大偏差 {homing_err:.1f}°（按 Space 或「停止预设运动」随时立停）"
            )
        elif aborted:
            auth_label, _ = format_ownership_badge(auth_state, hw_ready)
            auth_short = auth_label.replace("控制模式: ", "")
            hw_short = "已允许" if hw_ready else "未解锁/未就绪"
            self._set_message(
                f"运动已中止：{auth_short}，硬件输出{hw_short}，请根据上方引导确认状态后重试。",
                error=True,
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
                    self._update_styled_widget(
                        dbtn,
                        f"● 退出{side_cn}拖拽 (已开启)",
                        "background-color: #D97706; border-color: #FBBF24; color: #FFFFFF;",
                    )
                else:
                    self._update_styled_widget(
                        dbtn,
                        f"开启{side_cn}拖拽",
                        "background-color: #0F766E; border-color: #14B8A6;",
                    )
            tbadge = self._tip_badges.get(side_key)
            if tbadge is not None:
                if not drag_online:
                    self._update_styled_widget(
                        tbadge,
                        "末端按钮: 待连接",
                        "padding: 4px 8px; border-radius: 5px; background-color: #374151; color: #9CA3AF; font-size: 12px; font-weight: bold;",
                    )
                elif tip_on and d_on:
                    self._update_styled_widget(
                        tbadge,
                        "● 末端按钮: 按下拖动中!",
                        "padding: 4px 8px; border-radius: 5px; background-color: #059669; color: #ECFDF5; font-size: 12px; font-weight: bold;",
                    )
                elif tip_on:
                    self._update_styled_widget(
                        tbadge,
                        "● 末端按钮: 已按下(未开拖拽)",
                        "padding: 4px 8px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-size: 12px; font-weight: bold;",
                    )
                elif d_on:
                    self._update_styled_widget(
                        tbadge,
                        "拖拽待命: 按末端键可拖",
                        "padding: 4px 8px; border-radius: 5px; background-color: #1E3A8A; color: #93C5FD; font-size: 12px; font-weight: bold;",
                    )
                else:
                    self._update_styled_widget(
                        tbadge,
                        "末端按钮: 未按下",
                        "padding: 4px 8px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-size: 12px; font-weight: bold;",
                    )
            dbadge = self._arm_diag_badges.get(side_key)
            if dbadge is not None:
                d_txt, d_lvl = arm_side_diags[side_key]
                d_styles = {
                    "ok": "padding: 4px 8px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-size: 12px; font-weight: bold;",
                    "readonly": "padding: 4px 8px; border-radius: 5px; background-color: #1E3A8A; color: #BFDBFE; font-size: 12px; font-weight: bold;",
                    "fault": "padding: 4px 8px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-size: 12px; font-weight: bold;",
                    "idle": "padding: 4px 8px; border-radius: 5px; background-color: #374151; color: #9CA3AF; font-size: 12px; font-weight: bold;",
                }
                self._update_styled_widget(dbadge, d_txt, d_styles.get(d_lvl, d_styles["idle"]))

        if not drag_online:
            self._update_styled_widget(
                self.lbl_arms_diag,
                "机械臂: 状态待机",
                "padding: 5px 10px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-weight: bold;",
            )
            self._update_styled_widget(
                self.btn_clear_arms,
                "🔧 机械臂清错",
                "background-color: #374151; border-color: #6B7280; color: #F9FAFB;",
            )
            self._update_styled_widget(
                self.lbl_arms_fault_banner,
                "机械臂控制器状态: 暂未收到 /status/arms/drag 详细诊断",
                "padding: 6px 10px; border-radius: 6px; background-color: #111827; border: 1px solid #374151; color: #9CA3AF; font-weight: bold;",
            )
        elif arm_fault:
            short_fault = arm_fault_txt or "控制器存在报错"
            self._update_styled_widget(
                self.lbl_arms_diag,
                f"机械臂: {short_fault}",
                "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
            )
            self._update_styled_widget(
                self.btn_clear_arms,
                "🔧 立即清错并恢复",
                "background-color: #B91C1C; border-color: #F87171; color: #FFFFFF;",
            )
            self._update_styled_widget(
                self.lbl_arms_fault_banner,
                f"⚠️ 机械臂报错诊断：{short_fault}（确认实体急停松开后，可点上方「🔧 立即清错并恢复」或单侧「清错」）",
                "padding: 6px 10px; border-radius: 6px; background-color: #7F1D1D; border: 1px solid #F87171; color: #FEE2E2; font-weight: bold;",
            )
        else:
            l_txt = arm_side_diags["left"][0].replace("正常: ", "").replace("只读: ", "只读/")
            r_txt = arm_side_diags["right"][0].replace("正常: ", "").replace("只读: ", "只读/")
            self._update_styled_widget(
                self.lbl_arms_diag,
                "机械臂: 正常 ✓",
                "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;",
            )
            self._update_styled_widget(
                self.btn_clear_arms,
                "🔧 机械臂清错",
                "background-color: #374151; border-color: #6B7280; color: #F9FAFB;",
            )
            self._update_styled_widget(
                self.lbl_arms_fault_banner,
                f"机械臂控制器状态正常 ✓：左臂[{l_txt}] | 右臂[{r_txt}]",
                "padding: 6px 10px; border-radius: 6px; background-color: #064E3B; border: 1px solid #10B981; color: #A7F3D0; font-weight: bold;",
            )

        vw_cmd, vx_cmd, vy_cmd = c_last
        cmd_txt = f"当前底盘速度指令: vx = {vx_cmd:+.2f} m/s  |  vy = {vy_cmd:+.2f} m/s  |  vw = {vw_cmd:+.2f} rad/s"
        if self.lbl_chassis_cmd.text() != cmd_txt:
            self.lbl_chassis_cmd.setText(cmd_txt)

        if c_fault:
            self._update_styled_widget(
                self.lbl_chassis,
                "底盘: 故障（仅影响底盘）",
                "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
            )
        elif c_online:
            bat_txt = f" (电量 {c_bat}%)" if c_bat is not None else ""
            self._update_styled_widget(
                self.lbl_chassis,
                f"底盘: 在线{bat_txt}",
                "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;",
            )
        else:
            self._update_styled_widget(
                self.lbl_chassis,
                "底盘: 无状态上报",
                "padding: 5px 10px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-weight: bold;",
            )

        dds_ok = self._dds_control_connected()
        if (fresh or arm_fresh) and not dds_ok:
            self._update_styled_widget(
                self.lbl_feedback,
                "双臂+腰反馈: 仅WS预览 (无DDS控制链路)",
                "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
            )
        elif fresh and arm_fresh:
            self._update_styled_widget(
                self.lbl_feedback,
                f"双臂+腰反馈: 在线 [{transport}] ({self.ros_node.feedback_count} 帧)",
                "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;",
            )
        elif fresh or arm_fresh:
            part = "双臂" if arm_fresh else "腰部"
            self._update_styled_widget(
                self.lbl_feedback,
                f"{part}反馈: 在线 [{transport}]",
                "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
            )
        else:
            self._update_styled_widget(
                self.lbl_feedback,
                "关节反馈: 未连接 / 超时",
                "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
            )

        if l_hand_fresh and r_hand_fresh:
            self._update_styled_widget(
                self.lbl_hands,
                f"灵巧手: 双手在线 ({self.ros_node.hand_feedback_count} 帧)",
                "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;",
            )
        elif l_hand_fresh or r_hand_fresh:
            h_side = "左手在线" if l_hand_fresh else "右手在线"
            self._update_styled_widget(
                self.lbl_hands,
                f"灵巧手: {h_side}",
                "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
            )
        else:
            self._update_styled_widget(
                self.lbl_hands,
                "灵巧手: 无有效反馈，点动已禁用",
                "padding: 5px 10px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-weight: bold;",
            )

        if hw_ready:
            self._update_styled_widget(
                self.lbl_hw,
                "硬件输出: 已允许 ✓",
                "padding: 5px 10px; border-radius: 5px; background-color: #065F46; color: #A7F3D0; font-weight: bold;",
            )
        elif latched:
            self._update_styled_widget(
                self.lbl_hw,
                "硬件输出: 已急停锁定",
                "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
            )
        elif safety_locked is True:
            self._update_styled_widget(
                self.lbl_hw,
                "硬件输出: 安全锁定中（待解除）",
                "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
            )
        elif safety_locked is False:
            self._update_styled_widget(
                self.lbl_hw,
                "硬件输出: 驱动未就绪（请查报错）",
                "padding: 5px 10px; border-radius: 5px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;",
            )
        else:
            self._update_styled_widget(
                self.lbl_hw,
                "硬件输出: 未解锁 / 未就绪",
                "padding: 5px 10px; border-radius: 5px; background-color: #78350F; color: #FDE68A; font-weight: bold;",
            )

        auth_txt, auth_style = format_ownership_badge(auth_state, hw_ready)
        self._update_styled_widget(self.lbl_auth, auth_txt, auth_style)

        if latched:
            guide_txt = "第 ① 步：当前处于「急停锁定」状态。请确认机器人周围安全后，点击「① 解除急停锁定」。"
            guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;"
        elif not dds_ok:
            guide_txt = (
                f"⚠️ 控制链路未通（DDS 未连上机器人，当前 IP: {self.session.robot_ip}）："
                "仅收到网页预览反馈，按按钮机器人不会动！请在顶部「在线机器人」切换为有线 IP（如 192.168.8.10）后点击「切换机器人」。"
            )
            guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;"
        elif arm_fault:
            guide_txt = f"⚠️ 机械臂报错：{arm_fault_txt or '驱动未就绪'}。请确认实体急停松开后，点击下方「🔧 立即清错并恢复」。"
            guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;"
        elif not hw_ready:
            if safety_locked is True:
                guide_txt = "第 ① 步：机器人默认处于「安全锁定」状态（禁止输出）。确认周围安全后，请先点击下方「① 解除安全锁」。"
                guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #78350F; color: #FDE68A; font-weight: bold;"
            elif safety_locked is False:
                guide_txt = "请检查硬件：安全锁已解除，但底层硬件驱动尚未就绪（请查看机器人端机械臂驱动日志或物理急停）。"
                guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #7F1D1D; color: #FCA5A5; font-weight: bold;"
            else:
                guide_txt = "第 ① 步：当前安全锁定或硬件未就绪，暂不能开启控制。如已确认现场安全，请先点击「① 解除安全锁」。"
                guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #78350F; color: #FDE68A; font-weight: bold;"
        elif auth_state != "AUTO":
            guide_txt = "第 ② 步：安全锁已解除 ✓！请点击「② 开启面板控制 (AUTO)」，即可开始点动、拖拽或回初始位。"
            guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #1E3A8A; color: #DBEAFE; font-weight: bold;"
        else:
            guide_txt = "已就绪 ✓：面板控制已开启！按住下方关节、手指、腰部或底盘按钮即可运动（松手立停，Space 随时急停）。"
            guide_style = "padding: 7px 12px; border-radius: 6px; background-color: #065F46; color: #A7F3D0; font-weight: bold;"
        self._update_styled_widget(self.lbl_guide, guide_txt, guide_style)

        if latched or not hw_ready:
            self._update_styled_widget(
                self.btn_resume,
                "① 解除急停锁定" if latched else "① 解除安全锁（请先点此）",
                "background-color: #D97706; border-color: #FBBF24; color: #FFFFFF;",
            )
            self._update_styled_widget(
                self.btn_auto,
                "② 开启面板控制（请先解除安全锁）",
                "background-color: #1F2937; border-color: #4B5563; color: #9CA3AF;",
            )
            self._update_styled_widget(
                self.btn_hold,
                "暂停运动 (HOLD)",
                "background-color: #374151; border-color: #4B5563; color: #9CA3AF;",
            )
        elif auth_state != "AUTO":
            self._update_styled_widget(
                self.btn_resume,
                "① 安全锁已解除 ✓",
                "background-color: #374151; border-color: #4B5563; color: #A7F3D0;",
            )
            self._update_styled_widget(
                self.btn_auto,
                "② 开启面板控制 (AUTO)",
                "background-color: #059669; border-color: #34D399; color: #FFFFFF;",
            )
            self._update_styled_widget(
                self.btn_hold,
                "暂停运动 (HOLD)",
                "background-color: #374151; border-color: #4B5563; color: #9CA3AF;",
            )
        else:
            self._update_styled_widget(
                self.btn_resume,
                "① 安全锁已解除 ✓",
                "background-color: #374151; border-color: #4B5563; color: #A7F3D0;",
            )
            self._update_styled_widget(
                self.btn_auto,
                "② 面板控制已开启 ✓",
                "background-color: #065F46; border-color: #10B981; color: #A7F3D0;",
            )
            self._update_styled_widget(
                self.btn_hold,
                "暂停运动 (HOLD)",
                "background-color: #B45309; border-color: #F59E0B; color: #FFFFFF;",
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
            has_t = hname in hand_targets_copy or hname in hand_last_cmd_copy
            if has_t or has_m:
                cmd_rad = (
                    hand_targets_copy[hname]
                    if hname in hand_targets_copy
                    else hand_last_cmd_copy.get(hname, fspec.open_rad)
                )
                cmd_deg = math.degrees(cmd_rad)
                ratio = (cmd_deg - fspec.lower_deg) / max(
                    1e-6, fspec.upper_deg - fspec.lower_deg
                )
                hbar.setValue(int(round(clamp(ratio, 0.0, 1.0) * 1000)))
                state_tag = ""
                if hand_active_copy.get(hname) == 1:
                    state_tag = " [▲+]"
                elif hand_active_copy.get(hname) == -1:
                    state_tag = " [▼-]"
                hbar.setFormat(f"{cmd_deg:+.1f}°{state_tag}" if has_t else f"默认 {cmd_deg:+.1f}°")
                if has_t and has_m:
                    m_deg = math.degrees(hand_measured_copy[hname])
                    hlbl.setText(
                        f"目标: {cmd_deg:+6.1f}° ({cmd_rad:+.3f}) | 传感器: {m_deg:+6.1f}°"
                    )
                elif has_t:
                    hlbl.setText(f"目标: {cmd_deg:+6.1f}° ({cmd_rad:+.3f}) | 传感器: --.-°")
                else:
                    m_deg = math.degrees(hand_measured_copy[hname])
                    hlbl.setText(f"默认: {fspec.open_deg:+6.1f}° | 传感器: {m_deg:+6.1f}°")
            else:
                hbar.setFormat("待命")
                hlbl.setText(f"张开默认: {fspec.open_deg:+6.1f}° | 目标: --.-°")
