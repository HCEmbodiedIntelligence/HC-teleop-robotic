"""Qt widgets and tab layout. Control actions are handled by the window."""
from __future__ import annotations

import math
from PyQt5 import QtCore, QtWidgets
from .profiles import (
    FingerJointSpec,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    WaistJointSpec,
    format_waist_angles_deg,
)
from .hands import HandJogEngine
from .chassis import ChassisJogEngine


class JogPanelLayout(QtWidgets.QWidget):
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
        home_val = self.session.profile.home_joints_rad.get(spec.name)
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
            f"● 当前连接: {self.session.profile.display_name} [{self.session.robot_ip}] (Domain {self.session.domain_id})",
            {"kind": "current", "ip": self.session.robot_ip, "profile_id": self.session.profile.robot_id, "domain_id": self.session.domain_id},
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
        self.lbl_arms_diag = QtWidgets.QLabel("机械臂: 检测中...")
        self.lbl_hands = QtWidgets.QLabel("灵巧手: 等待状态...")
        self.lbl_chassis = QtWidgets.QLabel("底盘: 等待状态...")
        self.lbl_hw = QtWidgets.QLabel("硬件输出: 检测中...")
        self.lbl_auth = QtWidgets.QLabel("控制模式: 检测中...")
        for lbl in (
            self.lbl_feedback,
            self.lbl_arms_diag,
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

        net_mode = "FastDDS 单播绑定" if self.session.fastdds_xml else "默认局域网发现"
        lbl_hint = QtWidgets.QLabel(
            f"目标机器人: {self.session.robot_ip} (Domain {self.session.domain_id})  |  连接方式: {net_mode}"
        )
        if self.session.fastdds_xml:
            lbl_hint.setToolTip(f"FastDDS 单播配置文件: {self.session.fastdds_xml}")
        lbl_hint.setStyleSheet("color: #9CA3AF; font-size: 12px;")
        status_layout.addWidget(lbl_hint)

        self.lbl_guide = QtWidgets.QLabel("操作引导：正在检测机器人状态，请稍候...")
        self.lbl_guide.setWordWrap(True)
        self.lbl_guide.setStyleSheet(
            "padding: 7px 12px; border-radius: 6px; background-color: #1E3A8A; color: #DBEAFE; font-weight: bold;"
        )
        status_layout.addWidget(self.lbl_guide)

        ctrl_row = QtWidgets.QHBoxLayout()
        self.btn_resume = QtWidgets.QPushButton("① 解除安全锁")
        self.btn_resume.setToolTip("机器人开机或急停后会默认处于安全锁定状态，确认周围安全后请先点此解锁")
        self.btn_resume.setStyleSheet("background-color: #D97706; border-color: #F59E0B; color: #FFFFFF;")
        self.btn_resume.clicked.connect(self._request_resume)

        self.btn_auto = QtWidgets.QPushButton("② 开启面板控制 (AUTO)")
        self.btn_auto.setToolTip("解除安全锁后点此获取控制权，即可开始单关节点动、拖拽示教或回初始位")
        self.btn_auto.setStyleSheet("background-color: #059669; border-color: #10B981; color: #FFFFFF;")
        self.btn_auto.clicked.connect(
            lambda: self._call_http_action(
                "start_model",
                "面板控制 (AUTO) 已开启！现在可以按住任意关节、灵巧手、腰部或底盘按钮进行点动（松手即停）。",
            )
        )

        self.btn_hold = QtWidgets.QPushButton("暂停运动 (HOLD)")
        self.btn_hold.setToolTip("临时暂停当前面板运动，保持控制会话不断开，可随时再点「② 开启面板控制 (AUTO)」恢复")
        self.btn_hold.setStyleSheet("background-color: #374151; border-color: #4B5563;")
        self.btn_hold.clicked.connect(
            lambda: self._call_http_action(
                "hold",
                "已暂停面板运动 (HOLD)，如需继续操作请点击「② 开启面板控制 (AUTO)」",
            )
        )

        self.btn_vr = QtWidgets.QPushButton("交回 VR / 退出控制")
        self.btn_vr.setToolTip("退出当前面板控制权，交还给 VR 头显或空闲待机")
        self.btn_vr.clicked.connect(
            lambda: self._call_http_action("disable", "已退出面板控制，控制权已交回 VR / 待机模式")
        )

        self.btn_estop = QtWidgets.QPushButton("紧急停止")
        self.btn_estop.setToolTip("立即停止所有运动并锁定安全状态（恢复需先确认安全再点「① 解除安全锁」）")
        self.btn_estop.setStyleSheet("background-color: #DC2626; border-color: #EF4444; color: white;")
        self.btn_estop.clicked.connect(self._trigger_estop)

        self.btn_clear_arms = QtWidgets.QPushButton("🔧 机械臂清错")
        self.btn_clear_arms.setToolTip("清除 Marvin 机械臂伺服或控制报错并重新恢复控制模式（需先旋出实体急停）")
        self.btn_clear_arms.setStyleSheet("background-color: #374151; border-color: #6B7280; color: #F9FAFB;")
        self.btn_clear_arms.clicked.connect(lambda: self._request_clear_arm_errors("both"))

        for b in (self.btn_resume, self.btn_auto, self.btn_hold, self.btn_vr, self.btn_clear_arms, self.btn_estop):
            b.setFocusPolicy(QtCore.Qt.NoFocus)
            b.setMinimumHeight(36)
            ctrl_row.addWidget(b)
        status_layout.addLayout(ctrl_row)

        auth_row = QtWidgets.QHBoxLayout()
        auth_row.addWidget(QtWidgets.QLabel("中间件密码:"))
        self.edit_pass = QtWidgets.QLineEdit()
        self.edit_pass.setEchoMode(QtWidgets.QLineEdit.Password)
        self.edit_pass.setPlaceholderText("未开启登录保护时无需填写")
        self.edit_pass.setFixedWidth(180)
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
        self.speed_slider.setRange(10, int(self.session.profile.max_speed_deg_s * 10))
        self.speed_slider.setValue(int(self.session.engine.jog_speed_deg_s * 10))
        self.speed_spin = QtWidgets.QDoubleSpinBox()
        self.speed_spin.setRange(1.0, self.session.profile.max_speed_deg_s)
        self.speed_spin.setSingleStep(1.0)
        self.speed_spin.setSuffix(" °/s")
        self.speed_spin.setValue(self.session.engine.jog_speed_deg_s)
        self.speed_slider.valueChanged.connect(lambda v: self.speed_spin.setValue(v / 10.0))
        self.speed_spin.valueChanged.connect(self._on_speed_changed)

        speed_layout.addWidget(QtWidgets.QLabel("角速度:"))
        speed_layout.addWidget(self.speed_slider, stretch=1)
        speed_layout.addWidget(self.speed_spin)
        for label, val in (("微调 3°/s", 3.0), ("标准 8°/s", 8.0), ("快速 15°/s", 15.0)):
            if val <= self.session.profile.max_speed_deg_s:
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
        self.tabs.currentChanged.connect(lambda _: self._on_tab_changed())

        self._build_arms_tab()
        self._build_hands_tab()
        self._build_waist_tab()
        self._build_chassis_tab()

        root.addWidget(self.tabs, stretch=1)

        self.lbl_msg = QtWidgets.QLabel(
            "使用步骤：① 确认周围安全后点击「① 解除安全锁」 → ② 点击「② 开启面板控制 (AUTO)」 → ③ 按住任意关节、灵巧手、腰部或底盘按钮即可点动（松手立停）。"
        )
        self.lbl_msg.setStyleSheet(
            "padding: 8px 10px; border-radius: 6px; background-color: #1F2937; color: #E5E7EB;"
        )
        self.lbl_msg.setWordWrap(True)
        root.addWidget(self.lbl_msg)

    def _build_arms_tab(self) -> None:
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

        self.lbl_arms_fault_banner = QtWidgets.QLabel("机械臂控制器状态: 等待连接...")
        self.lbl_arms_fault_banner.setWordWrap(True)
        self.lbl_arms_fault_banner.setStyleSheet(
            "padding: 6px 10px; border-radius: 6px; background-color: #111827; border: 1px solid #374151; color: #D1D5DB; font-weight: bold;"
        )
        arms_tab_v.addWidget(self.lbl_arms_fault_banner)

        arms_outer = QtWidgets.QHBoxLayout()
        arms_outer.setSpacing(12)
        self._drag_toggle_btns: dict[str, QtWidgets.QPushButton] = {}
        self._tip_badges: dict[str, QtWidgets.QLabel] = {}
        self._arm_diag_badges: dict[str, QtWidgets.QLabel] = {}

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

            lbl_diag = QtWidgets.QLabel("状态: 等待驱动")
            lbl_diag.setStyleSheet(
                "padding: 4px 8px; border-radius: 5px; background-color: #374151; color: #D1D5DB; font-size: 12px; font-weight: bold;"
            )
            hdr_row.addWidget(lbl_diag)
            self._arm_diag_badges[side_key] = lbl_diag

            btn_side_clear = QtWidgets.QPushButton(f"{side_cn}清错")
            btn_side_clear.setFocusPolicy(QtCore.Qt.NoFocus)
            btn_side_clear.setStyleSheet("background-color: #7C2D12; border-color: #EA580C; color: #FFFFFF;")
            btn_side_clear.clicked.connect(lambda _=False, s=side_key: self._request_clear_arm_errors(s))
            hdr_row.addWidget(btn_side_clear)

            hdr_row.addStretch(1)
            col_layout.addLayout(hdr_row)
            for jname in joint_list:
                col_layout.addWidget(
                    self._make_joint_card(self.session.engine.arm_specs[jname], compact=True)
                )
            col_layout.addStretch(1)
            arms_outer.addWidget(col_box, stretch=1)

        arms_tab_v.addLayout(arms_outer, stretch=1)
        self.tabs.addTab(arms_tab, "双臂单关节与拖拽 (14 轴)")

    def _build_hands_tab(self) -> None:
        # --- Tab 1: 灵巧手单关节控制 (左手 10 轴 + 右手 10 轴) ---
        hands_tab = QtWidgets.QWidget()
        hands_v = QtWidgets.QVBoxLayout(hands_tab)
        hands_v.setSpacing(8)

        h_speed_row = QtWidgets.QHBoxLayout()
        h_speed_row.addWidget(QtWidgets.QLabel("手指点动角速度:"))
        self.hand_speed_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.hand_speed_slider.setFocusPolicy(QtCore.Qt.NoFocus)
        self.hand_speed_slider.setRange(10, int(HandJogEngine.MAX_SPEED_DEG_S * 10))
        self.hand_speed_slider.setValue(int(self.session.hand_engine.jog_speed_deg_s * 10))
        self.hand_speed_spin = QtWidgets.QDoubleSpinBox()
        self.hand_speed_spin.setRange(1.0, HandJogEngine.MAX_SPEED_DEG_S)
        self.hand_speed_spin.setSingleStep(2.0)
        self.hand_speed_spin.setSuffix(" °/s")
        self.hand_speed_spin.setValue(self.session.hand_engine.jog_speed_deg_s)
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

        lbl_hand_tip = QtWidgets.QLabel(
            "提示：单指点动按指令目标角步进（其余 9 轴严格保持不动）；首次进入建议先点「全张开」或「全握拳」对齐当前手势。"
        )
        lbl_hand_tip.setStyleSheet("color: #9CA3AF; font-size: 12px;")
        hands_v.addWidget(lbl_hand_tip)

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
            for fspec in self.session.hand_engine.hand_specs_by_side.get(side_key, ()):
                hlayout.addWidget(self._make_finger_card(fspec))
            hlayout.addStretch(1)
            hands_cols.addWidget(hbox, stretch=1)

        hands_scroll.setWidget(hands_container)
        hands_v.addWidget(hands_scroll, stretch=1)
        self.tabs.addTab(hands_tab, "灵巧手单关节控制 (20 轴)")

    def _build_waist_tab(self) -> None:
        # --- Tab 2: 腰部单关节控制 ---
        waist_tab = QtWidgets.QWidget()
        waist_v = QtWidgets.QVBoxLayout(waist_tab)
        waist_hdr = QtWidgets.QHBoxLayout()
        home_deg = format_waist_angles_deg(
            self.session.profile.home_joints_rad,
            self.session.profile.joints,
        )
        home_text = (
            f"腰部慢速回初始位 ({home_deg} · 4°/s)"
            if home_deg
            else "腰部慢速回初始位 (原 Home · 4°/s)"
        )
        btn_w_home = QtWidgets.QPushButton(home_text)
        btn_w_home.setFocusPolicy(QtCore.Qt.NoFocus)
        btn_w_home.setStyleSheet("background-color: #1D4ED8; border-color: #3B82F6;")
        btn_w_home.clicked.connect(lambda: self._start_home(include_arms=False))
        waist_hdr.addWidget(btn_w_home)

        self._waist_presets_layout = QtWidgets.QHBoxLayout()
        self._waist_presets_layout.setSpacing(6)
        waist_hdr.addLayout(self._waist_presets_layout)

        self.btn_capture_waist = QtWidgets.QPushButton("📌 记录当前腰姿")
        self.btn_capture_waist.setFocusPolicy(QtCore.Qt.NoFocus)
        self.btn_capture_waist.setToolTip(
            "将当前实测腰部角度保存为本机型的专属慢速预设位（与其它机型互不影响）"
        )
        self.btn_capture_waist.setStyleSheet(
            "background-color: #374151; border-color: #6B7280; color: #F9FAFB;"
        )
        self.btn_capture_waist.clicked.connect(lambda: self._capture_current_waist_preset())
        waist_hdr.addWidget(self.btn_capture_waist)

        self.btn_delete_waist_preset = QtWidgets.QPushButton("🗑 删除预设")
        self.btn_delete_waist_preset.setFocusPolicy(QtCore.Qt.NoFocus)
        self.btn_delete_waist_preset.setToolTip("删除本机型下人工新增的自定义腰部预设")
        self.btn_delete_waist_preset.setStyleSheet(
            "background-color: #4B5563; border-color: #6B7280; color: #E5E7EB;"
        )
        self.btn_delete_waist_preset.clicked.connect(lambda: self._delete_custom_waist_preset())
        waist_hdr.addWidget(self.btn_delete_waist_preset)

        waist_hdr.addStretch(1)
        waist_v.addLayout(waist_hdr)
        self._rebuild_waist_preset_buttons()

        joints_box = QtWidgets.QGroupBox(
            "腰部单关节点动面板（需机器人端开启 waist_control:=true · 支持鼠标按住或本页快捷键）"
        )
        joints_layout = QtWidgets.QVBoxLayout(joints_box)
        joints_layout.setSpacing(8)
        for spec in self.session.profile.joints:
            joints_layout.addWidget(self._make_joint_card(spec, compact=False))
            self._key_map[getattr(QtCore.Qt, f"Key_{spec.key_minus}")] = (spec.name, -1)
            self._key_map[getattr(QtCore.Qt, f"Key_{spec.key_plus}")] = (spec.name, 1)
        waist_v.addWidget(joints_box)
        waist_v.addStretch(1)
        self._waist_tab_index = self.tabs.addTab(waist_tab, f"腰部单关节控制 ({len(self.session.profile.joints)} 轴)")

    def _build_chassis_tab(self) -> None:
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
        self.lin_slider.setValue(int(round(self.session.chassis_engine.linear_speed_m_s * 100)))
        self.lin_spin = QtWidgets.QDoubleSpinBox()
        self.lin_spin.setRange(0.01, ChassisJogEngine.MAX_LINEAR_M_S)
        self.lin_spin.setDecimals(2)
        self.lin_spin.setSingleStep(0.01)
        self.lin_spin.setSuffix(" m/s")
        self.lin_spin.setValue(self.session.chassis_engine.linear_speed_m_s)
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
        self.ang_slider.setValue(int(round(self.session.chassis_engine.angular_speed_rad_s * 100)))
        self.ang_spin = QtWidgets.QDoubleSpinBox()
        self.ang_spin.setRange(0.02, ChassisJogEngine.MAX_ANGULAR_RAD_S)
        self.ang_spin.setDecimals(2)
        self.ang_spin.setSingleStep(0.02)
        self.ang_spin.setSuffix(" rad/s")
        self.ang_spin.setValue(self.session.chassis_engine.angular_speed_rad_s)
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
