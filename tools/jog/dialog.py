"""Robot discovery dialog. No ROS node is created here."""
from __future__ import annotations

from typing import Any
import argparse
import threading
from PyQt5 import QtCore, QtGui, QtWidgets
from .profiles import ROBOT_WAIST_PROFILES, resolve_target
from .discovery import (
    DiscoveredRobot,
    detect_route_interface,
    discover_robots,
    probe_robot_endpoint,
)


class RobotDiscoveryDialog(QtWidgets.QDialog):
    scan_finished = QtCore.pyqtSignal(object)

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__()
        self.args = args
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
        if self.args.robot and self.args.robot in ROBOT_WAIST_PROFILES:
            idx = self.combo_manual_robot.findData(self.args.robot)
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
                http_port=self.args.http_port,
                discovery_port=self.args.discovery_port,
            )
            self.scan_finished.emit(found)

        threading.Thread(target=_worker, daemon=True).start()

    def _on_scan_done(self, found_obj: object) -> None:
        self._scanning = False
        self.btn_rescan.setEnabled(True)
        robots: list[DiscoveredRobot] = list(found_obj) if isinstance(found_obj, list) else []
        if self.args.robot:
            # 若命令行指定了 --robot x1 / x1l，把匹配机型排到最前以便一键回车
            robots.sort(key=lambda r: (0 if r.profile_id == self.args.robot.lower() else 1))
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
        probed = probe_robot_endpoint(ip, http_port=self.args.http_port, timeout=1.2)
        try:
            prof, _ = resolve_target(forced_pid or self.args.robot, self.args.domain_id, probed)
        except ValueError as exc:
            self.lbl_status.setText(str(exc))
            return
        if probed is not None:
            self.selected_robot = probed
            self.accept()
            return
        _lip, iface, is_wired = detect_route_interface(ip)
        self.selected_robot = DiscoveredRobot(
            robot_ip=ip,
            http_port=self.args.http_port,
            profile_id=prof.robot_id,
            raw_profile_id=prof.robot_id,
            display_name=prof.display_name,
            domain_id=self.args.domain_id if self.args.domain_id is not None else prof.default_domain_id,
            is_wired=is_wired,
            local_iface=iface,
        )
        self.accept()

def _select_robot_via_discovery_dialog(
    app: Any,
    args: argparse.Namespace,
) -> DiscoveredRobot | None:
    """启动时弹出与头显一致的局域网机器人自动发现选择窗口（支持双击连接、刷新扫描与手动输入 IP）。"""
    dlg = RobotDiscoveryDialog(args)
    if dlg.exec_() == QtWidgets.QDialog.Accepted and dlg.selected_robot is not None:
        return dlg.selected_robot
    return None
