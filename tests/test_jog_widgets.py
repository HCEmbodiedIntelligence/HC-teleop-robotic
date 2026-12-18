"""Offscreen widget tests with a fake bridge and no discovery or HTTP transport."""
import os
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5 import QtCore, QtWidgets
from tools.jog.dialog import RobotDiscoveryDialog
from tools.jog.safety import PanelInterlock
from tools.jog.session import JogSession
from tools.jog.window import WaistJogWindow
from tools.waist_jog_panel import ROBOT_WAIST_PROFILES, parse_args


@pytest.fixture
def app(monkeypatch, tmp_path):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    monkeypatch.setattr(QtCore.QTimer, "singleShot", lambda *args: None)
    monkeypatch.setenv("HC_WAIST_PRESETS_PATH", str(tmp_path / "waist_presets.json"))
    return app


def make_window(robot):
    profile = ROBOT_WAIST_PROFILES[robot]
    session = JogSession(parse_args([]), profile, "offline.invalid", profile.default_domain_id, Mock())
    guard = PanelInterlock(session.engine, session.hand_engine, session.chassis_engine)
    node = SimpleNamespace(lock=threading.RLock(), guard=guard, feedback_count=0,
                           hand_feedback_count=0, feedback_transport="", send_tick=Mock(),
                           publish_estop=Mock(), publish_base_command=Mock(), publish_drag_command=Mock())
    return WaistJogWindow(session, node)


@pytest.mark.parametrize("robot,count", [("x1", 17), ("x1l", 18)])
def test_discovery_and_window_without_transport(app, robot, count):
    dialog = RobotDiscoveryDialog(parse_args(["--robot", robot]))
    dialog._on_scan_done([])
    dialog.close()
    window = make_window(robot)
    assert window.tabs.count() == 4
    assert len(window._joint_widgets) == count
    assert len(window._hand_widgets) == len(window.session.hand_engine.specs)
    for tab in range(4):
        window.tabs.setCurrentIndex(tab)
        window._on_tick()
    window.ros_node.send_tick.reset_mock()
    window.close()
    window.ros_node.send_tick.assert_called_once()
    assert window.ros_node.guard.closed


def test_estop_is_latched_and_never_claims_device_stopped_after_timeout(app):
    win = make_window("x1l")
    win.session.http_client.emergency_stop.side_effect = TimeoutError("no acknowledgement")
    win._trigger_estop()
    assert win.ros_node.guard.latched
    win.ros_node.publish_estop.assert_called_once()
    until = time.monotonic() + 1
    while win._pending_action and time.monotonic() < until:
        app.processEvents()
    assert "未确认" in win.lbl_msg.text()
    assert "已切断" not in win.lbl_msg.text()
    win._call_http_action("start_model", "")
    win.session.http_client.intervention_action.assert_not_called()
    win.close()


def test_failed_jog_release_keeps_error_and_tab_switch_preserves_preset(app):
    win = make_window("x1l")
    win._start_jog("JGJ_Joint", 1)
    assert "未启动点动" in win.lbl_msg.text()
    win._stop_jog("JGJ_Joint")
    assert "未启动点动" in win.lbl_msg.text()

    now = time.monotonic()
    win.ros_node.guard.hardware(True, now)
    win.ros_node.guard.ownership(
        dict(
            state="AUTO",
            phase="grant",
            source="motion",
            session_id="s1",
            epoch=1,
            published_stamp_ns=100,
            controller_instance_id="robot",
        ),
        now,
    )
    fb = {n: 0.0 for n in win.session.engine.full_body_order}
    win.session.engine.update_feedback(fb, now, 100)

    win._start_home(include_arms=True)
    assert win.session.engine.homing_active
    win.tabs.setCurrentIndex(win._waist_tab_index)
    assert win.session.engine.homing_active, "tab switch cancelled active preset motion"

    def real_tick(dt):
        t = time.monotonic()
        win.ros_node.guard.refresh(t)
        win.session.engine.step(dt, t)

    win.ros_node.send_tick.side_effect = real_tick
    win._on_tick()
    assert "正在慢速运动到" in win.lbl_msg.text()

    win.ros_node.guard.ownership(
        dict(
            state="HOLD",
            phase="revoke",
            source="motion",
            session_id="s1",
            epoch=2,
            published_stamp_ns=200,
            controller_instance_id="robot",
        ),
        time.monotonic(),
    )
    win._on_tick()
    assert not win.session.engine.homing_active
    assert "正在慢速运动到" not in win.lbl_msg.text()
    win.close()


def test_beginner_guidance_badges_and_step_buttons_transition(app):
    win = make_window("x1l")
    win.ros_node.safety_stop_active = True
    now = time.monotonic()
    win.ros_node.guard.hardware(False, now)
    win.ros_node.guard.ownership(
        dict(
            state="OFF",
            phase="revoke",
            source="vr",
            session_id="",
            epoch=0,
            published_stamp_ns=100,
            controller_instance_id="robot",
        ),
        now,
    )
    win._on_tick()
    assert "安全锁定中" in win.lbl_hw.text()
    assert "待机中" in win.lbl_auth.text()
    assert "第 ① 步" in win.lbl_guide.text()
    assert "解除安全锁" in win.btn_resume.text()
    assert "请先解除安全锁" in win.btn_auto.text()

    # Step 1 done -> safety unlocked, ready for step 2
    now = time.monotonic()
    win.ros_node.safety_stop_active = False
    win.ros_node.guard.hardware(True, now)
    win._on_tick()
    assert "已允许" in win.lbl_hw.text()
    assert "第 ② 步" in win.lbl_guide.text()
    assert "已解除" in win.btn_resume.text()
    assert "开启面板控制 (AUTO)" in win.btn_auto.text()

    # Step 2 done -> AUTO granted
    now = time.monotonic()
    win.ros_node.guard.ownership(
        dict(
            state="AUTO",
            phase="grant",
            source="motion",
            session_id="s1",
            epoch=1,
            published_stamp_ns=200,
            controller_instance_id="robot",
        ),
        now,
    )
    win._on_tick()
    assert "面板控制中 (AUTO)" in win.lbl_auth.text()
    assert "已就绪" in win.lbl_guide.text()
    assert "面板控制已开启" in win.btn_auto.text()
    win.close()


def test_ws_only_without_dds_warns_and_blocks_jog(app):
    win = make_window("x1l")
    now = time.monotonic()
    win.ros_node.dds_control_connected = lambda: False
    win.ros_node.guard.hardware(True, now)
    win.ros_node.guard.ownership(
        dict(
            state="AUTO",
            phase="grant",
            source="motion",
            session_id="s1",
            epoch=1,
            published_stamp_ns=100,
            controller_instance_id="robot",
        ),
        now,
    )
    fb = {n: 0.0 for n in win.session.engine.full_body_order}
    win.session.engine.update_feedback(fb, now, 100)
    win._on_tick()
    assert "无DDS控制链路" in win.lbl_feedback.text()
    assert "控制链路未通" in win.lbl_guide.text()
    assert "已就绪" not in win.lbl_guide.text()

    win._start_jog("JGJ_Joint", 1)
    assert "未启动点动" in win.lbl_msg.text()
    assert "有线" in win.lbl_msg.text()
    assert not win.session.engine.active_directions
    win.close()


def test_discovery_dialog_switches_to_x1_even_when_cli_passed_x1l(app, monkeypatch):
    from tools.jog.discovery import DiscoveredRobot
    import tools.jog.dialog as dialog_mod

    dialog = RobotDiscoveryDialog(parse_args(["--robot", "x1l"]))
    assert dialog.combo_manual_robot.currentData() == ""

    x1 = DiscoveredRobot(
        robot_ip="192.168.8.7",
        profile_id="x1",
        raw_profile_id="x1",
        display_name="X1",
        domain_id=13,
        is_wired=True,
        hardware_ready=False,
        safety_stop_active=True,
    )
    dialog._on_scan_done([x1])
    dialog.table.selectRow(0)
    dialog.accept_selected()
    assert dialog.selected_robot is x1

    dialog2 = RobotDiscoveryDialog(parse_args(["--robot", "x1l"]))
    dialog2.edit_manual_ip.setText("192.168.8.7")
    monkeypatch.setattr(dialog_mod, "probe_robot_endpoint", lambda ip, http_port=7876, timeout=1.2: x1)
    dialog2.accept_manual()
    assert dialog2.selected_robot is x1
    dialog.close()
    dialog2.close()


def test_arm_fault_badges_and_clear_error_action(app, monkeypatch):
    import json

    win = make_window("x1")
    win.ros_node.dds_control_connected = lambda: True
    published_clears: list[str] = []
    win.ros_node.publish_clear_arm_errors = published_clears.append
    win.session.http_client.safety_resume.return_value = {"accepted": True}
    now = time.monotonic()

    fault_payload = {
        "supported": True,
        "robot_connected": True,
        "hw_control_mode": "impedance",
        "any_fault": True,
        "clear_seq": 0,
        "clear_ok": True,
        "clear_message": "",
        "left": {
            "control_enabled": False,
            "drag_enabled": False,
            "cur_state": 0,
            "state_label": "下伺服",
            "err_code": 0,
            "err_label": "",
            "has_error": False,
            "mode_ok": True,
        },
        "right": {
            "control_enabled": True,
            "drag_enabled": False,
            "cur_state": 100,
            "state_label": "故障报错",
            "err_code": 2,
            "err_label": "伺服故障 (ERR=2)",
            "has_error": True,
            "mode_ok": False,
        },
    }
    win.session.drag_tracker.update_status_json(json.dumps(fault_payload), now)
    win._on_tick()
    assert "伺服故障 (ERR=2)" in win.lbl_arms_diag.text()
    assert "立即清错并恢复" in win.btn_clear_arms.text()
    assert "伺服故障 (ERR=2)" in win.lbl_arms_fault_banner.text()
    assert "只读: 下伺服" in win._arm_diag_badges["left"].text()
    assert "报错: 伺服故障 (ERR=2)" in win._arm_diag_badges["right"].text()
    assert "机械臂报错" in win.lbl_guide.text()

    monkeypatch.setattr(QtWidgets.QMessageBox, "question", lambda *a, **kw: QtWidgets.QMessageBox.Yes)

    def fake_publish(raw: str) -> None:
        published_clears.append(raw)
        recovered = dict(fault_payload)
        recovered["any_fault"] = False
        recovered["clear_seq"] = 1
        recovered["clear_ok"] = True
        recovered["clear_message"] = "机械臂错误已清除并恢复就绪模式"
        recovered["right"] = {
            **fault_payload["right"],
            "cur_state": 3,
            "state_label": "关节阻抗",
            "err_code": 0,
            "err_label": "",
            "has_error": False,
            "mode_ok": True,
        }
        win.session.drag_tracker.update_status_json(json.dumps(recovered), time.monotonic())

    win.ros_node.publish_clear_arm_errors = fake_publish
    win._request_clear_arm_errors("right")
    until = time.monotonic() + 2.0
    while win._pending_action and time.monotonic() < until:
        app.processEvents()
        time.sleep(0.01)

    assert published_clears == ['{"side":"right"}']
    assert "已清除并恢复" in win.lbl_msg.text()
    win.ros_node.guard.hardware(True, time.monotonic())
    win._on_tick()
    assert "正常" in win.lbl_arms_diag.text()
    assert "正常: 关节阻抗" in win._arm_diag_badges["right"].text()
    win.close()


def test_per_robot_custom_waist_preset_capture_isolation_and_delete(app):
    win_x1 = make_window("x1")
    win_x1l = make_window("x1l")

    x1_btn_texts = [b.text() for b in win_x1._waist_preset_buttons]
    x1l_btn_texts = [b.text() for b in win_x1l._waist_preset_buttons]
    assert any("+0.7°/+9.2°/+30.3°" in t for t in x1_btn_texts)
    assert any("-8.9°/+8.9°/+32.1°/+0.1°" in t for t in x1l_btn_texts)
    assert not win_x1.btn_delete_waist_preset.isVisible()

    # Without feedback, capture is cleanly rejected
    assert win_x1._capture_current_waist_preset("无反馈测试") is False
    assert "无法记录当前腰部位置" in win_x1.lbl_msg.text()

    # Capture a custom X1 waist pose cleanly isolated from X1L
    now = time.monotonic()
    win_x1.ros_node.guard.hardware(True, now)
    win_x1.ros_node.guard.ownership(
        dict(
            state="AUTO",
            phase="grant",
            source="motion",
            session_id="s1",
            epoch=1,
            published_stamp_ns=100,
            controller_instance_id="robot",
        ),
        now,
    )
    win_x1.session.engine.update_feedback({"leg_1": 0.1, "leg_2": 0.2, "zhi": -0.3}, now, 100)
    assert win_x1._capture_current_waist_preset("X1自定义站姿") is True
    assert len(win_x1._waist_preset_buttons) == 2
    assert any("X1自定义站姿" in b.text() for b in win_x1._waist_preset_buttons)
    assert not win_x1.btn_delete_waist_preset.isHidden()

    # X1L window does not inherit X1 custom presets and retains its builtin X1L preset
    win_x1l_reloaded = make_window("x1l")
    assert len(win_x1l_reloaded._waist_preset_buttons) == 1
    assert "-8.9°/+8.9°/+32.1°/+0.1°" in win_x1l_reloaded._waist_preset_buttons[0].text()

    # Clicking the custom preset button starts 4 deg/s motion toward the captured joints
    win_x1.session.engine.update_feedback({"leg_1": 0.0, "leg_2": 0.0, "zhi": 0.0}, time.monotonic(), 101)
    win_x1._waist_preset_buttons[1].click()
    assert win_x1.session.engine.homing_active
    assert win_x1.session.engine.homing_goals_rad["zhi"] == pytest.approx(-0.3)

    # Deleting the custom preset leaves the X1 builtin recorded preset intact
    custom_id = next(p.preset_id for p in win_x1._loaded_waist_presets if not p.builtin)
    assert win_x1._delete_custom_waist_preset(custom_id) is True
    assert len(win_x1._waist_preset_buttons) == 1
    assert any("+0.7°/+9.2°/+30.3°" in b.text() for b in win_x1._waist_preset_buttons)
    assert not win_x1.btn_delete_waist_preset.isVisible()

    win_x1.close()
    win_x1l.close()
    win_x1l_reloaded.close()
