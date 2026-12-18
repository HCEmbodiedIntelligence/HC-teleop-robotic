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
def app(monkeypatch):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    monkeypatch.setattr(QtCore.QTimer, "singleShot", lambda *args: None)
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
