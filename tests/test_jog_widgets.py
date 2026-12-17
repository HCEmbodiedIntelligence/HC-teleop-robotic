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
