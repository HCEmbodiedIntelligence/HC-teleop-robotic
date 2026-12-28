"""Regression tests for Jog panel resume/clear-arms TOCTOU and WebSocket disconnect safety."""
from __future__ import annotations

import importlib
import json
import sys
import threading
import types
from types import SimpleNamespace

from tools.jog.ws_bridge import WaistJogWsBridge


def _load_window_module_with_qt_stub():
    if "PyQt5" not in sys.modules:
        pyqt5 = types.ModuleType("PyQt5")
        qtcore = types.ModuleType("PyQt5.QtCore")
        qtgui = types.ModuleType("PyQt5.QtGui")
        qtwidgets = types.ModuleType("PyQt5.QtWidgets")

        class _DummySignal:
            def __init__(self, *args, **kwargs):
                pass

        qtcore.pyqtSignal = lambda *a, **kw: _DummySignal()
        qtcore.Qt = SimpleNamespace()
        qtcore.QTimer = type("QTimer", (), {})
        qtwidgets.QMainWindow = type("QMainWindow", (), {})
        qtwidgets.QMessageBox = SimpleNamespace(Yes=1, No=2, question=lambda *a, **kw: 1)
        pyqt5.QtCore = qtcore
        pyqt5.QtGui = qtgui
        pyqt5.QtWidgets = qtwidgets
        sys.modules["PyQt5"] = pyqt5
        sys.modules["PyQt5.QtCore"] = qtcore
        sys.modules["PyQt5.QtGui"] = qtgui
        sys.modules["PyQt5.QtWidgets"] = qtwidgets
    if "tools.jog.layout" not in sys.modules:
        layout_mod = types.ModuleType("tools.jog.layout")
        layout_mod.JogPanelLayout = type("JogPanelLayout", (), {})
        sys.modules["tools.jog.layout"] = layout_mod
    return importlib.import_module("tools.jog.window")


def test_ws_bridge_aborts_guard_on_disconnect_and_preserves_drag_disable():
    abort_calls = []

    class _FakeGuard:
        latched = False

        def abort(self):
            abort_calls.append(True)

    node = WaistJogWsBridge.__new__(WaistJogWsBridge)
    node.lock = threading.RLock()
    node._out_lock = threading.Lock()
    node.guard = _FakeGuard()
    node.ws_connected = True
    node._out_ws_connected = True
    node.remote_supports_ws_control = True
    node._latest_cmds = {}
    node._latest_order = []
    node._event_cmds = __import__("collections").deque(maxlen=64)
    node._wakeup_cb = None

    node._enqueue_latest("arm", {"op": "arm", "positions": [0.1]})
    node._enqueue_event({"op": "drag", "data": json.dumps({"left": True, "right": False})})
    node._enqueue_event({"op": "drag", "data": json.dumps({"left": False, "right": False})})
    node._enqueue_event({"op": "estop"})

    node.set_ws_connected(False)
    assert len(abort_calls) == 1

    # Enqueuing new motion while disconnected is dropped atomically under _out_lock
    node._enqueue_latest("arm", {"op": "arm", "positions": [0.2]})
    # Drag-disable while disconnected is still accepted
    node._enqueue_event({"op": "drag", "data": json.dumps({"left": False})})

    drained = node.drain_outbound_commands()
    ops = [c["op"] for c in drained]
    assert "arm" not in ops
    assert "estop" in ops
    drag_cmds = [json.loads(c["data"]) for c in drained if c["op"] == "drag"]
    assert all(all(v is False for v in payload.values()) for payload in drag_cmds)
    assert len(drag_cmds) == 2


def test_jog_window_rejects_resume_when_generation_changes_from_none_to_int(monkeypatch):
    window_mod = _load_window_module_with_qt_stub()
    messages = []
    http_calls = []

    http_client = SimpleNamespace(observed_safety_generation=None)

    def fake_question(*_args, **_kwargs):
        # Simulate a new E-Stop snapshot arriving while the modal confirmation dialog is open
        http_client.observed_safety_generation = 2
        return window_mod.QtWidgets.QMessageBox.Yes

    monkeypatch.setattr(window_mod.QtWidgets.QMessageBox, "question", fake_question)

    win = window_mod.WaistJogWindow.__new__(window_mod.WaistJogWindow)
    win.session = SimpleNamespace(
        http_client=http_client,
        profile=SimpleNamespace(display_name="X1"),
        robot_ip="127.0.0.1",
    )
    win._set_message = lambda msg, error=False: messages.append((msg, error))
    win._call_http_action = lambda *a, **kw: http_calls.append((a, kw))

    win._request_resume()
    assert http_calls == []
    assert any("新的急停事件" in m and err for m, err in messages)


def test_jog_window_clear_arm_errors_aborts_on_mid_dialog_estop_and_guards_finish_unlatch(monkeypatch):
    window_mod = _load_window_module_with_qt_stub()
    messages = []
    pub_calls = []
    http_client = SimpleNamespace(observed_safety_generation=1)

    def fake_question(*_args, **_kwargs):
        http_client.observed_safety_generation = 2
        return window_mod.QtWidgets.QMessageBox.Yes

    monkeypatch.setattr(window_mod.QtWidgets.QMessageBox, "question", fake_question)

    win = window_mod.WaistJogWindow.__new__(window_mod.WaistJogWindow)
    win._pending_action = None
    win._dds_control_connected = lambda: True
    win._set_message = lambda msg, error=False: messages.append((msg, error))
    win._stop_all_jogs = lambda: None
    win.ros_node = SimpleNamespace(
        lock=threading.Lock(),
        publish_clear_arm_errors=lambda payload: pub_calls.append(payload),
        guard=SimpleNamespace(latched=True, resume_accepted=lambda: (_ for _ in ()).throw(AssertionError("must not unlatch"))),
    )
    win.session = SimpleNamespace(
        http_client=http_client,
        profile=SimpleNamespace(display_name="X1"),
        robot_ip="127.0.0.1",
        drag_tracker=SimpleNamespace(clear_seq=0),
    )

    # 1. E-Stop firing while clear-arms dialog is open aborts before publishing clear or resuming
    win._request_clear_arm_errors("both")
    assert pub_calls == []
    assert any("新的急停事件" in m and err for m, err in messages)

    # 2. _finish_action for clear_arms with resume_accepted=False MUST NOT unlatch local guard
    ev = threading.Event()
    win._pending_action = ev
    win._finish_action((ev, "clear_arms", "清错完成", {"resume_accepted": False}, ""))
    assert win.ros_node.guard.latched is True
