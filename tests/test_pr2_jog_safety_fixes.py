"""Regression tests for Jog panel resume/clear-arms TOCTOU and WebSocket disconnect safety."""
from __future__ import annotations

import asyncio
from collections import deque
import importlib
import json
import sys
import threading
import time
import types
from types import SimpleNamespace
from unittest.mock import patch

from tools.jog.chassis import ArmDragStateTracker
from tools.jog.client import MiddlewareHttpClient
from tools.jog.profiles import ROBOT_WAIST_PROFILES
from tools.jog.session import JogSession
from tools.jog import telemetry as telemetry_mod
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


def _make_stub_ws_bridge(guard=None) -> WaistJogWsBridge:
    node = WaistJogWsBridge.__new__(WaistJogWsBridge)
    node.lock = threading.RLock()
    node._out_lock = threading.Lock()
    node.guard = guard or SimpleNamespace(latched=False, generation=("robot", "s1", 1), abort=lambda: None)
    node.ws_connected = True
    node._out_ws_connected = True
    node.remote_supports_ws_control = True
    node.published_frames = 0
    node.published_hand_frames = 0
    node.published_base_frames = 0
    node._latest_cmds = {}
    node._latest_order = []
    node._event_cmds = deque(maxlen=64)
    node._wakeup_cb = None
    return node


def test_ws_bridge_aborts_guard_on_disconnect_and_preserves_real_drag_disable():
    abort_calls = []

    class _FakeGuard:
        latched = False
        generation = ("robot", "sess-1", 4)

        def abort(self):
            abort_calls.append(True)

    node = _make_stub_ws_bridge(guard=_FakeGuard())

    # Queue motion, real drag enable/disable payloads, mode-only drag payload, and estop while connected
    node._enqueue_latest("arm", {"op": "arm", "positions": [0.1]})
    node.publish_drag_command(ArmDragStateTracker.build_command_json(both=True))
    node.publish_drag_command(ArmDragStateTracker.build_command_json(left=True, right=False))
    node.publish_drag_command('{"mode":1}')
    node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
    node.publish_drag_command(ArmDragStateTracker.build_command_json(left=False))
    node.publish_estop()

    node.set_ws_connected(False)
    assert len(abort_calls) == 1

    # Enqueuing new motion or drag-enable while disconnected is dropped atomically under _out_lock
    node._enqueue_latest("arm", {"op": "arm", "positions": [0.2]})
    node.publish_drag_command(ArmDragStateTracker.build_command_json(both=True))
    node.publish_drag_command('{"mode":1}')
    # Real drag-disable payload while disconnected is still accepted
    node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
    node.publish_drag_command(ArmDragStateTracker.build_command_json(right=False))

    drained = node.drain_outbound_commands()
    ops = [c["op"] for c in drained]
    assert "arm" not in ops
    assert "estop" in ops
    drag_payloads = [json.loads(c["cmd_json"]) for c in drained if c["op"] == "drag"]
    assert drag_payloads == [
        {"mode": 1, "both": False},
        {"mode": 1, "left": False},
        {"mode": 1, "both": False},
        {"mode": 1, "right": False},
    ]

    # Direct verification of _is_safety_stop_cmd edge cases
    assert WaistJogWsBridge._is_safety_stop_cmd(
        {"op": "drag", "cmd_json": ArmDragStateTracker.build_command_json(both=False)}
    ) is True
    assert WaistJogWsBridge._is_safety_stop_cmd(
        {"op": "drag", "cmd_json": ArmDragStateTracker.build_command_json(both=True)}
    ) is False
    assert WaistJogWsBridge._is_safety_stop_cmd({"op": "drag", "cmd_json": '{"mode":1}'}) is False
    assert WaistJogWsBridge._is_safety_stop_cmd(
        {"op": "drag", "cmd_json": '{"mode":1,"both":false,"unexpected":1}'}
    ) is False


def test_http_client_safety_resume_does_not_substitute_live_generation_on_explicit_none():
    sent: list[tuple[str, str, dict]] = []
    client = MiddlewareHttpClient("127.0.0.1", 7876)
    client.observe_safety_generation(9)
    client._request = lambda method, path, payload=None, timeout=2.5: (
        sent.append((method, path, dict(payload or {}))) or {"accepted": True}
    )

    # Explicit None must NOT fall back to live _observed_safety_generation (9)
    client.safety_resume(safety_generation=None)
    assert sent[-1] == ("POST", "/api/safety/resume", {"reason": "waist_jog_panel_resume"})

    # Omitting kwarg keeps backward compatibility by using _observed_safety_generation
    client.safety_resume()
    assert sent[-1] == (
        "POST",
        "/api/safety/resume",
        {"reason": "waist_jog_panel_resume", "safety_generation": 9},
    )

    # Explicit integer generation overrides live value
    client.safety_resume(safety_generation=4)
    assert sent[-1] == (
        "POST",
        "/api/safety/resume",
        {"reason": "waist_jog_panel_resume", "safety_generation": 4},
    )


def test_jog_window_refuses_unfenced_resume_when_generation_is_none(monkeypatch):
    window_mod = _load_window_module_with_qt_stub()
    messages = []
    http_calls = []
    question_calls = []

    http_client = SimpleNamespace(
        observed_safety_generation=None,
        get_safety_snapshot=lambda: (_ for _ in ()).throw(RuntimeError("unreachable")),
    )

    def fake_question(*_args, **_kwargs):
        question_calls.append(True)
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
    assert question_calls == []
    assert http_calls == []
    assert any("尚未同步中间件安全状态代次" in m and err for m, err in messages)


def test_jog_window_syncs_generation_and_rejects_mid_dialog_estop(monkeypatch):
    window_mod = _load_window_module_with_qt_stub()
    messages = []
    http_calls = []

    http_client = MiddlewareHttpClient("127.0.0.1", 7876)

    def fake_snapshot():
        http_client.observe_safety_generation(1)
        return {"safety_generation": 1, "safety_stop_active": True}

    http_client.get_safety_snapshot = fake_snapshot

    def fake_question_with_estop(*_args, **_kwargs):
        # Simulate a new E-Stop (1 -> 2) arriving while the modal confirmation dialog is open
        http_client.observe_safety_generation(2)
        return window_mod.QtWidgets.QMessageBox.Yes

    monkeypatch.setattr(window_mod.QtWidgets.QMessageBox, "question", fake_question_with_estop)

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

    # When no E-Stop occurs during confirmation, resume passes explicit generation=2
    messages.clear()
    monkeypatch.setattr(
        window_mod.QtWidgets.QMessageBox,
        "question",
        lambda *_a, **_kw: window_mod.QtWidgets.QMessageBox.Yes,
    )
    win._request_resume()
    assert len(http_calls) == 1
    args, kwargs = http_calls[0]
    assert args[0] == "resume"
    assert kwargs["observed_safety_generation"] == 2
    assert kwargs["use_explicit_safety_generation"] is True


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


def test_jog_window_clear_arm_errors_rechecks_state_post_dialog_and_skips_unfenced_resume(monkeypatch):
    window_mod = _load_window_module_with_qt_stub()
    messages = []
    pub_calls = []
    resume_calls = []
    emitted = []
    done = threading.Event()

    http_client = SimpleNamespace(
        observed_safety_generation=None,
        safety_resume=lambda **kw: resume_calls.append(kw) or {"accepted": True},
    )

    win = window_mod.WaistJogWindow.__new__(window_mod.WaistJogWindow)
    win._pending_action = None
    dds_state = {"connected": True}
    win._dds_control_connected = lambda: dds_state["connected"]
    win._dds_missing_message = lambda prefix: f"{prefix}: disconnected"
    win._set_message = lambda msg, error=False: messages.append((msg, error))
    win._stop_all_jogs = lambda: None
    win.action_finished = SimpleNamespace(emit=lambda payload: (emitted.append(payload), done.set()))

    tracker = SimpleNamespace(clear_seq=0, clear_ok=True, clear_message="机械臂清错完成")
    win.ros_node = SimpleNamespace(
        lock=threading.Lock(),
        guard=SimpleNamespace(latched=True),
        safety_stop_active=True,
        publish_clear_arm_errors=lambda payload: (
            pub_calls.append(payload),
            setattr(tracker, "clear_seq", 1),
        ),
    )
    win.session = SimpleNamespace(
        http_client=http_client,
        profile=SimpleNamespace(display_name="X1"),
        robot_ip="127.0.0.1",
        drag_tracker=tracker,
        engine=SimpleNamespace(hardware_ready=False),
    )

    # 1. If DDS disconnects while dialog is open, abort after Yes without publishing
    def disconnect_during_dialog(*_a, **_kw):
        dds_state["connected"] = False
        return window_mod.QtWidgets.QMessageBox.Yes

    monkeypatch.setattr(window_mod.QtWidgets.QMessageBox, "question", disconnect_during_dialog)
    win._request_clear_arm_errors("both")
    assert pub_calls == []
    assert any("disconnected" in m and err for m, err in messages)

    # 2. If another pending action starts while dialog is open, abort after Yes
    dds_state["connected"] = True
    messages.clear()

    def pending_during_dialog(*_a, **_kw):
        win._pending_action = threading.Event()
        return window_mod.QtWidgets.QMessageBox.Yes

    monkeypatch.setattr(window_mod.QtWidgets.QMessageBox, "question", pending_during_dialog)
    win._request_clear_arm_errors("both")
    assert pub_calls == []
    assert any("上一请求尚未结束" in m and err for m, err in messages)

    # 3. With observed_safety_generation=None, clear_arms clears hardware but NEVER calls unfenced safety_resume
    win._pending_action = None
    messages.clear()
    monkeypatch.setattr(
        window_mod.QtWidgets.QMessageBox,
        "question",
        lambda *_a, **_kw: window_mod.QtWidgets.QMessageBox.Yes,
    )
    win._request_clear_arm_errors("right")
    assert done.wait(timeout=2.0)
    assert pub_calls == ['{"side":"right"}']
    assert resume_calls == []
    _, action, ok_msg, result, error = emitted[0]
    assert action == "clear_arms"
    assert error == ""
    assert result == {"resume_accepted": False}
    assert "未同步安全代次" in ok_msg


def test_ws_bridge_set_ws_wakeup_preserves_latest_cmds_and_triggers_when_pending():
    node = _make_stub_ws_bridge()
    node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
    node._enqueue_latest("joints", {"op": "joints", "positions": [0.25]})

    woke = []
    node.set_ws_wakeup(lambda: woke.append(True))
    assert woke == [True]
    drained = node.drain_outbound_commands()
    assert [c["op"] for c in drained] == ["drag", "joints"]

    # Clearing wakeup with cb=None drops latest motion cmds and non-stop events, keeps stops
    node._enqueue_latest("joints", {"op": "joints", "positions": [0.5]})
    node.publish_drag_command(ArmDragStateTracker.build_command_json(both=True))
    node.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
    node.set_ws_wakeup(None)
    drained_after = node.drain_outbound_commands()
    assert [c["op"] for c in drained_after] == ["drag"]
    assert json.loads(drained_after[0]["cmd_json"]) == {"mode": 1, "both": False}


def test_ws_bridge_requeue_safety_stop_commands_preserves_order_and_drops_motion():
    node = _make_stub_ws_bridge()
    node.publish_drag_command(ArmDragStateTracker.build_command_json(left=False))

    unsent_tail = [
        {"op": "estop"},
        {"op": "joints", "positions": [0.1]},
        {"op": "base_stop"},
        {"op": "drag", "cmd_json": ArmDragStateTracker.build_command_json(both=True)},
        {"op": "drag", "cmd_json": ArmDragStateTracker.build_command_json(both=False)},
    ]
    node.requeue_safety_stop_commands(unsent_tail)

    drained = node.drain_outbound_commands()
    assert drained == [
        {"op": "estop"},
        {"op": "base_stop"},
        {"op": "drag", "cmd_json": '{"mode":1,"both":false}'},
        {"op": "drag", "cmd_json": '{"mode":1,"left":false}', "session_id": "s1", "epoch": 1},
    ]


def test_ws_telemetry_safety_stop_updates_generation_and_recovers_mid_batch_send_failure():
    profile = ROBOT_WAIST_PROFILES["x1"]
    args = SimpleNamespace(http_port=7876, speed_deg_s=None)
    http_client = MiddlewareHttpClient("192.168.8.10", 7876)
    http_client._scheme = "http"
    http_client.get_ownership = lambda: (_ for _ in ()).throw(RuntimeError("skip poll"))
    http_client.get_safety_snapshot = lambda: None
    session = JogSession(args, profile, "192.168.8.10", 13, http_client, "robot-x1")
    bridge = WaistJogWsBridge(session)

    lifecycle: list[str] = []
    orig_set_conn = bridge.set_ws_connected
    orig_set_wake = bridge.set_ws_wakeup

    def tracked_set_conn(flag: bool) -> None:
        lifecycle.append(f"conn:{flag}")
        orig_set_conn(flag)

    def tracked_set_wake(cb) -> None:
        lifecycle.append(f"wake:{cb is not None}")
        orig_set_wake(cb)

    bridge.set_ws_connected = tracked_set_conn
    bridge.set_ws_wakeup = tracked_set_wake

    # Pre-queue 3 safety-stop commands (estop is urgent -> front, followed by base_stop and drag disable)
    bridge.publish_base_command(0.0, 0.0, 0.0)
    bridge.publish_drag_command(ArmDragStateTracker.build_command_json(both=False))
    bridge.publish_estop()

    sent_by_attempt: list[list[dict]] = []
    attempt_idx = {"n": 0}
    second_done = threading.Event()

    class FakeWs:
        def __init__(self, attempt: int):
            self._attempt = attempt
            self._sent: list[dict] = []
            sent_by_attempt.append(self._sent)
            self._delivered_safety_stop = False

        async def __aenter__(self):
            return self

        async def __aexit__(self, *exc):
            return False

        async def send_json(self, pkt: dict):
            payload = pkt["payload"]
            # Fail on the 2nd command in attempt 1 so cmds[1:] must be re-queued!
            if self._attempt == 1 and len(self._sent) == 1:
                raise ConnectionResetError("socket dropped mid-batch")
            self._sent.append(payload)
            if self._attempt == 2 and len(self._sent) >= 2:
                second_done.set()

        async def receive(self):
            if self._attempt == 2 and not self._delivered_safety_stop:
                self._delivered_safety_stop = True
                return SimpleNamespace(
                    type=telemetry_mod.aiohttp.WSMsgType.TEXT,
                    data=json.dumps(
                        {
                            "kind": "safety_stop",
                            "payload": {"reason": "panel_estop", "safety_generation": 7},
                        }
                    ),
                )
            await asyncio.sleep(0.03)
            return SimpleNamespace(type=telemetry_mod.aiohttp.WSMsgType.TEXT, data="{}")

    class FakeClientSession:
        async def __aenter__(self):
            return self

        async def __aexit__(self, *exc):
            return False

        def ws_connect(self, *a, **kw):
            attempt_idx["n"] += 1
            return FakeWs(attempt_idx["n"])

    bg_stop = threading.Event()
    with patch.object(telemetry_mod.aiohttp, "ClientSession", FakeClientSession):
        worker = threading.Thread(
            target=telemetry_mod.ws_telemetry_worker,
            args=(session, bridge, bg_stop),
            daemon=True,
        )
        worker.start()
        try:
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                if second_done.is_set() and http_client.observed_safety_generation == 7:
                    break
                time.sleep(0.02)
            assert second_done.is_set(), f"sent_by_attempt={sent_by_attempt}"
            assert http_client.observed_safety_generation == 7
            assert bridge.safety_stop_active is True
        finally:
            bg_stop.set()
            worker.join(timeout=2.0)

    # First connection sent estop, failed on base_stop; second connection received base_stop + drag disable!
    assert [c["op"] for c in sent_by_attempt[0]] == ["estop"]
    assert [c["op"] for c in sent_by_attempt[1][:2]] == ["base_stop", "drag"]
    assert json.loads(sent_by_attempt[1][1]["cmd_json"]) == {"mode": 1, "both": False}

    # Verify connect order (wake:True BEFORE conn:True) and disconnect order (conn:False BEFORE wake:False)
    assert lifecycle[:4] == ["wake:True", "conn:True", "conn:False", "wake:False"]
