"""Pure jog-engine and authority tests. No DDS participant or network requests."""
import pytest
from tools.jog.safety import PanelInterlock, sample_positions
from tools.waist_jog_panel import ChassisJogEngine, DiscoveredRobot, resolve_target
import math
from types import SimpleNamespace
from unittest.mock import patch

from tools.waist_jog_panel import (
    ARM_JOINT_ORDER, ROBOT_WAIST_PROFILES, WaistJogEngine, HandJogEngine,
    MiddlewareHttpClient,
)

def waist_with_feedback(key):
    engine = WaistJogEngine(ROBOT_WAIST_PROFILES[key])
    engine.update_ownership('AUTO', 'motion')
    engine.hardware_ready = True
    feedback = {n: 0.0 for n in engine.joint_order}
    engine.update_feedback(feedback, 10.0)
    assert engine.feedback_fresh(10.01)
    assert not engine.feedback_fresh(11.0)
    return engine

def test_x1l_partial_waist_does_not_renew_whole_group():
    engine = waist_with_feedback('x1l')
    assert len(engine.joint_order) == 4
    engine.update_feedback({engine.joint_order[0]: 0.02}, 11.0)
    assert not engine.feedback_fresh(11.01), '1 of 4 joints refreshed the whole group'

def test_x1_partial_waist_does_not_renew_whole_group():
    engine = waist_with_feedback('x1')
    assert len(engine.joint_order) == 3
    engine.update_feedback({engine.joint_order[0]: 0.02}, 11.0)
    assert not engine.feedback_fresh(11.01), '1 of 3 joints refreshed the whole group'

def test_one_finger_does_not_renew_whole_hand():
    hand = HandJogEngine('adapters/robots/x1l/arm_teleop.yaml')
    order = hand.joint_order_by_side['left']
    assert len(order) > 1
    hand.update_feedback({n: 0.0 for n in order}, 10.0)
    assert hand.side_feedback_fresh('left', 10.01)
    assert not hand.side_feedback_fresh('left', 11.0)
    hand.update_feedback({order[0]: 0.05}, 11.0)
    assert not hand.side_feedback_fresh('left', 11.01), f'1 of {len(order)} joints refreshed the whole hand'

def test_full_body_homing_rechecks_arm_feedback():
    p = ROBOT_WAIST_PROFILES['x1l']
    engine = WaistJogEngine(p)
    engine.update_ownership('AUTO', 'motion')
    engine.hardware_ready = True
    fb = dict(p.recorded_waist_rad)
    fb.update({name: p.home_joints_rad[name] + math.radians(6.0) for name in ARM_JOINT_ORDER})
    engine.update_feedback(fb, 10.0)
    ok, _ = engine.start_homing(include_arms=True, now_monotonic=10.01)
    assert ok
    for frame in range(1, 41):
        t = 10.0 + frame * .02
        engine.update_feedback(dict(p.recorded_waist_rad), t)
        cmd = engine.step(.02, now_monotonic=t)
    assert not engine.arm_feedback_fresh(t)
    assert cmd is None or not set(cmd[0]).intersection(ARM_JOINT_ORDER), f'arm age 0.8s, engine still returned {len(cmd[0])} targets'

def test_auto_request_is_separate_from_estop_recovery():
    calls = []
    def fake_request(verb, path, data):
        calls.append(path)
        return {'accepted': True}
    client = SimpleNamespace(get_ownership=lambda: {'state': 'ESTOP'}, _request=fake_request)
    client.safety_resume = lambda: MiddlewareHttpClient.safety_resume(client)
    with patch('tools.jog.client.time.sleep'):
        MiddlewareHttpClient.intervention_action(client, 'start_model')
    assert not any(p.endswith(('/resume','/recover')) for p in calls), calls


def make_guard(profile_id="x1l"):
    engine = WaistJogEngine(ROBOT_WAIST_PROFILES[profile_id])
    return PanelInterlock(engine, HandJogEngine(engine.profile.teleop_relpath), ChassisJogEngine(), "robot")


def grant(stamp, **kw):
    return dict(dict(state="AUTO", phase="grant", source="motion", session_id="s",
                     epoch=1, published_stamp_ns=stamp, controller_instance_id="robot"), **kw)


@pytest.mark.parametrize("robot,axes,timeout", [("x1", 3, 2.0), ("x1l", 4, 0.5)])
def test_live_guard_needs_actual_hardware_and_motion_grant(robot, axes, timeout):
    gate = make_guard(robot)
    assert gate.hardware_timeout == timeout
    assert len(gate.engine.joint_order) == axes
    assert gate.ownership(grant(10, legacy_control={"feedback_ready": True}), 1.0)
    assert not gate.engine.hardware_ready
    assert not gate.refresh(1.0)
    gate.hardware(True, 1.1)
    assert gate.refresh(1.1)
    assert not gate.ownership(grant(9, state="HOLD"), 1.2)
    assert not gate.ownership(grant(11, controller_instance_id="other"), 1.2)
    assert not gate.refresh(1.51)
    gate.ownership(grant(12), 1.52)
    assert gate.refresh(1.52)
    gate.hardware(False, 1.53)
    assert not gate.refresh(1.53)
    gate.hardware(True, 1.54)
    gate.ownership(grant(13), 1.55 + timeout)
    assert not gate.refresh(1.55 + timeout)


@pytest.mark.parametrize("invalid", [
    {"source": "vr"}, {"phase": "revoke"}, {"session_id": ""}, {"state": "HOLD"},
])
def test_grant_fields_required(invalid):
    gate = make_guard()
    gate.hardware(True, 1.0)
    gate.ownership(grant(10, **invalid), 1.0)
    assert not gate.refresh(1.0)
    assert not gate.hands.can_output_commands()
    assert not gate.chassis.can_output_commands()


def test_epoch_change_and_emergency_stop_clear_targets_and_latch():
    gate = make_guard()
    gate.hardware(True, 1.0)
    gate.ownership(grant(10), 1.0)
    engine = gate.engine
    engine.update_feedback(dict.fromkeys(engine.joint_order, 0.0), 1.0)
    assert engine.press(engine.joint_order[0], 1, 1.01)[0]
    gate.ownership(grant(11, epoch=2), 1.02)
    assert engine.step(0.02, 1.02) is None
    assert not engine.latched_targets_rad
    gate.stop()
    gate.hardware(True, 1.2)
    gate.ownership(grant(12, epoch=2), 1.2)
    assert not gate.refresh(1.2)
    gate.resume_accepted()
    assert not gate.refresh(1.21)
    assert not gate.ownership(grant(12), 1.22)
    gate.hardware(True, 1.22)
    assert not gate.refresh(1.22)
    gate.ownership(grant(13, epoch=3), 1.23)
    assert gate.refresh(1.23)
    assert engine.step(0.02, 1.23) is None


def test_delayed_ws_and_invalid_axis_do_not_renew_or_replace_feedback():
    e = make_guard().engine
    name = e.joint_order[0]
    e.update_feedback(dict.fromkeys(e.joint_order, 0.0), 10.0, 100)
    assert not e.update_feedback({name: 1.0}, 10.04, 99)
    assert not e.update_feedback({name: 1.0}, 10.05, 100)
    assert e.measured_rad[name] == 0.0
    e.update_feedback({name: math.nan}, 10.06, 101)
    assert not e.feedback_fresh(10.07)
    assert not sample_positions([name, name], [1.0, 2.0])
    assert not sample_positions([name], [])


def test_stale_arm_cannot_begin_homing_or_emit_remaining_stop_burst():
    e = make_guard().engine
    e.update_ownership("AUTO", "motion")
    e.update_feedback(dict.fromkeys(e.full_body_order, 0.0), 10.0)
    assert e.press(ARM_JOINT_ORDER[0], 1, 10.01)[0]
    e.release_all()
    e.update_feedback(dict.fromkeys(e.joint_order, 0.0), 10.8)
    assert e.step(0.02, 10.8) is None
    assert not e.start_homing(include_arms=True, now_monotonic=10.8)[0]
    assert e.start_homing(include_arms=False, now_monotonic=10.8)[0]


def test_stale_hand_cancels_only_affected_side_and_does_not_resume():
    h = make_guard().hands
    h.update_ownership("AUTO")
    h.update_feedback(dict.fromkeys(h.specs, 0.0), 1.0)
    for side in ("left", "right"):
        assert h.start_hand_preset(side, "closed", 1.0)[0]
    h.update_feedback(dict.fromkeys(h.joint_order_by_side["right"], 0.0), 2.0)
    assert set(h.step(0.02, 2.0)) == {"right"}
    h.update_feedback(dict.fromkeys(h.specs, 0.0), 2.1)
    assert "left" not in h.step(0.02, 2.1)


def test_machine_and_domain_override_conflicts_are_rejected():
    remote = DiscoveredRobot("test.invalid", profile_id="x1", domain_id=13)
    assert resolve_target("", None, remote)[0].robot_id == "x1"
    for p, d, r in [("x1l", None, remote), ("x1", 0, remote), ("", None, None),
                    ("wrong", None, None)]:
        with pytest.raises(ValueError):
            resolve_target(p, d, r)


def test_disable_does_not_resume_output():
    calls = []
    client = SimpleNamespace(get_ownership=lambda: grant(1),
                             _request=lambda verb, path, payload: calls.append(path) or {})
    MiddlewareHttpClient.intervention_action(client, "disable")
    assert calls == ["/api/control/intervention/disable"]


def test_ws_telemetry_keeps_preset_and_held_jog_alive_past_half_second():
    import asyncio
    import json
    import threading
    import time as time_mod
    from tools.jog import telemetry as telemetry_mod
    from tools.jog.session import JogSession
    from tools.waist_jog_panel import parse_args

    profile = ROBOT_WAIST_PROFILES["x1l"]
    stamp_counter = [1_000_000_000]

    def get_ownership():
        stamp_counter[0] += 150_000_000
        return grant(stamp_counter[0])

    http_client = SimpleNamespace(
        scheme="http",
        _scheme="http",
        ssl_context=None,
        cookie_header=lambda: "",
        get_ownership=get_ownership,
    )
    args = parse_args(["--robot", "x1l", "--robot-ip", "192.168.8.10"])
    session = JogSession(args, profile, "192.168.8.10", 0, http_client, "robot")
    guard = PanelInterlock(session.engine, session.hand_engine, session.chassis_engine, "robot")
    lock = threading.RLock()
    emitted = []

    class FakeBridge:
        def __init__(self):
            self.lock = lock
            self.guard = guard

        def apply_ownership_dict(self, data):
            with self.lock:
                self.guard.ownership(data, time_mod.monotonic())

        def ingest_hardware_ready(self, ready):
            with self.lock:
                self.guard.hardware(bool(ready), time_mod.monotonic())

        def ingest_feedback_sample(self, positions, stamp_ns, transport):
            with self.lock:
                session.engine.update_feedback(positions, time_mod.monotonic(), stamp_ns)

        def ingest_hand_feedback_sample(self, positions, stamp_ns):
            with self.lock:
                session.hand_engine.update_feedback(positions, time_mod.monotonic(), stamp_ns)

        def ingest_base_status_raw(self, raw):
            with self.lock:
                session.chassis_engine.update_status_json(raw, time_mod.monotonic())

        def send_tick(self, dt):
            with self.lock:
                now = time_mod.monotonic()
                self.guard.refresh(now)
                cmd = session.engine.step(dt, now)
                if cmd is not None:
                    emitted.append(cmd)

    class FakeWs:
        def __init__(self, bg_stop):
            self._bg_stop = bg_stop
            self._seq = 0

        async def __aenter__(self):
            return self

        async def __aexit__(self, *exc):
            return False

        async def receive(self):
            await asyncio.sleep(0.05)
            if self._bg_stop.is_set():
                return SimpleNamespace(type=telemetry_mod.aiohttp.WSMsgType.CLOSED, data="")
            self._seq += 1
            if self._seq % 2 == 1:
                pkt = {
                    "kind": "ros_message",
                    "topic": "/status/hardware/ready",
                    "payload": {"data": True},
                }
            else:
                sec, nsec = divmod(2_000_000_000 + self._seq * 50_000_000, 1_000_000_000)
                joints = list(session.engine.full_body_order)
                vals = [session.profile.home_joints_rad[n] for n in joints]
                pkt = {
                    "kind": "ros_message",
                    "topic": "/observation/joint_states",
                    "payload": {
                        "header": {"stamp": {"sec": sec, "nanosec": nsec}},
                        "name": joints,
                        "position": vals,
                    },
                }
            return SimpleNamespace(type=telemetry_mod.aiohttp.WSMsgType.TEXT, data=json.dumps(pkt))

    class FakeClientSession:
        def __init__(self, bg_stop):
            self._bg_stop = bg_stop

        async def __aenter__(self):
            return self

        async def __aexit__(self, *exc):
            return False

        def ws_connect(self, *a, **kw):
            return FakeWs(self._bg_stop)

    bridge = FakeBridge()
    bg_stop = threading.Event()
    with patch.object(telemetry_mod.aiohttp, "ClientSession", lambda: FakeClientSession(bg_stop)):
        worker = threading.Thread(
            target=telemetry_mod.ws_telemetry_worker,
            args=(session, bridge, bg_stop),
            daemon=True,
        )
        worker.start()
        try:
            bridge.ingest_hardware_ready(True)
            deadline = time_mod.monotonic() + 1.0
            while time_mod.monotonic() < deadline:
                with bridge.lock:
                    now = time_mod.monotonic()
                    if bridge.guard.refresh(now) and session.engine.feedback_fresh(now):
                        break
                time_mod.sleep(0.02)

            with bridge.lock:
                ok, reason = session.engine.start_recorded_waist(now_monotonic=time_mod.monotonic())
            assert ok, reason

            for _ in range(40):  # 0.8s > 0.5s lease
                time_mod.sleep(0.02)
                bridge.send_tick(0.02)
            assert session.engine.homing_active, "preset aborted prematurely under WS/HTTP telemetry"
            assert len(emitted) >= 35

            with bridge.lock:
                ok, reason = session.engine.press("JGJ_Joint", 1, time_mod.monotonic())
            assert ok, reason
            emitted.clear()
            for _ in range(40):  # 0.8s > 0.5s lease
                time_mod.sleep(0.02)
                bridge.send_tick(0.02)
            assert session.engine.active_directions == {"JGJ_Joint": 1}, "held jog aborted prematurely"
            assert len(emitted) >= 35
        finally:
            bg_stop.set()
            worker.join(timeout=1.0)


def test_format_middleware_error_hides_raw_http_codes_and_explains_next_steps():
    from tools.jog.client import format_middleware_error

    msg_401 = format_middleware_error(401, "Unauthorized")
    assert "401" not in msg_401 and "密码" in msg_401

    msg_403 = format_middleware_error(403, "Forbidden")
    assert "403" not in msg_403 and "拒绝" in msg_403

    msg_lock = format_middleware_error(
        409,
        "feedback or control participants are not ready",
        safety={"safety_stop_active": True, "hardware_ready": False, "missing_peers": []},
    )
    assert "409" not in msg_lock
    assert "安全锁定" in msg_lock and "解除安全锁" in msg_lock

    msg_peers = format_middleware_error(
        409,
        "feedback or control participants are not ready",
        safety={"safety_stop_active": False, "hardware_ready": False, "missing_peers": ["solver"]},
    )
    assert "409" not in msg_peers and "solver" in msg_peers

    msg_hw = format_middleware_error(
        409,
        "feedback or control participants are not ready",
        safety={"safety_stop_active": False, "hardware_ready": False, "missing_peers": []},
    )
    assert "409" not in msg_hw and "硬件驱动" in msg_hw

    msg_jitter = format_middleware_error(409, "feedback or control participants are not ready")
    assert "409" not in msg_jitter and "静止" in msg_jitter

    msg_503 = format_middleware_error(503, "control service is required")
    assert "503" not in msg_503 and "尚未启动" in msg_503


def test_intervention_action_short_circuits_when_safety_locked_and_never_resumes():
    from tools.jog.client import MiddlewareHttpError

    calls = []

    def fake_request(verb, path, payload=None, timeout=2.5):
        calls.append(path)
        raise MiddlewareHttpError(
            409,
            "feedback or control participants are not ready",
            "placeholder",
        )

    client = SimpleNamespace(
        get_ownership=lambda: {"state": "OFF", "session_id": "", "epoch": 0},
        get_safety_snapshot=lambda: {
            "safety_stop_active": True,
            "hardware_ready": False,
            "missing_peers": [],
        },
        _request=fake_request,
    )
    with pytest.raises(RuntimeError) as exc_info:
        MiddlewareHttpClient.intervention_action(client, "start_model")
    assert len(calls) == 1
    assert not any(p.endswith(("/resume", "/recover")) for p in calls)
    assert "解除安全锁" in str(exc_info.value)


def test_discovered_robot_badges_distinguish_safety_lock_vs_driver_not_ready():
    locked = DiscoveredRobot("192.168.8.10", hardware_ready=False, safety_stop_active=True, ownership_state="OFF")
    assert locked.hw_badge == "安全锁定(待解除)"
    assert locked.control_badge == "待机(VR模式)"

    driver_down = DiscoveredRobot("192.168.8.10", hardware_ready=False, safety_stop_active=False, ownership_state="AUTO")
    assert driver_down.hw_badge == "驱动未就绪"
    assert driver_down.control_badge == "面板控制中(AUTO)"

    ready = DiscoveredRobot("192.168.8.10", hardware_ready=True, safety_stop_active=False)
    assert ready.hw_badge == "可控制"


def test_middleware_http_client_bypasses_system_proxy(monkeypatch):
    import urllib.request

    monkeypatch.setenv("http_proxy", "http://127.0.0.1:7890")
    monkeypatch.setenv("https_proxy", "http://127.0.0.1:7890")
    client = MiddlewareHttpClient("192.168.8.10", 7876)
    active_proxies = [
        h for h in client._opener.handlers
        if isinstance(h, urllib.request.ProxyHandler) and h.proxies
    ]
    assert active_proxies == []
    assert [type(h) for h in client._opener.handle_open["http"]] == [urllib.request.HTTPHandler]
    assert [type(h) for h in client._opener.handle_open["https"]] == [urllib.request.HTTPSHandler]
