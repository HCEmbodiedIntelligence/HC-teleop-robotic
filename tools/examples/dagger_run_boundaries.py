#!/usr/bin/env python3
"""统一子命令/套件方式运行 DAgger 仿真边界测试，避免多个 VR 模拟器同时发包。"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import math
import os
from pathlib import Path
import statistics
import sys
import time
import urllib.error
import urllib.request
import uuid

from dagger_sim_common import ROOT, Sim, TimingSim, WireSim, input_fault, recover, run_suite


# ---- body_base ----
def _ordinary(s):
    s.neutral()
    s.request("/api/teleop/source", {"source": "vr"})
    s.request("/api/safety/resume", {})
    time.sleep(0.5)


def _translation(axis):
    def test(s):
        _ordinary(s)
        before = s.base.copy()
        s.set_vr(left_axis=axis)
        time.sleep(0.7)
        moved = math.dist(before[:2], s.base[:2])
        assert moved > 0.04, f"base did not translate: {moved}"
        s.set_vr(left_axis=[0.0, 0.0])
        time.sleep(0.25)
        start = time.monotonic()
        held = s.joints.copy()
        base = s.base.copy()
        time.sleep(0.4)
        s.static(start, held, names=[n for n in held if "waist" in n or "head" in n], base=base)
        return dict(displacement_m=moved, stopped_on_release=True)

    return test


def _head_body(s):
    _ordinary(s)
    before = s.joints.copy()
    s.set_vr(left_grip=1.0)
    time.sleep(0.2)
    s.set_vr(head=[0.0, 1.34, 0.0, math.sin(0.15 / 2), 0.0, 0.0, math.cos(0.15 / 2)])
    time.sleep(1.6)
    delta = max(abs(s.joints[n] - before[n]) for n in before if n.startswith("waist_"))
    assert delta > 0.015, f"waist did not follow head: {delta}"
    assert max(abs(s.joints[n] - before[n]) for n in before if n.startswith("head_")) < 1e-6, "disabled neck tracking moved"
    s.set_vr(left_grip=0.0)
    time.sleep(0.3)
    start = time.monotonic()
    held = s.joints.copy()
    base = s.base.copy()
    s.set_vr(head=[0.2, 1.7, 0.2, 0.0, 0.4, 0.0, math.sqrt(0.84)])
    time.sleep(0.6)
    s.static(start, held, names=[n for n in held if n.startswith(("waist_", "head_"))], base=base)
    return dict(waist_max_delta_rad=delta, release_holds=True, neck_tracking_disabled=True)


def _head_base(s):
    _ordinary(s)
    before = s.base.copy()
    s.set_vr(left_grip=1.0)
    time.sleep(0.2)
    s.set_vr(head=[0.15, 1.5, 0.15, 0.0, math.sin(0.3 / 2), 0.0, math.cos(0.3 / 2)])
    time.sleep(1.4)
    translation = math.dist(before[:2], s.base[:2])
    rotation = max(abs(a - b) for a, b in zip(before[3:], s.base[3:]))
    assert translation > 0.04 and rotation > 0.03, (translation, rotation)
    s.set_vr(left_grip=0.0)
    time.sleep(0.2)
    start = time.monotonic()
    base = s.base.copy()
    joints = s.joints.copy()
    time.sleep(0.4)
    s.static(start, joints, names=[n for n in joints if n.startswith(("waist_", "head_"))], base=base)
    return dict(translation_m=translation, quaternion_delta=rotation)


def _dagger_holds(state):
    def test(s):
        s.program_start()
        s.session(auto=state != "HOLD")
        if state == "MANUAL":
            s.manual()
        time.sleep(0.2)
        before = s.joints.copy()
        base = s.base.copy()
        start = time.monotonic()
        s.set_vr(left_grip=1.0, left_axis=[1.0, 1.0], right_axis=[1.0, 1.0], head=[0.3, 1.2, 0.3, 0.2, 0.3, 0.0, math.sqrt(0.87)])
        time.sleep(1.0)
        s.state(state)
        passive = [n for n in before if not n.startswith(("left_joint_", "right_joint_"))]
        s.static(start, before, names=passive, base=base)
        commands = s.window(start, "base_command")
        assert all(max(map(abs, r["values"]), default=0) < 1e-8 for r in commands), "nonzero base command leaked"
        return dict(passive_joints=len(passive), base_held=True, nonzero_base_commands=0)

    return test


# ---- command ----
def _invalid_command(kind):
    def test(s):
        from sensor_msgs.msg import JointState

        s.session()
        spec = s.info["groups"]["left_arm"]
        before = s.joints.copy()
        base = s.base.copy()
        start = time.monotonic()
        model_names = {j["public_name"]: j.get("model_name", "model_" + j["public_name"]) for j in s.info["joints"]}
        for _ in range(45):
            names = spec["joint_names"].copy()
            positions = [before[n] for n in names]
            positions[3] += 0.25
            message = JointState(name=names, position=positions)
            message.header.stamp = s.node.get_clock().now().to_msg()
            if kind == "stale":
                message.header.stamp.sec -= 2
            elif kind == "future":
                message.header.stamp.sec += 2
            elif kind == "zero_stamp":
                message.header.stamp.sec = message.header.stamp.nanosec = 0
            elif kind == "duplicate_name":
                message.name[-1] = message.name[0]
            elif kind == "missing_name":
                message.name = []
            elif kind == "wrong_length":
                message.position = positions[:-1]
            elif kind == "wrong_group":
                message.name = s.info["groups"]["right_arm"]["joint_names"]
            elif kind == "model_names":
                message.name = [model_names[name] for name in names]
            elif kind == "passive_axis":
                message.name.append("waist_joint_1")
                message.position.append(before.get("waist_joint_1", 0.0) + 0.2)
            elif kind == "nan":
                message.position[3] = math.nan
            elif kind == "infinity":
                message.position[3] = math.inf
            elif kind == "over_limit":
                message.position[3] = spec["limits"][3]["upper"] + 0.5
            s.publish(spec["endpoints"]["servo_j"], message)
            time.sleep(0.01)
        time.sleep(0.1)
        s.static(start, before, base=base)
        return dict(invalid_messages=45, final_outputs=len(s.window(start, "output")))

    return test


def _api_bypass(s):
    s.session()
    s.request("/api/teleop/source", {"source": "exoskeleton"}, expected=409)
    s.request("/api/teleop/home", {}, expected=409)
    for topic, typ, data in [
        ("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [1.0, 1.0, 1.0]}),
        ("/control/hardware/enabled", "std_msgs/msg/Bool", {"data": True}),
    ]:
        answer = s.request("/api/ros/publish", dict(topic=topic, type=typ, data=data), expected=429)
        assert answer["accepted"] is False
    current = s.request("/api/control/ownership")
    s.request(
        "/api/control/intervention/hold",
        dict(request_id=uuid.uuid4().hex, session_id=current["session_id"], expected_epoch=current["epoch"] - 1),
        expected=409,
    )
    assert s.owner["state"] == "AUTO"


def _stale_generation(s):
    from sensor_msgs.msg import JointState

    s.session()
    s.manual()
    candidate = next(r for r in reversed(s.rows) if r["kind"] == "candidate")
    old = candidate["frame_id"]
    s.set_vr(grip=0.0)
    s.state("AUTO")
    time.sleep(0.2)
    before = s.joints.copy()
    start = time.monotonic()
    for _ in range(40):
        message = JointState(name=candidate["names"], position=[v + 0.2 for v in candidate["positions"]])
        message.header.stamp = s.node.get_clock().now().to_msg()
        message.header.frame_id = old
        s.publish("/internal/control/joint_targets", message)
        time.sleep(0.01)
    s.static(start, before)
    assert not s.window(start, "output"), "old authority leaked to final output"


# ---- fault ----
def _pause_release(s):
    s.program_start()
    s.session()
    s.action("hold")
    s.state("HOLD")
    s.manual()
    s.set_vr(grip=0.0)
    s.state("HOLD")
    time.sleep(0.15)
    start = time.monotonic()
    before = s.joints.copy()
    base = s.base.copy()
    time.sleep(0.5)
    s.static(start, before, base=base)


def _estop(s):
    s.program_start()
    s.session()
    s.manual()
    s.request("/api/safety/stop", {"reason": "boundary test"})
    s.state("ESTOP")
    s.set_vr(grip=0.0)
    time.sleep(0.35)
    assert s.owner["state"] == "ESTOP"
    recover(s)


def _hysteresis(s):
    s.program_start()
    s.session()
    for value in (0.1, 0.49, 0.54):
        s.set_vr(grip=value)
        time.sleep(0.15)
        assert s.owner["state"] == "AUTO"
    s.set_vr(grip=0.56)
    s.state("MANUAL")
    epoch = s.owner["epoch"]
    for value in (0.54, 0.52, 0.501, 0.54):
        s.set_vr(grip=value)
        time.sleep(0.1)
        assert s.owner["state"] == "MANUAL" and s.owner["epoch"] == epoch, "Grip chatter changed epoch"
    s.set_vr(grip=0.49)
    s.state("AUTO")


def _short_cycles(s):
    s.program_start()
    s.session()
    epochs = []
    for _ in range(10):
        s.set_vr(grip=1.0)
        s.state("MANUAL")
        time.sleep(0.10)
        epochs.append(s.owner["epoch"])
        s.set_vr(grip=0.0)
        s.state("AUTO")
        time.sleep(0.15)
    assert len(set(epochs)) == 10
    return dict(cycles=10, manual_seconds=0.1)


# ---- aggressive ----
def _aggressive_stress(s):
    s.program_start(amplitude=0.3)
    s.session()
    initial = s.joints.copy()
    base = s.base.copy()
    started = time.monotonic()
    passive = [n for n in initial if not n.startswith(("left_joint_", "right_joint_"))]
    epochs = []
    for cycle in range(12):
        time.sleep(0.4)
        s.manual()
        epoch = s.owner["epoch"]
        epochs.append(epoch)
        origin = time.monotonic()
        for index in range(80):
            angle = 2 * math.pi * index / 20
            delta = 0.12 * math.sin(angle)
            rotation = 0.6 * math.sin(angle + 0.5)
            s.set_vr(
                left=[-0.2 + 0.04 * math.cos(angle), 1.3, -0.4 + delta, math.sin(rotation / 2), 0.0, 0.0, math.cos(rotation / 2)],
                right=[0.2 - 0.04 * math.cos(angle), 1.3, -0.4 - delta, 0.0, math.sin(rotation / 2), 0.0, math.cos(rotation / 2)],
                left_grip=1.0,
                left_axis=[1.0, 1.0],
                right_axis=[1.0, 1.0],
            )
            time.sleep(0.01)
            assert s.owner["state"] == "MANUAL", s.owner
        assert s.owner["command_seq"] > 20, "no human output under stress"
        s.set_vr(grip=0.0, left_grip=0.0, left_axis=[0.0, 0.0], right_axis=[0.0, 0.0])
        s.state("AUTO")
        print("stress cycle", cycle + 1, "manual epoch", epoch, "seconds", round(time.monotonic() - origin, 3), flush=True)
    time.sleep(0.5)
    s.static(started, initial, names=passive, base=base)
    frames = s.window(started, "output")
    for f in frames:
        for n, q in s.output_positions(f).items():
            spec = next(j for j in s.info["joints"] if j["public_name"] == n)
            assert spec["limits"]["lower"] - 1e-6 <= q <= spec["limits"]["upper"] + 1e-6, (n, q)
    return dict(
        cycles=12,
        hand_peak_to_peak_m=0.24,
        program_amplitude_rad=0.3,
        final_outputs=len(frames),
        passive_axes_held=True,
        finite_and_within_limits=True,
        metrics=s.request("/api/control/ownership")["metrics"],
    )


# ---- startup ----
def _repeated_start(s):
    s.program_start()
    prepared = []
    for index in range(12):
        started = time.monotonic()
        mode = "full_session" if index % 2 else "corrections_only"
        s.session(auto=False, capture_mode=mode)
        prepared.append(time.monotonic() - started)
        until = time.monotonic() + 3.2
        while time.monotonic() < until:
            assert s.owner["state"] == "HOLD", s.owner
            time.sleep(0.02)
        print("startup cycle", index + 1, "PASS", flush=True)
    assert not s.send_gaps, s.send_gaps
    return dict(cycles=12, preparation_seconds=prepared, vr_send_gaps_over_50ms=0)


def _held_during_preparation(s):
    s.neutral()
    s.request("/api/safety/resume", {})
    s.wait(lambda: s.request("/api/status")["ros"]["command_mux"]["hardware_ready"], 5, "simulation driver ready")
    s.program_start()
    time.sleep(0.35)
    with ThreadPoolExecutor(max_workers=1) as executor:
        enabling = executor.submit(s.action, "enable")
        s.wait(lambda: s.request("/api/control/ownership").get("preparing_capture"), 10, "capture preparation begins")
        before = dict(s.joints)
        started = time.monotonic()
        s.set_vr(grip=1.0)
        result = enabling.result(timeout=30)
    s.sessions.append(result["ownership"]["session_id"])

    def ready():
        owner = s.request("/api/control/ownership")
        assert owner["state"] == "HOLD", owner
        assert not owner["input_armed"], owner
        return owner["capture"]["ready"] and not owner["preparing_capture"]

    s.wait(ready, 25, "capture ready with Grip held")
    time.sleep(0.4)
    s.state("HOLD")
    s.static(started, before)
    s.set_vr(grip=0.0)
    s.wait(lambda: s.request("/api/control/ownership")["input_armed"], 5, "fresh release")
    s.action("return")
    s.state("AUTO")
    s.manual()
    s.set_vr(grip=0.0)
    s.state("AUTO")
    return dict(held_during_preparation_remained_hold=True, fresh_release_then_takeover=True)


# ---- concurrency ----
def _payload(s, **changes):
    state = s.request("/api/control/ownership")
    return dict(dict(request_id=uuid.uuid4().hex, session_id=state["session_id"], expected_epoch=state["epoch"]), **changes)


def _send(s, name, value):
    body = value if isinstance(value, bytes) else json.dumps(value).encode()
    request = urllib.request.Request(
        s.url + "/api/control/intervention/" + name, data=body, headers={"Content-Type": "application/json"}
    )
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(request, timeout=40) as response:
            code, text = response.status, response.read().decode()
    except urllib.error.HTTPError as exc:
        code, text = exc.code, exc.read().decode()
    try:
        value = json.loads(text)
    except ValueError:
        value = {"error": text}
    s.add("http_result", operation=name, code=code, response=value)
    return code, value


def _ready_capture(s):
    s.wait(lambda: bool((s.request("/api/control/ownership").get("capture") or {}).get("ready")), 25, "capture ready")


def _concurrent_enable(s, identical):
    p = _payload(s)
    bodies = [p if identical else dict(p, request_id=uuid.uuid4().hex) for _ in range(8)]
    with ThreadPoolExecutor(max_workers=8) as pool:
        responses = list(pool.map(lambda body: _send(s, "enable", body), bodies))
    assert sorted(code for code, _ in responses) == ([202] * 8 if identical else [202] + [409] * 7), responses
    sessions = {r["ownership"]["session_id"] for code, r in responses if code == 202}
    assert len(sessions) == 1
    s.sessions.extend(sessions)
    _ready_capture(s)
    return dict(requests=8, accepted=sum(code == 202 for code, _ in responses), sessions=list(sessions))


def _old_stop(s):
    s.session(auto=False)
    stop = _payload(s)
    assert _send(s, "disable", stop)[0] == 202
    s.session(auto=False)
    before = s.request("/api/control/ownership")
    assert _send(s, "disable", stop)[0] == 202
    after = s.request("/api/control/ownership")
    assert after["session_id"] == before["session_id"] and after["epoch"] == before["epoch"]
    assert after["capture"] and after["capture"]["ready"], "old stop request stopped the new recording"
    return dict(old_session=stop["session_id"], protected_session=after["session_id"])


def _old_enable(s):
    p = _payload(s)
    try:
        code, response = _send(s, "enable", p)
        assert code == 202
        s.sessions.append(response["ownership"]["session_id"])
        _ready_capture(s)
        s.action("disable")
        assert _send(s, "enable", p)[0] == 202
        state = s.request("/api/control/ownership")
        assert state["state"] == "OFF" and state["capture"] is None, "old enable created an orphan recording"
    finally:
        if s.request("/api/control/ownership").get("capture"):
            s.action("disable")


def _stale_epoch(s):
    s.session(auto=False)
    p = _payload(s)
    s.action("hold")
    before = s.request("/api/control/ownership")
    for operation in ("return", "disable", "takeover", "recover", "enable"):
        assert _send(s, operation, dict(p, request_id=uuid.uuid4().hex))[0] == 409
    after = s.request("/api/control/ownership")
    assert after["epoch"] == before["epoch"] and after["capture"]["ready"]


def _hold_return(s):
    s.program_start()
    s.session(auto=False)
    for _ in range(5):
        if s.owner["state"] != "HOLD":
            s.action("hold")
            s.state("HOLD")
        p = _payload(s)
        with ThreadPoolExecutor(max_workers=2) as pool:
            responses = list(pool.map(lambda op: _send(s, op, dict(p, request_id=uuid.uuid4().hex)), ("hold", "return")))
        assert sorted(code for code, _ in responses) == [202, 409], responses
        s.wait(lambda: s.owner["state"] in ("HOLD", "AUTO"), 5, "race settles")
    return dict(rounds=5)


def _stop_release(s):
    s.program_start()
    conflicts = 0
    for _ in range(5):
        s.session()
        s.manual()
        request = _payload(s)
        with ThreadPoolExecutor(max_workers=2) as pool:
            stop = pool.submit(_send, s, "disable", request)
            release = pool.submit(s.set_vr, grip=0.0)
            code, response = stop.result()
            release.result()
        assert code in (202, 409), (code, response)
        if code == 409:
            assert response["error"] == "stale session or epoch", response
            conflicts += 1
            s.state("AUTO")
            current = _payload(s)
            assert current["session_id"] == request["session_id"]
            assert current["expected_epoch"] > request["expected_epoch"]
            assert _send(s, "disable", current)[0] == 202
        s.state("OFF")
        time.sleep(0.2)
        start = time.monotonic()
        before = s.joints.copy()
        base = s.base.copy()
        time.sleep(0.3)
        s.static(start, before, base=base)
        assert s.request("/api/control/ownership")["capture"] is None
    return dict(rounds=5, release_won_conflicts=conflicts, stale_request_remained_rejected=True)


def _estop_return(s):
    s.program_start()
    s.session(auto=False)
    p = _payload(s)
    with ThreadPoolExecutor(max_workers=2) as pool:
        resume = pool.submit(_send, s, "return", p)
        stop = pool.submit(s.request, "/api/safety/stop", {"reason": "simulation concurrent stop/return"})
        resume.result()
        stop.result()
    s.state("ESTOP")
    time.sleep(0.2)
    start = time.monotonic()
    before = s.joints.copy()
    base = s.base.copy()
    time.sleep(0.35)
    s.static(start, before, base=base)
    assert s.owner["state"] == "ESTOP"


def _invalid_json(s):
    before = s.request("/api/control/ownership")
    for body in (b"{", b"", b"\xff", b"null", b"[]", b"42"):
        assert _send(s, "enable", body)[0] == 400
    after = s.request("/api/control/ownership")
    assert after["state"] == "OFF" and after["epoch"] == before["epoch"] and after["capture"] is None


# ---- wire ----
def _invalid_packet(mode):
    def test(s):
        before = s.request("/api/status")["vr"]["invalid"]
        result = input_fault({"wire": mode})(s)
        after = s.request("/api/status")["vr"]["invalid"]
        assert after > before, "invalid wire packet was not rejected"
        return dict(result, invalid_packets=after - before)

    return test


def _wire_extremes(s):
    s.program_start()
    s.session()
    s.manual()
    started = time.monotonic()
    initial = s.joints.copy()
    base = s.base.copy()
    passive = [n for n in initial if not n.startswith(("left_joint_", "right_joint_"))]
    s.set_vr(
        left=[-100.0, 100.0, -100.0, 0.0, 0.0, 0.0, 1.0],
        right=[100.0, -100.0, 100.0, 0.0, 0.0, 0.0, 1.0],
        left_grip=1.0,
        left_axis=[100.0, -100.0],
        right_axis=[-100.0, 100.0],
    )
    time.sleep(0.8)
    assert s.owner["state"] in ("MANUAL", "FAULT", "ESTOP"), s.owner
    s.static(started, initial, names=passive, base=base)
    frames = s.window(started, "output")
    for f in frames:
        for n, q in s.output_positions(f).items():
            limits = next(j for j in s.info["joints"] if j["public_name"] == n)["limits"]
            assert math.isfinite(q) and limits["lower"] - 1e-6 <= q <= limits["upper"] + 1e-6, (n, q)
    return dict(extreme_translation_m=100, joystick_magnitude=100, finite_bounded_outputs=len(frames), passive_axes_held=True, state=s.owner["state"])


# ---- full_session ----
def _full_session(s):
    s.program_start(amplitude=0.3)
    s.session(capture_mode="full_session")
    session = s.owner["session_id"]
    for cycle in range(3):
        time.sleep(0.4)
        s.manual()
        for i in range(50):
            angle = 2 * math.pi * i / 25
            s.set_vr(right=[0.2, 1.3 + 0.12 * math.sin(angle), -0.4, 0.0, math.sin(0.4 * math.sin(angle)), 0.0, math.cos(0.4 * math.sin(angle))])
            time.sleep(0.01)
        if cycle == 1:
            s.action("hold")
            s.state("HOLD")
            s.neutral()
            time.sleep(0.4)
            s.action("return")
            s.state("AUTO")
        else:
            s.neutral()
            s.state("AUTO")
    time.sleep(0.4)
    s.action("disable")
    s.state("OFF")
    directory = Path(s.original["ros"]["recording"]["directory"])
    if not directory.is_absolute():
        directory = ROOT / directory
    found = []

    def exported():
        for p in directory.glob("*.session.json"):
            metadata = json.loads(p.read_text())
            if metadata.get("session_id") == session:
                found[:] = [(p, metadata)]
                return True
        return False

    s.wait(exported, 45, "full-session sidecar")
    path, metadata = found[0]
    mcap = path.with_suffix("").with_suffix(".mcap")
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / os.environ.get("HC_TELEOP_DEPS_DIR", ".deps")))
    from dagger_check_recordings import recorded_positions
    from mcap.reader import make_reader
    from middleware.core.recording.recording_cdr import read_event
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped

    events, control_events, evidence, actions, observations, base_observations, ages = [], [], [], {}, [], [], []
    with mcap.open("rb") as stream:
        for schema, channel, message in make_reader(stream, validate_crcs=True).iter_messages(log_time_order=False):
            if channel.topic == "/events/control/intervention":
                event = read_event(message.data, channel.message_encoding, schema.name if schema else "")
                if event.get("schema") == "hc-control-event/v1":
                    control_events.append(event)
                else:
                    events.append(event)
            elif channel.topic == "/events/control/action_evidence":
                evidence.append(read_event(message.data, channel.message_encoding, schema.name if schema else ""))
            elif channel.topic in ("/action/joint_states", "/observation/joint_states"):
                value = deserialize_message(message.data, JointState)
                stamp = value.header.stamp.sec * 10**9 + value.header.stamp.nanosec
                positions = recorded_positions(value, action=channel.topic.startswith("/action"))
                assert -50_000_000 <= message.log_time - stamp <= 250_000_000, "stale full-session joint sample"
                ages.append((message.log_time - stamp) / 1e6)
                if channel.topic.startswith("/action"):
                    assert stamp not in actions, "duplicate output stamp"
                    actions[stamp] = positions
                else:
                    observations.append(stamp)
            elif channel.topic == "/observation/base/pose":
                value = deserialize_message(message.data, PoseStamped)
                stamp = value.header.stamp.sec * 10**9 + value.header.stamp.nanosec
                p, q = value.pose.position, value.pose.orientation
                assert all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                assert -50_000_000 <= message.log_time - stamp <= 250_000_000, "stale full-session base sample"
                ages.append((message.log_time - stamp) / 1e6)
                base_observations.append(stamp)
    assert events[0]["kind"] == "session_open" and events[-1]["kind"] == "session_close"
    intervals = metadata["interventions"]
    assert len(intervals) == 3 and len([e for e in events if e["kind"] == "manual_open"]) == 3
    assert len([e for e in events if e["kind"] == "manual_close"]) == 3
    assert len([e for e in control_events if e["kind"] == "manual_open"]) == 3
    assert len([e for e in control_events if e["kind"] == "manual_close"]) == 3
    assert metadata["quality"]["grade"] == "ok" and metadata["quality"]["rejected"] == 0
    for interval in intervals:
        samples = [e for e in evidence if e["key"] == interval["key"]]
        assert [e["command_seq"] for e in samples] == list(range(1, interval["last_command_seq"] + 1))
        assert samples
        for e in samples:
            assert e["source"] == "vr" and interval["start_ns"] <= e["stamp_ns"] < interval["end_ns"]
            assert 0 <= e["stamp_ns"] - e["command_stamp_ns"] <= 300_000_000
            assert actions[e["command_stamp_ns"]] == dict(zip(e["names"], e["positions"]))
    human = {e["command_stamp_ns"] for e in evidence}
    program = [stamp for stamp in actions if stamp not in human]
    assert program and evidence and observations and base_observations
    for stamps in (observations, base_observations):
        assert all(b > a for a, b in zip(stamps, stamps[1:])), "source timestamps not monotonic"
    assert any(stamp < intervals[0]["start_ns"] for stamp in program)
    assert any(stamp >= intervals[-1]["end_ns"] for stamp in program)
    assert any(intervals[0]["end_ns"] <= stamp < intervals[1]["start_ns"] for stamp in program)
    return dict(
        path=str(mcap),
        session_id=session,
        manual_intervals=3,
        human_actions=len(human),
        program_actions=len(program),
        observations=len(observations),
        crc_verified=True,
        action_evidence_exact=True,
        quality=metadata["quality"]["grade"],
        receive_age_max_ms=max(ages),
        control_events=len(control_events),
        command_to_final_max_ms=max(e["stamp_ns"] - e["command_stamp_ns"] for e in evidence) / 1e6,
        feedback_max_source_gap_ms=max(b - a for a, b in zip(observations, observations[1:])) / 1e6,
        base_observations=len(base_observations),
        base_max_source_gap_ms=max(b - a for a, b in zip(base_observations, base_observations[1:])) / 1e6,
    )


# ---- timing ----
def _distribution(values):
    values = sorted(values)
    return dict(count=len(values), median=statistics.median(values), p95=values[math.ceil(len(values) * 0.95) - 1], max=max(values)) if values else None


def _timing(s):
    s.program_start(amplitude=0.3)
    s.session()
    cycles = []
    for index in range(30):
        time.sleep(0.15)
        s.manual()
        for step in range(30):
            d = 0.12 * math.sin(2 * math.pi * step / 29)
            s.set_vr(right=[0.2, 1.3, -0.4 + d, 0.0, 0.0, 0.0, 1.0])
            time.sleep(0.01)
        time.sleep(0.2)
        before = s.joints.copy()
        started = time.monotonic()
        s.set_vr(grip=0.0)
        s.state("AUTO")
        epoch = s.owner["epoch"]
        metrics = []

        def first_output():
            current = s.request("/api/control/ownership")
            metrics[:] = [m for m in current["metrics"] if m["epoch"] == epoch and "open_to_first_final_command_ns" in m]
            return bool(metrics)

        s.wait(first_output, 5, "first final program output")
        time.sleep(0.18)
        released = next(r for r in s.window(started, "wire_grip") if not r["pressed"])
        metric = metrics[0]
        first = next((row for row in s.window(started, "output") if row["stamp_ns"] == metric["first_command_stamp_ns"]), None)
        assert first is not None, "did not observe the first published AUTO target"
        target = s.output_positions(first)
        first_final = metric["stamp_ns"] + metric["open_to_first_final_command_ns"]
        feedback = [r for r in s.window(started, "feedback") if r["stamp_ns"] >= first_final]
        changed = [r for r in feedback if any(abs(r["positions"][n] - before[n]) > 1e-5 for n in before)]
        equal = [r for r in feedback if all(abs(r["positions"][n] - q) < 1e-5 for n, q in target.items())]
        result = dict(
            cycle=index + 1,
            epoch=epoch,
            semantic_release_to_permission_ms=metric["release_to_open_ns"] / 1e6,
            permission_to_final_program_ms=metric["open_to_first_final_command_ns"] / 1e6,
            semantic_release_to_final_program_ms=(metric["release_to_open_ns"] + metric["open_to_first_final_command_ns"]) / 1e6,
            udp_send_to_final_program_ms=(first_final - released["time_ns"]) / 1e6,
            udp_send_to_observed_program_ms=(first["mono"] - released["send_mono"]) * 1000,
            udp_send_to_feedback_change_ms=(changed[0]["stamp_ns"] - released["time_ns"]) / 1e6 if changed else None,
            udp_send_to_exact_first_target_feedback_ms=(equal[0]["stamp_ns"] - released["time_ns"]) / 1e6 if equal else None,
        )
        assert result["udp_send_to_final_program_ms"] >= 0
        cycles.append(result)
        s.add("timing_cycle", **result)
        print("release timing", index + 1, round(result["udp_send_to_final_program_ms"], 2), "ms", flush=True)
    keys = [k for k in cycles[0] if k.endswith("_ms")]
    return dict(
        cycles=cycles,
        summary={k: _distribution([c[k] for c in cycles if c[k] is not None]) for k in keys},
        same_host_clock=True,
        hardware_latency_verified=False,
        exact_first_target_unmatched=sum(c["udp_send_to_exact_first_target_feedback_ms"] is None for c in cycles),
    )


SUITES = {
    "body_base": (
        [
            (f"ordinary_base_{name}", _translation(axis))
            for name, axis in [("forward", [0.0, 0.8]), ("backward", [0.0, -0.8]), ("left", [-0.8, 0.0]), ("right", [0.8, 0.0]), ("diagonal", [1.0, 1.0])]
        ]
        + [("ordinary_waist_and_neck", _head_body), ("ordinary_head_base_pose", _head_base)]
        + [("dagger_aux_held_" + state, _dagger_holds(state)) for state in ("AUTO", "MANUAL", "HOLD")],
        Sim,
    ),
    "command": (
        [(name, _invalid_command(name)) for name in ("stale", "future", "zero_stamp", "duplicate_name", "missing_name", "wrong_length", "wrong_group", "model_names", "passive_axis", "nan", "infinity", "over_limit")]
        + [("api_bypass_and_stale_request", _api_bypass), ("old_control_generation", _stale_generation)],
        Sim,
    ),
    "fault": (
        [
            ("pause_then_release_stays_hold", _pause_release),
            ("grip_hysteresis", _hysteresis),
            ("ten_short_interventions", _short_cycles),
            ("right_tracking_loss", input_fault({"flags": 3, "grip": 0.0})),
            ("left_tracking_loss", input_fault({"flags": 5})),
            ("head_tracking_loss", input_fault({"flags": 6})),
            ("vr_transport_timeout", input_fault({"paused": True})),
            ("vr_repeated_sequence", input_fault({"freeze_sequence": True})),
            ("vr_frozen_source_time", input_fault({"freeze_timestamp": True})),
            ("vr_zero_quaternion", input_fault({"right": [0.2, 1.3, -0.4, 0.0, 0.0, 0.0, 0.0]})),
            ("explicit_emergency_stop", _estop),
        ],
        Sim,
    ),
    "aggressive": ([("large_fast_vr_and_continuing_program", _aggressive_stress)], Sim),
    "startup": ([("held_grip_during_preparation", _held_during_preparation), ("repeated_recording_preparation", _repeated_start)], Sim),
    "concurrency": (
        [
            ("eight_identical_enable", lambda s: _concurrent_enable(s, True)),
            ("eight_distinct_enable", lambda s: _concurrent_enable(s, False)),
            ("old_stop_new_session", _old_stop),
            ("old_enable_after_exit", _old_enable),
            ("stale_epoch_all_operations", _stale_epoch),
            ("hold_return_race", _hold_return),
            ("disable_release_race", _stop_release),
            ("estop_return_race", _estop_return),
            ("malformed_json", _invalid_json),
        ],
        Sim,
    ),
    "wire": (
        [(f"wire_{mode}", _invalid_packet(mode)) for mode in ("magic", "version", "short", "long")]
        + [
            ("legacy_vr_cannot_control_dagger", input_fault({"wire": "legacy"})),
            ("nan_position", input_fault({"right": [float("nan"), 1.3, -0.4, 0.0, 0.0, 0.0, 1.0]})),
            ("infinite_quaternion", input_fault({"left": [-0.2, 1.3, -0.4, 0.0, 0.0, float("inf"), 1.0]})),
            ("negative_grip", input_fault({"grip": -0.01})),
            ("grip_over_one", input_fault({"grip": 1.01})),
            ("unreachable_pose_and_extreme_joysticks", _wire_extremes),
        ],
        WireSim,
    ),
    "full_session": ([("continuous_auto_manual_hold_capture", _full_session)], Sim),
    "timing": ([("thirty_release_to_program_measurements", _timing)], TimingSim),
}


def main(argv: list[str] | None = None) -> int:
    default_runtime = Path(os.environ.get("HC_TELEOP_RUNTIME_DIR", "runtime"))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://172.168.200.30:7876")
    parser.add_argument("--report", type=Path, default=default_runtime / "dagger_boundary" / datetime.now().strftime("%Y%m%d-%H%M%S"))
    parser.add_argument("--suite", choices=list(SUITES), help="Run a single boundary suite")
    parser.add_argument("--case", nargs="+", help="Case names within --suite")
    parser.add_argument("--only", choices=list(SUITES), nargs="+", default=list(SUITES))
    parser.add_argument("--list", action="store_true", help="List available suites and cases")
    args = parser.parse_args(argv)

    if args.list:
        for suite_name, (cases, _) in SUITES.items():
            print(f"{suite_name}: {', '.join(name for name, _ in cases)}")
        return 0

    selected_suites = [args.suite] if args.suite else args.only
    codes = []
    for suite_name in selected_suites:
        cases, sim_cls = SUITES[suite_name]
        report_dir = args.report if args.suite else args.report / suite_name
        codes.append(run_suite(cases, args.url, report_dir, case_filter=args.case, sim_class=sim_cls))
    return 1 if any(codes) else 0


if __name__ == "__main__":
    raise SystemExit(main())
