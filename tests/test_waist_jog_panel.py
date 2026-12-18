"""Unit tests for tools/waist_jog_panel.py press-to-move & release-to-stop semantics."""

from __future__ import annotations

import math

import pytest

from tools.waist_jog_panel import (
    ARM_JOINT_ORDER,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    ROBOT_WAIST_PROFILES,
    ArmDragStateTracker,
    ChassisJogEngine,
    HandJogEngine,
    RobotClockAnchor,
    WaistJogEngine,
    build_fastdds_unicast_xml,
)


def _initial_x1l_feedback() -> dict[str, float]:
    return {
        "JGJ_Joint": math.radians(-25.0),
        "QGJ_Joint": math.radians(50.0),
        "YGJ_Joint": math.radians(-25.0),
        "QG_Joint": math.radians(0.0),
    }


def test_single_joint_jog_moves_only_pressed_joint_and_outputs_full_waist_group():
    engine = WaistJogEngine(ROBOT_WAIST_PROFILES["x1l"])
    engine.set_jog_speed_deg_s(10.0)
    fb = _initial_x1l_feedback()
    engine.update_feedback(fb, now_monotonic=10.0)
    engine.update_ownership("AUTO", "motion")

    ok, _ = engine.press("QG_Joint", +1, now_monotonic=10.01)
    assert ok

    cmd = engine.step(0.02, now_monotonic=10.02)
    assert cmd is not None
    names, positions = cmd
    assert names == ["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"]
    out = dict(zip(names, positions))
    # Other 3 waist joints stay strictly locked at their initial measured angles
    assert out["JGJ_Joint"] == pytest.approx(fb["JGJ_Joint"])
    assert out["QGJ_Joint"] == pytest.approx(fb["QGJ_Joint"])
    assert out["YGJ_Joint"] == pytest.approx(fb["YGJ_Joint"])
    # Pressed joint advances by +10 deg/s * 0.02s = +0.2 deg
    assert math.degrees(out["QG_Joint"]) == pytest.approx(0.2)


def test_release_snaps_target_to_measured_immediately_then_stops_streaming():
    engine = WaistJogEngine(ROBOT_WAIST_PROFILES["x1l"])
    engine.set_jog_speed_deg_s(12.0)
    fb = _initial_x1l_feedback()
    engine.update_feedback(fb, now_monotonic=20.0)
    engine.update_ownership("AUTO", "motion")

    ok, _ = engine.press("QGJ_Joint", +1, now_monotonic=20.0)
    assert ok
    # Step several ticks while measured lags behind target (simulating P-controller lag)
    for idx in range(1, 15):
        cmd = engine.step(0.02, now_monotonic=20.0 + idx * 0.02)
        assert cmd is not None
    lagged_measured = dict(fb)
    lagged_measured["QGJ_Joint"] = math.radians(51.2)
    engine.update_feedback(lagged_measured, now_monotonic=20.30)
    # Before release, target had led ahead of measured (51.2 deg)
    assert math.degrees(engine.latched_targets_rad["QGJ_Joint"]) > 52.0

    # Release button -> target must immediately snap back to measured (51.2 deg)
    engine.release("QGJ_Joint")
    assert math.degrees(engine.latched_targets_rad["QGJ_Joint"]) == pytest.approx(51.2)

    for burst_idx in range(engine.STOP_BURST_FRAMES):
        cmd = engine.step(0.02, now_monotonic=20.32 + burst_idx * 0.02)
        assert cmd is not None
        out = dict(zip(*cmd))
        assert math.degrees(out["QGJ_Joint"]) == pytest.approx(51.2)

    # After stop burst finishes, engine stays silent (returns None)
    assert engine.step(0.02, now_monotonic=20.50) is None


def test_joint_limits_and_anti_windup_lead_clamp():
    engine = WaistJogEngine(ROBOT_WAIST_PROFILES["x1l"])
    engine.set_jog_speed_deg_s(10.0)
    ygj_upper = engine.specs["YGJ_Joint"].upper_rad  # 1.1693 rad (~67.0 deg) from x1l.urdf
    assert ygj_upper == pytest.approx(1.1693)
    fb = _initial_x1l_feedback()
    fb["YGJ_Joint"] = ygj_upper - math.radians(0.5)
    engine.update_feedback(fb, now_monotonic=30.0)
    engine.update_ownership("AUTO", "motion")

    ok, _ = engine.press("YGJ_Joint", +1, now_monotonic=30.0)
    assert ok
    for idx in range(1, 20):
        engine.update_feedback(fb, now_monotonic=30.0 + idx * 0.02)
        cmd = engine.step(0.02, now_monotonic=30.0 + idx * 0.02)
        assert cmd is not None
        out = dict(zip(*cmd))
        assert out["YGJ_Joint"] <= ygj_upper + 1e-9

    # Verify anti-windup lead clamp when physical joint is blocked at 0.0 deg
    fb2 = _initial_x1l_feedback()
    engine.release_all()
    engine.update_feedback(fb2, now_monotonic=40.0)
    ok, _ = engine.press("QG_Joint", -1, now_monotonic=40.0)
    assert ok
    max_lead_deg = math.degrees(engine.max_lead_rad())
    for idx in range(1, 100):
        engine.update_feedback(fb2, now_monotonic=40.0 + idx * 0.02)
        cmd = engine.step(0.02, now_monotonic=40.0 + idx * 0.02)
        assert cmd is not None
        out = dict(zip(*cmd))
        assert abs(math.degrees(out["QG_Joint"]) - 0.0) <= max_lead_deg + 1e-6


def test_failsafe_blocks_or_aborts_on_missing_authority_or_stale_feedback():
    engine = WaistJogEngine(ROBOT_WAIST_PROFILES["x1"])
    fb = {"leg_1": 0.1, "leg_2": 0.5, "zhi": -0.3}
    engine.update_feedback(fb, now_monotonic=50.0)
    engine.update_ownership("HOLD", "motion")

    ok, reason = engine.press("zhi", +1, now_monotonic=50.01)
    assert not ok
    assert "AUTO" in reason
    assert engine.step(0.02, now_monotonic=50.02) is None

    # Grant AUTO, start jogging, then revoke authority mid-jog -> immediate abort
    engine.update_ownership("AUTO", "motion")
    ok, _ = engine.press("zhi", +1, now_monotonic=50.03)
    assert ok
    assert engine.step(0.02, now_monotonic=50.04) is not None

    engine.update_ownership("HOLD", "motion")
    assert not engine.active_directions
    assert engine.step(0.02, now_monotonic=50.06) is None

    # Grant AUTO again, start jogging, then let feedback go stale (>0.5s) -> immediate abort
    engine.update_ownership("AUTO", "motion")
    engine.update_feedback(fb, now_monotonic=51.0)
    ok, _ = engine.press("leg_1", -1, now_monotonic=51.01)
    assert ok
    assert engine.step(0.02, now_monotonic=51.60) is None
    assert not engine.active_directions


def test_fastdds_unicast_xml_whitelists_local_nic_and_robot_peer():
    xml = build_fastdds_unicast_xml("192.168.8.6", ["192.168.8.10"])
    assert "<address>192.168.8.6</address>" in xml
    assert "<address>192.168.8.10</address>" in xml
    assert "<address>239.255.0.1</address>" in xml
    assert "<useBuiltinTransports>false</useBuiltinTransports>" in xml


def test_robot_clock_anchor_eliminates_host_clock_skew_and_stays_monotonic():
    anchor = RobotClockAnchor()
    # Simulate robot clock 8.64s ahead of workstation clock
    anchor.observe_robot_stamp(1_797_490_008_640_000_000, local_mono_ns=1_000_000_000)
    s1 = anchor.next_command_stamp_ns(
        fallback_ros_now_ns=1_797_490_000_000_000_000,
        local_mono_ns=1_020_000_000,
    )
    assert s1 == 1_797_490_008_660_000_000
    # Strictly monotonic even if called within the same nanosecond
    s2 = anchor.next_command_stamp_ns(
        fallback_ros_now_ns=1_797_490_000_000_000_000,
        local_mono_ns=1_020_000_000,
    )
    assert s2 > s1


def test_chassis_six_direction_mapping_and_release_zero_brake():
    chassis = ChassisJogEngine()
    chassis.hardware_ready = True
    chassis.update_ownership("AUTO")
    chassis.set_linear_speed(0.08)
    chassis.set_angular_speed(0.15)

    # Forward (+vx) and Turn-Left (+vw) -> [yaw, forward, lateral]
    ok, _ = chassis.press("forward")
    assert ok
    assert chassis.step() == pytest.approx((0.0, 0.08, 0.0))

    ok, _ = chassis.press("turn_left")
    assert ok
    assert chassis.step() == pytest.approx((0.15, 0.08, 0.0))

    # Release turn_left while still holding forward -> yaw drops to 0, forward continues
    chassis.release("turn_left")
    assert chassis.step() == pytest.approx((0.0, 0.08, 0.0))

    # Release forward -> immediately emits STOP_BURST_FRAMES of [0.0, 0.0, 0.0], then None
    chassis.release("forward")
    for _ in range(chassis.STOP_BURST_FRAMES):
        assert chassis.step() == (0.0, 0.0, 0.0)
    assert chassis.step() is None

    # Check backward (-vx), left (+vy), right (-vy), turn_right (-vw)
    for act, expected in (
        ("backward", (0.0, -0.08, 0.0)),
        ("left", (0.0, 0.0, 0.08)),
        ("right", (0.0, 0.0, -0.08)),
        ("turn_right", (-0.15, 0.0, 0.0)),
    ):
        assert chassis.press(act)[0]
        assert chassis.step() == pytest.approx(expected)
        chassis.release_all()
        for _ in range(chassis.STOP_BURST_FRAMES):
            assert chassis.step() == (0.0, 0.0, 0.0)
        assert chassis.step() is None


def test_chassis_authority_revoke_and_status_fault_protection():
    chassis = ChassisJogEngine()
    chassis.hardware_ready = True
    chassis.update_ownership("OFF")
    assert not chassis.press("forward")[0]

    chassis.update_ownership("AUTO")
    chassis.update_status_json('{"battery": {"power": 0.97}, "fault": false}', 10.0)
    assert chassis.status_online(10.5)
    assert chassis.battery_pct == 97
    assert chassis.press("forward")[0]
    assert chassis.step() is not None

    # Authority revoked mid-move -> immediately emits 3 zero-speed brake frames then None
    chassis.update_ownership("HOLD")
    assert not chassis.active_actions
    for _ in range(3):
        assert chassis.step() == (0.0, 0.0, 0.0)
    assert chassis.step() is None

    # AGV fault blocks jogging
    chassis.update_ownership("AUTO")
    chassis.update_status_json('{"battery": {"power": 0.90}, "fault": true}', 11.0)
    ok, reason = chassis.press("forward")
    assert not ok
    assert "故障" in reason


def test_x1l_home_keeps_original_waist_and_mirrors_right_arm_to_left_arm():
    prof = ROBOT_WAIST_PROFILES["x1l"]
    homes = prof.home_joints_rad
    # Waist stays original [-0.45, 0.90, -0.45, 0.0]
    assert homes["JGJ_Joint"] == pytest.approx(-0.45)
    assert homes["QGJ_Joint"] == pytest.approx(0.90)
    assert homes["YGJ_Joint"] == pytest.approx(-0.45)
    assert homes["QG_Joint"] == pytest.approx(0.0)
    # Recorded waist preset preserved separately
    assert prof.recorded_waist_rad["YGJ_Joint"] == pytest.approx(0.559774)
    # Left arm mirrors Right arm with signs [-1, +1, -1, +1, -1, +1, -1]
    signs = (-1, +1, -1, +1, -1, +1, -1)
    for idx, s in enumerate(signs, start=1):
        assert homes[f"Joint{idx}_L"] == pytest.approx(s * homes[f"Joint{idx}_R"])


def test_slow_homing_and_recorded_waist_preset_and_instant_cancel():
    prof = ROBOT_WAIST_PROFILES["x1l"]
    engine = WaistJogEngine(prof)
    engine.update_ownership("AUTO", "motion")

    # Start from recorded waist + offset arms, slowly home full body (arms 8 deg/s, waist 4 deg/s)
    fb = dict(prof.recorded_waist_rad)
    for name in ARM_JOINT_ORDER:
        fb[name] = prof.home_joints_rad[name] + math.radians(6.0)
    t = 100.0
    engine.update_feedback(fb, now_monotonic=t)

    ok, _ = engine.start_homing(include_arms=True, now_monotonic=t)
    assert ok and engine.homing_active

    # Step 1 tick (0.02s): arm step <= 8 deg/s * 0.02s = 0.16 deg; waist step <= 4 deg/s * 0.02s = 0.08 deg
    t += 0.02
    cmd = engine.step(0.02, now_monotonic=t)
    assert cmd is not None
    names, positions = cmd
    assert len(names) == 18
    out = dict(zip(names, positions))
    assert abs(math.degrees(out["Joint1_R"] - fb["Joint1_R"])) == pytest.approx(0.16)
    assert abs(math.degrees(out["YGJ_Joint"] - fb["YGJ_Joint"])) == pytest.approx(0.08)

    # Cancel mid-way via release_all() -> snaps immediately to current measured angles, emits stop burst, then None
    lagged = dict(fb)
    lagged["Joint1_R"] -= math.radians(1.0)
    lagged["YGJ_Joint"] -= math.radians(0.5)
    t += 0.02
    engine.update_feedback(lagged, now_monotonic=t)
    engine.release_all()
    assert not engine.homing_active
    for _ in range(engine.STOP_BURST_FRAMES):
        t += 0.02
        engine.update_feedback(lagged, now_monotonic=t)
        stop_cmd = engine.step(0.02, now_monotonic=t)
        assert stop_cmd is not None
        stop_map = dict(zip(*stop_cmd))
        assert stop_map["Joint1_R"] == pytest.approx(lagged["Joint1_R"])
        assert stop_map["YGJ_Joint"] == pytest.approx(lagged["YGJ_Joint"])
    t += 0.02
    assert engine.step(0.02, now_monotonic=t) is None

    # Test waist-only slow motion to recorded waist preset until completion
    fb_home_waist = dict(lagged)
    for w in ("JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"):
        fb_home_waist[w] = prof.recorded_waist_rad[w] - math.radians(1.0)
    t += 0.02
    engine.update_feedback(fb_home_waist, now_monotonic=t)
    ok, _ = engine.start_recorded_waist(now_monotonic=t)
    assert ok and engine.homing_active
    for _ in range(40):
        t += 0.02
        cmd = engine.step(0.02, now_monotonic=t)
        if cmd is not None:
            # Simulate physical waist tracking commanded target closely
            for n, v in zip(*cmd):
                fb_home_waist[n] = v
            engine.update_feedback(fb_home_waist, now_monotonic=t)
        if engine.homing_just_completed:
            break
    assert engine.homing_just_completed
    assert not engine.homing_active


def _full_body_x1l_feedback() -> dict[str, float]:
    prof = ROBOT_WAIST_PROFILES["x1l"]
    fb = _initial_x1l_feedback()
    for name in ARM_JOINT_ORDER:
        fb[name] = prof.home_joints_rad[name]
    return fb


def test_single_arm_joint_jog_moves_only_pressed_arm_joint_and_outputs_full_18_axes():
    engine = WaistJogEngine(ROBOT_WAIST_PROFILES["x1l"])
    engine.set_jog_speed_deg_s(10.0)
    fb = _full_body_x1l_feedback()
    engine.update_feedback(fb, now_monotonic=50.0)
    engine.update_ownership("AUTO", "motion")

    ok, _ = engine.press("Joint4_R", +1, now_monotonic=50.01)
    assert ok

    cmd = engine.step(0.02, now_monotonic=50.02)
    assert cmd is not None
    names, positions = cmd
    # Outputs all 14 arm + 4 waist finite positions so LegacyTopicControl never fills NaNs
    assert tuple(names) == ARM_JOINT_ORDER + engine.joint_order
    assert all(math.isfinite(p) for p in positions)
    out = dict(zip(names, positions))
    assert math.degrees(out["Joint4_R"] - fb["Joint4_R"]) == pytest.approx(0.2)
    for other in names:
        if other != "Joint4_R":
            assert out[other] == pytest.approx(fb[other])

    # Release snaps target to current measured position and emits stop burst, then None
    lagged = dict(fb)
    lagged["Joint4_R"] = fb["Joint4_R"] + math.radians(0.1)
    engine.update_feedback(lagged, now_monotonic=50.04)
    engine.release("Joint4_R")
    assert engine.latched_targets_rad["Joint4_R"] == pytest.approx(lagged["Joint4_R"])
    for idx in range(engine.STOP_BURST_FRAMES):
        stop_cmd = engine.step(0.02, now_monotonic=50.06 + idx * 0.02)
        assert stop_cmd is not None
        assert dict(zip(*stop_cmd))["Joint4_R"] == pytest.approx(lagged["Joint4_R"])
    assert engine.step(0.02, now_monotonic=50.25) is None


def test_single_side_arm_homing_locks_waist_and_other_arm_at_measured():
    prof = ROBOT_WAIST_PROFILES["x1l"]
    engine = WaistJogEngine(prof)
    engine.update_ownership("AUTO", "motion")
    fb = _full_body_x1l_feedback()
    for name in LEFT_ARM_JOINTS:
        fb[name] = prof.home_joints_rad[name] + math.radians(4.0)
    for name in RIGHT_ARM_JOINTS:
        fb[name] = prof.home_joints_rad[name] - math.radians(5.0)
    fb["YGJ_Joint"] = math.radians(12.0)
    engine.update_feedback(fb, now_monotonic=60.0)

    ok, _ = engine.start_arm_homing(side="left", now_monotonic=60.0)
    assert ok and engine.homing_active
    cmd = engine.step(0.02, now_monotonic=60.02)
    assert cmd is not None
    out = dict(zip(*cmd))
    # Left arm moves toward home at 8 deg/s (0.16 deg per 0.02s)
    assert math.degrees(fb["Joint1_L"] - out["Joint1_L"]) == pytest.approx(0.16)
    # Right arm and waist stay locked at their measured angles
    assert out["Joint1_R"] == pytest.approx(fb["Joint1_R"])
    assert out["YGJ_Joint"] == pytest.approx(fb["YGJ_Joint"])


def test_hand_jog_engine_single_finger_and_presets():
    hand = HandJogEngine("adapters/robots/x1l/arm_teleop.yaml")
    assert len(hand.joint_order_by_side["left"]) == 10
    assert len(hand.joint_order_by_side["right"]) == 10
    hand.set_jog_speed_deg_s(30.0)
    hand.update_ownership("AUTO")

    # Simulate live /observation/hands/joint_states feedback for both hands at open pose
    fb_hands = {name: spec.open_rad for name, spec in hand.specs.items()}
    assert hand.update_feedback(fb_hands, now_monotonic=70.0)

    # Press a single right finger joint -> only 'right' hand channel emits, other 9 right fingers stay locked
    ok, _ = hand.press("R_index_pip_joint", +1, now_monotonic=70.01)
    assert ok
    cmds = hand.step(0.02, now_monotonic=70.02)
    assert set(cmds.keys()) == {"right"}
    r_names, r_pos = cmds["right"]
    assert len(r_names) == 10
    r_map = dict(zip(r_names, r_pos))
    assert math.degrees(r_map["R_index_pip_joint"] - fb_hands["R_index_pip_joint"]) == pytest.approx(0.6)
    for other in r_names:
        if other != "R_index_pip_joint":
            assert r_map[other] == pytest.approx(fb_hands[other])

    # Release -> holds commanded target and emits stop burst, then empty dict
    expected_held = r_map["R_index_pip_joint"]
    lagged_hands = dict(fb_hands)
    lagged_hands["R_index_pip_joint"] = fb_hands["R_index_pip_joint"] + math.radians(0.25)
    hand.update_feedback(lagged_hands, now_monotonic=70.04)
    hand.release("R_index_pip_joint", now_monotonic=70.04)
    for idx in range(hand.STOP_BURST_FRAMES):
        b_cmds = hand.step(0.02, now_monotonic=70.06 + idx * 0.02)
        assert set(b_cmds.keys()) == {"right"}
        assert dict(zip(*b_cmds["right"]))["R_index_pip_joint"] == pytest.approx(expected_held)
    assert hand.step(0.02, now_monotonic=70.30) == {}

    # Preset close on left hand steps smoothly toward finger_closed
    ok, _ = hand.start_hand_preset("left", "closed", now_monotonic=71.0)
    assert ok
    hand.update_feedback(lagged_hands, now_monotonic=71.0)
    p_cmds = hand.step(0.02, now_monotonic=71.02)
    assert set(p_cmds.keys()) == {"left"}
    l_map = dict(zip(*p_cmds["left"]))
    assert l_map["L_index_pip_joint"] > fb_hands["L_index_pip_joint"]


def test_hand_single_finger_jog_isolates_axis_despite_feedback_space_mismatch():
    hand = HandJogEngine("adapters/robots/x1l/arm_teleop.yaml")
    hand.set_jog_speed_deg_s(30.0)
    hand.update_ownership("AUTO")

    # Actual OmniHand O10 solver feedback values differ from command-space motor mapping ranges
    mismatched_fb = {
        "L_thumb_roll_joint": 0.0286,   # outside command range [-1.121, -0.4]
        "L_thumb_abad_joint": 1.6309,
        "L_thumb_mcp_joint": -0.6939,
        "L_index_abad_joint": 0.0109,   # outside command range [0.05, 0.13]
        "L_index_pip_joint": 0.4772,    # ~27 deg even when commanded at 1.096 rad (~63 deg)
        "L_middle_pip_joint": 0.4946,
        "L_ring_abad_joint": -0.0840,
        "L_ring_pip_joint": 0.5839,
        "L_pinky_abad_joint": -0.1865,  # outside command range [-0.13, 0.05]
        "L_pinky_pip_joint": 0.5839,
    }
    t = 10.0
    assert hand.update_feedback(mismatched_fb, now_monotonic=t)

    # 1) Closed preset finishes completely in command space regardless of feedback mismatch
    ok, _ = hand.start_hand_preset("left", "closed", now_monotonic=t)
    assert ok
    for _ in range(300):
        t += 0.02
        hand.update_feedback(mismatched_fb, now_monotonic=t)
        hand.step(0.02, now_monotonic=t)
        if not hand.preset_active_by_side["left"]:
            break
    assert not hand.preset_active_by_side["left"]
    for name in hand.joint_order_by_side["left"]:
        assert hand.last_commanded_rad[name] == pytest.approx(hand.specs[name].closed_rad)

    # 2) Jogging L_thumb_roll_joint moves ONLY L_thumb_roll_joint continuously, leaving all 9 others fixed
    t += 0.02
    hand.update_feedback(mismatched_fb, now_monotonic=t)
    ok, _ = hand.press("L_thumb_roll_joint", -1, now_monotonic=t)
    assert ok
    prev_roll = hand.specs["L_thumb_roll_joint"].closed_rad
    for _ in range(20):
        t += 0.02
        hand.update_feedback(mismatched_fb, now_monotonic=t)
        cmds = hand.step(0.02, now_monotonic=t)
        assert set(cmds.keys()) == {"left"}
        out = dict(zip(*cmds["left"]))
        assert out["L_thumb_roll_joint"] < prev_roll
        prev_roll = out["L_thumb_roll_joint"]
        for other in hand.joint_order_by_side["left"]:
            if other != "L_thumb_roll_joint":
                assert out[other] == pytest.approx(hand.specs[other].closed_rad)
    assert prev_roll < -0.60  # moved past -0.46475 continuously without stalling at -0.4

    # 3) Releasing holds the new commanded position (never snaps back to -0.4 or +0.0286)
    hand.release("L_thumb_roll_joint", now_monotonic=t)
    for _ in range(hand.STOP_BURST_FRAMES):
        t += 0.02
        hand.update_feedback(mismatched_fb, now_monotonic=t)
        cmds = hand.step(0.02, now_monotonic=t)
        assert dict(zip(*cmds["left"]))["L_thumb_roll_joint"] == pytest.approx(prev_roll)

    # 4) Observing an external /action/left_hand/joint_states message seeds idle hand targets
    hand2 = HandJogEngine("adapters/robots/x1l/arm_teleop.yaml")
    hand2.update_ownership("AUTO")
    hand2.update_feedback(mismatched_fb, now_monotonic=t)
    ext = {name: hand2.specs[name].closed_rad for name in hand2.joint_order_by_side["left"]}
    hand2.observe_external_command("left", ext)
    ok, _ = hand2.press("L_index_pip_joint", +1, now_monotonic=t)
    assert ok
    cmds2 = hand2.step(0.02, now_monotonic=t + 0.02)
    out2 = dict(zip(*cmds2["left"]))
    assert out2["L_middle_pip_joint"] == pytest.approx(hand2.specs["L_middle_pip_joint"].closed_rad)
    assert out2["L_index_pip_joint"] > hand2.specs["L_index_pip_joint"].closed_rad


def test_arm_drag_state_tracker_parses_tip_button_and_builds_commands():
    tracker = ArmDragStateTracker()
    assert not tracker.status_online(10.0)
    assert tracker.build_command_json(left=True) == '{"mode":1,"left":true}'
    assert tracker.build_command_json(both=False) == '{"mode":1,"both":false}'

    sample = (
        '{"supported":true,'
        '"left":{"control_enabled":true,"drag_enabled":true,"sdk_drag_type":1,"tip_button_pressed":true,"stationary":false},'
        '"right":{"control_enabled":true,"drag_enabled":false,"sdk_drag_type":0,"tip_button_pressed":false,"stationary":true},'
        '"last_error":""}'
    )
    assert tracker.update_status_json(sample, now_monotonic=10.0)
    assert tracker.status_online(10.5)
    assert tracker.is_drag_enabled("left")
    assert not tracker.is_drag_enabled("right")
    assert tracker.any_drag_enabled()
    assert tracker.is_tip_pressed("left")
    assert not tracker.is_tip_pressed("right")


def test_vr_style_discovery_reply_parsing_and_profile_resolution():
    from tools.waist_jog_panel import (
        ensure_robot_profile,
        parse_args,
        parse_pico_discovery_reply,
        resolve_profile_id_from_status,
    )

    free = parse_pico_discovery_reply(b"PICO_RECEIVER_V1|5005")
    assert free == {"pose_port": 5005, "vr_busy": False, "vr_peer_ip": ""}

    busy = parse_pico_discovery_reply(b"PICO_RECEIVER_BUSY|5005|192.168.10.100\n")
    assert busy == {"pose_port": 5005, "vr_busy": True, "vr_peer_ip": "192.168.10.100"}
    assert parse_pico_discovery_reply(b"RANDOM_GARBAGE") is None

    assert resolve_profile_id_from_status(
        {"runtime_profile": {"profile_id": "x1l", "profile_display_name": "X1L"}}
    ) == "x1l"
    assert resolve_profile_id_from_status(
        {"runtime_profile": {"profile_id": "x1", "robot_name": "hc_tj"}}
    ) == "x1"
    dyn = ensure_robot_profile("openarmx", "OpenArmX")
    assert dyn.robot_id == "openarmx"

    # CLI defaults to empty robot/robot_ip so automatic LAN discovery triggers
    parsed = parse_args([])
    assert parsed.robot == ""
    assert parsed.robot_ip == ""
    assert parsed.discovery_port == 5006


def test_multi_nic_discovery_deduplication_prefers_wired_ethernet():
    from tools.waist_jog_panel import DiscoveredRobot, deduplicate_discovered_robots

    x1l_wifi = DiscoveredRobot(
        robot_ip="192.168.10.126",
        profile_id="x1l",
        display_name="X1L",
        domain_id=0,
        is_wired=False,
        local_iface="wlp3s0",
        hardware_ready=True,
        instance_id="inst_x1l_01",
        latency_ms=8.5,
    )
    x1l_wired = DiscoveredRobot(
        robot_ip="192.168.8.10",
        profile_id="x1l",
        display_name="X1L",
        domain_id=0,
        is_wired=True,
        local_iface="enp4s0",
        hardware_ready=True,
        instance_id="inst_x1l_01",
        latency_ms=1.2,
    )
    x1_wifi = DiscoveredRobot(
        robot_ip="192.168.10.142",
        profile_id="x1",
        display_name="X1",
        domain_id=13,
        is_wired=False,
        local_iface="wlp3s0",
        hardware_ready=False,
        instance_id="inst_x1_02",
        latency_ms=9.1,
    )
    x1_wired = DiscoveredRobot(
        robot_ip="192.168.8.7",
        profile_id="x1",
        display_name="X1",
        domain_id=13,
        is_wired=True,
        local_iface="enp4s0",
        hardware_ready=False,
        instance_id="inst_x1_02",
        latency_ms=1.5,
    )

    merged = deduplicate_discovered_robots([x1l_wifi, x1_wifi, x1l_wired, x1_wired])
    assert len(merged) == 2
    assert merged[0].robot_ip == "192.168.8.10"
    assert merged[0].alternate_ips == ["192.168.10.126"]
    assert merged[1].robot_ip == "192.168.8.7"
    assert merged[1].alternate_ips == ["192.168.10.142"]


def test_arm_drag_tracker_parses_servo_error_codes_and_builds_clear_json():
    import json

    tracker = ArmDragStateTracker()
    payload = {
        "supported": True,
        "robot_connected": True,
        "hw_control_mode": "impedance",
        "any_fault": True,
        "clear_seq": 2,
        "clear_ok": False,
        "clear_message": "物理急停触发",
        "left": {"control_enabled": False, "cur_state": 0, "state_label": "下伺服", "err_code": 0, "has_error": False, "mode_ok": True},
        "right": {
            "control_enabled": True,
            "cur_state": 100,
            "state_label": "故障报错",
            "err_code": 13,
            "err_label": "物理急停触发 (ERR=13) [J1=0x3210]",
            "has_error": True,
            "mode_ok": False,
            "servo_errs": [0x3210, 0, 0, 0, 0, 0, 0],
        },
    }
    assert tracker.update_status_json(json.dumps(payload), 100.0)
    assert tracker.has_arm_fault(100.1) is True
    assert "右臂: 物理急停触发 (ERR=13) [J1=0x3210]" in tracker.fault_summary(100.1)
    assert tracker.clear_seq == 2
    assert tracker.clear_ok is False
    assert ArmDragStateTracker.build_clear_errors_json("left") == '{"side":"left"}'
    assert ArmDragStateTracker.build_clear_errors_json("bad") == '{"side":"both"}'


def test_x1_and_x1l_keep_independent_builtin_waist_presets():
    x1l = ROBOT_WAIST_PROFILES["x1l"]
    x1 = ROBOT_WAIST_PROFILES["x1"]

    assert x1l.recorded_waist_rad == {
        "JGJ_Joint": pytest.approx(-0.154487),
        "QGJ_Joint": pytest.approx(0.154658),
        "YGJ_Joint": pytest.approx(0.559774),
        "QG_Joint": pytest.approx(0.002321),
    }
    assert x1.recorded_waist_rad == {
        "leg_1": pytest.approx(0.012886),
        "leg_2": pytest.approx(0.159711),
        "zhi": pytest.approx(0.529443),
    }
    for spec in x1.joints:
        assert spec.lower_rad <= x1.recorded_waist_rad[spec.name] <= spec.upper_rad

    engine = WaistJogEngine(x1)
    engine.update_ownership("AUTO", "motion")
    fb = {"leg_1": 0.0, "leg_2": 0.0, "zhi": 0.0}
    engine.update_feedback(fb, now_monotonic=10.0)
    ok, _ = engine.start_recorded_waist(now_monotonic=10.0)
    assert ok and engine.homing_active
    cmd = engine.step(0.02, now_monotonic=10.02)
    assert cmd is not None
    names, positions = cmd
    assert tuple(names) == ("leg_1", "leg_2", "zhi")
    out = dict(zip(names, positions))
    assert abs(math.degrees(out["zhi"] - fb["zhi"])) == pytest.approx(0.08)







