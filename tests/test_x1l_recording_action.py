"""Tests for recorder-only X1L /action/joint_states completion and idle-hold synthesis."""

from __future__ import annotations

import json
import math
from pathlib import Path
import time

from mcap.reader import make_reader

from middleware.core.recording.capture_window import header_stamp_ns
from middleware.core.recording.recording_cdr import read_joint_state, serialize_joint_state
from middleware.core.recording.topic_recorder import TopicRecorder
from middleware.core.recording.x1l_recording_action import (
    ACTION_TOPIC,
    JOINT_TYPE,
    OBSERVATION_TOPIC,
    X1L_ACTION_ORDER,
    X1lRecordingActionBuffer,
    ordinary_x1l_capture,
)


def _split_ns(stamp_ns: int) -> tuple[int, int]:
    return divmod(int(stamp_ns), 1_000_000_000)


def _joint_event(
    topic: str,
    header_ns: int,
    positions: list[float],
    *,
    names: tuple[str, ...] = X1L_ACTION_ORDER,
    frame_id: str = "",
    recv_ns: int | None = None,
    velocities: tuple[float, ...] = (),
    efforts: tuple[float, ...] = (),
    driver_wire_copy: bool = False,
) -> dict:
    sec, nsec = _split_ns(header_ns)
    raw = serialize_joint_state(sec, nsec, frame_id, names, positions, velocities, efforts)
    ev = {
        "kind": "ros_message",
        "topic": topic,
        "msg_type": JOINT_TYPE,
        "_raw": raw,
        "stamp_ns": int(header_ns if recv_ns is None else recv_ns),
    }
    if driver_wire_copy:
        ev["_driver_wire_copy"] = True
    return ev


def _obs_values(offset: float = 0.0) -> list[float]:
    arm_r = [0.10 + i * 0.01 + offset for i in range(7)]
    arm_l = [-0.10 - i * 0.01 - offset for i in range(7)]
    waist = [-0.45 + offset, 0.90 - offset, -0.45 + offset * 0.5, 0.05 + offset]
    return arm_r + arm_l + waist


def _action_values(obs: list[float], *, waist_nan: bool, delta: float = 0.25) -> list[float]:
    arms = [v + delta for v in obs[:14]]
    waist = [math.nan, math.nan, math.nan, math.nan] if waist_nan else [v - 0.1 for v in obs[14:]]
    return arms + waist


def test_nan_waist_filled_from_observation_while_14_arm_joints_stay_verbatim():
    buf = X1lRecordingActionBuffer()
    t0 = 1_700_000_000_000_000_000
    obs_pos = _obs_values(0.01)
    act_pos = _action_values(obs_pos, waist_nan=True, delta=0.33)

    buf.offer(_joint_event(OBSERVATION_TOPIC, t0, obs_pos, velocities=(0.1,) * 18, efforts=(0.2,) * 18))
    buf.offer(
        _joint_event(
            ACTION_TOPIC,
            t0,
            act_pos,
            frame_id="vr_manual",
            driver_wire_copy=True,
        )
    )

    out = list(buf.ready(t0 + 100_000_000))
    actions = [ev for ev in out if ev["topic"] == ACTION_TOPIC]
    assert len(actions) == 1
    ev = actions[0]
    assert ev["record_only"] is True
    assert "_driver_wire_copy" not in ev

    parsed = read_joint_state(ev["_raw"])
    assert parsed.name == X1L_ACTION_ORDER
    assert header_stamp_ns(ev["_raw"], JOINT_TYPE) == t0
    assert "vr_manual" in parsed.header_prefix.decode("utf-8", errors="ignore")
    assert all(math.isfinite(v) for v in parsed.position)
    # 14 arm joints remain exact commanded values
    assert list(parsed.position[:14]) == act_pos[:14]
    # 4 waist joints filled from aligned observation
    assert list(parsed.position[14:]) == obs_pos[14:]
    # Empty velocity/effort
    from middleware.core.recording.recording_cdr import read_servo_joint_arrays

    _names, _pos, vel, eff, _end = read_servo_joint_arrays(ev["_raw"])
    assert vel == () and eff == ()
    assert buf.nan_filled_frames == 1
    assert buf.real_action_frames == 0


def test_full_18_finite_action_passes_through_untouched():
    buf = X1lRecordingActionBuffer()
    t0 = 1_700_000_000_000_000_000
    obs_pos = _obs_values(0.0)
    act_pos = _action_values(obs_pos, waist_nan=False, delta=0.2)
    act_ev = _joint_event(ACTION_TOPIC, t0, act_pos, driver_wire_copy=True)

    buf.offer(_joint_event(OBSERVATION_TOPIC, t0, obs_pos))
    buf.offer(act_ev)

    out = list(buf.ready(t0 + 100_000_000))
    actions = [ev for ev in out if ev["topic"] == ACTION_TOPIC]
    assert len(actions) == 1
    assert actions[0]["_raw"] == act_ev["_raw"]
    assert actions[0].get("_driver_wire_copy") is True
    assert buf.real_action_frames == 1
    assert buf.nan_filled_frames == 0


def test_early_action_before_first_observation_is_backfilled():
    buf = X1lRecordingActionBuffer()
    t0 = 1_700_000_000_000_000_000
    obs_pos = _obs_values(0.02)
    act_pos = _action_values(obs_pos, waist_nan=True, delta=0.15)

    # Action arrives 5 ms earlier than the very first observation
    buf.offer(_joint_event(ACTION_TOPIC, t0 - 5_000_000, act_pos))
    buf.offer(_joint_event(OBSERVATION_TOPIC, t0, obs_pos))

    out = list(buf.ready(t0 + 100_000_000))
    actions = [ev for ev in out if ev["topic"] == ACTION_TOPIC]
    assert len(actions) == 1
    parsed = read_joint_state(actions[0]["_raw"])
    assert all(math.isfinite(v) for v in parsed.position)
    assert list(parsed.position[:14]) == act_pos[:14]
    assert list(parsed.position[14:]) == obs_pos[14:]
    assert buf.nan_filled_frames == 1
    assert buf.unfilled_action_frames == 0


def test_silent_action_synthesizes_100hz_holds_and_hands_off_cleanly_to_real_action():
    buf = X1lRecordingActionBuffer(synthesize_silent_holds=True)
    t0 = 1_700_000_000_000_000_000
    step_ns = 10_000_000  # 100 Hz

    # Phase 1: 0..90 ms observations only (10 frames), no action
    for i in range(10):
        obs_pos = _obs_values(i * 0.001)
        buf.offer(_joint_event(OBSERVATION_TOPIC, t0 + i * step_ns, obs_pos))

    # Phase 2: 100..150 ms obs + real action (14 arm targets + NaN waist)
    real_arm_by_stamp = {}
    for i in range(10, 16):
        ts = t0 + i * step_ns
        obs_pos = _obs_values(i * 0.001)
        act_pos = _action_values(obs_pos, waist_nan=True, delta=0.4)
        real_arm_by_stamp[ts] = act_pos[:14]
        buf.offer(_joint_event(OBSERVATION_TOPIC, ts, obs_pos))
        buf.offer(_joint_event(ACTION_TOPIC, ts, act_pos))

    # Phase 3: 160..200 ms silent gap (5 obs), then real action resumes at 210 ms
    for i in range(16, 21):
        obs_pos = _obs_values(i * 0.001)
        buf.offer(_joint_event(OBSERVATION_TOPIC, t0 + i * step_ns, obs_pos))

    t_resume = t0 + 21 * step_ns
    obs_resume = _obs_values(0.021)
    act_resume = _action_values(obs_resume, waist_nan=False, delta=0.5)
    buf.offer(_joint_event(OBSERVATION_TOPIC, t_resume, obs_resume))
    buf.offer(_joint_event(ACTION_TOPIC, t_resume, act_resume))

    out = list(buf.ready(t_resume + 100_000_000, final=True))
    actions = [ev for ev in out if ev["topic"] == ACTION_TOPIC]

    stamps = [header_stamp_ns(ev["_raw"], JOINT_TYPE) for ev in actions]
    # Strictly monotonic, no duplicate timestamps
    assert len(stamps) == len(set(stamps))
    assert stamps == sorted(stamps)
    # Phase 1: 0..80 ms (9 holds; 90 ms skipped via 15 ms lookahead right before 100 ms real action)
    # Phase 2: 100..150 ms (6 nan-filled real actions)
    # Phase 3: 160, 170 skipped (<25 ms gap_fill_ns), 180, 190 (2 holds; 200 ms skipped before 210 ms resume)
    # Resume at 210 ms (1 full finite real action) -> 11 + 6 + 1 = 18 frames total.
    assert buf.synthesized_hold_frames == 11
    assert buf.nan_filled_frames == 6
    assert buf.real_action_frames == 1
    assert len(actions) == 18

    for ev in actions:
        parsed = read_joint_state(ev["_raw"])
        assert parsed.name == X1L_ACTION_ORDER
        assert all(math.isfinite(v) for v in parsed.position)
        ts = header_stamp_ns(ev["_raw"], JOINT_TYPE)
        if ts in real_arm_by_stamp:
            assert list(parsed.position[:14]) == real_arm_by_stamp[ts]
        elif ts == t_resume:
            assert list(parsed.position) == act_resume


def test_ordinary_x1l_capture_does_not_activate_for_x1_or_empty_metadata():
    both_topics = [
        (ACTION_TOPIC, JOINT_TYPE),
        (OBSERVATION_TOPIC, JOINT_TYPE),
    ]
    assert ordinary_x1l_capture({"profile_id": "x1l"}, both_topics) is True
    assert ordinary_x1l_capture({"robot_name": "x1l"}, both_topics) is True
    assert ordinary_x1l_capture({"profile_id": "x1"}, both_topics) is False
    assert ordinary_x1l_capture({}, both_topics) is False
    assert ordinary_x1l_capture(None, both_topics) is False
    assert ordinary_x1l_capture({"profile_id": "x1l", "capture_mode": "intervention"}, both_topics) is False
    assert ordinary_x1l_capture({"profile_id": "x1l"}, [(ACTION_TOPIC, JOINT_TYPE)]) is False


def test_topic_recorder_x1l_end_to_end_mcap_no_nan_and_audit_clean(tmp_path):
    topics = [
        {"topic": OBSERVATION_TOPIC, "type": JOINT_TYPE},
        {"topic": ACTION_TOPIC, "type": JOINT_TYPE},
    ]
    recorder = TopicRecorder({"directory": str(tmp_path)}, tmp_path, topics=topics)
    t0 = time.time_ns()
    step_ns = 10_000_000
    expected_real_arms: dict[int, list[float]] = {}
    expected_full: dict[int, list[float]] = {}

    try:
        path = Path(recorder.start("x1l-complete", {"profile_id": "x1l"}))
        # Idle start (3 obs frames at 0, 10, 20 ms)
        for i in range(3):
            ts = t0 + i * step_ns
            assert recorder.record(_joint_event(OBSERVATION_TOPIC, ts, _obs_values(i * 0.001)))

        # NaN waist + real 14-arm targets (30, 40, 50 ms)
        for i in range(3, 6):
            ts = t0 + i * step_ns
            obs_pos = _obs_values(i * 0.001)
            act_pos = _action_values(obs_pos, waist_nan=True, delta=0.3)
            expected_real_arms[ts] = act_pos[:14]
            assert recorder.record(_joint_event(OBSERVATION_TOPIC, ts, obs_pos))
            assert recorder.record(_joint_event(ACTION_TOPIC, ts, act_pos))

        # Full finite 18-joint action (60 ms)
        ts_full = t0 + 6 * step_ns
        obs_full = _obs_values(0.006)
        act_full = _action_values(obs_full, waist_nan=False, delta=0.2)
        expected_full[ts_full] = act_full
        assert recorder.record(_joint_event(OBSERVATION_TOPIC, ts_full, obs_full))
        assert recorder.record(_joint_event(ACTION_TOPIC, ts_full, act_full))

        # Idle gap (70..110 ms, 5 obs frames)
        for i in range(7, 12):
            ts = t0 + i * step_ns
            assert recorder.record(_joint_event(OBSERVATION_TOPIC, ts, _obs_values(i * 0.001)))

        result = recorder.stop()
        assert result["error"] is None

        with path.open("rb") as stream:
            reader = make_reader(stream, validate_crcs=True)
            metadata = {m.name: m.metadata for m in reader.iter_metadata()}
            recorded_actions = []
            for _schema, channel, msg in reader.iter_messages(topics=[ACTION_TOPIC]):
                parsed = read_joint_state(msg.data)
                ts = header_stamp_ns(msg.data, JOINT_TYPE)
                recorded_actions.append((ts, parsed))

        assert "hc_teleop.x1l_action_completion" in metadata
        comp = json.loads(metadata["hc_teleop.x1l_action_completion"]["json"])
        assert comp["real_action_frames"] == 1
        assert comp["nan_filled_frames"] == 3
        assert comp["synthesized_hold_frames"] == 0
        assert comp["synthesize_silent_holds"] is False
        assert comp["unfilled_action_frames"] == 0

        assert "hc_teleop.capture_audit" in metadata
        audit = json.loads(metadata["hc_teleop.capture_audit"]["json"])
        intervals = audit["joint_source_intervals"][ACTION_TOPIC]
        assert intervals["invalid_headers"] == 0
        assert intervals["duplicate_headers"] == 0
        assert intervals["out_of_order_headers"] == 0

        assert len(recorded_actions) == (
            comp["real_action_frames"] + comp["nan_filled_frames"] + comp["synthesized_hold_frames"]
        )
        for ts, parsed in recorded_actions:
            assert parsed.name == X1L_ACTION_ORDER
            assert len(parsed.position) == 18
            assert all(math.isfinite(v) for v in parsed.position)
            if ts in expected_real_arms:
                assert list(parsed.position[:14]) == expected_real_arms[ts]
            elif ts in expected_full:
                assert list(parsed.position) == expected_full[ts]
    finally:
        recorder.shutdown()


def test_topic_player_x1l_raw_replay_blocks_record_only_action_and_observations(tmp_path):
    from unittest.mock import MagicMock
    from middleware.core.recording.topic_player import TopicPlayer

    hands_topic = "/observation/hands/joint_states"
    rhand_action = "/action/right_hand/joint_states"
    ready_topic = "/status/hardware/ready"
    topics = [
        {"topic": OBSERVATION_TOPIC, "type": JOINT_TYPE},
        {"topic": hands_topic, "type": JOINT_TYPE},
        {"topic": ACTION_TOPIC, "type": JOINT_TYPE},
        {"topic": rhand_action, "type": JOINT_TYPE},
        {"topic": ready_topic, "type": "std_msgs/msg/Bool"},
    ]
    recorder = TopicRecorder({"directory": str(tmp_path)}, tmp_path, topics=topics)
    t0 = time.time_ns()
    step_ns = 10_000_000
    try:
        path = Path(recorder.start("x1l-raw-replay", {"profile_id": "x1l"}))
        for i in range(4):
            ts = t0 + i * step_ns
            obs_pos = _obs_values(i * 0.001)
            assert recorder.record(_joint_event(OBSERVATION_TOPIC, ts, obs_pos))
            assert recorder.record(
                _joint_event(hands_topic, ts, [0.1 * i] * 20, names=tuple(f"R_f{j}" for j in range(10)) + tuple(f"L_f{j}" for j in range(10)))
            )
            assert recorder.record(
                _joint_event(rhand_action, ts, [0.2 * i] * 10, names=tuple(f"R_f{j}" for j in range(10)))
            )
            assert recorder.record({"kind": "ros_message", "topic": ready_topic, "msg_type": "std_msgs/msg/Bool", "_raw": b"\x00\x01\x00\x00\x01", "stamp_ns": ts})
            if i == 2:
                act_pos = _action_values(obs_pos, waist_nan=True, delta=0.2)
                assert recorder.record(_joint_event(ACTION_TOPIC, ts, act_pos))
        result = recorder.stop()
        assert result["error"] is None
    finally:
        recorder.shutdown()

    published: list[tuple[str, str, bytes]] = []
    mock_ros = MagicMock()
    mock_ros.supports_replay_alignment = False
    mock_ros.publish_raw = lambda topic, msg_type, raw: published.append((topic, msg_type, raw))

    player = TopicPlayer(
        tmp_path,
        lambda: mock_ros,
        active_profile_provider=lambda: "x1l",
    )
    try:
        player.play(path.name, speed=10.0, mode="raw")
        for _ in range(100):
            if player.status()["state"] in ("completed", "error"):
                break
            time.sleep(0.02)
        status = player.status()
        assert status["state"] == "completed"
        assert status["error"] is None
        pub_topics = {topic for topic, _t, _r in published}
        assert rhand_action in pub_topics
        assert ACTION_TOPIC not in pub_topics
        assert OBSERVATION_TOPIC not in pub_topics
        assert hands_topic not in pub_topics
        assert ready_topic not in pub_topics
    finally:
        player.stop()


def test_default_buffer_never_synthesizes_brake_holds_during_motion_gaps():
    buf = X1lRecordingActionBuffer()
    t0 = 1_700_000_000_000_000_000
    step_ns = 10_000_000  # 100 Hz obs

    # Moving robot at 0.4 rad/s with a 60 ms gap in real /action/joint_states (frames 1..5).
    for i in range(8):
        ts = t0 + i * step_ns
        obs_pos = _obs_values(i * 0.004)
        buf.offer(_joint_event(OBSERVATION_TOPIC, ts, obs_pos))
        if i in (0, 6, 7):
            act_pos = _action_values(obs_pos, waist_nan=False, delta=0.05)
            buf.offer(_joint_event(ACTION_TOPIC, ts, act_pos))

    out = list(buf.ready(t0 + 200_000_000, final=True))
    actions = [ev for ev in out if ev["topic"] == ACTION_TOPIC]
    assert len(actions) == 3
    assert buf.synthesized_hold_frames == 0
    assert buf.real_action_frames == 3
    for ev in actions:
        assert not ev.get("_x1l_synthesized_hold")
