"""Tests for X1L control-layer release-latched measured hold (0 NaN, 0 split, 0 creep)."""
from __future__ import annotations

import math
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

pytest.importorskip("sensor_msgs.msg")
from builtin_interfaces.msg import Time
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState

from middleware.core.control.command_dispatcher import CommandDispatcher
from middleware.core.recording.recording_cdr import trim_joint_state_cdr
from middleware.core.recording.topic_player import TopicPlayer
from middleware.core.recording.topic_recorder import RECORDING_METADATA_NAME, TopicRecorder
from middleware.core.robot.x1l_action import (
    X1L_ACTION_JOINTS,
    resolve_x1l_action_positions,
    x1l_action_positions,
)

ROOT = Path(__file__).resolve().parents[1]
ACTION_TOPIC = "/action/joint_states"
FEEDBACK_TOPIC = "/observation/joint_states"
JOINT_TYPE = "sensor_msgs/msg/JointState"


def _x1l_names() -> tuple[str, ...]:
    cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text(encoding="utf-8"))
    return tuple(cfg["ros"]["command_mux"]["expected_joints"])


def _joint_msg(names, positions, *, sec=10, nanosec=0, frame_id=""):
    msg = JointState(name=list(names), position=list(positions))
    msg.header.stamp = Time(sec=sec, nanosec=nanosec)
    msg.header.frame_id = frame_id
    return msg


def test_resolve_x1l_action_positions_latches_release_and_prevents_creep():
    names = _x1l_names()
    obs1 = {n: 0.1 + 0.01 * i for i, n in enumerate(names)}
    req_arms = {n: 0.25 for n in names[:14]}

    # 1. Initial arm-only request latches waist from obs1 once.
    pos1, holds1 = resolve_x1l_action_positions(names, req_arms, obs1, {})
    assert all(math.isfinite(q) for q in pos1)
    assert pos1[:14] == pytest.approx([0.25] * 14)
    assert pos1[14:] == pytest.approx([obs1[n] for n in names[14:]])
    assert set(holds1) == set(names[14:])

    # 2. Subsequent obs sag must NOT drift the latched waist target.
    obs_sag = {**obs1, "JGJ_Joint": obs1["JGJ_Joint"] - 0.03, "QGJ_Joint": obs1["QGJ_Joint"] + 0.04}
    pos2, holds2 = resolve_x1l_action_positions(names, req_arms, obs_sag, holds1)
    assert pos2[14:] == pytest.approx(pos1[14:])
    assert holds2 == holds1

    # 3. Actively commanding full 18 axes clears all release holds.
    req_full = {**req_arms, **{n: -0.05 for n in names[14:]}}
    pos3, holds3 = resolve_x1l_action_positions(names, req_full, obs_sag, holds2)
    assert pos3[14:] == pytest.approx([-0.05] * 4)
    assert holds3 == {}

    # 4. Releasing waist again latches the NEW current obs (not stale -0.05 and not ancient obs1).
    pos4, holds4 = resolve_x1l_action_positions(names, req_arms, obs_sag, holds3)
    assert pos4[14:] == pytest.approx([obs_sag[n] for n in names[14:]])
    assert set(holds4) == set(names[14:])

    # 5. Missing or non-finite obs rejects instead of fabricating zeros.
    obs_bad = dict(obs_sag)
    obs_bad["QG_Joint"] = math.nan
    assert resolve_x1l_action_positions(names, req_arms, obs_bad, holds4) is None
    assert x1l_action_positions(names, req_arms, obs_bad, holds4) is None


def test_x1l_control_to_mcap_exact_wire_parity_and_drive_replay(tmp_path):
    from middleware.core.control.ros_bridge import RosBridge

    names = _x1l_names()
    mux_cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text(encoding="utf-8"))["ros"]["command_mux"]
    bridge = RosBridge({"command_mux": {**mux_cfg, "source": "vr"}, "enabled": False}, lambda *_: None)
    now = [100.0]
    bridge._ros_now = lambda: now[0]
    bridge.receive_hardware_ready(True)
    assert frozenset(CommandDispatcher.expected_action_joints(bridge)) == X1L_ACTION_JOINTS

    obs_vec = [0.05 * (i + 1) for i in range(18)]
    assert CommandDispatcher.observe_joint_state(bridge, _joint_msg(names, obs_vec, sec=100, nanosec=1))

    sent: list[JointState] = []
    # Step A: full 18-axis command (moving waist to -0.45)
    assert bridge.forward_live_command("vr", _joint_msg(names, [0.1] * 14 + [-0.45, 0.90, -0.45, 0.10], sec=100, nanosec=2_000_000), sent.append)
    # Step B: release waist clutch -> 14-axis arm command; must latch obs_vec[14:] (not stale -0.45!)
    assert bridge.forward_live_command("vr", _joint_msg(names[:14], [0.22] * 14, sec=100, nanosec=12_000_000), sent.append)
    # Step C: obs sags slightly while waist still released -> action stays constant at obs_vec[14:]
    obs_sag = [*obs_vec[:14], *(v - 0.02 for v in obs_vec[14:])]
    assert CommandDispatcher.observe_joint_state(bridge, _joint_msg(names, obs_sag, sec=100, nanosec=18_000_000))
    assert bridge.forward_live_command("vr", _joint_msg(names[:14], [0.24] * 14, sec=100, nanosec=22_000_000), sent.append)

    wire_payloads = [trim_joint_state_cdr(bytes(serialize_message(m))) for m in sent]
    obs_raw = trim_joint_state_cdr(bytes(serialize_message(_joint_msg(names, obs_vec, sec=100, nanosec=1))))

    topics = [
        {"topic": FEEDBACK_TOPIC, "type": JOINT_TYPE},
        {"topic": ACTION_TOPIC, "type": JOINT_TYPE},
    ]
    recorder = TopicRecorder({"directory": str(tmp_path), "startup_align_timeout_sec": 0.0}, tmp_path, topics=topics)
    try:
        path = Path(recorder.start("x1l-exact.mcap", metadata={"profile_id": "x1l"}))
        base_ns = time.time_ns()
        assert recorder.record({"kind": "ros_message", "topic": FEEDBACK_TOPIC, "msg_type": JOINT_TYPE, "_raw": obs_raw, "stamp_ns": base_ns})
        for idx, raw in enumerate(wire_payloads):
            assert recorder.record({"kind": "ros_message", "topic": ACTION_TOPIC, "msg_type": JOINT_TYPE, "_raw": raw, "stamp_ns": base_ns + (idx + 1) * 10_000_000})
        assert recorder.stop()["error"] is None
    finally:
        recorder.shutdown()

    with path.open("rb") as stream:
        reader = make_reader(stream, validate_crcs=True)
        meta_names = {r.name for r in reader.iter_metadata()}
        assert "hc_teleop.session" in meta_names
        assert "hc_teleop.record_only" not in meta_names
        channel_topics = {ch.topic for ch in reader.get_summary().channels.values()}
        assert channel_topics == {FEEDBACK_TOPIC, ACTION_TOPIC}
        recorded_raws = [bytes(msg.data) for _, ch, msg in reader.iter_messages(topics=[ACTION_TOPIC])]

    # Exact byte-for-byte parity between online ROS wire & recorded MCAP, 0 NaN.
    assert recorded_raws == wire_payloads
    decoded = [deserialize_message(raw, JointState) for raw in recorded_raws]
    assert all(all(math.isfinite(q) for q in m.position) and list(m.name) == list(names) for m in decoded)
    assert list(decoded[1].position[14:]) == pytest.approx(obs_vec[14:])
    assert list(decoded[2].position[14:]) == pytest.approx(obs_vec[14:])

    # TopicPlayer drive replay reproduces exact commands without any remap tricks.
    replayed = []
    mock_ros = SimpleNamespace(
        publish_raw=lambda topic, kind, raw: replayed.append((topic, bytes(raw))),
        begin_replay=lambda: True,
        end_replay=lambda **_kw: None,
        publish=lambda *_a: None,
    )
    player = TopicPlayer(tmp_path, lambda: mock_ros, active_profile_provider=lambda: "x1l")
    try:
        player.play(path.name, speed=20.0, mode="drive")
        for _ in range(100):
            if player.status()["state"] == "completed":
                break
            time.sleep(0.02)
        assert player.status()["state"] == "completed"
    finally:
        player.stop()

    assert [t for t, _ in replayed] == [ACTION_TOPIC] * 3
    assert [raw for _, raw in replayed] == wire_payloads


def test_x1l_legacy_control_real_publisher_and_dagger_zero_nan(tmp_path, monkeypatch):
    """Verify real rclpy.Publisher, LegacyTopicControl, DatasetTopics waist projection, DAgger holds, and MCAP all produce 0 NaN."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from middleware.core.control.handover_hold import HandoverHoldController
    from middleware.core.control.legacy_control import LegacyTopicControl
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.recording.dataset_topics import DatasetTopics
    from middleware.core.recording.publication_capture import PublicationCapture

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    profile_dir = ROOT / "adapters/robots/x1l"
    mw_cfg = yaml.safe_load((profile_dir / "middleware.yaml").read_text(encoding="utf-8"))["ros"]
    names = tuple(mw_cfg["command_mux"]["expected_joints"])

    bridge_cfg = {
        **mw_cfg,
        "domain_id": 227,
        "legacy_control_profile": str(profile_dir),
    }

    ctx = Context()
    rclpy.init(args=[], context=ctx, domain_id=227)
    executor = SingleThreadedExecutor(context=ctx)
    node = rclpy.create_node("x1l_parity_ctrl", context=ctx, enable_rosout=False, start_parameter_services=False)
    observer = rclpy.create_node("x1l_parity_obs", context=ctx, enable_rosout=False, start_parameter_services=False)
    executor.add_node(node)
    executor.add_node(observer)

    real_pub = node.create_publisher(JointState, ACTION_TOPIC, 10)
    dds_actions: list[JointState] = []
    dds_waists: list[JointState] = []
    observer.create_subscription(JointState, ACTION_TOPIC, dds_actions.append, 10)
    dataset = DatasetTopics(
        observer,
        {
            "joint_groups": {
                "left_arm": list(names[7:14]),
                "right_arm": list(names[:7]),
                "waist": list(names[14:18]),
            },
        },
    )
    observer.create_subscription(JointState, "/action/waist/joint_states", dds_waists.append, 10)

    recorder = TopicRecorder(
        {"directory": str(tmp_path), "format": "mcap", "startup_align_timeout_sec": 0.0},
        tmp_path,
        topics=[
            {"topic": FEEDBACK_TOPIC, "type": JOINT_TYPE},
            {"topic": ACTION_TOPIC, "type": JOINT_TYPE},
        ],
    )
    capture = PublicationCapture(recorder, pre_roll_s=0.0)
    recorder.publication_capture = capture

    def _spin_for(count: int, target: list[JointState], timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while len(target) < count and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

    try:
        bridge = RosBridge(bridge_cfg, lambda *_: None)
        bridge._command_callback_group = None
        bridge._hand_command_callback_group = None
        bridge._ownership_callback_group = None
        bridge._telemetry_callback_group = None
        bridge._publication_capture = capture
        bridge.receive_hardware_ready(True)
        ltc = LegacyTopicControl(node, bridge, real_pub)
        bridge._boundary = ltc

        # Wait briefly for DDS discovery between publisher and subscribers.
        deadline = time.monotonic() + 2.0
        while (real_pub.get_subscription_count() < 2 or dataset.publishers["/action/waist/joint_states"].get_subscription_count() < 1) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert real_pub.get_subscription_count() >= 2

        path = Path(recorder.start("x1l-legacy-dagger.mcap", metadata={"profile_id": "x1l"}))

        now_ns = node.get_clock().now().nanoseconds
        sec, nsec = divmod(now_ns, 1_000_000_000)
        obs_vec = [0.02 * (i + 1) for i in range(18)]
        obs_msg = _joint_msg(names, obs_vec, sec=sec, nanosec=nsec)
        ltc.state(obs_msg)
        bridge._mux_observation_joints = (dict(zip(names, obs_vec)), time.monotonic())
        assert recorder.record({
            "kind": "ros_message",
            "topic": FEEDBACK_TOPIC,
            "msg_type": JOINT_TYPE,
            "_raw": trim_joint_state_cdr(bytes(serialize_message(obs_msg))),
            "stamp_ns": time.time_ns(),
        })

        # 1. Ordinary VR 14-arm command -> LegacyTopicControl.prepare_publication pre-serialization path on real rclpy.Publisher
        arm14_names = names[:14]
        s1, n1 = divmod(now_ns + 10_000_000, 1_000_000_000)
        cmd14_1 = _joint_msg(arm14_names, [0.02 * (i + 1) + 0.002 for i in range(14)], sec=s1, nanosec=n1)
        assert bridge.forward_live_command("vr", cmd14_1, ltc.publish_selected)
        _spin_for(1, dds_actions)
        _spin_for(1, dds_waists)
        assert len(dds_actions) == 1
        assert len(dds_waists) == 1
        assert list(dds_actions[-1].name) == list(names)
        assert all(math.isfinite(v) for v in dds_actions[-1].position)
        assert list(dds_actions[-1].position[14:]) == pytest.approx(obs_vec[14:])
        assert list(dds_waists[-1].position) == pytest.approx(obs_vec[14:])

        # 2. DAgger TAKEOVER handover hold (HandoverHoldController.begin_hold + tick_hold)
        now_ns2 = node.get_clock().now().nanoseconds
        bridge.ownership.enable(dagger_enabled=True)
        for peer in bridge.ownership.required_peers:
            bridge.ownership.peer(peer, f"{peer}-1")
        ros_ns = bridge.ownership.ros_clock() + 1_000_000
        assert bridge.ownership.input(device_instance="vr", sequence=1, valid=True, gripped=False, stamp_ns=ros_ns)
        assert bridge.ownership.input(device_instance="vr", sequence=2, valid=True, gripped=True, stamp_ns=ros_ns + 1_000_000)
        if bridge.ownership.state != "TAKEOVER":
            assert bridge.ownership.takeover()
        if bridge._takeover_hold is None:
            HandoverHoldController.begin_hold(bridge, "takeover")
        assert bridge._takeover_hold is not None
        bridge._takeover_hold.next_send_ns = 0
        HandoverHoldController.tick_hold(bridge, "_takeover_hold")
        _spin_for(2, dds_actions)
        _spin_for(2, dds_waists)
        assert len(dds_actions) == 2
        assert list(dds_actions[-1].name) == list(names)
        assert all(math.isfinite(v) for v in dds_actions[-1].position)
        assert list(dds_actions[-1].position[14:]) == pytest.approx(obs_vec[14:])

        # 3. DAgger ownership.active 14-arm command -> LegacyTopicControl.prepare() pads 4 waist NaNs -> must resolve to finite hold
        for _phase in ("revoke", "permit"):
            for peer in bridge.ownership.required_peers:
                bridge.ownership.acknowledge(bridge.ownership.token, bridge.ownership.phase, peer, f"{peer}-1")
            bridge.ownership.advance(control_ready=True, manual_ready=True)
        bridge._command_output_enabled = True
        s3, n3 = divmod(max(node.get_clock().now().nanoseconds, int(bridge.ownership.cutoff_ns)) + 20_000_000, 1_000_000_000)
        cmd14_3 = _joint_msg(arm14_names, [0.02 * (i + 1) + 0.004 for i in range(14)], sec=s3, nanosec=n3)
        ltc.receive_owned(cmd14_3, bridge.ownership.token)
        _spin_for(3, dds_actions)
        _spin_for(3, dds_waists)
        assert len(dds_actions) == 3
        assert len(dds_waists) == 3
        assert list(dds_actions[-1].name) == list(names)
        assert all(math.isfinite(v) for v in dds_actions[-1].position)
        assert list(dds_actions[-1].position[14:]) == pytest.approx(obs_vec[14:])

        assert recorder.stop()["error"] is None
        with path.open("rb") as stream:
            mcap_raws = [bytes(m.data) for _, ch, m in make_reader(stream, validate_crcs=True).iter_messages(topics=[ACTION_TOPIC])]
        assert len(mcap_raws) == 3
        mcap_msgs = [deserialize_message(raw, JointState) for raw in mcap_raws]
        for msg in mcap_msgs:
            assert list(msg.name) == list(names)
            assert all(math.isfinite(v) for v in msg.position)
            assert list(msg.position[14:]) == pytest.approx(obs_vec[14:])
        for dds_msg, mcap_msg in zip(dds_actions, mcap_msgs):
            assert mcap_msg.header.stamp == dds_msg.header.stamp
            assert mcap_msg.header.frame_id == dds_msg.header.frame_id
            assert list(mcap_msg.name) == list(dds_msg.name)
            assert list(mcap_msg.position) == pytest.approx(list(dds_msg.position), abs=0.0)
            assert list(mcap_msg.velocity) == list(dds_msg.velocity)
            assert list(mcap_msg.effort) == list(dds_msg.effort)
    finally:
        recorder.shutdown()
        executor.shutdown(timeout_sec=1.0)
        observer.destroy_node()
        node.destroy_node()
        ctx.try_shutdown()



def test_all_shipped_and_future_profiles_auto_derive_zero_nan_hold_and_readers(tmp_path):
    """Any existing or newly added robot profile gets fixed-schema 0-NaN hold without code edits."""
    import shutil
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.recording.ros_recording_executor import recording_reader_groups
    from middleware.core.robot.action_hold import load_profile_action_schema

    for profile_name, expected_len in (("x1", 17), ("x1l", 18), ("HC_REALMAN", 12)):
        profile_dir = ROOT / "adapters/robots" / profile_name
        schema, arms, _ = load_profile_action_schema(profile_dir)
        assert len(schema) == expected_len
        # Even when command_mux.expected_joints is omitted, active_profile_dir auto-derives it.
        bridge = RosBridge(
            {"active_profile_dir": str(profile_dir), "command_mux": {"enabled": True, "source": "vr"}, "enabled": False},
            lambda *_: None,
        )
        bridge._ros_now = lambda: 100.0
        bridge.receive_hardware_ready(True)
        derived = CommandDispatcher.expected_action_joints(bridge)
        assert derived == schema
        obs = [0.05 * (i + 1) for i in range(len(derived))]
        assert CommandDispatcher.observe_joint_state(bridge, _joint_msg(derived, obs, sec=100, nanosec=1))
        sent: list[JointState] = []
        arm_list = [n for n in derived if n in arms]
        assert bridge.forward_live_command("vr", _joint_msg(arm_list, [0.11] * len(arm_list), sec=100, nanosec=2_000_000), sent.append)
        assert len(sent) == 1
        assert list(sent[-1].name) == list(derived)
        assert all(math.isfinite(q) for q in sent[-1].position)

    # Create a brand-new synthetic 20-DoF future robot profile (14 arms + 4 waist + 2 neck, no expected_joints in middleware.yaml)
    future_dir = tmp_path / "future_20dof"
    future_dir.mkdir()
    shutil.copyfile(ROOT / "adapters/robots/x1l/arm_teleop.yaml", future_dir / "arm_teleop.yaml")
    teleop = yaml.safe_load((future_dir / "arm_teleop.yaml").read_text(encoding="utf-8"))
    teleop["body"]["neck_tracking_enabled"] = True
    teleop["body"]["neck_joint_names"] = ["Future_Neck_Yaw", "Future_Neck_Pitch"]
    teleop["robot"]["initial_joints"]["Future_Neck_Yaw"] = 0.0
    teleop["robot"]["initial_joints"]["Future_Neck_Pitch"] = 0.0
    (future_dir / "arm_teleop.yaml").write_text(yaml.safe_dump(teleop, sort_keys=False), encoding="utf-8")
    mw = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text(encoding="utf-8"))
    mw["ros"]["command_mux"].pop("expected_joints", None)
    mw["ros"]["intervention"]["legacy_topics"] = False
    (future_dir / "middleware.yaml").write_text(yaml.safe_dump(mw, sort_keys=False), encoding="utf-8")

    bridge = RosBridge(
        {"active_profile_dir": str(future_dir), "command_mux": {"enabled": True, "source": "vr"}, "enabled": False},
        lambda *_: None,
    )
    bridge._ros_now = lambda: 100.0
    bridge.receive_hardware_ready(True)
    derived = CommandDispatcher.expected_action_joints(bridge)
    assert len(derived) == 20
    assert derived[-2:] == ("Future_Neck_Yaw", "Future_Neck_Pitch")

    obs1 = [0.02 * (i + 1) for i in range(20)]
    assert CommandDispatcher.observe_joint_state(bridge, _joint_msg(derived, obs1, sec=100, nanosec=1))
    sent_future: list[JointState] = []
    assert bridge.forward_live_command("vr", _joint_msg(derived[:14], [0.25] * 14, sec=100, nanosec=2_000_000), sent_future.append)
    assert list(sent_future[-1].name) == list(derived)
    assert sent_future[-1].position[:14] == pytest.approx([0.25] * 14)
    assert sent_future[-1].position[14:] == pytest.approx(obs1[14:])

    # Subsequent obs sag must not creep the 6 latched waist+neck holds.
    obs_sag = [*obs1[:14], *(v - 0.03 for v in obs1[14:])]
    assert CommandDispatcher.observe_joint_state(bridge, _joint_msg(derived, obs_sag, sec=100, nanosec=3_000_000))
    assert bridge.forward_live_command("vr", _joint_msg(derived[:14], [0.26] * 14, sec=100, nanosec=4_000_000), sent_future.append)
    assert sent_future[-1].position[14:] == pytest.approx(obs1[14:])

    # Active 20-axis command clears holds; epoch bump resets holds.
    assert bridge.forward_live_command("vr", _joint_msg(derived, [0.3] * 20, sec=100, nanosec=5_000_000), sent_future.append)
    assert bridge._release_latched_holds == {}
    prev_epoch = bridge._output_epoch
    bridge.emergency_stop("/control/emergency_stop", "reset test")
    assert bridge._output_epoch > prev_epoch

    # Reader groups split automatically for any future profile without hardcoded names.
    groups = recording_reader_groups(
        {"active_profile_dir": str(future_dir)},
        [
            {"topic": "/observation/joint_states", "type": "sensor_msgs/msg/JointState", "outputs": ["record"]},
            {"topic": "/observation/cameras/head/color/compressed", "type": "sensor_msgs/msg/CompressedImage", "outputs": ["record"]},
        ],
    )
    assert [name for name, _ in groups] == ["small", "images"]
