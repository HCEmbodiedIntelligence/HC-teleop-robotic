"""Exercise ordinary VR on all supported robot profiles in isolation with synthetic feedback and targets."""

import copy
import json
import os
from pathlib import Path
from unittest.mock import Mock

import pytest


@pytest.fixture(scope="module", autouse=True)
def _ros_module_context():
    import rclpy

    prev_qos_obs = os.environ.get("HC_QOS_EVENT_OBSERVER")
    os.environ["HC_QOS_EVENT_OBSERVER"] = "0"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    domain = os.getenv("ROS_DOMAIN_ID", "")
    if not domain.isdecimal() or not 200 <= int(domain) <= 232 or domain == "229":
        os.environ["ROS_DOMAIN_ID"] = "226"
    if not rclpy.ok():
        rclpy.init(args=[])
    try:
        yield
    finally:
        if prev_qos_obs is None:
            os.environ.pop("HC_QOS_EVENT_OBSERVER", None)
        else:
            os.environ["HC_QOS_EVENT_OBSERVER"] = prev_qos_obs
        if rclpy.ok():
            rclpy.shutdown()


@pytest.fixture(scope="module")
def _teleop_pool(_ros_module_context, tmp_path_factory):
    from adapters.core.arm_teleop_node import RobotArmTeleopNode

    tmp_dir = tmp_path_factory.mktemp("measured_hold_pool")
    pool = {}
    try:
        for key in ("HC_REALMAN", "x1", "openarmx", "tool"):
            custom = key == "tool"
            profile = "HC_REALMAN" if custom else key
            config = Path(__file__).resolve().parents[1] / "adapters/robots" / profile / "arm_teleop.yaml"
            if custom:
                import yaml
                cfg = yaml.safe_load(config.read_text())
                cfg["robot"]["urdf_path"] = str(config.parent / cfg["robot"]["urdf_path"])
                hand = cfg["grippers"].pop("right")
                del cfg["grippers"]["left"]
                hand.update(vr_controller="right", finger_topic="/action/tool_hand/joint_states")
                cfg["grippers"]["tool"] = hand
                config = tmp_dir / "single-tool.yaml"
                config.write_text(yaml.safe_dump(cfg))
            node = RobotArmTeleopNode(
                str(config),
                backend="v23",
                enable_rosout=False,
                start_parameter_services=False,
                start_control_services=False,
            )
            pool[key] = (
                node,
                {
                    "get_clock": node.get_clock,
                    "monotonic": node._monotonic,
                    "hand_trigger_pub": getattr(node, "hand_trigger_pub", None),
                    "solver_reset_pub": getattr(node, "solver_reset_pub", None),
                    "solver_clutch_pub": getattr(node, "solver_clutch_pub", None),
                    "finger_sides": tuple(node.finger_pubs.keys()),
                    "intervention": node.intervention,
                    "hand_static": copy.deepcopy(
                        (
                            node._hand_retarget_sides,
                            node._hand_retarget_config,
                            node._hand_finger_limits,
                            node._gripper_open_closed,
                        )
                    ),
                    "collision_static": (
                        node._cpp_collision_guard,
                        list(node.collision_pairs),
                        dict(node.collision_clearances),
                        set(node.collision_links),
                    ),
                },
            )
        yield pool
    finally:
        for node, _meta in pool.values():
            try:
                node.destroy_node()
            except Exception:
                pass


@pytest.fixture(params=["HC_REALMAN", "x1", "openarmx"])
def teleop(request, _teleop_pool):
    from adapters.core.intervention import ClutchInput
    from adapters.core.pybullet_kinematics import reset_named_joints

    # This node runs without a ROS executor, hardware driver, or solver.
    node, meta = _teleop_pool[request.param]
    node.get_clock = meta["get_clock"]
    node._monotonic = meta["monotonic"]
    node.hand_trigger_pub = meta["hand_trigger_pub"]
    node.solver_reset_pub = meta["solver_reset_pub"]
    node.solver_clutch_pub = meta["solver_clutch_pub"]
    node._init_runtime_state()
    (
        node._hand_retarget_sides,
        node._hand_retarget_config,
        node._hand_finger_limits,
        node._gripper_open_closed,
    ) = copy.deepcopy(meta["hand_static"])
    (
        node._cpp_collision_guard,
        node.collision_pairs,
        node.collision_clearances,
        node.collision_links,
    ) = (
        meta["collision_static"][0],
        list(meta["collision_static"][1]),
        dict(meta["collision_static"][2]),
        set(meta["collision_static"][3]),
    )
    reset_named_joints(node, node.initial_joints.keys(), node.initial_joints)
    node.arms = {
        side: node._create_arm(side, arm_cfg)
        for side, arm_cfg in node.config["arms"].items()
    }
    node.body = node._create_body(node.body_config)
    node.neck_reference_head = None
    node.base_yaw_alignment_offset = 0.0
    iv = meta["intervention"]
    node.intervention = iv
    if iv is not None:
        iv.active = iv.granted = iv.valid = False
        iv.token = None
        iv.phase = ""
        iv.ack_error = ""
        iv.permit_stamp = 0
        iv.cutoff = 0
        iv.permit_time = float("-inf")
        iv.last_input = float("-inf")
        iv._pause_held = iv._resume_held = iv._resume_armed = False
        iv.input = ClutchInput(node.control)
        iv.grippers.clear()
        iv.triggers.clear()
        iv.grip_targets.clear()
        iv.hand_feedback.clear()
        iv.hand_commands.clear()
        iv._raw_hand_feedback.clear()
        iv._raw_hand_commands.clear()
    node.initial_homing_done = True
    node.enabled = node.hardware_ready = True
    # Advance this clock explicitly when testing input or solver dropout.
    node._monotonic = Mock(return_value=node._monotonic())
    node.command_pub = Mock()
    node.finger_pubs = {side: Mock() for side in meta["finger_sides"]}
    yield node


def arm_message(node, position, *, age_ns=0):
    from rclpy.time import Time
    from sensor_msgs.msg import JointState

    names = [name for arm in node.arms.values() for name in arm.joint_names]
    msg = JointState(name=names, position=[float(position)] * len(names))
    msg.header.stamp = Time(nanoseconds=node.get_clock().now().nanoseconds - age_ns).to_msg()
    return msg


def feedback_message(node, position, *, age_ns=0):
    msg = arm_message(node, position, age_ns=age_ns)
    for name, value in node.initial_joints.items():
        if name not in msg.name:
            msg.name.append(name)
            msg.position.append(float(value))
    return msg


def set_grip(node, pressed, *, trigger=0.0, left_grip=False):
    from std_msgs.msg import String

    pose = {"position": [.1, .2, .3], "quaternion": [0, 0, 0, 1]}
    node._vr_data_callback(String(data=json.dumps({
        "tracking": dict.fromkeys(("head", "left", "right"), True),
        "poses": dict.fromkeys(("head", "left", "right"), pose),
        "inputs": {
            "right": {"grip": float(pressed), "trigger": trigger, "primary_axis": [0, 0]},
            "left": {"grip": float(left_grip), "primary_axis": [0, 0]},
        },
    })))


def assert_only_measured(node, feedback, expected=None):
    node.command_pub.publish.assert_called_once()
    sent = node.command_pub.publish.call_args.args[0]
    arms = {name for arm in node.arms.values() for name in arm.joint_names}
    actual = dict(zip(sent.name, sent.position))
    source = feedback if expected is None else expected
    if isinstance(source, dict):
        expected_map = source
    else:
        expected_map = dict(zip(source.name, source.position))
    assert len(actual) == len(sent.name)
    assert {name: actual[name] for name in arms} == {name: expected_map[name] for name in arms}
    assert sent.header.stamp == feedback.header.stamp
    node.command_pub.publish.reset_mock()


def test_feedback_alone_drives_idle_without_replaying_solver_target(teleop):
    latched = None
    for measured in (.08, .12, -.05):
        teleop._monotonic.return_value += teleop.idle_holds.period
        feedback = feedback_message(teleop, measured)
        if latched is None:
            latched = feedback
        teleop._joint_state_callback(feedback)
        assert_only_measured(teleop, feedback, expected=latched)
        teleop._generic_command_callback(arm_message(teleop, .6))
        teleop.command_pub.publish.assert_not_called()


@pytest.mark.parametrize("idle_cause", ["released", "stale_input", "stale_tracking", "stalled_solver"])
def test_idle_transitions_and_return_to_active_solver(teleop, idle_cause):
    teleop._joint_state_callback(feedback_message(teleop, .08))
    teleop.command_pub.publish.reset_mock()
    set_grip(teleop, True)
    teleop._control_tick()
    assert teleop.arms["right"].active
    target = arm_message(teleop, .2)
    teleop._generic_command_callback(target)
    sent = teleop.command_pub.publish.call_args.args[0]
    assert dict(zip(sent.name, sent.position))[teleop.arms["right"].joint_names[0]] == .2
    teleop.command_pub.publish.reset_mock()

    teleop._joint_state_callback(feedback_message(teleop, .1))
    teleop.command_pub.publish.assert_not_called()

    if idle_cause == "released":
        set_grip(teleop, False)
    elif idle_cause == "stale_input":
        teleop.arms["right"].joy_stamp -= 2.
    elif idle_cause == "stale_tracking":
        for arm in teleop.arms.values():
            arm.pose_stamp -= 2.
    else:
        # The VR handset continues sending good poses, but the solver falls silent.
        teleop._monotonic.return_value += teleop._measured_arm_hold_solver_stall_sec()
        set_grip(teleop, True)
    # The feedback callback may run before the next control tick changes active flags.
    # Latched hold ramps smoothly from last_command (0.2) toward measured (-0.06) at <= 0.08 rad/tick.
    for expected_step in (0.12, 0.04, -0.04, -0.06):
        teleop._monotonic.return_value += teleop.idle_holds.period
        feedback = feedback_message(teleop, -.06)
        teleop._joint_state_callback(feedback)
        teleop.command_pub.publish.assert_called_once()
        sent_hold = teleop.command_pub.publish.call_args.args[0]
        actual_hold = dict(zip(sent_hold.name, sent_hold.position))
        for arm in teleop.arms.values():
            for name in arm.joint_names:
                assert actual_hold[name] == pytest.approx(expected_step)
        assert sent_hold.header.stamp == feedback.header.stamp
        teleop.command_pub.publish.reset_mock()
    teleop._generic_command_callback(target)
    teleop.command_pub.publish.assert_not_called()
    set_grip(teleop, True)
    teleop._control_tick()
    teleop._generic_command_callback(arm_message(teleop, .15))
    sent = teleop.command_pub.publish.call_args.args[0]
    assert dict(zip(sent.name, sent.position))[teleop.arms["right"].joint_names[0]] == .15


def test_recovering_solver_one_sample_behind_measured_hold(teleop):
    from rclpy.time import Time

    base = teleop.get_clock().now().nanoseconds
    clock = Mock()
    clock.now.return_value = Time(nanoseconds=base)
    teleop.get_clock = Mock(return_value=clock)
    initial = feedback_message(teleop, .12)
    teleop._joint_state_callback(initial)
    assert_only_measured(teleop, initial)
    set_grip(teleop, True)
    teleop._control_tick()

    late = arm_message(teleop, .2, age_ns=3_000_000)
    teleop._generic_command_callback(late)
    teleop.command_pub.publish.assert_not_called()
    clock.now.return_value = Time(nanoseconds=base + 10_000_000)
    teleop._monotonic.return_value += .01
    teleop._joint_state_callback(feedback_message(teleop, .13))
    teleop.command_pub.publish.assert_not_called()
    ready = arm_message(teleop, .22, age_ns=3_000_000)
    teleop._generic_command_callback(ready)
    teleop.command_pub.publish.assert_called_once()
    sent = teleop.command_pub.publish.call_args.args[0]
    assert sent.header.stamp == ready.header.stamp
    assert dict(zip(sent.name, sent.position))[teleop.arms["right"].joint_names[0]] == .22


@pytest.mark.parametrize(("offset_ns", "valid"), [
    (0, True), (1, False), (70_000_000, False),
])
def test_measured_hold_feedback_age_boundary(teleop, offset_ns, valid):
    # No earlier sample has been seen: rejection must come from age, not reordering.
    clock = Mock()
    clock.now.return_value = teleop.get_clock().now()
    teleop.get_clock = Mock(return_value=clock)
    age_ns = teleop._measured_arm_hold_max_age_ns() + offset_ns
    feedback = feedback_message(teleop, -.1, age_ns=age_ns)
    teleop._joint_state_callback(feedback)
    if valid:
        assert_only_measured(teleop, feedback)
    else:
        teleop.command_pub.publish.assert_not_called()


def test_single_tracked_hand_cannot_reuse_100ms_feedback(teleop):
    from rclpy.time import Time

    base = teleop.get_clock().now().nanoseconds
    clock = Mock()
    clock.now.return_value = Time(nanoseconds=base)
    teleop.get_clock = Mock(return_value=clock)
    teleop._joint_state_callback(feedback_message(teleop, -.05))
    teleop.command_pub.publish.reset_mock()
    set_grip(teleop, True)
    teleop._control_tick()
    teleop.arms["left"].pose_stamp -= 2.0

    stale_age_ns = teleop._measured_arm_hold_max_age_ns() + 70_000_000
    clock.now.return_value = Time(nanoseconds=base + stale_age_ns + 100_000_000)
    feedback = feedback_message(teleop, -.33, age_ns=stale_age_ns)
    teleop._joint_state_callback(feedback)
    teleop._generic_command_callback(arm_message(teleop, .18))
    teleop.command_pub.publish.assert_not_called()


def test_future_solver_stamp_does_not_block_subsequent_holds(teleop):
    latched = feedback_message(teleop, -.1)
    teleop._joint_state_callback(latched)
    teleop.command_pub.publish.reset_mock()
    set_grip(teleop, True)
    teleop._control_tick()
    teleop._generic_command_callback(arm_message(teleop, .4, age_ns=-10_000_000_000))
    teleop.command_pub.publish.assert_not_called()
    set_grip(teleop, False)
    for position in (.02, -.06):
        teleop._monotonic.return_value += teleop.idle_holds.period
        feedback = feedback_message(teleop, position)
        teleop._joint_state_callback(feedback)
        assert_only_measured(teleop, feedback, expected=latched)


def test_single_tracked_hand_keeps_its_solver_target(teleop):
    teleop._joint_state_callback(feedback_message(teleop, .08))
    set_grip(teleop, True)
    teleop._control_tick()
    teleop.arms["left"].pose_stamp -= 2.0
    teleop._joint_state_callback(feedback_message(teleop, -.12))
    teleop.command_pub.publish.reset_mock()
    teleop._generic_command_callback(arm_message(teleop, .22))
    teleop.command_pub.publish.assert_called_once()
    sent = teleop.command_pub.publish.call_args.args[0]
    by_name = dict(zip(sent.name, sent.position))
    for name in teleop.arms["right"].joint_names:
        assert by_name[name] == .22
    for name in teleop.arms["left"].joint_names:
        assert by_name[name] == .08


@pytest.mark.parametrize(("attribute", "blocked"), [
    ("control_source", "motion"), ("control_source", "exoskeleton"),
    ("hardware_ready", False), ("enabled", False), ("homing", True),
    ("collision_blocked", True), ("stop_reason", "emergency stop"), ("intervention", Mock(active=True)),
])
def test_hold_respects_other_control_states(teleop, attribute, blocked):
    setattr(teleop, attribute, blocked)
    teleop._joint_state_callback(feedback_message(teleop, .35))
    teleop.command_pub.publish.assert_not_called()


def test_invalid_feedback_cannot_refresh_hold(teleop):
    feedback = feedback_message(teleop, .1)
    teleop._joint_state_callback(feedback)
    assert_only_measured(teleop, feedback)
    partial = feedback_message(teleop, .22)
    removed = partial.name.index(teleop.arms["left"].joint_names[0])
    del partial.name[removed]
    del partial.position[removed]
    for bad in (feedback, feedback_message(teleop, .25, age_ns=1_000_000_000),
                feedback_message(teleop, float("nan")), partial):
        teleop._joint_state_callback(bad)
        teleop.command_pub.publish.assert_not_called()
    teleop._monotonic.return_value += teleop.idle_holds.period
    fresh = feedback_message(teleop, .3)
    teleop._joint_state_callback(fresh)
    assert_only_measured(teleop, fresh, expected=feedback)

def test_independent_finger_trigger_during_idle_arm_hold(teleop):
    initial = feedback_message(teleop, .05)
    teleop._joint_state_callback(initial)
    set_grip(teleop, False, trigger=1.0)
    teleop._control_tick()
    hand = teleop.config["grippers"]["right"]
    finger = teleop.finger_pubs["right"].publish.call_args.args[0]
    positions = dict(zip(finger.name, finger.position))
    for name, expected in zip(hand["finger_joint_names"], hand["finger_closed"]):
        assert positions[name] == pytest.approx(expected)
    if hand.get("binary_state_joint"):
        assert positions[hand["binary_state_joint"]] == 1.0
    teleop._monotonic.return_value += teleop.idle_holds.period
    current = feedback_message(teleop, -.06)
    teleop.command_pub.publish.reset_mock()
    teleop._joint_state_callback(current)
    assert_only_measured(teleop, current, expected=initial)


def test_idle_v2_trigger_reaches_hand_with_no_buttons_or_clutch(teleop):
    from middleware.core.protocol import LEGACY_PACKET_FORMAT, PACKET_FORMAT, decode_pose_packet
    from std_msgs.msg import String
    import struct

    teleop.hand_trigger_pub = Mock()
    teleop._joint_state_callback(feedback_message(teleop, .05))
    def feed(sequence, *, version=2, left=0., right=0., drop_left=False):
        pose = (0., 0., 0., 0., 0., 0., 1.)
        fields = (b'PICO', version, sequence, sequence / 72., 7, *(pose * 3))
        fmt = LEGACY_PACKET_FORMAT if version == 1 else PACKET_FORMAT
        if version == 2:
            fields += (0, 0, 0, left, 0., 0., 0., 0., 0., 0, 0, 0, right, 0., 0., 0., 0., 0.)
        frame = decode_pose_packet(struct.pack(fmt, *fields)).as_dict()
        if drop_left:
            frame['inputs']['left']['trigger'] = None
        frame['hc_received_ns'] = teleop.get_clock().now().nanoseconds
        teleop._vr_data_callback(String(data=json.dumps(frame)))
        teleop._control_tick()

    feed(1, version=1)
    for pub in teleop.finger_pubs.values():
        pub.publish.assert_not_called()
    observed = teleop.hand_trigger_pub.publish.call_args.args[0]
    assert [(p.position.x, p.orientation.w) for p in observed.poses] == [(-1., 0.), (-1., 0.)]

    feed(2, right=0., drop_left=True)
    teleop.finger_pubs['left'].publish.assert_not_called()
    def positions(side):
        msg = teleop.finger_pubs[side].publish.call_args.args[0]
        cfg = teleop.config['grippers'][side]
        return [msg.position[msg.name.index(n)] for n in cfg['finger_joint_names']]

    assert positions('right') == pytest.approx(teleop.config['grippers']['right']['finger_open'])
    observed = teleop.hand_trigger_pub.publish.call_args.args[0]
    assert [(p.position.x, p.position.y) for p in observed.poses] == [(-1., -1.), (0., 0.)]
    feed(3, left=.8, right=.2)
    assert positions('left') == pytest.approx(teleop.config['grippers']['left']['finger_closed'])
    assert positions('right') == pytest.approx(teleop.config['grippers']['right']['finger_open'])
    teleop._control_source_callback(String(data='motion'))
    for pub in teleop.finger_pubs.values():
        pub.publish.reset_mock()
    feed(4)
    for pub in teleop.finger_pubs.values():
        pub.publish.assert_not_called()


def test_logical_hand_target_requires_explicit_input_and_survives_loss(teleop):
    from std_msgs.msg import String

    cfg = teleop.config["grippers"]["right"]
    output = teleop.finger_pubs["right"].publish
    now = teleop._monotonic.return_value
    def tick():
        teleop._update_grippers({}, now)

    tick()
    output.assert_not_called()
    set_grip(teleop, False, trigger=.5)  # First sample in the deadband.
    tick()
    output.assert_not_called()
    set_grip(teleop, False, trigger=.6)
    tick()
    def native_position():
        msg = output.call_args.args[0]
        return [msg.position[msg.name.index(name)] for name in cfg["finger_joint_names"]]

    assert native_position() == pytest.approx(cfg["finger_closed"])
    set_grip(teleop, False, trigger=.5)
    tick()
    assert native_position() == pytest.approx(cfg["finger_closed"])
    for payload in (
        {"tracking": {"right": True}, "inputs": {"right": {"grip": 0}}},
        {"tracking": {"right": False}, "inputs": {"right": {"trigger": 0}}},
        {"protocol_version": 1, "tracking": {"right": True}, "inputs": {"right": {"trigger": 0}}},
    ):
        teleop._vr_data_callback(String(data=json.dumps(payload)))
        tick()
        assert native_position() == pytest.approx(cfg["finger_closed"])
    teleop.arms["right"].joy_stamp -= 2
    tick()
    assert native_position() == pytest.approx(cfg["finger_closed"])
    set_grip(teleop, False, trigger=.4)
    tick()
    assert native_position() == pytest.approx(cfg["finger_open"])
    teleop._control_source_callback(String(data="motion"))
    teleop._control_source_callback(String(data="vr"))
    output.reset_mock()
    tick()
    output.assert_not_called()


@pytest.mark.parametrize("teleop", ["tool"], indirect=True)
def test_single_custom_gripper_bound_to_right_controller(teleop):
    assert teleop.grip_controllers == {"tool": "right"}
    assert list(teleop.finger_pubs) == ["tool"]
    set_grip(teleop, False, trigger=.9)
    teleop._update_grippers({}, teleop._monotonic())
    command = teleop.finger_pubs["tool"].publish.call_args.args[0]
    assert list(command.position) == pytest.approx(teleop.config["grippers"]["tool"]["finger_closed"])


@pytest.mark.parametrize("teleop", ["x1"], indirect=True)
def test_x1_waist_and_hand_markers_coexist_with_idle_arms(teleop):
    set_grip(teleop, False, trigger=1.0)
    waist = teleop.body.joint_names
    assert set(waist) == {"leg_1", "leg_2", "zhi"}
    auxiliary = {name: .025 * (i + 1) for i, name in enumerate(waist)}
    auxiliary.update(R_ban=.04, L_ban=0.)
    teleop.generic_aux_command.update(auxiliary)
    for waist_active in (True, False):
        teleop.body.active = waist_active
        teleop._monotonic.return_value += teleop.idle_holds.period
        current = feedback_message(teleop, -.04)
        teleop._joint_state_callback(current)
        sent = teleop.command_pub.publish.call_args.args[0]
        by_name = dict(zip(sent.name, sent.position))
        assert by_name["R_ban"] == .04 and by_name["L_ban"] == 0.
        if waist_active:
            assert {n: by_name[n] for n in waist} == {n: auxiliary[n] for n in waist}
        else:
            assert not set(waist).intersection(by_name)
        assert_only_measured(teleop, current)


@pytest.mark.parametrize("teleop", ["x1"], indirect=True)
@pytest.mark.parametrize("feedback_problem", ["older_than_30ms", "missing_left_arm"])
def test_x1_waist_output_uses_its_existing_complete_feedback_gate(teleop, feedback_problem):
    from rclpy.time import Time

    base = teleop.get_clock().now().nanoseconds
    clock = Mock()
    clock.now.return_value = Time(nanoseconds=base)
    teleop.get_clock = Mock(return_value=clock)
    teleop._joint_state_callback(feedback_message(teleop, .02))
    set_grip(teleop, False)
    teleop._control_tick()
    set_grip(teleop, False, left_grip=True, trigger=1.0)
    teleop._control_tick()
    assert teleop.body.active
    teleop.command_pub.publish.reset_mock()

    stale_hold_ns = teleop._measured_arm_hold_max_age_ns() + 50_000_000
    clock.now.return_value = Time(nanoseconds=base + stale_hold_ns + 100_000_000)
    age_ns = stale_hold_ns if feedback_problem == "older_than_30ms" else 0
    feedback = feedback_message(teleop, -.05, age_ns=age_ns)
    if feedback_problem == "missing_left_arm":
        for name in teleop.arms["left"].joint_names:
            index = feedback.name.index(name)
            del feedback.name[index]
            del feedback.position[index]
    teleop._joint_state_callback(feedback)
    teleop._control_tick()
    if feedback_problem == "missing_left_arm":
        assert not teleop.body.active
        teleop.command_pub.publish.assert_not_called()
        return
    teleop.command_pub.publish.assert_called_once()
    sent = teleop.command_pub.publish.call_args.args[0]
    assert set(sent.name) == set(teleop.body.joint_names)
    assert dict(zip(sent.name, sent.position)) == {n: teleop.generic_aux_command[n] for n in sent.name}

    teleop.command_pub.publish.reset_mock()
    set_grip(teleop, False, left_grip=False, trigger=1.0)
    teleop._control_tick()
    teleop.command_pub.publish.assert_not_called()


@pytest.mark.parametrize("teleop", ["x1"], indirect=True)
def test_x1_arm_only_feedback_cannot_republish_old_waist_or_hand_marker(teleop):
    teleop.body.active = True
    teleop.generic_aux_command.update(leg_1=.1, leg_2=.2, zhi=.3, R_ban=.1)
    current = arm_message(teleop, .07)
    teleop._joint_state_callback(current)
    sent = teleop.command_pub.publish.call_args.args[0]
    assert set(sent.name) == set(current.name)
    assert_only_measured(teleop, current)


@pytest.mark.parametrize("feedback_hz", [50, 100, 200, 500, 1000])
def test_feedback_cadence_keeps_latest_stamp_without_catching_up(teleop, feedback_hz):
    from rclpy.time import Time

    base = teleop.get_clock().now().nanoseconds
    clock = Mock()
    teleop.get_clock = Mock(return_value=clock)

    def at(ms):
        clock.now.return_value = Time(nanoseconds=base + ms * 1_000_000)
        teleop._monotonic.return_value = 100. + ms / 1000.

    # This alternates short and long periods around nominal 100 Hz.
    # A minimum-gap filter would throw away alternate observations.
    times = [i * 1000 // feedback_hz + (1 if feedback_hz == 100 and i % 2 else 0)
             for i in range(feedback_hz)]
    for i, ms in enumerate(times):
        at(ms)
        feedback = feedback_message(teleop, .001 * i)
        teleop._joint_state_callback(feedback)
    sent = [c.args[0] for c in teleop.command_pub.publish.call_args_list]
    assert min(feedback_hz, 100) - 1 <= len(sent) <= min(feedback_hz, 101)
    stamps = [m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec for m in sent]
    assert stamps == sorted(set(stamps))
    for msg, stamp in zip(sent, stamps):
        assert (stamp - base) // 1_000_000 in times
        assert msg.position[0] == pytest.approx(0.0)

    # The next real tick can emit only the last pending sample. A second
    # tick without fresh feedback cannot repeat or replay an older target.
    at(1010)
    teleop._control_tick()
    assert teleop.command_pub.publish.call_args.args[0].header.stamp == feedback.header.stamp
    count = teleop.command_pub.publish.call_count
    at(1020)
    teleop._control_tick()
    assert teleop.command_pub.publish.call_count == count


def test_pending_hold_cannot_cross_source_switch(teleop):
    from std_msgs.msg import String

    teleop._joint_state_callback(feedback_message(teleop, .1))
    teleop._joint_state_callback(feedback_message(teleop, .2))
    assert teleop.idle_holds.pending is not None
    teleop.command_pub.publish.reset_mock()
    teleop._control_source_callback(String(data="motion"))
    teleop._control_source_callback(String(data="vr"))
    teleop._monotonic.return_value += teleop.idle_holds.period
    teleop._control_tick()
    teleop.command_pub.publish.assert_not_called()
    newest = feedback_message(teleop, .3)
    teleop._joint_state_callback(newest)
    assert_only_measured(teleop, newest)


@pytest.mark.parametrize("teleop", ["x1"], indirect=True)
def test_x1_arm_only_pending_sample_survives_an_early_body_tick(teleop):
    first = arm_message(teleop, .1)
    teleop._joint_state_callback(first)
    teleop.command_pub.publish.reset_mock()
    teleop._monotonic.return_value += .001
    latest = arm_message(teleop, .2)
    teleop._joint_state_callback(latest)
    teleop._control_tick()  # Waist is absent and the arm hold is not due yet.
    teleop.command_pub.publish.assert_not_called()
    teleop._monotonic.return_value += teleop.idle_holds.period
    teleop._control_tick()
    assert_only_measured(teleop, latest, expected=first)


@pytest.mark.parametrize("teleop", ["x1"], indirect=True)
def test_homing_complete_latches_initial_joints_against_impedance_sag(teleop):
    from rclpy.time import Time
    from sensor_msgs.msg import JointState

    def feedback_from(positions):
        names = list(teleop.initial_joints)
        msg = JointState(name=names, position=[float(positions[n]) for n in names])
        msg.header.stamp = Time(nanoseconds=teleop.get_clock().now().nanoseconds).to_msg()
        return msg

    home = dict(teleop.initial_joints)
    slightly_sagged = {
        n: (v - 0.01 if n in teleop.arm_joint_names else v) for n, v in home.items()
    }
    teleop._joint_state_callback(feedback_from(slightly_sagged))
    teleop._set_generic_home_targets()
    assert teleop.homing
    teleop.command_pub.publish.reset_mock()

    # Drive homing to completion at initial_joints while measured pose has small sag.
    for _ in range(100):
        teleop._monotonic.return_value += teleop.idle_holds.period
        teleop._control_tick()
        if not teleop.homing:
            break
    assert not teleop.homing
    teleop.command_pub.publish.reset_mock()

    # Subsequent impedance gravity sag must NOT drag the published hold target down.
    for sag in (0.04, 0.12, 0.25):
        teleop._monotonic.return_value += teleop.idle_holds.period
        sagged = {
            n: (v - sag if n in teleop.arm_joint_names else v) for n, v in home.items()
        }
        fb = feedback_from(sagged)
        teleop._joint_state_callback(fb)
        assert_only_measured(teleop, fb, expected=home)


@pytest.mark.parametrize("teleop", ["x1"], indirect=True)
def test_estop_and_resume_clear_latched_hold_without_jumping(teleop):
    first = feedback_message(teleop, .08)
    teleop._joint_state_callback(first)
    assert_only_measured(teleop, first)

    teleop._disable_teleop("emergency stop topic")
    assert not teleop.idle_holds.latched
    teleop._resume_teleop("VR controller A button pressed")
    teleop._monotonic.return_value += teleop.idle_holds.period
    resumed = feedback_message(teleop, .35)
    teleop._joint_state_callback(resumed)
    assert_only_measured(teleop, resumed)

    # After re-latching at .35, further sag stays pinned at .35.
    teleop._monotonic.return_value += teleop.idle_holds.period
    sagged = feedback_message(teleop, .28)
    teleop._joint_state_callback(sagged)
    assert_only_measured(teleop, sagged, expected=resumed)



def test_x1l_configured_measured_hold_max_age_keeps_hold_continuous_under_jitter(monkeypatch):
    import math
    import rclpy
    from rclpy.time import Time
    from adapters.core.arm_teleop_node import RobotArmTeleopNode

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    domain = os.getenv("ROS_DOMAIN_ID", "")
    if not domain.isdecimal() or not 200 <= int(domain) <= 232 or domain == "229":
        monkeypatch.setenv("ROS_DOMAIN_ID", "226")

    config = Path(__file__).resolve().parents[1] / "adapters/robots/x1l/arm_teleop.yaml"
    node = RobotArmTeleopNode(
        str(config),
        backend="v23",
        enable_rosout=False,
        start_parameter_services=False,
                start_control_services=False,
    )
    try:
        assert node._measured_arm_hold_max_age_ns() == 150_000_000
        node.initial_homing_done = True
        node.enabled = node.hardware_ready = True
        node._monotonic = Mock(return_value=100.0)
        node.command_pub = Mock()
        node.finger_pubs = {side: Mock() for side in node.finger_pubs}

        base = 10_000_000_000
        clock = Mock()
        clock.now.return_value = Time(nanoseconds=base)
        node.get_clock = Mock(return_value=clock)

        # Latch initial idle arm hold, then exercise active solver -> rapid clutch release/tap under jitter.
        first = feedback_message(node, 0.12)
        node._joint_state_callback(first)
        assert_only_measured(node, first)

        set_grip(node, True)
        node._control_tick()
        assert node.arms["right"].active
        clock.now.return_value = Time(nanoseconds=base + 10_000_000)
        node._monotonic.return_value += 0.01
        solver_target = arm_message(node, 0.22)
        node._generic_command_callback(solver_target)
        node.command_pub.publish.assert_called_once()
        node.command_pub.publish.reset_mock()

        # Release clutch and supply feedback with 80ms and 150ms scheduler lag (within X1L 150ms hold bound).
        set_grip(node, False)
        clock.now.return_value = Time(nanoseconds=base + 120_000_000)
        node._monotonic.return_value += node.idle_holds.period
        jitter_80 = feedback_message(node, 0.15, age_ns=80_000_000)
        node._joint_state_callback(jitter_80)
        assert_only_measured(node, jitter_80)

        clock.now.return_value = Time(nanoseconds=base + 210_000_000)
        node._monotonic.return_value += node.idle_holds.period
        jitter_150 = feedback_message(node, 0.10, age_ns=150_000_000)
        node._joint_state_callback(jitter_150)
        assert_only_measured(node, jitter_150, expected=jitter_80)

        # Feedback older than 150ms (150ms+1ns and 200ms) must still be rejected.
        for over_age in (150_000_001, 200_000_000):
            clock.now.return_value = Time(nanoseconds=base + 300_000_000 + over_age)
            node._monotonic.return_value += node.idle_holds.period
            stale = feedback_message(node, 0.05, age_ns=over_age)
            node._joint_state_callback(stale)
            node.command_pub.publish.assert_not_called()

        # Emergency stop must still stop output and clear latched holds immediately.
        node._disable_teleop("emergency stop topic")
        assert not node.idle_holds.latched
        clock.now.return_value = Time(nanoseconds=base + 600_000_000)
        node._monotonic.return_value += node.idle_holds.period
        node._joint_state_callback(feedback_message(node, 0.08, age_ns=10_000_000))
        node.command_pub.publish.assert_not_called()
    finally:
        node.destroy_node()


def test_invalid_measured_arm_hold_max_age_rejected():
    from adapters.core.arm_teleop_config import _validate_control_section

    base_control = {
        "rate_hz": 100.0,
        "clutch_threshold": 0.55,
        "axis_mapping": [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
    }
    for valid in (None, 30.0, 150.0, 250.0):
        cfg = dict(base_control)
        if valid is not None:
            cfg["measured_arm_hold_max_age_ms"] = valid
        _validate_control_section(cfg)

    for bad in (0.0, -5.0, 250.1, float("nan"), float("inf")):
        cfg = dict(base_control, measured_arm_hold_max_age_ms=bad)
        with pytest.raises(ValueError, match="measured_arm_hold_max_age_ms"):
            _validate_control_section(cfg)

    for valid in (None, 20.0, 40.0, 120.0, 250.0):
        cfg = dict(base_control)
        if valid is not None:
            cfg["measured_arm_hold_solver_stall_ms"] = valid
        _validate_control_section(cfg)

    for bad in (0.0, -1.0, 250.1, float("nan"), float("inf")):
        cfg = dict(base_control, measured_arm_hold_solver_stall_ms=bad)
        with pytest.raises(ValueError, match="measured_arm_hold_solver_stall_ms"):
            _validate_control_section(cfg)


def test_x1l_solver_jitter_does_not_inject_measured_obs_sawtooth(monkeypatch):
    """While clutch is held on X1L, brief solver jitter below stall threshold must not emit obs hold."""
    import rclpy
    from adapters.core.arm_teleop_node import RobotArmTeleopNode

    config = Path(__file__).resolve().parents[1] / "adapters/robots/x1l/arm_teleop.yaml"
    node = RobotArmTeleopNode(
        str(config),
        backend="v23",
        enable_rosout=False,
        start_parameter_services=False,
                start_control_services=False,
    )
    try:
        assert node._measured_arm_hold_solver_stall_sec() == pytest.approx(0.120)
        node.initial_homing_done = True
        node.enabled = node.hardware_ready = True
        node._monotonic = Mock(return_value=node._monotonic())
        node.command_pub = Mock()
        node.finger_pubs = {side: Mock() for side in node.finger_pubs}

        node._joint_state_callback(feedback_message(node, 0.02))
        node.command_pub.publish.reset_mock()
        set_grip(node, True)
        node._control_tick()

        # Active solver target leads measured obs by 0.06 rad.
        node._generic_command_callback(arm_message(node, 0.08))
        node.command_pub.publish.assert_called_once()
        node.command_pub.publish.reset_mock()

        # A 30 ms scheduling jitter while clutch stays pressed MUST NOT slam action=obs.
        node._monotonic.return_value += 0.030
        set_grip(node, True)
        node._joint_state_callback(feedback_message(node, 0.03))
        node.command_pub.publish.assert_not_called()

        # Releasing clutch still transitions to measured hold immediately (0 ms delay).
        set_grip(node, False)
        node._monotonic.return_value += node.idle_holds.period
        fb = feedback_message(node, 0.035)
        node._joint_state_callback(fb)
        assert_only_measured(node, fb)
    finally:
        node.destroy_node()


def test_command_node_receives_joint_state_subscription(monkeypatch, tmp_path):
    import rclpy
    from adapters.core.arm_teleop_node import RobotArmTeleopNode

    config = Path(__file__).resolve().parents[1] / "adapters/robots/x1l/arm_teleop.yaml"
    cmd_node = rclpy.create_node(
        "test_cmd_exec_node", enable_rosout=False, start_parameter_services=False
    )
    subscribed_on_cmd = []
    orig_create_sub = cmd_node.create_subscription

    def spy_sub(msg_type, topic, callback, qos, *args, **kwargs):
        subscribed_on_cmd.append(topic)
        return orig_create_sub(msg_type, topic, callback, qos, *args, **kwargs)

    cmd_node.create_subscription = spy_sub
    node = RobotArmTeleopNode(
        str(config),
        backend="v23",
        command_node=cmd_node,
        enable_rosout=False,
        start_parameter_services=False,
                start_control_services=False,
    )
    try:
        assert node.control["joint_state_topic"] in subscribed_on_cmd
    finally:
        node.destroy_node()
        cmd_node.destroy_node()


def test_aux_node_isolates_vrhand_and_hand_loopback_subscriptions(monkeypatch):
    import rclpy
    from adapters.core.arm_teleop_node import RobotArmTeleopNode

    config = Path(__file__).resolve().parents[1] / "adapters/robots/x1l/arm_teleop.yaml"
    cmd_node = rclpy.create_node(
        "test_cmd_iso_node", enable_rosout=False, start_parameter_services=False
    )
    aux_node = rclpy.create_node(
        "test_aux_iso_node", enable_rosout=False, start_parameter_services=False
    )
    subscribed_on_aux = []
    orig_aux_sub = aux_node.create_subscription

    def spy_aux_sub(msg_type, topic, callback, qos, *args, **kwargs):
        subscribed_on_aux.append(topic)
        return orig_aux_sub(msg_type, topic, callback, qos, *args, **kwargs)

    aux_node.create_subscription = spy_aux_sub
    node = RobotArmTeleopNode(
        str(config),
        backend="v23",
        command_node=cmd_node,
        aux_node=aux_node,
        enable_rosout=False,
        start_parameter_services=False,
                start_control_services=False,
    )
    try:
        assert node.control.get("vr_hand_topic", "/vrhand") in subscribed_on_aux
        assert node.control.get("solver_topic", "/status/solver/joint_states") in subscribed_on_aux
        assert "/observation/hands/joint_states" in subscribed_on_aux
        assert "/action/right_hand/joint_states" in subscribed_on_aux
        assert "/action/left_hand/joint_states" in subscribed_on_aux
    finally:
        node.destroy_node()
        aux_node.destroy_node()
        cmd_node.destroy_node()


def test_aux_hand_timer_decouples_x1l_hand_publish_and_skips_control_tick_double_publish(monkeypatch):
    import rclpy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState as RosJointState
    from adapters.core.arm_teleop_node import RobotArmTeleopNode

    config = Path(__file__).resolve().parents[1] / "adapters/robots/x1l/arm_teleop.yaml"
    cmd_node = rclpy.create_node(
        "test_cmd_hand_decouple", enable_rosout=False, start_parameter_services=False
    )
    aux_node = rclpy.create_node(
        "test_aux_hand_decouple", enable_rosout=False, start_parameter_services=False
    )
    node = RobotArmTeleopNode(
        str(config),
        backend="v23",
        command_node=cmd_node,
        aux_node=aux_node,
        enable_rosout=False,
        start_parameter_services=False,
                start_control_services=False,
    )
    try:
        assert node._aux_hand_timer is not None
        clock_now = [100.0]
        node._monotonic = lambda: clock_now[0]
        node.hardware_ready = True
        now_ns = node.get_clock().now().nanoseconds
        names = node._homing_joint_names()
        for name in names:
            node.joint_state[name] = 0.0
        node.joint_state_stamp = clock_now[0]
        node.joint_state_source_ns = now_ns

        sent = {side: [] for side in node.finger_pubs}
        for side in node.finger_pubs:
            node.finger_pubs[side] = type(
                "SpyPub", (), {"publish": lambda self, msg, s=side: sent[s].append(msg)}
            )()

        from sensor_msgs.msg import Joy
        for side in ("left", "right"):
            joy = Joy()
            joy.axes = [0.4, 0.0]
            node.arms[side].joy = joy
            node.arms[side].joy_stamp = clock_now[0]
            node.arms[side].trigger_present = True
            node.arms[side].clutch_latched = True

        # Main _control_tick must NOT publish hands when _aux_hand_timer owns them.
        node._control_tick()
        assert sent["right"] == []
        assert sent["left"] == []

        # _aux_hand_tick publishes steadily at 100 Hz.
        node._aux_hand_tick()
        clock_now[0] += 0.01
        node._aux_hand_tick()
        assert len(sent["right"]) == 2
        assert len(sent["left"]) == 2

        # Stale joy inside update_grippers must NOT mutate arm.clutch_latched.
        node.arms["right"].clutch_latched = True
        clock_now[0] += 1.0
        node.joint_state_stamp = clock_now[0]
        node.joint_state_source_ns = node.get_clock().now().nanoseconds
        node._aux_hand_tick()
        assert node.arms["right"].clutch_latched is True

        # Lazy raw bytes in InterventionTeleop must not deserialize until anchor().
        deserialize_calls = 0
        orig_unpack = node.intervention._unpack_joint_message

        def spy_unpack(msg):
            nonlocal deserialize_calls
            deserialize_calls += 1
            return orig_unpack(msg)

        monkeypatch.setattr(node.intervention, "_unpack_joint_message", spy_unpack)
        now_msg = node.get_clock().now().to_msg()
        hand_fb = RosJointState(
            name=list(node.config["grippers"]["right"]["finger_joint_names"])[:2],
            position=[0.1, -0.5],
        )
        hand_fb.header.stamp = now_msg
        raw_fb = serialize_message(hand_fb)
        node.intervention.hands(raw_fb)
        node.intervention.hand_command(raw_fb, "right")
        assert deserialize_calls == 0

        with node.intervention._hand_lock:
            node.intervention._materialize_raw_hands_locked()
        assert deserialize_calls == 2
        assert "R_thumb_roll_joint" in node.intervention.hand_feedback
        assert "R_thumb_roll_joint" in node.intervention.hand_commands
    finally:
        node.destroy_node()
        aux_node.destroy_node()
        cmd_node.destroy_node()


def test_x1l_post_waist_clutch_reengage_blocks_drifted_solver_and_keeps_100hz_hold_under_dds_jitter(
    monkeypatch,
):
    from rclpy.time import Time
    from std_msgs.msg import Header
    from adapters.core.arm_teleop_node import RobotArmTeleopNode

    config = Path(__file__).resolve().parents[1] / "adapters/robots/x1l/arm_teleop.yaml"
    node = RobotArmTeleopNode(
        str(config),
        backend="v23",
        enable_rosout=False,
        start_parameter_services=False,
                start_control_services=False,
    )
    try:
        node.initial_homing_done = True
        node.enabled = node.hardware_ready = True
        base_ns = node.get_clock().now().nanoseconds
        clock = Mock()
        node.get_clock = Mock(return_value=clock)
        mono = [100.0]
        node._monotonic = lambda: mono[0]
        published = []

        def fake_publish(msg):
            # Simulate 2.5 ms DDS publish overhead that previously shifted next_due.
            mono[0] += 0.0025
            published.append(msg)

        node.command_pub = Mock(publish=Mock(side_effect=fake_publish))
        node.solver_clutch_pub = Mock()

        def set_time_ms(ms: float) -> None:
            clock.now.return_value = Time(nanoseconds=base_ns + int(ms * 1_000_000))
            mono[0] = 100.0 + ms / 1000.0

        # 1. Engage right Grip and emit an active arm IK frame.
        set_time_ms(0.0)
        fb0 = feedback_message(node, 0.0)
        for idx, n in enumerate(fb0.name):
            fb0.position[idx] = float(node.initial_joints[n])
        node._joint_state_callback(fb0)
        published.clear()

        set_time_ms(10.0)
        set_grip(node, True)
        node._control_tick()
        assert node.arms["right"].active
        sol0 = arm_message(node, 0.0)
        for idx, n in enumerate(sol0.name):
            sol0.position[idx] = float(node.initial_joints[n])
        node._generic_command_callback(sol0)
        assert len(published) == 1
        published.clear()

        # 2. Release right Grip, then engage left Grip and move waist QG_Joint +0.35 rad.
        # Simultaneously verify 20 frames with +-4.2 ms DDS arrival jitter suffer 0 hold drops.
        set_time_ms(20.0)
        set_grip(node, False, left_grip=True)
        node._control_tick()
        assert node._clutch_solver_held is True
        assert node.solver_rearm.blocked is True

        hold_start_count = len(published)
        for k in range(1, 21):
            source_ms = 20.0 + k * 10.0
            jitter_ms = 4.2 if (k % 2 == 1) else -0.2
            set_time_ms(source_ms + jitter_ms)
            fb = feedback_message(node, 0.0, age_ns=int(max(0.0, jitter_ms) * 1_000_000))
            for idx, n in enumerate(fb.name):
                val = float(node.initial_joints[n])
                if n == "QG_Joint":
                    val += 0.35 * (k / 20.0)
                fb.position[idx] = val
            node._joint_state_callback(fb)
        assert len(published) - hold_start_count == 20

        # 3. Re-press right Grip while a drifted pre-waist solver target (-0.52 rad jump) arrives.
        set_time_ms(230.0)
        set_grip(node, True, left_grip=False)
        node._control_tick()
        assert node._clutch_resume_pending is True
        assert node.solver_rearm.blocked is True

        drifted = arm_message(node, 0.0)
        for idx, n in enumerate(drifted.name):
            drifted.position[idx] = float(node.initial_joints[n]) - (
                0.5262 if n == "Joint1_R" else 0.0
            )
        before_drifted = len(published)
        node._generic_command_callback(drifted)
        # Stale/drifted pre-reset solver frame MUST be blocked!
        assert len(published) == before_drifted

        # 4. Complete clutch reset ACK + post-reset solver frame anchored at current pose.
        set_time_ms(240.0)
        ack = Header()
        ack.frame_id = "clutch"
        ack.stamp = Time(nanoseconds=base_ns + 240_000_000).to_msg()
        node._solver_reset_ack_callback(ack)

        set_time_ms(250.0)
        fresh_sol = arm_message(node, 0.0)
        for idx, n in enumerate(fresh_sol.name):
            fresh_sol.position[idx] = float(node.initial_joints[n])
        node._generic_command_callback(fresh_sol)
        node._control_tick()
        assert not node.solver_rearm.blocked

        set_time_ms(260.0)
        smooth_sol = arm_message(node, 0.0)
        for idx, n in enumerate(smooth_sol.name):
            smooth_sol.position[idx] = float(node.initial_joints[n]) + (
                0.004 if n == "Joint1_R" else 0.0
            )
        node._generic_command_callback(smooth_sol)
        last_sent = dict(zip(published[-1].name, published[-1].position))
        assert abs(last_sent["Joint1_R"] - (node.initial_joints["Joint1_R"] + 0.004)) < 1e-6
    finally:
        node.destroy_node()
