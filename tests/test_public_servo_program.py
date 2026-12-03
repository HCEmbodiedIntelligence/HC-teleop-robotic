"""A public program replays typed events through DDS, preserving admission and timing."""
import io
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
from mcap.writer import Writer
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header, String

from examples import replay_public_servo
from examples.replay_public_servo import EventSource, OWNERSHIP, authorization_problem, replay
from examples.robot_api_demo import INFO_TOPIC, READY_TOPIC, SOURCE_TOPIC, RobotDemo
from middleware.core.recording.public_servo import RECORDING_KEY, RECORDING_VERSION, SERVO_TYPES
from middleware.core.robot.robot_api import RobotApiProfile

PKG = Path(__file__).resolve().parents[1]
ARM = '/control/motion/right_arm/servo_j'
HAND = '/control/motion/left_hand/servo_j'
POSE = '/control/motion/right_arm/servo_p'


@pytest.fixture(scope='module')
def info():
    return RobotApiProfile(PKG / 'adapters/robots/x1').describe_motion()


def inputs(info):
    arm = JointState(name=['right_joint_1'], position=[.01])
    hand = JointState(name=['left_grip'], position=[1.])
    pose = PoseStamped()
    pose.header.frame_id = info['groups']['right_arm']['base_frame']
    pose.pose.position.y = .1
    pose.pose.orientation.w = 1.
    for msg in (arm, hand, pose):
        msg.header.stamp.sec = 1
    return [(ARM, arm), (HAND, hand), (POSE, pose)]


def capture(stream, info, commands, *, gap_ns=90_000_000, marker=True):
    w = Writer(stream)
    w.start(profile='ros2')
    meta = dict(profile_id=info['profile_id'], robot_api_info=json.dumps(info))
    if marker:
        meta[RECORDING_KEY] = RECORDING_VERSION
    w.add_metadata('hc_teleop.session', meta)
    schemas = {mode: w.register_schema(kind, 'ros2msg', b'') for mode, kind in SERVO_TYPES.items()}
    for index, (endpoint, msg) in enumerate(commands):
        mode = 'servo_j' if isinstance(msg, JointState) else 'servo_p'
        ch = w.register_channel(endpoint, 'cdr', schemas[mode])
        stamp = 1_000_000_000 + index * gap_ns
        w.add_message(ch, stamp, serialize_message(msg), stamp)
    w.finish()


@pytest.mark.parametrize('case', ['revision', 'unmarked', 'wrong_mode', 'wrong_axis', 'limit',
                                  'hand', 'frame', 'nonfinite', 'quaternion'])
def test_preflight_rejects_whole_source_before_publication(info, case):
    commands = inputs(info)
    if case == 'wrong_mode':
        commands[-1] = (ARM, commands[-1][1])
    elif case == 'wrong_axis':
        commands[0][1].name = ['right_joint_999']
    elif case == 'limit':
        commands[0][1].position = [12345.]
    elif case == 'hand':
        commands[1][1].position = [.5]
    elif case == 'frame':
        commands[-1][1].header.frame_id = 'different_base'
    elif case == 'nonfinite':
        commands[-1][1].pose.position.x = float('inf')
    elif case == 'quaternion':
        commands[-1][1].pose.orientation.w = 0.
    fp = io.BytesIO()
    capture(fp, info, commands, marker=case != 'unmarked')
    fp.seek(0)
    with pytest.raises(ValueError):
        EventSource(fp, {**info, 'revision': 'other'} if case == 'revision' else info)


def test_independent_right_hand_requires_the_same_ownership_generation():
    node = Mock(permit_topic='/permit')
    node.gate_problem.return_value = None
    node.recent.return_value = True
    node.latest = {'/permit': (Header(frame_id='hc1:hc:session:2:motion:token#grant#solver#teleop'), 0)}
    source = SimpleNamespace(right_hand=True, feedback_axes=set())
    for authority, epoch, valid in [('motion', 2, True), ('vr', 2, False), ('motion', 3, False)]:
        state = dict(controller_instance_id='hc', session_id='session', epoch=epoch,
                     state='AUTO', right_gripper_source=authority)
        node.latest[OWNERSHIP] = (String(data=json.dumps(state)), 0)
        assert (authorization_problem(node, source) is None) == valid


@pytest.mark.parametrize('case', ['normal', 'revoke', 'stale'])
def test_program_with_isolated_dds_peer(info, case, tmp_path, monkeypatch):
    revoke = case == 'revoke'
    if case == 'stale':
        original = replay_public_servo.file_identity
        identities = []
        def delay_before_first_send(stream):
            identities.append(original(stream))
            if len(identities) == 2:
                time.sleep(info['servo']['servo_lease_ms'] / 1000 + .02)
            return identities[-1]
        monkeypatch.setattr(replay_public_servo, 'file_identity', delay_before_first_send)
    # The software peer supplies authority and feedback, and only observes the
    # public command topics. This test never launches a hardware driver.
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', {'revoke': '220', 'normal': '219', 'stale': '221'}[case])
    path = tmp_path / 'typed.mcap'
    commands = inputs(info)
    with path.open('wb') as stream:
        capture(stream, info, commands, gap_ns=180_000_000)
    rclpy.init(args=[])
    robot = Node('public_servo_program_test_peer')
    client = RobotDemo()
    executor = SingleThreadedExecutor()
    executor.add_node(robot)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    info_pub = robot.create_publisher(String, INFO_TOPIC, latched)
    source_pub = robot.create_publisher(String, SOURCE_TOPIC, latched)
    ready = robot.create_publisher(Bool, READY_TOPIC, 5)
    permit = robot.create_publisher(Header, info['endpoints']['permit'], 5)
    feedback = robot.create_publisher(JointState, info['endpoints']['joint_states'], 5)
    seen = []
    def observe(topic, msg):
        seen.append((topic, msg, time.monotonic_ns()))
    for topic, msg in commands:
        robot.create_subscription(type(msg), topic, lambda m, topic=topic: observe(topic, m), 20)
    def health():
        stamp = robot.get_clock().now().to_msg()
        permit.publish(Header(stamp=stamp, frame_id='vr:8' if revoke and seen else 'motion:7'))
        ready.publish(Bool(data=True))
        names = info['groups']['right_arm']['joint_names']
        feedback.publish(JointState(header=Header(stamp=stamp), name=names,
                                    position=[0.]*len(names), velocity=[0.]*len(names)))
    robot.create_timer(.02, health)
    info_pub.publish(String(data=json.dumps(info)))
    source_pub.publish(String(data='motion'))
    worker = threading.Thread(target=executor.spin)
    worker.start()
    try:
        if case == 'stale':
            with pytest.raises(RuntimeError, match='deadline'):
                replay(client, path, 5)
            assert not seen
            return
        if revoke:
            with pytest.raises(RuntimeError, match='授权|authorization'):
                replay(client, path, 5)
        else:
            assert replay(client, path, 5) == 3
        deadline = time.monotonic() + 1
        while len(seen) < (1 if revoke else 3) and time.monotonic() < deadline:
            time.sleep(.01)
        assert [t for t, _, _ in seen] == ([ARM] if revoke else [ARM, HAND, POSE])
        if not revoke:
            assert all(msg.header.stamp.sec > 1 for _, msg, _ in seen)
            assert seen[2][2] - seen[0][2] >= 240_000_000
            for (_, expected), (_, actual, _) in zip(commands, seen):
                expected.header.stamp = actual.header.stamp
                assert expected == actual
    finally:
        executor.shutdown()
        worker.join()
        client.destroy_node()
        robot.destroy_node()
        rclpy.shutdown()
