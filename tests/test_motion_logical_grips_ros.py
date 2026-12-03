"""Motion hand commands, final native publication and unmodified MCAP on isolated DDS."""
import json
import os
from pathlib import Path
import shutil
import statistics
import time

import pytest
import yaml
from mcap.reader import make_reader
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from middleware.core.app import MiddlewareRuntime
from middleware.core.config import validate_config
from middleware.core.robot_api import GRIP_TARGETS, INTERNAL_STATE, RobotApiProfile
from middleware.core.ros_bridge import RosBridge
from middleware.core.ros_recording_executor import RosRecordingExecutor, recording_subscriptions
from middleware.core.topic_recorder import TopicRecorder

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(os.environ.get('HC_RUN_MOTION_GRIP_ROS_TESTS') != '1',
                                reason='explicitly reserve localhost ROS domains 217 through 222')


def source_ns(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


class HandRig:
    def __init__(self, profile, domain):
        self.domain = domain
        self.api = RobotApiProfile(profile)
        self.hands = {side: [] for side in ('left', 'right')}
        self.inputs = {}
        self.raw = []
        self.samples = []
        self.info = []
        self.ready = True
        self.node = Node('motion_hand_fake_driver')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.pump(.45)
        assert self.node.get_node_names() == [self.node.get_name()], 'ROS domain already in use'
        self.node.create_subscription(String, '/status/robot/info',
            lambda m: self.info.append(json.loads(m.data)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(JointState, GRIP_TARGETS, self.collect_sample, 256, raw=True)
        self.body = self.node.create_publisher(JointState, INTERNAL_STATE, 10)
        self.hardware = self.node.create_publisher(Bool, '/status/hardware/ready', 10)
        self.node.create_timer(.02, self.feedback)
        for side, sink in self.hands.items():
            topic = self.api.teleop['grippers'][side]['finger_topic']
            self.node.create_subscription(JointState, topic, sink.append, 64)
            for source, endpoint in (('motion', f'/control/motion/{side}_hand/servo_j'),
                                     ('vr', f'/internal/vr/{side}_hand/grip_target')):
                self.inputs[source, side] = self.node.create_publisher(JointState, endpoint, 10)
        cfg = dict(domain_id=domain, robot_api_profile=str(profile),
                   command_mux=dict(source='motion'), intervention=dict(automatic_recording=False),
                   subscriptions=[dict(topic=f'/{kind}/joint_states', type='sensor_msgs/msg/JointState',
                                       outputs=['record']) for kind in ('action', 'observation')])
        self.ros = validate_config({'ros': cfg})['ros']
        # Exercise both dispatch modes used by the middleware.
        self.ros['_control_actor_mode'] = self.api.profile_id == 'x1'
        runtime = MiddlewareRuntime(dict(ros=self.ros, robot_profiles=dict(root=str(profile.parent),
                                                                         active=profile.name)), profile.parent)
        self.metadata = runtime._load_session_profile_metadata()
        runtime.session_profile_metadata = self.metadata
        runtime._configure_profile_on_ros_config()
        self.ros = runtime.config['ros']
        self.bridge = RosBridge(self.ros, lambda *_: None)

    def collect_sample(self, raw):
        self.raw.append(raw)
        msg = deserialize_message(raw, JointState)
        self.samples.append((source_ns(msg), dict(zip(msg.name, msg.position))))

    def feedback(self):
        home = dict(self.api.teleop['robot']['initial_joints'])
        for grip in self.api.binary_grips.values():
            for name, opened in zip(grip.native_names, grip.opened):
                if name in self.api.joints:
                    home[name] = opened
        joints = JointState(name=list(home), position=[float(q) for q in home.values()],
                            velocity=[0.] * len(home))
        joints.header.stamp = self.node.get_clock().now().to_msg()
        self.body.publish(joints)
        self.hardware.publish(Bool(data=self.ready))

    def pump(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            self.executor.spin_once(timeout_sec=.005)

    def wait(self, predicate, timeout=5.):
        until = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < until, self.bridge.status()
            self.executor.spin_once(timeout_sec=.005)

    def send(self, source, side, bit, token='', *, posture=None, age_ns=0):
        grip = self.api.binary_grips[side + '_hand']
        msg = JointState(name=[grip.name], position=[float(bit)])
        if posture is not None:
            msg.name.extend(grip.native_names)
            msg.position.extend(posture)
        stamp = self.node.get_clock().now().nanoseconds - age_ns
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.header.frame_id = token
        self.inputs[source, side].publish(msg)

    def native(self, side, bit, index=-1):
        grip = self.api.binary_grips[side + '_hand']
        msg = self.hands[side][index]
        actual = dict(zip(msg.name, msg.position))
        for name, q in zip(grip.native_names, grip.encode(bit)):
            assert actual[name] == pytest.approx(q)


@pytest.fixture
def rig(request, tmp_path, monkeypatch):
    profile_id, domain, enabled = request.param
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'ros-log'))
    profile = tmp_path / profile_id
    shutil.copytree(ROOT/'adapters/robots'/profile_id, profile)
    arm_config = profile/'arm_teleop.yaml'
    cfg = yaml.safe_load(arm_config.read_text())
    cfg['control']['backend'] = 'motion'
    cfg['grippers']['logical_grip_targets'] = enabled
    arm_config.write_text(yaml.safe_dump(cfg, sort_keys=False))
    rclpy.init(domain_id=domain)
    plant = None
    try:
        monkeypatch.setenv('HC_ROBOT_NAME', profile.name)
        monkeypatch.setenv('HC_ROBOT_CONFIG_ROOT', str(profile.parent))
        plant = HandRig(profile, domain)
        plant.bridge.start()
        plant.wait(lambda: plant.info and plant.bridge.control_ready())
        yield plant
    finally:
        if plant is not None:
            plant.bridge.stop()
            plant.executor.shutdown()
            plant.node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('rig', [('x1', 217, True), ('HC_REALMAN', 218, True),
                                 ('openarmx', 219, True)], ids=['x1', 'realman', 'openarmx'], indirect=True)
def test_motion_grips_match_native_commands_and_raw_mcap(rig, tmp_path):
    info = rig.info[-1]
    assert info['endpoints']['grip_targets'] == GRIP_TARGETS
    assert info['recording']['grip_targets']['sample_rate_hz'] == 100
    selected = recording_subscriptions(rig.ros)
    assert GRIP_TARGETS in {item['topic'] for item in selected}
    public_states = []
    states_topic = info['endpoints']['grip_states']
    assert states_topic == '/status/motion/grip_states'
    assert info['recording']['grip_states']['state'] == 'previous_sample_command_target'
    rig.node.create_subscription(JointState, states_topic, public_states.append, 256)
    mirror = {side: [] for side in ('left', 'right')}
    for side in mirror:
        endpoint = rig.api.servo_j_endpoints[side+'_hand']
        rig.node.create_subscription(JointState, '/internal/recording'+endpoint, mirror[side].append, 10)
    recorder = TopicRecorder(dict(directory=str(tmp_path/'captures')), tmp_path, topics=selected)
    receiver = RosRecordingExecutor(rig.ros, recorder)
    try:
        receiver.prepare_recording()
        assert json.loads(rig.metadata['robot_api_info']) == info
        path = Path(recorder.start('motion-hands', rig.metadata))
        # Starting the separate writer can take longer than the ready lease.
        rig.wait(lambda: rig.bridge.control_ready() and len(rig.raw) >= 4 and
                 all(p.get_subscription_count() for p in rig.inputs.values()))
        rig.bridge.set_command_output_enabled(True)
        opened = rig.node.get_clock().now().nanoseconds
        rig.wait(lambda: len(rig.samples) > 8 and rig.samples[-1][0] >= opened)
        assert not any(fields for _, fields in rig.samples)
        assert not rig.hands['left'] and not rig.hands['right']
        first = len(rig.samples)
        rig.send('vr', 'right', 1)
        rig.send('motion', 'left', .5)
        rig.send('motion', 'right', 1, age_ns=2*10**9)
        rig.pump(.08)
        assert not rig.hands['left'] and not rig.hands['right']
        assert not any(fields for _, fields in rig.samples[first:])

        rig.send('motion', 'left', 0)
        rig.wait(lambda: rig.hands['left'] and rig.samples[-1][1].get('left_grip.state') == 0)
        rig.native('left', 0)
        first_left = next(fields for _, fields in rig.samples if 'left_grip.action' in fields)
        assert first_left == {'left_grip.action': 0.}
        rig.send('motion', 'left', 1)
        rig.wait(lambda: len(rig.hands['left']) == 2 and rig.samples[-1][1].get('left_grip.state') == 1)
        rig.native('left', 1)
        assert any(f.get('left_grip.action') == 1 and f.get('left_grip.state') == 0 for _, f in rig.samples)
        # Simultaneous same-source targets must occupy independent per-hand slots.
        rig.send('motion', 'left', 0)
        rig.send('motion', 'right', 1)
        rig.wait(lambda: len(rig.hands['left']) == 3 and len(rig.hands['right']) == 1 and
                 rig.samples[-1][1] == {'left_grip.state': 0., 'left_grip.action': 0.,
                                       'right_grip.state': 1., 'right_grip.action': 1.})
        rig.native('left', 0)
        rig.native('right', 1)
        rig.bridge.set_control_source('vr')
        rig.bridge.set_command_output_enabled(True)
        rig.wait(lambda: not rig.samples[-1][1])
        rig.send('motion', 'right', 1)
        rig.send('vr', 'right', 0)
        rig.wait(lambda: len(rig.hands['right']) == 2 and rig.samples[-1][1].get('right_grip.state') == 0)
        rig.native('right', 0)
        assert len(rig.hands['left']) == 3
        assert 'left_grip.state' not in rig.samples[-1][1]

        rig.ready = False
        rig.wait(lambda: not rig.bridge.control_ready() and not rig.samples[-1][1])
        rig.send('vr', 'right', 1)
        rig.pump(.08)
        assert len(rig.hands['right']) == 2
        sampled = dict(rig.samples)
        paired = [(msg, sampled[source_ns(msg)]) for msg in public_states if source_ns(msg) in sampled]
        assert any(fields.get('left_grip.action') == 1. and fields.get('left_grip.state') == 0.
                   for _, fields in paired)
        assert any(not fields and not msg.name for msg, fields in paired)
        for msg, fields in paired:
            assert dict(zip(msg.name, msg.position)) == {
                key.removesuffix('.state'): val for key, val in fields.items() if key.endswith('.state')}
        # Actual accepted events only, in native-publication order. Neither stale
        # inputs nor the independent 100 Hz sampler produce ServoJ actions.
        for side, expected in [('left', [0., 1., 0.]), ('right', [1., 0.])]:
            assert [list(msg.position) for msg in mirror[side]] == [[bit] for bit in expected]
            assert all(msg.name == [side+'_grip'] for msg in mirror[side])
            assert [source_ns(msg) for msg in mirror[side]] == [source_ns(msg) for msg in rig.hands[side]]
        # Compare the same interior source-clock span on both independent DDS readers.
        start = rig.samples[first][0]
        end = rig.samples[-1][0]
        expected = [raw for raw, (ns, _) in zip(rig.raw, rig.samples) if start <= ns <= end]
        periods = [b[0] - a[0] for a,b in zip(rig.samples[first:], rig.samples[first+1:])]
        assert 6_000_000 < statistics.median(periods) < 14_000_000
        result = recorder.stop()
        assert result['error'] is None and result['dropped'] == 0
        with path.open('rb') as stream:
            messages = (m.data for _, _, m in make_reader(stream).iter_messages(topics=[GRIP_TARGETS]))
            recorded = [raw for raw in messages if start <= source_ns(deserialize_message(raw, JointState)) <= end]
        assert recorded == expected
        # Reopen the finished archive and compare every selected hand command
        # with the corresponding native publication and public mirror.
        with path.open('rb') as stream:
            reader = make_reader(stream)
            session = next(m.metadata for m in reader.iter_metadata() if m.name == 'hc_teleop.session')
            assert session['hc_public_servo_recording'] == 'v1'
            for side, accepted in mirror.items():
                topic = info['groups'][side+'_hand']['endpoints']['servo_j']
                commands = [deserialize_message(m.data, JointState)
                            for _, _, m in reader.iter_messages(topics=[topic])]
                assert commands == accepted
            states = [deserialize_message(m.data, JointState)
                      for _, _, m in reader.iter_messages(topics=[states_topic])]
        assert {source_ns(m): dict(zip(m.name, m.position)) for m in states if start <= source_ns(m) <= end} == {
            ns: {key.removesuffix('.state'): value for key, value in fields.items() if key.endswith('.state')}
            for ns, fields in sampled.items() if start <= ns <= end}
    finally:
        recorder.stop()
        receiver.stop()
        recorder.shutdown()


@pytest.mark.parametrize('rig', [('HC_REALMAN', 221, False)], indirect=True)
def test_disabled_motion_grip_recording_is_absent(rig):
    assert 'grip_targets' not in rig.info[-1]['endpoints']
    assert GRIP_TARGETS not in {s['topic'] for s in recording_subscriptions(rig.ros)}
    assert not rig.node.get_publishers_info_by_topic(GRIP_TARGETS)

@pytest.mark.parametrize('rig', [('x1', 220, True)], indirect=True)
def test_dagger_only_granted_motion_or_slew_limited_manual_owns_grip(rig):
    from std_msgs.msg import Header

    control = rig.bridge.ownership
    ack = rig.node.create_publisher(String, '/status/control/ack', 20)
    clutch = rig.node.create_publisher(String, '/events/teleop/clutch', 10)
    peers = dict(motion='fixture-solver', teleop='fixture-controller')
    permits = {}
    pressed = False
    sequence = 0

    def grant(msg):
        parts = msg.frame_id.split('#')
        if len(parts) == 4:
            token, stage, solver_peer, teleop_peer = parts
            for name, target in [('motion', solver_peer), ('teleop', teleop_peer)]:
                if peers[name] == target:
                    permits[name] = token, stage

    def heartbeat():
        nonlocal sequence
        sequence += 1
        stamp = rig.node.get_clock().now().nanoseconds
        for role, identity in peers.items():
            token, phase = permits.get(role, ('', ''))
            ack.publish(String(data=json.dumps(dict(participant=role, instance=identity,
                token=token, phase=phase, success=True, stamp_ns=stamp))))
        clutch.publish(String(data=json.dumps(dict(device_instance=peers['teleop'], sequence=sequence,
            stamp_ns=stamp, valid=True, gripped=pressed))))

    rig.node.create_subscription(Header, '/control/motion/permit', grant, 10)
    rig.node.create_timer(.02, heartbeat)
    control.enable()
    rig.wait(lambda: control.input_armed and set(control.peers) == set(peers))
    control.start_auto(recording_ready=True, control_ready=rig.bridge.control_ready())
    rig.wait(lambda: control.state == 'AUTO')
    rig.send('vr', 'right', 1)
    rig.send('motion', 'right', 0)
    rig.wait(lambda: rig.hands['right'] and rig.samples[-1][1].get('right_grip.state') == 0)
    rig.native('right', 0)
    assert len(rig.hands['right']) == 1

    pressed = True
    rig.wait(lambda: control.state == 'MANUAL')
    token = control.token.key() + '#'
    grip = rig.api.binary_grips['right_hand']
    posture = [opened + (closed - opened) * .005 for opened, closed in zip(grip.opened, grip.closed)]
    rig.send('motion', 'right', 0)
    rig.send('vr', 'right', 1)                  # ordinary VR has no intervention lease
    rig.send('vr', 'right', 1, token)           # a takeover must preserve its limited physical target
    rig.pump(.08)
    assert len(rig.hands['right']) == 1
    assert not rig.samples[-1][1]
    rig.send('vr', 'right', 1, token, posture=posture)
    rig.wait(lambda: len(rig.hands['right']) == 2 and rig.samples[-1][1].get('right_grip.state') == 1)
    native = dict(zip(rig.hands['right'][-1].name, rig.hands['right'][-1].position))
    assert [native[n] for n in grip.native_names] == pytest.approx(posture)
    assert rig.samples[-1][1]['right_grip.action'] == 1

    pressed = False
    rig.wait(lambda: control.state == 'AUTO')
    rig.send('vr', 'right', 1, token, posture=posture)
    rig.send('motion', 'right', 0)
    rig.wait(lambda: len(rig.hands['right']) == 3 and rig.samples[-1][1].get('right_grip.state') == 0)
    rig.native('right', 0)
    rig.pump(.06)
    assert len(rig.hands['right']) == 3
    control.disable()

@pytest.mark.parametrize('rig', [('openarmx', 222, True)], indirect=True)
def test_public_fingers_and_mixed_targets_update_bits_and_original_replay(rig, tmp_path):
    from middleware.core.robot_api import INTERNAL_COMMAND
    from middleware.core.topic_player import TopicPlayer

    grip = rig.api.binary_grips['right_hand']
    model_finger = grip.native_names[0]
    model_arm = rig.api.groups['right_arm'][0]
    names = {n: rig.api.joints[n]['public_name'] for n in (model_arm, model_finger)}
    physical = []
    rig.node.create_subscription(JointState, INTERNAL_COMMAND, physical.append, 64)
    legacy = rig.node.create_publisher(JointState, rig.ros['command_mux']['motion_topic'], 10)
    rig.wait(lambda: rig.samples and legacy.get_subscription_count() and rig.inputs['motion', 'right'].get_subscription_count())
    rig.bridge.set_command_output_enabled(True)

    def joint_target(position, *, mixed=False):
        positions = {model_finger: position}
        if mixed:
            positions[model_arm] = rig.api.teleop['robot']['initial_joints'][model_arm]
        message = JointState(name=[names[n] for n in positions], position=list(positions.values()))
        message.header.stamp = rig.node.get_clock().now().to_msg()
        legacy.publish(message)
        rig.wait(lambda: any(m.header.stamp == message.header.stamp for m in physical))
        target = next(m for m in physical if m.header.stamp == message.header.stamp)
        assert dict(zip(target.name, target.position)) == pytest.approx(positions)

    rig.send('motion', 'right', 1)
    rig.wait(lambda: rig.hands['right'] and rig.samples[-1][1].get('right_grip.state') == 1)
    joint_target((grip.closed[0] + grip.opened[0])/2, mixed=True)
    rig.wait(lambda: not rig.samples[-1][1])
    joint_target(grip.opened[0])
    rig.wait(lambda: rig.samples[-1][1].get('right_grip.state') == 0)
    joint_target(grip.closed[0], mixed=True)
    rig.wait(lambda: rig.samples[-1][1].get('right_grip.state') == 1)

    # Record only logical grip DDS, the same MCAP the dashboard can replay.
    item = dict(topic=GRIP_TARGETS, type='sensor_msgs/msg/JointState', outputs=['record'],
                qos_reliability='reliable')
    directory = tmp_path/'replay'
    recorder = TopicRecorder(dict(directory=str(directory)), tmp_path, topics=[item])
    receiver = RosRecordingExecutor({**rig.ros, 'subscriptions': [item]}, recorder)
    player = TopicPlayer(directory, lambda: rig.bridge, active_profile_provider=lambda: rig.api.profile_id,
                         active_api_metadata_provider=lambda: rig.metadata)
    try:
        # Clear preceding targets before warming the new DDS reader.
        rig.bridge.set_command_output_enabled(False)
        rig.wait(lambda: not rig.samples[-1][1])
        receiver.prepare_recording()
        path = Path(recorder.start('roundtrip', rig.metadata))
        rig.wait(rig.bridge.control_ready)
        rig.bridge.set_command_output_enabled(True)
        rig.send('motion', 'right', 0)
        rig.wait(lambda: len(rig.hands['right']) == 2 and rig.samples[-1][1].get('right_grip.state') == 0)
        rig.pump(.14)
        rig.send('motion', 'right', 1)
        rig.wait(lambda: len(rig.hands['right']) == 3 and rig.samples[-1][1].get('right_grip.state') == 1)
        rig.pump(.15)
        result = recorder.stop()
        assert result['error'] is None and result['dropped'] == 0
        with path.open('rb') as stream:
            source_bits = []
            for _, _, packet in make_reader(stream).iter_messages(topics=[GRIP_TARGETS]):
                msg = deserialize_message(packet.data, JointState)
                fields = dict(zip(msg.name, msg.position))
                bit = fields.get('right_grip.action')
                if bit is not None and (not source_bits or bit != source_bits[-1]):
                    source_bits.append(bit)
            assert source_bits == [0., 1.]

        rig.wait(rig.bridge.control_ready)
        # Drain pre-replay observations up to a timestamp from the new output epoch.
        rig.bridge.set_command_output_enabled(True)
        cutoff = rig.node.get_clock().now().nanoseconds
        rig.wait(lambda: rig.samples[-1][0] >= cutoff and not rig.samples[-1][1])
        start = len(rig.samples)
        player.play(path.name, mode='drive')
        rig.wait(lambda: player.status()['state'] in {'completed', 'error'})
        assert player.status()['state'] == 'completed', player.status()
        assert len(rig.hands['right']) == 5
        for i, expected in enumerate(source_bits, 3):
            rig.native('right', expected, i)
        replay_bits = []
        for _, fields in rig.samples[start:]:
            bit = fields.get('right_grip.action')
            if bit is not None and (not replay_bits or bit != replay_bits[-1]):
                replay_bits.append(bit)
        assert replay_bits == source_bits
        rig.wait(lambda: not rig.samples[-1][1])
    finally:
        player.stop(require_reset=False)
        recorder.stop()
        receiver.stop()
        recorder.shutdown()
