"""Logical grip discovery, ordinary raw MCAP conversion and drive replay on Motion."""
import json
from pathlib import Path
from unittest.mock import Mock

import pytest
from mcap.writer import Writer
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState

from middleware.core.recording.correction_recording import correction_action_event
from middleware.core.recording.lerobot_export import prepare_mcap
from middleware.core.robot.robot_api import ENDPOINTS, GRIP_TARGETS, SERVO_J_COMMANDED_STATE, RobotApiProfile
from middleware.core.recording.ros_recording_executor import recording_subscriptions
from middleware.core.recording.topic_player import TopicPlayer

ROOT = Path(__file__).resolve().parents[1]
KIND = 'sensor_msgs/msg/JointState'
STATE, REQUEST = ENDPOINTS['joint_states'], ENDPOINTS['joint_commands']


def manual_native_positions(grip):
    fingers = [(opened + (closed-opened)*.35) for opened, closed in zip(grip.opened, grip.closed)]
    return fingers + ([1.] if grip.marker else [])


def write_motion_capture(path, profile, *, with_command=True, capture_mode=None):
    info = profile.describe_motion()
    metadata = dict(profile_id=profile.profile_id, robot_api_schema=info['schema'],
                    robot_api_revision=profile.revision, robot_api_info=json.dumps(info))
    if capture_mode:
        metadata['capture_mode'] = capture_mode
    left = profile.binary_grips['left_hand']
    left_topic = info['groups']['left_hand']['native_command_topic']
    names = info['recording']['body']['joint_names']
    with path.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', metadata)
        schema = writer.register_schema(KIND, 'ros2msg', b'')
        topics = [STATE, REQUEST, GRIP_TARGETS, left_topic]
        if with_command:
            topics.append(SERVO_J_COMMANDED_STATE)
        channels = {topic: writer.register_channel(topic, 'cdr', schema) for topic in topics}
        for index, bit in enumerate((0., 1., 1.)):
            ns = 2_000_000_000 + index * 100_000_000
            fields = ['left_grip.state', 'left_grip.action', 'right_grip.state', 'right_grip.action']
            values = [float(index == 2), bit, 0., 0.]
            messages = [(STATE, names, [.12] * len(names)), (REQUEST, names, [.88] * len(names)),
                        (GRIP_TARGETS, fields, values)]
            if capture_mode == 'corrections_only':
                # This capture contains a MANUAL hand publication only, never a body command.
                messages = [m for m in messages if m[0] != REQUEST]
            if index == 1:
                evidence = dict(command_topic=left_topic, names=list(left.command_names),
                                positions=manual_native_positions(left), command_stamp_ns=ns-11,
                                stamp_ns=ns, key='manual', command_seq=1)
                raw = correction_action_event(evidence, {left_topic: left.command_names})
                assert raw['topic'] == left_topic
                writer.add_message(channels[left_topic], raw['stamp_ns'], raw['_raw'], raw['stamp_ns'])
            if with_command:
                messages.append((SERVO_J_COMMANDED_STATE, names, [.23] * len(names)))
            for topic, joints, positions in messages:
                msg = JointState(name=joints, position=positions)
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
                writer.add_message(channels[topic], ns, serialize_message(msg), ns)
        writer.finish()
    return metadata


@pytest.mark.parametrize('robot', ['x1', 'HC_REALMAN', 'openarmx'])
@pytest.mark.parametrize('capture_mode', [None, 'full_session'])
def test_motion_original_mcap_records_and_replays_published_targets(tmp_path, robot, capture_mode):
    profile = RobotApiProfile(ROOT / 'adapters/robots' / robot)
    info = profile.describe_motion()
    assert info['groups']['left_arm']['endpoints'] == profile.describe()['groups']['left_arm']['endpoints']
    assert info['groups']['left_arm']['fk_pose_topic'] == profile.describe()['groups']['left_arm']['fk_pose_topic']
    assert info['groups']['whole_body']['joint_states'] == STATE
    assert info['endpoints']['commanded_joint_states'] == SERVO_J_COMMANDED_STATE
    assert all('model_name' in j for j in info['joints'])
    subscriptions = dict(robot_api_profile=robot, grip_targets=GRIP_TARGETS, subscriptions=[
        dict(topic=t, type=KIND, outputs=['record']) for t in (REQUEST, STATE)])
    assert {s['topic'] for s in recording_subscriptions(subscriptions)} == {REQUEST, STATE, SERVO_J_COMMANDED_STATE, GRIP_TARGETS}
    assert {s['topic'] for s in recording_subscriptions(subscriptions, include_public=False)} == {REQUEST, STATE}

    path = tmp_path/'motion.mcap'
    metadata = write_motion_capture(path, profile, capture_mode=capture_mode)
    if capture_mode:
        path.with_suffix('.session.json').write_text(json.dumps(dict(
            start_ns=2_000_000_000, end_ns=2_210_000_000, interventions=[])))
    stage = tmp_path/'stage'
    stage.mkdir()
    result = json.loads(prepare_mcap(path, stage, 10, 'motion', robot).read_text())
    body = info['recording']['body']
    assert result['joint_names'][:len(body['model_names'])] == body['joint_names' if capture_mode else 'model_names']
    rows = result['episodes'][0]
    assert len(rows) == 3
    li = result['joint_names'].index('left_grip')
    assert [r['values']['observation.state'][li] for r in rows] == [0., 0., 1.]
    assert [r['values']['action'][li] for r in rows] == [0., 1., 1.]
    assert all(r['values']['observation.state'][0] == pytest.approx(.12) for r in rows)
    assert all(r['values']['action'][0] == pytest.approx(.23) for r in rows)

    sink = Mock()
    player = TopicPlayer(tmp_path, lambda: sink, active_profile_provider=lambda: robot,
                         active_api_metadata_provider=lambda: metadata)
    try:
        player.play(path.name, speed=10)
        player._thread.join(2)
        assert player.status()['state'] == 'completed', player.status()
        sent = [(c.args[0], deserialize_message(c.args[2], JointState)) for c in sink.publish_raw.call_args_list]
        assert [msg.position[0] for t, msg in sent if t == REQUEST] == pytest.approx([.23] * 3)
        left = profile.binary_grips['left_hand']
        topic = info['groups']['left_hand']['native_command_topic']
        assert [list(msg.position) for t, msg in sent if t == topic] == [list(left.encode(bit)) for bit in (0,1)]
        assert len(sent) == 6
    finally:
        player.stop(require_reset=False)


def test_motion_export_requires_published_body_action_even_with_candidate_requests(tmp_path):
    profile = RobotApiProfile(ROOT/'adapters/robots/openarmx')
    path = tmp_path/'candidate.mcap'
    write_motion_capture(path, profile, with_command=False)
    stage = tmp_path/'stage'
    stage.mkdir()
    with pytest.raises(ValueError, match='Missing real body samples'):
        prepare_mcap(path, stage, 10, 'motion', profile.profile_id)

@pytest.mark.parametrize('robot', ['x1', 'HC_REALMAN', 'openarmx'])
def test_motion_correction_replays_only_manual_native_hand_evidence(tmp_path, robot):
    profile = RobotApiProfile(ROOT/'adapters/robots'/robot)
    path = tmp_path/'correction.mcap'
    metadata = write_motion_capture(path, profile, with_command=False, capture_mode='corrections_only')
    sink = Mock()
    player = TopicPlayer(tmp_path, lambda: sink, active_profile_provider=lambda: robot,
                         active_api_metadata_provider=lambda: metadata)
    try:
        player.play(path.name, speed=10)
        player._thread.join(2)
        assert player.status()['state'] == 'completed', player.status()
        assert sink.publish_raw.call_count == 1
        topic, kind, raw = sink.publish_raw.call_args.args
        assert topic == profile.teleop['grippers']['left']['finger_topic']
        sent = deserialize_message(raw, JointState)
        assert kind == KIND
        assert list(sent.position) == manual_native_positions(profile.binary_grips['left_hand'])
        assert sent.header.stamp.sec*10**9 + sent.header.stamp.nanosec == 2_099_999_989
    finally:
        player.stop(require_reset=False)


def test_motion_correction_hand_receipt_requires_configured_driver_and_source_stamp():
    hands = {'/action/left_hand/joint_states': ('finger',)}
    good = dict(command_topic=next(iter(hands)), names=['finger'], positions=[.25],
                stamp_ns=1024, command_stamp_ns=768, command_seq=1, key='manual')
    assert correction_action_event(good, hands)['topic'] == good['command_topic']
    for patch in (dict(command_topic=REQUEST), dict(names=['arm']), dict(command_stamp_ns=None),
                  dict(positions=[float('nan')]), dict(positions=[])):
        assert correction_action_event(dict(good, **patch), hands) is None
    body = {key:value for key,value in good.items() if key not in ('command_topic', 'command_stamp_ns')}
    assert correction_action_event(body, hands)['topic'] == REQUEST


def test_motion_discovery_skips_grips_without_mux_and_supports_observation_only_body_group():
    profile = RobotApiProfile(ROOT/'adapters/robots/openarmx')
    assert 'grip_targets' not in profile.describe_motion({'command_mux': {'enabled': False}})['endpoints']
    del profile.groups['whole_body']
    info = profile.describe_motion()
    assert info['groups']['whole_body']['endpoints'] == {}
    assert info['groups']['whole_body']['joint_states'] == STATE
    assert info['recording']['body']['model_names'] == profile.groups['left_arm'] + profile.groups['right_arm']


@pytest.mark.parametrize('mode', ['corrections_only', 'full_session'])
def test_motion_dagger_capture_retains_grip_clock_and_routes_manual_receipt(tmp_path, monkeypatch, mode):
    from dataclasses import asdict
    from types import SimpleNamespace
    import threading
    import time
    import rclpy
    from mcap.reader import make_reader
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from middleware.core.control.control_ownership import ControlToken
    from middleware.core.control.grip_targets import GripTargetPublisher
    from tests.correction_recording_support import config, service

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    context = Context()
    rclpy.init(context=context, domain_id=226)
    node = rclpy.create_node('motion_dagger_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    profile = RobotApiProfile(ROOT/'adapters/robots/openarmx')
    info = profile.describe_motion()
    bridge = SimpleNamespace(_ownership_callback_group=None, _lock=threading.RLock(), _stop=threading.Event(),
        _command_output_enabled=True, _ready_locked=lambda now: True, _actor_output_blocked=lambda: False)
    sampler = GripTargetPublisher(node, bridge, profile)
    left = profile.binary_grips['left_hand']
    topic = info['groups']['left_hand']['native_command_topic']
    pubs = {name: node.create_publisher(JointState, name, 10) for name in
            (STATE, REQUEST, SERVO_J_COMMANDED_STATE, topic)}
    ros = dict(enabled=True, domain_id=226, robot_api_profile=str(profile.directory), grip_targets=GRIP_TARGETS,
               subscriptions=[dict(topic=t, type=KIND, outputs=['record']) for t in (STATE, REQUEST)])
    recorder = service(config(tmp_path), tmp_path, ros)
    token = ControlToken('controller', 'session', 1, 'vr', 'manual')
    body_names = info['recording']['body']['joint_names']
    meta = dict(profile_id=profile.profile_id, robot_api_schema=info['schema'],
                robot_api_revision=profile.revision, robot_api_info=json.dumps(info))

    def message(names, positions):
        msg = JointState(name=list(names), position=list(positions))
        msg.header.stamp = node.get_clock().now().to_msg()
        return msg

    def send_body():
        for name, value in ((STATE,.12), (REQUEST,.88), (SERVO_J_COMMANDED_STATE,.23)):
            pubs[name].publish(message(body_names, [value]*len(body_names)))

    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.003)

    def until(predicate):
        deadline = time.monotonic()+12
        while not predicate():
            assert time.monotonic() < deadline, recorder.status()
            pump(.02)

    timer = node.create_timer(.01, send_body)
    try:
        recorder.prepare_corrections(meta, mode)
        until(
            lambda: recorder.corrections.status()['ready']
            and pubs[STATE].get_subscription_count()
            and sampler.publisher.get_subscription_count()
        )
        if mode == 'full_session':
            until(lambda: pubs[topic].get_subscription_count() and pubs[SERVO_J_COMMANDED_STATE].get_subscription_count())
        for group, grip in profile.binary_grips.items():
            msg = message(grip.command_names, grip.encode(0))
            sampler.targets.sent(sampler.targets.intent(group, msg))
        pump(.08)
        recorder.correction_open(token, time.time_ns())
        pump(.05)
        hand = message(left.command_names, left.encode(1))
        stamp = hand.header.stamp.sec*10**9+hand.header.stamp.nanosec
        pubs[topic].publish(hand)
        sampler.targets.sent(sampler.targets.intent('left_hand', hand))
        receipt = dict(asdict(token), stamp_ns=time.time_ns(), command_seq=1,
            action_stage='sent', action_boundary='hc_final', intervention=True,
            names=list(hand.name), positions=list(hand.position), command_topic=topic, command_stamp_ns=stamp)
        recorder.correction_action(receipt)
        pump(.08)
        recorder.correction_close(token, time.time_ns(), 1, 'release')
        if mode == 'corrections_only':
            until(lambda: any(job['capture_state']=='source_complete' for job in recorder.corrections.jobs.values()))
        recorder.stop_corrections()
        until(lambda: not recorder.pending)
        path = next(Path(job['path']) for job in recorder.records() if job.get('path'))
        with path.open('rb') as f:
            messages = list(make_reader(f).iter_messages())
        def samples(topic):
            return [deserialize_message(m.data, JointState) for _, c, m in messages if c.topic == topic]
        latched = samples(GRIP_TARGETS)
        assert len(latched) >= 3
        pairs = [(dict(zip(m.name, m.position))['left_grip.state'],
                  dict(zip(m.name, m.position))['left_grip.action']) for m in latched if 'left_grip.state' in m.name]
        assert (0.,1.) in pairs and (1.,1.) in pairs
        native = samples(topic)
        assert len(native)==1 and native[0]==hand
        if mode == 'corrections_only':
            assert not samples(REQUEST) and not samples(SERVO_J_COMMANDED_STATE)
        else:
            assert samples(REQUEST) and samples(SERVO_J_COMMANDED_STATE)
    finally:
        recorder.shutdown()
        node.destroy_timer(timer)
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
