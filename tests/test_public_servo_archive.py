"""Exercise ordinary capture selection and the DDS-to-MCAP path without a controller."""
import json
import time
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from mcap.reader import make_reader
from rclpy.context import Context
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState

from middleware.core.recording.public_servo import RECORDING_KEY, public_servo_topics
from middleware.core.recording.ros_recording_executor import RosRecordingExecutor, recording_inputs, recording_subscriptions
from middleware.core.recording.topic_recorder import TopicRecorder, read_recording_metadata
from middleware.core.robot.robot_api import RobotApiProfile

ROOT = Path(__file__).resolve().parents[1]
GRIP_STATE = '/status/motion/grip_states'
JOINT = 'sensor_msgs/msg/JointState'


def ordinary_config(info):
    return dict(public_servo_recording_topics=public_servo_topics(info), robot_api_profile='test',
                grip_states=GRIP_STATE, grip_targets='/status/motion/grip_targets',
                subscriptions=[dict(topic=f'/{kind}/joint_states', type=JOINT, outputs=['record'])
                               for kind in ('action', 'observation')])


@pytest.mark.parametrize('method', ['describe_motion', 'describe_servo_j'])
def test_recording_selection_uses_advertised_backend_and_respects_exclusions(tmp_path, method):
    api = RobotApiProfile(ROOT / 'adapters/robots/x1')
    info = getattr(api, method)()
    config = ordinary_config(info)
    selected = recording_subscriptions(config)
    canonical = {i['topic']: i['type'] for i in selected if i.get('public_servo')}
    assert canonical == public_servo_topics(info)
    assert ('/control/motion/right_arm/servo_p' in canonical) == (method == 'describe_motion')
    assert {f'/control/motion/{side}_hand/servo_j' for side in ('left', 'right')} <= canonical.keys()
    for topic in canonical:
        assert recording_inputs(topic, config) == ('/internal/recording' + topic,)
    assert any(i['topic'] == GRIP_STATE and i.get('ordinary_public') for i in selected)
    assert recording_subscriptions(config, include_public=False) == config['subscriptions']
    excluded = '/control/motion/left_arm/servo_j'
    config['subscriptions'].append(dict(topic=excluded, type=JOINT, enabled=False, outputs=['record']))
    selected = recording_subscriptions(config)
    assert excluded not in {i['topic'] for i in selected}

    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=selected)
    try:
        metadata = dict(profile_id='x1', robot_api_info=json.dumps(info), **{RECORDING_KEY: 'v1'})
        path = Path(recorder.start('partial', metadata))
        recorder.stop()
        assert read_recording_metadata(path)[RECORDING_KEY] == 'partial'
        path = Path(recorder.start('frozen', dict(metadata, capture_snapshot='{}')))
        recorder.stop()
        assert RECORDING_KEY not in read_recording_metadata(path)
        with path.open('rb') as stream:
            topics = {c.topic for c in make_reader(stream).get_summary().channels.values()}
            assert topics.isdisjoint(canonical) and GRIP_STATE not in topics
    finally:
        recorder.shutdown()


def test_real_dds_archives_only_selected_mirrors_under_public_names(tmp_path, monkeypatch):
    # The only participants are test publishers and a raw recorder on loopback.
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    api = RobotApiProfile(ROOT / 'adapters/robots/HC_REALMAN')
    info = api.describe_motion()
    config = dict(ordinary_config(info), domain_id=206, node_name='public_servo_archive_test')
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=recording_subscriptions(config))
    executor = RosRecordingExecutor(config, recorder)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=config['domain_id'])
    node = rclpy.create_node('selected_target_fixture', context=ctx)
    arm = '/control/motion/left_arm/servo_p'
    hand = '/control/motion/right_hand/servo_j'
    joints = '/control/motion/right_arm/servo_j'
    try:
        pubs = {topic: node.create_publisher(cls, source, 10) for topic, cls, source in [
            (arm, PoseStamped, '/internal/recording' + arm), (joints, JointState, '/internal/recording' + joints),
            (hand, JointState, '/internal/recording' + hand), (GRIP_STATE, JointState, GRIP_STATE)]}
        raw_request = node.create_publisher(PoseStamped, arm, 10)
        executor.prepare_recording()
        deadline = time.monotonic() + 5
        while not all(pub.get_subscription_count() for pub in pubs.values()) and time.monotonic() < deadline:
            time.sleep(.02)
        assert all(pub.get_subscription_count() for pub in pubs.values())
        assert raw_request.get_subscription_count() == 0
        path = Path(recorder.start('public-targets', dict(profile_id=api.profile_id, robot_api_info=json.dumps(info))))
        stamp = node.get_clock().now().to_msg()
        target = PoseStamped()
        target.header.frame_id = info['groups']['left_arm']['base_frame']
        target.pose.position.x, target.pose.orientation.w = .27, 1.
        messages = {arm: target, hand: JointState(name=['right_grip'], position=[1.]),
                    joints: JointState(name=['right_joint_1'], position=[.4]),
                    GRIP_STATE: JointState(name=['right_grip'], position=[0.])}
        ignored = PoseStamped()
        ignored.header.stamp = stamp
        ignored.pose.position.x = -8.
        raw_request.publish(ignored)
        for topic, message in messages.items():
            message.header.stamp = stamp
            pubs[topic].publish(message)
        deadline = time.monotonic() + 5
        while recorder.status()['accepted'] < len(messages) and time.monotonic() < deadline:
            time.sleep(.02)
        result = recorder.stop()
        assert result['accepted'] == result['messages'] == len(messages)
        assert not result['dropped'] and not result['error']
        assert read_recording_metadata(path)[RECORDING_KEY] == 'v1'
        with path.open('rb') as stream:
            reader = make_reader(stream)
            actual = [(ch.topic, schema.name, msg.data) for schema, ch, msg in reader.iter_messages()]
        assert {topic for topic, _, _ in actual} == messages.keys()
        for topic, kind, raw in actual:
            assert kind == public_servo_topics(info).get(topic, JOINT)
            assert deserialize_message(raw, type(messages[topic])) == messages[topic]
    finally:
        executor.stop()
        recorder.shutdown()
        node.destroy_node()
        ctx.try_shutdown()
