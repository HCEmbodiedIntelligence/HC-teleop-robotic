import time
from pathlib import Path

import pytest
from mcap.reader import make_reader
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from middleware.core.robot.robot_api import GRIP_TARGETS, SERVO_J_HAND_STATE
from middleware.core.recording.ros_recording_executor import recording_subscriptions
from middleware.core.recording.topic_recorder import TopicRecorder, _inspect_mcap_file, enqueue_record


@pytest.mark.parametrize('profile', ['x1', 'other'])
@pytest.mark.parametrize('reusable', [False, True])
def test_selected_topics_include_empty_channels_and_preserve_real_samples(tmp_path, profile, reusable):
    subscriptions = [
        dict(topic='/custom/sensor', type='std_msgs/msg/String', outputs=['record']),
        dict(topic='/custom/no_publisher', type='std_msgs/msg/String', outputs=['record']),
        dict(topic='/custom/unselected', type='std_msgs/msg/String', outputs=['websocket']),
        dict(topic='/custom/disabled', type='std_msgs/msg/String', outputs=['record'], enabled=False),
    ]
    selected = recording_subscriptions(dict(legacy_control_profile=profile, subscriptions=subscriptions))
    recorder = TopicRecorder(dict(directory=str(tmp_path), reuse_writer_process=reusable),
                             tmp_path, topics=selected)
    raw = serialize_message(String(data='real sample'))
    try:
        # A completely silent recording still declares every selected channel.
        empty = Path(recorder.start('empty', {'profile_id': profile}))
        recorder.stop()
        info = _inspect_mcap_file(empty)
        assert info['message_count'] == 0
        assert info['topic_count'] == 2
        assert {c['topic']: c['count'] for c in info['channels']} == {
            '/custom/sensor': 0, '/custom/no_publisher': 0}
        with empty.open('rb') as stream:
            reader = make_reader(stream)
            assert list(reader.iter_messages()) == []
            summary = reader.get_summary()
            assert summary.statistics.message_start_time == summary.statistics.message_end_time == 0
            assert all(s.data for s in summary.schemas.values())

        path = Path(recorder.start('sample', {'profile_id': profile}))
        stamp = time.time_ns()
        event = dict(topic='/custom/sensor', msg_type='std_msgs/msg/String', _raw=raw, stamp_ns=stamp)
        assert not recorder.record(dict(topic='/events/control/intervention', payload={'automatic': True}))
        assert not recorder.record({**event, 'topic': '/custom/unselected'})
        # The raw ROS worker enqueues directly; enforce the same selection there.
        assert enqueue_record(recorder.ipc_resources(), {**event, 'topic': '/custom/disabled'})
        assert recorder.record(event)
        status = recorder.stop()
        assert status['error'] is None
        with path.open('rb') as stream:
            samples = [(c.topic, m.data, m.log_time, m.publish_time)
                       for _, c, m in make_reader(stream).iter_messages()]
        assert samples == [('/custom/sensor', raw, stamp, stamp)]
        info = _inspect_mcap_file(path)
        assert info['message_count'] == 1
        assert info['topic_count'] == 2
        assert {c['topic']: c['count'] for c in info['channels']} == {
            '/custom/sensor': 1, '/custom/no_publisher': 0}
    finally:
        recorder.shutdown()


def test_empty_page_selection_does_not_record_any_topic(tmp_path):
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=[])
    try:
        path = Path(recorder.start('none'))
        assert not recorder.record(dict(topic='/anything', msg_type='std_msgs/msg/String',
                                        _raw=serialize_message(String(data='not selected'))))
        recorder.stop()
        info = _inspect_mcap_file(path)
        assert info['message_count'] == info['topic_count'] == 0
    finally:
        recorder.shutdown()


@pytest.mark.parametrize("emitted", [(), ("/observation/hands/joint_states",), (SERVO_J_HAND_STATE,),
                                    ("/observation/hands/joint_states", SERVO_J_HAND_STATE)])
def test_ordinary_logical_grip_archive_registers_only_received_physical_feedback(tmp_path, emitted):
    kind = "sensor_msgs/msg/JointState"
    physical = {"/observation/hands/joint_states", SERVO_J_HAND_STATE}
    required = {"/observation/joint_states", "/action/joint_states", GRIP_TARGETS}
    selected = recording_subscriptions(dict(
        servo_j_profile="HC_REALMAN", grip_targets=GRIP_TARGETS,
        subscriptions=[dict(topic=t, type=kind, outputs=["record"])
                       for t in ("/observation/joint_states", "/action/joint_states", "/observation/hands/joint_states")],
    ))
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=selected)
    raw = serialize_message(JointState(name=["left_gripper"], position=[0.75]))
    try:
        path = Path(recorder.start("logical", {"profile_id": "HC_REALMAN"}))
        stamp = time.time_ns()
        for topic in emitted:
            assert recorder.record(dict(topic=topic, msg_type=kind, _raw=raw, stamp_ns=stamp))
        recorder.stop()
        with path.open("rb") as stream:
            reader = make_reader(stream)
            topics = {channel.topic for channel in reader.get_summary().channels.values()}
            assert required <= topics
            assert topics & physical == set(emitted)
            saved = [(ch.topic, msg.log_time, msg.data) for _, ch, msg in reader.iter_messages()]
            assert sorted(saved) == sorted((t, stamp, raw) for t in emitted)
    finally:
        recorder.shutdown()


@pytest.mark.parametrize("frozen", [False, True])
def test_explicit_physical_feedback_contract_keeps_missing_channels_visible(tmp_path, frozen):
    topics = {"/observation/hands/joint_states", SERVO_J_HAND_STATE}
    metadata = {"profile_id": "HC_REALMAN"}
    if frozen:
        topics.add(GRIP_TARGETS)
        metadata["capture_snapshot"] = "{}"
    selected = [dict(topic=t, type="sensor_msgs/msg/JointState") for t in topics]
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=selected)
    try:
        path = Path(recorder.start("required-feedback", metadata))
        recorder.stop()
        with path.open("rb") as stream:
            summary = make_reader(stream).get_summary()
            assert {ch.topic for ch in summary.channels.values()} == topics
            assert summary.statistics.message_count == 0
    finally:
        recorder.shutdown()
