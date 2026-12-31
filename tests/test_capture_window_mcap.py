"""Exercise recorder workers and real CDR without a robot or ROS publisher."""
from pathlib import Path

import pytest
from mcap.reader import make_reader
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage

from middleware.core.recording.capture_window import read_capture_metadata
from middleware.core.recording.ros_recording_executor import RosRecordingExecutor
from middleware.core.recording.topic_recorder import TopicRecorder


def test_x1l_resident_capture_describes_configured_qos_and_excludes_health_only_input(tmp_path, monkeypatch):
    monkeypatch.setenv("HC_MCAP_PREWARM_READERS", "1")
    pose = '/observation/left_arm/pose'
    action = '/action/joint_states'
    items = [dict(topic=pose, type="geometry_msgs/msg/PoseStamped", qos_reliability="reliable", outputs=["record"]),
             dict(topic=action, type="sensor_msgs/msg/JointState", outputs=["record"])]
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=items)
    try:
        RosRecordingExecutor(dict(legacy_control_profile='x1l', subscriptions=items,
                                  record_action_at_publication=True), recorder)
        recorder.prepare_capture_window = None
        path = Path(recorder.start('resident', {'profile_id': 'x1l'}))
        result = recorder.stop()
        window = read_capture_metadata(path)['capture_window']
        assert window == result['capture_window']
        assert pose in window['buffered_topics']
        assert 'configured recording QoS retained for ' + pose in window['warm_sensor_qos']
        assert action not in window['warm_sensor_qos']
    finally:
        recorder.shutdown()


def frame(stamp, data):
    message = CompressedImage(format='png', data=data)
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    return serialize_message(message)


@pytest.mark.parametrize(('profile','task_managed'), [
    ('x1', False), ('HC_REALMAN', False), ('openarmx', False), ('custom_bimanual', True),
])
def test_closed_ordinary_mcap_persists_source_window_and_only_in_window_payloads(tmp_path, profile, task_managed):
    color = '/observation/cameras/head/color/compressed'
    depth = color.replace('/color/', '/depth/')
    topics = [dict(topic=t, type='sensor_msgs/msg/CompressedImage') for t in (color, depth)]
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=topics)
    # Exercise the raw CDR ingress helper and the actual writer subprocess; do
    # not start any ROS nodes or change a robot's command output.
    executor = RosRecordingExecutor({}, recorder)
    recorder.prepare_capture_window = None
    recorder.task_managed = task_managed  # TaskRecorder also manages ordinary local captures.
    try:
        path = Path(recorder.start('window', {'profile_id': profile}))
        opened = recorder.status()['capture_window']
        start = opened['admission_start_ns']
        source = opened['window_start_ns']
        assert start - source == opened['pre_roll_ns'] == 250_000_000
        assert {color, depth} <= set(opened['buffered_topics'])
        executor._handle_message(frame(source-1, b'too-early'), topic=color,
            msg_type='sensor_msgs/msg/CompressedImage', max_hz=0.)
        color_raw, depth_raw = frame(source, b'original-color'), frame(source, b'original-depth')
        executor._handle_message(color_raw, topic=color, msg_type='sensor_msgs/msg/CompressedImage', max_hz=0.)
        intent = recorder.request_capture_stop()
        assert intent['action_at_publication'] == 'false'
        # Depth arrives after stop intent but has the same original exposure.
        executor._handle_message(depth_raw, topic=depth, msg_type='sensor_msgs/msg/CompressedImage', max_hz=0.)
        last = frame(intent['stop_requested_ns'], b'at-stop')
        executor._handle_message(last, topic=color, msg_type='sensor_msgs/msg/CompressedImage', max_hz=0.)
        executor._handle_message(frame(intent['stop_requested_ns']+1, b'after-stop'),
            topic=color, msg_type='sensor_msgs/msg/CompressedImage', max_hz=0.)
        result = recorder.stop()
        metadata = read_capture_metadata(path)
        window = metadata['capture_window']
        assert window['admission_start_ns'] == start
        assert window['stop_requested_ns'] == intent['stop_requested_ns']
        assert window['late_arrival_budget_ns'] == 250_000_000
        assert window['raw_ingress_closed_ns'] >= window['stop_requested_ns']
        assert window == result['capture_window']
        with path.open('rb') as stream:
            actual = [(channel.topic, message.data) for _, channel, message in make_reader(stream).iter_messages()]
        assert actual == [(color, color_raw), (depth, depth_raw), (color, last)]
        assert result['accepted'] == result['messages'] == 3
        assert result['dropped'] == 0 and result['error'] is None
        assert metadata['capture_audit']['rgbd']['/observation/cameras/head']['paired_exact'] == 1
        assert result['capture_audit'] == metadata['capture_audit']
    finally:
        recorder.shutdown()


def test_ordinary_mcap_persists_source_gaps_from_stored_joint_headers(tmp_path):
    import time
    from test_recording_action_labels import ACTION_TOPIC, FEEDBACK_TOPIC, JOINT_TYPE, joint

    topics = [dict(topic=t, type=JOINT_TYPE) for t in (ACTION_TOPIC, FEEDBACK_TOPIC)]
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=topics)
    try:
        path = Path(recorder.start('gap', {'profile_id': 'HC_REALMAN'}))
        received = time.time_ns()
        # All receipts are adjacent; the source actually paused twice.
        base = received - 200_000_000  # All evidence falls inside the ordinary pre-roll window.
        for i, stamp in enumerate([base, base+30_000_000, base+60_000_001,
                                   base+60_000_001, base+160_000_001, 0, received+50_000_000]):
            assert recorder.record(joint(FEEDBACK_TOPIC, received+i, age=received+i-stamp))
        for i, stamp in enumerate([base, base+100_000_000, base+50_000_000]):
            assert recorder.record(joint(ACTION_TOPIC, received+i, age=received+i-stamp))
        result = recorder.stop()
        assert not result['error']
        evidence = read_capture_metadata(path)['capture_audit']['joint_source_intervals']
        assert result['capture_audit']['joint_source_intervals'] == evidence
        assert evidence[FEEDBACK_TOPIC] == dict(valid_headers=5, invalid_headers=2,
            duplicate_headers=1, out_of_order_headers=0, max_gap_ns=100_000_000,
            threshold_ns=30_000_000, gaps_over_threshold=2)
        assert evidence[ACTION_TOPIC]['out_of_order_headers'] == 1
        assert evidence[ACTION_TOPIC]['max_gap_ns'] is None
        assert evidence[ACTION_TOPIC]['gaps_over_threshold'] is None
        assert result['messages'] == 10
    finally:
        recorder.shutdown()


def test_x1_source_gap_audit_uses_real_targets_during_feedback_labeling(tmp_path):
    import time
    from test_recording_action_labels import (ACTION_TOPIC, FEEDBACK_TOPIC, JOINT_TYPE, OWNERSHIP_TOPIC,
        POLICY, PUBLISHED_TOPIC, STATUS_TOPIC, joint, owner, status)

    topics = [dict(topic=topic, type=kind) for topic, kind in [
        (ACTION_TOPIC, JOINT_TYPE), (FEEDBACK_TOPIC, JOINT_TYPE),
        (STATUS_TOPIC, 'std_msgs/msg/String'), (OWNERSHIP_TOPIC, 'std_msgs/msg/String')]]
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path, topics=topics)
    recorder.action_label_policy = POLICY
    try:
        path = Path(recorder.start('x1-gap', {'profile_id': 'x1'}))
        start = time.time_ns() - 120_000_000
        for event in [joint(ACTION_TOPIC, start), owner(start+1), status(start+2),
                      joint(FEEDBACK_TOPIC, start+10_000_000), joint(FEEDBACK_TOPIC, start+20_000_000),
                      joint(FEEDBACK_TOPIC, start+30_000_000), joint(ACTION_TOPIC, start+90_000_000)]:
            assert recorder.record(event)
        recorder.stop()
        evidence = read_capture_metadata(path)['capture_audit']['joint_source_intervals']
        assert set(evidence) == {FEEDBACK_TOPIC, PUBLISHED_TOPIC}
        assert evidence[PUBLISHED_TOPIC]['valid_headers'] == 2
        assert evidence[PUBLISHED_TOPIC]['max_gap_ns'] == 90_000_000
        assert evidence[PUBLISHED_TOPIC]['gaps_over_threshold'] == 1
        with path.open('rb') as stream:
            labels = [m for _, c, m in make_reader(stream).iter_messages() if c.topic == ACTION_TOPIC]
        assert len(labels) > 2
    finally:
        recorder.shutdown()


@pytest.mark.parametrize(('metadata','reusable'), [
    (dict(profile_id='x1', capture_snapshot='{}'), False),
    (dict(profile_id='HC_REALMAN', capture_snapshots='{}'), False),
    (dict(profile_id='openarmx', capture_mode='corrections_only'), False),
    (dict(profile_id='custom_bimanual', capture_mode='full_session'), False),
    (dict(profile_id='HC_REALMAN'), True),
])
def test_frozen_task_and_dagger_captures_keep_their_original_boundaries(tmp_path, metadata, reusable):
    recorder = TopicRecorder(dict(directory=str(tmp_path), reuse_writer_process=reusable), tmp_path)
    try:
        path = Path(recorder.start('capture', metadata))
        assert recorder.status()['capture_window'] == {}
        assert recorder.request_capture_stop() == {}
        recorder.stop()
        assert 'capture_window' not in read_capture_metadata(path)
    finally:
        recorder.shutdown()


def test_truncated_writer_preserves_original_error_and_task_can_leave_active_state(tmp_path, monkeypatch):
    from test_platform_task_recording import connected
    _, _, task = connected(tmp_path, monkeypatch)
    calls = []
    close = task.recorder._artifacts.close
    monkeypatch.setattr(task.recorder._artifacts, 'close',
        lambda *args: (calls.append(args), close(*args))[-1])
    try:
        task.start('broken', {'profile_id':'x1'}, {'mode':'local'})
        process = task.recorder._process
        process.terminate()
        process.join(timeout=3)
        result = task.stop()
        assert task.active is None
        job = next(iter(task.jobs.values()))
        assert job['state'] == 'interrupted'
        assert 'MCAP writer exited' in task.recorder.status()['error']
        assert calls and 'MCAP writer exited' in calls[0][1]
    finally:
        task.close()
