"""Localhost-only evidence: stalled image consumer cannot queue state history."""
import os
import signal
import struct
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip('rclpy')
from mcap.reader import make_reader
import rclpy
from rclpy.context import Context
from sensor_msgs.msg import JointState, CompressedImage

from middleware.core.recording.ros_recording_executor import RosRecordingExecutor
from middleware.core.recording.topic_recorder import TopicRecorder


def wait_until(predicate, timeout=5.):
    deadline = time.monotonic()+timeout
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(.01)


@pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID') != '231' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
                    reason='requires explicitly reserved localhost ROS domain 231')
@pytest.mark.parametrize('profile', ['x1', 'HC_REALMAN', 'openarmx'])
def test_stalled_image_reader_does_not_drop_small_headers_or_truncate_fixed_window(tmp_path, profile):
    context = Context()
    rclpy.init(context=context, domain_id=231)
    node = rclpy.create_node('test_independent_recording_sources', context=context)
    small = ['/observation/joint_states', '/control/joint_cmd', '/control/solver/joint_targets',
             '/status/motion/commanded_joint_states']
    images = ['/observation/cameras/head/'+kind+'/compressed' for kind in ('color', 'depth')]
    items = [dict(topic=topic, type='sensor_msgs/msg/JointState', outputs=['record']) for topic in small]
    items += [dict(topic=topic, type='sensor_msgs/msg/CompressedImage', outputs=['record']) for topic in images]
    publishers = {topic: node.create_publisher(JointState if topic in small else CompressedImage, topic, 10)
                  for topic in small+images}
    recorder = TopicRecorder({'directory':'captures'}, tmp_path, topics=items)
    config = dict(enabled=True, domain_id=231, legacy_control_profile=profile,
                  isolated_control_process=True, subscriptions=items)
    receiver = RosRecordingExecutor(config, recorder)
    stopped = threading.Event()
    published = []
    def produce():
        sequence, deadline = 0, time.monotonic()
        payload = b'raw-recording-payload'*8000
        while not stopped.is_set():
            ns = time.time_ns()
            state = JointState(name=['test_joint'], position=[sequence*.00001])
            state.header.stamp.sec, state.header.stamp.nanosec = divmod(ns, 1_000_000_000)
            for topic in small:
                publishers[topic].publish(state)
            published.append(ns)
            if sequence % 3 == 0:
                image = CompressedImage(header=state.header, format='jpeg', data=payload)
                for topic in images:
                    publishers[topic].publish(image)
            sequence += 1
            deadline += .01
            stopped.wait(max(0., deadline-time.monotonic()))
    producer = threading.Thread(target=produce, daemon=True)
    paused = None
    try:
        receiver.prepare_recording()
        producer.start()
        wait_until(lambda: all(pub.get_subscription_count() for pub in publishers.values()))
        wait_until(lambda: all(x.get('received',0) > 10 for x in receiver.status()['readers']))
        path = Path(recorder.start('reader-isolation.mcap', {'profile_id':profile}))
        status = receiver.status()
        assert {worker['group'] for worker in status['readers']} == {'small','images'}
        assert status['priority'] == ('normal' if profile == 'x1' else 'low')
        image_pid = next(worker['pid'] for worker in status['readers'] if worker['group'] == 'images')
        small_pid = next(worker['pid'] for worker in status['readers'] if worker['group'] == 'small')
        assert image_pid != small_pid
        time.sleep(.4)
        os.kill(image_pid, signal.SIGSTOP)
        paused = image_pid
        time.sleep(.35)
        # Reader status runs at 2 Hz; the MCAP equality assertion below proves
        # every state packet, even while the entire image process was stopped.
        os.kill(image_pid, signal.SIGCONT)
        paused = None
        time.sleep(.65)
        result = recorder.stop()
        assert not result['error'], result
        assert result['accepted'] == result['messages']
        assert result['dropped'] == 0
        window = result['capture_window']
        assert window['late_arrival_budget_ns'] == 250_000_000
        assert 250_000_000 <= window['raw_ingress_closed_ns']-window['stop_requested_ns'] < 350_000_000
        capture_start_ns, capture_stop_ns = window['window_start_ns'], window['stop_requested_ns']
        source = {stamp for stamp in published if capture_start_ns <= stamp <= capture_stop_ns}
        rows = {topic:[] for topic in small}
        with path.open('rb') as stream:
            for _schema, channel, message in make_reader(stream).iter_messages():
                if channel.topic in rows:
                    sec,nano = struct.unpack_from('<iI', message.data, 4)
                    rows[channel.topic].append(sec*1_000_000_000+nano)
        for topic, stamps in rows.items():
            assert len(stamps) >= 100, topic
            assert set(stamps) == source, (topic, len(source-set(stamps)), len(set(stamps)-source))
            assert len(stamps) == len(set(stamps))
            assert capture_stop_ns-max(stamps) < 40_000_000
            assert min(stamps)-capture_start_ns < 40_000_000
        receiver.stop()
        assert all(worker['process'] is None for worker in receiver._workers)
    finally:
        if paused is not None:
            os.kill(paused, signal.SIGCONT)
        stopped.set()
        if producer.is_alive():
            producer.join(2.)
        recorder.stop()
        receiver.stop()
        recorder.shutdown()
        node.destroy_node()
        context.try_shutdown()


@pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID') != '232' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
                    reason='requires explicitly reserved localhost ROS domain 232')
def test_archive_preserves_every_raw_grip_sample_on_ordinary_body_capture(tmp_path):
    from rclpy.serialization import deserialize_message
    from middleware.core.robot.robot_api import GRIP_TARGETS
    from middleware.core.recording.ros_recording_executor import recording_subscriptions
    context = Context()
    rclpy.init(context=context, domain_id=232)
    node = rclpy.create_node('test_raw_grip_source', context=context)
    publisher = node.create_publisher(JointState, GRIP_TARGETS, 64)
    body = [dict(topic='/'+kind+'/joint_states', type='sensor_msgs/msg/JointState', outputs=['record'])
            for kind in ('action', 'observation')]
    config = dict(enabled=True, domain_id=232, servo_j_profile='generic', subscriptions=body,
                  grip_targets=GRIP_TARGETS)
    recorder = TopicRecorder({'directory':'archive'}, tmp_path, topics=recording_subscriptions(config))
    receiver = RosRecordingExecutor(config, recorder)
    source = []
    try:
        receiver.prepare_recording()
        path = Path(recorder.start('raw-grip'))
        wait_until(lambda: publisher.get_subscription_count() > 0)
        deadline = time.monotonic()
        for tick in range(100):
            stamp = time.time_ns()
            fields = ['tool_grip.state', 'tool_grip.action'] if tick else ['tool_grip.action']
            targets = [float(20 <= tick-1 < 80), float(20 <= tick < 80)] if tick else [0.]
            msg = JointState(name=fields, position=targets)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            publisher.publish(msg)
            source.append((stamp, fields, targets))
            deadline += .01
            time.sleep(max(0., deadline-time.monotonic()))
        wait_until(lambda: receiver.status()['received'] >= len(source))
        result = recorder.stop()
        assert not result['error'] and result['dropped'] == 0
        with path.open('rb') as stream:
            packets = [deserialize_message(m.data, JointState)
                       for _, _, m in make_reader(stream).iter_messages(topics=[GRIP_TARGETS])]
        actual = [(p.header.stamp.sec*10**9+p.header.stamp.nanosec, list(p.name), list(p.position))
                  for p in packets]
        assert actual == source
    finally:
        recorder.stop()
        receiver.stop()
        recorder.shutdown()
        node.destroy_node()
        context.try_shutdown()
