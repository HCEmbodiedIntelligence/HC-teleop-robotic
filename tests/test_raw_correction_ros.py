"""Real normalized ROS inputs, prearmed raw writers, short windows and sealing."""
from dataclasses import asdict
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image, JointState
from mcap.reader import make_reader
from middleware.core.recording.recording_cdr import read_event
from middleware.core.recording.video_bundle import iter_depth_mkv_frames

from middleware.core.control.control_ownership import ControlToken
from middleware.core.recording.takeover_log import TakeoverLog
from tests.correction_recording_support import service as RecordingService
from tests.correction_recording_support import config as recording_config


def test_raw_short_corrections_preserve_images_actions_and_unbound_download(tmp_path):
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    context = Context()
    rclpy.init(context=context, domain_id=218)
    node = rclpy.create_node('correction_raw_fake_inputs', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    publishers = {topic: node.create_publisher(kind, topic, 10) for topic, kind in (
        ('/test/raw/state', JointState), ('/test/raw/rgb', Image), ('/test/raw/depth', Image))}
    cfg = recording_config(tmp_path)
    cfg.update(format='mcap_mp4', corrections=dict(prepared_slots=4, late_message_sec=.05))
    recorder = RecordingService(cfg, tmp_path, dict(enabled=True, domain_id=218, subscriptions=[
        dict(topic=topic, type='sensor_msgs/msg/'+('JointState' if topic.endswith('state') else 'Image'), outputs=['record'])
        for topic in publishers]))
    current = None
    log = recorder.recorder.takeovers = TakeoverLog(time.time_ns)
    log.dagger_changed(True)
    sequence = 0
    depth_by_stamp = {}

    def feed():
        nonlocal sequence
        stamp = node.get_clock().now().to_msg()
        state = JointState(name=['arm'], position=[.125])
        state.header.stamp = stamp
        publishers['/test/raw/state'].publish(state)
        # Vary one 16-bit pixel so a frame swap also fails the byte comparison.
        depth = (1000 + len(depth_by_stamp)).to_bytes(2, 'little') + bytes([232, 3]*255)
        depth_by_stamp[stamp.sec, stamp.nanosec] = depth
        for topic, encoding, step, data in (
            ('/test/raw/rgb', 'rgb8', 48, bytes([64, 128, 192]*256)),
            ('/test/raw/depth', '16UC1', 32, depth)):
            image = Image(height=16, width=16, encoding=encoding, step=step, data=data)
            image.header.stamp = stamp
            publishers[topic].publish(image)
        if current:
            sequence += 1
            recorder.correction_action(dict(asdict(current), stamp_ns=time.time_ns(), command_seq=sequence,
                action_stage='sent', action_boundary='hc_final', intervention=True, names=['arm'], positions=[.25]))

    timer = node.create_timer(.01, feed)
    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.002)
    def until(predicate, timeout=15):
        end = time.monotonic()+timeout
        while not predicate():
            assert time.monotonic() < end, recorder.corrections.status() if recorder.corrections else recorder.status()
            pump(.01)
    try:
        recorder.prepare_corrections({'profile_id': 'fake-raw'})
        until(lambda: recorder.corrections.status()['ready'])
        pid = recorder.corrections.process.pid
        for index in range(6):
            current = ControlToken('controller', 'session', index*2+1, 'vr', 'manual'+str(index))
            sequence = 0
            recorder.correction_open(current, time.time_ns())
            log.manual_changed(current, time.time_ns(), '')
            pump((.1, .2, .3)[index % 3])
            log.manual_changed(None, time.time_ns(), 'normal release')
            recorder.correction_close(current, time.time_ns(), sequence, 'normal release')
            current = None
            assert recorder.corrections.process.pid == pid
        until(lambda: len(recorder.corrections.jobs) == 6 and
              all(job['capture_state'] == 'source_complete' for job in recorder.corrections.jobs.values()))
        until(lambda: not recorder.pending, 30)
        for job in recorder.records():
            assert job['state'] == 'ready', job
            source = Path(job['path'])
            bundle = recorder.directory/'bundles'/source.stem
            manifest = json.loads((bundle/'manifest.json').read_text())
            assert list((bundle/'videos').glob('*.mp4'))
            assert job['quality']['missing_actions'] == 0
            correction = json.loads((bundle/'correction.json').read_text())
            tags = json.loads((bundle/'takeovers.json').read_text())
            assert tags == json.loads(source.with_suffix('.takeovers.json').read_text())
            assert tags['complete'] and len(tags['intervals']) == 1
            assert tags['intervals'][0]['intervention_id'] == job['metadata']['intervention_id']
            assert any(item['path'] == 'takeovers.json' for item in manifest['committed'])
            assert correction['intervention'] is True and correction['outcome'] == 'unknown'
            assert any(item['path'] == 'correction.json' for item in manifest['committed'])
            with (bundle/'raw.mcap').open('rb') as stream:
                messages = list(make_reader(stream).iter_messages())
            # The bundle keeps frame references in raw.mcap and 16UC1 pixels in MKV.
            refs = []
            for _, channel, msg in messages:
                if channel.topic == '/test/raw/depth':
                    assert channel.message_encoding == 'hc-topic-video/v1'
                    refs.append(json.loads(msg.data))
            assert refs
            video_path = refs[0]['video_path']
            assert video_path.endswith('.mkv')
            frames = list(iter_depth_mkv_frames(bundle / video_path))
            assert len(frames) == len(refs)
            stamps = []
            for index, (ref, frame) in enumerate(zip(refs, frames)):
                assert ref['kind'] == 'depth' and ref['source_encoding'] == '16uc1'
                assert ref['codec'] == 'ffv1' and ref['pix_fmt'] == 'gray16le'
                assert ref['video_path'] == video_path and ref['frame_index'] == index
                stamp = ref['header']['stamp']
                key = (stamp['sec'], stamp['nanosec'])
                stamps.append(key)
                assert frame.shape == (16, 16)
                assert frame.tobytes() == depth_by_stamp[key]
            assert stamps == sorted(set(stamps))
            evidence = [read_event(msg.data, channel.message_encoding, schema.name if schema else '')
                        for schema, channel, msg in messages
                        if channel.topic == '/events/control/action_evidence']
            assert evidence and all(event['intervention_id'] == job['metadata']['intervention_id'] for event in evidence)
            from middleware.core.recording.recording_datasets import archive_dataset
            archive = archive_dataset(bundle)
            archive.unlink()
        recorder.stop_corrections()
        assert len(recorder.jobs) == 6  # Empty warmed slots never become recordings.
    finally:
        if current:
            recorder.correction_close(current, time.time_ns(), sequence, 'test shutdown')
        recorder.shutdown()
        node.destroy_timer(timer)
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
