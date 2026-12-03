"""Selected Servo events keep their original timestamps and values beside the training grid."""
import json
import math
import os
import subprocess

import pytest
from mcap.writer import Writer

from middleware.core.recording.lerobot_export import export_mcap, prepare_mcap, writer_python
from middleware.core.recording.public_servo import RECORDING_KEY, RECORDING_VERSION, SERVO_TYPES

JOINT = '/control/motion/right_arm/servo_j'
POSE = '/control/motion/right_arm/servo_p'
HAND = '/control/motion/right_hand/servo_j'


def servo_capture(path, metadata, *, state_channel=None, legacy_actions=True, body_event=True,
                 pose_event=True, hand_event=False, expose_pose=True, last_joint_header_ns=82_000_000):
    from geometry_msgs.msg import PoseStamped
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState

    info = {'groups': {'right_arm': {'commands': ['servo_j', 'servo_p'],
                                     'joint_names': ['right_joint_1', 'right_joint_2'], 'units': ['rad', 'm'],
                                     'endpoints': {'servo_j': JOINT, 'servo_p': POSE}}}}
    if not expose_pose:
        arm = info['groups']['right_arm']
        arm['commands'] = ['servo_j']
        del arm['endpoints']['servo_p']
    if state_channel is not None:
        info['endpoints'] = {'grip_states': '/status/motion/grip_states',
                             'grip_targets': '/status/motion/grip_targets',
                             'commanded_joint_states': '/status/motion/commanded_joint_states'}
        info['joints'] = [{'public_name': name, 'model_name': model, 'unit': unit, 'scale': 1., 'offset': 0.}
                          for name, model, unit in zip(['right_joint_1', 'right_joint_2'], ['arm', 'lift'], ['rad', 'm'])]
        info['recording'] = {'schema': 'hc-servoj-recording/v1', 'hands': ['right_hand'],
                             'body': {'joint_names': ['right_joint_1', 'right_joint_2'],
                                      'model_names': ['arm', 'lift'], 'units': ['rad', 'm']}}
        info['groups']['right_hand'] = {'command_semantics': 'binary_grasp', 'joint_names': ['right_grip'],
                                        'commands': ['servo_j'], 'units': ['1'], 'endpoints': {'servo_j': HAND}}
    with path.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', {'profile_id': 'test', 'robot_api_info': json.dumps(info), **metadata})
        schemas = {key: writer.register_schema(kind, 'ros2msg', b'') for key, kind in SERVO_TYPES.items()}
        channels = {topic: writer.register_channel(topic, 'cdr', schemas[mode]) for topic, mode in (
            ('/observation/joint_states', 'servo_j'), (JOINT, 'servo_j'), (POSE, 'servo_p'), (HAND, 'servo_j'))}
        if legacy_actions:
            channels['/action/joint_states'] = writer.register_channel('/action/joint_states', 'cdr', schemas['servo_j'])
        if state_channel is not None:
            for key, topic in info['endpoints'].items():
                if key == 'commanded_joint_states' and not legacy_actions:
                    continue
                if key != 'grip_states' or state_channel != 'absent':
                    channels[topic] = writer.register_channel(topic, 'cdr', schemas['servo_j'])
        def emit(topic, stamp, msg):
            writer.add_message(channels[topic], stamp, serialize_message(msg), stamp)

        for ns in (1_000_000_000, 1_100_000_000, 1_200_000_000, 1_300_000_000):
            for topic, q in (('/observation/joint_states', .1), ('/action/joint_states', .2)):
                if topic not in channels:
                    continue
                body = JointState(name=['arm', 'lift'], position=[q, .05])
                body.header.stamp.sec, body.header.stamp.nanosec = divmod(ns, 10**9)
                emit(topic, ns, body)
            if state_channel is not None:
                named = [('commanded_joint_states', ['right_joint_1', 'right_joint_2'], [.2, .05]),
                         ('grip_targets', ['right_grip.state', 'right_grip.action'], [0., 1.])]
                if state_channel == 'sampled':
                    named.append(('grip_states', ['right_grip'], [1.]))
                elif state_channel == 'gaps' and ns < 1_300_000_000:
                    bits = [] if ns == 1_100_000_000 else [float(ns == 1_000_000_000)]
                    named.append(('grip_states', ['right_grip'] if bits else [], bits))
                for key, names, positions in named:
                    if info['endpoints'][key] not in channels:
                        continue
                    msg = JointState(name=names, position=positions)
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
                    emit(info['endpoints'][key], ns, msg)
        joint = JointState(name=['right_joint_1'], position=[.4], velocity=[.3], effort=[.2])
        joint.header.stamp.sec = 1
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pose.header.stamp.sec = 1
        pose.pose.position.y = .45
        pose.pose.orientation.w = 1.
        if body_event:
            joint.header.stamp.nanosec = 71_000_000
            emit(JOINT, 1_080_000_000, joint)
            joint.header.stamp.nanosec = last_joint_header_ns
            emit(JOINT, 1_090_000_000, joint)
        if pose_event and expose_pose:
            pose.header.stamp.nanosec = 177_000_000
            emit(POSE, 1_181_000_000, pose)
        if hand_event:
            grip = JointState(name=['right_grip'], position=[0.])
            emit(HAND, 1_085_000_000, grip)
        writer.finish()


@pytest.mark.parametrize('metadata', [{}, {RECORDING_KEY: RECORDING_VERSION, 'capture_mode': 'full_session'}])
def test_legacy_and_session_keep_their_original_layout(tmp_path, metadata):
    source = tmp_path / 'original.mcap'
    servo_capture(source, metadata)
    manifest = json.loads(prepare_mcap(source, tmp_path, 10, 'test', 'test').read_text())
    assert 'public_servo_actions' not in manifest
    assert not (tmp_path / 'public_servo_actions.jsonl').exists()


def test_public_servo_events_survive_official_export(tmp_path):
    if not writer_python().is_file():
        pytest.skip('official LeRobot writer unavailable')
    source = tmp_path / 'typed.mcap'
    servo_capture(source, {RECORDING_KEY: RECORDING_VERSION})
    root = tmp_path / 'official'
    result = export_mcap(source, root, fps=10, task='test', robot_type='test')
    assert result['frames'] == 4
    sync = json.loads((root / 'meta/teleop_sync.json').read_text())
    assert sync['public_servo_actions'] == {'file': 'public_servo_actions.jsonl', 'count': 3}
    features = json.loads((root / 'meta/info.json').read_text())['features']
    assert features['action']['hc.public_servo_actions'] == sync['hc.public_servo_actions'] == 'hc-public-servo-actions/v1'
    pose_names = ['right_arm.servo_p.' + field for field in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]
    assert features['action']['names'] == ['right_joint_1', 'right_joint_2', *pose_names]
    assert features['observation.state']['names'] == ['arm', 'lift']
    code = '''
import json, sys
from lerobot.datasets.lerobot_dataset import LeRobotDataset
dataset = LeRobotDataset('local/official', root=sys.argv[1], video_backend='pyav')
print(json.dumps([[row[k].tolist() for k in ('action', 'action.valid', 'action.source_time_ns')]
                  for row in dataset], allow_nan=True))
'''
    env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME')}
    rows = json.loads(subprocess.check_output([str(writer_python()), '-c', code, str(root)], env=env, text=True))
    assert all(math.isnan(v) for v in rows[0][0] + rows[3][0])
    assert rows[1][0][0] == pytest.approx(.4)
    assert rows[1][1] == [True] + [False] * 8
    assert rows[1][2] == [1_082_000_000] + [-1] * 8
    assert rows[2][1] == [False] * 2 + [True] * 7
    assert rows[2][0][2:] == pytest.approx([0., .45, 0., 0., 0., 0., 1.])
    assert rows[2][2] == [-1] * 2 + [1_177_000_000] * 7
    assert rows[3][2] == [-1] * 9
    events = [json.loads(line) for line in (root / 'meta/public_servo_actions.jsonl').read_text().splitlines()]
    assert [e['topic'] for e in events] == [JOINT, JOINT, POSE]
    assert [e['type'] for e in events] == [SERVO_TYPES['servo_j'], SERVO_TYPES['servo_j'], SERVO_TYPES['servo_p']]
    assert [e['log_time_ns'] for e in events] == [1_080_000_000, 1_090_000_000, 1_181_000_000]
    assert events[0]['header'] == {'stamp': {'sec': 1, 'nanosec': 71_000_000}, 'frame_id': ''}
    assert [events[0][k] for k in ('name', 'position', 'velocity', 'effort')] == [['right_joint_1'], [.4], [.3], [.2]]
    assert events[2]['header']['frame_id'] == 'base_link'
    assert events[2]['pose'] == {'position': {'x': 0., 'y': .45, 'z': 0.},
                                 'orientation': {'x': 0., 'y': 0., 'z': 0., 'w': 1.}}
    assert events[1] == {**events[0], 'log_time_ns': 1_090_000_000,
                         'header': {'stamp': {'sec': 1, 'nanosec': 82_000_000}, 'frame_id': ''}}


@pytest.mark.parametrize('marked,state_channel,expected,source', [
    (True, 'sampled', 1., 'grip_states'),
    (True, 'empty', None, 'grip_states'),
    (True, 'absent', 0., 'grip_targets'),
    (False, 'sampled', 0., 'grip_targets'),
])
def test_observation_uses_selected_public_grip_state_only_in_new_captures(
        tmp_path, marked, state_channel, expected, source):
    path = tmp_path / 'grip.mcap'
    servo_capture(path, {RECORDING_KEY: RECORDING_VERSION} if marked else {}, state_channel=state_channel, hand_event=True)
    manifest = json.loads(prepare_mcap(path, tmp_path, 10, 'test', 'test').read_text())
    assert manifest['binary_hand_sources'] == {
        'observation.state': {'right_grip': '/status/motion/' + source},
        'action': {'right_grip': HAND if marked else '/status/motion/grip_targets'},
    }
    hand_axis = manifest['action_joint_names'].index('right_grip')
    for index, row in enumerate(manifest['episodes'][0]):
        assert row['values']['observation.state'][-1] == expected
        assert row['state_valid'][-1] == (expected is not None)
        assert row['values']['action'][hand_axis] == ((0. if index == 1 else None) if marked else 1.)
        assert row['action_valid'][hand_axis] == (not marked or index == 1)



def test_public_grip_state_loses_timestamp_when_missing_or_expired(tmp_path):
    path = tmp_path / 'gaps.mcap'
    servo_capture(path, {RECORDING_KEY: RECORDING_VERSION}, state_channel='gaps', hand_event=False)
    manifest = json.loads(prepare_mcap(path, tmp_path, 10, 'test', 'test').read_text())
    actual = [(row['values']['observation.state'][-1], row['state_valid'][-1],
               row['observation.state_time_ns'][-1]) for row in manifest['episodes'][0]]
    assert actual == [(1., True, 1_000_000_000), (None, False, -1),
                      (0., True, 1_200_000_000), (None, False, -1)]

    if writer_python().is_file():
        root = tmp_path / 'official-gaps'
        export_mcap(path, root, fps=10, task='test', robot_type='test')
        code = '''
import json, sys
from pathlib import Path
import pyarrow.dataset as ds
rows = ds.dataset(Path(sys.argv[1]) / "data", format="parquet").to_table().to_pylist()
print(json.dumps([[r["observation.state"][-1], r["observation.state_valid"][-1],
                   r["observation.state_time_ns"][-1]] for r in rows]))
'''
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME')}
        rows = json.loads(subprocess.check_output([str(writer_python()), '-c', code, str(root)], env=env, text=True))
        assert [(None if math.isnan(v) else v, ok, stamp) for v, ok, stamp in rows] == actual


@pytest.mark.parametrize('body_event,pose_event', [(True, False), (False, True), (False, False)])
def test_event_grid_needs_only_observed_state(tmp_path, body_event, pose_event):
    path = tmp_path / 'event-only-actions.mcap'
    servo_capture(path, {RECORDING_KEY: RECORDING_VERSION}, state_channel='sampled',
                 legacy_actions=False, body_event=body_event, pose_event=pose_event)
    result = json.loads(prepare_mcap(path, tmp_path, 10, 'test', 'test').read_text())
    first, joint, pose, last = result['episodes'][0]
    assert not any(first['action_valid'] + last['action_valid'])
    assert joint['action_valid'][0] == body_event
    assert not any(joint['action_valid'][1:])
    assert pose['action_valid'] == [False, False, False] + [pose_event] * 7
    assert all(t == -1 for t in last['action.source_time_ns'])


def test_v23_partial_body_and_only_selected_hand_share_joint_freshness(tmp_path):
    path = tmp_path / 'v23.mcap'
    # The later arrival is 31 ms old. The first message has the newest source header and remains fresh.
    servo_capture(path, {RECORDING_KEY: RECORDING_VERSION}, state_channel='sampled',
                 legacy_actions=False, expose_pose=False, hand_event=True, last_joint_header_ns=69_000_000)
    manifest = json.loads(prepare_mcap(path, tmp_path, 10, 'test', 'test').read_text())
    assert manifest['action_joint_names'] == ['right_joint_1', 'right_joint_2', 'right_grip']
    row = manifest['episodes'][0][1]
    assert row['values']['action'] == [.4, None, 0.]
    assert row['action.source_time_ns'] == [1_071_000_000, -1, 1_085_000_000]
    assert row['action_valid'] == [True, False, True]
    assert all(v is None for v in manifest['episodes'][0][2]['values']['action'])
