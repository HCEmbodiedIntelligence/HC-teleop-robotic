"""Bound Motion tasks keep signed mappings and the exact measured state timeline."""

import json
from pathlib import Path
from unittest.mock import Mock

import pytest
from mcap.reader import make_reader
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import JointState

from capture_contract_support import snapshot_document, task_document
from test_shared_capture_plans import server
from humanoid_upload.capture_plan import digest
from middleware.core.recording.capture_formats import frozen_motion_projection
from middleware.core.recording.lerobot_export import prepare_mcap
from middleware.core.recording.motion_capture_projection import (
    STATE,
    REQUEST,
    COMMAND,
    GRIPS,
    MOTION_CAPTURE_KEY,
    MOTION_CAPTURE_VERSION,
    standard_motion_mapping,
)
from middleware.core.robot.robot_api import RobotApiProfile
from middleware.core.recording.ros_recording_executor import recording_subscriptions
from middleware.core.uploads.task_recording import TaskRecorder
from middleware.core.recording.topic_player import TopicPlayer
from middleware.core.recording.topic_recorder import TopicRecorder, read_recording_metadata

ROOT = Path(__file__).resolve().parents[1]
KIND = 'sensor_msgs/msg/JointState'


def refresh(value):
    value['output_contract_sha256'] = digest(value['output'])
    value['snapshot_sha256'] = digest({k: v for k, v in value.items() if k != 'snapshot_sha256'})
    return value


def snapshot_for(task, command, info):
    snapshot = snapshot_document(task, command)
    group = info['recording']['body']
    for feature, axes in (
        ('observation.state', ['right_grip', group['model_names'][0]]),
        ('action', [group['joint_names'][0], 'left_grip']),
    ):
        decl = snapshot['output']['features'][feature]
        decl.update(
            names=axes, shape=[len(axes)], units=['1', 'rad'] if feature.startswith('obs') else ['rad', '1']
        )
    if snapshot['source_format'] == 'MCAP':
        snapshot['effective_adapter']['configuration'].update(state_topic=STATE, action_topic=REQUEST)
    return refresh(snapshot)


def metadata_for(robot='openarmx', fmt='MCAP', dual=False, backend='motion'):
    api = RobotApiProfile(ROOT / 'adapters/robots' / robot)
    info = api.describe_motion() if backend == 'motion' else api.describe_servo_j()
    if backend == 'v23':
        info['recording']['state']['name_domain'] = 'model_name'
    task = task_document('M', fmt)
    command = dict(recording_id='frozen', expected_plan_revision=1, source_format=fmt)
    primary = snapshot_for(task, command, info)
    meta = dict(
        robot_api_info=json.dumps(info),
        robot_api_schema=info['schema'],
        profile_id=api.profile_id,
        robot_api_revision=api.revision,
        recording_id='frozen',
        capture_snapshot=json.dumps(primary),
    )
    if backend == 'v23':
        del meta['robot_api_schema'], meta['robot_api_revision']
        meta.update(hc_capture_driver_backend='v23', hc_capture_driver_revision=info['revision'])
    if dual:
        other = snapshot_for(
            task, dict(command, recording_id='frozen-lerobot', source_format='LEROBOT_V3'), info
        )
        meta['capture_snapshots'] = json.dumps({'MCAP': primary, 'LEROBOT_V3': other})
    meta[MOTION_CAPTURE_KEY] = MOTION_CAPTURE_VERSION
    return info, meta


def subscriptions():
    return dict(
        robot_api_profile='motion',
        grip_targets=GRIPS,
        subscriptions=[dict(topic=t, type=KIND, outputs=['record']) for t in (STATE, REQUEST)],
    )


def write_inputs(writer, info, origin=2_000_000_000, *, command=True):
    names = info['recording']['body']['joint_names']
    for i, offset in enumerate((0, 11_000_000, 27_000_000)):
        header = origin + offset
        events = [
            (
                STATE,
                header,
                info['recording']['body']['model_names']
                if info['recording']['state']['name_domain'] == 'model_name'
                else names,
                [0.12] * len(names),
            ),
            (REQUEST, header - 2, names, [0.88] * len(names)),
            (GRIPS, header - 200, ['left_grip.action', 'right_grip.state'], [float(i > 0), float(i > 1)]),
        ]
        if command:
            events.append((COMMAND, header - 100, names, [0.23] * len(names)))
        for j, (topic, stamp, axes, values) in enumerate(events):
            msg = JointState(name=axes, position=values)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            writer.record(
                dict(
                    topic=topic,
                    msg_type=KIND,
                    _raw=bytes(serialize_message(msg)),
                    stamp_ns=header + 4_000 + j,
                )
            )


@pytest.mark.parametrize('fmt,dual', [('MCAP', False), ('LEROBOT_V3', False), ('MCAP', True)])
@pytest.mark.parametrize(
    'robot,backend', [('openarmx', 'motion'), ('openarmx', 'v23'), ('x1', 'v23'), ('HC_REALMAN', 'v23')]
)
def test_frozen_motion_real_mcap_conversion_and_replay(tmp_path, fmt, dual, robot, backend):
    info, meta = metadata_for(fmt=fmt, dual=dual, robot=robot, backend=backend)
    recorder = TopicRecorder(
        {'directory': str(tmp_path)}, tmp_path, topics=recording_subscriptions(subscriptions())
    )
    recorder.start('job.mcap', meta)
    write_inputs(recorder, info)
    recorder.stop()
    source = recorder.path
    recorded = read_recording_metadata(source)
    assert recorded['capture_snapshot'] == meta['capture_snapshot']
    with source.open('rb') as handle:
        channels = {c.topic for c in make_reader(handle).get_summary().channels.values()}
    assert {STATE, REQUEST, COMMAND, GRIPS} <= channels
    stage = tmp_path / 'stage'
    stage.mkdir()
    result = json.loads(prepare_mcap(source, stage, 30, 'task', robot).read_text())
    assert result['sync_audit']['timeline'] == 'original_state_log_time'
    assert result[MOTION_CAPTURE_KEY] == MOTION_CAPTURE_VERSION
    assert result['joint_names'] == ['right_grip', info['recording']['body']['model_names'][0]]
    assert result['action_joint_names'] == [info['recording']['body']['joint_names'][0], 'left_grip']
    rows = result['episodes'][0]
    assert len(rows) == 3
    assert [r['values']['observation.state'] for r in rows] == [[0.0, 0.12], [0.0, 0.12], [1.0, 0.12]]
    assert [r['values']['action'] for r in rows] == [[0.23, 0.0], [0.23, 1.0], [0.23, 1.0]]
    assert rows[0]['action.source_time_ns'] == [1_999_999_900, 1_999_999_800]
    sink = Mock()
    sink.supports_replay_alignment = True
    sink.start_replay_alignment.return_value = {'state': 'aligning'}
    sink.replay_alignment_status.return_value = {'state': 'aligned'}
    player = TopicPlayer(
        tmp_path,
        lambda: sink,
        active_profile_provider=lambda: robot,
        active_api_metadata_provider=lambda: meta,
    )
    try:
        player.play(source.name, speed=10)
        player._thread.join(2)
        assert player.status()['state'] == 'completed', player.status()
        commands = [
            deserialize_message(c.args[2], JointState)
            for c in sink.publish_raw.call_args_list
            if c.args[0] == REQUEST
        ]
        assert [m.position[0] for m in commands] == [0.23] * 3
        expected_names = info['recording']['body']['model_names' if backend == 'v23' else 'joint_names']
        assert all(list(m.name) == expected_names for m in commands)
        initial_arm, initial_hands = sink.start_replay_alignment.call_args.args
        assert deserialize_message(initial_arm, JointState) == commands[0]
        left_topic = info['groups']['left_hand']['native_command_topic']
        left_first = next(c.args[2] for c in sink.publish_raw.call_args_list if c.args[0] == left_topic)
        assert initial_hands[left_topic] == left_first
        assert info['groups']['right_hand']['native_command_topic'] not in initial_hands
    finally:
        player.stop(require_reset=False)


def test_frozen_motion_rejects_unverified_or_stale_action(tmp_path):
    info, meta = metadata_for()
    projection = frozen_motion_projection(meta)
    axis = info['recording']['body']['joint_names'][0]
    projection.observe(STATE, 100_000_005, 100_000_000, [axis], [0.12])
    projection.observe(REQUEST, 100_000_005, 100_000_000, [axis], [0.88])
    projection.observe(COMMAND, 100_000_005, 69_999_999, [axis], [0.23])
    projection.observe(
        GRIPS, 100_000_005, 100_000_000, ['left_grip.action', 'right_grip.state'], [1.0, 0.0]
    )
    with pytest.raises(ValueError, match='Missing fresh Motion action'):
        list(projection.rows())
    with pytest.raises(ValueError, match='No measured state'):
        list(frozen_motion_projection(meta).rows())
    for settings in (
        dict(action_topic='/custom/action'),
        dict(derive_action_from_next_state=True),
        dict(time_source='RGB_LOG_TIME'),
        dict(action_joint_names=['native_only']),
    ):
        candidate = json.loads(meta['capture_snapshot'])
        candidate['effective_adapter']['configuration'].update(settings)
        assert not standard_motion_mapping(candidate)
        with pytest.raises(ValueError, match='explicit source mapping'):
            frozen_motion_projection({**meta, 'capture_snapshot': json.dumps(refresh(candidate))})
    unmarked = dict(meta)
    del unmarked[MOTION_CAPTURE_KEY]
    assert frozen_motion_projection(unmarked) is None


@pytest.mark.parametrize(
    'robot,backend,fmt', [('openarmx','motion','mcap'),('openarmx','v23','mcap'),('x1','v23','mcap'),
                          ('HC_REALMAN','v23','mcap'),('HC_REALMAN','v23','both')]
)
def test_new_platform_recording_selects_motion_sources_without_changing_receipt(
    tmp_path, monkeypatch, server, robot, backend, fmt
):
    from test_shared_capture_plans import environment
    from test_platform_task_recording import choice, finish
    import shared_capture_http

    cfg, platform = environment(tmp_path, monkeypatch, server, fmt)
    info, meta = metadata_for(robot=robot, backend=backend)
    cfg['ros'].update(subscriptions())
    if backend == 'v23':
        cfg['ros']['servo_j_profile'] = str(ROOT / 'adapters/robots' / robot)
        del cfg['ros']['robot_api_profile']
        del meta['hc_capture_driver_backend'], meta['hc_capture_driver_revision']
        active_info = RobotApiProfile(ROOT / 'adapters/robots' / robot).describe_servo_j()
        meta['robot_api_info'] = json.dumps(active_info)
    platform.config['ros'] = cfg['ros']
    current_task = server.task

    def task_with_axes(task_id, fmt):
        task = current_task(task_id, fmt)
        task['capture_plan'].update(output=current_task(task_id, 'MCAP')['capture_plan']['output'])
        cmd = dict(recording_id='example', expected_plan_revision=1, source_format=fmt)
        task['capture_plan']['output'] = snapshot_for(task, cmd, info)['output']
        return task

    monkeypatch.setattr(server, 'task', task_with_axes)
    monkeypatch.setattr(
        shared_capture_http, 'snapshot_document', lambda task, cmd: snapshot_for(task, cmd, info)
    )
    raw = TopicRecorder(cfg['ros']['recording'], tmp_path, topics=recording_subscriptions(cfg['ros']))
    recorder = TaskRecorder(raw, platform)
    if fmt=='both':
        recorder.set_upload_format('both')
    try:
        source = Path(
            recorder.start(
                'bound.mcap',
                {
                    k: v
                    for k, v in meta.items()
                    if k not in ('recording_id', 'capture_snapshot', MOTION_CAPTURE_KEY)
                },
                choice(platform, 'A', 'bound-motion'),
            )
        )
        write_inputs(recorder, info)
        recorder.stop()
        finish(recorder)
        saved = read_recording_metadata(source)
        assert saved[MOTION_CAPTURE_KEY] == MOTION_CAPTURE_VERSION
        assert json.loads(saved['capture_snapshot']) == server.snapshots[saved['recording_id']]
        assert recorder.records()[0]['recording_id'] == saved['recording_id']
        expected = 2 if fmt=='both' else 1
        assert len(platform.upload.queue.jobs()) == expected, recorder.records()
        if fmt=='both':
            assert (recorder.directory/'lerobot'/source.stem/'data/chunk-000/file-000.parquet').is_file()
            assert json.loads(saved['capture_snapshots'])['LEROBOT_V3']==server.snapshots[saved['recording_id']+'-lerobot']
        platform.upload.step(scan=False)
        platform.upload.step(scan=False)
        assert len(server.uploads) == expected
        if backend == 'v23':
            assert saved['hc_capture_driver_backend'] == 'v23' and 'robot_api_schema' not in saved
    finally:
        recorder.close()


def test_frozen_motion_same_stamp_distinguishes_disjoint_axes_and_conflicting_publications():
    info, meta = metadata_for()
    proj = frozen_motion_projection(meta)
    left, right = info['recording']['body']['joint_names'][:2]
    proj.observe(STATE, 1050, 1000, [left], [0.125])
    proj.observe(COMMAND, 1051, 999, [left], [0.25])
    proj.observe(COMMAND, 1052, 999, [right], [0.37])
    proj.observe(GRIPS, 1053, 998, ['left_grip.action', 'right_grip.state'], [1.0, 0.0])
    assert list(proj.rows())[0][2] == [0.25, 1.0]
    proj.observe(COMMAND, 1054, 999, [left], [0.26])
    with pytest.raises(ValueError, match='Ambiguous'):
        list(proj.rows())


def test_bound_v23_original_mcap_finalizes_official_lerobot(tmp_path):
    from middleware.core.recording.lerobot_export import export_mcap, writer_python

    if not writer_python().is_file():
        pytest.skip('official LeRobot writer unavailable')
    info, meta = metadata_for(robot='HC_REALMAN', fmt='LEROBOT_V3', backend='v23')
    writer = TopicRecorder(
        {'directory': str(tmp_path)}, tmp_path, topics=recording_subscriptions(subscriptions())
    )
    writer.start('bound-v23.mcap', meta)
    write_inputs(writer, info)
    writer.stop()
    destination = tmp_path / 'lerobot'
    result = export_mcap(writer.path, destination, 30, 'frozen', 'HC_REALMAN')
    assert result['frames'] == 3
    sync = json.loads((destination / 'meta/teleop_sync.json').read_text())
    assert sync[MOTION_CAPTURE_KEY] == MOTION_CAPTURE_VERSION
    assert json.loads((destination / 'capture-context.json').read_text())['capture_snapshot'] == json.loads(
        meta['capture_snapshot']
    )
