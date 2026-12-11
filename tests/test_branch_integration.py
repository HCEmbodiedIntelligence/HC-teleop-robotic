"""Cross-branch contracts: explicit control mode, portable profiles and raw depth."""
import hashlib
import io
import json
from pathlib import Path
import zipfile

import pytest
import yaml

from adapters.core.runtime_config import unified_profile
from middleware.core.app import MiddlewareRuntime
from middleware.core.config import ConfigStore, validate_config
from middleware.core.robot.robot_profiles import RobotProfileManager

ROOT = Path(__file__).resolve().parents[1]


def test_startup_profile_override_loads_its_camera_and_recording_settings(tmp_path, monkeypatch):
    profiles = tmp_path/'profiles'
    selected = profiles/'openarmx'
    selected.mkdir(parents=True)
    settings = (ROOT/'adapters/robots/openarmx/middleware.yaml').read_bytes()
    (selected/'middleware.yaml').write_bytes(settings)
    host = tmp_path/'config.yaml'
    original = yaml.safe_dump({'robot_profiles': {'root': '/unused', 'active': 'x1'}})
    host.write_text(original)
    monkeypatch.setenv('HC_ROBOT_NAME', 'openarmx')
    monkeypatch.setenv('HC_ROBOT_CONFIG_ROOT', str(profiles))
    config = ConfigStore(host).load()
    assert config['robot_profiles'] == {'root': str(profiles), 'active': 'openarmx'}
    expected = yaml.safe_load(settings)
    assert config['camera'] == validate_config({'camera': expected['camera']})['camera']
    assert config['ros']['subscriptions'] == validate_config({'ros': expected['ros']})['ros']['subscriptions']
    assert host.read_text() == original


@pytest.mark.parametrize('robot', ['x1', 'openarmx'])
def test_legacy_default_and_explicit_motion_use_matching_recording_names(robot, monkeypatch):
    monkeypatch.delenv('HC_CONTROL_BACKEND', raising=False)
    monkeypatch.delenv('HC_ROBOT_NAME', raising=False)
    monkeypatch.delenv('HC_ROBOT_CONFIG_ROOT', raising=False)
    config = validate_config({'robot_profiles': {'root': str(ROOT/'adapters/robots'), 'active': robot}})
    profile = ROOT/'adapters/robots'/robot
    runtime = MiddlewareRuntime(config, ROOT/'middleware')
    assert not unified_profile(profile)
    legacy = runtime._load_session_profile_metadata()
    assert 'robot_api_schema' not in legacy
    if robot == 'x1':
        contract = json.loads(legacy['x1_joint_contract'])
        assert contract['schema'] == 'hc-x1-native-joints/v1'
        axes = [f'Joint{i}_{side}' for side in ('R', 'L') for i in range(1, 8)]
        assert contract['body_training_order'] == axes + ['leg_1', 'leg_2', 'zhi']
        topics = contract['topics']
        action = topics['/action/joint_states']
        assert action['position_overrides'] == {}
        assert topics['/internal/recording/published_action']['wire_copy_of'] == '/action/joint_states'
        assert topics['/control/joint_cmd']['source'] == 'post_smoother_command'
        right = topics['/action/right_hand/joint_states']
        assert right['position_overrides']['gripper_bin'] == dict(quantity='grip_state', unit='1', open=0, closed=1)
        assert len(right['physical_joints']) == 10 and 'gripper_bin' not in right['physical_joints']
        recorded_joint_topics = {
            s['topic']
            for s in yaml.safe_load((profile/'middleware.yaml').read_text())['ros']['subscriptions']
            if s['type'] == 'sensor_msgs/msg/JointState' and s.get('enabled', True)
            and 'record' in s['outputs']
        }
        assert recorded_joint_topics <= set(topics) - {'/internal/recording/published_action'}
        assert {
            '/observation/joint_states',
            '/action/joint_states',
            '/action/left_hand/joint_states',
            '/action/right_hand/joint_states',
        } <= recorded_joint_topics
    else:
        assert 'x1_joint_contract' not in legacy
    monkeypatch.setenv('HC_CONTROL_BACKEND', 'motion')
    assert unified_profile(profile)
    public = runtime._load_session_profile_metadata()
    assert public['robot_api_schema'] == 'hc-robot-api/v1'
    assert 'x1_joint_contract' not in public
    assert 'left_joint_1' in json.loads(public['free_joints'])
    assert public['free_joints'] != legacy['free_joints']


@pytest.mark.parametrize('mode', ['corrections_only', 'full_session'])
def test_ordinary_x1_label_contract_is_not_advertised_in_dagger(mode):
    from types import SimpleNamespace
    from middleware.core.correction_recording import CorrectionSession

    metadata = dict(profile_id='x1', x1_joint_contract='ordinary', robot_api_info='public')
    capture = CorrectionSession(SimpleNamespace(config={}), metadata, capture_mode=mode)
    assert capture.metadata == dict(profile_id='x1', robot_api_info='public')
    assert 'x1_joint_contract' in metadata


def test_unified_profile_round_trip_keeps_main_middleware_settings(tmp_path):
    source = RobotProfileManager(ROOT/'adapters/robots')
    payload = source.export_archive('x1')
    with zipfile.ZipFile(io.BytesIO(payload)) as archive:
        assert 'robot_api.yaml' in archive.namelist()
        assert 'middleware.yaml' in archive.namelist()
        assert not any(name.endswith('.zip') for name in archive.namelist())
    target = RobotProfileManager(tmp_path/'profiles')
    profile = target.import_archive('x1_copy', 'X1 copy', payload)
    assert profile['unified_api']['available']
    assert (tmp_path/'profiles/x1_copy/middleware.yaml').read_bytes() == (ROOT/'adapters/robots/x1/middleware.yaml').read_bytes()
    store = ConfigStore(tmp_path/'config.yaml')
    config = store.apply_profile({'robot_profiles': {'root': str(target.root), 'active': 'x1_copy'}})
    assert config['vr']['pose_timeout_ms'] == 600
    assert config['safety']['stop_on_startup'] is True


def test_video_bundle_preserves_depth_bytes_stamps_and_source(tmp_path):
    pytest.importorskip('av')
    import numpy as np
    from mcap.writer import Writer
    from mcap.reader import make_reader
    from middleware.core.recording.video_bundle import iter_depth_mkv_frames, prepare, VERSION
    source = tmp_path/'source.mcap'
    original_32fc1 = []
    original_16uc1_frames = []
    original_16uc1_stamps = []
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start()
        schema = writer.register_schema('sensor_msgs/msg/Image', 'jsonschema', b'{}')
        rgb = writer.register_channel('/camera/color', 'json', schema)
        depths = [writer.register_channel('/camera/depth/'+kind, 'json', schema) for kind in ('16UC1','32FC1')]
        for index in range(3):
            stamp = 1_000_000_000 + index*100_000_000
            image = {'width': 4, 'height': 4, 'encoding': 'rgb8', 'step': 12, 'data': [index*60, 30, 100]*16}
            writer.add_message(rgb, stamp, json.dumps(image).encode(), stamp-100, index)
            u16 = (np.arange(16, dtype='<u2').reshape(4, 4) * 300 + index * 17).astype('<u2')
            u16_payload = json.dumps({'width': 4, 'height': 4, 'encoding': '16UC1', 'step': 8,
                                      'data': list(u16.tobytes())}).encode()
            writer.add_message(depths[0], stamp, u16_payload, stamp-100, index)
            original_16uc1_frames.append(u16)
            original_16uc1_stamps.append((stamp, stamp-100, index))
            f32_payload = json.dumps({'width': 4, 'height': 4, 'encoding': '32FC1', 'step': 16,
                                      'data': list(range(64))}).encode()
            writer.add_message(depths[1], stamp, f32_payload, stamp-100, index)
            original_32fc1.append(('/camera/depth/32FC1', stamp, stamp-100, index, f32_payload))
        writer.finish()
    before = hashlib.sha256(source.read_bytes()).hexdigest()
    target = prepare(source, tmp_path/'bundle', {'recording_id':'depth-check', 'started_at':'2026-10-22T00:00:00Z',
                                               'ended_at':'2026-10-22T00:00:01Z', 'video_fps':10})
    with (target/'raw.mcap').open('rb') as stream:
        messages = list(make_reader(stream, validate_crcs=True).iter_messages(log_time_order=False))
    # 32FC1 float depth stays verbatim in raw.mcap
    depth_f32 = [(c.topic,m.log_time,m.publish_time,m.sequence,m.data) for _,c,m in messages if c.topic == '/camera/depth/32FC1']
    assert depth_f32 == original_32fc1
    # 16UC1 depth is encoded losslessly to FFV1 MKV with preserved timestamps/sequence
    depth_u16_msgs = [(c, m) for _, c, m in messages if c.topic == '/camera/depth/16UC1']
    assert len(depth_u16_msgs) == 3
    assert all(c.message_encoding == VERSION for c, _ in depth_u16_msgs)
    assert [(m.log_time, m.publish_time, m.sequence) for _, m in depth_u16_msgs] == original_16uc1_stamps
    pointers = [json.loads(m.data) for _, m in depth_u16_msgs]
    assert all(p['kind'] == 'depth' and p['codec'] == 'ffv1' and p['pix_fmt'] == 'gray16le' for p in pointers)
    assert [p['frame_index'] for p in pointers] == [0, 1, 2]
    mkv_files = list((target/'videos').glob('*.mkv'))
    assert len(mkv_files) == 1
    decoded_u16 = list(iter_depth_mkv_frames(mkv_files[0]))
    assert len(decoded_u16) == 3
    for expected, actual in zip(original_16uc1_frames, decoded_u16):
        assert np.array_equal(expected, actual)
    assert all(c.message_encoding == VERSION for _,c,_ in messages if c.topic == '/camera/color')
    assert list((target/'videos').glob('*.mp4'))
    assert hashlib.sha256(source.read_bytes()).hexdigest() == before
