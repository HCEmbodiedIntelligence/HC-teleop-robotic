"""Independent DDS readers retain one writer and one source-time window."""
import queue
from types import SimpleNamespace

import pytest

from middleware.core.recording.ros_recording_executor import RosRecordingExecutor, recording_reader_groups


SMALL = dict(topic='/observation/joint_states', type='sensor_msgs/msg/JointState', outputs=['record'])
COLOR = dict(topic='/observation/cameras/head/color/compressed', type='sensor_msgs/msg/CompressedImage', outputs=['record'])
DEPTH = {**COLOR, 'topic': COLOR['topic'].replace('/color/', '/depth/')}


@pytest.fixture(autouse=True)
def clear_mode_override(monkeypatch):
    monkeypatch.delenv('HC_ISOLATED_CONTROL_PROCESS', raising=False)


@pytest.mark.parametrize('profile,isolated,expected', [
    ('x1', True, ['small', 'images']), ('x1', False, ['small', 'images']),
    ('x1l', True, ['small', 'images']), ('x1l', False, ['small', 'images']),
    ('other', True, ['small', 'images']), ('', True, ['all']),
])
def test_profile_readers_keep_rgbd_together(profile, isolated, expected):
    items = [SMALL, COLOR, DEPTH]
    groups = recording_reader_groups({'legacy_control_profile': profile,
        'isolated_control_process': isolated}, items)
    assert [name for name, _items in groups] == expected
    assert [item for _name, selected in groups for item in selected] == items
    if len(groups) == 2:
        assert groups[0][1] == [SMALL]
        assert groups[1][1] == [COLOR, DEPTH]


@pytest.mark.parametrize('profile,configured,override,expected', [
    ('x1', False, '1', ['small', 'images']),
    ('x1', True, '0', ['small', 'images']),
    ('x1l', False, '1', ['small', 'images']),
    ('x1l', True, '0', ['small', 'images']),
    ('other', False, '1', ['small', 'images']),
    ('other', True, '0', ['small', 'images']),
    ('', False, '1', ['all']),
])
def test_reader_mode_uses_same_environment_resolution_as_control_bridge(monkeypatch, profile, configured, override, expected):
    monkeypatch.setenv('HC_ISOLATED_CONTROL_PROCESS', override)
    config = dict(legacy_control_profile=profile, isolated_control_process=configured,
                  subscriptions=[SMALL, COLOR, DEPTH])
    assert [name for name, _items in recording_reader_groups(config, config['subscriptions'])] == expected
    receiver = RosRecordingExecutor(config, SimpleNamespace())
    assert [worker['name'] for worker in receiver._workers] == expected
    assert receiver._isolated_readers is (expected != ['all'])
    assert receiver.status()['priority'] == ('normal' if profile in {'x1', 'x1l'} else 'low')


@pytest.mark.parametrize('profile_key', ['legacy_control_profile', 'robot_api_profile'])
@pytest.mark.parametrize('profile', ['HC_REALMAN', 'openarmx', 'x1', 'x1l'])
def test_mixed_profile_readers_split_without_changing_priority_or_single_topic_captures(profile_key, profile):
    config = {profile_key: '/profiles/' + profile, 'subscriptions': [SMALL, COLOR]}
    reader = RosRecordingExecutor(config, SimpleNamespace())
    assert [worker['name'] for worker in reader._workers] == ['small', 'images']
    is_x1_legacy = profile_key == 'legacy_control_profile' and profile in {'x1', 'x1l'}
    is_x1_only = profile_key == 'legacy_control_profile' and profile == 'x1'
    assert reader.status()['priority'] == ('normal' if is_x1_legacy else 'low')
    assert recording_reader_groups(config, [SMALL]) == [('small' if is_x1_only else 'all', [SMALL])]
    assert recording_reader_groups(config, [COLOR, DEPTH]) == [('images' if is_x1_only else 'all', [COLOR, DEPTH])]
    assert recording_reader_groups(config, []) == [('small' if is_x1_only else 'all', [])]


class FakeProcess:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.alive = False
        self.exitcode = 0
    def start(self): self.alive = True
    def is_alive(self): return self.alive
    def join(self, timeout=None): self.alive = False


def reader(profile='x1'):
    resources = (object(), object(), object())
    recorder = SimpleNamespace(ipc_resources=lambda: resources, status=lambda:{})
    config = dict(legacy_control_profile=profile, isolated_control_process=True,
        node_name='test_reader', subscriptions=[SMALL, COLOR, DEPTH])
    result = RosRecordingExecutor(config, recorder)
    result._mp = SimpleNamespace(Process=FakeProcess)
    for worker in result._workers:
        worker['status_queue'] = queue.Queue()
    return result, resources


@pytest.mark.parametrize('profile', ['x1', 'x1l', 'HC_REALMAN', 'openarmx'])
def test_processes_have_independent_wait_sets_and_share_original_ingress_and_stop(profile):
    receiver, resources = reader(profile)
    receiver.start()
    small, images = receiver._workers
    assert small['process'] is receiver._process
    assert small['process'] is not images['process']
    small_args, image_args = [worker['process'].kwargs['args'] for worker in receiver._workers]
    assert small_args[1] == [SMALL] and image_args[1] == [COLOR, DEPTH]
    assert small_args[0]['node_name'] != image_args[0]['node_name']
    assert all(args[0]['_normal_recording_priority'] is (profile in {'x1', 'x1l'}) for args in (small_args, image_args))
    assert small_args[5] is image_args[5] is receiver._stop_event
    assert small_args[9] is image_args[9] is resources
    assert small_args[6] is not image_args[6]
    assert small_args[7] is not image_args[7]
    receiver.stop()
    assert receiver._process is None
    assert all(worker['process'] is None for worker in receiver._workers)
    assert receiver.status()['error'] is None


def test_health_and_counts_merge_without_losing_a_reader_failure():
    receiver, _resources = reader()
    receiver.start()
    small, images = receiver._workers
    small['status_queue'].put(dict(state='ready', active=False, pid=11,
        received=20, recorded=19, topic_health={SMALL['topic']: {'hz':100}},
        warm_qos_override=None))
    images['status_queue'].put(dict(state='ready', active=False, pid=12,
        received=8, recorded=8, topic_health={COLOR['topic']: {'hz':30}},
        warm_qos_override=dict(topics=[COLOR['topic'], DEPTH['topic']])))
    status = receiver.status()
    assert status['state'] == 'ready'
    assert status['received'] == 28 and status['recorded'] == 27
    assert set(status['topic_health']) == {SMALL['topic'], COLOR['topic']}
    assert [worker['pid'] for worker in status['readers']] == [11, 12]
    images['process'].alive = False
    images['process'].exitcode = 17
    failed = receiver.status()
    assert failed['state'] == 'error'
    assert 'images recording process exited with code 17' in failed['error']
    assert failed['topic_health'][SMALL['topic']]['hz'] == 100


def test_preparation_resets_every_reader_and_waits_for_all_before_open():
    receiver, _resources = reader()
    receiver.start()
    waits = []
    class Ready:
        def clear(self): pass
        def wait(self, timeout):
            assert all(worker['reset'].is_set() for worker in receiver._workers)
            waits.append(timeout)
            return len(waits) == 1
    for worker in receiver._workers:
        worker['ready'] = Ready()
    with pytest.raises(TimeoutError, match='images recording subscriptions'):
        receiver.prepare_recording()
    assert len(waits) == 2



def test_x1l_full_topics_split_into_four_reader_groups():
    pose = dict(topic='/observation/left_arm/pose', type='geometry_msgs/msg/PoseStamped', outputs=['record'])
    twist = dict(topic='/observation/left_arm/twist', type='geometry_msgs/msg/TwistStamped', outputs=['record'])
    cam_info = dict(topic='/observation/cameras/head/camera_info', type='sensor_msgs/msg/CameraInfo', outputs=['record'])
    extrinsics = dict(topic='/observation/cameras/head/extrinsics', type='geometry_msgs/msg/TransformStamped', outputs=['record'])
    groups = recording_reader_groups(
        {'legacy_control_profile': 'x1l', 'isolated_control_process': True},
        [SMALL, pose, twist, cam_info, extrinsics, COLOR, DEPTH],
    )
    assert [name for name, _items in groups] == ['small', 'poses', 'camera_meta', 'images']
    by_name = dict(groups)
    assert by_name['small'] == [SMALL]
    assert by_name['poses'] == [pose, twist]
    assert by_name['camera_meta'] == [cam_info, extrinsics]
    assert by_name['images'] == [COLOR, DEPTH]


def test_prepare_reports_identity_without_reusing_stale_topic_health():
    receiver, _ = reader()
    receiver.start()
    small, images = receiver._workers
    images["process"].pid = 12
    small["status_queue"].put(dict(state="ready", pid=11, reported_at=42., topic_health={}))
    status = receiver.status()
    assert status["state"] == "starting"
    assert status["readers"][1] == {"group": "images", "pid": 12, "state": "starting"}
