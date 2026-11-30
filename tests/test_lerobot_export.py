from types import SimpleNamespace
import pytest
from middleware.core.recording.lerobot_export import joint_vector, latest_sample, synchronized_episodes


def test_joint_names_align_command_to_feedback():
    message = SimpleNamespace(name=['right', 'left'], position=[2, 1])
    assert joint_vector(message, ['left', 'right']) == [1, 2]
    with pytest.raises(ValueError):
        joint_vector(message, ['absent'])


def test_causal_lookup_rejects_future_and_stale():
    samples = [(100, 'old'), (200, 'new')]
    assert latest_sample(samples, 150, 60) == (100, 'old')
    assert latest_sample(samples, 90, 60) is None
    assert latest_sample(samples, 180, 60) is None


def test_stale_samples_preserve_single_episode_with_invalid_audit():
    streams = {key: [(0, [1]), (100_000_000, [2]), (600_000_000, [3]), (700_000_000, [4])] for key in ('observation.state', 'action')}
    audit = {}
    episodes = list(synchronized_episodes(streams, 10, audit))
    assert [len(episode) for episode in episodes] == [8]
    assert [stamp for stamp, _ in episodes[0]] == [i * 100_000_000 for i in range(8)]
    assert episodes[0][5][1]['observation.state'] == (100_000_000, [2])
    assert audit['candidate_frames'] == audit['retained_frames'] == 8
    assert audit['rejected_frames'] == 0
    assert audit['invalid_frames'] == audit['invalid_required_frames'] == 2
    assert audit['invalid_by_stream'] == {'observation.state': 2, 'action': 2}


@pytest.mark.parametrize('optional_key', ['action.base.velocity', 'observation.headset.pose'])
def test_optional_late_start_and_early_end_preserve_required_timeline(optional_key):
    stamps = [index * 100_000_000 for index in range(11)]
    streams = {key: [(stamp, [index]) for index, stamp in enumerate(stamps)]
               for key in ('observation.state', 'action', 'observation.images.eye')}
    streams[optional_key] = [(200_000_000, ['first']), (800_000_000, ['last'])]
    episodes = list(synchronized_episodes(streams, 10))
    assert len(episodes) == 1
    assert [stamp for stamp, _ in episodes[0]] == stamps
    for stamp, selected in episodes[0]:
        expected = (None if stamp < 200_000_000 else
                    (200_000_000, ['first']) if stamp < 800_000_000 else
                    (800_000_000, ['last']))
        assert selected[optional_key] == expected


def test_optional_long_gap_holds_latest_causal_sample_without_splitting():
    stamps = [index * 100_000_000 for index in range(31)]
    streams = {key: [(stamp, [index]) for index, stamp in enumerate(stamps)]
               for key in ('observation.state', 'action', 'observation.images.eye')}
    streams['action.base.velocity'] = [(0, [1, 0, 0]), (3_000_000_000, [2, 0, 0])]
    episodes = list(synchronized_episodes(streams, 10))
    assert [len(episode) for episode in episodes] == [31]
    assert episodes[0][-2][1]['action.base.velocity'] == (0, [1, 0, 0])
    assert episodes[0][-1][1]['action.base.velocity'] == (3_000_000_000, [2, 0, 0])


def test_camera_stale_gap_preserves_single_episode_with_optional_present():
    stamps = [index * 100_000_000 for index in range(11)]
    streams = {key: [(stamp, [index]) for index, stamp in enumerate(stamps)]
               for key in ('observation.state', 'action')}
    streams['observation.images.eye'] = [(0, 'first.png'), (1_000_000_000, 'last.png')]
    streams['action.base.velocity'] = [(0, [0, 0, 0])]
    episodes = list(synchronized_episodes(streams, 10))
    assert [len(episode) for episode in episodes] == [11]
    assert [stamp for stamp, _ in episodes[0]] == stamps
    assert episodes[0][9][1]['observation.images.eye'] == (0, 'first.png')
    assert episodes[0][-1][1]['observation.images.eye'] == (1_000_000_000, 'last.png')


@pytest.mark.parametrize('required_key', ['observation.state', 'action'])
def test_joint_stale_gap_preserves_single_episode_with_optional_present(required_key):
    stamps = [index * 100_000_000 for index in range(11)]
    streams = {key: [(stamp, [index]) for index, stamp in enumerate(stamps)]
               for key in ('observation.state', 'action', 'observation.images.eye')}
    streams[required_key] = [(0, [1]), (1_000_000_000, [2])]
    streams['action.base.velocity'] = [(0, [0, 0, 0])]
    episodes = list(synchronized_episodes(streams, 10))
    assert [len(episode) for episode in episodes] == [11]
    assert [stamp for stamp, _ in episodes[0]] == stamps
    assert episodes[0][9][1][required_key] == (0, [1])
    assert episodes[0][-1][1][required_key] == (1_000_000_000, [2])


def test_default_span_uses_all_stream_first_and_last_messages():
    streams = {
        'observation.state': [(200_000_000, [1]), (600_000_000, [2])],
        'action': [(300_000_000, [3]), (700_000_000, [4])],
        'observation.images.eye': [(400_000_000, 'rgb.png')],
        'action.base.velocity': [(100_000_000, [5]), (1_000_000_000, [6])],
    }
    episodes = list(synchronized_episodes(streams, 10))
    assert [len(episode) for episode in episodes] == [10]
    assert [stamp for stamp, _ in episodes[0]] == [i * 100_000_000 for i in range(1, 11)]
    assert episodes[0][0][1]['observation.state'] is None
    assert episodes[0][2][1]['observation.images.eye'] is None
    assert episodes[0][-1][1]['action'] == (700_000_000, [4])


def test_explicit_recording_range_preserves_pre_first_and_post_last_rows():
    streams = {key: [(200_000_000, [1]), (800_000_000, [2])]
               for key in ('observation.state', 'action')}
    audit = {}
    episodes = list(synchronized_episodes(streams, 10, audit, time_range=(0, 1_200_000_000)))
    assert [len(episode) for episode in episodes] == [13]
    assert [stamp for stamp, _ in episodes[0]] == [i * 100_000_000 for i in range(13)]
    assert episodes[0][0][1] == {'observation.state': None, 'action': None}
    assert episodes[0][1][1] == {'observation.state': None, 'action': None}
    assert episodes[0][-1][1]['action'] == (800_000_000, [2])
    assert audit['retained_frames'] == audit['candidate_frames'] == 13
    assert audit['rejected_frames'] == 0
    assert audit['invalid_required_frames'] == 7


def test_prepare_real_mcap_keeps_full_recording_span_and_missing_masks(tmp_path):
    import json
    import cv2
    pytest.importorskip('rclpy')
    from rclpy.serialization import serialize_message
    from mcap.writer import Writer
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import String
    from geometry_msgs.msg import TwistStamped
    from middleware.core.recording.lerobot_export import prepare_mcap

    source = tmp_path / 'source.mcap'
    staging = tmp_path / 'staging'
    staging.mkdir()
    origin = 1_000_000_000
    with source.open('wb') as handle:
        writer = Writer(handle)
        writer.start(profile='ros2')
        channels = {}
        for topic, kind in [('/vrdata', 'std_msgs/msg/String'),
                            ('/observation/joint_states', 'sensor_msgs/msg/JointState'),
                            ('/action/joint_states', 'sensor_msgs/msg/JointState'),
                            ('/cameras/eye/color', 'sensor_msgs/msg/Image'),
                            ('/action/base/velocity', 'geometry_msgs/msg/TwistStamped')]:
            schema = writer.register_schema(kind, 'ros2msg', b'')
            channels[topic] = writer.register_channel(topic, 'cdr', schema)

        def add(topic, milliseconds, message, ns_offset=0):
            stamp = origin + milliseconds * 1_000_000 + ns_offset
            writer.add_message(channels[topic], stamp, bytes(serialize_message(message)), stamp)

        add('/vrdata', 0, String(data='recording begins before robot data'))
        for milliseconds, value in [(200, 1.), (600, 2.)]:
            add('/observation/joint_states', milliseconds, JointState(name=['a'], position=[value]))
        for milliseconds, value in [(300, 3.), (700, 4.)]:
            add('/action/joint_states', milliseconds, JointState(name=['a'], position=[value]))
        for milliseconds, offset, color in [(360, 0, [255, 0, 0]), (760, -1, [0, 255, 0])]:
            image = Image(height=16, width=16, encoding='rgb8', step=48, data=bytes(color * 256))
            add('/cameras/eye/color', milliseconds, image, offset)
        velocity = TwistStamped()
        velocity.twist.linear.x = .5
        add('/action/base/velocity', 500, velocity)
        add('/vrdata', 1000, String(data='recording ends after robot data'))
        writer.finish()

    manifest = json.loads(prepare_mcap(source, staging, 10, 'full timeline', 'x1').read_text())
    assert manifest['origin_log_time_ns'] == origin
    assert len(manifest['episodes']) == 1
    rows = manifest['episodes'][0]
    assert len(rows) == 11
    assert [row['grid_time'] for row in rows] == [i / 10 for i in range(11)]
    assert rows[0]['values']['observation.state'] == [0.]
    assert rows[0]['values']['action'] == [0.]
    assert rows[0]['values']['action.base.velocity'] == [0.] * 6
    assert rows[0]['source_available'] == rows[0]['source_valid'] == [0.] * 4
    assert rows[0]['source_age'] == rows[0]['source_times'] == [-1.] * 4
    camera = next(key for key in manifest['dimensions'])
    camera_index = manifest['source_keys'].index(camera)
    assert manifest['camera_max_age_ns'] == 40_000_000
    assert rows[4]['source_valid'][camera_index] == 1  # Exactly 40 ms old.
    assert rows[8]['source_valid'][camera_index] == 0  # 40 ms plus 1 ns.
    assert rows[8]['source_available'][camera_index] == 1
    assert cv2.imread(rows[8]['values'][camera])[0, 0].tolist() == [0, 255, 0]
    black = cv2.imread(rows[0]['values'][camera])
    assert black.shape == (16, 16, 3) and not black.any()
    assert cv2.imread(rows[4]['values'][camera])[0, 0].tolist() == [0, 0, 255]
    assert cv2.imread(rows[-1]['values'][camera])[0, 0].tolist() == [0, 255, 0]
    assert rows[-1]['values']['observation.state'] == [2.]
    assert rows[-1]['values']['action'] == [4.]
    velocity_index = manifest['source_keys'].index('action.base.velocity')
    assert rows[-1]['source_available'][velocity_index] == 1
    assert rows[-1]['source_valid'][velocity_index] == 0
    assert rows[-1]['source_age'][velocity_index] == .5
    assert rows[-1]['values']['action.base.velocity'][0] == .5
    audit = manifest['sync_audit']
    assert audit['retained_frames'] == audit['candidate_frames'] == 11
    assert audit['rejected_frames'] == 0


@pytest.fixture
def subset_action_joint_manifest(tmp_path):
    """Real CDR feedback has a passive head joint omitted from command messages."""
    pytest.importorskip('rclpy')
    from rclpy.serialization import serialize_message
    from mcap.writer import Writer
    from sensor_msgs.msg import JointState
    from middleware.core.recording.lerobot_export import prepare_mcap

    source = tmp_path / 'joint_subset.mcap'
    staging = tmp_path / 'staging'
    staging.mkdir()
    with source.open('wb') as handle:
        writer = Writer(handle)
        writer.start(profile='ros2')
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        feedback = writer.register_channel('/observation/joint_states', 'cdr', schema)
        command = writer.register_channel('/action/joint_states', 'cdr', schema)
        for index in range(2):
            stamp = 1_000_000_000 + index * 100_000_000
            state = JointState(name=['arm', 'head', 'grip'], position=[1. + index, 99. - index, 2. + index])
            # Command ordering can vary; its own joint set must remain stable.
            action = (JointState(name=['grip', 'arm'], position=[20., 10.]) if index == 0
                      else JointState(name=['arm', 'grip'], position=[11., 21.]))
            writer.add_message(feedback, stamp, bytes(serialize_message(state)), stamp)
            writer.add_message(command, stamp, bytes(serialize_message(action)), stamp)
        writer.finish()
    return prepare_mcap(source, staging, 10, 'partial joint command', 'x1')


def test_prepare_mcap_action_joint_subset_has_independent_names(subset_action_joint_manifest):
    import json
    manifest = json.loads(subset_action_joint_manifest.read_text())
    assert manifest['joint_names'] == ['arm', 'head', 'grip']
    assert manifest['action_joint_names'] == ['arm', 'grip']
    rows = manifest['episodes'][0]
    assert len(rows) == 2
    assert [row['values']['observation.state'] for row in rows] == [[1., 99., 2.], [2., 98., 3.]]
    assert [row['values']['action'] for row in rows] == [[10., 20.], [11., 21.]]
    assert all(row['source_available'] == row['source_valid'] == [1., 1.] for row in rows)


def test_prepare_mcap_preserves_changing_partial_action_with_axis_validity(tmp_path, monkeypatch):
    import json
    import sys
    from types import SimpleNamespace
    from mcap.writer import Writer
    from middleware.core.recording.lerobot_export import prepare_mcap

    monkeypatch.setitem(sys.modules, 'rclpy.serialization', SimpleNamespace(
        deserialize_message=lambda data, _: SimpleNamespace(**json.loads(data))))
    monkeypatch.setitem(sys.modules, 'rosidl_runtime_py.utilities', SimpleNamespace(get_message=lambda _: object))
    source = tmp_path / 'changing_action.mcap'
    with source.open('wb') as handle:
        writer = Writer(handle); writer.start()
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        state = writer.register_channel('/observation/joint_states', 'cdr', schema)
        action = writer.register_channel('/action/joint_states', 'cdr', schema)
        for index, command in enumerate(({'arm': 1., 'waist': 2.}, {'arm': 3.})):
            stamp = 1_000_000_000 + index * 100_000_000
            writer.add_message(state, stamp, json.dumps({'name': ['arm', 'waist'],
                'position': [10. + index, 20. + index]}).encode(), stamp)
            writer.add_message(action, stamp, json.dumps({'name': list(command),
                'position': list(command.values())}).encode(), stamp)
        writer.finish()
    staging = tmp_path / 'stage'; staging.mkdir()
    manifest = json.loads(prepare_mcap(source, staging, 10, 'changing action', 'x1').read_text())
    assert manifest['action_joint_names'] == ['arm', 'waist']
    assert manifest['action_axis_validity'] is True
    assert [row['values']['action'] for row in manifest['episodes'][0]] == [[1., 2.], [3., 2.]]
    assert [row['action_valid'] for row in manifest['episodes'][0]] == [[True, True], [True, False]]


def test_official_loader_independent_action_joint_dimensions(subset_action_joint_manifest):
    import os
    import subprocess
    from middleware.core.recording.lerobot_export import ROOT, writer_python
    executable = writer_python()
    if not executable.exists():
        pytest.skip('optional LeRobot environment is not installed')
    script = '''
import sys
from pathlib import Path
from middleware.core.recording.lerobot_export import write_dataset
from lerobot.datasets.lerobot_dataset import LeRobotDataset
manifest=Path(sys.argv[1]); root=manifest.parent/'dataset'
result=write_dataset(manifest,root)
assert result['frames']==2 and result['episodes']==1
loaded=LeRobotDataset('local/dataset',root=root,video_backend='pyav')
assert loaded.meta.features['observation.state']['shape']==(3,)
assert loaded.meta.features['action']['shape']==(2,)
assert loaded.meta.features['observation.state']['names']==['arm','head','grip']
assert loaded.meta.features['action']['names']==['arm','grip']
assert loaded[0]['observation.state'].tolist()==[1.,99.,2.]
assert loaded[0]['action'].tolist()==[10.,20.]
assert loaded[1]['observation.state'].tolist()==[2.,98.,3.]
assert loaded[1]['action'].tolist()==[11.,21.]
'''
    env = {key: value for key, value in os.environ.items() if key not in ('PYTHONPATH', 'PYTHONHOME')}
    result = subprocess.run(
        [str(executable), '-c', script, str(subset_action_joint_manifest)],
        cwd=ROOT, env=env, capture_output=True, text=True, timeout=180,
    )
    assert result.returncode == 0, result.stderr


def test_official_writer_loader_roundtrip(tmp_path):
    """Exercise the real optional package, including two short episodes and RGB."""
    import json
    import os
    import subprocess
    from middleware.core.recording.lerobot_export import ROOT, writer_python
    executable = writer_python()
    if not executable.exists():
        pytest.skip('optional LeRobot environment is not installed')
    manifest = tmp_path / 'manifest.json'
    script = '''
import json,sys,numpy as np
from pathlib import Path
from PIL import Image
from middleware.core.recording.lerobot_export import write_dataset
p=Path(sys.argv[1]); image=p.parent/'rgb.png'
Image.new('RGB',(16,16),(255,0,0)).save(image)
row={'values':{'observation.state':[1.,2.],'action':[3.,4.],'observation.images.eye':str(image)},'source_times':[0.,0.,0.],'grid_time':0.}
m={'fps':10,'task':'test','robot_type':'x1','joint_names':['a','b'],'dimensions':{'observation.images.eye':[16,16,3]},'source_keys':['observation.state','action','observation.images.eye'],'source_topics':{},'origin_log_time_ns':0,'episodes':[[row],[row,row]]}
p.write_text(json.dumps(m))
result=write_dataset(p,p.parent/'dataset')
assert result['frames']==3 and result['episodes']==2
from lerobot.datasets.lerobot_dataset import LeRobotDataset
loaded=LeRobotDataset('local/dataset',root=p.parent/'dataset',video_backend='pyav')
assert loaded[0]['observation.state'].tolist()==[1.,2.]
assert loaded[2]['action'].tolist()==[3.,4.]
assert loaded[0]['observation.images.eye'][0,0,0] > .99
assert loaded.meta.features['observation.images.eye']['dtype']=='video'
assert list((p.parent/'dataset'/'videos').rglob('*.mp4'))
'''
    env = {key: value for key, value in os.environ.items() if key not in ('PYTHONPATH', 'PYTHONHOME')}
    result = subprocess.run([str(executable), '-c', script, str(manifest)], cwd=ROOT, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


def test_official_writer_loader_optional_source_masks(tmp_path):
    """Missing and stale held values remain distinguishable after serialization."""
    import os
    import subprocess
    from middleware.core.recording.lerobot_export import ROOT, writer_python
    executable = writer_python()
    if not executable.exists():
        pytest.skip('optional LeRobot environment is not installed')
    script = '''
import json,sys,numpy as np
from pathlib import Path
from PIL import Image
from middleware.core.recording.lerobot_export import write_dataset
from lerobot.datasets.lerobot_dataset import LeRobotDataset

p=Path(sys.argv[1]); image=p.parent/'rgb.png'
Image.new('RGB',(16,16),(255,0,0)).save(image)
keys=['observation.state','action','observation.images.eye','action.base.velocity']
ages=[-1.,0.,.1,.2,.3]; rows=[]
for index,age in enumerate(ages):
    available=[1.,1.,1.,float(index>0)]
    valid=[1.,1.,1.,float(0<=age<=.2)]
    rows.append({'values':{'observation.state':[float(index)],'action':[float(index+10)],'observation.images.eye':str(image),'action.base.velocity':[0.,0.,0.] if index==0 else [.4,0.,.2]},'source_times':[index/10]*3+[-1. if index==0 else .1],'grid_time':index/10,'source_available':available,'source_valid':valid,'source_age':[0.,0.,0.,age]})
m={'fps':10,'task':'optional-source-mask','robot_type':'x1','joint_names':['a'],'dimensions':{'observation.images.eye':[16,16,3]},'numeric_names':{'action.base.velocity':['forward','lateral','yaw']},'source_keys':keys,'source_topics':{},'origin_log_time_ns':0,'episodes':[rows],'sync_audit':{}}
p.write_text(json.dumps(m)); root=p.parent/'dataset'
result=write_dataset(p,root)
assert result['frames']==5 and result['episodes']==1
loaded=LeRobotDataset('local/dataset',root=root,video_backend='pyav')
for index,source in enumerate(rows):
    row=loaded[index]
    for field in ['source_available','source_valid','source_age']:
        key='observation.'+field
        assert loaded.meta.features[key]['shape']==(4,)
        assert np.allclose(row[key].numpy(),source[field])
    assert np.allclose(row['observation.source_time'].numpy(),source['source_times'])
    assert np.allclose(row['action.base.velocity'].numpy(),source['values']['action.base.velocity'])
assert loaded[0]['observation.source_age'][-1].item()==-1
assert loaded[0]['observation.source_time'][-1].item()==-1
assert loaded[4]['observation.source_available'][-1].item()==1
assert loaded[4]['observation.source_valid'][-1].item()==0
assert loaded[4]['action.base.velocity'][0].item()>.39
'''
    env = {key: value for key, value in os.environ.items() if key not in ('PYTHONPATH', 'PYTHONHOME')}
    result = subprocess.run(
        [str(executable), '-c', script, str(tmp_path / 'manifest.json')],
        cwd=ROOT, env=env, capture_output=True, text=True, timeout=180,
    )
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('fps', [15, 30])
def test_short_episode_mp4_frame_order_and_timestamps(tmp_path, fps):
    """Verify actual encoding, concatenation and official cross-episode lookup."""
    import os
    import subprocess
    from middleware.core.recording.lerobot_export import ROOT, writer_python
    executable = writer_python()
    if not executable.exists():
        pytest.skip('optional LeRobot environment is not installed')
    script = '''
import json,sys,numpy as np,av
from pathlib import Path
from PIL import Image
from middleware.core.recording.lerobot_export import write_dataset
from lerobot.datasets.lerobot_dataset import LeRobotDataset

p=Path(sys.argv[1]); fps=int(sys.argv[2]); lengths=[1,2,1,3,7,1]
keys=['observation.images.eye','observation.images.wrist_left','observation.images.wrist_right']
episodes=[]; colors=[]; episode_ids=[]
for episode_id,length in enumerate(lengths):
    rows=[]
    for local_index in range(length):
        index=len(colors)
        # Widely separated RGB values distinguish every frame despite H.264 loss.
        color=np.array([40+85*(index%3),40+85*((index//3)%3),40+85*((index//9)%3)],dtype=np.uint8)
        images={}
        for camera,key in enumerate(keys):
            image=p.parent/f'rgb_{camera}_{index:02d}.png'
            Image.new('RGB',(64,48),tuple(map(int,np.roll(color,camera)))).save(image)
            images[key]=str(image)
        colors.append(color); episode_ids.append(episode_id)
        rows.append({'values':{'observation.state':[float(index),float(episode_id)],'action':[float(index+100),float(local_index)],**images},'source_times':[index/fps]*5,'grid_time':index/fps})
    episodes.append(rows)
m={'fps':fps,'task':'short-episode-regression','robot_type':'x1','joint_names':['a','b'],'dimensions':{key:[48,64,3] for key in keys},'source_keys':['observation.state','action',*keys],'source_topics':{},'origin_log_time_ns':0,'episodes':episodes}
p.write_text(json.dumps(m)); root=p.parent/'dataset'
result=write_dataset(p,root)
assert result['episode_lengths']==lengths
assert result['frames']==sum(lengths) and result['episodes']==len(lengths)
loaded=LeRobotDataset('local/dataset',root=root,video_backend='pyav')
assert len(loaded)==sum(lengths)
assert all(loaded.meta.features[key]['dtype']=='video' for key in keys)

# Every row, especially both sides of a short episode boundary, must resolve
# to its own video frame rather than the prior or next episode's frame.
for index,(color,episode_id) in enumerate(zip(colors,episode_ids)):
    row=loaded[index]
    assert row['observation.state'].tolist()==[float(index),float(episode_id)]
    assert int(row['episode_index'].item())==episode_id
    for camera,key in enumerate(keys):
        actual=row[key].numpy().mean(axis=(1,2))*255
        expected=np.roll(color,camera).astype(float)
        assert np.max(np.abs(actual-expected))<12,(index,key,actual,expected)

videos=sorted((root/'videos').rglob('*.mp4'))
assert videos, 'MP4 files were not produced'
for camera,key in enumerate(keys):
    decoded_colors=[]
    camera_videos=sorted((root/'videos'/key).rglob('*.mp4'))
    assert camera_videos,key
    for path in camera_videos:
        with av.open(str(path)) as container:
            stream=container.streams.video[0]
            packets=[packet for packet in container.demux(stream) if packet.dts is not None]
            dts=[packet.dts for packet in packets]
            assert all(abs(float(packet.duration*packet.time_base)-1/fps)<1e-6 for packet in packets)
        assert dts and all(b>a for a,b in zip(dts,dts[1:])),(path,dts)
        with av.open(str(path)) as container:
            frames=list(container.decode(video=0))
            assert abs(float(container.streams.video[0].duration*container.streams.video[0].time_base)-len(frames)/fps)<1e-6
        assert frames and all(frame.pts is not None for frame in frames)
        pts=np.array([float(frame.pts*frame.time_base) for frame in frames])
        assert np.allclose(pts-pts[0],np.arange(len(frames))/fps,atol=1e-6),(path,pts)
        decoded_colors.extend(frame.to_ndarray(format='rgb24').mean(axis=(0,1)) for frame in frames)
    assert len(decoded_colors)==sum(lengths), (key,len(decoded_colors),lengths)
    for index,(actual,color) in enumerate(zip(decoded_colors,colors)):
        expected=np.roll(color,camera).astype(float)
        assert np.max(np.abs(actual-expected))<12,(index,key,actual,expected)
'''
    env = {key: value for key, value in os.environ.items() if key not in ('PYTHONPATH', 'PYTHONHOME')}
    result = subprocess.run(
        [str(executable), '-c', script, str(tmp_path / 'manifest.json'), str(fps)],
        cwd=ROOT, env=env, capture_output=True, text=True, timeout=180,
    )
    assert result.returncode == 0, result.stderr


def test_explicit_gripper_sources_keep_independent_age_masks(tmp_path):
    import json
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    source=tmp_path/'grasp.mcap';staging=tmp_path/'stage';staging.mkdir()
    mappings=[dict(topic='/action/left_hand/joint_states',names=['finger'],units=['m'],max_age_sec=.3),
              dict(topic='/action/right_hand/joint_states',names=['missing_finger'],units=['m'],max_age_sec=.3)]
    with source.open('wb') as stream:
        writer=Writer(stream);writer.start()
        schema=writer.register_schema('sensor_msgs/msg/JointState','ros2msg',b'')
        for topic,names,stamps in [('/observation/joint_states',['arm'],[0,500_000_000]),
                                   ('/action/joint_states',['arm'],[0,500_000_000]),
                                   (mappings[0]['topic'],['finger'],[100_000_000])]:
            channel=writer.register_channel(topic,'cdr',schema)
            for stamp in stamps:
                writer.add_message(channel,1_000_000_000+stamp,serialize_message(JointState(name=names,position=[.02])),1_000_000_000+stamp)
        writer.finish()
    manifest=json.loads(prepare_mcap(source,staging,10,'grasp','test',action_sources=mappings).read_text())
    assert manifest['action_joint_names']==['arm','finger','missing_finger']
    rows=manifest['episodes'][0]
    index=manifest['source_keys'].index('action.source.0')
    missing=manifest['source_keys'].index('action.source.1')
    assert rows[0]['values']['action']==[.02,0,0]
    assert rows[-1]['values']['action']==[.02,.02,0]
    assert rows[1]['source_valid'][index]==1
    assert rows[-1]['source_valid'][index]==0
    assert all(row['source_available'][missing]==0 for row in rows)
    assert manifest['action_semantics']=='upstream_command_not_execution'


def test_source_clock_uses_header_when_every_stamp_is_consistent():
    from middleware.core.recording.lerobot_export import apply_source_clock
    samples = [(1_050_000_000, 'a'), (1_080_000_000, 'b')]
    assert apply_source_clock(samples, [1_000_000_000, 1_033_000_000]) == (
        'header', [(1_000_000_000, 'a'), (1_033_000_000, 'b')])


@pytest.mark.parametrize('headers', [
    [1_000_000_000, None],                    # one message without a stamp
    [1_000_000_000, 1_200_000_000],           # stamp 120 ms ahead of receive
    [1_000_000_000, 1_000_000_000],           # duplicate stamps
    [1_000_000_000, -1_920_000_000],          # stamp 3 s behind receive: another clock
])
def test_source_clock_keeps_log_time_for_whole_stream_when_any_stamp_is_unusable(headers):
    from middleware.core.recording.lerobot_export import apply_source_clock
    samples = [(1_050_000_000, 'a'), (1_080_000_000, 'b')]
    assert apply_source_clock(samples, headers) == ('log_time', samples)


def test_prepare_mcap_aligns_camera_and_state_on_header_stamps(tmp_path):
    import json
    import cv2
    pytest.importorskip('rclpy')
    from rclpy.serialization import serialize_message
    from mcap.writer import Writer
    from sensor_msgs.msg import Image, JointState
    from middleware.core.recording.lerobot_export import prepare_mcap

    source = tmp_path / 'source.mcap'
    staging = tmp_path / 'staging'
    staging.mkdir()
    origin = 1_000_000_000

    def stamped(message, ms):
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(origin + ms * 1_000_000, 1_000_000_000)
        return message

    with source.open('wb') as handle:
        writer = Writer(handle)
        writer.start(profile='ros2')
        channels = {}
        for topic, kind in [('/observation/joint_states', 'sensor_msgs/msg/JointState'),
                            ('/action/joint_states', 'sensor_msgs/msg/JointState'),
                            ('/cameras/eye/color', 'sensor_msgs/msg/Image')]:
            channels[topic] = writer.register_channel(topic, 'cdr', writer.register_schema(kind, 'ros2msg', b''))
        events = []
        for ms in range(0, 1001, 100):
            # Joint states arrive 5 ms after capture.
            events.append((ms + 5, '/observation/joint_states', stamped(JointState(name=['a'], position=[ms / 1000]), ms)))
            events.append((ms + 5, '/action/joint_states', stamped(JointState(name=['a'], position=[ms / 1000]), ms)))
            # Frames are captured on the grid but received 60 ms late: by
            # receive time, grid point ms+50 would still see the previous frame.
            shade = ms // 100 * 20
            image = Image(height=4, width=4, encoding='rgb8', step=12, data=bytes([shade, 0, 0] * 16))
            events.append((ms + 60, '/cameras/eye/color', stamped(image, ms)))
        for ms, topic, message in sorted(events, key=lambda event: event[0]):
            stamp = origin + ms * 1_000_000
            writer.add_message(channels[topic], stamp, bytes(serialize_message(message)), stamp)
        writer.finish()

    manifest = json.loads(prepare_mcap(source, staging, 20, 'header clock', 'x1').read_text())
    assert manifest['sync_audit']['source_clocks'] == {
        'observation.state': 'header', 'action': 'header', 'observation.images.cameras_eye_color': 'header'}
    rows = manifest['episodes'][0]
    camera = 'observation.images.cameras_eye_color'
    # Grid starts at the first receive time (5 ms); row 1 is t=55 ms.
    for row in rows[1:-1]:
        t_ms = round(row['grid_time'] * 1000) + 5
        expected = t_ms // 100 * 100
        assert row['values']['observation.state'] == [expected / 1000]
        assert cv2.imread(row['values'][camera])[0, 0, 2] == expected // 100 * 20


def test_preserved_snapshot_keeps_log_clock_when_first_headers_differ(tmp_path):
    """A frozen task keeps its first complete row, count and receive timeline.

    State and action arrive together, while their valid headers bracket capture
    by 10 ms. Retiming this task on state headers would incorrectly reject its
    first row because no action existed yet on that different timeline.
    """
    import json
    pytest.importorskip('rclpy')
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from mcap.writer import Writer
    from capture_contract_support import snapshot_document, task_document
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.recording.topic_recorder import RECORDING_METADATA_NAME

    task = task_document(source_format='LEROBOT_V3')
    features = task['capture_plan']['output']['features']
    for feature, axis_names in [('observation.state', ['b', 'a']), ('action', ['a', 'b'])]:
        features[feature].update(names=axis_names, units=['rad', 'rad'], shape=[2])
    snapshot = snapshot_document(task, dict(recording_id='preserved-clock',
        expected_plan_revision=1, source_format='LEROBOT_V3'))
    source = tmp_path / 'preserved-clock.mcap'
    staging = tmp_path / 'stage'
    staging.mkdir()
    origin = 1_000_000_000
    times = [origin + 40_000_000 + round(i * 1e9 / 15) for i in range(6)]
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        state = writer.register_channel('/observation/joint_states', 'cdr', schema)
        action = writer.register_channel('/action/joint_states', 'cdr', schema)
        writer.add_metadata(RECORDING_METADATA_NAME, {
            'recording_id': 'preserved-clock', 'capture_snapshot': json.dumps(snapshot)})
        for index, receive_ns in enumerate(times):
            for channel, offset_ns, value in ((state, -50_000_000, index),
                                              (action, -30_000_000, index + 10)):
                message = JointState(name=['a', 'b'], position=[float(value), float(30 + value)])
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(
                    receive_ns + offset_ns, 1_000_000_000)
                writer.add_message(channel, receive_ns, bytes(serialize_message(message)), receive_ns)
        writer.finish()

    manifest = json.loads(prepare_mcap(source, staging, 15, task['name'], 'x1').read_text())
    assert manifest['capture_snapshot'] == snapshot
    assert manifest['sync_audit']['source_clocks'] == {
        'observation.state': 'log_time', 'action': 'log_time'}
    assert manifest['sync_audit']['timeline'] == 'original_state_log_time'
    rows = manifest['episodes'][0]
    assert len(rows) == len(times)
    assert [row['grid_time'] for row in rows] == [(stamp - times[0]) / 1e9 for stamp in times]
    assert [row['values']['observation.state'] for row in rows] == [[float(i + 30), float(i)] for i in range(6)]
    assert [row['values']['action'] for row in rows] == [[float(i + 10), float(i + 40)] for i in range(6)]
    assert all(row['source_available'] == row['source_valid'] == [1., 1.] for row in rows)
    assert all(row['source_age'] == [0., 0.] for row in rows)


@pytest.mark.parametrize('first', ['state', 'action'])
def test_x1_body_export_keeps_one_named_layout_across_wire_shapes(tmp_path, first):
    import json
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.recording.x1_recording import X1_BODY_JOINTS

    names = list(X1_BODY_JOINTS)
    arms, waist = names[:14], names[14:]
    extra = ['head_1', 'head_2', 'R_ban', 'L_ban']
    source = tmp_path / 'x1.mcap'
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', {'profile_id': 'x1'})
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        channels = {key: writer.register_channel(topic, 'cdr', schema) for key, topic in (
            ('action', '/action/joint_states'), ('state', '/observation/joint_states'),
            ('hand', '/action/right_hand/joint_states'))}
        commands = [(arms + waist + extra, list(range(17)) + [float('nan'), float('nan'), 1.57, 0.]),
                    (arms[::-1] + ['R_ban', 'L_ban', 'head_1', 'head_2'],
                     list(reversed(range(14))) + [1.57, 0., 0., 0.]),
                    (['leg_2', 'leg_1'], [float('nan'), .25])]
        for idx, (axis_names, values) in enumerate(commands):
            stamp = 1_000_000_000 + idx * 100_000_000
            state_names = (arms[::-1] if idx == 0 else names[::-1])
            readings = dict(zip(names, (100. + j for j in range(17))))
            if idx == 2:
                readings['leg_2'] = float('nan')
            messages = {'action': JointState(name=axis_names, position=[float(v) for v in values]),
                        'state': JointState(name=state_names, position=[readings[n] for n in state_names]),
                        'hand': JointState(name=['R_ban'], position=[1.])}
            order = (first, 'action' if first == 'state' else 'state', 'hand')
            for key in order:
                writer.add_message(channels[key], stamp, serialize_message(messages[key]), stamp)
        writer.finish()
    stage = tmp_path / 'stage'; stage.mkdir()
    sources = [dict(topic='/action/right_hand/joint_states', names=['R_ban'], units=['unitless'], max_age_sec=.2)]
    result = json.loads(prepare_mcap(source, stage, 10, 'training', 'x1', action_sources=sources).read_text())
    assert result['joint_names'] == names + ['right_grip']
    assert result['action_joint_names'] == names + ['right_grip']
    assert result['source_keys'] == sorted(result['source_keys'])
    assert result['joint_units']['action'] == ['rad'] * 17 + ['1']
    rows = result['episodes'][0]
    assert rows[0]['values']['observation.state'] == list(range(100, 114)) + [0.] * 4
    assert rows[0]['state_valid'] == [True] * 14 + [False] * 4
    assert rows[1]['state_valid'] == [True] * 17 + [False]
    assert rows[2]['values']['observation.state'] == list(range(100, 117)) + [0.]
    assert rows[2]['state_valid'] == [True] * 15 + [False, True, False]
    assert rows[0]['observation.state_time_ns'][-1] == -1
    assert rows[0]['action.source_time_ns'][-1] == 1_000_000_000
    assert rows[0]['values']['action'] == list(range(17)) + [1.]
    assert rows[0]['action_valid'] == [True] * 18
    assert rows[1]['values']['action'] == list(range(17)) + [1.]
    assert rows[1]['action_valid'] == [True] * 14 + [False] * 3 + [True]
    assert rows[2]['values']['action'][14:17] == [.25, 15., 16.]
    assert rows[2]['action_valid'] == [False] * 14 + [True, False, False, True]


def test_correction_inactive_nan_revokes_only_its_own_axis():
    from middleware.core.recording.lerobot_export import _project_joint_stream
    messages = [(1, SimpleNamespace(name=['b', 'a'], position=[2., 1.])),
                (2, SimpleNamespace(name=['a'], position=[float('nan')]))]
    values, times = _project_joint_stream(messages, ['a', 'b'], correction=True)
    assert values[-1] == (2, [1., 2.])
    assert times[-1] == (2, [-1, 1])


@pytest.mark.parametrize('unit,valid', [('rad', True), ('radians', True), ('deg', False)])
def test_x1_snapshot_verifies_recorded_units(tmp_path, unit, valid):
    import json
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from capture_contract_support import snapshot_document, task_document
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.recording.x1_recording import X1_BODY_JOINTS

    source = tmp_path / 'frozen.mcap'
    task = task_document(source_format='LEROBOT_V3')
    plan = task['capture_plan']['output']['features']
    for key in ('observation.state', 'action'):
        plan[key].update(names=['Joint1_R'], units=[unit])
    snapshot = snapshot_document(task, dict(recording_id='frozen-units', expected_plan_revision=1,
                                            source_format='LEROBOT_V3'))
    with source.open('wb') as fp:
        writer = Writer(fp); writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', {'profile_id': 'x1', 'recording_id': 'frozen-units',
                                                  'capture_snapshot': json.dumps(snapshot)})
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        for topic in ('/observation/joint_states', '/action/joint_states'):
            chan = writer.register_channel(topic, 'cdr', schema)
            sample = serialize_message(JointState(name=list(X1_BODY_JOINTS), position=[.1]*17))
            writer.add_message(chan, 1_000_000_000, sample, 1_000_000_000)
        writer.finish()
    stage = tmp_path / 'stage'; stage.mkdir()
    if valid:
        result = json.loads(prepare_mcap(source, stage, 15, 'frozen', 'x1').read_text())
        assert result['joint_names'] == result['action_joint_names'] == ['Joint1_R']
    else:
        with pytest.raises(ValueError, match='X1 source uses rad, frozen schema declares deg'):
            prepare_mcap(source, stage, 15, 'frozen', 'x1')


@pytest.mark.parametrize(('robot', 'empty_wire', 'timing'), [
    ('HC_REALMAN', False, 'current'), ('openarmx', False, 'current'),
    ('x1', False, 'current'), ('x1', True, 'current'),
    ('HC_REALMAN', False, 'legacy'), ('HC_REALMAN', False, 'unspecified'),
])
def test_live_recording_uses_captured_body_and_command_source(tmp_path, robot, empty_wire, timing):
    import json
    from pathlib import Path
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image, JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.robot.robot_api import RobotApiProfile

    # Model names, public names and units in the archive are independent of the
    # currently active profile on the machine doing the off-line conversion.
    profile = RobotApiProfile(Path(__file__).resolve().parents[1] / 'adapters/robots' / robot)
    topic = '/cameras/eye/color'
    key = 'observation.images.cameras_eye_color'
    info = profile.describe_servo_j({'subscriptions': [
        {'topic': topic, 'type': 'sensor_msgs/msg/Image', 'outputs': ['record']}]})
    if timing == 'legacy':
        info['recording']['timing']['joint_max_age_ns'] = 200_000_000
    elif timing == 'unspecified':
        del info['recording']['timing']
    names = info['recording']['body']['model_names']
    finger = next(iter(profile.teleop['grippers']['left']['finger_joint_names']))
    source = tmp_path / 'recorded.mcap'
    published = '/internal/recording/published_action'
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', {'profile_id': robot, 'robot_api_info': json.dumps(info)})
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        state = writer.register_channel('/observation/joint_states', 'cdr', schema)
        action = writer.register_channel('/action/joint_states', 'cdr', schema)
        wire = writer.register_channel(published, 'cdr', schema) if robot == 'x1' else None

        image_schema = writer.register_schema('sensor_msgs/msg/Image', 'ros2msg', b'')
        camera = writer.register_channel(topic, 'cdr', image_schema)
        image = Image(height=4, width=4, encoding='rgb8', step=12, data=bytes([120, 0, 0] * 16))
        writer.add_message(camera, 1_000_000_000, serialize_message(image), 1_000_000_000)
        for index in range(3):
            stamp = 1_000_000_000 + 100_000_000 * index
            commands = {n: float(j) / 10 for j, n in enumerate(names)}
            current = [names[-1], names[0]] if index == 1 else list(reversed(names))
            def add(channel, joint_names, positions):
                msg = JointState(name=joint_names, position=positions)
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                writer.add_message(channel, stamp, serialize_message(msg), stamp)
            feedback = [n for n in reversed(names) if index != 1 or n != names[0]]
            feedback_values = [commands[n] + 1. for n in feedback]
            if robot == 'openarmx':
                # The original feedback includes a finger outside the command group.
                feedback += [finger]
                feedback_values += [.021]
            add(state, feedback, feedback_values)
            if wire is not None:
                add(action, names, [12.] * len(names))  # independently recorded training labels
                if not empty_wire:
                    add(wire, current, [commands[n] for n in current])
            else:
                add(action, current, [commands[n] for n in current])
        writer.finish()

    stage = tmp_path / 'staging'
    stage.mkdir()
    if empty_wire:
        with pytest.raises(ValueError, match='Missing real body samples in MCAP .*action:'):
            prepare_mcap(source, stage, 100, 'record', 'x1')
        return
    manifest = json.loads(prepare_mcap(source, stage, 100, 'record', 'x1').read_text())
    assert manifest['robot_type'] == robot
    assert manifest['robot_api_info'] == info
    assert manifest['joint_names'] == manifest['action_joint_names'] == names
    assert manifest['joint_units']['action'] == info['recording']['body']['units']
    assert manifest['source_topics']['action'] == (published if robot == 'x1' else '/action/joint_states')
    rows = manifest['episodes'][0]
    assert manifest['joint_max_age_ns'] == (30_000_000 if timing == 'current' else 200_000_000)
    assert len(rows) == 21
    assert rows[5]['values'][key] == rows[0]['values'][key]
    assert rows[5]['observation.camera_time_ns'] == [1_000_000_000]
    assert all('observation.camera_valid' not in row for row in rows)
    assert all(rows[3]['state_valid'])
    assert all(rows[4]['state_valid']) == (timing != 'current')
    assert rows[3]['action_valid'] == [not empty_wire] * len(names)
    assert rows[4]['action_valid'] == [(not empty_wire and timing != 'current')] * len(names)
    row = rows[10]
    assert row['values']['action'] == [0.] + [None] * (len(names)-2) + [(len(names)-1)/10]
    assert row['action_valid'] == [True] + [False] * (len(names)-2) + [True]
    assert row['values']['observation.state'] == [1. + float(j)/10 for j in range(len(names))]
    assert row['state_valid'] == [False] + [True] * (len(names)-1)


@pytest.mark.parametrize('second_camera', ['late', 'missing'])
def test_ordinary_selected_cameras_require_real_first_frame(tmp_path, second_camera):
    import json
    from pathlib import Path
    import cv2
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image, JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.robot.robot_api import RobotApiProfile

    topics = ['/cameras/front/color', '/cameras/wrist/color']
    profile = RobotApiProfile(Path(__file__).resolve().parents[1]/'adapters/robots/HC_REALMAN')
    info = profile.describe_servo_j({'subscriptions': [
        {'topic': t, 'type': 'sensor_msgs/msg/Image', 'outputs': ['record']} for t in topics]})
    names = info['recording']['body']['model_names']
    origin = 1_000_000_000
    source = tmp_path/'camera.mcap'
    with source.open('wb') as f:
        w = Writer(f)
        w.start(profile='ros2')
        w.add_metadata('hc_teleop.session', {'profile_id':'HC_REALMAN', 'robot_api_info':json.dumps(info)})
        schema = w.register_schema('sensor_msgs/msg/JointState','ros2msg',b'')
        for t in ['/observation/joint_states','/action/joint_states']:
            ch = w.register_channel(t,'cdr',schema)
            for off in [0,200_000_000]:
                stamp = origin+off
                msg = JointState(name=names,position=[.5]*len(names))
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp,10**9)
                w.add_message(ch,stamp,serialize_message(msg),stamp)
        schema = w.register_schema('sensor_msgs/msg/Image','ros2msg',b'')
        for i,t in enumerate(topics):
            ch = w.register_channel(t,'cdr',schema)
            if i == 1 and second_camera == 'missing':
                continue
            stamp = origin+[0,55_000_000][i]
            img = Image(height=4,width=4,encoding='rgb8',step=12,data=bytes([70+i]*48))
            img.header.stamp.sec, img.header.stamp.nanosec = divmod(stamp,10**9)
            w.add_message(ch,stamp,serialize_message(img),stamp)
        w.finish()
    stage = tmp_path/'stage'
    stage.mkdir()
    if second_camera == 'missing':
        with pytest.raises(ValueError, match='Missing selected camera samples.*cameras/wrist/color'):
            prepare_mcap(source,stage,100,'camera','HC_REALMAN')
        return
    manifest = json.loads(prepare_mcap(source,stage,100,'camera','HC_REALMAN').read_text())
    audit = manifest['sync_audit']
    assert audit['startup_skipped_frames'] == audit['camera_startup_skipped_frames'] == 6
    assert audit['body_startup_skipped_frames'] == 0 and audit['first_retained_grid_ns'] == origin+60_000_000
    rows = manifest['episodes'][0]
    assert len(rows) == 15 and not list(stage.rglob('missing.png'))
    assert all(r['observation.camera_time_ns'] == [origin,origin+55_000_000] for r in rows)
    for i,camera in enumerate(info['recording']['cameras']):
        assert all((cv2.imread(r['values'][camera['feature']]) == 70+i).all() for r in rows)


@pytest.mark.parametrize('case', ['ready', 'missing_state', 'partial_state', 'hand_only', 'partial_action'])
def test_native_export_requires_observed_body_sources(tmp_path, case):
    import json
    from pathlib import Path
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.robot.robot_api import RobotApiProfile

    robot = 'HC_REALMAN'
    info = RobotApiProfile(Path(__file__).resolve().parents[1]/'adapters/robots'/robot).describe_servo_j()
    names = info['recording']['body']['model_names']
    public = info['recording']['body']['joint_names']
    source = tmp_path/'body.mcap'
    base = 1_000_000_000
    with source.open('wb') as f:
        w = Writer(f)
        w.start(profile='ros2')
        w.add_metadata('hc_teleop.session', {'profile_id':robot, 'robot_api_info':json.dumps(info)})
        schema = w.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        def channel(topic):
            return w.register_channel(topic, 'cdr', schema)
        state = channel('/observation/joint_states')
        wire = channel('/action/joint_states')
        reports = channel(info['endpoints']['commanded_joint_states'])
        def emit(ch, ms, axes, values):
            stamp = base + ms*1_000_000
            msg = JointState(name=list(axes), position=list(values))
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            w.add_message(ch,stamp,serialize_message(msg),stamp)
        emit(wire, 0, names, [9.] * len(names))
        emit(reports, 0, ['left_grip'], [1.])
        if case != 'hand_only':
            emit(reports, 10, public[:-1], [0.]*(len(public)-1))
            if case != 'partial_action':
                emit(reports, 70, public[-1:], [.5])
        if case != 'missing_state':
            emit(state, 0, names[:-1], [.2]*(len(names)-1))
            if case != 'partial_state':
                emit(state, 100, names[-1:], [.4])
        emit(wire, 160, names, [9.] * len(names))
        w.finish()
    stage = tmp_path/'stage'
    stage.mkdir()
    if case != 'ready':
        role = 'action' if case in ('hand_only', 'partial_action') else 'observation.state'
        with pytest.raises(ValueError, match='Missing real body samples in MCAP') as err:
            prepare_mcap(source, stage, 100, 'test', robot)
        assert role in str(err.value) and names[-1] in str(err.value)
        return
    m = json.loads(prepare_mcap(source, stage, 100, 'test', robot).read_text())
    rows = m['episodes'][0]
    assert [r['observation.timestamp_ns'][0] for r in rows] == [base+i*10**7 for i in range(10,17)]
    assert m['sync_audit']['body_startup_skipped_frames'] == 10
    assert m['sync_audit']['first_retained_grid_ns'] == base+100_000_000
    assert m['sync_audit']['candidate_frames'] == 17 and m['sync_audit']['retained_frames'] == 7
    assert rows[0]['values']['action'] == [None]*(len(names)-1)+[.5]
    assert rows[0]['values']['observation.state'] == [.2]*(len(names)-1)+[.4]
    assert rows[-1]['values']['action'] == [None] * len(names)
    assert rows[0]['action_valid'] == [False]*(len(names)-1)+[True]
    assert not any(rows[-1]['action_valid'])
    assert rows[-1]['action.source_time_ns'] == [base+10**7]*(len(names)-1)+[base+70_000_000]

    # Read back the official float32 action feature and both metadata stores.
    import os
    import subprocess
    from middleware.core.recording.lerobot_export import ROOT, writer_python
    python = writer_python()
    if not python.is_file():
        pytest.skip('official LeRobot writer unavailable')
    script = """
import json, sys
from pathlib import Path
import numpy as np
import pyarrow.parquet as pq
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from middleware.core.recording.lerobot_export import write_dataset
stage = Path(sys.argv[1])
out = stage/'official'
def strict_constant(value):
    raise AssertionError(f'Non-finite embedded JSON: {value}')
def strict_json(path):
    return json.loads(path.read_text(), parse_constant=strict_constant)
strict_json(stage/'manifest.json')
write_dataset(stage/'manifest.json', out)
table = pq.read_table(next((out/'data').rglob('*.parquet')))
actions = np.asarray(table['action'].to_pylist())
valid = np.asarray(table['action.valid'].to_pylist())
assert np.array_equal(np.isnan(actions), ~valid) and actions[0,-1] == .5
assert np.isfinite(np.asarray(table['observation.state'].to_pylist())).all()
assert table['action.source_time_ns'][-1].as_py() == [1_010_000_000]*(actions.shape[1]-1)+[1_070_000_000]
stats = strict_json(out/'meta/stats.json')['action']
assert stats['mean'][-1] == stats['min'][-1] == stats['max'][-1] == .5
assert stats['std'][0] == 1 and stats['mean'][0] == 0
episodes = pq.read_table(next((out/'meta/episodes').rglob('*.parquet')))
assert episodes['stats/action/mean'][0].as_py() == stats['mean']
sync = strict_json(out/'meta/teleop_sync.json')
assert sum(sync['body_action_valid_counts'].values()) == valid.sum()
dataset = LeRobotDataset('local/official',root=out,video_backend='pyav')
assert np.isnan(dataset[-1]['action'].numpy()).all()
"""
    env = {k:v for k,v in os.environ.items() if k not in ('PYTHONHOME','PYTHONPATH')}
    result = subprocess.run([str(python), '-c', script, str(stage)], cwd=ROOT, env=env,
                            capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('captured_policy', [False, True])
def test_delayed_and_invalid_joint_headers_in_ordinary_capture(tmp_path, captured_policy):
    import json
    from pathlib import Path
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.robot.robot_api import RobotApiProfile

    info = RobotApiProfile(Path(__file__).resolve().parents[1] / 'adapters/robots/HC_REALMAN').describe_servo_j()
    timing = info['recording']['timing']
    if captured_policy:
        assert timing['joint_timestamp_policy'] == 'positive_header_or_receipt_if_unstamped'
    else:
        timing.pop('joint_timestamp_policy', None)
    names = info['recording']['body']['model_names']
    source = tmp_path / 'backlogged.mcap'
    base = 5_000_000_000
    samples = [
        (0, base - 2_500_000_000), (10, base + 10_000_000), (50, base - 3_000_000_000),
        (100, base + 130_000_000),
        (150, -1), (200, 0), (250, base + 270_000_000), (300, base + 300_000_000),
    ]
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', {'profile_id': 'HC_REALMAN', 'robot_api_info': json.dumps(info)})
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        channels = [writer.register_channel(topic, 'cdr', schema) for topic in
                    ('/observation/joint_states', '/action/joint_states')]
        for offset_ms, stamp in samples:
            msg = JointState(name=names, position=[float(offset_ms)] * len(names))
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            raw = serialize_message(msg)
            received = base + offset_ms * 1_000_000
            for channel in channels:
                writer.add_message(channel, received, raw, received)
        writer.finish()

    staging = tmp_path / 'staging'
    staging.mkdir()
    manifest = json.loads(prepare_mcap(source, staging, 100, 'backlog', 'HC_REALMAN').read_text())
    rows = manifest['episodes'][0]
    for key, times in [('state_valid', 'observation.state_time_ns'), ('action_valid', 'action.source_time_ns')]:
        assert rows[0][key] == [not captured_policy] * len(names)
        assert rows[0][times] == [base - 2_500_000_000 if captured_policy else base] * len(names)
        for index in (5, 10, 15):
            assert rows[index][key] == [not captured_policy] * len(names)
            stamp = base + (1 if captured_policy else index) * 10_000_000
            assert rows[index][times] == [stamp] * len(names)
        for index in (20, 27, 30):
            assert all(rows[index][key])
            assert rows[index][times] == [base + index * 10_000_000] * len(names)
        assert not any(rows[25][key])  # The +20 ms lead is allowed, yet lies after this grid point.


@pytest.mark.parametrize('robot', ['x1', 'openarmx', 'HC_REALMAN'])
@pytest.mark.parametrize('public', [False, True])
def test_record_optional_binary_grips_from_captured_evidence(tmp_path, robot, public):
    import json
    from pathlib import Path
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.robot.robot_api import RobotApiProfile

    source = tmp_path / 'grips.mcap'
    profile = RobotApiProfile(Path(__file__).resolve().parents[1] / 'adapters/robots' / robot)
    info = profile.describe_servo_j()
    # This fixture predates the sampled grip-state contract.
    info['endpoints'].pop('grip_targets', None)
    left, right = (info['groups'][side+'_hand'] for side in ('left','right'))
    names = info['recording']['body']['model_names']
    public_names = info['recording']['body']['joint_names']
    with source.open('wb') as f:
        writer = Writer(f); writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', {'profile_id':robot, 'robot_api_info':json.dumps(info)})
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        # Unselected channels stay in the source archive. They must not add
        # training features or require an expensive image decode.
        for topic, msg_type in (('/observation/headset/pose','geometry_msgs/msg/PoseStamped'),
                                ('/observation/cameras/undeclared/compressed','sensor_msgs/msg/CompressedImage')):
            aux_schema = writer.register_schema(msg_type, 'ros2msg', b'')
            aux = writer.register_channel(topic, 'cdr', aux_schema)
            writer.add_message(aux,1_000_000_000,b'unneeded',1_000_000_000)
        channels = {}
        for idx in range(2):
            stamp = 1_000_000_000 + idx * 100_000_000
            def add(topic, axes, q):
                if topic not in channels:
                    channels[topic] = writer.register_channel(topic, 'cdr', schema)
                msg = JointState(name=list(axes), position=[float(v) for v in q])
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp,10**9)
                writer.add_message(channels[topic],stamp,serialize_message(msg),stamp)
            # Body backend sometimes measures OpenArmX's finger in this same message.
            axes, positions = list(names), [0.]*len(names)
            lc, rc = left['grip_calibration'], right['grip_calibration']
            raw = [lc['opened'], lc['closed']][idx]
            if left['native_state_topic']=='/observation/joint_states':
                axes.extend(lc['native_names']); positions.extend(raw)
            else:
                add(left['native_state_topic'],lc['native_names'],raw)
            add('/observation/joint_states', axes, positions)
            add('/action/joint_states', names, [9.]*len(names))
            # Both hand actions change; only left has a measurement. Public bits
            # intentionally conflict with native calibration to test source choice.
            for side, spec in [('left', left), ('right', right)]:
                cal = spec['grip_calibration']
                bit = idx if side=='left' else 1-idx
                q = list(cal['closed'] if bit else cal['opened'])
                n = list(cal['native_names'])
                if cal['marker']:
                    q = list(cal['opened']) + [bit]
                    n.append(cal['marker'])
                add(spec['native_command_topic'], n, q)
            if public:
                add(info['endpoints']['commanded_joint_states'], ['right_grip','left_grip'], [idx,1-idx])
                add(left['joint_states'], ['left_grip'], [1-idx])
                if idx:
                    add(info['endpoints']['commanded_joint_states'], public_names, [0.] * (len(public_names)-1) + [.27])
        writer.finish()
    dest=tmp_path/'stage'; dest.mkdir()
    manifest=json.loads(prepare_mcap(source,dest,10,'demo',robot, record_hands='both').read_text())
    assert manifest['joint_names']==manifest['action_joint_names']==names+['left_grip','right_grip']
    assert manifest['joint_units']['action'][-2:]==manifest['joint_units']['observation.state'][-2:]==['1','1']
    assert manifest['live_source_keys'] == ['action','observation.state']
    assert not manifest['dimensions'] and not manifest['numeric_names']
    rows=manifest['episodes'][0]
    assert len(rows) == (1 if public else 2)
    assert manifest['sync_audit']['body_startup_skipped_frames'] == int(public)
    assert manifest['sync_audit']['first_retained_grid_ns'] == 1_000_000_000 + int(public)*100_000_000
    for i,row in enumerate(rows, start=int(public)):
        assert not {'source_available','source_valid','source_times','source_age','grid_time'} & row.keys()
        assert row['observation.source_timestamp_ns'] == [1_000_000_000+i*100_000_000]*2
        leftbit = 1-i if public else i
        assert row['values']['observation.state'][-2:]==[leftbit,0.]
        assert row['state_valid'][-2:]==[True,False]
        assert row['values']['action'][-2:]==[leftbit,1-leftbit]
        assert row['action_valid'][-2:]==[True,True]
        assert row['observation.state_time_ns'][-2:]==[1_000_000_000+i*100_000_000,-1]
        assert row['action.source_time_ns'][-2:]==[1_000_000_000+i*100_000_000]*2
    if public:
        assert all(rows[0]['action_valid'][:-2])
        assert rows[0]['values']['action'][:-2] == [0.] * (len(public_names)-1) + [.27]
    if robot == 'x1' and public:
        from middleware.core.recording.lerobot_export import ROOT, writer_python
        import os, subprocess
        executable = writer_python()
        if executable.is_file():
            script = '''
from pathlib import Path
import sys, json
import pyarrow as pa, pyarrow.parquet as pq
from middleware.core.recording.lerobot_export import write_dataset
manifest = Path(sys.argv[1]); output = manifest.parent / 'official'
write_dataset(manifest, output)
features = json.loads((output/'meta/info.json').read_text())['features']
assert set(features) == {'action','observation.state','action.valid','observation.state_valid',
    'action.source_time_ns','observation.state_time_ns','observation.timestamp_ns','observation.source_timestamp_ns',
    'timestamp','frame_index','episode_index','task_index','index'}
assert features['action']['hc.hand_semantics'] == {'left_hand':'binary_grasp','right_hand':'binary_grasp'}
assert features['observation.timestamp_ns']['names'] == ['ros_epoch']
assert features['observation.source_timestamp_ns']['names'] == ['action','observation.state']
data = pq.read_schema(next((output/'data').rglob('*.parquet')))
stats = pq.read_schema(next((output/'meta/episodes').rglob('*.parquet')))
assert data.field('action.source_time_ns').type.value_type == pa.int64()
assert data.field('action.valid').type.value_type == pa.bool_()
assert stats.field('stats/action.valid/min').type.value_type == pa.float64()
assert stats.field('stats/action.source_time_ns/max').type.value_type == pa.float64()
assert stats.field('stats/action.source_time_ns/count').type.value_type == pa.int64()
'''
            env = {key: value for key,value in os.environ.items() if key not in ('PYTHONPATH','PYTHONHOME')}
            result = subprocess.run([str(executable), '-c', script, str(dest/'manifest.json')], cwd=ROOT,
                                    env=env, capture_output=True, text=True, timeout=180)
            assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('robot', ['x1', 'HC_REALMAN', 'openarmx'])
@pytest.mark.parametrize('capture', ['ordinary', 'correction', 'session'])
def test_raw_grip_sample_drives_offline_schema_and_causal_frames(tmp_path, robot, capture):
    import json
    from pathlib import Path
    from mcap.writer import Writer
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from middleware.core.recording.lerobot_export import prepare_mcap
    from middleware.core.robot.robot_api import GRIP_TARGETS, RobotApiProfile

    profile = RobotApiProfile(Path(__file__).resolve().parents[1]/'adapters/robots'/robot)
    info = profile.describe_servo_j()
    info['endpoints']['grip_targets'] = GRIP_TARGETS
    extra_tool = robot == 'HC_REALMAN' and capture == 'ordinary'
    if extra_tool:
        info['groups']['tool_hand'] = dict(info['groups']['left_hand'], joint_names=['tool_grip'])
        info['recording']['hands'].insert(0, 'tool_hand')
    body = info['recording']['body']['model_names']
    origin = 2_000_000_000
    source = tmp_path/'grip-samples.mcap'
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', dict(profile_id=robot, robot_api_info=json.dumps(info)))
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        channels = {}
        def emit(topic, stamp, names, values, delay=0):
            if topic not in channels:
                channels[topic] = writer.register_channel(topic, 'cdr', schema)
            msg = JointState(name=names, position=values)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            writer.add_message(channels[topic], stamp+delay, serialize_message(msg), stamp)
        for frame in range(6 if capture == 'ordinary' else 4):
            stamp = origin + frame*100_000_000
            emit('/observation/joint_states', stamp, body, [0.] * len(body))
            emit('/action/joint_states', stamp, body, [0.] * len(body))
            emit(info['endpoints']['hand_joint_states'], stamp, ['left_grip'], [1.])
        # Held action, unlike state, is known on the first tick. A later complete
        # snapshot omits the hand entirely. Conflicting measured data never fills it.
        first_fields = ['tool_grip.action', 'left_grip.action'] if extra_tool else ['left_grip.action']
        emit(GRIP_TARGETS, origin, first_fields, [1.]*len(first_fields), 1_000_000)
        emit(GRIP_TARGETS, origin + 100_000_000, ['left_grip.state','left_grip.action'], [1.,0.], 1_000_000)
        emit(GRIP_TARGETS, origin + 200_000_000, [], [])
        if capture == 'ordinary':
            emit(GRIP_TARGETS, origin + 300_000_000,
                 ['left_grip.state','left_grip.action','right_grip.state','right_grip.action'], [1.,0.,0.,.7])
            emit(GRIP_TARGETS, origin + 490_000_000, ['left_grip.action','right_grip.action'], [1.,1.])
            emit(GRIP_TARGETS, origin + 500_000_000,
                 ['left_grip.action','left_grip.action','right_grip.action'], [0.,1.,0.])
        writer.finish()
    if capture != 'ordinary':
        source.with_suffix('.'+capture+'.json').write_text(json.dumps({
            'start_ns': origin, 'end_ns': origin + 300_000_001, 'quality': {'first_action_ns': origin}}))
    stage = tmp_path/'stage'
    stage.mkdir()
    result = json.loads(prepare_mcap(source, stage, 10, 'test', robot).read_text())
    if extra_tool:
        assert result['joint_names'][-3:] == ['tool_grip','left_grip','right_grip']
        tool = json.loads(prepare_mcap(source, stage, 10, 'test', robot, record_hands='tool_hand').read_text())
        assert tool['joint_names'] == body + ['tool_grip']
        assert tool['episodes'][0][0]['values']['action'][-1] == 1.
        with pytest.raises(ValueError, match='not configured'):
            prepare_mcap(source, stage, 10, 'test', robot, record_hands='absent_hand')
    assert result['grip_contract_version'] == 1
    assert result['joint_names'][-2:] == ['left_grip','right_grip']
    rows = result['episodes'][0]
    if capture != 'ordinary':
        assert len(rows) == 4
        assert [r['values']['action'][-2] for r in rows] == [1.,0.,0.,0.]
        assert [r['values']['observation.state'][-2] for r in rows] == [0.,1.,0.,0.]
        assert [r['action.source_time_ns'][-2:] for r in rows] == [
            [origin,-1], [origin+100_000_000,-1], [-1,-1], [-1,-1]]
        return
    assert len(rows) == 6
    assert [r['values']['action'][-2:] for r in rows] == [
        [1., None], [0., None], [None, None], [0., None], [None, None], [None, 0.]]
    assert [r['values']['observation.state'][-2:] for r in rows] == [
        [None, None], [1., None], [None, None], [1., 0.], [None, None], [None, None]]
    for row in rows:
        for feature, mask in (('action','action_valid'), ('observation.state','state_valid')):
            assert row[mask][-2:] == [v is not None for v in row['values'][feature][-2:]]
    assert [r['action.source_time_ns'][-2:] for r in rows] == [
        [origin,-1], [origin+100_000_000,-1], [origin+100_000_000,-1],
        [origin+300_000_000,-1], [origin+300_000_000,-1], [origin+490_000_000,origin+500_000_000]]
    if extra_tool:
        # The official writer handles entirely absent grip state axes as well as
        # the finite subset of mixed-validity state and action axes.
        import os
        import subprocess
        from middleware.core.recording.lerobot_export import ROOT, writer_python
        executable = writer_python()
        if not executable.is_file():
            pytest.skip('official LeRobot writer unavailable')
        manifest_path = stage/'logical.json'
        manifest_path.write_text(json.dumps(result, allow_nan=False))
        script = """
import json, sys
from pathlib import Path
import numpy as np
import pyarrow.parquet as pq
from middleware.core.recording.lerobot_export import write_dataset
manifest = Path(sys.argv[1])
out = manifest.parent/'official'
write_dataset(manifest, out)
table = pq.read_table(next((out/'data').rglob('*.parquet')))
def reject_bad(v):
    raise ValueError(v)
stats = json.loads((out/'meta/stats.json').read_text(), parse_constant=reject_bad)
sync = json.loads((out/'meta/teleop_sync.json').read_text(), parse_constant=reject_bad)
es = pq.read_table(next((out/'meta/episodes').rglob('*.parquet')))
for key,mask in [('action','action.valid'), ('observation.state','observation.state_valid')]:
    a = np.asarray(table[key].to_pylist())[:,-3:]
    valid = np.asarray(table[mask].to_pylist())[:,-3:]
    assert np.array_equal(np.isnan(a), ~valid)
    counts = sync['logical_grip_valid_counts'][key]
    assert [counts[name] for name in ['tool_grip','left_grip','right_grip']] == valid.sum(axis=0).tolist()
    for i in range(3):
        col = a[valid[:,i],i]
        assert np.isclose(stats[key]['mean'][i-3], col.mean() if len(col) else 0.)
        if not len(col):
            assert stats[key]['std'][i-3] == 1.
    assert stats[key]['mean'] == es['stats/'+key+'/mean'][0].as_py()
assert sync['logical_grip_valid_counts']['observation.state']['tool_grip'] == 0
"""
        env = {k:v for k,v in os.environ.items() if k not in ('PYTHONPATH','PYTHONHOME')}
        r = subprocess.run([str(executable), '-c', script, str(manifest_path)], cwd=ROOT, env=env,
                           capture_output=True, text=True, timeout=120)
        assert r.returncode == 0, r.stderr


def test_custom_grip_selection_roundtrip_and_profile_validation(tmp_path):
    from middleware.core.recording.recording_grips import hand_selection, hand_selection_label
    from middleware.core.recording.topic_recorder import TopicRecorder
    groups = ['tool_hand', 'tail_hand']
    recorder = TopicRecorder(dict(directory=str(tmp_path), record_hands=groups), tmp_path)
    try:
        assert recorder.record_hands == 'tool_hand,tail_hand'
        assert hand_selection(recorder.record_hands) == ('tool', 'tail')
        assert hand_selection_label(hand_selection('both')) == 'both'
        with pytest.raises(ValueError, match='Duplicate'):
            hand_selection('tool_hand,tool_hand')
    finally:
        recorder.shutdown()
