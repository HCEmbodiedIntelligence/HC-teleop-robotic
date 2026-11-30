"""Original dual-arm MCAP coverage; no resampling or filling of absent source data."""
import hashlib
import json
import struct

import pytest
from mcap.writer import Writer

from middleware.core.recording.recording_cdr import position_label
from tools.diagnostics.check_mcap_quality import inspect_mcap

BASE = 1794000000000000000
MS = 1000000
STATE = '/observation/joint_states'
ACTION = '/action/joint_states'
LAYOUT = {
    'recording': {'body': {'joint_names': ['left_joint_1','right_joint_1'],
                           'model_names': ['left_joint1','right_joint1']}},
    'groups': {'left_arm':{'joint_names':['left_joint_1']},'right_arm':{'joint_names':['right_joint_1']}},
}


def capture(path, stamps, *, omit_action=False, partial_at=None, nan_at=None):
    with path.open('wb') as stream:
        w = Writer(stream)
        w.start(profile='ros2')
        sc = w.register_schema('sensor_msgs/msg/JointState','ros2msg',b'')
        w.add_metadata('hc_teleop.session', {'robot_api_info':json.dumps(LAYOUT)})
        for name, times in ((STATE, range(0,101,10)),(ACTION, stamps)):
            if name == ACTION and omit_action:
                continue
            ch = w.register_channel(name,'cdr',sc)
            for ms in times:
                ns = BASE + ms*MS
                prefix = b'\x00\x01\x00\x00' + struct.pack('<iII', *divmod(ns,10**9),1)+b'\x00'
                missing = name == ACTION and ms == partial_at
                names = ['left_joint1'] if missing else ['right_joint1','left_joint1']
                values = [2.] if missing else [1.,2.]
                if name == ACTION and ms == nan_at:
                    values[0]=float('nan')
                w.add_message(ch,ns,position_label(prefix,names,values),ns)
        w.finish()


def check(path):
    before=hashlib.sha256(path.read_bytes()).hexdigest()
    report=inspect_mcap(path,require_body=True,body_fps=30,max_gap_samples=8)
    assert hashlib.sha256(path.read_bytes()).hexdigest()==before
    return report,report['required_body']['topics'][ACTION]


def test_repeated_finite_positions_and_exactly_30_ms_are_valid(tmp_path):
    path=tmp_path/'same.mcap'
    capture(path,[0,30,60,90,100])
    report,action=check(path)
    assert report['result']!='FAIL'
    assert action['source_gap_count']==action['invalid_grid_count']==0


def test_31ms_message_gap_and_stale_grid_are_distinct(tmp_path):
    path=tmp_path/'gap.mcap'
    capture(path,[0,1,32,42,52,62,72,82,92,100])
    report,action=check(path)
    assert report['result']=='FAIL'
    assert action['source_gap_count']==1
    assert action['invalid_grid_count']==0
    assert action['source_gap_examples'][0]==dict(before_ns=BASE+MS,after_ns=BASE+32*MS,gap_ns=31*MS)


def test_real_missing_msgs_locate_stale_grid(tmp_path):
    path=tmp_path/'no_source.mcap'
    capture(path,[0,10,70,80,90,100])
    _,action=check(path)
    assert action['source_gap_count']==1
    assert action['invalid_grid_count']==1
    assert action['invalid_grid_examples'][0]['grid_ns']==BASE+66666667
    assert action['invalid_grid_examples'][0]['source_ns']==BASE+10*MS


@pytest.mark.parametrize('flag',['partial_at','nan_at'])
def test_partial_axes_located(tmp_path,flag):
    path=tmp_path/'partial.mcap'
    capture(path,range(0,101,10),**{flag:30})
    _,action=check(path)
    assert action['invalid_source_messages']==1
    assert action['invalid_source_examples'][0]['axes']==('right_joint_1',)
    assert action['invalid_grid_examples'][0]['grid_ns']==BASE+33333333


@pytest.mark.parametrize('omit',[False,True])
def test_unregistered_or_empty_action_channel(tmp_path,omit):
    path=tmp_path/'missing.mcap'
    capture(path,[],omit_action=omit)
    report,action=check(path)
    assert report['result']=='FAIL'
    assert action['source_messages']==0
    assert action['invalid_grid_count']==4
    assert action['invalid_grid_examples'][0]['reason']=='no_prior_message'


PUBLISHED = '/status/motion/commanded_joint_states'
LEFT, RIGHT = LAYOUT['recording']['body']['joint_names']


def motion_capture(path, commands, *, declared_topic=PUBLISHED):
    profile = json.loads(json.dumps(LAYOUT))
    profile['recording'].update(
        state={'name_domain': 'public_name'},
        commanded_state={'topic': declared_topic, 'position_layout': 'finite_named_subset'},
    )
    with path.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        schema = writer.register_schema('sensor_msgs/msg/JointState', 'ros2msg', b'')
        writer.add_metadata('hc_teleop.session', {
            'robot_api_schema': 'hc-robot-api/v1',
            'robot_api_info': json.dumps(profile),
        })
        for topic in (STATE, ACTION, PUBLISHED):
            channel = writer.register_channel(topic, 'cdr', schema)
            # A complete 100 Hz candidate stream must never hide a missing published target.
            rows = (commands if topic == PUBLISHED else
                    [(ms, [LEFT, RIGHT], [0., 0.]) for ms in range(0, 101, 10)])
            for ms, names, positions in rows:
                ns = BASE + ms * MS
                prefix = b'\x00\x01\x00\x00' + struct.pack('<iII', *divmod(ns, 10**9), 1) + b'\0'
                writer.add_message(channel, ns, position_label(prefix, names, positions), ns)
        writer.finish()


def motion_report(path, require_body=True):
    before = hashlib.sha256(path.read_bytes()).hexdigest()
    result = inspect_mcap(path, require_body=require_body, body_fps=30, max_gap_samples=8)
    assert hashlib.sha256(path.read_bytes()).hexdigest() == before
    return result


def test_candidate_cannot_replace_missing_published_target(tmp_path):
    path = tmp_path / 'only_candidate.mcap'
    motion_capture(path, [])
    report = motion_report(path)
    assert report['topics'][ACTION]['status'] == 'PASS'
    assert set(report['required_body']['topics']) == {STATE, PUBLISHED}
    action = report['required_body']['topics'][PUBLISHED]
    assert action['source_messages'] == 0
    assert action['missing_axes'] == [LEFT, RIGHT]
    assert action['invalid_grid_count'] == 4
    assert report['result'] == 'FAIL'


def test_declared_candidate_topic_rejected_as_published_target(tmp_path):
    path = tmp_path / 'bad_contract.mcap'
    motion_capture(path, [], declared_topic=ACTION)
    report = motion_report(path)
    assert report['result'] == 'FAIL'
    assert any('declared published command topic' in failure for failure in report['failures'])


def split_commands(right_times):
    rows = [(ms, [LEFT], [1.]) for ms in range(0, 101, 10)]
    rows.extend((ms, [RIGHT], [2.]) for ms in right_times)
    return sorted(rows, key=lambda row: row[0])


def test_same_tick_disjoint_arms_and_staggered_axis_updates(tmp_path):
    path = tmp_path / 'split.mcap'
    motion_capture(path, split_commands([0, 20, 45, 65, 90, 100]))
    for body in (False, True):
        report = motion_report(path, require_body=body)
        assert report['result'] != 'FAIL', report['failures']
        clocks = report['topics'][PUBLISHED]['clocks']
        assert clocks['log']['duplicates'] == clocks['header']['duplicates'] == 0
        if body:
            action = report['required_body']['topics'][PUBLISHED]
            assert action['result'] == 'PASS'
            assert action['source_messages'] == 17


def test_single_axis_gap_uncovered_even_when_other_arm_and_candidates_continue(tmp_path):
    path = tmp_path / 'stale.mcap'
    motion_capture(path, split_commands([0, 10, 70, 80, 90, 100]))
    report = motion_report(path)
    assert report['result'] == 'FAIL'
    action = report['required_body']['topics'][PUBLISHED]
    assert action['source_gap_count'] == action['invalid_grid_count'] == 1
    assert action['source_gap_examples'] == [
        dict(axis=RIGHT, before_ns=BASE + 10*MS, after_ns=BASE + 70*MS, gap_ns=60*MS)]
    assert action['invalid_grid_examples'] == [dict(
        grid_ns=BASE + 66666667, axes=[RIGHT],
        by_axis={RIGHT: dict(source_ns=BASE + 10*MS, reason='stale')})]


def test_axis_never_published(tmp_path):
    path = tmp_path / 'only_left.mcap'
    motion_capture(path, split_commands([]))
    report = motion_report(path)
    action = report['required_body']['topics'][PUBLISHED]
    assert report['result'] == 'FAIL'
    assert action['missing_axes'] == [RIGHT]
    assert action['invalid_grid_count'] == 4


def test_nonfinite_published_axis_keeps_sibling_finite(tmp_path):
    path = tmp_path / 'nonfinite.mcap'
    rows = [(ms, [RIGHT, LEFT], [float('nan') if ms == 30 else 2., 1.]) for ms in range(0, 101, 10)]
    motion_capture(path, rows)
    report = motion_report(path)
    assert report['result'] == 'FAIL'
    action = report['required_body']['topics'][PUBLISHED]
    assert action['invalid_source_messages'] == action['invalid_grid_count'] == 1
    assert action['invalid_source_examples'][0]['axes'] == (RIGHT,)
    assert action['invalid_grid_examples'][0]['axes'] == [RIGHT]
    assert action['invalid_grid_examples'][0]['grid_ns'] == BASE + 33333333


def test_duplicate_stamp_on_same_axis_still_fails(tmp_path):
    path = tmp_path / 'duplicate.mcap'
    motion_capture(path, split_commands([0, 20, 40, 40, 60, 80, 100]))
    for body in (False, True):
        report = motion_report(path, require_body=body)
        assert report['result'] == 'FAIL'
        clocks = report['topics'][PUBLISHED]['clocks']
        assert clocks['log']['duplicates'] == clocks['header']['duplicates'] == 1
        if body:
            assert report['required_body']['topics'][PUBLISHED]['duplicate_axis_stamps'] == 1
