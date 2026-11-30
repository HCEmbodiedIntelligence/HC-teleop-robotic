"""Verify logical binary targets against the original sampled command history."""
import json
import struct

import pytest
from mcap.writer import Writer

from middleware.core.recording.recording_cdr import position_label
from tools.diagnostics.check_mcap_quality import inspect_mcap

BASE = 1794000000000000000
TOPIC = '/robot/grasp_samples'
LAYOUT = {
    'recording': {'hands': ['tool'], 'grip_targets': {'topic': TOPIC}},
    'groups': {'tool': {'command_semantics': 'binary_grasp', 'joint_names':['pincer']},
               'unused': {'command_semantics':'binary_grasp','joint_names':['unused']}},
}


def inspect(path, samples):
    with path.open('wb') as fp:
        writer = Writer(fp)
        writer.start(profile='ros2')
        writer.add_metadata('hc_teleop.session', {'robot_api_info':json.dumps(LAYOUT)})
        schema = writer.register_schema('sensor_msgs/msg/JointState','ros2msg',b'')
        channel = writer.register_channel(TOPIC,'cdr',schema)
        for ms, action, state in samples:
            stamp = BASE + ms*1000000
            prefix = b'\x00\x01\x00\x00' + struct.pack('<iII', *divmod(stamp,10**9),1)+b'\x00'
            fields = {key:val for key,val in [('pincer.action',action),('pincer.state',state)] if val is not None}
            writer.add_message(channel,stamp,position_label(prefix,list(fields),list(fields.values())),stamp)
        writer.finish()
    result = inspect_mcap(path,require_logical_grips=True)
    return result['logical_grips'],result['logical_grips']['hands']['tool']


def test_warmup_is_receipted_and_transition_state_is_previous(tmp_path):
    result, hand = inspect(tmp_path/'ok.mcap',[(0,0,None),(10,0,0),(20,1,0),(30,1,1),(40,0,1),(50,0,0)])
    assert result['result']=='PASS'
    assert result['topic']==TOPIC and set(result['hands'])=={'tool'}
    assert hand['startup_action_without_previous_state_count']==1
    assert hand['startup_grid_count']==1
    assert hand['action_transition_count']==2
    assert hand['invalid_grid_count']==0


@pytest.mark.parametrize(('action','state','reason'),[
    (None,None,'missing_action'),(1,None,'missing_state'),(1,1,'state_differs_from_previous_action'),
    (0.5,0,'nonbinary_action'),(0,float('nan'),'nonbinary_state')])
def test_invalid_fields_are_not_backfilled(tmp_path,action,state,reason):
    result,hand=inspect(tmp_path/'bad.mcap',[(0,0,0),(10,0,0),(20,0,0),(30,action,state),(40,1,0)])
    assert result['result']=='FAIL'
    assert hand['invalid_source_examples'][0]['reason']==reason
    assert hand['invalid_grid_examples'][0]['source_ns']==BASE+30000000
    assert hand['invalid_grid_examples'][0]['reason']==reason


def test_stale_grip_group_is_not_backfilled(tmp_path):
    result,hand=inspect(tmp_path/'gap.mcap',[(0,0,0),(10,0,0),(80,1,0),(90,1,1)])
    assert result['source_gap_count']==1
    assert hand['invalid_grid_count']==1
    assert hand['invalid_grid_examples'][0]['reason']=='stale'
