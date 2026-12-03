"""Verify the recording mirror at the actual v23 publication gate, without hardware."""
from pathlib import Path
from unittest.mock import Mock, patch
import shutil

import yaml

import pytest

pytest.importorskip('humanoid_motion_server.servo_j')
from middleware.core.control.servo_j import ProfileServoJ
from middleware.core.control.motion_grips import MotionGripPublication, MotionGrips
from test_legacy_control import Rig, RosBridge, message


def make_adapter(rig, profile=None):
    rig.bridge._ownership_callback_group = None
    node = Mock()
    node.create_publisher.side_effect = lambda *args, **kwargs: Mock()
    profile = profile or Path(__file__).resolve().parents[1]/'adapters/robots/HC_REALMAN'
    adapter = ProfileServoJ(node, rig.boundary, profile, node)
    rig.boundary.servo_j = adapter
    return adapter


def test_v23_command_mirror_keeps_the_origin_group_and_requires_a_successful_send():
    with patch.object(RosBridge, 'COMMAND_CHANNELS', RosBridge.COMMAND_CHANNELS + ('left_arm', 'right_arm')):
        rig = Rig('HC_REALMAN')
    adapter = make_adapter(rig)
    mirror = adapter.recording.publishers['whole_body']
    joint = adapter.api.servo_j_public['left_joint_1']
    model = joint['model_name']
    q = (rig.boundary.positions[model] - joint['offset']) / joint['scale']
    # Sending one left joint via whole_body must retain its original command group.
    request = message({'left_joint_1': q})
    request.velocity = [.125]
    adapter.command('whole_body', request)
    recorded = mirror.publish.call_args.args[0]
    assert recorded.name == ['left_joint_1']
    assert list(recorded.position) == [q]
    assert list(recorded.velocity) == [.125]
    assert recorded.header.stamp == request.header.stamp
    adapter.recording.publishers['left_arm'].publish.assert_not_called()
    assert sum(t == '/action/joint_states' for t, msg in rig.wire) == 1
    rig.bridge._command_output_enabled = False
    adapter.command('whole_body', message({'left_joint_1': q}))
    assert mirror.publish.call_count == 1


def test_binary_grip_publishes_only_accepted_decisions():
    rig = Rig('HC_REALMAN')
    adapter = make_adapter(rig)
    mirror = adapter.recording.publishers['left_hand']
    grip = adapter.api.binary_grips['left_hand']
    request = message({grip.name: 1.})
    adapter.command('left_hand', request)
    target = mirror.publish.call_args.args[0]
    assert target.name == [grip.name] and list(target.position) == [1.]
    adapter.grip_sampler.targets.sample()
    adapter.grip_sampler.targets.sample()
    assert mirror.publish.call_count == 1
    adapter.command('left_hand', message({grip.name: .25}))
    assert mirror.publish.call_count == 1

    publisher = Mock()
    motion = MotionGrips.__new__(MotionGrips)
    motion.recording = Mock()
    command = MotionGripPublication('left_hand', publisher, request, (grip.name, 0.))
    motion.record_selected(command)
    group, mirrored = motion.recording.publish.call_args.args
    assert group == 'left_hand' and mirrored.name == [grip.name] and list(mirrored.position) == [0.]
    publisher.publish.assert_not_called()


def test_native_hand_mapping_enables_public_states_by_default_and_respects_opt_out(tmp_path):
    from middleware.core.robot.robot_api import RobotApiProfile

    profile = tmp_path/'custom'
    shutil.copytree(Path(__file__).resolve().parents[1]/'adapters/robots/HC_REALMAN', profile)
    teleop = profile/'arm_teleop.yaml'
    config = yaml.safe_load(teleop.read_text())
    del config['grippers']['logical_grip_targets']
    teleop.write_text(yaml.safe_dump(config))
    api = RobotApiProfile(profile)
    for describe in (api.describe_servo_j, api.describe_motion):
        info = describe()
        assert info['endpoints']['grip_states'] == '/status/motion/grip_states'
        for side in ('left', 'right'):
            group = info['groups'][side+'_hand']
            assert group['logical_state_topic'] == '/status/motion/grip_states'
            assert group['logical_state_semantics'] == 'previous_sample_command_target'
            assert group['joint_states'] != group['logical_state_topic']
        assert set(info['recording']['grip_states']['joint_names']) == {'left_grip','right_grip'}
    config['grippers']['logical_grip_targets'] = False
    teleop.write_text(yaml.safe_dump(config))
    for describe in (RobotApiProfile(profile).describe_servo_j, RobotApiProfile(profile).describe_motion):
        assert 'grip_states' not in describe()['endpoints']


def test_two_remapped_multifinger_grips_keep_public_binary_commands_and_previous_state(tmp_path):
    from builtin_interfaces.msg import Time

    profile = tmp_path/'replacement_hands'
    shutil.copytree(Path(__file__).resolve().parents[1]/'adapters/robots/HC_REALMAN', profile)
    teleop = profile/'arm_teleop.yaml'
    config = yaml.safe_load(teleop.read_text())
    del config['grippers']['logical_grip_targets']
    native = {
        'left': (['jaw_A', 'linkage_B'], [0.83, 0.12], [0.13, 0.76]),
        'right': (['axis_C', 'latch_D'], [0.21, 0.89], [0.81, 0.17]),
    }
    for side, (names, opened, closed) in native.items():
        hand = config['grippers'][side]
        hand.update(finger_joint_names=names, feedback_joint_names=names, finger_open=opened,
                    finger_closed=closed, finger_topic='/replacement/'+side)
    teleop.write_text(yaml.safe_dump(config))

    rig = Rig(profile)
    rig.control.disable()
    rig.feed()
    rig.bridge.set_control_source('motion')
    rig.bridge.set_command_output_enabled(True)
    api = make_adapter(rig, profile)
    sampler = api.grip_sampler
    sampler.node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=123)
    previous = {}
    for bits in ({'left': 1., 'right': 0.}, {'left': 0., 'right': 1.}):
        for side, bit in bits.items():
            name = side + '_grip'
            group = side + '_hand'
            api.command(group, message({name: bit}))
            native_msg = [msg for topic, msg in rig.wire if topic == '/replacement/'+side][-1]
            names, opened, closed = native[side]
            assert native_msg.name == names
            assert list(native_msg.position) == (closed if bit else opened)
            public = api.recording.publishers[group].publish.call_args.args[0]
            assert public.name == [name] and list(public.position) == [bit]
        sampler.sample()
        state = sampler.state_publisher.publish.call_args.args[0]
        assert dict(zip(state.name, state.position)) == previous
        previous = {side+'_grip': value for side, value in bits.items()}
    sampler.sample()
    state = sampler.state_publisher.publish.call_args.args[0]
    assert dict(zip(state.name, state.position)) == previous
    assert api.recording.publishers['left_hand'].publish.call_count == 2
    assert api.recording.publishers['right_hand'].publish.call_count == 2


def test_v23_vr_body_uses_published_public_positions_and_no_hand_action():
    rig = Rig('HC_REALMAN')
    rig.control.disable()
    rig.feed()
    rig.bridge.set_control_source('vr')
    rig.bridge.set_command_output_enabled(True)
    api = make_adapter(rig)
    values = {name: rig.boundary.positions[name] for name in rig.boundary.arms}
    vr = message(values)
    assert rig.bridge.forward_live_command('vr', vr, rig.boundary.output.publish)
    mirror = api.recording.publishers['whole_body']
    canonical = mirror.publish.call_args.args[0]
    assert dict(zip(canonical.name, canonical.position)) == {
        api.commanded_joints[name]['public_name']: (q-api.commanded_joints[name]['offset']) /
                                                  api.commanded_joints[name]['scale']
        for name, q in values.items()}
    assert canonical.header.stamp == vr.header.stamp
    for group in ('left_arm', 'right_arm', 'left_hand', 'right_hand'):
        api.recording.publishers[group].publish.assert_not_called()


@pytest.mark.parametrize('has_whole_body', [True, False])
def test_vr_recording_partitions_uncovered_axes_across_declared_groups(tmp_path, has_whole_body):
    profile = tmp_path/'custom'
    shutil.copytree(Path(__file__).resolve().parents[1]/'adapters/robots/x1', profile)
    profile_file = profile/'robot_api.yaml'
    config = yaml.safe_load(profile_file.read_text())
    config['groups']['camera_mount'] = {'model_joints_from': 'body.neck_joint_names',
                                        'public_name_prefix': 'camera_axis_'}
    for name in ('head_1', 'head_2'):
        del config['auxiliary_joints'][name]
    config['joint_overrides']['head_1'] = {'scale': -1., 'offset_rad': .125}
    if not has_whole_body:
        del config['groups']['whole_body']
        motion_file = profile/'motion/motion.yaml'
        motion = yaml.safe_load(motion_file.read_text())
        motion['humanoid_motion_control']['ros__parameters']['joint_group_names'].remove('whole_body')
        motion_file.write_text(yaml.safe_dump(motion))
        sdk_file = profile/'motion/sdk.yaml'
        sdk = yaml.safe_load(sdk_file.read_text())
        del sdk['joint_groups']['whole_body']
        sdk_file.write_text(yaml.safe_dump(sdk))
    profile_file.write_text(yaml.safe_dump(config, sort_keys=False))
    teleop_file = profile/'arm_teleop.yaml'
    teleop = yaml.safe_load(teleop_file.read_text())
    teleop['body']['neck_joint_names'] = ['head_1', 'head_2']
    teleop_file.write_text(yaml.safe_dump(teleop))
    channel_file = profile/'motion/channels.yaml'
    channels = yaml.safe_load(channel_file.read_text())
    for group in ('waist', 'camera_mount'):
        channels['channels'].append({'group': group, 'kind': 'servo_j',
                                     'endpoint': '/control/motion/'+group+'/servo_j',
                                     'name': group, 'base_frame': 'zhi_Link', 'tip_frame': 'camera_head'})
    channel_file.write_text(yaml.safe_dump(channels))

    node = Mock()
    node.create_publisher.side_effect = lambda *args, **kwargs: Mock()
    adapter = ProfileServoJ(node, Mock(), profile, node)
    fields = {'Joint1_L': .06, 'Joint2_R': -.13, 'leg_1': .3, 'head_1': .375}
    vr = message(fields)
    adapter.record_selected('vr', None, vr, 'arms', None)
    emitted = {group: pub.publish.call_args.args[0] for group, pub in adapter.recording.publishers.items()
               if pub.publish.called}
    assert set(emitted) == ({'whole_body','camera_mount'} if has_whole_body else
                            {'left_arm','right_arm','waist','camera_mount'})
    axes = []
    for group, msg in emitted.items():
        assert set(msg.name) <= adapter.allowed[group]
        assert msg.header.stamp == vr.header.stamp
        axes.extend(zip(msg.name, msg.position))
    assert len(axes) == len(set(name for name, _ in axes)) == 4
    assert dict(axes) == {'left_joint_1': .06, 'right_joint_2': -.13,
                          'waist_joint_1': .3, 'camera_axis_1': -.25}


def test_shipped_x1_uses_an_arm_for_one_side_and_whole_body_for_arms_and_waist():
    node = Mock()
    node.create_publisher.side_effect = lambda *args, **kwargs: Mock()
    profile = Path(__file__).resolve().parents[1]/'adapters/robots/x1'
    api = ProfileServoJ(node, Mock(), profile, node)
    api.record_selected('vr', None, message({'Joint2_L': .1}), 'left_arm', None)
    api.record_selected('vr', None, message({'Joint1_R': .2, 'Joint2_L': .1, 'leg_2': .05}), 'arms', None)
    assert api.recording.publishers['left_arm'].publish.call_args.args[0].name == ['left_joint_2']
    assert api.recording.publishers['whole_body'].publish.call_args.args[0].name == [
        'right_joint_1', 'left_joint_2', 'waist_joint_2']
    assert sum(pub.publish.call_count for pub in api.recording.publishers.values()) == 2
