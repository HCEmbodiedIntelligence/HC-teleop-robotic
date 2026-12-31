"""Drive replay of recorded public binary commands through native per-hand outputs."""
import json
import threading
from pathlib import Path
from unittest.mock import Mock

import pytest
from mcap.writer import Writer
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState

from middleware.core.robot.robot_api import RobotApiProfile, SERVO_J_COMMANDED_STATE, SERVO_J_HAND_STATE
from middleware.core.control.ros_bridge import RosBridge
from middleware.core.recording.topic_player import TopicPlayer

ROOT = Path(__file__).resolve().parents[1]
ARM = '/action/joint_states'
LEFT = '/action/left_hand/joint_states'
RIGHT = '/action/right_hand/joint_states'
KIND = 'sensor_msgs/msg/JointState'


def bag(path, events, robot):
    with path.open('wb') as f:
        w = Writer(f)
        w.start(profile='ros2')
        w.add_metadata('hc_teleop.session', {'profile_id': robot})
        sc = w.register_schema(KIND, 'ros2msg', b'')
        topics = {t: w.register_channel(t, 'cdr', sc) for t, _, _ in events}
        for i, (topic, names, positions) in enumerate(events, 1):
            msg = JointState(name=names, position=positions)
            msg.header.stamp.sec = 3
            msg.header.stamp.nanosec = i
            msg.header.frame_id = 'fixture'
            w.add_message(topics[topic], i, serialize_message(msg), i)
        w.finish()


def run(tmp_path, profile, events, sink):
    path = tmp_path/'grips.mcap'
    bag(path, events, profile.profile_id)
    meta = dict(robot_api_info=json.dumps(profile.describe_servo_j()))
    player = TopicPlayer(tmp_path, lambda: sink, active_profile_provider=lambda: profile.profile_id,
                         active_api_metadata_provider=lambda: meta)
    try:
        player.play(path.name)
        player._thread.join(3)
        return player.status()
    finally:
        player.stop(require_reset=False)


@pytest.mark.parametrize('robot', ['x1', 'HC_REALMAN', 'openarmx'])
def test_replay_each_side_once_in_original_command_order(tmp_path, robot):
    profile = RobotApiProfile(ROOT/'adapters/robots'/robot)
    left, right = (profile.binary_grips[g] for g in ('left_hand', 'right_hand'))
    arm = profile.servo_j_members['whole_body'][0]
    events = [(LEFT, left.native_names, left.opened), (ARM, [arm], [.1]),
              (SERVO_J_HAND_STATE, ['right_grip'], [1.]),
              (RIGHT, right.native_names, right.opened),
              (SERVO_J_COMMANDED_STATE, ['left_grip'], [1.]),
              (SERVO_J_COMMANDED_STATE, ['left_joint_1'], [.2]),
              (SERVO_J_COMMANDED_STATE, ['right_grip','left_grip'], [1., 0.])]
    sink = Mock()
    result = run(tmp_path, profile, events, sink)
    assert result['state'] == 'completed' and result['progress'] == 100.
    actual = [(c.args[0], deserialize_message(c.args[2], JointState)) for c in sink.publish_raw.call_args_list]
    assert [(t, m.header.stamp.nanosec) for t, m in actual] == [(ARM,2), (LEFT,5), (RIGHT,7), (LEFT,7)]
    for (_, msg), (grip, bit) in zip(actual[1:], [(left,1.), (right,1.), (left,0.)]):
        assert msg.header.frame_id == 'fixture'
        assert tuple(msg.name) == grip.command_names and tuple(msg.position) == grip.encode(bit)


def test_replay_preserves_native_other_side_without_quantizing_it(tmp_path):
    profile = RobotApiProfile(ROOT/'adapters/robots/x1')
    left, right = (profile.binary_grips[g] for g in ('left_hand', 'right_hand'))
    # This fine-grained intermediate finger posture has no published binary event on the right.
    fine = [(a+b)/2 for a, b in zip(right.opened, right.closed)]
    events = [(LEFT, left.native_names, left.closed), (ARM, ['Joint1_R'], [.1]),
              (RIGHT, right.native_names, fine), (SERVO_J_HAND_STATE, ['right_grip'], [0.]),
              (SERVO_J_COMMANDED_STATE, ['left_grip'], [1.])]
    sink = Mock()
    assert run(tmp_path, profile, events, sink)['state'] == 'completed'
    assert [c.args[0] for c in sink.publish_raw.call_args_list] == [ARM, RIGHT, LEFT]
    native = deserialize_message(sink.publish_raw.call_args_list[1].args[2], JointState)
    assert tuple(native.position) == tuple(fine)


def test_hand_only_commands_use_replay_fence_and_never_invent_an_arm_target(tmp_path):
    profile = RobotApiProfile(ROOT/'adapters/robots/x1')
    bridge = RosBridge({'enabled': True, 'subscriptions': [], 'legacy_control_profile': str(profile.directory)},
                       lambda *_: None)
    bridge._boundary = Mock(teleop=profile.teleop)
    bridge.receive_hardware_ready(True)
    from builtin_interfaces.msg import Time
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py.set_message import set_message_fields

    # Hold the real bridge queue until the reader has reached EOF.
    waiting = threading.Event()
    delivery_complete = bridge.replay_delivery_complete
    def delivery_status():
        complete = delivery_complete()
        if not complete:
            waiting.set()
        return complete
    bridge.replay_delivery_complete = delivery_status
    bridge._boundary.prepare.side_effect = lambda msg: (msg,)
    # Same interface as the native router when a caller supplies a publisher.
    bridge._boundary.prepare_publication.side_effect = lambda msg, publish: (publish, None)
    node = Mock()
    node.create_publisher.side_effect = lambda *_: Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=7)
    path = tmp_path/'hand-only.mcap'
    bag(path, [('/observation/joint_states', ['Joint1_R'], [.1]),
               (SERVO_J_COMMANDED_STATE, ['left_grip'], [1.])], profile.profile_id)
    meta = dict(robot_api_info=json.dumps(profile.describe_servo_j()))
    player = TopicPlayer(tmp_path, lambda: bridge, active_profile_provider=lambda: profile.profile_id,
                         active_api_metadata_provider=lambda: meta)
    try:
        player.play(path.name)
        assert waiting.wait(1)
        assert player.status()['state'] == 'playing'
        publishers = {}
        bridge._drain_commands(node, publishers, get_message, set_message_fields)
        player._thread.join(1)
        assert player.status()['state'] == 'completed'
        assert (LEFT, KIND) in publishers and (ARM, KIND) not in publishers
        publishers[(LEFT, KIND)].publish.assert_called_once()
        assert bridge.publish_raw(LEFT, KIND, b'after reset') is False
    finally:
        player.stop(require_reset=False)


def test_observation_only_x1_cannot_drive(tmp_path):
    profile = RobotApiProfile(ROOT/'adapters/robots/x1')
    sink = Mock()
    with pytest.raises(ValueError, match='recorded final actions'):
        run(tmp_path, profile, [(SERVO_J_HAND_STATE, ['left_grip'], [1.])], sink)
    sink.begin_replay.assert_not_called()


@pytest.mark.parametrize('robot', ['x1', 'HC_REALMAN', 'openarmx'])
def test_logical_replay_uses_absolute_actions_and_reseeds_after_unknown(tmp_path, robot):
    from middleware.core.robot.robot_api import GRIP_TARGETS
    profile = RobotApiProfile(ROOT/'adapters/robots'/robot)
    left = profile.binary_grips['left_hand']
    fields = ['left_grip.state', 'left_grip.action']
    events = [(RIGHT, profile.binary_grips['right_hand'].native_names,
               profile.binary_grips['right_hand'].opened),
              (SERVO_J_COMMANDED_STATE, ['left_grip'], [0.]),
              (GRIP_TARGETS, fields, [0., 1.]), (GRIP_TARGETS, fields, [1., 1.]),
              (GRIP_TARGETS, [], []), (GRIP_TARGETS, fields[1:], [1.]),
              (GRIP_TARGETS, fields, [1., 0.])]
    sink = Mock()
    assert run(tmp_path, profile, events, sink)['state'] == 'completed'
    assert [(call.args[0], tuple(deserialize_message(call.args[2], JointState).position))
            for call in sink.publish_raw.call_args_list] == [(LEFT, left.encode(bit)) for bit in (1., 1., 0.)]


@pytest.mark.parametrize('robot', ['HC_REALMAN', 'openarmx'])
@pytest.mark.parametrize('mixed', [False, True])
def test_native_driver_wire_copy_is_proven_end_to_end(tmp_path, robot, mixed):
    from mcap.reader import make_reader
    from middleware.core.recording.publication_capture import PublicationCapture
    from middleware.core.robot.robot_api import GRIP_TARGETS
    from middleware.core.recording.topic_recorder import TopicRecorder, PUBLISHED_WIRE_METADATA

    profile = RobotApiProfile(ROOT/'adapters/robots'/robot)
    api = profile.describe_servo_j()
    meta = dict(profile_id=robot, robot_api_info=json.dumps(api))
    recorder = TopicRecorder(dict(directory=str(tmp_path)), tmp_path,
                             topics=[dict(topic=t, type=KIND) for t in (ARM, GRIP_TARGETS)])
    capture = recorder.publication_capture = PublicationCapture(recorder, pre_roll_s=0)
    raw_actions = []
    sink = Mock()
    player = TopicPlayer(tmp_path, lambda: sink, active_profile_provider=lambda: robot,
                         active_api_metadata_provider=lambda: meta)
    try:
        path = Path(recorder.start('wire-copy', meta))
        base = recorder.status()['capture_window']['admission_start_ns']
        for i in range(3):
            msg = JointState(name=profile.servo_j_members['whole_body'], position=[
                (i+1)/10 for _ in profile.servo_j_members['whole_body']])
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(base + i, 10**9)
            raw = bytes(serialize_message(msg))
            capture.complete(capture.reserve(), serialized_cdr=raw, publication_ns=base+i)
            raw_actions.append(raw)
        if mixed:
            assert recorder.record(dict(topic=ARM, msg_type=KIND, _raw=raw_actions[-1],
                                        stamp_ns=base+3, record_only=True))
        grip = JointState(name=['left_grip.action'], position=[1.])
        grip.header.stamp.sec, grip.header.stamp.nanosec = divmod(base + 4, 10**9)
        assert recorder.record(dict(topic=GRIP_TARGETS, msg_type=KIND,
                                    _raw=serialize_message(grip), stamp_ns=base+4))
        assert recorder.stop()['error'] is None
        with path.open('rb') as stream:
            reader = make_reader(stream)
            proofs = [r.metadata for r in reader.iter_metadata() if r.name == PUBLISHED_WIRE_METADATA]
            assert proofs == ([] if mixed else [
                dict(topic=ARM, source='driver_publish_cdr', message_count='3')])
        if mixed:
            with pytest.raises(ValueError, match='publication evidence'):
                player.play(path.name)
            sink.begin_replay.assert_not_called()
            return
        meta['robot_api_info'] = json.dumps({**api, 'revision': 'other'})
        with pytest.raises(ValueError, match='profile revision'):
            player.play(path.name)
        sink.begin_replay.assert_not_called()
        meta['robot_api_info'] = json.dumps(api)
        player.play(path.name)
        player._thread.join(1)
        assert player.status()['state'] == 'completed'
        assert [c.args[2] for c in sink.publish_raw.call_args_list if c.args[0] == ARM] == raw_actions
        assert [c.args[0] for c in sink.publish_raw.call_args_list].count(LEFT) == 1
        player.acknowledge_reset()
        sink.publish_raw.side_effect = lambda topic, *_: topic != ARM
        player.play(path.name)
        player._thread.join(1)
        assert player.status()['state'] == 'error' and ARM in player.status()['error']
    finally:
        player.stop(require_reset=False)
        recorder.shutdown()


def test_original_native_recording_requires_an_external_receipt_bound_to_exact_bytes(tmp_path, monkeypatch):
    import hashlib
    from middleware.core.recording import topic_player
    from middleware.core.robot.robot_api import GRIP_TARGETS

    profile = RobotApiProfile(ROOT/'adapters/robots/HC_REALMAN')
    info = profile.describe_servo_j()
    recording_id = '1' * 32
    meta = dict(profile_id=profile.profile_id, recording_id=recording_id, robot_api_info=json.dumps(info))
    path = tmp_path/'original.mcap'
    receipts = tmp_path/'trusted'
    receipts.mkdir()
    monkeypatch.setattr(topic_player, '_PUBLICATION_RECEIPTS', receipts)
    arm = JointState(name=['right_joint1'], position=[.2])
    grip = JointState(name=['left_grip.action'], position=[0.])
    def write_original(position):
        arm.position[0] = position
        with path.open('wb') as f:
            w = Writer(f)
            w.start(profile='ros2')
            w.add_metadata('hc_teleop.session', meta)
            w.add_metadata('hc_teleop.record_only', {'topic': ARM})
            w.add_metadata('hc-verified-driver-publication/v1', {'topic': ARM})
            schema = w.register_schema(KIND, 'ros2msg', b'')
            arm_chan = w.register_channel(ARM, 'cdr', schema)
            grip_chan = w.register_channel(GRIP_TARGETS, 'cdr', schema)
            raw = serialize_message(arm)
            w.add_message(arm_chan, 1, raw, 1)
            w.add_message(grip_chan, 2, serialize_message(grip), 2)
            w.finish()

        return raw

    original_raw = write_original(.2)
    sink = Mock()
    player = TopicPlayer(tmp_path, lambda: sink, active_profile_provider=lambda: profile.profile_id,
                         active_api_metadata_provider=lambda: meta)
    try:
        with pytest.raises(ValueError, match='publication evidence'):
            player.play(path.name)
        sink.begin_replay.assert_not_called()
        receipt = dict(schema='hc-verified-driver-publication/v1', recording_id=recording_id,
                       sha256=hashlib.sha256(path.read_bytes()).hexdigest(), profile_id=profile.profile_id,
                       profile_revision=info['revision'], topic=ARM, message_count=1)
        trusted = receipts/(recording_id+'.json')
        for field, wrong in [('sha256', '0'*64), ('profile_revision', 'wrong'), ('message_count', 2)]:
            trusted.write_text(json.dumps({**receipt, field: wrong}))
            with pytest.raises(ValueError, match='local driver publication receipt'):
                player.play(path.name)
        trusted.write_text(json.dumps(receipt))
        player.play(path.name)
        player._thread.join(1)
        assert player.status()['state'] == 'completed'
        assert [c.args[0] for c in sink.publish_raw.call_args_list] == [ARM, LEFT]
        assert sink.publish_raw.call_args_list[0].args[2] == original_raw
        player.acknowledge_reset()
        sink.reset_mock()
        # Replace the file between play() admission and the worker reopening it.
        sink.begin_replay.side_effect = lambda: write_original(.8)
        player.play(path.name)
        player._thread.join(1)
        assert player.status()['state'] == 'error'
        assert 'local driver publication receipt' in player.status()['error']
        sink.publish_raw.assert_not_called()
    finally:
        player.stop(require_reset=False)


def test_motion_manual_native_replay_preserves_destination_during_slew():
    from types import SimpleNamespace
    from unittest.mock import Mock

    from middleware.core.robot.binary_grip import BinaryGrip
    from middleware.core.control.grip_targets import GripTargets
    from middleware.core.control.motion_grips import MotionGrips

    for marker in ('hand_bit', None):
        grip = BinaryGrip('left_grip', ['finger'], [0.], [1.], native_unit='rad', marker=marker)
        router = MotionGrips.__new__(MotionGrips)
        router.groups = {'left_hand': grip}
        router.publishers = {'left_hand': Mock()}
        router.api = SimpleNamespace(teleop={'grippers': {'left': {
            'finger_joint_names': ['finger'], 'finger_open': [0.], 'finger_closed': [1.]}}})
        router.sampler = SimpleNamespace(targets=GripTargets(router.groups))
        for position in (0., .25):
            packet = SimpleNamespace(name=grip.command_names, velocity=[], effort=[],
                                     position=(position, 1.) if marker else (position,))
            assert router.replay('left_hand', packet)
            router.publishers['left_hand'].publish.assert_called_with(packet)
            fields = router.sampler.targets.sample()
            if marker:
                assert fields['left_grip.action'] == 1.
            elif position == 0.:
                assert fields['left_grip.action'] == 0.
            else:
                assert 'left_grip.action' not in fields


def test_motion_grip_callbacks_remain_schedulable_while_an_arm_callback_runs():
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from middleware.core.control.motion_grips import MotionGrips

    api = RobotApiProfile(ROOT/'adapters/robots/openarmx')
    bridge, hand_node = Mock(), Mock()
    arms = bridge._command_callback_group = MutuallyExclusiveCallbackGroup()
    hands = bridge._hand_command_callback_group = MutuallyExclusiveCallbackGroup()
    arm_event = Mock()
    arms.add_entity(arm_event)

    def subscribe(*args, callback_group):
        event = Mock(callback_group=callback_group)
        callback_group.add_entity(event)
        return event

    hand_node.create_subscription.side_effect = subscribe
    events = MotionGrips(hand_node, Mock(), bridge, api).subscriptions
    assert len(events) == 4  # Left and right, both VR and program control.
    assert arms.beginning_execution(arm_event)
    try:
        assert all(event.callback_group.can_execute(event) for event in events)
        assert all(event.callback_group is hands for event in events)
    finally:
        arms.ending_execution(arm_event)
    assert hands.beginning_execution(events[0])
    try:
        assert arms.can_execute(arm_event)
        assert not hands.can_execute(events[1])
    finally:
        hands.ending_execution(events[0])
