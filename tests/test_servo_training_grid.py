import pytest

from middleware.core.recording.servo_training import PublicActionGrid, SCHEMA

J = '/control/motion/left_arm/servo_j'
P = '/control/motion/left_arm/servo_p'
H = '/control/motion/left_hand/servo_j'


def description():
    return {'recording': {'body': {'joint_names': ['l2', 'l1']},
                          'timing': {'joint_max_age_ns': 100_000_000}},
            'groups': {
                'left_arm': dict(joint_names=['l1', 'l2'], units=['rad', 'rad'],
                                 commands=['servo_p', 'servo_j'], endpoints=dict(servo_j=J, servo_p=P)),
                'left_hand': dict(joint_names=['left_grip'], units=['1'], command_semantics='binary_grasp',
                                  commands=['servo_j'], endpoints=dict(servo_j=H))}}


def test_sparse_joint_grip_pose_mode_changes_and_boundaries():
    grid = PublicActionGrid(description())
    assert grid.names == ['l2', 'l1', 'left_grip'] + [
        'left_arm.servo_p.'+x for x in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]
    assert grid.observe(J, 900_000_000, ['l2'], [.4])
    assert grid.observe(J, 902_000_000, ['l1'], [.2])
    pose = [.2, .3, .4, 0, 0, 0, 1]
    assert grid.observe(P, 950_000_000, pose=pose)
    assert grid.observe(H, 1_000_000_000, ['left_grip'], [0.])
    assert not grid.observe('/status/motion/commanded_joint_states', 999_000_000, ['l1'], [99])
    values, flags, stamps = grid.sample(1_000_000_000, 10)
    assert values == [None, None, 0, *pose]
    assert flags == [False, False, True, *([True]*7)]
    assert stamps == [-1, -1, 1_000_000_000, *([950_000_000]*7)]
    # A new frame with a single joint leaves all unaddressed fields empty.
    grid.observe(J, 1_025_000_000, ['l2'], [.6])
    assert grid.sample(1_100_000_000, 10)[0] == [.6, None, 0., *([None]*7)]
    grid.discard_before(1_100_000_000)
    assert not any(grid.sample(1_200_000_000, 10)[1])


def test_thirty_hz_epoch_rounding_out_of_order_and_same_stamp():
    info = description()
    del info["recording"]["timing"]
    grid = PublicActionGrid(info, hands=[])
    assert H not in grid.topics
    assert 'left_grip' not in grid.names
    for t, q in [(1_033_333_334, 2.), (1_033_333_333, .1), (1_033_333_333, .2), (1_066_666_667, 3.)]:
        grid.observe(J, t, ['l1'], [q])
    assert grid.sample(1_033_333_333, 30)[0][1] == .2
    assert grid.sample(1_066_666_667, 30)[0][1] == 3.
    assert not any(grid.sample(1_100_000_000, 30)[1])
    with pytest.raises(ValueError):
        grid.observe(J, 1, ['l1','l1'], [1.,2.])


def test_declared_recording_capability_is_discoverable_from_both_backends():
    from pathlib import Path
    from middleware.core.robot.robot_api import RobotApiProfile
    api = RobotApiProfile(Path(__file__).resolve().parents[1]/'adapters/robots/HC_REALMAN')
    for info in (api.describe_motion(), api.describe_servo_j()):
        catalog = info['recording']['public_servo_actions']
        assert catalog['schema'] == SCHEMA
        assert catalog['topics'] == PublicActionGrid(info).topics


def test_same_joint_freshness_applies_to_hand_and_pose_across_frame_boundaries():
    info = description()
    del info['recording']['timing']  # 30 ms default on current profiles.
    grid = PublicActionGrid(info)
    pose = [1., 2., 3., 0., 0., 0., 1.]
    grid.observe(P, 1_000_000_000, pose=pose)
    grid.observe(H, 1_000_000_000, ['left_grip'], [1.])
    for t in (1_000_000_000, 1_010_000_000, 1_020_000_000, 1_030_000_000):
        vals, valid, stamps = grid.sample(t, 100)
        assert vals[2:] == [1., *pose] and all(valid[2:])
        assert stamps[2:] == [1_000_000_000]*8
        grid.discard_before(t)
    assert not any(grid.sample(1_030_000_001, 100)[1])
    grid.observe(H, 1_050_000_000, ['left_grip'], [0.])
    assert not any(grid.sample(1_049_999_999, 100)[1])
