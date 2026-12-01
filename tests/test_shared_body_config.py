"""Share body calibration while honoring the configured base feedback mode."""
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('pybullet')
from adapters.core.arm_teleop_node import RobotArmTeleopNode
from adapters.core.body_base_controller import update_body_target


@pytest.mark.parametrize(('limits', 'torso_z', 'head_delta', 'expected_z'), [
    ({}, 1.17, -0.60, 1.12),
    ({}, 1.17, 0.60, 1.22),
    ({'max_downward_height_delta': 0.21, 'min_torso_height': 0.95}, 1.17, -0.60, 0.96),
    ({'max_downward_height_delta': 0.21, 'min_torso_height': 0.95}, 0.96, -0.60, 0.95),
    ({'max_downward_height_delta': 0.21, 'min_torso_height': 0.95}, 0.94, -0.60, 0.94),
    ({'max_downward_height_delta': 0.21, 'min_torso_height': 0.95}, 1.17, 0.60, 1.22),
])
def test_waist_height_target_respects_asymmetric_travel_and_floor(
    limits, torso_z, head_delta, expected_z,
):
    orientation = np.array([0., 0., 0., 1.])
    base_position = np.array([0., 0., 0.13])
    node = SimpleNamespace(
        body_config={
            'head_height_axis': 1,
            'height_scale': 0.5,
            'pitch_source': 'orientation',
            'pitch_axis_world': [0., 1., 0.],
            'pitch_scale': 1.0,
            'max_height_delta': 0.05,
            **limits,
        },
        control={'axis_mapping': np.eye(3)},
        body=SimpleNamespace(
            head_pose=(np.array([0., head_delta, 0.]), orientation),
            reference_head=(np.zeros(3), orientation),
            reference_torso=(base_position + [0., 0., torso_z], orientation),
            smoothed_head_pose=None,
        ),
        link_by_name={},
        _root_pose=lambda: (base_position, orientation),
        _relative_pose=lambda base, world: (world[0] - base[0], world[1]),
    )

    update_body_target(node)

    assert node.body.target_base[0][2] == pytest.approx(expected_z)


def test_sim_and_teleop_load_the_same_body_parameters():
    path = Path(__file__).parents[1] / 'adapters/robots/x1/arm_teleop.yaml'
    config = yaml.safe_load(path.read_text())
    assert 'simulation_body' not in config
    rclpy.init(domain_id=169)
    try:
        for mode in ('sim', 'teleop'):
            with patch.dict(os.environ, {'HC_TELEOP_MODE': mode, 'HC_RUNTIME_MODE': 'simulation' if mode == 'sim' else 'teleop'}):
                node = RobotArmTeleopNode(str(path), backend='v23')
            try:
                assert node.body_config == config['body']
                assert node.body.joint_names == config['body']['waist_joint_names']
                if mode == 'sim':
                    assert node.actual_pub is not None
                    assert node.head_base_mode == 'pose'
                    assert node.head_base_follower is not None
                    assert node.base_pose_sub.topic_name == '/observation/base/pose'
                else:
                    assert node.actual_pub is None
                    with patch.object(node, '_publish_head_tracking_poses') as head:
                        node._publish_actual_poses()
                        head.assert_called_once_with()
                    assert node.head_base_mode == 'planar_velocity'
                    assert node.head_base_follower is None
                    assert not hasattr(node, 'base_pose_sub')
            finally:
                node.destroy_node()
    finally:
        rclpy.shutdown()
