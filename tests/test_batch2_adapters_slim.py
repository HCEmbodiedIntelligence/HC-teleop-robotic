from __future__ import annotations

import json
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
import yaml

from adapters.core import collision_guard, collision_safety, pybullet_kinematics
from adapters.core import teleop_publishers, teleop_tick_pipeline
from adapters.core.arm_teleop_node import RobotArmTeleopNode
from adapters.nodes import arm_controller
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]


def test_legacy_arm_ik_retired_while_waist_ik_retained():
    for removed in ("evaluate_arm_candidate", "solve_arm_seed", "solve_arm_ik"):
        assert not hasattr(pybullet_kinematics, removed)
    for kept in (
        "jacobian",
        "solve_waist",
        "reset_model_joint_states",
        "link_pose",
        "root_pose",
        "relative_pose",
        "world_pose",
    ):
        assert callable(getattr(pybullet_kinematics, kept))

    assert not hasattr(teleop_tick_pipeline, "update_arm")
    assert callable(teleop_tick_pipeline.engage_arm)

    with pytest.raises(SystemExit):
        with patch("sys.argv", ["arm_controller.py", "--backend", "legacy"]):
            arm_controller.main()

    cfg_path = ROOT / "adapters/robots/x1/arm_teleop.yaml"
    with patch.object(RobotArmTeleopNode, "__init__", RobotArmTeleopNode.__init__):
        node = RobotArmTeleopNode.__new__(RobotArmTeleopNode)
        with patch("rclpy.node.Node.__init__", return_value=None):
            with pytest.raises(ValueError, match="v23, generic, or motion"):
                RobotArmTeleopNode.__init__(node, str(cfg_path), backend="legacy")


def test_solve_waist_jacobian_still_works():
    body = SimpleNamespace(
        joint_names=["waist_lift", "waist_pitch"],
        joint_indices=[1, 2],
        dof_indices=[0, 1],
        yaw_offset=None,
        lower=np.array([-1.0, -1.0]),
        upper=np.array([1.0, 1.0]),
        torso_index=3,
        target_link_index=None,
    )
    q_state = [0.0, 0.0]

    def set_group(_indices, q):
        q_state[:] = [float(q[0]), float(q[1])]

    def link_pose(_idx):
        return np.array([0.0, 0.0, 1.0 + q_state[0]]), np.array([0.0, 0.0, 0.0, 1.0])

    node = SimpleNamespace(
        body=body,
        initial_joints={"waist_lift": 0.0, "waist_pitch": 0.0},
        body_config={
            "pitch_axis_world": [0.0, 1.0, 0.0],
            "ik_damping": 0.01,
            "ik_iterations": 6,
            "ik_mode": "2dof",
            "ik_max_update": 0.2,
        },
        _root_pose=lambda: (np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0])),
        _set_group=set_group,
        _link_pose=link_pose,
        _jacobian=lambda _idx: (
            np.array([[0.0, 0.0], [0.0, 0.0], [1.0, 0.0]]),
            np.array([[0.0, 0.0], [0.0, 1.0], [0.0, 0.0]]),
        ),
    )
    sol = pybullet_kinematics.solve_waist(
        node,
        np.array([0.0, 0.0, 1.12]),
        np.array([0.0, 0.0, 0.0, 1.0]),
        np.zeros(2),
    )
    assert np.isfinite(sol).all()
    assert sol[0] > 0.05


def test_publish_status_has_no_legacy_branch():
    def make_arm():
        return SimpleNamespace(
            active=False,
            pose_stamp=1.0,
            position_error=0.0,
            orientation_error=0.0,
            ik_converged=True,
            ik_within_tolerance=True,
            ik_rejections=0,
            ik_rejection_total=0,
            ik_seed="feedback",
            ik_damping=0.0,
        )
    published = []
    node = SimpleNamespace(
        status_pub=SimpleNamespace(publish=lambda msg: published.append(json.loads(msg.data))),
        enabled=True,
        control_source="vr",
        source_feedback_pending=False,
        stop_reason="",
        backend="v23",
        solver_stamp=1.0,
        generic_command_stamp=1.0,
        solver_message_count=2,
        generic_command_count=3,
        solver_rearm=SimpleNamespace(state="armed", blocked=False),
        _clutch_solver_held=False,
        _clutch_resume_pending=False,
        head_base_mode="pose",
        home_gesture_latched=False,
        _input_fresh=lambda _arm, _now: False,
        _clutch_pressed=lambda _arm: False,
        control={"joint_state_timeout": 0.5, "pose_timeout": 0.5},
        body=SimpleNamespace(active=False, lift_error=0.0, pitch_error=0.0),
        arms={"right": make_arm(), "left": make_arm()},
        collision_enabled=False,
        collision_blocked=False,
        collision_escape_mode=False,
        collision_pair="",
        collision_distance=float("inf"),
        collision_min_distance=0.02,
        collision_rejections=0,
        collision_check_intra_arm=False,
        collision_check_inter_arm=True,
        collision_check_arm_body=True,
        collision_wait_right_release=False,
        collision_wait_left_release=False,
        homing=False,
        hardware_ready=True,
        last_status_publish=0.0,
    )
    teleop_publishers.publish_status(node, 10.0, True)
    payload = published[0]
    assert payload["generic_controller"]["solver_fresh"] is False
    assert payload["generic_controller"]["command_fresh"] is False
    assert payload["generic_controller"]["cpp_full_body"] is False
    assert payload["arms"]["right"]["ik_converged"] is None

    node.cpp_full_body_active = True
    node.solver_stamp = 9.9
    node.last_status_publish = 0.0
    teleop_publishers.publish_status(node, 10.0, True)
    payload2 = published[1]
    assert payload2["generic_controller"]["solver_fresh"] is True
    assert payload2["generic_controller"]["command_fresh"] is False
    assert payload2["generic_controller"]["cpp_full_body"] is True


def test_collision_guard_delegates_to_shared_helpers():
    assert collision_guard.create_native_collision_guard is collision_safety.create_native_collision_guard
    assert collision_guard.calibrate_pybullet_clearances is collision_safety.calibrate_pybullet_clearances
    assert collision_guard.evaluate_pybullet_collision is collision_safety.evaluate_pybullet_collision


def test_teleop_tick_pipeline_lock_for_helper_and_simplenamespace_compat():
    real_lock = threading.Lock()
    node_with_lock = SimpleNamespace(_command_state_lock=real_lock)
    node_without_lock = SimpleNamespace()
    assert teleop_tick_pipeline._lock_for(node_with_lock, "_command_state_lock") is real_lock
    assert teleop_tick_pipeline._lock_for(node_without_lock, "_command_state_lock") is teleop_tick_pipeline._NOOP_LOCK
    with teleop_tick_pipeline._lock_for(node_without_lock, "_command_state_lock"):
        pass


def test_vr_hand_callback_passes_yaml_retarget_config():
    x1l_cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/arm_teleop.yaml").read_text())
    custom_retarget = {"pinch_fk_targets": {"index": [0.9, 0.2, 0.3, 0.9, 0.5]}}
    x1l_cfg["grippers"]["hand_retargeting"] = custom_retarget
    captured = {}

    fake_node = SimpleNamespace(
        _hand_retarget_sides={"right"},
        _hand_retarget_config=dict(custom_retarget),
        _monotonic=lambda: 100.0,
        config=x1l_cfg,
        _gripper_open_closed={
            "right": (
                np.asarray(x1l_cfg["grippers"]["right"]["finger_open"], dtype=float),
                np.asarray(x1l_cfg["grippers"]["right"]["finger_closed"], dtype=float),
            )
        },
        _hand_finger_limits={},
        _vr_hand_targets={},
        _vr_hand_targets_lock=threading.Lock(),
    )

    def fake_retarget(*args, **kwargs):
        captured["kwargs"] = kwargs
        return np.zeros(10), 0.5

    msg = String(data=json.dumps({"hands": {"right": {"tracked": True}}}))
    with patch("adapters.core.arm_teleop_node.retarget_hand_to_joint_targets", side_effect=fake_retarget):
        RobotArmTeleopNode._vr_hand_callback(fake_node, msg)

    assert captured["kwargs"]["retarget_config"] == custom_retarget
