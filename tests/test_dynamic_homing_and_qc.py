"""Tests for dynamic hardware-capability-aware homing, per-group limits, and QC gate."""
from __future__ import annotations

import json
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from adapters.core import homing_controller, teleop_ros_callbacks, teleop_tick_pipeline
from adapters.core.teleop_state import ArmRuntime, BodyRuntime
from tools.diagnostics.qc_recording_gate import format_report, run_qc
from tools.diagnostics.recording_qc import checks
from tools.diagnostics.recording_qc.reader import RecordingScan
from tools.diagnostics.recording_qc.schema import X1L_JOINTS

ROOT = Path(__file__).resolve().parents[1]


def _make_mock_node(
    *,
    profile: str = "x1l",
    hw_groups: dict[str, bool] | None = None,
    cpp_full_body: bool = False,
):
    cfg = yaml.safe_load(
        (ROOT / "adapters" / "robots" / profile / "arm_teleop.yaml").read_text(
            encoding="utf-8"
        )
    )
    right_names = list(cfg["arms"]["right"]["joint_names"])
    left_names = list(cfg["arms"]["left"]["joint_names"])
    waist_names = list(cfg["body"]["waist_joint_names"])
    initial = {k: float(v) for k, v in cfg["robot"]["initial_joints"].items()}
    joint_state = dict(initial)

    right_arm = ArmRuntime(
        name="right",
        joint_names=right_names,
        joint_indices=[],
        dof_indices=[],
        lower=np.full(len(right_names), -3.0),
        upper=np.full(len(right_names), 3.0),
        ee_index=1,
        base_index=0,
    )
    left_arm = ArmRuntime(
        name="left",
        joint_names=left_names,
        joint_indices=[],
        dof_indices=[],
        lower=np.full(len(left_names), -3.0),
        upper=np.full(len(left_names), 3.0),
        ee_index=1,
        base_index=0,
    )
    body = BodyRuntime(
        joint_names=waist_names,
        joint_indices=[],
        dof_indices=[],
        lower=np.full(len(waist_names), -3.0),
        upper=np.full(len(waist_names), 3.0),
        torso_index=2,
        target_link_index=2,
    )
    clock = [100.0]

    class FakeLogger:
        def __init__(self):
            self.infos = []
            self.warnings = []

        def info(self, msg):
            self.infos.append(msg)

        def warning(self, msg):
            self.warnings.append(msg)

    class FakeNode(teleop_ros_callbacks.TeleopRosCallbacksMixin):
        def __init__(self):
            self.config = cfg
            self.control = dict(cfg["control"])
            self.body_config = dict(cfg["body"])
            self.backend = "v23"
            self.external_ik = True
            self.enabled = True
            self.hardware_ready = True
            self.control_source = "vr"
            self.source_feedback_pending = False
            self.stop_reason = ""
            self.collision_blocked = False
            self.cpp_full_body_active = cpp_full_body
            self.arms = {"right": right_arm, "left": left_arm}
            self.body = body
            self.neck_joint_names = []
            self.initial_joints = dict(initial)
            self.controlled_names = right_names + left_names + waist_names
            self.arm_joint_names = right_names + left_names
            self.joint_state = dict(joint_state)
            self.joint_state_stamp = clock[0]
            self.last_command = dict(joint_state)
            self.generic_aux_command = {}
            self.homing = False
            self.homing_velocity = {}
            self.homing_last_time = clock[0]
            self.homing_target_reached_time = None
            self.homing_start_time = clock[0]
            self.base_zero_pending = False
            self.hardware_group_enabled = (
                dict(hw_groups)
                if hw_groups is not None
                else {"right": True, "left": True, "waist": True}
            )
            self._hardware_capabilities_observed = False
            self._waist_capability_resolved = False
            self._last_bridge_param_query_mono = -1e9
            self._bridge_param_future = None
            self._bridge_param_client = None
            self.intervention = None
            self.solver_rearm = SimpleNamespace(
                blocked=False,
                start_homing=Mock(),
                homing_complete=Mock(),
                observe_clutch=Mock(return_value=False),
            )
            self._clutch_solver_held = False
            self._clutch_resume_pending = False
            self.solver_clutch_pub = Mock()
            self.base_pub = Mock()
            self._logger = FakeLogger()
            self.sync_calls = []

        def _monotonic(self):
            return clock[0]

        def get_logger(self):
            return self._logger

        def is_arm_control_enabled(self, side: str) -> bool:
            return bool(self.hardware_group_enabled.get(side, True))

        def is_waist_control_enabled(self) -> bool:
            return bool(self.hardware_group_enabled.get("waist", True))

        def _homing_joint_names(self):
            return homing_controller.homing_joint_names(self)

        def _begin_joint_home_trajectory(self):
            homing_controller.begin_joint_home_trajectory(self)

        def _release_all(self, *, send_base_zero: bool, discard_pending_hold: bool = True):
            for a in self.arms.values():
                a.active = False
            self.body.active = False

        def _release_arm(self, arm):
            arm.active = False

        def _cancel_solver_clutch(self):
            self._clutch_solver_held = False

        def _sync_model(self):
            pass

        def _link_pose(self, idx):
            return (np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))

        def _root_pose(self):
            return (np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))

        def _relative_pose(self, a, b):
            return (np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))

        def _input_fresh(self, arm, now):
            return True

        def _clutch_pressed(self, arm):
            return bool(arm.clutch_latched)

        def _update_waist_clutch(self, now):
            return bool(self.arms["left"].clutch_latched)

        def _left_stick_active(self):
            return False

        def _right_stick_yaw_active(self):
            return False

        def _update_solver_clutch(self, requested, *, input_fresh):
            pass

        def _apply_collision_latch(self, base_req, arms_req):
            return base_req, arms_req

        def _ensure_generic_targets(self):
            pass

        def _home_gesture_triggered(self, now):
            return False

        def _update_homing(self, command):
            homing_controller.update_homing(self, command)

        def _collision_command_allowed(self, command, now):
            return True

        def _sync_cpp_low_rate_state(self, *, aux_targets=None, force=False, clear_hands=False):
            self.sync_calls.append(dict(aux_targets or {}))

        def _publish_target_poses(self):
            pass

        def _publish_generic_grippers(self, now):
            pass

        def _publish_status(self, now, feedback_fresh):
            pass

        def get_clock(self):
            return SimpleNamespace(
                now=lambda: SimpleNamespace(to_msg=lambda: SimpleNamespace(sec=1, nanosec=0))
            )

    return FakeNode(), clock


def test_dynamic_homing_joint_names_filters_by_hardware_capabilities():
    node, _ = _make_mock_node(profile="x1l")
    node.control.pop("home_joint_names", None)

    all_names = homing_controller.homing_joint_names(node)
    assert len(all_names) == 18
    assert "YGJ_Joint" in all_names

    node.hardware_group_enabled["waist"] = False
    no_waist = homing_controller.homing_joint_names(node)
    assert len(no_waist) == 14
    assert all(w not in no_waist for w in node.body.joint_names)

    node.hardware_group_enabled["left"] = False
    right_only = homing_controller.homing_joint_names(node)
    assert right_only == node.arms["right"].joint_names


def test_drag_status_and_bridge_param_fallback_capabilities():
    node, clock = _make_mock_node(profile="x1l")
    node.body.active = True
    node.arms["left"].active = True
    node.generic_aux_command["JGJ_Joint"] = -0.1

    class FakeFuture:
        def __init__(self, result):
            self._result = result
            self._cbs = []

        def add_done_callback(self, cb):
            self._cbs.append(cb)
            cb(self)

        def result(self):
            return self._result

    sent_reqs = []

    class FakeClient:
        def service_is_ready(self):
            return True

        def call_async(self, req):
            sent_reqs.append(list(req.names))
            vals = [
                SimpleNamespace(type=1, bool_value=True),   # enable_waist
                SimpleNamespace(type=1, bool_value=False),  # enable_waist_control
            ]
            return FakeFuture(SimpleNamespace(values=vals))

    node._bridge_param_client = FakeClient()
    msg = SimpleNamespace(
        data=json.dumps(
            {
                "left": {"control_enabled": False},
                "right": {"control_enabled": True},
            }
        )
    )
    node._drag_status_callback(msg)

    assert sent_reqs == [["enable_waist", "enable_waist_control"]]
    assert node.hardware_group_enabled == {"right": True, "left": False, "waist": False}
    assert node._waist_capability_resolved is True
    assert node.arms["left"].active is False
    assert node.body.active is False
    assert "JGJ_Joint" not in node.generic_aux_command


def test_per_group_homing_velocity_caps_waist_below_arms():
    node, clock = _make_mock_node(profile="x1l")
    node.control.pop("home_joint_names", None)
    # Offset both right arm and waist by +1.0 rad so both hit cruising velocity.
    node.joint_state["Joint1_R"] = node.initial_joints["Joint1_R"] + 1.0
    node.joint_state["YGJ_Joint"] = node.initial_joints["YGJ_Joint"] + 1.0
    node.last_command = dict(node.joint_state)
    node.homing = True
    homing_controller.begin_joint_home_trajectory(node)

    max_arm_vel = 0.0
    max_waist_vel = 0.0
    for _ in range(150):
        clock[0] += 0.01
        cmd = dict(node.joint_state)
        homing_controller.update_homing(node, cmd)
        max_arm_vel = max(max_arm_vel, abs(node.homing_velocity.get("Joint1_R", 0.0)))
        max_waist_vel = max(max_waist_vel, abs(node.homing_velocity.get("YGJ_Joint", 0.0)))
        node.last_command.update(cmd)
        if not node.homing:
            break

    assert max_arm_vel > 0.70
    assert max_arm_vel <= 0.80 + 1e-9
    assert max_waist_vel > 0.40
    assert max_waist_vel <= 0.44 + 1e-9


def test_cpp_full_body_homing_payload_excludes_disabled_waist():
    node, clock = _make_mock_node(
        profile="x1l",
        hw_groups={"right": True, "left": True, "waist": False},
        cpp_full_body=True,
    )
    node.control.pop("home_joint_names", None)
    node.joint_state["YGJ_Joint"] = 0.5612
    node.joint_state["Joint1_R"] = node.initial_joints["Joint1_R"] + 0.2
    node.last_command = dict(node.joint_state)
    node.homing = True
    homing_controller.begin_joint_home_trajectory(node)

    clock[0] += 0.01
    teleop_tick_pipeline.generic_control_tick(node, clock[0], True, dict(node.joint_state))
    assert len(node.sync_calls) == 1
    payload = node.sync_calls[0]
    assert set(node.arms["right"].joint_names) <= set(payload)
    assert set(node.arms["left"].joint_names) <= set(payload)
    assert all(w not in payload for w in node.body.joint_names)


def test_clutch_gate_suppresses_body_when_waist_disabled_but_keeps_base():
    node, clock = _make_mock_node(
        profile="x1l",
        hw_groups={"right": True, "left": True, "waist": False},
    )
    node.arms["left"].clutch_latched = True
    node.body.head_stamp = clock[0]

    left_base, _arms, base_allowed, body_req = teleop_tick_pipeline.evaluate_clutch_and_base_gates(
        node, clock[0]
    )
    assert left_base is True
    assert base_allowed is True
    assert body_req is False

    node.hardware_group_enabled["waist"] = True
    left_base, _arms, base_allowed, body_req = teleop_tick_pipeline.evaluate_clutch_and_base_gates(
        node, clock[0]
    )
    assert left_base is True
    assert base_allowed is True
    assert body_req is True


def test_qc_gate3_allows_real_home_frames_but_rejects_invalid_and_synth():
    scan = RecordingScan()
    scan.metadata["hc_teleop.x1l_action_completion"] = {
        "synthesized_hold_frames": 0,
        "nan_filled_frames": 0,
        "unfilled_action_frames": 0,
        "synthesize_silent_holds": "false",
    }
    scan.joint_frame_ids["/action/joint_states"][""] = 200
    scan.joint_frame_ids["/action/joint_states"]["home"] = 120
    res = checks.check_sources(scan)
    assert res.failures == []
    assert res.details["homing_frames"] == 120

    # Non-command frame_id must still fail Gate 3.
    scan_bad = RecordingScan()
    scan_bad.joint_frame_ids["/action/joint_states"][""] = 200
    scan_bad.joint_frame_ids["/action/joint_states"]["base_link"] = 5
    res_bad = checks.check_sources(scan_bad)
    assert any("non-command header.frame_id" in f for f in res_bad.failures)

    # Synthesized hold frames must still fail Gate 3.
    scan_synth = RecordingScan()
    scan_synth.metadata["hc_teleop.x1l_action_completion"] = {
        "synthesized_hold_frames": 3,
        "nan_filled_frames": 0,
        "unfilled_action_frames": 0,
        "synthesize_silent_holds": "false",
    }
    scan_synth.joint_frame_ids["/action/joint_states"][""] = 200
    res_synth = checks.check_sources(scan_synth)
    assert any("synthesized_hold_frames=3" in f for f in res_synth.failures)
