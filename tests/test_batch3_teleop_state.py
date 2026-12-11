from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from adapters.core import collision_guard, teleop_publishers, teleop_tick_pipeline
from adapters.core.arm_teleop_node import RobotArmTeleopNode
from adapters.core.teleop_state import (
    ArmRuntime,
    ClutchHomingState,
    CollisionState,
    CommandPipelineState,
    HandRetargetState,
    TeleopState,
    get_state_field,
    set_state_field,
    state_group,
)


class _DummyNode(RobotArmTeleopNode):
    """Bypass ROS Node.__init__ to exercise TeleopState and StateAlias descriptors."""

    def __init__(self) -> None:
        self.state = TeleopState()
        self.config = {
            "arms": {"right": {"base_link": "zhi_Link"}, "left": {"base_link": "zhi_Link"}},
            "grippers": {"trigger_axis": 0},
        }
        self.control = {"pose_timeout": 0.5, "rate_hz": 100.0, "joint_state_timeout": 0.5}
        self.enabled = True
        self.hardware_ready = True
        self.homing = False
        self.control_source = "vr"
        self.source_feedback_pending = False
        self.stop_reason = ""
        self.backend = "v23"
        self.solver_stamp = 1.0
        self.generic_command_stamp = 1.0
        self.solver_message_count = 0
        self.generic_command_count = 0
        self.solver_rearm = SimpleNamespace(state="armed", blocked=False)
        self.body = SimpleNamespace(active=False, lift_error=0.0, pitch_error=0.0)
        self.arms = {
            side: ArmRuntime(
                name=side,
                joint_names=[f"j_{side}"],
                joint_indices=[1],
                dof_indices=[0],
                lower=np.array([-1.0]),
                upper=np.array([1.0]),
                ee_index=2,
                base_index=0,
            )
            for side in ("right", "left")
        }
        self.head_base_mode = "pose"
        self.last_status_publish = 0.0
        self.status_pub = SimpleNamespace(publish=Mock())
        self.get_logger = lambda: Mock()
        self._input_fresh = lambda _arm, _now: False
        self._clutch_pressed = lambda _arm: False


def test_teleop_state_composition_and_descriptor_aliases():
    node = _DummyNode()
    assert isinstance(node.state.command, CommandPipelineState)
    assert isinstance(node.state.clutch_homing, ClutchHomingState)
    assert isinstance(node.state.collision, CollisionState)
    assert isinstance(node.state.hand, HandRetargetState)

    # Descriptor reads & writes stay synchronized with self.state.
    node._manual_solver_seen = 42.5
    assert node.state.command.manual_solver_seen == 42.5
    node.state.collision.blocked = True
    assert node.collision_blocked is True
    node.homing = True
    assert node.state.clutch_homing.homing is True
    node.state.hand.last_binary_state["right"] = 1.0
    assert node._hand_last_binary_state["right"] == 1.0


def test_teleop_state_lazy_creation_on_uninitialized_instance():
    bare = RobotArmTeleopNode.__new__(RobotArmTeleopNode)
    assert "state" not in bare.__dict__
    bare.collision_blocked = True
    assert isinstance(bare.__dict__["state"], TeleopState)
    assert bare.state.collision.blocked is True


def test_cross_module_helpers_update_teleop_state_and_support_simplenamespace():
    node = _DummyNode()
    teleop_tick_pipeline.record_action_publish_gap(node, 1_000_000_000)
    teleop_tick_pipeline.record_action_publish_gap(node, 1_080_000_000)
    assert node.state.command.action_last_published_monotonic_ns == 1_080_000_000
    assert node.state.command.action_publish_gap_over_50ms_total == 1
    assert node.state.command.action_publish_gap_max_ms >= 80.0

    assert teleop_publishers.arm_base_frame(node) == "zhi_Link"
    assert node.state.command.arm_base_frame_id == "zhi_Link"

    node._clutch_solver_held = True
    teleop_publishers.publish_status(node, 10.0, True)
    assert node.state.command.last_status_transition_key is not None
    assert node.status_pub.publish.called

    # SimpleNamespace fallback stays intact for test stubs without TeleopState.
    stub = SimpleNamespace(_arm_base_frame_id=None)
    assert state_group(stub, "command") is None
    set_state_field(stub, "command", "arm_base_frame_id", "_arm_base_frame_id", "torso")
    assert get_state_field(stub, "command", "arm_base_frame_id", "_arm_base_frame_id") == "torso"
    assert collision_guard.collision_for_command(
        SimpleNamespace(collision_enabled=False, collision_pairs=[]), {}
    ) is None


def test_logical_grip_rate_limiter_passes_discrete_open_close_without_binary_joint():
    node = _DummyNode()
    now = 100.0
    assert (
        teleop_tick_pipeline._should_publish_hand_command(
            node, "right", now, binary_state=1.0
        )
        is True
    )
    # Same binary state at identical timestamp is throttled at 30 Hz.
    assert (
        teleop_tick_pipeline._should_publish_hand_command(
            node, "right", now, binary_state=1.0
        )
        is False
    )
    # Discrete logical release (1.0 -> 0.0) passes immediately even at same timestamp.
    assert (
        teleop_tick_pipeline._should_publish_hand_command(
            node, "right", now, binary_state=0.0
        )
        is True
    )
    assert node.state.hand.last_binary_state["right"] == 0.0
