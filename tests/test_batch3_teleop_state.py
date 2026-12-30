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


def test_joint_feedback_override_is_scoped_to_the_v23_full_body_reader(monkeypatch):
    from rclpy.qos import HistoryPolicy, ReliabilityPolicy, qos_profile_sensor_data

    def interfaces(backend, full_body, mode):
        monkeypatch.setenv("HC_V23_JOINT_FEEDBACK_QOS", mode)
        # Capture interface declarations only. Never construct a ROS node or executor.
        node = Mock(
            backend=backend, cpp_full_body_active=full_body,
            _command_node=None, _aux_node=None, _start_control_services=False,
            head_base_follower=None, grip_controllers=(), external_ik=True,
            config={"grippers": {}}, body_config={"base_command_topic": "/base"},
            control=dict(command_topic="/commands", joint_state_topic="/feedback",
                         target_pose_topic="/target", status_topic="/status",
                         safety_stop_topic="/stop", enable_topic="/enable", rate_hz=100),
        )
        RobotArmTeleopNode._init_ros_interfaces(node, {})
        readers = {c.args[1]: c.args[3] for c in node.create_subscription.call_args_list}
        writers = {c.args[1]: c.args[2] for c in node.create_publisher.call_args_list}
        return readers, writers, node.get_logger()

    default, writers, default_logger = interfaces("v23", True, "")
    assert default.pop("/feedback").reliability == ReliabilityPolicy.RELIABLE
    changed, changed_writers, logger = interfaces("v23", True, " BEST_EFFORT ")
    feedback = changed.pop("/feedback")
    assert feedback.reliability == ReliabilityPolicy.BEST_EFFORT
    assert feedback.history == HistoryPolicy.KEEP_LAST and feedback.depth == 1
    assert "QoS=reliable" in default_logger.info.call_args.args[0]
    assert "QoS=best_effort" in logger.info.call_args.args[0]
    assert changed == default
    assert changed_writers == writers
    assert writers["/commands"].reliability == ReliabilityPolicy.RELIABLE
    assert writers["/commands"].depth == 4
    for backend in ("generic", "v23"):
        readers, _, _ = interfaces(backend, False, "best_effort")
        assert readers["/feedback"].reliability == ReliabilityPolicy.RELIABLE
    readers, _, _ = interfaces("motion", False, "best_effort")
    assert readers["/feedback"] is qos_profile_sensor_data


def test_v23_feedback_warning_follows_the_existing_reset():
    node = _DummyNode()
    node.cpp_full_body_active = True
    node.get_logger = Mock()
    node.get_clock = Mock()
    node.get_clock().now().nanoseconds = 1_250_000_000
    node.joint_state_source_ns = 1_000_000_000
    node.joint_state_stamp = 1.0
    node._monotonic = lambda: 1.5
    node._homing_joint_names = lambda: ["L"]
    node.joint_state = {"L": 0.0}
    node._reset_control_references = Mock()
    assert node._ensure_vr_feedback() is True
    node._reset_control_references.assert_not_called()
    node.get_logger().warning.assert_not_called()

    def fence():
        node.get_logger().warning.assert_not_called()
        node.source_feedback_pending = True
        node.source_cutoff_ns = node.get_clock().now().nanoseconds

    node._reset_control_references.side_effect = fence
    node.get_clock().now().nanoseconds += 1
    assert node._ensure_vr_feedback() is False
    assert node.source_feedback_pending
    node._reset_control_references.assert_called_once()
    assert "reason=stale_source" in node.get_logger().warning.call_args.args[0]
