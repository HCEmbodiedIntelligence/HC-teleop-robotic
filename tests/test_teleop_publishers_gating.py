"""Tests for subscriber-count gating on teleop_publishers."""
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from sensor_msgs.msg import Joy

from adapters.core.teleop_publishers import publish_hand_triggers, publish_target_poses


class _Clock:
    def now(self):
        return SimpleNamespace(to_msg=lambda: Time(sec=1, nanosec=0))


class _SubPub:
    def __init__(self, count: int | None):
        self._count = count
        self.messages = []
        if count is not None:
            self.get_subscription_count = lambda: self._count

    def publish(self, msg):
        self.messages.append(msg)


def _make_node(*, target_count=0, controller_count=0, trigger_count=0, intervention_active=False):
    link_calls = []

    def make_arm():
        return SimpleNamespace(base_index=0, ee_index=1, target_local=None)

    intervention = None
    if intervention_active:
        intervention_calls = []
        intervention = SimpleNamespace(
            active=True,
            calls=intervention_calls,
            poses=lambda msg, action_pose=None: intervention_calls.append((msg, action_pose)),
        )

    return SimpleNamespace(
        config={
            "arms": {"left": {"base_link": "base_link"}, "right": {"base_link": "base_link"}},
            "grippers": {"binary_trigger_threshold": 0.5, "trigger_axis": 0},
        },
        body_config={"include_in_controller_tasks": False},
        arms={"left": make_arm(), "right": make_arm()},
        external_ik=True,
        backend="v23",
        generic_task_base_indices={"left": 2, "right": 3},
        target_pub=_SubPub(target_count),
        controller_target_pub=_SubPub(controller_count),
        hand_trigger_pub=_SubPub(trigger_count),
        intervention=intervention,
        _arm_base_frame=lambda: "base_link",
        _link_pose=lambda idx: link_calls.append(idx) or ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
        _relative_pose=lambda a, b: ([0.1, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
        _world_pose=lambda a, b: ([0.1, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
        get_clock=lambda: _Clock(),
        _link_calls=link_calls,
    )


def test_publish_hand_triggers_gated_by_subscribers():
    joy = Joy(axes=[0.8])
    node = _make_node(trigger_count=0)
    publish_hand_triggers(node, {"left": joy}, frozenset({"left"}))
    assert node.hand_trigger_pub.messages == []

    node_sub = _make_node(trigger_count=1)
    publish_hand_triggers(node_sub, {"left": joy}, frozenset({"left"}))
    assert len(node_sub.hand_trigger_pub.messages) == 1

    node_mock = _make_node(trigger_count=None)
    publish_hand_triggers(node_mock, {"left": joy}, frozenset({"left"}))
    assert len(node_mock.hand_trigger_pub.messages) == 1


def test_publish_target_poses_skips_when_unsubscribed_unless_intervention():
    node = _make_node(target_count=0, controller_count=0, intervention_active=False)
    publish_target_poses(node)
    assert node._link_calls == []
    assert node.target_pub.messages == []
    assert node.controller_target_pub.messages == []

    node_t = _make_node(target_count=1, controller_count=0, intervention_active=False)
    publish_target_poses(node_t)
    assert len(node_t.target_pub.messages) == 1
    assert node_t.controller_target_pub.messages == []
    assert 2 not in node_t._link_calls and 3 not in node_t._link_calls

    node_i = _make_node(target_count=0, controller_count=0, intervention_active=True)
    publish_target_poses(node_i)
    assert len(node_i.intervention.calls) == 1
    assert node_i.target_pub.messages == []
    assert node_i.controller_target_pub.messages == []
