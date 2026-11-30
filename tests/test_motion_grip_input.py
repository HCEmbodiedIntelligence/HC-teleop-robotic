"""Motion VR and DAgger inputs are requests to the final driver owner."""
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.time import Time
from sensor_msgs.msg import Joy

from adapters.core.arm_teleop_node import RobotArmTeleopNode
from adapters.core.intervention import InterventionTeleop
from middleware.core.control.control_ownership import ControlToken
from middleware.core.robot.robot_api import RobotApiProfile

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(params=["x1", "HC_REALMAN", "openarmx"])
def hand(request):
    api = RobotApiProfile(ROOT / "adapters" / "robots" / request.param)
    arm = SimpleNamespace(active=True, reference_vr=object(), reference_local_ee=object(),
                          joy=Joy(axes=[.5]), trigger_present=False, grip_target=None)
    return SimpleNamespace(backend="motion", config=api.teleop, control=api.teleop["control"],
        arms={"right": arm}, grip_controllers={"right": "right"},
        motion_grips={"right": api.binary_grips["right_hand"]}, finger_pubs={"right": Mock()},
        homing=False, _input_fresh=lambda arm, now: True,
        _update_arm_target=Mock(), _publish_target_poses=Mock(), _publish_status=Mock(),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=time.time_ns())))


def test_ordinary_trigger_uses_a_single_logical_request(hand):
    arm = hand.arms["right"]
    command = {}
    def tick(trigger, present=True):
        arm.joy.axes[0] = trigger
        arm.trigger_present = present
        RobotArmTeleopNode._update_grippers(hand, command, time.monotonic())
    tick(0., present=False)
    tick(.5)
    pub = hand.finger_pubs["right"].publish
    pub.assert_not_called()
    tick(0.)
    tick(.58)
    tick(.6)
    tick(.41)
    tick(.4)
    assert [list(call.args[0].position) for call in pub.call_args_list] == [[0.], [0.], [1.], [1.], [0.]]
    for call in pub.call_args_list:
        msg = call.args[0]
        assert msg.name == [hand.motion_grips["right"].name] and not msg.header.frame_id
    assert not command  # No second hand command in the model/simulator auxiliary stream.


def test_manual_relative_grip_waits_for_intent_and_slews_to_its_binary_target(hand):
    owner = InterventionTeleop.__new__(InterventionTeleop)
    now = time.monotonic()
    tick = .01
    owner.node = hand
    owner.granted = owner.valid = True
    owner.token = ControlToken("local", "session", 3, "vr")
    owner.input = SimpleNamespace(pressed=True)
    owner.last_input = owner.permit_time = owner.last_hand_step = now
    owner.triggers = {"right": 0.}
    owner.grip_targets, owner.grippers, owner.relative_grips = {}, {}, {}
    owner.hand_feedback, owner.hand_commands = {}, {}
    hand.joint_state, hand.joint_state_source_ns = {}, 0
    owner.aux_pub, owner.owned_pub = Mock(), Mock()
    pub = hand.finger_pubs["right"].publish
    grip = hand.motion_grips["right"]
    owner.tick(now, True)
    pub.assert_not_called()
    # A native command is sufficient with no physical grip feedback at all.
    stamp = time.time_ns()
    owner.hand_commands.update({name:(q,stamp) for name,q in zip(grip.native_names,grip.opened)})
    owner.tick(now+tick, True)
    owner.triggers["right"] = .5
    owner.tick(now+2*tick, True)
    pub.assert_not_called()
    owner.triggers["right"] = 1.
    owner.tick(now+3*tick, True)
    msg = pub.call_args.args[0]
    assert msg.name == [grip.name,*grip.native_names] and msg.header.frame_id == owner.token.key()+"#"
    assert msg.position[0] == 1.
    max_step = hand.config["grippers"]["max_velocity"]*tick
    expected = [max(q-max_step,min(q+max_step,goal)) for q,goal in zip(grip.opened,grip.closed)]
    assert list(msg.position[1:]) == pytest.approx(expected, abs=1e-8)
    owner.triggers.clear()
    owner.tick(now+4*tick, True)
    assert pub.call_count == 1
    owner.triggers["right"] = 0.
    owner.tick(now+5*tick, True)
    assert pub.call_count == 2 and pub.call_args.args[0].position[0] == 0.
    owner.token = ControlToken("local", "session", 4, "motion")
    owner.tick(now+6*tick, True)
    assert pub.call_count == 2
    owner.aux_pub.publish.assert_not_called()
    owner.owned_pub.publish.assert_not_called()



def test_relative_takeover_at_partial_posture_requires_operator_to_move(hand):
    from adapters.core.intervention import RelativeGrip
    grip = hand.motion_grips["right"]
    start = [a + .75*(b-a) for a,b in zip(grip.opened,grip.closed)]
    control = RelativeGrip(grip, start, .75, hand.config["grippers"])
    step = hand.config["grippers"]["max_velocity"] * .01
    assert control.advance(.75, hand.config["grippers"], step) is None
    assert control.advance(1., hand.config["grippers"], step)[0] == 1.
