"""Regression tests for P2 smooth clutch-release hold transition."""
from types import SimpleNamespace
from adapters.core.teleop_hold_clutch import TeleopHoldClutchMixin
from adapters.core.teleop_state import MeasuredHoldCadence


class _DummyNode(TeleopHoldClutchMixin):
    def __init__(self, joint_state, last_command):
        self.arms = {
            "right": SimpleNamespace(joint_names=("Joint6_R", "Joint7_R")),
            "left": SimpleNamespace(joint_names=("Joint6_L", "Joint7_L")),
        }
        self.arm_joint_names = ("Joint6_R", "Joint7_R", "Joint6_L", "Joint7_L")
        self.joint_state = dict(joint_state)
        self.last_command = dict(last_command)
        self.idle_holds = MeasuredHoldCadence(rate_hz=100.0)


def test_python_latched_arm_hold_ramps_smoothly_without_step_jump():
    # Simulate Joint7_R saturated at +1.5708 while measured OBS is +0.6128.
    node = _DummyNode(
        joint_state={"Joint6_R": 0.1, "Joint7_R": 0.6128, "Joint6_L": 0.0, "Joint7_L": 0.0},
        last_command={"Joint6_R": 0.1, "Joint7_R": 1.5708, "Joint6_L": 0.0, "Joint7_L": 0.0},
    )
    steps = []
    for _ in range(15):
        vals = node._latched_arm_hold_values()
        steps.append(vals["Joint7_R"])
        assert abs(vals["Joint7_R"] - node.last_command["Joint7_R"]) <= 0.08 + 1e-9
        node.last_command.update(vals)
    assert abs(steps[-1] - 0.6128) < 1e-9
    # Strictly monotonic convergence toward OBS (no sawtooth or overshoot)
    assert all(steps[i] >= steps[i + 1] for i in range(len(steps) - 1))
