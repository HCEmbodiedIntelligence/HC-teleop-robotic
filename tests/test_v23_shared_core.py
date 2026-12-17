"""Offline regressions for the legacy v23 entry point and the Motion IK core."""

from pathlib import Path
import subprocess

import numpy as np
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
V23 = ROOT / "adapters/v23"


def test_v23_permit_boundary_with_pinned_and_current_motion_headers(tmp_path):
    """A checkout predating the shared header must enforce the same 300 ms cap."""
    source = tmp_path / "boundary.cpp"
    source.write_text(
        """
#include "v23_permit.hpp"
#include <cassert>
#include <limits>

int main() {
  using hc::motion::output_permit_fresh;
  assert(output_permit_fresh(0.299, 0.));
  assert(output_permit_fresh(0.300, 0.));
  assert(!output_permit_fresh(0.301, 0.));
  assert(!output_permit_fresh(0.999, 0.));
  assert(!output_permit_fresh(1., 2.));
  assert(!output_permit_fresh(std::numeric_limits<double>::quiet_NaN(), 0.));
}
""",
        encoding="utf-8",
    )
    for path in (tmp_path, ROOT / "src/humanoid_motion_server/include"):
        binary = tmp_path / "boundary"
        subprocess.run(
            ["g++", "-std=c++17", "-I", str(V23 / "cpp"), "-I", str(path),
             str(source), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


@pytest.mark.parametrize("robot", ("x1", "x1l"))
def test_v23_legacy_binding_matches_profile_order_and_python_ik(monkeypatch, robot):
    monkeypatch.syspath_prepend(str(V23 / "src"))
    import _v23_ik_cpp as cpp
    from controller_v2_3 import ControllerV23, TargetTransform

    profile = ROOT / "adapters/robots" / robot
    config = profile / "controller_v23.yml"
    arm = yaml.safe_load((profile / "arm_teleop.yaml").read_text(encoding="utf-8"))
    names = arm["arms"]["right"]["joint_names"] + arm["arms"]["left"]["joint_names"]
    home = [arm["robot"]["initial_joints"][name] for name in names]
    reference = ControllerV23(config)
    native = cpp.ControllerV23Cpp(str(config))
    assert list(native.free_joint_names) == reference.free_joint_names == names
    for controller in (reference, native):
        controller.update_joint_state(names, home)
        controller.reset_to_feedback()
    targets = {}
    for task in reference.pose_tasks:
        pose = reference.interface.relative_pose(task.root, task.frame, reference.q)
        targets[task.root, task.frame] = (pose.translation + [0.01, -0.01, 0.015], pose.rotation)
    reference.update_tf_targets({k: TargetTransform(*v) for k, v in targets.items()})
    native.update_tf_targets({k: cpp.TargetTransform(*v) for k, v in targets.items()})
    for _ in range(30):
        py_names, expected = reference.step()
        cpp_names, actual = native.step()
        assert py_names == list(cpp_names) == names
        np.testing.assert_allclose(actual, expected, atol=1e-9, rtol=1e-9)
        reference.update_joint_state(names, expected)
        native.update_joint_state(names, actual)
