"""Regression tests for single-source motion_limits config in middleware.yaml & ownership broadcast."""

from __future__ import annotations

import json
from pathlib import Path

from middleware.core.config import ConfigStore

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_x1_and_x1l_profiles_define_complete_single_source_motion_limits(tmp_path: Path, monkeypatch) -> None:
    local_state = tmp_path / "local_state.yaml"
    monkeypatch.setenv("HC_LOCAL_STATE_FILE", str(local_state))
    tracked_cfg = REPO_ROOT / "middleware" / "config.yaml"

    for profile_id in ("x1", "x1l"):
        monkeypatch.setenv("HC_ROBOT_NAME", profile_id)
        cfg = ConfigStore(tracked_cfg).load()
        interv = cfg["ros"]["intervention"]
        assert interv["first_point_jump_rad"] == 0.5
        assert interv["max_target_error_rad"] == 0.3
        assert interv["max_arm_velocity_rad_s"] == 2.0
        assert interv["max_arm_acceleration_rad_s2"] == 3.0


def test_ownership_status_broadcasts_motion_limits() -> None:
    from unittest.mock import Mock
    from middleware.core.control.ownership_ros_wire import OwnershipRosWiring
    from tests.test_legacy_control import Rig

    rig = Rig()
    rig.bridge._ownership_callback_group = None
    rig.bridge._status_callback_group = None
    rig.bridge.config["intervention"] = {
        "first_point_jump_rad": 0.45,
        "max_target_error_rad": 0.28,
        "max_arm_velocity_rad_s": 1.8,
        "max_arm_acceleration_rad_s2": 3.5,
    }
    ow = OwnershipRosWiring(rig.bridge, rig.boundary.node, {}, Mock(), Mock(), [])
    rig.wire.clear()
    ow._state_last = 0.0
    ow.publish_status()
    ownership_msgs = [msg for topic, msg in rig.wire if topic == "/status/control/ownership"]
    assert ownership_msgs, "Expected /status/control/ownership broadcast"
    payload = json.loads(ownership_msgs[-1].data)
    assert payload["motion_limits"] == {
        "first_point_jump_rad": 0.45,
        "max_target_error_rad": 0.28,
        "max_arm_velocity_rad_s": 1.8,
        "max_arm_acceleration_rad_s2": 3.5,
    }

