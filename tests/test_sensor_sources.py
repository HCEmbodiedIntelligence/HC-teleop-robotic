"""No physical actuator, ROS graph or installed config is needed."""
import copy
import json
from pathlib import Path

import pytest
import yaml

from middleware.core.recording.sensor_sources import GROUPS, apply_sources, configure_sources, parse_policy

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "adapters/robots/x1"
BASE = yaml.safe_load((PROFILE / "middleware.yaml").read_text())["ros"]


def selected(config):
    return {i["topic"] for i in config["subscriptions"] if i["enabled"] and "record" in i["outputs"]}


def test_discovery_only_adds_complete_known_groups_and_preserves_requirements():
    ros = copy.deepcopy(BASE)
    before = selected(ros)
    found = set(GROUPS["left_wrist"]) | {next(iter(GROUPS["right_wrist"]))}
    policies, _ = parse_policy({})
    sources = apply_sources(ros, policies, found)
    assert sources == {"hands": "off", "left_wrist": "physical", "right_wrist": "off"}
    assert selected(ros) == before | set(GROUPS["left_wrist"])
    # Losing a source must not downgrade an enabled input to optional.
    assert apply_sources(ros, policies, set())["left_wrist"] == "physical"
    assert selected(ros) == before | set(GROUPS["left_wrist"])


def test_demo_tags_all_nine_channels_keeps_observations_and_never_selects_hand_actions():
    ros = copy.deepcopy(BASE)
    requested = {name: "simulated" for name in GROUPS}
    assert apply_sources(ros, requested, set()) == requested
    demo = [i for i in ros["subscriptions"] if i["topic"].startswith("/simulated/")]
    assert len(demo) == 9
    assert all(i["outputs"] == ["record"] and i["enabled"] for i in demo)
    assert "/observation/joint_states" in selected(ros)
    assert "/action/joint_states" in selected(ros)
    assert "/action/left_hand/joint_states" not in selected(ros)
    assert "/action/right_hand/joint_states" not in selected(ros)
    assert "/observation/hands/joint_states" not in selected(ros)


def test_disabled_only_changes_recording_and_profile_is_unchanged():
    ros = copy.deepcopy(BASE)
    apply_sources(ros, {k: "profile" for k in GROUPS}, set())
    assert ros == BASE
    apply_sources(ros, {"hands": "disabled", "right_wrist": "physical"}, set())
    action = next(i for i in ros["subscriptions"] if i["topic"] == "/action/left_hand/joint_states")
    assert action["enabled"] and "websocket" in action["outputs"]
    assert set(GROUPS["right_wrist"]) <= selected(ros)
    assert not set(GROUPS["left_wrist"]) & selected(ros)


@pytest.mark.parametrize("bad", [{"foo": 1}, {"hands": "demo"}, {"hands": False}, [],
                                  {"discovery_sec": -1}, {"discovery_sec": float("nan")}])
def test_bad_policy_is_not_silently_accepted(bad):
    with pytest.raises(ValueError):
        parse_policy(bad)


def test_source_metadata_matches_final_config(monkeypatch, tmp_path):
    monkeypatch.setenv("HC_TELEOP_CONFIG_DIR", str(tmp_path))
    monkeypatch.setenv("HC_RUNTIME_MODE", "teleop")
    (tmp_path / "sensors.yaml").write_text("hands: simulated\nleft_wrist: disabled\nright_wrist: disabled\n")
    config = {"ros": copy.deepcopy(BASE), "robot_profiles": {"active": "x1", "root": str(PROFILE.parent)}}
    meta = configure_sources(config, tmp_path)
    assert json.loads(meta["sensor_sources"]) == dict(hands="simulated", left_wrist="off", right_wrist="off")
    assert "/simulated/observation/hands/joint_states" in selected(config["ros"])
    monkeypatch.setenv("HC_RUNTIME_MODE", "simulation")
    assert configure_sources(config, tmp_path) == {}
