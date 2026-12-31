"""Choose optional recording inputs once at startup, never change actuator routing."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import time

import yaml

from ..control.topic_health import DEFAULT_TOPIC_STANDARDS
from ..host_state import site_root

PREFIX = "/simulated"
HAND = "/observation/hands/joint_states"
CAMERA_TYPES = {"color/compressed": "sensor_msgs/msg/CompressedImage",
                "depth/compressed": "sensor_msgs/msg/CompressedImage",
                "camera_info": "sensor_msgs/msg/CameraInfo",
                "extrinsics": "geometry_msgs/msg/TransformStamped"}
GROUPS = {"hands": {HAND: "sensor_msgs/msg/JointState"}, **{
    group: {f"/observation/cameras/{group}/{key}": kind for key, kind in CAMERA_TYPES.items()}
    for group in ("left_wrist", "right_wrist")}}
HAND_ACTIONS = {f"/action/{side}_hand/joint_states" for side in ("left", "right")}


def parse_policy(data):
    if not isinstance(data, dict) or data.keys() - GROUPS.keys() - {"discovery_sec"}:
        raise ValueError("sensors.yaml: invalid sensor configuration or unknown keys")
    policy = {group: data.get(group, "auto") for group in GROUPS}
    for name, mode in policy.items():
        if mode not in ("auto", "profile", "physical", "disabled", "simulated"):
            raise ValueError(f"sensors.yaml: invalid {name} mode: {mode!r}")
    seconds = data.get("discovery_sec", 3)
    if type(seconds) not in (int, float) or not math.isfinite(seconds) or not 0 < seconds <= 30:
        raise ValueError("sensors.yaml: discovery_sec must be in (0, 30]")
    return policy, seconds


def discover(expected, seconds):
    """Query publishers only. Actual data rates and freshness are checked at preflight."""
    import rclpy
    probe = rclpy.create_node("hc_teleop_sensor_probe", enable_rosout=False, start_parameter_services=False)
    try:
        deadline = time.monotonic() + seconds
        while True:
            found = {topic for topic, kind in expected.items()
                     if {p.topic_type for p in probe.get_publishers_info_by_topic(topic)} == {kind}}
            remaining = deadline - time.monotonic()
            if len(found) == len(expected) or remaining <= 0:
                return found
            time.sleep(min(.15, remaining))
    finally:
        probe.destroy_node()


def apply_sources(ros, policy, found):
    items = ros["subscriptions"]
    by_topic = {i["topic"]: i for i in items}
    if len(by_topic) != len(items) or any(t.startswith(PREFIX + "/") for t in by_topic):
        raise ValueError("sensors.yaml: duplicate or reserved simulated topic")
    sources = {}
    for group, required in GROUPS.items():
        mode = policy.get(group, "profile")
        selected = [t for t in required if t in by_topic and by_topic[t].get("enabled", True)
                    and "record" in by_topic[t].get("outputs", [])]
        compatible = all(by_topic.get(t, {}).get("type") == kind for t, kind in required.items())
        if mode == "auto":
            # Preserve both explicit selections and deliberate partial camera layouts.
            mode = ("physical" if compatible and not selected and required.keys() <= found else "profile")
        if mode == "profile":
            sources[group] = "physical" if selected else "off"
            continue
        if mode != "disabled" and not compatible:
            raise ValueError(f"sensors.yaml: {group} does not match this robot's topic schema")
        sources[group] = mode if mode != "disabled" else "off"
        if mode in ("disabled", "simulated"):
            for topic in required.keys() | (HAND_ACTIONS if group == "hands" else set()):
                if topic in by_topic:
                    item = by_topic[topic]
                    item["outputs"] = [o for o in item["outputs"] if o != "record"]
        if mode == "disabled":
            continue
        for topic, kind in required.items():
            item = by_topic[topic]
            if mode == "physical":
                item["enabled"] = True
                if "record" not in item["outputs"]:
                    item["outputs"].append("record")
            else:
                items.append(dict(topic=PREFIX + topic, type=kind, enabled=True, outputs=["record"],
                                  description=f"模拟 {group} · {topic.rsplit('/', 1)[-1]}",
                                  max_hz=0., event_max_hz=0., **DEFAULT_TOPIC_STANDARDS[topic]))
    return sources


def configure_sources(config: dict, config_dir: Path) -> dict[str, str]:
    """Mutate Runtime's private config copy before freezing recording metadata."""
    path = site_root() / "sensors.yaml"
    ros = config["ros"]
    if os.environ.get("HC_RUNTIME_MODE") != "teleop" or not ros.get("enabled", True) or not path.is_file():
        return {}
    policy, seconds = parse_policy(yaml.safe_load(path.read_text(encoding="utf-8")))
    expected = {topic: kind for group, topics in GROUPS.items() if policy[group] == "auto"
                for topic, kind in topics.items()}
    found = discover(expected, seconds) if expected else set()
    sources = apply_sources(ros, policy, found)
    if "simulated" in sources.values():
        ros["_local_sensor_demo"] = True
    if sources["hands"] == "simulated":
        from ..robot.robot_api import selected_profile
        from .simulated_sensors import load_hands
        profile = selected_profile(config, config_dir)
        load_hands(profile)  # Validate before bringing up any control or recording workers.
        ros["_simulated_hand_profile"] = str(profile)
    return {"sensor_sources": json.dumps(sources, sort_keys=True),
            "sensor_publishers_at_start": json.dumps(sorted(found))}
