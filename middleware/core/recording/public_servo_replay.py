"""Project verified public v23 ServoJ records through the existing native replay fence."""
import json
import math
import struct
from dataclasses import replace

from ..robot.binary_grip import BinaryGrip
from .public_servo import RECORDING_KEY, RECORDING_VERSION, SERVO_TYPES, public_servo_topics
from .recording_cdr import read_servo_joint_arrays, serialize_joint_state

ARM_OUTPUT = "/action/joint_states"


class PublicServoReplay:
    def __init__(self, session, active, profile, requested, remap):
        if session[RECORDING_KEY] != RECORDING_VERSION:
            raise ValueError("Unsupported public Servo recording version")
        if remap:
            raise ValueError("Public Servo drive replay cannot remap actuator endpoints")
        if active.get("robot_api_schema"):
            raise ValueError("Motion public Servo drive replay requires an isolated replay solver with an output fence")
        info = json.loads(active.get("robot_api_info") or "{}")
        recorded = json.loads(session.get("robot_api_info") or "{}")
        if (not profile or profile != info.get("profile_id") or profile != session.get("profile_id")
                or info.get("schema") != "hc-robot-api/v1" or not info.get("revision")
                or any(recorded.get(k) != info.get(k) for k in ("schema", "profile_id", "revision"))):
            raise ValueError("Public Servo replay requires the matching active v23 profile revision")
        self.requested = None if requested is None else set(requested)
        self.joints = {j["public_name"]: j for j in info["joints"]}
        self.groups = {}
        self.group_names = {}
        self.hands = {}
        self.destinations = {}
        endpoints = public_servo_topics(info)
        for group, spec in info["groups"].items():
            topic = spec.get("endpoints", {}).get("servo_j")
            if not topic or endpoints.get(topic) != SERVO_TYPES["servo_j"]:
                continue
            self.groups[topic] = frozenset(spec["joint_names"])
            self.group_names[topic] = group
            if spec.get("command_semantics") == "binary_grasp":
                hand = BinaryGrip.from_description(spec["joint_names"][0], spec["grip_calibration"])
                target = spec["native_command_topic"]
                self.hands[topic] = hand
                self.destinations[topic] = target
            else:
                self.destinations[topic] = ARM_OUTPUT

    def select(self, reader):
        summary = reader.get_summary()
        counts = summary.statistics.channel_message_counts
        seen = set()
        for key, channel in summary.channels.items():
            if not counts.get(key) or not channel.topic.startswith("/control/motion/"):
                continue
            if not channel.topic.endswith(("/servo_j", "/servo_p")):
                continue
            if channel.topic not in self.groups:
                raise ValueError(f"No fenced v23 public Servo replay route for {channel.topic}")
            if channel.message_encoding != "cdr" or summary.schemas[channel.schema_id].name != SERVO_TYPES["servo_j"]:
                raise ValueError(f"Unexpected public ServoJ message encoding or type on {channel.topic}")
            seen.add(channel.topic)
        selected = seen if self.requested is None else self.requested
        if not selected or not selected <= seen:
            raise ValueError("Public Servo replay requires nonempty recorded public Servo channels")
        return {topic: self.destinations[topic] for topic in sorted(selected)}

    def convert(self, topic, raw):
        names, pos, velocity, effort, endian = read_servo_joint_arrays(raw)
        if (not names or len(pos) != len(names) or len(set(names)) != len(names)
                or not self.groups[topic].issuperset(names)
                or any(len(v) not in (0, len(names)) for v in (velocity, effort))
                or not all(math.isfinite(x) for axis in (pos, velocity, effort) for x in axis)):
            raise ValueError(f"Invalid public ServoJ axes or values on {topic}")
        if topic in self.hands:
            hand = self.hands[topic]
            if names != (hand.name,) or velocity or effort:
                raise ValueError(f"Expected one binary hand target on {topic}")
            if pos[0] not in (0., 1.):
                raise ValueError(f"{hand.name} must be 0 (open) or 1 (closed)")
            # Transfer only the public bit. The live v23 control worker owns the driver route and calibration.
        else:
            axes = [self.joints[name] for name in names]
            names = [j["model_name"] for j in axes]
            for j, value in zip(axes, pos):
                limits = j.get("limits", {})
                if ((limits.get("lower") is not None and value < limits["lower"] - 1e-9)
                        or (limits.get("upper") is not None and value > limits["upper"] + 1e-9)):
                    raise ValueError(f"Public ServoJ target outside limits for {j['public_name']}")
            pos = [q * j["scale"] + j["offset"] for q, j in zip(pos, axes)]
            velocity = [v * j["scale"] for v, j in zip(velocity, axes)]
            effort = [e / j["scale"] for e, j in zip(effort, axes)]
        sec, ns = struct.unpack_from(endian + "iI", raw, 4)
        return serialize_joint_state(sec, ns, "", names, pos, velocity, effort)

    def messages(self, reader, topics):
        for schema, channel, message in reader.iter_messages(topics=topics):
            yield schema, channel, replace(message, data=self.convert(channel.topic, message.data))
