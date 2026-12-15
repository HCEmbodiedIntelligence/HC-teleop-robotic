from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

from middleware.core.protocol import observed_grip_axis
try:
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Joy
except ModuleNotFoundError:
    @dataclass
    class _Stamp:
        sec: int = 0
        nanosec: int = 0

    @dataclass
    class _Header:
        stamp: _Stamp = field(default_factory=_Stamp)
        frame_id: str = ""

    @dataclass
    class _Point:
        x: float = 0.0
        y: float = 0.0
        z: float = 0.0

    @dataclass
    class _Quaternion:
        x: float = 0.0
        y: float = 0.0
        z: float = 0.0
        w: float = 1.0

    @dataclass
    class _Pose:
        position: _Point = field(default_factory=_Point)
        orientation: _Quaternion = field(default_factory=_Quaternion)

    @dataclass
    class PoseStamped:
        header: _Header = field(default_factory=_Header)
        pose: _Pose = field(default_factory=_Pose)

    @dataclass
    class Joy:
        header: _Header = field(default_factory=_Header)
        axes: list[float] = field(default_factory=list)
        buttons: list[int] = field(default_factory=list)


@dataclass(frozen=True)
class DecodedVrFrame:
    poses: dict[str, PoseStamped]
    inputs: dict[str, Joy]
    resume_requested: bool
    trigger_present: frozenset[str]
    sample_time: float | None = None
    input_mode: str | None = None


def decode_vr_frame(
    payload: str | dict, *, trigger_axis: int = 0, tag_right_grip=False
) -> DecodedVrFrame | None:
    """Convert the unified /vrdata JSON envelope into typed ROS inputs."""
    try:
        value = payload if isinstance(payload, dict) else json.loads(payload)
        if not isinstance(value, dict):
            return None
        tracking = value.get("tracking", {})
        poses = value.get("poses", {})
        inputs = value.get("inputs", {})
        if not all(isinstance(item, dict) for item in (tracking, poses, inputs)):
            return None

        received_ns = int(value.get("hc_received_ns", 0))
        sample_time = value.get("vr_timestamp")
        if received_ns < 0 or (sample_time is not None and not math.isfinite(float(sample_time))):
            return None
        sample_time = float(sample_time) if sample_time is not None else None
        stamp_sec, stamp_nanosec = divmod(received_ns, 1_000_000_000)
        decoded_poses: dict[str, PoseStamped] = {}
        for name in ("head", "left", "right"):
            source = poses.get(name)
            if not tracking.get(name) or not isinstance(source, dict):
                continue
            position = source.get("position")
            quaternion = source.get("quaternion")
            if not isinstance(position, list) or len(position) != 3:
                continue
            if not isinstance(quaternion, list) or len(quaternion) != 4:
                continue
            result = PoseStamped()
            result.header.stamp.sec = stamp_sec
            result.header.stamp.nanosec = stamp_nanosec
            pos_out = result.pose.position
            pos_out.x = float(position[0])
            pos_out.y = float(position[1])
            pos_out.z = float(position[2])
            orn_out = result.pose.orientation
            orn_out.x = float(quaternion[0])
            orn_out.y = float(quaternion[1])
            orn_out.z = float(quaternion[2])
            orn_out.w = float(quaternion[3])
            decoded_poses[name] = result

        decoded_inputs: dict[str, Joy] = {}
        trigger_present = set()
        resume_requested = False
        for side in ("left", "right"):
            source = inputs.get(side)
            if not isinstance(source, dict):
                continue
            primary = source.get("primary_axis", [0.0, 0.0])
            secondary = source.get("secondary_axis", [0.0, 0.0])
            if not isinstance(primary, list) or len(primary) != 2:
                continue
            if not isinstance(secondary, list) or len(secondary) != 2:
                continue
            held_mask = int(source.get("held_mask", 0))
            pressed_mask = int(source.get("pressed_mask", 0))
            resume_requested = resume_requested or bool(
                side == "right" and ((pressed_mask & 1) or (held_mask & 1))
            )
            joy = Joy()
            joy.header.stamp.sec = stamp_sec
            joy.header.stamp.nanosec = stamp_nanosec
            # Keep the Joy layout for other controls; availability below decides
            # whether an axis may drive a gripper.
            joy.axes = [
                float(source["trigger"]) if type(source.get("trigger")) in (int, float) else 0.0,
                float(source["grip"]) if type(source.get("grip")) in (int, float) else 0.0,
                float(primary[0]),
                float(primary[1]),
                float(secondary[0]),
                float(secondary[1]),
            ]
            joy.buttons = [
                int(bool(held_mask & (1 << index))) for index in range(11)
            ]
            if tag_right_grip and side == "right" and type(value.get("sequence")) is int and sample_time is not None:
                from middleware.platform_device.right_gripper import sample_tag
                joy.header.frame_id = sample_tag(value["sequence"], sample_time)
            decoded_inputs[side] = joy
            if observed_grip_axis(value, side, trigger_axis) is not None:
                trigger_present.add(side)
        input_mode = value.get("input_mode")
        return DecodedVrFrame(
            decoded_poses,
            decoded_inputs,
            resume_requested,
            frozenset(trigger_present),
            sample_time,
            input_mode if isinstance(input_mode, str) else None,
        )
    except (TypeError, ValueError, OverflowError, json.JSONDecodeError):
        return None
