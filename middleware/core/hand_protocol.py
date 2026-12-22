"""PICH v1 26-joint bare-hand binary decoder, assembler and /vrhand serializer."""
from __future__ import annotations

import json
import math
import struct
from dataclasses import dataclass
from typing import Any


# PICH v1: 26-joint bare-hand tracking UDP protocol (807 bytes, little-endian).
HAND_MAGIC = b"PICH"
HAND_PROTOCOL_VERSION = 1
HAND_DEFAULT_PORT = 5008
HAND_JOINT_COUNT = 26
HAND_PACKET_FORMAT = "<4sBBIdBBfB7f26B182f"
HAND_PACKET_SIZE = struct.calcsize(HAND_PACKET_FORMAT)

HAND_FLAG_TRACKED = 1 << 0
HAND_FLAG_AIM_VALID = 1 << 1
HAND_FLAG_INDEX_PINCHING = 1 << 2
HAND_FLAG_MIDDLE_PINCHING = 1 << 3
HAND_FLAG_RING_PINCHING = 1 << 4
HAND_FLAG_LITTLE_PINCHING = 1 << 5
HAND_FLAG_RAY_TOUCHED = 1 << 6
HAND_FLAG_STOP_PACKET = 1 << 7

HAND_CTRL_ARM_FOLLOW_ENABLED = 1 << 0
HAND_CTRL_ARM_FOLLOW_PRESSED = 1 << 1
HAND_CTRL_ARM_FOLLOW_RELEASED = 1 << 2
HAND_CTRL_BOTH_DORSAL_UP = 1 << 3
HAND_CTRL_BOTH_FIST_ARMED = 1 << 4
HAND_CTRL_ROBOT_HOME_TRIGGERED = 1 << 5
HAND_CTRL_PALMS_TOGETHER_HOLDING = 1 << 6

HAND_JOINT_ORIENTATION_VALID = 1 << 0
HAND_JOINT_POSITION_VALID = 1 << 1
HAND_JOINT_ORIENTATION_TRACKED = 1 << 2
HAND_JOINT_POSITION_TRACKED = 1 << 3

HAND_JOINT_PALM = 0
HAND_JOINT_WRIST = 1
HAND_JOINT_THUMB_TIP = 5
HAND_JOINT_INDEX_TIP = 10

HAND_JOINT_NAMES: tuple[str, ...] = (
    "Palm",
    "Wrist",
    "ThumbMetacarpal",
    "ThumbProximal",
    "ThumbDistal",
    "ThumbTip",
    "IndexMetacarpal",
    "IndexProximal",
    "IndexIntermediate",
    "IndexDistal",
    "IndexTip",
    "MiddleMetacarpal",
    "MiddleProximal",
    "MiddleIntermediate",
    "MiddleDistal",
    "MiddleTip",
    "RingMetacarpal",
    "RingProximal",
    "RingIntermediate",
    "RingDistal",
    "RingTip",
    "LittleMetacarpal",
    "LittleProximal",
    "LittleIntermediate",
    "LittleDistal",
    "LittleTip",
)


@dataclass(frozen=True)
class HandJoint:
    status: int
    pose: Pose

    def as_dict(self) -> dict[str, Any]:
        return {
            "status": self.status,
            "position": list(self.pose.position),
            "quaternion": list(self.pose.quaternion),
        }


@dataclass(frozen=True)
class HandPacket:
    protocol_version: int
    hand_side: int
    sequence: int
    vr_timestamp: float
    flags: int
    control_flags: int
    hand_scale: float
    joint_count: int
    head: Pose
    joints: tuple[HandJoint, ...]

    @property
    def side_name(self) -> str:
        return "left" if self.hand_side == 0 else "right"

    @property
    def tracked(self) -> bool:
        return bool(self.flags & HAND_FLAG_TRACKED)

    @property
    def stop_packet(self) -> bool:
        return bool(self.flags & HAND_FLAG_STOP_PACKET)

    @property
    def index_pinching(self) -> bool:
        return bool(self.flags & HAND_FLAG_INDEX_PINCHING)

    @property
    def arm_follow_enabled(self) -> bool:
        return bool(self.control_flags & HAND_CTRL_ARM_FOLLOW_ENABLED)

    @property
    def arm_follow_pressed(self) -> bool:
        return bool(self.control_flags & HAND_CTRL_ARM_FOLLOW_PRESSED)

    @property
    def arm_follow_released(self) -> bool:
        return bool(self.control_flags & HAND_CTRL_ARM_FOLLOW_RELEASED)

    @property
    def both_dorsal_up(self) -> bool:
        return bool(self.control_flags & HAND_CTRL_BOTH_DORSAL_UP)

    @property
    def both_fist_armed(self) -> bool:
        return bool(self.control_flags & HAND_CTRL_BOTH_FIST_ARMED)

    @property
    def robot_home_triggered(self) -> bool:
        return bool(self.control_flags & HAND_CTRL_ROBOT_HOME_TRIGGERED)

    @property
    def palms_together_holding(self) -> bool:
        return bool(self.control_flags & HAND_CTRL_PALMS_TOGETHER_HOLDING)

    def wrist_or_palm_pose(self) -> tuple[Pose, bool]:
        for idx in (HAND_JOINT_WRIST, HAND_JOINT_PALM):
            if idx < len(self.joints):
                joint = self.joints[idx]
                if (joint.status & HAND_JOINT_POSITION_VALID) != 0 and _valid_quaternion(joint.pose):
                    return joint.pose, True
        return IDENTITY_POSE, False

    def _scalar_fields(self) -> dict[str, Any]:
        flags = self.flags
        c_flags = self.control_flags
        return {
            "protocol_version": self.protocol_version,
            "hand_side": self.hand_side,
            "side": self.side_name,
            "sequence": self.sequence,
            "vr_timestamp": self.vr_timestamp,
            "flags": flags,
            "tracked": bool(flags & HAND_FLAG_TRACKED),
            "aim_valid": bool(flags & HAND_FLAG_AIM_VALID),
            "index_pinching": bool(flags & HAND_FLAG_INDEX_PINCHING),
            "middle_pinching": bool(flags & HAND_FLAG_MIDDLE_PINCHING),
            "ring_pinching": bool(flags & HAND_FLAG_RING_PINCHING),
            "little_pinching": bool(flags & HAND_FLAG_LITTLE_PINCHING),
            "ray_touched": bool(flags & HAND_FLAG_RAY_TOUCHED),
            "stop_packet": bool(flags & HAND_FLAG_STOP_PACKET),
            "control_flags": c_flags,
            "arm_follow_enabled": bool(c_flags & HAND_CTRL_ARM_FOLLOW_ENABLED),
            "arm_follow_pressed": bool(c_flags & HAND_CTRL_ARM_FOLLOW_PRESSED),
            "arm_follow_released": bool(c_flags & HAND_CTRL_ARM_FOLLOW_RELEASED),
            "both_dorsal_up": bool(c_flags & HAND_CTRL_BOTH_DORSAL_UP),
            "both_fist_armed": bool(c_flags & HAND_CTRL_BOTH_FIST_ARMED),
            "robot_home_triggered": bool(c_flags & HAND_CTRL_ROBOT_HOME_TRIGGERED),
            "palms_together_holding": bool(c_flags & HAND_CTRL_PALMS_TOGETHER_HOLDING),
            "hand_scale": self.hand_scale,
            "joint_count": self.joint_count,
        }

    def as_dict(self) -> dict[str, Any]:
        result = self._scalar_fields()
        result["head"] = {
            "position": list(self.head.position),
            "quaternion": list(self.head.quaternion),
        }
        result["joints"] = [
            {
                "name": HAND_JOINT_NAMES[idx],
                "status": joint.status,
                "position": list(joint.pose.position),
                "quaternion": list(joint.pose.quaternion),
            }
            for idx, joint in enumerate(self.joints[: self.joint_count])
        ]
        return result

    def as_compact_dict(self) -> dict[str, Any]:
        """Flat array representation for low-overhead /vrhand serialization."""
        result = self._scalar_fields()
        joints = self.joints[: self.joint_count]
        statuses = [joint.status for joint in joints]
        positions: list[float] = []
        extend_pos = positions.extend
        for joint in joints:
            extend_pos(joint.pose.position)
        result["joint_statuses"] = statuses
        result["joint_positions"] = positions
        return result


def decode_hand_packet(packet: bytes) -> HandPacket:
    if len(packet) != HAND_PACKET_SIZE:
        raise PacketError(
            f"expected {HAND_PACKET_SIZE} bytes for PICH v1, received {len(packet)}"
        )
    try:
        unpacked = struct.unpack(HAND_PACKET_FORMAT, packet)
    except struct.error as exc:
        raise PacketError(str(exc)) from exc

    (
        magic,
        version,
        hand_side,
        sequence,
        vr_timestamp,
        flags,
        control_flags,
        hand_scale,
        joint_count,
    ) = unpacked[:9]
    if magic != HAND_MAGIC:
        raise PacketError("invalid hand packet magic")
    if version != HAND_PROTOCOL_VERSION:
        raise PacketError(f"unsupported hand protocol version: {version}")
    if hand_side not in (0, 1):
        raise PacketError(f"invalid hand side: {hand_side}")
    if not (1 <= joint_count <= HAND_JOINT_COUNT):
        raise PacketError(f"invalid hand joint count: {joint_count}")

    head_values = unpacked[9:16]
    status_offset = 16
    pose_offset = status_offset + HAND_JOINT_COUNT
    statuses = unpacked[status_offset:pose_offset]
    flat_poses = unpacked[pose_offset:]

    if (
        not math.isfinite(vr_timestamp)
        or not math.isfinite(hand_scale)
        or not all(math.isfinite(value) for value in head_values)
        or not all(math.isfinite(value) for value in flat_poses)
    ):
        raise PacketError("hand packet contains a non-finite number")

    joints = tuple(
        HandJoint(status=statuses[i], pose=_pose(flat_poses, i * 7))
        for i in range(HAND_JOINT_COUNT)
    )
    return HandPacket(
        protocol_version=version,
        hand_side=hand_side,
        sequence=sequence,
        vr_timestamp=vr_timestamp,
        flags=flags,
        control_flags=control_flags,
        hand_scale=hand_scale,
        joint_count=joint_count,
        head=_pose(head_values, 0),
        joints=joints,
    )


class HandFrameAssembler:
    """Pair left/right PICH v1 packets into fused PosePackets and /vrhand snapshots."""

    def __init__(
        self,
        *,
        home_settle_seconds: float = 0.04,
        home_pulse_seconds: float = 0.15,
    ) -> None:
        self._home_settle_seconds = max(0.0, float(home_settle_seconds))
        self._home_pulse_seconds = max(0.02, float(home_pulse_seconds))
        self._last_seq: list[int | None] = [None, None]
        self._latest: list[tuple[HandPacket, float] | None] = [None, None]
        self._last_emitted_right_seq: int | None = None
        self._out_sequence: int = 0
        self._prev_arm_follow: bool = False
        self._prev_pinch: list[bool] = [False, False]
        self._pending_arm_follow_pressed: bool = False
        self._pending_arm_follow_released: bool = False
        self._pending_robot_home: bool = False
        self._home_pulse_start: float | None = None
        self._home_pulse_end: float | None = None
        self._session_resumed: bool = False
        self.home_trigger_count: int = 0

    def reset(self, clear_session: bool = True) -> None:
        self._latest = [None, None]
        self._last_emitted_right_seq = None
        self._prev_arm_follow = False
        self._prev_pinch = [False, False]
        self._pending_arm_follow_pressed = False
        self._pending_arm_follow_released = False
        self._pending_robot_home = False
        self._home_pulse_start = None
        self._home_pulse_end = None
        self._session_resumed = False
        if clear_session:
            self._last_seq = [None, None]

    def on_sender_changed(self) -> None:
        self.reset(clear_session=True)

    def ingest(
        self,
        packet: HandPacket,
        now: float,
        *,
        max_hand_age_s: float = 0.25,
    ) -> tuple[bool, int, PosePacket | None, bool]:
        side = packet.hand_side
        if not is_sequence_newer(packet.sequence, self._last_seq[side]):
            return False, 0, None, False

        lost = packet_loss_count(packet.sequence, self._last_seq[side])
        self._last_seq[side] = packet.sequence

        if packet.stop_packet:
            released = packet.arm_follow_released or self._prev_arm_follow
            right_released_mask = (1 << 2) if released else 0
            self._out_sequence = (self._out_sequence + 1) & 0xFFFFFFFF
            head_pose = packet.head if _valid_quaternion(packet.head) else IDENTITY_POSE
            stop_pose = PosePacket(
                protocol_version=PROTOCOL_VERSION,
                sequence=self._out_sequence,
                vr_timestamp=packet.vr_timestamp,
                flags=0,
                head=head_pose,
                left=IDENTITY_POSE,
                right=IDENTITY_POSE,
                left_input=ControllerInput(),
                right_input=ControllerInput(released_mask=right_released_mask),
            )
            self.reset(clear_session=True)
            return True, lost, stop_pose, True

        self._latest[side] = (packet, now)
        if packet.arm_follow_pressed:
            self._pending_arm_follow_pressed = True
        if packet.arm_follow_released:
            self._pending_arm_follow_released = True
        if packet.robot_home_triggered:
            self._pending_robot_home = True

        right_entry = self._latest[1]
        if side == 1:
            should_emit = True
        else:
            right_stale = right_entry is None or (now - right_entry[1]) > 0.05
            right_missed = (
                self._last_emitted_right_seq is not None
                and is_sequence_newer(
                    packet.sequence, (self._last_emitted_right_seq + 1) & 0xFFFFFFFF
                )
            )
            should_emit = right_stale or right_missed

        if not should_emit:
            return True, lost, None, False

        left_entry = self._latest[0]
        left_pkt, left_ts = left_entry if left_entry is not None else (None, 0.0)
        right_pkt, right_ts = right_entry if right_entry is not None else (None, 0.0)
        left_fresh = left_pkt is not None and (now - left_ts) <= max_hand_age_s
        right_fresh = right_pkt is not None and (now - right_ts) <= max_hand_age_s

        head_valid = _valid_quaternion(packet.head)
        head_pose = packet.head if head_valid else IDENTITY_POSE
        left_pose, left_ok = (
            left_pkt.wrist_or_palm_pose()
            if (left_fresh and left_pkt is not None and left_pkt.tracked)
            else (IDENTITY_POSE, False)
        )
        right_pose, right_ok = (
            right_pkt.wrist_or_palm_pose()
            if (right_fresh and right_pkt is not None and right_pkt.tracked)
            else (IDENTITY_POSE, False)
        )

        flags = (
            (HEAD_TRACKED_FLAG if head_valid else 0)
            | (LEFT_TRACKED_FLAG if left_ok else 0)
            | (RIGHT_TRACKED_FLAG if right_ok else 0)
        )

        left_pinch = bool(left_fresh and left_pkt is not None and left_pkt.tracked and left_pkt.index_pinching)
        right_pinch = bool(right_fresh and right_pkt is not None and right_pkt.tracked and right_pkt.index_pinching)

        left_held = (1 << 3) if left_pinch else 0
        left_pressed = (1 << 3) if (left_pinch and not self._prev_pinch[0]) else 0
        left_released = (1 << 3) if (not left_pinch and self._prev_pinch[0]) else 0
        self._prev_pinch[0] = left_pinch

        right_held = (1 << 3) if right_pinch else 0
        right_pressed = (1 << 3) if (right_pinch and not self._prev_pinch[1]) else 0
        right_released = (1 << 3) if (not right_pinch and self._prev_pinch[1]) else 0
        self._prev_pinch[1] = right_pinch

        had_arm_follow = (
            self._prev_arm_follow
            or self._pending_arm_follow_released
            or packet.arm_follow_released
        )
        arm_follow = bool(packet.arm_follow_enabled)
        if arm_follow:
            right_held |= 1 << 2
        if self._pending_arm_follow_pressed or (arm_follow and not self._prev_arm_follow):
            right_pressed |= 1 << 2
        if self._pending_arm_follow_released or (not arm_follow and self._prev_arm_follow):
            right_released |= 1 << 2
        self._pending_arm_follow_pressed = False
        self._pending_arm_follow_released = False
        self._prev_arm_follow = arm_follow

        if arm_follow:
            self._pending_robot_home = False
            self._home_pulse_start = None
            self._home_pulse_end = None
        elif self._pending_robot_home:
            self._pending_robot_home = False
            settle = self._home_settle_seconds if had_arm_follow else 0.0
            self._home_pulse_start = now + settle
            self._home_pulse_end = self._home_pulse_start + self._home_pulse_seconds
            self.home_trigger_count += 1

        home_pulse_active = bool(
            self._home_pulse_start is not None
            and self._home_pulse_end is not None
            and self._home_pulse_start <= now < self._home_pulse_end
            and not arm_follow
        )
        if self._home_pulse_end is not None and now >= self._home_pulse_end:
            self._home_pulse_start = None
            self._home_pulse_end = None

        left_primary = (-1.0, 0.0) if home_pulse_active else (0.0, 0.0)
        right_primary = (1.0, 0.0) if home_pulse_active else (0.0, 0.0)

        if not self._session_resumed and head_valid:
            self._session_resumed = True
            right_pressed |= 1

        self._out_sequence = (self._out_sequence + 1) & 0xFFFFFFFF
        if side == 1:
            self._last_emitted_right_seq = packet.sequence

        fused = PosePacket(
            protocol_version=PROTOCOL_VERSION,
            sequence=self._out_sequence,
            vr_timestamp=packet.vr_timestamp,
            flags=flags,
            head=head_pose,
            left=left_pose,
            right=right_pose,
            left_input=ControllerInput(
                held_mask=left_held,
                pressed_mask=left_pressed,
                released_mask=left_released,
                trigger=1.0 if left_pinch else 0.0,
                primary_axis=left_primary,
            ),
            right_input=ControllerInput(
                held_mask=right_held,
                pressed_mask=right_pressed,
                released_mask=right_released,
                trigger=1.0 if right_pinch else 0.0,
                grip=1.0 if arm_follow else 0.0,
                primary_axis=right_primary,
            ),
        )
        return True, lost, fused, False

    def snapshot(
        self,
        now: float,
        received_ns: int,
        *,
        max_hand_age_s: float = 0.25,
        compact: bool = False,
    ) -> dict[str, Any]:
        hands: dict[str, Any] = {}
        latest_pkt: HandPacket | None = None
        for idx, side_name in ((0, "left"), (1, "right")):
            entry = self._latest[idx]
            if entry is None:
                hands[side_name] = None
                continue
            pkt, ts = entry
            if (now - ts) > max_hand_age_s:
                hands[side_name] = None
                continue
            hands[side_name] = pkt.as_compact_dict() if compact else pkt.as_dict()
            if latest_pkt is None or pkt.vr_timestamp >= latest_pkt.vr_timestamp:
                latest_pkt = pkt

        return {
            "protocol": "PICH",
            "protocol_version": HAND_PROTOCOL_VERSION,
            "hc_received_ns": received_ns,
            "vr_timestamp": latest_pkt.vr_timestamp if latest_pkt is not None else None,
            "head": latest_pkt.head.as_dict() if latest_pkt is not None else IDENTITY_POSE.as_dict(),
            "control": {
                "arm_follow_enabled": latest_pkt.arm_follow_enabled if latest_pkt is not None else False,
                "both_dorsal_up": latest_pkt.both_dorsal_up if latest_pkt is not None else False,
                "both_fist_armed": latest_pkt.both_fist_armed if latest_pkt is not None else False,
                "robot_home_triggered": latest_pkt.robot_home_triggered if latest_pkt is not None else False,
                "palms_together_holding": latest_pkt.palms_together_holding if latest_pkt is not None else False,
            },
            "hands": hands,
        }


def compact_hand_dict(hand_data: dict[str, Any]) -> dict[str, Any]:
    """Convert a nested per-joint hand dict into flat joint_statuses/joint_positions."""
    if (
        not isinstance(hand_data, dict)
        or ("joint_positions" in hand_data and "joint_statuses" in hand_data)
    ):
        return hand_data
    joints = hand_data.get("joints")
    if not isinstance(joints, list):
        return hand_data

    statuses: list[int] = []
    positions: list[float] = []
    append_status = statuses.append
    extend_pos = positions.extend
    for entry in joints:
        if not isinstance(entry, dict):
            return hand_data
        pos = entry.get("position")
        if not isinstance(pos, (list, tuple)) or len(pos) != 3:
            return hand_data
        append_status(int(entry.get("status", 0)))
        extend_pos(pos)

    compact = {
        key: value
        for key, value in hand_data.items()
        if key not in ("joints", "head")
    }
    compact["joint_statuses"] = statuses
    compact["joint_positions"] = positions
    return compact


def encode_vrhand_payload(hand_snapshot: dict[str, Any]) -> str:
    """Serialize /vrhand snapshot into compact JSON using flat joint arrays."""
    hands = hand_snapshot.get("hands") if isinstance(hand_snapshot, dict) else None
    if isinstance(hands, dict):
        compact_hands = {
            side: (compact_hand_dict(entry) if isinstance(entry, dict) else entry)
            for side, entry in hands.items()
        }
        payload = {**hand_snapshot, "hands": compact_hands}
    else:
        payload = hand_snapshot
    return json.dumps(payload, separators=(",", ":"))

from .protocol import (
    HEAD_TRACKED_FLAG,
    IDENTITY_POSE,
    LEFT_TRACKED_FLAG,
    PROTOCOL_VERSION,
    RIGHT_TRACKED_FLAG,
    ControllerInput,
    PacketError,
    Pose,
    PosePacket,
    _pose,
    _valid_quaternion,
    is_sequence_newer,
    packet_loss_count,
)
