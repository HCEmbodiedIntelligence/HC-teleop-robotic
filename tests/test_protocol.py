import json
import struct
import unittest

from middleware.core.protocol import (
    HAND_CTRL_ARM_FOLLOW_ENABLED,
    HAND_CTRL_ARM_FOLLOW_PRESSED,
    HAND_CTRL_ARM_FOLLOW_RELEASED,
    HAND_CTRL_PALMS_TOGETHER_HOLDING,
    HAND_CTRL_ROBOT_HOME_TRIGGERED,
    HAND_FLAG_INDEX_PINCHING,
    HAND_FLAG_STOP_PACKET,
    HAND_FLAG_TRACKED,
    HAND_JOINT_COUNT,
    HAND_JOINT_PALM,
    HAND_JOINT_POSITION_VALID,
    HAND_JOINT_WRIST,
    HAND_PACKET_FORMAT,
    HAND_PACKET_SIZE,
    HEAD_TRACKED_FLAG,
    LEFT_TRACKED_FLAG,
    LEGACY_PACKET_FORMAT,
    LEGACY_PACKET_SIZE,
    PACKET_FORMAT,
    PACKET_SIZE,
    RIGHT_TRACKED_FLAG,
    HandFrameAssembler,
    PacketError,
    decode_hand_packet,
    decode_pose_packet,
    encode_json_packet,
    is_sequence_newer,
    packet_loss_count,
)


def _pack_hand_packet(
    *,
    magic: bytes = b"PICH",
    version: int = 1,
    hand_side: int = 0,
    sequence: int = 1,
    vr_timestamp: float = 10.0,
    flags: int = HAND_FLAG_TRACKED,
    control_flags: int = 0,
    hand_scale: float = 1.0,
    joint_count: int = HAND_JOINT_COUNT,
    head: tuple[float, ...] = (0.0, 1.5, 0.0, 0.0, 0.0, 0.0, 1.0),
    wrist_pos: tuple[float, float, float] = (0.1, 1.0, 0.3),
    palm_pos: tuple[float, float, float] = (0.1, 1.0, 0.35),
    wrist_valid: bool = True,
    palm_valid: bool = True,
) -> bytes:
    statuses = [0] * HAND_JOINT_COUNT
    poses: list[float] = []
    for idx in range(HAND_JOINT_COUNT):
        if idx == HAND_JOINT_WRIST:
            statuses[idx] = HAND_JOINT_POSITION_VALID if wrist_valid else 0
            poses.extend((*wrist_pos, 0.0, 0.0, 0.0, 1.0))
        elif idx == HAND_JOINT_PALM:
            statuses[idx] = HAND_JOINT_POSITION_VALID if palm_valid else 0
            poses.extend((*palm_pos, 0.0, 0.0, 0.0, 1.0))
        else:
            statuses[idx] = HAND_JOINT_POSITION_VALID
            poses.extend((0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0))
    return struct.pack(
        HAND_PACKET_FORMAT,
        magic,
        version,
        hand_side,
        sequence,
        vr_timestamp,
        flags,
        control_flags,
        hand_scale,
        joint_count,
        *head,
        *statuses,
        *poses,
    )


class ProtocolTests(unittest.TestCase):
    def test_decodes_v2_pico_packet_and_controller_events(self):
        values = [float(number) for number in range(21)]
        left_input = (9, 1, 2, 0.75, 0.25, 0.1, -0.2, 0.3, -0.4)
        right_input = (4, 4, 0, 0.5, 0.8, -0.1, 0.2, -0.3, 0.4)
        raw = struct.pack(
            PACKET_FORMAT,
            b"PICO",
            2,
            42,
            12.5,
            7,
            *values,
            *left_input,
            *right_input,
        )
        packet = decode_pose_packet(raw)
        self.assertEqual(len(raw), PACKET_SIZE)
        self.assertEqual(PACKET_SIZE, 162)
        self.assertEqual(packet.protocol_version, 2)
        self.assertEqual(packet.sequence, 42)
        self.assertTrue(packet.tracked("head"))
        self.assertEqual(packet.left.position, (7.0, 8.0, 9.0))
        self.assertEqual(
            packet.left_input.decode_buttons(packet.left_input.held_mask),
            ["primary", "trigger_button"],
        )
        self.assertEqual(packet.left_input.decode_buttons(packet.left_input.pressed_mask), ["primary"])
        self.assertEqual(packet.left_input.decode_buttons(packet.left_input.released_mask), ["secondary"])
        self.assertAlmostEqual(packet.left_input.trigger, 0.75)
        self.assertEqual(packet.right_input.joy_buttons()[2], 1)

    def test_decodes_legacy_v1_packet(self):
        values = [float(number) for number in range(21)]
        raw = struct.pack(LEGACY_PACKET_FORMAT, b"PICO", 1, 7, 1.0, 7, *values)
        packet = decode_pose_packet(raw)
        self.assertEqual(len(raw), LEGACY_PACKET_SIZE)
        self.assertEqual(packet.protocol_version, 1)
        self.assertEqual(packet.left_input.held_mask, 0)

    def test_invalid_packet_is_rejected(self):
        with self.assertRaises(PacketError):
            decode_pose_packet(b"short")

    def test_sequence_wrap_and_loss(self):
        self.assertTrue(is_sequence_newer(0, 0xFFFFFFFF))
        self.assertEqual(packet_loss_count(2, 0xFFFFFFFF), 2)
        self.assertFalse(is_sequence_newer(4, 4))

    def test_json_datagram_is_utf8(self):
        encoded = encode_json_packet({"message": "急停"})
        self.assertEqual(json.loads(encoded), {"message": "急停"})

    def test_decodes_pich_v1_hand_packet_and_rejects_invalid(self):
        raw = _pack_hand_packet(
            hand_side=1,
            sequence=99,
            vr_timestamp=42.25,
            flags=HAND_FLAG_TRACKED | HAND_FLAG_INDEX_PINCHING,
            control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED | HAND_CTRL_ARM_FOLLOW_PRESSED,
            hand_scale=0.95,
            wrist_pos=(0.25, 1.1, 0.45),
        )
        self.assertEqual(len(raw), 807)
        self.assertEqual(HAND_PACKET_SIZE, 807)
        pkt = decode_hand_packet(raw)
        self.assertEqual(pkt.hand_side, 1)
        self.assertEqual(pkt.side_name, "right")
        self.assertEqual(pkt.sequence, 99)
        self.assertAlmostEqual(pkt.vr_timestamp, 42.25)
        self.assertTrue(pkt.tracked)
        self.assertTrue(pkt.index_pinching)
        self.assertTrue(pkt.arm_follow_enabled)
        self.assertTrue(pkt.arm_follow_pressed)
        self.assertAlmostEqual(pkt.hand_scale, 0.95, places=5)
        pose, ok = pkt.wrist_or_palm_pose()
        self.assertTrue(ok)
        self.assertEqual(tuple(round(v, 3) for v in pose.position), (0.25, 1.1, 0.45))

        for bad in (
            raw[:-1],
            _pack_hand_packet(magic=b"XXXX"),
            _pack_hand_packet(version=2),
            _pack_hand_packet(hand_side=2),
            _pack_hand_packet(joint_count=27),
            _pack_hand_packet(vr_timestamp=float("nan")),
        ):
            with self.assertRaises(PacketError):
                decode_hand_packet(bad)

    def test_hand_frame_assembler_pairs_gestures_and_stop_packets(self):
        asm = HandFrameAssembler()
        # Tick 1: Left + Right with same sequence=1 & timestamp=1.0
        left1 = decode_hand_packet(
            _pack_hand_packet(hand_side=0, sequence=1, vr_timestamp=1.0, wrist_pos=(-0.2, 1.0, 0.3))
        )
        right1 = decode_hand_packet(
            _pack_hand_packet(hand_side=1, sequence=1, vr_timestamp=1.0, wrist_pos=(0.2, 1.0, 0.3))
        )
        acc_l1, lost_l1, pose_l1, stop_l1 = asm.ingest(left1, 10.0)
        self.assertTrue(acc_l1)
        self.assertEqual(lost_l1, 0)
        self.assertIsNotNone(pose_l1)
        self.assertFalse(stop_l1)
        # First valid frame emits one-shot virtual A resume bit on right_input
        self.assertEqual(pose_l1.right_input.pressed_mask & 1, 1)
        self.assertEqual(pose_l1.right_input.held_mask & 1, 0)

        acc_r1, lost_r1, pose_r1, stop_r1 = asm.ingest(right1, 10.001)
        self.assertTrue(acc_r1)
        self.assertEqual(lost_r1, 0)
        self.assertIsNotNone(pose_r1)
        self.assertFalse(stop_r1)
        # Second packet must NOT re-emit virtual A
        self.assertEqual(pose_r1.right_input.pressed_mask & 1, 0)
        self.assertEqual(pose_r1.right_input.held_mask & 1, 0)
        self.assertEqual(pose_r1.flags, HEAD_TRACKED_FLAG | LEFT_TRACKED_FLAG | RIGHT_TRACKED_FLAG)

        # Tick 2: Left buffered until Right arrives; arm follow + left index pinch enabled
        left2 = decode_hand_packet(
            _pack_hand_packet(
                hand_side=0,
                sequence=2,
                vr_timestamp=1.02,
                flags=HAND_FLAG_TRACKED | HAND_FLAG_INDEX_PINCHING,
                control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED | HAND_CTRL_ARM_FOLLOW_PRESSED,
                wrist_pos=(-0.25, 1.05, 0.35),
            )
        )
        right2 = decode_hand_packet(
            _pack_hand_packet(
                hand_side=1,
                sequence=2,
                vr_timestamp=1.02,
                flags=HAND_FLAG_TRACKED,
                control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED | HAND_CTRL_ARM_FOLLOW_PRESSED,
                wrist_valid=False,
                palm_pos=(0.22, 1.02, 0.42),
            )
        )
        acc_l2, _, pose_l2, _ = asm.ingest(left2, 10.02)
        self.assertTrue(acc_l2)
        self.assertIsNone(pose_l2)  # buffered waiting for Right seq=2

        acc_r2, _, pose_r2, _ = asm.ingest(right2, 10.021)
        self.assertTrue(acc_r2)
        self.assertIsNotNone(pose_r2)
        self.assertEqual(pose_r2.right_input.grip, 1.0)
        self.assertTrue(pose_r2.right_input.held_mask & (1 << 2))
        self.assertTrue(pose_r2.right_input.pressed_mask & (1 << 2))
        self.assertEqual(pose_r2.left_input.trigger, 1.0)
        self.assertTrue(pose_r2.left_input.held_mask & (1 << 3))
        self.assertTrue(pose_r2.left_input.pressed_mask & (1 << 3))
        # Right fell back to JointPalm when JointWrist was invalid
        self.assertEqual(tuple(round(v, 3) for v in pose_r2.right.position), (0.22, 1.02, 0.42))

        # Tick 3 & 4: Dropped Right seq=3 -> Left seq=4 still emits
        left3 = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=3, vr_timestamp=1.04))
        left4 = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=4, vr_timestamp=1.06))
        self.assertIsNone(asm.ingest(left3, 10.04)[2])
        acc_l4, _, pose_l4, _ = asm.ingest(left4, 10.06)
        self.assertTrue(acc_l4)
        self.assertIsNotNone(pose_l4)

        # StopPacket clears session, drops tracking & grip, and allows fresh session resume next time
        stop_pkt = decode_hand_packet(
            _pack_hand_packet(
                hand_side=0,
                sequence=5,
                vr_timestamp=1.08,
                flags=HAND_FLAG_STOP_PACKET,
                control_flags=HAND_CTRL_ARM_FOLLOW_RELEASED,
            )
        )
        acc_s, _, pose_s, is_stop = asm.ingest(stop_pkt, 10.08)
        self.assertTrue(acc_s)
        self.assertTrue(is_stop)
        self.assertEqual(pose_s.flags, 0)
        self.assertEqual(pose_s.right_input.grip, 0.0)
        self.assertTrue(pose_s.right_input.released_mask & (1 << 2))

        restart_pkt = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=1, vr_timestamp=2.0))
        _, _, pose_re, _ = asm.ingest(restart_pkt, 11.0)
        self.assertEqual(pose_re.right_input.pressed_mask & 1, 1)
        self.assertEqual(pose_re.right_input.held_mask & 1, 0)

    def test_hand_compact_serialization_and_encode_vrhand_payload(self):
        from middleware.core.protocol import compact_hand_dict, encode_vrhand_payload

        asm = HandFrameAssembler()
        left = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=1, vr_timestamp=1.0, wrist_pos=(-0.2, 1.0, 0.3)))
        right = decode_hand_packet(_pack_hand_packet(hand_side=1, sequence=1, vr_timestamp=1.0, wrist_pos=(0.2, 1.0, 0.3)))
        asm.ingest(left, 10.0)
        asm.ingest(right, 10.001)

        snap_legacy = asm.snapshot(10.002, 123_000_000)
        snap_compact = asm.snapshot(10.002, 123_000_000, compact=True)
        for side in ("left", "right"):
            self.assertEqual(len(snap_compact["hands"][side]["joint_statuses"]), HAND_JOINT_COUNT)
            self.assertEqual(len(snap_compact["hands"][side]["joint_positions"]), HAND_JOINT_COUNT * 3)
            self.assertNotIn("joints", snap_compact["hands"][side])

        encoded_from_legacy = encode_vrhand_payload(snap_legacy)
        encoded_from_compact = encode_vrhand_payload(snap_compact)
        decoded_legacy = json.loads(encoded_from_legacy)
        decoded_compact = json.loads(encoded_from_compact)
        self.assertEqual(decoded_legacy, decoded_compact)
        self.assertEqual(
            decoded_legacy["hands"]["left"]["joint_positions"][3:6],
            list(left.joints[1].pose.position),
        )
        self.assertEqual(compact_hand_dict(snap_legacy["hands"]["right"]), snap_compact["hands"]["right"])

    def test_hand_palms_together_home_flags_and_pulse_synthesis(self):
        asm = HandFrameAssembler(home_settle_seconds=0.04, home_pulse_seconds=0.15)

        # Verify control_flags decoding for RobotHomeTriggered (0x20) & PalmsTogetherHolding (0x40)
        holding_pkt = decode_hand_packet(
            _pack_hand_packet(
                hand_side=1,
                sequence=1,
                vr_timestamp=1.0,
                control_flags=HAND_CTRL_PALMS_TOGETHER_HOLDING,
            )
        )
        self.assertTrue(holding_pkt.palms_together_holding)
        self.assertFalse(holding_pkt.robot_home_triggered)
        self.assertTrue(holding_pkt.as_dict()["palms_together_holding"])

        # Case 1: Trigger while ArmFollowEnabled was False -> immediate 0.15s outward pulse
        l_start = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=1, vr_timestamp=1.0))
        r_start = decode_hand_packet(_pack_hand_packet(hand_side=1, sequence=1, vr_timestamp=1.0))
        asm.ingest(l_start, 1.0)
        asm.ingest(r_start, 1.001)

        l_home = decode_hand_packet(
            _pack_hand_packet(
                hand_side=0,
                sequence=2,
                vr_timestamp=1.02,
                control_flags=HAND_CTRL_ROBOT_HOME_TRIGGERED,
            )
        )
        r_home = decode_hand_packet(
            _pack_hand_packet(
                hand_side=1,
                sequence=2,
                vr_timestamp=1.02,
                control_flags=HAND_CTRL_ROBOT_HOME_TRIGGERED,
            )
        )
        asm.ingest(l_home, 1.02)
        _, _, pose_home, _ = asm.ingest(r_home, 1.02)
        self.assertEqual(asm.home_trigger_count, 1)
        self.assertEqual(pose_home.left_input.primary_axis, (-1.0, 0.0))
        self.assertEqual(pose_home.right_input.primary_axis, (1.0, 0.0))
        snap = asm.snapshot(1.02, 1_020_000_000)
        self.assertTrue(snap["control"]["robot_home_triggered"])

        # Still inside 0.15s pulse at 1.12s -> stays outward
        l_mid = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=3, vr_timestamp=1.12))
        r_mid = decode_hand_packet(_pack_hand_packet(hand_side=1, sequence=3, vr_timestamp=1.12))
        asm.ingest(l_mid, 1.12)
        _, _, pose_mid, _ = asm.ingest(r_mid, 1.12)
        self.assertEqual(pose_mid.left_input.primary_axis, (-1.0, 0.0))
        self.assertEqual(pose_mid.right_input.primary_axis, (1.0, 0.0))

        # Past 1.02 + 0.15 = 1.17s -> returns to centered (0.0, 0.0)
        l_end = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=4, vr_timestamp=1.18))
        r_end = decode_hand_packet(_pack_hand_packet(hand_side=1, sequence=4, vr_timestamp=1.18))
        asm.ingest(l_end, 1.18)
        _, _, pose_end, _ = asm.ingest(r_end, 1.18)
        self.assertEqual(pose_end.left_input.primary_axis, (0.0, 0.0))
        self.assertEqual(pose_end.right_input.primary_axis, (0.0, 0.0))

        # Case 2: Trigger while ArmFollowEnabled was True -> 0.04s centered settle before 0.15s pulse
        l_f = decode_hand_packet(
            _pack_hand_packet(
                hand_side=0,
                sequence=5,
                vr_timestamp=2.0,
                control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED,
            )
        )
        r_f = decode_hand_packet(
            _pack_hand_packet(
                hand_side=1,
                sequence=5,
                vr_timestamp=2.0,
                control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED,
            )
        )
        asm.ingest(l_f, 2.0)
        asm.ingest(r_f, 2.0)

        l_hf = decode_hand_packet(
            _pack_hand_packet(
                hand_side=0,
                sequence=6,
                vr_timestamp=2.02,
                control_flags=HAND_CTRL_ROBOT_HOME_TRIGGERED | HAND_CTRL_ARM_FOLLOW_RELEASED,
            )
        )
        r_hf = decode_hand_packet(
            _pack_hand_packet(
                hand_side=1,
                sequence=6,
                vr_timestamp=2.02,
                control_flags=HAND_CTRL_ROBOT_HOME_TRIGGERED | HAND_CTRL_ARM_FOLLOW_RELEASED,
            )
        )
        asm.ingest(l_hf, 2.02)
        _, _, pose_settle, _ = asm.ingest(r_hf, 2.02)
        self.assertEqual(asm.home_trigger_count, 2)
        self.assertEqual(pose_settle.right_input.grip, 0.0)
        self.assertEqual(pose_settle.left_input.primary_axis, (0.0, 0.0))
        self.assertEqual(pose_settle.right_input.primary_axis, (0.0, 0.0))

        # After 0.04s settle (at 2.07s) -> pulse becomes active
        l_p = decode_hand_packet(_pack_hand_packet(hand_side=0, sequence=7, vr_timestamp=2.07))
        r_p = decode_hand_packet(_pack_hand_packet(hand_side=1, sequence=7, vr_timestamp=2.07))
        asm.ingest(l_p, 2.07)
        _, _, pose_pulse, _ = asm.ingest(r_p, 2.07)
        self.assertEqual(pose_pulse.left_input.primary_axis, (-1.0, 0.0))
        self.assertEqual(pose_pulse.right_input.primary_axis, (1.0, 0.0))

        # Re-enabling ArmFollowEnabled cancels active home pulse immediately
        l_cancel = decode_hand_packet(
            _pack_hand_packet(
                hand_side=0,
                sequence=8,
                vr_timestamp=2.09,
                control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED,
            )
        )
        r_cancel = decode_hand_packet(
            _pack_hand_packet(
                hand_side=1,
                sequence=8,
                vr_timestamp=2.09,
                control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED,
            )
        )
        asm.ingest(l_cancel, 2.09)
        _, _, pose_cancel, _ = asm.ingest(r_cancel, 2.09)
        self.assertEqual(pose_cancel.right_input.grip, 1.0)
        self.assertEqual(pose_cancel.left_input.primary_axis, (0.0, 0.0))
        self.assertEqual(pose_cancel.right_input.primary_axis, (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
