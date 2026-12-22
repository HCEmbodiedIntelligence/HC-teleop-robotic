import json
import socket
import struct
import threading
import time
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
    HAND_JOINT_POSITION_VALID,
    HAND_JOINT_WRIST,
    HAND_PACKET_FORMAT,
    LEGACY_PACKET_FORMAT,
)
from middleware.core.media.vr_gateway import VrGateway


def _hand_packet(
    side: int,
    sequence: int,
    timestamp: float,
    *,
    flags: int = HAND_FLAG_TRACKED,
    control_flags: int = 0,
    wrist_pos: tuple[float, float, float] = (0.2, 1.1, 0.4),
) -> bytes:
    head = (0.0, 1.5, 0.0, 0.0, 0.0, 0.0, 1.0)
    statuses = [HAND_JOINT_POSITION_VALID] * HAND_JOINT_COUNT
    poses: list[float] = []
    for idx in range(HAND_JOINT_COUNT):
        if idx == HAND_JOINT_WRIST:
            poses.extend((*wrist_pos, 0.0, 0.0, 0.0, 1.0))
        else:
            poses.extend((0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0))
    return struct.pack(
        HAND_PACKET_FORMAT,
        b"PICH",
        1,
        side,
        sequence,
        timestamp,
        flags,
        control_flags,
        1.0,
        HAND_JOINT_COUNT,
        *head,
        *statuses,
        *poses,
    )


def _unused_udp_port() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])
    finally:
        sock.close()


def _pose_packet(sequence: int, timestamp: float) -> bytes:
    # Three identity poses: position xyz + quaternion xyzw.
    pose = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    return struct.pack(
        LEGACY_PACKET_FORMAT,
        b"PICO",
        1,
        sequence,
        timestamp,
        0b111,
        *(pose * 3),
    )


class VrGatewayTests(unittest.TestCase):
    def check_sequences(self, sequences, expected, old, *, switch_peer=False):
        received=[]
        gateway=VrGateway(dict(enabled=True,listen_host='127.0.0.1',pose_port=_unused_udp_port(),
            discovery_port=_unused_udp_port(),outbound_host='',outbound_port=_unused_udp_port(),
            pose_timeout_ms=1000,processing_queue_size=32,web_pose_hz=20),
            lambda pose, _pose_dict:received.append(pose.sequence),lambda *_:None,lambda _:None)
        gateway.start()
        senders=[socket.socket(socket.AF_INET,socket.SOCK_DGRAM) for _ in range(2)]
        try:
            deadline=time.monotonic()+2
            while gateway.status()['state']!='running' and time.monotonic()<deadline:
                time.sleep(.005)
            self.assertEqual(gateway.status()['state'],'running')
            for i,seq in enumerate(sequences):
                senders[int(switch_peer and i>0)].sendto(_pose_packet(seq,time.monotonic()),
                    ('127.0.0.1',gateway.config['pose_port']))
                time.sleep(.01)
            deadline=time.monotonic()+2
            while len(received)<len(expected) and time.monotonic()<deadline:
                time.sleep(.005)
            self.assertEqual(received,expected)
            self.assertEqual(gateway.status()['old'],old)
            self.assertEqual(gateway.status()['lost'],0)
        finally:
            gateway.stop()
            for sender in senders: sender.close()

    def test_uint32_wrap_duplicate_old_and_half_range_packets(self):
        self.check_sequences([0xfffffffe,0xffffffff,0,1,1,0,0x80000001,2],
                             [0xfffffffe,0xffffffff,0,1,2],3)

    def test_new_udp_sender_can_restart_its_sequence(self):
        self.check_sequences([1000,0,1],[1000,0,1],0,switch_peer=True)

    def test_slow_consumer_does_not_block_receive_watchdog(self) -> None:
        pose_port = _unused_udp_port()
        discovery_port = _unused_udp_port()
        timeouts: list[str] = []

        gateway = VrGateway(
            {
                "enabled": True,
                "listen_host": "127.0.0.1",
                "pose_port": pose_port,
                "discovery_port": discovery_port,
                "outbound_host": "",
                "outbound_port": _unused_udp_port(),
                "pose_timeout_ms": 120,
                "processing_queue_size": 4,
                "web_pose_hz": 20,
            },
            # Deliberately slower than the safety timeout.  Before reception
            # and processing were separated, this caused a false emergency.
            lambda _pose, _pose_dict: time.sleep(0.2),
            lambda _event, _outputs: None,
            timeouts.append,
        )
        gateway.start()
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            time.sleep(0.03)
            deadline = time.monotonic() + 0.55
            sequence = 0
            while time.monotonic() < deadline:
                sender.sendto(
                    _pose_packet(sequence, time.monotonic()),
                    ("127.0.0.1", pose_port),
                )
                sequence += 1
                time.sleep(0.01)
        finally:
            gateway.stop()
            sender.close()

        status = gateway.status()
        self.assertGreaterEqual(status["received"], 40)
        self.assertGreater(status["processing_dropped"], 0)
        self.assertFalse(
            any(reason.startswith("no VR pose data") for reason in timeouts),
            timeouts,
        )

    def test_repeated_sample_timestamp_triggers_stale_safety(self) -> None:
        pose_port = _unused_udp_port()
        discovery_port = _unused_udp_port()
        timeouts: list[str] = []

        gateway = VrGateway(
            {
                "enabled": True,
                "listen_host": "127.0.0.1",
                "pose_port": pose_port,
                "discovery_port": discovery_port,
                "outbound_host": "",
                "outbound_port": _unused_udp_port(),
                "pose_timeout_ms": 100,
                "processing_queue_size": 4,
                "web_pose_hz": 20,
            },
            lambda _pose, _pose_dict: None,
            lambda _event, _outputs: None,
            timeouts.append,
        )
        gateway.start()
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            time.sleep(0.03)
            # The transport remains healthy and sequence numbers advance, but
            # every packet repeats one Unity main-thread sample timestamp.
            deadline = time.monotonic() + 0.24
            sequence = 0
            while time.monotonic() < deadline:
                sender.sendto(
                    _pose_packet(sequence, 123.0),
                    ("127.0.0.1", pose_port),
                )
                sequence += 1
                time.sleep(0.01)
        finally:
            gateway.stop()
            sender.close()

        status = gateway.status()
        self.assertGreaterEqual(status["received"], 15)
        self.assertTrue(status["sample_stale"])
        self.assertTrue(
            any(reason.startswith("VR pose sample stale") for reason in timeouts),
            timeouts,
        )

    def test_hand_port_end_to_end_control_stop_and_mode_switch(self) -> None:
        from adapters.core.vr_input import decode_vr_frame

        pose_port = _unused_udp_port()
        hand_port = _unused_udp_port()
        discovery_port = _unused_udp_port()
        received_poses: list[tuple[object, dict]] = []
        received_hands: list[dict] = []
        timeouts: list[str] = []

        gateway = VrGateway(
            {
                "enabled": True,
                "listen_host": "127.0.0.1",
                "pose_port": pose_port,
                "hand_port": hand_port,
                "discovery_port": discovery_port,
                "outbound_host": "",
                "outbound_port": _unused_udp_port(),
                "pose_timeout_ms": 200,
                "lease_timeout_s": 2.0,
                "exclusive_mode": True,
                "processing_queue_size": 16,
                "web_pose_hz": 20,
            },
            lambda pose, pose_dict: received_poses.append((pose, pose_dict)),
            lambda _event, _outputs: None,
            timeouts.append,
            on_hand=received_hands.append,
        )
        gateway.start()
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            deadline = time.monotonic() + 2.0
            while gateway.status()["state"] != "running" and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(gateway.status()["hand_port"], hand_port)

            # Frame 1: initial Left+Right pair (arm follow OFF, NO virtual A resume)
            t1 = time.monotonic()
            sender.sendto(_hand_packet(0, 1, t1, wrist_pos=(-0.2, 1.0, 0.3)), ("127.0.0.1", hand_port))
            sender.sendto(_hand_packet(1, 1, t1, wrist_pos=(0.2, 1.0, 0.3)), ("127.0.0.1", hand_port))

            # Frame 2: ArmFollowEnabled + Left IndexPinching
            time.sleep(0.015)
            t2 = time.monotonic()
            sender.sendto(
                _hand_packet(
                    0,
                    2,
                    t2,
                    flags=HAND_FLAG_TRACKED | HAND_FLAG_INDEX_PINCHING,
                    control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED | HAND_CTRL_ARM_FOLLOW_PRESSED,
                    wrist_pos=(-0.22, 1.05, 0.35),
                ),
                ("127.0.0.1", hand_port),
            )
            sender.sendto(
                _hand_packet(
                    1,
                    2,
                    t2,
                    flags=HAND_FLAG_TRACKED,
                    control_flags=HAND_CTRL_ARM_FOLLOW_ENABLED | HAND_CTRL_ARM_FOLLOW_PRESSED,
                    wrist_pos=(0.22, 1.05, 0.35),
                ),
                ("127.0.0.1", hand_port),
            )

            deadline = time.monotonic() + 2.0
            while len(received_poses) < 3 and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertGreaterEqual(len(received_poses), 3)
            self.assertGreaterEqual(len(received_hands), 3)

            status = gateway.status()
            self.assertTrue(status["is_locked"])
            self.assertEqual(status["active_peer"], "127.0.0.1")
            self.assertEqual(status["input_mode"], "hand")
            self.assertGreaterEqual(status["hand_received"], 4)
            self.assertTrue(status["arm_follow_enabled"])

            first_decoded = decode_vr_frame(json.dumps(received_poses[0][1]), trigger_axis=0)
            self.assertIsNotNone(first_decoded)
            self.assertTrue(first_decoded.resume_requested)
            self.assertIn("head", first_decoded.poses)
            self.assertIn("left", first_decoded.poses)

            paired_decoded = decode_vr_frame(json.dumps(received_poses[1][1]), trigger_axis=0)
            self.assertIsNotNone(paired_decoded)
            self.assertFalse(paired_decoded.resume_requested)
            self.assertIn("head", paired_decoded.poses)
            self.assertIn("left", paired_decoded.poses)
            self.assertIn("right", paired_decoded.poses)

            follow_decoded = decode_vr_frame(json.dumps(received_poses[-1][1]), trigger_axis=0)
            self.assertIsNotNone(follow_decoded)
            self.assertFalse(follow_decoded.resume_requested)
            self.assertAlmostEqual(follow_decoded.inputs["right"].axes[1], 1.0)
            self.assertAlmostEqual(follow_decoded.inputs["left"].axes[0], 1.0)
            self.assertIn("left", follow_decoded.trigger_present)

            latest_hand = received_hands[-1]
            self.assertEqual(latest_hand["protocol"], "PICH")
            self.assertEqual(len(latest_hand["hands"]["left"]["joints"]), 26)
            self.assertEqual(len(latest_hand["hands"]["right"]["joints"]), 26)

            # StopPacket pair releases grip and exclusive session without spurious timeout
            prev_pose_count = len(received_poses)
            t3 = time.monotonic()
            sender.sendto(
                _hand_packet(
                    0,
                    3,
                    t3,
                    flags=HAND_FLAG_STOP_PACKET,
                    control_flags=HAND_CTRL_ARM_FOLLOW_RELEASED,
                ),
                ("127.0.0.1", hand_port),
            )
            sender.sendto(
                _hand_packet(
                    1,
                    3,
                    t3,
                    flags=HAND_FLAG_STOP_PACKET,
                    control_flags=HAND_CTRL_ARM_FOLLOW_RELEASED,
                ),
                ("127.0.0.1", hand_port),
            )
            deadline = time.monotonic() + 2.0
            while len(received_poses) <= prev_pose_count and time.monotonic() < deadline:
                time.sleep(0.005)
            time.sleep(0.25)  # wait past pose_timeout_ms to confirm no timeout fires

            self.assertEqual(timeouts, [])
            self.assertFalse(gateway.status()["is_locked"])
            stop_decoded = decode_vr_frame(json.dumps(received_poses[-1][1]), trigger_axis=0)
            self.assertIsNotNone(stop_decoded)
            self.assertEqual(stop_decoded.poses, {})
            self.assertAlmostEqual(stop_decoded.inputs["right"].axes[1], 0.0)

            # Switching back to Controller Mode (pose_port) works immediately
            sender.sendto(_pose_packet(10, time.monotonic()), ("127.0.0.1", pose_port))
            deadline = time.monotonic() + 2.0
            while gateway.status()["input_mode"] != "controller" and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(gateway.status()["input_mode"], "controller")
            self.assertFalse(gateway.status()["arm_follow_enabled"])
        finally:
            gateway.stop()
            sender.close()

    def test_hand_port_palms_together_home_triggers_homing_controller(self) -> None:
        from types import SimpleNamespace
        from adapters.core.homing_controller import home_gesture_triggered
        from adapters.core.vr_input import decode_vr_frame

        pose_port = _unused_udp_port()
        hand_port = _unused_udp_port()
        discovery_port = _unused_udp_port()
        received_poses: list[dict] = []

        gateway = VrGateway(
            {
                "enabled": True,
                "listen_host": "127.0.0.1",
                "pose_port": pose_port,
                "hand_port": hand_port,
                "discovery_port": discovery_port,
                "outbound_host": "",
                "outbound_port": _unused_udp_port(),
                "pose_timeout_ms": 500,
                "lease_timeout_s": 2.0,
                "exclusive_mode": True,
                "processing_queue_size": 32,
                "web_pose_hz": 20,
            },
            lambda _pose, pose_dict: received_poses.append(pose_dict),
            lambda _event, _outputs: None,
            lambda _reason: None,
        )
        gateway.start()
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            deadline = time.monotonic() + 2.0
            while gateway.status()["state"] != "running" and time.monotonic() < deadline:
                time.sleep(0.005)

            seq = 1

            def send_pair(ctrl_flags: int) -> None:
                nonlocal seq
                ts = time.monotonic()
                sender.sendto(
                    _hand_packet(0, seq, ts, control_flags=ctrl_flags),
                    ("127.0.0.1", hand_port),
                )
                sender.sendto(
                    _hand_packet(1, seq, ts, control_flags=ctrl_flags),
                    ("127.0.0.1", hand_port),
                )
                seq += 1

            # 1. Start with ArmFollowEnabled
            send_pair(HAND_CTRL_ARM_FOLLOW_ENABLED | HAND_CTRL_ARM_FOLLOW_PRESSED)
            time.sleep(0.02)

            # 2. Holding palms together while following
            send_pair(HAND_CTRL_ARM_FOLLOW_ENABLED | HAND_CTRL_PALMS_TOGETHER_HOLDING)
            deadline = time.monotonic() + 2.0
            while not gateway.status()["palms_together_holding"] and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertTrue(gateway.status()["palms_together_holding"])

            # 3. RobotHomeTriggered fires alongside ArmFollowReleased
            time.sleep(0.02)
            send_pair(HAND_CTRL_ROBOT_HOME_TRIGGERED | HAND_CTRL_ARM_FOLLOW_RELEASED)

            # 4. Continue streaming idle packets across the settle + pulse + release window (~0.30s)
            for _ in range(15):
                time.sleep(0.02)
                send_pair(0)

            deadline = time.monotonic() + 2.0
            while len(received_poses) < 18 and time.monotonic() < deadline:
                time.sleep(0.005)

            status = gateway.status()
            self.assertEqual(status["home_triggered_count"], 1)
            self.assertFalse(status["palms_together_holding"])
            self.assertFalse(status["arm_follow_enabled"])

            for requires_grips_released in (False, True):
                fake_node = SimpleNamespace(
                    arms={
                        "left": SimpleNamespace(joy=None, joy_stamp=float("-inf")),
                        "right": SimpleNamespace(joy=None, joy_stamp=float("-inf")),
                    },
                    control={
                        "home_gesture_axis": 2,
                        "home_gesture_threshold": 0.95,
                        "home_gesture_release_threshold": 0.25,
                        "home_gesture_requires_grips_released": requires_grips_released,
                        "clutch_axis": 1,
                        "clutch_threshold": 0.55,
                        "clutch_release_threshold": 0.30,
                        "home_gesture_hold_seconds": 0.0,
                        "input_timeout": 0.5,
                    },
                    homing=False,
                    home_gesture_armed=False,
                    home_gesture_started_at=None,
                    home_gesture_latched=False,
                    _axis=lambda arm, idx: float(arm.joy.axes[idx]) if arm.joy and len(arm.joy.axes) > idx else 0.0,
                    _input_fresh=lambda arm, now: arm.joy is not None and (now - arm.joy_stamp) <= 0.5,
                )

                triggers = 0
                for pose_dict in received_poses:
                    decoded = decode_vr_frame(json.dumps(pose_dict), trigger_axis=0)
                    self.assertIsNotNone(decoded)
                    stamp = float(pose_dict["hc_received_ns"]) / 1e9
                    for side in ("left", "right"):
                        fake_node.arms[side].joy = decoded.inputs[side]
                        fake_node.arms[side].joy_stamp = stamp
                    if home_gesture_triggered(fake_node, stamp):
                        triggers += 1

                self.assertEqual(
                    triggers,
                    1,
                    f"expected 1 homing trigger for requires_grips_released={requires_grips_released}",
                )
                self.assertFalse(fake_node.home_gesture_latched)
        finally:
            gateway.stop()
            sender.close()


    def test_hand_mode_first_frame_emits_one_shot_resume_only_once(self) -> None:
        from adapters.core.vr_input import decode_vr_frame

        pose_port = _unused_udp_port()
        hand_port = _unused_udp_port()
        discovery_port = _unused_udp_port()
        received_poses: list[dict] = []

        gateway = VrGateway(
            {
                "enabled": True,
                "listen_host": "127.0.0.1",
                "pose_port": pose_port,
                "hand_port": hand_port,
                "discovery_port": discovery_port,
                "outbound_host": "",
                "outbound_port": _unused_udp_port(),
                "pose_timeout_ms": 200,
                "lease_timeout_s": 2.0,
                "exclusive_mode": True,
                "processing_queue_size": 16,
                "web_pose_hz": 20,
            },
            lambda _pose, pose_dict: received_poses.append(pose_dict),
            lambda _event, _outputs: None,
            lambda _reason: None,
        )
        gateway.start()
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            deadline = time.monotonic() + 2.0
            while gateway.status()["state"] != "running" and time.monotonic() < deadline:
                time.sleep(0.005)
            t1 = time.monotonic()
            sender.sendto(_hand_packet(0, 1, t1, wrist_pos=(-0.2, 1.0, 0.3)), ("127.0.0.1", hand_port))
            sender.sendto(_hand_packet(1, 1, t1, wrist_pos=(0.2, 1.0, 0.3)), ("127.0.0.1", hand_port))
            deadline = time.monotonic() + 2.0
            while len(received_poses) < 2 and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertGreaterEqual(len(received_poses), 2)
            first_dict = received_poses[0]
            first_decoded = decode_vr_frame(json.dumps(first_dict), trigger_axis=0)
            self.assertIsNotNone(first_decoded)
            self.assertTrue(first_decoded.resume_requested)
            self.assertEqual(first_dict["inputs"]["right"]["pressed_mask"] & 1, 1)
            self.assertEqual(first_dict["inputs"]["right"]["held_mask"] & 1, 0)
            for pose_dict in received_poses[1:]:
                decoded = decode_vr_frame(json.dumps(pose_dict), trigger_axis=0)
                self.assertIsNotNone(decoded)
                self.assertFalse(decoded.resume_requested)
                self.assertEqual(pose_dict["inputs"]["right"]["pressed_mask"] & 1, 0)
                self.assertEqual(pose_dict["inputs"]["right"]["held_mask"] & 1, 0)
        finally:
            gateway.stop()
            sender.close()


if __name__ == "__main__":
    unittest.main()
