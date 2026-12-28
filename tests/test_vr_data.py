import json
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
from concurrent.futures import Future
from pathlib import Path

try:
    import aiohttp  # noqa: F401
except ImportError:
    aiohttp = None

from middleware.core.config import validate_config
from middleware.core.protocol import ControllerInput, Pose, PosePacket


@unittest.skipIf(aiohttp is None, "aiohttp is installed by install.sh")
class VrDataTests(unittest.TestCase):
    def test_dagger_a_is_not_dispatched_twice_and_receive_stamp_is_preserved(self):
        from middleware.core.app import MiddlewareRuntime

        with tempfile.TemporaryDirectory() as directory:
            runtime = MiddlewareRuntime(validate_config({}), Path(directory))
            runtime.ros = SimpleNamespace(ownership=SimpleNamespace(active=True), publish=Mock())
            runtime._on_safety_resume = Mock()
            pose = Pose((0., 0., 0.), (0., 0., 0., 1.))
            packet = PosePacket(protocol_version=2, sequence=1, vr_timestamp=1., flags=7,
                                head=pose, left=pose, right=pose,
                                right_input=ControllerInput(held_mask=1, pressed_mask=1))
            frame = dict(packet.as_dict(), hc_received_ns=123_000_000)
            runtime._on_pose(packet, frame)
            runtime._on_safety_resume.assert_not_called()
            fields = runtime.ros.publish.call_args.args[2]
            self.assertEqual(json.loads(fields['data'])['hc_received_ns'], 123_000_000)

    def test_runtime_publishes_one_complete_vrdata_message(self):
        from middleware.core.app import MiddlewareRuntime

        class RosCapture:
            def __init__(self):
                self.calls = []

            def publish(self, *args):
                self.calls.append(args)

        with tempfile.TemporaryDirectory() as directory:
            runtime = MiddlewareRuntime(validate_config({}), Path(directory))
            runtime.ros = RosCapture()
            packet = PosePacket(
                protocol_version=2,
                sequence=8,
                vr_timestamp=12.5,
                flags=7,
                head=Pose((0.0, 1.0, 2.0), (0.0, 0.0, 0.0, 1.0)),
                left=Pose((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
                right=Pose((4.0, 5.0, 6.0), (0.0, 0.0, 0.0, 1.0)),
                left_input=ControllerInput(held_mask=1, pressed_mask=1, trigger=0.4),
                right_input=ControllerInput(grip=0.8),
            )
            runtime._on_pose(packet)

            self.assertEqual(len(runtime.ros.calls), 1)
            topic, msg_type, fields = runtime.ros.calls[0]
            self.assertEqual(topic, "/vrdata")
            self.assertEqual(msg_type, "std_msgs/msg/String")
            payload = json.loads(fields["data"])
            self.assertEqual(payload["sequence"], 8)
            self.assertEqual(payload["poses"]["right"]["position"], [4.0, 5.0, 6.0])
    def test_vr_xy_buttons_trigger_recording(self):
        from middleware.core.app import MiddlewareRuntime

        class MockRecorder:
            def __init__(self):
                self.started = []
                self.stopped = 0
                self.marked = 0
                self.is_recording = False

            def status(self):
                return {"recording": self.is_recording, "active_file": "test.mcap" if self.is_recording else ""}

            def start(self, filename=None, metadata=None):
                self.started.append(filename)
                self.metadata = metadata
                self.is_recording = True
                return f"/tmp/{filename}"

            def stop(self):
                self.stopped += 1
                self.is_recording = False
                return {"recording": False, "saved_file": "test.mcap"}

            def mark_current_or_latest(self, source="manual"):
                self.marked += 1
                return {
                    "recording": self.is_recording,
                    "filename": "test.mcap",
                    "marked": True,
                    "mark_source": source,
                }

        with tempfile.TemporaryDirectory() as directory:
            runtime = MiddlewareRuntime(validate_config({}), Path(directory))
            mock_rec = MockRecorder()
            runtime.recorder = mock_rec
            class ImmediateCommands:
                @staticmethod
                def submit(operation):
                    future = Future()
                    future.set_result(operation())
                    return future

            runtime._record_commands = ImmediateCommands()

            # 1. Left X button pressed (bit 0 = 1) -> triggers start recording
            packet_x = PosePacket(
                protocol_version=2,
                sequence=1,
                vr_timestamp=1.0,
                flags=7,
                head=Pose((0.0, 1.0, 2.0), (0.0, 0.0, 0.0, 1.0)),
                left=Pose((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
                right=Pose((4.0, 5.0, 6.0), (0.0, 0.0, 0.0, 1.0)),
                left_input=ControllerInput(pressed_mask=1, held_mask=1),
                right_input=ControllerInput(),
            )
            runtime._on_pose(packet_x)
            self.assertEqual(len(mock_rec.started), 1)
            self.assertTrue(mock_rec.is_recording)

            # 2. Left Y button pressed (bit 1 = 2) -> triggers stop recording
            packet_y = PosePacket(
                protocol_version=2,
                sequence=2,
                vr_timestamp=2.0,
                flags=7,
                head=Pose((0.0, 1.0, 2.0), (0.0, 0.0, 0.0, 1.0)),
                left=Pose((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
                right=Pose((4.0, 5.0, 6.0), (0.0, 0.0, 0.0, 1.0)),
                left_input=ControllerInput(pressed_mask=2, held_mask=2),
                right_input=ControllerInput(),
            )
            runtime._on_pose(packet_y)
            self.assertEqual(mock_rec.stopped, 1)
            self.assertFalse(mock_rec.is_recording)

            # 3. Both primary thumbsticks (bit 5 = 32) mark once per gesture.
            packet_mark = PosePacket(
                protocol_version=2,
                sequence=3,
                vr_timestamp=3.0,
                flags=7,
                head=packet_y.head,
                left=packet_y.left,
                right=packet_y.right,
                left_input=ControllerInput(held_mask=32),
                right_input=ControllerInput(held_mask=32),
            )
            runtime._on_pose(packet_mark)
            runtime._on_pose(packet_mark)
            self.assertEqual(mock_rec.marked, 1)

            runtime._on_pose(PosePacket(
                protocol_version=2,
                sequence=4,
                vr_timestamp=4.0,
                flags=7,
                head=packet_y.head,
                left=packet_y.left,
                right=packet_y.right,
                left_input=ControllerInput(),
                right_input=ControllerInput(),
            ))
            runtime._on_pose(packet_mark)
            self.assertEqual(mock_rec.marked, 2)

    def test_hand_mode_resume_and_vrhand_publish(self):
        from middleware.core.app import MiddlewareRuntime

        with tempfile.TemporaryDirectory() as directory:
            runtime = MiddlewareRuntime(validate_config({}), Path(directory))
            runtime.ros = SimpleNamespace(ownership=SimpleNamespace(active=False), publish=Mock())
            runtime._on_safety_resume = Mock()

            pose = Pose((0.1, 1.0, 0.3), (0.0, 0.0, 0.0, 1.0))
            packet = PosePacket(
                protocol_version=2,
                sequence=1,
                vr_timestamp=10.0,
                flags=7,
                head=pose,
                left=pose,
                right=pose,
                right_input=ControllerInput(pressed_mask=1),
            )
            frame = dict(packet.as_dict(), hc_received_ns=456_000_000, input_mode="hand")
            runtime._on_pose(packet, frame)
            runtime._on_safety_resume.assert_called_once_with(
                "VR hand tracking session started", expected_safety_generation=0, origin="vr"
            )

            # Controller physical A button still resumes as expected
            runtime._on_safety_resume.reset_mock()
            ctrl_frame = dict(packet.as_dict(), hc_received_ns=457_000_000, input_mode="controller")
            runtime._on_pose(packet, ctrl_frame)
            runtime._on_safety_resume.assert_called_once_with(
                "VR controller A button pressed", expected_safety_generation=0, origin="vr"
            )

            hand_snapshot = {
                "protocol": "PICH",
                "protocol_version": 1,
                "hands": {
                    "left": {
                        "tracked": True,
                        "joints": [{"status": 2, "position": [0.1, 0.2, 0.3], "quaternion": [0, 0, 0, 1]} for _ in range(26)],
                    },
                    "right": None,
                },
            }
            runtime._on_hand(hand_snapshot)
            topics = [call.args[0] for call in runtime.ros.publish.call_args_list]
            self.assertIn("/vrdata", topics)
            self.assertIn("/vrhand", topics)
            vrhand_msg = json.loads(runtime.ros.publish.call_args_list[-1].args[2]["data"])
            self.assertIn("joint_positions", vrhand_msg["hands"]["left"])
            self.assertEqual(len(vrhand_msg["hands"]["left"]["joint_positions"]), 78)
            self.assertNotIn("joints", vrhand_msg["hands"]["left"])

    def test_non_vr_control_modes_reject_a_button_and_drop_vr_pose_and_hand(self):
        from middleware.core.app import MiddlewareRuntime

        pose = Pose((0.1, 1.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        packet_a = PosePacket(
            protocol_version=2,
            sequence=1,
            vr_timestamp=10.0,
            flags=7,
            head=pose,
            left=pose,
            right=pose,
            right_input=ControllerInput(held_mask=1, pressed_mask=1, grip=0.9),
        )
        hand_snapshot = {
            "protocol": "PICH",
            "protocol_version": 1,
            "hands": {"left": None, "right": None},
        }

        cases = [
            (
                SimpleNamespace(
                    ownership=SimpleNamespace(active=False),
                    _command_source="exoskeleton",
                    publish=Mock(),
                ),
                "无法控制在外骨骼控制类型下",
            ),
            (
                SimpleNamespace(
                    ownership=SimpleNamespace(active=False),
                    _command_source="motion",
                    publish=Mock(),
                ),
                "无法控制在程序控制类型下",
            ),
            (
                SimpleNamespace(
                    ownership=SimpleNamespace(
                        active=True,
                        snapshot=lambda: {
                            "state": "AUTO",
                            "dagger_enabled": False,
                            "reason": "explicit start",
                        },
                    ),
                    _command_source="vr",
                    publish=Mock(),
                ),
                "无法控制在程序控制类型下",
            ),
        ]

        for ros_mock, expected_reason in cases:
            with tempfile.TemporaryDirectory() as directory:
                runtime = MiddlewareRuntime(validate_config({}), Path(directory))
                runtime.ros = ros_mock
                runtime.vr = Mock()
                runtime._on_safety_resume = Mock()

                ctrl_frame = dict(
                    packet_a.as_dict(), hc_received_ns=457_000_000, input_mode="controller"
                )
                runtime._on_pose(packet_a, ctrl_frame)
                runtime._on_hand(hand_snapshot)

                runtime._on_safety_resume.assert_not_called()
                ros_mock.publish.assert_not_called()
                self.assertGreaterEqual(runtime.vr.send_event.call_count, 1)
                sent = runtime.vr.send_event.call_args.args[0]
                self.assertEqual(sent["kind"], "safety_stop")
                self.assertEqual(sent["payload"]["reason"], expected_reason)
                self.assertTrue(sent["payload"]["control_locked"])

        # Passive VR pose/hand packets while locked also emit safety_stop with control_locked.
        passive_packet = PosePacket(
            protocol_version=2,
            sequence=2,
            vr_timestamp=10.1,
            flags=7,
            head=pose,
            left=pose,
            right=pose,
            right_input=ControllerInput(held_mask=0, pressed_mask=0, grip=0.0),
        )
        with tempfile.TemporaryDirectory() as directory:
            runtime = MiddlewareRuntime(validate_config({}), Path(directory))
            runtime.ros = cases[-1][0]
            runtime.vr = Mock()
            runtime._on_safety_resume = Mock()

            runtime._on_pose(
                passive_packet,
                dict(passive_packet.as_dict(), hc_received_ns=458_000_000, input_mode="controller"),
            )
            runtime._on_safety_resume.assert_not_called()
            runtime.ros.publish.assert_not_called()
            sent = runtime.vr.send_event.call_args.args[0]
            self.assertEqual(sent["kind"], "safety_stop")
            self.assertEqual(sent["payload"]["reason"], "无法控制在程序控制类型下")
            self.assertTrue(sent["payload"]["control_locked"])


if __name__ == "__main__":
    unittest.main()
