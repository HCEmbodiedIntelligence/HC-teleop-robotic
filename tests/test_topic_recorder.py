import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from mcap.reader import make_reader
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from middleware.core.recording.topic_recorder import TopicRecorder


class TopicRecorderTests(unittest.TestCase):
    def test_unchanged_mcap_inspection_is_cached(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = TopicRecorder({"directory": "recordings"}, Path(directory))
            recorder.directory.mkdir(parents=True)
            (recorder.directory / 'cached.mcap').write_bytes(b'cached')
            metadata = {
                'duration_sec': 1.0, 'duration_human': '1.0s', 'message_count': 2,
                'topic_count': 1, 'channels': [], 'avg_rate_hz': 2.0,
                'profile_id': '', 'profile_display_name': '', 'robot_name': '',
                'controller_config': '', 'free_joints': [],
            }
            with patch('middleware.core.recording.topic_recorder._inspect_mcap_file', return_value=metadata) as inspect:
                recorder.list_recordings('mcap')
                recorder.list_recordings('mcap')
            inspect.assert_called_once()

    def test_batch_lerobot_conversion_is_queued_in_one_process(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = TopicRecorder({"directory": "recordings", "lerobot_fps": 20}, Path(directory))
            recorder.directory.mkdir(parents=True)
            (recorder.directory / 'one.mcap').write_bytes(b'one')
            (recorder.directory / 'two.mcap').write_bytes(b'two')

            class Process:
                pid = 31415

            with patch('middleware.core.recording.lerobot_export.ensure_export_available'), \
                    patch('middleware.core.recording.topic_recorder.subprocess.Popen', return_value=Process()) as spawn:
                result = recorder.convert_recordings_to_lerobot(['one.mcap', 'two.mcap'])

            self.assertEqual(result['accepted'], ['one.mcap', 'two.mcap'])
            self.assertEqual(result['pid'], 31415)
            spawn.assert_called_once()
            spec_path = Path(spawn.call_args.args[0][-1])
            spec = json.loads(spec_path.read_text())
            self.assertEqual([Path(item['source']).name for item in spec['items']], ['one.mcap', 'two.mcap'])
            self.assertEqual([item['fps'] for item in spec['items']], [20, 20])
    def test_frozen_capture_omits_implicit_public_topics_and_resets_on_next_start(self):
        kind = 'std_msgs/msg/String'
        topics = [dict(topic='/original', type=kind),
                  dict(topic='/implicit', type=kind, ordinary_public=True)]
        with tempfile.TemporaryDirectory() as directory:
            recorder = TopicRecorder({}, Path(directory), topics=topics)
            for name, metadata, expected in [('task', {'capture_snapshot': '{}'}, ['/original']),
                                             ('ordinary', {}, ['/original', '/implicit'])]:
                recorder.start(name+'.mcap', metadata)
                for item in topics:
                    recorder.record(dict(kind='ros_message', topic=item['topic'], msg_type=kind,
                                         _raw=serialize_message(String(data=name))))
                recorder.stop()
                with recorder.path.open('rb') as stream:
                    self.assertEqual([c.topic for _, c, _ in make_reader(stream).iter_messages()], expected)

    def test_records_16bit_png_depth_as_ros2_cdr(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = TopicRecorder({"directory": "recordings"}, Path(directory))
            recorder.start("depth.mcap")
            depth = CompressedImage(
                format="16UC1; png",
                data=b"\x89PNG\r\n\x1a\nsynthetic-depth",
            )
            recorder.record(
                {
                    "kind": "ros_message",
                    "topic": "/io_teleop/camera_head/depth",
                    "msg_type": "sensor_msgs/msg/CompressedImage",
                    "_raw": bytes(serialize_message(depth)),
                }
            )
            recorder.stop()

            with recorder.path.open("rb") as stream:
                messages = list(make_reader(stream).iter_messages())
            self.assertEqual(len(messages), 1)
            schema, channel, message = messages[0]
            self.assertEqual(channel.topic, "/io_teleop/camera_head/depth")
            self.assertEqual(schema.name, "sensor_msgs/msg/CompressedImage")
            restored = deserialize_message(message.data, CompressedImage)
            self.assertEqual(restored.format, "16UC1; png")
            self.assertTrue(bytes(restored.data).startswith(b"\x89PNG"))

    def test_records_ros_events_as_mcap(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            recorder = TopicRecorder(
                {"directory": "recordings"}, root
            )
            recorder.start()
            msg = String(data="test_payload")
            recorder.record(
                {
                    "kind": "ros_message",
                    "topic": "/hc_teleop/test",
                    "msg_type": "std_msgs/msg/String",
                    "_raw": bytes(serialize_message(msg)),
                    "payload": {"data": "test_payload"},
                }
            )
            recorder.stop()

            self.assertIsNotNone(recorder.path)
            self.assertTrue(recorder.path.name.endswith(".mcap"))
            with recorder.path.open("rb") as f:
                reader = make_reader(f)
                messages = list(reader.iter_messages())
                self.assertEqual(len(messages), 1)
                schema, channel, message = messages[0]
                self.assertEqual(channel.topic, "/hc_teleop/test")
                self.assertEqual(schema.name, "std_msgs/msg/String")
            self.assertEqual(recorder.status()["messages"], 1)

    def test_records_and_lists_robot_profile_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = TopicRecorder({"directory": "recordings"}, Path(directory))
            recorder.start(
                "openarm_session.mcap",
                {
                    "profile_id": "openarmx",
                    "profile_display_name": "OpenArmX Bimanual",
                    "robot_name": "openarmx",
                    "controller_config": "controller_v23.yml",
                    "free_joints": '["openarmx_right_joint1"]',
                },
            )
            started = recorder.status()["capture_window"]["admission_start_ns"]
            self.assertTrue(recorder.record({"kind": "event", "data": 1}))
            stopped = recorder.request_capture_stop()["stop_requested_ns"]
            recorder.stop()

            item = recorder.list_recordings()[0]
            self.assertEqual(item["profile_id"], "openarmx")
            self.assertEqual(item["profile_display_name"], "OpenArmX Bimanual")
            self.assertEqual(item["robot_name"], "openarmx")
            self.assertEqual(item["free_joints"], ["openarmx_right_joint1"])

            compact = recorder.list_recordings("mcap", compact=True)[0]
            self.assertEqual(compact["profile_id"], "openarmx")
            reloaded = TopicRecorder({"directory": "recordings"}, Path(directory))
            with patch(
                "middleware.core.recording.topic_recorder._inspect_mcap_file",
                side_effect=AssertionError("persistent compact cache was not used"),
            ):
                compact_after_restart = reloaded.list_recordings(
                    "mcap", compact=True
                )[0]
            self.assertEqual(compact_after_restart["profile_id"], "openarmx")

            reloaded._inspection_cache_path(recorder.path).unlink()
            reloaded._inspection_cache.clear()
            pending = reloaded.list_recordings("mcap", compact=True)[0]
            self.assertTrue(pending["inspection_pending"])
            reloaded._inspection_process.join(timeout=5)
            self.assertFalse(reloaded._inspection_process.is_alive())
            reloaded._inspection_cache.clear()
            indexed = reloaded.list_recordings("mcap", compact=True)[0]
            self.assertFalse(indexed["inspection_pending"])
            self.assertEqual(indexed["profile_id"], "openarmx")

            with recorder.path.open("rb") as stream:
                metadata = list(make_reader(stream).iter_metadata())
            self.assertCountEqual([entry.name for entry in metadata], [
                "hc_teleop.session", "hc_teleop.record_only",
                "hc_teleop.capture_window", "hc_teleop.capture_audit",
            ])
            entries = {entry.name: entry.metadata for entry in metadata}
            self.assertEqual(entries["hc_teleop.record_only"], {"topic": "/events"})
            self.assertEqual(entries["hc_teleop.session"]["profile_id"], "openarmx")
            window = entries["hc_teleop.capture_window"]
            self.assertEqual(int(window["admission_start_ns"]), started)
            self.assertEqual(int(window["stop_requested_ns"]), stopped)
            self.assertGreaterEqual(int(window["raw_ingress_closed_ns"]), stopped)

    def test_dynamic_start_stop_recording(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            recorder = TopicRecorder(
                {"directory": "recordings"}, root
            )
            self.assertFalse(recorder.status()["recording"])
            path_str = recorder.start("custom_run.mcap")
            self.assertTrue(recorder.status()["recording"])
            recorder.record({"kind": "event", "data": 123})
            status = recorder.stop()
            self.assertFalse(status["recording"])
            self.assertEqual(status["messages"], 1)
            self.assertTrue(Path(path_str).is_file())
            self.assertTrue(path_str.endswith(".mcap"))

    def test_list_and_delete_recordings(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            recorder = TopicRecorder(
                {"directory": "recordings"}, root
            )
            # Create two recordings
            p1 = recorder.start("run_1.mcap")
            recorder.record({"kind": "event", "idx": 1})
            recorder.stop()

            p2 = recorder.start("run_2.mcap")
            recorder.record({"kind": "event", "idx": 2})

            files = recorder.list_recordings()
            self.assertEqual(len(files), 2)
            # run_2 is actively recording
            r2_item = next(f for f in files if f["filename"] == "run_2.mcap")
            self.assertTrue(r2_item["is_current"])

            mark = recorder.mark_current_or_latest("test")
            self.assertEqual(mark["filename"], "run_2.mcap")
            self.assertTrue(mark["recording"])
            r2_item = next(f for f in recorder.list_recordings() if f["filename"] == "run_2.mcap")
            self.assertTrue(r2_item["marked"])
            self.assertEqual(r2_item["mark_source"], "test")

            # Cannot delete active file
            with self.assertRaises(ValueError):
                recorder.delete_recording("run_2.mcap")

            # Can delete completed file
            recorder.delete_recording("run_1.mcap")
            self.assertFalse(Path(p1).exists())
            self.assertEqual(len(recorder.list_recordings()), 1)

            recorder.stop()
            recorder.delete_recording("run_2.mcap")
            self.assertEqual(len(recorder.list_recordings()), 0)
            self.assertFalse((recorder.directory / ".run_2.mcap.mark.json").exists())

    def test_all_event_and_provenance_channels_use_legacy_ros2_cdr(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = TopicRecorder({"directory": "recordings"}, Path(directory))
            raw = bytes(serialize_message(String(data="original ROS payload")))
            sample = {"role": "initial_observation", "topic": "/observation/joint_states"}
            try:
                recorder.start("legacy_encoding.mcap")
                stamp = time.time_ns()
                event_payload = {"source": "feedback_hold", "sent_to_robot": False,
                                 "description": "重新授权", "source_stamp_ns": stamp-10}
                self.assertTrue(recorder.record({"kind": "ros_message", "topic": "/raw",
                    "msg_type": "std_msgs/msg/String", "_raw": raw, "stamp_ns": stamp,
                    "_provenance": sample}))
                self.assertTrue(recorder.record({"topic": "/events/recording/action_provenance",
                    "payload": event_payload, "stamp_ns": stamp+1}))
                self.assertTrue(recorder.record({"topic": "/events/fallback", "kind": "custom",
                    "data": "中文", "stamp_ns": stamp+2}))
                result = recorder.stop()
                self.assertIsNone(result["error"])
                with recorder.path.open("rb") as stream:
                    reader = make_reader(stream, validate_crcs=True)
                    summary = reader.get_summary()
                    rows = list(reader.iter_messages())
                    metadata = list(reader.iter_metadata())
                self.assertTrue(all(s.encoding == "ros2msg" for s in summary.schemas.values()))
                self.assertTrue(all(c.message_encoding == "cdr" for c in summary.channels.values()))
                self.assertEqual(len(summary.schemas), 1)
                original = next(m for _, c, m in rows if c.topic == "/raw")
                self.assertEqual(original.data, raw)
                self.assertEqual((original.log_time, original.publish_time), (stamp, stamp))
                events = {c.topic: (json.loads(deserialize_message(m.data, String).data), m)
                          for _, c, m in rows if c.topic != "/raw"}
                self.assertEqual(events["/events/recording/action_provenance"][0], event_payload)
                self.assertEqual(events["/events/recording/sample_provenance"][0], sample)
                self.assertEqual(events["/events/fallback"][0]["data"], "中文")
                self.assertEqual(events["/events/recording/action_provenance"][1].publish_time, stamp+1)
                record_only = {m.metadata["topic"] for m in metadata if m.name == "hc_teleop.record_only"}
                self.assertTrue(set(events) <= record_only)
            finally:
                recorder.shutdown()


if __name__ == "__main__":
    unittest.main()
