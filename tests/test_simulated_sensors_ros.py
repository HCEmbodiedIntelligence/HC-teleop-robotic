"""Run the dedicated demo reader on an isolated ROS graph and inspect its actual MCAP."""
import json
import os
from pathlib import Path
import time

from mcap.reader import make_reader
import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState, CompressedImage
import yaml

from middleware.core.recording.ros_recording_executor import RosRecordingExecutor
from middleware.core.recording.sensor_sources import GROUPS, HAND, PREFIX, configure_sources, discover
from middleware.core.recording.simulated_sensors import load_hands, FRAME_ID
from middleware.core.recording.topic_recorder import TopicRecorder

PROFILE = Path(__file__).resolve().parents[1] / "adapters/robots/x1"


def test_demo_recording_is_private_and_survives_two_captures(tmp_path, monkeypatch):
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    domain = int(os.environ["ROS_DOMAIN_ID"])
    assert domain != 13
    monkeypatch.setenv("HC_TELEOP_CONFIG_DIR", str(tmp_path))
    monkeypatch.setenv("HC_RUNTIME_MODE", "teleop")
    (tmp_path / "sensors.yaml").write_text(yaml.safe_dump({name: "simulated" for name in GROUPS}))
    config = yaml.safe_load((PROFILE / "middleware.yaml").read_text())
    config["robot_profiles"] = dict(active=PROFILE.name, root=str(PROFILE.parent))
    meta = configure_sources(config, tmp_path)
    assert set(json.loads(meta["sensor_sources"]).values()) == {"simulated"}
    items = [i for i in config["ros"]["subscriptions"] if i["topic"].startswith(PREFIX + "/")]
    config["ros"].update(domain_id=domain, subscriptions=items)
    recorder = TopicRecorder({"directory": "captures"}, tmp_path, topics=items)
    receiver = RosRecordingExecutor(config["ros"], recorder)
    rclpy.init(args=[], domain_id=domain)
    node = rclpy.create_node("simulated_sensor_readback")
    try:
        receiver.prepare_recording()
        deadline = time.monotonic() + 7
        while time.monotonic() < deadline:
            status = receiver.status()
            assert not status.get("error"), status
            health = status["topic_health"]
            if len(health) == 9 and all(h["state"] == "ok" for h in health.values()):
                break
            time.sleep(.05)
        else:
            raise AssertionError(status)
        pid = status["readers"][0]["pid"]
        assert status["readers"][0]["group"] == "simulated"
        inputs = status["readers"][0]["simulated_hand_inputs"]
        assert set(inputs) == {"left", "right"}
        assert not any(h["fresh"] or h["accepted"] for h in inputs.values())
        assert status["readers"][0]["reported_at"] > time.time() - 1.2
        assert not any(node.count_publishers(item["topic"]) for item in items)
        assert not node.count_publishers(HAND)
        assert not node.count_publishers("/action/left_hand/joint_states")
        # A real publisher with a different type must not be auto-selected.
        node.create_publisher(CompressedImage, HAND, 1)
        assert not discover(GROUPS["hands"], .2)
        for run in range(2):
            path = Path(recorder.start(f"simulated_test_{run}.mcap", meta))
            time.sleep(.45)
            result = recorder.stop()
            assert not result["error"] and not result["dropped"]
            assert receiver.status()["readers"][0]["pid"] == pid
            rows = {}
            with path.open("rb") as stream:
                for _, channel, msg in make_reader(stream).iter_messages():
                    rows.setdefault(channel.topic, []).append(msg.data)
            assert set(rows) == {i["topic"] for i in items}
            assert min(len(samples) for samples in rows.values()) >= 4
            hand = deserialize_message(rows[PREFIX + HAND][0], JointState)
            assert hand.header.frame_id == FRAME_ID and len(hand.position) == 20
            for side in ("left", "right"):
                color = rows[PREFIX + f"/observation/cameras/{side}_wrist/color/compressed"]
                frames = [deserialize_message(b, CompressedImage) for b in color]
                assert all(m.header.frame_id.startswith("simulated_") for m in frames)
                assert len({bytes(m.data) for m in frames}) >= 2
    finally:
        recorder.stop()
        receiver.stop()
        recorder.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def test_trigger_echo_expires_and_does_not_contaminate_other_hand():
    left, right = load_hands(PROFILE)
    msg = JointState(name=list(left.names), position=list(left.closed))
    msg.header.stamp.sec = 1
    left.receive(msg, 1_000_000_001, 100)
    assert left.sample(200) == left.closed and right.sample(200) == right.opened
    assert left.sample(250_000_100) == left.opened
    left.receive(msg, 2_000_000_000, 300)
    assert left.sample(310) == left.opened


def test_x1l_demo_distinguishes_no_input_from_open_rejected_and_expired():
    left, right = load_hands(PROFILE.parent / "x1l")
    assert right.input_status(0)["last_valid_age_ms"] is None
    msg = JointState(name=list(left.names), position=list(left.opened))
    msg.header.stamp.sec = 1
    left.receive(msg, 1_000_000_000, 0)
    assert left.input_status(0) == dict(accepted=1, rejected=0, non_open=0,
                                        fresh=True, closure=0., last_valid_age_ms=0.)
    msg.position = list(left.closed)
    left.receive(msg, 1_050_000_000, 50_000_000)
    assert left.input_status(60_000_000)["closure"] == 1.
    assert left.input_status(250_000_000) == dict(accepted=2, rejected=0, non_open=1,
                                                  fresh=False, closure=0., last_valid_age_ms=250.)
    left.receive(msg, 2_000_000_000, 1_000_000_000)
    assert left.input_status(1_000_000_000)["rejected"] == 1
    assert not right.input_status(1_000_000_000)["accepted"]
