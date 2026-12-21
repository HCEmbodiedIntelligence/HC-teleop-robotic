"""Exercise offline X1L repair against ROS 2 CDR, without a ROS graph."""
import hashlib
import json

import pytest
from mcap.reader import make_reader
from mcap.writer import Writer

from humanoid_upload.bundle import checksum
from humanoid_upload.common import canonical

pytest.importorskip("rclpy")
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CameraInfo, JointState

from tools.diagnostics import fix_x1l_head as repair


def write_capture(path, *, profile="x1l", child="TBXJ_Link", stamp=1, bundle=False):
    joints = JointState()
    joints.name = ["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"]
    joints.position = [0.0] * 4
    joints.header.stamp.sec = 1
    info = CameraInfo()
    info.header.frame_id = "eye_rgb_optical"
    pose = TransformStamped()
    pose.header.stamp.sec = stamp
    pose.header.frame_id = "base_link"
    pose.child_frame_id = child
    # Zero-waist mechanical pose, independently specified from the bridge.
    t, q = pose.transform.translation, pose.transform.rotation
    t.x, t.y, t.z = 0.1343135734, -0.0095624999, 1.5674354300
    q.x, q.y, q.z, q.w = 0.6123724357, 0.6123724357, 0.3535533906, 0.3535533906
    with path.open("wb") as f:
        w = Writer(f)
        w.start(profile=repair.PROFILE if bundle else "ros2")
        w.add_metadata("hc_teleop.session", {"profile_id": profile, "recording_id": "test"})
        for seq, (topic, msg, schema) in enumerate([
            (repair.JOINTS, joints, "sensor_msgs/msg/JointState"),
            (repair.INFO, info, "sensor_msgs/msg/CameraInfo"),
            (repair.HEAD, pose, "geometry_msgs/msg/TransformStamped"),
        ]):
            sid = w.register_schema(schema, "ros2msg", b"")
            cid = w.register_channel(topic, "cdr", sid)
            w.add_message(cid, 100 + seq, serialize_message(msg), 90 + seq, seq)
        w.finish()
    return pose


def test_correct_copy_once_and_protect_source(tmp_path):
    src, out = tmp_path / "capture.mcap", tmp_path / "out"
    original = write_capture(src)
    raw = src.read_bytes()
    assert repair.process(src, None)["status"] == "needs_fix"
    assert repair.process(src, out)["status"] == "corrected"
    dest = out / src.name
    with dest.open("rb") as f:
        _, _, record = next(make_reader(f).iter_messages(topics=[repair.HEAD]))
    fixed = deserialize_message(record.data, TransformStamped)
    assert fixed.header == original.header
    assert fixed.child_frame_id == "eye_rgb_optical"
    assert fixed.transform.translation == original.transform.translation
    q = fixed.transform.rotation
    assert [q.x, q.y, q.z, q.w] == pytest.approx([0.6123724357, -0.6123724357, 0.3535533906, -0.3535533906])
    assert (record.log_time, record.publish_time, record.sequence) == (102, 92, 2)
    assert repair.process(dest, tmp_path / "again")["status"] == "already_optical"
    assert not (tmp_path / "again").exists()
    with pytest.raises(ValueError, match="拒绝覆盖"):
        repair.process(src, out)
    assert src.read_bytes() == raw


@pytest.mark.parametrize("options,reason", [
    ({"profile": "x1"}, "X1L 录制标记"),
    ({"stamp": 2}, "同时间戳"),
    ({"child": "eye_rgb_optical"}, "姿态与 X1L"),
])
def test_reject_other_robot_or_unverified_pose(tmp_path, options, reason):
    src = tmp_path / "bad.mcap"
    write_capture(src, **options)
    with pytest.raises(ValueError, match=reason):
        repair.process(src, tmp_path / "out")
    assert not (tmp_path / "out").exists()


def test_bundle_updates_mcap_manifest_and_checks_external_video(tmp_path):
    src, out = tmp_path / "capture", tmp_path / "out"
    (src / "videos").mkdir(parents=True)
    video = "videos/head.mp4"
    (src / video).write_bytes(b"opaque video bytes")
    write_capture(src / "raw.mcap", bundle=True)
    session = canonical({"schema_version": repair.PROFILE, "session_id": "test", "videos": [{"path": video}]})
    (src / "session.json").write_bytes(session)
    entries = [dict(path=p, **checksum(src / p)) for p in ("raw.mcap", video)]
    manifest = {"state": "completed", "session_sha256": hashlib.sha256(session).hexdigest(), "committed": entries}
    (src / "manifest.json").write_bytes(canonical(manifest))
    assert repair.process(src, out)["status"] == "corrected"
    dest = out / src.name
    actual = json.loads((dest / "manifest.json").read_bytes())["committed"]
    assert actual[0] == dict(path="raw.mcap", **checksum(dest / "raw.mcap"))
    assert actual[0] != entries[0] and actual[1] == entries[1]
    assert (dest / video).read_bytes() == (src / video).read_bytes()
    (src / video).write_bytes(b"tampered")
    with pytest.raises(ValueError, match="视频校验失败"):
        repair.process(src, tmp_path / "bad")
    assert not (tmp_path / "bad" / src.name).exists()
