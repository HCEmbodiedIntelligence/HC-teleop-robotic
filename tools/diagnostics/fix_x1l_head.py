#!/usr/bin/env python3
"""只读检查或另存 X1L 录包。需 ROS 2 Humble 环境，无需运行任何节点。"""
import argparse
import hashlib
import json
import math
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
from functools import lru_cache
from itertools import zip_longest
from pathlib import Path

# Load ROS from the sourced system environment before repository fallbacks.
REPO = Path(__file__).resolve().parents[2]
URDF = REPO / "adapters/robots/x1l/urdf/x1l.urdf"
sys.path.extend(str(p) for p in (REPO / "upload_client", REPO / ".deps") if str(p) not in sys.path)

import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, JointState
from rclpy.serialization import deserialize_message, serialize_message
from mcap.reader import make_reader
from mcap.writer import Writer, CompressionType
from mcap.records import Attachment, Channel, DataEnd, Header, Message, Metadata, Schema
from mcap.stream_reader import StreamReader

HEAD = "/observation/cameras/head/extrinsics"
INFO = "/observation/cameras/head/camera_info"
JOINTS = "/observation/joint_states"
OLD, NEW = "TBXJ_Link", "eye_rgb_optical"
FLIP = np.diag([-1., -1., 1.])
PROFILE = "hc-topic-video/v1"


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def chain():
    joints = {j.find("child").get("link"): j for j in ET.parse(URDF).findall("joint")}
    link, parts = OLD, []
    while link != "base_link":
        j = joints[link]
        origin = j.find("origin")
        xyz, rpy = (np.fromstring(origin.get(k, "0 0 0"), sep=" ") for k in ("xyz", "rpy"))
        axis = None if j.get("type") == "fixed" else np.fromstring(j.find("axis").get("xyz"), sep=" ")
        parts.append((j.get("name"), xyz, Rotation.from_euler("xyz", rpy).as_matrix(), axis))
        link = j.find("parent").get("link")
    return parts[::-1]


CHAIN = chain()
NAMES = [name for name, _, _, axis in CHAIN if axis is not None]


@lru_cache(maxsize=4096)
def fk(angles):
    rot, pos = np.eye(3), np.zeros(3)
    values = iter(angles)
    for _, xyz, zero, axis in CHAIN:
        pos = pos + rot @ xyz
        rot = rot @ zero
        if axis is not None:
            rot = rot @ Rotation.from_rotvec(axis * next(values)).as_matrix()
    return rot, pos


def stamp(msg):
    s = msg.header.stamp
    return (s.sec, s.nanosec)


def audit(path, is_bundle):
    """Compare every head message against same-stamp URDF FK, not just the frame name."""
    joints, poses, info = {}, [], set()
    with path.open("rb") as f:
        reader = make_reader(f, validate_crcs=True)
        profile = reader.get_header().profile
        require(profile == (PROFILE if is_bundle else "ros2"), "打包版请传包含 raw.mcap 的完整目录，单文件请用 .bundle_sources 下的 ROS 2 MCAP")
        sessions = [m.metadata for m in reader.iter_metadata() if m.name == "hc_teleop.session"]
        require(len(sessions) == 1 and sessions[0].get("profile_id", "").lower() == "x1l",
                "没有明确的 X1L 录制标记，已拒绝修改")
        s = reader.get_summary()
        require(s is not None and s.statistics is not None, "缺少 MCAP 索引或统计，需先恢复原包")
        types = {HEAD: TransformStamped, INFO: CameraInfo, JOINTS: JointState}
        for schema, c, m in reader.iter_messages(topics=types.keys(), log_time_order=False):
            cls = types[c.topic]
            ros_type = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
            require(c.message_encoding == "cdr" and schema is not None and schema.name == ros_type,
                    "话题类型不符 " + c.topic)
            obj = deserialize_message(m.data, cls)
            if c.topic == JOINTS:
                q = dict(zip(obj.name, obj.position, strict=True))
                # The published X1L bridge uses zero when neck joints are absent.
                angles = tuple(q.get(n, 0.) if n in ("JB_Joint", "TB_Joint") else q[n] for n in NAMES)
                require(joints.setdefault(stamp(obj), angles) == angles, "同一时间戳对应多组关节")
            elif c.topic == INFO:
                info.add(obj.header.frame_id)
            else:
                poses.append(obj)
    require(info == {NEW} and poses, "头部 CameraInfo 不匹配或缺少外参")
    frames = {m.child_frame_id for m in poses}
    require(frames in ({OLD}, {NEW}), "子帧混杂或未知，请单独检查")
    frame = next(iter(frames))
    max_a = max_t = 0.
    for msg in poses:
        require(msg.header.frame_id == "base_link" and stamp(msg) in joints,
                "父帧异常或没有同时间戳关节反馈 " + str(stamp(msg)))
        rot, pos = fk(joints[stamp(msg)])
        expected = rot @ FLIP if frame == NEW else rot
        q, t = msg.transform.rotation, msg.transform.translation
        xyzw = [q.x, q.y, q.z, q.w]
        require(abs(np.linalg.norm(xyzw) - 1) < 1e-6, "无效四元数")
        actual = Rotation.from_quat(xyzw).as_matrix()
        da = math.degrees(Rotation.from_matrix(expected.T @ actual).magnitude())
        dt = float(np.linalg.norm(pos - [t.x, t.y, t.z]))
        require(da < 0.001 and dt < 1e-5, "姿态与 X1L 原始/光学模型不符，拒绝重复旋转 " + str(stamp(msg)))
        max_a, max_t = max(da, max_a), max(dt, max_t)
    return dict(child=frame, count=len(poses), max_deg_vs_frame=max_a, max_m_vs_fk=max_t,
                messages=s.statistics.message_count, recording_id=sessions[0].get("recording_id"))


def corrected(data):
    msg = deserialize_message(data, TransformStamped)
    require((msg.header.frame_id, msg.child_frame_id) == ("base_link", OLD), "外参发生变化")
    q = msg.transform.rotation
    # Hamilton product in xyzw order, q_new = q_old * (0, 0, 1, 0).
    q.x, q.y, q.z, q.w = q.y, -q.x, q.w, -q.z
    msg.child_frame_id = NEW
    return msg


def encode_optical(msg):
    # Fast CDR may leave arbitrary padding after the two frame strings. For
    # base_link -> eye_rgb_optical, clear those bytes in the ROS 2 CDR1 output.
    data = bytearray(serialize_message(msg))
    require(data[:2] == b"\x00\x01" and len(data) == 108 and
            data[16:26] == b"base_link\0" and data[32:48] == b"eye_rgb_optical\0",
            "意外的 TransformStamped 序列化格式")
    data[26:28] = bytes(2)
    data[48:52] = bytes(4)
    return bytes(data)


def rewrite(src, dst):
    ids = set()
    with src.open("rb") as source, dst.open("xb") as target:
        writer = Writer(target, compression=CompressionType.ZSTD, enable_crcs=True, enable_data_crcs=True)
        for rec in StreamReader(source, validate_crcs=True).records:
            if isinstance(rec, Header):
                writer.start(profile=rec.profile, library=rec.library)
            elif isinstance(rec, Schema):
                require(writer.register_schema(rec.name, rec.encoding, rec.data) == rec.id, "非标准 schema 编号")
            elif isinstance(rec, Channel):
                require(writer.register_channel(rec.topic, rec.message_encoding, rec.schema_id, rec.metadata) == rec.id,
                        "非标准 channel 编号")
                if rec.topic == HEAD:
                    ids.add(rec.id)
            elif isinstance(rec, Message):
                data = encode_optical(corrected(rec.data)) if rec.channel_id in ids else rec.data
                writer.add_message(rec.channel_id, rec.log_time, data, rec.publish_time, rec.sequence)
            elif isinstance(rec, Metadata):
                writer.add_metadata(rec.name, rec.metadata)
            elif isinstance(rec, Attachment):
                writer.add_attachment(rec.create_time, rec.log_time, rec.name, rec.media_type, rec.data)
            elif isinstance(rec, DataEnd):
                break
        else:
            raise ValueError("原始 MCAP 未正常结束")
        writer.finish()


def verify_copy(src, dst, before, is_bundle):
    after = audit(dst, is_bundle)
    require(after["child"] == NEW and before["count"] == after["count"], "光学外参数量不一致")
    with src.open("rb") as a, dst.open("rb") as b:
        left, right = make_reader(a, validate_crcs=True), make_reader(b, validate_crcs=True)
        sa, sb = left.get_summary(), right.get_summary()
        require(left.get_header() == right.get_header() and sa.schemas == sb.schemas and sa.channels == sb.channels,
                "MCAP profile、schema 或话题发生变化")
        require(list(left.iter_metadata()) == list(right.iter_metadata()) and
                list(left.iter_attachments()) == list(right.iter_attachments()), "MCAP 附加记录变化")
        count = changed = 0
        for i, j in zip_longest(left.iter_messages(log_time_order=False), right.iter_messages(log_time_order=False)):
            require(i is not None and j is not None, "消息数量变化")
            _, ch, m = i
            n = j[2]
            require((m.channel_id, m.sequence, m.log_time, m.publish_time) ==
                    (n.channel_id, n.sequence, n.log_time, n.publish_time), "通道、顺序或时间戳变化")
            if ch.topic == HEAD:
                require(corrected(m.data) == deserialize_message(n.data, TransformStamped), "头部外参含额外差异")
                changed += 1
            else:
                require(m.data == n.data, "其他话题内容变化 " + ch.topic)
            count += 1
        require(count == before["messages"] == after["messages"] and changed == before["count"], "统计不一致")
    return after


def bundle_assets(src, dst, recording_id):
    from humanoid_upload.bundle import checksum
    from humanoid_upload.common import canonical

    allowed = {"raw.mcap", "manifest.json", "session.json", "videos"}
    require({p.name for p in src.iterdir()} == allowed, "只接受标准四项录包目录，额外上传标记或文件需单独处理")
    require(not any(p.is_symlink() for p in src.rglob("*")), "录包中不应包含符号链接")
    session = json.loads((src / "session.json").read_bytes())
    manifest = json.loads((src / "manifest.json").read_bytes())
    require(session["schema_version"] == PROFILE and session["session_id"] == recording_id and
            manifest["state"] == "completed" and
            hashlib.sha256(canonical(session)).hexdigest() == manifest["session_sha256"], "会话校验失败")
    entries = manifest["committed"]
    files = {p.relative_to(src).as_posix() for p in (src / "videos").iterdir() if p.is_file()}
    require(len(entries) == 1 + len(files) and {e["path"] for e in entries} == files | {"raw.mcap"} and
            files == {v["path"] for v in session["videos"]}, "清单和实际视频不匹配")
    (dst / "videos").mkdir()
    shutil.copyfile(src / "session.json", dst / "session.json")
    for entry in entries:
        rel = entry["path"]
        facts = {k: entry[k] for k in ("size_bytes", "sha256", "crc64")}
        if rel == "raw.mcap":
            require(checksum(src / rel) == facts, "原 raw.mcap 与清单不一致")
            entry.update(checksum(dst / rel))
        else:
            shutil.copyfile(src / rel, dst / rel)
            require(checksum(dst / rel) == facts, "视频校验失败 " + rel)
    (dst / "manifest.json").write_bytes(canonical(manifest) + b"\n")


def process(path, out):
    require(not path.is_symlink(), "请使用实际路径")
    path = path.resolve(strict=True)
    bundle = path.is_dir()
    src = path / "raw.mcap" if bundle else path
    require(src.is_file() and src.suffix == ".mcap" and not src.is_symlink(), "请输入完整录包目录或独立 MCAP")
    st = src.stat()
    before = audit(src, bundle)
    result = dict(source=str(path), before=before)
    if before["child"] == NEW:
        return dict(result, status="already_optical")
    if not out:
        return dict(result, status="needs_fix")
    root = out.resolve()
    require(not root.is_relative_to(path), "输出目录不能在原包里面")
    dest = root / path.name
    require(not dest.exists() and not dest.is_symlink(), "拒绝覆盖 " + str(dest))
    root.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root, prefix=".optical-") as tmp:
        staged = Path(tmp) / path.name
        if bundle:
            staged.mkdir()
        target = staged / "raw.mcap" if bundle else staged
        rewrite(src, target)
        after = verify_copy(src, target, before, bundle)
        if bundle:
            bundle_assets(path, staged, before["recording_id"])
        end = src.stat()
        require((st.st_ino, st.st_size, st.st_mtime_ns) == (end.st_ino, end.st_size, end.st_mtime_ns),
                "处理时原文件发生变化")
        require(not dest.exists() and not dest.is_symlink(), "目标已存在")
        staged.rename(dest)
    return dict(result, status="corrected", output=str(dest), after=after)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("inputs", type=Path, nargs="+", help="一个或多个 bundle 目录或 .bundle_sources 的 .mcap")
    p.add_argument("--out", type=Path, help="另存目录。省略时只检查外参，不写入")
    args = p.parse_args()
    failures = 0
    for src in args.inputs:
        try:
            report = process(src, args.out)
        except Exception as exc:
            failures += 1
            report = dict(source=str(src), status="rejected", reason=str(exc) or type(exc).__name__)
        print(json.dumps(report, ensure_ascii=False, allow_nan=False), flush=True)
    return int(failures > 0)


if __name__ == "__main__":
    os.umask(0o077)
    sys.exit(main())
