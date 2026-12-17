"""Single-pass ROS 2 CDR1 reader with MCAP CRC validation."""
from __future__ import annotations

from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import struct
from typing import Any

from mcap.reader import make_reader

from .schema import HAND_ACTION_TOPICS, VIDEO_ENCODING


class _CdrReader:
    __slots__ = ("raw", "offset", "endian", "length")

    def __init__(self, raw: bytes) -> None:
        if len(raw) < 4 or raw[:2] not in (b"\x00\x00", b"\x00\x01"):
            raise ValueError("invalid CDR header")
        self.raw = raw
        self.offset = 4
        self.endian = "<" if raw[1] else ">"
        self.length = len(raw)

    def align(self, size: int) -> None:
        rem = (self.offset - 4) % size
        if rem:
            self.offset += size - rem

    def int32(self) -> int:
        self.align(4)
        if self.offset + 4 > self.length:
            raise ValueError("truncated int32")
        val = struct.unpack_from(self.endian + "i", self.raw, self.offset)[0]
        self.offset += 4
        return val

    def uint32(self) -> int:
        self.align(4)
        if self.offset + 4 > self.length:
            raise ValueError("truncated uint32")
        val = struct.unpack_from(self.endian + "I", self.raw, self.offset)[0]
        self.offset += 4
        return val

    def string(self) -> str:
        count = self.uint32()
        end = self.offset + count
        if count == 0 or end > self.length or self.raw[end - 1] != 0:
            raise ValueError("invalid CDR string")
        val = self.raw[self.offset : end - 1].decode("utf-8", errors="replace")
        self.offset = end
        return val

    def doubles_fixed(self, count: int) -> tuple[float, ...]:
        self.align(8)
        end = self.offset + 8 * count
        if end > self.length:
            raise ValueError("truncated fixed double array")
        vals = struct.unpack_from(self.endian + f"{count}d", self.raw, self.offset)
        self.offset = end
        return vals

    def doubles_seq(self) -> tuple[float, ...]:
        count = self.uint32()
        if not count:
            return ()
        return self.doubles_fixed(count)

    def header(self) -> tuple[int | None, str]:
        sec = self.int32()
        nanosec = self.uint32()
        frame_id = self.string()
        if sec < 0 or not (0 <= nanosec < 1_000_000_000):
            return None, frame_id
        stamp = sec * 1_000_000_000 + nanosec
        return (stamp if stamp > 0 else None), frame_id


def _decode_joint_state(raw: bytes) -> dict[str, Any]:
    r = _CdrReader(raw)
    stamp, frame_id = r.header()
    n = r.uint32()
    names = tuple(r.string() for _ in range(n))
    pos = r.doubles_seq()
    vel = r.doubles_seq()
    eff = r.doubles_seq()
    return {
        "stamp": stamp,
        "frame_id": frame_id,
        "name": names,
        "position": pos,
        "velocity": vel,
        "effort": eff,
    }


def _decode_pose_stamped(raw: bytes) -> dict[str, Any]:
    r = _CdrReader(raw)
    stamp, frame_id = r.header()
    vals = r.doubles_fixed(7)
    return {
        "stamp": stamp,
        "frame_id": frame_id,
        "position": vals[:3],
        "orientation": vals[3:],
    }


def _decode_twist_stamped(raw: bytes) -> dict[str, Any]:
    r = _CdrReader(raw)
    stamp, frame_id = r.header()
    vals = r.doubles_fixed(6)
    return {
        "stamp": stamp,
        "frame_id": frame_id,
        "linear": vals[:3],
        "angular": vals[3:],
    }


def _decode_transform_stamped(raw: bytes) -> dict[str, Any]:
    r = _CdrReader(raw)
    stamp, frame_id = r.header()
    child_frame_id = r.string()
    vals = r.doubles_fixed(7)
    return {
        "stamp": stamp,
        "frame_id": frame_id,
        "child_frame_id": child_frame_id,
        "translation": vals[:3],
        "rotation": vals[3:],
    }


def _decode_camera_info(raw: bytes) -> dict[str, Any]:
    r = _CdrReader(raw)
    stamp, frame_id = r.header()
    height = r.uint32()
    width = r.uint32()
    distortion_model = r.string()
    d = r.doubles_seq()
    k = r.doubles_fixed(9)
    rot = r.doubles_fixed(9)
    p = r.doubles_fixed(12)
    return {
        "stamp": stamp,
        "frame_id": frame_id,
        "height": height,
        "width": width,
        "distortion_model": distortion_model,
        "d": d,
        "k": k,
        "r": rot,
        "p": p,
    }


def _decode_compressed_image_meta(raw: bytes, encoding: str) -> dict[str, Any]:
    if encoding == VIDEO_ENCODING:
        obj = json.loads(raw.decode("utf-8"))
        hdr = obj.get("header") or {}
        st = hdr.get("stamp") or {}
        sec = int(st.get("sec", 0))
        nsec = int(st.get("nanosec", 0))
        stamp = (
            sec * 1_000_000_000 + nsec
            if sec >= 0 and 0 <= nsec < 1_000_000_000 and (sec > 0 or nsec > 0)
            else None
        )
        return {
            "mode": "video_ref",
            "stamp": stamp,
            "frame_id": str(hdr.get("frame_id", "")),
            "video_path": obj.get("video_path"),
            "frame_index": obj.get("frame_index"),
            "width": obj.get("width"),
            "height": obj.get("height"),
        }
    r = _CdrReader(raw)
    stamp, frame_id = r.header()
    fmt = r.string()
    data_len = r.uint32()
    data_bytes = r.raw[r.offset : r.offset + data_len]
    return {
        "mode": "cdr",
        "stamp": stamp,
        "frame_id": frame_id,
        "format": fmt,
        "data_len": data_len,
        "data": data_bytes,
    }




class RecordingScan:
    """Counters and typed samples populated once, then shared by all nine checks."""

    def __init__(self) -> None:
        self.read_error: str | None = None
        self.metadata: dict[str, dict[str, str]] = {}
        self.channel_schemas: dict[str, str] = {}
        self.channel_encodings: dict[str, str] = {}
        self.msg_counts: Counter[str] = Counter()
        self.log_stamps: dict[str, list[int]] = defaultdict(list)
        self.hdr_stamps: dict[str, list[int]] = defaultdict(list)
        self.invalid_headers: Counter[str] = Counter()
        self.decode_errors: Counter[str] = Counter()
        self.nan_inf_counts: Counter[str] = Counter()
        self.header_log_skew_max_ms: dict[str, float] = defaultdict(float)

        # Detailed per-topic stores
        self.joint_frame_ids: dict[str, Counter[str]] = defaultdict(Counter)
        self.joint_names_seen: dict[str, Counter[tuple[str, ...]]] = defaultdict(Counter)
        self.joint_len_mismatch: Counter[str] = Counter()
        self.joint_dup_names: Counter[str] = Counter()
        self.obs_joint_ts: list[int] = []
        self.obs_joint_pos: list[tuple[float, ...]] = []
        self.act_joint_ts: list[int] = []
        self.act_joint_log_ts: list[int] = []
        self.act_joint_pos: list[tuple[float, ...]] = []
        self.hand_bin_invalid: Counter[str] = Counter()
        self.hand_bin_values: dict[str, Counter[float]] = defaultdict(Counter)
        self.quat_bad_norm: Counter[str] = Counter()
        self.pose_frame_ids: dict[str, Counter[str]] = defaultdict(Counter)
        self.extrinsics_frames: dict[str, Counter[tuple[str, str]]] = defaultdict(Counter)
        self.camera_info_dims: dict[str, set[tuple[int, int]]] = defaultdict(set)
        self.camera_info_bad_k: Counter[str] = Counter()
        self.video_ref_indices: dict[str, list[int]] = defaultdict(list)
        self.video_ref_paths: dict[str, set[str]] = defaultdict(set)
        self.video_ref_dims: dict[str, set[tuple[int, int]]] = defaultdict(set)
        self.raw_image_samples: dict[str, list[tuple[str, bytes]]] = defaultdict(list)

        self.mcap_crc_ok = True


def read_recording(mcap_path: Path) -> RecordingScan:
    scan = RecordingScan()
    try:
        with mcap_path.open("rb") as stream:
            reader = make_reader(stream, validate_crcs=True)
            summary = reader.get_summary()
            if summary:
                for ch in summary.channels.values():
                    sch = summary.schemas.get(ch.schema_id)
                    scan.channel_schemas[ch.topic] = sch.name if sch else ""
                    scan.channel_encodings[ch.topic] = ch.message_encoding
            for rec in reader.iter_metadata():
                scan.metadata[rec.name] = dict(rec.metadata)

            for schema, channel, message in reader.iter_messages(log_time_order=False):
                topic = channel.topic
                sch_name = schema.name if schema else scan.channel_schemas.get(topic, "")
                enc = channel.message_encoding
                scan.channel_schemas[topic] = sch_name
                scan.channel_encodings[topic] = enc
                scan.msg_counts[topic] += 1
                scan.log_stamps[topic].append(message.log_time)

                try:
                    if sch_name == "sensor_msgs/msg/JointState":
                        js = _decode_joint_state(message.data)
                        st = js["stamp"]
                        if st is None:
                            scan.invalid_headers[topic] += 1
                        else:
                            scan.hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > scan.header_log_skew_max_ms[topic]:
                                scan.header_log_skew_max_ms[topic] = skew
                        scan.joint_frame_ids[topic][js["frame_id"]] += 1
                        names = js["name"]
                        pos = js["position"]
                        vel = js["velocity"]
                        eff = js["effort"]
                        scan.joint_names_seen[topic][names] += 1
                        if len(names) != len(pos):
                            scan.joint_len_mismatch[topic] += 1
                        if len(set(names)) != len(names):
                            scan.joint_dup_names[topic] += 1
                        if any(not math.isfinite(v) for v in (*pos, *vel, *eff)):
                            scan.nan_inf_counts[topic] += 1
                        elif topic == "/observation/joint_states":
                            scan.obs_joint_ts.append(st if st is not None else message.log_time)
                            scan.obs_joint_pos.append(pos)
                        elif topic == "/action/joint_states":
                            scan.act_joint_ts.append(st if st is not None else message.log_time)
                            scan.act_joint_log_ts.append(message.log_time)
                            scan.act_joint_pos.append(pos)
                        elif topic in HAND_ACTION_TOPICS and names and names[-1] == "gripper_bin" and len(pos) == len(names):
                            gb = pos[-1]
                            scan.hand_bin_values[topic][gb] += 1
                            if gb not in (0.0, 1.0):
                                scan.hand_bin_invalid[topic] += 1

                    elif sch_name == "geometry_msgs/msg/PoseStamped":
                        ps = _decode_pose_stamped(message.data)
                        st = ps["stamp"]
                        if st is None:
                            scan.invalid_headers[topic] += 1
                        else:
                            scan.hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > scan.header_log_skew_max_ms[topic]:
                                scan.header_log_skew_max_ms[topic] = skew
                        scan.pose_frame_ids[topic][ps["frame_id"]] += 1
                        vals = (*ps["position"], *ps["orientation"])
                        if any(not math.isfinite(v) for v in vals):
                            scan.nan_inf_counts[topic] += 1
                        else:
                            qx, qy, qz, qw = ps["orientation"]
                            qnorm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
                            if abs(qnorm - 1.0) > 1e-2:
                                scan.quat_bad_norm[topic] += 1

                    elif sch_name == "geometry_msgs/msg/TwistStamped":
                        tw = _decode_twist_stamped(message.data)
                        st = tw["stamp"]
                        if st is None:
                            scan.invalid_headers[topic] += 1
                        else:
                            scan.hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > scan.header_log_skew_max_ms[topic]:
                                scan.header_log_skew_max_ms[topic] = skew
                        scan.pose_frame_ids[topic][tw["frame_id"]] += 1
                        if any(not math.isfinite(v) for v in (*tw["linear"], *tw["angular"])):
                            scan.nan_inf_counts[topic] += 1

                    elif sch_name == "geometry_msgs/msg/TransformStamped":
                        tf = _decode_transform_stamped(message.data)
                        st = tf["stamp"]
                        if st is None:
                            scan.invalid_headers[topic] += 1
                        else:
                            scan.hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > scan.header_log_skew_max_ms[topic]:
                                scan.header_log_skew_max_ms[topic] = skew
                        scan.extrinsics_frames[topic][(tf["frame_id"], tf["child_frame_id"])] += 1
                        vals = (*tf["translation"], *tf["rotation"])
                        if any(not math.isfinite(v) for v in vals):
                            scan.nan_inf_counts[topic] += 1
                        else:
                            qx, qy, qz, qw = tf["rotation"]
                            qnorm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
                            if abs(qnorm - 1.0) > 1e-2:
                                scan.quat_bad_norm[topic] += 1

                    elif sch_name == "sensor_msgs/msg/CameraInfo":
                        ci = _decode_camera_info(message.data)
                        st = ci["stamp"]
                        if st is None:
                            scan.invalid_headers[topic] += 1
                        else:
                            scan.hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > scan.header_log_skew_max_ms[topic]:
                                scan.header_log_skew_max_ms[topic] = skew
                        scan.camera_info_dims[topic].add((ci["width"], ci["height"]))
                        if any(not math.isfinite(v) for v in (*ci["d"], *ci["k"], *ci["r"], *ci["p"])):
                            scan.nan_inf_counts[topic] += 1
                        elif ci["width"] <= 0 or ci["height"] <= 0 or ci["k"][0] <= 0.0 or ci["k"][4] <= 0.0:
                            scan.camera_info_bad_k[topic] += 1

                    elif sch_name == "sensor_msgs/msg/CompressedImage":
                        im = _decode_compressed_image_meta(message.data, enc)
                        st = im["stamp"]
                        if st is None:
                            scan.invalid_headers[topic] += 1
                        else:
                            scan.hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > scan.header_log_skew_max_ms[topic]:
                                scan.header_log_skew_max_ms[topic] = skew
                        if im["mode"] == "video_ref":
                            if im["frame_index"] is not None:
                                scan.video_ref_indices[topic].append(int(im["frame_index"]))
                            if im["video_path"]:
                                scan.video_ref_paths[topic].add(str(im["video_path"]))
                            if im["width"] and im["height"]:
                                scan.video_ref_dims[topic].add((int(im["width"]), int(im["height"])))
                        else:
                            if len(scan.raw_image_samples[topic]) < 5:
                                scan.raw_image_samples[topic].append((im["format"], im["data"]))
                except Exception:
                    scan.decode_errors[topic] += 1
    except Exception as exc:
        scan.mcap_crc_ok = False
        scan.read_error = f"MCAP read/CRC validation failed: {type(exc).__name__}: {exc}"
    return scan
