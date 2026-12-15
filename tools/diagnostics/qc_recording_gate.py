#!/usr/bin/env python3
"""Fixed hard-gate QC验收 script for HC-teleop-robotic MCAP files and video bundles.

Performs deterministic PASS/FAIL checks with zero sampling shortcuts on non-image
topics, verifying:
  1. Container / manifest / SHA-256 / CRC integrity
  2. Required topic completeness & ROS schema types (X1L 23 topics / X1 22 topics)
  3. Zero fake hold synthesis & zero NaN backfill (metadata + frame_id audit)
  4. Numeric integrity (0 NaN/Inf across 100% of frames), joint schema & quaternion sanity
  5. Trajectory continuity: 0 sawtooth reversals (1-frame & 2-5 frame pulse > 0.02 rad)
     and single-step jump guard on /action/joint_states (and /observation/joint_states)
  6. Per-topic frame rate, min 1-second Hz, monotonicity (0 dup / 0 OOO) & gap budgets
  7. Capture window head/tail coverage
  8. Cross-topic header.stamp alignment vs /observation/cameras/head/color/compressed
     (joints <= 20 ms, depth/cameras/calib <= 50 ms, hands <= 150 ms)
  9. 6-stream RGB MP4 + 16UC1 Depth MKV 1:1 decodable frame count & content sanity

Usage:
  python3 tools/diagnostics/qc_recording_gate.py --latest
  python3 tools/diagnostics/qc_recording_gate.py /path/to/bundles/teleop_20261215_140001
  python3 tools/diagnostics/qc_recording_gate.py /path/to/raw.mcap --profile x1l --json-output report.json
"""
from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
from typing import Any, Sequence

PROJECT_ROOT = Path(__file__).resolve().parents[2]
for _candidate in (PROJECT_ROOT, PROJECT_ROOT / ".deps"):
    _text = str(_candidate)
    if _text not in sys.path:
        sys.path.insert(0, _text)

from mcap.reader import make_reader

VIDEO_ENCODING = "hc-topic-video/v1"

X1L_JOINTS: tuple[str, ...] = (
    *(f"Joint{i}_R" for i in range(1, 8)),
    *(f"Joint{i}_L" for i in range(1, 8)),
    "JGJ_Joint",
    "QGJ_Joint",
    "YGJ_Joint",
    "QG_Joint",
)

X1_JOINTS: tuple[str, ...] = (
    *(f"Joint{i}_R" for i in range(1, 8)),
    *(f"Joint{i}_L" for i in range(1, 8)),
    "leg_1",
    "leg_2",
    "zhi",
)

RIGHT_HAND_JOINTS: tuple[str, ...] = (
    "R_thumb_roll_joint",
    "R_thumb_abad_joint",
    "R_thumb_mcp_joint",
    "R_index_abad_joint",
    "R_index_pip_joint",
    "R_middle_pip_joint",
    "R_ring_abad_joint",
    "R_ring_pip_joint",
    "R_pinky_abad_joint",
    "R_pinky_pip_joint",
)

LEFT_HAND_JOINTS: tuple[str, ...] = (
    "L_thumb_roll_joint",
    "L_thumb_abad_joint",
    "L_thumb_mcp_joint",
    "L_index_abad_joint",
    "L_index_pip_joint",
    "L_middle_pip_joint",
    "L_ring_abad_joint",
    "L_ring_pip_joint",
    "L_pinky_abad_joint",
    "L_pinky_pip_joint",
)

BASE_REQUIRED_TOPICS: dict[str, str] = {
    "/observation/joint_states": "sensor_msgs/msg/JointState",
    "/observation/left_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/observation/right_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/observation/left_arm/twist": "geometry_msgs/msg/TwistStamped",
    "/observation/right_arm/twist": "geometry_msgs/msg/TwistStamped",
    "/action/left_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/action/right_arm/pose": "geometry_msgs/msg/PoseStamped",
    "/action/joint_states": "sensor_msgs/msg/JointState",
    "/action/right_hand/joint_states": "sensor_msgs/msg/JointState",
    "/action/left_hand/joint_states": "sensor_msgs/msg/JointState",
    "/observation/cameras/head/color/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/head/depth/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/head/camera_info": "sensor_msgs/msg/CameraInfo",
    "/observation/cameras/head/extrinsics": "geometry_msgs/msg/TransformStamped",
    "/observation/cameras/left_wrist/color/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/left_wrist/depth/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/left_wrist/camera_info": "sensor_msgs/msg/CameraInfo",
    "/observation/cameras/left_wrist/extrinsics": "geometry_msgs/msg/TransformStamped",
    "/observation/cameras/right_wrist/color/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/right_wrist/depth/compressed": "sensor_msgs/msg/CompressedImage",
    "/observation/cameras/right_wrist/camera_info": "sensor_msgs/msg/CameraInfo",
    "/observation/cameras/right_wrist/extrinsics": "geometry_msgs/msg/TransformStamped",
}

X1L_REQUIRED_TOPICS: dict[str, str] = {
    **BASE_REQUIRED_TOPICS,
    "/observation/hands/joint_states": "sensor_msgs/msg/JointState",
}

HEAD_COLOR_TOPIC = "/observation/cameras/head/color/compressed"
CAMERA_TOPICS: tuple[str, ...] = (
    "/observation/cameras/head/color/compressed",
    "/observation/cameras/head/depth/compressed",
    "/observation/cameras/left_wrist/color/compressed",
    "/observation/cameras/left_wrist/depth/compressed",
    "/observation/cameras/right_wrist/color/compressed",
    "/observation/cameras/right_wrist/depth/compressed",
)
CAMERA_INFO_FOR_COLOR: dict[str, str] = {
    "/observation/cameras/head/color/compressed": "/observation/cameras/head/camera_info",
    "/observation/cameras/left_wrist/color/compressed": "/observation/cameras/left_wrist/camera_info",
    "/observation/cameras/right_wrist/color/compressed": "/observation/cameras/right_wrist/camera_info",
}
CAMERA_INFO_FOR_DEPTH: dict[str, str] = {
    "/observation/cameras/head/depth/compressed": "/observation/cameras/head/camera_info",
    "/observation/cameras/left_wrist/depth/compressed": "/observation/cameras/left_wrist/camera_info",
    "/observation/cameras/right_wrist/depth/compressed": "/observation/cameras/right_wrist/camera_info",
}

CORE_100HZ_TOPICS: frozenset[str] = frozenset(
    {
        "/observation/joint_states",
        "/action/joint_states",
        "/observation/left_arm/pose",
        "/observation/right_arm/pose",
        "/observation/left_arm/twist",
        "/observation/right_arm/twist",
        "/action/left_arm/pose",
        "/action/right_arm/pose",
    }
)
HAND_ACTION_TOPICS: frozenset[str] = frozenset(
    {
        "/action/left_hand/joint_states",
        "/action/right_hand/joint_states",
    }
)
HAND_OBS_TOPIC = "/observation/hands/joint_states"
CAMERA_META_TOPICS: frozenset[str] = frozenset(
    {
        "/observation/cameras/head/camera_info",
        "/observation/cameras/head/extrinsics",
        "/observation/cameras/left_wrist/camera_info",
        "/observation/cameras/left_wrist/extrinsics",
        "/observation/cameras/right_wrist/camera_info",
        "/observation/cameras/right_wrist/extrinsics",
    }
)


# ---------------------------------------------------------------------------
# Fast pure-Python ROS 2 CDR1 decoders (zero rclpy dependency)
# ---------------------------------------------------------------------------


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


# ---------------------------------------------------------------------------
# Statistical & alignment helpers
# ---------------------------------------------------------------------------


def _percentile(sorted_vals: Sequence[float], q: float) -> float | None:
    if not sorted_vals:
        return None
    idx = min(len(sorted_vals) - 1, max(0, int(len(sorted_vals) * q)))
    return float(sorted_vals[idx])


def _stamp_stats(stamps: list[int], gap_limit_ms: float) -> dict[str, Any]:
    n = len(stamps)
    if n == 0:
        return {
            "count": 0,
            "hz": 0.0,
            "min_1s_hz": 0,
            "dup": 0,
            "ooo": 0,
            "p50_ms": None,
            "p95_ms": None,
            "p99_ms": None,
            "max_ms": None,
            "gaps_over_limit": 0,
            "gaps_over_40ms": 0,
            "top_gaps": [],
            "first_ns": None,
            "last_ns": None,
        }
    ooo = sum(1 for a, b in zip(stamps, stamps[1:]) if b < a)
    ordered = sorted(stamps)
    dup = n - len(set(ordered))
    diffs_ms = [(b - a) / 1e6 for a, b in zip(ordered, ordered[1:])]
    sorted_diffs = sorted(diffs_ms)
    span_s = (ordered[-1] - ordered[0]) / 1e9 if n >= 2 else 0.0
    hz = (n - 1) / span_s if span_s > 0 else 0.0

    # Per-second bucket minimum Hz (exclude first & last partial 1s edges if span >= 3s)
    t0 = ordered[0]
    buckets: dict[int, int] = defaultdict(int)
    for ts in ordered:
        buckets[int((ts - t0) // 1_000_000_000)] += 1
    if len(buckets) >= 3:
        max_b = max(buckets)
        interior = [buckets.get(b, 0) for b in range(1, max_b)]
        min_1s_hz = min(interior) if interior else min(buckets.values())
    else:
        min_1s_hz = min(buckets.values()) if buckets else 0

    gap_samples = []
    gaps_over_40 = 0
    for idx, (a, b) in enumerate(zip(ordered, ordered[1:])):
        dt_ms = (b - a) / 1e6
        if dt_ms > 40.0:
            gaps_over_40 += 1
        if dt_ms > gap_limit_ms:
            gap_samples.append(
                {
                    "index": idx,
                    "t_rel_s": round((a - t0) / 1e9, 3),
                    "gap_ms": round(dt_ms, 2),
                }
            )
    gap_samples.sort(key=lambda item: -item["gap_ms"])

    return {
        "count": n,
        "hz": round(hz, 2),
        "min_1s_hz": int(min_1s_hz),
        "dup": int(dup),
        "ooo": int(ooo),
        "p50_ms": round(_percentile(sorted_diffs, 0.50), 2) if sorted_diffs else None,
        "p95_ms": round(_percentile(sorted_diffs, 0.95), 2) if sorted_diffs else None,
        "p99_ms": round(_percentile(sorted_diffs, 0.99), 2) if sorted_diffs else None,
        "max_ms": round(sorted_diffs[-1], 2) if sorted_diffs else None,
        "gaps_over_limit": len(gap_samples),
        "gaps_over_40ms": gaps_over_40,
        "top_gaps": gap_samples[:8],
        "first_ns": ordered[0],
        "last_ns": ordered[-1],
    }


def _nearest_delta_stats(ref_stamps: list[int], target_stamps: list[int]) -> dict[str, Any]:
    if not ref_stamps or not target_stamps:
        return {"count": 0, "p50_ms": None, "p95_ms": None, "max_ms": None, "worst_t_rel_s": None}
    ordered = sorted(target_stamps)
    n = len(ordered)
    t0 = ref_stamps[0]
    deltas: list[float] = []
    worst_ms = -1.0
    worst_t_rel = 0.0
    for r in ref_stamps:
        pos = bisect_left(ordered, r)
        best = None
        if pos < n:
            best = abs(ordered[pos] - r)
        if pos > 0:
            cand = abs(r - ordered[pos - 1])
            if best is None or cand < best:
                best = cand
        ms = best / 1e6
        deltas.append(ms)
        if ms > worst_ms:
            worst_ms = ms
            worst_t_rel = (r - t0) / 1e9
    deltas.sort()
    return {
        "count": len(deltas),
        "p50_ms": round(_percentile(deltas, 0.50), 2),
        "p95_ms": round(_percentile(deltas, 0.95), 2),
        "max_ms": round(worst_ms, 2),
        "worst_t_rel_s": round(worst_t_rel, 3),
    }


def _detect_trajectory_anomalies(
    stamps: list[int],
    positions: list[tuple[float, ...]],
    joint_names: tuple[str, ...],
    *,
    sawtooth_rad: float = 0.02,
    max_step_rad: float = 0.15,
    max_pulse_len: int = 5,
    max_pulse_span_ns: int = 150_000_000,
) -> dict[str, Any]:
    """Detect 1-frame sawtooth reversals, 2..5-frame dip-and-snapback pulses, and large steps."""
    n = len(positions)
    if n < 3 or not joint_names:
        return {
            "frames": n,
            "sawtooth_1f_count": 0,
            "pulse_2_5f_count": 0,
            "step_jumps_count": 0,
            "max_single_step_rad": 0.0,
            "max_single_step_info": None,
            "sawtooth_examples": [],
            "pulse_examples": [],
            "step_jump_examples": [],
            "joint_motion_range_rad": {},
        }

    # Sort by timestamp stably to avoid false triggers if unordered
    order = sorted(range(n), key=lambda i: stamps[i])
    ts = [stamps[i] for i in order]
    qs = [positions[i] for i in order]
    t0 = ts[0]
    dof = len(joint_names)

    sawtooth_1f: list[dict[str, Any]] = []
    pulses: list[dict[str, Any]] = []
    step_jumps: list[dict[str, Any]] = []
    max_step = 0.0
    max_step_info: dict[str, Any] | None = None
    motion_range: dict[str, float] = {}

    for j in range(dof):
        jname = joint_names[j]
        col = [row[j] for row in qs]
        motion_range[jname] = round(max(col) - min(col), 4)

        # Single-step jumps + 1-frame sawtooth
        for i in range(1, n):
            dq = col[i] - col[i - 1]
            adq = abs(dq)
            if adq > max_step:
                max_step = adq
                max_step_info = {
                    "joint": jname,
                    "frame": i,
                    "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                    "dt_ms": round((ts[i] - ts[i - 1]) / 1e6, 2),
                    "delta_rad": round(dq, 5),
                }
            if adq > max_step_rad:
                step_jumps.append(
                    {
                        "joint": jname,
                        "frame": i,
                        "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                        "dt_ms": round((ts[i] - ts[i - 1]) / 1e6, 2),
                        "delta_rad": round(dq, 5),
                    }
                )
            if i + 1 < n:
                d2 = col[i + 1] - col[i]
                if dq * d2 < 0.0 and min(adq, abs(d2)) > sawtooth_rad:
                    sawtooth_1f.append(
                        {
                            "joint": jname,
                            "frame": i,
                            "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                            "d1_rad": round(dq, 5),
                            "d2_rad": round(d2, 5),
                            "dt_ms": round((ts[i + 1] - ts[i - 1]) / 1e6, 2),
                        }
                    )

        # Multi-frame (2..max_pulse_len) fake-hold dip-and-snapback pulses
        i = 1
        while i < n - 2:
            d_in = col[i] - col[i - 1]
            if abs(d_in) <= sawtooth_rad:
                i += 1
                continue
            found_k = 0
            for k in range(2, max_pulse_len + 1):
                end_idx = i + k
                if end_idx >= n:
                    break
                if ts[end_idx] - ts[i - 1] > max_pulse_span_ns:
                    break
                d_out = col[end_idx] - col[end_idx - 1]
                if d_in * d_out < 0.0 and min(abs(d_in), abs(d_out)) > sawtooth_rad:
                    # Confirm interior points stayed off the linear chord by > sawtooth_rad
                    base_start = col[i - 1]
                    base_end = col[end_idx]
                    sign = 1.0 if d_in > 0.0 else -1.0
                    min_dev = min(
                        sign * (col[m] - (base_start + (base_end - base_start) * ((m - (i - 1)) / (k + 1))))
                        for m in range(i, end_idx)
                    )
                    if min_dev > sawtooth_rad * 0.8:
                        pulses.append(
                            {
                                "joint": jname,
                                "start_frame": i,
                                "width_frames": k,
                                "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                                "span_ms": round((ts[end_idx] - ts[i - 1]) / 1e6, 2),
                                "d_in_rad": round(d_in, 5),
                                "d_out_rad": round(d_out, 5),
                            }
                        )
                        found_k = k
                        break
            i += found_k if found_k else 1

    sawtooth_1f.sort(key=lambda item: -min(abs(item["d1_rad"]), abs(item["d2_rad"])))
    pulses.sort(key=lambda item: -min(abs(item["d_in_rad"]), abs(item["d_out_rad"])))
    step_jumps.sort(key=lambda item: -abs(item["delta_rad"]))

    return {
        "frames": n,
        "sawtooth_1f_count": len(sawtooth_1f),
        "pulse_2_5f_count": len(pulses),
        "step_jumps_count": len(step_jumps),
        "max_single_step_rad": round(max_step, 5),
        "max_single_step_info": max_step_info,
        "sawtooth_examples": sawtooth_1f[:10],
        "pulse_examples": pulses[:10],
        "step_jump_examples": step_jumps[:10],
        "joint_motion_range_rad": motion_range,
    }


def _compute_tracking_error(
    obs_stamps: list[int],
    obs_pos: list[tuple[float, ...]],
    act_stamps: list[int],
    act_pos: list[tuple[float, ...]],
    joint_names: tuple[str, ...],
) -> dict[str, Any]:
    if not obs_stamps or not act_stamps or not joint_names:
        return {}
    obs_ord = sorted(range(len(obs_stamps)), key=lambda i: obs_stamps[i])
    ots = [obs_stamps[i] for i in obs_ord]
    oqs = [obs_pos[i] for i in obs_ord]
    n_obs = len(ots)
    dof = len(joint_names)
    per_joint: list[list[float]] = [[] for _ in range(dof)]

    for ts, aq in zip(act_stamps, act_pos):
        if len(aq) != dof:
            continue
        idx = bisect_left(ots, ts)
        if idx >= n_obs:
            idx = n_obs - 1
        elif idx > 0 and abs(ts - ots[idx - 1]) < abs(ots[idx] - ts):
            idx -= 1
        oq = oqs[idx]
        for j in range(dof):
            per_joint[j].append(abs(aq[j] - oq[j]))

    summary: dict[str, dict[str, float]] = {}
    for j, name in enumerate(joint_names):
        errs = sorted(per_joint[j])
        if errs:
            summary[name] = {
                "p50_rad": round(_percentile(errs, 0.50), 4),
                "p95_rad": round(_percentile(errs, 0.95), 4),
                "max_rad": round(errs[-1], 4),
            }
    return summary


# ---------------------------------------------------------------------------
# Video bundle verification
# ---------------------------------------------------------------------------


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def _verify_video_file(path: Path, kind: str, expected_frames: int) -> dict[str, Any]:
    import av
    import numpy as np

    result: dict[str, Any] = {
        "path": str(path),
        "kind": kind,
        "expected_frames": expected_frames,
        "decoded_frames": 0,
        "width": 0,
        "height": 0,
        "codec": "",
        "pix_fmt": "",
        "content_ok": False,
        "issues": [],
    }
    if not path.is_file():
        result["issues"].append(f"video file missing: {path.name}")
        return result

    sample_indices = {
        0,
        max(0, expected_frames // 4),
        max(0, expected_frames // 2),
        max(0, (3 * expected_frames) // 4),
        max(0, expected_frames - 1),
    }
    rgb_means: list[float] = []
    depth_nonzero_ratios: list[float] = []
    depth_max_vals: list[int] = []

    try:
        with av.open(str(path), "r") as container:
            if not container.streams.video:
                result["issues"].append("no video stream found")
                return result
            stream = container.streams.video[0]
            result["codec"] = str(stream.codec_context.name or "")
            result["pix_fmt"] = str(stream.codec_context.pix_fmt or "")
            result["width"] = int(stream.width or 0)
            result["height"] = int(stream.height or 0)
            count = 0
            for frame in container.decode(video=0):
                if count in sample_indices:
                    if kind == "rgb":
                        arr = frame.to_ndarray(format="rgb24")
                        rgb_means.append(float(arr.mean()))
                    else:
                        arr = frame.to_ndarray(format="gray16le")
                        if arr.dtype != np.uint16 or arr.ndim != 2:
                            result["issues"].append(f"depth frame {count} wrong dtype/ndim: {arr.dtype}/{arr.ndim}")
                        else:
                            depth_nonzero_ratios.append(float((arr > 0).mean()))
                            depth_max_vals.append(int(arr.max()))
                count += 1
            result["decoded_frames"] = count
    except Exception as exc:
        result["issues"].append(f"decode error: {type(exc).__name__}: {exc}")
        return result

    if result["decoded_frames"] != expected_frames:
        result["issues"].append(
            f"frame count mismatch: decoded={result['decoded_frames']} != expected={expected_frames}"
        )

    if kind == "rgb":
        if result["codec"] != "h264":
            result["issues"].append(f"unexpected RGB codec={result['codec']} (expected h264)")
        if not rgb_means or max(rgb_means) < 2.0:
            result["issues"].append(f"RGB frames appear all-black (sample means={rgb_means})")
        result["sample_rgb_mean"] = [round(v, 2) for v in rgb_means]
    else:
        if result["codec"] != "ffv1" or result["pix_fmt"] != "gray16le":
            result["issues"].append(
                f"unexpected depth codec/pix_fmt={result['codec']}/{result['pix_fmt']} (expected ffv1/gray16le)"
            )
        if not depth_nonzero_ratios or max(depth_nonzero_ratios) < 0.05 or max(depth_max_vals, default=0) == 0:
            result["issues"].append(
                f"depth frames appear empty/all-zero (nonzero={depth_nonzero_ratios}, max={depth_max_vals})"
            )
        result["sample_depth_nonzero_pct"] = [round(v * 100.0, 1) for v in depth_nonzero_ratios]
        result["sample_depth_max_mm"] = depth_max_vals

    result["content_ok"] = len(result["issues"]) == 0
    return result


# ---------------------------------------------------------------------------
# Target path discovery
# ---------------------------------------------------------------------------


def resolve_target(path: Path | None, *, latest: bool = False) -> tuple[Path, Path | None]:
    """Return (mcap_path, bundle_dir_or_None)."""
    if path is None or latest:
        rec_root = PROJECT_ROOT / "runtime" / "topic_recordings"
        bundles_dir = rec_root / "bundles"
        candidates: list[Path] = []
        if bundles_dir.is_dir():
            candidates.extend(
                d for d in bundles_dir.iterdir()
                if d.is_dir() and not d.name.startswith(".") and (d / "raw.mcap").is_file()
            )
        if rec_root.is_dir():
            candidates.extend(p for p in rec_root.glob("*.mcap") if p.is_file())
        if not candidates:
            raise FileNotFoundError(f"No recordings found under {rec_root}")
        path = max(candidates, key=lambda p: (p.stat().st_mtime_ns, p.name))

    path = path.resolve()
    if path.is_dir():
        mcap_path = path / "raw.mcap"
        if not mcap_path.is_file():
            raise FileNotFoundError(f"Bundle directory missing raw.mcap: {path}")
        return mcap_path, path
    if not path.is_file():
        raise FileNotFoundError(f"Recording not found: {path}")
    if (path.parent / "session.json").is_file() and (path.parent / "manifest.json").is_file():
        return path, path.parent
    return path, None


# ---------------------------------------------------------------------------
# Main hard-gate QC engine
# ---------------------------------------------------------------------------


def run_qc(
    target_path: Path | None = None,
    *,
    latest: bool = False,
    profile: str = "auto",
    verify_sha256: bool = True,
    verify_videos: bool = True,
    sawtooth_rad: float = 0.02,
    max_step_rad: float = 0.15,
    action_gap_ms: float = 40.0,
    obs_gap_ms: float = 40.0,
    cam_gap_ms: float = 70.0,
    head_tail_ms: float = 50.0,
) -> dict[str, Any]:
    mcap_path, bundle_dir = resolve_target(target_path, latest=latest)

    gates: dict[str, dict[str, Any]] = {}
    all_failures: list[str] = []
    all_warnings: list[str] = []

    def record_gate(name: str, failures: list[str], details: dict[str, Any], warnings: list[str] | None = None) -> None:
        gates[name] = {
            "status": "FAIL" if failures else "PASS",
            "failures": list(failures),
            "warnings": list(warnings or []),
            "details": details,
        }
        all_failures.extend(f"[{name}] {f}" for f in failures)
        if warnings:
            all_warnings.extend(f"[{name}] {w}" for w in warnings)

    # ---- Gate 1: Bundle & Manifest integrity ----
    g1_fail: list[str] = []
    g1_warn: list[str] = []
    session_json: dict[str, Any] | None = None
    manifest_json: dict[str, Any] | None = None
    if bundle_dir is not None:
        manifest_path = bundle_dir / "manifest.json"
        session_path = bundle_dir / "session.json"
        if not manifest_path.is_file():
            g1_fail.append("manifest.json missing")
        else:
            manifest_json = json.loads(manifest_path.read_text(encoding="utf-8"))
            if manifest_json.get("state") != "completed":
                g1_fail.append(f"manifest state={manifest_json.get('state')!r} != 'completed'")
            for entry in manifest_json.get("committed") or []:
                rel = entry.get("path", "")
                fp = bundle_dir / rel
                if not fp.is_file():
                    g1_fail.append(f"committed file missing: {rel}")
                    continue
                actual_size = fp.stat().st_size
                if actual_size != entry.get("size_bytes"):
                    g1_fail.append(f"{rel}: size {actual_size} != manifest {entry.get('size_bytes')}")
                elif verify_sha256 and entry.get("sha256"):
                    actual_sha = _sha256_file(fp)
                    if actual_sha != entry["sha256"]:
                        g1_fail.append(f"{rel}: sha256 mismatch")
        if not session_path.is_file():
            g1_fail.append("session.json missing")
        else:
            session_json = json.loads(session_path.read_text(encoding="utf-8"))
            if session_json.get("schema_version") != VIDEO_ENCODING:
                g1_fail.append(f"session schema_version={session_json.get('schema_version')!r}")
            if manifest_json and manifest_json.get("session_sha256"):
                canon = json.dumps(session_json, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
                actual_ssha = hashlib.sha256(canon).hexdigest()
                if actual_ssha != manifest_json["session_sha256"]:
                    g1_fail.append("session.json sha256 does not match manifest.session_sha256")

    # ---- Single full pass over MCAP (with CRC validation!) ----
    metadata: dict[str, dict[str, str]] = {}
    channel_schemas: dict[str, str] = {}
    channel_encodings: dict[str, str] = {}
    msg_counts: Counter[str] = Counter()
    log_stamps: dict[str, list[int]] = defaultdict(list)
    hdr_stamps: dict[str, list[int]] = defaultdict(list)
    invalid_headers: Counter[str] = Counter()
    decode_errors: Counter[str] = Counter()
    nan_inf_counts: Counter[str] = Counter()
    header_log_skew_max_ms: dict[str, float] = defaultdict(float)

    # Detailed per-topic stores
    joint_frame_ids: dict[str, Counter[str]] = defaultdict(Counter)
    joint_names_seen: dict[str, Counter[tuple[str, ...]]] = defaultdict(Counter)
    joint_len_mismatch: Counter[str] = Counter()
    joint_dup_names: Counter[str] = Counter()
    obs_joint_ts: list[int] = []
    obs_joint_pos: list[tuple[float, ...]] = []
    act_joint_ts: list[int] = []
    act_joint_log_ts: list[int] = []
    act_joint_pos: list[tuple[float, ...]] = []
    hand_bin_invalid: Counter[str] = Counter()
    hand_bin_values: dict[str, Counter[float]] = defaultdict(Counter)
    quat_bad_norm: Counter[str] = Counter()
    pose_frame_ids: dict[str, Counter[str]] = defaultdict(Counter)
    extrinsics_frames: dict[str, Counter[tuple[str, str]]] = defaultdict(Counter)
    camera_info_dims: dict[str, set[tuple[int, int]]] = defaultdict(set)
    camera_info_bad_k: Counter[str] = Counter()
    video_ref_indices: dict[str, list[int]] = defaultdict(list)
    video_ref_paths: dict[str, set[str]] = defaultdict(set)
    video_ref_dims: dict[str, set[tuple[int, int]]] = defaultdict(set)
    raw_image_samples: dict[str, list[tuple[str, bytes]]] = defaultdict(list)

    mcap_crc_ok = True
    try:
        with mcap_path.open("rb") as stream:
            reader = make_reader(stream, validate_crcs=True)
            summary = reader.get_summary()
            if summary:
                for ch in summary.channels.values():
                    sch = summary.schemas.get(ch.schema_id)
                    channel_schemas[ch.topic] = sch.name if sch else ""
                    channel_encodings[ch.topic] = ch.message_encoding
            for rec in reader.iter_metadata():
                metadata[rec.name] = dict(rec.metadata)

            for schema, channel, message in reader.iter_messages(log_time_order=False):
                topic = channel.topic
                sch_name = schema.name if schema else channel_schemas.get(topic, "")
                enc = channel.message_encoding
                channel_schemas[topic] = sch_name
                channel_encodings[topic] = enc
                msg_counts[topic] += 1
                log_stamps[topic].append(message.log_time)

                try:
                    if sch_name == "sensor_msgs/msg/JointState":
                        js = _decode_joint_state(message.data)
                        st = js["stamp"]
                        if st is None:
                            invalid_headers[topic] += 1
                        else:
                            hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > header_log_skew_max_ms[topic]:
                                header_log_skew_max_ms[topic] = skew
                        joint_frame_ids[topic][js["frame_id"]] += 1
                        names = js["name"]
                        pos = js["position"]
                        vel = js["velocity"]
                        eff = js["effort"]
                        joint_names_seen[topic][names] += 1
                        if len(names) != len(pos):
                            joint_len_mismatch[topic] += 1
                        if len(set(names)) != len(names):
                            joint_dup_names[topic] += 1
                        if any(not math.isfinite(v) for v in (*pos, *vel, *eff)):
                            nan_inf_counts[topic] += 1
                        elif topic == "/observation/joint_states":
                            obs_joint_ts.append(st if st is not None else message.log_time)
                            obs_joint_pos.append(pos)
                        elif topic == "/action/joint_states":
                            act_joint_ts.append(st if st is not None else message.log_time)
                            act_joint_log_ts.append(message.log_time)
                            act_joint_pos.append(pos)
                        elif topic in HAND_ACTION_TOPICS and names and names[-1] == "gripper_bin" and len(pos) == len(names):
                            gb = pos[-1]
                            hand_bin_values[topic][gb] += 1
                            if gb not in (0.0, 1.0):
                                hand_bin_invalid[topic] += 1

                    elif sch_name == "geometry_msgs/msg/PoseStamped":
                        ps = _decode_pose_stamped(message.data)
                        st = ps["stamp"]
                        if st is None:
                            invalid_headers[topic] += 1
                        else:
                            hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > header_log_skew_max_ms[topic]:
                                header_log_skew_max_ms[topic] = skew
                        pose_frame_ids[topic][ps["frame_id"]] += 1
                        vals = (*ps["position"], *ps["orientation"])
                        if any(not math.isfinite(v) for v in vals):
                            nan_inf_counts[topic] += 1
                        else:
                            qx, qy, qz, qw = ps["orientation"]
                            qnorm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
                            if abs(qnorm - 1.0) > 1e-2:
                                quat_bad_norm[topic] += 1

                    elif sch_name == "geometry_msgs/msg/TwistStamped":
                        tw = _decode_twist_stamped(message.data)
                        st = tw["stamp"]
                        if st is None:
                            invalid_headers[topic] += 1
                        else:
                            hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > header_log_skew_max_ms[topic]:
                                header_log_skew_max_ms[topic] = skew
                        pose_frame_ids[topic][tw["frame_id"]] += 1
                        if any(not math.isfinite(v) for v in (*tw["linear"], *tw["angular"])):
                            nan_inf_counts[topic] += 1

                    elif sch_name == "geometry_msgs/msg/TransformStamped":
                        tf = _decode_transform_stamped(message.data)
                        st = tf["stamp"]
                        if st is None:
                            invalid_headers[topic] += 1
                        else:
                            hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > header_log_skew_max_ms[topic]:
                                header_log_skew_max_ms[topic] = skew
                        extrinsics_frames[topic][(tf["frame_id"], tf["child_frame_id"])] += 1
                        vals = (*tf["translation"], *tf["rotation"])
                        if any(not math.isfinite(v) for v in vals):
                            nan_inf_counts[topic] += 1
                        else:
                            qx, qy, qz, qw = tf["rotation"]
                            qnorm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
                            if abs(qnorm - 1.0) > 1e-2:
                                quat_bad_norm[topic] += 1

                    elif sch_name == "sensor_msgs/msg/CameraInfo":
                        ci = _decode_camera_info(message.data)
                        st = ci["stamp"]
                        if st is None:
                            invalid_headers[topic] += 1
                        else:
                            hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > header_log_skew_max_ms[topic]:
                                header_log_skew_max_ms[topic] = skew
                        camera_info_dims[topic].add((ci["width"], ci["height"]))
                        if any(not math.isfinite(v) for v in (*ci["d"], *ci["k"], *ci["r"], *ci["p"])):
                            nan_inf_counts[topic] += 1
                        elif ci["width"] <= 0 or ci["height"] <= 0 or ci["k"][0] <= 0.0 or ci["k"][4] <= 0.0:
                            camera_info_bad_k[topic] += 1

                    elif sch_name == "sensor_msgs/msg/CompressedImage":
                        im = _decode_compressed_image_meta(message.data, enc)
                        st = im["stamp"]
                        if st is None:
                            invalid_headers[topic] += 1
                        else:
                            hdr_stamps[topic].append(st)
                            skew = abs(message.log_time - st) / 1e6
                            if skew > header_log_skew_max_ms[topic]:
                                header_log_skew_max_ms[topic] = skew
                        if im["mode"] == "video_ref":
                            if im["frame_index"] is not None:
                                video_ref_indices[topic].append(int(im["frame_index"]))
                            if im["video_path"]:
                                video_ref_paths[topic].add(str(im["video_path"]))
                            if im["width"] and im["height"]:
                                video_ref_dims[topic].add((int(im["width"]), int(im["height"])))
                        else:
                            if len(raw_image_samples[topic]) < 5:
                                raw_image_samples[topic].append((im["format"], im["data"]))
                except Exception:
                    decode_errors[topic] += 1
    except Exception as exc:
        mcap_crc_ok = False
        g1_fail.append(f"MCAP read/CRC validation failed: {type(exc).__name__}: {exc}")

    record_gate(
        "1_bundle_integrity",
        g1_fail,
        {
            "mcap_path": str(mcap_path),
            "mcap_size_bytes": mcap_path.stat().st_size,
            "mcap_crc_ok": mcap_crc_ok,
            "bundle_dir": str(bundle_dir) if bundle_dir else None,
            "sha256_verified": bool(bundle_dir and verify_sha256),
            "committed_files": len((manifest_json or {}).get("committed") or []),
        },
        g1_warn,
    )

    # Auto-detect robot profile
    resolved_profile = profile.lower()
    if resolved_profile == "auto":
        sess_meta = metadata.get("hc_teleop.session") or {}
        p = str(sess_meta.get("profile_id") or sess_meta.get("robot_name") or "").lower()
        if p in ("x1l", "x1"):
            resolved_profile = p
        else:
            top_names = next(iter(joint_names_seen.get("/observation/joint_states", {})), ())
            if "QG_Joint" in top_names:
                resolved_profile = "x1l"
            elif "leg_1" in top_names:
                resolved_profile = "x1"
            else:
                resolved_profile = "x1l"

    required_topics = X1L_REQUIRED_TOPICS if resolved_profile == "x1l" else BASE_REQUIRED_TOPICS
    expected_body_joints = X1L_JOINTS if resolved_profile == "x1l" else X1_JOINTS

    # ---- Gate 2: Topic completeness & schema types ----
    g2_fail: list[str] = []
    g2_warn: list[str] = []
    missing_topics = []
    wrong_schemas = []
    for topic, expected_schema in required_topics.items():
        if msg_counts.get(topic, 0) == 0:
            missing_topics.append(topic)
            g2_fail.append(f"missing or empty required topic: {topic}")
        elif channel_schemas.get(topic) != expected_schema:
            wrong_schemas.append((topic, channel_schemas.get(topic), expected_schema))
            g2_fail.append(
                f"{topic}: schema={channel_schemas.get(topic)!r} != expected {expected_schema!r}"
            )
    extra_topics = sorted(
        t for t in msg_counts if t not in required_topics and not t.startswith("/internal/") and not t.startswith("/events/")
    )
    if extra_topics:
        g2_warn.append(f"extra non-spec topics recorded: {', '.join(extra_topics)}")

    record_gate(
        "2_topic_completeness",
        g2_fail,
        {
            "profile": resolved_profile,
            "required_count": len(required_topics),
            "present_required_count": len(required_topics) - len(missing_topics),
            "missing_topics": missing_topics,
            "extra_topics": extra_topics,
        },
        g2_warn,
    )

    # ---- Gate 3: Zero fake hold synthesis & zero NaN backfill ----
    g3_fail: list[str] = []
    g3_warn: list[str] = []
    x1l_comp_raw = metadata.get("hc_teleop.x1l_action_completion") or {}
    if isinstance(x1l_comp_raw.get("json"), str):
        try:
            x1l_comp = json.loads(x1l_comp_raw["json"])
        except json.JSONDecodeError:
            x1l_comp = dict(x1l_comp_raw)
    else:
        x1l_comp = dict(x1l_comp_raw)
    synth_frames = int(x1l_comp.get("synthesized_hold_frames", 0) or 0) if x1l_comp else 0
    nan_filled = int(x1l_comp.get("nan_filled_frames", 0) or 0) if x1l_comp else 0
    unfilled = int(x1l_comp.get("unfilled_action_frames", 0) or 0) if x1l_comp else 0
    raw_synth_flag = x1l_comp.get("synthesize_silent_holds", "")
    synth_flag = str(raw_synth_flag).lower() if raw_synth_flag != "" else ""

    if synth_frames > 0:
        g3_fail.append(f"hc_teleop.x1l_action_completion.synthesized_hold_frames={synth_frames} (must be 0)")
    if nan_filled > 0:
        g3_fail.append(f"hc_teleop.x1l_action_completion.nan_filled_frames={nan_filled} (must be 0)")
    if unfilled > 0:
        g3_fail.append(f"hc_teleop.x1l_action_completion.unfilled_action_frames={unfilled} (must be 0)")
    if synth_flag == "true":
        g3_fail.append("hc_teleop.x1l_action_completion.synthesize_silent_holds=true (must be false)")

    act_fids = dict(joint_frame_ids.get("/action/joint_states", {}))
    if len(act_fids) > 1:
        g3_fail.append(
            f"/action/joint_states has mixed header.frame_id values {act_fids} "
            "(indicative of mixed real + synthesized frames)"
        )

    record_gate(
        "3_no_fake_synthesis",
        g3_fail,
        {
            "x1l_action_completion_present": bool(x1l_comp),
            "synthesized_hold_frames": synth_frames,
            "nan_filled_frames": nan_filled,
            "unfilled_action_frames": unfilled,
            "synthesize_silent_holds": synth_flag or None,
            "action_frame_ids": act_fids,
        },
        g3_warn,
    )

    # ---- Gate 4: Numeric integrity & joint/pose/camera schema sanity ----
    g4_fail: list[str] = []
    g4_warn: list[str] = []

    for topic, cnt in sorted(decode_errors.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} CDR/JSON decode errors")
    for topic, cnt in sorted(nan_inf_counts.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames contain NaN/Inf")
    for topic, cnt in sorted(joint_len_mismatch.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have len(position) != len(name)")
    for topic, cnt in sorted(joint_dup_names.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have duplicate joint names")

    for topic in ("/observation/joint_states", "/action/joint_states"):
        seen = joint_names_seen.get(topic, Counter())
        if len(seen) > 1:
            g4_fail.append(f"{topic}: joint name layout changed mid-recording ({len(seen)} layouts)")
        for names in seen:
            if names != expected_body_joints:
                g4_fail.append(f"{topic}: joint order/names mismatch (got {len(names)} joints: {list(names)})")
            if any(x in names for x in ("R_ban", "L_ban")):
                g4_fail.append(f"{topic}: contains legacy sim joints R_ban/L_ban")

    for topic, expected_hand in (
        ("/action/right_hand/joint_states", (*RIGHT_HAND_JOINTS, "gripper_bin")),
        ("/action/left_hand/joint_states", (*LEFT_HAND_JOINTS, "gripper_bin")),
    ):
        seen = joint_names_seen.get(topic, Counter())
        for names in seen:
            if names != expected_hand:
                g4_fail.append(f"{topic}: unexpected hand joints {list(names)}")
        if hand_bin_invalid.get(topic, 0):
            g4_fail.append(f"{topic}: {hand_bin_invalid[topic]} frames have gripper_bin not in {{0.0, 1.0}}")

    if resolved_profile == "x1l" and msg_counts.get(HAND_OBS_TOPIC, 0) > 0:
        expected_hand_obs = set(LEFT_HAND_JOINTS) | set(RIGHT_HAND_JOINTS)
        for names in joint_names_seen.get(HAND_OBS_TOPIC, Counter()):
            if len(names) != 20 or set(names) != expected_hand_obs:
                g4_fail.append(f"{HAND_OBS_TOPIC}: unexpected 20-DOF hand feedback joints ({len(names)}: {list(names)[:4]}...)")

    for topic, cnt in sorted(quat_bad_norm.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have non-unit quaternion (|norm-1| > 0.01)")
    for topic, cnt in sorted(camera_info_bad_k.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have invalid CameraInfo dimensions or K matrix")

    record_gate(
        "4_numeric_and_schema",
        g4_fail,
        {
            "nan_inf_total": sum(nan_inf_counts.values()),
            "decode_errors_total": sum(decode_errors.values()),
            "quat_bad_norm_total": sum(quat_bad_norm.values()),
            "obs_joint_count": len(next(iter(joint_names_seen.get("/observation/joint_states", {})), ())),
            "act_joint_count": len(next(iter(joint_names_seen.get("/action/joint_states", {})), ())),
            "hand_bin_distributions": {k: dict(v) for k, v in hand_bin_values.items()},
            "camera_info_dims": {k: sorted(list(v)) for k, v in camera_info_dims.items()},
        },
        g4_warn,
    )

    # ---- Gate 5: Trajectory continuity & anti-sawtooth ----
    g5_fail: list[str] = []
    g5_warn: list[str] = []
    act_traj = _detect_trajectory_anomalies(
        act_joint_ts,
        act_joint_pos,
        expected_body_joints,
        sawtooth_rad=sawtooth_rad,
        max_step_rad=max_step_rad,
    )
    obs_traj = _detect_trajectory_anomalies(
        obs_joint_ts,
        obs_joint_pos,
        expected_body_joints,
        sawtooth_rad=sawtooth_rad,
        max_step_rad=max_step_rad,
    )
    tracking_err = _compute_tracking_error(
        obs_joint_ts, obs_joint_pos, act_joint_ts, act_joint_pos, expected_body_joints
    )

    if act_traj["sawtooth_1f_count"] > 0:
        g5_fail.append(
            f"/action/joint_states: {act_traj['sawtooth_1f_count']} 1-frame sawtooth reversals > {sawtooth_rad} rad "
            f"(worst: {act_traj['sawtooth_examples'][0]})"
        )
    if act_traj["pulse_2_5f_count"] > 0:
        g5_fail.append(
            f"/action/joint_states: {act_traj['pulse_2_5f_count']} multi-frame dip/snapback pulses > {sawtooth_rad} rad "
            f"(worst: {act_traj['pulse_examples'][0]})"
        )
    if act_traj["step_jumps_count"] > 0:
        g5_fail.append(
            f"/action/joint_states: {act_traj['step_jumps_count']} single-step jumps > {max_step_rad} rad "
            f"(max={act_traj['max_single_step_rad']} rad: {act_traj['max_single_step_info']})"
        )
    if obs_traj["sawtooth_1f_count"] > 0:
        g5_fail.append(
            f"/observation/joint_states: {obs_traj['sawtooth_1f_count']} 1-frame sawtooth reversals > {sawtooth_rad} rad"
        )
    if obs_traj["step_jumps_count"] > 0:
        g5_fail.append(
            f"/observation/joint_states: {obs_traj['step_jumps_count']} single-step jumps > {max_step_rad} rad"
        )

    max_obs_motion = max(obs_traj["joint_motion_range_rad"].values(), default=0.0)
    max_act_motion = max(act_traj["joint_motion_range_rad"].values(), default=0.0)
    if max_obs_motion > 0.05 and max_act_motion < 1e-4:
        g5_fail.append(f"/action/joint_states appears frozen (range={max_act_motion}) while obs moved {max_obs_motion} rad")
    elif max_obs_motion < 0.02 and max_act_motion < 0.02:
        g5_warn.append(f"robot barely moved during episode (max obs range={max_obs_motion:.4f} rad, act range={max_act_motion:.4f} rad)")

    record_gate(
        "5_trajectory_continuity",
        g5_fail,
        {
            "sawtooth_threshold_rad": sawtooth_rad,
            "max_step_threshold_rad": max_step_rad,
            "action": act_traj,
            "observation": {
                "frames": obs_traj["frames"],
                "sawtooth_1f_count": obs_traj["sawtooth_1f_count"],
                "pulse_2_5f_count": obs_traj["pulse_2_5f_count"],
                "step_jumps_count": obs_traj["step_jumps_count"],
                "max_single_step_rad": obs_traj["max_single_step_rad"],
                "max_motion_range_rad": round(max_obs_motion, 4),
            },
            "action_max_motion_range_rad": round(max_act_motion, 4),
            "tracking_error_rad": tracking_err,
        },
        g5_warn,
    )

    # ---- Gate 6: Frame rate, monotonicity & inter-frame gap budgets ----
    g6_fail: list[str] = []
    g6_warn: list[str] = []
    topic_timing: dict[str, dict[str, Any]] = {}

    def _limits_for(topic: str) -> tuple[float, float]:
        """Return (min_hz, max_gap_ms)."""
        if topic == "/observation/joint_states":
            return 90.0, obs_gap_ms
        if topic == "/action/joint_states":
            return 85.0, action_gap_ms
        if topic in CORE_100HZ_TOPICS:
            return 85.0, max(obs_gap_ms, action_gap_ms)
        if topic in HAND_ACTION_TOPICS:
            return (80.0, 50.0) if resolved_profile == "x1l" else (10.0, 150.0)
        if topic == HAND_OBS_TOPIC:
            return 25.0, 100.0
        if topic in CAMERA_TOPICS:
            return 27.0, cam_gap_ms
        if topic in CAMERA_META_TOPICS:
            return 27.0, cam_gap_ms
        return 1.0, 1000.0

    for topic in sorted(required_topics):
        if msg_counts.get(topic, 0) == 0:
            continue
        min_hz, gap_lim = _limits_for(topic)
        h_stats = _stamp_stats(hdr_stamps.get(topic, []), gap_lim)
        l_stats = _stamp_stats(log_stamps.get(topic, []), gap_lim)
        topic_timing[topic] = {
            "header": h_stats,
            "log": l_stats,
            "invalid_headers": invalid_headers.get(topic, 0),
            "min_hz_req": min_hz,
            "max_gap_req_ms": gap_lim,
            "max_header_log_skew_ms": round(header_log_skew_max_ms.get(topic, 0.0), 2),
        }
        if invalid_headers.get(topic, 0) > 0:
            g6_fail.append(f"{topic}: {invalid_headers[topic]} invalid/missing header stamps")
        if h_stats["dup"] > 0:
            g6_fail.append(f"{topic}: {h_stats['dup']} duplicate header timestamps")
        if h_stats["ooo"] > 0:
            g6_fail.append(f"{topic}: {h_stats['ooo']} out-of-order header timestamps")
        if h_stats["hz"] < min_hz:
            g6_fail.append(f"{topic}: header Hz={h_stats['hz']} < min {min_hz}")
        if h_stats["gaps_over_limit"] > 0:
            g6_fail.append(
                f"{topic}: {h_stats['gaps_over_limit']} header gaps > {gap_lim:g}ms "
                f"(max={h_stats['max_ms']}ms, worst={h_stats['top_gaps'][0]})"
            )
        # Action topic ALSO checked strictly on log_time to catch burst/coalesced writes
        if topic == "/action/joint_states":
            if l_stats["gaps_over_limit"] > 0:
                g6_fail.append(
                    f"{topic}: {l_stats['gaps_over_limit']} log_time gaps > {gap_lim:g}ms "
                    f"(max={l_stats['max_ms']}ms, worst={l_stats['top_gaps'][0]})"
                )
            if l_stats["ooo"] > 0:
                g6_fail.append(f"{topic}: {l_stats['ooo']} out-of-order log_time stamps")

    record_gate("6_timing_and_gaps", g6_fail, topic_timing, g6_warn)

    # ---- Gate 7: Capture window head/tail coverage ----
    g7_fail: list[str] = []
    g7_warn: list[str] = []
    cw_raw = metadata.get("hc_teleop.capture_window")
    cw_details: dict[str, Any] = {"present": bool(cw_raw), "topics": {}}
    if not cw_raw:
        g7_fail.append("hc_teleop.capture_window metadata missing")
    else:
        try:
            w_start = int(cw_raw["window_start_ns"])
            adm_start = int(cw_raw["admission_start_ns"])
            stop_req = int(cw_raw["stop_requested_ns"])
            closed = int(cw_raw.get("raw_ingress_closed_ns", stop_req))
            if not (0 < w_start <= adm_start <= stop_req <= closed):
                raise ValueError("boundary ordering invalid")
            buffered = set(json.loads(cw_raw.get("buffered_topics", "[]")))
            cw_details.update(
                {
                    "duration_s": round((stop_req - w_start) / 1e9, 3),
                    "preroll_ms": round((adm_start - w_start) / 1e6, 2),
                }
            )
            for topic in sorted(required_topics):
                stamps = hdr_stamps.get(topic, [])
                if not stamps:
                    continue
                first_ns, last_ns = min(stamps), max(stamps)
                ref_start = w_start if (topic in buffered or topic == "/action/joint_states") else adm_start
                head_gap = (first_ns - ref_start) / 1e6
                tail_gap = (stop_req - last_ns) / 1e6
                lim = head_tail_ms if topic != HAND_OBS_TOPIC else max(head_tail_ms, 100.0)
                cw_details["topics"][topic] = {
                    "head_gap_ms": round(head_gap, 2),
                    "tail_gap_ms": round(tail_gap, 2),
                }
                if head_gap > lim:
                    g7_fail.append(f"{topic}: head_gap={head_gap:.2f}ms > {lim:g}ms")
                if tail_gap > lim:
                    g7_fail.append(f"{topic}: tail_gap={tail_gap:.2f}ms > {lim:g}ms")
        except Exception as exc:
            g7_fail.append(f"invalid capture_window metadata: {exc}")

    record_gate("7_capture_window_coverage", g7_fail, cw_details, g7_warn)

    # ---- Gate 8: Cross-topic header.stamp alignment vs head color ----
    g8_fail: list[str] = []
    g8_warn: list[str] = []
    ref_stamps = sorted(hdr_stamps.get(HEAD_COLOR_TOPIC, []))
    align_details: dict[str, Any] = {}
    if not ref_stamps:
        g8_fail.append(f"reference topic {HEAD_COLOR_TOPIC} has no valid header stamps")
    else:
        for topic in sorted(required_topics):
            if topic == HEAD_COLOR_TOPIC or not hdr_stamps.get(topic):
                continue
            if topic in CORE_100HZ_TOPICS:
                budget_ms = 20.0
            elif topic in HAND_ACTION_TOPICS or topic == HAND_OBS_TOPIC:
                budget_ms = 150.0
            else:
                budget_ms = 50.0
            st = _nearest_delta_stats(ref_stamps, hdr_stamps[topic])
            st["budget_ms"] = budget_ms
            align_details[topic] = st
            if st["max_ms"] is None or st["max_ms"] > budget_ms:
                g8_fail.append(
                    f"{topic}: max alignment delta vs head_color={st['max_ms']}ms > {budget_ms:g}ms "
                    f"(p95={st['p95_ms']}ms at t={st['worst_t_rel_s']}s)"
                )

    record_gate("8_cross_topic_alignment", g8_fail, align_details, g8_warn)

    # ---- Gate 9: 6-stream video bundle decode & content sanity ----
    g9_fail: list[str] = []
    g9_warn: list[str] = []
    video_details: dict[str, Any] = {}
    if bundle_dir is not None and session_json is not None:
        session_videos = {v["topic"]: v for v in (session_json.get("videos") or [])}
        for topic in CAMERA_TOPICS:
            mcap_n = msg_counts.get(topic, 0)
            sv = session_videos.get(topic)
            if sv is None:
                g9_fail.append(f"{topic}: missing from session.json videos")
                continue
            expected_n = int(sv.get("frame_count", -1))
            if expected_n != mcap_n:
                g9_fail.append(f"{topic}: session.json frame_count={expected_n} != raw.mcap count={mcap_n}")
            # Verify frame_index sequence 0..N-1 in raw.mcap
            idxs = video_ref_indices.get(topic, [])
            if idxs != list(range(mcap_n)):
                g9_fail.append(f"{topic}: raw.mcap frame_index sequence is not contiguous 0..{mcap_n - 1}")
            # Verify dimensions match CameraInfo
            ci_topic = CAMERA_INFO_FOR_COLOR.get(topic) or CAMERA_INFO_FOR_DEPTH.get(topic)
            ci_dims = camera_info_dims.get(ci_topic, set()) if ci_topic else set()
            ref_dims = video_ref_dims.get(topic, set())
            if len(ref_dims) > 1:
                g9_fail.append(f"{topic}: video resolution changed mid-episode: {ref_dims}")
            if ci_dims and ref_dims and ci_dims != ref_dims:
                g9_fail.append(f"{topic}: video dims {ref_dims} != CameraInfo dims {ci_dims}")

            if verify_videos:
                v_rep = _verify_video_file(bundle_dir / sv["path"], sv["kind"], expected_n)
                video_details[topic] = v_rep
                for issue in v_rep["issues"]:
                    g9_fail.append(f"{topic}: {issue}")
                if ci_dims and (v_rep["width"], v_rep["height"]) not in ci_dims:
                    g9_fail.append(
                        f"{topic}: decoded video {(v_rep['width'], v_rep['height'])} != CameraInfo {ci_dims}"
                    )
            else:
                video_details[topic] = {"path": sv["path"], "kind": sv["kind"], "expected_frames": expected_n, "skipped": True}
    else:
        # Standalone raw .mcap with embedded JPEG/PNG
        import cv2
        import numpy as np

        for topic in CAMERA_TOPICS:
            samples = raw_image_samples.get(topic, [])
            ok_samples = 0
            for fmt, blob in samples:
                arr = np.frombuffer(blob, dtype=np.uint8)
                if "depth" in topic:
                    png_off = blob[:32].find(b"\x89PNG\r\n\x1a\n")
                    if png_off > 0:
                        arr = np.frombuffer(blob[png_off:], dtype=np.uint8)
                    img = cv2.imdecode(arr, cv2.IMREAD_UNCHANGED)
                    if img is not None and img.ndim == 2 and img.dtype == np.uint16 and (img > 0).mean() > 0.05:
                        ok_samples += 1
                else:
                    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if img is not None and img.ndim == 3 and img.mean() > 2.0:
                        ok_samples += 1
            video_details[topic] = {
                "mode": "embedded_cdr",
                "mcap_frames": msg_counts.get(topic, 0),
                "decoded_samples": ok_samples,
                "checked_samples": len(samples),
            }
            if not samples or ok_samples != len(samples):
                g9_fail.append(f"{topic}: embedded image decode failed ({ok_samples}/{len(samples)} ok)")

    # Check exact RGB-Depth frame count & timestamp pairing per camera
    for cam in ("head", "left_wrist", "right_wrist"):
        ct = f"/observation/cameras/{cam}/color/compressed"
        dt = f"/observation/cameras/{cam}/depth/compressed"
        c_cnt = Counter(hdr_stamps.get(ct, []))
        d_cnt = Counter(hdr_stamps.get(dt, []))
        if c_cnt and d_cnt:
            paired = sum((c_cnt & d_cnt).values())
            c_only = sum((c_cnt - d_cnt).values())
            d_only = sum((d_cnt - c_cnt).values())
            video_details[f"{cam}_rgbd_pairing"] = {
                "color_frames": sum(c_cnt.values()),
                "depth_frames": sum(d_cnt.values()),
                "exact_stamp_pairs": paired,
                "color_only": c_only,
                "depth_only": d_only,
            }
            if abs(sum(c_cnt.values()) - sum(d_cnt.values())) > 2:
                g9_fail.append(
                    f"{cam} RGBD count drift: color={sum(c_cnt.values())} vs depth={sum(d_cnt.values())}"
                )

    record_gate("9_video_streams", g9_fail, video_details, g9_warn)

    overall = "FAIL" if all_failures else "PASS"
    return {
        "verdict": overall,
        "profile": resolved_profile,
        "target": str(bundle_dir or mcap_path),
        "mcap_path": str(mcap_path),
        "failure_count": len(all_failures),
        "warning_count": len(all_warnings),
        "failures": all_failures,
        "warnings": all_warnings,
        "gates": gates,
    }


def format_report(report: dict[str, Any]) -> str:
    lines: list[str] = []
    verdict = report["verdict"]
    banner = "=== PASS ===" if verdict == "PASS" else "=== FAIL ==="
    lines.append(f"{banner}  Recording Hard-Gate QC ({report['profile'].upper()})")
    lines.append(f"Target   : {report['target']}")
    lines.append(f"Verdict  : {verdict} (failures={report['failure_count']}, warnings={report['warning_count']})")
    lines.append("")
    lines.append("Gate Summary:")
    for gname, g in report["gates"].items():
        mark = "PASS" if g["status"] == "PASS" else "FAIL"
        extra = f" ({len(g['failures'])} issue(s))" if g["failures"] else ""
        lines.append(f"  [{mark}] {gname}{extra}")

    # Timing + alignment table
    timing = report["gates"]["6_timing_and_gaps"]["details"]
    align = report["gates"]["8_cross_topic_alignment"]["details"]
    lines.append("")
    hdr = (
        f"{'Topic':46s} {'N':>5s} {'Hz':>6s} {'min1s':>5s} "
        f"{'p50/p95/max(ms)':>19s} {'>Lim':>4s} {'Dup/O':>5s} {'AlignMax':>9s}"
    )
    lines.append(hdr)
    lines.append("-" * len(hdr))
    for topic in sorted(timing):
        t = timing[topic]
        h = t["header"]
        triple = (
            f"{h['p50_ms']:.1f}/{h['p95_ms']:.1f}/{h['max_ms']:.1f}"
            if h["max_ms"] is not None
            else "-"
        )
        al = align.get(topic)
        al_str = f"{al['max_ms']:.1f}/{al['budget_ms']:.0f}ms" if al and al["max_ms"] is not None else "REF"
        lines.append(
            f"{topic[:46]:46s} {h['count']:5d} {h['hz']:6.1f} {h['min_1s_hz']:5d} "
            f"{triple:>19s} {h['gaps_over_limit']:4d} {h['dup']:2d}/{h['ooo']:<2d} {al_str:>9s}"
        )
        if topic == "/action/joint_states":
            lg = t["log"]
            ltriple = f"{lg['p50_ms']:.1f}/{lg['p95_ms']:.1f}/{lg['max_ms']:.1f}" if lg["max_ms"] is not None else "-"
            lines.append(
                f"{'  └─ /action/joint_states [log_time]':46s} {lg['count']:5d} {lg['hz']:6.1f} {lg['min_1s_hz']:5d} "
                f"{ltriple:>19s} {lg['gaps_over_limit']:4d} {lg['dup']:2d}/{lg['ooo']:<2d} {'-':>9s}"
            )

    # Trajectory continuity summary
    g5 = report["gates"]["5_trajectory_continuity"]["details"]
    act = g5["action"]
    obs = g5["observation"]
    g3 = report["gates"]["3_no_fake_synthesis"]["details"]
    lines.append("")
    lines.append("Action Synthesis & Trajectory Continuity:")
    lines.append(
        f"  synthesized_hold_frames={g3['synthesized_hold_frames']}, "
        f"nan_filled_frames={g3['nan_filled_frames']}, "
        f"action_frame_ids={g3['action_frame_ids']}"
    )
    lines.append(
        f"  /action/joint_states      : sawtooth_1f={act['sawtooth_1f_count']}, "
        f"pulse_2_5f={act['pulse_2_5f_count']}, step_jumps={act['step_jumps_count']}, "
        f"max_step={act['max_single_step_rad']} rad, max_range={g5['action_max_motion_range_rad']} rad"
    )
    lines.append(
        f"  /observation/joint_states : sawtooth_1f={obs['sawtooth_1f_count']}, "
        f"pulse_2_5f={obs['pulse_2_5f_count']}, step_jumps={obs['step_jumps_count']}, "
        f"max_step={obs['max_single_step_rad']} rad, max_range={obs['max_motion_range_rad']} rad"
    )

    # Video bundle table
    vids = report["gates"]["9_video_streams"]["details"]
    lines.append("")
    lines.append("Video Streams:")
    for topic in CAMERA_TOPICS:
        v = vids.get(topic)
        if not v:
            continue
        if v.get("mode") == "embedded_cdr":
            lines.append(
                f"  {topic:48s} embedded frames={v['mcap_frames']} samples={v['decoded_samples']}/{v['checked_samples']}"
            )
        elif v.get("skipped"):
            lines.append(
                f"  {topic:48s} {v.get('expected_frames')} frames ({v.get('kind')}) [decode skipped]"
            )
        else:
            extra = (
                f"rgb_mean={v.get('sample_rgb_mean')}"
                if v.get("kind") == "rgb"
                else f"nonzero%={v.get('sample_depth_nonzero_pct')} max_mm={v.get('sample_depth_max_mm')}"
            )
            lines.append(
                f"  {topic:48s} {v.get('decoded_frames')}/{v.get('expected_frames')} "
                f"{v.get('width')}x{v.get('height')} {v.get('codec')}/{v.get('pix_fmt')} "
                f"{'OK' if v.get('content_ok') else 'FAIL'} {extra}"
            )

    if report["failures"]:
        lines.append("")
        lines.append(f"FAILURES ({len(report['failures'])}):")
        for item in report["failures"]:
            lines.append(f"  - {item}")
    if report["warnings"]:
        lines.append("")
        lines.append(f"WARNINGS ({len(report['warnings'])}):")
        for item in report["warnings"]:
            lines.append(f"  - {item}")
    return "\n".join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("path", nargs="?", type=Path, help="Bundle directory or .mcap path")
    parser.add_argument("--latest", action="store_true", help="Check latest bundle or .mcap in runtime/topic_recordings")
    parser.add_argument("--profile", choices=("auto", "x1l", "x1"), default="auto", help="Robot profile (default: auto)")
    parser.add_argument("--skip-sha256", action="store_true", help="Skip SHA-256 verification of committed bundle files")
    parser.add_argument("--skip-videos", action="store_true", help="Skip PyAV full video frame decode verification")
    parser.add_argument("--sawtooth-rad", type=float, default=0.02, help="Sawtooth reversal threshold in rad (default: 0.02)")
    parser.add_argument("--max-step-rad", type=float, default=0.15, help="Single-step discontinuity limit in rad (default: 0.15)")
    parser.add_argument("--action-gap-ms", type=float, default=40.0, help="/action/joint_states max gap ms (default: 40)")
    parser.add_argument("--obs-gap-ms", type=float, default=40.0, help="/observation/joint_states max gap ms (default: 40)")
    parser.add_argument("--cam-gap-ms", type=float, default=70.0, help="Camera stream max gap ms (default: 70)")
    parser.add_argument("--head-tail-ms", type=float, default=50.0, help="Capture window head/tail gap ms (default: 50)")
    parser.add_argument("--json", action="store_true", help="Print JSON report to stdout")
    parser.add_argument("--json-output", type=Path, help="Write full JSON report to file")
    args = parser.parse_args(argv)

    report = run_qc(
        args.path,
        latest=args.latest or args.path is None,
        profile=args.profile,
        verify_sha256=not args.skip_sha256,
        verify_videos=not args.skip_videos,
        sawtooth_rad=args.sawtooth_rad,
        max_step_rad=args.max_step_rad,
        action_gap_ms=args.action_gap_ms,
        obs_gap_ms=args.obs_gap_ms,
        cam_gap_ms=args.cam_gap_ms,
        head_tail_ms=args.head_tail_ms,
    )
    if args.json_output:
        args.json_output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2) if args.json else format_report(report))
    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
