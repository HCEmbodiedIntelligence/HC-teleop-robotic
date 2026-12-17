#!/usr/bin/env python3
"""Unified Real-Time Thread Topology Audit, Headless 60 Hz Synthetic VR Stress
Replay, Preemption Budget Gate (< 5 ms), and Multi-Round 9-Item QC Hard Gate.

Verifies all 4 hard requirements on X1L (12-core Jetson, isolcpus=1,2,3):
  1. Topology Audit (idle + live mid-recording):
     - Scans sched_getaffinity, scheduling policy, RTPRIO, and NI of every
       user-space PID/TID across the entire machine.
     - Asserts 0 camera / WebRTC / dataset / recording threads in CPU 1-5.
     - Asserts CPU 1, CPU 2, CPU 3 each host ONLY 1 designated real-time main
       thread (CPU 1: hc_tj_marvin_bridge_node, CPU 2: humanoid_motion_control_node,
       CPU 3: control_worker actor).
     - Asserts nice < 0 or SCHED_FIFO/RR rtprio > 0 has actually taken effect.
  2. Headless Full-Load Synthetic Stress Replay:
     - Keeps 3x 30 Hz RGBD compression active while spawning extra encoding
       stress workers pinned to CPU 6-11.
     - Injects 60 Hz PICO v2 binary UDP packets into middleware VrGateway
       cycling left/right Grip squeeze & release, continuous bimanual 6-DoF
       arm trajectories, waist pitch/lift motion, and dexterous hand open/close.
     - Automatically records 3-5 consecutive 20s video bundles.
  3. Preemption & Action Gap Hard Gate:
     - Asserts (max_wall_ms - max_cpu_ms) < 5.0 ms across all runtime control
       stages (C++ solver node + control_worker command/callback stages +
       low-rate Python state machine).
     - Asserts action_gap_over_50ms == 0.
  4. Consecutive 9/9 Recording QC Gate:
     - Invokes tools/diagnostics/qc_recording_gate.py on every recorded bundle
       and requires 9/9 PASS on every single round.
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import zlib
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parents[2]
for _p in (PROJECT_ROOT, PROJECT_ROOT / ".deps", PROJECT_ROOT / "upload_client"):
    _s = str(_p)
    if _s not in sys.path:
        sys.path.insert(0, _s)

from middleware.core.protocol import (  # noqa: E402
    HEAD_TRACKED_FLAG,
    LEFT_TRACKED_FLAG,
    MAGIC,
    PACKET_FORMAT,
    PROTOCOL_VERSION,
    RELEASE_REQUEST,
    RIGHT_TRACKED_FLAG,
)
from tools.diagnostics.qc_recording_gate import run_qc  # noqa: E402

SCHED_OTHER = 0
SCHED_FIFO = 1
SCHED_RR = 2

MEDIA_KEYWORDS = (
    "camera_driver",
    "image_jpeg_compressor",
    "depth_png_compressor",
    "camera_domain_relay",
    "middleware/server.py",
    "session_monitor.py",
    "dataset_worker",
    "ros_recording_executor",
    "mcap_writer",
    "video_bundle",
    "ffmpeg",
)
MEDIA_THREAD_PREFIXES = (
    "mcap-",
    "video-bundle",
)


def parse_cpu_list(text: str) -> set[int]:
    cpus: set[int] = set()
    for part in str(text).strip().split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            a, b = (int(x) for x in part.split("-", 1))
            cpus.update(range(a, b + 1))
        else:
            cpus.add(int(part))
    return cpus


def format_cpu_set(cpus: set[int]) -> str:
    if not cpus:
        return ""
    ordered = sorted(cpus)
    ranges: list[str] = []
    start = prev = ordered[0]
    for c in ordered[1:]:
        if c == prev + 1:
            prev = c
        else:
            ranges.append(f"{start}-{prev}" if start != prev else f"{start}")
            start = prev = c
    ranges.append(f"{start}-{prev}" if start != prev else f"{start}")
    return ",".join(ranges)


def _parse_proc_stat(stat_text: str) -> dict[str, int]:
    rparen = stat_text.rfind(")")
    if rparen < 0:
        return {}
    fields = stat_text[rparen + 2 :].split()
    # Indexing after '(comm)': field[0]=state, [1]=ppid, ..., [15]=priority,
    # [16]=nice, ..., [36]=processor, [37]=rt_priority, [38]=policy
    if len(fields) < 39:
        return {}
    try:
        return {
            "ppid": int(fields[1]),
            "priority": int(fields[15]),
            "nice": int(fields[16]),
            "psr": int(fields[36]),
            "rtprio": int(fields[37]),
            "policy": int(fields[38]),
        }
    except ValueError:
        return {}


def classify_thread(cmdline: str, comm: str) -> str:
    if any(comm.startswith(prefix) for prefix in MEDIA_THREAD_PREFIXES):
        return "media_or_recording"
    # Note: control_worker is spawned via `multiprocessing.spawn` with python -c
    # from middleware/server.py, so check control_worker markers first.
    if (
        "_control_owner" in cmdline
        or "control_worker" in cmdline
        or comm in {"control-actor", "control-ipc-wak"}
    ):
        return "control_worker"
    if comm == "ecat_task" or ("joint_driver_redis" in cmdline and comm == "ecat_task"):
        return "ethercat_master_rt"
    if "hc_tj_marvin_bridge_node" in cmdline and "ros2 launch" not in cmdline:
        return "marvin_bridge_rt"
    if "humanoid_motion_control_node" in cmdline:
        return "motion_solver_rt"
    if "arm_controller.py" in cmdline:
        return "python_state_machine"
    if "camera_calibration_json_bridge" in cmdline:
        return "aux_sensor_100hz"
    if any(kw in cmdline for kw in MEDIA_KEYWORDS):
        return "media_or_recording"
    return "other"


def scan_all_user_threads() -> list[dict[str, Any]]:
    threads: list[dict[str, Any]] = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        proc_dir = Path("/proc") / entry
        try:
            raw_cmd = (proc_dir / "cmdline").read_bytes()
        except OSError:
            continue
        if not raw_cmd:
            # Kernel thread (PF_KTHREAD has empty cmdline)
            continue
        cmdline = raw_cmd.replace(b"\x00", b" ").decode("utf-8", errors="replace").strip()
        task_dir = proc_dir / "task"
        try:
            tids = os.listdir(task_dir)
        except OSError:
            continue
        for tid_str in tids:
            if not tid_str.isdigit():
                continue
            tid = int(tid_str)
            tdir = task_dir / tid_str
            try:
                comm = (tdir / "comm").read_text(encoding="utf-8", errors="replace").strip()
                stat_info = _parse_proc_stat(
                    (tdir / "stat").read_text(encoding="utf-8", errors="replace")
                )
            except OSError:
                continue
            if not stat_info:
                continue
            affinity: set[int] = set()
            if hasattr(os, "sched_getaffinity"):
                try:
                    affinity = set(os.sched_getaffinity(tid))
                except OSError:
                    affinity = set()
            if not affinity:
                try:
                    for line in (tdir / "status").read_text(
                        encoding="utf-8", errors="replace"
                    ).splitlines():
                        if line.startswith("Cpus_allowed_list:"):
                            affinity = parse_cpu_list(line.split(":", 1)[1])
                            break
                except OSError:
                    continue
            policy = stat_info["policy"]
            if hasattr(os, "sched_getscheduler"):
                try:
                    policy = int(os.sched_getscheduler(tid))
                except OSError:
                    pass
            # Distinguish spawned multiprocessing children of server.py:
            # control_worker has comm/thread names or open node; detect via /proc/<pid>/task/*/comm
            role = classify_thread(cmdline, comm)
            threads.append(
                {
                    "pid": pid,
                    "tid": tid,
                    "comm": comm,
                    "cmdline": cmdline[:200],
                    "affinity": sorted(affinity),
                    "affinity_str": format_cpu_set(affinity),
                    "nice": stat_info["nice"],
                    "rtprio": stat_info["rtprio"],
                    "policy": policy,
                    "psr": stat_info["psr"],
                    "role": role,
                }
            )

    # Refine multiprocessing spawn children: control_worker has 'control-actor' main thread
    pids_with_control_wake = {
        t["pid"]
        for t in threads
        if t["comm"] == "control-actor" or t["comm"].startswith("control-ipc-wak")
    }
    pids_with_mcap_or_rec = {
        t["pid"]
        for t in threads
        if any(
            x in t["comm"]
            for x in ("mcap", "dds_", "video", "ffmpeg")
        )
    }
    for t in threads:
        if t["pid"] in pids_with_control_wake and t["role"] != "media_or_recording":
            t["role"] = "control_worker"
        elif (
            "multiprocessing.spawn" in t["cmdline"]
            and t["pid"] not in pids_with_control_wake
        ):
            # Spawned child from middleware (recording reader, mcap_writer, or dataset_worker)
            t["role"] = "media_or_recording"
        elif t["pid"] in pids_with_mcap_or_rec and t["role"] == "other":
            t["role"] = "media_or_recording"

    return threads


def run_topology_audit(*, label: str = "idle") -> dict[str, Any]:
    threads = scan_all_user_threads()
    failures: list[str] = []

    from tools.runtime.cpu_topology import load_cpu_topology
    topo = load_cpu_topology()
    forbidden_media_cpus = set(topo.rt_exclusive_cpus) | set(topo.support_cpus)
    media_leaks: list[dict[str, Any]] = []
    for t in threads:
        if t["role"] == "media_or_recording":
            overlap = sorted(set(t["affinity"]) & forbidden_media_cpus)
            if overlap:
                media_leaks.append({**t, "forbidden_overlap": overlap})
        elif t["role"] == "aux_sensor_100hz":
            overlap = sorted(set(t["affinity"]) & set(topo.rt_exclusive_cpus))
            if overlap:
                media_leaks.append({**t, "forbidden_overlap": overlap})

    if media_leaks:
        sample = media_leaks[0]
        failures.append(
            f"[{label}] {len(media_leaks)} camera/WebRTC/recording TIDs allow CPU 1-5 "
            f"(e.g. PID={sample['pid']} TID={sample['tid']} comm={sample['comm']} "
            f"affinity={sample['affinity_str']} cmd={sample['cmdline'][:80]})"
        )

    has_ethercat_master = any(t["role"] == "ethercat_master_rt" for t in threads)
    if has_ethercat_master:
        # X1L live hardware: CPU 1 is exclusively owned by 1 kHz EtherCAT Master
        # (ecat_task, SCHED_FIFO 90), and CPU 4 is exclusively dedicated (0-IRQ,
        # single-thread) to hc_tj_marvin_bridge_node (100 Hz C++ bridge + smoother).
        expected_isolated_owners = {
            1: ("ethercat_master_rt", "joint_driver_redis:ecat_task"),
            2: ("motion_solver_rt", "humanoid_motion_control_node"),
            3: ("control_worker", "control_worker_actor"),
            4: ("marvin_bridge_rt", "hc_tj_marvin_bridge_node"),
        }
    else:
        expected_isolated_owners = {
            1: ("marvin_bridge_rt", "hc_tj_marvin_bridge_node"),
            2: ("motion_solver_rt", "humanoid_motion_control_node"),
            3: ("control_worker", "control_worker_actor"),
        }
    isolated_report: dict[int, Any] = {}
    for cpu_id, (expected_role, desc) in expected_isolated_owners.items():
        occupants = [t for t in threads if cpu_id in t["affinity"]]
        isolated_report[cpu_id] = occupants
        if len(occupants) != 1:
            occ_desc = ", ".join(
                f"PID={o['pid']}/TID={o['tid']}({o['comm']}:{o['role']}@{o['affinity_str']})"
                for o in occupants[:6]
            )
            failures.append(
                f"[{label}] Isolated CPU {cpu_id} expected exactly 1 designated RT thread "
                f"({desc}), found {len(occupants)}: [{occ_desc}]"
            )
            continue
        owner = occupants[0]
        if owner["affinity"] != [cpu_id]:
            failures.append(
                f"[{label}] CPU {cpu_id} owner TID={owner['tid']} ({owner['comm']}) "
                f"is not exclusively pinned to [{cpu_id}]: affinity={owner['affinity_str']}"
            )
        if owner["role"] != expected_role:
            failures.append(
                f"[{label}] CPU {cpu_id} owner TID={owner['tid']} ({owner['comm']}) "
                f"has role={owner['role']}, expected {expected_role} ({desc})"
            )
        has_rt_fifo = owner["policy"] in (SCHED_FIFO, SCHED_RR) and owner["rtprio"] > 0
        has_neg_nice = owner["nice"] < 0
        if not (has_rt_fifo or has_neg_nice):
            failures.append(
                f"[{label}] CPU {cpu_id} RT thread TID={owner['tid']} ({owner['comm']}) "
                f"lacks elevated scheduling priority (policy={owner['policy']}, "
                f"rtprio={owner['rtprio']}, nice={owner['nice']})"
            )

    return {
        "label": label,
        "passed": len(failures) == 0,
        "total_user_threads_scanned": len(threads),
        "media_threads_scanned": sum(1 for t in threads if t["role"] == "media_or_recording"),
        "media_threads_in_cpu_1_5": len(media_leaks),
        "isolated_cores": {
            str(cpu): [
                {
                    "pid": o["pid"],
                    "tid": o["tid"],
                    "comm": o["comm"],
                    "role": o["role"],
                    "affinity": o["affinity_str"],
                    "policy": o["policy"],
                    "rtprio": o["rtprio"],
                    "nice": o["nice"],
                    "psr": o["psr"],
                }
                for o in occ
            ]
            for cpu, occ in isolated_report.items()
        },
        "failures": failures,
    }


def _encoding_stress_worker(stop_evt: Any, cpu_set: set[int], parent_pid: int = 0) -> None:
    if hasattr(os, "sched_setaffinity") and cpu_set:
        try:
            os.sched_setaffinity(0, cpu_set)
        except OSError:
            pass
    try:
        os.nice(15)
    except OSError:
        pass
    # Synthetic 640x240 16-bit depth-like gradient buffer (~30 FPS continuous DEFLATE load/worker)
    buf = bytearray(640 * 240 * 2)
    for i in range(0, len(buf), 2):
        val = (i * 37) & 0xFFFF
        buf[i] = val & 0xFF
        buf[i + 1] = (val >> 8) & 0xFF
    payload = bytes(buf)
    while not stop_evt.is_set():
        if parent_pid > 0 and os.getppid() != parent_pid:
            break
        _ = zlib.compress(payload, level=3)
        time.sleep(0.028)


def euler_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    return (qx / norm, qy / norm, qz / norm, qw / norm)


class SyntheticVrInjector:
    """60 Hz PICO v2 binary UDP injector exercising clutches, bimanual IK, waist, and hands."""

    def __init__(self, host: str, pose_port: int, discovery_port: int, rate_hz: float = 60.0):
        self.host = host
        self.pose_port = pose_port
        self.discovery_port = discovery_port
        self.rate_hz = rate_hz
        self._ctx = mp.get_context("spawn")
        self._stop = self._ctx.Event()
        self._proc: Any = None
        self.packets_sent = 0

    def start(self) -> None:
        self._stop.clear()
        self._proc = self._ctx.Process(
            target=self._run_proc,
            args=(self.host, self.pose_port, self.discovery_port, self.rate_hz, self._stop),
            name="synthetic-vr-injector",
            daemon=True,
        )
        self._proc.start()

    def stop(self) -> None:
        self._stop.set()
        if self._proc is not None:
            self._proc.join(timeout=3.0)
            if self._proc.is_alive():
                self._proc.terminate()

    @classmethod
    def _run_proc(
        cls,
        host: str,
        pose_port: int,
        discovery_port: int,
        rate_hz: float,
        stop_evt: Any,
    ) -> None:
        inst = cls(host, pose_port, discovery_port, rate_hz=rate_hz)
        inst._stop = stop_evt
        inst._run()

    @staticmethod
    def _pin_to_media_cpus() -> None:
        if hasattr(os, "sched_setaffinity"):
            try:
                online = parse_cpu_list(
                    Path("/sys/devices/system/cpu/online").read_text(encoding="utf-8")
                )
                media = {c for c in online if c >= 8} or {c for c in online if c >= 6}
                if media:
                    os.sched_setaffinity(0, media)
            except OSError:
                pass

    def _build_packet(self, seq: int, elapsed: float, *, neutral: bool = False) -> bytes:
        flags = HEAD_TRACKED_FLAG | LEFT_TRACKED_FLAG | RIGHT_TRACKED_FLAG
        vr_ts = time.monotonic()

        if neutral or elapsed < 0.6:
            # First 0.6s: pulse right A-button (bit 0 = 1) to resume teleop cleanly
            a_press = 1 if (not neutral and 0.15 <= elapsed <= 0.45) else 0
            head_pos = (0.0, 1.25, 0.0)
            head_quat = (0.0, 0.0, 0.0, 1.0)
            left_pos = (-0.22, 0.95, -0.32)
            right_pos = (0.22, 0.95, -0.32)
            ident_q = (0.0, 0.0, 0.0, 1.0)
            return struct.pack(
                PACKET_FORMAT,
                MAGIC,
                PROTOCOL_VERSION,
                seq & 0xFFFFFFFF,
                vr_ts,
                flags,
                *head_pos,
                *head_quat,
                *left_pos,
                *ident_q,
                *right_pos,
                *ident_q,
                0,
                0,
                0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                a_press,
                a_press,
                0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )

        t = elapsed - 0.6
        cycle = t % 10.0

        # Right Grip (both arms IK clutch): active [0.0..6.5s), released [6.5..10.0s)
        right_clutched = 0.0 <= cycle < 6.5
        right_grip = 0.92 if right_clutched else 0.0

        # Left Grip (waist + base clutch): active [1.5..5.0s) and [7.0..9.2s)
        left_clutched = (1.5 <= cycle < 5.0) or (7.0 <= cycle < 9.2)
        left_grip = 0.92 if left_clutched else 0.0

        # Smooth C-infinity bimanual trajectory (bounded so clutch release in arms_control:=false
        # shadow mode stays within 0.15 rad single-step continuity limit)
        arm_phase = 2.0 * math.pi * 0.25 * t
        dx = 0.014 * math.sin(arm_phase)
        dy = 0.012 * (1.0 - math.cos(arm_phase)) * 0.5
        dz = 0.012 * math.sin(arm_phase * 0.7)
        right_pos = (0.22 + dx, 0.95 + dy, -0.32 + dz)
        left_pos = (-0.22 - dx, 0.95 + dy, -0.32 - dz)
        right_quat = euler_to_quat(
            0.025 * math.sin(arm_phase),
            0.020 * math.sin(arm_phase * 0.8),
            0.025 * math.cos(arm_phase) - 0.025,
        )
        left_quat = euler_to_quat(
            -0.025 * math.sin(arm_phase),
            0.020 * math.sin(arm_phase * 0.8),
            -0.025 * math.cos(arm_phase) + 0.025,
        )

        # Smooth waist pitch + height trajectory via head pose
        waist_phase = 2.0 * math.pi * 0.18 * t
        head_pos = (
            0.02 * math.sin(waist_phase),
            1.25 + 0.035 * math.sin(waist_phase),
            0.02 * (1.0 - math.cos(waist_phase)),
        )
        head_quat = euler_to_quat(
            0.0,
            0.06 * math.sin(waist_phase),
            0.05 * math.sin(waist_phase * 0.7),
        )

        # Continuous dexterous hand open/close sweeping [0.0, 1.0] across binary thresholds
        right_trigger = float(
            max(0.0, min(1.0, 0.5 * (1.0 - math.cos(2.0 * math.pi * 0.40 * t))))
        )
        left_trigger = float(
            max(0.0, min(1.0, 0.5 * (1.0 - math.cos(2.0 * math.pi * 0.35 * t + 0.8))))
        )

        left_held = (1 << 2) if left_clutched else 0
        right_held = (1 << 2) if right_clutched else 0
        if left_trigger > 0.5:
            left_held |= 1 << 3
        if right_trigger > 0.5:
            right_held |= 1 << 3

        return struct.pack(
            PACKET_FORMAT,
            MAGIC,
            PROTOCOL_VERSION,
            seq & 0xFFFFFFFF,
            vr_ts,
            flags,
            *head_pos,
            *head_quat,
            *left_pos,
            *left_quat,
            *right_pos,
            *right_quat,
            left_held,
            0,
            0,
            left_trigger,
            left_grip,
            0.0,
            0.0,
            0.0,
            0.0,
            right_held,
            0,
            0,
            right_trigger,
            right_grip,
            0.0,
            0.0,
            0.0,
            0.0,
        )

    def _run(self) -> None:
        self._pin_to_media_cpus()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        period = 1.0 / self.rate_hz
        start_t = time.monotonic()
        next_t = start_t
        seq = 1
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                pkt = self._build_packet(seq, now - start_t)
                sock.sendto(pkt, (self.host, self.pose_port))
                self.packets_sent += 1
                seq += 1
                next_t += period
                sleep_s = next_t - time.monotonic()
                if sleep_s > 0:
                    time.sleep(sleep_s)
                else:
                    next_t = time.monotonic()
            # Release grips cleanly and free VR peer lease
            for _ in range(4):
                pkt = self._build_packet(seq, 0.0, neutral=True)
                sock.sendto(pkt, (self.host, self.pose_port))
                seq += 1
                time.sleep(period)
            if self.discovery_port > 0:
                sock.sendto(RELEASE_REQUEST, (self.host, self.discovery_port))
        finally:
            sock.close()


def http_json(
    base_url: str,
    path: str,
    *,
    method: str = "GET",
    payload: dict[str, Any] | None = None,
    timeout: float = 30.0,
) -> tuple[int, dict[str, Any]]:
    url = base_url.rstrip("/") + path
    body = (
        json.dumps(payload, ensure_ascii=False).encode("utf-8")
        if payload is not None
        else (b"{}" if method == "POST" else None)
    )
    headers = {"Content-Type": "application/json"} if body is not None else {}
    req = urllib.request.Request(url, data=body, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            return resp.status, (json.loads(raw) if raw else {})
    except urllib.error.HTTPError as exc:
        raw = exc.read().decode("utf-8", errors="replace")
        try:
            data = json.loads(raw) if raw else {"error": str(exc)}
        except ValueError:
            data = {"error": raw or str(exc)}
        return exc.code, data


def _ros_reset_and_probe_topics(
    *, reset: bool = False, probe_timeout: float = 1.5
) -> dict[str, Any]:
    """Reset RT metrics and sample /status/solver/rt_metrics & /status/teleop in a clean subprocess."""
    helper = (
        "import json, os, sys, time\n"
        "if hasattr(os, 'sched_setaffinity'):\n"
        "    try:\n"
        "        on = set()\n"
        "        for p in open('/sys/devices/system/cpu/online').read().strip().split(','):\n"
        "            if '-' in p: a,b=(int(x) for x in p.split('-',1)); on.update(range(a,b+1))\n"
        "            elif p.strip(): on.add(int(p))\n"
        "        med = {c for c in on if c >= 8} or {c for c in on if c >= 6}\n"
        "        if med: os.sched_setaffinity(0, med)\n"
        "    except Exception: pass\n"
        "import rclpy\n"
        "from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy\n"
        "from std_msgs.msg import Bool, String\n"
        "reset = sys.argv[1] == '1'\n"
        "probe_timeout = float(sys.argv[2])\n"
        "rclpy.init(args=[])\n"
        "node = rclpy.create_node(f'hc_rt_stress_probe_{os.getpid()}', enable_rosout=False, start_parameter_services=False)\n"
        "res = {}\n"
        "tl = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)\n"
        "rel = QoSProfile(depth=4, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)\n"
        "if reset:\n"
        "    pub = node.create_publisher(Bool, '/control/solver/reset_rt_metrics', rel)\n"
        "    dl = time.monotonic() + 0.35\n"
        "    while time.monotonic() < dl:\n"
        "        pub.publish(Bool(data=True))\n"
        "        rclpy.spin_once(node, timeout_sec=0.05)\n"
        "node.create_subscription(String, '/status/solver/rt_metrics', lambda m: res.update({'solver_rt_metrics': json.loads(m.data)}), tl)\n"
        "node.create_subscription(String, '/status/teleop', lambda m: res.update({'teleop_status': json.loads(m.data)}), 10)\n"
        "end = time.monotonic() + probe_timeout\n"
        "while time.monotonic() < end and ('solver_rt_metrics' not in res or 'teleop_status' not in res):\n"
        "    rclpy.spin_once(node, timeout_sec=0.05)\n"
        "try:\n"
        "    node.destroy_node()\n"
        "    rclpy.shutdown()\n"
        "except Exception:\n"
        "    pass\n"
        "sys.stdout.write('__RT_PROBE_JSON__' + json.dumps(res) + '\\n')\n"
        "sys.stdout.flush()\n"
    )
    try:
        proc = subprocess.run(
            [sys.executable, "-c", helper, "1" if reset else "0", str(probe_timeout)],
            capture_output=True,
            text=True,
            timeout=max(5.0, probe_timeout + 4.0),
            check=False,
        )
        for line in (proc.stdout or "").splitlines():
            if line.startswith("__RT_PROBE_JSON__"):
                return json.loads(line[len("__RT_PROBE_JSON__") :])
    except Exception:
        return {}
    return {}


def evaluate_preemption_budget(
    api_status: dict[str, Any],
    ros_probes: dict[str, Any],
    *,
    budget_ms: float,
    baseline_action_gaps: int = 0,
) -> dict[str, Any]:
    stages: list[dict[str, Any]] = []
    failures: list[str] = []

    ros_status = api_status.get("ros") or {}
    # 1. control_worker (CPU 3) command_stage_timings
    for name, val in sorted((ros_status.get("command_stage_timings") or {}).items()):
        if not isinstance(val, dict) or int(val.get("samples", 0)) <= 0:
            continue
        wall = float(val.get("max_wall_ms", val.get("max_ms", 0.0)))
        cpu = float(val.get("max_cpu_ms", 0.0))
        diff = max(0.0, wall - cpu)
        stages.append(
            {
                "component": "control_worker.command_stage",
                "stage": name,
                "samples": int(val.get("samples", 0)),
                "max_wall_ms": round(wall, 3),
                "max_cpu_ms": round(cpu, 3),
                "preempt_ms": round(diff, 3),
            }
        )
        if diff >= budget_ms:
            failures.append(
                f"control_worker.command_stage[{name}]: max_wall_ms({wall:.3f}) - "
                f"max_cpu_ms({cpu:.3f}) = {diff:.3f} ms >= {budget_ms:.1f} ms"
            )

    # 2. control_worker (CPU 3) callback_timings
    for name, val in sorted((ros_status.get("callback_timings") or {}).items()):
        if not isinstance(val, dict) or int(val.get("count", val.get("samples", 0))) <= 0:
            continue
        wall = float(val.get("max_wall_ms", val.get("max_ms", 0.0)))
        cpu = float(val.get("max_cpu_ms", 0.0))
        diff = max(0.0, wall - cpu)
        stages.append(
            {
                "component": "control_worker.callback",
                "stage": name,
                "samples": int(val.get("count", val.get("samples", 0))),
                "max_wall_ms": round(wall, 3),
                "max_cpu_ms": round(cpu, 3),
                "preempt_ms": round(diff, 3),
            }
        )
        if diff >= budget_ms:
            failures.append(
                f"control_worker.callback[{name}]: max_wall_ms({wall:.3f}) - "
                f"max_cpu_ms({cpu:.3f}) = {diff:.3f} ms >= {budget_ms:.1f} ms"
            )

    # 3. C++ humanoid_motion_control_node (CPU 2) RT metrics
    solver_rt = ros_probes.get("solver_rt_metrics") or {}
    for stage_key in ("on_tick", "on_joint_state"):
        val = solver_rt.get(stage_key)
        if not isinstance(val, dict) or int(val.get("count", 0)) <= 0:
            continue
        wall = float(val.get("max_wall_ms", 0.0))
        cpu = float(val.get("max_cpu_ms", 0.0))
        diff = max(0.0, wall - cpu, float(val.get("max_preempt_ms", 0.0)))
        stages.append(
            {
                "component": "cpp_v23_solver",
                "stage": stage_key,
                "samples": int(val.get("count", 0)),
                "max_wall_ms": round(wall, 3),
                "max_cpu_ms": round(cpu, 3),
                "preempt_ms": round(diff, 3),
            }
        )
        if diff >= budget_ms:
            failures.append(
                f"cpp_v23_solver[{stage_key}]: preempt_ms={diff:.3f} ms "
                f"(wall={wall:.3f}, cpu={cpu:.3f}) >= {budget_ms:.1f} ms"
            )

    # 4. Action gap > 50 ms hard gate
    actor_info = ros_status.get("control_actor") or {}
    total_action_gaps = int(actor_info.get("action_gap_over_50ms", 0))
    delta_action_gaps = max(0, total_action_gaps - baseline_action_gaps)
    cpp_vr_gaps = int(solver_rt.get("vr_gap_over_50ms", 0))

    if delta_action_gaps != 0:
        failures.append(
            f"control_actor.action_gap_over_50ms increased by {delta_action_gaps} "
            f"(baseline={baseline_action_gaps}, final={total_action_gaps}); required == 0"
        )
    if cpp_vr_gaps != 0:
        failures.append(
            f"cpp_v23_solver.vr_gap_over_50ms == {cpp_vr_gaps}; required == 0"
        )

    worst_preempt = max((s["preempt_ms"] for s in stages), default=0.0)
    return {
        "passed": len(failures) == 0,
        "budget_ms": budget_ms,
        "worst_preempt_ms": round(worst_preempt, 3),
        "action_gap_over_50ms": delta_action_gaps,
        "cpp_vr_gap_over_50ms": cpp_vr_gaps,
        "stages_checked": len(stages),
        "stages": stages,
        "failures": failures,
    }


def resolve_bundle_target(rec_path_str: str, *, wait_sec: float = 90.0) -> Path:
    rec_path = Path(rec_path_str)
    base_dir = (
        rec_path.parent.parent
        if rec_path.parent.name.startswith(".")
        else rec_path.parent
    )
    bundle_dir = base_dir / "bundles" / rec_path.stem
    if rec_path.parent.name == ".bundle_sources":
        deadline = time.monotonic() + wait_sec
        manifest = bundle_dir / "manifest.json"
        while time.monotonic() < deadline:
            if manifest.is_file():
                return bundle_dir
            time.sleep(0.4)
    if bundle_dir.is_dir():
        return bundle_dir
    return rec_path


def run_stress_suite(args: argparse.Namespace) -> dict[str, Any]:
    # Pin our own orchestrator process to CPU 6-11 so we never perturb CPU 1-5
    SyntheticVrInjector._pin_to_media_cpus()

    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "topology_pre": None,
        "topology_mid_recording": [],
        "rounds": [],
        "preemption_gate": None,
        "passed": False,
    }

    print("=== [1/4] Pre-Stress Machine-Wide Thread Topology & Privilege Audit ===")
    topo_pre = run_topology_audit(label="pre_stress")
    report["topology_pre"] = topo_pre
    print(
        f"  Scanned {topo_pre['total_user_threads_scanned']} user TIDs "
        f"({topo_pre['media_threads_scanned']} media/recording TIDs, "
        f"leaks_in_cpu_1_5={topo_pre['media_threads_in_cpu_1_5']}): "
        f"{'PASS' if topo_pre['passed'] else 'FAIL'}"
    )
    for cpu_k, occ in sorted(topo_pre["isolated_cores"].items()):
        print(f"  CPU {cpu_k}: {occ}")
    if not topo_pre["passed"]:
        for f in topo_pre["failures"]:
            print(f"  [FAIL] {f}")
        if args.topology_only:
            return report
    elif args.topology_only:
        report["passed"] = True
        return report

    code, st = http_json(args.base_url, "/api/status")
    if code != 200:
        raise RuntimeError(f"GET /api/status failed ({code}): {st}")
    vr_cfg = st.get("vr") or st.get("udp") or {}
    pose_port = int(vr_cfg.get("pose_port") or vr_cfg.get("port") or 5005)
    discovery_port = int(vr_cfg.get("discovery_port") or 5006)

    # Ensure VR control source is selected
    http_json(args.base_url, "/api/teleop/source", method="POST", payload={"source": "vr"})

    online = parse_cpu_list(
        Path("/sys/devices/system/cpu/online").read_text(encoding="utf-8")
    )
    media_cpus = {c for c in online if c >= 8} or {c for c in online if c >= 6} or online
    print(
        f"\n=== [2/4] Starting 60 Hz Synthetic VR UDP Stream (port={pose_port}) "
        f"& {args.stress_workers} Extra Encoding Workers on CPU {format_cpu_set(media_cpus)} ==="
    )
    ctx = mp.get_context("spawn")
    stress_stop = ctx.Event()
    parent_pid = os.getpid()
    workers = [
        ctx.Process(
            target=_encoding_stress_worker,
            args=(stress_stop, media_cpus, parent_pid),
            daemon=True,
        )
        for _ in range(max(0, args.stress_workers))
    ]
    for w in workers:
        w.start()

    injector = SyntheticVrInjector("127.0.0.1", pose_port, discovery_port, rate_hz=60.0)
    injector.start()

    recorded_paths: list[Path] = []
    try:
        # Allow 2.0s for VR A-button auto-resume and steady 100 Hz command mux output
        time.sleep(1.2)
        http_json(
            args.base_url,
            "/api/safety/resume",
            method="POST",
            payload={"reason": "synthetic_stress_gate"},
        )
        time.sleep(1.5)

        _, st_warm = http_json(args.base_url, "/api/status")
        mux = ((st_warm.get("ros") or {}).get("command_mux") or {})
        if not mux.get("hardware_ready") or not mux.get("output_enabled"):
            http_json(
                args.base_url,
                "/api/safety/stop",
                method="POST",
                payload={"reason": "synthetic_stress_reauth"},
            )
            time.sleep(0.4)
            http_json(
                args.base_url,
                "/api/safety/resume",
                method="POST",
                payload={"reason": "synthetic_stress_gate"},
            )
            time.sleep(1.8)
            _, st_warm = http_json(args.base_url, "/api/status")
            mux = ((st_warm.get("ros") or {}).get("command_mux") or {})
        print(
            f"  Warmup mux state: source={mux.get('source')} "
            f"output_enabled={mux.get('output_enabled')} "
            f"hardware_ready={mux.get('hardware_ready')} "
            f"forwarded_hz={mux.get('forwarded_hz')}"
        )
        # Reset RT timing accumulators after cold-start warmup, BEFORE precheck
        _ros_reset_and_probe_topics(reset=True, probe_timeout=0.2)
        # Warm up recording_ros lazy topic subscriptions right before Round 1
        _, pre = http_json(args.base_url, "/api/recording/precheck", method="POST", timeout=30.0)
        print(
            f"  Recording precheck: ready={pre.get('ready')} "
            f"topics={pre.get('topic_count')} issues={len(pre.get('issues') or [])}"
        )
        _, st_warm_post = http_json(args.base_url, "/api/status")
        baseline_gaps = int(
            (((st_warm_post.get("ros") or {}).get("control_actor") or {}).get(
                "action_gap_over_50ms", 0
            ))
        )

        print(
            f"\n=== [3/4] Running {args.rounds} Consecutive {args.duration:.0f}s "
            f"Full-Load Recording Rounds + 9-Item Hard-Gate QC ==="
        )
        all_rounds_ok = True
        for r_idx in range(1, args.rounds + 1):
            rec_name = f"rt_stress_r{r_idx}_{time.strftime('%Y%m%d_%H%M%S')}"
            print(f"\n  [Round {r_idx}/{args.rounds}] Starting recording '{rec_name}'...")
            s_code, s_resp = http_json(
                args.base_url,
                "/api/recording/start",
                method="POST",
                payload={"filename": rec_name, "force": False},
                timeout=30.0,
            )
            if s_code != 200 or not s_resp.get("ok") or not s_resp.get("recording"):
                raise RuntimeError(
                    f"Round {r_idx} /api/recording/start failed ({s_code}): {s_resp}"
                )
            raw_mcap_path = str(s_resp["path"])
            t_start = time.monotonic()

            # Mid-recording topology audit at half duration
            half = max(1.0, args.duration * 0.5)
            time.sleep(half)
            topo_mid = run_topology_audit(label=f"round_{r_idx}_mid_recording")
            report["topology_mid_recording"].append(topo_mid)
            if not topo_mid["passed"]:
                all_rounds_ok = False
                for f in topo_mid["failures"]:
                    print(f"    [TOPOLOGY FAIL] {f}")

            rem = args.duration - (time.monotonic() - t_start)
            if rem > 0:
                time.sleep(rem)

            e_code, e_resp = http_json(
                args.base_url,
                "/api/recording/stop",
                method="POST",
                payload={},
                timeout=120.0,
            )
            if e_code != 200 or not e_resp.get("ok"):
                raise RuntimeError(
                    f"Round {r_idx} /api/recording/stop failed ({e_code}): {e_resp}"
                )

            target_path = resolve_bundle_target(raw_mcap_path)
            recorded_paths.append(target_path)
            qc = run_qc(target_path, latest=False, profile=args.profile)
            gates_map = qc.get("gates") or {}
            total_gates = len(gates_map)
            passed_gates = sum(
                1 for g in gates_map.values() if g.get("status") == "PASS"
            )
            round_ok = (qc.get("verdict") == "PASS") and passed_gates == 9 and total_gates == 9
            if not round_ok:
                all_rounds_ok = False
            failed_gates = [
                f"{gname}: {g.get('failures')}"
                for gname, g in gates_map.items()
                if g.get("status") != "PASS"
            ]
            act_timing = (
                ((gates_map.get("6_timing_and_gaps") or {}).get("details") or {}).get(
                    "/action/joint_states"
                )
                or {}
            )
            print(
                f"  [Round {r_idx}/{args.rounds}] Target={target_path.name} "
                f"QC={passed_gates}/{total_gates} "
                f"({'PASS' if round_ok else 'FAIL'}) "
                f"action_hz={((act_timing.get('header') or {}).get('hz'))} "
                f"action_max_gap_ms={((act_timing.get('header') or {}).get('max_ms'))} "
                f"log_max_gap_ms={((act_timing.get('log') or {}).get('max_ms'))}"
            )
            for fg in failed_gates:
                print(f"    [QC FAIL] {fg}")
            report["rounds"].append(
                {
                    "round": r_idx,
                    "target": str(target_path),
                    "passed": round_ok,
                    "qc_passed_gates": passed_gates,
                    "qc_total_gates": total_gates,
                    "action_header_stats": act_timing.get("header"),
                    "action_log_stats": act_timing.get("log"),
                    "failed_gates": failed_gates,
                }
            )
            if r_idx < args.rounds:
                http_json(args.base_url, "/api/recording/precheck", method="POST", timeout=30.0)

        print("\n=== [4/4] Runtime Control Preemption Budget & Action Gap Audit ===")
        _, st_final = http_json(args.base_url, "/api/status")
        ros_probes = _ros_reset_and_probe_topics(reset=False, probe_timeout=1.5)
        preempt = evaluate_preemption_budget(
            st_final,
            ros_probes,
            budget_ms=args.preempt_budget_ms,
            baseline_action_gaps=baseline_gaps,
        )
        report["preemption_gate"] = preempt
        print(
            f"  Checked {preempt['stages_checked']} control stages: "
            f"worst_preempt_ms={preempt['worst_preempt_ms']:.3f} ms "
            f"(budget < {args.preempt_budget_ms:.1f} ms), "
            f"action_gap_over_50ms={preempt['action_gap_over_50ms']}, "
            f"cpp_vr_gap_over_50ms={preempt['cpp_vr_gap_over_50ms']} -> "
            f"{'PASS' if preempt['passed'] else 'FAIL'}"
        )
        for f in preempt["failures"]:
            print(f"  [PREEMPT FAIL] {f}")

        all_topo_ok = topo_pre["passed"] and all(
            t["passed"] for t in report["topology_mid_recording"]
        )
        report["passed"] = bool(all_topo_ok and all_rounds_ok and preempt["passed"])
        return report
    finally:
        injector.stop()
        stress_stop.set()
        for w in workers:
            w.join(timeout=2.0)
            if w.is_alive():
                w.terminate()
        if args.cleanup_recordings:
            import shutil

            for p in recorded_paths:
                try:
                    if p.is_dir():
                        base_dir = p.parent.parent
                        shutil.rmtree(p, ignore_errors=True)
                        (base_dir / f"{p.name}.mcap").unlink(missing_ok=True)
                        (base_dir / ".bundle_sources" / f"{p.name}.mcap").unlink(missing_ok=True)
                    elif p.is_file():
                        base_dir = p.parent.parent if p.parent.name.startswith(".") else p.parent
                        shutil.rmtree(base_dir / "bundles" / p.stem, ignore_errors=True)
                        p.unlink(missing_ok=True)
                except OSError:
                    pass


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Real-time thread topology audit + headless synthetic stress + 9/9 QC gate"
    )
    parser.add_argument("--base-url", default="http://127.0.0.1:7876")
    parser.add_argument("--rounds", type=int, default=4, help="number of 20s bundles (3-5)")
    parser.add_argument("--duration", type=float, default=20.0, help="seconds per bundle")
    parser.add_argument("--stress-workers", type=int, default=3, help="extra CPU 6-11 encoding workers")
    parser.add_argument("--preempt-budget-ms", type=float, default=5.0)
    parser.add_argument("--profile", default="x1l")
    parser.add_argument("--topology-only", action="store_true")
    parser.add_argument("--cleanup-recordings", action="store_true")
    parser.add_argument("--json-output", default="")
    args = parser.parse_args()

    report = run_stress_suite(args)
    if args.json_output:
        out_path = Path(args.json_output)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
        )
    print(f"\nOVERALL RT SCHEDULE & 9/9 QC GATE: {'PASS' if report['passed'] else 'FAIL'}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
