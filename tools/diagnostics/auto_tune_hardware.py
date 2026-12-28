#!/usr/bin/env python3
"""Lightweight hardware topology detector, video encoder probe, and local override planner.

Reads physical cores, SMT/Hyper-Threading siblings, heterogeneous P/E core frequencies,
and available hardware H.264 encoders. By default outputs read-only recommendations;
optionally writes an untracked local override file (default: runtime/cpu_topology.local.env)
and refuses to overwrite Git-tracked templates.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from fractions import Fraction
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
_DEPS_DIR = Path(os.environ.get("HC_TELEOP_DEPS_DIR") or (REPO_ROOT / ".deps"))
if _DEPS_DIR.is_dir() and str(_DEPS_DIR) not in sys.path:
    sys.path.insert(0, str(_DEPS_DIR))
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools.runtime.cpu_topology import detect_ethercat_master, format_cpu_set, parse_cpu_list


@dataclass(frozen=True)
class LogicalCpuInfo:
    cpu_id: int
    package_id: int
    core_id: int
    siblings: tuple[int, ...]
    is_primary_thread: bool
    max_freq_khz: int
    tier: str  # "P" or "E"
    capacity_score: int = 0
    capacity_source: str = "none"


def _read_int(path: Path, default: int = 0) -> int:
    try:
        return int(path.read_text(encoding="utf-8", errors="replace").strip())
    except (OSError, ValueError):
        return default


def detect_cpu_topology(
    sys_cpu_root: Path | str = Path("/sys/devices/system/cpu"),
    *,
    allowed_cpus: set[int] | None = None,
) -> dict[str, Any]:
    """Inspect Linux sysfs CPU topology for physical cores, SMT siblings, and P/E tiers."""
    root = Path(sys_cpu_root)
    online: set[int] = set()
    online_file = root / "online"
    if online_file.is_file():
        try:
            online = parse_cpu_list(online_file.read_text(encoding="utf-8").strip())
        except (OSError, ValueError):
            online = set()
    if not online and root.is_dir():
        for entry in root.iterdir():
            if entry.is_dir() and entry.name.startswith("cpu") and entry.name[3:].isdigit():
                online.add(int(entry.name[3:]))
    if not online:
        count = os.cpu_count() or 1
        online = set(range(count))
    if allowed_cpus:
        intersected = online & set(allowed_cpus)
        if intersected:
            online = intersected

    raw_records: list[dict[str, Any]] = []
    for cpu_id in sorted(online):
        cdir = root / f"cpu{cpu_id}"
        pkg = _read_int(cdir / "topology" / "physical_package_id", 0)
        core = _read_int(cdir / "topology" / "core_id", cpu_id)
        sib_path = cdir / "topology" / "thread_siblings_list"
        siblings_set = {cpu_id}
        if sib_path.is_file():
            try:
                parsed_sibs = parse_cpu_list(sib_path.read_text(encoding="utf-8").strip())
                if parsed_sibs:
                    siblings_set = (parsed_sibs & online) or {cpu_id}
            except (OSError, ValueError):
                pass
        siblings = tuple(sorted(siblings_set))
        raw_records.append(
            {
                "cpu_id": cpu_id,
                "package_id": pkg,
                "core_id": core,
                "siblings": siblings,
                "cpufreq_khz": _read_int(cdir / "cpufreq" / "cpuinfo_max_freq", 0),
                "cppc_perf": _read_int(cdir / "acpi_cppc" / "highest_perf", 0),
                "cpu_capacity": _read_int(cdir / "cpu_capacity", 0),
            }
        )

    # Choose one homogeneous capacity metric across all online CPUs so different units
    # (kHz vs CPPC perf vs normalized 1024 capacity) are never compared against each other.
    # Prefer kernel architectural cpu_capacity when it differentiates heterogeneous cores
    # (essential for ARM big.LITTLE where IPC differs much more than max frequency).
    capacity_source = "none"
    metric_key = ""
    if raw_records and all(r["cpu_capacity"] > 0 for r in raw_records):
        cap_vals = {r["cpu_capacity"] for r in raw_records}
        if len(cap_vals) >= 2:
            capacity_source = "cpu_capacity"
            metric_key = "cpu_capacity"
    if not metric_key:
        for key, label in (
            ("cpufreq_khz", "cpufreq"),
            ("cppc_perf", "acpi_cppc"),
            ("cpu_capacity", "cpu_capacity"),
        ):
            if raw_records and all(r[key] > 0 for r in raw_records):
                capacity_source = label
                metric_key = key
                break

    scores = [r[metric_key] for r in raw_records if metric_key and r[metric_key] > 0]
    unique_scores = sorted(set(scores))
    max_score = unique_scores[-1] if unique_scores else 0
    min_score = unique_scores[0] if unique_scores else 0
    p_cutoff = 0
    heterogeneous = False
    if len(unique_scores) >= 2 and min_score > 0:
        # Walk DOWN from the top tier and pick the HIGHEST significant gap (>= 18%) so
        # 3-tier Core Ultra (P + E + LP-E, where E/LP-E > P/E) still separates true P-cores
        # from E/LP-E, while preserving 10-16% Intel Turbo Boost Max favored P-cores in P.
        top_gap_cutoff = 0
        for idx in range(len(unique_scores) - 2, -1, -1):
            gap_ratio = unique_scores[idx + 1] / max(1, unique_scores[idx])
            if gap_ratio >= 1.18:
                top_gap_cutoff = unique_scores[idx + 1]
                break
        if top_gap_cutoff > 0:
            heterogeneous = True
            p_cutoff = top_gap_cutoff
        elif (max_score / max(1, min_score)) >= 1.22:
            heterogeneous = True
            p_cutoff = int(max_score * 0.85)

    logical: list[LogicalCpuInfo] = []
    physical_keys: set[tuple[int, int]] = set()
    smt_detected = False
    for rec in raw_records:
        sibs = rec["siblings"]
        if len(sibs) > 1:
            smt_detected = True
        physical_keys.add((rec["package_id"], sibs[0]))
        score = rec[metric_key] if metric_key else 0
        tier = "P" if (not heterogeneous or score >= p_cutoff) else "E"
        logical.append(
            LogicalCpuInfo(
                cpu_id=rec["cpu_id"],
                package_id=rec["package_id"],
                core_id=rec["core_id"],
                siblings=sibs,
                is_primary_thread=(rec["cpu_id"] == sibs[0]),
                max_freq_khz=rec["cpufreq_khz"],
                tier=tier,
                capacity_score=score,
                capacity_source=capacity_source,
            )
        )

    p_cpus = [c.cpu_id for c in logical if c.tier == "P"]
    e_cpus = [c.cpu_id for c in logical if c.tier == "E"]
    return {
        "logical_count": len(logical),
        "physical_count": len(physical_keys),
        "smt_enabled": smt_detected,
        "heterogeneous": heterogeneous,
        "p_cores": p_cpus,
        "e_cores": e_cpus,
        "cpus": [asdict(c) for c in logical],
    }


def _probe_pyav_encoder(codec_name: str) -> bool:
    """Verify a PyAV H.264 encoder can actually open and encode one tiny frame."""
    ctx = None
    try:
        import av
        import numpy as np

        ctx = av.CodecContext.create(codec_name, "w")
        # 256x256 clears NVIDIA NVENC minimum hardware dimensions (~145x49).
        ctx.width = 256
        ctx.height = 256
        ctx.pix_fmt = "yuv420p"
        ctx.time_base = Fraction(1, 30)
        ctx.bit_rate = 500_000
        ctx.open()
        frame = av.VideoFrame.from_ndarray(np.zeros((256, 256, 3), dtype=np.uint8), format="rgb24")
        frame = frame.reformat(format="yuv420p")
        frame.pts = 0
        ctx.encode(frame)
        ctx.encode(None)
        return True
    except Exception:
        return False
    finally:
        if ctx is not None and hasattr(ctx, "close"):
            try:
                ctx.close()
            except Exception:
                pass


def detect_video_encoders(*, smoke_test: bool = True) -> dict[str, Any]:
    """Detect usable hardware/software H.264 encoders for camera projection and export."""
    is_jetson = False
    jetson_encoders: list[str] = []
    try:
        from middleware.core.media.jetson_h264 import jetson_platform

        jinfo = jetson_platform()
        is_jetson = bool(jinfo.get("is_jetson"))
        jetson_encoders = list(jinfo.get("encoder_devices") or [])
    except Exception:
        pass

    has_nvidia_dev = any(Path("/dev").glob("nvidia[0-9]*")) if Path("/dev").is_dir() else False
    render_nodes = sorted(str(p) for p in Path("/dev/dri").glob("renderD*")) if Path("/dev/dri").is_dir() else []

    ffmpeg_encoders: set[str] = set()
    ffmpeg_bin = shutil.which("ffmpeg")
    if ffmpeg_bin:
        try:
            res = subprocess.run(
                [ffmpeg_bin, "-hide_banner", "-encoders"],
                capture_output=True,
                text=True,
                timeout=3.0,
                check=False,
            )
            for name in ("h264_nvenc", "h264_vaapi", "h264_qsv", "h264_rkmpp", "libx264"):
                if name in (res.stdout or ""):
                    ffmpeg_encoders.add(name)
        except Exception:
            pass

    nvenc_usable = False
    libx264_usable = False
    if smoke_test:
        if has_nvidia_dev:
            nvenc_usable = _probe_pyav_encoder("h264_nvenc")
        libx264_usable = _probe_pyav_encoder("libx264")
    else:
        nvenc_usable = has_nvidia_dev and ("h264_nvenc" in ffmpeg_encoders)
        libx264_usable = "libx264" in ffmpeg_encoders

    jetson_usable = is_jetson and bool(jetson_encoders)
    if jetson_usable:
        recommended_backend = "jetson"
    elif nvenc_usable:
        recommended_backend = "nvenc"
    else:
        recommended_backend = "x264"

    host_accel_hints: list[str] = []
    if render_nodes and ("h264_vaapi" in ffmpeg_encoders or "h264_qsv" in ffmpeg_encoders):
        host_accel_hints.append(
            f"检测到 DRI 渲染节点 {', '.join(render_nodes)} 且 ffmpeg 支持 VAAPI/QSV（离线转码可用，WebRTC 当前使用 {recommended_backend}）"
        )

    return {
        "recommended_camera_backend": recommended_backend,
        "jetson_usable": jetson_usable,
        "nvenc_usable": nvenc_usable,
        "libx264_usable": libx264_usable,
        "vaapi_or_qsv_present": bool(render_nodes and ({"h264_vaapi", "h264_qsv"} & ffmpeg_encoders)),
        "dri_render_nodes": render_nodes,
        "ffmpeg_h264_encoders": sorted(ffmpeg_encoders),
        "notes": host_accel_hints,
    }


def plan_resource_allocation(
    topology: dict[str, Any],
    *,
    has_ethercat: bool = False,
) -> dict[str, Any]:
    """Plan grouped CPU pools (system, realtime, support, dataset, media/recording) from hardware topology."""
    cpus_raw = topology.get("cpus") or []
    logical_count = int(topology.get("logical_count") or len(cpus_raw) or 1)
    by_id = {int(c["cpu_id"]): c for c in cpus_raw}
    all_ids = sorted(by_id) if by_id else list(range(logical_count))

    if logical_count < 6:
        only = set(all_ids)
        c0 = all_ids[0]
        return {
            "mode": "minimal_shared",
            "warning": f"逻辑核心仅 {logical_count} 个，不足以做实时独占隔离，建议至少 8 线程以上工控机",
            "notes": [f"逻辑核心仅 {logical_count} 个，保持 HC_TOPOLOGY_MIN_CORES=12 使用共享调度而非独占绑核"],
            "env": {
                "HC_TOPOLOGY_MIN_CORES": "12",
                **({"HC_FENCE_DAEMON_CPU": str(c0)} if c0 != 0 else {}),
                "HC_V23_CPU": "off",
                "HC_CONTROL_CPU": "off",
                "HC_STD_MARVIN_RT_CPU": str(c0),
                "HC_STD_RT_EXCLUSIVE_CPUS": format_cpu_set({c0}),
                "HC_STD_SUPPORT_CPUS": format_cpu_set(only),
                "HC_X1L_ECAT_CPU": str(c0),
                "HC_X1L_MARVIN_RT_CPU": str(c0),
                "HC_X1L_RT_EXCLUSIVE_CPUS": format_cpu_set({c0}),
                "HC_X1L_SUPPORT_CPUS": format_cpu_set(only),
                "HC_DATASET_CPUS": format_cpu_set(only),
                "HC_MEDIA_CPUS": format_cpu_set(only),
                "HC_RECORDING_CPUS": format_cpu_set(only),
                "HC_SAFE_SYSTEM_CPUS": format_cpu_set(only),
            },
        }

    # Group physical cores: prefer P-cores with higher max_freq_khz for RT, excluding CPU 0's physical core.
    sys_cpu = all_ids[0]
    sys_sibs = set(by_id[sys_cpu]["siblings"]) if sys_cpu in by_id and logical_count >= 8 else {sys_cpu}

    primary_candidates = [
        c
        for c in cpus_raw
        if c["is_primary_thread"] and int(c["cpu_id"]) not in sys_sibs
    ]
    if len(primary_candidates) < 3:
        primary_candidates = [c for c in cpus_raw if int(c["cpu_id"]) != sys_cpu]

    # Sort RT candidates: P-core first, higher capacity/freq first, lower cpu_id first (deterministic).
    rt_sorted = sorted(
        primary_candidates,
        key=lambda c: (
            0 if c["tier"] == "P" else 1,
            -int(c.get("capacity_score") or c.get("max_freq_khz") or 0),
            int(c["cpu_id"]),
        ),
    )

    # Standard (non-EtherCAT) needs 3 RT physical cores: marvin, v23, control.
    # EtherCAT (X1L / waist master) prefers CPU 1 only when CPU 1 is an independent physical P-core
    # (not an SMT sibling of CPU 0's system/IRQ core and not an E-core on big.LITTLE SoCs).
    plan_notes: list[str] = []
    if (
        1 in by_id
        and 1 != sys_cpu
        and 1 not in sys_sibs
        and by_id[1].get("tier", "P") == "P"
        and bool(by_id[1].get("is_primary_thread", True))
    ):
        ecat_cpu = 1
    else:
        ecat_cpu = int(rt_sorted[0]["cpu_id"])
        if 1 in sys_sibs:
            plan_notes.append(
                f"逻辑核 1 与系统核 {sys_cpu} 共用同一物理核（超线程兄弟），X1L EtherCAT 独占池已自动避开核 1 并改选独立物理核 {ecat_cpu}"
            )
        elif 1 in by_id and by_id[1].get("tier", "P") != "P":
            plan_notes.append(
                f"逻辑核 1 为能效核（E-core），X1L EtherCAT 独占池已改选性能核 {ecat_cpu}"
            )
        elif 1 in by_id and not bool(by_id[1].get("is_primary_thread", True)):
            plan_notes.append(
                f"逻辑核 1 非物理核主超线程，X1L EtherCAT 独占池已改选独立主线程核 {ecat_cpu}"
            )
    non_ecat_rt = [c for c in rt_sorted if int(c["cpu_id"]) != ecat_cpu]

    std_picks = [int(c["cpu_id"]) for c in rt_sorted[:3]]
    while len(std_picks) < 3:
        std_picks.append(all_ids[min(len(std_picks), len(all_ids) - 1)])
    std_marvin, v23_cpu, ctrl_cpu = std_picks[0], std_picks[1], std_picks[2]

    # Keep v23_cpu and ctrl_cpu consistent across STD and X1L modes when possible, while
    # ensuring STD gets 3 distinct cores and X1L gets 4 distinct physical cores when available
    # (even on Intel Turbo Boost CPUs where preferred cores reorder rt_sorted ahead of CPU 1).
    x1l_non_ecat_picks = [int(c["cpu_id"]) for c in non_ecat_rt[:3]]
    if ecat_cpu in {std_marvin, v23_cpu, ctrl_cpu} and len(x1l_non_ecat_picks) >= 3:
        if v23_cpu == ecat_cpu or ctrl_cpu == ecat_cpu:
            kept = [cid for cid in (v23_cpu, ctrl_cpu) if cid != ecat_cpu]
            preferred_fill = [cid for cid in x1l_non_ecat_picks if cid not in kept and cid != std_marvin]
            fallback_fill = [cid for cid in x1l_non_ecat_picks if cid not in kept and cid not in preferred_fill]
            fill = preferred_fill + fallback_fill
            if v23_cpu == ecat_cpu and fill:
                v23_cpu = fill.pop(0)
            if ctrl_cpu == ecat_cpu and fill:
                ctrl_cpu = fill.pop(0)
            if std_marvin in {v23_cpu, ctrl_cpu}:
                std_repl = [int(c["cpu_id"]) for c in rt_sorted if int(c["cpu_id"]) not in {v23_cpu, ctrl_cpu}]
                if std_repl:
                    std_marvin = std_repl[0]
            x1l_rem = [cid for cid in x1l_non_ecat_picks if cid not in {v23_cpu, ctrl_cpu}]
            x1l_marvin = x1l_rem[0] if x1l_rem else x1l_non_ecat_picks[0]
        else:
            fill = [cid for cid in x1l_non_ecat_picks if cid not in {v23_cpu, ctrl_cpu}]
            x1l_marvin = fill[0] if fill else std_marvin
    else:
        x1l_pool = [
            int(c["cpu_id"])
            for c in non_ecat_rt
            if int(c["cpu_id"]) == std_marvin and std_marvin not in {v23_cpu, ctrl_cpu}
        ] + [
            int(c["cpu_id"])
            for c in non_ecat_rt
            if int(c["cpu_id"]) not in {v23_cpu, ctrl_cpu, std_marvin}
        ]
        if v23_cpu == ecat_cpu and x1l_pool:
            v23_cpu = x1l_pool.pop(0)
        if ctrl_cpu == ecat_cpu and x1l_pool:
            ctrl_cpu = x1l_pool.pop(0)
        if std_marvin in {v23_cpu, ctrl_cpu}:
            std_repl = [int(c["cpu_id"]) for c in rt_sorted if int(c["cpu_id"]) not in {v23_cpu, ctrl_cpu}]
            if std_repl:
                std_marvin = std_repl[0]
        x1l_marvin = x1l_pool[0] if x1l_pool else std_marvin

    if x1l_marvin in {ecat_cpu, v23_cpu, ctrl_cpu}:
        ecat_sibs = set(by_id[ecat_cpu]["siblings"]) if ecat_cpu in by_id else {ecat_cpu}
        smt_fallbacks = [
            cid for cid in all_ids if cid not in (sys_sibs | {ecat_cpu, v23_cpu, ctrl_cpu})
        ]
        non_ecat_smt = [cid for cid in smt_fallbacks if cid not in ecat_sibs]
        chosen_pool = non_ecat_smt or smt_fallbacks
        if chosen_pool:
            x1l_marvin = chosen_pool[0]
            plan_notes.append(
                "Only 3 non-system physical cores detected; X1L EtherCAT mode shares a physical core via SMT sibling for Marvin RT (6+ physical cores recommended for X1L)."
            )
        else:
            plan_notes.append(
                "Insufficient CPU threads for isolated X1L EtherCAT + Marvin RT cores; X1L RT roles share cores (6+ physical cores recommended)."
            )

    std_rt_set = {std_marvin, v23_cpu, ctrl_cpu}
    x1l_rt_set = {ecat_cpu, x1l_marvin, v23_cpu, ctrl_cpu}
    active_rt_set = x1l_rt_set if has_ethercat else std_rt_set

    def _expand_smt(cpu_ids: set[int]) -> set[int]:
        if logical_count < 8:
            return set(cpu_ids)
        expanded: set[int] = set()
        for cid in cpu_ids:
            expanded.update(by_id[cid]["siblings"] if cid in by_id else (cid,))
        return expanded

    std_rt_reserved = _expand_smt(std_rt_set)
    x1l_rt_reserved = _expand_smt(x1l_rt_set)
    all_rt_reserved = std_rt_reserved | x1l_rt_reserved

    def _split_remaining(rt_reserved: set[int]) -> tuple[set[int], set[int], set[int]]:
        rem = [cid for cid in all_ids if cid not in (sys_sibs | rt_reserved)]
        if not rem:
            rem = [cid for cid in all_ids if cid not in rt_reserved] or [sys_cpu]
        # Group remaining logical CPUs by physical core so SMT sibling threads stay in the
        # same pool and heavy media/recording never shares a physical core with dataset/support.
        phys_map: dict[tuple[int, int], list[int]] = {}
        for cid in rem:
            info = by_id.get(cid)
            if info:
                pkey = (int(info.get("package_id", 0)), int((info.get("siblings") or (cid,))[0]))
            else:
                pkey = (0, cid)
            phys_map.setdefault(pkey, []).append(cid)
        phys_groups = [sorted(g) for g in phys_map.values()]
        phys_groups.sort(
            key=lambda g: (
                0 if by_id.get(g[0], {}).get("tier", "P") == "P" else 1,
                g[0],
            )
        )
        if len(phys_groups) >= 6:
            support = {c for g in phys_groups[:2] for c in g}
            dataset = set(phys_groups[2])
            media = {c for g in phys_groups[3:] for c in g}
        elif len(phys_groups) >= 3:
            support = set(phys_groups[0])
            dataset = set(phys_groups[1])
            media = {c for g in phys_groups[2:] for c in g}
        elif len(phys_groups) == 2:
            support = set(phys_groups[0])
            dataset = set(phys_groups[0])
            # Keep media on the second physical core; if non-SMT (1 thread), include sys_sibs for headroom.
            second = set(phys_groups[1])
            media = second if len(second) >= 2 else ((set(rem) | sys_sibs) - rt_reserved)
        else:
            support = set(rem)
            dataset = set(rem)
            media = (set(rem) | sys_sibs) - rt_reserved
        return support, dataset, media

    # Carve shared dataset & media pools outside the union of STD and X1L RT cores so one
    # local override file remains collision-free even if EtherCAT starts/stops later.
    x1l_support, dataset_pool, media_pool = _split_remaining(all_rt_reserved)
    if bool(x1l_support & dataset_pool) or len(media_pool) <= 1:
        plan_notes.append(
            "Non-RT CPU pool is tight; support and dataset roles share cores and media pool is limited to remaining threads (8+ physical cores recommended for concurrent X1L control and heavy transcoding)."
        )
    freed_non_ecat = x1l_rt_reserved - std_rt_reserved
    std_support = (freed_non_ecat | x1l_support) - std_rt_reserved
    if not std_support:
        std_support = set(x1l_support)
    safe_system = (sys_sibs | media_pool) - all_rt_reserved
    if not safe_system:
        safe_system = {sys_cpu}

    rec_cores = max(1, len(media_pool))
    rgb_threads = min(4, max(1, rec_cores // 2))
    depth_threads = min(2, max(1, rec_cores // 4))

    physical_count = int(
        topology.get("physical_count")
        or len(
            {
                (int(c.get("package_id", 0)), (c.get("siblings") or (c["cpu_id"],))[0])
                for c in cpus_raw
            }
        )
        or logical_count
    )
    rem_non_rt = [cid for cid in all_ids if cid not in (sys_sibs | all_rt_reserved)]
    hard_partition_viable = (
        logical_count >= 8
        and physical_count >= 6
        and len(rem_non_rt) >= 2
    )
    min_cores_out = str(min(12, logical_count)) if hard_partition_viable else str(max(12, logical_count + 1))
    v23_cpu_out = str(v23_cpu) if hard_partition_viable else "off"
    ctrl_cpu_out = str(ctrl_cpu) if hard_partition_viable else "off"
    if not hard_partition_viable:
        if logical_count < 8:
            plan_notes.append(
                f"逻辑核心为 {logical_count} 个（少于 8），保持 HC_TOPOLOGY_MIN_CORES={min_cores_out} 以默认使用共享调度"
            )
        else:
            plan_notes.append(
                f"物理核心 {physical_count} 个、非实时剩余线程 {len(rem_non_rt)} 个（硬分区需 >=6 物理核且 >=2 非实时剩余线程），保持 HC_TOPOLOGY_MIN_CORES={min_cores_out} 与 HC_V23_CPU/HC_CONTROL_CPU=off 以使用共享调度"
            )
    env_map = {
        "HC_TOPOLOGY_MIN_CORES": min_cores_out,
        **({"HC_FENCE_DAEMON_CPU": str(sys_cpu)} if sys_cpu != 0 else {}),
        "HC_V23_CPU": v23_cpu_out,
        "HC_CONTROL_CPU": ctrl_cpu_out,
        "HC_STD_MARVIN_RT_CPU": str(std_marvin),
        "HC_STD_RT_EXCLUSIVE_CPUS": format_cpu_set(std_rt_reserved),
        "HC_STD_SUPPORT_CPUS": format_cpu_set(std_support),
        "HC_X1L_ECAT_CPU": str(ecat_cpu),
        "HC_X1L_MARVIN_RT_CPU": str(x1l_marvin),
        "HC_X1L_RT_EXCLUSIVE_CPUS": format_cpu_set(x1l_rt_reserved),
        "HC_X1L_SUPPORT_CPUS": format_cpu_set(x1l_support),
        "HC_DATASET_CPUS": format_cpu_set(dataset_pool),
        "HC_MEDIA_CPUS": format_cpu_set(media_pool),
        "HC_RECORDING_CPUS": format_cpu_set(media_pool),
        "HC_SAFE_SYSTEM_CPUS": format_cpu_set(safe_system),
    }

    return {
        "mode": "heterogeneous_pooled" if topology.get("heterogeneous") else "symmetric_pooled",
        "has_ethercat": has_ethercat,
        "active_rt_cpus": sorted(active_rt_set),
        "media_pool_count": len(media_pool),
        "recommended_encode_threads": {"rgb": rgb_threads, "depth": depth_threads},
        "notes": plan_notes,
        "env": env_map,
    }


def run_micro_benchmark(
    *, duration_sec: float = 1.2, work_dir: Path | None = None
) -> dict[str, Any]:
    """Run safe offline timer-jitter, synthetic H.264 encode, and disk fsync micro-benchmarks."""
    period = 0.01  # 100 Hz control rate reference
    iters = max(20, int(float(duration_sec) / period))
    jitters_ms: list[float] = []
    next_deadline = time.monotonic() + period
    for _ in range(iters):
        now = time.monotonic()
        sleep_s = next_deadline - now
        if sleep_s > 0:
            time.sleep(sleep_s)
        actual = time.monotonic()
        jitters_ms.append(max(0.0, (actual - next_deadline) * 1000.0))
        next_deadline += period
    jitters_sorted = sorted(jitters_ms)
    p95_idx = min(len(jitters_sorted) - 1, int(len(jitters_sorted) * 0.95))
    p99_idx = min(len(jitters_sorted) - 1, int(len(jitters_sorted) * 0.99))

    encode_bench: dict[str, Any] = {"available": False}
    bench_ctx = None
    try:
        import av
        import numpy as np

        bench_ctx = av.CodecContext.create("libx264", "w")
        bench_ctx.width = 640
        bench_ctx.height = 480
        bench_ctx.pix_fmt = "yuv420p"
        bench_ctx.time_base = Fraction(1, 30)
        bench_ctx.bit_rate = 1_500_000
        bench_ctx.options = {"preset": "ultrafast", "tune": "zerolatency"}
        bench_ctx.thread_count = 2
        bench_ctx.open()
        raw = np.zeros((480, 640, 3), dtype=np.uint8)
        raw[::4, ::4] = (80, 160, 220)
        frame = av.VideoFrame.from_ndarray(raw, format="rgb24").reformat(format="yuv420p")
        frame_times: list[float] = []
        for pts in range(20):
            frame.pts = pts
            t0 = time.monotonic_ns()
            bench_ctx.encode(frame)
            frame_times.append((time.monotonic_ns() - t0) / 1e6)
        bench_ctx.encode(None)
        avg_enc = sum(frame_times) / len(frame_times)
        encode_bench = {
            "available": True,
            "codec": "libx264",
            "avg_frame_ms": round(avg_enc, 2),
            "max_frame_ms": round(max(frame_times), 2),
            "est_fps_capacity": round(1000.0 / max(0.05, avg_enc), 1),
        }
    except Exception:
        pass
    finally:
        if bench_ctx is not None and hasattr(bench_ctx, "close"):
            try:
                bench_ctx.close()
            except Exception:
                pass

    target_dir = work_dir if work_dir is not None else Path(tempfile.gettempdir())
    target_dir.mkdir(parents=True, exist_ok=True)
    chunk = b"\x5a" * (1024 * 1024)  # 1 MiB
    chunks = 16
    chunk_lat_ms: list[float] = []
    t_start = time.monotonic_ns()
    with tempfile.NamedTemporaryFile(dir=target_dir, prefix=".hc_bench_", delete=True) as tmp:
        for _ in range(chunks):
            c0 = time.monotonic_ns()
            tmp.write(chunk)
            tmp.flush()
            os.fsync(tmp.fileno())
            chunk_lat_ms.append((time.monotonic_ns() - c0) / 1e6)
    elapsed_s = max(1e-6, (time.monotonic_ns() - t_start) / 1e9)
    disk_bench = {
        "throughput_mb_s": round(chunks / elapsed_s, 1),
        "max_fsync_1mb_ms": round(max(chunk_lat_ms), 2),
    }

    return {
        "timer_100hz_jitter_ms": {
            "avg": round(sum(jitters_ms) / len(jitters_ms), 3),
            "p95": round(jitters_sorted[p95_idx], 3),
            "p99": round(jitters_sorted[p99_idx], 3),
            "max": round(jitters_sorted[-1], 3),
        },
        "libx264_640x480": encode_bench,
        "disk_sync_write": disk_bench,
    }


def render_topology_env_text(plan: dict[str, Any], topology: dict[str, Any]) -> str:
    """Render an env override snippet compatible with tools/runtime/cpu_topology.env."""
    lines = [
        "# Generated by tools/diagnostics/auto_tune_hardware.py (local override, untracked by Git)",
        f"# Detected: logical={topology.get('logical_count')} physical={topology.get('physical_count')} "
        f"smt={topology.get('smt_enabled')} heterogeneous={topology.get('heterogeneous')}",
    ]
    for key, val in (plan.get("env") or {}).items():
        lines.append(f'{key}="{val}"')
    return "\n".join(lines) + "\n"


def _is_protected_template(target: Path, repo_root: Path) -> bool:
    try:
        rel = target.resolve().relative_to(repo_root.resolve())
    except ValueError:
        return False
    rel_posix = rel.as_posix()
    if rel_posix.startswith("runtime/"):
        return False
    protected_prefixes = (
        "tools/runtime/cpu_topology.env",
        "middleware/config.yaml",
        "adapters/robots/",
    )
    return any(rel_posix == p or rel_posix.startswith(p) for p in protected_prefixes)


def write_local_override(
    content: str,
    output_path: Path | None = None,
    *,
    repo_root: Path = REPO_ROOT,
) -> Path:
    """Write topology env override to an untracked local file, refusing Git templates."""
    dest = Path(output_path) if output_path is not None else (repo_root / "runtime" / "cpu_topology.local.env")
    if _is_protected_template(dest, repo_root):
        raise ValueError(f"Refusing to overwrite Git-tracked template: {dest}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".tmp")
    tmp.write_text(content, encoding="utf-8")
    os.replace(tmp, dest)
    return dest


def format_human_report(report: dict[str, Any]) -> str:
    topo = report["topology"]
    enc = report["encoders"]
    plan = report["plan"]
    lines = [
        "=== HC 硬件拓扑与编码器自动探测报告 ===",
        f"CPU 拓扑: {topo['logical_count']} 逻辑核 / {topo['physical_count']} 物理核 | "
        f"超线程={'开启' if topo['smt_enabled'] else '关闭'} | "
        f"大小核={'是 (P=' + format_cpu_set(set(topo['p_cores'])) + ', E=' + format_cpu_set(set(topo['e_cores'])) + ')' if topo['heterogeneous'] else '否 (对称核)'}",
        f"EtherCAT 主站: {'已检测到' if plan.get('has_ethercat') else '未检测到'}",
        f"推荐相机编码后端: camera.encoder_backend = {enc['recommended_camera_backend']} "
        f"(Jetson={enc['jetson_usable']}, NVENC={enc['nvenc_usable']}, libx264={enc['libx264_usable']})",
    ]
    for note in enc.get("notes") or ():
        lines.append(f"硬件加速提示: {note}")
    for note in plan.get("notes") or ():
        lines.append(f"拓扑规划提示: {note}")
    if plan.get("warning"):
        lines.append(f"告警: {plan['warning']}")
    if "benchmark" in report:
        b = report["benchmark"]
        j = b["timer_100hz_jitter_ms"]
        lines.append(
            f"100Hz 调度抖动: avg={j['avg']} ms | P95={j['p95']} ms | P99={j['p99']} ms | max={j['max']} ms"
        )
        if b["libx264_640x480"].get("available"):
            eb = b["libx264_640x480"]
            lines.append(f"640x480 软编基准: avg={eb['avg_frame_ms']} ms/帧 (~{eb['est_fps_capacity']} FPS)")
        db = b["disk_sync_write"]
        lines.append(f"磁盘同步写基准: {db['throughput_mb_s']} MB/s (1MB fsync 峰值 {db['max_fsync_1mb_ms']} ms)")
    lines.append("\n--- 推荐本地拓扑配置 (可写入 runtime/cpu_topology.local.env) ---")
    lines.append(report["recommended_env"].rstrip())
    if report.get("written_to"):
        lines.append(f"\n已写入本地覆盖文件: {report['written_to']} (未修改任何 Git 模板)")
    else:
        lines.append("\n当前为只读建议模式；如需生成本地覆盖文件，请加参数 --write-local")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="HC hardware topology & encoder auto-tune advisor")
    parser.add_argument("--benchmark", action="store_true", help="Run safe offline timer/encode/disk micro-benchmark")
    parser.add_argument("--benchmark-sec", type=float, default=1.2, help="Timer jitter benchmark duration in seconds")
    parser.add_argument("--no-encoder-smoke", action="store_true", help="Skip 1-frame PyAV encoder smoke test")
    parser.add_argument("--json", action="store_true", help="Print machine-readable JSON report")
    parser.add_argument(
        "--write-local",
        nargs="?",
        const=str(REPO_ROOT / "runtime" / "cpu_topology.local.env"),
        default=None,
        metavar="PATH",
        help="Write recommended env to an untracked local override file (default: runtime/cpu_topology.local.env)",
    )
    args = parser.parse_args(argv)

    from tools.runtime.process_policy import _detect_cgroup_cpuset, is_hc_slice_or_fenced_cgroup

    cg_cpus = _detect_cgroup_cpuset()
    allowed_probe = None if (not cg_cpus or is_hc_slice_or_fenced_cgroup(cgroup_set=cg_cpus)) else cg_cpus
    topo = detect_cpu_topology(allowed_cpus=allowed_probe)
    enc = detect_video_encoders(smoke_test=not args.no_encoder_smoke)
    has_ecat = detect_ethercat_master()
    plan = plan_resource_allocation(topo, has_ethercat=has_ecat)
    env_text = render_topology_env_text(plan, topo)

    report: dict[str, Any] = {
        "topology": topo,
        "encoders": enc,
        "plan": plan,
        "recommended_env": env_text,
        "written_to": None,
    }
    if args.benchmark:
        report["benchmark"] = run_micro_benchmark(duration_sec=max(0.2, args.benchmark_sec))
    if args.write_local:
        dest = write_local_override(env_text, Path(args.write_local), repo_root=REPO_ROOT)
        report["written_to"] = str(dest)

    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(format_human_report(report))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
