"""Lightweight Linux PSI, per-core CPU peak, and runtime stutter attribution sampler."""
from __future__ import annotations

from collections import deque
import os
from pathlib import Path
import threading
import time
from typing import Any


_RECENT_STALL_WINDOW_NS = 10_000_000_000  # 10 seconds
try:
    _CLK_TCK = max(1, int(os.sysconf("SC_CLK_TCK")))
except (AttributeError, OSError, ValueError):
    _CLK_TCK = 100


def parse_psi_text(text: str) -> dict[str, float]:
    """Parse /proc/pressure/{cpu,memory,io} content into avg10/avg60/total floats."""
    out: dict[str, float] = {
        "some_avg10": 0.0,
        "some_avg60": 0.0,
        "full_avg10": 0.0,
        "full_avg60": 0.0,
        "some_total_us": 0.0,
        "full_total_us": 0.0,
    }
    for raw_line in (text or "").splitlines():
        parts = raw_line.strip().split()
        if not parts or parts[0] not in {"some", "full"}:
            continue
        kind = parts[0]
        for token in parts[1:]:
            if "=" not in token:
                continue
            key, val = token.split("=", 1)
            try:
                num = float(val)
            except ValueError:
                continue
            if key in {"avg10", "avg60"}:
                out[f"{kind}_{key}"] = round(num, 2)
            elif key == "total":
                out[f"{kind}_total_us"] = num
    return out


def parse_proc_stat_cpus(text: str) -> dict[int, tuple[int, int, int]]:
    """Parse per-core lines ('cpu0 ...') from /proc/stat into (busy, total, iowait) ticks."""
    cores: dict[int, tuple[int, int, int]] = {}
    for raw_line in (text or "").splitlines():
        parts = raw_line.split()
        if len(parts) < 5 or not parts[0].startswith("cpu") or parts[0] == "cpu":
            continue
        suffix = parts[0][3:]
        if not suffix.isdigit():
            continue
        cpu_id = int(suffix)
        try:
            fields = [int(x) for x in parts[1:9]]
        except ValueError:
            continue
        while len(fields) < 8:
            fields.append(0)
        user, nice, system, idle, iowait, irq, softirq, steal = fields[:8]
        busy = user + nice + system + irq + softirq + steal
        total = busy + idle + iowait
        cores[cpu_id] = (busy, total, iowait)
    return cores


class SystemPerformanceSampler:
    """Cached, non-blocking /proc sampler for Linux PSI and per-core CPU peak."""

    def __init__(
        self,
        proc_root: Path | str = Path("/proc"),
        *,
        min_interval_sec: float = 0.85,
        clock=time.monotonic,
    ) -> None:
        self.proc_root = Path(proc_root)
        self.min_interval_sec = max(0.0, float(min_interval_sec))
        self._clock = clock
        self._lock = threading.Lock()
        self._last_at = -1e9
        self._prev_cores_at: float | None = None
        self._prev_cores: dict[int, tuple[int, int, int]] = {}
        self._cached: dict[str, Any] | None = None
        self._prev_rec_dropped: int | None = None
        self._recent_drop_events: deque[tuple[float, int]] = deque(maxlen=1024)

    def _read_psi(self) -> dict[str, Any]:
        pressure_dir = self.proc_root / "pressure"
        result: dict[str, Any] = {
            "available": False,
            "cpu_some_avg10": 0.0,
            "cpu_some_avg60": 0.0,
            "memory_some_avg10": 0.0,
            "memory_full_avg10": 0.0,
            "io_some_avg10": 0.0,
            "io_full_avg10": 0.0,
        }
        any_ok = False
        for name in ("cpu", "memory", "io"):
            path = pressure_dir / name
            try:
                parsed = parse_psi_text(path.read_text(encoding="utf-8", errors="replace"))
            except OSError:
                continue
            any_ok = True
            result[f"{name}_some_avg10"] = parsed["some_avg10"]
            if name == "cpu":
                result["cpu_some_avg60"] = parsed["some_avg60"]
            else:
                result[f"{name}_full_avg10"] = parsed["full_avg10"]
        result["available"] = any_ok
        return result

    def _read_cpu_peaks(self) -> dict[str, Any]:
        stat_path = self.proc_root / "stat"
        try:
            current = parse_proc_stat_cpus(stat_path.read_text(encoding="utf-8", errors="replace"))
        except OSError:
            current = {}
        if not current:
            return {
                "sampled": False,
                "core_count": 0,
                "avg_pct": 0.0,
                "peak_core": None,
                "peak_pct": 0.0,
                "peak_iowait_pct": 0.0,
                "hot_cores": [],
            }
        now_at = float(self._clock())
        prev_at = self._prev_cores_at
        prev = self._prev_cores
        if not prev:
            self._prev_cores_at = now_at
            self._prev_cores = current
            return {
                "sampled": False,
                "core_count": len(current),
                "avg_pct": 0.0,
                "peak_core": None,
                "peak_pct": 0.0,
                "peak_iowait_pct": 0.0,
                "hot_cores": [],
            }
        elapsed_sec = max(0.0, now_at - prev_at) if prev_at is not None else 0.0
        elapsed_ticks = elapsed_sec * _CLK_TCK
        if prev_at is not None and elapsed_ticks < 1.0:
            # Sub-jiffy sample(force=True) call: keep _prev_cores baseline intact so we
            # don't wipe the window or produce noisy 0-tick samples.
            if self._cached is not None and isinstance(self._cached.get("cpu"), dict):
                return dict(self._cached["cpu"])
            return {
                "sampled": False,
                "core_count": len(current),
                "avg_pct": 0.0,
                "peak_core": None,
                "peak_pct": 0.0,
                "peak_iowait_pct": 0.0,
                "hot_cores": [],
            }
        self._prev_cores_at = now_at
        self._prev_cores = current
        per_core: list[tuple[int, float, float]] = []
        for cpu_id in sorted(current):
            cur_busy, cur_total, cur_iowait = current[cpu_id]
            old = prev.get(cpu_id)
            if old is None:
                continue
            cur_idle = cur_total - cur_busy - cur_iowait
            old_idle = old[1] - old[0] - old[2]
            raw_d_idle = cur_idle - old_idle
            raw_d_iowait = cur_iowait - old[2]
            d_busy = max(0, cur_busy - old[0])
            d_iowait = max(0, raw_d_iowait)
            d_idle = max(0, raw_d_idle)
            d_total: float = float(d_busy + d_idle + d_iowait)
            if raw_d_idle < 0 or raw_d_iowait < 0:
                # Linux nohz_full tickless kernels can step idle/iowait backwards by a few jiffies
                # when exiting idle; use monotonic elapsed ticks as the denominator floor while
                # allowing 2 jiffies of rounding slack so a 100% loaded core with d_busy == ceil(elapsed_ticks)
                # is retained instead of dropped.
                if elapsed_ticks >= 1.0 and (elapsed_ticks + 2.0) >= float(d_busy + d_iowait):
                    d_total = max(d_total, elapsed_ticks, float(d_busy + d_iowait))
                else:
                    continue
            if d_total <= 0:
                continue
            busy_pct = min(100.0, round(d_busy * 100.0 / d_total, 1))
            iowait_pct = min(100.0, round(d_iowait * 100.0 / d_total, 1))
            per_core.append((cpu_id, busy_pct, iowait_pct))
        if not per_core:
            return {
                "sampled": False,
                "core_count": len(current),
                "avg_pct": 0.0,
                "peak_core": None,
                "peak_pct": 0.0,
                "peak_iowait_pct": 0.0,
                "hot_cores": [],
            }
        peak_cpu, peak_pct, _ = max(per_core, key=lambda item: item[1])
        peak_iowait = max(item[2] for item in per_core)
        avg_pct = round(sum(item[1] for item in per_core) / len(per_core), 1)
        hot = [
            {"cpu": cpu_id, "pct": pct}
            for cpu_id, pct, _io in sorted(per_core, key=lambda item: -item[1])
            if pct >= 80.0
        ][:4]
        return {
            "sampled": True,
            "core_count": len(current),
            "avg_pct": avg_pct,
            "peak_core": peak_cpu,
            "peak_pct": peak_pct,
            "peak_iowait_pct": peak_iowait,
            "hot_cores": hot,
        }

    def sample(
        self,
        *,
        force: bool = False,
        recording_status: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            now = float(self._clock())
            if force or self._cached is None or (now - self._last_at) >= self.min_interval_sec:
                self._cached = {
                    "psi": self._read_psi(),
                    "cpu": self._read_cpu_peaks(),
                }
                self._last_at = now
            snapshot = self._cached
            if isinstance(recording_status, dict):
                if not bool(recording_status.get("recording")):
                    self._prev_rec_dropped = None
                    self._recent_drop_events.clear()
                    recent_drops = 0
                else:
                    cur = int(recording_status.get("dropped") or 0)
                    if self._prev_rec_dropped is None or cur < self._prev_rec_dropped:
                        self._recent_drop_events.clear()
                        if cur > 0:
                            self._recent_drop_events.append((now, cur))
                    else:
                        delta = cur - self._prev_rec_dropped
                        if delta > 0:
                            if self._recent_drop_events and (now - self._recent_drop_events[-1][0]) < 0.1:
                                last_ts, last_cnt = self._recent_drop_events[-1]
                                self._recent_drop_events[-1] = (last_ts, last_cnt + delta)
                            else:
                                self._recent_drop_events.append((now, delta))
                    self._prev_rec_dropped = cur
                    window_sec = _RECENT_STALL_WINDOW_NS / 1e9
                    while self._recent_drop_events and (now - self._recent_drop_events[0][0]) > window_sec:
                        self._recent_drop_events.popleft()
                    recent_drops = sum(count for _ts, count in self._recent_drop_events)
                return {**snapshot, "recent_recording_drops": recent_drops}
            return snapshot


def _summarize_control_and_callbacks(
    ros_status: dict[str, Any] | None, *, now_ns: int
) -> tuple[dict[str, Any], dict[str, Any]]:
    ros = ros_status if isinstance(ros_status, dict) else {}
    stage_timings = ros.get("command_stage_timings")
    stage_timings = stage_timings if isinstance(stage_timings, dict) else {}
    slow_stages = ros.get("slow_command_stages")
    slow_stages = slow_stages if isinstance(slow_stages, list) else []
    contention = ros.get("control_contention_samples")
    contention = contention if isinstance(contention, list) else []

    mux_cfg = ros.get("command_mux") if isinstance(ros.get("command_mux"), dict) else {}
    active_source = str(mux_cfg.get("active_source") or mux_cfg.get("source") or "vr").lower()
    primary_total = stage_timings.get(f"{active_source}:total")
    last_ms = 0.0
    max_ms = 0.0
    max_source = ""
    total_samples = 0
    for key, val in stage_timings.items():
        if not isinstance(key, str) or not key.endswith(":total") or key.count(":") != 1:
            continue
        if not isinstance(val, dict):
            continue
        cur_max = float(val.get("max_ms") or 0.0)
        cur_samples = int(val.get("samples") or 0)
        total_samples += cur_samples
        if cur_max >= max_ms:
            max_ms = cur_max
            max_source = key.split(":", 1)[0]
    if isinstance(primary_total, dict):
        raw_last_ms = float(primary_total.get("last_ms") or 0.0)
        stamp_ns = primary_total.get("last_stamp_ns")
        if stamp_ns is None or (now_ns - int(stamp_ns or 0)) <= _RECENT_STALL_WINDOW_NS:
            last_ms = raw_last_ms
        else:
            last_ms = 0.0

    recent_slow_stages = [
        item
        for item in slow_stages
        if isinstance(item, dict)
        and (now_ns - int(item.get("stamp_ns") or 0)) <= _RECENT_STALL_WINDOW_NS
    ]
    recent_contention = [
        item
        for item in contention
        if isinstance(item, dict)
        and (now_ns - int(item.get("stamp_ns") or 0)) <= _RECENT_STALL_WINDOW_NS
    ]
    def _stage_total_ms(item: dict[str, Any]) -> float:
        smap = item.get("stages")
        if isinstance(smap, dict) and isinstance(smap.get("total"), dict):
            return float(smap["total"].get("wall_ms") or 0.0)
        return 0.0

    peak_recent_stage = (
        max(recent_slow_stages, key=_stage_total_ms)
        if recent_slow_stages
        else None
    )
    chosen_stage = (
        peak_recent_stage
        if peak_recent_stage is not None
        else (slow_stages[-1] if slow_stages and isinstance(slow_stages[-1], dict) else None)
    )
    recent_max_stage_ms = _stage_total_ms(peak_recent_stage) if peak_recent_stage is not None else 0.0
    latest_stage_ms = 0.0
    latest_stage_name = ""
    if chosen_stage and isinstance(chosen_stage.get("stages"), dict):
        stages_map = chosen_stage["stages"]
        tot = stages_map.get("total")
        if isinstance(tot, dict):
            latest_stage_ms = float(tot.get("wall_ms") or 0.0)
        sub_candidates = [
            (k, float(v.get("wall_ms") or 0.0))
            for k, v in stages_map.items()
            if k != "total" and isinstance(v, dict)
        ]
        if sub_candidates:
            latest_stage_name = max(sub_candidates, key=lambda pair: pair[1])[0]

    control_summary = {
        "last_ms": round(last_ms, 2),
        "max_ms": round(max_ms, 2),
        "max_source": max_source or active_source,
        "samples": total_samples,
        "slow_count": len(slow_stages),
        "recent_slow_count": len(recent_slow_stages),
        "recent_max_ms": round(recent_max_stage_ms, 2),
        "contention_count": len(contention),
        "recent_contention_count": len(recent_contention),
        "latest_slow_ms": round(latest_stage_ms, 2),
        "latest_slow_stage": latest_stage_name,
    }

    cb_timings = ros.get("callback_timings")
    cb_timings = cb_timings if isinstance(cb_timings, dict) else {}
    slow_cbs = ros.get("slow_callbacks")
    slow_cbs = slow_cbs if isinstance(slow_cbs, list) else []
    max_cb_ms = 0.0
    max_cb_name = ""
    for name, val in cb_timings.items():
        if not isinstance(val, dict):
            continue
        cur = float(val.get("max_ms") or 0.0)
        if cur >= max_cb_ms:
            max_cb_ms = cur
            max_cb_name = str(name)
    recent_slow_cbs = [
        item
        for item in slow_cbs
        if isinstance(item, dict)
        and (now_ns - int(item.get("finished_ns") or 0)) <= _RECENT_STALL_WINDOW_NS
    ]
    peak_recent_cb = (
        max(recent_slow_cbs, key=lambda item: float(item.get("elapsed_ms") or 0.0))
        if recent_slow_cbs
        else None
    )
    chosen_cb = (
        peak_recent_cb
        if peak_recent_cb is not None
        else (slow_cbs[-1] if slow_cbs and isinstance(slow_cbs[-1], dict) else None)
    )
    recent_max_cb_ms = float(peak_recent_cb.get("elapsed_ms") or 0.0) if peak_recent_cb is not None else 0.0
    callback_summary = {
        "max_ms": round(max_cb_ms, 2),
        "max_name": max_cb_name,
        "slow_count": len(slow_cbs),
        "recent_slow_count": len(recent_slow_cbs),
        "recent_max_ms": round(recent_max_cb_ms, 2),
        "latest_slow_name": str(chosen_cb.get("name") or "") if chosen_cb else "",
        "latest_slow_ms": round(float(chosen_cb.get("elapsed_ms") or 0.0), 2) if chosen_cb else 0.0,
    }
    return control_summary, callback_summary


def _summarize_media(camera_status: dict[str, Any] | None) -> dict[str, Any]:
    cam = camera_status if isinstance(camera_status, dict) else {}
    raw_streams = [s for s in (cam.get("streams") or []) if isinstance(s, dict)]
    active_streams = [
        s
        for s in raw_streams
        if str(s.get("state") or "") == "running" and not bool(s.get("receiver_stale"))
    ]
    top_running = (
        not raw_streams
        and str(cam.get("state") or "") == "running"
        and not bool(cam.get("receiver_stale"))
    )
    metric_sources = active_streams if active_streams else ([cam] if top_running else [])
    target = (
        max(metric_sources, key=lambda s: float(s.get("webrtc_encode_ms") or 0.0))
        if metric_sources
        else (raw_streams[0] if raw_streams else cam)
    )
    encode_ms = max(
        (float(s.get("webrtc_encode_ms") or 0.0) for s in metric_sources),
        default=0.0,
    )
    send_p95_ms = max(
        (float(s.get("webrtc_submit_to_transport_p95_ms") or 0.0) for s in metric_sources),
        default=0.0,
    )
    send_p99_ms = max(
        (float(s.get("webrtc_submit_to_transport_p99_ms") or 0.0) for s in metric_sources),
        default=0.0,
    )
    count_sources = active_streams if active_streams else (raw_streams or ([cam] if cam else []))
    overwritten = sum(int(s.get("decode_frames_overwritten") or 0) for s in count_sources)
    skipped = sum(int(s.get("webrtc_frames_skipped") or 0) for s in count_sources)
    backend = str(
        target.get("encoder_backend_actual")
        or target.get("webrtc_codec")
        or target.get("codec")
        or ""
    ).strip()
    return {
        "active": bool(active_streams) or top_running,
        "backend": backend,
        "encode_ms": round(encode_ms, 2),
        "send_p95_ms": round(send_p95_ms, 2),
        "send_p99_ms": round(send_p99_ms, 2),
        "overwritten": overwritten,
        "skipped": skipped,
    }


def _summarize_recording_io(recording_status: dict[str, Any] | None) -> dict[str, Any]:
    rec = recording_status if isinstance(recording_status, dict) else {}
    queued = int(rec.get("queued_bytes") or 0)
    budget = int(rec.get("queue_byte_budget") or 0)
    pct = round(min(100.0, queued * 100.0 / budget), 1) if budget > 0 else 0.0
    return {
        "active": bool(rec.get("recording")),
        "queued_bytes": queued,
        "queue_byte_budget": budget,
        "queue_pct": pct,
        "dropped": int(rec.get("dropped") or 0),
        "export_state": str(rec.get("export_state") or ""),
    }


def summarize_runtime_performance(
    system_snapshot: dict[str, Any],
    *,
    ros_status: dict[str, Any] | None = None,
    camera_status: dict[str, Any] | None = None,
    recording_status: dict[str, Any] | None = None,
    now_ns: int | None = None,
) -> dict[str, Any]:
    """Combine /proc PSI & per-core CPU peak with control, callback, media, and disk telemetry."""
    ref_ns = time.time_ns() if now_ns is None else int(now_ns)
    psi = dict((system_snapshot or {}).get("psi") or {})
    cpu = dict((system_snapshot or {}).get("cpu") or {})
    control, callbacks = _summarize_control_and_callbacks(ros_status, now_ns=ref_ns)
    media = _summarize_media(camera_status)
    recording = _summarize_recording_io(recording_status)
    if "recent_recording_drops" in (system_snapshot or {}):
        recent_drops = int((system_snapshot or {}).get("recent_recording_drops") or 0)
    else:
        recent_drops = recording["dropped"] if recording["active"] else 0
    recording["recent_dropped"] = recent_drops

    state = "ok"
    source = "none"
    label = "正常"
    headline = "控制、回调、编码与写盘耗时均在预算内"

    io_psi = float(psi.get("io_some_avg10") or 0.0)
    cpu_psi = float(psi.get("cpu_some_avg10") or 0.0)
    peak_pct = float(cpu.get("peak_pct") or 0.0)
    peak_core = cpu.get("peak_core")
    peak_iowait = float(cpu.get("peak_iowait_pct") or 0.0)

    candidates: list[tuple[int, int, str, str, str, str]] = []
    if (
        control["last_ms"] >= 10.0
        or control["recent_slow_count"] > 0
        or control["recent_contention_count"] > 0
    ):
        c_state = (
            "bottleneck"
            if (
                control["last_ms"] >= 15.0
                or control.get("recent_max_ms", 0.0) >= 15.0
                or control["recent_contention_count"] > 0
            )
            else "warning"
        )
        stage_hint = f"（慢阶段 {control['latest_slow_stage']}）" if control["latest_slow_stage"] else ""
        candidates.append((
            2 if c_state == "bottleneck" else 1,
            0,
            c_state,
            "control",
            "控制线程瓶颈",
            f"近期检测到控制转发慢帧或锁竞争{stage_hint}，最近 {control['last_ms']:.1f} ms / 峰值 {control['max_ms']:.1f} ms",
        ))
    if callbacks["recent_slow_count"] > 0:
        cb_peak_win = max(callbacks["latest_slow_ms"], float(callbacks.get("recent_max_ms") or 0.0))
        cb_state = "warning" if cb_peak_win < 50.0 else "bottleneck"
        candidates.append((
            2 if cb_state == "bottleneck" else 1,
            -1,
            cb_state,
            "callback",
            "回调阻塞",
            f"近期 ROS 回调 {callbacks['latest_slow_name'] or callbacks['max_name']} 耗时 {cb_peak_win:.1f} ms，超过 20 ms 预算",
        ))
    if (
        io_psi >= 15.0
        or peak_iowait >= 25.0
        or recording["queue_pct"] >= 70.0
        or recent_drops > 0
    ):
        io_state = "bottleneck" if (io_psi >= 35.0 or recording["queue_pct"] >= 90.0 or recent_drops > 0) else "warning"
        candidates.append((
            2 if io_state == "bottleneck" else 1,
            -2,
            io_state,
            "disk_io",
            "写盘 / 队列压力",
            f"IO 压力 avg10={io_psi:.1f}% · iowait 峰值 {peak_iowait:.1f}% · 录制队列 {recording['queue_pct']:.1f}%（近10s丢帧 {recent_drops} / 累计 {recording['dropped']}）",
        ))
    if media["active"] and (media["encode_ms"] >= 22.0 or media["send_p99_ms"] >= 35.0):
        m_state = "bottleneck" if (media["encode_ms"] >= 33.0 or media["send_p99_ms"] >= 55.0) else "warning"
        candidates.append((
            2 if m_state == "bottleneck" else 1,
            -3,
            m_state,
            "encode",
            "视频编码瓶颈",
            f"相机编码耗时 {media['encode_ms']:.1f} ms · 发送 P99 {media['send_p99_ms']:.1f} ms（后端 {media['backend'] or '未知'}）",
        ))
    if peak_pct >= 92.0 or cpu_psi >= 25.0:
        cpu_state = "warning" if (peak_pct < 98.0 and cpu_psi < 45.0) else "bottleneck"
        core_txt = f"CPU {peak_core}" if peak_core is not None else "单核"
        candidates.append((
            2 if cpu_state == "bottleneck" else 1,
            -4,
            cpu_state,
            "cpu_core",
            "单核峰值饱和",
            f"{core_txt} 占用达 {peak_pct:.1f}% · CPU 竞争压力 avg10={cpu_psi:.1f}%",
        ))

    if candidates:
        _sev_rank, _prio, state, source, label, headline = max(
            candidates, key=lambda item: (item[0], item[1])
        )

    tones = {
        "cpu": (
            "idle"
            if not cpu.get("sampled")
            else "bad"
            if (peak_pct >= 98.0 or cpu_psi >= 45.0)
            else "warn"
            if (peak_pct >= 92.0 or cpu_psi >= 25.0)
            else ""
        ),
        "control": (
            "bad"
            if (
                control["last_ms"] >= 15.0
                or control.get("recent_max_ms", 0.0) >= 15.0
                or control["recent_contention_count"] > 0
            )
            else "warn"
            if (control["last_ms"] >= 10.0 or control["recent_slow_count"] > 0)
            else ""
        ),
        "callback": (
            "bad"
            if (
                callbacks["recent_slow_count"] > 0
                and max(callbacks["latest_slow_ms"], float(callbacks.get("recent_max_ms") or 0.0)) >= 50.0
            )
            else "warn"
            if callbacks["recent_slow_count"] > 0
            else ""
        ),
        "encode": (
            "idle"
            if not media["active"]
            else "bad"
            if (media["encode_ms"] >= 33.0 or media["send_p99_ms"] >= 55.0)
            else "warn"
            if (media["encode_ms"] >= 22.0 or media["send_p99_ms"] >= 35.0)
            else ""
        ),
        "disk_io": (
            "bad"
            if (io_psi >= 35.0 or recording["queue_pct"] >= 90.0 or recent_drops > 0)
            else "warn"
            if (io_psi >= 15.0 or recording["queue_pct"] >= 70.0 or peak_iowait >= 25.0)
            else ""
        ),
    }

    return {
        "psi": psi,
        "cpu": cpu,
        "control": control,
        "callbacks": callbacks,
        "media": media,
        "recording": recording,
        "tones": tones,
        "bottleneck": {
            "state": state,
            "source": source,
            "label": label,
            "headline": headline,
        },
    }
