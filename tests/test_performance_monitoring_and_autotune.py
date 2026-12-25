"""Tests for sched_getaffinity encoder thread caps, PSI/stutter metrics, and hardware auto-tune."""
from __future__ import annotations

import os
from pathlib import Path
import subprocess

import pytest

from middleware.core.app import MiddlewareRuntime
from middleware.core.config import validate_config
from middleware.core.recording import lerobot_export_writer as lew
from middleware.core.recording import video_bundle as vb
from middleware.core.system_metrics import (
    SystemPerformanceSampler,
    parse_proc_stat_cpus,
    parse_psi_text,
    summarize_runtime_performance,
)
from tools.diagnostics import auto_tune_hardware as ath
from tools.runtime.cpu_topology import find_topology_env_file


def test_encoder_thread_defaults_respect_sched_getaffinity(monkeypatch):
    monkeypatch.delenv("HC_VIDEO_ENCODE_THREADS", raising=False)
    monkeypatch.delenv("HC_DEPTH_ENCODE_THREADS", raising=False)
    monkeypatch.delenv("HC_LEROBOT_ENCODE_THREADS", raising=False)
    monkeypatch.setattr(os, "cpu_count", lambda: 24)
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: {8, 9, 10, 11}, raising=False)

    assert vb.resolve_encode_thread_count("rgb", idle_pool=False) == 2
    assert vb.resolve_encode_thread_count("depth", idle_pool=False) == 1
    assert lew.resolve_export_video_threads() == 2

    # Explicit env overrides remain bounded by the process affinity mask (4), not total host CPUs (24).
    monkeypatch.setenv("HC_VIDEO_ENCODE_THREADS", "12")
    monkeypatch.setenv("HC_LEROBOT_ENCODE_THREADS", "10")
    assert vb.resolve_encode_thread_count("rgb", idle_pool=False) == 4
    assert lew.resolve_export_video_threads() == 4

    # Single-core affinity caps threads to 1.
    monkeypatch.delenv("HC_VIDEO_ENCODE_THREADS")
    monkeypatch.delenv("HC_LEROBOT_ENCODE_THREADS")
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: {11}, raising=False)
    assert vb.resolve_encode_thread_count("rgb", idle_pool=False) == 1
    assert lew.resolve_export_video_threads() == 1


def test_system_performance_sampler_parses_psi_and_per_core_peak(tmp_path: Path):
    proc = tmp_path / "proc"
    pdir = proc / "pressure"
    pdir.mkdir(parents=True)
    (pdir / "cpu").write_text("some avg10=12.34 avg60=5.10 avg300=1.00 total=999\n", encoding="utf-8")
    (pdir / "memory").write_text(
        "some avg10=0.50 avg60=0.10 avg300=0.00 total=10\nfull avg10=0.10 avg60=0.00 avg300=0.00 total=2\n",
        encoding="utf-8",
    )
    (pdir / "io").write_text(
        "some avg10=22.50 avg60=8.00 avg300=2.00 total=500\nfull avg10=9.25 avg60=3.00 avg300=1.00 total=200\n",
        encoding="utf-8",
    )
    (proc / "stat").write_text(
        "cpu  200 0 100 1700 0 0 0 0\n"
        "cpu0 100 0 50 850 0 0 0 0\n"
        "cpu1 100 0 50 850 0 0 0 0\n",
        encoding="utf-8",
    )

    now = [10.0]
    sampler = SystemPerformanceSampler(proc, min_interval_sec=0.85, clock=lambda: now[0])
    first = sampler.sample()
    assert first["psi"]["available"] is True
    assert first["psi"]["cpu_some_avg10"] == 12.34
    assert first["psi"]["io_some_avg10"] == 22.5
    assert first["cpu"]["sampled"] is False
    assert first["cpu"]["core_count"] == 2

    # Advance < min_interval_sec -> cached snapshot returned.
    (proc / "stat").write_text(
        "cpu  310 0 120 1770 0 0 0 0\n"
        "cpu0 110 0 50 940 0 0 0 0\n"
        "cpu1 190 0 55 850 5 0 0 0\n",
        encoding="utf-8",
    )
    now[0] = 10.2
    assert sampler.sample()["cpu"]["sampled"] is False

    # Advance past min_interval_sec -> delta computed: cpu0=10/100=10%, cpu1=95/100=95%, iowait=5%.
    now[0] = 11.0
    second = sampler.sample()
    assert second["cpu"]["sampled"] is True
    assert second["cpu"]["peak_core"] == 1
    assert second["cpu"]["peak_pct"] == 95.0
    assert second["cpu"]["peak_iowait_pct"] == 5.0
    assert second["cpu"]["avg_pct"] == 52.5
    assert second["cpu"]["hot_cores"] == [{"cpu": 1, "pct": 95.0}]


def test_summarize_runtime_performance_attributes_all_bottleneck_classes():
    base_sys = {
        "psi": {"available": True, "cpu_some_avg10": 1.0, "memory_some_avg10": 0.0, "io_some_avg10": 0.5},
        "cpu": {"sampled": True, "core_count": 12, "avg_pct": 18.0, "peak_core": 8, "peak_pct": 42.0, "peak_iowait_pct": 1.0},
    }
    now_ns = 100_000_000_000

    healthy = summarize_runtime_performance(base_sys, now_ns=now_ns)
    assert healthy["bottleneck"]["state"] == "ok"
    assert healthy["bottleneck"]["source"] == "none"

    ctrl_stall = summarize_runtime_performance(
        base_sys,
        ros_status={
            "command_mux": {"source": "vr"},
            "command_stage_timings": {"vr:total": {"samples": 50, "last_ms": 16.4, "max_ms": 18.2}},
            "slow_command_stages": [{"source": "vr", "channel": "arm", "stamp_ns": now_ns - 1_000_000_000, "stages": {"publish": {"wall_ms": 14.0}, "total": {"wall_ms": 16.4}}}],
        },
        now_ns=now_ns,
    )
    assert ctrl_stall["bottleneck"]["source"] == "control"
    assert ctrl_stall["bottleneck"]["state"] == "bottleneck"

    cb_stall = summarize_runtime_performance(
        base_sys,
        ros_status={
            "callback_timings": {"joint_obs": {"count": 100, "max_ms": 28.5}},
            "slow_callbacks": [{"name": "joint_obs", "elapsed_ms": 28.5, "finished_ns": now_ns - 500_000_000}],
        },
        now_ns=now_ns,
    )
    assert cb_stall["bottleneck"]["source"] == "callback"
    assert cb_stall["bottleneck"]["state"] == "warning"

    io_stall = summarize_runtime_performance(
        {
            "psi": {**base_sys["psi"], "io_some_avg10": 40.0},
            "cpu": base_sys["cpu"],
        },
        recording_status={"recording": True, "queued_bytes": 95, "queue_byte_budget": 100, "dropped": 2},
        now_ns=now_ns,
    )
    assert io_stall["bottleneck"]["source"] == "disk_io"
    assert io_stall["bottleneck"]["state"] == "bottleneck"

    enc_stall = summarize_runtime_performance(
        base_sys,
        camera_status={
            "state": "running",
            "streams": [{"state": "running", "encoder_backend_actual": "x264", "webrtc_encode_ms": 26.0, "webrtc_submit_to_transport_p99_ms": 40.0}],
        },
        now_ns=now_ns,
    )
    assert enc_stall["bottleneck"]["source"] == "encode"
    assert enc_stall["bottleneck"]["state"] == "warning"


def test_runtime_status_includes_performance_block(tmp_path: Path):
    runtime = MiddlewareRuntime(validate_config({}), tmp_path)
    snap = runtime.status()
    assert "performance" in snap
    assert "bottleneck" in snap["performance"]
    assert "psi" in snap["performance"]
    assert "cpu" in snap["performance"]


def _write_sysfs_cpu(root: Path, cpu_id: int, *, core_id: int, siblings: str, max_freq_khz: int) -> None:
    cdir = root / f"cpu{cpu_id}"
    (cdir / "topology").mkdir(parents=True)
    (cdir / "cpufreq").mkdir(parents=True)
    (cdir / "topology" / "physical_package_id").write_text("0\n", encoding="utf-8")
    (cdir / "topology" / "core_id").write_text(f"{core_id}\n", encoding="utf-8")
    (cdir / "topology" / "thread_siblings_list").write_text(f"{siblings}\n", encoding="utf-8")
    (cdir / "cpufreq" / "cpuinfo_max_freq").write_text(f"{max_freq_khz}\n", encoding="utf-8")


def test_auto_tune_hybrid_smt_topology_and_safe_local_override(tmp_path: Path, monkeypatch):
    # Build synthetic 12-logical / 8-physical hybrid CPU:
    # 4 P-cores with SMT: (0,1), (2,3), (4,5), (6,7) @ 5.0 GHz
    # 4 E-cores without SMT: 8, 9, 10, 11 @ 3.6 GHz
    sys_cpu = tmp_path / "sys_cpu"
    sys_cpu.mkdir()
    (sys_cpu / "online").write_text("0-11\n", encoding="utf-8")
    for p_idx in range(4):
        a, b = p_idx * 2, p_idx * 2 + 1
        _write_sysfs_cpu(sys_cpu, a, core_id=p_idx, siblings=f"{a}-{b}", max_freq_khz=5_000_000)
        _write_sysfs_cpu(sys_cpu, b, core_id=p_idx, siblings=f"{a}-{b}", max_freq_khz=5_000_000)
    for e_idx, cid in enumerate(range(8, 12), start=4):
        _write_sysfs_cpu(sys_cpu, cid, core_id=e_idx, siblings=f"{cid}", max_freq_khz=3_600_000)

    topo = ath.detect_cpu_topology(sys_cpu)
    assert topo["logical_count"] == 12
    assert topo["physical_count"] == 8
    assert topo["smt_enabled"] is True
    assert topo["heterogeneous"] is True
    assert topo["p_cores"] == [0, 1, 2, 3, 4, 5, 6, 7]
    assert topo["e_cores"] == [8, 9, 10, 11]

    plan = ath.plan_resource_allocation(topo, has_ethercat=False, encoders={"recommended_camera_backend": "nvenc"})
    env = plan["env"]
    # RT cores must be distinct primary threads of P-cores (2, 4, 6), never sharing SMT siblings!
    rt_cpus = {int(env["HC_STD_MARVIN_RT_CPU"]), int(env["HC_V23_CPU"]), int(env["HC_CONTROL_CPU"])}
    assert rt_cpus == {2, 4, 6}
    # Media/recording pool must NOT overlap RT cores or their SMT siblings {2,3,4,5,6,7}!
    from tools.runtime.cpu_topology import parse_cpu_list

    media_set = parse_cpu_list(env["HC_MEDIA_CPUS"])
    assert media_set.isdisjoint({2, 3, 4, 5, 6, 7})
    assert media_set.issubset({8, 9, 10, 11})
    safe_set = parse_cpu_list(env["HC_SAFE_SYSTEM_CPUS"])
    assert safe_set.isdisjoint(parse_cpu_list(env["HC_STD_RT_EXCLUSIVE_CPUS"]))
    assert safe_set.isdisjoint(parse_cpu_list(env["HC_X1L_RT_EXCLUSIVE_CPUS"]))
    # Because CPU 1 is an SMT sibling of CPU 0 (0-1), X1L EtherCAT pool must avoid CPU 0 and CPU 1!
    x1l_rt_set = parse_cpu_list(env["HC_X1L_RT_EXCLUSIVE_CPUS"])
    assert x1l_rt_set.isdisjoint({0, 1})
    assert any("超线程兄弟" in note for note in plan.get("notes", []))

    # Non-SMT 12-core layout (like 12-core X1L industrial PC) still keeps CPU 1 for EtherCAT.
    non_smt = tmp_path / "sys_cpu_12_nosmt"
    non_smt.mkdir()
    (non_smt / "online").write_text("0-11\n", encoding="utf-8")
    for cid in range(12):
        _write_sysfs_cpu(non_smt, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_800_000)
    topo_12 = ath.detect_cpu_topology(non_smt)
    assert topo_12["smt_enabled"] is False
    plan_12 = ath.plan_resource_allocation(topo_12, has_ethercat=True)
    assert parse_cpu_list(plan_12["env"]["HC_X1L_RT_EXCLUSIVE_CPUS"]) == {1, 2, 3, 4}

    # Verify template overwrite protection.
    fake_repo = tmp_path / "repo"
    (fake_repo / "tools" / "runtime").mkdir(parents=True)
    tracked_tpl = fake_repo / "tools" / "runtime" / "cpu_topology.env"
    tracked_tpl.write_text("HC_MEDIA_CPUS=8-11\n", encoding="utf-8")
    env_text = ath.render_topology_env_text(plan, topo)

    with pytest.raises(ValueError, match="Refusing to overwrite Git-tracked template"):
        ath.write_local_override(env_text, tracked_tpl, repo_root=fake_repo)

    local_ov = ath.write_local_override(env_text, None, repo_root=fake_repo)
    assert local_ov == fake_repo / "runtime" / "cpu_topology.local.env"
    assert local_ov.is_file()

    # Verify find_topology_env_file prefers runtime/cpu_topology.local.env over tools/runtime/cpu_topology.env
    monkeypatch.delenv("HC_CPU_TOPOLOGY_FILE", raising=False)
    # Only test precedence when /etc/hc-robot and ~/.config/hc-robot do not shadow it
    if not Path("/etc/hc-robot/cpu_topology.env").is_file() and not (
        Path.home() / ".config" / "hc-robot" / "cpu_topology.env"
    ).is_file():
        assert find_topology_env_file(fake_repo) == local_ov

    # Verify gitignore ignores runtime/cpu_topology.local.env in real repo.
    repo_root = Path(__file__).resolve().parents[1]
    res = subprocess.run(
        ["git", "check-ignore", "-q", "runtime/cpu_topology.local.env"],
        cwd=repo_root,
        check=False,
    )
    assert res.returncode == 0
