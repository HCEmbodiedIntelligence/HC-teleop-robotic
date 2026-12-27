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
    assert healthy["tones"] == {"cpu": "", "control": "", "callback": "", "encode": "idle", "disk_io": ""}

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
    assert ctrl_stall["tones"]["control"] == "bad"
    assert cb_stall["tones"]["callback"] == "warn"
    assert io_stall["tones"]["disk_io"] == "bad"
    assert enc_stall["tones"]["encode"] == "warn"

    # CPU tone thresholds stay aligned 1-for-1 with bottleneck header thresholds (92% / PSI 25%).
    cpu_91 = summarize_runtime_performance(
        {
            "psi": {**base_sys["psi"], "cpu_some_avg10": 10.0},
            "cpu": {**base_sys["cpu"], "peak_pct": 91.0},
        },
        now_ns=now_ns,
    )
    assert cpu_91["bottleneck"]["state"] == "ok"
    assert cpu_91["tones"]["cpu"] == ""
    cpu_92 = summarize_runtime_performance(
        {
            "psi": {**base_sys["psi"], "cpu_some_avg10": 10.0},
            "cpu": {**base_sys["cpu"], "peak_pct": 92.5},
        },
        now_ns=now_ns,
    )
    assert cpu_92["bottleneck"]["state"] == "warning"
    assert cpu_92["tones"]["cpu"] == "warn"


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

    plan = ath.plan_resource_allocation(topo, has_ethercat=False)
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
    assert int(env["HC_X1L_ECAT_CPU"]) in x1l_rt_set
    assert int(env["HC_X1L_ECAT_CPU"]) not in {0, 1}
    assert env["HC_TOPOLOGY_MIN_CORES"] == "12"
    assert any("超线程兄弟" in note for note in plan.get("notes", []))

    # Non-SMT 12-core layout (like 12-core X1L industrial PC) still keeps CPU 1 for EtherCAT
    # and produces identical collision-free shared pools regardless of launch-time has_ethercat.
    non_smt = tmp_path / "sys_cpu_12_nosmt"
    non_smt.mkdir()
    (non_smt / "online").write_text("0-11\n", encoding="utf-8")
    for cid in range(12):
        _write_sysfs_cpu(non_smt, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_800_000)
    topo_12 = ath.detect_cpu_topology(non_smt)
    assert topo_12["smt_enabled"] is False
    plan_12_no_ecat = ath.plan_resource_allocation(topo_12, has_ethercat=False)
    plan_12 = ath.plan_resource_allocation(topo_12, has_ethercat=True)
    assert plan_12["env"]["HC_X1L_ECAT_CPU"] == "1"
    assert parse_cpu_list(plan_12["env"]["HC_X1L_RT_EXCLUSIVE_CPUS"]) == {1, 2, 3, 4}
    assert plan_12_no_ecat["env"] == plan_12["env"]
    assert plan_12["env"]["HC_STD_SUPPORT_CPUS"] == "4-6"
    assert plan_12["env"]["HC_X1L_SUPPORT_CPUS"] == "5-6"
    assert plan_12["env"]["HC_DATASET_CPUS"] == "7"
    assert plan_12["env"]["HC_MEDIA_CPUS"] == "8-11"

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

    # Verify gitignore ignores runtime/cpu_topology.local.env using an isolated temp repo
    # (avoids Docker safe.directory failures against the outer checkout).
    repo_root = Path(__file__).resolve().parents[1]
    gi_repo = tmp_path / "gi_repo"
    gi_repo.mkdir()
    (gi_repo / ".gitignore").write_text(
        (repo_root / ".gitignore").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    subprocess.run(["git", "init", "-q"], cwd=gi_repo, check=True)
    res = subprocess.run(
        ["git", "check-ignore", "-q", "runtime/cpu_topology.local.env"],
        cwd=gi_repo,
        check=False,
    )
    assert res.returncode == 0


def test_auto_tune_8_core_activates_policy_and_has_no_mode_switch_overlap(tmp_path: Path, monkeypatch):
    from tools.runtime.cpu_topology import load_cpu_topology
    from tools.runtime.process_policy import resolve_role_policy

    sys_cpu = tmp_path / "sys_cpu_8"
    sys_cpu.mkdir()
    (sys_cpu / "online").write_text("0-7\n", encoding="utf-8")
    for cid in range(8):
        _write_sysfs_cpu(sys_cpu, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=2_200_000)

    topo_8 = ath.detect_cpu_topology(sys_cpu)
    # Write local override while EtherCAT is NOT running (first-boot deployment scenario).
    plan_8 = ath.plan_resource_allocation(topo_8, has_ethercat=False)
    assert plan_8["env"]["HC_TOPOLOGY_MIN_CORES"] == "8"
    assert plan_8["env"]["HC_X1L_ECAT_CPU"] == "1"

    fake_repo = tmp_path / "repo8"
    local_ov = ath.write_local_override(ath.render_topology_env_text(plan_8, topo_8), None, repo_root=fake_repo)
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(local_ov))

    online_8 = set(range(8))
    for has_ecat in (False, True):
        loaded = load_cpu_topology(fake_repo, has_ethercat_master=has_ecat)
        assert loaded.min_cores == 8
        assert loaded.rt_exclusive_cpus.isdisjoint(loaded.support_cpus)
        assert loaded.rt_exclusive_cpus.isdisjoint(loaded.dataset_cpus)
        assert loaded.rt_exclusive_cpus.isdisjoint(loaded.media_cpus)
        assert loaded.support_cpus.isdisjoint(loaded.dataset_cpus)
        assert loaded.support_cpus.isdisjoint(loaded.media_cpus)
        assert loaded.dataset_cpus.isdisjoint(loaded.media_cpus)
        ctrl_pol = resolve_role_policy("control_rt", topology=loaded, online_cpus=online_8, allowed_cpus=online_8)
        assert ctrl_pol.degraded is False
        assert ctrl_pol.cpus == frozenset({loaded.control_cpu})
        art_pol = resolve_role_policy("artifact_worker", topology=loaded, online_cpus=online_8, allowed_cpus=online_8)
        assert art_pol.degraded is False
        assert bool(art_pol.transcode_pool_cpus)

    # Runtime background_process._init_artifact_worker_scheduling honors topo.min_cores=8.
    from middleware.core.recording import background_process as bg

    monkeypatch.delenv("HC_TRANSCODE_CPUS", raising=False)
    monkeypatch.setattr(bg, "_artifact_cpus", frozenset(), raising=False)
    monkeypatch.setattr(bg, "_artifact_online_cpus", frozenset(), raising=False)
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: set(range(8)), raising=False)
    monkeypatch.setattr("tools.runtime.process_policy.apply_process_role", lambda role, **_kw: resolve_role_policy(role, online_cpus=online_8, allowed_cpus=online_8))
    monkeypatch.setattr(bg, "_ensure_min_nice", lambda _target=10: None)
    bg._init_artifact_worker_scheduling(
        process_name="hc-artifact-worker",
        online_path=str(sys_cpu / "online"),
    )
    assert bg._artifact_cpus == frozenset(range(8))
    assert bool(bg.bundle_encode_cpus({"local_robot": {"profile_id": "x1l"}}))

    # _ensure_min_nice must not add +10 when current nice is already >= target.
    monkeypatch.undo()
    nice_calls: list[int] = []
    monkeypatch.setattr(os, "nice", lambda inc: (nice_calls.append(inc) or 12))
    bg._ensure_min_nice(10)
    assert nice_calls == [0]


def test_auto_tune_pyav_uses_fraction_time_base_and_warns_on_4core_smt(tmp_path: Path, monkeypatch):
    from fractions import Fraction
    import sys
    import types

    seen_time_bases: list[object] = []

    class _FakeFrame:
        def __init__(self):
            self.pts = 0

        def reformat(self, format=None):
            return self

    class _FakeCtx:
        def __init__(self):
            self._tb = None
            self.options = {}
            self.thread_count = 1

        @property
        def time_base(self):
            return self._tb

        @time_base.setter
        def time_base(self, val):
            assert isinstance(val, Fraction), f"expected Fraction, got {type(val)!r}: {val!r}"
            seen_time_bases.append(val)
            self._tb = val

        def open(self):
            pass

        def encode(self, _frame):
            return []

    fake_av = types.SimpleNamespace(
        CodecContext=types.SimpleNamespace(create=lambda _codec, _mode: _FakeCtx()),
        VideoFrame=types.SimpleNamespace(from_ndarray=lambda _arr, format=None: _FakeFrame()),
    )
    monkeypatch.setitem(sys.modules, "av", fake_av)
    assert ath._probe_pyav_encoder("libx264") is True
    bench = ath.run_micro_benchmark(duration_sec=0.05, work_dir=tmp_path)
    assert bench["libx264_640x480"]["available"] is True
    assert seen_time_bases == [Fraction(1, 30), Fraction(1, 30)]

    # P3-5: 4 physical cores / 8 SMT threads must not collide HC_X1L_ECAT_CPU and HC_X1L_MARVIN_RT_CPU
    # and must emit an explicit warning note.
    sys_4p8t = tmp_path / "sys_4p8t"
    sys_4p8t.mkdir()
    (sys_4p8t / "online").write_text("0-7\n", encoding="utf-8")
    for p_idx in range(4):
        _write_sysfs_cpu(sys_4p8t, p_idx, core_id=p_idx, siblings=f"{p_idx},{p_idx + 4}", max_freq_khz=3_600_000)
        _write_sysfs_cpu(sys_4p8t, p_idx + 4, core_id=p_idx, siblings=f"{p_idx},{p_idx + 4}", max_freq_khz=3_600_000)
    topo_4p8t = ath.detect_cpu_topology(sys_4p8t)
    plan_4p8t = ath.plan_resource_allocation(topo_4p8t, has_ethercat=True)
    assert plan_4p8t["env"]["HC_X1L_ECAT_CPU"] != plan_4p8t["env"]["HC_X1L_MARVIN_RT_CPU"]
    assert any("SMT" in note or "physical cores" in note for note in plan_4p8t["notes"])


def test_process_policy_auto_env_cpuset_intersection_and_invalid_env(monkeypatch):
    from tools.runtime.cpu_topology import load_cpu_topology
    from tools.runtime.process_policy import resolve_role_policy

    twelve = set(range(12))
    monkeypatch.delenv("HC_CPU_TOPOLOGY_FILE", raising=False)
    for var in (
        "HC_SUPPORT_CPUS", "HC_X1_SUPPORT_CPUS", "HC_STD_SUPPORT_CPUS", "HC_X1L_SUPPORT_CPUS",
        "HC_MEDIA_CPUS", "HC_X1_MEDIA_CPUS", "HC_SAFE_SYSTEM_CPUS", "HC_RT_EXCLUSIVE_CPUS",
        "HC_STD_RT_EXCLUSIVE_CPUS", "HC_X1L_RT_EXCLUSIVE_CPUS", "HC_MARVIN_RT_CPU",
        "HC_STD_MARVIN_RT_CPU", "HC_X1L_MARVIN_RT_CPU", "HC_X1L_ECAT_CPU",
        "HC_V23_CPU", "HC_CONTROL_CPU", "HC_TOPOLOGY_MIN_CORES",
    ):
        monkeypatch.delenv(var, raising=False)
    monkeypatch.setattr("tools.runtime.cpu_topology.find_topology_env_file", lambda _r=None: None)
    monkeypatch.setenv("HC_DATASET_CPUS", "auto")
    monkeypatch.delenv("HC_RECORDING_CPUS", raising=False)
    monkeypatch.delenv("HC_TRANSCODE_CPUS", raising=False)

    # P1-3: HC_DATASET_CPUS=auto preserves core 7 instead of dropping affinity.
    topo_auto = load_cpu_topology(has_ethercat_master=False)
    assert topo_auto.dataset_cpus == {7}
    assert resolve_role_policy("dataset_projection", topology=topo_auto, online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({7})
    assert resolve_role_policy("recording_reader_shared", topology=topo_auto, online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({7, 8, 9, 10, 11})

    # P1-4: Inherited allowed cpuset/taskset bounds artifact_worker & recording_writer.
    monkeypatch.delenv("HC_DATASET_CPUS", raising=False)
    small_allowed = {0, 1, 2, 3}
    art_bounded = resolve_role_policy("artifact_worker", topology=topo_auto, online_cpus=twelve, allowed_cpus=small_allowed)
    rec_bounded = resolve_role_policy("recording_writer", topology=topo_auto, online_cpus=twelve, allowed_cpus=small_allowed)
    assert art_bounded.cpus <= small_allowed
    assert art_bounded.transcode_pool_cpus <= small_allowed
    assert rec_bounded.cpus <= small_allowed

    # Invalid env specs safely fall through to topology/builtin defaults whether topology= is passed or not.
    monkeypatch.setenv("HC_DATASET_CPUS", "bogus-value")
    monkeypatch.setenv("HC_RECORDING_CPUS", "9-2")
    monkeypatch.setenv("HC_TRANSCODE_CPUS", "nope")
    assert resolve_role_policy("dataset_projection", topology=topo_auto, online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({7})
    assert resolve_role_policy("recording_reader_shared", topology=topo_auto, online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({7, 8, 9, 10, 11})
    assert resolve_role_policy("recording_writer", topology=topo_auto, online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({8, 9, 10, 11})
    assert resolve_role_policy("artifact_worker", topology=topo_auto, online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({11})

    # Real runtime path (NO topology= passed): malformed env vars must NEVER raise ValueError.
    monkeypatch.setenv("HC_DATASET_CPUS", "bad_spec")
    monkeypatch.setenv("HC_RECORDING_CPUS", "bad_spec")
    monkeypatch.setenv("HC_MEDIA_CPUS", "9-1")
    monkeypatch.setenv("HC_TOPOLOGY_MIN_CORES", "not_int")
    monkeypatch.setenv("HC_V23_CPU", "bad")
    assert resolve_role_policy("dataset_projection", online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({7})
    assert resolve_role_policy("recording_writer", online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({8, 9, 10, 11})
    assert resolve_role_policy("solver_rt", online_cpus=twelve, allowed_cpus=twelve).cpus == frozenset({2})

    # P2-5: artifact_worker must NOT fall back to core 11 outside HC_RECORDING_CPUS.
    monkeypatch.delenv("HC_MEDIA_CPUS", raising=False)
    monkeypatch.delenv("HC_TOPOLOGY_MIN_CORES", raising=False)
    monkeypatch.delenv("HC_V23_CPU", raising=False)
    monkeypatch.delenv("HC_DATASET_CPUS", raising=False)
    monkeypatch.setenv("HC_TRANSCODE_CPUS", "auto")
    monkeypatch.setenv("HC_RECORDING_CPUS", "7")
    monkeypatch.setenv("HC_MEDIA_CPUS", "8-11")
    art_empty_pool = resolve_role_policy("artifact_worker", online_cpus=twelve, allowed_cpus=twelve)
    assert art_empty_pool.cpus == frozenset()
    assert art_empty_pool.transcode_pool_cpus == frozenset()

    # P2-5: explicit HC_DATASET_CPUS override on small host sets degraded=False.
    monkeypatch.delenv("HC_TRANSCODE_CPUS", raising=False)
    monkeypatch.delenv("HC_RECORDING_CPUS", raising=False)
    monkeypatch.delenv("HC_MEDIA_CPUS", raising=False)
    monkeypatch.setenv("HC_DATASET_CPUS", "2")
    eight = set(range(8))
    shared_small = resolve_role_policy("recording_reader_shared", online_cpus=eight, allowed_cpus=eight)
    assert shared_small.cpus == frozenset({2})
    assert shared_small.degraded is False

    monkeypatch.delenv("HC_DATASET_CPUS", raising=False)
    monkeypatch.setenv("HC_HAS_ETHERCAT_MASTER", "0")
    art_default = resolve_role_policy("artifact_worker", online_cpus=twelve, allowed_cpus=twelve)
    assert not (art_default.transcode_pool_cpus & {1, 2, 3, 4, 5, 6, 7})


def test_summarize_runtime_performance_prefers_severity_and_reads_active_source(tmp_path: Path):
    now_ns = 100_000_000_000
    snap = summarize_runtime_performance(
        {
            "psi": {"available": True, "cpu_some_avg10": 5.0, "memory_some_avg10": 0.0, "io_some_avg10": 42.0},
            "cpu": {"sampled": True, "core_count": 12, "avg_pct": 30.0, "peak_core": 8, "peak_pct": 70.0, "peak_iowait_pct": 12.0},
        },
        ros_status={
            "command_mux": {"active_source": "motion"},
            "command_stage_timings": {
                "vr:total": {"samples": 10, "last_ms": 1.0, "max_ms": 1.0},
                "motion:total": {"samples": 10, "last_ms": 11.5, "max_ms": 11.5},  # control WARNING only
            },
        },
        recording_status={"recording": True, "queued_bytes": 95, "queue_byte_budget": 100, "dropped": 1},  # disk_io BOTTLENECK
        now_ns=now_ns,
    )
    assert snap["control"]["last_ms"] == 11.5
    assert snap["bottleneck"]["source"] == "disk_io"
    assert snap["bottleneck"]["state"] == "bottleneck"

    # P3-2: Recent slow entry is preferred over stale trailing entry when out of order.
    recent_pick = summarize_runtime_performance(
        {
            "psi": {"available": True, "cpu_some_avg10": 0.0, "memory_some_avg10": 0.0, "io_some_avg10": 0.0},
            "cpu": {"sampled": True, "core_count": 12, "avg_pct": 10.0, "peak_core": 1, "peak_pct": 20.0, "peak_iowait_pct": 0.0},
        },
        ros_status={
            "slow_callbacks": [
                {"name": "fresh_cb", "elapsed_ms": 62.0, "finished_ns": now_ns - 1_000_000_000},
                {"name": "old_cb", "elapsed_ms": 22.0, "finished_ns": now_ns - 30_000_000_000},
            ],
            "slow_command_stages": [
                {"source": "vr", "channel": "arm", "stamp_ns": now_ns - 500_000_000, "stages": {"ik": {"wall_ms": 17.0}, "total": {"wall_ms": 18.0}}},
                {"source": "vr", "channel": "arm", "stamp_ns": now_ns - 30_000_000_000, "stages": {"stale": {"wall_ms": 11.0}, "total": {"wall_ms": 11.0}}},
            ],
        },
        now_ns=now_ns,
    )
    assert recent_pick["callbacks"]["latest_slow_name"] == "fresh_cb"
    assert recent_pick["control"]["latest_slow_stage"] == "ik"

    # P3-2: Recording dropped counter is delta-windowed (not sticky for the entire session).
    now_t = [100.0]
    sampler = SystemPerformanceSampler(tmp_path / "no_proc", min_interval_sec=0.0, clock=lambda: now_t[0])
    s1 = sampler.sample(recording_status={"recording": True, "dropped": 2})
    r1 = summarize_runtime_performance(s1, recording_status={"recording": True, "dropped": 2}, now_ns=now_ns)
    assert r1["bottleneck"]["source"] == "disk_io"
    assert r1["recording"]["recent_dropped"] == 2

    now_t[0] = 112.0  # 12s later with no new drops -> clears back to ok
    s2 = sampler.sample(recording_status={"recording": True, "dropped": 2})
    r2 = summarize_runtime_performance(s2, recording_status={"recording": True, "dropped": 2}, now_ns=now_ns)
    assert r2["bottleneck"]["state"] == "ok"
    assert r2["recording"]["recent_dropped"] == 0

    # Immediate clear when recording stops.
    s3 = sampler.sample(recording_status={"recording": True, "dropped": 5})
    assert s3["recent_recording_drops"] == 3
    s4 = sampler.sample(recording_status={"recording": False, "dropped": 5})
    assert s4["recent_recording_drops"] == 0

    # P3-6: 6-core / 12-thread topology emits a tight non-RT pool note.
    sys_6p12t = tmp_path / "sys_6p12t"
    sys_6p12t.mkdir()
    (sys_6p12t / "online").write_text("0-11\n", encoding="utf-8")
    for p_idx in range(6):
        _write_sysfs_cpu(sys_6p12t, p_idx, core_id=p_idx, siblings=f"{p_idx},{p_idx + 6}", max_freq_khz=3_600_000)
        _write_sysfs_cpu(sys_6p12t, p_idx + 6, core_id=p_idx, siblings=f"{p_idx},{p_idx + 6}", max_freq_khz=3_600_000)
    plan_6p12t = ath.plan_resource_allocation(ath.detect_cpu_topology(sys_6p12t), has_ethercat=True)
    assert any("share cores" in note or "8+ physical cores" in note for note in plan_6p12t["notes"])


def test_audit_regressions_cpu_escape_autotune_and_metrics(tmp_path: Path, monkeypatch):
    from tools.runtime.cpu_topology import load_cpu_topology
    from tools.runtime.process_policy import apply_process_role, resolve_role_policy
    from middleware.core.recording import video_bundle as vb

    monkeypatch.setattr("tools.runtime.cpu_topology.find_topology_env_file", lambda _r=None: None)
    for var in (
        "HC_CPU_TOPOLOGY_FILE", "HC_SUPPORT_CPUS", "HC_X1_SUPPORT_CPUS", "HC_STD_SUPPORT_CPUS",
        "HC_X1L_SUPPORT_CPUS", "HC_MEDIA_CPUS", "HC_X1_MEDIA_CPUS", "HC_SAFE_SYSTEM_CPUS",
        "HC_RT_EXCLUSIVE_CPUS", "HC_STD_RT_EXCLUSIVE_CPUS", "HC_X1L_RT_EXCLUSIVE_CPUS",
        "HC_MARVIN_RT_CPU", "HC_STD_MARVIN_RT_CPU", "HC_X1L_MARVIN_RT_CPU", "HC_X1L_ECAT_CPU",
        "HC_V23_CPU", "HC_CONTROL_CPU", "HC_TOPOLOGY_MIN_CORES", "HC_RECORDING_CPUS",
        "HC_DATASET_CPUS", "HC_TRANSCODE_CPUS", "HC_HAS_ETHERCAT_MASTER",
    ):
        monkeypatch.delenv(var, raising=False)

    # P1-1: Dedicated escape roles break out of inherited taskset (e.g. HC_MEDIA_CPUS=8-11)
    # when cgroup cpuset allows online cores.
    twelve = set(range(12))
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(twelve))
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: set(twelve))
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: {8, 9, 10, 11}, raising=False)
    ds_escape = resolve_role_policy("dataset_projection")
    assert ds_escape.cpus == frozenset({7})
    assert ds_escape.degraded is False
    shared_escape = resolve_role_policy("recording_reader_shared")
    assert shared_escape.cpus == frozenset({7, 8, 9, 10, 11})
    assert shared_escape.degraded is False
    ctrl_escape = resolve_role_policy("control_rt")
    assert ctrl_escape.cpus == frozenset({3})
    assert ctrl_escape.degraded is False
    # Media-bounded writer remains inside inherited taskset {8,9,10,11}.
    writer_bounded = resolve_role_policy("recording_writer")
    assert writer_bounded.cpus == frozenset({8, 9, 10, 11})

    # P2-3: HC_DATASET_CPUS=off sets explicit disabled=True.
    monkeypatch.setenv("HC_DATASET_CPUS", "off")
    ds_off = resolve_role_policy("recording_reader_shared")
    assert ds_off.disabled is True
    assert ds_off.cpus == frozenset()
    assert ds_off.degraded is False
    monkeypatch.delenv("HC_DATASET_CPUS", raising=False)

    # P2-4: artifact_worker reserves custom HC_X1L_* cores even when generic STD vars are exported.
    monkeypatch.setenv("HC_HAS_ETHERCAT_MASTER", "0")
    monkeypatch.setenv("HC_MARVIN_RT_CPU", "1")
    monkeypatch.setenv("HC_RT_EXCLUSIVE_CPUS", "1-3")
    monkeypatch.setenv("HC_SUPPORT_CPUS", "4-6")
    monkeypatch.setenv("HC_X1L_MARVIN_RT_CPU", "9")
    monkeypatch.setenv("HC_X1L_RT_EXCLUSIVE_CPUS", "1,2,3,9")
    monkeypatch.setenv("HC_X1L_SUPPORT_CPUS", "5,6")
    monkeypatch.setenv("HC_MEDIA_CPUS", "8-11")
    monkeypatch.setenv("HC_RECORDING_CPUS", "8-11")
    monkeypatch.setenv("HC_SAFE_SYSTEM_CPUS", "0,8-11")
    art_x1l = resolve_role_policy("artifact_worker")
    assert 9 not in art_x1l.transcode_pool_cpus
    assert art_x1l.transcode_pool_cpus == frozenset({8, 10, 11})

    # Unmocked real apply_process_role test: never mutates user-space CPU affinity (systemd slice only).
    monkeypatch.undo()
    real_aff = os.sched_getaffinity(0) if hasattr(os, "sched_getaffinity") else set()
    if len(real_aff) >= 2:
        min_c = min(real_aff)
        monkeypatch.setenv("HC_DATASET_CPUS", str(min_c))
        monkeypatch.setattr("tools.runtime.cpu_topology.find_topology_env_file", lambda _r=None: None)
        applied = apply_process_role("dataset_projection", apply_nice=False)
        assert applied.applied_affinity is False
        assert applied.slice_unit == "hc-support.slice"
        assert applied.cpus == frozenset({min_c})
        assert os.sched_getaffinity(0) == real_aff

    # P2-1: video_bundle resolve_encode_thread_count receives transcode pool width, not 1-core affinity.
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: {11}, raising=False)
    monkeypatch.setenv("HC_VIDEO_ENCODE_THREADS", "3")
    assert vb.resolve_encode_thread_count("rgb", idle_pool=True, cpu_count=4) == 3

    # P3-1: common_env.sh tolerates non-integer HC_TOPOLOGY_MIN_CORES under set -euo pipefail.
    repo_root = Path(__file__).resolve().parents[1]
    sh_res = subprocess.run(
        [
            "bash",
            "-c",
            'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; hc_load_cpu_topology "$1"; echo "$HC_TOPOLOGY_MIN_CORES"',
            "--",
            str(repo_root),
        ],
        env={**os.environ, "HC_TOPOLOGY_MIN_CORES": "not_a_number"},
        capture_output=True,
        text=True,
        check=True,
    )
    assert sh_res.stdout.strip().splitlines()[-1] == "12"

    # P2-5 + P3-6: auto_tune_hardware probes at >=256x256, skips E-core CPU 1 for EtherCAT,
    # keeps homogeneous capacity units, and keeps HC_TOPOLOGY_MIN_CORES=12 on 4C/4T.
    sys_big_little = tmp_path / "sys_bl"
    sys_big_little.mkdir()
    (sys_big_little / "online").write_text("0-7\n", encoding="utf-8")
    # CPU 0-3 E-cores (1.8 GHz), CPU 4-7 P-cores (3.2 GHz) — e.g. big.LITTLE SoC.
    for cid in range(4):
        _write_sysfs_cpu(sys_big_little, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=1_800_000)
    for cid in range(4, 8):
        _write_sysfs_cpu(sys_big_little, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_200_000)
    bl_topo = ath.detect_cpu_topology(sys_big_little)
    bl_plan = ath.plan_resource_allocation(bl_topo, has_ethercat=True)
    assert int(bl_plan["env"]["HC_X1L_ECAT_CPU"]) in {4, 5, 6, 7}
    assert any("E-core" in note or "能效核" in note for note in bl_plan["notes"])

    # Do not mix cpuinfo_max_freq with cpu_capacity across CPUs.
    sys_mixed = tmp_path / "sys_mixed"
    sys_mixed.mkdir()
    (sys_mixed / "online").write_text("0-1\n", encoding="utf-8")
    _write_sysfs_cpu(sys_mixed, 0, core_id=0, siblings="0", max_freq_khz=3_000_000)
    c1 = sys_mixed / "cpu1"
    (c1 / "topology").mkdir(parents=True)
    (c1 / "topology" / "physical_package_id").write_text("0\n", encoding="utf-8")
    (c1 / "topology" / "core_id").write_text("1\n", encoding="utf-8")
    (c1 / "topology" / "thread_siblings_list").write_text("1\n", encoding="utf-8")
    (c1 / "cpu_capacity").write_text("512\n", encoding="utf-8")
    mixed_topo = ath.detect_cpu_topology(sys_mixed)
    assert mixed_topo["heterogeneous"] is False
    assert all(c["capacity_source"] == "none" for c in mixed_topo["cpus"])

    # 4C/4T stays in minimal_shared with HC_TOPOLOGY_MIN_CORES=12.
    sys_4t = tmp_path / "sys_4t"
    sys_4t.mkdir()
    (sys_4t / "online").write_text("0-3\n", encoding="utf-8")
    for cid in range(4):
        _write_sysfs_cpu(sys_4t, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_000_000)
    plan_4t = ath.plan_resource_allocation(ath.detect_cpu_topology(sys_4t), has_ethercat=False)
    assert plan_4t["mode"] == "minimal_shared"
    assert plan_4t["env"]["HC_TOPOLOGY_MIN_CORES"] == "12"

    # PyAV probe uses >=256x256 dimensions for h264_nvenc compatibility.
    import sys as _sys
    import types
    probed_dims = []

    class _DimCtx:
        def __init__(self):
            self.width = 0
            self.height = 0
            self.time_base = None
            self.options = {}

        def open(self):
            probed_dims.append((self.width, self.height))

        def encode(self, _f):
            return []

    class _DimFrame:
        pts = 0
        def reformat(self, format=None):
            return self

    monkeypatch.setitem(
        _sys.modules,
        "av",
        types.SimpleNamespace(
            CodecContext=types.SimpleNamespace(create=lambda _c, _m: _DimCtx()),
            VideoFrame=types.SimpleNamespace(from_ndarray=lambda _a, format=None: _DimFrame()),
        ),
    )
    assert ath._probe_pyav_encoder("h264_nvenc") is True
    assert probed_dims == [(256, 256)]

    # P2-6 + P3-5: stale control.last_ms expires, idle source does not bleed, peak stream sets backend,
    # and >64 drop events in 10s are all counted.
    now_ns = 100_000_000_000
    stale_ctrl = summarize_runtime_performance(
        {"psi": {"available": True}, "cpu": {"sampled": True}},
        ros_status={
            "command_mux": {"active_source": "motion"},
            "command_stage_timings": {
                "vr:total": {"samples": 5, "last_ms": 22.0, "max_ms": 22.0, "last_stamp_ns": now_ns - 1_000_000_000},
                "motion:total": {"samples": 5, "last_ms": 25.0, "max_ms": 25.0, "last_stamp_ns": now_ns - 20_000_000_000},
            },
        },
        camera_status={
            "state": "running",
            "streams": [
                {"state": "running", "encoder_backend_actual": "x264", "webrtc_encode_ms": 2.0},
                {"state": "running", "encoder_backend_actual": "nvenc", "webrtc_encode_ms": 15.0},
            ],
        },
        now_ns=now_ns,
    )
    assert stale_ctrl["control"]["last_ms"] == 0.0
    assert stale_ctrl["bottleneck"]["state"] == "ok"
    assert stale_ctrl["media"]["backend"] == "nvenc"

    t_box = [50.0]
    drop_sampler = SystemPerformanceSampler(tmp_path / "no_proc2", min_interval_sec=0.0, clock=lambda: t_box[0])
    for i in range(1, 101):
        t_box[0] = 50.0 + i * 0.05  # 20 Hz polling over 5s (100 samples > old maxlen=64)
        s = drop_sampler.sample(recording_status={"recording": True, "dropped": i})
    assert s["recent_recording_drops"] == 100


def test_round2_audit_cgroup_subslice_octal_env_smt_and_window_peak(tmp_path: Path, monkeypatch):
    from tools.runtime.process_policy import _detect_cgroup_cpuset, resolve_role_policy

    # 1. P2-1: _detect_cgroup_cpuset honors process sub-cgroup (e.g. systemd AllowedCPUs) over root cgroup.
    cg_root = tmp_path / "cgroup_v2"
    sub_leaf = cg_root / "system.slice" / "hc-teleop.service" / "leaf"
    sub_leaf.mkdir(parents=True)
    (cg_root / "cpuset.cpus.effective").write_text("0-11\n", encoding="utf-8")
    (cg_root / "system.slice" / "hc-teleop.service" / "cpuset.cpus.effective").write_text("8-11\n", encoding="utf-8")
    # Leaf has empty effective file -> ancestor walk finds 8-11 before root 0-11.
    (sub_leaf / "cpuset.cpus.effective").write_text("\n", encoding="utf-8")
    proc_cg = tmp_path / "proc_self_cgroup"
    proc_cg.write_text("0::/system.slice/hc-teleop.service/leaf\n", encoding="utf-8")
    assert _detect_cgroup_cpuset(proc_cgroup_path=proc_cg, cgroup_root=cg_root) == {8, 9, 10, 11}

    # 2. P3-1 & P3-2: common_env.sh handles leading-zero "08"/"09" without octal failure,
    # and parses HC_HAS_ETHERCAT_MASTER case-insensitively (YES/ON/OFF/NO).
    repo_root = Path(__file__).resolve().parents[1]
    default_topo_file = str(repo_root / "tools" / "runtime" / "cpu_topology.env")
    isolated_home = tmp_path / "isolated_home_r2"
    isolated_home.mkdir()
    for raw_min, raw_ecat, exp_min, exp_mode, exp_marvin in (
        ("08", "YES", "8", "x1l", "4"),
        ("09", "Off", "9", "std", "1"),
    ):
        sh_out = subprocess.run(
            [
                "bash",
                "-c",
                'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; hc_load_cpu_topology "$1"; '
                'printf "%s:%s:%s\\n" "$HC_TOPOLOGY_MIN_CORES" "$HC_TOPOLOGY_DERIVED_MODE" "$HC_MARVIN_RT_CPU"',
                "--",
                str(repo_root),
            ],
            env={
                **{k: v for k, v in os.environ.items() if not k.startswith("HC_")},
                "HOME": str(isolated_home),
                "HC_CPU_TOPOLOGY_FILE": default_topo_file,
                "HC_TOPOLOGY_MIN_CORES": raw_min,
                "HC_HAS_ETHERCAT_MASTER": raw_ecat,
            },
            capture_output=True,
            text=True,
            check=True,
        )
        assert sh_out.stdout.strip().splitlines()[-1] == f"{exp_min}:{exp_mode}:{exp_marvin}"

    # 3. P3-3: With HC_HAS_ETHERCAT_MASTER=1 and common_env.sh-derived generic STD vars present,
    # resolve_role_policy prefers mode-specific HC_X1L_* custom cores.
    monkeypatch.setattr("tools.runtime.cpu_topology.find_topology_env_file", lambda _r=None: None)
    for k in list(os.environ):
        if k.startswith("HC_"):
            monkeypatch.delenv(k, raising=False)
    twelve = set(range(12))
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(twelve))
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: set(twelve))
    monkeypatch.setenv("HC_HAS_ETHERCAT_MASTER", "1")
    monkeypatch.setenv("HC_TOPOLOGY_DERIVED_MODE", "1")
    monkeypatch.setenv("HC_TOPOLOGY_EXPLICIT_GENERIC", "0")
    # Simulate stale generic STD exports left in env alongside custom HC_X1L_* overrides.
    monkeypatch.setenv("HC_MARVIN_RT_CPU", "1")
    monkeypatch.setenv("HC_RT_EXCLUSIVE_CPUS", "1-3")
    monkeypatch.setenv("HC_SUPPORT_CPUS", "4-6")
    monkeypatch.setenv("HC_X1L_ECAT_CPU", "1")
    monkeypatch.setenv("HC_X1L_MARVIN_RT_CPU", "4")
    monkeypatch.setenv("HC_X1L_RT_EXCLUSIVE_CPUS", "1-4")
    monkeypatch.setenv("HC_X1L_SUPPORT_CPUS", "5-6")
    sup_pol = resolve_role_policy("control_support")
    assert sup_pol.cpus == frozenset({5, 6})

    # 4. P3-5: auto_tune_hardware skips CPU 1 for EtherCAT when CPU 1 is a secondary SMT thread of CPU 0.
    sys_smt01 = tmp_path / "sys_smt01"
    sys_smt01.mkdir()
    (sys_smt01 / "online").write_text("0-11\n", encoding="utf-8")
    for core in range(6):
        t0, t1 = core * 2, core * 2 + 1
        _write_sysfs_cpu(sys_smt01, t0, core_id=core, siblings=f"{t0},{t1}", max_freq_khz=3_600_000)
        _write_sysfs_cpu(sys_smt01, t1, core_id=core, siblings=f"{t0},{t1}", max_freq_khz=3_600_000)
    plan_smt01 = ath.plan_resource_allocation(ath.detect_cpu_topology(sys_smt01), has_ethercat=True)
    ecat_id = int(plan_smt01["env"]["HC_X1L_ECAT_CPU"])
    assert ecat_id != 1
    assert ecat_id % 2 == 0  # must pick a primary physical thread

    # 5. P3-9: 10s window retains severe 120ms bottleneck even when followed by a milder 22ms stall.
    now_ns = 200_000_000_000
    peak_snap = summarize_runtime_performance(
        {
            "psi": {"available": True, "cpu_some_avg10": 0.0, "memory_some_avg10": 0.0, "io_some_avg10": 0.0},
            "cpu": {"sampled": True, "core_count": 12, "avg_pct": 15.0, "peak_core": 2, "peak_pct": 40.0, "peak_iowait_pct": 0.0},
        },
        ros_status={
            "command_mux": {"active_source": "vr"},
            "command_stage_timings": {
                "vr:total": {"samples": 50, "last_ms": 2.0, "max_ms": 120.0, "last_stamp_ns": now_ns - 500_000_000},
            },
            "slow_command_stages": [
                {"source": "vr", "channel": "arms", "stamp_ns": now_ns - 4_000_000_000, "stages": {"total": {"wall_ms": 120.0}}},
                {"source": "vr", "channel": "arms", "stamp_ns": now_ns - 1_000_000_000, "stages": {"total": {"wall_ms": 12.0}}},
            ],
            "slow_callbacks": [
                {"name": "heavy_cb", "elapsed_ms": 120.0, "finished_ns": now_ns - 3_000_000_000},
                {"name": "mild_cb", "elapsed_ms": 22.0, "finished_ns": now_ns - 1_000_000_000},
            ],
        },
        now_ns=now_ns,
    )
    assert peak_snap["bottleneck"]["state"] == "bottleneck"
    assert peak_snap["tones"]["control"] == "bad"
    assert peak_snap["tones"]["callback"] == "bad"


def test_round3_nested_hc_load_cpu_topology_reentry_and_mode_transition(tmp_path: Path):
    import json
    import sys

    repo_root = Path(__file__).resolve().parents[1]
    isolated_home = tmp_path / "isolated_home_r3"
    isolated_home.mkdir()
    clean_base_env = {
        **{k: v for k, v in os.environ.items() if not k.startswith("HC_")},
        "HOME": str(isolated_home),
        "HC_CPU_TOPOLOGY_FILE": str(repo_root / "tools" / "runtime" / "cpu_topology.env"),
    }

    # 1. Auto-derived parent (run.sh, has_ecat=0) -> child (middleware/start.sh, has_ecat=0) ->
    # grandchild after EtherCAT starts (adapters/start.sh, has_ecat=1):
    # HC_TOPOLOGY_EXPLICIT_GENERIC must stay "0" at every level and support cores must shift 4-6 -> 5-6.
    nested_script = r'''
set -euo pipefail
ROOT="$1"
PY_BIN="$2"
export HC_HAS_ETHERCAT_MASTER=0
source "$ROOT/tools/runtime/common_env.sh"
hc_load_cpu_topology "$ROOT"
L1="${HC_TOPOLOGY_EXPLICIT_GENERIC}:${HC_TOPOLOGY_DERIVED_MODE}:${HC_MARVIN_RT_CPU}:${HC_RT_EXCLUSIVE_CPUS}:${HC_SUPPORT_CPUS}:${HC_X1_SUPPORT_CPUS}"

L2="$(bash -c '
  set -euo pipefail
  source "$1/tools/runtime/common_env.sh"
  hc_load_cpu_topology "$1"
  printf "%s:%s:%s:%s:%s:%s" "$HC_TOPOLOGY_EXPLICIT_GENERIC" "$HC_TOPOLOGY_DERIVED_MODE" "$HC_MARVIN_RT_CPU" "$HC_RT_EXCLUSIVE_CPUS" "$HC_SUPPORT_CPUS" "$HC_X1_SUPPORT_CPUS"
' -- "$ROOT")"

L3_JSON="$(HC_HAS_ETHERCAT_MASTER=1 bash -c '
  set -euo pipefail
  source "$1/tools/runtime/common_env.sh"
  hc_load_cpu_topology "$1"
  PYTHONPATH="$1" "$2" -c "
import json, os
from tools.runtime.process_policy import resolve_role_policy
pol = resolve_role_policy(\"control_support\", online_cpus=set(range(12)), allowed_cpus=set(range(12)))
print(json.dumps({
  \"explicit\": os.environ.get(\"HC_TOPOLOGY_EXPLICIT_GENERIC\"),
  \"mode\": os.environ.get(\"HC_TOPOLOGY_DERIVED_MODE\"),
  \"marvin\": os.environ.get(\"HC_MARVIN_RT_CPU\"),
  \"rt_excl\": os.environ.get(\"HC_RT_EXCLUSIVE_CPUS\"),
  \"support\": os.environ.get(\"HC_SUPPORT_CPUS\"),
  \"x1_support\": os.environ.get(\"HC_X1_SUPPORT_CPUS\"),
  \"py_support\": sorted(pol.cpus),
}))
"
' -- "$ROOT" "$PY_BIN")"

printf '%s\n%s\n%s\n' "$L1" "$L2" "$L3_JSON"
'''
    res = subprocess.run(
        ["bash", "-c", nested_script, "--", str(repo_root), sys.executable],
        env=clean_base_env,
        capture_output=True,
        text=True,
        check=True,
    )
    lines = res.stdout.strip().splitlines()
    assert lines[0] == "0:std:1:1-3:4-6:4-6"
    assert lines[1] == "0:std:1:1-3:4-6:4-6"
    l3 = json.loads(lines[2])
    assert l3 == {
        "explicit": "0",
        "mode": "x1l",
        "marvin": "4",
        "rt_excl": "1-4",
        "support": "5-6",
        "x1_support": "5-6",
        "py_support": [5, 6],
    }

    # 2. Explicit user override HC_SUPPORT_CPUS=6 at top level stays preserved across nested re-entry.
    explicit_res = subprocess.run(
        [
            "bash",
            "-c",
            'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; hc_load_cpu_topology "$1"; '
            'HC_HAS_ETHERCAT_MASTER=1 bash -c \'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; '
            'hc_load_cpu_topology "$1"; printf "%s:%s\\n" "$HC_TOPOLOGY_EXPLICIT_GENERIC" "$HC_SUPPORT_CPUS"\' -- "$1"',
            "--",
            str(repo_root),
        ],
        env={**clean_base_env, "HC_HAS_ETHERCAT_MASTER": "0", "HC_SUPPORT_CPUS": "6"},
        capture_output=True,
        text=True,
        check=True,
    )
    assert explicit_res.stdout.strip() == "1:6"

    # 3. Mode-specific env override HC_X1L_SUPPORT_CPUS=6 survives sourcing cpu_topology.env.
    mode_ov_res = subprocess.run(
        [
            "bash",
            "-c",
            'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; hc_load_cpu_topology "$1"; '
            'printf "%s:%s\\n" "$HC_TOPOLOGY_EXPLICIT_GENERIC" "$HC_SUPPORT_CPUS"',
            "--",
            str(repo_root),
        ],
        env={**clean_base_env, "HC_HAS_ETHERCAT_MASTER": "1", "HC_X1L_SUPPORT_CPUS": "6"},
        capture_output=True,
        text=True,
        check=True,
    )
    assert mode_ov_res.stdout.strip() == "0:6"


def test_round4_common_env_preserves_safe_sys_fence_overrides_and_refreshes_nongeneric_topo_updates(tmp_path: Path):
    repo_root = Path(__file__).resolve().parents[1]
    isolated_home = tmp_path / "isolated_home_r4"
    isolated_home.mkdir()
    clean_base_env = {
        **{k: v for k, v in os.environ.items() if not k.startswith("HC_")},
        "HOME": str(isolated_home),
        "HC_CPU_TOPOLOGY_FILE": str(repo_root / "tools" / "runtime" / "cpu_topology.env"),
    }

    # 1. Explicit HC_SAFE_SYSTEM_CPUS and HC_FENCE_DAEMON_CPU overrides survive sourcing cpu_topology.env
    # AND survive nested child hc_load_cpu_topology re-entry.
    ov_res = subprocess.run(
        [
            "bash",
            "-c",
            'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; hc_load_cpu_topology "$1"; '
            'L1="${HC_FENCE_DAEMON_CPU}:${HC_SAFE_SYSTEM_CPUS}"; '
            'L2="$(bash -c \'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; hc_load_cpu_topology "$1"; '
            'printf "%s:%s" "$HC_FENCE_DAEMON_CPU" "$HC_SAFE_SYSTEM_CPUS"\' -- "$1")"; '
            'printf "%s\\n%s\\n" "$L1" "$L2"',
            "--",
            str(repo_root),
        ],
        env={
            **clean_base_env,
            "HC_FENCE_DAEMON_CPU": "1",
            "HC_SAFE_SYSTEM_CPUS": "0,10-11",
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert ov_res.stdout.strip().splitlines() == ["1:0,10-11", "1:0,10-11"]

    # 2. Non-generic auto-exported topology vars (HC_MEDIA_CPUS, HC_DATASET_CPUS, HC_V23_CPU,
    # HC_SAFE_SYSTEM_CPUS, HC_FENCE_DAEMON_CPU, HC_WEBRTC_NICE, etc.) dynamically refresh in child shells
    # when the topology file on disk is updated at runtime, rather than freezing at parent exports.
    dyn_topo = tmp_path / "dynamic_cpu_topology.env"
    dyn_topo.write_text(
        'HC_FENCE_DAEMON_CPU="0"\n'
        'HC_SAFE_SYSTEM_CPUS="0,8-11"\n'
        'HC_V23_CPU="2"\n'
        'HC_DATASET_CPUS="7"\n'
        'HC_MEDIA_CPUS="8-11"\n'
        'HC_RECORDING_CPUS="8-11"\n'
        'HC_WEBRTC_NICE="-2"\n',
        encoding="utf-8",
    )
    refresh_script = r'''
set -euo pipefail
ROOT="$1"
TOPO="$2"
export HC_CPU_TOPOLOGY_FILE="$TOPO"
export HC_HAS_ETHERCAT_MASTER=0
source "$ROOT/tools/runtime/common_env.sh"
hc_load_cpu_topology "$ROOT"
BEFORE="${HC_FENCE_DAEMON_CPU}|${HC_SAFE_SYSTEM_CPUS}|${HC_V23_CPU}|${HC_DATASET_CPUS}|${HC_MEDIA_CPUS}|${HC_RECORDING_CPUS}|${HC_WEBRTC_NICE}"

cat > "$TOPO" <<'EOF'
HC_FENCE_DAEMON_CPU="1"
HC_SAFE_SYSTEM_CPUS="0,6-7"
HC_V23_CPU="3"
HC_DATASET_CPUS="5"
HC_MEDIA_CPUS="6-7"
HC_RECORDING_CPUS="6-7"
HC_WEBRTC_NICE="-4"
EOF

AFTER="$(bash -c '
  set -euo pipefail
  source "$1/tools/runtime/common_env.sh"
  hc_load_cpu_topology "$1"
  printf "%s|%s|%s|%s|%s|%s|%s" "$HC_FENCE_DAEMON_CPU" "$HC_SAFE_SYSTEM_CPUS" "$HC_V23_CPU" "$HC_DATASET_CPUS" "$HC_MEDIA_CPUS" "$HC_RECORDING_CPUS" "$HC_WEBRTC_NICE"
' -- "$ROOT")"

printf '%s\n%s\n' "$BEFORE" "$AFTER"
'''
    dyn_res = subprocess.run(
        ["bash", "-c", refresh_script, "--", str(repo_root), str(dyn_topo)],
        env=clean_base_env,
        capture_output=True,
        text=True,
        check=True,
    )
    assert dyn_res.stdout.strip().splitlines() == [
        "0|0,8-11|2|7|8-11|8-11|-2",
        "1|0,6-7|3|5|6-7|6-7|-4",
    ]


def test_round6_8core_autotune_control_worker_escapes_media_cpus_and_common_env_filters_cgroup_online(
    tmp_path: Path, monkeypatch
):
    import builtins
    from unittest.mock import mock_open
    from middleware.core.control import control_worker

    # 1. P1-7a: 8-core host with auto_tune_hardware --write-local (HC_TOPOLOGY_MIN_CORES=8):
    # control_worker launched inside taskset HC_MEDIA_CPUS={6, 7} MUST escape onto dedicated
    # HC_CONTROL_CPU (not stay trapped in HC_MEDIA_CPUS due to hardcoded len(online)<12),
    # and fence auxiliary threads onto HC_SUPPORT_CPUS.
    sys_8c = tmp_path / "sys_8c"
    sys_8c.mkdir()
    (sys_8c / "online").write_text("0-7\n", encoding="utf-8")
    for cid in range(8):
        _write_sysfs_cpu(sys_8c, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=2_400_000)

    topo_8 = ath.detect_cpu_topology(sys_8c)
    plan_8 = ath.plan_resource_allocation(topo_8, has_ethercat=False)
    repo_8 = tmp_path / "repo_8c"
    ov_8 = ath.write_local_override(ath.render_topology_env_text(plan_8, topo_8), None, repo_root=repo_8)

    for var in list(os.environ):
        if var.startswith("HC_"):
            monkeypatch.delenv(var, raising=False)
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(ov_8))
    expected_ctrl_cpu = int(plan_8["env"]["HC_CONTROL_CPU"])
    expected_support = ath.parse_cpu_list(plan_8["env"]["HC_STD_SUPPORT_CPUS"])
    media_pool_8 = ath.parse_cpu_list(plan_8["env"]["HC_MEDIA_CPUS"])
    assert expected_ctrl_cpu not in media_pool_8
    assert expected_support.isdisjoint(media_pool_8)

    set_calls: list[set[int]] = []
    monkeypatch.setattr(control_worker.os, "sched_getaffinity", lambda _pid: set(media_pool_8), raising=False)
    monkeypatch.setattr(
        control_worker.os,
        "sched_setaffinity",
        lambda _pid, mask: set_calls.append(set(mask)),
        raising=False,
    )
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(range(8)))
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: set(range(8)))
    real_open = builtins.open

    def _fake_open_8c(path, *a, **kw):
        if path == "/sys/devices/system/cpu/online":
            return mock_open(read_data="0-7\n")()
        if path == "/sys/devices/system/cpu/isolated":
            return mock_open(read_data="\n")()
        return real_open(path, *a, **kw)

    monkeypatch.setattr(builtins, "open", _fake_open_8c)

    # Systemd-slice-only isolation: control_worker never pins via sched_setaffinity,
    # while render_systemd_slice_units renders clean non-overlapping slices for the 8-core plan.
    from tools.runtime.process_policy import render_systemd_slice_units

    for mode_val in (str(expected_ctrl_cpu), "auto"):
        set_calls.clear()
        monkeypatch.setenv("HC_CONTROL_CPU", mode_val)
        assert control_worker._pin_control_actor_cpu() == (None, None, None)
        assert set_calls == []

    slices_8 = render_systemd_slice_units(repo_root=repo_8)
    assert f"AllowedCPUs={plan_8['env']['HC_STD_RT_EXCLUSIVE_CPUS']}" in slices_8["hc-rt.slice"]
    assert f"AllowedCPUs={plan_8['env']['HC_STD_SUPPORT_CPUS']}" in slices_8["hc-support.slice"]
    assert f"AllowedCPUs={plan_8['env']['HC_MEDIA_CPUS']}" in slices_8["hc-media.slice"]

    # 2. P1-7b: tools/runtime/common_env.sh filters /sys/devices/system/cpu/online intersected
    # with cgroup cpuset instead of blind `nproc --all`.
    repo_root = Path(__file__).resolve().parents[1]
    isolated_home = tmp_path / "isolated_home_r6"
    isolated_home.mkdir()
    clean_env = {
        **{k: v for k, v in os.environ.items() if not k.startswith("HC_")},
        "HOME": str(isolated_home),
        "HC_CPU_TOPOLOGY_FILE": str(repo_root / "tools" / "runtime" / "cpu_topology.env"),
    }

    fake_online = tmp_path / "online"
    fake_proc_cg = tmp_path / "proc_cgroup"
    fake_cg_root = tmp_path / "cgroup"
    fake_slice = fake_cg_root / "system.slice" / "hc.service"
    fake_slice.mkdir(parents=True)
    fake_proc_cg.write_text("0::/system.slice/hc.service\n", encoding="utf-8")

    def _probe_active(online_text: str, cg_text: str, extra_env: dict[str, str] | None = None) -> str:
        fake_online.write_text(online_text, encoding="utf-8")
        (fake_slice / "cpuset.cpus.effective").write_text(cg_text, encoding="utf-8")
        res = subprocess.run(
            [
                "bash",
                "-c",
                'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; '
                'hc_load_cpu_topology "$1"; printf "%s\\n" "$HC_TOPOLOGY_ACTIVE"',
                "--",
                str(repo_root),
            ],
            env={
                **clean_env,
                "_HC_CPU_ONLINE_FILE": str(fake_online),
                "_HC_PROC_CGROUP_FILE": str(fake_proc_cg),
                "_HC_CGROUP_ROOT_DIR": str(fake_cg_root),
                **(extra_env or {}),
            },
            capture_output=True,
            text=True,
            check=True,
        )
        return res.stdout.strip()

    # Offline CPUs leaving only 8 online (< default min_cores=12) -> inactive (0), even on >12-core host!
    assert _probe_active("0-7\n", "0-15\n") == "0"
    # 16 online CPUs restricted to 4-core cgroup slice (< min_cores=12) -> inactive (0)!
    assert _probe_active("0-15\n", "0-3\n") == "0"
    # 16 online CPUs restricted to 12-core cgroup slice 0-7,12-15 that excludes HC_MEDIA_CPUS=8-11 -> inactive (0)!
    assert _probe_active("0-15\n", "0-7,12-15\n") == "0"
    # 8-core auto-tuned override (min_cores=8, HC_MEDIA_CPUS=6-7) -> active (1)!
    assert _probe_active("0-7\n", "0-7\n", {"HC_CPU_TOPOLOGY_FILE": str(ov_8)}) == "1"
    # Full 12-core host -> active (1)!
    assert _probe_active("0-11\n", "0-11\n") == "1"


def test_round7_cgroup_enough_cores_common_env_support_disable_4core_autotune_cross_repo_and_nice(
    tmp_path: Path, monkeypatch
):
    import builtins
    from unittest.mock import mock_open
    from middleware.core.control import control_worker
    from middleware.core.recording import background_process, mcap_writer_worker
    from middleware.core.recording.video_bundle import resolve_encode_thread_count
    from tools.runtime.cpu_topology import find_topology_env_file, load_cpu_topology
    from tools.runtime.process_policy import resolve_role_policy

    repo_root = Path(__file__).resolve().parents[1]
    default_topo_file = str(repo_root / "tools" / "runtime" / "cpu_topology.env")

    # 1. P1-3a: 16-core host inside an 8-core restricted cgroup (< min_cores=12), even when
    # common_env.sh auto-exported HC_DATASET_CPUS=7, HC_RECORDING_CPUS=8-11, HC_CONTROL_CPU=3:
    # enough_cores MUST be False (degraded=True, cpus=frozenset()) instead of pinning dataset
    # and reader workers onto single-core CPU 7!
    for var in list(os.environ):
        if var.startswith("HC_"):
            monkeypatch.delenv(var, raising=False)
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", default_topo_file)
    monkeypatch.setenv("HC_DATASET_CPUS", "7")
    monkeypatch.setenv("HC_RECORDING_CPUS", "8-11")
    monkeypatch.setenv("HC_CONTROL_CPU", "3")
    monkeypatch.setenv(
        "HC_TOPOLOGY_AUTO_EXPORTS",
        "HC_DATASET_CPUS=7\nHC_RECORDING_CPUS=8-11\nHC_CONTROL_CPU=3",
    )
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(range(16)))
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: set(range(8)))

    for role in ("dataset_projection", "recording_reader_shared", "recording_writer", "control_rt"):
        pol = resolve_role_policy(role)
        assert pol.cpus == frozenset(), f"{role} unexpectedly pinned to {pol.cpus} in 8-core cgroup"
        assert pol.degraded is True

    # background_process._init_artifact_worker_scheduling also respects cgroup ceiling on /sys/devices/system/cpu/online!
    prev_art = (background_process._artifact_cpus, background_process._artifact_online_cpus)
    real_read_text = Path.read_text

    def _fake_read_text(self: Path, *a, **kw):
        if str(self) == "/sys/devices/system/cpu/online":
            return "0-15\n"
        return real_read_text(self, *a, **kw)

    try:
        monkeypatch.setattr(Path, "read_text", _fake_read_text)
        background_process._init_artifact_worker_scheduling(
            process_name="hc-artifact-worker",
            online_path="/sys/devices/system/cpu/online",
        )
        assert background_process._artifact_cpus == frozenset()
    finally:
        background_process._artifact_cpus, background_process._artifact_online_cpus = prev_art
        monkeypatch.setattr(Path, "read_text", real_read_text)

    # 2. P1-3b: common_env.sh validates HC_SUPPORT_CPUS against effective cgroup/online CPUs,
    # normalizes disable/auto tokens (none/false/OFF -> "off", auto -> default), rejects bad specs,
    # and honors cgroup v1 cpuset.effective_cpus.
    isolated_home = tmp_path / "home_r7"
    isolated_home.mkdir()
    clean_env = {
        **{k: v for k, v in os.environ.items() if not k.startswith("HC_")},
        "HOME": str(isolated_home),
        "HC_CPU_TOPOLOGY_FILE": default_topo_file,
        "HC_HAS_ETHERCAT_MASTER": "0",
    }
    fake_online = tmp_path / "online_r7"
    fake_proc_cg = tmp_path / "proc_cgroup_r7"
    fake_cg_root = tmp_path / "cgroup_r7"
    fake_v1_slice = fake_cg_root / "cpuset" / "kubepods" / "pod1"
    fake_v1_slice.mkdir(parents=True)
    fake_proc_cg.write_text("5:cpuset:/kubepods/pod1\n", encoding="utf-8")

    def _run_common_env(online_txt: str, cg_txt: str, extra: dict[str, str]) -> tuple[str, str, str]:
        fake_online.write_text(online_txt, encoding="utf-8")
        # Use cgroup v1 cpuset.effective_cpus filename (P3-4)
        (fake_v1_slice / "cpuset.effective_cpus").write_text(cg_txt, encoding="utf-8")
        res = subprocess.run(
            [
                "bash",
                "-c",
                'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; '
                'hc_load_cpu_topology "$1"; '
                'printf "%s|%s|%s\\n" "$HC_TOPOLOGY_ACTIVE" "$HC_MEDIA_CPUS" "$HC_SUPPORT_CPUS"',
                "--",
                str(repo_root),
            ],
            env={
                **clean_env,
                "_HC_CPU_ONLINE_FILE": str(fake_online),
                "_HC_PROC_CGROUP_FILE": str(fake_proc_cg),
                "_HC_CGROUP_ROOT_DIR": str(fake_cg_root),
                **extra,
            },
            capture_output=True,
            text=True,
            check=True,
        )
        a, m, s = res.stdout.strip().split("|")
        return a, m, s

    # 12-core cgroup 8-19 has HC_MEDIA_CPUS=8-11 but misses HC_SUPPORT_CPUS=4-6 -> inactive ("0")!
    assert _run_common_env("0-23\n", "8-19\n", {})[0] == "0"
    # Invalid HC_MEDIA_CPUS or HC_SUPPORT_CPUS -> inactive ("0") rather than crashing taskset!
    assert _run_common_env("0-11\n", "0-11\n", {"HC_MEDIA_CPUS": "bad_spec"})[0] == "0"
    assert _run_common_env("0-11\n", "0-11\n", {"HC_SUPPORT_CPUS": "bad_spec"})[0] == "0"
    # Disable tokens ("none", "false", "OFF") normalize to "off" so start.sh skips taskset cleanly!
    assert _run_common_env("0-11\n", "0-11\n", {"HC_MEDIA_CPUS": "none", "HC_SUPPORT_CPUS": "FALSE"}) == (
        "1",
        "off",
        "off",
    )
    assert _run_common_env("0-11\n", "0-11\n", {"HC_MEDIA_CPUS": "auto", "HC_SUPPORT_CPUS": "AUTO"}) == (
        "1",
        "8-11",
        "4-6",
    )

    # 3. P1-3c: 4-core and 6-core hosts running auto_tune_hardware --write-local keep shared
    # scheduling (HC_TOPOLOGY_MIN_CORES=12, HC_V23_CPU=off, HC_CONTROL_CPU=off) and never
    # force single-core RT pinning!
    for small_n in (4, 6):
        sys_small = tmp_path / f"sys_{small_n}c"
        sys_small.mkdir()
        (sys_small / "online").write_text(f"0-{small_n - 1}\n", encoding="utf-8")
        for cid in range(small_n):
            _write_sysfs_cpu(sys_small, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_000_000)
        topo_s = ath.detect_cpu_topology(sys_small)
        plan_s = ath.plan_resource_allocation(topo_s, has_ethercat=False)
        assert plan_s["env"]["HC_TOPOLOGY_MIN_CORES"] == "12"
        assert plan_s["env"]["HC_V23_CPU"] == "off"
        assert plan_s["env"]["HC_CONTROL_CPU"] == "off"
        assert "HC_VIDEO_ENCODE_THREADS" not in plan_s["env"]
        assert "HC_DEPTH_ENCODE_THREADS" not in plan_s["env"]

        ov_s = ath.write_local_override(
            ath.render_topology_env_text(plan_s, topo_s),
            None,
            repo_root=tmp_path / f"repo_{small_n}c",
        )
        monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(ov_s))
        monkeypatch.setenv("HC_CONTROL_CPU", plan_s["env"]["HC_CONTROL_CPU"])
        real_open = builtins.open
        monkeypatch.setattr(
            builtins,
            "open",
            lambda p, *a, _n=small_n, **kw: (
                mock_open(read_data=f"0-{_n - 1}\n")()
                if p == "/sys/devices/system/cpu/online"
                else (mock_open(read_data="\n")() if p == "/sys/devices/system/cpu/isolated" else real_open(p, *a, **kw))
            ),
        )
        assert control_worker._pin_control_actor_cpu() == (None, None, None)
        monkeypatch.setattr(builtins, "open", real_open)

    # 4. P2-8a: Direct Python invocation (no common_env.sh / no HC_TOPOLOGY_AUTO_EXPORTS) honors
    # explicit caller HC_SUPPORT_CPUS / HC_MARVIN_RT_CPU / HC_RT_EXCLUSIVE_CPUS over static file
    # HC_STD_* / HC_X1L_* even with prefer_mode_specific=True!
    monkeypatch.delenv("HC_TOPOLOGY_AUTO_EXPORTS", raising=False)
    monkeypatch.delenv("HC_TOPOLOGY_EXPLICIT_GENERIC", raising=False)
    monkeypatch.delenv("HC_TOPOLOGY_DERIVED_MODE", raising=False)
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", default_topo_file)
    monkeypatch.setenv("HC_HAS_ETHERCAT_MASTER", "0")
    monkeypatch.setenv("HC_SUPPORT_CPUS", "2")
    monkeypatch.setenv("HC_MARVIN_RT_CPU", "3")
    monkeypatch.setenv("HC_RT_EXCLUSIVE_CPUS", "2-3")
    direct_topo = load_cpu_topology(prefer_mode_specific=True)
    assert direct_topo.support_cpus == {2}
    assert direct_topo.marvin_rt_cpu == 3
    assert direct_topo.rt_exclusive_cpus == {2, 3}

    # 5. P2-8b: Sibling HC_X1 checkout discovers ../HC-teleop-robotic/runtime/cpu_topology.local.env
    # before ../HC-teleop-robotic/tools/runtime/cpu_topology.env in both Python and common_env.sh!
    ws_parent = tmp_path / "ws_sibling"
    sibling_x1 = ws_parent / "HC_X1"
    sibling_main = ws_parent / "HC-teleop-robotic"
    (sibling_x1 / "tools").mkdir(parents=True)
    (sibling_main / "runtime").mkdir(parents=True)
    (sibling_main / "tools" / "runtime").mkdir(parents=True)
    sib_local = sibling_main / "runtime" / "cpu_topology.local.env"
    sib_tpl = sibling_main / "tools" / "runtime" / "cpu_topology.env"
    sib_local.write_text('HC_TOPOLOGY_MIN_CORES="8"\n', encoding="utf-8")
    sib_tpl.write_text('HC_TOPOLOGY_MIN_CORES="12"\n', encoding="utf-8")
    monkeypatch.delenv("HC_CPU_TOPOLOGY_FILE", raising=False)
    if not Path("/etc/hc-robot/cpu_topology.env").is_file() and not (
        Path.home() / ".config" / "hc-robot" / "cpu_topology.env"
    ).is_file():
        assert find_topology_env_file(sibling_x1).resolve() == sib_local.resolve()
    if not Path("/etc/hc-robot/cpu_topology.env").is_file():
        sib_sh = subprocess.run(
            [
                "bash",
                "-c",
                'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; '
                'hc_find_cpu_topology_file "$2"',
                "--",
                str(repo_root),
                str(sibling_x1),
            ],
            env={"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "HOME": str(isolated_home)},
            capture_output=True,
            text=True,
            check=True,
        )
        assert Path(sib_sh.stdout.strip()).resolve() == sib_local.resolve()

    # 6. P2-8c: idle_pool=True caps per-stream encoder threads at 1 even if a topology file
    # auto-exported HC_VIDEO_ENCODE_THREADS=3, while explicit user env overrides still work!
    monkeypatch.setenv("HC_VIDEO_ENCODE_THREADS", "3")
    monkeypatch.setenv("HC_TOPOLOGY_AUTO_EXPORTS", "HC_VIDEO_ENCODE_THREADS=3")
    assert resolve_encode_thread_count("rgb", {}, cpu_count=4, idle_pool=True) == 1
    assert resolve_encode_thread_count("rgb", {}, cpu_count=4, idle_pool=False) == 3
    monkeypatch.delenv("HC_TOPOLOGY_AUTO_EXPORTS", raising=False)
    assert resolve_encode_thread_count("rgb", {}, cpu_count=4, idle_pool=True) == 3

    # 7. P2-8d: mcap_writer_worker._lower_recording_priority applies absolute target nice
    # rather than compounding relative +5 deltas on an already-niced parent!
    nice_calls: list[int] = []
    cur_nice_box = [4]

    def _fake_os_nice(delta: int) -> int:
        nice_calls.append(delta)
        cur_nice_box[0] += delta
        return cur_nice_box[0]

    monkeypatch.setenv("HC_RECORDING_NICE", "5")
    monkeypatch.setattr(mcap_writer_worker.os, "nice", _fake_os_nice)
    mcap_writer_worker._lower_recording_priority()
    assert nice_calls == [0, 1]
    assert cur_nice_box[0] == 5
    # Calling a second time at nice=5 must NOT compound to nice=10!
    nice_calls.clear()
    mcap_writer_worker._lower_recording_priority()
    assert nice_calls == [0]
    assert cur_nice_box[0] == 5


def test_round8_v23_cpu_off_run_generic_controller_and_control_worker_off_affinity(
    tmp_path: Path, monkeypatch
):
    import builtins
    from unittest.mock import mock_open
    from middleware.core.control import control_worker

    repo_root = Path(__file__).resolve().parents[1]
    isolated_home = tmp_path / "home_r8"
    isolated_home.mkdir()

    # 1. P2-1a: 4-core auto_tune_hardware --write-local writes HC_V23_CPU="off", HC_CONTROL_CPU="off".
    # Loading it via common_env.sh and executing run_generic_controller.sh against a stub V23_CPP_BIN
    # (without MOTION_CPP_BIN) MUST skip `taskset -c off` and launch cleanly with exit code 0!
    sys_4c = tmp_path / "sys_4c_r8"
    sys_4c.mkdir()
    (sys_4c / "online").write_text("0-3\n", encoding="utf-8")
    for cid in range(4):
        _write_sysfs_cpu(sys_4c, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_000_000)
    topo_4 = ath.detect_cpu_topology(sys_4c)
    plan_4 = ath.plan_resource_allocation(topo_4, has_ethercat=False)
    ov_4 = ath.write_local_override(
        ath.render_topology_env_text(plan_4, topo_4),
        None,
        repo_root=tmp_path / "repo_4c_r8",
    )

    # Create a temporary copy of run_generic_controller.sh with a dummy executable V23_CPP_BIN
    # and missing MOTION_CPP_BIN to exercise lines 78-83 (`V23_CPU="$(_resolve_v23_cpu)"` -> `exec ...`).
    fake_proj = tmp_path / "fake_proj"
    (fake_proj / "tools" / "runtime").mkdir(parents=True)
    (fake_proj / "adapters" / "v23" / "cpp" / "build").mkdir(parents=True)
    for rel in ("tools/runtime/common_env.sh", "tools/runtime/motion_paths.sh", "run_generic_controller.sh"):
        dst = fake_proj / rel
        dst.write_text((repo_root / rel).read_text(encoding="utf-8"), encoding="utf-8")
        dst.chmod(0o755)
    dummy_v23 = fake_proj / "adapters" / "v23" / "cpp" / "build" / "controller_v2_3_ros2_cpp"
    dummy_v23.write_text("#!/usr/bin/env bash\nprintf 'LAUNCHED_OK:%s\\n' \"$1\"\n", encoding="utf-8")
    dummy_v23.chmod(0o755)
    dummy_cfg = tmp_path / "controller_v23.yml"
    dummy_cfg.write_text("robot: x1\n", encoding="utf-8")

    base_sh_env = {
        **{k: v for k, v in os.environ.items() if not k.startswith("HC_")},
        "HOME": str(isolated_home),
        "HC_CPU_TOPOLOGY_FILE": str(ov_4),
        "HC_MOTION_CPP_BIN": str(tmp_path / "no_motion_bin"),
        "HC_CONTROLLER_CONFIG": str(dummy_cfg),
        "HC_ROBOT_CONFIG_ROOT": str(repo_root / "adapters" / "robots"),
        "HC_ROBOT_NAME": "x1",
    }
    for token in ("off", "OFF", "none", "false", "", "auto", "bad_spec"):
        run_res = subprocess.run(
            [
                "bash",
                "-c",
                'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; '
                'hc_load_cpu_topology "$1"; exec "$2/run_generic_controller.sh" --run',
                "--",
                str(repo_root),
                str(fake_proj),
            ],
            env={**base_sh_env, "HC_V23_CPU": token},
            capture_output=True,
            text=True,
            check=True,
        )
        assert f"LAUNCHED_OK:{dummy_cfg}" in run_res.stdout, (token, run_res.stdout, run_res.stderr)

    # Also test loading ov_4 directly with NO env override on HC_V23_CPU (uses ov_4's HC_V23_CPU="off"):
    ov_run_res = subprocess.run(
        [
            "bash",
            "-c",
            'set -euo pipefail; source "$1/tools/runtime/common_env.sh"; '
            'hc_load_cpu_topology "$1"; exec "$2/run_generic_controller.sh" --run',
            "--",
            str(repo_root),
            str(fake_proj),
        ],
        env=base_sh_env,
        capture_output=True,
        text=True,
        check=True,
    )
    assert f"LAUNCHED_OK:{dummy_cfg}" in ov_run_res.stdout

    # 2. P2-1b: run_control_worker() with HC_CONTROL_CPU="off" (or "none"/"false"/"") on a 4-core host
    # MUST NOT call os.sched_setaffinity to strip CPU 3 from the child's affinity mask!
    set_aff_calls: list[set[int]] = []
    host_ran = [0]

    class _StubHost:
        def __init__(self, *_a, **_kw):
            pass

        def run(self):
            host_ran[0] += 1

    monkeypatch.setattr(control_worker, "ControlWorkerHost", _StubHost)
    monkeypatch.setattr(control_worker.os, "sched_getaffinity", lambda _pid: {0, 1, 2, 3}, raising=False)
    monkeypatch.setattr(
        control_worker.os,
        "sched_setaffinity",
        lambda _pid, mask: set_aff_calls.append(set(mask)),
        raising=False,
    )
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: {0, 1, 2, 3})
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: {0, 1, 2, 3})
    real_open = builtins.open
    monkeypatch.setattr(
        builtins,
        "open",
        lambda p, *a, **kw: (
            mock_open(read_data="0-3\n")()
            if p == "/sys/devices/system/cpu/online"
            else (mock_open(read_data="\n")() if p == "/sys/devices/system/cpu/isolated" else real_open(p, *a, **kw))
        ),
    )
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(ov_4))
    for disabled_val in ("off", "OFF", "none", "false", ""):
        set_aff_calls.clear()
        monkeypatch.setenv("HC_CONTROL_CPU", disabled_val)
        control_worker.run_control_worker({}, {}, None, parent_liveness_cls=object)
        assert set_aff_calls == [], f"unexpected sched_setaffinity({set_aff_calls}) for HC_CONTROL_CPU={disabled_val!r}"
    assert host_ran[0] == 5


def test_round9_topology_off_none_cgroup_v1_root_autotune_physical_gate_and_rt_fence(
    tmp_path: Path, monkeypatch
):
    import builtins
    from unittest.mock import mock_open
    from middleware.core.control import control_worker
    from middleware.core.media import camera_process
    from middleware.core.recording import mcap_writer_worker, publication_capture
    from tools.diagnostics import hc_rt_cpu_fence
    from tools.runtime.cpu_topology import load_cpu_topology
    from tools.runtime.process_policy import resolve_role_policy

    repo_root = Path(__file__).resolve().parents[1]

    # 1. [P1 二.1 & 三.4] HC_V23_CPU=off & HC_CONTROL_CPU=off -> load_cpu_topology returns None (never 2/3),
    # process_policy marks solver_rt/control_rt disabled=True without degrading, artifact_worker handles None,
    # and use_mode_first ignores auto-exported generic os.environ vars!
    off_topo_file = tmp_path / "off_topo.env"
    off_topo_file.write_text(
        'HC_TOPOLOGY_MIN_CORES="12"\n'
        'HC_V23_CPU="off"\n'
        'HC_CONTROL_CPU="off"\n',
        encoding="utf-8",
    )
    for k in list(os.environ):
        if k.startswith("HC_"):
            monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(off_topo_file))
    loaded_off = load_cpu_topology(has_ethercat_master=False)
    assert loaded_off.v23_cpu is None
    assert loaded_off.control_cpu is None

    twelve = set(range(12))
    ctrl_pol = resolve_role_policy("control_rt", topology=loaded_off, online_cpus=twelve)
    v23_pol = resolve_role_policy("solver_rt", topology=loaded_off, online_cpus=twelve)
    art_pol = resolve_role_policy("artifact_worker", topology=loaded_off, online_cpus=twelve, allowed_cpus=twelve)
    assert ctrl_pol.disabled is True and ctrl_pol.degraded is False and ctrl_pol.cpus == frozenset()
    assert v23_pol.disabled is True and v23_pol.degraded is False and v23_pol.cpus == frozenset()
    assert art_pol.cpus == frozenset({11})

    # Env override HC_V23_CPU="off" also beats file HC_V23_CPU="2" and returns None!
    pinned_file = tmp_path / "pinned_topo.env"
    pinned_file.write_text('HC_V23_CPU="2"\nHC_CONTROL_CPU="3"\n', encoding="utf-8")
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(pinned_file))
    monkeypatch.setenv("HC_V23_CPU", "none")
    monkeypatch.setenv("HC_CONTROL_CPU", "FALSE")
    loaded_env_off = load_cpu_topology(has_ethercat_master=False)
    assert loaded_env_off.v23_cpu is None
    assert loaded_env_off.control_cpu is None
    monkeypatch.delenv("HC_V23_CPU", raising=False)
    monkeypatch.delenv("HC_CONTROL_CPU", raising=False)

    # control_worker with NO HC_CONTROL_CPU in os.environ + HC_CONTROL_CPU="off" in topology file
    # must NOT pin or strip CPU 3 even on a 12-core host!
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(off_topo_file))
    cw_aff_calls: list[set[int]] = []
    monkeypatch.setattr(control_worker.os, "sched_getaffinity", lambda _pid: set(twelve), raising=False)
    monkeypatch.setattr(
        control_worker.os,
        "sched_setaffinity",
        lambda _pid, mask: cw_aff_calls.append(set(mask)),
        raising=False,
    )
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(twelve))
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: set(twelve))
    real_open = builtins.open
    monkeypatch.setattr(
        builtins,
        "open",
        lambda p, *a, **kw: (
            mock_open(read_data="0-11\n")()
            if p == "/sys/devices/system/cpu/online"
            else (mock_open(read_data="\n")() if p == "/sys/devices/system/cpu/isolated" else real_open(p, *a, **kw))
        ),
    )
    assert control_worker._pin_control_actor_cpu() == (None, None, None)
    assert cw_aff_calls == []
    monkeypatch.setattr(builtins, "open", real_open)

    # use_mode_first must NOT fall back to stale STD auto-exported os.environ vars when X1L activates
    # and topology file omits HC_X1L_* keys!
    empty_file = tmp_path / "empty_topo.env"
    empty_file.write_text("# empty local override\n", encoding="utf-8")
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(empty_file))
    monkeypatch.setenv("HC_TOPOLOGY_DERIVED_MODE", "std")
    monkeypatch.setenv("HC_TOPOLOGY_EXPLICIT_GENERIC", "0")
    monkeypatch.setenv("HC_MARVIN_RT_CPU", "1")
    monkeypatch.setenv("HC_RT_EXCLUSIVE_CPUS", "1-3")
    monkeypatch.setenv("HC_SUPPORT_CPUS", "4-6")
    monkeypatch.setenv("HC_X1_SUPPORT_CPUS", "4-6")
    monkeypatch.setenv(
        "HC_TOPOLOGY_AUTO_EXPORTS",
        "HC_MARVIN_RT_CPU=1\nHC_RT_EXCLUSIVE_CPUS=1-3\nHC_SUPPORT_CPUS=4-6\nHC_X1_SUPPORT_CPUS=4-6",
    )
    x1l_from_std_env = load_cpu_topology(has_ethercat_master=True, prefer_mode_specific=True)
    assert x1l_from_std_env.marvin_rt_cpu == 4
    assert x1l_from_std_env.rt_exclusive_cpus == {1, 2, 3, 4}
    assert x1l_from_std_env.support_cpus == {5, 6}

    # 2. [P1 二.2, 二.4, 三.4] common_env.sh:
    # - _hc_parse_cpu_spec rejects ",", "", "1,", ",1", and wildcard "*" without glob expansion!
    # - Unset HOME under `set -euo pipefail` works via BASH_SOURCE[0] fallback!
    # - Docker `--cgroupns=private` cgroup v1 root (`5:cpuset:/`) reads `${cg_root}/cpuset/cpuset.cpus`!
    glob_dir = tmp_path / "glob_trap"
    glob_dir.mkdir()
    (glob_dir / "0").write_text("", encoding="utf-8")
    (glob_dir / "1").write_text("", encoding="utf-8")

    cg_v1_root = tmp_path / "cg_v1_private"
    (cg_v1_root / "cpuset").mkdir(parents=True)
    (cg_v1_root / "cpuset" / "cpuset.cpus").write_text("0-3\n", encoding="utf-8")
    proc_cg_v1 = tmp_path / "proc_cgroup_v1_root"
    proc_cg_v1.write_text("5:cpuset:/\n1:name=systemd:/\n", encoding="utf-8")
    online_12_file = tmp_path / "online_12"
    online_12_file.write_text("0-11\n", encoding="utf-8")

    sh_check = r'''
set -euo pipefail
cd "$2"
unset HOME
source "$1/tools/runtime/common_env.sh"
for bad in "" "," ",,," "1," ",1" "1,,2" "*" "?"; do
  if _hc_parse_cpu_spec "$bad" >/dev/null 2>&1; then
    echo "UNEXPECTED_OK:$bad"
    exit 1
  fi
done
FOUND_NO_ROOT="$(hc_find_cpu_topology_file "")"
[[ -n "$FOUND_NO_ROOT" ]]
export _HC_PROC_CGROUP_FILE="$3"
export _HC_CGROUP_ROOT_DIR="$4"
export _HC_CPU_ONLINE_FILE="$5"
CG_SPEC="$(_hc_read_cgroup_cpuset_spec)"
hc_load_cpu_topology ""
printf '%s|%s\n' "$CG_SPEC" "$HC_TOPOLOGY_ACTIVE"
'''
    sh_res = subprocess.run(
        [
            "bash",
            "-c",
            sh_check,
            "--",
            str(repo_root),
            str(glob_dir),
            str(proc_cg_v1),
            str(cg_v1_root),
            str(online_12_file),
        ],
        env={k: v for k, v in os.environ.items() if not k.startswith("HC_") and k != "HOME"},
        capture_output=True,
        text=True,
        check=True,
    )
    assert sh_res.stdout.strip().splitlines()[-1] == "0-3|0"

    # Direct invocation of run_generic_controller.sh (WITHOUT pre-sourcing common_env.sh!) loads
    # runtime/cpu_topology.local.env and skips taskset when HC_V23_CPU is outside current affinity (e.g. CPU 99)!
    fake_proj = tmp_path / "fake_proj_r9"
    (fake_proj / "tools" / "runtime").mkdir(parents=True)
    (fake_proj / "runtime").mkdir(parents=True)
    (fake_proj / "adapters" / "v23" / "cpp" / "build").mkdir(parents=True)
    for rel in ("tools/runtime/common_env.sh", "tools/runtime/motion_paths.sh", "run_generic_controller.sh"):
        dst = fake_proj / rel
        dst.write_text((repo_root / rel).read_text(encoding="utf-8"), encoding="utf-8")
        dst.chmod(0o755)
    (fake_proj / "runtime" / "cpu_topology.local.env").write_text(
        'HC_TOPOLOGY_MIN_CORES="12"\nHC_V23_CPU="99"\n',
        encoding="utf-8",
    )
    dummy_v23 = fake_proj / "adapters" / "v23" / "cpp" / "build" / "controller_v2_3_ros2_cpp"
    dummy_v23.write_text("#!/usr/bin/env bash\nprintf 'DIRECT_OK:%s\\n' \"$1\"\n", encoding="utf-8")
    dummy_v23.chmod(0o755)
    dummy_cfg = tmp_path / "controller_r9.yml"
    dummy_cfg.write_text("robot: x1\n", encoding="utf-8")
    direct_res = subprocess.run(
        [str(fake_proj / "run_generic_controller.sh"), "--run"],
        env={
            **{k: v for k, v in os.environ.items() if not k.startswith("HC_")},
            "HC_MOTION_CPP_BIN": str(tmp_path / "missing_motion_bin"),
            "HC_CONTROLLER_CONFIG": str(dummy_cfg),
            "HC_ROBOT_CONFIG_ROOT": str(repo_root / "adapters" / "robots"),
            "HC_ROBOT_NAME": "x1",
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert f"DIRECT_OK:{dummy_cfg}" in direct_res.stdout

    # 3. [P1 二.3] Auto-exported topology vars when HC_TOPOLOGY_ACTIVE=0 do NOT break fallbacks in
    # mcap_writer_worker, camera_process, or publication_capture!
    for k in list(os.environ):
        if k.startswith("HC_"):
            monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("HC_TOPOLOGY_ACTIVE", "0")
    monkeypatch.setenv("HC_RECORDING_CPUS", "8-11")
    monkeypatch.setenv("HC_CONTROL_CPU", "3")
    monkeypatch.setenv("HC_SUPPORT_CPUS", "4-6")
    monkeypatch.setenv("HC_MEDIA_CPUS", "8-11")
    monkeypatch.setenv("HC_WEBRTC_NICE", "-2")
    monkeypatch.setenv(
        "HC_TOPOLOGY_AUTO_EXPORTS",
        "HC_RECORDING_CPUS=8-11\nHC_CONTROL_CPU=3\nHC_SUPPORT_CPUS=4-6\nHC_MEDIA_CPUS=8-11\nHC_WEBRTC_NICE=-2",
    )
    # 6-core host {0..5}: mcap_writer_worker falls back to "auto" -> {1, 2, 3, 4} (excludes 0 and max=5)!
    assert mcap_writer_worker._resolve_recording_cpu_affinity(
        {0, 1, 2, 3, 4, 5}, cpu_count=6, isolated_text=""
    ) == {1, 2, 3, 4}
    # Unpartitioned camera worker falls back to nice +5 instead of -2!
    assert camera_process._resolve_camera_worker_nice() == 5
    # Explicit user HC_WEBRTC_NICE=-4 is still honored even when HC_TOPOLOGY_ACTIVE=0!
    monkeypatch.setenv("HC_WEBRTC_NICE", "-4")
    assert camera_process._resolve_camera_worker_nice() == -4
    # Malformed HC_SUPPORT_CPUS does not crash publication_capture._pin_recorder_thread!
    monkeypatch.setenv("HC_SUPPORT_CPUS", "invalid-spec")
    dummy_tap = publication_capture.PublicationCapture.__new__(publication_capture.PublicationCapture)
    dummy_tap._pin_recorder_thread()

    # 4. [P1 二.5] auto_tune_hardware: 4C/8T and 5C/10T keep HC_TOPOLOGY_MIN_CORES="12" & V23/CONTROL="off"
    # (never cramming cameras/encoding/recording into a single hyperthread), and main() passes cgroup cpuset!
    for phys_n in (4, 5):
        sys_smt = tmp_path / f"sys_{phys_n}c_{phys_n * 2}t"
        sys_smt.mkdir()
        (sys_smt / "online").write_text(f"0-{phys_n * 2 - 1}\n", encoding="utf-8")
        for p_idx in range(phys_n):
            _write_sysfs_cpu(sys_smt, p_idx, core_id=p_idx, siblings=f"{p_idx},{p_idx + phys_n}", max_freq_khz=3_500_000)
            _write_sysfs_cpu(sys_smt, p_idx + phys_n, core_id=p_idx, siblings=f"{p_idx},{p_idx + phys_n}", max_freq_khz=3_500_000)
        t_smt = ath.detect_cpu_topology(sys_smt)
        p_smt = ath.plan_resource_allocation(t_smt, has_ethercat=True)
        assert p_smt["env"]["HC_TOPOLOGY_MIN_CORES"] == "12"
        assert p_smt["env"]["HC_V23_CPU"] == "off"
        assert p_smt["env"]["HC_CONTROL_CPU"] == "off"

    seen_allowed_box: list[set[int] | None] = []
    orig_detect_topo = ath.detect_cpu_topology
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: {0, 1})
    monkeypatch.setattr(
        ath,
        "detect_cpu_topology",
        lambda *a, allowed_cpus=None, **kw: (seen_allowed_box.append(allowed_cpus) or orig_detect_topo(sys_smt, allowed_cpus=allowed_cpus)),
    )
    assert ath.main(["--no-encoder-smoke", "--json"]) == 0
    assert seen_allowed_box == [{0, 1}]

    # 5. [P1 二.6] hc_rt_cpu_fence: PROTECTED_COMMS has controller_v2_3, sweep_once gates on min_cores,
    # and empty cam_target (HC_MEDIA_CPUS=off) never calls sched_setaffinity(tid, set())!
    assert "controller_v2_3" in hc_rt_cpu_fence.PROTECTED_COMMS
    fence_set_calls: list[tuple[int, set[int]]] = []
    monkeypatch.setattr(
        hc_rt_cpu_fence.os,
        "sched_setaffinity",
        lambda pid, mask: fence_set_calls.append((pid, set(mask))),
        raising=False,
    )
    # Online cores (4) < min_cores (12) -> immediate no-op!
    assert (
        hc_rt_cpu_fence.sweep_once(
            {
                "min_cores": 12,
                "online_cores": {0, 1, 2, 3},
                "cam_target": {8, 9, 10, 11},
                "safe_system_cores": {0},
                "rt_exclusive_cores": {1, 2, 3},
                "system_forbidden_cores": {1, 2, 3},
            }
        )
        == 0
    )
    assert fence_set_calls == []

    # Fake /proc tree with camera_driver + controller_v2_3 under online=12, cam_target=set() (HC_MEDIA_CPUS=off):
    fake_proc = tmp_path / "fake_proc"
    cam_p = fake_proc / "101" / "task" / "101"
    cam_p.mkdir(parents=True)
    (fake_proc / "101" / "cmdline").write_bytes(b"/usr/bin/camera_driver\x00--fps=30\x00")
    (cam_p / "comm").write_text("camera_driver\n", encoding="utf-8")
    v23_p = fake_proc / "102" / "task" / "102"
    v23_p.mkdir(parents=True)
    (fake_proc / "102" / "cmdline").write_bytes(b"/opt/HC-teleop-robotic/adapters/v23/cpp/build/controller_v2_3_ros2_cpp\x00")
    (v23_p / "comm").write_text("controller_v2_3\n", encoding="utf-8")

    real_listdir = hc_rt_cpu_fence.os.listdir
    monkeypatch.setattr(
        hc_rt_cpu_fence.os,
        "listdir",
        lambda p: ["101", "102"] if str(p) == "/proc" else (["101"] if "101/task" in str(p) else (["102"] if "102/task" in str(p) else real_listdir(p))),
    )
    monkeypatch.setattr(hc_rt_cpu_fence, "Path", lambda p: fake_proc if str(p) == "/proc" else Path(p))
    monkeypatch.setattr(hc_rt_cpu_fence.os, "sched_getaffinity", lambda tid: {2} if tid == 102 else {0, 1, 2, 3}, raising=False)
    moved_n = hc_rt_cpu_fence.sweep_once(
        {
            "min_cores": 12,
            "online_cores": set(range(12)),
            "cam_target": set(),  # HC_MEDIA_CPUS=off -> empty set!
            "safe_system_cores": {0, 8, 9, 10, 11},
            "rt_exclusive_cores": {1, 2, 3},
            "system_forbidden_cores": {1, 2, 3, 4, 5, 6, 7},
        }
    )
    assert moved_n == 0
    assert fence_set_calls == []


def test_blind_review1_topology_support_off_disjoint_recording_nohz_and_fence(tmp_path: Path, monkeypatch):
    import builtins
    import subprocess
    import threading
    import time
    from unittest.mock import mock_open
    from middleware.core.control import control_worker
    from middleware.core.control.system_metrics import SystemPerformanceSampler, _summarize_media
    from middleware.core.diagnostic_logs import DiagnosticLogs
    from middleware.core.media.camera_process import CameraProcessService
    from middleware.core.recording.mcap_writer_worker import _resolve_recording_cpu_affinity
    from tools.diagnostics import auto_tune_hardware as ath
    from tools.diagnostics import hc_rt_cpu_fence
    from tools.runtime.cpu_topology import load_cpu_topology, parse_cpu_list, parse_env_file
    from tools.runtime.process_policy import resolve_role_policy

    repo_root = Path(__file__).resolve().parents[1]

    # 1. [P1-7.1 & P2-5.3] Real bash execution: HC_SUPPORT_CPUS=off normalizes HC_TELEOP_CPU=off
    # so untouched adapters/start.sh _resolve_teleop_cpu NEVER prints "off"; intra-token whitespace "1 2"
    # is rejected instead of concatenating into "12"; and run_generic_controller.sh _resolve_v23_cpu
    # honors explicit HC_V23_CPU="" as disabled AND escapes HC_MEDIA_CPUS when HC_SUPPORT_CPUS=off!
    clean_bash_env = {
        k: v for k, v in os.environ.items() if not k.startswith("HC_")
    }
    clean_bash_env["PATH"] = f"/usr/bin:/bin:{os.environ.get('PATH', '')}"
    empty_topo = tmp_path / "empty_topo.env"
    empty_topo.write_text("# clean\n", encoding="utf-8")
    clean_bash_env["HC_CPU_TOPOLOGY_FILE"] = str(empty_topo)

    teleop_off_script = f"""
set -euo pipefail
warn() {{ :; }}
source "{repo_root}/tools/runtime/common_env.sh"
source <(sed -n '/^_resolve_teleop_cpu()/,/^}}/p' "{repo_root}/adapters/start.sh")
export HC_SUPPORT_CPUS=off
hc_load_cpu_topology "{repo_root}"
printf 'auto=%s|' "$(_resolve_teleop_cpu)"
export HC_SUPPORT_CPUS=off
export HC_TELEOP_CPU=1
hc_load_cpu_topology "{repo_root}"
printf 'rt1=%s|' "$(_resolve_teleop_cpu)"
if _hc_parse_cpu_spec "1 2" >/dev/null 2>&1; then
  printf 'ws=BAD'
else
  printf 'ws=REJECTED'
fi
"""
    res_sh = subprocess.run(
        ["bash", "-c", teleop_off_script],
        env=clean_bash_env,
        capture_output=True,
        text=True,
        check=True,
    )
    assert res_sh.stdout == "auto=|rt1=|ws=REJECTED"

    v23_empty_script = f"""
set -euo pipefail
export HC_V23_CPU=""
PROJECT_ROOT="{repo_root}"
_HC_CALLER_V23_SET="${{HC_V23_CPU+1}}"
_HC_CALLER_V23_RAW="${{HC_V23_CPU-}}"
source "{repo_root}/tools/runtime/common_env.sh"
hc_load_cpu_topology "{repo_root}"
if [[ "${{_HC_CALLER_V23_SET}}" == "1" && -z "${{_HC_CALLER_V23_RAW//[[:space:]]/}}" ]]; then
  export HC_V23_CPU="off"
fi
source <(sed -n '/^_resolve_v23_cpu()/,/^}}/p' "{repo_root}/run_generic_controller.sh")
printf 'v23=%s' "$(_resolve_v23_cpu)"
"""
    res_v23 = subprocess.run(
        ["bash", "-c", v23_empty_script],
        env=clean_bash_env,
        capture_output=True,
        text=True,
        check=True,
    )
    assert res_v23.stdout == "v23="

    # 2. [P1-7.2] Disjoint HC_MEDIA_CPUS=8-9 and HC_RECORDING_CPUS=10-11 / HC_TRANSCODE_CPUS=10-11
    # must escape inherited media taskset {8, 9} onto {10, 11}!
    for k in list(os.environ):
        if k.startswith("HC_"):
            monkeypatch.delenv(k, raising=False)
    disjoint_env = tmp_path / "disjoint.env"
    disjoint_env.write_text(
        "export HC_TOPOLOGY_MIN_CORES=12\r\n"
        "export HC_MEDIA_CPUS=8-9\r\n"
        "export HC_RECORDING_CPUS=10-11\r\n"
        "export HC_SAFE_SYSTEM_CPUS=0,8-11\r\n",
        encoding="utf-8",
    )
    parsed_disjoint = parse_env_file(disjoint_env)
    assert parsed_disjoint["HC_RECORDING_CPUS"] == "10-11"
    with pytest.raises(ValueError):
        parse_cpu_list(",")
    with pytest.raises(ValueError):
        parse_cpu_list("1,,2")

    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(disjoint_env))
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(range(12)))
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: set(range(12)))
    monkeypatch.setattr("tools.runtime.process_policy.os.sched_getaffinity", lambda _pid: {8, 9}, raising=False)

    pol_reader = resolve_role_policy("recording_reader_media")
    pol_writer = resolve_role_policy("recording_writer")
    pol_art = resolve_role_policy("artifact_worker")
    assert pol_reader.cpus == frozenset({10, 11}) and not pol_reader.degraded
    assert pol_writer.cpus == frozenset({10, 11}) and not pol_writer.degraded
    assert pol_art.cpus == frozenset({11}) and pol_art.transcode_pool_cpus == frozenset({10, 11})

    monkeypatch.setenv("HC_RECORDING_CPUS", "10-11")
    monkeypatch.setattr("middleware.core.recording.mcap_writer_worker.os.sched_getaffinity", lambda _pid: {8, 9}, raising=False)
    assert _resolve_recording_cpu_affinity(cpu_count=12) == {10, 11}

    # 3. [P1-7.3 & P2-5.2] Partial generic override HC_SUPPORT_CPUS=5-6 must NOT strip X1L CPU 4 protection!
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(empty_topo))
    monkeypatch.setenv("HC_TOPOLOGY_EXPLICIT_GENERIC", "0")
    monkeypatch.setenv("HC_TOPOLOGY_DERIVED_MODE", "std")
    monkeypatch.setenv("HC_SUPPORT_CPUS", "5-6")
    monkeypatch.setenv("HC_MARVIN_RT_CPU", "1")
    monkeypatch.setenv("HC_RT_EXCLUSIVE_CPUS", "1-3")
    monkeypatch.setenv(
        "HC_TOPOLOGY_AUTO_EXPORTS",
        "HC_MARVIN_RT_CPU=1\nHC_RT_EXCLUSIVE_CPUS=1-3",
    )
    x1l_topo = load_cpu_topology(has_ethercat_master=True)
    assert x1l_topo.support_cpus == {5, 6}
    assert x1l_topo.marvin_rt_cpu == 4
    assert x1l_topo.rt_exclusive_cpus == {1, 2, 3, 4}

    # qos_observer on X1L with isolcpus=1-3 must NOT include RT CPU 4!
    pol_qos = resolve_role_policy(
        "qos_observer",
        topology=x1l_topo,
        online_cpus=set(range(12)),
        allowed_cpus={2},
        cpuset_cpus=set(range(12)),
        isolated_cpus={1, 2, 3},
    )
    assert 4 not in pol_qos.cpus
    assert {1, 2, 3, 4}.isdisjoint(pol_qos.cpus)

    # HC_CONTROL_CPU=auto in os.environ must respect HC_CONTROL_CPU=off in cpu_topology.local.env!
    off_ctrl_env = tmp_path / "ctrl_off.env"
    off_ctrl_env.write_text("HC_CONTROL_CPU=off\n", encoding="utf-8")
    for k in list(os.environ):
        if k.startswith("HC_"):
            monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(off_ctrl_env))
    monkeypatch.setenv("HC_CONTROL_CPU", "auto")
    real_open = builtins.open
    monkeypatch.setattr(
        builtins,
        "open",
        lambda p, *a, **kw: (
            mock_open(read_data="0-11\n")()
            if p == "/sys/devices/system/cpu/online"
            else (mock_open(read_data="1-3\n")() if p == "/sys/devices/system/cpu/isolated" else real_open(p, *a, **kw))
        ),
    )
    assert control_worker._pin_control_actor_cpu() == (None, None, None)
    monkeypatch.setattr(builtins, "open", real_open)

    # 4. [P1-7.4] hc_rt_cpu_fence protects openarmx/humanoid_driver/control_v2_3_ros2.py/SCHED_FIFO,
    # evicts intruder pinned inside forbidden {2} onto safe_system_cores, and gates print_status() on min_cores!
    assert hc_rt_cpu_fence._is_protected_rt_tid(200, 200, "openarmx_hc_rob", "/opt/openarmx_hc_robot_adapter")
    assert hc_rt_cpu_fence._is_protected_rt_tid(201, 201, "humanoid_driver", "/opt/humanoid_driver_runtime_node")
    assert hc_rt_cpu_fence._is_protected_rt_tid(202, 202, "python3", "/usr/bin/python3 adapters/v23/control_v2_3_ros2.py")
    assert not hc_rt_cpu_fence._is_protected_rt_tid(203, 203, "python3", "/usr/bin/python3 rogue_script.py")

    fp2 = tmp_path / "fake_proc_evict"
    (fp2 / "301" / "task" / "301").mkdir(parents=True)
    (fp2 / "301" / "cmdline").write_bytes(b"/usr/bin/python3\x00rogue.py\x00")
    (fp2 / "301" / "task" / "301" / "comm").write_text("python3\n", encoding="utf-8")
    evicted_calls: list[tuple[int, set[int]]] = []
    monkeypatch.setattr(
        hc_rt_cpu_fence.os,
        "listdir",
        lambda p: ["301"] if str(p) == "/proc" or "301/task" in str(p) else [],
    )
    monkeypatch.setattr(hc_rt_cpu_fence, "Path", lambda p: fp2 if str(p) == "/proc" else Path(p))
    monkeypatch.setattr(hc_rt_cpu_fence.os, "sched_getaffinity", lambda _tid: {2}, raising=False)
    monkeypatch.setattr(hc_rt_cpu_fence.os, "sched_getscheduler", lambda _tid: 0, raising=False)
    monkeypatch.setattr(
        hc_rt_cpu_fence.os,
        "sched_setaffinity",
        lambda tid, mask: evicted_calls.append((tid, set(mask))),
        raising=False,
    )
    assert (
        hc_rt_cpu_fence.sweep_once(
            {
                "min_cores": 12,
                "online_cores": set(range(12)),
                "cam_target": {8, 9, 10, 11},
                "safe_system_cores": {0, 8, 9, 10, 11},
                "rt_exclusive_cores": {1, 2, 3},
                "system_forbidden_cores": {1, 2, 3, 4, 5, 6, 7},
            }
        )
        == 1
    )
    assert evicted_calls == [(301, {0, 8, 9, 10, 11})]

    monkeypatch.setattr(hc_rt_cpu_fence, "_detect_effective_online_cpus", lambda: {0, 1, 2, 3})
    monkeypatch.setattr(
        hc_rt_cpu_fence,
        "_resolve_fence_policy",
        lambda: {
            "source_file": "test",
            "min_cores": 12,
            "has_ethercat_master": False,
            "fence_daemon_cpu": 0,
            "rt_exclusive_cores": {1, 2, 3},
            "support_cores": {4, 5, 6},
            "dataset_cores": {7},
            "cam_target": {8, 9, 10, 11},
            "safe_system_cores": {0, 8, 9, 10, 11},
            "system_forbidden_cores": {1, 2, 3, 4, 5, 6, 7},
            "fmt": lambda s: ",".join(map(str, sorted(s))),
        },
    )
    assert hc_rt_cpu_fence.print_status() == 0

    # 5. [P1-8 & P2-4.1..2 & P2-5.1] nohz_full /proc/stat idle regression, crashed camera metrics,
    # diagnostic self-echo / [Clear Arm Error] classification, and Turbo Max 3.0 + 6C/12T + non-0 cpuset!
    fake_proc_stat = tmp_path / "proc_nohz"
    (fake_proc_stat / "pressure").mkdir(parents=True)
    (fake_proc_stat / "stat").write_text(
        "cpu  100 0 50 10000 10 0 0 0\n"
        "cpu0 50 0 25 5000 5 0 0 0\n"
        "cpu2 10 0 5 5000 5 0 0 0\n",
        encoding="utf-8",
    )
    clk = [100.0]
    sampler = SystemPerformanceSampler(fake_proc_stat, min_interval_sec=0.0, clock=lambda: clk[0])
    sampler.sample()
    # 1.0s later (100 ticks): cpu2 busy +2 ticks, but tickless idle regressed by -3 (5000 -> 4997)!
    clk[0] = 101.0
    (fake_proc_stat / "stat").write_text(
        "cpu  112 0 50 10090 10 0 0 0\n"
        "cpu0 60 0 25 5090 5 0 0 0\n"
        "cpu2 12 0 5 4997 5 0 0 0\n",
        encoding="utf-8",
    )
    snap_nohz = sampler.sample()
    assert snap_nohz["cpu"]["sampled"] is True
    assert snap_nohz["cpu"]["peak_pct"] < 20.0  # cpu0=10%, cpu2=2% (NEVER 100%!)

    # Crashed / stale camera stream must zero out encode_ms and report media.active == False
    cam_svc = CameraProcessService.__new__(CameraProcessService)
    cam_svc._lock = threading.Lock()
    cam_svc._status = {"state": "error", "webrtc_encode_ms": 42.0, "webrtc_submit_to_transport_p99_ms": 88.0}
    cam_svc._status_at = time.monotonic()
    st_err = cam_svc.status()
    assert st_err["webrtc_encode_ms"] == 0.0
    assert st_err["webrtc_submit_to_transport_p99_ms"] == 0.0
    med_err = _summarize_media({"state": "error", "streams": [st_err]})
    assert med_err["active"] is False and med_err["encode_ms"] == 0.0

    # DiagnosticLogs: timestamp-prefixed [HC-DIAG ERROR] dropped, [Clear Arm Error] -> info, mark_runtime_restart()
    from middleware.core.diagnostic_logs import _filter_journal_message, _infer_text_level
    dlog = DiagnosticLogs(tmp_path, log_dir=tmp_path / "dlogs", terminal_echo=False)
    assert _filter_journal_message("2026-12-26 22:00:00 [HC-DIAG ERROR] [hardware] echoed fault") == ""
    assert _infer_text_level("[Clear Arm Error] both sides acknowledged") == "info"
    assert _infer_text_level("[my_node WARN] loop jitter") == "warning"
    assert _infer_text_level("[camera: error] frame dropped") == "error"
    dlog._append(dlog._normalize({"kind": "journald", "source": "journald:hc-hardware", "subsystem": "hardware", "payload": {"level": "error", "message": "[camera: error] frame dropped"}}), persist=False)
    assert dlog._summary(list(dlog._entries))[0]["recent_errors"] == 1
    dlog.mark_runtime_restart()
    assert dlog._summary(list(dlog._entries), min_recent_id=dlog._recent_error_floor_id)[0]["recent_errors"] == 0

    # Turbo Boost Max 3.0 (5.8 GHz favored P + 5.0 GHz normal P + 3.8 GHz E) & 6C/12T & non-0 cpuset
    sys_tm3 = tmp_path / "sys_tm3"
    sys_tm3.mkdir()
    (sys_tm3 / "online").write_text("0-11\n", encoding="utf-8")
    for cid in range(2):
        _write_sysfs_cpu(sys_tm3, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=5_800_000)
    for cid in range(2, 8):
        _write_sysfs_cpu(sys_tm3, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=5_000_000)
    for cid in range(8, 12):
        _write_sysfs_cpu(sys_tm3, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_800_000)
    topo_tm3 = ath.detect_cpu_topology(sys_tm3)
    assert topo_tm3["p_cores"] == list(range(8))
    assert topo_tm3["e_cores"] == [8, 9, 10, 11]

    sys_6c12t = tmp_path / "sys_6c12t"
    sys_6c12t.mkdir()
    (sys_6c12t / "online").write_text("0-11\n", encoding="utf-8")
    for core_idx in range(6):
        a, b = core_idx, core_idx + 6
        _write_sysfs_cpu(sys_6c12t, a, core_id=core_idx, siblings=f"{a},{b}", max_freq_khz=4_400_000)
        _write_sysfs_cpu(sys_6c12t, b, core_id=core_idx, siblings=f"{a},{b}", max_freq_khz=4_400_000)
    plan_6c12t = ath.plan_resource_allocation(ath.detect_cpu_topology(sys_6c12t))
    media_6c12t = parse_cpu_list(plan_6c12t["env"]["HC_MEDIA_CPUS"])
    assert len(media_6c12t) >= 2
    assert media_6c12t.isdisjoint(parse_cpu_list(plan_6c12t["env"]["HC_X1L_RT_EXCLUSIVE_CPUS"]))

    topo_non0 = ath.detect_cpu_topology(sys_tm3, allowed_cpus=set(range(4, 12)))
    plan_non0 = ath.plan_resource_allocation(topo_non0)
    assert plan_non0["env"]["HC_FENCE_DAEMON_CPU"] == "4"


def test_blind_review2_topology_autotune_metrics_camera_and_controller(tmp_path: Path, monkeypatch):
    import builtins
    import inspect
    import os
    import subprocess
    import time
    from unittest.mock import mock_open

    from middleware.core.control.system_metrics import SystemPerformanceSampler
    from middleware.core.media.camera_process import CameraProcessService
    from middleware.core.recording import background_process as bg
    from middleware.core.recording import mcap_writer_worker as mww
    from middleware.core.recording import publication_capture as pub_cap
    from middleware.core.recording import ros_recording_executor as rre
    from tools.diagnostics import auto_tune_hardware as ath
    from tools.diagnostics import hc_rt_cpu_fence
    from tools.runtime.cpu_topology import load_cpu_topology, parse_cpu_list
    from tools.runtime.process_policy import resolve_role_policy

    repo_root = Path(__file__).resolve().parents[1]

    # 1. [P1-10 & P2-9] auto_tune_hardware:
    # (a) HC_{STD,X1L}_RT_EXCLUSIVE_CPUS MUST include SMT sibling threads of RT cores!
    # (b) _split_remaining MUST keep SMT sibling pairs on the same physical core together!
    sys_smt = tmp_path / "sys_smt_16"
    sys_smt.mkdir()
    (sys_smt / "online").write_text("0-15\n", encoding="utf-8")
    for core_idx in range(8):
        a, b = 2 * core_idx, 2 * core_idx + 1
        _write_sysfs_cpu(sys_smt, a, core_id=core_idx, siblings=f"{a},{b}", max_freq_khz=4_500_000)
        _write_sysfs_cpu(sys_smt, b, core_id=core_idx, siblings=f"{a},{b}", max_freq_khz=4_500_000)
    topo_smt = ath.detect_cpu_topology(sys_smt)
    plan_smt = ath.plan_resource_allocation(topo_smt)
    std_rt_excl = parse_cpu_list(plan_smt["env"]["HC_STD_RT_EXCLUSIVE_CPUS"])
    x1l_rt_excl = parse_cpu_list(plan_smt["env"]["HC_X1L_RT_EXCLUSIVE_CPUS"])
    sib_map = {c["cpu_id"]: set(c["siblings"]) for c in topo_smt["cpus"]}
    for cid in list(std_rt_excl):
        assert sib_map[cid] <= std_rt_excl, f"missing SMT sibling of RT core {cid} in HC_STD_RT_EXCLUSIVE_CPUS"
    for cid in list(x1l_rt_excl):
        assert sib_map[cid] <= x1l_rt_excl, f"missing SMT sibling of RT core {cid} in HC_X1L_RT_EXCLUSIVE_CPUS"
    # Verify media, dataset, support pools never split an SMT sibling pair across pools!
    media_pool = parse_cpu_list(plan_smt["env"]["HC_MEDIA_CPUS"])
    dataset_pool = parse_cpu_list(plan_smt["env"]["HC_DATASET_CPUS"])
    support_pool = parse_cpu_list(plan_smt["env"]["HC_STD_SUPPORT_CPUS"])
    for pool in (media_pool, dataset_pool, support_pool):
        for cid in pool:
            assert sib_map[cid] <= pool, f"SMT pair {sib_map[cid]} split across pools!"

    # (c) ARM big.LITTLE (heterogeneous cpu_capacity) & Intel Core Ultra 3-tier (P + E + LP-E)!
    sys_arm = tmp_path / "sys_arm"
    sys_arm.mkdir()
    (sys_arm / "online").write_text("0-7\n", encoding="utf-8")
    for cid in range(4):
        _write_sysfs_cpu(sys_arm, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=2_400_000)
        (sys_arm / f"cpu{cid}" / "cpu_capacity").write_text("1024\n", encoding="utf-8")
    for cid in range(4, 8):
        _write_sysfs_cpu(sys_arm, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=1_800_000)
        (sys_arm / f"cpu{cid}" / "cpu_capacity").write_text("512\n", encoding="utf-8")
    topo_arm = ath.detect_cpu_topology(sys_arm)
    assert topo_arm["heterogeneous"] is True
    assert topo_arm["p_cores"] == [0, 1, 2, 3]
    assert topo_arm["e_cores"] == [4, 5, 6, 7]

    sys_ultra = tmp_path / "sys_ultra"
    sys_ultra.mkdir()
    (sys_ultra / "online").write_text("0-15\n", encoding="utf-8")
    # 6 P-cores @ 5.1GHz, 8 E-cores @ 3.8GHz, 2 LP-E cores @ 2.5GHz
    for cid in range(6):
        _write_sysfs_cpu(sys_ultra, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=5_100_000)
    for cid in range(6, 14):
        _write_sysfs_cpu(sys_ultra, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=3_800_000)
    for cid in range(14, 16):
        _write_sysfs_cpu(sys_ultra, cid, core_id=cid, siblings=f"{cid}", max_freq_khz=2_500_000)
    topo_ultra = ath.detect_cpu_topology(sys_ultra)
    assert topo_ultra["p_cores"] == [0, 1, 2, 3, 4, 5]
    assert topo_ultra["e_cores"] == list(range(6, 16))

    # (d) P3-12: --benchmark default work_dir is temp dir (NOT REPO_ROOT/runtime)
    bench_src = inspect.getsource(ath.run_micro_benchmark)
    assert "tempfile.gettempdir" in bench_src

    # 2. [P1-11] run_generic_controller.sh in MOTION_CPP_BIN branch MUST export HC_V23_CPU=off,
    # HC_V23_RTPRIO=0 (outside hc-rt.slice), and pass the inherited Cpus_allowed_list in
    # HC_SUPPORT_CPUS (so rt_thread_utils.hpp preserves the systemd slice mask instead of
    # falling back to hardcoded {4, 5}).
    fake_proj = tmp_path / "proj_p11"
    (fake_proj / "tools" / "runtime").mkdir(parents=True)
    (fake_proj / "middleware").mkdir(parents=True)
    (fake_proj / "install_motion" / "humanoid_motion_server" / "lib" / "humanoid_motion_server").mkdir(parents=True)
    (fake_proj / "adapters" / "robots" / "x1").mkdir(parents=True)
    for rel in ("tools/runtime/common_env.sh", "tools/runtime/motion_paths.sh", "run_generic_controller.sh"):
        dst = fake_proj / rel
        dst.write_bytes((repo_root / rel).read_bytes())
        dst.chmod(0o755)
    (fake_proj / "adapters" / "robots" / "x1" / "controller_v23.yml").write_text("joints: []\n", encoding="utf-8")
    stub_bin = fake_proj / "install_motion" / "humanoid_motion_server" / "lib" / "humanoid_motion_server" / "humanoid_motion_control_node"
    stub_bin.write_text(
        "#!/usr/bin/env bash\n"
        'printf "V23=%s RT=%s SUP=%s TOPO=%s\\n" "${HC_V23_CPU:-}" "${HC_V23_RTPRIO:-}" "${HC_SUPPORT_CPUS:-}" "${HC_TOPOLOGY_ACTIVE:-}"\n',
        encoding="utf-8",
    )
    stub_bin.chmod(0o755)
    env_p11 = {
        "PATH": "/usr/bin:/bin",
        "HOME": str(tmp_path),
        "HC_ROBOT_CONFIG_ROOT": str(fake_proj / "adapters" / "robots"),
        "HC_ROBOT_NAME": "x1",
        "HC_TOPOLOGY_MIN_CORES": "999",  # forces HC_TOPOLOGY_ACTIVE=0 regardless of host core count
        "HC_MOTION_CPP_BIN": str(stub_bin),
        "HC_CONTROLLER_CONFIG": str(fake_proj / "adapters" / "robots" / "x1" / "controller_v23.yml"),
    }
    res_p11 = subprocess.run(
        [str(fake_proj / "run_generic_controller.sh"), "--run"],
        env=env_p11,
        capture_output=True,
        text=True,
        check=True,
    )
    inherited_sup = "off"
    try:
        for line in Path("/proc/self/status").read_text(encoding="utf-8").splitlines():
            if line.startswith("Cpus_allowed_list:"):
                inherited_sup = line.split(":", 1)[1].strip() or "off"
                break
    except OSError:
        pass
    assert f"V23=off RT=0 SUP={inherited_sup} TOPO=0" in res_p11.stdout, res_p11.stdout

    # 3. [P1-12] Split HC_MEDIA_CPUS=8-9 + HC_RECORDING_CPUS=10-11 keeps SCHED_IDLE transcode pool working;
    # mcap_writer_worker auto mode uses topo.recording_cpus and never intrudes on RT cores 1..4;
    # publication_capture honors HC_SUPPORT_CPUS=off in topology file and never falls back to CPU 4!
    split_env = tmp_path / "split_media_rec.env"
    split_env.write_text("HC_MEDIA_CPUS=8-9\nHC_RECORDING_CPUS=10-11\n", encoding="utf-8")
    for k in list(os.environ):
        if k.startswith("HC_"):
            monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(split_env))
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(range(12)))
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: set(range(12)))
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: {8, 9}, raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", lambda _pid, _mask: None, raising=False)
    monkeypatch.setattr(bg, "_ensure_min_nice", lambda _t=10: None)
    online_12 = tmp_path / "online_12_p12"
    online_12.write_text("0-11\n", encoding="utf-8")
    bg._init_artifact_worker_scheduling(process_name="hc-artifact-worker", online_path=str(online_12))
    assert bg.bundle_encode_cpus({"local_robot": {"profile_id": "x1l"}}) == frozenset({10, 11})

    # mcap_writer_worker in auto mode on 12-core host without isolcpus uses topo.recording_cpus (never RT 1..4)!
    rec_aff = mww._resolve_recording_cpu_affinity(
        allowed=set(range(12)),
        cpu_count=12,
        isolated_text="",
        control_cpu_env="auto",
        recording_cpus_env="auto",
    )
    assert rec_aff == {10, 11}
    assert rec_aff.isdisjoint({1, 2, 3, 4})

    # publication_capture respects HC_SUPPORT_CPUS=off in cpu_topology.local.env (no fallback to CPU 4/5)!
    sup_off_env = tmp_path / "sup_off.env"
    sup_off_env.write_text("HC_SUPPORT_CPUS=off\n", encoding="utf-8")
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(sup_off_env))
    pub_pins: list[set[int]] = []
    monkeypatch.setattr(os, "sched_setaffinity", lambda _pid, mask: pub_pins.append(set(mask)), raising=False)
    real_open = builtins.open
    monkeypatch.setattr(
        builtins,
        "open",
        lambda p, *a, **kw: (
            mock_open(read_data="0-11\n")() if p == "/sys/devices/system/cpu/online" else real_open(p, *a, **kw)
        ),
    )
    try:
        dummy_cap = pub_cap.PublicationCapture.__new__(pub_cap.PublicationCapture)
        dummy_cap._pin_recorder_thread()
        assert pub_pins == [], f"expected no pinning when HC_SUPPORT_CPUS=off in topology file, got {pub_pins}"
    finally:
        monkeypatch.setattr(builtins, "open", real_open)

    # 4. [P2-8] system_metrics: 100% busy core with 1-jiffy nohz_full idle rollback is NOT dropped,
    # and sub-jiffy sample(force=True) preserves _prev_cores baseline!
    p_stat = tmp_path / "proc_p28"
    (p_stat / "pressure").mkdir(parents=True)
    (p_stat / "stat").write_text(
        "cpu  100 0 0 1000 0 0 0 0\n"
        "cpu0 100 0 0 1000 0 0 0 0\n",
        encoding="utf-8",
    )
    clk = [100.0]
    sp = SystemPerformanceSampler(p_stat, min_interval_sec=0.0, clock=lambda: clk[0])
    sp.sample()
    # Sub-jiffy force=True (elapsed = 0.002s < 1 jiffy): must preserve _prev_cores baseline!
    clk[0] = 100.002
    (p_stat / "stat").write_text(
        "cpu  100 0 0 1000 0 0 0 0\n"
        "cpu0 100 0 0 1000 0 0 0 0\n",
        encoding="utf-8",
    )
    snap_sub = sp.sample(force=True)
    assert snap_sub["cpu"]["sampled"] is False
    # Now 1.0s later from baseline (100 ticks), cpu0 is 100% busy (d_busy=101, 1-jiffy idle rollback 1000->999)!
    clk[0] = 101.0
    (p_stat / "stat").write_text(
        "cpu  201 0 0 999 0 0 0 0\n"
        "cpu0 201 0 0 999 0 0 0 0\n",
        encoding="utf-8",
    )
    snap_full = sp.sample()
    assert snap_full["cpu"]["sampled"] is True
    assert snap_full["cpu"]["peak_pct"] >= 99.0, snap_full["cpu"]

    # 5. [P2-9] Empty string HC_V23_CPU="" / HC_CONTROL_CPU="" disables pinning consistently,
    # and auto-exported env vars do NOT shadow hot-reloaded cpu_topology.local.env!
    hot_env = tmp_path / "hot.env"
    hot_env.write_text("HC_MEDIA_CPUS=6-7\n", encoding="utf-8")
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(hot_env))
    monkeypatch.setenv("HC_MEDIA_CPUS", "8-11")
    monkeypatch.setenv("HC_TOPOLOGY_AUTO_EXPORTS", "HC_MEDIA_CPUS=8-11")
    hot_topo = load_cpu_topology()
    assert hot_topo.media_cpus == {6, 7}, "auto-exported env var must not shadow hot-reloaded topology file"

    monkeypatch.setenv("HC_V23_CPU", "")
    monkeypatch.setenv("HC_CONTROL_CPU", "")
    empty_topo = load_cpu_topology()
    assert empty_topo.v23_cpu is None
    assert empty_topo.control_cpu is None
    pol_ctrl_empty = resolve_role_policy("control_rt", online_cpus=set(range(12)), allowed_cpus=set(range(12)))
    assert pol_ctrl_empty.cpus == frozenset()
    pol_v23_empty = resolve_role_policy("solver_rt", online_cpus=set(range(12)), allowed_cpus=set(range(12)))
    assert pol_v23_empty.cpus == frozenset()

    # 6. [P3-12] hc_rt_cpu_fence repo-path agnostic HC marker, CameraProcessService stale resets peers/RTT,
    # and ros_recording_executor calls apply_dataset_affinity!
    fence_src = inspect.getsource(hc_rt_cpu_fence.sweep_once)
    assert "_REPO_ROOT" in fence_src and "HC_TELEOP_ROOT" in fence_src
    cam_stale = CameraProcessService.__new__(CameraProcessService)
    cam_stale._lock = __import__("threading").Lock()
    cam_stale._process = None
    cam_stale._status = {
        "state": "running",
        "peers": 3,
        "webrtc_rtt_ms": 18.5,
        "webrtc_source_age_ms": 22.0,
        "webrtc_encode_ms": 9.1,
        "webrtc_output_fps": 30.0,
    }
    cam_stale._status_at = time.monotonic() - 10.0  # stale!
    cam_stale.config = {"topic": "/cam/head", "stream_id": "head"}
    st_cam = cam_stale.status()
    assert st_cam["peers"] == 0
    assert st_cam["webrtc_rtt_ms"] is None
    assert st_cam["webrtc_source_age_ms"] is None
    assert st_cam["webrtc_encode_ms"] == 0.0
    raw_rec_src = inspect.getsource(rre._raw_recording_process)
    assert "apply_process_role(" in raw_rec_src
    assert "apply_affinity=False" in raw_rec_src


def test_step1_systemd_slices_and_slice_managed_affinity(monkeypatch):
    """Step 1: declarative systemd cgroup v2 slice templates, dry-run installer, and slice-managed guard."""
    import subprocess
    from tools.runtime import process_policy

    repo_root = Path(__file__).resolve().parents[1]
    units = process_policy.render_systemd_slice_units(repo_root=repo_root)
    assert set(units) == {
        "hc-rt.slice",
        "hc-support.slice",
        "hc-media.slice",
        "hc-background.slice",
    }
    assert "AllowedCPUs=" in units["hc-rt.slice"]
    assert "CPUWeight=20" in units["hc-background.slice"]
    assert "IOWeight=20" in units["hc-background.slice"]
    for name in units:
        assert (repo_root / "tools/runtime/systemd" / name).is_file()

    dry = subprocess.run(
        ["bash", str(repo_root / "tools/runtime/systemd/install_slices.sh"), "--dry-run"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "hc-rt.slice" in dry.stdout
    assert "hc-background.slice" in dry.stdout

    # Systemd-slice-only isolation: apply_process_role NEVER calls sched_setaffinity
    # (even without HC_SYSTEMD_SLICE_MANAGED), maps every role to a slice, and still
    # guards nice elevation on background roles whose current nice is already >= target.
    setaff_calls = []
    setprio_calls = []
    monkeypatch.delenv("HC_SYSTEMD_SLICE_MANAGED", raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", lambda pid, cpus: setaff_calls.append((pid, set(cpus))))
    monkeypatch.setattr(os, "getpriority", lambda _which, _who: 15)
    monkeypatch.setattr(os, "setpriority", lambda which, who, val: setprio_calls.append((which, who, val)))
    for role in process_policy.PROCESS_ROLES:
        pol_r = process_policy.apply_process_role(
            role,
            online_cpus=set(range(12)),
            allowed_cpus=set(range(12)),
            repo_root=repo_root,
        )
        assert pol_r.applied_affinity is False
        assert pol_r.slice_unit in set(units)
    assert setaff_calls == []

    setprio_calls.clear()
    pol = process_policy.apply_process_role(
        "artifact_worker",
        online_cpus=set(range(12)),
        allowed_cpus=set(range(12)),
        repo_root=repo_root,
    )
    assert pol.applied_affinity is False
    assert pol.slice_unit == "hc-background.slice"
    assert pol.applied_nice is False
    assert setprio_calls == []

    # current_systemd_slice parses /proc/self/cgroup cleanly.
    cg_file = Path(repo_root / "runtime") / ".pytest_tmp_cgroup_slice"
    cg_file.parent.mkdir(parents=True, exist_ok=True)
    try:
        cg_file.write_text("0::/hc-rt.slice/hc-control.service\n", encoding="utf-8")
        assert process_policy.current_systemd_slice(cg_file) == "hc-rt.slice"
    finally:
        cg_file.unlink(missing_ok=True)


def test_systemd_slice_placement_mover_install_fence_and_rtprio_activation(tmp_path: Path, monkeypatch):
    import subprocess
    import threading
    from types import SimpleNamespace
    from middleware.core.control import control_worker
    from tools.runtime import process_policy

    repo_root = Path(__file__).resolve().parents[1]
    install_script = repo_root / "tools/runtime/systemd/install_slices.sh"
    mover_script = repo_root / "tools/runtime/systemd/hc-move-to-slice"
    assert install_script.is_file() and mover_script.is_file()

    # 1. install_slices.sh --apply --fence-system --allow-user must call `systemctl set-property`
    # with ONE unit per invocation (never `user.slice system.slice` together) and install helper/sudoers/limits.
    install_root = tmp_path / "sysroot"
    stub_dir = tmp_path / "stubs"
    stub_dir.mkdir()
    systemctl_log = tmp_path / "systemctl.log"
    stub_systemctl = stub_dir / "systemctl"
    stub_systemctl.write_text(
        "#!/usr/bin/env bash\n"
        "set -euo pipefail\n"
        f'printf "%s\\n" "$*" >> "{systemctl_log}"\n'
        'if [[ "${1:-}" == "set-property" ]]; then\n'
        '  shift\n'
        '  while [[ "${1:-}" == --* ]]; do shift; done\n'
        '  unit="${1:-}"; shift || true\n'
        '  [[ -n "${unit}" && $# -ge 1 ]] || { echo "missing unit or property" >&2; exit 2; }\n'
        '  for assign in "$@"; do\n'
        '    [[ "${assign}" == *=* ]] || { echo "Invalid assignment: ${assign}" >&2; exit 1; }\n'
        '  done\n'
        'fi\n',
        encoding="utf-8",
    )
    stub_systemctl.chmod(0o755)
    stub_visudo = stub_dir / "visudo"
    stub_visudo.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    stub_visudo.chmod(0o755)

    env_inst = {
        "PATH": f"{stub_dir}:/usr/bin:/bin",
        "HOME": str(tmp_path),
        "HC_INSTALL_ROOT": str(install_root),
        "HC_INSTALL_SYSTEMCTL_BIN": str(stub_systemctl),
        "HC_INSTALL_VISUDO_BIN": str(stub_visudo),
    }
    res_inst = subprocess.run(
        ["bash", str(install_script), "--apply", "--fence-system", "--allow-user", "testop"],
        env=env_inst,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "Installed" in res_inst.stdout
    for sl in ("hc-rt.slice", "hc-support.slice", "hc-media.slice", "hc-background.slice"):
        assert (install_root / "etc/systemd/system" / sl).is_file()
    installed_helper = install_root / "usr/local/libexec/hc-move-to-slice"
    assert installed_helper.is_file() and os.access(installed_helper, os.X_OK)
    sudoers_text = (install_root / "etc/sudoers.d/hc-teleop-slices").read_text(encoding="utf-8")
    assert "testop ALL=(root) NOPASSWD: /usr/local/libexec/hc-move-to-slice" in sudoers_text
    assert "env_reset" in sudoers_text
    limits_text = (install_root / "etc/security/limits.d/99-hc-teleop-rt.conf").read_text(encoding="utf-8")
    assert "testop - rtprio 80" in limits_text and "testop - nice -20" in limits_text

    sc_lines = systemctl_log.read_text(encoding="utf-8").splitlines()
    assert "daemon-reload" in sc_lines
    assert any(line.startswith("start hc-rt.slice ") for line in sc_lines)
    sp_lines = [line for line in sc_lines if line.startswith("set-property --runtime ")]
    assert any(line.startswith("set-property --runtime user.slice AllowedCPUs=") for line in sp_lines)
    assert any(line.startswith("set-property --runtime system.slice AllowedCPUs=") for line in sp_lines)

    # 2. hc-move-to-slice enforces slice allowlist, UID ownership, no-op fast path, and busctl StartTransientUnit.
    fake_proc = tmp_path / "fake_proc"
    pid_dir = fake_proc / "4242"
    pid_dir.mkdir(parents=True)
    cg_path = pid_dir / "cgroup"
    cg_path.write_text("0::/user.slice/user-1000.slice/session.scope\n", encoding="utf-8")
    busctl_log = tmp_path / "busctl.log"
    stub_busctl = stub_dir / "busctl"
    stub_busctl.write_text(
        "#!/usr/bin/env bash\n"
        "set -euo pipefail\n"
        f'printf "%s\\n" "$*" >> "{busctl_log}"\n'
        f'printf "0::/hc-rt.slice/hc-solver-4242.scope\\n" > "{cg_path}"\n',
        encoding="utf-8",
    )
    stub_busctl.chmod(0o755)
    stub_sc_cat = stub_dir / "systemctl_cat"
    stub_sc_cat.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    stub_sc_cat.chmod(0o755)

    my_uid = str(os.getuid())
    base_mover_env = {
        "PATH": "/usr/sbin:/usr/bin:/sbin:/bin",
        "HC_MOVE_PROC_ROOT": str(fake_proc),
        "HC_MOVE_BUSCTL_BIN": str(stub_busctl),
        "HC_MOVE_SYSTEMCTL_BIN": str(stub_sc_cat),
        "HC_MOVE_TEST_SUDO_UID": my_uid,
    }
    # Disallowed slice rejected
    bad_slice = subprocess.run([str(mover_script), "system.slice", "4242"], env=base_mover_env, capture_output=True)
    assert bad_slice.returncode == 2
    # Cross-UID move rejected
    bad_uid = subprocess.run(
        [str(mover_script), "hc-rt.slice", "4242"],
        env={**base_mover_env, "HC_MOVE_TEST_SUDO_UID": str(os.getuid() + 9999)},
        capture_output=True,
    )
    assert bad_uid.returncode == 1
    # Valid move invokes busctl StartTransientUnit with exact slice & PIDs signature
    ok_move = subprocess.run(
        [str(mover_script), "hc-rt.slice", "4242", "Control_RT"],
        env=base_mover_env,
        capture_output=True,
        text=True,
        check=True,
    )
    assert ok_move.returncode == 0
    bus_call = busctl_log.read_text(encoding="utf-8").strip()
    assert "StartTransientUnit ssa(sv)a(sa(sv)) hc-control_rt-4242-" in bus_call
    assert "Slice s hc-rt.slice PIDs au 1 4242 CollectMode s inactive-or-failed 0" in bus_call
    # Second call when already in hc-rt.slice is an instant no-op (no second busctl call)
    subprocess.run([str(mover_script), "hc-rt.slice", "4242", "Control_RT"], env=base_mover_env, check=True)
    assert len(busctl_log.read_text(encoding="utf-8").splitlines()) == 1

    # 3. process_policy.enter_systemd_slice & apply_process_role: main thread migrates, thread-only/aux threads never do.
    seen_cmds: list[list[str]] = []
    cg_other = tmp_path / "cg_other"
    cg_other.write_text("0::/hc-media.slice/hc-middleware.scope\n", encoding="utf-8")
    assert process_policy.enter_systemd_slice(
        "hc-rt.slice",
        pid=4242,
        tag="control_rt",
        helper_path="/usr/local/libexec/hc-move-to-slice",
        proc_cgroup_path=cg_other,
        runner=lambda cmd: (seen_cmds.append(list(cmd)) or SimpleNamespace(returncode=0, stderr="")),
    ) is True
    assert len(seen_cmds) == 1
    assert seen_cmds[0][-3:] == ["hc-rt.slice", "4242", "control_rt"]

    slice_calls: list[tuple[str, str]] = []
    monkeypatch.setattr(
        process_policy,
        "enter_systemd_slice",
        lambda sl, *, tag="proc", **_kw: (slice_calls.append((sl, tag)) or True),
    )
    pol_ctrl = process_policy.apply_process_role(
        "control_rt", apply_nice=False, online_cpus=set(range(12)), allowed_cpus=set(range(12))
    )
    assert pol_ctrl.applied_slice is True and pol_ctrl.slice_unit == "hc-rt.slice"
    assert slice_calls == [("hc-rt.slice", "control_rt")]

    # Thread-only role `qos_observer` and secondary threads MUST NEVER migrate the process slice.
    slice_calls.clear()
    pol_qos = process_policy.apply_process_role(
        "qos_observer", apply_nice=False, online_cpus=set(range(12)), allowed_cpus=set(range(12))
    )
    assert pol_qos.applied_slice is False and slice_calls == []
    thread_results: list[bool] = []
    t = threading.Thread(
        target=lambda: thread_results.append(
            process_policy.apply_process_role(
                "artifact_worker", apply_nice=False, online_cpus=set(range(12)), allowed_cpus=set(range(12))
            ).applied_slice
        )
    )
    t.start()
    t.join(timeout=2.0)
    assert thread_results == [False] and slice_calls == []

    # 4. control_worker.run_control_worker enters hc-rt.slice BEFORE ControlWorkerHost.run() & SCHED_FIFO activates inside hc-rt.slice.
    order: list[str] = []
    monkeypatch.setattr(
        process_policy,
        "apply_process_role",
        lambda role, **kw: (order.append(f"slice:{role}:{kw.get('apply_slice')}") or SimpleNamespace(applied_slice=True)),
    )

    class _DummyHost:
        def __init__(self, *_a, **_kw):
            order.append("host_init")

        def run(self):
            order.append("host_run")

    monkeypatch.setattr(control_worker, "ControlWorkerHost", _DummyHost)
    control_worker.run_control_worker({}, {}, None, parent_liveness_cls=lambda _p: None)
    assert order == ["slice:control_rt:True", "host_init", "host_run"]

    fifo_calls: list[tuple[int, int, int]] = []
    monkeypatch.setenv("HC_CONTROL_RTPRIO", "40")
    monkeypatch.setattr(process_policy, "current_systemd_slice", lambda *_a, **_kw: "hc-rt.slice")
    monkeypatch.setattr(
        os,
        "sched_setscheduler",
        lambda pid, pol, param: fifo_calls.append((pid, pol, param.sched_priority)),
        raising=False,
    )
    assert control_worker._elevate_control_rtprio() is True
    assert fifo_calls == [(0, os.SCHED_FIFO, 40)]

    # 5. run_generic_controller.sh preserves HC_V23_RTPRIO=42 when inside hc-rt.slice (and zeroes it outside).
    fake_proj = tmp_path / "proj_rt_slice"
    (fake_proj / "tools/runtime").mkdir(parents=True)
    (fake_proj / "middleware").mkdir(parents=True)
    (fake_proj / "install_motion/humanoid_motion_server/lib/humanoid_motion_server").mkdir(parents=True)
    (fake_proj / "adapters/robots/x1").mkdir(parents=True)
    for rel in ("tools/runtime/common_env.sh", "tools/runtime/motion_paths.sh", "run_generic_controller.sh"):
        dst = fake_proj / rel
        dst.write_bytes((repo_root / rel).read_bytes())
        dst.chmod(0o755)
    (fake_proj / "adapters/robots/x1/controller_v23.yml").write_text("joints: []\n", encoding="utf-8")
    stub_solver = fake_proj / "install_motion/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node"
    stub_solver.write_text(
        '#!/usr/bin/env bash\nprintf "V23=%s RT=%s\\n" "${HC_V23_CPU:-}" "${HC_V23_RTPRIO:-}"\n',
        encoding="utf-8",
    )
    stub_solver.chmod(0o755)
    cg_in_rt = tmp_path / "cg_in_rt"
    cg_in_rt.write_text("0::/hc-rt.slice/hc-v23-solver-123.scope\n", encoding="utf-8")
    res_in_rt = subprocess.run(
        [str(fake_proj / "run_generic_controller.sh"), "--run"],
        env={
            "PATH": "/usr/bin:/bin",
            "HOME": str(tmp_path),
            "HC_ROBOT_CONFIG_ROOT": str(fake_proj / "adapters/robots"),
            "HC_ROBOT_NAME": "x1",
            "HC_MOTION_CPP_BIN": str(stub_solver),
            "HC_CONTROLLER_CONFIG": str(fake_proj / "adapters/robots/x1/controller_v23.yml"),
            "_HC_PROC_CGROUP_FILE": str(cg_in_rt),
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert "V23=off RT=42" in res_in_rt.stdout, res_in_rt.stdout

    # 6. Launchers wire --slice flags into process_supervisor.py.
    adapters_sh = (repo_root / "adapters/start.sh").read_text(encoding="utf-8")
    middleware_sh = (repo_root / "middleware/start.sh").read_text(encoding="utf-8")
    assert "--slice hc-rt.slice" in adapters_sh
    assert "--slice hc-support.slice" in adapters_sh
    assert "--slice hc-media.slice" in middleware_sh
    assert "--slice hc-background.slice" in middleware_sh
