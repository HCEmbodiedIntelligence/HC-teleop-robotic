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


def test_step1_systemd_slices_and_slice_managed_affinity(monkeypatch):
    """Step 1: declarative systemd cgroup v2 slice templates, dry-run installer, and slice-managed guard."""
    import subprocess
    from tools.runtime import process_policy

    repo_root = Path(__file__).resolve().parents[1]
    monkeypatch.setenv("HC_HAS_ETHERCAT_MASTER", "0")
    monkeypatch.delenv("HC_CPU_TOPOLOGY_FILE", raising=False)
    units = process_policy.render_systemd_slice_units(repo_root=repo_root, online_cpus=set(range(12)))
    assert set(units) == {
        "hc-rt.slice",
        "hc-support.slice",
        "hc-media.slice",
        "hc-background.slice",
    }
    assert "AllowedCPUs=1-6" in units["hc-rt.slice"]
    assert "AllowedCPUs=4-7" in units["hc-support.slice"]
    assert "CPUWeight=20" in units["hc-background.slice"]
    assert "IOWeight=20" in units["hc-background.slice"]
    for name in units:
        assert (repo_root / "tools/runtime/systemd" / name).is_file()
    assert "AllowedCPUs=4-7" in (repo_root / "tools/runtime/systemd/hc-support.slice").read_text(encoding="utf-8")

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
        "HC_INSTALL_ONLINE_CPUS": "0-11",
        "HC_HAS_ETHERCAT_MASTER": "0",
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
    assert "AllowedCPUs=4-7" in (install_root / "etc/systemd/system/hc-support.slice").read_text(encoding="utf-8")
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
    monkeypatch.setattr(process_policy, "_detect_online_cpus", lambda *_a, **_kw: set(range(12)))
    monkeypatch.setattr(process_policy, "_detect_cgroup_cpuset", lambda *_a, **_kw: {1, 2, 3})
    monkeypatch.setattr(
        os,
        "sched_setscheduler",
        lambda pid, pol, param: fifo_calls.append((pid, pol, param.sched_priority)),
        raising=False,
    )
    assert control_worker._elevate_control_rtprio() is True
    assert fifo_calls == [(0, os.SCHED_FIFO, 40)]

    # Unpinned / --allow-degraded hc-rt.slice (spans all host CPUs) must refuse SCHED_FIFO.
    fifo_calls.clear()
    monkeypatch.setattr(process_policy, "_detect_cgroup_cpuset", lambda *_a, **_kw: set(range(12)))
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: set(range(12)), raising=False)
    assert control_worker._elevate_control_rtprio() is False
    assert fifo_calls == []

    # 5. run_generic_controller.sh preserves HC_V23_RTPRIO=42 inside pinned hc-rt.slice,
    # and zeroes it when hc-rt.slice is unpinned (--allow-degraded) or outside hc-rt.slice.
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
        '#!/usr/bin/env bash\nprintf "V23=%s SUP=%s RT=%s\\n" "${HC_V23_CPU:-}" "${HC_SUPPORT_CPUS:-}" "${HC_V23_RTPRIO:-}"\n',
        encoding="utf-8",
    )
    stub_solver.chmod(0o755)
    cg_in_rt = tmp_path / "cg_in_rt"
    cg_in_rt.write_text("0::/hc-rt.slice/hc-v23-solver-123.scope\n", encoding="utf-8")
    online_12 = tmp_path / "online_12"
    online_12.write_text("0-11\n", encoding="utf-8")
    status_pinned = tmp_path / "status_pinned"
    status_pinned.write_text("Cpus_allowed_list:\t1-4\n", encoding="utf-8")
    iso_1_3 = tmp_path / "iso_1_3"
    iso_1_3.write_text("1-3\n", encoding="utf-8")
    status_unpinned = tmp_path / "status_unpinned"
    status_unpinned.write_text("Cpus_allowed_list:\t0-11\n", encoding="utf-8")
    base_v23_env = {
        "PATH": "/usr/bin:/bin",
        "HOME": str(tmp_path),
        "HC_ROBOT_CONFIG_ROOT": str(fake_proj / "adapters/robots"),
        "HC_ROBOT_NAME": "x1",
        "HC_MOTION_CPP_BIN": str(stub_solver),
        "HC_CONTROLLER_CONFIG": str(fake_proj / "adapters/robots/x1/controller_v23.yml"),
        "_HC_PROC_CGROUP_FILE": str(cg_in_rt),
        "_HC_CPU_ONLINE_FILE": str(online_12),
        "_HC_CPU_ISOLATED_FILE": str(iso_1_3),
    }
    res_in_rt = subprocess.run(
        [str(fake_proj / "run_generic_controller.sh"), "--run"],
        env={**base_v23_env, "_HC_PROC_STATUS_FILE": str(status_pinned)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert "V23=2 SUP=4 RT=42" in res_in_rt.stdout, res_in_rt.stdout
    res_unpinned = subprocess.run(
        [str(fake_proj / "run_generic_controller.sh"), "--run"],
        env={**base_v23_env, "_HC_PROC_STATUS_FILE": str(status_unpinned)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert "V23=off SUP=0-11 RT=0" in res_unpinned.stdout, res_unpinned.stdout

    # 6. Launchers wire --slice flags into process_supervisor.py.
    adapters_sh = (repo_root / "adapters/start.sh").read_text(encoding="utf-8")
    middleware_sh = (repo_root / "middleware/start.sh").read_text(encoding="utf-8")
    assert "--slice hc-rt.slice" in adapters_sh
    assert 'SOLVER_SLICE=(--slice hc-support.slice)' in adapters_sh
    assert 'elif nice -n' in adapters_sh
    assert adapters_sh.count('"${SOLVER_SLICE[@]}"') == 3
    assert "--slice hc-support.slice" in adapters_sh
    assert "--slice hc-media.slice" in middleware_sh
    assert "--slice hc-background.slice" in middleware_sh

    # 7. CPU 7 coverage (std 4-7 / X1L 5-7) and online-CPU / min_cores safety validation.
    from tools.runtime.cpu_topology import load_cpu_topology

    topo_std = load_cpu_topology(repo_root, has_ethercat_master=False, prefer_mode_specific=True)
    plan_std = process_policy.plan_systemd_slices(topology=topo_std, online_cpus=set(range(12)))
    assert plan_std.enough_cores is True and plan_std.fence_safe is True
    assert plan_std.slice_cpus["hc-support.slice"] == frozenset({4, 5, 6, 7})
    all_assigned = set().union(*plan_std.slice_cpus.values(), plan_std.safe_system_cpus)
    assert all_assigned == set(range(12))

    topo_x1l = load_cpu_topology(repo_root, has_ethercat_master=True, prefer_mode_specific=True)
    plan_x1l = process_policy.plan_systemd_slices(topology=topo_x1l, online_cpus=set(range(12)))
    assert plan_x1l.slice_cpus["hc-rt.slice"] == frozenset({1, 2, 3, 4, 5, 6})
    assert plan_x1l.slice_cpus["hc-support.slice"] == frozenset({5, 6, 7})
    assert "AllowedCPUs=5-7" in plan_x1l.units["hc-support.slice"]

    # On an 8-core machine (0-7) with min_cores=12, AllowedCPUs= is omitted (never nonexistent 8-11),
    # and install_slices.sh refuses --apply and --apply --fence-system BEFORE writing files or calling systemctl.
    plan_8c = process_policy.plan_systemd_slices(topology=topo_std, online_cpus=set(range(8)))
    assert plan_8c.enough_cores is False and plan_8c.fence_safe is False
    for unit_text in plan_8c.units.values():
        assert "AllowedCPUs=" not in unit_text

    small_root = tmp_path / "sysroot_8c"
    small_log = tmp_path / "systemctl_8c.log"
    stub_sc_8c = stub_dir / "systemctl_8c"
    stub_sc_8c.write_text(f'#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "{small_log}"\n', encoding="utf-8")
    stub_sc_8c.chmod(0o755)
    env_8c = {
        "PATH": f"{stub_dir}:/usr/bin:/bin",
        "HOME": str(tmp_path),
        "HC_INSTALL_ROOT": str(small_root),
        "HC_INSTALL_ONLINE_CPUS": "0-7",
        "HC_INSTALL_SYSTEMCTL_BIN": str(stub_sc_8c),
        "HC_INSTALL_VISUDO_BIN": str(stub_visudo),
    }
    fail_8c = subprocess.run(
        ["bash", str(install_script), "--apply", "--fence-system"],
        env=env_8c,
        capture_output=True,
        text=True,
    )
    assert fail_8c.returncode != 0
    assert "HC_TOPOLOGY_MIN_CORES=12" in fail_8c.stderr
    assert not (small_root / "etc/systemd/system").exists()
    assert not small_log.exists()

    # Even if HC_TOPOLOGY_MIN_CORES=8 is forced without fixing media=8-11 / safe_system=0,8-11,
    # empty slice pools and single-core safe_system collapse are rejected before touching systemd.
    fail_empty = subprocess.run(
        ["bash", str(install_script), "--apply", "--fence-system"],
        env={**env_8c, "HC_TOPOLOGY_MIN_CORES": "8"},
        capture_output=True,
        text=True,
    )
    assert fail_empty.returncode != 0
    assert "hc-media.slice" in fail_empty.stderr
    assert not (small_root / "etc/systemd/system").exists()

    # Partially offline CPUs on a >=12-core host are clipped to online CPUs cleanly;
    # if HC_SAFE_SYSTEM_CPUS shrinks to a single core (CPU 0), --fence-system refuses.
    fail_single_fence = subprocess.run(
        ["bash", str(install_script), "--apply", "--fence-system"],
        env={**env_8c, "HC_INSTALL_ONLINE_CPUS": "0-11", "HC_SAFE_SYSTEM_CPUS": "0,12-15"},
        capture_output=True,
        text=True,
    )
    assert fail_single_fence.returncode != 0
    assert "single core" in fail_single_fence.stderr
    assert not small_log.exists()

    ok_clipped = subprocess.run(
        ["bash", str(install_script), "--apply", "--fence-system", "--no-allow-user"],
        env={
            **env_8c,
            "HC_INSTALL_ONLINE_CPUS": "0-11",
            "HC_MEDIA_CPUS": "8-15",
            "HC_RECORDING_CPUS": "8-15",
            "HC_SAFE_SYSTEM_CPUS": "0,8-15",
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert "AllowedCPUs=8-11" in (small_root / "etc/systemd/system/hc-media.slice").read_text(encoding="utf-8")
    sc_8c_lines = small_log.read_text(encoding="utf-8").splitlines()
    assert "set-property --runtime user.slice AllowedCPUs=0,8-11" in sc_8c_lines
    assert "set-property --runtime system.slice AllowedCPUs=0,8-11" in sc_8c_lines

    # --allow-degraded installs unpinned slices (no AllowedCPUs=) on <12-core host,
    # while still refusing --fence-system.
    deg_root = tmp_path / "sysroot_deg"
    ok_deg = subprocess.run(
        ["bash", str(install_script), "--apply", "--allow-degraded", "--no-allow-user"],
        env={**env_8c, "HC_INSTALL_ROOT": str(deg_root)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert "Wrote" in ok_deg.stdout
    for sl in ("hc-rt.slice", "hc-support.slice", "hc-media.slice", "hc-background.slice"):
        assert "AllowedCPUs=" not in (deg_root / "etc/systemd/system" / sl).read_text(encoding="utf-8")
    fail_deg_fence = subprocess.run(
        ["bash", str(install_script), "--apply", "--allow-degraded", "--fence-system", "--no-allow-user"],
        env={**env_8c, "HC_INSTALL_ROOT": str(deg_root)},
        capture_output=True,
        text=True,
    )
    assert fail_deg_fence.returncode != 0


def test_slice_self_lock_unfence_ext_rt_guard_and_turbo_collision(tmp_path: Path, monkeypatch):
    from tools.runtime import process_policy

    repo_root = Path(__file__).resolve().parents[1]
    install_script = repo_root / "tools/runtime/systemd/install_slices.sh"

    # 1. --unfence clears runtime AllowedCPUs on user.slice and system.slice.
    sc_log = tmp_path / "unfence_sc.log"
    stub_sc = tmp_path / "systemctl_unfence"
    stub_sc.write_text(f'#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "{sc_log}"\n', encoding="utf-8")
    stub_sc.chmod(0o755)
    subprocess.run(
        ["bash", str(install_script), "--unfence"],
        env={
            "PATH": "/usr/bin:/bin",
            "HC_INSTALL_ROOT": str(tmp_path / "sysroot"),
            "HC_INSTALL_SYSTEMCTL_BIN": str(stub_sc),
        },
        check=True,
        capture_output=True,
        text=True,
    )
    sc_lines = sc_log.read_text(encoding="utf-8").splitlines()
    assert "set-property --runtime user.slice AllowedCPUs=" in sc_lines
    assert "set-property --runtime system.slice AllowedCPUs=" in sc_lines

    # 2. --fence-system migrates running external HC_X1 RT drivers into hc-rt.slice first,
    # and refuses to fence user.slice/system.slice if migration fails.
    fake_proc = tmp_path / "proc_ext"
    (fake_proc / "9999").mkdir(parents=True)
    (fake_proc / "9999" / "cgroup").write_text("0::/user.slice/user-1000.slice/session-1.scope\n", encoding="utf-8")
    mover_log = tmp_path / "mover_ext.log"
    ok_mover = tmp_path / "ok_mover"
    ok_mover.write_text(f'#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "{mover_log}"\n', encoding="utf-8")
    ok_mover.chmod(0o755)
    bad_mover = tmp_path / "bad_mover"
    bad_mover.write_text("#!/usr/bin/env bash\nexit 1\n", encoding="utf-8")
    bad_mover.chmod(0o755)
    fence_log = tmp_path / "fence_ext_sc.log"
    stub_sc2 = tmp_path / "systemctl_ext"
    stub_sc2.write_text(f'#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "{fence_log}"\n', encoding="utf-8")
    stub_sc2.chmod(0o755)

    ext_env = {
        "PATH": "/usr/bin:/bin",
        "HOME": str(tmp_path),
        "HC_INSTALL_ROOT": str(tmp_path / "sysroot_ext"),
        "HC_INSTALL_ONLINE_CPUS": "0-11",
        "HC_INSTALL_SYSTEMCTL_BIN": str(stub_sc2),
        "HC_INSTALL_EXT_RT_PIDS": "9999",
        "HC_INSTALL_PROC_ROOT": str(fake_proc),
    }
    fail_ext = subprocess.run(
        ["bash", str(install_script), "--apply", "--fence-system", "--no-allow-user"],
        env={**ext_env, "HC_INSTALL_MOVER_BIN": str(bad_mover)},
        capture_output=True,
        text=True,
    )
    assert fail_ext.returncode != 0
    assert "refusing --fence-system" in fail_ext.stderr
    assert not any("set-property" in line for line in fence_log.read_text(encoding="utf-8").splitlines())

    fence_log.unlink()
    subprocess.run(
        ["bash", str(install_script), "--apply", "--fence-system", "--no-allow-user"],
        env={**ext_env, "HC_INSTALL_MOVER_BIN": str(ok_mover)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert "hc-rt.slice 9999 hc-ext-rt" in mover_log.read_text(encoding="utf-8")
    assert any("user.slice AllowedCPUs=0,8-11" in line for line in fence_log.read_text(encoding="utf-8").splitlines())

    # 3. Slice self-lock prevention: inside hc-media.slice (4 cores) or fenced user-1000.slice (5 cores),
    # neither process_policy nor common_env.sh degrades topology on a 12-core host.
    cg_media = tmp_path / "cg_media"
    cg_media.write_text("0::/hc-media.slice/hc-middleware.scope\n", encoding="utf-8")
    cg_fenced_user = tmp_path / "cg_fenced_user"
    cg_fenced_user.write_text("0::/user.slice/user-1000.slice/session-2.scope\n", encoding="utf-8")
    assert process_policy.is_hc_slice_or_fenced_cgroup(
        proc_cgroup_path=cg_media, cgroup_set={8, 9, 10, 11}, online_cpus=set(range(12)), repo_root=repo_root
    ) is True
    assert process_policy.is_hc_slice_or_fenced_cgroup(
        proc_cgroup_path=cg_fenced_user, cgroup_set={0, 8, 9, 10, 11}, online_cpus=set(range(12)), repo_root=repo_root
    ) is True
    # Genuine small container cgroup (e.g. 4 cores 0-3) is NOT treated as HC fence.
    assert process_policy.is_hc_slice_or_fenced_cgroup(
        proc_cgroup_path=cg_fenced_user, cgroup_set={0, 1, 2, 3}, online_cpus=set(range(12)), repo_root=repo_root
    ) is False

    # common_env.sh keeps HC_TOPOLOGY_ACTIVE=1 inside fenced user.slice/user-1000.slice.
    fake_cg_root = tmp_path / "fake_cg"
    (fake_cg_root / "user.slice/user-1000.slice/session-2.scope").mkdir(parents=True)
    (fake_cg_root / "user.slice/user-1000.slice/session-2.scope/cpuset.cpus.effective").write_text("0,8-11\n", encoding="utf-8")
    online_12 = tmp_path / "online_12_env"
    online_12.write_text("0-11\n", encoding="utf-8")
    env_check = subprocess.run(
        ["bash", "-c", f'source "{repo_root}/tools/runtime/common_env.sh"; hc_load_cpu_topology "{repo_root}"; echo "ACTIVE=${{HC_TOPOLOGY_ACTIVE}}"'],
        env={
            "PATH": "/usr/bin:/bin",
            "HOME": str(tmp_path),
            "_HC_PROC_CGROUP_FILE": str(cg_fenced_user),
            "_HC_CGROUP_ROOT_DIR": str(fake_cg_root),
            "_HC_CPU_ONLINE_FILE": str(online_12),
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert "ACTIVE=1" in env_check.stdout, env_check.stdout

    # 4. Intel Turbo preferred cores (e.g. CPU 2,3 boosted higher than CPU 1,4) must NEVER
    # collide HC_STD_MARVIN_RT_CPU with HC_CONTROL_CPU or HC_V23_CPU.
    sys_turbo = tmp_path / "sys_turbo"
    sys_turbo.mkdir()
    (sys_turbo / "online").write_text("0-11\n", encoding="utf-8")
    freqs = {0: 4_800_000, 1: 5_000_000, 2: 5_200_000, 3: 5_200_000, 4: 4_900_000, 5: 4_800_000,
             6: 4_800_000, 7: 4_800_000, 8: 3_600_000, 9: 3_600_000, 10: 3_600_000, 11: 3_600_000}
    for cid, khz in freqs.items():
        _write_sysfs_cpu(sys_turbo, cid, core_id=cid, siblings=str(cid), max_freq_khz=khz)
    plan_turbo = ath.plan_resource_allocation(ath.detect_cpu_topology(sys_turbo), has_ethercat=False)
    env_t = plan_turbo["env"]
    std_rt = [env_t["HC_STD_MARVIN_RT_CPU"], env_t["HC_V23_CPU"], env_t["HC_CONTROL_CPU"]]
    x1l_rt = [env_t["HC_X1L_ECAT_CPU"], env_t["HC_X1L_MARVIN_RT_CPU"], env_t["HC_V23_CPU"], env_t["HC_CONTROL_CPU"]]
    assert len(set(std_rt)) == 3, f"STD RT collision: {std_rt}"
    assert len(set(x1l_rt)) == 4, f"X1L RT collision: {x1l_rt}"
