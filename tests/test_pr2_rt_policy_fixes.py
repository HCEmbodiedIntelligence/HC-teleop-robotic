"""Regression tests for RT SCHED_FIFO isolation guards, motion backend parity, fence status, and topology."""
from __future__ import annotations

import os
import subprocess
from pathlib import Path

from tools.diagnostics import auto_tune_hardware, hc_rt_cpu_fence
from tools.runtime import process_policy


REPO_ROOT = Path(__file__).resolve().parents[1]


def test_hc_rt_slice_is_isolated_fails_closed_on_isolcpus_unpinned_slice(tmp_path: Path, monkeypatch):
    cg_file = tmp_path / "cgroup"
    cg_file.write_text("0::/hc-rt.slice/hc-control-123.scope\n", encoding="utf-8")
    cg_root = tmp_path / "cgroup_root"
    (cg_root / "hc-rt.slice").mkdir(parents=True)
    # Unpinned / --allow-degraded hc-rt.slice spans all online CPUs 0-11
    (cg_root / "hc-rt.slice/cpuset.cpus.effective").write_text("0-11\n", encoding="utf-8")

    # Simulate isolcpus=1-3 host where sched_getaffinity(0) is {0, 4..11} < {0..11}
    monkeypatch.setattr(process_policy.os, "sched_getaffinity", lambda _pid: {0, 4, 5, 6, 7, 8, 9, 10, 11})
    isolated, reason = process_policy.hc_rt_slice_is_isolated(
        proc_cgroup_path=cg_file,
        cgroup_root=cg_root,
        online_cpus=set(range(12)),
    )
    assert isolated is False
    assert "unpinned" in reason

    # Even when no cgroup cpuset file exists, a process mask containing CPU 0 (isolcpus fallback) must be rejected
    empty_cg_root = tmp_path / "no_cg"
    isolated2, reason2 = process_policy.hc_rt_slice_is_isolated(
        proc_cgroup_path=cg_file,
        cgroup_root=empty_cg_root,
        online_cpus=set(range(12)),
    )
    assert isolated2 is False
    assert "CPU 0" in reason2

    # Pinned hc-rt.slice (1-3) succeeds
    (cg_root / "hc-rt.slice/cpuset.cpus.effective").write_text("1-3\n", encoding="utf-8")
    isolated3, reason3 = process_policy.hc_rt_slice_is_isolated(
        proc_cgroup_path=cg_file,
        cgroup_root=cg_root,
        online_cpus=set(range(12)),
    )
    assert isolated3 is True
    assert reason3 == ""


def test_current_systemd_slice_prefers_cgroup_v2_on_hybrid_hosts(tmp_path: Path):
    cg_file = tmp_path / "hybrid_cgroup"
    cg_file.write_text(
        "11:pids:/user.slice/user-1000.slice/session-1.scope\n"
        "1:name=systemd:/user.slice/user-1000.slice/session-1.scope\n"
        "0::/hc-rt.slice/hc-control-rt-42.scope\n",
        encoding="utf-8",
    )
    assert process_policy.current_systemd_slice(cg_file) == "hc-rt.slice"


def test_run_generic_controller_rt_guard_fails_closed_on_isolcpus_and_missing_status(tmp_path: Path):
    cg_file = tmp_path / "cgroup"
    cg_file.write_text("0::/hc-rt.slice/hc-v23.scope\n", encoding="utf-8")
    online_file = tmp_path / "online"
    online_file.write_text("0-11\n", encoding="utf-8")
    status_isolcpus = tmp_path / "status_isolcpus"
    status_isolcpus.write_text("Name:\tbash\nCpus_allowed_list:\t0,4-11\n", encoding="utf-8")
    status_pinned = tmp_path / "status_pinned"
    status_pinned.write_text("Name:\tbash\nCpus_allowed_list:\t1-3\n", encoding="utf-8")

    # Extract function definitions and test them directly
    script_text = (REPO_ROOT / "run_generic_controller.sh").read_text(encoding="utf-8")
    fn_block = script_text[script_text.index("_in_hc_rt_slice()"):script_text.index('if [[ "${USE_V23_CPP}"')]

    def run_check(status_path: str) -> int:
        env = {
            "PATH": "/usr/bin:/bin",
            "HC_TOPOLOGY_ACTIVE": "1",
            "_HC_PROC_CGROUP_FILE": str(cg_file),
            "_HC_CPU_ONLINE_FILE": str(online_file),
            "_HC_PROC_STATUS_FILE": status_path,
            "_HC_CGROUP_ROOT": str(tmp_path / "nonexistent_cg"),
        }
        res = subprocess.run(
            ["bash", "-c", fn_block + "\n_hc_rt_slice_is_isolated"],
            env=env,
            check=False,
        )
        return res.returncode

    assert run_check(str(status_isolcpus)) != 0
    assert run_check(str(tmp_path / "missing_status")) != 0
    assert run_check(str(status_pinned)) == 0


def test_run_motion_script_applies_rt_slice_and_degraded_rtprio_guards():
    text = (REPO_ROOT / "tools/run_motion.sh").read_text(encoding="utf-8")
    assert 'hc_enter_systemd_slice "hc-rt.slice"' in text
    assert 'export HC_V23_CPU="off"' in text
    assert 'export HC_SUPPORT_CPUS="${_inherited_cpus:-off}"' in text
    assert 'export HC_V23_RTPRIO="0"' in text


def test_hc_rt_cpu_fence_stays_active_under_fence_system(monkeypatch):
    monkeypatch.setattr(process_policy, "_detect_online_cpus", lambda *_a, **_kw: set(range(12)))
    monkeypatch.setattr(process_policy, "_detect_cgroup_cpuset", lambda *_a, **_kw: {0, 8, 9, 10, 11})
    monkeypatch.setattr(process_policy, "is_hc_slice_or_fenced_cgroup", lambda **_kw: True)
    eff = hc_rt_cpu_fence._detect_effective_online_cpus()
    assert eff == set(range(12))


def test_common_env_preserves_generic_keys_from_topology_file(tmp_path: Path):
    topo_file = tmp_path / "custom_topo.env"
    topo_file.write_text(
        "HC_SUPPORT_CPUS=4-5\n"
        "HC_RT_EXCLUSIVE_CPUS=1-3\n"
        "HC_MARVIN_RT_CPU=1\n"
        "HC_MEDIA_CPUS=8-11\n"
        "HC_DATASET_CPUS=6\n"
        "HC_SAFE_SYSTEM_CPUS=0,8-11\n"
        "HC_TOPOLOGY_MIN_CORES=12\n",
        encoding="utf-8",
    )
    res = subprocess.run(
        [
            "bash",
            "-c",
            f'source "{REPO_ROOT}/tools/runtime/common_env.sh" && '
            f'HC_CPU_TOPOLOGY_FILE="{topo_file}" HC_HAS_ETHERCAT_MASTER=0 hc_load_cpu_topology "{REPO_ROOT}" && '
            'printf "SUP=%s RT=%s MARVIN=%s" "${HC_SUPPORT_CPUS}" "${HC_RT_EXCLUSIVE_CPUS}" "${HC_MARVIN_RT_CPU}"',
        ],
        env={"PATH": "/usr/bin:/bin", "HOME": str(tmp_path)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert res.stdout == "SUP=4-5 RT=1-3 MARVIN=1"


def test_auto_tune_x1l_does_not_orphan_fastest_turbo_pcore():
    # 12 non-SMT cores where cores 4, 5, 6 are favored Turbo cores (5.6 GHz) and CPU 1 (5.2 GHz) is ECAT
    cpus = []
    for cid in range(12):
        freq = 5600000 if cid in (4, 5, 6) else 5200000
        cpus.append(
            {
                "cpu_id": cid,
                "core_id": cid,
                "package_id": 0,
                "siblings": [cid],
                "is_primary_thread": True,
                "max_freq_khz": freq,
                "capacity": None,
                "bench_score": None,
                "tier": "P",
            }
        )
    from tools.runtime.cpu_topology import parse_cpu_list

    plan = auto_tune_hardware.plan_resource_allocation(
        {"cpus": cpus, "logical_count": 12}, has_ethercat=True
    )
    env = plan["env"]
    x1l_rt = parse_cpu_list(env["HC_X1L_RT_EXCLUSIVE_CPUS"])
    assert len(x1l_rt) == 4
    # All 3 favored Turbo cores (4, 5, 6) plus ECAT core must be assigned (no orphaned fastest P-core!)
    assert {4, 5, 6}.issubset(x1l_rt)
    all_x1l = (
        x1l_rt
        | parse_cpu_list(env["HC_X1L_SUPPORT_CPUS"])
        | parse_cpu_list(env["HC_DATASET_CPUS"])
        | parse_cpu_list(env["HC_MEDIA_CPUS"])
        | parse_cpu_list(env["HC_SAFE_SYSTEM_CPUS"])
    )
    assert all_x1l == set(range(12))
