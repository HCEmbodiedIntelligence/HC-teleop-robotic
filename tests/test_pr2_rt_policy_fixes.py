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


def test_run_motion_script_applies_rt_slice_and_degraded_rtprio_guards(tmp_path: Path):
    text = (REPO_ROOT / "tools/run_motion.sh").read_text(encoding="utf-8")
    assert 'hc_enter_systemd_slice "hc-rt.slice"' in text
    assert 'hc_configure_rt_slice_v23_cpus' in text
    assert 'export HC_V23_RTPRIO="0"' in text

    # Verify slice-bounded intra-RT placement prefers support CPUs (5,6) on hc-rt.slice=1-6
    # (avoiding isolcpus=1-3 AND CPU 4 marvin FF 45) and falls back to CPU 4 on legacy 1-4.
    status_1_6 = tmp_path / "status_1_6"
    status_1_6.write_text("Cpus_allowed_list:\t1-6\n", encoding="utf-8")
    status_1_4 = tmp_path / "status_1_4"
    status_1_4.write_text("Cpus_allowed_list:\t1-4\n", encoding="utf-8")
    iso_1_3 = tmp_path / "iso_1_3"
    iso_1_3.write_text("1-3\n", encoding="utf-8")
    res_1_6 = subprocess.run(
        [
            "bash",
            "-c",
            f'source "{REPO_ROOT}/tools/runtime/common_env.sh" && '
            'HC_V23_CPU=2 HC_SUPPORT_CPUS=5-6 hc_configure_rt_slice_v23_cpus 1 && '
            'printf "V23=%s SUP=%s" "${HC_V23_CPU}" "${HC_SUPPORT_CPUS}"',
        ],
        env={
            "PATH": "/usr/bin:/bin",
            "_HC_PROC_STATUS_FILE": str(status_1_6),
            "_HC_CPU_ISOLATED_FILE": str(iso_1_3),
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert res_1_6.stdout == "V23=2 SUP=5,6"

    res_iso = subprocess.run(
        [
            "bash",
            "-c",
            f'source "{REPO_ROOT}/tools/runtime/common_env.sh" && '
            'HC_V23_CPU=2 HC_SUPPORT_CPUS=5-6 hc_configure_rt_slice_v23_cpus 1 && '
            'printf "V23=%s SUP=%s" "${HC_V23_CPU}" "${HC_SUPPORT_CPUS}"',
        ],
        env={
            "PATH": "/usr/bin:/bin",
            "_HC_PROC_STATUS_FILE": str(status_1_4),
            "_HC_CPU_ISOLATED_FILE": str(iso_1_3),
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert res_iso.stdout == "V23=2 SUP=4"

    # Unpinned / degraded slice stays off and preserves inherited CPUs
    status_all = tmp_path / "status_all"
    status_all.write_text("Cpus_allowed_list:\t0-11\n", encoding="utf-8")
    res_deg = subprocess.run(
        [
            "bash",
            "-c",
            f'source "{REPO_ROOT}/tools/runtime/common_env.sh" && '
            'HC_V23_CPU=2 hc_configure_rt_slice_v23_cpus 0 && '
            'printf "V23=%s SUP=%s" "${HC_V23_CPU}" "${HC_SUPPORT_CPUS}"',
        ],
        env={
            "PATH": "/usr/bin:/bin",
            "_HC_PROC_STATUS_FILE": str(status_all),
            "_HC_CPU_ISOLATED_FILE": str(iso_1_3),
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert res_deg.stdout == "V23=off SUP=0-11"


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


def test_enter_systemd_slice_strips_sudo_uid_when_running_as_root(tmp_path: Path, monkeypatch):
    captured_env = {}
    helper = tmp_path / "fake-mover"
    helper.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    helper.chmod(0o755)
    cg = tmp_path / "cgroup"
    cg.write_text("0::/user.slice/user-1000.slice\n", encoding="utf-8")

    def fake_run(cmd, **kwargs):
        captured_env.update(kwargs.get("env") or {})
        cg.write_text("0::/hc-rt.slice/hc-test.scope\n", encoding="utf-8")
        return subprocess.CompletedProcess(cmd, 0, "", "")

    monkeypatch.setenv("SUDO_UID", "1000")
    monkeypatch.setattr(process_policy.os, "geteuid", lambda: 0)
    monkeypatch.setattr(process_policy.subprocess, "run", fake_run)
    ok = process_policy.enter_systemd_slice(
        "hc-rt.slice",
        pid=1234,
        helper_path=str(helper),
        proc_cgroup_path=cg,
    )
    assert ok is True
    assert "SUDO_UID" not in captured_env

    # common_env.sh hc_enter_systemd_slice also strips SUDO_UID under EUID==0.
    common_text = (REPO_ROOT / "tools/runtime/common_env.sh").read_text(encoding="utf-8")
    assert 'env -u SUDO_UID "${helper}" "${slice}" "${pid}" "${tag}"' in common_text


def test_common_env_mode_precedence_matches_python_and_ignores_auto_or_empty(tmp_path: Path):
    # 1. Caller explicit HC_X1L_* MUST override generic keys in topo_file (preventing ECAT CPU 1 collision).
    topo_generic = tmp_path / "generic.env"
    topo_generic.write_text(
        "HC_SUPPORT_CPUS=4-5\n"
        "HC_RT_EXCLUSIVE_CPUS=1-3\n"
        "HC_MARVIN_RT_CPU=1\n"
        "HC_MEDIA_CPUS=8-11\n"
        "HC_DATASET_CPUS=6\n"
        "HC_SAFE_SYSTEM_CPUS=0,8-11\n"
        "HC_TOPOLOGY_MIN_CORES=12\n",
        encoding="utf-8",
    )
    res1 = subprocess.run(
        [
            "bash",
            "-c",
            f'source "{REPO_ROOT}/tools/runtime/common_env.sh" && '
            f'HC_CPU_TOPOLOGY_FILE="{topo_generic}" HC_HAS_ETHERCAT_MASTER=1 '
            'HC_X1L_MARVIN_RT_CPU=4 HC_X1L_RT_EXCLUSIVE_CPUS=1-4 HC_X1L_SUPPORT_CPUS=5-6 '
            f'hc_load_cpu_topology "{REPO_ROOT}" && '
            'printf "SUP=%s RT=%s MARVIN=%s" "${HC_SUPPORT_CPUS}" "${HC_RT_EXCLUSIVE_CPUS}" "${HC_MARVIN_RT_CPU}"',
        ],
        env={"PATH": "/usr/bin:/bin", "HOME": str(tmp_path)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert res1.stdout == "SUP=5-6 RT=1-4 MARVIN=4"

    # 2. File with BOTH mode-specific and generic keys prefers mode-specific keys; empty/auto generic falls back.
    topo_both = tmp_path / "both.env"
    topo_both.write_text(
        "HC_MARVIN_RT_CPU=\n"
        "HC_RT_EXCLUSIVE_CPUS=auto\n"
        "HC_X1L_MARVIN_RT_CPU=4\n"
        "HC_X1L_RT_EXCLUSIVE_CPUS=1-4\n"
        "HC_X1L_SUPPORT_CPUS=5-6\n"
        "HC_SUPPORT_CPUS=4-5\n"
        "HC_MEDIA_CPUS=8-11\n"
        "HC_DATASET_CPUS=7\n"
        "HC_SAFE_SYSTEM_CPUS=0,8-11\n"
        "HC_TOPOLOGY_MIN_CORES=12\n",
        encoding="utf-8",
    )
    res2 = subprocess.run(
        [
            "bash",
            "-c",
            f'source "{REPO_ROOT}/tools/runtime/common_env.sh" && '
            f'HC_CPU_TOPOLOGY_FILE="{topo_both}" HC_HAS_ETHERCAT_MASTER=1 '
            f'hc_load_cpu_topology "{REPO_ROOT}" && '
            'printf "SUP=%s RT=%s MARVIN=%s" "${HC_SUPPORT_CPUS}" "${HC_RT_EXCLUSIVE_CPUS}" "${HC_MARVIN_RT_CPU}"',
        ],
        env={"PATH": "/usr/bin:/bin", "HOME": str(tmp_path)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert res2.stdout == "SUP=5-6 RT=1-4 MARVIN=4"


def test_detect_cgroup_cpuset_prefers_v2_and_rejects_unpinned_container_slice(tmp_path: Path):
    cg_file = tmp_path / "hybrid_cg"
    cg_file.write_text(
        "5:cpuset:/\n"
        "0::/hc-rt.slice/hc-control.scope\n",
        encoding="utf-8",
    )
    cg_root = tmp_path / "cg"
    (cg_root / "cpuset").mkdir(parents=True)
    (cg_root / "cpuset/cpuset.effective_cpus").write_text("0-11\n", encoding="utf-8")
    (cg_root / "hc-rt.slice").mkdir(parents=True)
    (cg_root / "hc-rt.slice/cpuset.cpus").write_text("1-3\n", encoding="utf-8")
    (cg_root / "hc-rt.slice/cpuset.cpus.effective").write_text("1-3\n", encoding="utf-8")

    # Hybrid cgroup v1+v2 MUST prefer v2 hc-rt.slice (1-3), not v1 root (0-11).
    assert process_policy._detect_cgroup_cpuset(proc_cgroup_path=cg_file, cgroup_root=cg_root) == {1, 2, 3}
    isolated, reason = process_policy.hc_rt_slice_is_isolated(
        proc_cgroup_path=cg_file, cgroup_root=cg_root, online_cpus=set(range(12))
    )
    assert isolated is True and reason == ""

    # Unpinned (--allow-degraded) hc-rt.slice has empty cpuset.cpus even inside container --cpuset-cpus=4-15.
    (cg_root / "hc-rt.slice/cpuset.cpus").write_text("\n", encoding="utf-8")
    (cg_root / "hc-rt.slice/cpuset.cpus.effective").write_text("4-15\n", encoding="utf-8")
    isolated_c, reason_c = process_policy.hc_rt_slice_is_isolated(
        proc_cgroup_path=cg_file, cgroup_root=cg_root, online_cpus=set(range(16))
    )
    assert isolated_c is False
    assert "empty cpuset.cpus" in reason_c


def test_fenced_cgroup_detection_survives_safe_system_cpus_drift(tmp_path: Path):
    cg_file = tmp_path / "user_cg"
    cg_file.write_text("0::/user.slice/user-1000.slice/session-1.scope\n", encoding="utf-8")
    cg_root = tmp_path / "cg_root"
    (cg_root / "hc-rt.slice").mkdir(parents=True)
    (cg_root / "user.slice/user-1000.slice/session-1.scope").mkdir(parents=True)
    (cg_root / "cpuset.cpus.effective").write_text("0-15\n", encoding="utf-8")
    (cg_root / "user.slice/cpuset.cpus").write_text("0,8-11\n", encoding="utf-8")
    (cg_root / "user.slice/user-1000.slice/session-1.scope/cpuset.cpus.effective").write_text("0,8-11\n", encoding="utf-8")
    ctrl_dir = tmp_path / "sys_ctrl"
    (ctrl_dir / "user.slice.d").mkdir(parents=True)
    (ctrl_dir / "user.slice.d/50-AllowedCPUs.conf").write_text("[Slice]\nAllowedCPUs=0,8-11\n", encoding="utf-8")

    # Even when current topology expects safe_system_cpus={0, 10..15}, active HC fence {0, 8..11} is still recognized.
    topo_16 = process_policy.load_cpu_topology(repo_root=REPO_ROOT, prefer_mode_specific=True)
    from dataclasses import replace

    drifted_topo = replace(topo_16, safe_system_cpus=frozenset({0, 10, 11, 12, 13, 14, 15}))
    assert process_policy.is_hc_slice_or_fenced_cgroup(
        proc_cgroup_path=cg_file,
        cgroup_set={0, 8, 9, 10, 11},
        online_cpus=set(range(16)),
        topology=drifted_topo,
        cgroup_root=cg_root,
        runtime_control_dir=ctrl_dir,
    ) is True


def test_auto_tune_non_viable_12_thread_host_sets_min_cores_above_logical_count():
    # 3 physical cores x 4-way SMT = 12 logical threads -> hard_partition_viable is False!
    cpus = []
    for cid in range(12):
        phys = cid // 4
        sibs = list(range(phys * 4, phys * 4 + 4))
        cpus.append(
            {
                "cpu_id": cid,
                "core_id": phys,
                "package_id": 0,
                "siblings": sibs,
                "is_primary_thread": (cid == sibs[0]),
                "max_freq_khz": 4000000,
                "capacity": None,
                "bench_score": None,
                "tier": "P",
            }
        )
    plan = auto_tune_hardware.plan_resource_allocation(
        {"cpus": cpus, "logical_count": 12, "physical_count": 3}, has_ethercat=False
    )
    assert int(plan["env"]["HC_TOPOLOGY_MIN_CORES"]) > 12
    assert plan["env"]["HC_V23_CPU"] == "off"
    assert plan["env"]["HC_CONTROL_CPU"] == "off"


def test_hc_rt_cpu_fence_protects_helper_threads_and_run_motion_help_works_with_bad_topo(tmp_path: Path):
    fake_proc = tmp_path / "proc"
    (fake_proc / "555").mkdir(parents=True)
    (fake_proc / "555/cgroup").write_text("0::/hc-rt.slice/hc-control.scope\n", encoding="utf-8")
    # Non-main helper thread (tid != pid) inside hc-rt.slice or matching protected cmdline is protected.
    assert hc_rt_cpu_fence._is_protected_rt_tid(
        555, 556, "python3", "python3 control_worker.py", proc_root=fake_proc
    ) is True
    assert hc_rt_cpu_fence._is_protected_rt_tid(
        777, 778, "fastdds_rx", "/opt/bin/humanoid_motion_control_node", proc_root=fake_proc
    ) is True

    # ./tools/run_motion.sh --help must exit 0 even when HC_CPU_TOPOLOGY_FILE points to a broken file.
    bad_topo = tmp_path / "broken.env"
    bad_topo.write_text("exit 99\n", encoding="utf-8")
    res = subprocess.run(
        ["bash", str(REPO_ROOT / "tools/run_motion.sh"), "--help"],
        env={"PATH": "/usr/bin:/bin", "HC_CPU_TOPOLOGY_FILE": str(bad_topo)},
        capture_output=True,
        text=True,
        check=True,
    )
    assert "Usage: ./tools/run_motion.sh" in res.stdout
