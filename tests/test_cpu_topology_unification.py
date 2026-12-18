"""Regression tests for single-source CPU & RT scheduling topology unification."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess

from tools.diagnostics.hc_rt_cpu_fence import _resolve_fence_policy
from tools.runtime.cpu_topology import detect_ethercat_master, format_cpu_set, load_cpu_topology, parse_cpu_list

REPO_ROOT = Path(__file__).resolve().parents[1]
HC_X1_ROOT = REPO_ROOT.parent / "HC_X1"


def test_parse_and_format_cpu_list_roundtrip() -> None:
    assert parse_cpu_list("0,5-6,8-11") == {0, 5, 6, 8, 9, 10, 11}
    assert parse_cpu_list("off") == set()
    assert format_cpu_set({0, 5, 6, 8, 9, 10, 11}) == "0,5-6,8-11"


def test_shell_scripts_syntax_valid() -> None:
    scripts = [
        REPO_ROOT / "tools/runtime/common_env.sh",
        REPO_ROOT / "run.sh",
        REPO_ROOT / "middleware/start.sh",
        REPO_ROOT / "adapters/start.sh",
    ]
    if (HC_X1_ROOT / "start.sh").is_file():
        scripts.append(HC_X1_ROOT / "start.sh")
    for script in scripts:
        res = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True)
        assert res.returncode == 0, f"{script}: {res.stderr}"


def test_single_file_topology_propagates_to_shell_python_and_fence(tmp_path: Path, monkeypatch) -> None:
    custom_env = tmp_path / "custom_topology.env"
    custom_env.write_text(
        "\n".join(
            [
                'HC_X1L_SUPPORT_CPUS="5-6"',
                'HC_X1L_MARVIN_RT_CPU="4"',
                'HC_X1L_RT_EXCLUSIVE_CPUS="1-4"',
                'HC_STD_SUPPORT_CPUS="4-6"',
                'HC_STD_MARVIN_RT_CPU="1"',
                'HC_STD_RT_EXCLUSIVE_CPUS="1-3"',
                'HC_V23_CPU="2"',
                'HC_CONTROL_CPU="3"',
                'HC_DATASET_CPUS="7"',
                'HC_MEDIA_CPUS="8-11"',
                'HC_SAFE_SYSTEM_CPUS="0,8-11"',
                'HC_V23_NICE="-15"',
                'HC_CAMERA_NICE="-3"',
            ]
        )
        + "\n",
        encoding="utf-8",
    )

    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(custom_env))
    monkeypatch.setenv("HC_HAS_ETHERCAT_MASTER", "1")
    monkeypatch.delenv("HC_SUPPORT_CPUS", raising=False)
    monkeypatch.delenv("HC_X1_SUPPORT_CPUS", raising=False)

    topo_x1l = load_cpu_topology(REPO_ROOT)
    assert topo_x1l.support_cpus == {5, 6}
    assert topo_x1l.marvin_rt_cpu == 4
    assert topo_x1l.rt_exclusive_cpus == {1, 2, 3, 4}
    assert topo_x1l.dataset_cpus == {7}
    assert topo_x1l.media_cpus == {8, 9, 10, 11}
    assert topo_x1l.system_forbidden_cpus == {1, 2, 3, 4, 5, 6, 7}

    pol = _resolve_fence_policy()
    assert pol["support_cores"] == {5, 6}
    assert pol["rt_exclusive_cores"] == {1, 2, 3, 4}
    assert pol["system_forbidden_cores"] == {1, 2, 3, 4, 5, 6, 7}

    # Verify bash common_env.sh resolves identical values
    shell_cmd = (
        f'source "{REPO_ROOT / "tools/runtime/common_env.sh"}" && '
        f'hc_load_cpu_topology "{REPO_ROOT}" && '
        'python3 -c \'import json,os; print(json.dumps({k: os.environ.get(k) for k in ['
        '"HC_SUPPORT_CPUS","HC_X1_SUPPORT_CPUS","HC_MARVIN_RT_CPU","HC_RT_EXCLUSIVE_CPUS",'
        '"HC_V23_CPU","HC_CONTROL_CPU","HC_DATASET_CPUS","HC_MEDIA_CPUS","HC_CAMERA_NICE"]}))\''
    )
    env = os.environ.copy()
    env["HC_CPU_TOPOLOGY_FILE"] = str(custom_env)
    env["HC_HAS_ETHERCAT_MASTER"] = "1"
    env.pop("HC_SUPPORT_CPUS", None)
    env.pop("HC_X1_SUPPORT_CPUS", None)
    out = subprocess.check_output(["bash", "-c", shell_cmd], env=env, text=True)
    resolved = json.loads(out)
    assert resolved == {
        "HC_SUPPORT_CPUS": "5-6",
        "HC_X1_SUPPORT_CPUS": "5-6",
        "HC_MARVIN_RT_CPU": "4",
        "HC_RT_EXCLUSIVE_CPUS": "1-4",
        "HC_V23_CPU": "2",
        "HC_CONTROL_CPU": "3",
        "HC_DATASET_CPUS": "7",
        "HC_MEDIA_CPUS": "8-11",
        "HC_CAMERA_NICE": "-3",
    }

    # Verify explicit env override still wins over cpu_topology.env
    env["HC_SUPPORT_CPUS"] = "6"
    out_ov = subprocess.check_output(["bash", "-c", shell_cmd], env=env, text=True)
    assert json.loads(out_ov)["HC_SUPPORT_CPUS"] == "6"


def test_standalone_fence_script_parses_inline_comments(tmp_path: Path) -> None:
    import shutil
    standalone = tmp_path / "hc-rt-cpu-fence.py"
    shutil.copy2(REPO_ROOT / "tools/diagnostics/hc_rt_cpu_fence.py", standalone)
    env = os.environ.copy()
    env["HC_CPU_TOPOLOGY_FILE"] = str(REPO_ROOT / "tools/runtime/cpu_topology.env")
    env["HC_HAS_ETHERCAT_MASTER"] = "1"
    out = subprocess.check_output(
        [
            "/usr/bin/python3",
            "-c",
            (
                "import importlib.util, json; "
                f"spec = importlib.util.spec_from_file_location('fence', '{standalone}'); "
                "mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod); "
                "pol = mod._resolve_fence_policy(); "
                "print(json.dumps({'rt': sorted(pol['rt_exclusive_cores']), 'sup': sorted(pol['support_cores']), 'ds': sorted(pol['dataset_cores'])}))"
            ),
        ],
        env=env,
        text=True,
    )
    assert json.loads(out) == {"rt": [1, 2, 3, 4], "sup": [5, 6], "ds": [7]}


def test_detect_ethercat_master_recognizes_x1_test_redis_and_x1l_joint_driver(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.delenv("HC_HAS_ETHERCAT_MASTER", raising=False)
    fake_proc = tmp_path / "proc"
    fake_proc.mkdir()

    def _add_proc(pid: int, cmd: bytes) -> None:
        d = fake_proc / str(pid)
        d.mkdir()
        (d / "cmdline").write_bytes(cmd)

    _add_proc(100, b"pytest\x00tests/test_redis_helper.py\x00")
    assert detect_ethercat_master(proc_root=fake_proc) is False

    _add_proc(101, b"./build/test_redis\x00")
    assert detect_ethercat_master(proc_root=fake_proc) is True

    (fake_proc / "101" / "cmdline").write_bytes(b"pytest\x00other\x00")
    _add_proc(102, b"/home/niic/Projects/JointDriver/build-ec/examples/joint_driver_redis\x00")
    assert detect_ethercat_master(proc_root=fake_proc) is True


