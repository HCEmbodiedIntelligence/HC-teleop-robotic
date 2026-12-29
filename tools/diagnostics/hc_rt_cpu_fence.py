#!/usr/bin/env python3
"""Fence non-RT system/SSH/VSCode tasks and camera_driver using unified cpu_topology.env.

Works both inside the HC-teleop-robotic repository and when installed standalone
at /usr/local/bin/hc-rt-cpu-fence.py (reads /etc/hc-robot/cpu_topology.env,
~/.config/hc-robot/cpu_topology.env, or HC-teleop-robotic/tools/runtime/cpu_topology.env).
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

PROTECTED_COMMS = {
    "ecat_task",
    "humanoid_motion",
    "control-actor",
    "hc_tj_marvin_br",
    "controller_v2_3",
    "openarmx_hc_rob",
    "humanoid_driver",
    "control_v2_3_ro",
}

PROTECTED_CMDLINE_TOKENS = (
    "openarmx_hc_robot_adapter",
    "humanoid_driver_runtime_node",
    "control_v2_3_ros2.py",
    "controller_v2_3_ros2_cpp",
    "humanoid_motion_control_node",
    "hc_tj_marvin_bridge",
)


def _is_protected_rt_tid(
    pid: int,
    tid: int,
    comm: str,
    cmdline: str,
    *,
    proc_root: Path = Path("/proc"),
) -> bool:
    if comm in PROTECTED_COMMS:
        return True
    if cmdline and any(tok in cmdline for tok in PROTECTED_CMDLINE_TOKENS):
        return True
    try:
        from tools.runtime.process_policy import current_systemd_slice

        if current_systemd_slice(proc_root / str(pid) / "cgroup") == "hc-rt.slice":
            return True
    except Exception:
        pass
    if hasattr(os, "sched_getscheduler"):
        try:
            sched = os.sched_getscheduler(tid)
            rt_policies = {
                p
                for p in (
                    getattr(os, "SCHED_FIFO", None),
                    getattr(os, "SCHED_RR", None),
                )
                if p is not None
            }
            if sched in rt_policies:
                return True
        except OSError:
            pass
    return False

_REPO_ROOT = Path(__file__).resolve().parents[2]
if (_REPO_ROOT / "tools" / "runtime" / "cpu_topology.py").is_file():
    if str(_REPO_ROOT) not in sys.path:
        sys.path.insert(0, str(_REPO_ROOT))


def _parse_cpu_list_fallback(spec: str) -> set[int]:
    cpus: set[int] = set()
    for part in str(spec or "").strip().split(","):
        part = part.strip()
        if not part or part.lower() in {"off", "none", "false", "auto"}:
            continue
        if "-" in part:
            a, b = (int(x) for x in part.split("-", 1))
            if a <= b:
                cpus.update(range(a, b + 1))
        else:
            cpus.add(int(part))
    return cpus


def _format_cpu_set_fallback(cpus: set[int]) -> str:
    if not cpus:
        return ""
    ordered = sorted(cpus)
    out: list[str] = []
    start = prev = ordered[0]
    for c in ordered[1:]:
        if c == prev + 1:
            prev = c
        else:
            out.append(f"{start}-{prev}" if start != prev else f"{start}")
            start = prev = c
    out.append(f"{start}-{prev}" if start != prev else f"{start}")
    return ",".join(out)


def _detect_effective_online_cpus() -> set[int]:
    """Return effective online & cgroup-permitted CPU IDs."""
    try:
        from tools.runtime.process_policy import (
            _detect_cgroup_cpuset,
            _detect_online_cpus,
            is_hc_slice_or_fenced_cgroup,
        )

        online = _detect_online_cpus()
        cg = _detect_cgroup_cpuset()
        if online and cg and is_hc_slice_or_fenced_cgroup(cgroup_set=cg, online_cpus=online):
            return online
        return (online & cg) if (online and cg) else (online or cg)
    except Exception:
        pass
    try:
        online = _parse_cpu_list_fallback(
            Path("/sys/devices/system/cpu/online").read_text(encoding="utf-8")
        )
        if online:
            return online
    except (OSError, ValueError):
        pass
    return set(range(max(1, int(os.cpu_count() or 1))))


def _resolve_fence_policy() -> dict[str, object]:
    """Load fence CPU sets from unified cpu_topology.env (with standalone fallback)."""
    try:
        from tools.runtime.cpu_topology import format_cpu_set, load_cpu_topology
        topo = load_cpu_topology()
        return {
            "source_file": topo.source_file,
            "min_cores": max(1, int(topo.min_cores)),
            "has_ethercat_master": topo.has_ethercat_master,
            "fence_daemon_cpu": topo.fence_daemon_cpu,
            "rt_exclusive_cores": set(topo.rt_exclusive_cpus),
            "support_cores": set(topo.support_cpus),
            "dataset_cores": set(topo.dataset_cpus),
            "cam_target": set(topo.media_cpus),
            "safe_system_cores": set(topo.safe_system_cpus),
            "system_forbidden_cores": set(topo.system_forbidden_cpus),
            "fmt": format_cpu_set,
        }
    except Exception:
        pass

    # Standalone fallback when installed at /usr/local/bin/hc-rt-cpu-fence.py as root
    candidates = [
        Path(os.environ["HC_CPU_TOPOLOGY_FILE"]) if os.environ.get("HC_CPU_TOPOLOGY_FILE") else None,
        Path("/etc/hc-robot/cpu_topology.env"),
        Path("/home/niic/.config/hc-robot/cpu_topology.env"),
        Path.home() / ".config" / "hc-robot" / "cpu_topology.env",
        Path("/home/niic/HC-teleop-robotic/runtime/cpu_topology.local.env"),
        Path("/home/niic/HC-teleop-robotic/tools/runtime/cpu_topology.env"),
        Path("/opt/hc-teleop-robotic/tools/runtime/cpu_topology.env"),
    ]
    cfg: dict[str, str] = {}
    src = "<standalone-default>"
    for cand in candidates:
        if cand is not None and cand.is_file():
            src = str(cand)
            for raw in cand.read_text(encoding="utf-8", errors="replace").splitlines():
                line = raw.strip()
                if not line or line.startswith("#"):
                    continue
                if line.startswith("export ") or line.startswith("export\t"):
                    line = line[6:].lstrip()
                if "=" not in line or line.startswith("#"):
                    continue
                k, v = line.split("=", 1)
                v = v.strip()
                if v and v[0] in {'"', "'"}:
                    end_q = v.find(v[0], 1)
                    v = v[1:end_q].strip() if end_q > 0 else v.split("#", 1)[0].strip().strip('"').strip("'")
                elif "#" in v:
                    v = v.split("#", 1)[0].strip()
                cfg[k.strip()] = v
            break

    def _has_ecat_cmd(raw_cmd: bytes) -> bool:
        if b"joint_driver_redis" in raw_cmd:
            return True
        return any(tok.rsplit(b"/", 1)[-1] == b"test_redis" for tok in raw_cmd.split(b"\x00") if tok)

    has_ecat = False
    for e in os.listdir("/proc"):
        if not e.isdigit():
            continue
        cmd_path = Path("/proc") / e / "cmdline"
        if not cmd_path.exists():
            continue
        try:
            if _has_ecat_cmd(cmd_path.read_bytes()):
                has_ecat = True
                break
        except OSError:
            continue
    rt_excl = _parse_cpu_list_fallback(
        os.environ.get("HC_RT_EXCLUSIVE_CPUS")
        or (cfg.get("HC_X1L_RT_EXCLUSIVE_CPUS", "1-4") if has_ecat else cfg.get("HC_STD_RT_EXCLUSIVE_CPUS", "1-3"))
    )
    support = _parse_cpu_list_fallback(
        os.environ.get("HC_SUPPORT_CPUS")
        or (cfg.get("HC_X1L_SUPPORT_CPUS", "5-6") if has_ecat else cfg.get("HC_STD_SUPPORT_CPUS", "4-6"))
    )
    dataset = _parse_cpu_list_fallback(os.environ.get("HC_DATASET_CPUS") or cfg.get("HC_DATASET_CPUS", "7"))
    media = _parse_cpu_list_fallback(os.environ.get("HC_MEDIA_CPUS") or cfg.get("HC_MEDIA_CPUS", "8-11"))
    safe_sys = _parse_cpu_list_fallback(os.environ.get("HC_SAFE_SYSTEM_CPUS") or cfg.get("HC_SAFE_SYSTEM_CPUS", "0,8-11"))
    try:
        fence_cpu = max(0, int(os.environ.get("HC_FENCE_DAEMON_CPU") or cfg.get("HC_FENCE_DAEMON_CPU", "0")))
    except ValueError:
        fence_cpu = 0
    try:
        min_cores = max(1, int(os.environ.get("HC_TOPOLOGY_MIN_CORES") or cfg.get("HC_TOPOLOGY_MIN_CORES", "12")))
    except ValueError:
        min_cores = 12
    all_managed = rt_excl | support | dataset | media | safe_sys | {fence_cpu}
    return {
        "source_file": src,
        "min_cores": min_cores,
        "has_ethercat_master": has_ecat,
        "fence_daemon_cpu": fence_cpu,
        "rt_exclusive_cores": rt_excl,
        "support_cores": support,
        "dataset_cores": dataset,
        "cam_target": media,
        "safe_system_cores": safe_sys,
        "system_forbidden_cores": all_managed - safe_sys,
        "fmt": _format_cpu_set_fallback,
    }


def sweep_once(policy: dict[str, object] | None = None) -> int:
    pol = policy or _resolve_fence_policy()
    min_cores = max(1, int(pol.get("min_cores", 12)))  # type: ignore[arg-type]
    raw_online = pol.get("online_cores")
    effective_online: set[int] = (
        set(raw_online)  # type: ignore[arg-type]
        if isinstance(raw_online, (set, frozenset, list, tuple))
        else _detect_effective_online_cpus()
    )
    if len(effective_online) < min_cores:
        return 0
    cam_target: set[int] = set(pol["cam_target"]) & effective_online  # type: ignore[arg-type]
    safe_system_cores: set[int] = set(pol["safe_system_cores"]) & effective_online  # type: ignore[arg-type]
    rt_exclusive_cores: set[int] = pol["rt_exclusive_cores"]  # type: ignore[assignment]
    system_forbidden_cores: set[int] = pol["system_forbidden_cores"]  # type: ignore[assignment]

    hc_markers: list[str] = [
        "/HC_X1/",
        "/HC-teleop-robotic/",
        "/hc-teleop-robotic/",
        "middleware.core.",
        "multiprocessing.spawn",
        "multiprocessing.resource_tracker",
        "omnihand_o10_rs485_bridge",
        "joint_driver_redis",
        "/test_redis",
        "humanoid_motion_control_node",
        "controller_v2_3_ros2_cpp",
        "control_v2_3_ros2.py",
        "hc_tj_marvin_bridge",
        "openarmx_hc_robot_adapter",
        "humanoid_driver_runtime_node",
    ]
    if (_REPO_ROOT / "tools" / "runtime" / "cpu_topology.py").is_file():
        repo_str = str(_REPO_ROOT)
        if repo_str not in hc_markers:
            hc_markers.append(repo_str)
        if _REPO_ROOT.name and f"/{_REPO_ROOT.name}/" not in hc_markers:
            hc_markers.append(f"/{_REPO_ROOT.name}/")
    env_root = os.environ.get("HC_TELEOP_ROOT", "").strip()
    if env_root and env_root not in hc_markers:
        hc_markers.append(env_root)

    moved = 0
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            pid_aff = set(os.sched_getaffinity(pid))
        except OSError:
            continue
        p = Path("/proc") / entry
        try:
            raw_cmd = (p / "cmdline").read_bytes()
            if not raw_cmd:
                continue
            cmdline = raw_cmd.replace(b"\x00", b" ").decode("utf-8", errors="replace")
            is_cam_drv = "camera_driver" in cmdline
            tids = [int(t) for t in os.listdir(p / "task") if t.isdigit()]
            if is_cam_drv and (not cam_target or (len(tids) == 1 and pid_aff == cam_target)):
                continue
            if not is_cam_drv and safe_system_cores and len(tids) == 1 and pid_aff <= safe_system_cores:
                continue
            is_hc = (
                (not is_cam_drv)
                and (not cmdline.startswith(("sshd:", "bash -c")))
                and any(k in cmdline for k in hc_markers)
            )
        except OSError:
            continue
        for tid in tids:
            try:
                cur = set(os.sched_getaffinity(tid))
                if is_cam_drv:
                    if cam_target and cur != cam_target:
                        os.sched_setaffinity(tid, cam_target)
                        moved += 1
                    continue
                forbidden = rt_exclusive_cores if is_hc else system_forbidden_cores
                if not (cur & forbidden):
                    continue
                comm = (p / "task" / str(tid) / "comm").read_text(encoding="utf-8", errors="replace").strip()
                if _is_protected_rt_tid(pid, tid, comm, cmdline):
                    continue
                nxt = (cur - forbidden) & effective_online
                if not nxt:
                    nxt = safe_system_cores or (effective_online - forbidden)
                if nxt and nxt != cur:
                    os.sched_setaffinity(tid, nxt)
                    moved += 1
            except OSError:
                pass
    return moved


def print_status() -> int:
    pol = _resolve_fence_policy()
    fmt = pol["fmt"]  # type: ignore[assignment]
    min_cores = max(1, int(pol.get("min_cores", 12)))  # type: ignore[arg-type]
    raw_online = pol.get("online_cores")
    eff_online: set[int] = (
        set(raw_online)  # type: ignore[arg-type]
        if isinstance(raw_online, (set, frozenset, list, tuple))
        else _detect_effective_online_cpus()
    )
    fence_active = len(eff_online) >= min_cores
    rt_cores: set[int] = pol["rt_exclusive_cores"]  # type: ignore[assignment]
    occupants: dict[int, list[str]] = {c: [] for c in sorted(rt_cores)}
    leaks = 0
    if fence_active:
        for entry in os.listdir("/proc"):
            if not entry.isdigit():
                continue
            pid = int(entry)
            p = Path("/proc") / entry
            try:
                raw_cmd = (p / "cmdline").read_bytes()
                if not raw_cmd:
                    continue
                cmdline = raw_cmd.replace(b"\x00", b" ").decode("utf-8", errors="replace")
                task_dir = p / "task"
                for t in os.listdir(task_dir):
                    if not t.isdigit():
                        continue
                    tid = int(t)
                    aff = set(os.sched_getaffinity(tid))
                    overlap = aff & rt_cores
                    if not overlap:
                        continue
                    comm = (task_dir / t / "comm").read_text(encoding="utf-8", errors="replace").strip()
                    for c in sorted(overlap):
                        occupants[c].append(f"PID={entry}/TID={tid}({comm})")
                    if not _is_protected_rt_tid(pid, tid, comm, cmdline):
                        leaks += 1
            except OSError:
                continue

    report = {
        "topology_source": pol["source_file"],
        "active": fence_active,
        "has_ethercat_master": pol["has_ethercat_master"],
        "fence_daemon_cpu": pol["fence_daemon_cpu"],
        "rt_exclusive_cpus": fmt(rt_cores),
        "support_cpus": fmt(pol["support_cores"]),
        "dataset_cpus": fmt(pol["dataset_cores"]),
        "media_cpus": fmt(pol["cam_target"]),
        "safe_system_cpus": fmt(pol["safe_system_cores"]),
        "rt_core_occupants": {str(k): v for k, v in occupants.items()},
        "unprotected_rt_leaks": leaks,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if leaks == 0 else 1


def main() -> None:
    pol = _resolve_fence_policy()
    eff_online = _detect_effective_online_cpus()
    if (
        hasattr(os, "sched_setaffinity")
        and len(eff_online) >= int(pol.get("min_cores", 12))  # type: ignore[arg-type]
        and int(pol["fence_daemon_cpu"]) in eff_online  # type: ignore[arg-type]
    ):
        try:
            os.sched_setaffinity(0, {int(pol["fence_daemon_cpu"])})  # type: ignore[arg-type]
        except OSError:
            pass
    if "--status" in sys.argv:
        raise SystemExit(print_status())
    if "--daemon" in sys.argv:
        while True:
            # Re-read topology file every 5s so live edits take effect without daemon restart
            try:
                pol = _resolve_fence_policy()
            except Exception as exc:
                sys.stderr.write(f"[hc-rt-cpu-fence] warning: reload failed: {exc}\n")
            for _ in range(10):
                try:
                    sweep_once(pol)
                except Exception as exc:
                    sys.stderr.write(f"[hc-rt-cpu-fence] warning: sweep failed: {exc}\n")
                time.sleep(0.5)
    else:
        moved = sweep_once(pol)
        print(
            f"[hc-rt-cpu-fence] Fenced {moved} user TIDs out of RT/control/dataset cores "
            f"(source={pol['source_file']})"
        )


if __name__ == "__main__":
    main()
