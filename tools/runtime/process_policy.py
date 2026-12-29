#!/usr/bin/env python3
"""Declarative single-source process CPU affinity and scheduling policy."""
from __future__ import annotations

from dataclasses import dataclass
import logging
import os
from pathlib import Path
import re
import shutil
import subprocess
import threading
from typing import Any, Callable

from tools.runtime.cpu_topology import (
    CpuTopology,
    format_cpu_set,
    is_auto_exported_topology_var,
    load_cpu_topology,
    parse_cpu_list,
)


PROCESS_ROLES: frozenset[str] = frozenset(
    {
        "control_rt",
        "solver_rt",
        "control_support",
        "dataset_projection",
        "recording_reader_shared",
        "recording_reader_media",
        "recording_writer",
        "artifact_worker",
        "qos_observer",
    }
)


ROLE_TO_SLICE: dict[str, str] = {
    "control_rt": "hc-rt.slice",
    "solver_rt": "hc-rt.slice",
    "control_support": "hc-support.slice",
    "dataset_projection": "hc-support.slice",
    "qos_observer": "hc-support.slice",
    "recording_reader_shared": "hc-media.slice",
    "recording_reader_media": "hc-media.slice",
    "recording_writer": "hc-media.slice",
    "artifact_worker": "hc-background.slice",
}

ALLOWED_SLICES: frozenset[str] = frozenset(ROLE_TO_SLICE.values())
# Thread-only roles run inside another process (e.g. control_worker or server.py)
# and must NEVER migrate the owning PID's cgroup slice.
THREAD_ONLY_ROLES: frozenset[str] = frozenset({"qos_observer"})
DEFAULT_SLICE_HELPER = "/usr/local/libexec/hc-move-to-slice"
_SLICE_WARNED: set[tuple[str, str]] = set()
_SLICE_WARN_LOCK = threading.Lock()


def _warn_slice_once(slice_unit: str, reason: str, message: str) -> None:
    key = (slice_unit, reason)
    with _SLICE_WARN_LOCK:
        if key in _SLICE_WARNED:
            return
        _SLICE_WARNED.add(key)
    logging.getLogger(__name__).warning("%s", message)


def resolve_role_slice(role: str) -> str:
    """Return the declarative systemd slice unit owning CPU isolation for `role`."""
    if role not in ROLE_TO_SLICE:
        raise ValueError(f"Unknown process role: {role!r}; expected one of {sorted(PROCESS_ROLES)}")
    return ROLE_TO_SLICE[role]


def current_systemd_slice(proc_cgroup_path: Path = Path("/proc/self/cgroup")) -> str:
    """Detect the active `*.slice` unit for the current process from /proc/self/cgroup."""
    try:
        lines = Path(proc_cgroup_path).read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return ""
    v2_slice = ""
    systemd_slice = ""
    fallback_slice = ""
    for line in lines:
        parts = line.split(":", 2)
        if len(parts) != 3:
            continue
        hierarchy, controllers, cg_path = parts[0].strip(), parts[1].strip(), parts[2].strip()
        found = ""
        for seg in reversed(cg_path.split("/")):
            if seg.endswith(".slice"):
                found = seg
                break
        if not found:
            continue
        if hierarchy == "0" and controllers == "":
            v2_slice = found
        elif controllers == "name=systemd" and not systemd_slice:
            systemd_slice = found
        elif not fallback_slice:
            fallback_slice = found
    return v2_slice or systemd_slice or fallback_slice


def enter_systemd_slice(
    slice_unit: str,
    *,
    pid: int | None = None,
    tag: str = "proc",
    helper_path: str | None = None,
    proc_cgroup_path: Path | None = None,
    runner: Callable[..., Any] | None = None,
) -> bool:
    """Move `pid` (default: current process) into one of the 4 allowlisted `hc-*.slice` units.

    Uses the installed locked-down helper `/usr/local/libexec/hc-move-to-slice`
    (directly as root, or via non-interactive `sudo -n` when configured by
    `sudo ./tools/runtime/systemd/install_slices.sh --apply --allow-user $USER`).
    Never prompts for passwords and never falls back to user-space `sched_setaffinity`.
    """
    if slice_unit not in ALLOWED_SLICES:
        raise ValueError(f"Disallowed systemd slice: {slice_unit!r}; expected one of {sorted(ALLOWED_SLICES)}")
    target_pid = os.getpid() if pid is None else int(pid)
    if target_pid <= 0:
        raise ValueError(f"Invalid target pid: {target_pid}")
    cg_path = Path(proc_cgroup_path) if proc_cgroup_path is not None else Path(f"/proc/{target_pid}/cgroup")
    if current_systemd_slice(cg_path) == slice_unit:
        return True
    if os.name != "posix":
        return False
    if os.environ.get("HC_SYSTEMD_SLICE_ENTER", "1").strip().lower() in {"0", "false", "off", "no"}:
        return False
    is_root = hasattr(os, "geteuid") and os.geteuid() == 0
    env_helper = "" if is_root else os.environ.get("HC_SYSTEMD_SLICE_HELPER", "").strip()
    if os.environ.get("PYTEST_CURRENT_TEST") and runner is None and helper_path is None and not env_helper:
        return False

    resolved_helper = helper_path or env_helper
    if not resolved_helper:
        if os.path.isfile(DEFAULT_SLICE_HELPER) and os.access(DEFAULT_SLICE_HELPER, os.X_OK):
            resolved_helper = DEFAULT_SLICE_HELPER
        elif is_root:
            repo_helper = Path(__file__).resolve().parent / "systemd" / "hc-move-to-slice"
            if repo_helper.is_file() and os.access(repo_helper, os.X_OK):
                resolved_helper = str(repo_helper)
    if not resolved_helper or (runner is None and not (os.path.isfile(resolved_helper) and os.access(resolved_helper, os.X_OK))):
        _warn_slice_once(
            slice_unit,
            "helper_missing",
            f"[systemd-slice] {slice_unit} helper not installed ({DEFAULT_SLICE_HELPER}); "
            "run `sudo ./tools/runtime/systemd/install_slices.sh --apply --fence-system --allow-user $USER` "
            "to enable kernel CPU isolation and SCHED_FIFO",
        )
        return False

    safe_tag = re.sub(r"[^a-z0-9_-]+", "-", str(tag or "proc").lower()).strip("-")[:24] or "proc"
    if is_root:
        cmd = [str(resolved_helper), slice_unit, str(target_pid), safe_tag]
    else:
        sudo_bin = shutil.which("sudo")
        if not sudo_bin and runner is None:
            _warn_slice_once(
                slice_unit,
                "sudo_missing",
                f"[systemd-slice] sudo unavailable; cannot move pid {target_pid} into {slice_unit}",
            )
            return False
        cmd = [sudo_bin or "sudo", "-n", str(resolved_helper), slice_unit, str(target_pid), safe_tag]

    try:
        if runner is not None:
            proc = runner(cmd)
        else:
            run_env = (
                {k: v for k, v in os.environ.items() if k != "SUDO_UID"}
                if is_root and "SUDO_UID" in os.environ
                else None
            )
            proc = subprocess.run(
                cmd,
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                timeout=3.0,
                check=False,
                env=run_env,
            )
    except (OSError, subprocess.SubprocessError) as exc:
        _warn_slice_once(
            slice_unit,
            "exec_error",
            f"[systemd-slice] failed to invoke {resolved_helper} for {slice_unit}: {exc}",
        )
        return False

    if getattr(proc, "returncode", 1) != 0:
        err_msg = str(getattr(proc, "stderr", "") or "").strip().splitlines()
        detail = err_msg[0][:200] if err_msg else f"rc={getattr(proc, 'returncode', 1)}"
        _warn_slice_once(
            slice_unit,
            "move_failed",
            f"[systemd-slice] could not enter {slice_unit} ({detail}); "
            "run `sudo ./tools/runtime/systemd/install_slices.sh --apply --fence-system --allow-user $USER`",
        )
        return False
    if runner is not None:
        return True
    return current_systemd_slice(cg_path) == slice_unit


@dataclass(frozen=True)
class RolePolicy:
    role: str
    cpus: frozenset[int]
    nice: int | None = None
    transcode_pool_cpus: frozenset[int] = frozenset()
    applied_affinity: bool = False
    applied_nice: bool = False
    degraded: bool = False
    disabled: bool = False
    source_file: str = "<builtin>"
    slice_unit: str = ""
    applied_slice: bool = False


def is_hc_slice_or_fenced_cgroup(
    *,
    proc_cgroup_path: Path = Path("/proc/self/cgroup"),
    cgroup_set: set[int] | None = None,
    online_cpus: set[int] | None = None,
    topology: CpuTopology | None = None,
    repo_root: Path | None = None,
    cgroup_root: Path = Path("/sys/fs/cgroup"),
    runtime_control_dir: Path = Path("/run/systemd/system.control"),
) -> bool:
    """Return True when the process is inside an HC slice or a --fence-system fenced slice.

    Distinguishes HC's own systemd CPU partitioning (which intentionally restricts
    each slice or fenced `user.slice`/`system.slice` to a subset of host cores) from
    external container cpuset limits (e.g. Docker `--cpuset-cpus`).
    """
    active_slice = current_systemd_slice(proc_cgroup_path)
    if active_slice in ALLOWED_SLICES:
        return True
    in_user_or_system = active_slice in {"user.slice", "system.slice"} or active_slice.startswith(
        ("user-", "system-")
    )
    if not in_user_or_system:
        try:
            cg_text = Path(proc_cgroup_path).read_text(encoding="utf-8", errors="replace")
            if "/user.slice" in cg_text or "/system.slice" in cg_text:
                in_user_or_system = True
        except OSError:
            pass
    if in_user_or_system:
        online = set(online_cpus) if online_cpus is not None else _detect_online_cpus()
        cg = (
            set(cgroup_set)
            if cgroup_set is not None
            else _detect_cgroup_cpuset(proc_cgroup_path=proc_cgroup_path, cgroup_root=cgroup_root)
        )
        if cg and cg < online:
            topo = topology if topology is not None else load_cpu_topology(repo_root, prefer_mode_specific=True)
            fenced_expected = set(topo.safe_system_cpus) & online
            if fenced_expected and cg == fenced_expected:
                return True
            if (cgroup_root / "hc-rt.slice").is_dir():
                if (
                    (runtime_control_dir / "user.slice.d" / "50-AllowedCPUs.conf").is_file()
                    or (runtime_control_dir / "system.slice.d" / "50-AllowedCPUs.conf").is_file()
                ):
                    return True
                root_eff = _read_cpu_file(str(cgroup_root / "cpuset.cpus.effective"))
                if root_eff and root_eff >= online:
                    for slice_name in ("user.slice", "system.slice"):
                        pinned = _read_cpu_file(str(cgroup_root / slice_name / "cpuset.cpus"))
                        if pinned and pinned < online:
                            return True
    return False


def hc_rt_slice_is_isolated(
    *,
    proc_cgroup_path: Path = Path("/proc/self/cgroup"),
    cgroup_root: Path = Path("/sys/fs/cgroup"),
    online_cpus: set[int] | None = None,
    topology: CpuTopology | None = None,
    repo_root: Path | None = None,
) -> tuple[bool, str]:
    """Return (True, '') only when inside `hc-rt.slice` with real kernel CPU pinning.

    Prevents `--allow-degraded` (unpinned `hc-rt.slice` on <min_cores hosts) from
    enabling SCHED_FIFO on shared cores.
    """
    active_slice = current_systemd_slice(proc_cgroup_path)
    if active_slice != "hc-rt.slice":
        return False, f"slice={active_slice or '<none>'}"
    online = set(online_cpus) if online_cpus is not None else _detect_online_cpus()
    topo = topology if topology is not None else load_cpu_topology(repo_root, prefer_mode_specific=True)
    if len(online) < topo.min_cores:
        return False, f"degraded host ({len(online)} online CPUs < min_cores={topo.min_cores})"
    rt_pinned_file = cgroup_root / "hc-rt.slice" / "cpuset.cpus"
    if rt_pinned_file.is_file():
        try:
            if not rt_pinned_file.read_text(encoding="utf-8", errors="replace").strip():
                return False, "hc-rt.slice has empty cpuset.cpus (unpinned/degraded slice)"
        except OSError:
            pass
    cg_set = _detect_cgroup_cpuset(proc_cgroup_path=proc_cgroup_path, cgroup_root=cgroup_root)
    rt_allows_cpu0 = 0 in set(topo.rt_exclusive_cpus)
    if cg_set:
        if not (cg_set < online):
            return False, "hc-rt.slice has no AllowedCPUs isolation (unpinned/degraded slice)"
        if 0 in cg_set and 0 in online and not rt_allows_cpu0:
            return False, "hc-rt.slice includes CPU 0 (shared housekeeping core)"
        return True, ""
    # Fallback to process sched_getaffinity ONLY when no cgroup cpuset file is readable
    # (e.g. unit tests mocking current_systemd_slice outside /sys/fs/cgroup).
    aff: set[int] = set()
    if hasattr(os, "sched_getaffinity"):
        try:
            aff = set(os.sched_getaffinity(0)) & online
        except OSError:
            aff = set()
    if not (aff and aff < online):
        return False, "hc-rt.slice has no AllowedCPUs isolation (unpinned/degraded slice)"
    if 0 in aff and 0 in online and not rt_allows_cpu0:
        return False, "process affinity includes CPU 0 (isolcpus/shared housekeeping core)"
    return True, ""


def _read_cpu_file(path: str) -> set[int]:
    try:
        with open(path, encoding="utf-8") as f:
            return parse_cpu_list(f.read())
    except (OSError, ValueError):
        return set()


def _detect_online_cpus() -> set[int]:
    online = _read_cpu_file("/sys/devices/system/cpu/online")
    if online:
        return online
    count = os.cpu_count() or 1
    return set(range(count))


def _detect_cgroup_cpuset(
    *,
    proc_cgroup_path: Path = Path("/proc/self/cgroup"),
    cgroup_root: Path = Path("/sys/fs/cgroup"),
) -> set[int]:
    """Read process-level cgroup v2/v1 effective cpuset ceiling; empty means unrestricted beyond online CPUs."""
    # Always resolve /proc/self/cgroup FIRST so systemd slice AllowedCPUs or container
    # sub-cgroups are honored instead of reading the host-wide root cgroup mask.
    try:
        with open(str(proc_cgroup_path), encoding="utf-8", errors="replace") as f:
            lines = f.read().splitlines()
    except OSError:
        lines = []

    v2_rels: list[str] = []
    v1_rels: list[str] = []
    for line in lines:
        parts = line.split(":", 2)
        if len(parts) != 3:
            continue
        _hid, controllers, rel_path = parts
        rel = rel_path.strip().lstrip("/")
        if controllers == "":
            v2_rels.append(rel)
        elif "cpuset" in controllers.split(","):
            v1_rels.append(rel)

    for rel in v2_rels:
        cur = (cgroup_root / rel) if rel else cgroup_root
        while True:
            for fname in ("cpuset.cpus.effective", "cpuset.cpus"):
                parsed = _read_cpu_file(str(cur / fname))
                if parsed:
                    return parsed
            if cur == cgroup_root or cgroup_root not in cur.parents:
                break
            cur = cur.parent

    for rel in v1_rels:
        v1_base = cgroup_root / "cpuset"
        cur = (v1_base / rel) if rel else v1_base
        while True:
            for fname in ("cpuset.effective_cpus", "cpuset.cpus"):
                parsed = _read_cpu_file(str(cur / fname))
                if parsed:
                    return parsed
            if cur == v1_base or v1_base not in cur.parents:
                break
            cur = cur.parent

    v2_root = _read_cpu_file(str(cgroup_root / "cpuset.cpus.effective"))
    if v2_root:
        return v2_root
    return _read_cpu_file(str(cgroup_root / "cpuset" / "cpuset.effective_cpus"))


_ORIGINAL_DETECT_CGROUP_CPUSET = _detect_cgroup_cpuset


def _clamp_nice(value: int, *, min_nice: int = -19, max_nice: int = 19) -> int:
    return max(min_nice, min(max_nice, int(value)))


def _parse_int_env(name: str, default: int, *, min_nice: int = -19, max_nice: int = 19) -> int:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return _clamp_nice(default, min_nice=min_nice, max_nice=max_nice)
    try:
        return _clamp_nice(int(raw), min_nice=min_nice, max_nice=max_nice)
    except ValueError:
        return _clamp_nice(default, min_nice=min_nice, max_nice=max_nice)


def _is_disabled_spec(spec: str) -> bool:
    return spec.strip().lower() in {"off", "none", "false"}


def _parse_explicit_cpu_override(spec: str) -> set[int] | None:
    text = spec.strip().lower()
    if not text or text == "auto" or text in {"off", "none", "false"}:
        return None
    try:
        parsed = parse_cpu_list(text)
        return parsed if parsed else None
    except ValueError:
        return None


def resolve_role_policy(
    role: str,
    *,
    topology: CpuTopology | None = None,
    online_cpus: set[int] | None = None,
    allowed_cpus: set[int] | None = None,
    cpuset_cpus: set[int] | None = None,
    isolated_cpus: set[int] | None = None,
    repo_root: Path | None = None,
) -> RolePolicy:
    """Resolve declarative CPU policy, systemd slice, and nice priority for a named runtime role."""
    policy = _resolve_role_policy_impl(
        role,
        topology=topology,
        online_cpus=online_cpus,
        allowed_cpus=allowed_cpus,
        cpuset_cpus=cpuset_cpus,
        isolated_cpus=isolated_cpus,
        repo_root=repo_root,
    )
    if policy.slice_unit:
        return policy
    return RolePolicy(
        role=policy.role,
        cpus=policy.cpus,
        nice=policy.nice,
        transcode_pool_cpus=policy.transcode_pool_cpus,
        applied_affinity=policy.applied_affinity,
        applied_nice=policy.applied_nice,
        degraded=policy.degraded,
        disabled=policy.disabled,
        source_file=policy.source_file,
        slice_unit=resolve_role_slice(role),
    )


def _resolve_role_policy_impl(
    role: str,
    *,
    topology: CpuTopology | None = None,
    online_cpus: set[int] | None = None,
    allowed_cpus: set[int] | None = None,
    cpuset_cpus: set[int] | None = None,
    isolated_cpus: set[int] | None = None,
    repo_root: Path | None = None,
) -> RolePolicy:
    if role not in PROCESS_ROLES:
        raise ValueError(f"Unknown process role: {role!r}; expected one of {sorted(PROCESS_ROLES)}")

    topo = topology if topology is not None else load_cpu_topology(repo_root, prefer_mode_specific=True)
    online = set(online_cpus) if online_cpus is not None else _detect_online_cpus()
    if allowed_cpus is not None:
        allowed = set(allowed_cpus) & online if online else set(allowed_cpus)
    elif hasattr(os, "sched_getaffinity"):
        try:
            allowed = set(os.sched_getaffinity(0)) & online
        except OSError:
            allowed = set(online)
    else:
        allowed = set(online)

    # Roles launched inside middleware/start.sh's taskset (e.g. HC_MEDIA_CPUS=8-11)
    # must be able to escape the inherited affinity mask onto their dedicated cores,
    # bounded only by online CPUs and any hard cgroup cpuset ceiling.
    cgroup_set: set[int] = set()
    if cpuset_cpus is not None:
        assignable = set(cpuset_cpus) & online if online else set(cpuset_cpus)
        cgroup_effective_online = set(assignable)
    elif allowed_cpus is not None:
        assignable = set(allowed)
        cgroup_effective_online = set(online) if online_cpus is not None else set(allowed)
    elif online_cpus is not None:
        assignable = set(online)
        cgroup_effective_online = set(online)
    else:
        cgroup_set = _detect_cgroup_cpuset()
        if cgroup_set and is_hc_slice_or_fenced_cgroup(
            cgroup_set=cgroup_set, online_cpus=online, topology=topo, repo_root=repo_root
        ):
            # Inside an HC slice or --fence-system fenced user/system slice: keep host
            # online CPUs for min_cores & topology evaluation so entering a 3-4 core
            # slice never self-triggers degraded mode.
            assignable = set(online)
            cgroup_effective_online = set(online)
        else:
            assignable = (online & cgroup_set) if cgroup_set else set(online)
            cgroup_effective_online = set(assignable)

    isolated = set(isolated_cpus) if isolated_cpus is not None else _read_cpu_file("/sys/devices/system/cpu/isolated")
    enough_cores = len(cgroup_effective_online) >= topo.min_cores

    # Explicit overrides for recording / dataset / transcode roles remain honored on smaller hosts,
    # whereas auto-derived defaults exported by common_env.sh stay gated on enough_cores.
    rec_raw = os.environ.get("HC_RECORDING_CPUS", "")
    ds_raw = os.environ.get("HC_DATASET_CPUS", "")
    tr_raw = os.environ.get("HC_TRANSCODE_CPUS", "")
    rec_env = rec_raw.strip().lower()
    ds_env = ds_raw.strip().lower()
    tr_env = tr_raw.strip().lower()
    rec_auto_exp = is_auto_exported_topology_var("HC_RECORDING_CPUS", rec_raw)
    ds_auto_exp = is_auto_exported_topology_var("HC_DATASET_CPUS", ds_raw)
    tr_auto_exp = is_auto_exported_topology_var("HC_TRANSCODE_CPUS", tr_raw)

    def _safe_set(cpus: set[int] | frozenset[int]) -> frozenset[int]:
        return frozenset(int(c) for c in cpus if int(c) in allowed and int(c) >= 0)

    def _safe_assignable_set(cpus: set[int] | frozenset[int]) -> frozenset[int]:
        return frozenset(int(c) for c in cpus if int(c) in assignable and int(c) >= 0)

    if role == "control_rt":
        raw_ctrl_env = os.environ.get("HC_CONTROL_CPU")
        ctrl_disabled = raw_ctrl_env is not None and (
            raw_ctrl_env.strip() == "" or _is_disabled_spec(raw_ctrl_env)
        )
        if topo.control_cpu is None or ctrl_disabled:
            return RolePolicy(
                role=role,
                cpus=frozenset(),
                nice=_clamp_nice(topo.control_nice),
                degraded=False,
                disabled=True,
                source_file=topo.source_file,
            )
        target = {topo.control_cpu} if enough_cores else set()
        effective = _safe_assignable_set(target)
        return RolePolicy(
            role=role,
            cpus=effective,
            nice=_clamp_nice(topo.control_nice),
            degraded=(not enough_cores) or (not bool(effective)),
            source_file=topo.source_file,
        )

    if role == "solver_rt":
        raw_v23_env = os.environ.get("HC_V23_CPU")
        v23_disabled = raw_v23_env is not None and (
            raw_v23_env.strip() == "" or _is_disabled_spec(raw_v23_env)
        )
        if topo.v23_cpu is None or v23_disabled:
            return RolePolicy(
                role=role,
                cpus=frozenset(),
                nice=_clamp_nice(topo.v23_nice),
                degraded=False,
                disabled=True,
                source_file=topo.source_file,
            )
        target = {topo.v23_cpu} if enough_cores else set()
        effective = _safe_assignable_set(target)
        return RolePolicy(
            role=role,
            cpus=effective,
            nice=_clamp_nice(topo.v23_nice),
            degraded=(not enough_cores) or (not bool(effective)),
            source_file=topo.source_file,
        )

    if role == "control_support":
        target = topo.support_cpus if enough_cores else set()
        effective = _safe_assignable_set(target)
        return RolePolicy(
            role=role,
            cpus=effective,
            nice=0,
            degraded=(not enough_cores) or (not bool(effective)),
            source_file=topo.source_file,
        )

    if role == "dataset_projection":
        if _is_disabled_spec(ds_env):
            return RolePolicy(
                role=role,
                cpus=frozenset(),
                nice=-3,
                degraded=False,
                disabled=True,
                source_file=topo.source_file,
            )
        explicit_ds = None if ds_auto_exp else _parse_explicit_cpu_override(ds_env)
        if explicit_ds is not None:
            effective = _safe_assignable_set(explicit_ds)
            degraded = not bool(effective)
        elif enough_cores:
            effective = _safe_assignable_set(set(topo.dataset_cpus))
            degraded = not bool(effective)
        else:
            effective = frozenset()
            degraded = True
        return RolePolicy(
            role=role,
            cpus=effective,
            nice=-3,
            degraded=degraded,
            source_file=topo.source_file,
        )

    if role == "recording_reader_shared":
        reader_nice = _parse_int_env("HC_RECORDING_READER_NICE", topo.webrtc_nice, min_nice=-3, max_nice=0)
        if _is_disabled_spec(ds_env):
            return RolePolicy(
                role=role,
                cpus=frozenset(),
                nice=reader_nice,
                degraded=False,
                disabled=True,
                source_file=topo.source_file,
            )
        explicit_ds = None if ds_auto_exp else _parse_explicit_cpu_override(ds_env)
        if explicit_ds is not None:
            target = explicit_ds | (set(topo.media_cpus) if enough_cores else set())
            effective = _safe_assignable_set(target)
            degraded = not bool(effective)
        elif enough_cores:
            effective = _safe_assignable_set(set(topo.dataset_cpus) | set(topo.media_cpus))
            degraded = not bool(effective)
        else:
            effective = frozenset()
            degraded = True
        return RolePolicy(
            role=role,
            cpus=effective,
            nice=reader_nice,
            degraded=degraded,
            source_file=topo.source_file,
        )

    if role == "recording_reader_media":
        reader_nice = _parse_int_env("HC_RECORDING_READER_NICE", topo.webrtc_nice, min_nice=-3, max_nice=0)
        if _is_disabled_spec(rec_env):
            return RolePolicy(
                role=role,
                cpus=frozenset(),
                nice=reader_nice,
                degraded=False,
                disabled=True,
                source_file=topo.source_file,
            )
        explicit_rec = None if rec_auto_exp else _parse_explicit_cpu_override(rec_env)
        if explicit_rec is not None:
            effective = _safe_assignable_set(explicit_rec)
            degraded = not bool(effective)
        elif enough_cores:
            effective = _safe_assignable_set(set(topo.recording_cpus))
            degraded = not bool(effective)
        else:
            effective = frozenset()
            degraded = True
        return RolePolicy(
            role=role,
            cpus=effective,
            nice=reader_nice,
            degraded=degraded,
            source_file=topo.source_file,
        )

    if role == "recording_writer":
        writer_nice = _parse_int_env("HC_RECORDING_NICE", topo.recording_nice, min_nice=0, max_nice=19)
        if _is_disabled_spec(rec_env):
            return RolePolicy(
                role=role,
                cpus=frozenset(),
                nice=writer_nice,
                degraded=False,
                disabled=True,
                source_file=topo.source_file,
            )
        explicit_rec = None if rec_auto_exp else _parse_explicit_cpu_override(rec_env)
        if explicit_rec is not None:
            effective = _safe_assignable_set(explicit_rec)
            degraded = not bool(effective)
        elif enough_cores:
            effective = _safe_assignable_set(set(topo.recording_cpus))
            degraded = not bool(effective)
        else:
            effective = frozenset()
            degraded = True
        return RolePolicy(
            role=role,
            cpus=effective,
            nice=writer_nice,
            degraded=degraded,
            source_file=topo.source_file,
        )

    if role == "artifact_worker":
        reserved: set[int] = (
            set(topo.rt_exclusive_cpus)
            | set(topo.support_cpus)
            | set(topo.dataset_cpus)
            | {topo.marvin_rt_cpu, topo.fence_daemon_cpu}
        )
        if topo.v23_cpu is not None:
            reserved.add(topo.v23_cpu)
        if topo.control_cpu is not None:
            reserved.add(topo.control_cpu)
        if topo.ecat_cpu is not None:
            reserved.add(topo.ecat_cpu)
        if topology is None and not topo.has_ethercat_master:
            ecat_topo = load_cpu_topology(
                repo_root,
                has_ethercat_master=True,
                prefer_mode_specific=True,
            )
            reserved.update(ecat_topo.rt_exclusive_cpus)
            reserved.update(ecat_topo.support_cpus)
            reserved.add(ecat_topo.marvin_rt_cpu)
            if ecat_topo.ecat_cpu is not None:
                reserved.add(ecat_topo.ecat_cpu)
        if _is_disabled_spec(tr_env):
            return RolePolicy(
                role=role,
                cpus=frozenset(),
                nice=10,
                transcode_pool_cpus=frozenset(),
                degraded=False,
                disabled=True,
                source_file=topo.source_file,
            )
        explicit_tr = None if tr_auto_exp else _parse_explicit_cpu_override(tr_env)
        if explicit_tr is not None:
            effective = _safe_assignable_set(explicit_tr)
            return RolePolicy(
                role=role,
                cpus=effective,
                nice=10,
                transcode_pool_cpus=effective,
                degraded=not bool(effective),
                source_file=topo.source_file,
            )
        if enough_cores:
            pool = (assignable & topo.recording_cpus & topo.media_cpus & topo.safe_system_cpus) - reserved
            if not pool:
                pool = (assignable & topo.recording_cpus & topo.safe_system_cpus) - reserved
            if not pool:
                pool = (assignable & topo.recording_cpus) - reserved
            target = {max(pool)} if pool else set()
            effective = _safe_assignable_set(target)
            return RolePolicy(
                role=role,
                cpus=effective,
                nice=10,
                transcode_pool_cpus=_safe_assignable_set(pool),
                degraded=not bool(effective),
                source_file=topo.source_file,
            )
        return RolePolicy(
            role=role,
            cpus=frozenset(),
            nice=10,
            transcode_pool_cpus=frozenset(),
            degraded=True,
            source_file=topo.source_file,
        )

    # role == "qos_observer": escape single-core isolated/RT affinity without landing on other RT cores.
    rt_reserved: set[int] = set(topo.rt_exclusive_cpus) | {topo.marvin_rt_cpu}
    if topo.v23_cpu is not None:
        rt_reserved.add(topo.v23_cpu)
    if topo.control_cpu is not None:
        rt_reserved.add(topo.control_cpu)
    if topo.ecat_cpu is not None:
        rt_reserved.add(topo.ecat_cpu)
    target = set()
    if len(allowed) == 1 and ((isolated and allowed <= isolated) or (allowed <= rt_reserved)):
        non_iso = assignable - isolated - rt_reserved
        if not non_iso:
            non_iso = assignable - isolated
        if non_iso:
            target = non_iso
    return RolePolicy(
        role=role,
        cpus=_safe_assignable_set(target),
        nice=None,
        degraded=not enough_cores,
        source_file=topo.source_file,
    )


@dataclass(frozen=True)
class SystemdSlicePlan:
    online_cpus: frozenset[int]
    min_cores: int
    enough_cores: bool
    slice_cpus: dict[str, frozenset[int]]
    safe_system_cpus: frozenset[int]
    dropped_cpus: dict[str, frozenset[int]]
    empty_slices: tuple[str, ...]
    fence_safe: bool
    fence_reason: str
    warnings: tuple[str, ...]
    units: dict[str, str]


def plan_systemd_slices(
    *,
    topology: CpuTopology | None = None,
    online_cpus: set[int] | None = None,
    repo_root: Path | None = None,
) -> SystemdSlicePlan:
    """Validate and clip systemd slice CPU sets against host online CPUs and `min_cores`.

    - `hc-support.slice` covers `support_cpus | dataset_cpus` (e.g. 4-7 std / 5-7 X1L)
      so `dataset_projection` (CPU 7) is never orphaned or squeezed onto support-only cores.
    - When `len(online_cpus) < topo.min_cores`, CPU partitioning degrades cleanly and
      `AllowedCPUs=` is omitted rather than writing nonexistent CPUs (e.g. 8-11 on an
      8-core machine) or fencing `user.slice`/`system.slice` down to CPU 0 alone.
    """
    topo = topology if topology is not None else load_cpu_topology(repo_root, prefer_mode_specific=True)
    online = set(online_cpus) if online_cpus is not None else _detect_online_cpus()
    enough_cores = len(online) >= topo.min_cores

    raw_slices: dict[str, set[int]] = {
        # Include support_cpus (e.g. 5-6 -> AllowedCPUs=1-6) so v23 and control-actor
        # can place their FastDDS helper threads on dual-core SMP support CPUs instead
        # of piling onto isolcpus=1 (ecat_task) or contending with marvin (FF 45) on CPU 4.
        "hc-rt.slice": set(topo.rt_exclusive_cpus) | set(topo.support_cpus),
        "hc-support.slice": set(topo.support_cpus) | set(topo.dataset_cpus),
        "hc-media.slice": set(topo.media_cpus),
        "hc-background.slice": set(topo.recording_cpus) or set(topo.media_cpus),
    }
    raw_safe_sys = set(topo.safe_system_cpus)

    dropped: dict[str, frozenset[int]] = {}
    clipped_slices: dict[str, frozenset[int]] = {}
    empty_slices: list[str] = []
    warnings: list[str] = []

    if not enough_cores:
        warnings.append(
            f"online CPUs {format_cpu_set(online) or '<none>'} ({len(online)} cores) "
            f"< HC_TOPOLOGY_MIN_CORES={topo.min_cores}; omitting AllowedCPUs= (shared scheduling)"
        )

    for name, target in raw_slices.items():
        eff = target & online
        missing = target - online
        if missing:
            dropped[name] = frozenset(missing)
            warnings.append(
                f"{name}: configured CPUs {format_cpu_set(missing)} are offline/absent "
                f"(online={format_cpu_set(online) or '<none>'})"
            )
        if enough_cores:
            clipped_slices[name] = frozenset(eff)
            if target and not eff:
                empty_slices.append(name)
        else:
            clipped_slices[name] = frozenset()

    safe_sys_eff = raw_safe_sys & online
    safe_sys_missing = raw_safe_sys - online
    if safe_sys_missing:
        dropped["safe_system"] = frozenset(safe_sys_missing)
        warnings.append(
            f"HC_SAFE_SYSTEM_CPUS: configured CPUs {format_cpu_set(safe_sys_missing)} are offline/absent "
            f"(online={format_cpu_set(online) or '<none>'})"
        )

    fence_safe = True
    fence_reason = ""
    if not enough_cores:
        fence_safe = False
        fence_reason = (
            f"online CPUs ({len(online)}: {format_cpu_set(online) or '<none>'}) "
            f"< HC_TOPOLOGY_MIN_CORES={topo.min_cores}"
        )
    elif empty_slices:
        fence_safe = False
        fence_reason = f"slice(s) have no online CPUs after clipping: {', '.join(empty_slices)}"
    elif not safe_sys_eff:
        fence_safe = False
        fence_reason = (
            f"HC_SAFE_SYSTEM_CPUS={format_cpu_set(raw_safe_sys) or '<empty>'} has no online CPUs "
            f"(online={format_cpu_set(online) or '<none>'})"
        )
    elif len(online) >= 2 and len(safe_sys_eff) < 2:
        fence_safe = False
        fence_reason = (
            f"HC_SAFE_SYSTEM_CPUS={format_cpu_set(raw_safe_sys)} shrinks to only {len(safe_sys_eff)} "
            f"online CPU ({format_cpu_set(safe_sys_eff)}) on online={format_cpu_set(online)}; "
            "refusing to squeeze user.slice/system.slice onto a single core"
        )

    degraded_comment = (
        f"# Degraded: online CPUs ({len(online)}: {format_cpu_set(online) or '<none>'}) "
        f"< HC_TOPOLOGY_MIN_CORES={topo.min_cores}; AllowedCPUs omitted"
        if not enough_cores
        else ""
    )

    def _slice_body(desc: str, allowed_cpus: str, extra: str = "") -> str:
        lines = [
            "[Unit]",
            f"Description={desc}",
            "Before=slices.target",
            "",
            "[Slice]",
        ]
        if degraded_comment:
            lines.append(degraded_comment)
        elif allowed_cpus:
            lines.append(f"AllowedCPUs={allowed_cpus}")
        if extra:
            lines.extend(extra.splitlines())
        lines.extend(
            [
                "CPUAccounting=yes",
                "MemoryAccounting=yes",
                "TasksAccounting=yes",
            ]
        )
        return "\n".join(lines) + "\n"

    units = {
        "hc-rt.slice": _slice_body(
            "HC Teleop Real-Time Control & Solver Slice (100 Hz / 1 kHz)",
            format_cpu_set(set(clipped_slices["hc-rt.slice"])),
        ),
        "hc-support.slice": _slice_body(
            "HC Teleop Control Support, Dataset FK & FastDDS Helper Slice",
            format_cpu_set(set(clipped_slices["hc-support.slice"])),
        ),
        "hc-media.slice": _slice_body(
            "HC Teleop Camera, WebRTC, Recording & Dashboard Slice",
            format_cpu_set(set(clipped_slices["hc-media.slice"])),
        ),
        "hc-background.slice": _slice_body(
            "HC Teleop Background Transcode & Upload Worker Slice",
            format_cpu_set(set(clipped_slices["hc-background.slice"])),
            extra="CPUWeight=20\nIOWeight=20",
        ),
    }

    return SystemdSlicePlan(
        online_cpus=frozenset(online),
        min_cores=topo.min_cores,
        enough_cores=enough_cores,
        slice_cpus=clipped_slices,
        safe_system_cpus=frozenset(safe_sys_eff) if enough_cores else frozenset(),
        dropped_cpus=dropped,
        empty_slices=tuple(empty_slices),
        fence_safe=fence_safe,
        fence_reason=fence_reason,
        warnings=tuple(warnings),
        units=units,
    )


def render_systemd_slice_units(
    *,
    topology: CpuTopology | None = None,
    online_cpus: set[int] | None = None,
    repo_root: Path | None = None,
) -> dict[str, str]:
    """Render declarative Linux systemd cgroup v2 slice units validated against online CPUs."""
    return plan_systemd_slices(
        topology=topology,
        online_cpus=online_cpus,
        repo_root=repo_root,
    ).units


def apply_process_role(
    role: str,
    *,
    apply_affinity: bool = False,
    apply_nice: bool = True,
    apply_slice: bool = True,
    online_cpus: set[int] | None = None,
    allowed_cpus: set[int] | None = None,
    repo_root: Path | None = None,
) -> RolePolicy:
    """Enter the role's systemd slice (main thread only) and apply nice priority.

    User-space `os.sched_setaffinity` pinning is intentionally disabled so kernel
    cgroup v2 slices (`hc-rt.slice`, `hc-support.slice`, `hc-media.slice`,
    `hc-background.slice`) are the single source of truth for CPU isolation.
    """
    _ = apply_affinity  # CPU affinity is managed strictly by systemd slices.
    target_slice = resolve_role_slice(role)
    did_slice = False
    if (
        apply_slice
        and role not in THREAD_ONLY_ROLES
        and threading.current_thread() is threading.main_thread()
    ):
        did_slice = enter_systemd_slice(target_slice, tag=role)
    policy = resolve_role_policy(
        role,
        online_cpus=online_cpus,
        allowed_cpus=allowed_cpus,
        repo_root=repo_root,
    )
    did_nice = False
    if apply_nice and policy.nice is not None and hasattr(os, "setpriority") and hasattr(os, "PRIO_PROCESS"):
        try:
            target_nice = int(policy.nice)
            skip_raise = False
            if target_nice > 0 and hasattr(os, "getpriority"):
                cur_nice = os.getpriority(os.PRIO_PROCESS, 0)
                if cur_nice >= target_nice:
                    skip_raise = True
            if not skip_raise:
                os.setpriority(os.PRIO_PROCESS, 0, target_nice)
                did_nice = True
        except OSError:
            pass
    return RolePolicy(
        role=policy.role,
        cpus=policy.cpus,
        nice=policy.nice,
        transcode_pool_cpus=policy.transcode_pool_cpus,
        applied_affinity=False,
        applied_nice=did_nice,
        degraded=policy.degraded,
        disabled=policy.disabled,
        source_file=policy.source_file,
        slice_unit=target_slice,
        applied_slice=did_slice,
    )
