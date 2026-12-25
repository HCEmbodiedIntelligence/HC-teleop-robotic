#!/usr/bin/env python3
"""Declarative single-source process CPU affinity and scheduling policy."""
from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
from typing import Any

from tools.runtime.cpu_topology import CpuTopology, load_cpu_topology, parse_cpu_list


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


@dataclass(frozen=True)
class RolePolicy:
    role: str
    cpus: frozenset[int]
    nice: int | None = None
    transcode_pool_cpus: frozenset[int] = frozenset()
    applied_affinity: bool = False
    applied_nice: bool = False
    degraded: bool = False
    source_file: str = "<builtin>"


def _read_cpu_file(path: str) -> set[int]:
    try:
        return parse_cpu_list(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return set()


def _detect_online_cpus() -> set[int]:
    online = _read_cpu_file("/sys/devices/system/cpu/online")
    if online:
        return online
    count = os.cpu_count() or 1
    return set(range(count))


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


def _try_parse_cpu_list(spec: str) -> set[int]:
    try:
        return parse_cpu_list(spec)
    except ValueError:
        return set()


def resolve_role_policy(
    role: str,
    *,
    topology: CpuTopology | None = None,
    online_cpus: set[int] | None = None,
    allowed_cpus: set[int] | None = None,
    isolated_cpus: set[int] | None = None,
    repo_root: Path | None = None,
) -> RolePolicy:
    """Resolve CPU affinity and nice priority for a named runtime role."""
    if role not in PROCESS_ROLES:
        raise ValueError(f"Unknown process role: {role!r}; expected one of {sorted(PROCESS_ROLES)}")

    topo = topology if topology is not None else load_cpu_topology(repo_root)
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

    isolated = set(isolated_cpus) if isolated_cpus is not None else _read_cpu_file("/sys/devices/system/cpu/isolated")
    enough_cores = len(online) >= topo.min_cores

    # Explicit overrides for recording / dataset / transcode roles remain honored on smaller hosts.
    rec_env = os.environ.get("HC_RECORDING_CPUS", "").strip().lower()
    ds_env = os.environ.get("HC_DATASET_CPUS", "").strip().lower()
    tr_env = os.environ.get("HC_TRANSCODE_CPUS", "").strip().lower()

    def _safe_set(cpus: set[int] | frozenset[int]) -> frozenset[int]:
        return frozenset(int(c) for c in cpus if int(c) in allowed and int(c) >= 0)

    def _safe_online_set(cpus: set[int] | frozenset[int]) -> frozenset[int]:
        return frozenset(int(c) for c in cpus if int(c) in online and int(c) >= 0)

    if role == "control_rt":
        target = {topo.control_cpu} if enough_cores else set()
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=_clamp_nice(topo.control_nice),
            degraded=not enough_cores,
            source_file=topo.source_file,
        )

    if role == "solver_rt":
        target = {topo.v23_cpu} if enough_cores else set()
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=_clamp_nice(topo.v23_nice),
            degraded=not enough_cores,
            source_file=topo.source_file,
        )

    if role == "control_support":
        target = topo.support_cpus if enough_cores else set()
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=0,
            degraded=not enough_cores,
            source_file=topo.source_file,
        )

    if role == "dataset_projection":
        if _is_disabled_spec(ds_env):
            target: set[int] = set()
        elif ds_env and ds_env != "auto":
            target = _try_parse_cpu_list(ds_env)
        elif enough_cores:
            target = set(topo.dataset_cpus)
        else:
            target = set()
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=-3,
            degraded=(not enough_cores and not (ds_env and ds_env not in {"auto", "off", "none", "false"})),
            source_file=topo.source_file,
        )

    if role == "recording_reader_shared":
        if _is_disabled_spec(ds_env):
            target = set()
        elif ds_env and ds_env != "auto":
            target = _try_parse_cpu_list(ds_env) | set(topo.media_cpus)
        elif enough_cores:
            target = set(topo.dataset_cpus) | set(topo.media_cpus)
        else:
            target = set()
        reader_nice = _parse_int_env("HC_RECORDING_READER_NICE", topo.webrtc_nice, min_nice=-3, max_nice=0)
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=reader_nice,
            degraded=not enough_cores,
            source_file=topo.source_file,
        )

    if role == "recording_reader_media":
        if _is_disabled_spec(rec_env):
            target = set()
        elif rec_env and rec_env != "auto":
            target = _try_parse_cpu_list(rec_env)
        elif enough_cores:
            target = set(topo.recording_cpus)
        else:
            target = set()
        reader_nice = _parse_int_env("HC_RECORDING_READER_NICE", topo.webrtc_nice, min_nice=-3, max_nice=0)
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=reader_nice,
            degraded=not enough_cores,
            source_file=topo.source_file,
        )

    if role == "recording_writer":
        if _is_disabled_spec(rec_env):
            target = set()
        elif rec_env and rec_env != "auto":
            target = _try_parse_cpu_list(rec_env)
        elif enough_cores:
            target = set(topo.recording_cpus)
        else:
            target = set()
        writer_nice = _parse_int_env("HC_RECORDING_NICE", topo.recording_nice, min_nice=0, max_nice=19)
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=writer_nice,
            degraded=not enough_cores,
            source_file=topo.source_file,
        )

    if role == "artifact_worker":
        reserved = (
            set(topo.rt_exclusive_cpus)
            | set(topo.support_cpus)
            | set(topo.dataset_cpus)
            | {topo.v23_cpu, topo.control_cpu, topo.marvin_rt_cpu, topo.fence_daemon_cpu}
        )
        if topo.ecat_cpu is not None:
            reserved.add(topo.ecat_cpu)
        if topology is None and not topo.has_ethercat_master:
            ecat_topo = load_cpu_topology(repo_root, has_ethercat_master=True)
            reserved.update(ecat_topo.rt_exclusive_cpus)
            reserved.update(ecat_topo.support_cpus)
            reserved.add(ecat_topo.marvin_rt_cpu)
            if ecat_topo.ecat_cpu is not None:
                reserved.add(ecat_topo.ecat_cpu)
        pool = (allowed & topo.recording_cpus & topo.media_cpus & topo.safe_system_cpus) - reserved
        if _is_disabled_spec(tr_env):
            target = set()
            pool = set()
        elif tr_env and tr_env != "auto":
            target = _try_parse_cpu_list(tr_env) & allowed
            pool = target
        elif enough_cores:
            if pool:
                target = {max(pool)}
            elif 11 in allowed and 11 not in reserved:
                target = {11}
            else:
                target = set()
        else:
            target = set()
            pool = set()
        return RolePolicy(
            role=role,
            cpus=_safe_set(target),
            nice=10,
            transcode_pool_cpus=_safe_set(pool),
            degraded=not enough_cores,
            source_file=topo.source_file,
        )

    # role == "qos_observer": escape single-core isolated RT affinity if pinned there.
    target = set()
    if len(allowed) == 1 and isolated and allowed <= isolated:
        non_iso = online - isolated
        if non_iso:
            target = non_iso
    return RolePolicy(
        role=role,
        cpus=_safe_online_set(target),
        nice=None,
        degraded=not enough_cores,
        source_file=topo.source_file,
    )


def apply_process_role(
    role: str,
    *,
    apply_affinity: bool = True,
    apply_nice: bool = True,
    repo_root: Path | None = None,
) -> RolePolicy:
    """Apply resolved CPU affinity and nice priority best-effort to the current process/thread."""
    policy = resolve_role_policy(role, repo_root=repo_root)
    did_affinity = False
    did_nice = False
    if apply_affinity and policy.cpus and hasattr(os, "sched_setaffinity"):
        try:
            os.sched_setaffinity(0, set(policy.cpus))
            did_affinity = True
        except OSError:
            pass
    if apply_nice and policy.nice is not None and hasattr(os, "setpriority") and hasattr(os, "PRIO_PROCESS"):
        try:
            os.setpriority(os.PRIO_PROCESS, 0, int(policy.nice))
            did_nice = True
        except OSError:
            pass
    return RolePolicy(
        role=policy.role,
        cpus=policy.cpus,
        nice=policy.nice,
        transcode_pool_cpus=policy.transcode_pool_cpus,
        applied_affinity=did_affinity,
        applied_nice=did_nice,
        degraded=policy.degraded,
        source_file=policy.source_file,
    )
