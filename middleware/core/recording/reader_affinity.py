"""CPU policy for the dataset worker and readers sharing its CPU pool."""
import os
from pathlib import Path

from tools.runtime.cpu_topology import load_cpu_topology, parse_cpu_list


def dataset_cpus(online: set[int], *, include_media=False) -> set[int]:
    topology = load_cpu_topology()
    spec = os.environ.get("HC_DATASET_CPUS", "").strip().lower()
    if spec in {"off", "none", "false"}:
        return set()
    if spec in {"", "auto"} and len(online) < topology.min_cores:
        return set()
    selected = ({7} if spec == "auto" else topology.dataset_cpus) & online
    if selected and include_media:
        selected |= topology.media_cpus & online
    return selected


def apply_dataset_affinity(*, include_media=False) -> bool:
    """True if pinned or explicitly disabled, False to use the caller's fallback."""
    if os.environ.get("HC_DATASET_CPUS", "").strip().lower() in {"off", "none", "false"}:
        return True
    if not hasattr(os, "sched_setaffinity"):
        return False
    try:
        online = parse_cpu_list(Path("/sys/devices/system/cpu/online").read_text(encoding="utf-8"))
        target = dataset_cpus(online, include_media=include_media)
        if target:
            os.sched_setaffinity(0, target)
            return True
    except (OSError, ValueError):
        pass
    return False
