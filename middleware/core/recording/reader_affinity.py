"""CPU policy for the dataset worker and readers sharing its CPU pool."""
import os

from tools.runtime.process_policy import apply_process_role, resolve_role_policy


def dataset_cpus(online: set[int], *, include_media=False) -> set[int]:
    role = "recording_reader_shared" if include_media else "dataset_projection"
    return set(resolve_role_policy(role, online_cpus=online, allowed_cpus=online).cpus)


def apply_dataset_affinity(*, include_media=False) -> bool:
    """True if pinned or explicitly disabled, False to use the caller's fallback."""
    if os.environ.get("HC_DATASET_CPUS", "").strip().lower() in {"off", "none", "false"}:
        return True
    role = "recording_reader_shared" if include_media else "dataset_projection"
    policy = apply_process_role(role, apply_nice=False)
    return bool(policy.applied_slice or policy.applied_affinity)
