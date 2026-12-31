#!/usr/bin/env python3
"""Single-source loader for HC 12-core CPU affinity & RT scheduling topology."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import subprocess


def parse_cpu_list(spec: str) -> set[int]:
    """Parse a Linux CPU range string like '0,5-6,8-11' into a set of ints."""
    text = str(spec or "").strip().lower()
    if not text or text in {"off", "none", "false", "auto"}:
        return set()
    cpus: set[int] = set()
    for raw_part in text.split(","):
        part = raw_part.strip()
        if not part:
            raise ValueError(f"invalid cpu list segment in {spec!r}")
        if "-" in part:
            a_str, b_str = part.split("-", 1)
            a_clean, b_clean = a_str.strip(), b_str.strip()
            if not a_clean.isdigit() or not b_clean.isdigit():
                raise ValueError(f"invalid cpu range: {part}")
            a, b = int(a_clean), int(b_clean)
            if b < a:
                raise ValueError(f"invalid cpu range: {part}")
            cpus.update(range(a, b + 1))
        else:
            if not part.isdigit():
                raise ValueError(f"invalid cpu index: {part}")
            cpus.add(int(part))
    return cpus


def available_cpu_count(cpu_count: int | None = None) -> int:
    """Return process-usable logical CPU count, honoring sched_getaffinity before os.cpu_count."""
    if cpu_count is not None:
        return max(1, int(cpu_count))
    if hasattr(os, "sched_getaffinity"):
        try:
            affinity = os.sched_getaffinity(0)
            if affinity:
                return max(1, len(affinity))
        except OSError:
            pass
    return max(1, int(os.cpu_count() or 2))


def format_cpu_set(cpus: set[int]) -> str:
    """Format a set of CPU indices back into compact range notation ('0,8-11')."""
    if not cpus:
        return ""
    ordered = sorted(cpus)
    ranges: list[str] = []
    start = prev = ordered[0]
    for c in ordered[1:]:
        if c == prev + 1:
            prev = c
        else:
            ranges.append(f"{start}-{prev}" if start != prev else f"{start}")
            start = prev = c
    ranges.append(f"{start}-{prev}" if start != prev else f"{start}")
    return ",".join(ranges)


def find_topology_env_file(repo_root: Path | None = None) -> Path | None:
    """Locate the highest-precedence cpu_topology.env file."""
    candidates: list[Path] = []
    explicit = os.environ.get("HC_CPU_TOPOLOGY_FILE", "").strip()
    if explicit:
        candidates.append(Path(explicit))
    candidates.append(Path(os.environ.get("HC_TELEOP_CONFIG_DIR") or Path.home() / "HC-teleop-config") / "cpu_topology.env")
    candidates.append(Path("/etc/hc-robot/cpu_topology.env"))
    try:
        candidates.append(Path.home() / ".config" / "hc-robot" / "cpu_topology.env")
    except RuntimeError:
        pass
    if repo_root is not None:
        rroot = Path(repo_root)
        candidates.append(rroot / "runtime" / "cpu_topology.local.env")
        candidates.append(rroot / "tools" / "runtime" / "cpu_topology.env")
        candidates.append(rroot / ".." / "HC-teleop-robotic" / "runtime" / "cpu_topology.local.env")
        candidates.append(rroot / ".." / "HC-teleop-robotic" / "tools" / "runtime" / "cpu_topology.env")
    self_repo = Path(__file__).resolve().parents[2]
    candidates.append(self_repo / "runtime" / "cpu_topology.local.env")
    candidates.append(Path(__file__).resolve().with_name("cpu_topology.env"))
    candidates.append(self_repo / ".." / "HC-teleop-robotic" / "runtime" / "cpu_topology.local.env")
    candidates.append(self_repo / ".." / "HC-teleop-robotic" / "tools" / "runtime" / "cpu_topology.env")
    candidates.append(Path("/opt/hc-teleop-robotic/tools/runtime/cpu_topology.env"))
    candidates.append(Path("/home/niic/HC-teleop-robotic/runtime/cpu_topology.local.env"))
    candidates.append(Path("/home/niic/HC-teleop-robotic/tools/runtime/cpu_topology.env"))
    for path in candidates:
        try:
            if path.is_file():
                return path
        except OSError:
            continue
    return None


def is_auto_exported_topology_var(name: str, raw_val: str | None = None) -> bool:
    """Return True when `name` matches an auto-derived export recorded by common_env.sh."""
    auto_raw = os.environ.get("HC_TOPOLOGY_AUTO_EXPORTS", "")
    if not auto_raw:
        return False
    cur = os.environ.get(name) if raw_val is None else raw_val
    if cur is None:
        return False
    target = f"{name}={cur}"
    return any(line.strip() == target for line in auto_raw.splitlines())


def strip_env_value(raw_val: str) -> str:
    """Extract value from KEY=VALUE, stripping quotes and trailing # comments."""
    val = raw_val.strip()
    if not val:
        return ""
    if val[0] in {'"', "'"}:
        q = val[0]
        end = val.find(q, 1)
        if end > 0:
            return val[1:end].strip()
    if "#" in val:
        val = val.split("#", 1)[0].strip()
    return val.strip('"').strip("'").strip()


def parse_env_file(path: Path | None) -> dict[str, str]:
    """Parse simple KEY=VALUE lines from cpu_topology.env without shell eval."""
    values: dict[str, str] = {}
    if path is None or not path.is_file():
        return values
    for raw_line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export ") or line.startswith("export\t"):
            line = line[6:].lstrip()
        if "=" not in line or line.startswith("#"):
            continue
        key, val = line.split("=", 1)
        key = key.strip()
        if key:
            values[key] = strip_env_value(val)
    return values


def _cmdline_has_ethercat_master(cmd: bytes) -> bool:
    """Return True when a /proc/<pid>/cmdline matches joint_driver_redis or X1's test_redis."""
    if b"joint_driver_redis" in cmd:
        return True
    for tok in cmd.split(b"\x00"):
        if not tok:
            continue
        if tok.rsplit(b"/", 1)[-1] == b"test_redis":
            return True
    return False


def detect_ethercat_master(proc_root: Path = Path("/proc")) -> bool:
    """Return True when an EtherCAT waist driver (joint_driver_redis or X1 test_redis) on CPU 1 is active."""
    override = os.environ.get("HC_HAS_ETHERCAT_MASTER", "").strip().lower()
    if override in {"1", "true", "yes", "on"}:
        return True
    if override in {"0", "false", "no", "off"}:
        return False
    if proc_root.is_dir():
        for entry in proc_root.iterdir():
            if not entry.name.isdigit():
                continue
            try:
                cmd = (entry / "cmdline").read_bytes()
                if _cmdline_has_ethercat_master(cmd):
                    return True
            except OSError:
                continue
        return False
    try:
        res = subprocess.run(
            ["pgrep", "-f", "[j]oint_driver_redis|(^|/)[t]est_redis([[:space:]]|$)"],
            capture_output=True,
            check=False,
        )
        return res.returncode == 0
    except OSError:
        return False


@dataclass(frozen=True)
class CpuTopology:
    source_file: str
    min_cores: int
    has_ethercat_master: bool
    fence_daemon_cpu: int
    safe_system_cpus: set[int]
    rt_exclusive_cpus: set[int]
    ecat_cpu: int | None
    v23_cpu: int | None
    control_cpu: int | None
    marvin_rt_cpu: int
    support_cpus: set[int]
    dataset_cpus: set[int]
    media_cpus: set[int]
    recording_cpus: set[int]
    system_forbidden_cpus: set[int]
    v23_nice: int
    v23_rtprio: int
    control_nice: int
    control_rtprio: int
    marvin_nice: int
    marvin_rtprio: int
    camera_nice: int
    recording_nice: int
    webrtc_nice: int = -2


def load_cpu_topology(
    repo_root: Path | None = None,
    *,
    has_ethercat_master: bool | None = None,
    prefer_mode_specific: bool = False,
) -> CpuTopology:
    """Resolve effective CPU & RT scheduling topology from env + cpu_topology.env."""
    env_file = find_topology_env_file(repo_root)
    cfg = parse_env_file(env_file)

    def _pick_valid_cpu_set(*candidates: str | None, default: str = "") -> set[int]:
        for raw in candidates:
            val = (raw or "").strip()
            if not val or val.lower() == "auto":
                continue
            if val.lower() in {"off", "none", "false"}:
                return set()
            try:
                return parse_cpu_list(val)
            except ValueError:
                continue
        return parse_cpu_list(default)

    def _pick_valid_int(
        *candidates: str | None,
        default: int,
        min_val: int | None = None,
        max_val: int | None = None,
    ) -> int:
        for raw in candidates:
            val = (raw or "").strip()
            if not val or val.lower() == "auto":
                continue
            try:
                parsed = int(val)
            except ValueError:
                continue
            if min_val is not None and parsed < min_val:
                continue
            if max_val is not None and parsed > max_val:
                continue
            return parsed
        return default

    def _pick_optional_cpu(
        *candidates: str | None,
        default: int,
        min_val: int = 0,
    ) -> int | None:
        for raw in candidates:
            if raw is None:
                continue
            val = raw.strip()
            if val == "" or val.lower() in {"off", "none", "false"}:
                return None
            if val.lower() == "auto":
                continue
            try:
                parsed = int(val)
            except ValueError:
                continue
            if parsed < min_val:
                continue
            return parsed
        return default

    def _explicit_env(name: str) -> str | None:
        val = os.environ.get(name)
        if val is None or is_auto_exported_topology_var(name, val):
            return None
        return val

    def _auto_env(name: str) -> str | None:
        val = os.environ.get(name)
        if val is not None and is_auto_exported_topology_var(name, val):
            return val
        return None

    ecat = detect_ethercat_master() if has_ethercat_master is None else bool(has_ethercat_master)
    min_cores = _pick_valid_int(
        _explicit_env("HC_TOPOLOGY_MIN_CORES"),
        cfg.get("HC_TOPOLOGY_MIN_CORES"),
        _auto_env("HC_TOPOLOGY_MIN_CORES"),
        default=12,
        min_val=1,
    )
    fence_cpu = _pick_valid_int(
        _explicit_env("HC_FENCE_DAEMON_CPU"),
        cfg.get("HC_FENCE_DAEMON_CPU"),
        _auto_env("HC_FENCE_DAEMON_CPU"),
        default=0,
        min_val=0,
    )
    safe_sys = _pick_valid_cpu_set(
        _explicit_env("HC_SAFE_SYSTEM_CPUS"),
        cfg.get("HC_SAFE_SYSTEM_CPUS"),
        _auto_env("HC_SAFE_SYSTEM_CPUS"),
        default="0,8-11",
    )
    v23_cpu = _pick_optional_cpu(
        _explicit_env("HC_V23_CPU"),
        cfg.get("HC_V23_CPU"),
        _auto_env("HC_V23_CPU"),
        default=2,
        min_val=0,
    )
    control_cpu = _pick_optional_cpu(
        _explicit_env("HC_CONTROL_CPU"),
        cfg.get("HC_CONTROL_CPU"),
        _auto_env("HC_CONTROL_CPU"),
        default=3,
        min_val=0,
    )
    dataset_cpus = _pick_valid_cpu_set(
        _explicit_env("HC_DATASET_CPUS"),
        cfg.get("HC_DATASET_CPUS"),
        _auto_env("HC_DATASET_CPUS"),
        default="7",
    )
    media_cpus = _pick_valid_cpu_set(
        _explicit_env("HC_MEDIA_CPUS"),
        cfg.get("HC_MEDIA_CPUS"),
        _auto_env("HC_MEDIA_CPUS"),
        default="8-11",
    )
    recording_cpus = _pick_valid_cpu_set(
        _explicit_env("HC_RECORDING_CPUS"),
        cfg.get("HC_RECORDING_CPUS"),
        _auto_env("HC_RECORDING_CPUS"),
        default=format_cpu_set(media_cpus) or "8-11",
    )

    explicit_generic = os.environ.get("HC_TOPOLOGY_EXPLICIT_GENERIC", "").strip() == "1"
    derived_mode = os.environ.get("HC_TOPOLOGY_DERIVED_MODE", "").strip().lower()
    expected_mode = "x1l" if ecat else "std"
    has_auto_exports = bool(os.environ.get("HC_TOPOLOGY_AUTO_EXPORTS", "").strip())
    use_mode_first = (
        (prefer_mode_specific and (not explicit_generic or has_auto_exports))
        or (
            (not explicit_generic or has_auto_exports)
            and bool(derived_mode)
            and derived_mode != expected_mode
        )
    )
    cross_mode_probe = (
        has_ethercat_master is not None
        and bool(has_ethercat_master) != detect_ethercat_master()
    )

    def _explicit_generic_env(name: str) -> str | None:
        if cross_mode_probe:
            return None
        val = os.environ.get(name)
        if val is None or is_auto_exported_topology_var(name, val):
            return None
        return val

    if ecat:
        ecat_cpu: int | None = _pick_valid_int(
            _explicit_env("HC_X1L_ECAT_CPU"),
            cfg.get("HC_X1L_ECAT_CPU"),
            _auto_env("HC_X1L_ECAT_CPU"),
            default=1,
            min_val=0,
        )
        if use_mode_first:
            marvin_cpu = _pick_valid_int(
                _explicit_env("HC_X1L_MARVIN_RT_CPU"),
                _explicit_generic_env("HC_MARVIN_RT_CPU"),
                cfg.get("HC_X1L_MARVIN_RT_CPU"),
                cfg.get("HC_MARVIN_RT_CPU"),
                _auto_env("HC_X1L_MARVIN_RT_CPU"),
                default=4,
                min_val=0,
            )
            rt_excl = _pick_valid_cpu_set(
                _explicit_env("HC_X1L_RT_EXCLUSIVE_CPUS"),
                _explicit_generic_env("HC_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_X1L_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_RT_EXCLUSIVE_CPUS"),
                _auto_env("HC_X1L_RT_EXCLUSIVE_CPUS"),
                default="1-4",
            )
            support_cpus = _pick_valid_cpu_set(
                _explicit_env("HC_X1L_SUPPORT_CPUS"),
                _explicit_generic_env("HC_SUPPORT_CPUS"),
                _explicit_generic_env("HC_X1_SUPPORT_CPUS"),
                cfg.get("HC_X1L_SUPPORT_CPUS"),
                cfg.get("HC_SUPPORT_CPUS"),
                cfg.get("HC_X1_SUPPORT_CPUS"),
                _auto_env("HC_X1L_SUPPORT_CPUS"),
                default="5-6",
            )
        else:
            marvin_cpu = _pick_valid_int(
                _explicit_env("HC_MARVIN_RT_CPU"),
                cfg.get("HC_MARVIN_RT_CPU"),
                _explicit_env("HC_X1L_MARVIN_RT_CPU"),
                cfg.get("HC_X1L_MARVIN_RT_CPU"),
                _auto_env("HC_MARVIN_RT_CPU"),
                _auto_env("HC_X1L_MARVIN_RT_CPU"),
                default=4,
                min_val=0,
            )
            rt_excl = _pick_valid_cpu_set(
                _explicit_env("HC_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_RT_EXCLUSIVE_CPUS"),
                _explicit_env("HC_X1L_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_X1L_RT_EXCLUSIVE_CPUS"),
                _auto_env("HC_RT_EXCLUSIVE_CPUS"),
                _auto_env("HC_X1L_RT_EXCLUSIVE_CPUS"),
                default="1-4",
            )
            support_cpus = _pick_valid_cpu_set(
                _explicit_env("HC_SUPPORT_CPUS"),
                _explicit_env("HC_X1_SUPPORT_CPUS"),
                cfg.get("HC_SUPPORT_CPUS"),
                cfg.get("HC_X1_SUPPORT_CPUS"),
                _explicit_env("HC_X1L_SUPPORT_CPUS"),
                cfg.get("HC_X1L_SUPPORT_CPUS"),
                _auto_env("HC_SUPPORT_CPUS"),
                _auto_env("HC_X1_SUPPORT_CPUS"),
                _auto_env("HC_X1L_SUPPORT_CPUS"),
                default="5-6",
            )
    else:
        ecat_cpu = None
        if use_mode_first:
            marvin_cpu = _pick_valid_int(
                _explicit_env("HC_STD_MARVIN_RT_CPU"),
                _explicit_generic_env("HC_MARVIN_RT_CPU"),
                cfg.get("HC_STD_MARVIN_RT_CPU"),
                cfg.get("HC_MARVIN_RT_CPU"),
                _auto_env("HC_STD_MARVIN_RT_CPU"),
                default=1,
                min_val=0,
            )
            rt_excl = _pick_valid_cpu_set(
                _explicit_env("HC_STD_RT_EXCLUSIVE_CPUS"),
                _explicit_generic_env("HC_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_STD_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_RT_EXCLUSIVE_CPUS"),
                _auto_env("HC_STD_RT_EXCLUSIVE_CPUS"),
                default="1-3",
            )
            support_cpus = _pick_valid_cpu_set(
                _explicit_env("HC_STD_SUPPORT_CPUS"),
                _explicit_generic_env("HC_SUPPORT_CPUS"),
                _explicit_generic_env("HC_X1_SUPPORT_CPUS"),
                cfg.get("HC_STD_SUPPORT_CPUS"),
                cfg.get("HC_SUPPORT_CPUS"),
                cfg.get("HC_X1_SUPPORT_CPUS"),
                _auto_env("HC_STD_SUPPORT_CPUS"),
                default="4-6",
            )
        else:
            marvin_cpu = _pick_valid_int(
                _explicit_env("HC_MARVIN_RT_CPU"),
                cfg.get("HC_MARVIN_RT_CPU"),
                _explicit_env("HC_STD_MARVIN_RT_CPU"),
                cfg.get("HC_STD_MARVIN_RT_CPU"),
                _auto_env("HC_MARVIN_RT_CPU"),
                _auto_env("HC_STD_MARVIN_RT_CPU"),
                default=1,
                min_val=0,
            )
            rt_excl = _pick_valid_cpu_set(
                _explicit_env("HC_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_RT_EXCLUSIVE_CPUS"),
                _explicit_env("HC_STD_RT_EXCLUSIVE_CPUS"),
                cfg.get("HC_STD_RT_EXCLUSIVE_CPUS"),
                _auto_env("HC_RT_EXCLUSIVE_CPUS"),
                _auto_env("HC_STD_RT_EXCLUSIVE_CPUS"),
                default="1-3",
            )
            support_cpus = _pick_valid_cpu_set(
                _explicit_env("HC_SUPPORT_CPUS"),
                _explicit_env("HC_X1_SUPPORT_CPUS"),
                cfg.get("HC_SUPPORT_CPUS"),
                cfg.get("HC_X1_SUPPORT_CPUS"),
                _explicit_env("HC_STD_SUPPORT_CPUS"),
                cfg.get("HC_STD_SUPPORT_CPUS"),
                _auto_env("HC_SUPPORT_CPUS"),
                _auto_env("HC_X1_SUPPORT_CPUS"),
                _auto_env("HC_STD_SUPPORT_CPUS"),
                default="4-6",
            )

    all_managed = rt_excl | support_cpus | dataset_cpus | media_cpus | safe_sys | {fence_cpu}
    sys_forbidden = (all_managed - safe_sys)

    return CpuTopology(
        source_file=str(env_file) if env_file else "<builtin>",
        min_cores=min_cores,
        has_ethercat_master=ecat,
        fence_daemon_cpu=fence_cpu,
        safe_system_cpus=safe_sys,
        rt_exclusive_cpus=rt_excl,
        ecat_cpu=ecat_cpu,
        v23_cpu=v23_cpu,
        control_cpu=control_cpu,
        marvin_rt_cpu=marvin_cpu,
        support_cpus=support_cpus,
        dataset_cpus=dataset_cpus,
        media_cpus=media_cpus,
        recording_cpus=recording_cpus,
        system_forbidden_cpus=sys_forbidden,
        v23_nice=_pick_valid_int(
            _explicit_env("HC_V23_NICE"), cfg.get("HC_V23_NICE"), _auto_env("HC_V23_NICE"), default=-15, min_val=-20, max_val=19
        ),
        v23_rtprio=_pick_valid_int(
            _explicit_env("HC_V23_RTPRIO"), cfg.get("HC_V23_RTPRIO"), _auto_env("HC_V23_RTPRIO"), default=42, min_val=0, max_val=99
        ),
        control_nice=_pick_valid_int(
            _explicit_env("HC_CONTROL_NICE"), cfg.get("HC_CONTROL_NICE"), _auto_env("HC_CONTROL_NICE"), default=-15, min_val=-20, max_val=19
        ),
        control_rtprio=_pick_valid_int(
            _explicit_env("HC_CONTROL_RTPRIO"), cfg.get("HC_CONTROL_RTPRIO"), _auto_env("HC_CONTROL_RTPRIO"), default=40, min_val=0, max_val=99
        ),
        marvin_nice=_pick_valid_int(
            _explicit_env("HC_MARVIN_NICE"), cfg.get("HC_MARVIN_NICE"), _auto_env("HC_MARVIN_NICE"), default=-15, min_val=-20, max_val=19
        ),
        marvin_rtprio=_pick_valid_int(
            _explicit_env("HC_MARVIN_RTPRIO"), cfg.get("HC_MARVIN_RTPRIO"), _auto_env("HC_MARVIN_RTPRIO"), default=45, min_val=0, max_val=99
        ),
        camera_nice=_pick_valid_int(
            _explicit_env("HC_CAMERA_NICE"), cfg.get("HC_CAMERA_NICE"), _auto_env("HC_CAMERA_NICE"), default=-3, min_val=-20, max_val=19
        ),
        recording_nice=_pick_valid_int(
            _explicit_env("HC_RECORDING_NICE"), cfg.get("HC_RECORDING_NICE"), _auto_env("HC_RECORDING_NICE"), default=0, min_val=-20, max_val=19
        ),
        webrtc_nice=_pick_valid_int(
            _explicit_env("HC_WEBRTC_NICE"), cfg.get("HC_WEBRTC_NICE"), _auto_env("HC_WEBRTC_NICE"), default=-2, min_val=-20, max_val=19
        ),
    )
