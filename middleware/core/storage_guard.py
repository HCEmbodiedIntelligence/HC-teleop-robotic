"""Disk capacity monitoring, recording protection, verified bundle-source cleanup, and log rotation.

All disk checks use lightweight ``shutil.disk_usage`` (cached for short intervals) so
real-time control, camera encoding, and ROS recording loops are never stalled.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import shutil
import threading
import time
from typing import Any, Callable

MCAP_MAGIC = b"\x89MCAP0\r\n"
VALID_BUNDLE_SOURCE_POLICIES = frozenset(
    {"delete_verified", "keep_recent", "low_disk_only", "keep"}
)
_GIB = 1024.0 * 1024.0 * 1024.0
_MIB = 1024.0 * 1024.0
_SIDECAR_SUFFIXES = (
    ".correction.json",
    ".session.json",
    ".takeovers.json",
    ".lerobot-export.log",
)


class DiskSpaceLowError(RuntimeError):
    """Raised when disk free space is below the minimum threshold to start recording."""

    def __init__(self, message: str, *, storage: dict[str, Any] | None = None, code: str = "DISK_SPACE_LOW"):
        super().__init__(message)
        self.code = code
        self.storage = storage or {}


def canonical_json_bytes(value: Any) -> bytes:
    """Match humanoid_upload.common.canonical byte-for-byte without requiring humanoid_upload."""
    return json.dumps(
        value,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8")


def format_bytes_human(num_bytes: int | float) -> str:
    size = max(0.0, float(num_bytes))
    for unit in ("B", "KB", "MB", "GB", "TB"):
        if size < 1024.0 or unit == "TB":
            if unit == "B":
                return f"{int(size)} B"
            return f"{size:.2f} {unit}" if unit in {"GB", "TB"} else f"{size:.1f} {unit}"
        size /= 1024.0
    return f"{size:.2f} TB"


def _parse_bool(raw: Any, default: bool) -> bool:
    if raw is None or raw == "":
        return default
    if isinstance(raw, bool):
        return raw
    text = str(raw).strip().lower()
    if text in {"1", "true", "yes", "on"}:
        return True
    if text in {"0", "false", "no", "off"}:
        return False
    return default


def _parse_float(raw: Any, default: float, *, minimum: float = 0.0, maximum: float | None = None) -> float:
    if raw is None or raw == "" or isinstance(raw, bool):
        return default
    try:
        val = float(raw)
    except (TypeError, ValueError):
        return default
    if val != val or val in (float("inf"), float("-inf")):
        return default
    if val < minimum:
        val = minimum
    if maximum is not None and val > maximum:
        val = maximum
    return val


def _parse_int(raw: Any, default: int, *, minimum: int = 0, maximum: int | None = None) -> int:
    if raw is None or raw == "" or isinstance(raw, bool):
        return default
    try:
        val = int(raw)
    except (TypeError, ValueError):
        return default
    if val < minimum:
        val = minimum
    if maximum is not None and val > maximum:
        val = maximum
    return val


@dataclass(frozen=True)
class StoragePolicy:
    """Resolved disk watermark, bundle-source cleanup, and log rotation policy."""

    enabled: bool = True
    warn_free_gb: float = 30.0
    warn_free_pct: float = 10.0
    block_start_free_gb: float = 10.0
    block_start_free_pct: float = 0.0
    auto_stop_free_gb: float = 5.0
    auto_stop_free_pct: float = 0.0
    bundle_source_policy: str = "delete_verified"
    bundle_source_keep_count: int = 3
    bundle_source_max_age_hours: float = 24.0
    bundle_source_max_gb: float = 20.0
    bundle_source_verify_sha256: bool = False
    bundle_sidecar_max_age_hours: float = 24.0
    log_rotation_enabled: bool = True
    log_max_age_days: float = 7.0
    log_max_sessions: int = 30
    log_max_total_mb: float = 1024.0
    log_active_grace_sec: float = 300.0
    check_interval_sec: float = 5.0
    sweep_interval_sec: float = 300.0

    @classmethod
    def from_sources(
        cls,
        config_storage: dict[str, Any] | None = None,
        env: dict[str, str] | os._Environ[str] | None = None,
    ) -> "StoragePolicy":
        cfg = config_storage if isinstance(config_storage, dict) else {}
        environ = os.environ if env is None else env

        def pick(cfg_key: str, env_key: str) -> Any:
            env_val = environ.get(env_key)
            if env_val is not None and str(env_val).strip() != "":
                return str(env_val).strip()
            return cfg.get(cfg_key)

        enabled = _parse_bool(pick("enabled", "HC_DISK_GUARD_ENABLED"), True)
        warn_free_gb = _parse_float(pick("warn_free_gb", "HC_DISK_WARN_FREE_GB"), 30.0, minimum=0.0)
        warn_free_pct = _parse_float(pick("warn_free_pct", "HC_DISK_WARN_FREE_PCT"), 10.0, minimum=0.0, maximum=95.0)
        block_start_free_gb = _parse_float(pick("block_start_free_gb", "HC_DISK_MIN_FREE_GB"), 10.0, minimum=0.0)
        block_start_free_pct = _parse_float(pick("block_start_free_pct", "HC_DISK_MIN_FREE_PCT"), 0.0, minimum=0.0, maximum=90.0)
        auto_stop_free_gb = _parse_float(pick("auto_stop_free_gb", "HC_DISK_STOP_FREE_GB"), 5.0, minimum=0.0)
        auto_stop_free_pct = _parse_float(pick("auto_stop_free_pct", "HC_DISK_STOP_FREE_PCT"), 0.0, minimum=0.0, maximum=85.0)

        # Keep threshold hierarchy monotonic when thresholds are enabled (>0).
        if warn_free_gb > 0.0 and block_start_free_gb > warn_free_gb:
            warn_free_gb = block_start_free_gb
        if block_start_free_gb > 0.0 and auto_stop_free_gb > block_start_free_gb:
            auto_stop_free_gb = block_start_free_gb
        if warn_free_pct > 0.0 and block_start_free_pct > warn_free_pct:
            warn_free_pct = block_start_free_pct
        if block_start_free_pct > 0.0 and auto_stop_free_pct > block_start_free_pct:
            auto_stop_free_pct = block_start_free_pct

        raw_policy = str(pick("bundle_source_policy", "HC_BUNDLE_SOURCE_POLICY") or "delete_verified").strip().lower()
        if raw_policy not in VALID_BUNDLE_SOURCE_POLICIES:
            raw_policy = "delete_verified"

        return cls(
            enabled=enabled,
            warn_free_gb=warn_free_gb,
            warn_free_pct=warn_free_pct,
            block_start_free_gb=block_start_free_gb,
            block_start_free_pct=block_start_free_pct,
            auto_stop_free_gb=auto_stop_free_gb,
            auto_stop_free_pct=auto_stop_free_pct,
            bundle_source_policy=raw_policy,
            bundle_source_keep_count=_parse_int(pick("bundle_source_keep_count", "HC_BUNDLE_SOURCE_KEEP_COUNT"), 3, minimum=0),
            bundle_source_max_age_hours=_parse_float(pick("bundle_source_max_age_hours", "HC_BUNDLE_SOURCE_MAX_AGE_HOURS"), 24.0, minimum=0.0),
            bundle_source_max_gb=_parse_float(pick("bundle_source_max_gb", "HC_BUNDLE_SOURCE_MAX_GB"), 20.0, minimum=0.0),
            bundle_source_verify_sha256=_parse_bool(pick("bundle_source_verify_sha256", "HC_BUNDLE_SOURCE_VERIFY_SHA256"), False),
            bundle_sidecar_max_age_hours=_parse_float(pick("bundle_sidecar_max_age_hours", "HC_BUNDLE_SIDECAR_MAX_AGE_HOURS"), 24.0, minimum=0.0),
            log_rotation_enabled=_parse_bool(pick("log_rotation_enabled", "HC_TELEOP_LOG_ROTATION_ENABLED"), True),
            log_max_age_days=_parse_float(pick("log_max_age_days", "HC_TELEOP_LOG_MAX_AGE_DAYS"), 7.0, minimum=0.0),
            log_max_sessions=_parse_int(pick("log_max_sessions", "HC_TELEOP_LOG_MAX_SESSIONS"), 30, minimum=0),
            log_max_total_mb=_parse_float(pick("log_max_total_mb", "HC_TELEOP_LOG_MAX_MB"), 1024.0, minimum=0.0),
            log_active_grace_sec=_parse_float(pick("log_active_grace_sec", "HC_TELEOP_LOG_ACTIVE_GRACE_SEC"), 300.0, minimum=0.0),
            check_interval_sec=_parse_float(pick("check_interval_sec", "HC_DISK_CHECK_INTERVAL_SEC"), 5.0, minimum=1.0, maximum=300.0),
            sweep_interval_sec=_parse_float(pick("sweep_interval_sec", "HC_STORAGE_SWEEP_INTERVAL_SEC"), 300.0, minimum=10.0, maximum=86400.0),
        )

    def to_thresholds_dict(self) -> dict[str, Any]:
        return {
            "warn_free_gb": self.warn_free_gb,
            "warn_free_pct": self.warn_free_pct,
            "block_start_free_gb": self.block_start_free_gb,
            "block_start_free_pct": self.block_start_free_pct,
            "auto_stop_free_gb": self.auto_stop_free_gb,
            "auto_stop_free_pct": self.auto_stop_free_pct,
        }

    def to_policy_dict(self) -> dict[str, Any]:
        return {
            "bundle_source_policy": self.bundle_source_policy,
            "bundle_source_keep_count": self.bundle_source_keep_count,
            "bundle_source_max_age_hours": self.bundle_source_max_age_hours,
            "bundle_source_max_gb": self.bundle_source_max_gb,
            "bundle_source_verify_sha256": self.bundle_source_verify_sha256,
            "log_rotation_enabled": self.log_rotation_enabled,
            "log_max_age_days": self.log_max_age_days,
            "log_max_sessions": self.log_max_sessions,
            "log_max_total_mb": self.log_max_total_mb,
        }


def _existing_probe_dir(path: Path) -> Path:
    probe = Path(path).expanduser()
    try:
        probe = probe.resolve()
    except OSError:
        pass
    while not probe.exists() and probe != probe.parent:
        probe = probe.parent
    return probe


def _matches_threshold(free_gb: float, free_pct: float, min_gb: float, min_pct: float) -> bool:
    if min_gb > 0.0 and free_gb < min_gb:
        return True
    if min_pct > 0.0 and free_pct < min_pct:
        return True
    return False


def inspect_disk_usage(
    path: Path | str,
    policy: StoragePolicy | None = None,
    *,
    disk_usage_fn: Callable[[Path], Any] = shutil.disk_usage,
) -> dict[str, Any]:
    """Evaluate filesystem capacity and watermark state for ``path``."""
    pol = policy or StoragePolicy.from_sources()
    target = Path(path).expanduser()
    probe = _existing_probe_dir(target)
    try:
        usage = disk_usage_fn(probe)
        total_bytes = max(0, int(usage.total))
        used_bytes = max(0, int(usage.used))
        free_bytes = max(0, int(usage.free))
    except OSError as exc:
        return {
            "enabled": pol.enabled,
            "available": False,
            "path": str(target),
            "probe_path": str(probe),
            "level": "unknown",
            "can_record": True,
            "should_stop_recording": False,
            "code": "",
            "reason": f"无法读取磁盘空间信息: {exc}",
            "disk": {
                "total_bytes": 0,
                "used_bytes": 0,
                "free_bytes": 0,
                "total_gb": 0.0,
                "used_gb": 0.0,
                "free_gb": 0.0,
                "used_pct": 0.0,
                "free_pct": 0.0,
                "free_human": "--",
                "total_human": "--",
            },
            "thresholds": pol.to_thresholds_dict(),
            "policy": pol.to_policy_dict(),
        }

    total_gb = total_bytes / _GIB
    used_gb = used_bytes / _GIB
    free_gb = free_bytes / _GIB
    free_pct = (free_bytes * 100.0 / total_bytes) if total_bytes > 0 else 0.0
    used_pct = (used_bytes * 100.0 / total_bytes) if total_bytes > 0 else 0.0

    level = "ok"
    code = ""
    reason = ""
    if pol.enabled:
        if _matches_threshold(free_gb, free_pct, pol.auto_stop_free_gb, pol.auto_stop_free_pct):
            level = "emergency"
            code = "DISK_SPACE_CRITICAL"
            reason = (
                f"磁盘空间严重耗尽：剩余 {free_gb:.2f} GB ({free_pct:.1f}%)，"
                f"低于强制停录阈值 {pol.auto_stop_free_gb:g} GB，已拦截录制并触发自动停录保护"
            )
        elif _matches_threshold(free_gb, free_pct, pol.block_start_free_gb, pol.block_start_free_pct):
            level = "critical"
            code = "DISK_SPACE_LOW"
            reason = (
                f"磁盘可用空间不足：剩余 {free_gb:.2f} GB ({free_pct:.1f}%)，"
                f"低于最小开录阈值 {pol.block_start_free_gb:g} GB，已拦截新录制"
            )
        elif _matches_threshold(free_gb, free_pct, pol.warn_free_gb, pol.warn_free_pct):
            level = "warning"
            code = "DISK_SPACE_WARNING"
            reason = (
                f"磁盘剩余空间偏低：剩余 {free_gb:.2f} GB ({free_pct:.1f}%)，"
                f"低于告警水位 {pol.warn_free_gb:g} GB / {pol.warn_free_pct:g}%，请及时清理或转移录制数据"
            )

    return {
        "enabled": pol.enabled,
        "available": True,
        "path": str(target),
        "probe_path": str(probe),
        "level": level,
        "can_record": (not pol.enabled) or (level not in {"critical", "emergency"}),
        "should_stop_recording": pol.enabled and (level == "emergency"),
        "code": code,
        "reason": reason,
        "disk": {
            "total_bytes": total_bytes,
            "used_bytes": used_bytes,
            "free_bytes": free_bytes,
            "total_gb": round(total_gb, 2),
            "used_gb": round(used_gb, 2),
            "free_gb": round(free_gb, 2),
            "used_pct": round(used_pct, 1),
            "free_pct": round(free_pct, 1),
            "free_human": format_bytes_human(free_bytes),
            "total_human": format_bytes_human(total_bytes),
        },
        "thresholds": pol.to_thresholds_dict(),
        "policy": pol.to_policy_dict(),
    }


def _file_sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        while True:
            chunk = stream.read(1024 * 1024)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def _has_valid_mcap_magic(path: Path) -> bool:
    try:
        st = path.stat()
        if st.st_size < len(MCAP_MAGIC) * 2:
            return False
        with path.open("rb") as stream:
            if stream.read(len(MCAP_MAGIC)) != MCAP_MAGIC:
                return False
            stream.seek(-len(MCAP_MAGIC), os.SEEK_END)
            return stream.read(len(MCAP_MAGIC)) == MCAP_MAGIC
    except OSError:
        return False


def verify_committed_bundle(
    bundle_dir: Path | str,
    *,
    expected_recording_id: str | None = None,
    verify_sha256: bool = False,
) -> tuple[bool, str]:
    """Verify that a committed ``mcap_mp4`` bundle directory is intact before deleting its source MCAP."""
    root = Path(bundle_dir)
    if root.is_symlink() or not root.is_dir():
        return False, "bundle directory missing or symlink"
    manifest_path = root / "manifest.json"
    session_path = root / "session.json"
    if manifest_path.is_symlink() or session_path.is_symlink():
        return False, "bundle metadata is symlink"
    if not manifest_path.is_file() or not session_path.is_file():
        return False, "manifest.json or session.json missing"
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        session = json.loads(session_path.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as exc:
        return False, f"invalid bundle metadata JSON: {exc}"
    if not isinstance(manifest, dict) or not isinstance(session, dict):
        return False, "bundle metadata is not a JSON object"
    if manifest.get("state") != "completed":
        return False, f"bundle manifest state is {manifest.get('state')!r}"
    if expected_recording_id and session.get("session_id") != expected_recording_id:
        return False, "bundle session_id mismatch"
    try:
        expected_session_sha = hashlib.sha256(canonical_json_bytes(session)).hexdigest()
    except (TypeError, ValueError) as exc:
        return False, f"cannot canonicalize session.json: {exc}"
    if manifest.get("session_sha256") != expected_session_sha:
        return False, "session.json sha256 mismatch with manifest.json"

    committed = manifest.get("committed")
    if not isinstance(committed, list) or not committed:
        return False, "manifest committed file list is empty"

    root_resolved = root.resolve()
    committed_map: dict[str, dict[str, Any]] = {}
    for entry in committed:
        if not isinstance(entry, dict) or not isinstance(entry.get("path"), str):
            return False, "malformed committed entry"
        rel_str = entry["path"]
        rel = Path(rel_str)
        if rel.is_absolute() or ".." in rel.parts:
            return False, f"unsafe committed path: {rel_str}"
        target = root / rel
        if target.is_symlink() or not target.is_file():
            return False, f"committed asset missing or symlink: {rel_str}"
        try:
            if not target.resolve().is_relative_to(root_resolved):
                return False, f"committed asset escapes bundle dir: {rel_str}"
            actual_size = target.stat().st_size
        except OSError as exc:
            return False, f"cannot stat committed asset {rel_str}: {exc}"
        expected_size = entry.get("size_bytes")
        if not isinstance(expected_size, int) or actual_size != expected_size:
            return False, f"committed asset size mismatch: {rel_str}"
        if verify_sha256:
            expected_sha = entry.get("sha256")
            if not isinstance(expected_sha, str) or _file_sha256(target) != expected_sha:
                return False, f"committed asset sha256 mismatch: {rel_str}"
        committed_map[rel.as_posix()] = entry

    if "raw.mcap" not in committed_map:
        return False, "raw.mcap missing from committed list"
    if not _has_valid_mcap_magic(root / "raw.mcap"):
        return False, "bundle raw.mcap header/footer magic invalid"

    videos = session.get("videos")
    if isinstance(videos, list):
        for vid in videos:
            if not isinstance(vid, dict) or not isinstance(vid.get("path"), str):
                return False, "malformed video descriptor in session.json"
            vpath = Path(vid["path"]).as_posix()
            if vpath not in committed_map:
                return False, f"video asset missing from committed list: {vpath}"
            frame_count = int(vid.get("frame_count") or 0)
            if frame_count > 0 and int(committed_map[vpath].get("size_bytes") or 0) <= 0:
                return False, f"video asset is empty: {vpath}"

    return True, "verified"


def _safe_unlink(path: Path) -> int:
    try:
        if path.is_symlink() or not path.is_file():
            return 0
        size = path.stat().st_size
        path.unlink()
        return size
    except OSError:
        return 0


def _inspection_caches_for_source(source_path: Path) -> tuple[Path, Path]:
    return (
        source_path.parent / f".{source_path.name}.inspection.json",
        source_path.parent / f".{source_path.name}.inspect.json",
    )


def reclaim_verified_bundle_source(
    recordings_dir: Path | str,
    source_path: Path | str,
    *,
    bundle_dir: Path | str | None = None,
    expected_recording_id: str | None = None,
    verify_sha256: bool = False,
    remove_sidecars: bool = False,
) -> dict[str, Any]:
    """Delete a raw ``.bundle_sources/<stem>.mcap`` ONLY after verifying ``bundles/<stem>``."""
    rec_root = Path(recordings_dir).resolve()
    sources_dir = rec_root / ".bundle_sources"
    src = Path(source_path)
    if sources_dir.is_symlink() or src.is_symlink():
        return {"reclaimed": False, "freed_bytes": 0, "reason": "unsafe symlink path"}
    try:
        src_resolved = src.resolve()
        if src_resolved.parent != sources_dir.resolve():
            return {"reclaimed": False, "freed_bytes": 0, "reason": "source is outside .bundle_sources"}
    except OSError as exc:
        return {"reclaimed": False, "freed_bytes": 0, "reason": f"path error: {exc}"}
    if src.suffix != ".mcap" or not src.is_file():
        return {"reclaimed": False, "freed_bytes": 0, "reason": "source file already absent"}

    target_bundle = Path(bundle_dir) if bundle_dir is not None else (rec_root / "bundles" / src.stem)
    ok, detail = verify_committed_bundle(
        target_bundle,
        expected_recording_id=expected_recording_id,
        verify_sha256=verify_sha256,
    )
    if not ok:
        return {
            "reclaimed": False,
            "freed_bytes": 0,
            "reason": detail,
            "source": str(src),
            "bundle": str(target_bundle),
        }

    freed = _safe_unlink(src)
    for cache_path in _inspection_caches_for_source(src):
        freed += _safe_unlink(cache_path)
    if remove_sidecars:
        for suffix in _SIDECAR_SUFFIXES:
            freed += _safe_unlink(src.with_suffix(suffix))
    return {
        "reclaimed": freed > 0 or not src.exists(),
        "freed_bytes": freed,
        "reason": "verified",
        "source": str(src),
        "bundle": str(target_bundle),
    }


def _cleanup_orphaned_bundle_sidecars(
    sources_dir: Path,
    *,
    protected_stems: set[str],
    max_age_sec: float,
    aggressive: bool,
    now_ts: float,
) -> int:
    freed = 0
    if sources_dir.is_symlink() or not sources_dir.is_dir():
        return 0
    for entry in list(sources_dir.iterdir()):
        try:
            if entry.is_symlink() or not entry.is_file():
                continue
            name = entry.name
            matched_stem: str | None = None
            if name.startswith(".") and name.endswith(".mcap.inspection.json"):
                matched_stem = name[1 : -len(".mcap.inspection.json")]
            elif name.startswith(".") and name.endswith(".mcap.inspect.json"):
                matched_stem = name[1 : -len(".mcap.inspect.json")]
            else:
                for suffix in _SIDECAR_SUFFIXES:
                    if name.endswith(suffix):
                        matched_stem = name[: -len(suffix)]
                        break
            if not matched_stem or matched_stem in protected_stems:
                continue
            # Never remove sidecars while their .mcap still exists.
            if (sources_dir / f"{matched_stem}.mcap").exists():
                continue
            if not aggressive and max_age_sec > 0.0:
                if (now_ts - entry.stat().st_mtime) < max_age_sec:
                    continue
            freed += _safe_unlink(entry)
        except OSError:
            continue
    return freed


def sweep_verified_bundle_sources(
    recordings_dir: Path | str,
    policy: StoragePolicy | None = None,
    *,
    active_paths: set[Path] | None = None,
    protected_stems: set[str] | None = None,
    aggressive: bool = False,
    manual: bool = False,
    now_ts: float | None = None,
) -> dict[str, Any]:
    """Sweep verified ``.bundle_sources/*.mcap`` according to retention policy and disk pressure."""
    pol = policy or StoragePolicy.from_sources()
    rec_root = Path(recordings_dir).resolve()
    sources_dir = rec_root / ".bundle_sources"
    bundles_dir = rec_root / "bundles"
    now = time.time() if now_ts is None else float(now_ts)

    stale_exports_removed = 0
    try:
        from .recording.video_bundle import cleanup_stale_exports

        if bundles_dir.is_dir() and not bundles_dir.is_symlink():
            stale_exports_removed = int(cleanup_stale_exports(bundles_dir))
    except Exception:
        stale_exports_removed = 0

    summary: dict[str, Any] = {
        "policy": pol.bundle_source_policy,
        "aggressive": bool(aggressive),
        "reclaimed_count": 0,
        "freed_bytes": 0,
        "skipped_count": 0,
        "unverified_count": 0,
        "stale_exports_removed": stale_exports_removed,
        "reclaimed_files": [],
    }

    if sources_dir.is_symlink() or not sources_dir.is_dir():
        return summary

    active_resolved = set()
    for p in active_paths or ():
        try:
            active_resolved.add(Path(p).resolve())
        except OSError:
            pass
    protected = set(protected_stems or ())

    # Never auto-delete when policy == 'keep' unless operator explicitly clicks manual reclaim.
    if pol.bundle_source_policy == "keep" and not manual:
        return summary
    if pol.bundle_source_policy == "low_disk_only" and not aggressive and not manual:
        return summary

    # Collect candidates sorted newest-first so keep_recent retains the newest verified sources.
    candidates: list[tuple[float, int, Path]] = []
    for entry in sources_dir.iterdir():
        try:
            if entry.is_symlink() or not entry.is_file() or entry.suffix != ".mcap":
                continue
            resolved = entry.resolve()
            if resolved in active_resolved or entry.stem in protected:
                summary["skipped_count"] += 1
                continue
            st = entry.stat()
            candidates.append((st.st_mtime, st.st_size, entry))
        except OSError:
            continue

    candidates.sort(key=lambda item: item[0], reverse=True)

    verified_candidates: list[tuple[float, int, Path, Path]] = []
    for mtime, size, src in candidates:
        bundle_dir = bundles_dir / src.stem
        ok, _reason = verify_committed_bundle(
            bundle_dir,
            verify_sha256=pol.bundle_source_verify_sha256,
        )
        if not ok:
            summary["unverified_count"] += 1
            continue
        verified_candidates.append((mtime, size, src, bundle_dir))

    delete_list: list[tuple[Path, Path]] = []
    if pol.bundle_source_policy == "delete_verified" or aggressive or manual:
        delete_list = [(src, bdir) for _m, _s, src, bdir in verified_candidates]
    elif pol.bundle_source_policy == "keep_recent":
        kept_count = 0
        kept_bytes = 0
        max_age_sec = pol.bundle_source_max_age_hours * 3600.0
        max_bytes = int(pol.bundle_source_max_gb * _GIB) if pol.bundle_source_max_gb > 0 else 0
        for mtime, size, src, bdir in verified_candidates:
            too_old = max_age_sec > 0.0 and (now - mtime) > max_age_sec
            over_count = kept_count >= pol.bundle_source_keep_count
            over_bytes = max_bytes > 0 and (kept_bytes + size) > max_bytes
            if too_old or over_count or over_bytes:
                delete_list.append((src, bdir))
            else:
                kept_count += 1
                kept_bytes += size

    for src, bdir in delete_list:
        res = reclaim_verified_bundle_source(
            rec_root,
            src,
            bundle_dir=bdir,
            verify_sha256=False,  # Already verified above in the same sweep
            remove_sidecars=aggressive,
        )
        if res.get("reclaimed"):
            summary["reclaimed_count"] += 1
            summary["freed_bytes"] += int(res.get("freed_bytes") or 0)
            summary["reclaimed_files"].append(src.name)

    sidecar_freed = _cleanup_orphaned_bundle_sidecars(
        sources_dir,
        protected_stems=protected,
        max_age_sec=pol.bundle_sidecar_max_age_hours * 3600.0,
        aggressive=aggressive or manual,
        now_ts=now,
    )
    summary["freed_bytes"] += sidecar_freed
    return summary


def _dir_size_and_latest_mtime(root: Path) -> tuple[int, float]:
    total = 0
    latest = 0.0
    try:
        latest = root.stat().st_mtime
    except OSError:
        return 0, 0.0
    for dirpath, dirnames, filenames in os.walk(root, followlinks=False):
        dp = Path(dirpath)
        # Skip symlink subdirectories without descending.
        dirnames[:] = [d for d in dirnames if not (dp / d).is_symlink()]
        for fname in filenames:
            fp = dp / fname
            try:
                if fp.is_symlink():
                    continue
                st = fp.stat()
                total += st.st_size
                if st.st_mtime > latest:
                    latest = st.st_mtime
            except OSError:
                continue
    return total, latest


def _protected_log_session_roots(
    base_dir: Path,
    *,
    current_log_dir: Path | str | None = None,
) -> set[Path]:
    protected: set[Path] = set()
    latest_link = base_dir / "latest"
    if latest_link.is_symlink():
        try:
            protected.add(latest_link.resolve())
        except OSError:
            pass
    for raw in (
        current_log_dir,
        os.environ.get("HC_MIDDLEWARE_LOG_DIR"),
        os.environ.get("HC_TELEOP_LOG_DIR"),
    ):
        if not raw:
            continue
        try:
            candidate = Path(raw).expanduser().resolve()
            protected.add(candidate)
            # Often HC_MIDDLEWARE_LOG_DIR is <runtime>/teleop_logs/session_xxx/middleware
            if candidate.parent != candidate:
                protected.add(candidate.parent)
        except OSError:
            continue
    return protected


def _is_rotatable_log_session(entry: Path) -> bool:
    if entry.is_symlink() or not entry.is_dir():
        return False
    name = entry.name
    if name in {"latest", ".", ".."} or name.startswith("."):
        return False
    return name.startswith("session_") or name.startswith("middleware_")


def prune_runtime_logs(
    runtime_root: Path | str,
    policy: StoragePolicy | None = None,
    *,
    current_log_dir: Path | str | None = None,
    aggressive: bool = False,
    now_ts: float | None = None,
) -> dict[str, Any]:
    """Rotate and prune aged/oversized session directories under ``teleop_logs/`` and ``middleware_logs/``."""
    pol = policy or StoragePolicy.from_sources()
    rt = Path(runtime_root).expanduser().resolve()
    now = time.time() if now_ts is None else float(now_ts)
    summary: dict[str, Any] = {
        "enabled": pol.log_rotation_enabled,
        "removed_count": 0,
        "freed_bytes": 0,
        "remaining_sessions": 0,
        "remaining_bytes": 0,
        "removed_dirs": [],
    }
    if not pol.log_rotation_enabled:
        return summary

    max_age_sec = pol.log_max_age_days * 86400.0 if pol.log_max_age_days > 0 else 0.0
    max_sessions = pol.log_max_sessions
    max_bytes = int(pol.log_max_total_mb * _MIB) if pol.log_max_total_mb > 0 else 0
    if aggressive:
        if max_sessions <= 0 or max_sessions > 5:
            max_sessions = 5
        cap_256mb = int(256.0 * _MIB)
        max_bytes = min(max_bytes, cap_256mb) if max_bytes > 0 else cap_256mb

    for folder_name in ("teleop_logs", "middleware_logs"):
        base_dir = rt / folder_name
        if base_dir.is_symlink() or not base_dir.is_dir():
            continue
        protected = _protected_log_session_roots(base_dir, current_log_dir=current_log_dir)
        sessions: list[dict[str, Any]] = []
        for entry in base_dir.iterdir():
            if not _is_rotatable_log_session(entry):
                continue
            try:
                resolved = entry.resolve()
            except OSError:
                continue
            size, latest_mtime = _dir_size_and_latest_mtime(entry)
            is_protected = (
                resolved in protected
                or any(p.is_relative_to(resolved) for p in protected if p != resolved)
                or (pol.log_active_grace_sec > 0.0 and (now - latest_mtime) < pol.log_active_grace_sec)
            )
            sessions.append(
                {
                    "path": entry,
                    "resolved": resolved,
                    "size": size,
                    "mtime": latest_mtime,
                    "protected": is_protected,
                }
            )

        # Sort oldest-first for deterministic eviction.
        sessions.sort(key=lambda item: (item["mtime"], item["path"].name))
        total_sessions = len(sessions)
        total_bytes = sum(item["size"] for item in sessions)

        kept: list[dict[str, Any]] = []
        for item in sessions:
            if item["protected"]:
                kept.append(item)
                continue
            age_exceeded = max_age_sec > 0.0 and (now - item["mtime"]) > max_age_sec
            count_exceeded = max_sessions > 0 and total_sessions > max_sessions
            size_exceeded = max_bytes > 0 and total_bytes > max_bytes
            if age_exceeded or count_exceeded or size_exceeded:
                try:
                    shutil.rmtree(item["path"], ignore_errors=False)
                except OSError:
                    kept.append(item)
                    continue
                summary["removed_count"] += 1
                summary["freed_bytes"] += item["size"]
                summary["removed_dirs"].append(f"{folder_name}/{item['path'].name}")
                total_sessions -= 1
                total_bytes = max(0, total_bytes - item["size"])
            else:
                kept.append(item)

        summary["remaining_sessions"] += len(kept)
        summary["remaining_bytes"] += sum(item["size"] for item in kept)

    return summary


def summarize_managed_directories(recordings_dir: Path | str, runtime_root: Path | str) -> dict[str, Any]:
    """Quick summary of ``.bundle_sources/`` and ``teleop_logs/`` footprint."""
    rec_root = Path(recordings_dir).expanduser()
    rt_root = Path(runtime_root).expanduser()
    sources_dir = rec_root / ".bundle_sources"
    bs_count = 0
    bs_bytes = 0
    if sources_dir.is_dir() and not sources_dir.is_symlink():
        for entry in sources_dir.iterdir():
            try:
                if not entry.is_symlink() and entry.is_file() and entry.suffix == ".mcap":
                    bs_count += 1
                    bs_bytes += entry.stat().st_size
            except OSError:
                continue

    log_sessions = 0
    log_bytes = 0
    for folder_name in ("teleop_logs", "middleware_logs"):
        base_dir = rt_root / folder_name
        if base_dir.is_dir() and not base_dir.is_symlink():
            for entry in base_dir.iterdir():
                if _is_rotatable_log_session(entry):
                    log_sessions += 1
                    sz, _ = _dir_size_and_latest_mtime(entry)
                    log_bytes += sz

    return {
        "bundle_sources": {
            "count": bs_count,
            "bytes": bs_bytes,
            "human": format_bytes_human(bs_bytes),
        },
        "teleop_logs": {
            "session_count": log_sessions,
            "bytes": log_bytes,
            "human": format_bytes_human(log_bytes),
        },
    }


class StorageMonitor:
    """Thread-safe coordinator for disk health caching, recording guard, and auto-reclamation."""

    def __init__(
        self,
        recordings_dir: Path | str,
        runtime_root: Path | str,
        policy: StoragePolicy | None = None,
        *,
        disk_usage_fn: Callable[[Path], Any] = shutil.disk_usage,
        active_paths_provider: Callable[[], set[Path]] | None = None,
        protected_stems_provider: Callable[[], set[str]] | None = None,
        current_log_dir: Path | str | None = None,
    ) -> None:
        self.recordings_dir = Path(recordings_dir).expanduser().resolve()
        self.runtime_root = Path(runtime_root).expanduser().resolve()
        self.policy = policy or StoragePolicy.from_sources()
        self._disk_usage_fn = disk_usage_fn
        self._active_paths_provider = active_paths_provider
        self._protected_stems_provider = protected_stems_provider
        self._current_log_dir = current_log_dir
        self._lock = threading.RLock()
        self._reclaim_lock = threading.Lock()
        self._disk_cache: tuple[float, dict[str, Any]] | None = None
        self._dir_cache: tuple[float, dict[str, Any]] | None = None
        self._last_reclaim: dict[str, Any] | None = None

    def set_providers(
        self,
        *,
        active_paths_provider: Callable[[], set[Path]] | None = None,
        protected_stems_provider: Callable[[], set[str]] | None = None,
    ) -> None:
        with self._lock:
            if active_paths_provider is not None:
                self._active_paths_provider = active_paths_provider
            if protected_stems_provider is not None:
                self._protected_stems_provider = protected_stems_provider

    def _active_paths(self) -> set[Path]:
        fn = self._active_paths_provider
        if callable(fn):
            try:
                return set(fn() or ())
            except Exception:
                return set()
        return set()

    def _protected_stems(self) -> set[str]:
        fn = self._protected_stems_provider
        if callable(fn):
            try:
                return set(fn() or ())
            except Exception:
                return set()
        return set()

    def status(self, *, force: bool = False, refresh_disk: bool = False) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            disk_cached = self._disk_cache
            dir_cached = self._dir_cache
            last_reclaim = dict(self._last_reclaim) if self._last_reclaim is not None else None

        if force or refresh_disk or disk_cached is None or (now - disk_cached[0]) >= 2.0:
            disk_snap = inspect_disk_usage(
                self.recordings_dir,
                self.policy,
                disk_usage_fn=self._disk_usage_fn,
            )
            with self._lock:
                self._disk_cache = (now, disk_snap)
        else:
            disk_snap = dict(disk_cached[1])

        if force or dir_cached is None or (now - dir_cached[0]) >= 15.0:
            dir_snap = summarize_managed_directories(self.recordings_dir, self.runtime_root)
            with self._lock:
                self._dir_cache = (now, dir_snap)
        else:
            dir_snap = dict(dir_cached[1])

        return {
            **disk_snap,
            "recordings_dir": str(self.recordings_dir),
            "runtime_root": str(self.runtime_root),
            **dir_snap,
            "last_reclaim": last_reclaim,
        }

    def reclaim(
        self,
        *,
        aggressive: bool = False,
        manual: bool = False,
        reason: str = "scheduled",
    ) -> dict[str, Any]:
        if not self._reclaim_lock.acquire(blocking=False):
            return {
                "ok": True,
                "busy": True,
                "reason": reason,
                "freed_bytes": 0,
                "freed_human": "0 B",
                "storage": self.status(force=True),
            }
        try:
            active_paths = self._active_paths()
            protected_stems = self._protected_stems()
            bs_res = sweep_verified_bundle_sources(
                self.recordings_dir,
                self.policy,
                active_paths=active_paths,
                protected_stems=protected_stems,
                aggressive=aggressive,
                manual=manual,
            )
            log_res = prune_runtime_logs(
                self.runtime_root,
                self.policy,
                current_log_dir=self._current_log_dir,
                aggressive=aggressive,
            )
            total_freed = int(bs_res.get("freed_bytes") or 0) + int(log_res.get("freed_bytes") or 0)
            record = {
                "at": time.time(),
                "reason": reason,
                "aggressive": bool(aggressive),
                "manual": bool(manual),
                "freed_bytes": total_freed,
                "freed_human": format_bytes_human(total_freed),
                "bundle_sources": bs_res,
                "teleop_logs": log_res,
            }
            with self._lock:
                self._last_reclaim = record
                self._disk_cache = None
                self._dir_cache = None
            return {
                "ok": True,
                "busy": False,
                **record,
                "storage": self.status(force=True),
            }
        finally:
            self._reclaim_lock.release()

    def ensure_can_start_recording(self) -> dict[str, Any]:
        """Verify free disk space before starting a capture; attempt safe auto-reclaim first if low."""
        # Both task admission and writer open check live filesystem capacity.
        # The dashboard's historical log/source sizes do not affect this gate.
        snap = self.status(refresh_disk=True)
        if snap.get("can_record", True):
            return snap
        # Attempt emergency reclamation of already-verified sources and expired logs before blocking.
        self.reclaim(aggressive=True, manual=False, reason="pre_start_low_disk")
        snap = self.status(force=True)
        if not snap.get("can_record", True):
            raise DiskSpaceLowError(
                snap.get("reason") or "磁盘可用空间不足，已拦截录制",
                storage=snap,
                code=snap.get("code") or "DISK_SPACE_LOW",
            )
        return snap

    def handle_bundle_committed(
        self,
        source_path: Path | str,
        *,
        bundle_dir: Path | str | None = None,
        expected_recording_id: str | None = None,
    ) -> dict[str, Any]:
        """Apply configured source cleanup policy immediately after a bundle commits cleanly."""
        pol = self.policy
        if pol.bundle_source_policy == "keep":
            return {"reclaimed": False, "freed_bytes": 0, "reason": "policy=keep"}

        disk_snap = self.status(force=True)
        low_disk = disk_snap.get("level") in {"warning", "critical", "emergency"}

        if pol.bundle_source_policy == "delete_verified" or low_disk:
            res = reclaim_verified_bundle_source(
                self.recordings_dir,
                source_path,
                bundle_dir=bundle_dir,
                expected_recording_id=expected_recording_id,
                verify_sha256=pol.bundle_source_verify_sha256,
                remove_sidecars=False,
            )
            if res.get("reclaimed"):
                with self._lock:
                    self._disk_cache = None
                    self._dir_cache = None
            return res

        if pol.bundle_source_policy == "keep_recent":
            sweep = self.reclaim(aggressive=False, manual=False, reason="post_bundle_commit")
            bs = sweep.get("bundle_sources") or {}
            return {
                "reclaimed": int(bs.get("reclaimed_count") or 0) > 0,
                "freed_bytes": int(bs.get("freed_bytes") or 0),
                "reason": "keep_recent_sweep",
                "sweep": bs,
            }

        return {"reclaimed": False, "freed_bytes": 0, "reason": "disk_ok_low_disk_only"}


def _cli(argv: list[str] | None = None) -> int:
    import argparse

    parser = argparse.ArgumentParser(description="HC Teleop storage guard and log rotation CLI")
    parser.add_argument("--prune-logs", action="store_true", help="Rotate/prune runtime teleop_logs directories")
    parser.add_argument("--runtime-dir", default="", help="HC_TELEOP_RUNTIME_DIR path")
    parser.add_argument("--current-log-dir", default="", help="Currently active session log directory to protect")
    parser.add_argument("--aggressive", action="store_true", help="Apply aggressive low-disk caps")
    parser.add_argument("--json", action="store_true", help="Print JSON summary")
    args = parser.parse_args(argv)

    if args.prune_logs:
        runtime_dir = args.runtime_dir.strip()
        if not runtime_dir:
            from .host_state import resolve_runtime_root

            runtime_dir = str(resolve_runtime_root())
        res = prune_runtime_logs(
            runtime_dir,
            StoragePolicy.from_sources(),
            current_log_dir=args.current_log_dir or None,
            aggressive=bool(args.aggressive),
        )
        if args.json:
            print(json.dumps(res, ensure_ascii=False))
        return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
