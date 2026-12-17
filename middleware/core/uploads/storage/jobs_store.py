"""SQLite WAL job persistence, legacy JSON migration, and targets state store for GenericUploadManager."""
from __future__ import annotations

import copy
from datetime import datetime, timezone
import json
import logging
import os
import sqlite3
import time
from typing import Any

from .credentials import atomic_write_json, read_json_file

logger = logging.getLogger(__name__)

TERMINAL_JOB_STATES = frozenset({"completed", "cancelled", "failed"})
JOBS_DB_SCHEMA_VERSION = 1
DEFAULT_TERMINAL_JOB_TTL_SEC = 24 * 3600
DEFAULT_MAX_TERMINAL_JOBS = 200


def _iso_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _parse_iso_ts(raw: Any) -> float:
    text = str(raw or "").strip()
    if not text:
        return 0.0
    try:
        dt = datetime.fromisoformat(text.replace("Z", "+00:00"))
        if dt.tzinfo is None:
            dt = dt.replace(tzinfo=timezone.utc)
        return dt.timestamp()
    except ValueError:
        return 0.0


class StorageStateAndJobsMixin:
    """Persist storage target state in targets.json and upload job history in SQLite WAL."""

    def _ensure_jobs_db_locked(self) -> sqlite3.Connection:
        if self._jobs_db is None:
            conn = sqlite3.connect(
                self._jobs_db_path, timeout=5.0, check_same_thread=False
            )
            conn.row_factory = sqlite3.Row
            conn.execute("PRAGMA journal_mode=WAL")
            conn.execute("PRAGMA synchronous=NORMAL")
            conn.execute("PRAGMA busy_timeout=5000")
            ver = int(conn.execute("PRAGMA user_version").fetchone()[0])
            has_table = (
                conn.execute(
                    "SELECT 1 FROM sqlite_master WHERE type='table' AND name='storage_jobs'"
                ).fetchone()
                is not None
            )
            if ver < JOBS_DB_SCHEMA_VERSION or not has_table:
                with conn:
                    conn.execute(
                        "CREATE TABLE IF NOT EXISTS storage_jobs ("
                        "id TEXT PRIMARY KEY, "
                        "state TEXT NOT NULL, "
                        "is_terminal INTEGER NOT NULL DEFAULT 0, "
                        "created_at TEXT NOT NULL, "
                        "updated_at TEXT NOT NULL, "
                        "completed_at TEXT NOT NULL DEFAULT '', "
                        "payload TEXT NOT NULL)"
                    )
                    conn.execute(
                        "CREATE INDEX IF NOT EXISTS idx_storage_jobs_terminal_updated "
                        "ON storage_jobs(is_terminal, updated_at)"
                    )
                    conn.execute(f"PRAGMA user_version = {JOBS_DB_SCHEMA_VERSION}")
            try:
                os.chmod(self._jobs_db_path, 0o600)
            except OSError:
                pass
            self._jobs_db = conn
        return self._jobs_db

    def _close_jobs_db(self) -> None:
        with self._db_lock:
            if self._jobs_db is not None:
                self._jobs_db.close()
                self._jobs_db = None

    @staticmethod
    def _job_row_tuple(job: dict[str, Any]) -> tuple[str, str, int, str, str, str, str]:
        state = str(job.get("state") or "")
        return (
            str(job["id"]),
            state,
            1 if state in TERMINAL_JOB_STATES else 0,
            str(job.get("created_at") or ""),
            str(job.get("updated_at") or ""),
            str(job.get("completed_at") or ""),
            json.dumps(job, ensure_ascii=False, separators=(",", ":")),
        )

    def _upsert_job_row(self, job_snapshot: dict[str, Any]) -> None:
        row = self._job_row_tuple(job_snapshot)
        with self._db_lock:
            conn = self._ensure_jobs_db_locked()
            with conn:
                conn.execute(
                    "INSERT OR REPLACE INTO storage_jobs "
                    "(id, state, is_terminal, created_at, updated_at, completed_at, payload) "
                    "VALUES (?, ?, ?, ?, ?, ?, ?)",
                    row,
                )

    def _delete_job_rows(self, job_ids: list[str]) -> None:
        if not job_ids:
            return
        with self._db_lock:
            conn = self._ensure_jobs_db_locked()
            with conn:
                conn.executemany(
                    "DELETE FROM storage_jobs WHERE id = ?",
                    [(jid,) for jid in job_ids],
                )

    def _load_state(self) -> dict[str, Any]:
        default = {
            "version": 1,
            "settings": {
                "enabled": False,
                "auto_upload": False,
                "default_target_id": None,
                "default_upload_mode": "preserve_tree",
                "max_concurrency": 2,
            },
            "targets": {},
        }
        loaded = read_json_file(self._state_path, default)
        if not isinstance(loaded, dict):
            return default
        settings = {**default["settings"], **(loaded.get("settings") or {})}
        targets = loaded.get("targets") if isinstance(loaded.get("targets"), dict) else {}
        if settings["default_target_id"] not in targets:
            settings["default_target_id"] = next(iter(targets), None)
        return {"version": 1, "settings": settings, "targets": targets}

    def _save_state_locked(self) -> None:
        atomic_write_json(self._state_path, self._state, mode=0o600)

    def _load_jobs(self) -> dict[str, dict[str, Any]]:
        raw_jobs: dict[str, dict[str, Any]] = {}
        with self._db_lock:
            conn = self._ensure_jobs_db_locked()
            rows = conn.execute("SELECT id, payload FROM storage_jobs").fetchall()
            if rows:
                for row in rows:
                    try:
                        parsed = json.loads(row["payload"])
                    except ValueError as exc:
                        logger.warning("跳过损坏的 storage_jobs 记录 %s: %s", row["id"], exc)
                        continue
                    if isinstance(parsed, dict) and parsed.get("id"):
                        raw_jobs[str(parsed["id"])] = parsed
            elif self._jobs_path.is_file():
                loaded = read_json_file(self._jobs_path, {"version": 1, "jobs": {}})
                legacy = loaded.get("jobs") if isinstance(loaded, dict) else {}
                if isinstance(legacy, dict):
                    with conn:
                        for jid, item in legacy.items():
                            if isinstance(item, dict):
                                item.setdefault("id", str(jid))
                                raw_jobs[str(item["id"])] = item
                                conn.execute(
                                    "INSERT OR REPLACE INTO storage_jobs "
                                    "(id, state, is_terminal, created_at, updated_at, completed_at, payload) "
                                    "VALUES (?, ?, ?, ?, ?, ?, ?)",
                                    self._job_row_tuple(item),
                                )
                    migrated_path = self._jobs_path.with_suffix(".json.migrated")
                    try:
                        os.replace(self._jobs_path, migrated_path)
                    except OSError as exc:
                        logger.warning("重命名旧版 jobs.json 失败: %s", exc)

        recovered: list[dict[str, Any]] = []
        for job in raw_jobs.values():
            if job.get("state") == "uploading":
                job["state"] = "paused"
                job["speed_bps"] = 0
                job["error"] = "服务重启导致传输中断，可点击「继续」从断点恢复"
                job["updated_at"] = _iso_now()
                recovered.append(copy.deepcopy(job))
        for item in recovered:
            self._upsert_job_row(item)
        return raw_jobs

    def _save_job_locked(self, job: dict[str, Any]) -> None:
        self._upsert_job_row(copy.deepcopy(job))

    def _save_jobs_locked(self) -> None:
        snapshots = [copy.deepcopy(job) for job in self._jobs.values()]
        keep_ids = set(self._jobs.keys())
        with self._db_lock:
            conn = self._ensure_jobs_db_locked()
            existing_ids = {
                row[0] for row in conn.execute("SELECT id FROM storage_jobs").fetchall()
            }
            removed = [(jid,) for jid in existing_ids - keep_ids]
            with conn:
                if removed:
                    conn.executemany("DELETE FROM storage_jobs WHERE id = ?", removed)
                if snapshots:
                    conn.executemany(
                        "INSERT OR REPLACE INTO storage_jobs "
                        "(id, state, is_terminal, created_at, updated_at, completed_at, payload) "
                        "VALUES (?, ?, ?, ?, ?, ?, ?)",
                        [self._job_row_tuple(item) for item in snapshots],
                    )

    def _prune_terminal_jobs_locked(self, now_ts: float | None = None) -> int:
        now = time.time() if now_ts is None else float(now_ts)
        evict_ids: list[str] = []
        remaining_terminal: list[tuple[float, str, str]] = []
        for jid, job in self._jobs.items():
            if job.get("state") not in TERMINAL_JOB_STATES:
                continue
            ts = _parse_iso_ts(
                job.get("completed_at") or job.get("updated_at") or job.get("created_at")
            )
            if self._terminal_ttl_sec >= 0 and ts > 0 and (now - ts) > self._terminal_ttl_sec:
                evict_ids.append(jid)
            else:
                remaining_terminal.append((ts, str(job.get("created_at") or ""), jid))
        cap = max(0, int(self._max_terminal_jobs))
        if len(remaining_terminal) > cap:
            remaining_terminal.sort(key=lambda item: (item[0], item[1], item[2]))
            excess = len(remaining_terminal) - cap
            evict_ids.extend(item[2] for item in remaining_terminal[:excess])
        if not evict_ids:
            return 0
        for jid in evict_ids:
            self._jobs.pop(jid, None)
        self._delete_job_rows(evict_ids)
        return len(evict_ids)
