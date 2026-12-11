"""Generic multi-provider upload manager: target store, OAuth sessions, resumable job queue."""
from __future__ import annotations

import copy
from datetime import datetime, timezone
import json
import logging
import os
from pathlib import Path
import sqlite3
import threading
import time
from typing import Any, Callable
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

from ...recording.recording_datasets import (
    archive_dataset,
    archive_datasets,
    dataset_files,
    resolve_dataset,
)
from ...recording.takeover_log import takeover_file
from .base import (
    ConnectionResult,
    StorageError,
    StorageProvider,
    UploadCancelled,
    join_remote_path,
    normalize_remote_path,
)
from .credentials import SecretBox, atomic_write_json, generate_token, mask_preview, read_json_file
from .registry import create_provider, get_provider_class, list_provider_specs

logger = logging.getLogger(__name__)

MAX_CONCURRENCY = 4
OAUTH_SESSION_TTL_SEC = 600
TERMINAL_JOB_STATES = frozenset({"completed", "cancelled", "failed"})
JOBS_DB_SCHEMA_VERSION = 1
DEFAULT_TERMINAL_JOB_TTL_SEC = 24 * 3600
DEFAULT_MAX_TERMINAL_JOBS = 200

SERVER_OAUTH_ENV: dict[str, tuple[str, str]] = {
    "baidu_pan": ("HC_BAIDU_CLIENT_ID", "HC_BAIDU_CLIENT_SECRET"),
    "aliyun_drive": ("HC_ALIYUN_CLIENT_ID", "HC_ALIYUN_CLIENT_SECRET"),
    "onedrive": ("HC_ONEDRIVE_CLIENT_ID", "HC_ONEDRIVE_CLIENT_SECRET"),
}


def _server_oauth_defaults(provider_id: str) -> dict[str, str]:
    env_pair = SERVER_OAUTH_ENV.get(provider_id)
    if not env_pair:
        return {}
    cid = os.environ.get(env_pair[0], "").strip()
    csec = os.environ.get(env_pair[1], "").strip()
    out: dict[str, str] = {}
    if cid:
        out["client_id"] = cid
    if csec:
        out["client_secret"] = csec
    return out


WEB_LOGIN_PORTALS: dict[str, tuple[str, str]] = {
    "baidu_pan": (
        "https://pan.baidu.com/union/console/applist",
        "需要填写百度网盘开放平台 AppKey（建议同时填 SecretKey）才能发起官方 OAuth 扫码/网页登录并自动获取 Access Token；登录开放平台官网本身不会返回 Token。",
    ),
    "aliyun_drive": (
        "https://www.alipan.com/open",
        "需要填写阿里云盘开放平台 Client ID（扫码需同时填 Client Secret）才能发起官方授权并获取 Access Token。",
    ),
    "onedrive": (
        "https://portal.azure.com/#view/Microsoft_AAD_RegisteredApps/ApplicationsListBlade",
        "需要填写 Azure 应用注册的 Application (Client) ID 才能发起 OneDrive 设备码/网页登录并获取 Access Token。",
    ),
    "huggingface": (
        "https://huggingface.co/settings/tokens",
        "请在弹出的窗口登录 Hugging Face 并创建 Write 权限 Access Token，复制粘贴到下方后点击「保存登录」。",
    ),
}


def _parse_web_login_input(raw: str) -> dict[str, str]:
    """Extract OAuth code or access_token from a pasted redirect URL, query/fragment, or raw value."""
    text = str(raw or "").strip()
    if not text:
        return {}
    if text.lower().startswith("bearer "):
        token = text[7:].strip()
        return {"access_token": token} if token else {}

    # Check URL query and fragment parameters (e.g. callback?code=... or callback#access_token=...)
    parsed_params: dict[str, list[str]] = {}
    if "://" in text or text.startswith(("?", "#")) or ("=" in text and ("&" in text or "access_token=" in text or "code=" in text)):
        if "://" in text:
            parts = urlsplit(text)
            for chunk in (parts.query, parts.fragment):
                if chunk:
                    for key, vals in parse_qs(chunk, keep_blank_values=False).items():
                        parsed_params.setdefault(key, []).extend(vals)
        else:
            trimmed = text.lstrip("?#")
            parsed_params = parse_qs(trimmed, keep_blank_values=False)

    if parsed_params:
        out: dict[str, str] = {}
        for key in ("access_token", "refresh_token", "expires_in", "code", "state"):
            vals = parsed_params.get(key)
            if vals and vals[0].strip():
                out[key] = vals[0].strip()
        if out:
            return out

    return {"raw": text}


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


def _detect_dataset_meta(identifier: str, target_path: Path) -> tuple[str, str]:
    if identifier.startswith("lerobot:"):
        return target_path.name, "LeRobot"
    if identifier.startswith("bundle:"):
        return target_path.name, "CAPTURE_BUNDLE"
    return target_path.name, "MCAP"


class GenericUploadManager:
    """Service-owned universal storage target manager and resumable upload queue."""

    def __init__(
        self,
        state_directory: Path,
        data_directory: Path,
        *,
        on_event: Callable[[dict[str, Any]], None] | None = None,
        terminal_ttl_sec: float | None = None,
        max_terminal_jobs: int | None = None,
    ) -> None:
        self.directory = Path(state_directory).resolve()
        self.data_directory = Path(data_directory).resolve()
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self._on_event = on_event

        self._terminal_ttl_sec = (
            float(terminal_ttl_sec)
            if terminal_ttl_sec is not None
            else float(os.environ.get("HC_STORAGE_JOB_TTL_SEC", DEFAULT_TERMINAL_JOB_TTL_SEC))
        )
        self._max_terminal_jobs = (
            int(max_terminal_jobs)
            if max_terminal_jobs is not None
            else int(os.environ.get("HC_STORAGE_MAX_TERMINAL_JOBS", DEFAULT_MAX_TERMINAL_JOBS))
        )

        self._lock = threading.RLock()
        self._db_lock = threading.RLock()
        self._box = SecretBox(self.directory / ".master.key")
        self._state_path = self.directory / "targets.json"
        self._jobs_path = self.directory / "jobs.json"
        self._jobs_db_path = self.directory / "jobs.db"
        self._jobs_db: sqlite3.Connection | None = None

        self._state = self._load_state()
        self._jobs: dict[str, dict[str, Any]] = self._load_jobs()
        with self._lock:
            self._prune_terminal_jobs_locked()
        self._oauth_sessions: dict[str, dict[str, Any]] = {}

        # Active transfer controls: job_id -> {"cancel": Event, "pause": Event, "thread": Thread}
        self._active: dict[str, dict[str, Any]] = {}
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._dispatcher: threading.Thread | None = None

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

    def __del__(self) -> None:
        try:
            self._close_jobs_db()
        except Exception:
            pass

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
            ts = _parse_iso_ts(job.get("completed_at") or job.get("updated_at") or job.get("created_at"))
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

    def _emit(self, kind: str, payload: dict[str, Any]) -> None:
        if self._on_event is not None:
            try:
                self._on_event({"kind": kind, **payload})
            except Exception:
                pass

    # ── Lifecycle ────────────────────────────────────────────────────────────

    def start(self) -> None:
        with self._lock:
            if self._dispatcher and self._dispatcher.is_alive():
                return
            self._stop.clear()
            self._wake.set()
            self._dispatcher = threading.Thread(
                target=self._dispatch_loop, name="hc-storage-dispatcher", daemon=True
            )
            self._dispatcher.start()

    def stop(self) -> None:
        with self._lock:
            self._stop.set()
            for ctrl in self._active.values():
                ctrl["pause"].set()
            self._wake.set()
            dispatcher = self._dispatcher
            threads = [ctrl["thread"] for ctrl in self._active.values() if ctrl.get("thread")]
        if dispatcher and dispatcher.is_alive():
            dispatcher.join(timeout=4)
        for thread in threads:
            if thread.is_alive():
                thread.join(timeout=4)
        self._close_jobs_db()

    # ── Provider & Target Management ─────────────────────────────────────────

    def list_providers(self) -> list[dict[str, Any]]:
        specs = list_provider_specs()
        for item in specs:
            defaults = _server_oauth_defaults(str(item.get("id") or ""))
            item["has_server_oauth_app"] = bool(defaults.get("client_id"))
        return specs

    def _decrypt_target_config(self, record: dict[str, Any]) -> dict[str, Any]:
        cls = get_provider_class(record["provider"])
        secret_fields = cls.spec.secret_fields
        plain: dict[str, Any] = {}
        for key, value in (record.get("config") or {}).items():
            if key in secret_fields and isinstance(value, str) and value:
                plain[key] = self._box.decrypt_str(value)
            else:
                plain[key] = value
        return plain

    def _decrypt_target_tokens(self, record: dict[str, Any]) -> dict[str, Any]:
        return self._box.decrypt_dict(str(record.get("tokens_enc") or ""))

    def _encrypt_target_config(
        self,
        provider_id: str,
        raw_config: dict[str, Any],
        *,
        existing_plain: dict[str, Any] | None = None,
        clear_secrets: set[str] | None = None,
    ) -> dict[str, Any]:
        cls = get_provider_class(provider_id)
        secret_fields = cls.spec.secret_fields
        merged = dict(raw_config or {})
        clear_set = clear_secrets or set()
        if existing_plain:
            for field_name in secret_fields:
                if field_name in clear_set:
                    merged[field_name] = ""
                elif not merged.get(field_name) and existing_plain.get(field_name):
                    merged[field_name] = existing_plain[field_name]
        validated = cls.validate_config(merged)
        encrypted: dict[str, Any] = {}
        for key, value in validated.items():
            if key in secret_fields and isinstance(value, str) and value:
                encrypted[key] = self._box.encrypt_str(value)
            else:
                encrypted[key] = value
        return encrypted

    def _public_target(self, record: dict[str, Any]) -> dict[str, Any]:
        cls = get_provider_class(record["provider"])
        secret_fields = cls.spec.secret_fields
        public_config: dict[str, Any] = {}
        configured_secrets: list[str] = []
        secret_hints: dict[str, str] = {}
        for key, value in (record.get("config") or {}).items():
            if key in secret_fields:
                if value:
                    configured_secrets.append(key)
                    try:
                        secret_hints[key] = mask_preview(self._box.decrypt_str(str(value)))
                    except StorageError:
                        secret_hints[key] = "••••"
                public_config[key] = ""
            else:
                public_config[key] = value

        tokens = {}
        try:
            tokens = self._decrypt_target_tokens(record)
        except StorageError:
            tokens = {}
        has_manual_token = bool(
            (record.get("config") or {}).get("manual_access_token")
            or (record.get("config") or {}).get("manual_refresh_token")
            or (record.get("config") or {}).get("web_cookie")
        )
        oauth_connected = bool(
            tokens.get("access_token")
            or tokens.get("refresh_token")
            or tokens.get("web_cookie")
            or has_manual_token
        )
        return {
            "id": record["id"],
            "name": record["name"],
            "provider": record["provider"],
            "provider_name": cls.spec.name,
            "category": cls.spec.category,
            "auth_mode": cls.spec.auth_mode,
            "preset": record.get("preset", ""),
            "capabilities": cls.spec.capabilities.to_dict(),
            "config": public_config,
            "configured_secrets": sorted(configured_secrets),
            "secret_hints": secret_hints,
            "oauth_connected": oauth_connected,
            "oauth_expires_at": tokens.get("expires_at"),
            "is_default": self._state["settings"].get("default_target_id") == record["id"],
            "last_check": copy.deepcopy(record.get("last_check")),
            "created_at": record.get("created_at", ""),
            "updated_at": record.get("updated_at", ""),
        }

    def _build_provider(self, target_id: str) -> StorageProvider:
        with self._lock:
            record = self._state["targets"].get(target_id)
            if record is None:
                raise StorageError("TARGET_NOT_FOUND", "指定的存储目标不存在", status=404)
            provider_id = record["provider"]
            plain_cfg = self._decrypt_target_config(record)
            for key, val in _server_oauth_defaults(provider_id).items():
                if not plain_cfg.get(key):
                    plain_cfg[key] = val
            tokens = self._decrypt_target_tokens(record)

        def on_tokens_updated(new_tokens: dict[str, Any]) -> None:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is not None:
                    rec["tokens_enc"] = self._box.encrypt_dict(new_tokens)
                    rec["updated_at"] = _iso_now()
                    self._save_state_locked()

        return create_provider(
            provider_id, plain_cfg, tokens=tokens, on_tokens_updated=on_tokens_updated
        )

    def list_targets(self) -> list[dict[str, Any]]:
        with self._lock:
            return [self._public_target(rec) for rec in self._state["targets"].values()]

    def create_target(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(payload, dict):
            raise StorageError("REQUEST_INVALID", "请求格式无效")
        provider_id = str(payload.get("provider") or "").strip()
        get_provider_class(provider_id)
        name = str(payload.get("name") or "").strip()
        if not name:
            raise StorageError("TARGET_NAME_REQUIRED", "请填写存储目标名称")
        preset = str(payload.get("preset") or "").strip()
        raw_config = dict(payload.get("config") or {})
        oauth_session_id = str(payload.get("oauth_session_id") or "").strip()
        session_tokens_enc = ""
        session_check = None
        if oauth_session_id:
            session_tokens_enc, config_patch, session_check = self._consume_web_login_session(
                oauth_session_id, provider_id, consume=False
            )
            for key, val in config_patch.items():
                if val and not raw_config.get(key):
                    raw_config[key] = val
        encrypted_cfg = self._encrypt_target_config(provider_id, raw_config)
        now = _iso_now()
        target_id = uuid4().hex[:12]
        record = {
            "id": target_id,
            "name": name,
            "provider": provider_id,
            "preset": preset,
            "config": encrypted_cfg,
            "tokens_enc": session_tokens_enc,
            "last_check": session_check,
            "created_at": now,
            "updated_at": now,
        }
        with self._lock:
            self._state["targets"][target_id] = record
            if payload.get("set_default") or not self._state["settings"].get("default_target_id"):
                self._state["settings"]["default_target_id"] = target_id
            if oauth_session_id:
                self._oauth_sessions.pop(oauth_session_id, None)
            self._save_state_locked()
            return self._public_target(record)

    def update_target(self, target_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(payload, dict):
            raise StorageError("REQUEST_INVALID", "请求格式无效")
        with self._lock:
            record = self._state["targets"].get(target_id)
            if record is None:
                raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
            existing_plain = self._decrypt_target_config(record)
            name = str(payload.get("name", record["name"])).strip()
            if not name:
                raise StorageError("TARGET_NAME_REQUIRED", "存储目标名称不能为空")
            clear_secrets = set(payload.get("clear_secrets") or [])
            oauth_session_id = str(payload.get("oauth_session_id") or "").strip()
            session_tokens_enc = ""
            config_patch: dict[str, Any] = {}
            session_check = None
            if oauth_session_id:
                session_tokens_enc, config_patch, session_check = self._consume_web_login_session(
                    oauth_session_id, record["provider"], consume=False
                )
            if "config" in payload or config_patch:
                merged_cfg = dict(payload.get("config") or existing_plain)
                for key, val in config_patch.items():
                    if val and not merged_cfg.get(key):
                        merged_cfg[key] = val
                record["config"] = self._encrypt_target_config(
                    record["provider"],
                    merged_cfg,
                    existing_plain=existing_plain,
                    clear_secrets=clear_secrets,
                )
            if session_tokens_enc:
                record["tokens_enc"] = session_tokens_enc
            if session_check is not None:
                record["last_check"] = session_check
            if oauth_session_id:
                self._oauth_sessions.pop(oauth_session_id, None)
            record["name"] = name
            if "preset" in payload:
                record["preset"] = str(payload.get("preset") or "").strip()
            record["updated_at"] = _iso_now()
            if payload.get("set_default") is True:
                self._state["settings"]["default_target_id"] = target_id
            self._save_state_locked()
            return self._public_target(record)

    def delete_target(self, target_id: str) -> dict[str, Any]:
        with self._lock:
            if target_id not in self._state["targets"]:
                raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
            busy = any(
                job["target_id"] == target_id and job["state"] in ("queued", "uploading")
                for job in self._jobs.values()
            )
            if busy:
                raise StorageError(
                    "TARGET_BUSY", "该目标存在进行中的上传任务，请先暂停或取消后再删除", status=409
                )
            del self._state["targets"][target_id]
            if self._state["settings"].get("default_target_id") == target_id:
                self._state["settings"]["default_target_id"] = next(
                    iter(self._state["targets"]), None
                )
            self._save_state_locked()
            return {"ok": True, "deleted": target_id}

    def test_target(self, target_id: str) -> dict[str, Any]:
        provider = self._build_provider(target_id)
        try:
            res = provider.test_connection()
            check_data = {**res.to_dict(), "checked_at": _iso_now()}
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is not None:
                    rec["last_check"] = check_data
                    rec["updated_at"] = _iso_now()
                    self._save_state_locked()
            return check_data
        except StorageError as exc:
            fail_data = {
                "ok": False,
                "message": exc.message,
                "code": exc.code,
                "checked_at": _iso_now(),
            }
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is not None:
                    rec["last_check"] = fail_data
                    self._save_state_locked()
            raise

    def test_unsaved_target(self, payload: dict[str, Any]) -> dict[str, Any]:
        provider_id = str(payload.get("provider") or "").strip()
        config = dict(payload.get("config") or {})
        target_id = payload.get("target_id")
        oauth_session_id = str(payload.get("oauth_session_id") or "").strip()
        tokens: dict[str, Any] = {}
        if target_id:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is not None:
                    existing_plain = self._decrypt_target_config(rec)
                    cls = get_provider_class(provider_id)
                    for secret in cls.spec.secret_fields:
                        if not config.get(secret) and existing_plain.get(secret):
                            config[secret] = existing_plain[secret]
                    tokens = self._decrypt_target_tokens(rec)
        if oauth_session_id:
            sess_tokens_enc, config_patch, _check = self._consume_web_login_session(
                oauth_session_id, provider_id, consume=False
            )
            if sess_tokens_enc:
                tokens = self._box.decrypt_dict(sess_tokens_enc)
            for key, val in config_patch.items():
                if val and not config.get(key):
                    config[key] = val
        provider = create_provider(provider_id, config, tokens=tokens)
        result: ConnectionResult = provider.test_connection()
        return {**result.to_dict(), "checked_at": _iso_now()}

    def browse_target(self, target_id: str, remote_path: str = "/") -> dict[str, Any]:
        provider = self._build_provider(target_id)
        clean = normalize_remote_path(remote_path, leading_slash=True)
        entries = provider.list_dir(clean)
        return {
            "target_id": target_id,
            "path": clean,
            "entries": [item.to_dict() for item in entries],
        }

    def mkdir_target(self, target_id: str, remote_path: str) -> dict[str, Any]:
        provider = self._build_provider(target_id)
        clean = normalize_remote_path(remote_path, leading_slash=True)
        if clean == "/":
            raise StorageError("INVALID_REMOTE_PATH", "请输入新建文件夹名称")
        provider.ensure_dir(clean)
        return {"ok": True, "path": clean}

    # ── OAuth2 / Device-Code / QR-Code Login Flows ───────────────────────────

    def _cleanup_oauth_sessions_locked(self) -> None:
        cutoff = time.time() - OAUTH_SESSION_TTL_SEC
        expired = [k for k, v in self._oauth_sessions.items() if v.get("created_at", 0) < cutoff]
        for k in expired:
            del self._oauth_sessions[k]

    def start_oauth(
        self, target_id: str, redirect_uri: str, *, mode: str = "authorize"
    ) -> dict[str, Any]:
        provider = self._build_provider(target_id)
        state = generate_token(24)
        session_info = provider.start_oauth(redirect_uri, state, mode=mode)
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            self._oauth_sessions[state] = {
                "state": state,
                "target_id": target_id,
                "redirect_uri": session_info.get("redirect_uri") or redirect_uri,
                "mode": session_info.get("mode", mode),
                "data": session_info,
                "created_at": time.time(),
            }
        # Never expose raw device_code secret to browser; browser polls by state token.
        public = {
            k: v
            for k, v in session_info.items()
            if k not in ("device_code", "t", "ck")
        }
        return {"state": state, **public}

    def poll_oauth(self, target_id: str, state: str) -> dict[str, Any]:
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(state)
            if not sess or sess.get("target_id") != target_id:
                raise StorageError("OAUTH_SESSION_EXPIRED", "登录会话已过期，请重新发起授权")
            data = dict(sess["data"])
        provider = self._build_provider(target_id)
        result = provider.poll_oauth(data)
        if result.get("status") == "authorized":
            with self._lock:
                self._oauth_sessions.pop(state, None)
            try:
                check = self.test_target(target_id)
            except StorageError as exc:
                check = {"ok": False, "message": exc.message}
            return {
                "status": "authorized",
                "target": self._public_target(self._state["targets"][target_id]),
                "check": check,
            }
        if result.get("status") == "expired":
            with self._lock:
                self._oauth_sessions.pop(state, None)
        return {k: v for k, v in result.items() if k != "tokens"}

    def exchange_oauth_code(
        self, target_id: str, code: str, *, state: str = "", redirect_uri: str = ""
    ) -> dict[str, Any]:
        if not str(code or "").strip():
            raise StorageError("OAUTH_CODE_REQUIRED", "请填写授权码 (Code)")
        resolved_redirect = redirect_uri
        with self._lock:
            if state and state in self._oauth_sessions:
                sess = self._oauth_sessions.pop(state)
                resolved_redirect = sess.get("redirect_uri") or resolved_redirect
        provider = self._build_provider(target_id)
        provider.exchange_oauth_code(code.strip(), resolved_redirect)
        try:
            check = self.test_target(target_id)
        except StorageError as exc:
            check = {"ok": False, "message": exc.message}
        with self._lock:
            target = self._public_target(self._state["targets"][target_id])
        return {"ok": True, "target": target, "check": check}

    def _consume_web_login_session(
        self, session_state: str, provider_id: str, *, consume: bool = True
    ) -> tuple[str, dict[str, Any], dict[str, Any] | None]:
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(session_state)
            if not sess:
                return "", {}, None
            if sess.get("provider_id") and sess["provider_id"] != provider_id:
                return "", {}, None
            tokens_enc = str(sess.get("tokens_enc") or "")
            patch_enc = str(sess.get("config_patch_enc") or "")
            config_patch = self._box.decrypt_dict(patch_enc) if patch_enc else {}
            check = copy.deepcopy(sess.get("check"))
            if consume:
                self._oauth_sessions.pop(session_state, None)
            return tokens_enc, config_patch, check

    def _merge_draft_config(
        self, provider_id: str, raw_config: dict[str, Any], target_id: str | None = None
    ) -> dict[str, Any]:
        cls = get_provider_class(provider_id)
        config = dict(raw_config or {})
        if target_id:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is not None and rec["provider"] == provider_id:
                    existing_plain = self._decrypt_target_config(rec)
                    for secret in cls.spec.secret_fields:
                        if not config.get(secret) and existing_plain.get(secret):
                            config[secret] = existing_plain[secret]
                    for key, val in existing_plain.items():
                        if key not in config or config[key] == "":
                            config[key] = val
        for key, val in _server_oauth_defaults(provider_id).items():
            if not config.get(key):
                config[key] = val
        return config

    def _test_provider_tokens(
        self, provider_id: str, config: dict[str, Any], tokens: dict[str, Any]
    ) -> dict[str, Any]:
        try:
            if provider_id == "huggingface" and not str(config.get("repo_id") or "").strip():
                # Allow verifying HF access token before repo_id is entered
                import requests as _req

                endpoint = str(config.get("endpoint") or "https://huggingface.co").rstrip("/")
                tok = str(config.get("token") or tokens.get("access_token") or "").strip()
                resp = _req.get(
                    f"{endpoint}/api/whoami-v2",
                    headers={"Authorization": f"Bearer {tok}"},
                    timeout=15,
                )
                if resp.status_code >= 400:
                    raise StorageError("HF_AUTH_FAILED", f"Hugging Face 令牌校验失败（HTTP {resp.status_code}）")
                who = resp.json()
                acct = str(who.get("name") or who.get("fullname") or "Hugging Face")
                return {
                    "ok": True,
                    "account": acct,
                    "message": f"已验证 Hugging Face 账号：{acct}",
                    "checked_at": _iso_now(),
                }
            provider = create_provider(provider_id, config, tokens=tokens)
            res = provider.test_connection()
            return {**res.to_dict(), "checked_at": _iso_now()}
        except StorageError as exc:
            return {"ok": False, "message": exc.message, "code": exc.code, "checked_at": _iso_now()}
        except Exception as exc:
            return {"ok": False, "message": str(exc), "checked_at": _iso_now()}

    def start_web_login(
        self, payload: dict[str, Any], redirect_uri: str
    ) -> dict[str, Any]:
        """Start an embedded web/QR/device-code login session (works before or after saving target)."""
        if not isinstance(payload, dict):
            raise StorageError("REQUEST_INVALID", "请求格式无效")
        provider_id = str(payload.get("provider") or "").strip()
        target_id = str(payload.get("target_id") or "").strip() or None
        if target_id and not provider_id:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is None:
                    raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
                provider_id = rec["provider"]
        cls = get_provider_class(provider_id)
        if cls.spec.auth_mode not in ("oauth2", "token"):
            raise StorageError("WEB_LOGIN_UNSUPPORTED", f"{cls.spec.name} 使用密钥/账号密码认证，无需网页登录")

        config = self._merge_draft_config(provider_id, payload.get("config") or {}, target_id)
        mode = str(payload.get("mode") or "authorize").strip() or "authorize"
        state = generate_token(24)

        session_info: dict[str, Any]
        if cls.spec.auth_mode == "token":
            portal_url, portal_hint = WEB_LOGIN_PORTALS.get(provider_id, ("", ""))
            if provider_id == "huggingface":
                endpoint = str(config.get("endpoint") or "https://huggingface.co").rstrip("/")
                portal_url = f"{endpoint}/settings/tokens"
            session_info = {
                "mode": "web_portal",
                "auth_url": portal_url,
                "redirect_uri": redirect_uri,
                "manual_code_allowed": False,
                "manual_token_allowed": True,
                "message": portal_hint,
            }
        elif provider_id == "baidu_pan" and (
            str(config.get("auth_type") or "").strip().lower() == "cookie" or mode == "cookie"
        ):
            session_info = {
                "mode": "web_cookie_portal",
                "auth_url": "https://pan.baidu.com/",
                "redirect_uri": redirect_uri,
                "manual_code_allowed": False,
                "manual_token_allowed": True,
                "message": (
                    "请在弹出的百度网盘主页（pan.baidu.com）扫码或账号登录；登录后可直接点击「从本机 Firefox 读取登录态」或「保存登录」自动获取（无需手动 F12；远程访问也可手动粘贴 BDUSS）。"
                ),
            }
        elif provider_id == "aliyun_drive" and (
            str(config.get("auth_type") or "").strip().lower() == "web"
            or (
                str(config.get("auth_type") or "").strip().lower() != "openapi"
                and not str(config.get("client_id") or "").strip()
            )
        ):
            web_cfg = {**config, "auth_type": "web"}
            temp_provider = create_provider(provider_id, web_cfg)
            session_info = temp_provider.start_oauth(redirect_uri, state, mode=mode)
            session_info.setdefault("manual_token_allowed", True)
            config = web_cfg
        elif provider_id == "onedrive":
            temp_provider = create_provider(provider_id, config)
            session_info = temp_provider.start_oauth(redirect_uri, state, mode=mode)
            session_info.setdefault("manual_token_allowed", True)
        else:
            client_id = str(config.get("client_id") or "").strip()
            if not client_id:
                portal_url, portal_hint = WEB_LOGIN_PORTALS.get(provider_id, ("", ""))
                session_info = {
                    "mode": "setup_required",
                    "console_url": portal_url,
                    "redirect_uri": redirect_uri,
                    "needs_client_id": True,
                    "manual_code_allowed": False,
                    "manual_token_allowed": True,
                    "message": portal_hint,
                }
            else:
                temp_provider = create_provider(provider_id, config)
                session_info = temp_provider.start_oauth(redirect_uri, state, mode=mode)
                session_info.setdefault("manual_token_allowed", True)

        with self._lock:
            self._cleanup_oauth_sessions_locked()
            self._oauth_sessions[state] = {
                "state": state,
                "draft": target_id is None,
                "provider_id": provider_id,
                "target_id": target_id,
                "config_enc": self._box.encrypt_dict(config),
                "redirect_uri": session_info.get("redirect_uri") or redirect_uri,
                "mode": session_info.get("mode", mode),
                "data": session_info,
                "tokens_enc": "",
                "config_patch_enc": "",
                "status": "pending",
                "check": None,
                "created_at": time.time(),
            }
        public = {k: v for k, v in session_info.items() if k not in ("device_code", "t", "ck")}
        return {"state": state, "provider": provider_id, **public}

    def poll_web_login(self, state: str) -> dict[str, Any]:
        """Poll a web/QR/device-code login session (draft or saved target)."""
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(state)
            if not sess:
                raise StorageError("OAUTH_SESSION_EXPIRED", "登录会话已过期，请重新打开网页登录")
            if sess.get("status") == "authorized" and (
                sess.get("tokens_enc") or sess.get("config_patch_enc")
            ):
                tokens = self._box.decrypt_dict(sess["tokens_enc"]) if sess.get("tokens_enc") else {}
                patch = self._box.decrypt_dict(sess["config_patch_enc"]) if sess.get("config_patch_enc") else {}
                tok = str(tokens.get("access_token") or patch.get("token") or "")
                return {
                    "status": "authorized",
                    "state": state,
                    "has_access_token": bool(tok),
                    "token_preview": mask_preview(tok) if tok else "",
                    "expires_at": tokens.get("expires_at"),
                    "check": copy.deepcopy(sess.get("check")),
                }
            mode = sess.get("mode")
            provider_id = sess.get("provider_id") or ""
            target_id = sess.get("target_id")
            config_enc = sess.get("config_enc") or ""
            data = dict(sess.get("data") or {})

        if mode not in ("qrcode", "device_code"):
            return {"status": "pending", "state": state, "message": "等待在内置登录窗口完成登录…"}

        if target_id:
            return self.poll_oauth(target_id, state)

        config = self._box.decrypt_dict(config_enc) if config_enc else {}
        captured: dict[str, Any] = {}

        def _capture(new_tokens: dict[str, Any]) -> None:
            captured.update(new_tokens)

        provider = create_provider(provider_id, config, on_tokens_updated=_capture)
        result = provider.poll_oauth(data)
        if result.get("status") == "authorized":
            tokens = captured or dict(result.get("tokens") or {})
            check = self._test_provider_tokens(provider_id, config, tokens)
            tok = str(tokens.get("access_token") or "")
            patch_enc = ""
            if provider_id == "aliyun_drive" and tokens.get("auth_type") == "web":
                patch_enc = self._box.encrypt_dict({"auth_type": "web"})
            with self._lock:
                if state in self._oauth_sessions:
                    self._oauth_sessions[state]["tokens_enc"] = self._box.encrypt_dict(tokens)
                    if patch_enc:
                        self._oauth_sessions[state]["config_patch_enc"] = patch_enc
                    self._oauth_sessions[state]["status"] = "authorized"
                    self._oauth_sessions[state]["check"] = check
            return {
                "status": "authorized",
                "state": state,
                "has_access_token": bool(tok),
                "token_preview": mask_preview(tok) if tok else "",
                "expires_at": tokens.get("expires_at"),
                "check": check,
            }
        if result.get("status") == "expired":
            with self._lock:
                self._oauth_sessions.pop(state, None)
        return {k: v for k, v in result.items() if k != "tokens"}

    def save_web_login(
        self,
        payload: dict[str, Any],
        redirect_uri: str,
        *,
        allow_local_browser_import: bool = False,
    ) -> dict[str, Any]:
        """Confirm & save login from popup/QR/device-code/manual paste or local Firefox import."""
        if not isinstance(payload, dict):
            raise StorageError("REQUEST_INVALID", "请求格式无效")
        state = str(payload.get("state") or "").strip()
        target_id = str(payload.get("target_id") or "").strip() or None
        provider_id = str(payload.get("provider") or "").strip()

        sess: dict[str, Any] | None = None
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            if state and state in self._oauth_sessions:
                sess = copy.deepcopy(self._oauth_sessions[state])
                if not provider_id:
                    provider_id = str(sess.get("provider_id") or "")
                if not target_id:
                    target_id = sess.get("target_id")

        if target_id and not provider_id:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is None:
                    raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
                provider_id = rec["provider"]
        cls = get_provider_class(provider_id)

        sess_cfg = self._box.decrypt_dict(sess["config_enc"]) if sess and sess.get("config_enc") else {}
        config = self._merge_draft_config(
            provider_id, {**sess_cfg, **(payload.get("config") or {})}, target_id
        )
        resolved_redirect = (
            str(payload.get("redirect_uri") or "").strip()
            or (sess.get("redirect_uri") if sess else "")
            or redirect_uri
        )

        # Parse explicit params or pasted callback URL / code / token
        parsed = _parse_web_login_input(str(payload.get("input_value") or ""))
        access_token = str(payload.get("access_token") or parsed.get("access_token") or "").strip()
        refresh_token = str(payload.get("refresh_token") or parsed.get("refresh_token") or "").strip()
        code = str(payload.get("code") or parsed.get("code") or "").strip()
        expires_in_raw = payload.get("expires_in") or parsed.get("expires_in")
        raw_input = str(parsed.get("raw") or "").strip()

        # Check if an earlier OAuth callback already stored tokens on this session
        existing_tokens: dict[str, Any] = {}
        if sess and sess.get("tokens_enc"):
            existing_tokens = self._box.decrypt_dict(sess["tokens_enc"])
        existing_patch: dict[str, Any] = {}
        if sess and sess.get("config_patch_enc"):
            existing_patch = self._box.decrypt_dict(sess["config_patch_enc"])

        raw_input_text = str(payload.get("input_value") or "").strip()
        login_source = str(payload.get("source") or "").strip().lower()
        wants_local_import = login_source in ("firefox", "local") and not raw_input_text

        # Handle Hugging Face / token-auth providers
        if cls.spec.auth_mode == "token":
            imported_from = ""
            token_val = access_token or raw_input or str(config.get("token") or existing_patch.get("token") or "").strip()
            if wants_local_import and provider_id == "huggingface":
                if not allow_local_browser_import:
                    raise StorageError(
                        "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                        "仅允许在本机浏览器访问控制台时从本机读取令牌；远程访问请手动粘贴 Access Token。",
                        status=403,
                    )
                from .firefox_cookies import read_local_huggingface_token

                imported_from, token_val = read_local_huggingface_token()
            if not token_val:
                raise StorageError(
                    "WEB_LOGIN_TOKEN_REQUIRED",
                    "请先点击「从本机自动读取登录态」，或在打开的令牌页生成 Access Token 粘贴到下方后再点击「保存登录」",
                )
            config["token"] = token_val
            check = self._test_provider_tokens(provider_id, config, {})
            if wants_local_import and not check.get("ok"):
                raise StorageError(
                    "HF_AUTH_FAILED",
                    check.get("message") or "本机 Hugging Face 令牌校验失败，请重新生成或登录 huggingface-cli",
                )
            if not state:
                state = generate_token(24)
            patch_enc = self._box.encrypt_dict({"token": token_val})
            target_out = None
            with self._lock:
                self._oauth_sessions[state] = {
                    "state": state,
                    "draft": target_id is None,
                    "provider_id": provider_id,
                    "target_id": target_id,
                    "config_enc": self._box.encrypt_dict(config),
                    "redirect_uri": resolved_redirect,
                    "mode": "web_portal",
                    "data": {},
                    "tokens_enc": "",
                    "config_patch_enc": patch_enc,
                    "status": "authorized",
                    "check": check,
                    "created_at": time.time(),
                }
                if target_id and target_id in self._state["targets"]:
                    rec = self._state["targets"][target_id]
                    rec["config"]["token"] = self._box.encrypt_str(token_val)
                    rec["last_check"] = check
                    rec["updated_at"] = _iso_now()
                    self._save_state_locked()
                    target_out = self._public_target(rec)
            return {
                "ok": True,
                "state": state,
                "imported_from": imported_from,
                "has_access_token": True,
                "token_preview": mask_preview(token_val),
                "check": check,
                "target": target_out,
            }

        # Handle Baidu Pan Web Cookie (BDUSS) login mode (manual paste or explicit local Firefox import)
        is_baidu_cookie = provider_id == "baidu_pan" and (
            str(config.get("auth_type") or "").strip().lower() == "cookie"
            or (sess is not None and sess.get("mode") == "web_cookie_portal")
            or login_source in ("firefox", "local")
            or "BDUSS=" in raw_input_text
        )
        if is_baidu_cookie:
            from .providers.baidu_pan import normalize_baidu_cookie

            cookie_hdr = ""
            bduss = ""
            check: dict[str, Any] = {}
            imported_from = ""

            if wants_local_import:
                if not allow_local_browser_import:
                    raise StorageError(
                        "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                        "仅允许在本机浏览器访问控制台时从本机 Firefox 导入登录态；远程访问请手动粘贴 BDUSS。",
                        status=403,
                    )
                from .firefox_cookies import read_local_firefox_baidu_cookies

                candidates = read_local_firefox_baidu_cookies()
                last_err = ""
                for profile_name, cand_hdr, cand_bduss in candidates:
                    cand_cfg = {**config, "auth_type": "cookie", "web_cookie": cand_hdr}
                    cand_check = self._test_provider_tokens(provider_id, cand_cfg, {"web_cookie": cand_hdr})
                    if cand_check.get("ok"):
                        cookie_hdr, bduss, check = cand_hdr, cand_bduss, cand_check
                        imported_from = f"Firefox ({profile_name})"
                        break
                    last_err = str(cand_check.get("message") or "")
                if not (cookie_hdr and bduss):
                    raise StorageError(
                        "BAIDU_COOKIE_INVALID",
                        last_err or "从本机 Firefox 读取到的百度网盘 Cookie 已过期，请先在 Firefox 重新扫码登录 pan.baidu.com 后重试",
                    )
            else:
                candidate = raw_input_text or str(config.get("web_cookie") or existing_tokens.get("web_cookie") or "").strip()
                cookie_hdr, bduss = normalize_baidu_cookie(candidate)
                if not (cookie_hdr and bduss):
                    raise StorageError(
                        "BAIDU_COOKIE_REQUIRED",
                        "请先在百度网盘主页（pan.baidu.com）登录，再点「从本机 Firefox 读取登录态」或手动粘贴 BDUSS 后点击「保存登录」",
                    )
                cookie_cfg = {**config, "auth_type": "cookie", "web_cookie": cookie_hdr}
                check = self._test_provider_tokens(provider_id, cookie_cfg, {"web_cookie": cookie_hdr})
                if not check.get("ok"):
                    raise StorageError(
                        "BAIDU_COOKIE_INVALID",
                        check.get("message") or "百度网盘 BDUSS / Cookie 校验失败，请确认已登录并复制完整值",
                    )

            cookie_cfg = {**config, "auth_type": "cookie", "web_cookie": cookie_hdr}
            cookie_tokens = {"web_cookie": cookie_hdr}
            if not state:
                state = generate_token(24)
            tokens_enc = self._box.encrypt_dict(cookie_tokens)
            patch_enc = self._box.encrypt_dict({"auth_type": "cookie", "web_cookie": cookie_hdr})
            target_out = None
            with self._lock:
                self._oauth_sessions[state] = {
                    "state": state,
                    "draft": target_id is None,
                    "provider_id": provider_id,
                    "target_id": target_id,
                    "config_enc": self._box.encrypt_dict(cookie_cfg),
                    "redirect_uri": resolved_redirect,
                    "mode": "web_cookie_portal",
                    "data": {},
                    "tokens_enc": tokens_enc,
                    "config_patch_enc": patch_enc,
                    "status": "authorized",
                    "check": check,
                    "created_at": time.time(),
                }
                if target_id and target_id in self._state["targets"]:
                    rec = self._state["targets"][target_id]
                    rec["config"]["auth_type"] = "cookie"
                    rec["config"]["web_cookie"] = self._box.encrypt_str(cookie_hdr)
                    rec["tokens_enc"] = tokens_enc
                    rec["last_check"] = check
                    rec["updated_at"] = _iso_now()
                    self._save_state_locked()
                    target_out = self._public_target(rec)
            return {
                "ok": True,
                "state": state,
                "auth_type": "cookie",
                "imported_from": imported_from,
                "has_access_token": True,
                "token_preview": f"BDUSS={mask_preview(bduss)}",
                "check": check,
                "target": target_out,
            }

        # OAuth2 cloud-drive providers (Baidu Pan OpenAPI / Aliyun Drive Web & OpenAPI / OneDrive)
        tokens: dict[str, Any] = {}
        imported_from = ""
        extra_config_patch: dict[str, Any] = {}
        prechecked: dict[str, Any] | None = None
        if wants_local_import and provider_id == "aliyun_drive":
            if not allow_local_browser_import:
                raise StorageError(
                    "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                    "仅允许在本机浏览器访问控制台时从本机 Firefox 导入登录态；远程访问请使用「弹窗内扫码登录」。",
                    status=403,
                )
            from .firefox_cookies import read_local_firefox_alipan_tokens

            candidates = read_local_firefox_alipan_tokens()
            last_err = ""
            for profile_name, cand in candidates:
                cand_cfg = {**config, "auth_type": "web"}
                cand_tokens: dict[str, Any] = {
                    "auth_type": "web",
                    "refresh_token": cand.get("refresh_token", ""),
                    "access_token": cand.get("access_token", ""),
                    "backup_drive_id": cand.get("default_drive_id", ""),
                    "resource_drive_id": cand.get("resource_drive_id", ""),
                    "user_id": cand.get("user_id", ""),
                    "user_name": cand.get("nick_name", ""),
                    "device_id": cand.get("device_id", ""),
                }
                captured_cand: dict[str, Any] = dict(cand_tokens)
                try:
                    prov = create_provider(
                        provider_id, cand_cfg, tokens=cand_tokens, on_tokens_updated=captured_cand.update
                    )
                    if not cand_tokens.get("access_token") and cand_tokens.get("refresh_token"):
                        prov.refresh_oauth()
                    cand_check = prov.test_connection().to_dict()
                    cand_check["checked_at"] = _iso_now()
                    if cand_check.get("ok"):
                        tokens = captured_cand
                        config = cand_cfg
                        extra_config_patch = {"auth_type": "web"}
                        imported_from = f"Firefox ({profile_name})"
                        prechecked = cand_check
                        break
                except StorageError as exc:
                    last_err = exc.message
                except Exception as exc:
                    last_err = str(exc)
            if not tokens:
                raise StorageError(
                    "ALIYUN_LOCAL_IMPORT_FAILED",
                    last_err or "从本机 Firefox 读取到的阿里云盘登录态已失效，请直接点击「弹窗内扫码登录」",
                )
        elif wants_local_import and provider_id == "onedrive":
            if not allow_local_browser_import:
                raise StorageError(
                    "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                    "仅允许在本机浏览器访问控制台时从本机读取登录态；远程访问请直接点击「设备码登录（免注册）」。",
                    status=403,
                )
            from .firefox_cookies import read_local_onedrive_tokens

            candidates = read_local_onedrive_tokens()
            last_err = ""
            for src_label, cand in candidates:
                cand_cfg = dict(config)
                if cand.get("client_id") and not cand_cfg.get("client_id"):
                    cand_cfg["client_id"] = cand["client_id"]
                if cand.get("client_secret") and not cand_cfg.get("client_secret"):
                    cand_cfg["client_secret"] = cand["client_secret"]
                cand_tokens = {
                    "access_token": cand.get("access_token", ""),
                    "refresh_token": cand.get("refresh_token", ""),
                    "client_id": cand.get("client_id", ""),
                    "expires_at": cand.get("expires_at") or 0,
                    "api_base": cand.get("api_base", ""),
                    "drive_prefix": cand.get("drive_prefix", ""),
                }
                captured_cand = dict(cand_tokens)
                try:
                    prov = create_provider(
                        provider_id, cand_cfg, tokens=cand_tokens, on_tokens_updated=captured_cand.update
                    )
                    cand_check = prov.test_connection().to_dict()
                    cand_check["checked_at"] = _iso_now()
                    if cand_check.get("ok"):
                        tokens = captured_cand
                        config = cand_cfg
                        imported_from = src_label
                        prechecked = cand_check
                        break
                except StorageError as exc:
                    last_err = exc.message
                except Exception as exc:
                    last_err = str(exc)
            if not tokens:
                raise StorageError(
                    "ONEDRIVE_LOCAL_IMPORT_FAILED",
                    last_err or "本机未找到有效 OneDrive 令牌，请直接点击「设备码登录（免注册）」自动获取",
                )
        elif access_token:
            expires_at = 0
            if expires_in_raw:
                try:
                    expires_at = int(time.time()) + int(float(expires_in_raw))
                except (TypeError, ValueError):
                    expires_at = 0
            tokens = {
                "access_token": access_token,
                "refresh_token": refresh_token,
                "expires_at": expires_at,
            }
        elif code:
            captured: dict[str, Any] = {}
            provider = create_provider(provider_id, config, on_tokens_updated=captured.update)
            tokens = provider.exchange_oauth_code(code, resolved_redirect) or captured
        elif raw_input:
            # Support pasting Aliyun Drive Web refresh_token or localStorage token JSON directly
            if provider_id == "aliyun_drive" and str(config.get("auth_type") or "").strip().lower() != "openapi" and not str(config.get("client_id") or "").strip():
                web_cfg = {**config, "auth_type": "web"}
                pasted_tokens: dict[str, Any] = {"auth_type": "web"}
                if raw_input.startswith("{"):
                    try:
                        obj = json.loads(raw_input)
                        if isinstance(obj, dict):
                            pasted_tokens["refresh_token"] = str(obj.get("refresh_token") or "")
                            pasted_tokens["access_token"] = str(obj.get("access_token") or "")
                            pasted_tokens["backup_drive_id"] = str(obj.get("default_drive_id") or "")
                            pasted_tokens["user_id"] = str(obj.get("user_id") or "")
                            pasted_tokens["device_id"] = str(obj.get("device_id") or "")
                    except json.JSONDecodeError:
                        pass
                if not pasted_tokens.get("refresh_token") and not pasted_tokens.get("access_token"):
                    # 32-hex Aliyun web refresh token vs JWT access token
                    if "." in raw_input and len(raw_input) > 80:
                        pasted_tokens["access_token"] = raw_input
                    else:
                        pasted_tokens["refresh_token"] = raw_input
                captured_web: dict[str, Any] = dict(pasted_tokens)
                prov = create_provider(
                    provider_id, web_cfg, tokens=pasted_tokens, on_tokens_updated=captured_web.update
                )
                if not pasted_tokens.get("access_token") and pasted_tokens.get("refresh_token"):
                    prov.refresh_oauth()
                tokens = captured_web
                config = web_cfg
                extra_config_patch = {"auth_type": "web"}
            else:
                has_client = bool(str(config.get("client_id") or "").strip())
                has_secret = bool(str(config.get("client_secret") or "").strip())
                looks_like_code = (
                    has_client
                    and (has_secret or provider_id == "onedrive")
                    and "." not in raw_input
                    and len(raw_input) <= 128
                )
                if looks_like_code:
                    captured = {}
                    provider = create_provider(provider_id, config, on_tokens_updated=captured.update)
                    try:
                        tokens = provider.exchange_oauth_code(raw_input, resolved_redirect) or captured
                    except StorageError:
                        probe = self._test_provider_tokens(provider_id, config, {"access_token": raw_input})
                        if probe.get("ok"):
                            tokens = {"access_token": raw_input, "refresh_token": "", "expires_at": 0}
                        else:
                            raise
                else:
                    tokens = {"access_token": raw_input, "refresh_token": "", "expires_at": 0}
        elif existing_tokens.get("access_token"):
            tokens = existing_tokens
        elif sess and sess.get("mode") in ("qrcode", "device_code"):
            polled = self.poll_web_login(state)
            if polled.get("status") == "authorized":
                with self._lock:
                    cur = self._oauth_sessions.get(state)
                    if cur and cur.get("tokens_enc"):
                        tokens = self._box.decrypt_dict(cur["tokens_enc"])
            else:
                raise StorageError(
                    "WEB_LOGIN_PENDING",
                    polled.get("message") or "尚未检测到登录确认，请先完成扫码或设备码登录",
                )
        else:
            raise StorageError(
                "WEB_LOGIN_PENDING",
                "尚未收到网盘登录回调。请先完成扫码/设备码登录，或点击「从本机 Firefox 读取登录态」/ 粘贴授权凭证后再点击「保存登录」。",
            )

        tok_str = str(tokens.get("access_token") or "").strip()
        if not tok_str:
            raise StorageError("WEB_LOGIN_NO_TOKEN", "未获取到有效的 Access Token，请重新登录")

        check = prechecked or self._test_provider_tokens(provider_id, config, tokens)
        if not state:
            state = generate_token(24)
        tokens_enc = self._box.encrypt_dict(tokens)
        if provider_id == "aliyun_drive" and tokens.get("auth_type") == "web":
            extra_config_patch.setdefault("auth_type", "web")
        patch_enc = self._box.encrypt_dict(extra_config_patch) if extra_config_patch else ""
        target_out = None
        with self._lock:
            self._oauth_sessions[state] = {
                "state": state,
                "draft": target_id is None,
                "provider_id": provider_id,
                "target_id": target_id,
                "config_enc": self._box.encrypt_dict(config),
                "redirect_uri": resolved_redirect,
                "mode": sess.get("mode", "authorize") if sess else "authorize",
                "data": sess.get("data", {}) if sess else {},
                "tokens_enc": tokens_enc,
                "config_patch_enc": patch_enc,
                "status": "authorized",
                "check": check,
                "created_at": time.time(),
            }
            if target_id and target_id in self._state["targets"]:
                rec = self._state["targets"][target_id]
                for pk, pv in extra_config_patch.items():
                    rec["config"][pk] = pv
                rec["tokens_enc"] = tokens_enc
                rec["last_check"] = check
                rec["updated_at"] = _iso_now()
                self._save_state_locked()
                target_out = self._public_target(rec)

        return {
            "ok": True,
            "state": state,
            "imported_from": imported_from,
            "has_access_token": True,
            "token_preview": mask_preview(tok_str),
            "expires_at": tokens.get("expires_at"),
            "check": check,
            "target": target_out,
        }

    def complete_oauth_callback(self, state: str, code: str) -> dict[str, Any]:
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(state)
            if not sess:
                raise StorageError("OAUTH_STATE_INVALID", "无效或已过期的授权回调状态")
            target_id = sess.get("target_id")
            redirect_uri = sess.get("redirect_uri", "")
            provider_id = sess.get("provider_id") or ""
            config_enc = sess.get("config_enc") or ""
            if target_id:
                self._oauth_sessions.pop(state, None)
        if target_id:
            return self.exchange_oauth_code(target_id, code, redirect_uri=redirect_uri)

        # Draft web-login session (opened inside Add Target modal before saving target)
        if not str(code or "").strip():
            raise StorageError("OAUTH_CODE_REQUIRED", "回调缺少授权码 (code)")
        config = self._box.decrypt_dict(config_enc) if config_enc else {}
        captured: dict[str, Any] = {}
        provider = create_provider(provider_id, config, on_tokens_updated=captured.update)
        tokens = provider.exchange_oauth_code(code.strip(), redirect_uri) or captured
        check = self._test_provider_tokens(provider_id, config, tokens)
        tok = str(tokens.get("access_token") or "")
        with self._lock:
            if state in self._oauth_sessions:
                self._oauth_sessions[state]["tokens_enc"] = self._box.encrypt_dict(tokens)
                self._oauth_sessions[state]["status"] = "authorized"
                self._oauth_sessions[state]["check"] = check
        return {
            "ok": True,
            "draft": True,
            "state": state,
            "has_access_token": bool(tok),
            "token_preview": mask_preview(tok) if tok else "",
            "expires_at": tokens.get("expires_at"),
            "check": check,
        }

    def disconnect_oauth(self, target_id: str) -> dict[str, Any]:
        with self._lock:
            rec = self._state["targets"].get(target_id)
            if rec is None:
                raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
            rec["tokens_enc"] = ""
            rec["last_check"] = None
            rec["updated_at"] = _iso_now()
            self._save_state_locked()
            return self._public_target(rec)

    # ── Settings & Status ────────────────────────────────────────────────────

    def update_settings(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(payload, dict):
            raise StorageError("REQUEST_INVALID", "请求格式无效")
        with self._lock:
            settings = dict(self._state["settings"])
            if "enabled" in payload:
                if not isinstance(payload["enabled"], bool):
                    raise StorageError("SETTINGS_INVALID", "enabled 必须是布尔值")
                settings["enabled"] = payload["enabled"]
            if "auto_upload" in payload:
                if not isinstance(payload["auto_upload"], bool):
                    raise StorageError("SETTINGS_INVALID", "auto_upload 必须是布尔值")
                settings["auto_upload"] = payload["auto_upload"]
            if "default_target_id" in payload:
                tid = payload["default_target_id"] or None
                if tid is not None and tid not in self._state["targets"]:
                    raise StorageError("TARGET_NOT_FOUND", "指定的默认存储目标不存在")
                settings["default_target_id"] = tid
            if "default_upload_mode" in payload:
                mode = str(payload["default_upload_mode"])
                if mode not in ("preserve_tree", "zip_archive"):
                    raise StorageError("SETTINGS_INVALID", "上传方式仅支持 preserve_tree 或 zip_archive")
                settings["default_upload_mode"] = mode
            if "max_concurrency" in payload:
                mc = int(payload["max_concurrency"])
                if not 1 <= mc <= MAX_CONCURRENCY:
                    raise StorageError("SETTINGS_INVALID", f"并发数必须在 1 到 {MAX_CONCURRENCY} 之间")
                settings["max_concurrency"] = mc
            self._state["settings"] = settings
            self._save_state_locked()
            if not settings["enabled"]:
                for ctrl in self._active.values():
                    ctrl["pause"].set()
            else:
                self._wake.set()
        return self.status()

    def status(self) -> dict[str, Any]:
        with self._lock:
            targets = [self._public_target(rec) for rec in self._state["targets"].values()]
            jobs = self.list_jobs()
            counts = {
                "queued": sum(1 for j in jobs if j["state"] == "queued"),
                "uploading": sum(1 for j in jobs if j["state"] == "uploading"),
                "paused": sum(1 for j in jobs if j["state"] == "paused"),
                "completed": sum(1 for j in jobs if j["state"] == "completed"),
                "failed": sum(1 for j in jobs if j["state"] == "failed"),
            }
            return {
                "settings": copy.deepcopy(self._state["settings"]),
                "targets": targets,
                "jobs": jobs,
                "counts": counts,
                "running": bool(self._dispatcher and self._dispatcher.is_alive()),
            }

    # ── Upload Queue & Job Execution ─────────────────────────────────────────

    def _public_job(self, job: dict[str, Any]) -> dict[str, Any]:
        total = int(job.get("total_bytes") or 0)
        uploaded = int(job.get("uploaded_bytes") or 0)
        if job["state"] == "completed":
            percent = 100
        elif total > 0:
            percent = max(0, min(99 if job["state"] != "completed" else 100, int(uploaded * 100 / total)))
        else:
            percent = 0
        return {
            "id": job["id"],
            "dataset_id": job["dataset_id"],
            "dataset_name": job["dataset_name"],
            "dataset_format": job["dataset_format"],
            "target_id": job["target_id"],
            "target_name": job["target_name"],
            "provider": job["provider"],
            "remote_dir": job["remote_dir"],
            "remote_path": job["remote_path"],
            "upload_mode": job["upload_mode"],
            "state": job["state"],
            "percent": percent,
            "total_files": job["total_files"],
            "completed_files": job["completed_files"],
            "current_file": job.get("current_file", ""),
            "total_bytes": total,
            "uploaded_bytes": uploaded,
            "speed_bps": int(job.get("speed_bps") or 0),
            "error": job.get("error", ""),
            "error_code": job.get("error_code", ""),
            "retryable": bool(job.get("retryable", True)),
            "created_at": job.get("created_at", ""),
            "started_at": job.get("started_at", ""),
            "completed_at": job.get("completed_at", ""),
            "updated_at": job.get("updated_at", ""),
        }

    def list_jobs(self) -> list[dict[str, Any]]:
        with self._lock:
            ordered = sorted(
                self._jobs.values(),
                key=lambda item: item.get("created_at", ""),
                reverse=True,
            )
            return [self._public_job(item) for item in ordered]

    def enqueue(
        self,
        datasets: list[str] | str,
        *,
        target_id: str | None = None,
        remote_dir: str | None = None,
        upload_mode: str | None = None,
    ) -> dict[str, Any]:
        items = [datasets] if isinstance(datasets, str) else list(datasets or [])
        if not items or not all(isinstance(i, str) and i.strip() for i in items):
            raise StorageError("DATASET_REQUIRED", "请至少选择一个本地数据集")
        if len(items) > 200:
            raise StorageError("BATCH_TOO_LARGE", "单次批量入队最多 200 个数据集")

        with self._lock:
            if not self._state["settings"].get("enabled", False):
                raise StorageError("UPLOAD_DISABLED", "上传总开关已关闭，请先开启上传功能", status=409)
            tid = target_id or self._state["settings"].get("default_target_id")
            if not tid or tid not in self._state["targets"]:
                raise StorageError("TARGET_REQUIRED", "请先添加并选择上传目标", status=409)
            target_rec = self._state["targets"][tid]
            target_cfg = target_rec.get("config") or {}
            resolved_dir = normalize_remote_path(
                remote_dir if remote_dir not in (None, "") else str(target_cfg.get("base_path") or "/"),
                leading_slash=True,
            )
            mode = upload_mode or self._state["settings"].get("default_upload_mode", "preserve_tree")
            if mode not in ("preserve_tree", "zip_archive"):
                raise StorageError("UPLOAD_MODE_INVALID", "上传方式无效")

        created: list[dict[str, Any]] = []
        failed: list[dict[str, Any]] = []
        for raw_id in items:
            identifier = raw_id.strip()
            try:
                local_target = resolve_dataset(self.data_directory, identifier)
            except (ValueError, FileNotFoundError) as exc:
                failed.append({"dataset_id": identifier, "error": str(exc)})
                continue
            ds_name, ds_format = _detect_dataset_meta(identifier, local_target)
            file_entries: list[dict[str, Any]] = []
            if mode == "zip_archive" and local_target.is_dir():
                total_bytes = sum(p.stat().st_size for p in dataset_files(local_target))
                remote_path = join_remote_path(resolved_dir, ds_name + ".zip", leading_slash=True)
                file_entries.append(
                    {
                        "relative_path": ds_name + ".zip",
                        "local_path": "",  # created dynamically during upload
                        "size": total_bytes,
                        "done": False,
                        "checkpoint": {},
                        "remote_path": remote_path,
                    }
                )
            elif local_target.is_file():
                fsize = local_target.stat().st_size
                remote_path = join_remote_path(resolved_dir, local_target.name, leading_slash=True)
                file_entries.append(
                    {
                        "relative_path": local_target.name,
                        "local_path": str(local_target),
                        "size": fsize,
                        "done": False,
                        "checkpoint": {},
                        "remote_path": remote_path,
                    }
                )
                sidecar = takeover_file(local_target)
                if sidecar and sidecar.is_file():
                    file_entries.append(
                        {
                            "relative_path": sidecar.name,
                            "local_path": str(sidecar),
                            "size": sidecar.stat().st_size,
                            "done": False,
                            "checkpoint": {},
                            "remote_path": join_remote_path(resolved_dir, sidecar.name, leading_slash=True),
                        }
                    )
                total_bytes = sum(e["size"] for e in file_entries)
            else:
                files = dataset_files(local_target)
                if not files:
                    failed.append({"dataset_id": identifier, "error": "数据集目录为空"})
                    continue
                remote_path = join_remote_path(resolved_dir, ds_name, leading_slash=True)
                for fpath in files:
                    rel = fpath.relative_to(local_target).as_posix()
                    file_entries.append(
                        {
                            "relative_path": rel,
                            "local_path": str(fpath),
                            "size": fpath.stat().st_size,
                            "done": False,
                            "checkpoint": {},
                            "remote_path": join_remote_path(remote_path, rel, leading_slash=True),
                        }
                    )
                total_bytes = sum(e["size"] for e in file_entries)

            now = _iso_now()
            job_id = uuid4().hex[:12]
            job = {
                "id": job_id,
                "dataset_id": identifier,
                "dataset_name": ds_name,
                "dataset_format": ds_format,
                "target_id": tid,
                "target_name": target_rec["name"],
                "provider": target_rec["provider"],
                "remote_dir": resolved_dir,
                "remote_path": remote_path,
                "upload_mode": mode,
                "state": "queued",
                "total_files": len(file_entries),
                "completed_files": 0,
                "current_file": "",
                "total_bytes": total_bytes,
                "uploaded_bytes": 0,
                "speed_bps": 0,
                "files": file_entries,
                "error": "",
                "error_code": "",
                "retryable": True,
                "created_at": now,
                "started_at": "",
                "completed_at": "",
                "updated_at": now,
            }
            with self._lock:
                self._jobs[job_id] = job
                self._prune_terminal_jobs_locked()
                self._save_job_locked(job)
                created.append(self._public_job(job))

        if created:
            self._wake.set()
        return {"ok": not failed, "jobs": created, "failed": failed}

    def enqueue_if_auto(self, identifiers: list[str]) -> list[dict[str, Any]]:
        """Auto-enqueue newly finalized local recordings if auto_upload is active."""
        with self._lock:
            settings = self._state["settings"]
            if not (
                settings.get("enabled", False)
                and settings.get("auto_upload", False)
                and settings.get("default_target_id") in self._state["targets"]
            ):
                return []
            target_id = settings["default_target_id"]
            existing = {
                job["dataset_id"]
                for job in self._jobs.values()
                if job["target_id"] == target_id
                and job["state"] in ("queued", "uploading", "paused", "completed")
            }
        fresh = [ident for ident in identifiers if ident and ident not in existing]
        if not fresh:
            return []
        try:
            res = self.enqueue(fresh, target_id=target_id)
            return res.get("jobs", [])
        except StorageError as exc:
            logger.warning("Auto-upload skipped: %s", exc.message)
            return []

    def pause_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] == "queued":
                job["state"] = "paused"
                job["updated_at"] = _iso_now()
                self._save_job_locked(job)
            elif job["state"] == "uploading":
                ctrl = self._active.get(job_id)
                if ctrl:
                    ctrl["pause"].set()
            return self._public_job(job)

    def resume_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] in ("paused", "failed", "cancelled"):
                job["state"] = "queued"
                job["error"] = ""
                job["error_code"] = ""
                job["updated_at"] = _iso_now()
                self._save_job_locked(job)
                self._wake.set()
            return self._public_job(job)

    def retry_job(self, job_id: str) -> dict[str, Any]:
        return self.resume_job(job_id)

    def cancel_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] in ("queued", "paused", "failed"):
                job["state"] = "cancelled"
                job["speed_bps"] = 0
                job["updated_at"] = _iso_now()
                self._save_job_locked(job)
                self._prune_terminal_jobs_locked()
            elif job["state"] == "uploading":
                ctrl = self._active.get(job_id)
                if ctrl:
                    ctrl["cancel"].set()
            return self._public_job(job)

    def delete_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] in ("queued", "uploading"):
                raise StorageError("JOB_ACTIVE", "请先取消或暂停进行中的任务再删除", status=409)
            del self._jobs[job_id]
            self._delete_job_rows([job_id])
            return {"ok": True, "deleted": job_id}

    def clear_finished_jobs(self) -> dict[str, Any]:
        with self._lock:
            removable = [
                jid
                for jid, job in self._jobs.items()
                if job["state"] in ("completed", "cancelled", "failed")
            ]
            for jid in removable:
                del self._jobs[jid]
            self._delete_job_rows(removable)
            return {"ok": True, "removed": len(removable)}

    # ── Background Dispatcher & Worker ───────────────────────────────────────

    def _dispatch_loop(self) -> None:
        while not self._stop.is_set():
            self._wake.wait(timeout=1.0)
            self._wake.clear()
            if self._stop.is_set():
                break
            with self._lock:
                if not self._state["settings"].get("enabled", False):
                    continue
                max_conc = int(self._state["settings"].get("max_concurrency", 2))
                # Clean finished threads
                done_ids = [
                    jid for jid, ctrl in self._active.items() if not ctrl["thread"].is_alive()
                ]
                for jid in done_ids:
                    self._active.pop(jid, None)
                slots = max(0, max_conc - len(self._active))
                if slots <= 0:
                    continue
                queued = sorted(
                    (j for j in self._jobs.values() if j["state"] == "queued"),
                    key=lambda item: item.get("created_at", ""),
                )
                for job in queued[:slots]:
                    job_id = job["id"]
                    job["state"] = "uploading"
                    if not job.get("started_at"):
                        job["started_at"] = _iso_now()
                    job["error"] = ""
                    job["error_code"] = ""
                    job["updated_at"] = _iso_now()
                    cancel_ev = threading.Event()
                    pause_ev = threading.Event()
                    thread = threading.Thread(
                        target=self._run_job,
                        args=(job_id, cancel_ev, pause_ev),
                        name=f"hc-upload-{job_id[:6]}",
                        daemon=True,
                    )
                    self._active[job_id] = {
                        "cancel": cancel_ev,
                        "pause": pause_ev,
                        "thread": thread,
                    }
                    self._save_job_locked(job)
                    thread.start()

    def _run_job(
        self,
        job_id: str,
        cancel_event: threading.Event,
        pause_event: threading.Event,
    ) -> None:
        temp_archive: Path | None = None
        provider: StorageProvider | None = None
        try:
            with self._lock:
                job = self._jobs.get(job_id)
                if job is None:
                    return
                target_id = job["target_id"]
                upload_mode = job["upload_mode"]
                dataset_id = job["dataset_id"]
                remote_dir = job["remote_dir"]
            provider = self._build_provider(target_id)

            # Prepare archive if zip_archive mode on a directory dataset
            if upload_mode == "zip_archive":
                local_target = resolve_dataset(self.data_directory, dataset_id)
                if local_target.is_dir():
                    temp_archive = archive_dataset(local_target)
                    with self._lock:
                        job = self._jobs[job_id]
                        job["files"][0]["local_path"] = str(temp_archive)
                        job["files"][0]["size"] = temp_archive.stat().st_size
                        job["total_bytes"] = temp_archive.stat().st_size
                        self._save_job_locked(job)

            # Ensure base remote directory exists if supported
            if provider.spec.capabilities.mkdir and remote_dir and remote_dir != "/":
                provider.ensure_dir(remote_dir)

            last_speed_t = time.monotonic()
            last_speed_bytes = 0
            with self._lock:
                done_prefix_bytes = sum(
                    int(f["size"]) for f in self._jobs[job_id]["files"] if f.get("done")
                )
                last_speed_bytes = done_prefix_bytes

            with self._lock:
                file_count = len(self._jobs[job_id]["files"])

            for index in range(file_count):
                if cancel_event.is_set():
                    raise UploadCancelled("上传任务已取消", paused=False)
                if pause_event.is_set():
                    raise UploadCancelled("上传任务已暂停", paused=True)

                with self._lock:
                    job = self._jobs[job_id]
                    entry = job["files"][index]
                    if entry.get("done"):
                        continue
                    local_path = Path(entry["local_path"])
                    remote_file_path = entry["remote_path"]
                    checkpoint = copy.deepcopy(entry.get("checkpoint") or {})
                    job["current_file"] = entry["relative_path"]
                    job["updated_at"] = _iso_now()
                    done_prefix_bytes = sum(
                        int(f["size"]) for f in job["files"] if f.get("done")
                    )

                if not local_path.is_file():
                    raise StorageError(
                        "LOCAL_FILE_MISSING",
                        f"本地文件不存在：{entry['relative_path']}",
                        retryable=False,
                    )

                def save_ckpt(ckpt: dict[str, Any], idx: int = index) -> None:
                    snapshot = None
                    with self._lock:
                        current_job = self._jobs.get(job_id)
                        if current_job is not None:
                            current_job["files"][idx]["checkpoint"] = copy.deepcopy(ckpt)
                            current_job["updated_at"] = _iso_now()
                            snapshot = copy.deepcopy(current_job)
                    if snapshot is not None:
                        self._upsert_job_row(snapshot)

                def on_progress(file_sent: int, _file_total: int) -> None:
                    nonlocal last_speed_t, last_speed_bytes
                    total_sent = done_prefix_bytes + file_sent
                    now_t = time.monotonic()
                    dt = now_t - last_speed_t
                    with self._lock:
                        current_job = self._jobs.get(job_id)
                        if current_job is None:
                            return
                        current_job["uploaded_bytes"] = min(
                            int(current_job["total_bytes"]), total_sent
                        )
                        if dt >= 0.3:
                            delta = max(0, total_sent - last_speed_bytes)
                            current_job["speed_bps"] = int(delta / dt)
                            last_speed_t = now_t
                            last_speed_bytes = total_sent
                        current_job["updated_at"] = _iso_now()

                provider.upload_file(
                    local_path,
                    remote_file_path,
                    progress_cb=on_progress,
                    cancel_event=cancel_event,
                    pause_event=pause_event,
                    checkpoint=checkpoint,
                    save_checkpoint=save_ckpt,
                )

                with self._lock:
                    job = self._jobs[job_id]
                    job["files"][index]["done"] = True
                    job["files"][index]["checkpoint"] = {}
                    job["completed_files"] = sum(1 for f in job["files"] if f.get("done"))
                    job["uploaded_bytes"] = sum(
                        int(f["size"]) for f in job["files"] if f.get("done")
                    )
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)

            with self._lock:
                job = self._jobs[job_id]
                job["state"] = "completed"
                job["uploaded_bytes"] = job["total_bytes"]
                job["completed_files"] = job["total_files"]
                job["current_file"] = ""
                job["speed_bps"] = 0
                job["completed_at"] = _iso_now()
                job["updated_at"] = job["completed_at"]
                self._save_job_locked(job)
                self._prune_terminal_jobs_locked()
            self._emit("storage_job_completed", {"job_id": job_id})

        except UploadCancelled as exc:
            with self._lock:
                job = self._jobs.get(job_id)
                if job is not None:
                    job["state"] = "paused" if exc.paused else "cancelled"
                    job["speed_bps"] = 0
                    job["error"] = exc.message if exc.paused else ""
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)
                    self._prune_terminal_jobs_locked()
        except StorageError as exc:
            logger.warning("Storage upload job %s failed (%s): %s", job_id, exc.code, exc.message)
            with self._lock:
                job = self._jobs.get(job_id)
                if job is not None:
                    job["state"] = "failed"
                    job["speed_bps"] = 0
                    job["error"] = exc.message
                    job["error_code"] = exc.code
                    job["retryable"] = exc.retryable
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)
                    self._prune_terminal_jobs_locked()
        except Exception as exc:
            logger.exception("Unexpected error in storage upload job %s", job_id)
            with self._lock:
                job = self._jobs.get(job_id)
                if job is not None:
                    job["state"] = "failed"
                    job["speed_bps"] = 0
                    job["error"] = f"上传异常：{exc}"
                    job["error_code"] = "UPLOAD_INTERNAL_ERROR"
                    job["retryable"] = True
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)
                    self._prune_terminal_jobs_locked()
        finally:
            if provider is not None and hasattr(provider, "close"):
                try:
                    provider.close()
                except Exception:
                    pass
            if temp_archive is not None:
                try:
                    temp_archive.unlink(missing_ok=True)
                except OSError:
                    pass
            with self._lock:
                self._active.pop(job_id, None)
            self._wake.set()
