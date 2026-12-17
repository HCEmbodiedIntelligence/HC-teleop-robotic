"""Generic multi-provider upload manager: target store, OAuth sessions, resumable job queue.

Domain submodules:
- ``jobs_store``: SQLite WAL job store, legacy JSON migration, and targets.json persistence
- ``auth_flows``: OAuth2, device-code, QR-code, browser cookie, and local Firefox login flows
- ``job_queue``: Resumable multi-file upload job queue and background worker pool
"""
from __future__ import annotations

import copy
import os
from pathlib import Path
import sqlite3
import threading
from typing import Any, Callable
from uuid import uuid4

from .auth_flows import (
    OAUTH_SESSION_TTL_SEC,
    SERVER_OAUTH_ENV,
    WEB_LOGIN_PORTALS,
    StorageAuthFlowsMixin,
    _parse_web_login_input,
    _server_oauth_defaults,
)
from .base import (
    ConnectionResult,
    StorageError,
    StorageProvider,
    normalize_remote_path,
)
from .credentials import SecretBox, mask_preview
from .job_queue import StorageJobQueueMixin, _detect_dataset_meta
from .jobs_store import (
    DEFAULT_MAX_TERMINAL_JOBS,
    DEFAULT_TERMINAL_JOB_TTL_SEC,
    JOBS_DB_SCHEMA_VERSION,
    TERMINAL_JOB_STATES,
    StorageStateAndJobsMixin,
    _iso_now,
    _parse_iso_ts,
)
from .registry import create_provider, get_provider_class, list_provider_specs

MAX_CONCURRENCY = 4


class GenericUploadManager(
    StorageStateAndJobsMixin,
    StorageAuthFlowsMixin,
    StorageJobQueueMixin,
):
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

    def __del__(self) -> None:
        try:
            self._close_jobs_db()
        except Exception:
            pass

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
                    raise StorageError(
                        "SETTINGS_INVALID", "上传方式仅支持 preserve_tree 或 zip_archive"
                    )
                settings["default_upload_mode"] = mode
            if "max_concurrency" in payload:
                mc = int(payload["max_concurrency"])
                if not 1 <= mc <= MAX_CONCURRENCY:
                    raise StorageError(
                        "SETTINGS_INVALID", f"并发数必须在 1 到 {MAX_CONCURRENCY} 之间"
                    )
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


__all__ = [
    "DEFAULT_MAX_TERMINAL_JOBS",
    "DEFAULT_TERMINAL_JOB_TTL_SEC",
    "GenericUploadManager",
    "JOBS_DB_SCHEMA_VERSION",
    "MAX_CONCURRENCY",
    "OAUTH_SESSION_TTL_SEC",
    "SERVER_OAUTH_ENV",
    "TERMINAL_JOB_STATES",
    "WEB_LOGIN_PORTALS",
    "_detect_dataset_meta",
    "_iso_now",
    "_parse_iso_ts",
    "_parse_web_login_input",
    "_server_oauth_defaults",
]
