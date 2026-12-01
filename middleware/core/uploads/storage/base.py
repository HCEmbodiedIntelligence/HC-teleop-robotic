"""Generic storage provider abstraction, metadata schemas, and error types."""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass, field
from pathlib import Path
import threading
from typing import Any, Callable


class StorageError(Exception):
    """Structured error raised by storage providers and the upload manager."""

    def __init__(
        self,
        code: str,
        message: str,
        *,
        status: int = 400,
        retryable: bool = False,
    ) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.status = status
        self.retryable = retryable

    def to_dict(self) -> dict[str, Any]:
        return {
            "code": self.code,
            "error": self.message,
            "reason": self.message,
            "retryable": self.retryable,
        }


class UploadCancelled(StorageError):
    """Raised when an in-flight upload is paused or cancelled."""

    def __init__(self, message: str = "上传已取消", *, paused: bool = False) -> None:
        super().__init__(
            "UPLOAD_PAUSED" if paused else "UPLOAD_CANCELLED",
            message,
            status=409,
            retryable=paused,
        )
        self.paused = paused


@dataclass(frozen=True)
class FieldSpec:
    """Declarative form field for dynamically rendering provider settings in the UI."""

    name: str
    label: str
    type: str = "text"  # text | password | number | boolean | select | textarea
    required: bool = False
    secret: bool = False
    default: Any = ""
    placeholder: str = ""
    help: str = ""
    options: list[dict[str, str]] = field(default_factory=list)
    advanced: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class PresetSpec:
    """One-click vendor template pre-filling provider fields (e.g. OSS/COS/MinIO/AList)."""

    id: str
    name: str
    description: str = ""
    values: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class ProviderCapabilities:
    """Capability matrix declared by each storage provider."""

    multipart: bool = False
    resumable: bool = False
    browse_dirs: bool = True
    mkdir: bool = True
    oauth_authorize: bool = False
    oauth_device_code: bool = False
    oauth_qrcode: bool = False
    quota: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class ProviderSpec:
    """Static metadata describing a storage provider type."""

    id: str
    name: str
    category: str  # object_storage | cloud_drive | protocol | dataset_hub
    description: str
    auth_mode: str  # credentials | oauth2 | token
    capabilities: ProviderCapabilities
    fields: list[FieldSpec]
    presets: list[PresetSpec] = field(default_factory=list)
    oauth_help: str = ""

    @property
    def secret_fields(self) -> set[str]:
        return {item.name for item in self.fields if item.secret}

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "category": self.category,
            "description": self.description,
            "auth_mode": self.auth_mode,
            "capabilities": self.capabilities.to_dict(),
            "fields": [item.to_dict() for item in self.fields],
            "presets": [item.to_dict() for item in self.presets],
            "oauth_help": self.oauth_help,
        }


@dataclass
class ConnectionResult:
    ok: bool
    message: str
    account: str = ""
    quota_used: int | None = None
    quota_total: int | None = None
    extra: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class RemoteEntry:
    name: str
    path: str
    is_dir: bool
    size: int = 0
    modified_at: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class UploadResult:
    remote_path: str
    size: int
    etag: str = ""
    url: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


ProgressCallback = Callable[[int, int], None]
CheckpointSaver = Callable[[dict[str, Any]], None]
TokenSaver = Callable[[dict[str, Any]], None]


def normalize_remote_path(path: str, *, leading_slash: bool = True) -> str:
    """Normalize POSIX-style remote paths and reject directory traversal."""
    raw = str(path or "").replace("\\", "/").strip()
    parts: list[str] = []
    for part in raw.split("/"):
        if not part or part == ".":
            continue
        if part == "..":
            raise StorageError("INVALID_REMOTE_PATH", "远端路径不能包含上级目录跳出（..）")
        parts.append(part)
    joined = "/".join(parts)
    if leading_slash:
        return "/" + joined if joined else "/"
    return joined


def join_remote_path(base: str, *segments: str, leading_slash: bool = True) -> str:
    combined = "/".join(
        [str(base or "").strip("/"), *(str(seg or "").strip("/") for seg in segments if seg)]
    )
    return normalize_remote_path(combined, leading_slash=leading_slash)


class StorageProvider(ABC):
    """Unified interface implemented by every object storage / cloud drive driver."""

    spec: ProviderSpec

    def __init__(
        self,
        config: dict[str, Any],
        tokens: dict[str, Any] | None = None,
        *,
        on_tokens_updated: TokenSaver | None = None,
    ) -> None:
        self.config = dict(config or {})
        self.tokens = dict(tokens or {})
        self._on_tokens_updated = on_tokens_updated

    def _save_tokens(self, tokens: dict[str, Any]) -> None:
        self.tokens = dict(tokens)
        if self._on_tokens_updated is not None:
            self._on_tokens_updated(dict(self.tokens))

    @classmethod
    def validate_config(cls, config: dict[str, Any]) -> dict[str, Any]:
        """Validate and normalize provider configuration against spec fields."""
        if not isinstance(config, dict):
            raise StorageError("CONFIG_INVALID", "存储目标配置格式无效")
        normalized: dict[str, Any] = {}
        for item in cls.spec.fields:
            raw = config.get(item.name)
            if raw is None or raw == "":
                raw = item.default
            if item.type == "boolean":
                if isinstance(raw, bool):
                    val = raw
                elif isinstance(raw, str):
                    val = raw.strip().lower() in ("1", "true", "yes", "on")
                else:
                    val = bool(raw)
            elif item.type == "number":
                if raw == "" or raw is None:
                    val = item.default
                else:
                    try:
                        val = int(raw) if isinstance(item.default, int) else float(raw)
                    except (TypeError, ValueError) as exc:
                        raise StorageError(
                            "CONFIG_INVALID", f"字段「{item.label}」必须是有效数字"
                        ) from exc
            else:
                val = str(raw).strip() if raw is not None else ""
            if item.required and (val == "" or val is None):
                raise StorageError("CONFIG_FIELD_REQUIRED", f"请填写必填项「{item.label}」")
            if item.options and val != "":
                allowed = {opt["value"] for opt in item.options}
                if val not in allowed:
                    raise StorageError(
                        "CONFIG_INVALID", f"字段「{item.label}」取值无效：{val}"
                    )
            normalized[item.name] = val
        return normalized

    @abstractmethod
    def test_connection(self) -> ConnectionResult:
        """Verify credentials/token and reachability of the remote storage."""

    @abstractmethod
    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        """List files and subdirectories at ``remote_path``."""

    @abstractmethod
    def ensure_dir(self, remote_path: str) -> None:
        """Create ``remote_path`` (and missing parents) if it does not exist."""

    @abstractmethod
    def upload_file(
        self,
        local_path: Path,
        remote_path: str,
        *,
        progress_cb: ProgressCallback | None = None,
        cancel_event: threading.Event | None = None,
        pause_event: threading.Event | None = None,
        checkpoint: dict[str, Any] | None = None,
        save_checkpoint: CheckpointSaver | None = None,
    ) -> UploadResult:
        """Stream-upload ``local_path`` to ``remote_path`` with optional resume checkpoint."""

    # Optional OAuth2 / Device-Code / QR-Code login hooks for cloud drives
    def start_oauth(
        self, redirect_uri: str, state: str, *, mode: str = "authorize"
    ) -> dict[str, Any]:
        raise StorageError("OAUTH_UNSUPPORTED", f"{self.spec.name} 不支持 OAuth 登录流程")

    def exchange_oauth_code(self, code: str, redirect_uri: str) -> dict[str, Any]:
        raise StorageError("OAUTH_UNSUPPORTED", f"{self.spec.name} 不支持授权码换取令牌")

    def poll_oauth(self, session_data: dict[str, Any]) -> dict[str, Any]:
        raise StorageError("OAUTH_UNSUPPORTED", f"{self.spec.name} 不支持轮询授权状态")

    def refresh_oauth(self) -> dict[str, Any]:
        raise StorageError("OAUTH_UNSUPPORTED", f"{self.spec.name} 不支持自动刷新令牌")

    def _check_abort(
        self,
        cancel_event: threading.Event | None,
        pause_event: threading.Event | None,
    ) -> None:
        if cancel_event is not None and cancel_event.is_set():
            raise UploadCancelled("上传任务已取消", paused=False)
        if pause_event is not None and pause_event.is_set():
            raise UploadCancelled("上传任务已暂停", paused=True)
