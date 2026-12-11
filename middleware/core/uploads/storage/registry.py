"""Extensible registry mapping provider IDs to StorageProvider classes (lazy built-ins)."""
from __future__ import annotations

from importlib import import_module
from typing import Any

from .base import ProviderSpec, StorageError, StorageProvider, TokenSaver

_BUILTIN_SPECS: dict[str, tuple[str, str]] = {
    "s3": (".providers.s3", "S3Provider"),
    "baidu_pan": (".providers.baidu_pan", "BaiduPanProvider"),
    "aliyun_drive": (".providers.aliyun_drive", "AliyunDriveProvider"),
    "onedrive": (".providers.onedrive", "OneDriveProvider"),
    "webdav": (".providers.webdav", "WebDavProvider"),
    "sftp": (".providers.sftp", "SftpProvider"),
    "huggingface": (".providers.huggingface", "HuggingFaceProvider"),
}

_PROVIDERS: dict[str, type[StorageProvider]] = {}


def register_provider(provider_cls: type[StorageProvider]) -> type[StorageProvider]:
    """Register a custom or built-in StorageProvider implementation."""
    spec = getattr(provider_cls, "spec", None)
    if not isinstance(spec, ProviderSpec) or not spec.id:
        raise ValueError("provider_cls must declare a valid ProviderSpec")
    _PROVIDERS[spec.id] = provider_cls
    return provider_cls


def get_provider_class(provider_id: str) -> type[StorageProvider]:
    pid = str(provider_id or "").strip()
    cls = _PROVIDERS.get(pid)
    if cls is not None:
        return cls
    target = _BUILTIN_SPECS.get(pid)
    if target is not None:
        mod_name, cls_name = target
        mod = import_module(mod_name, __package__)
        cls = getattr(mod, cls_name)
        _PROVIDERS[pid] = cls
        return cls
    raise StorageError("PROVIDER_UNKNOWN", f"不支持的存储类型：{provider_id}")


def list_provider_specs() -> list[dict[str, Any]]:
    ordered: list[type[StorageProvider]] = []
    seen: set[str] = set()
    for pid in _BUILTIN_SPECS:
        ordered.append(get_provider_class(pid))
        seen.add(pid)
    for pid, cls in _PROVIDERS.items():
        if pid not in seen:
            ordered.append(cls)
    return [cls.spec.to_dict() for cls in ordered]


def create_provider(
    provider_id: str,
    config: dict[str, Any],
    tokens: dict[str, Any] | None = None,
    *,
    on_tokens_updated: TokenSaver | None = None,
) -> StorageProvider:
    cls = get_provider_class(provider_id)
    validated = cls.validate_config(config)
    return cls(validated, tokens=tokens, on_tokens_updated=on_tokens_updated)
