"""Extensible registry mapping provider IDs to StorageProvider classes."""
from __future__ import annotations

from typing import Any

from .base import ProviderSpec, StorageError, StorageProvider, TokenSaver
from .providers import BUILTIN_PROVIDERS

_PROVIDERS: dict[str, type[StorageProvider]] = {}


def register_provider(provider_cls: type[StorageProvider]) -> type[StorageProvider]:
    """Register a custom or built-in StorageProvider implementation."""
    spec = getattr(provider_cls, "spec", None)
    if not isinstance(spec, ProviderSpec) or not spec.id:
        raise ValueError("provider_cls must declare a valid ProviderSpec")
    _PROVIDERS[spec.id] = provider_cls
    return provider_cls


for _cls in BUILTIN_PROVIDERS:
    register_provider(_cls)


def get_provider_class(provider_id: str) -> type[StorageProvider]:
    cls = _PROVIDERS.get(str(provider_id or "").strip())
    if cls is None:
        raise StorageError("PROVIDER_UNKNOWN", f"不支持的存储类型：{provider_id}")
    return cls


def list_provider_specs() -> list[dict[str, Any]]:
    return [cls.spec.to_dict() for cls in _PROVIDERS.values()]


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
