"""Universal storage & cloud-drive upload package (lazy-loaded)."""
from __future__ import annotations

from importlib import import_module
from typing import Any

_EXPORTS: dict[str, tuple[str, str]] = {
    "register_storage_routes": (".api", "register_storage_routes"),
    "ConnectionResult": (".base", "ConnectionResult"),
    "FieldSpec": (".base", "FieldSpec"),
    "PresetSpec": (".base", "PresetSpec"),
    "ProviderCapabilities": (".base", "ProviderCapabilities"),
    "ProviderSpec": (".base", "ProviderSpec"),
    "RemoteEntry": (".base", "RemoteEntry"),
    "StorageError": (".base", "StorageError"),
    "StorageProvider": (".base", "StorageProvider"),
    "UploadCancelled": (".base", "UploadCancelled"),
    "UploadResult": (".base", "UploadResult"),
    "GenericUploadManager": (".manager", "GenericUploadManager"),
    "create_provider": (".registry", "create_provider"),
    "get_provider_class": (".registry", "get_provider_class"),
    "list_provider_specs": (".registry", "list_provider_specs"),
    "register_provider": (".registry", "register_provider"),
}

__all__ = [
    "ConnectionResult",
    "FieldSpec",
    "GenericUploadManager",
    "PresetSpec",
    "ProviderCapabilities",
    "ProviderSpec",
    "RemoteEntry",
    "StorageError",
    "StorageProvider",
    "UploadCancelled",
    "UploadResult",
    "create_provider",
    "get_provider_class",
    "list_provider_specs",
    "register_provider",
    "register_storage_routes",
]


def __getattr__(name: str) -> Any:
    target = _EXPORTS.get(name)
    if target is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    mod_name, attr_name = target
    mod = import_module(mod_name, __name__)
    val = getattr(mod, attr_name)
    globals()[name] = val
    return val
