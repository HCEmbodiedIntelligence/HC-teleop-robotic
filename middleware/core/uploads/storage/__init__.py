"""Universal storage & cloud-drive upload package."""
from .api import register_storage_routes
from .base import (
    ConnectionResult,
    FieldSpec,
    PresetSpec,
    ProviderCapabilities,
    ProviderSpec,
    RemoteEntry,
    StorageError,
    StorageProvider,
    UploadCancelled,
    UploadResult,
)
from .manager import GenericUploadManager
from .registry import create_provider, get_provider_class, list_provider_specs, register_provider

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
