"""Built-in storage and cloud-drive providers (lazy-loaded)."""
from __future__ import annotations

from importlib import import_module
from typing import Any

_PROVIDER_IMPORTS: dict[str, str] = {
    "S3Provider": ".s3",
    "BaiduPanProvider": ".baidu_pan",
    "AliyunDriveProvider": ".aliyun_drive",
    "OneDriveProvider": ".onedrive",
    "WebDavProvider": ".webdav",
    "SftpProvider": ".sftp",
    "HuggingFaceProvider": ".huggingface",
}

__all__ = [
    "AliyunDriveProvider",
    "BUILTIN_PROVIDERS",
    "BaiduPanProvider",
    "HuggingFaceProvider",
    "OneDriveProvider",
    "S3Provider",
    "SftpProvider",
    "WebDavProvider",
]


def __getattr__(name: str) -> Any:
    if name == "BUILTIN_PROVIDERS":
        providers = tuple(__getattr__(cls_name) for cls_name in _PROVIDER_IMPORTS)
        globals()["BUILTIN_PROVIDERS"] = providers
        return providers
    mod_name = _PROVIDER_IMPORTS.get(name)
    if mod_name is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    mod = import_module(mod_name, __name__)
    cls = getattr(mod, name)
    globals()[name] = cls
    return cls
