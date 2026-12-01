"""Built-in storage and cloud-drive providers."""
from .aliyun_drive import AliyunDriveProvider
from .baidu_pan import BaiduPanProvider
from .huggingface import HuggingFaceProvider
from .onedrive import OneDriveProvider
from .s3 import S3Provider
from .sftp import SftpProvider
from .webdav import WebDavProvider

BUILTIN_PROVIDERS = (
    S3Provider,
    BaiduPanProvider,
    AliyunDriveProvider,
    OneDriveProvider,
    WebDavProvider,
    SftpProvider,
    HuggingFaceProvider,
)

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
