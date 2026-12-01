"""Universal WebDAV provider (Nutstore, OpenList/AList, Synology/fnOS NAS, Nextcloud/ownCloud)."""
from __future__ import annotations

from pathlib import Path
import threading
from typing import Any, Iterator
from urllib.parse import quote, unquote, urlsplit
import xml.etree.ElementTree as ET

import requests
from requests.auth import HTTPBasicAuth, HTTPDigestAuth

from ..base import (
    CheckpointSaver,
    ConnectionResult,
    FieldSpec,
    PresetSpec,
    ProgressCallback,
    ProviderCapabilities,
    ProviderSpec,
    RemoteEntry,
    StorageError,
    StorageProvider,
    UploadResult,
    normalize_remote_path,
)


def _strip_ns(tag: str) -> str:
    return tag.rsplit("}", 1)[-1] if "}" in tag else tag


class _StreamingFileReader:
    """Iterable file reader with chunked progress reporting and abort checks."""

    def __init__(
        self,
        path: Path,
        *,
        total_size: int,
        chunk_size: int = 512 * 1024,
        progress_cb: ProgressCallback | None = None,
        check_abort=None,
    ) -> None:
        self._path = path
        self._total_size = total_size
        self._chunk_size = chunk_size
        self._progress_cb = progress_cb
        self._check_abort = check_abort

    def __len__(self) -> int:
        return self._total_size

    def __iter__(self) -> Iterator[bytes]:
        sent = 0
        with self._path.open("rb") as handle:
            while True:
                if self._check_abort is not None:
                    self._check_abort()
                chunk = handle.read(self._chunk_size)
                if not chunk:
                    break
                sent += len(chunk)
                if self._progress_cb is not None:
                    self._progress_cb(sent, self._total_size)
                yield chunk


class WebDavProvider(StorageProvider):
    """RFC 4918 WebDAV provider supporting Nutstore, NAS, Nextcloud, and OpenList/AList."""

    spec = ProviderSpec(
        id="webdav",
        name="WebDAV / 聚合网盘",
        category="protocol",
        description="支持坚果云、Nextcloud、群晖/飞牛/威联通 NAS，以及通过 OpenList / AList WebDAV 挂载的夸克、115、天翼、百度、阿里云盘等。",
        auth_mode="credentials",
        capabilities=ProviderCapabilities(
            multipart=False,
            resumable=False,
            browse_dirs=True,
            mkdir=True,
            quota=True,
        ),
        presets=[
            PresetSpec(
                id="openlist_alist",
                name="OpenList / AList 聚合网盘",
                description="通过本地或局域网 OpenList/AList WebDAV 统一上传至夸克、115、天翼、阿里、百度等网盘",
                values={
                    "endpoint": "http://127.0.0.1:5244/dav",
                    "auth_type": "basic",
                    "base_path": "/",
                },
            ),
            PresetSpec(
                id="nutstore",
                name="坚果云 WebDAV",
                description="在坚果云网页端「安全选项 → 第三方应用管理」生成应用密码",
                values={
                    "endpoint": "https://dav.jianguoyun.com/dav",
                    "auth_type": "basic",
                    "base_path": "/teleop_datasets",
                },
            ),
            PresetSpec(
                id="synology_nas",
                name="群晖 / 飞牛 / 威联通 NAS",
                description="局域网 NAS 开启 WebDAV Server（常用端口 5005 / 5006）",
                values={
                    "endpoint": "http://192.168.1.100:5005",
                    "auth_type": "basic",
                    "base_path": "/teleop_datasets",
                    "verify_ssl": False,
                },
            ),
            PresetSpec(
                id="nextcloud",
                name="Nextcloud / ownCloud",
                description="https://cloud.example.com/remote.php/dav/files/<用户名>",
                values={
                    "endpoint": "https://cloud.example.com/remote.php/dav/files/username",
                    "auth_type": "basic",
                    "base_path": "/teleop_datasets",
                },
            ),
        ],
        fields=[
            FieldSpec(
                name="endpoint",
                label="WebDAV 服务地址",
                type="text",
                required=True,
                placeholder="https://dav.jianguoyun.com/dav 或 http://127.0.0.1:5244/dav",
            ),
            FieldSpec(
                name="username",
                label="用户名 / 账号",
                type="text",
                required=False,
                placeholder="邮箱或 WebDAV 用户名（匿名可留空）",
            ),
            FieldSpec(
                name="password",
                label="密码 / 应用专用密码",
                type="password",
                required=False,
                secret=True,
                placeholder="本地加密保存，不会明文回显",
            ),
            FieldSpec(
                name="base_path",
                label="默认上传目录",
                type="text",
                default="/teleop_datasets",
                placeholder="/teleop_datasets",
            ),
            FieldSpec(
                name="auth_type",
                label="认证方式",
                type="select",
                default="basic",
                options=[
                    {"value": "basic", "label": "Basic 认证（默认）"},
                    {"value": "digest", "label": "Digest 摘要认证"},
                    {"value": "bearer", "label": "Bearer Token（填在密码栏）"},
                ],
                advanced=True,
            ),
            FieldSpec(
                name="verify_ssl",
                label="校验证书 (Verify TLS)",
                type="boolean",
                default=True,
                help="内网自签名 HTTPS NAS 可取消勾选",
                advanced=True,
            ),
        ],
    )

    def _session(self) -> requests.Session:
        session = requests.Session()
        session.verify = bool(self.config.get("verify_ssl", True))
        auth_type = str(self.config.get("auth_type") or "basic")
        username = str(self.config.get("username") or "")
        password = str(self.config.get("password") or "")
        if auth_type == "bearer" and password:
            session.headers["Authorization"] = f"Bearer {password}"
        elif auth_type == "digest" and username:
            session.auth = HTTPDigestAuth(username, password)
        elif username or password:
            session.auth = HTTPBasicAuth(username, password)
        return session

    def _url_for(self, remote_path: str = "/", *, trailing_slash: bool = False) -> str:
        endpoint = str(self.config["endpoint"]).strip().rstrip("/")
        parsed = urlsplit(endpoint)
        if parsed.scheme not in ("http", "https") or not parsed.netloc:
            raise StorageError("ENDPOINT_INVALID", "WebDAV 地址必须以 http:// 或 https:// 开头")
        clean = normalize_remote_path(remote_path, leading_slash=False)
        encoded = quote(clean, safe="/-_.~")
        url = f"{endpoint}/{encoded}" if encoded else endpoint + "/"
        if trailing_slash and not url.endswith("/"):
            url += "/"
        return url

    def _endpoint_path_prefix(self) -> str:
        return urlsplit(str(self.config["endpoint"]).strip().rstrip("/")).path.rstrip("/")

    def _parse_propfind(self, content: bytes, requested_path: str) -> tuple[list[RemoteEntry], int | None, int | None]:
        entries: list[RemoteEntry] = []
        quota_used: int | None = None
        quota_avail: int | None = None
        if not content:
            return entries, quota_used, quota_avail
        try:
            root = ET.fromstring(content)
        except ET.ParseError:
            return entries, quota_used, quota_avail

        endpoint_prefix = self._endpoint_path_prefix()
        req_clean = normalize_remote_path(requested_path, leading_slash=True).rstrip("/") or "/"

        for resp in root.iter():
            if _strip_ns(resp.tag) != "response":
                continue
            href = ""
            is_dir = False
            size = 0
            modified = ""
            for child in resp.iter():
                tag = _strip_ns(child.tag)
                if tag == "href" and not href and child.text:
                    href = child.text.strip()
                elif tag == "collection":
                    is_dir = True
                elif tag == "getcontentlength" and child.text:
                    try:
                        size = int(child.text.strip())
                    except ValueError:
                        pass
                elif tag == "getlastmodified" and child.text:
                    modified = child.text.strip()
                elif tag == "quota-used-bytes" and child.text:
                    try:
                        quota_used = int(child.text.strip())
                    except ValueError:
                        pass
                elif tag == "quota-available-bytes" and child.text:
                    try:
                        quota_avail = int(child.text.strip())
                    except ValueError:
                        pass
            if not href:
                continue
            href_path = unquote(urlsplit(href).path)
            if endpoint_prefix and href_path.startswith(endpoint_prefix):
                rel = href_path[len(endpoint_prefix) :]
            else:
                rel = href_path
            rel_norm = normalize_remote_path(rel, leading_slash=True).rstrip("/") or "/"
            if rel_norm == req_clean:
                continue
            name = rel_norm.rsplit("/", 1)[-1]
            if not name:
                continue
            entries.append(
                RemoteEntry(
                    name=name,
                    path=rel_norm,
                    is_dir=is_dir or href.endswith("/"),
                    size=0 if is_dir else size,
                    modified_at=modified,
                )
            )
        entries.sort(key=lambda item: (not item.is_dir, item.name.lower()))
        quota_total = (
            quota_used + quota_avail
            if quota_used is not None and quota_avail is not None and quota_avail >= 0
            else None
        )
        return entries, quota_used, quota_total

    def test_connection(self) -> ConnectionResult:
        url = self._url_for("/", trailing_slash=True)
        with self._session() as session:
            try:
                resp = session.request(
                    "PROPFIND",
                    url,
                    headers={"Depth": "0", "Content-Type": "application/xml; charset=utf-8"},
                    data=(
                        '<?xml version="1.0" encoding="utf-8"?>'
                        '<d:propfind xmlns:d="DAV:"><d:prop>'
                        "<d:resourcetype/><d:quota-used-bytes/><d:quota-available-bytes/>"
                        "</d:prop></d:propfind>"
                    ).encode("utf-8"),
                    timeout=20,
                )
            except requests.RequestException as exc:
                raise StorageError(
                    "WEBDAV_NETWORK_ERROR", f"连接 WebDAV 服务失败：{exc}", retryable=True
                ) from exc
            if resp.status_code in (401, 403):
                raise StorageError("WEBDAV_AUTH_FAILED", f"WebDAV 认证失败（HTTP {resp.status_code}）")
            if resp.status_code >= 400:
                raise StorageError(
                    f"WEBDAV_HTTP_{resp.status_code}",
                    f"WebDAV 连接失败（HTTP {resp.status_code}）",
                    retryable=resp.status_code >= 500,
                )
            _, quota_used, quota_total = self._parse_propfind(resp.content, "/")
        user = str(self.config.get("username") or "匿名")
        return ConnectionResult(
            ok=True,
            account=f"{user} @ {urlsplit(self.config['endpoint']).netloc}",
            quota_used=quota_used,
            quota_total=quota_total,
            message="WebDAV 连接成功",
        )

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        clean = normalize_remote_path(remote_path, leading_slash=True)
        url = self._url_for(clean, trailing_slash=True)
        with self._session() as session:
            try:
                resp = session.request(
                    "PROPFIND",
                    url,
                    headers={"Depth": "1", "Content-Type": "application/xml; charset=utf-8"},
                    data=(
                        '<?xml version="1.0" encoding="utf-8"?>'
                        '<d:propfind xmlns:d="DAV:"><d:prop>'
                        "<d:resourcetype/><d:getcontentlength/><d:getlastmodified/>"
                        "</d:prop></d:propfind>"
                    ).encode("utf-8"),
                    timeout=30,
                )
            except requests.RequestException as exc:
                raise StorageError(
                    "WEBDAV_NETWORK_ERROR", f"读取 WebDAV 目录失败：{exc}", retryable=True
                ) from exc
            if resp.status_code == 404:
                return []
            if resp.status_code >= 400:
                raise StorageError(
                    f"WEBDAV_HTTP_{resp.status_code}",
                    f"读取 WebDAV 目录失败（HTTP {resp.status_code}）",
                    retryable=resp.status_code >= 500,
                )
            entries, _, _ = self._parse_propfind(resp.content, clean)
            return entries

    def ensure_dir(self, remote_path: str) -> None:
        clean = normalize_remote_path(remote_path, leading_slash=False)
        if not clean:
            return
        parts = clean.split("/")
        current = ""
        with self._session() as session:
            for part in parts:
                current = f"{current}/{part}" if current else part
                url = self._url_for(current, trailing_slash=True)
                try:
                    resp = session.request("MKCOL", url, timeout=20)
                except requests.RequestException as exc:
                    raise StorageError(
                        "WEBDAV_NETWORK_ERROR", f"创建 WebDAV 目录失败：{exc}", retryable=True
                    ) from exc
                # 201 Created, 405 Method Not Allowed (already exists), 301/302/409 (exists on some servers)
                if resp.status_code in (200, 201, 204, 301, 302, 405):
                    continue
                if resp.status_code == 409:
                    # Verify whether directory actually exists
                    check = session.request("PROPFIND", url, headers={"Depth": "0"}, timeout=15)
                    if check.status_code in (200, 207):
                        continue
                raise StorageError(
                    f"WEBDAV_MKCOL_{resp.status_code}",
                    f"创建 WebDAV 目录 /{current} 失败（HTTP {resp.status_code}）",
                    retryable=resp.status_code >= 500,
                )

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
        self._check_abort(cancel_event, pause_event)
        clean = normalize_remote_path(remote_path, leading_slash=True)
        parent = clean.rsplit("/", 1)[0]
        if parent and parent != "/":
            self.ensure_dir(parent)
        total_size = local_path.stat().st_size
        url = self._url_for(clean, trailing_slash=False)
        reader = _StreamingFileReader(
            local_path,
            total_size=total_size,
            progress_cb=progress_cb,
            check_abort=lambda: self._check_abort(cancel_event, pause_event),
        )
        with self._session() as session:
            try:
                resp = session.put(
                    url,
                    data=reader if total_size > 0 else b"",
                    headers={
                        "Content-Type": "application/octet-stream",
                        "Content-Length": str(total_size),
                    },
                    timeout=(20, 7200),
                )
            except requests.RequestException as exc:
                raise StorageError(
                    "WEBDAV_UPLOAD_FAILED", f"WebDAV 上传失败：{exc}", retryable=True
                ) from exc
            if resp.status_code >= 400:
                raise StorageError(
                    f"WEBDAV_HTTP_{resp.status_code}",
                    f"WebDAV 上传失败（HTTP {resp.status_code}）",
                    retryable=resp.status_code in (408, 429) or resp.status_code >= 500,
                )
        if progress_cb:
            progress_cb(total_size, total_size)
        return UploadResult(
            remote_path=clean,
            size=total_size,
            etag=resp.headers.get("ETag", "").strip('"'),
            url=url,
        )
