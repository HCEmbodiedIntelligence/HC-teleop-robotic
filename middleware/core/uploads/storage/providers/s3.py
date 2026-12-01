"""Native pure-Python S3-compatible object storage provider (AWS SigV4 + Multipart Resumable).

Supports AWS S3, Aliyun OSS, Tencent COS, Huawei OBS, MinIO, Cloudflare R2, Qiniu Kodo,
and any S3-compatible endpoint without requiring external SDK dependencies.
"""
from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import hmac
from pathlib import Path
import threading
from typing import Any
from urllib.parse import quote, urlencode, urlsplit
import xml.etree.ElementTree as ET

import requests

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
    join_remote_path,
    normalize_remote_path,
)

EMPTY_SHA256 = hashlib.sha256(b"").hexdigest()
DEFAULT_PART_SIZE_MB = 8
MIN_PART_SIZE_BYTES = 5 * 1024 * 1024


def _hmac_sha256(key: bytes, msg: str) -> bytes:
    return hmac.new(key, msg.encode("utf-8"), hashlib.sha256).digest()


def _sign_v4(
    *,
    method: str,
    url: str,
    region: str,
    access_key: str,
    secret_key: str,
    session_token: str = "",
    headers: dict[str, str] | None = None,
    payload_sha256: str = EMPTY_SHA256,
    now: datetime | None = None,
) -> dict[str, str]:
    """Compute AWS Signature Version 4 headers for an HTTP request."""
    dt = now or datetime.now(timezone.utc)
    amz_date = dt.strftime("%Y%m%dT%H%M%SZ")
    date_stamp = dt.strftime("%Y%m%d")

    parsed = urlsplit(url)
    host = parsed.netloc
    canonical_uri = quote(parsed.path or "/", safe="/~-._")

    query_pairs: list[tuple[str, str]] = []
    if parsed.query:
        for raw_pair in parsed.query.split("&"):
            if not raw_pair:
                continue
            if "=" in raw_pair:
                k, v = raw_pair.split("=", 1)
            else:
                k, v = raw_pair, ""
            query_pairs.append((k, v))
    query_pairs.sort()
    canonical_querystring = "&".join(f"{k}={v}" for k, v in query_pairs)

    req_headers: dict[str, str] = {
        "host": host,
        "x-amz-content-sha256": payload_sha256,
        "x-amz-date": amz_date,
    }
    if session_token:
        req_headers["x-amz-security-token"] = session_token
    if headers:
        for k, v in headers.items():
            req_headers[k.lower().strip()] = str(v).strip()

    sorted_keys = sorted(req_headers.keys())
    canonical_headers = "".join(f"{k}:{req_headers[k]}\n" for k in sorted_keys)
    signed_headers = ";".join(sorted_keys)

    canonical_request = "\n".join(
        [
            method.upper(),
            canonical_uri,
            canonical_querystring,
            canonical_headers,
            signed_headers,
            payload_sha256,
        ]
    )
    credential_scope = f"{date_stamp}/{region}/s3/aws4_request"
    string_to_sign = "\n".join(
        [
            "AWS4-HMAC-SHA256",
            amz_date,
            credential_scope,
            hashlib.sha256(canonical_request.encode("utf-8")).hexdigest(),
        ]
    )

    k_date = _hmac_sha256(("AWS4" + secret_key).encode("utf-8"), date_stamp)
    k_region = _hmac_sha256(k_date, region)
    k_service = _hmac_sha256(k_region, "s3")
    k_signing = _hmac_sha256(k_service, "aws4_request")
    signature = hmac.new(k_signing, string_to_sign.encode("utf-8"), hashlib.sha256).hexdigest()

    out_headers = dict(headers or {})
    out_headers["X-Amz-Date"] = amz_date
    out_headers["X-Amz-Content-SHA256"] = payload_sha256
    if session_token:
        out_headers["X-Amz-Security-Token"] = session_token
    out_headers["Authorization"] = (
        f"AWS4-HMAC-SHA256 Credential={access_key}/{credential_scope}, "
        f"SignedHeaders={signed_headers}, Signature={signature}"
    )
    return out_headers


def _strip_ns(tag: str) -> str:
    return tag.rsplit("}", 1)[-1] if "}" in tag else tag


def _xml_text(element: ET.Element | None, child: str) -> str:
    if element is None:
        return ""
    for node in element:
        if _strip_ns(node.tag) == child and node.text:
            return node.text.strip()
    return ""


def _parse_s3_error(response: requests.Response) -> str:
    code = ""
    msg = ""
    try:
        root = ET.fromstring(response.content)
        code = _xml_text(root, "Code")
        msg = _xml_text(root, "Message")
    except ET.ParseError:
        pass
    if code or msg:
        return f"HTTP {response.status_code} ({code}: {msg})".strip()
    return f"HTTP {response.status_code}: {(response.text or '')[:200]}"


class S3Provider(StorageProvider):
    """Generic S3-compatible Object Storage provider."""

    spec = ProviderSpec(
        id="s3",
        name="S3 兼容对象存储",
        category="object_storage",
        description="原生 AWS SigV4 分片与断点续传，兼容 AWS S3、阿里云 OSS、腾讯云 COS、华为云 OBS、MinIO、Cloudflare R2 等。",
        auth_mode="credentials",
        capabilities=ProviderCapabilities(
            multipart=True,
            resumable=True,
            browse_dirs=True,
            mkdir=True,
            quota=False,
        ),
        presets=[
            PresetSpec(
                id="aliyun_oss",
                name="阿里云 OSS",
                description="S3 兼容接入点（如 https://oss-cn-hangzhou.aliyuncs.com）",
                values={
                    "endpoint": "https://oss-cn-hangzhou.aliyuncs.com",
                    "region": "oss-cn-hangzhou",
                    "force_path_style": False,
                },
            ),
            PresetSpec(
                id="tencent_cos",
                name="腾讯云 COS",
                description="S3 兼容接入点（如 https://cos.ap-shanghai.myqcloud.com）",
                values={
                    "endpoint": "https://cos.ap-shanghai.myqcloud.com",
                    "region": "ap-shanghai",
                    "force_path_style": False,
                },
            ),
            PresetSpec(
                id="huawei_obs",
                name="华为云 OBS",
                description="S3 兼容接入点（如 https://obs.cn-east-3.myhuaweicloud.com）",
                values={
                    "endpoint": "https://obs.cn-east-3.myhuaweicloud.com",
                    "region": "cn-east-3",
                    "force_path_style": False,
                },
            ),
            PresetSpec(
                id="minio",
                name="MinIO / 自建对象存储",
                description="内网或私有化部署 MinIO（默认 Path-Style）",
                values={
                    "endpoint": "http://127.0.0.1:9000",
                    "region": "us-east-1",
                    "force_path_style": True,
                },
            ),
            PresetSpec(
                id="cloudflare_r2",
                name="Cloudflare R2",
                description="https://<account_id>.r2.cloudflarestorage.com",
                values={
                    "endpoint": "https://<account_id>.r2.cloudflarestorage.com",
                    "region": "auto",
                    "force_path_style": True,
                },
            ),
            PresetSpec(
                id="aws_s3",
                name="AWS S3",
                description="Amazon Simple Storage Service",
                values={
                    "endpoint": "https://s3.us-east-1.amazonaws.com",
                    "region": "us-east-1",
                    "force_path_style": False,
                },
            ),
        ],
        fields=[
            FieldSpec(
                name="endpoint",
                label="Endpoint 地址",
                type="text",
                required=True,
                placeholder="https://oss-cn-hangzhou.aliyuncs.com 或 http://192.168.1.10:9000",
                help="对象存储服务的 HTTP(S) 接入地址，不含 Bucket 名称",
            ),
            FieldSpec(
                name="bucket",
                label="存储桶 (Bucket)",
                type="text",
                required=True,
                placeholder="robot-datasets",
            ),
            FieldSpec(
                name="region",
                label="区域 (Region)",
                type="text",
                required=True,
                default="us-east-1",
                placeholder="us-east-1 / oss-cn-hangzhou / ap-shanghai",
            ),
            FieldSpec(
                name="access_key_id",
                label="Access Key ID",
                type="text",
                required=True,
                placeholder="AKIA...",
            ),
            FieldSpec(
                name="secret_access_key",
                label="Secret Access Key",
                type="password",
                required=True,
                secret=True,
                placeholder="本地加密保存，不会明文回显",
            ),
            FieldSpec(
                name="base_path",
                label="默认上传前缀路径",
                type="text",
                default="teleop_datasets",
                placeholder="teleop_datasets/x1l",
                help="Bucket 内的子目录前缀（留空则直接传到桶根目录）",
            ),
            FieldSpec(
                name="force_path_style",
                label="使用 Path-Style 寻址",
                type="boolean",
                default=False,
                help="MinIO、Cloudflare R2 或 IP 地址访问时建议勾选；阿里云 OSS/腾讯云 COS 一般不勾选",
                advanced=True,
            ),
            FieldSpec(
                name="session_token",
                label="临时安全令牌 (STS Session Token)",
                type="password",
                secret=True,
                default="",
                help="可选，使用 STS 临时凭据时填写",
                advanced=True,
            ),
            FieldSpec(
                name="part_size_mb",
                label="分片大小 (MB)",
                type="number",
                default=DEFAULT_PART_SIZE_MB,
                help="大文件分片上传每片大小，最小 5 MB，默认 8 MB",
                advanced=True,
            ),
            FieldSpec(
                name="verify_ssl",
                label="校验证书 (Verify TLS)",
                type="boolean",
                default=True,
                help="自签名证书的内网对象存储可取消勾选",
                advanced=True,
            ),
        ],
    )

    def _session(self) -> requests.Session:
        session = requests.Session()
        session.verify = bool(self.config.get("verify_ssl", True))
        return session

    def _endpoint_parts(self) -> tuple[str, str, str]:
        endpoint = str(self.config["endpoint"]).strip().rstrip("/")
        parsed = urlsplit(endpoint)
        if parsed.scheme not in ("http", "https") or not parsed.netloc:
            raise StorageError("ENDPOINT_INVALID", "Endpoint 必须以 http:// 或 https:// 开头")
        return parsed.scheme, parsed.netloc, parsed.path.rstrip("/")

    def _object_url(self, key: str = "", query: dict[str, str] | None = None) -> str:
        scheme, netloc, base_uri = self._endpoint_parts()
        bucket = str(self.config["bucket"]).strip()
        clean_key = key.lstrip("/")
        encoded_key = quote(clean_key, safe="/-_.~")
        force_path = bool(self.config.get("force_path_style", False))

        # IP hostnames cannot use virtual-hosted style bucket.ip:port
        host_only = netloc.split(":", 1)[0]
        if host_only.replace(".", "").isdigit() or host_only in ("localhost", "[::1]"):
            force_path = True

        if force_path:
            path = f"{base_uri}/{quote(bucket, safe='')}"
            if encoded_key:
                path = f"{path}/{encoded_key}"
            url = f"{scheme}://{netloc}{path}"
        else:
            path = f"{base_uri}/{encoded_key}" if encoded_key else f"{base_uri}/"
            url = f"{scheme}://{bucket}.{netloc}{path}"

        if query:
            # S3 expects query parameters sorted and RFC3986 encoded
            encoded_q = "&".join(
                f"{quote(str(k), safe='-_.~')}={quote(str(v), safe='-_.~')}"
                if v != ""
                else quote(str(k), safe="-_.~")
                for k, v in sorted(query.items())
            )
            url = f"{url}?{encoded_q}"
        return url

    def _request(
        self,
        session: requests.Session,
        method: str,
        key: str = "",
        *,
        query: dict[str, str] | None = None,
        data: bytes = b"",
        headers: dict[str, str] | None = None,
        timeout: int = 60,
    ) -> requests.Response:
        url = self._object_url(key, query=query)
        payload_hash = hashlib.sha256(data).hexdigest() if data else EMPTY_SHA256
        signed = _sign_v4(
            method=method,
            url=url,
            region=str(self.config.get("region") or "us-east-1"),
            access_key=str(self.config["access_key_id"]),
            secret_key=str(self.config["secret_access_key"]),
            session_token=str(self.config.get("session_token") or ""),
            headers=headers,
            payload_sha256=payload_hash,
        )
        try:
            response = session.request(
                method=method,
                url=url,
                headers=signed,
                data=data if data else None,
                timeout=timeout,
            )
        except requests.RequestException as exc:
            raise StorageError(
                "S3_NETWORK_ERROR", f"连接对象存储失败：{exc}", retryable=True
            ) from exc
        if response.status_code >= 400:
            retryable = response.status_code in (408, 429) or response.status_code >= 500
            raise StorageError(
                f"S3_HTTP_{response.status_code}",
                f"对象存储请求失败：{_parse_s3_error(response)}",
                retryable=retryable,
            )
        return response

    def test_connection(self) -> ConnectionResult:
        with self._session() as session:
            self._request(
                session,
                "GET",
                "",
                query={"list-type": "2", "max-keys": "1"},
                timeout=20,
            )
        bucket = self.config["bucket"]
        region = self.config.get("region") or "us-east-1"
        return ConnectionResult(
            ok=True,
            account=f"s3://{bucket} ({region})",
            message=f"连接成功，可读写存储桶 {bucket}",
        )

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        clean = normalize_remote_path(remote_path, leading_slash=False)
        prefix = f"{clean}/" if clean else ""
        with self._session() as session:
            response = self._request(
                session,
                "GET",
                "",
                query={"list-type": "2", "delimiter": "/", "prefix": prefix, "max-keys": "500"},
                timeout=30,
            )
        entries: list[RemoteEntry] = []
        try:
            root = ET.fromstring(response.content)
        except ET.ParseError as exc:
            raise StorageError("S3_PARSE_ERROR", f"解析对象存储目录列表失败：{exc}") from exc

        for node in root:
            tag = _strip_ns(node.tag)
            if tag == "CommonPrefixes":
                folder = _xml_text(node, "Prefix").rstrip("/")
                if not folder:
                    continue
                name = folder.rsplit("/", 1)[-1]
                entries.append(RemoteEntry(name=name, path="/" + folder, is_dir=True))
            elif tag == "Contents":
                key = _xml_text(node, "Key")
                if not key or key == prefix or key.endswith("/"):
                    continue
                name = key[len(prefix) :] if prefix and key.startswith(prefix) else key
                size = int(_xml_text(node, "Size") or 0)
                modified = _xml_text(node, "LastModified")
                entries.append(
                    RemoteEntry(
                        name=name,
                        path="/" + key,
                        is_dir=False,
                        size=size,
                        modified_at=modified,
                    )
                )
        entries.sort(key=lambda item: (not item.is_dir, item.name.lower()))
        return entries

    def ensure_dir(self, remote_path: str) -> None:
        clean = normalize_remote_path(remote_path, leading_slash=False)
        if not clean:
            return
        with self._session() as session:
            self._request(
                session,
                "PUT",
                f"{clean}/",
                data=b"",
                headers={"Content-Type": "application/x-directory"},
                timeout=20,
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
        key = normalize_remote_path(remote_path, leading_slash=False)
        if not key:
            raise StorageError("INVALID_REMOTE_PATH", "目标对象键不能为空")
        total_size = local_path.stat().st_size
        part_mb = max(5, int(self.config.get("part_size_mb") or DEFAULT_PART_SIZE_MB))
        part_size = max(MIN_PART_SIZE_BYTES, part_mb * 1024 * 1024)

        with self._session() as session:
            if total_size <= part_size:
                self._check_abort(cancel_event, pause_event)
                body = local_path.read_bytes()
                resp = self._request(
                    session,
                    "PUT",
                    key,
                    data=body,
                    headers={"Content-Type": "application/octet-stream"},
                    timeout=300,
                )
                if progress_cb:
                    progress_cb(total_size, total_size)
                return UploadResult(
                    remote_path="/" + key,
                    size=total_size,
                    etag=resp.headers.get("ETag", "").strip('"'),
                    url=self._object_url(key),
                )

            # Multipart resumable upload
            state = dict(checkpoint or {})
            upload_id = str(state.get("upload_id") or "")
            parts_done: dict[str, str] = dict(state.get("parts") or {})
            saved_part_size = int(state.get("part_size") or 0)
            if not upload_id or saved_part_size != part_size:
                init_resp = self._request(
                    session,
                    "POST",
                    key,
                    query={"uploads": ""},
                    headers={"Content-Type": "application/octet-stream"},
                    timeout=30,
                )
                root = ET.fromstring(init_resp.content)
                upload_id = _xml_text(root, "UploadId")
                if not upload_id:
                    raise StorageError("S3_MULTIPART_INIT_FAILED", "对象存储未返回 UploadId")
                parts_done = {}
                state = {"upload_id": upload_id, "part_size": part_size, "parts": parts_done}
                if save_checkpoint:
                    save_checkpoint(state)

            uploaded_bytes = 0
            num_parts = (total_size + part_size - 1) // part_size
            for part_num in range(1, num_parts + 1):
                if str(part_num) in parts_done:
                    chunk_len = min(part_size, total_size - (part_num - 1) * part_size)
                    uploaded_bytes += chunk_len
            if progress_cb:
                progress_cb(uploaded_bytes, total_size)

            try:
                with local_path.open("rb") as handle:
                    for part_num in range(1, num_parts + 1):
                        self._check_abort(cancel_event, pause_event)
                        if str(part_num) in parts_done:
                            continue
                        offset = (part_num - 1) * part_size
                        handle.seek(offset)
                        chunk = handle.read(part_size)
                        resp = self._request(
                            session,
                            "PUT",
                            key,
                            query={"partNumber": str(part_num), "uploadId": upload_id},
                            data=chunk,
                            timeout=300,
                        )
                        etag = resp.headers.get("ETag", "").strip('"')
                        if not etag:
                            etag = hashlib.md5(chunk).hexdigest()
                        parts_done[str(part_num)] = etag
                        uploaded_bytes += len(chunk)
                        if save_checkpoint:
                            save_checkpoint(
                                {
                                    "upload_id": upload_id,
                                    "part_size": part_size,
                                    "parts": dict(parts_done),
                                }
                            )
                        if progress_cb:
                            progress_cb(uploaded_bytes, total_size)
            except BaseException as exc:
                # Abort remote multipart upload only on explicit cancel, NOT on pause/network error.
                if cancel_event is not None and cancel_event.is_set():
                    try:
                        self._request(
                            session, "DELETE", key, query={"uploadId": upload_id}, timeout=15
                        )
                    except StorageError:
                        pass
                raise exc

            # Complete multipart upload
            xml_parts = ["<CompleteMultipartUpload>"]
            for part_num in range(1, num_parts + 1):
                etag = parts_done[str(part_num)]
                xml_parts.append(
                    f"<Part><PartNumber>{part_num}</PartNumber><ETag>\"{etag}\"</ETag></Part>"
                )
            xml_parts.append("</CompleteMultipartUpload>")
            complete_resp = self._request(
                session,
                "POST",
                key,
                query={"uploadId": upload_id},
                data="".join(xml_parts).encode("utf-8"),
                headers={"Content-Type": "application/xml"},
                timeout=120,
            )
            final_etag = complete_resp.headers.get("ETag", "").strip('"')
            try:
                root = ET.fromstring(complete_resp.content)
                final_etag = _xml_text(root, "ETag").strip('"') or final_etag
            except ET.ParseError:
                pass
            return UploadResult(
                remote_path="/" + key,
                size=total_size,
                etag=final_etag,
                url=self._object_url(key),
            )
