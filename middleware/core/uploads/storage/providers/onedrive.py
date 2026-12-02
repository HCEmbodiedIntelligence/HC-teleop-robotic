"""Microsoft OneDrive provider (OAuth2 + Device Code flow + Graph API resumable upload session)."""
from __future__ import annotations

from pathlib import Path
import threading
import time
from typing import Any
from urllib.parse import quote, urlencode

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
    normalize_remote_path,
)

MS_GRAPH_API = "https://graph.microsoft.com/v1.0"
ONEDRIVE_WEB_API = "https://onedrive.live.com/_api/v2.0"
# Official Microsoft Graph Command Line Tools first-party public client ID (Device Code flow, no secret needed)
ONEDRIVE_PUBLIC_CLIENT_ID = "14d82eec-204b-4c2f-b7e8-296a70dab67e"
# Chunk size must be a multiple of 320 KiB (Graph API requirement). 10 MiB = 32 * 320 KiB.
ONEDRIVE_CHUNK_SIZE = 32 * 320 * 1024
SMALL_FILE_LIMIT = 4 * 1024 * 1024
ONEDRIVE_SCOPES = "offline_access Files.ReadWrite User.Read"


class OneDriveProvider(StorageProvider):
    """Microsoft OneDrive storage provider via Microsoft Graph API."""

    spec = ProviderSpec(
        id="onedrive",
        name="OneDrive",
        category="cloud_drive",
        description="基于 Microsoft Graph API，内置公共客户端支持免注册应用一键「设备码登录」（自动续期），也支持自定义 Azure 应用与大文件分片断点续传。",
        auth_mode="oauth2",
        capabilities=ProviderCapabilities(
            multipart=True,
            resumable=True,
            browse_dirs=True,
            mkdir=True,
            oauth_authorize=True,
            oauth_device_code=True,
            quota=True,
        ),
        oauth_help=(
            "无需注册 Azure 应用：直接点击「设备码登录（免注册）」获取 8 位设备码，在弹出的微软登录页输入设备码确认授权即可自动获取并长期续期；"
            "若本机已登录 Firefox / rclone，也可尝试一键从本机读取。"
        ),
        presets=[
            PresetSpec(
                id="onedrive_personal",
                name="OneDrive 个人 / 组织版 (免注册应用)",
                description="Microsoft 通用租户 (common)，直接设备码登录无需注册 Azure 应用",
                values={"tenant_id": "common", "base_path": "/teleop_datasets"},
            ),
            PresetSpec(
                id="onedrive_consumers",
                name="OneDrive 个人账号 (consumers)",
                description="仅限个人 Microsoft 账号，直接设备码登录无需注册 Azure 应用",
                values={"tenant_id": "consumers", "base_path": "/teleop_datasets"},
            ),
        ],
        fields=[
            FieldSpec(
                name="client_id",
                label="自定义 Client ID（可选，留空免注册）",
                type="text",
                required=False,
                placeholder="留空直接使用内置微软公共客户端，免注册 Azure 应用",
            ),
            FieldSpec(
                name="client_secret",
                label="Client Secret（机密客户端可选）",
                type="password",
                secret=True,
                default="",
                help="公共客户端 / 设备码登录可留空",
                advanced=True,
            ),
            FieldSpec(
                name="tenant_id",
                label="Tenant ID",
                type="text",
                default="common",
                placeholder="common / consumers / organizations / 租户 UUID",
            ),
            FieldSpec(
                name="base_path",
                label="默认上传目录",
                type="text",
                required=True,
                default="/teleop_datasets",
                placeholder="/teleop_datasets",
            ),
            FieldSpec(
                name="redirect_uri_override",
                label="自定义回调地址 (Redirect URI)",
                type="text",
                default="",
                advanced=True,
            ),
            FieldSpec(
                name="manual_refresh_token",
                label="手动 Refresh Token（可选）",
                type="password",
                secret=True,
                default="",
                advanced=True,
            ),
            FieldSpec(
                name="manual_access_token",
                label="手动 Access Token（可选）",
                type="password",
                secret=True,
                default="",
                advanced=True,
            ),
        ],
    )

    def _effective_client_id(self) -> str:
        return (
            str(self.config.get("client_id") or "").strip()
            or str(self.tokens.get("client_id") or "").strip()
            or ONEDRIVE_PUBLIC_CLIENT_ID
        )

    def _authority(self) -> str:
        tenant = str(self.config.get("tenant_id") or "common").strip() or "common"
        return f"https://login.microsoftonline.com/{quote(tenant, safe='')}/oauth2/v2.0"

    def start_oauth(
        self, redirect_uri: str, state: str, *, mode: str = "device_code"
    ) -> dict[str, Any]:
        custom_client_id = str(self.config.get("client_id") or "").strip()
        client_id = self._effective_client_id()
        if mode == "web_portal":
            return {
                "mode": "web_browser_portal",
                "auth_url": "https://onedrive.live.com/",
                "redirect_uri": redirect_uri,
                "manual_code_allowed": False,
                "manual_token_allowed": True,
                "message": (
                    "推荐使用「设备码登录（免注册）」直接获取长期自动续期令牌；"
                    "若本机 Firefox 或 rclone 已登录，也可点「从本机 Firefox / rclone 读取登录态」。"
                ),
            }

        # When no custom Azure client_id is configured, default to built-in public Device Code flow
        if mode == "device_code" or not custom_client_id:
            try:
                resp = requests.post(
                    f"{self._authority()}/devicecode",
                    data={"client_id": client_id, "scope": ONEDRIVE_SCOPES},
                    timeout=20,
                )
                data = resp.json()
            except Exception as exc:
                raise StorageError("ONEDRIVE_DEVICE_CODE_FAILED", f"申请设备码失败：{exc}", retryable=True) from exc
            if resp.status_code >= 400 or not data.get("device_code"):
                raise StorageError(
                    "ONEDRIVE_DEVICE_CODE_FAILED",
                    f"申请 OneDrive 设备码失败：{data.get('error_description') or resp.text[:180]}",
                )
            return {
                "mode": "device_code",
                "device_code": data["device_code"],
                "user_code": data.get("user_code", ""),
                "verification_uri": data.get("verification_uri", "https://microsoft.com/devicelogin"),
                "message": data.get("message", ""),
                "interval": int(data.get("interval", 5)),
                "expires_in": int(data.get("expires_in", 900)),
            }

        resolved_redirect = str(self.config.get("redirect_uri_override") or "").strip() or redirect_uri
        params = {
            "client_id": client_id,
            "response_type": "code",
            "redirect_uri": resolved_redirect,
            "response_mode": "query",
            "scope": ONEDRIVE_SCOPES,
            "state": state,
        }
        return {
            "mode": "authorize",
            "auth_url": f"{self._authority()}/authorize?{urlencode(params)}",
            "redirect_uri": resolved_redirect,
            "manual_code_allowed": True,
        }

    def poll_oauth(self, session_data: dict[str, Any]) -> dict[str, Any]:
        client_id = self._effective_client_id()
        device_code = str(session_data.get("device_code") or "")
        if not device_code:
            raise StorageError("ONEDRIVE_DEVICE_CODE_INVALID", "缺少设备码")
        try:
            resp = requests.post(
                f"{self._authority()}/token",
                data={
                    "grant_type": "urn:ietf:params:oauth:grant-type:device_code",
                    "client_id": client_id,
                    "device_code": device_code,
                },
                timeout=20,
            )
            data = resp.json()
        except Exception as exc:
            raise StorageError("ONEDRIVE_POLL_FAILED", f"查询授权状态失败：{exc}", retryable=True) from exc
        if data.get("access_token"):
            tokens = {
                "access_token": data["access_token"],
                "refresh_token": data.get("refresh_token", ""),
                "client_id": client_id,
                "expires_at": int(time.time()) + int(data.get("expires_in", 3600)),
            }
            self._save_tokens(tokens)
            return {"status": "authorized", "tokens": tokens}
        err = data.get("error", "")
        if err in ("authorization_pending", "slow_down"):
            return {"status": "pending", "message": "等待在浏览器输入设备码并确认授权…"}
        if err == "expired_token":
            return {"status": "expired", "message": "设备码已过期，请重新获取"}
        raise StorageError(
            f"ONEDRIVE_OAUTH_{err or resp.status_code}",
            data.get("error_description") or f"授权失败：{err}",
        )

    def exchange_oauth_code(self, code: str, redirect_uri: str) -> dict[str, Any]:
        client_id = self._effective_client_id()
        resolved_redirect = str(self.config.get("redirect_uri_override") or "").strip() or redirect_uri
        payload = {
            "client_id": client_id,
            "grant_type": "authorization_code",
            "code": code.strip(),
            "redirect_uri": resolved_redirect,
            "scope": ONEDRIVE_SCOPES,
        }
        secret = str(self.config.get("client_secret") or "").strip()
        if secret:
            payload["client_secret"] = secret
        try:
            resp = requests.post(f"{self._authority()}/token", data=payload, timeout=20)
            data = resp.json()
        except Exception as exc:
            raise StorageError("ONEDRIVE_OAUTH_FAILED", f"换取 OneDrive 令牌失败：{exc}", retryable=True) from exc
        if resp.status_code >= 400 or not data.get("access_token"):
            raise StorageError(
                "ONEDRIVE_OAUTH_FAILED",
                data.get("error_description") or f"换取令牌失败（HTTP {resp.status_code}）",
            )
        tokens = {
            "access_token": data["access_token"],
            "refresh_token": data.get("refresh_token", ""),
            "client_id": client_id,
            "expires_at": int(time.time()) + int(data.get("expires_in", 3600)),
        }
        self._save_tokens(tokens)
        return tokens

    def refresh_oauth(self) -> dict[str, Any]:
        refresh_token = str(
            self.tokens.get("refresh_token") or self.config.get("manual_refresh_token") or ""
        ).strip()
        client_id = self._effective_client_id()
        if not (refresh_token and client_id):
            raise StorageError("OAUTH_LOGIN_REQUIRED", "OneDrive 令牌已过期，请重新登录授权")
        payload = {
            "client_id": client_id,
            "grant_type": "refresh_token",
            "refresh_token": refresh_token,
            "scope": ONEDRIVE_SCOPES,
        }
        secret = str(self.config.get("client_secret") or "").strip()
        if secret:
            payload["client_secret"] = secret
        try:
            resp = requests.post(f"{self._authority()}/token", data=payload, timeout=20)
            data = resp.json()
        except Exception as exc:
            raise StorageError("ONEDRIVE_REFRESH_FAILED", f"刷新 OneDrive 令牌失败：{exc}", retryable=True) from exc
        if resp.status_code >= 400 or not data.get("access_token"):
            raise StorageError(
                "ONEDRIVE_REFRESH_FAILED",
                data.get("error_description") or f"刷新令牌失败（HTTP {resp.status_code}）",
            )
        tokens = {
            **self.tokens,
            "access_token": data["access_token"],
            "refresh_token": data.get("refresh_token") or refresh_token,
            "client_id": client_id,
            "expires_at": int(time.time()) + int(data.get("expires_in", 3600)),
        }
        self._save_tokens(tokens)
        return tokens

    def _access_token(self) -> str:
        token = str(
            self.tokens.get("access_token") or self.config.get("manual_access_token") or ""
        ).strip()
        expires_at = int(self.tokens.get("expires_at") or 0)
        has_refresh = bool(self.tokens.get("refresh_token") or self.config.get("manual_refresh_token"))
        if token and expires_at and time.time() >= expires_at - 180 and has_refresh:
            token = self.refresh_oauth()["access_token"]
        if not token:
            if has_refresh:
                return self.refresh_oauth()["access_token"]
            raise StorageError("OAUTH_LOGIN_REQUIRED", "尚未登录 OneDrive，请点击「设备码登录（免注册）」")
        return token

    def _api_base_and_prefix(self) -> tuple[str, str]:
        api_base = str(self.tokens.get("api_base") or MS_GRAPH_API).strip().rstrip("/")
        drive_prefix = str(self.tokens.get("drive_prefix") or "/me/drive").strip().rstrip("/")
        return api_base, drive_prefix

    def _graph(
        self,
        method: str,
        endpoint: str,
        *,
        json_body: dict[str, Any] | None = None,
        data: bytes | None = None,
        headers: dict[str, str] | None = None,
        timeout: int = 30,
        allow_refresh: bool = True,
    ) -> requests.Response:
        token = self._access_token()
        api_base, _prefix = self._api_base_and_prefix()
        req_headers = {"Authorization": f"Bearer {token}", **(headers or {})}
        try:
            resp = requests.request(
                method,
                f"{api_base}{endpoint}",
                headers=req_headers,
                json=json_body,
                data=data,
                timeout=timeout,
            )
        except requests.RequestException as exc:
            raise StorageError("ONEDRIVE_NETWORK_ERROR", f"连接 OneDrive 失败：{exc}", retryable=True) from exc
        if resp.status_code == 401 and allow_refresh and (
            self.tokens.get("refresh_token") or self.config.get("manual_refresh_token")
        ):
            self.refresh_oauth()
            return self._graph(
                method,
                endpoint,
                json_body=json_body,
                data=data,
                headers=headers,
                timeout=timeout,
                allow_refresh=False,
            )
        if resp.status_code == 401 and api_base != MS_GRAPH_API:
            raise StorageError(
                "ONEDRIVE_WEB_TOKEN_EXPIRED",
                "OneDrive 网页登录态已过期（约 1 小时有效），请刷新 Firefox 中的 OneDrive 页面后重新点击「从本机 Firefox / rclone 读取」，或改用「设备码登录（免注册应用）」获得长期自动续期。",
                status=401,
            )
        if resp.status_code >= 400:
            detail = ""
            try:
                detail = resp.json().get("error", {}).get("message", "")
            except Exception:
                detail = resp.text[:160]
            raise StorageError(
                f"ONEDRIVE_HTTP_{resp.status_code}",
                f"OneDrive 接口错误（HTTP {resp.status_code}）：{detail}",
                retryable=resp.status_code in (429,) or resp.status_code >= 500,
            )
        return resp

    def test_connection(self) -> ConnectionResult:
        _base, prefix = self._api_base_and_prefix()
        drive = self._graph("GET", prefix).json()
        owner_user = (drive.get("owner") or {}).get("user") or {}
        owner = owner_user.get("displayName") or owner_user.get("email") or "OneDrive"
        quota = drive.get("quota") or {}
        mode_tag = "网页登录" if prefix == "/drive" else str(drive.get("driveType", "personal"))
        return ConnectionResult(
            ok=True,
            account=f"{owner} ({mode_tag})",
            quota_used=int(quota["used"]) if quota.get("used") is not None else None,
            quota_total=int(quota["total"]) if quota.get("total") is not None else None,
            message=f"已登录 OneDrive：{owner}",
        )

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        _base, prefix = self._api_base_and_prefix()
        clean = normalize_remote_path(remote_path, leading_slash=False)
        endpoint = (
            f"{prefix}/root:/{quote(clean, safe='/')}:/children"
            if clean
            else f"{prefix}/root/children"
        )
        try:
            payload = self._graph("GET", endpoint).json()
        except StorageError as exc:
            if exc.code == "ONEDRIVE_HTTP_404":
                return []
            raise
        entries: list[RemoteEntry] = []
        path_prefix = f"/{clean}" if clean else ""
        for item in payload.get("value") or []:
            name = str(item.get("name") or "")
            if not name:
                continue
            is_dir = "folder" in item
            entries.append(
                RemoteEntry(
                    name=name,
                    path=f"{path_prefix}/{name}",
                    is_dir=is_dir,
                    size=0 if is_dir else int(item.get("size") or 0),
                    modified_at=str(item.get("lastModifiedDateTime") or ""),
                )
            )
        entries.sort(key=lambda e: (not e.is_dir, e.name.lower()))
        return entries

    def ensure_dir(self, remote_path: str) -> None:
        _base, prefix = self._api_base_and_prefix()
        clean = normalize_remote_path(remote_path, leading_slash=False)
        if not clean:
            return
        current = ""
        for part in clean.split("/"):
            endpoint = (
                f"{prefix}/root:/{quote(current, safe='/')}:/children"
                if current
                else f"{prefix}/root/children"
            )
            try:
                self._graph(
                    "POST",
                    endpoint,
                    json_body={
                        "name": part,
                        "folder": {},
                        "@microsoft.graph.conflictBehavior": "fail",
                    },
                )
            except StorageError as exc:
                if exc.code != "ONEDRIVE_HTTP_409":
                    raise
            current = f"{current}/{part}" if current else part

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
        _base, prefix = self._api_base_and_prefix()
        clean = normalize_remote_path(remote_path, leading_slash=False)
        if not clean:
            raise StorageError("INVALID_REMOTE_PATH", "远端文件路径不能为空")
        size = local_path.stat().st_size

        if size <= SMALL_FILE_LIMIT:
            resp = self._graph(
                "PUT",
                f"{prefix}/root:/{quote(clean, safe='/')}:/content",
                data=local_path.read_bytes(),
                headers={"Content-Type": "application/octet-stream"},
                timeout=180,
            ).json()
            if progress_cb:
                progress_cb(size, size)
            return UploadResult(
                remote_path="/" + clean,
                size=size,
                etag=str(resp.get("eTag") or ""),
                url=str(resp.get("webUrl") or ""),
            )

        state = dict(checkpoint or {})
        upload_url = str(state.get("upload_url") or "")
        offset = int(state.get("offset") or 0)
        if not upload_url:
            session_resp = self._graph(
                "POST",
                f"{prefix}/root:/{quote(clean, safe='/')}:/createUploadSession",
                json_body={"item": {"@microsoft.graph.conflictBehavior": "replace"}},
                timeout=30,
            ).json()
            upload_url = str(session_resp.get("uploadUrl") or "")
            if not upload_url:
                raise StorageError("ONEDRIVE_SESSION_FAILED", "OneDrive 未返回 uploadUrl")
            offset = 0
            if save_checkpoint:
                save_checkpoint({"upload_url": upload_url, "offset": 0})
        if progress_cb:
            progress_cb(offset, size)

        final_item: dict[str, Any] = {}
        try:
            with local_path.open("rb") as handle:
                while offset < size:
                    self._check_abort(cancel_event, pause_event)
                    handle.seek(offset)
                    chunk = handle.read(ONEDRIVE_CHUNK_SIZE)
                    end = offset + len(chunk) - 1
                    try:
                        put_resp = requests.put(
                            upload_url,
                            headers={
                                "Content-Length": str(len(chunk)),
                                "Content-Range": f"bytes {offset}-{end}/{size}",
                            },
                            data=chunk,
                            timeout=300,
                        )
                    except requests.RequestException as exc:
                        raise StorageError(
                            "ONEDRIVE_CHUNK_FAILED", f"OneDrive 分片上传失败：{exc}", retryable=True
                        ) from exc
                    if put_resp.status_code >= 400:
                        raise StorageError(
                            f"ONEDRIVE_CHUNK_HTTP_{put_resp.status_code}",
                            f"OneDrive 分片上传失败（HTTP {put_resp.status_code}）",
                            retryable=put_resp.status_code in (429,) or put_resp.status_code >= 500,
                        )
                    offset = end + 1
                    if save_checkpoint:
                        save_checkpoint({"upload_url": upload_url, "offset": offset})
                    if progress_cb:
                        progress_cb(offset, size)
                    if put_resp.status_code in (200, 201) and put_resp.content:
                        final_item = put_resp.json()
        except BaseException:
            if cancel_event is not None and cancel_event.is_set() and upload_url:
                try:
                    requests.delete(upload_url, timeout=15)
                except Exception:
                    pass
            raise

        return UploadResult(
            remote_path="/" + clean,
            size=size,
            etag=str(final_item.get("eTag") or ""),
            url=str(final_item.get("webUrl") or ""),
        )
