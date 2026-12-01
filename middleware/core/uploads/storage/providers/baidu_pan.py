"""Baidu Netdisk (百度网盘) OpenAPI provider with OAuth2 login, token auto-refresh, and 4MB resumable chunked upload."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import threading
import time
from typing import Any
from urllib.parse import urlencode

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

BAIDU_OAUTH_AUTHORIZE = "https://openapi.baidu.com/oauth/2.0/authorize"
BAIDU_OAUTH_DEVICE_CODE = "https://openapi.baidu.com/oauth/2.0/device/code"
BAIDU_OAUTH_TOKEN = "https://openapi.baidu.com/oauth/2.0/token"
BAIDU_PAN_API = "https://pan.baidu.com"
BAIDU_PCS_UPLOAD = "https://d.pcs.baidu.com/rest/2.0/pcs/superfile2"
BAIDU_WEB_PCS_UPLOAD = "https://c3.pcs.baidu.com/rest/2.0/pcs/superfile2"
BAIDU_WEB_APP_ID = "250528"
BAIDU_WEB_UA = (
    "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
    "(KHTML, like Gecko) Chrome/126.0.0.0 Safari/537.36"
)
BAIDU_CHUNK_SIZE = 4 * 1024 * 1024  # Official 4 MiB block size for standard users


def normalize_baidu_cookie(raw: str) -> tuple[str, str]:
    """Normalize pasted Baidu Cookie header or bare BDUSS value -> (cookie_header, bduss)."""
    text = str(raw or "").strip()
    if not text:
        return "", ""
    if text.lower().startswith("cookie:"):
        text = text.split(":", 1)[1].strip()
    # Strip surrounding quotes and line breaks
    text = text.replace("\r", "").replace("\n", "; ").strip().strip('"').strip("'")
    if not text:
        return "", ""

    if "=" not in text:
        # User copied bare BDUSS value directly from DevTools Storage -> Cookies
        if any(ch.isspace() for ch in text) or len(text) < 16:
            return "", ""
        return f"BDUSS={text}", text

    pairs: list[tuple[str, str]] = []
    bduss = ""
    for part in text.split(";"):
        chunk = part.strip()
        if not chunk or "=" not in chunk:
            continue
        key, val = chunk.split("=", 1)
        key = key.strip()
        val = val.strip()
        if not key or not val:
            continue
        if key == "BDUSS":
            bduss = val
        pairs.append((key, val))
    if not bduss:
        return "", ""
    return "; ".join(f"{k}={v}" for k, v in pairs), bduss


def _baidu_error(payload: dict[str, Any], default_msg: str) -> StorageError:
    errno = payload.get("errno")
    errmsg = payload.get("errmsg") or payload.get("error_description") or payload.get("error") or default_msg
    retryable = errno in (-6, 8888, 31034, 31045)
    return StorageError(f"BAIDU_ERR_{errno}", f"百度网盘接口错误（{errno}）：{errmsg}", retryable=retryable)


class BaiduPanProvider(StorageProvider):
    """Baidu Netdisk Open Platform storage provider."""

    spec = ProviderSpec(
        id="baidu_pan",
        name="百度网盘",
        category="cloud_drive",
        description="支持「网页 Cookie（免 AppKey，可一键从本机 Firefox 读取或手动粘贴 BDUSS）」和「官方 OpenAPI（AppKey + 扫码/OAuth2）」两种模式，均支持 4MB 分片断点续传。",
        auth_mode="oauth2",
        capabilities=ProviderCapabilities(
            multipart=True,
            resumable=True,
            browse_dirs=True,
            mkdir=True,
            oauth_authorize=True,
            oauth_device_code=True,
            oauth_qrcode=True,
            quota=True,
        ),
        oauth_help=(
            "网页 Cookie 模式无需申请 AppKey：点「打开网盘主页登录」扫码后，直接点击「从本机 Firefox 读取登录态」即可自动获取（也支持手动粘贴 BDUSS）；"
            "官方 OpenAPI 模式填好 AppKey 与 SecretKey 后可直接弹窗内扫码获取可自动续期的 Access Token。"
        ),
        presets=[
            PresetSpec(
                id="baidu_web_cookie",
                name="百度网盘 · 网页 Cookie（免 AppKey）",
                description="打开 pan.baidu.com 扫码登录后一键从本机 Firefox 读取登录态（或手动粘贴 BDUSS），支持任意网盘目录",
                values={"auth_type": "cookie", "base_path": "/teleop_datasets"},
            ),
            PresetSpec(
                id="baidu_openapi",
                name="百度网盘 · 官方 OpenAPI（OAuth2）",
                description="官方开放平台应用目录（/apps/<应用名>），支持自动续期",
                values={"auth_type": "openapi", "base_path": "/apps/hc_teleop"},
            ),
        ],
        fields=[
            FieldSpec(
                name="auth_type",
                label="认证方式",
                type="select",
                default="openapi",
                options=[
                    {"value": "cookie", "label": "网页 Cookie（免 AppKey，支持本机 Firefox 自动读取）"},
                    {"value": "openapi", "label": "官方 OpenAPI（AppKey + 扫码/OAuth2）"},
                ],
                advanced=True,
            ),
            FieldSpec(
                name="client_id",
                label="AppKey (Client ID)",
                type="text",
                required=False,
                placeholder="百度网盘开放平台 AppKey（若直接填 Access Token 可留空）",
            ),
            FieldSpec(
                name="client_secret",
                label="SecretKey (Client Secret)",
                type="password",
                secret=True,
                default="",
                placeholder="本地加密保存",
            ),
            FieldSpec(
                name="web_cookie",
                label="网页 Cookie / BDUSS（可选，可点下方自动从 Firefox 读取）",
                type="password",
                secret=True,
                default="",
                placeholder="可留空直接点下方「从本机 Firefox 读取登录态」，或手动粘贴 BDUSS",
                help="推荐先在 Firefox 打开 pan.baidu.com 扫码登录，再点击下方「从本机 Firefox 读取登录态」（本地加密保存）",
            ),
            FieldSpec(
                name="base_path",
                label="网盘保存目录",
                type="text",
                required=True,
                default="/apps/hc_teleop",
                placeholder="/teleop_datasets 或 /apps/你的应用名",
                help="网页 Cookie 模式可填任意网盘目录；官方 OpenAPI 模式默认读写 /apps/<应用名称>",
            ),
            FieldSpec(
                name="redirect_uri_override",
                label="自定义回调地址 (Redirect URI)",
                type="text",
                default="",
                placeholder="留空自动使用当前服务回调地址，或填 oob 手动复制授权码",
                advanced=True,
            ),
            FieldSpec(
                name="manual_access_token",
                label="手动 Access Token（可选）",
                type="password",
                secret=True,
                default="",
                help="如已在外部完成授权，可直接粘贴 Access Token",
                advanced=True,
            ),
            FieldSpec(
                name="manual_refresh_token",
                label="手动 Refresh Token（可选）",
                type="password",
                secret=True,
                default="",
                help="配合 AppKey / SecretKey 实现过期自动续期",
                advanced=True,
            ),
        ],
    )

    def _effective_redirect_uri(self, redirect_uri: str) -> str:
        override = str(self.config.get("redirect_uri_override") or "").strip()
        return override or redirect_uri

    def _raw_web_cookie(self) -> tuple[str, str]:
        raw = str(self.tokens.get("web_cookie") or self.config.get("web_cookie") or "").strip()
        if not raw:
            return "", ""
        return normalize_baidu_cookie(raw)

    def _is_cookie_mode(self) -> bool:
        auth_type = str(self.config.get("auth_type") or "").strip().lower()
        if auth_type == "cookie":
            return True
        if auth_type == "openapi":
            return False
        has_openapi = bool(
            self.tokens.get("access_token")
            or self.config.get("manual_access_token")
            or self.config.get("client_id")
        )
        cookie_hdr, _bduss = self._raw_web_cookie()
        return bool(cookie_hdr) and not has_openapi

    def _require_web_cookie(self) -> tuple[str, str]:
        cookie_hdr, bduss = self._raw_web_cookie()
        if not (cookie_hdr and bduss):
            raise StorageError(
                "BAIDU_COOKIE_REQUIRED",
                "尚未填写百度网盘 BDUSS Cookie，请先登录 pan.baidu.com 复制 BDUSS 并保存",
            )
        return cookie_hdr, bduss

    def _web_headers(self, cookie_hdr: str) -> dict[str, str]:
        return {
            "Cookie": cookie_hdr,
            "User-Agent": BAIDU_WEB_UA,
            "Accept": "*/*",
            "Accept-Language": "zh-CN,zh;q=0.9",
            "Referer": "https://pan.baidu.com/disk/main",
        }

    def _web_template_vars(self, fields: list[str]) -> dict[str, Any]:
        cookie_hdr, _bduss = self._require_web_cookie()
        try:
            resp = requests.get(
                f"{BAIDU_PAN_API}/api/gettemplatevariable",
                params={
                    "clienttype": 0,
                    "app_id": BAIDU_WEB_APP_ID,
                    "web": 1,
                    "fields": json.dumps(fields),
                },
                headers=self._web_headers(cookie_hdr),
                timeout=20,
            )
            payload = resp.json()
        except Exception as exc:
            raise StorageError("BAIDU_NETWORK_ERROR", f"连接百度网盘失败：{exc}", retryable=True) from exc
        if resp.status_code >= 400 or payload.get("errno") != 0:
            raise StorageError(
                "BAIDU_COOKIE_INVALID",
                f"百度网盘 Cookie 无效或已过期（errno={payload.get('errno', resp.status_code)}），请重新登录并复制 BDUSS",
            )
        result = payload.get("result") or {}
        return result if isinstance(result, dict) else {}

    def _web_bdstoken(self, *, force_refresh: bool = False) -> str:
        cached = "" if force_refresh else str(self.tokens.get("bdstoken") or "").strip()
        if cached:
            return cached
        res = self._web_template_vars(["bdstoken", "username"])
        bdstoken = str(res.get("bdstoken") or "").strip()
        if not bdstoken:
            raise StorageError("BAIDU_COOKIE_INVALID", "无法获取百度网盘 bdstoken，请确认 Cookie 包含有效的 BDUSS")
        if self._on_tokens_updated is not None:
            self._save_tokens({**self.tokens, "bdstoken": bdstoken, "username": str(res.get("username") or "")})
        else:
            self.tokens = {**self.tokens, "bdstoken": bdstoken, "username": str(res.get("username") or "")}
        return bdstoken

    def _web_api_call(
        self,
        method: str,
        path: str,
        *,
        params: dict[str, Any] | None = None,
        data: dict[str, Any] | None = None,
        need_bdstoken: bool = False,
        timeout: int = 30,
        allow_refresh: bool = True,
    ) -> dict[str, Any]:
        cookie_hdr, _bduss = self._require_web_cookie()
        query: dict[str, Any] = {
            "clienttype": 0,
            "app_id": BAIDU_WEB_APP_ID,
            "web": 1,
            "channel": "chunlei",
            **(params or {}),
        }
        if need_bdstoken:
            query["bdstoken"] = self._web_bdstoken()
        try:
            resp = requests.request(
                method,
                f"{BAIDU_PAN_API}{path}",
                params=query,
                data=data,
                headers=self._web_headers(cookie_hdr),
                timeout=timeout,
            )
            payload = resp.json()
        except Exception as exc:
            raise StorageError("BAIDU_NETWORK_ERROR", f"请求百度网盘网页接口失败：{exc}", retryable=True) from exc
        errno = payload.get("errno", 0)
        if errno == 8888 and allow_refresh:
            time.sleep(1.0)
            return self._web_api_call(
                method,
                path,
                params=params,
                data=data,
                need_bdstoken=need_bdstoken,
                timeout=timeout,
                allow_refresh=False,
            )
        if errno == -6 and need_bdstoken and allow_refresh:
            self._web_bdstoken(force_refresh=True)
            return self._web_api_call(
                method,
                path,
                params=params,
                data=data,
                need_bdstoken=True,
                timeout=timeout,
                allow_refresh=False,
            )
        if resp.status_code >= 400 or (errno not in (0, None)):
            if errno == -6:
                raise StorageError("BAIDU_COOKIE_INVALID", "百度网盘 Cookie 已过期（errno=-6），请重新复制 BDUSS")
            raise _baidu_error(payload, "百度网盘网页接口调用失败")
        return payload

    def start_oauth(
        self, redirect_uri: str, state: str, *, mode: str = "authorize"
    ) -> dict[str, Any]:
        client_id = str(self.config.get("client_id") or "").strip()
        if not client_id:
            raise StorageError("OAUTH_CONFIG_REQUIRED", "请先填写百度网盘开放平台 AppKey (Client ID)")

        if mode in ("device_code", "qrcode"):
            client_secret = str(self.config.get("client_secret") or "").strip()
            if not client_secret:
                raise StorageError(
                    "OAUTH_CONFIG_REQUIRED",
                    "百度网盘扫码/设备码登录需要同时填写 AppKey 与 SecretKey",
                )
            try:
                resp = requests.get(
                    BAIDU_OAUTH_DEVICE_CODE,
                    params={
                        "response_type": "device_code",
                        "client_id": client_id,
                        "scope": "basic,netdisk",
                    },
                    headers={"User-Agent": "pan.baidu.com"},
                    timeout=20,
                )
                data = resp.json()
            except Exception as exc:
                raise StorageError(
                    "BAIDU_DEVICE_CODE_FAILED", f"获取百度网盘设备码/二维码失败：{exc}", retryable=True
                ) from exc
            if resp.status_code >= 400 or not data.get("device_code"):
                raise _baidu_error(data, "获取百度网盘设备码/二维码失败")
            return {
                "mode": "qrcode" if mode == "qrcode" else "device_code",
                "device_code": data["device_code"],
                "user_code": data.get("user_code", ""),
                "verification_uri": data.get("verification_url", "https://openapi.baidu.com/device"),
                "qr_code_url": data.get("qrcode_url", ""),
                "interval": max(5, int(data.get("interval", 5))),
                "expires_in": int(data.get("expires_in", 300)),
            }

        resolved_redirect = self._effective_redirect_uri(redirect_uri)
        has_secret = bool(str(self.config.get("client_secret") or "").strip())
        response_type = "code" if has_secret else "token"
        params = {
            "response_type": response_type,
            "client_id": client_id,
            "redirect_uri": resolved_redirect,
            "scope": "basic,netdisk",
            "display": "page",
            "state": state,
        }
        return {
            "mode": "authorize",
            "response_type": response_type,
            "auth_url": f"{BAIDU_OAUTH_AUTHORIZE}?{urlencode(params)}",
            "redirect_uri": resolved_redirect,
            "manual_code_allowed": True,
            "manual_token_allowed": True,
        }

    def poll_oauth(self, session_data: dict[str, Any]) -> dict[str, Any]:
        client_id = str(self.config.get("client_id") or "").strip()
        client_secret = str(self.config.get("client_secret") or "").strip()
        device_code = str(session_data.get("device_code") or "").strip()
        if not device_code:
            raise StorageError("BAIDU_DEVICE_CODE_INVALID", "缺少百度网盘设备码")
        if not (client_id and client_secret):
            raise StorageError("OAUTH_CONFIG_REQUIRED", "需要 AppKey 与 SecretKey 才能轮询授权状态")
        try:
            resp = requests.get(
                BAIDU_OAUTH_TOKEN,
                params={
                    "grant_type": "device_token",
                    "code": device_code,
                    "client_id": client_id,
                    "client_secret": client_secret,
                },
                headers={"User-Agent": "pan.baidu.com"},
                timeout=20,
            )
            data = resp.json()
        except Exception as exc:
            raise StorageError("BAIDU_POLL_FAILED", f"查询百度网盘授权状态失败：{exc}", retryable=True) from exc
        if data.get("access_token"):
            tokens = {
                "access_token": data["access_token"],
                "refresh_token": data.get("refresh_token", ""),
                "expires_at": int(time.time()) + int(data.get("expires_in", 2592000)),
            }
            self._save_tokens(tokens)
            return {"status": "authorized", "tokens": tokens}
        err = str(data.get("error") or "")
        if err in ("authorization_pending", "slow_down"):
            return {"status": "pending", "message": "等待使用百度网盘 App 扫码或输入设备码确认授权…"}
        if err in ("expired_token", "invalid_grant"):
            return {"status": "expired", "message": "二维码/设备码已过期，请重新获取"}
        raise _baidu_error(data, "轮询百度网盘授权状态失败")

    def exchange_oauth_code(self, code: str, redirect_uri: str) -> dict[str, Any]:
        client_id = str(self.config.get("client_id") or "").strip()
        client_secret = str(self.config.get("client_secret") or "").strip()
        if not client_id or not client_secret:
            raise StorageError("OAUTH_CONFIG_REQUIRED", "需要 AppKey 与 SecretKey 才能换取令牌")
        resolved_redirect = self._effective_redirect_uri(redirect_uri)
        try:
            resp = requests.get(
                BAIDU_OAUTH_TOKEN,
                params={
                    "grant_type": "authorization_code",
                    "code": code.strip(),
                    "client_id": client_id,
                    "client_secret": client_secret,
                    "redirect_uri": resolved_redirect,
                },
                timeout=20,
            )
            data = resp.json()
        except Exception as exc:
            raise StorageError("BAIDU_OAUTH_FAILED", f"换取百度网盘令牌失败：{exc}", retryable=True) from exc
        if resp.status_code >= 400 or not data.get("access_token"):
            raise _baidu_error(data, "换取令牌失败")
        tokens = {
            "access_token": data["access_token"],
            "refresh_token": data.get("refresh_token", ""),
            "expires_at": int(time.time()) + int(data.get("expires_in", 2592000)),
        }
        self._save_tokens(tokens)
        return tokens

    def refresh_oauth(self) -> dict[str, Any]:
        refresh_token = str(
            self.tokens.get("refresh_token") or self.config.get("manual_refresh_token") or ""
        ).strip()
        client_id = str(self.config.get("client_id") or "").strip()
        client_secret = str(self.config.get("client_secret") or "").strip()
        if not (refresh_token and client_id and client_secret):
            raise StorageError("OAUTH_LOGIN_REQUIRED", "百度网盘登录已过期，请点击「登录授权」重新登录")
        try:
            resp = requests.get(
                BAIDU_OAUTH_TOKEN,
                params={
                    "grant_type": "refresh_token",
                    "refresh_token": refresh_token,
                    "client_id": client_id,
                    "client_secret": client_secret,
                },
                timeout=20,
            )
            data = resp.json()
        except Exception as exc:
            raise StorageError("BAIDU_REFRESH_FAILED", f"刷新百度网盘令牌失败：{exc}", retryable=True) from exc
        if resp.status_code >= 400 or not data.get("access_token"):
            raise _baidu_error(data, "刷新令牌失败")
        tokens = {
            **self.tokens,
            "access_token": data["access_token"],
            "refresh_token": data.get("refresh_token") or refresh_token,
            "expires_at": int(time.time()) + int(data.get("expires_in", 2592000)),
        }
        self._save_tokens(tokens)
        return tokens

    def _access_token(self) -> str:
        token = str(
            self.tokens.get("access_token") or self.config.get("manual_access_token") or ""
        ).strip()
        expires_at = int(self.tokens.get("expires_at") or 0)
        if token and expires_at and time.time() >= expires_at - 300:
            if self.tokens.get("refresh_token") and self.config.get("client_id") and self.config.get("client_secret"):
                token = self.refresh_oauth()["access_token"]
        if not token:
            if self.config.get("manual_refresh_token") and self.config.get("client_id") and self.config.get("client_secret"):
                return self.refresh_oauth()["access_token"]
            raise StorageError("OAUTH_LOGIN_REQUIRED", "尚未登录百度网盘，请先点击「登录授权」")
        return token

    def _api_call(
        self,
        method: str,
        path: str,
        *,
        params: dict[str, Any] | None = None,
        data: dict[str, Any] | None = None,
        timeout: int = 30,
        allow_refresh: bool = True,
    ) -> dict[str, Any]:
        token = self._access_token()
        query = {**(params or {}), "access_token": token}
        url = f"{BAIDU_PAN_API}{path}"
        try:
            resp = requests.request(method, url, params=query, data=data, timeout=timeout)
            payload = resp.json()
        except Exception as exc:
            raise StorageError("BAIDU_NETWORK_ERROR", f"请求百度网盘接口失败：{exc}", retryable=True) from exc
        errno = payload.get("errno", 0)
        if errno in (-6, 111) and allow_refresh and (
            self.tokens.get("refresh_token") or self.config.get("manual_refresh_token")
        ):
            self.refresh_oauth()
            return self._api_call(
                method, path, params=params, data=data, timeout=timeout, allow_refresh=False
            )
        if resp.status_code >= 400 or (errno not in (0, None)):
            raise _baidu_error(payload, "百度网盘接口调用失败")
        return payload

    def test_connection(self) -> ConnectionResult:
        if self._is_cookie_mode():
            info = self._web_template_vars(["bdstoken", "username"])
            bdstoken = str(info.get("bdstoken") or "").strip()
            username = str(info.get("username") or "").strip() or "百度网盘用户"
            if not bdstoken:
                raise StorageError("BAIDU_COOKIE_INVALID", "百度网盘 Cookie 无效或已过期，请重新复制 BDUSS")
            if self._on_tokens_updated is not None:
                self._save_tokens({**self.tokens, "bdstoken": bdstoken, "username": username})
            quota = self._web_api_call("GET", "/api/quota", params={"checkfree": 1, "checkexpire": 1})
            used = int(quota.get("used", 0)) if quota.get("used") is not None else None
            total = int(quota.get("total", 0)) if quota.get("total") is not None else None
            return ConnectionResult(
                ok=True,
                account=f"{username} (网页 Cookie)",
                quota_used=used,
                quota_total=total,
                message=f"已登录百度网盘：{username}（网页 Cookie）",
            )

        uinfo = self._api_call("GET", "/rest/2.0/xpan/nas", params={"method": "uinfo"})
        quota = self._api_call("GET", "/api/quota", params={"checkfree": 1, "checkexpire": 1})
        account = uinfo.get("netdisk_name") or uinfo.get("baidu_name") or str(uinfo.get("uk", "百度网盘用户"))
        vip_map = {0: "普通用户", 1: "普通会员", 2: "超级会员"}
        vip = vip_map.get(int(uinfo.get("vip_type", 0)), "")
        used = int(quota.get("used", 0)) if quota.get("used") is not None else None
        total = int(quota.get("total", 0)) if quota.get("total") is not None else None
        return ConnectionResult(
            ok=True,
            account=f"{account}" + (f" ({vip})" if vip else ""),
            quota_used=used,
            quota_total=total,
            message=f"已登录百度网盘：{account}",
        )

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        clean = normalize_remote_path(remote_path, leading_slash=True)
        try:
            if self._is_cookie_mode():
                # Use /rest/2.0/xpan/file?method=list (the legacy /api/list endpoint triggers WAF errno=8888)
                payload = self._web_api_call(
                    "GET",
                    "/rest/2.0/xpan/file",
                    params={"method": "list", "dir": clean, "limit": 500, "order": "name", "desc": 0},
                )
            else:
                payload = self._api_call(
                    "GET",
                    "/rest/2.0/xpan/file",
                    params={"method": "list", "dir": clean, "limit": 500, "order": "name"},
                )
        except StorageError as exc:
            if exc.code in ("BAIDU_ERR_-9", "BAIDU_ERR_-7"):
                return []
            raise
        entries: list[RemoteEntry] = []
        for item in payload.get("list") or []:
            is_dir = int(item.get("isdir", 0)) == 1
            entries.append(
                RemoteEntry(
                    name=str(item.get("server_filename") or ""),
                    path=str(item.get("path") or ""),
                    is_dir=is_dir,
                    size=0 if is_dir else int(item.get("size") or 0),
                    modified_at=str(item.get("server_mtime") or ""),
                )
            )
        entries.sort(key=lambda e: (not e.is_dir, e.name.lower()))
        return entries

    def ensure_dir(self, remote_path: str) -> None:
        clean = normalize_remote_path(remote_path, leading_slash=True)
        if clean == "/":
            return
        try:
            if self._is_cookie_mode():
                self._web_api_call(
                    "POST",
                    "/api/create",
                    params={"a": "commit"},
                    data={
                        "path": clean,
                        "isdir": 1,
                        "size": 0,
                        "block_list": "[]",
                        "method": "post",
                        "dataType": "json",
                    },
                    need_bdstoken=True,
                )
            else:
                self._api_call(
                    "POST",
                    "/rest/2.0/xpan/file",
                    params={"method": "create"},
                    data={"path": clean, "size": 0, "isdir": 1, "rtype": 0},
                )
        except StorageError as exc:
            if exc.code not in ("BAIDU_ERR_-8",):  # -8: already exists
                raise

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
        size = local_path.stat().st_size

        # Step 1: compute 4MB block MD5 list
        block_md5s: list[str] = []
        with local_path.open("rb") as handle:
            if size == 0:
                block_md5s.append(hashlib.md5(b"").hexdigest())
            else:
                while chunk := handle.read(BAIDU_CHUNK_SIZE):
                    self._check_abort(cancel_event, pause_event)
                    block_md5s.append(hashlib.md5(chunk).hexdigest())

        state = dict(checkpoint or {})
        uploadid = str(state.get("uploadid") or "")
        uploaded_parts: set[int] = set(int(i) for i in (state.get("uploaded_parts") or []))

        cookie_mode = self._is_cookie_mode()
        if not uploadid:
            if cookie_mode:
                pre = self._web_api_call(
                    "POST",
                    "/api/precreate",
                    data={
                        "path": clean,
                        "size": size,
                        "isdir": 0,
                        "autoinit": 1,
                        "rtype": 3,  # overwrite same-name file
                        "block_list": json.dumps(block_md5s),
                    },
                    need_bdstoken=True,
                )
            else:
                pre = self._api_call(
                    "POST",
                    "/rest/2.0/xpan/file",
                    params={"method": "precreate"},
                    data={
                        "path": clean,
                        "size": size,
                        "isdir": 0,
                        "autoinit": 1,
                        "rtype": 3,  # overwrite same-name file
                        "block_list": json.dumps(block_md5s),
                    },
                )
            uploadid = str(pre.get("uploadid") or "")
            if pre.get("return_type") == 2:
                # Rapid-upload succeeded immediately!
                if progress_cb:
                    progress_cb(size, size)
                return UploadResult(remote_path=clean, size=size)
            if not uploadid:
                raise StorageError("BAIDU_PRECREATE_FAILED", "百度网盘预上传未返回 uploadid")
            uploaded_parts = set()
            if save_checkpoint:
                save_checkpoint({"uploadid": uploadid, "uploaded_parts": []})

        bytes_done = sum(
            min(BAIDU_CHUNK_SIZE, max(0, size - idx * BAIDU_CHUNK_SIZE))
            for idx in uploaded_parts
        )
        if progress_cb:
            progress_cb(bytes_done, size)

        # Step 2: upload each 4MB slice
        if cookie_mode:
            cookie_hdr, bduss = self._require_web_cookie()
            token = ""
        else:
            cookie_hdr, bduss = "", ""
            token = self._access_token()
        with local_path.open("rb") as handle:
            for idx in range(len(block_md5s)):
                self._check_abort(cancel_event, pause_event)
                if idx in uploaded_parts:
                    continue
                handle.seek(idx * BAIDU_CHUNK_SIZE)
                chunk = handle.read(BAIDU_CHUNK_SIZE)
                try:
                    if cookie_mode:
                        resp = requests.post(
                            BAIDU_WEB_PCS_UPLOAD,
                            params={
                                "method": "upload",
                                "app_id": BAIDU_WEB_APP_ID,
                                "channel": "chunlei",
                                "clienttype": 0,
                                "web": 1,
                                "BDUSS": bduss,
                                "type": "tmpfile",
                                "path": clean,
                                "uploadid": uploadid,
                                "partseq": idx,
                            },
                            headers=self._web_headers(cookie_hdr),
                            files={"file": (local_path.name, chunk)},
                            timeout=300,
                        )
                    else:
                        resp = requests.post(
                            BAIDU_PCS_UPLOAD,
                            params={
                                "method": "upload",
                                "access_token": token,
                                "type": "tmpfile",
                                "path": clean,
                                "uploadid": uploadid,
                                "partseq": idx,
                            },
                            files={"file": (local_path.name, chunk)},
                            timeout=300,
                        )
                    part_data = resp.json()
                except Exception as exc:
                    raise StorageError(
                        "BAIDU_PART_UPLOAD_FAILED",
                        f"百度网盘分片 {idx + 1}/{len(block_md5s)} 上传失败：{exc}",
                        retryable=True,
                    ) from exc
                if resp.status_code >= 400 or part_data.get("error_code"):
                    raise StorageError(
                        f"BAIDU_PART_ERR_{part_data.get('error_code', resp.status_code)}",
                        f"百度网盘分片 {idx + 1} 失败：{part_data.get('error_msg', resp.text[:160])}",
                        retryable=True,
                    )
                uploaded_parts.add(idx)
                bytes_done = min(size, bytes_done + len(chunk))
                if save_checkpoint:
                    save_checkpoint(
                        {"uploadid": uploadid, "uploaded_parts": sorted(uploaded_parts)}
                    )
                if progress_cb:
                    progress_cb(bytes_done, size)

        # Step 3: finalize file creation
        if cookie_mode:
            created = self._web_api_call(
                "POST",
                "/api/create",
                params={"isdir": 0, "rtype": 3},
                data={
                    "path": clean,
                    "size": size,
                    "isdir": 0,
                    "rtype": 3,
                    "uploadid": uploadid,
                    "block_list": json.dumps(block_md5s),
                },
                need_bdstoken=True,
                timeout=120,
            )
        else:
            created = self._api_call(
                "POST",
                "/rest/2.0/xpan/file",
                params={"method": "create"},
                data={
                    "path": clean,
                    "size": size,
                    "isdir": 0,
                    "rtype": 3,
                    "uploadid": uploadid,
                    "block_list": json.dumps(block_md5s),
                },
                timeout=120,
            )
        return UploadResult(
            remote_path=str(created.get("path") or clean),
            size=size,
            etag=str(created.get("md5") or ""),
        )
