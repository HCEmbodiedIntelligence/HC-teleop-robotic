"""Aliyun Drive (阿里云盘) provider supporting BOTH zero-AppKey Web QR / Firefox login and official OpenAPI OAuth2."""
from __future__ import annotations

import base64
import hashlib
import json
from pathlib import Path
import threading
import time
from typing import Any
from urllib.parse import urlencode
import uuid

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature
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
from ..qr_svg import qr_svg_data_uri

ALIYUN_OPENAPI = "https://openapi.alipan.com"
ALIYUN_WEB_API = "https://api.alipan.com"
ALIYUN_WEB_AUTH = "https://auth.alipan.com"
ALIYUN_WEB_PASSPORT = "https://passport.aliyundrive.com"
ALIYUN_WEB_APP_ID = "5dde4e1bdf9e4966b387ba58f4b3fdc3"
ALIYUN_WEB_UA = (
    "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 "
    "(KHTML, like Gecko) Chrome/126.0.0.0 Safari/537.36"
)
ALIYUN_PART_SIZE = 10 * 1024 * 1024  # 10 MiB
_SECP256K1_ORDER = 0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFEBAAEDCE6AF48A03BBFD25E8CD0364141


def _sha1_file(path: Path) -> str:
    digest = hashlib.sha1()
    with path.open("rb") as handle:
        while chunk := handle.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest().upper()


def _sign_web_device_session(device_id: str, user_id: str, nonce: str = "0") -> tuple[str, str]:
    """Generate (pub_key_hex, x_signature_hex) using secp256k1 for Aliyun Drive Web API create_session."""
    priv = ec.generate_private_key(ec.SECP256K1())
    pub_hex = priv.public_key().public_bytes(
        serialization.Encoding.X962,
        serialization.PublicFormat.UncompressedPoint,
    ).hex()
    message = f"{ALIYUN_WEB_APP_ID}:{device_id}:{user_id}:{nonce}".encode("utf-8")
    der_sig = priv.sign(message, ec.ECDSA(hashes.SHA256()))
    r, s = decode_dss_signature(der_sig)
    if s > _SECP256K1_ORDER // 2:
        s = _SECP256K1_ORDER - s
    sig_hex = f"{r:064x}{s:064x}01"
    return pub_hex, sig_hex


class AliyunDriveProvider(StorageProvider):
    """Aliyun Drive (阿里云盘) storage provider: zero-AppKey Web QR/Firefox mode + Official OpenAPI mode."""

    spec = ProviderSpec(
        id="aliyun_drive",
        name="阿里云盘",
        category="cloud_drive",
        description="支持「网页扫码 / Firefox 登录（免 AppKey）」和「官方 OpenAPI（Client ID + OAuth2）」两种模式，支持秒传与 10MB 分片断点续传。",
        auth_mode="oauth2",
        capabilities=ProviderCapabilities(
            multipart=True,
            resumable=True,
            browse_dirs=True,
            mkdir=True,
            oauth_authorize=True,
            oauth_qrcode=True,
            quota=True,
        ),
        oauth_help=(
            "免 AppKey 模式可直接点击「弹窗内扫码登录」用手机阿里云盘 App 扫码，或点「从本机 Firefox 读取登录态」自动获取；"
            "官方 OpenAPI 模式填写 Client ID 与 Client Secret 后使用官方 OAuth2 授权。"
        ),
        presets=[
            PresetSpec(
                id="aliyun_web_backup",
                name="阿里云盘 · 网页扫码（免 AppKey）",
                description="无需申请开放平台应用，直接弹窗内扫码或从本机 Firefox 读取登录态（备份盘）",
                values={"auth_type": "web", "drive_type": "backup", "base_path": "/teleop_datasets"},
            ),
            PresetSpec(
                id="aliyun_web_resource",
                name="阿里云盘 · 资源库（免 AppKey）",
                description="无需申请开放平台应用，直接弹窗内扫码或从本机 Firefox 读取登录态（资源库）",
                values={"auth_type": "web", "drive_type": "resource", "base_path": "/teleop_datasets"},
            ),
            PresetSpec(
                id="aliyun_openapi",
                name="阿里云盘 · 官方 OpenAPI（OAuth2）",
                description="使用阿里云盘开放平台 Client ID / Secret（官方 OAuth2）",
                values={"auth_type": "openapi", "drive_type": "backup", "base_path": "/teleop_datasets"},
            ),
        ],
        fields=[
            FieldSpec(
                name="auth_type",
                label="认证方式",
                type="select",
                default="openapi",
                options=[
                    {"value": "web", "label": "网页扫码 / Firefox 登录（免 AppKey）"},
                    {"value": "openapi", "label": "官方 OpenAPI（Client ID + Secret）"},
                ],
                advanced=True,
            ),
            FieldSpec(
                name="client_id",
                label="Client ID (App ID)",
                type="text",
                required=False,
                placeholder="阿里云盘开放平台 Client ID",
            ),
            FieldSpec(
                name="client_secret",
                label="Client Secret",
                type="password",
                secret=True,
                default="",
                placeholder="本地加密保存",
            ),
            FieldSpec(
                name="drive_type",
                label="空间类型",
                type="select",
                default="backup",
                options=[
                    {"value": "backup", "label": "备份盘 (默认)"},
                    {"value": "resource", "label": "资源库"},
                ],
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
                placeholder="留空自动使用当前服务回调地址",
                advanced=True,
            ),
            FieldSpec(
                name="manual_refresh_token",
                label="Refresh Token（可选，扫码/Firefox 读取会自动填充）",
                type="password",
                secret=True,
                default="",
                help="网页扫码或从 Firefox 自动读取后无需手填；也可直接粘贴 Refresh Token",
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

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._web_sig_device_id = ""
        self._web_signature = ""

    def _is_web_mode(self) -> bool:
        auth_type = str(self.config.get("auth_type") or "").strip().lower()
        if auth_type == "web":
            return True
        if auth_type == "openapi":
            return False
        if str(self.tokens.get("auth_type") or "").strip().lower() == "web":
            return True
        return not bool(str(self.config.get("client_id") or "").strip())

    def start_oauth(
        self, redirect_uri: str, state: str, *, mode: str = "authorize"
    ) -> dict[str, Any]:
        if self._is_web_mode():
            if mode == "web_portal":
                return {
                    "mode": "web_browser_portal",
                    "auth_url": "https://www.alipan.com/",
                    "redirect_uri": redirect_uri,
                    "manual_code_allowed": False,
                    "manual_token_allowed": True,
                    "message": (
                        "在弹出的阿里云盘主页（www.alipan.com）登录后，点击「从本机 Firefox 读取登录态」即可自动获取；"
                        "更推荐直接点击「弹窗内扫码登录」无需打开额外窗口。"
                    ),
                }
            # Default zero-AppKey mode: direct QR code login via passport.aliyundrive.com
            try:
                resp = requests.get(
                    f"{ALIYUN_WEB_PASSPORT}/newlogin/qrcode/generate.do",
                    params={
                        "appName": "aliyun_drive",
                        "fromSite": "52",
                        "appEntrance": "web",
                        "isMobile": "false",
                        "lang": "zh_CN",
                        "returnUrl": "",
                        "bizParams": "",
                        "_bx-v": "2.5.11",
                    },
                    headers={"User-Agent": ALIYUN_WEB_UA},
                    timeout=20,
                )
                payload = resp.json()
            except Exception as exc:
                raise StorageError("ALIYUN_QR_FAILED", f"获取阿里云盘网页登录二维码失败：{exc}", retryable=True) from exc
            data = (payload.get("content") or {}).get("data") or {}
            code_content = str(data.get("codeContent") or "").strip()
            t_val = str(data.get("t") or "").strip()
            ck_val = str(data.get("ck") or "").strip()
            if resp.status_code >= 400 or not (code_content and t_val and ck_val):
                raise StorageError(
                    "ALIYUN_QR_FAILED",
                    f"获取阿里云盘二维码失败：{payload.get('message') or resp.text[:160]}",
                )
            return {
                "mode": "qrcode",
                "web_qr": True,
                "t": t_val,
                "ck": ck_val,
                "qr_code_url": qr_svg_data_uri(code_content),
                "verification_uri": code_content,
                "interval": 2,
                "expires_in": 300,
                "message": "请使用手机阿里云盘 App 扫码并在手机端确认登录，无需 AppKey。",
            }

        client_id = str(self.config.get("client_id") or "").strip()
        client_secret = str(self.config.get("client_secret") or "").strip()
        if not client_id:
            raise StorageError("OAUTH_CONFIG_REQUIRED", "请先填写阿里云盘 Client ID")

        if mode == "qrcode":
            if not client_secret:
                raise StorageError("OAUTH_CONFIG_REQUIRED", "官方 OpenAPI 扫码登录需要填写 Client Secret")
            try:
                resp = requests.post(
                    f"{ALIYUN_OPENAPI}/oauth/authorize/qrcode",
                    json={
                        "client_id": client_id,
                        "client_secret": client_secret,
                        "scopes": ["user:base", "file:all:read", "file:all:write"],
                    },
                    timeout=20,
                )
                data = resp.json()
            except Exception as exc:
                raise StorageError("ALIYUN_QR_FAILED", f"获取阿里云盘登录二维码失败：{exc}", retryable=True) from exc
            if resp.status_code >= 400 or not data.get("sid"):
                raise StorageError(
                    "ALIYUN_QR_FAILED",
                    f"获取阿里云盘二维码失败：{data.get('message') or resp.text[:160]}",
                )
            return {
                "mode": "qrcode",
                "sid": data["sid"],
                "qr_code_url": data.get("qrCodeUrl") or "",
                "interval": 2,
                "expires_in": 300,
            }

        resolved_redirect = str(self.config.get("redirect_uri_override") or "").strip() or redirect_uri
        params = {
            "client_id": client_id,
            "redirect_uri": resolved_redirect,
            "scope": "user:base,file:all:read,file:all:write",
            "response_type": "code",
            "state": state,
        }
        return {
            "mode": "authorize",
            "auth_url": f"{ALIYUN_OPENAPI}/oauth/authorize?{urlencode(params)}",
            "redirect_uri": resolved_redirect,
            "manual_code_allowed": True,
        }

    def poll_oauth(self, session_data: dict[str, Any]) -> dict[str, Any]:
        if session_data.get("web_qr") or (session_data.get("t") and session_data.get("ck")):
            t_val = str(session_data.get("t") or "")
            ck_val = str(session_data.get("ck") or "")
            try:
                resp = requests.post(
                    f"{ALIYUN_WEB_PASSPORT}/newlogin/qrcode/query.do",
                    params={"appName": "aliyun_drive", "fromSite": "52", "_bx-v": "2.5.11"},
                    data={
                        "t": t_val,
                        "ck": ck_val,
                        "appName": "aliyun_drive",
                        "appEntrance": "web",
                        "isMobile": "false",
                        "lang": "zh_CN",
                        "returnUrl": "",
                        "navlanguage": "zh-CN",
                        "bizParams": "",
                    },
                    headers={"User-Agent": ALIYUN_WEB_UA},
                    timeout=15,
                )
                payload = resp.json()
            except Exception as exc:
                raise StorageError("ALIYUN_QR_POLL_FAILED", f"查询阿里云盘扫码状态失败：{exc}", retryable=True) from exc
            data = (payload.get("content") or {}).get("data") or {}
            qr_status = str(data.get("qrCodeStatus") or "").upper()
            if qr_status == "CONFIRMED":
                biz_raw = str(data.get("bizExt") or "")
                try:
                    biz_obj = json.loads(base64.b64decode(biz_raw).decode("utf-8"))
                except Exception as exc:
                    raise StorageError("ALIYUN_QR_DECODE_FAILED", f"解析阿里云盘扫码结果失败：{exc}") from exc
                pds = biz_obj.get("pds_login_result") or {}
                refresh_tok = str(pds.get("refreshToken") or "").strip()
                access_tok = str(pds.get("accessToken") or "").strip()
                if not (refresh_tok or access_tok):
                    raise StorageError("ALIYUN_QR_NO_TOKEN", "扫码已确认但未返回有效令牌，请重试")
                tokens = {
                    "auth_type": "web",
                    "access_token": access_tok,
                    "refresh_token": refresh_tok,
                    "expires_at": int(time.time()) + int(pds.get("expiresIn") or 7200),
                    "backup_drive_id": str(pds.get("defaultDriveId") or "").strip(),
                    "user_id": str(pds.get("userId") or "").strip(),
                    "user_name": str(pds.get("nickName") or pds.get("userName") or "").strip(),
                    "device_id": str(pds.get("deviceId") or "").strip() or uuid.uuid4().hex,
                }
                self._save_tokens(tokens)
                return {"status": "authorized", "tokens": tokens}
            if qr_status in ("EXPIRED", "CANCELED"):
                return {"status": "expired", "message": "二维码已过期或取消，请重新获取"}
            return {
                "status": "pending",
                "raw_status": qr_status,
                "message": "已扫码，请在手机阿里云盘 App 点击「确认登录」…" if qr_status == "SCANED" else "等待使用手机阿里云盘 App 扫码…",
            }

        sid = str(session_data.get("sid") or "")
        if not sid:
            raise StorageError("ALIYUN_QR_INVALID", "缺少二维码会话 ID")
        try:
            resp = requests.get(f"{ALIYUN_OPENAPI}/oauth/qrcode/{sid}/status", timeout=15)
            data = resp.json()
        except Exception as exc:
            raise StorageError("ALIYUN_QR_POLL_FAILED", f"查询扫码状态失败：{exc}", retryable=True) from exc
        status = str(data.get("status") or "")
        if status == "LoginSuccess" and data.get("authCode"):
            tokens = self.exchange_oauth_code(data["authCode"], "")
            return {"status": "authorized", "tokens": tokens}
        if status == "QRCodeExpired":
            return {"status": "expired", "message": "二维码已过期，请重新获取"}
        return {
            "status": "pending",
            "raw_status": status,
            "message": "已扫码，请在手机端确认授权" if status == "ScanSuccess" else "等待使用阿里云盘 App 扫码…",
        }

    def exchange_oauth_code(self, code: str, redirect_uri: str) -> dict[str, Any]:
        client_id = str(self.config.get("client_id") or "").strip()
        client_secret = str(self.config.get("client_secret") or "").strip()
        if not client_id or not client_secret:
            raise StorageError("OAUTH_CONFIG_REQUIRED", "需要 Client ID 与 Client Secret 才能换取令牌")
        try:
            resp = requests.post(
                f"{ALIYUN_OPENAPI}/oauth/access_token",
                json={
                    "client_id": client_id,
                    "client_secret": client_secret,
                    "grant_type": "authorization_code",
                    "code": code.strip(),
                },
                timeout=20,
            )
            data = resp.json()
        except Exception as exc:
            raise StorageError("ALIYUN_OAUTH_FAILED", f"换取阿里云盘令牌失败：{exc}", retryable=True) from exc
        if resp.status_code >= 400 or not data.get("access_token"):
            raise StorageError(
                "ALIYUN_OAUTH_FAILED",
                f"换取阿里云盘令牌失败：{data.get('message') or data.get('code') or resp.text[:160]}",
            )
        tokens = {
            "auth_type": "openapi",
            "access_token": data["access_token"],
            "refresh_token": data.get("refresh_token", ""),
            "expires_at": int(time.time()) + int(data.get("expires_in", 7200)),
        }
        self._save_tokens(tokens)
        return tokens

    def refresh_oauth(self) -> dict[str, Any]:
        refresh_token = str(
            self.tokens.get("refresh_token") or self.config.get("manual_refresh_token") or ""
        ).strip()
        if self._is_web_mode():
            if not refresh_token:
                raise StorageError("OAUTH_LOGIN_REQUIRED", "阿里云盘登录已过期，请重新扫码或从本机 Firefox 读取登录态")
            try:
                resp = requests.post(
                    f"{ALIYUN_WEB_AUTH}/v2/account/token",
                    json={"grant_type": "refresh_token", "refresh_token": refresh_token},
                    headers={
                        "User-Agent": ALIYUN_WEB_UA,
                        "Referer": "https://www.alipan.com/",
                        "Origin": "https://www.alipan.com",
                    },
                    timeout=20,
                )
                data = resp.json() if resp.content else {}
            except Exception as exc:
                raise StorageError("ALIYUN_REFRESH_FAILED", f"刷新阿里云盘网页令牌失败：{exc}", retryable=True) from exc
            if resp.status_code >= 400 or not data.get("access_token"):
                raise StorageError(
                    "ALIYUN_REFRESH_FAILED",
                    f"刷新阿里云盘网页令牌失败：{data.get('message') or data.get('code') or resp.text[:160]}",
                )
            tokens = {
                **self.tokens,
                "auth_type": "web",
                "access_token": data["access_token"],
                "refresh_token": data.get("refresh_token") or refresh_token,
                "expires_at": int(time.time()) + int(data.get("expires_in") or 7200),
                "backup_drive_id": str(data.get("default_drive_id") or self.tokens.get("backup_drive_id") or "").strip(),
                "user_id": str(data.get("user_id") or self.tokens.get("user_id") or "").strip(),
                "user_name": str(data.get("nick_name") or data.get("user_name") or self.tokens.get("user_name") or "").strip(),
                "device_id": str(data.get("device_id") or self.tokens.get("device_id") or "").strip() or uuid.uuid4().hex,
            }
            self._web_signature = ""
            self._save_tokens(tokens)
            return tokens

        client_id = str(self.config.get("client_id") or "").strip()
        client_secret = str(self.config.get("client_secret") or "").strip()
        if not (refresh_token and client_id and client_secret):
            raise StorageError("OAUTH_LOGIN_REQUIRED", "阿里云盘令牌已过期，请点击「登录授权」")
        try:
            resp = requests.post(
                f"{ALIYUN_OPENAPI}/oauth/access_token",
                json={
                    "client_id": client_id,
                    "client_secret": client_secret,
                    "grant_type": "refresh_token",
                    "refresh_token": refresh_token,
                },
                timeout=20,
            )
            data = resp.json()
        except Exception as exc:
            raise StorageError("ALIYUN_REFRESH_FAILED", f"刷新阿里云盘令牌失败：{exc}", retryable=True) from exc
        if resp.status_code >= 400 or not data.get("access_token"):
            raise StorageError(
                "ALIYUN_REFRESH_FAILED",
                f"刷新阿里云盘令牌失败：{data.get('message') or resp.text[:160]}",
            )
        tokens = {
            **self.tokens,
            "auth_type": "openapi",
            "access_token": data["access_token"],
            "refresh_token": data.get("refresh_token") or refresh_token,
            "expires_at": int(time.time()) + int(data.get("expires_in", 7200)),
        }
        self._save_tokens(tokens)
        return tokens

    def _access_token(self) -> str:
        token = str(
            self.tokens.get("access_token") or self.config.get("manual_access_token") or ""
        ).strip()
        expires_at = int(self.tokens.get("expires_at") or 0)
        can_refresh = bool(
            (self.tokens.get("refresh_token") or self.config.get("manual_refresh_token"))
            and (self._is_web_mode() or (self.config.get("client_id") and self.config.get("client_secret")))
        )
        if token and expires_at and time.time() >= expires_at - 180 and can_refresh:
            token = self.refresh_oauth()["access_token"]
        if not token:
            if can_refresh:
                return self.refresh_oauth()["access_token"]
            raise StorageError("OAUTH_LOGIN_REQUIRED", "尚未登录阿里云盘，请点击「弹窗内扫码登录」或「从本机 Firefox 读取登录态」")
        return token

    def _ensure_web_session(self, token: str, *, force: bool = False) -> tuple[str, str]:
        device_id = str(self.tokens.get("device_id") or self._web_sig_device_id or "").strip()
        if not device_id:
            device_id = uuid.uuid4().hex
        user_id = str(self.tokens.get("user_id") or "").strip()
        if not force and self._web_signature and self._web_sig_device_id == device_id:
            return device_id, self._web_signature

        # Fetch user_id once if missing (e.g. imported bare access_token)
        if not user_id:
            try:
                u_resp = requests.post(
                    f"{ALIYUN_WEB_API}/v2/user/get",
                    headers={
                        "Authorization": f"Bearer {token}",
                        "Content-Type": "application/json",
                        "User-Agent": ALIYUN_WEB_UA,
                        "Referer": "https://www.alipan.com/",
                        "Origin": "https://www.alipan.com",
                    },
                    json={},
                    timeout=15,
                )
                u_data = u_resp.json() if u_resp.content else {}
                user_id = str(u_data.get("user_id") or "").strip()
            except Exception:
                user_id = ""

        pub_hex, sig_hex = _sign_web_device_session(device_id, user_id, "0")
        try:
            requests.post(
                f"{ALIYUN_WEB_API}/users/v1/users/device/create_session",
                headers={
                    "Authorization": f"Bearer {token}",
                    "Content-Type": "application/json",
                    "User-Agent": ALIYUN_WEB_UA,
                    "Referer": "https://www.alipan.com/",
                    "Origin": "https://www.alipan.com",
                    "x-canary": "client=web,app=adrive,version=v4.9.0",
                    "x-device-id": device_id,
                    "x-signature": sig_hex,
                },
                json={
                    "deviceName": "Chrome浏览器",
                    "modelName": "Linux网页版",
                    "nonce": "0",
                    "pubKey": pub_hex,
                },
                timeout=15,
            )
        except Exception:
            pass
        self._web_sig_device_id = device_id
        self._web_signature = sig_hex
        if user_id and self.tokens.get("user_id") != user_id:
            self._save_tokens({**self.tokens, "user_id": user_id, "device_id": device_id})
        return device_id, sig_hex

    def _endpoint(self, op: str) -> str:
        if self._is_web_mode():
            return {
                "drive_info": "/v2/user/get",
                "space_info": "/v2/databox/get_personal_info",
                "list": "/adrive/v3/file/list",
                "create": "/adrive/v2/file/createWithFolders",
                "upload_url": "/v2/file/get_upload_url",
                "complete": "/v2/file/complete",
            }[op]
        return {
            "drive_info": "/adrive/v1.0/user/getDriveInfo",
            "space_info": "/adrive/v1.0/user/getSpaceInfo",
            "list": "/adrive/v1.0/openFile/list",
            "create": "/adrive/v1.0/openFile/create",
            "upload_url": "/adrive/v1.0/openFile/getUploadUrl",
            "complete": "/adrive/v1.0/openFile/complete",
        }[op]

    def _post(self, endpoint: str, payload: dict[str, Any], *, timeout: int = 30, allow_refresh: bool = True) -> dict[str, Any]:
        token = self._access_token()
        web_mode = self._is_web_mode()
        base_url = ALIYUN_WEB_API if web_mode else ALIYUN_OPENAPI
        headers: dict[str, str] = {
            "Authorization": f"Bearer {token}",
            "Content-Type": "application/json",
        }
        if web_mode:
            headers.update(
                {
                    "User-Agent": ALIYUN_WEB_UA,
                    "Referer": "https://www.alipan.com/",
                    "Origin": "https://www.alipan.com",
                    "x-canary": "client=web,app=adrive,version=v4.9.0",
                }
            )
            if endpoint != "/v2/user/get":
                dev_id, sig = self._ensure_web_session(token)
                headers["x-device-id"] = dev_id
                headers["x-signature"] = sig
        try:
            resp = requests.post(
                f"{base_url}{endpoint}",
                headers=headers,
                json=payload,
                timeout=timeout,
            )
            data = resp.json() if resp.content else {}
        except Exception as exc:
            raise StorageError("ALIYUN_NETWORK_ERROR", f"请求阿里云盘失败：{exc}", retryable=True) from exc
        err_code = str(data.get("code") or "")
        if web_mode and allow_refresh and err_code in ("DeviceSessionSignatureInvalid", "UserDeviceOffline"):
            self._ensure_web_session(token, force=True)
            return self._post(endpoint, payload, timeout=timeout, allow_refresh=False)
        if resp.status_code == 401 and allow_refresh and (
            self.tokens.get("refresh_token") or self.config.get("manual_refresh_token")
        ):
            self.refresh_oauth()
            return self._post(endpoint, payload, timeout=timeout, allow_refresh=False)
        if resp.status_code >= 400:
            raise StorageError(
                f"ALIYUN_HTTP_{resp.status_code}",
                f"阿里云盘接口错误（{err_code or resp.status_code}）：{data.get('message') or resp.text[:160]}",
                retryable=resp.status_code in (429,) or resp.status_code >= 500,
            )
        return data

    def _drive_id(self) -> str:
        drive_type = str(self.config.get("drive_type") or "backup")
        cached_key = f"{drive_type}_drive_id"
        if self.tokens.get(cached_key):
            return str(self.tokens[cached_key])
        info = self._post(self._endpoint("drive_info"), {})
        drive_id = (
            info.get("resource_drive_id")
            if drive_type == "resource"
            else info.get("backup_drive_id") or info.get("default_drive_id")
        )
        if not drive_id:
            raise StorageError("ALIYUN_DRIVE_NOT_FOUND", "未能获取阿里云盘空间 ID")
        patch = {
            **self.tokens,
            cached_key: drive_id,
            "user_name": info.get("nick_name") or info.get("name") or info.get("user_name") or "",
        }
        if info.get("user_id"):
            patch["user_id"] = str(info["user_id"])
        self._save_tokens(patch)
        return str(drive_id)

    def _resolve_folder_id(self, remote_path: str, *, create_missing: bool = False) -> str:
        clean = normalize_remote_path(remote_path, leading_slash=False)
        if not clean:
            return "root"
        drive_id = self._drive_id()
        parent_id = "root"
        for segment in clean.split("/"):
            found = None
            marker = ""
            while True:
                body: dict[str, Any] = {
                    "drive_id": drive_id,
                    "parent_file_id": parent_id,
                    "limit": 100,
                    "type": "folder",
                }
                if marker:
                    body["marker"] = marker
                listing = self._post(self._endpoint("list"), body)
                for item in listing.get("items") or []:
                    if item.get("name") == segment and item.get("type") == "folder":
                        found = item.get("file_id")
                        break
                if found or not listing.get("next_marker"):
                    break
                marker = listing["next_marker"]
            if found:
                parent_id = str(found)
            elif create_missing:
                created = self._post(
                    self._endpoint("create"),
                    {
                        "drive_id": drive_id,
                        "parent_file_id": parent_id,
                        "name": segment,
                        "type": "folder",
                        "check_name_mode": "refuse",
                    },
                )
                parent_id = str(created.get("file_id") or "")
                if not parent_id:
                    raise StorageError("ALIYUN_MKDIR_FAILED", f"创建阿里云盘目录 {segment} 失败")
            else:
                return ""
        return parent_id

    def test_connection(self) -> ConnectionResult:
        info = self._post(self._endpoint("drive_info"), {})
        space = self._post(self._endpoint("space_info"), {})
        personal = space.get("personal_space_info") or {}
        used = personal.get("used_size")
        total = personal.get("total_size")
        drive_type = str(self.config.get("drive_type") or "backup")
        drive_id = (
            info.get("resource_drive_id")
            if drive_type == "resource"
            else info.get("backup_drive_id") or info.get("default_drive_id")
        )
        patch = {**self.tokens}
        if drive_id:
            patch[f"{drive_type}_drive_id"] = drive_id
        if info.get("user_id"):
            patch["user_id"] = str(info["user_id"])
        if patch != self.tokens:
            self._save_tokens(patch)
        name = str(
            info.get("nick_name")
            or info.get("name")
            or info.get("user_name")
            or info.get("user_id")
            or "阿里云盘用户"
        )
        label = "资源库" if drive_type == "resource" else "备份盘"
        mode_tag = "网页扫码" if self._is_web_mode() else "OpenAPI"
        return ConnectionResult(
            ok=True,
            account=f"{name} ({label} · {mode_tag})",
            quota_used=int(used) if used is not None else None,
            quota_total=int(total) if total is not None else None,
            message=f"已连接阿里云盘：{name}（{label}）",
        )

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        clean = normalize_remote_path(remote_path, leading_slash=True)
        folder_id = self._resolve_folder_id(clean, create_missing=False)
        if not folder_id:
            return []
        drive_id = self._drive_id()
        listing = self._post(
            self._endpoint("list"),
            {"drive_id": drive_id, "parent_file_id": folder_id, "limit": 200},
        )
        entries: list[RemoteEntry] = []
        base = "" if clean == "/" else clean.rstrip("/")
        for item in listing.get("items") or []:
            name = str(item.get("name") or "")
            if not name:
                continue
            is_dir = item.get("type") == "folder"
            entries.append(
                RemoteEntry(
                    name=name,
                    path=f"{base}/{name}",
                    is_dir=is_dir,
                    size=0 if is_dir else int(item.get("size") or 0),
                    modified_at=str(item.get("updated_at") or ""),
                )
            )
        entries.sort(key=lambda e: (not e.is_dir, e.name.lower()))
        return entries

    def ensure_dir(self, remote_path: str) -> None:
        self._resolve_folder_id(remote_path, create_missing=True)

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
        parent_path, filename = clean.rsplit("/", 1)
        parent_id = self._resolve_folder_id(parent_path or "/", create_missing=True)
        drive_id = self._drive_id()
        size = local_path.stat().st_size
        num_parts = max(1, (size + ALIYUN_PART_SIZE - 1) // ALIYUN_PART_SIZE)

        state = dict(checkpoint or {})
        file_id = str(state.get("file_id") or "")
        upload_id = str(state.get("upload_id") or "")
        part_urls: dict[str, str] = dict(state.get("part_urls") or {})
        uploaded_parts: set[int] = set(int(i) for i in (state.get("uploaded_parts") or []))

        if not (file_id and upload_id and part_urls):
            content_hash = _sha1_file(local_path)
            create_payload: dict[str, Any] = {
                "drive_id": drive_id,
                "parent_file_id": parent_id,
                "name": filename,
                "type": "file",
                "check_name_mode": "auto_rename",
                "size": size,
                "content_hash": content_hash,
                "content_hash_name": "sha1",
                "part_info_list": [{"part_number": i} for i in range(1, num_parts + 1)],
            }
            created = self._post(self._endpoint("create"), create_payload, timeout=60)
            file_id = str(created.get("file_id") or "")
            upload_id = str(created.get("upload_id") or "")
            if created.get("rapid_upload") is True:
                if progress_cb:
                    progress_cb(size, size)
                return UploadResult(remote_path=clean, size=size, etag=content_hash)
            part_urls = {
                str(p["part_number"]): p["upload_url"]
                for p in (created.get("part_info_list") or [])
                if p.get("upload_url")
            }
            uploaded_parts = set()
            if save_checkpoint:
                save_checkpoint(
                    {
                        "file_id": file_id,
                        "upload_id": upload_id,
                        "part_urls": part_urls,
                        "uploaded_parts": [],
                    }
                )

        bytes_done = sum(
            min(ALIYUN_PART_SIZE, max(0, size - (part_num - 1) * ALIYUN_PART_SIZE))
            for part_num in uploaded_parts
        )
        if progress_cb:
            progress_cb(bytes_done, size)

        with local_path.open("rb") as handle:
            for part_num in range(1, num_parts + 1):
                self._check_abort(cancel_event, pause_event)
                if part_num in uploaded_parts:
                    continue
                url = part_urls.get(str(part_num))
                if not url:
                    refreshed = self._post(
                        self._endpoint("upload_url"),
                        {
                            "drive_id": drive_id,
                            "file_id": file_id,
                            "upload_id": upload_id,
                            "part_info_list": [{"part_number": i} for i in range(part_num, num_parts + 1)],
                        },
                    )
                    for item in refreshed.get("part_info_list") or []:
                        if item.get("upload_url"):
                            part_urls[str(item["part_number"])] = item["upload_url"]
                    url = part_urls.get(str(part_num), "")
                handle.seek((part_num - 1) * ALIYUN_PART_SIZE)
                chunk = handle.read(ALIYUN_PART_SIZE)
                try:
                    put_resp = requests.put(url, data=chunk, timeout=300)
                except requests.RequestException as exc:
                    raise StorageError(
                        "ALIYUN_PART_UPLOAD_FAILED",
                        f"阿里云盘分片 {part_num}/{num_parts} 上传失败：{exc}",
                        retryable=True,
                    ) from exc
                if put_resp.status_code >= 400:
                    raise StorageError(
                        f"ALIYUN_PART_HTTP_{put_resp.status_code}",
                        f"阿里云盘分片 {part_num} 返回 HTTP {put_resp.status_code}",
                        retryable=True,
                    )
                uploaded_parts.add(part_num)
                bytes_done = min(size, bytes_done + len(chunk))
                if save_checkpoint:
                    save_checkpoint(
                        {
                            "file_id": file_id,
                            "upload_id": upload_id,
                            "part_urls": part_urls,
                            "uploaded_parts": sorted(uploaded_parts),
                        }
                    )
                if progress_cb:
                    progress_cb(bytes_done, size)

        completed = self._post(
            self._endpoint("complete"),
            {"drive_id": drive_id, "file_id": file_id, "upload_id": upload_id},
            timeout=120,
        )
        return UploadResult(
            remote_path=clean,
            size=size,
            etag=str(completed.get("content_hash") or ""),
        )
