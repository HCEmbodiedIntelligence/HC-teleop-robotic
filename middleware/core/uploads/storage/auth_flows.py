"""OAuth2, device-code, QR-code, browser cookie, and local Firefox login flows for GenericUploadManager."""
from __future__ import annotations

import copy
import json
import os
import time
from typing import Any
from urllib.parse import parse_qs, urlsplit

from .base import StorageError
from .credentials import generate_token, mask_preview
from .jobs_store import _iso_now
from .registry import create_provider, get_provider_class

OAUTH_SESSION_TTL_SEC = 600

SERVER_OAUTH_ENV: dict[str, tuple[str, str]] = {
    "baidu_pan": ("HC_BAIDU_CLIENT_ID", "HC_BAIDU_CLIENT_SECRET"),
    "aliyun_drive": ("HC_ALIYUN_CLIENT_ID", "HC_ALIYUN_CLIENT_SECRET"),
    "onedrive": ("HC_ONEDRIVE_CLIENT_ID", "HC_ONEDRIVE_CLIENT_SECRET"),
}

WEB_LOGIN_PORTALS: dict[str, tuple[str, str]] = {
    "baidu_pan": (
        "https://pan.baidu.com/union/console/applist",
        "需要填写百度网盘开放平台 AppKey（建议同时填 SecretKey）才能发起官方 OAuth 扫码/网页登录并自动获取 Access Token；登录开放平台官网本身不会返回 Token。",
    ),
    "aliyun_drive": (
        "https://www.alipan.com/open",
        "需要填写阿里云盘开放平台 Client ID（扫码需同时填 Client Secret）才能发起官方授权并获取 Access Token。",
    ),
    "onedrive": (
        "https://portal.azure.com/#view/Microsoft_AAD_RegisteredApps/ApplicationsListBlade",
        "需要填写 Azure 应用注册的 Application (Client) ID 才能发起 OneDrive 设备码/网页登录并获取 Access Token。",
    ),
    "huggingface": (
        "https://huggingface.co/settings/tokens",
        "请在弹出的窗口登录 Hugging Face 并创建 Write 权限 Access Token，复制粘贴到下方后点击「保存登录」。",
    ),
}


def _server_oauth_defaults(provider_id: str) -> dict[str, str]:
    env_pair = SERVER_OAUTH_ENV.get(provider_id)
    if not env_pair:
        return {}
    cid = os.environ.get(env_pair[0], "").strip()
    csec = os.environ.get(env_pair[1], "").strip()
    out: dict[str, str] = {}
    if cid:
        out["client_id"] = cid
    if csec:
        out["client_secret"] = csec
    return out


def _parse_web_login_input(raw: str) -> dict[str, str]:
    """Extract OAuth code or access_token from a pasted redirect URL, query/fragment, or raw value."""
    text = str(raw or "").strip()
    if not text:
        return {}
    if text.lower().startswith("bearer "):
        token = text[7:].strip()
        return {"access_token": token} if token else {}

    parsed_params: dict[str, list[str]] = {}
    if (
        "://" in text
        or text.startswith(("?", "#"))
        or ("=" in text and ("&" in text or "access_token=" in text or "code=" in text))
    ):
        if "://" in text:
            parts = urlsplit(text)
            for chunk in (parts.query, parts.fragment):
                if chunk:
                    for key, vals in parse_qs(chunk, keep_blank_values=False).items():
                        parsed_params.setdefault(key, []).extend(vals)
        else:
            trimmed = text.lstrip("?#")
            parsed_params = parse_qs(trimmed, keep_blank_values=False)

    if parsed_params:
        out: dict[str, str] = {}
        for key in ("access_token", "refresh_token", "expires_in", "code", "state"):
            vals = parsed_params.get(key)
            if vals and vals[0].strip():
                out[key] = vals[0].strip()
        if out:
            return out

    return {"raw": text}


class StorageAuthFlowsMixin:
    """Manage OAuth2, QR-code, device-code, cookie, and local browser login sessions."""

    def _cleanup_oauth_sessions_locked(self) -> None:
        cutoff = time.time() - OAUTH_SESSION_TTL_SEC
        expired = [k for k, v in self._oauth_sessions.items() if v.get("created_at", 0) < cutoff]
        for k in expired:
            del self._oauth_sessions[k]

    def start_oauth(
        self, target_id: str, redirect_uri: str, *, mode: str = "authorize"
    ) -> dict[str, Any]:
        provider = self._build_provider(target_id)
        state = generate_token(24)
        session_info = provider.start_oauth(redirect_uri, state, mode=mode)
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            self._oauth_sessions[state] = {
                "state": state,
                "target_id": target_id,
                "redirect_uri": session_info.get("redirect_uri") or redirect_uri,
                "mode": session_info.get("mode", mode),
                "data": session_info,
                "created_at": time.time(),
            }
        public = {
            k: v for k, v in session_info.items() if k not in ("device_code", "t", "ck")
        }
        return {"state": state, **public}

    def poll_oauth(self, target_id: str, state: str) -> dict[str, Any]:
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(state)
            if not sess or sess.get("target_id") != target_id:
                raise StorageError("OAUTH_SESSION_EXPIRED", "登录会话已过期，请重新发起授权")
            data = dict(sess["data"])
        provider = self._build_provider(target_id)
        result = provider.poll_oauth(data)
        if result.get("status") == "authorized":
            with self._lock:
                self._oauth_sessions.pop(state, None)
            try:
                check = self.test_target(target_id)
            except StorageError as exc:
                check = {"ok": False, "message": exc.message}
            return {
                "status": "authorized",
                "target": self._public_target(self._state["targets"][target_id]),
                "check": check,
            }
        if result.get("status") == "expired":
            with self._lock:
                self._oauth_sessions.pop(state, None)
        return {k: v for k, v in result.items() if k != "tokens"}

    def exchange_oauth_code(
        self, target_id: str, code: str, *, state: str = "", redirect_uri: str = ""
    ) -> dict[str, Any]:
        if not str(code or "").strip():
            raise StorageError("OAUTH_CODE_REQUIRED", "请填写授权码 (Code)")
        resolved_redirect = redirect_uri
        with self._lock:
            if state and state in self._oauth_sessions:
                sess = self._oauth_sessions.pop(state)
                resolved_redirect = sess.get("redirect_uri") or resolved_redirect
        provider = self._build_provider(target_id)
        provider.exchange_oauth_code(code.strip(), resolved_redirect)
        try:
            check = self.test_target(target_id)
        except StorageError as exc:
            check = {"ok": False, "message": exc.message}
        with self._lock:
            target = self._public_target(self._state["targets"][target_id])
        return {"ok": True, "target": target, "check": check}

    def _consume_web_login_session(
        self, session_state: str, provider_id: str, *, consume: bool = True
    ) -> tuple[str, dict[str, Any], dict[str, Any] | None]:
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(session_state)
            if not sess:
                return "", {}, None
            if sess.get("provider_id") and sess["provider_id"] != provider_id:
                return "", {}, None
            tokens_enc = str(sess.get("tokens_enc") or "")
            patch_enc = str(sess.get("config_patch_enc") or "")
            config_patch = self._box.decrypt_dict(patch_enc) if patch_enc else {}
            check = copy.deepcopy(sess.get("check"))
            if consume:
                self._oauth_sessions.pop(session_state, None)
            return tokens_enc, config_patch, check

    def _merge_draft_config(
        self, provider_id: str, raw_config: dict[str, Any], target_id: str | None = None
    ) -> dict[str, Any]:
        cls = get_provider_class(provider_id)
        config = dict(raw_config or {})
        if target_id:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is not None and rec["provider"] == provider_id:
                    existing_plain = self._decrypt_target_config(rec)
                    for secret in cls.spec.secret_fields:
                        if not config.get(secret) and existing_plain.get(secret):
                            config[secret] = existing_plain[secret]
                    for key, val in existing_plain.items():
                        if key not in config or config[key] == "":
                            config[key] = val
        for key, val in _server_oauth_defaults(provider_id).items():
            if not config.get(key):
                config[key] = val
        return config

    def _test_provider_tokens(
        self, provider_id: str, config: dict[str, Any], tokens: dict[str, Any]
    ) -> dict[str, Any]:
        try:
            if provider_id == "huggingface" and not str(config.get("repo_id") or "").strip():
                import requests as _req

                endpoint = str(config.get("endpoint") or "https://huggingface.co").rstrip("/")
                tok = str(config.get("token") or tokens.get("access_token") or "").strip()
                resp = _req.get(
                    f"{endpoint}/api/whoami-v2",
                    headers={"Authorization": f"Bearer {tok}"},
                    timeout=15,
                )
                if resp.status_code >= 400:
                    raise StorageError(
                        "HF_AUTH_FAILED", f"Hugging Face 令牌校验失败（HTTP {resp.status_code}）"
                    )
                who = resp.json()
                acct = str(who.get("name") or who.get("fullname") or "Hugging Face")
                return {
                    "ok": True,
                    "account": acct,
                    "message": f"已验证 Hugging Face 账号：{acct}",
                    "checked_at": _iso_now(),
                }
            provider = create_provider(provider_id, config, tokens=tokens)
            res = provider.test_connection()
            return {**res.to_dict(), "checked_at": _iso_now()}
        except StorageError as exc:
            return {"ok": False, "message": exc.message, "code": exc.code, "checked_at": _iso_now()}
        except Exception as exc:
            return {"ok": False, "message": str(exc), "checked_at": _iso_now()}

    def start_web_login(
        self, payload: dict[str, Any], redirect_uri: str
    ) -> dict[str, Any]:
        """Start an embedded web/QR/device-code login session (works before or after saving target)."""
        if not isinstance(payload, dict):
            raise StorageError("REQUEST_INVALID", "请求格式无效")
        provider_id = str(payload.get("provider") or "").strip()
        target_id = str(payload.get("target_id") or "").strip() or None
        if target_id and not provider_id:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is None:
                    raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
                provider_id = rec["provider"]
        cls = get_provider_class(provider_id)
        if cls.spec.auth_mode not in ("oauth2", "token"):
            raise StorageError(
                "WEB_LOGIN_UNSUPPORTED", f"{cls.spec.name} 使用密钥/账号密码认证，无需网页登录"
            )

        config = self._merge_draft_config(provider_id, payload.get("config") or {}, target_id)
        mode = str(payload.get("mode") or "authorize").strip() or "authorize"
        state = generate_token(24)

        session_info: dict[str, Any]
        if cls.spec.auth_mode == "token":
            portal_url, portal_hint = WEB_LOGIN_PORTALS.get(provider_id, ("", ""))
            if provider_id == "huggingface":
                endpoint = str(config.get("endpoint") or "https://huggingface.co").rstrip("/")
                portal_url = f"{endpoint}/settings/tokens"
            session_info = {
                "mode": "web_portal",
                "auth_url": portal_url,
                "redirect_uri": redirect_uri,
                "manual_code_allowed": False,
                "manual_token_allowed": True,
                "message": portal_hint,
            }
        elif provider_id == "baidu_pan" and (
            str(config.get("auth_type") or "").strip().lower() == "cookie" or mode == "cookie"
        ):
            session_info = {
                "mode": "web_cookie_portal",
                "auth_url": "https://pan.baidu.com/",
                "redirect_uri": redirect_uri,
                "manual_code_allowed": False,
                "manual_token_allowed": True,
                "message": (
                    "请在弹出的百度网盘主页（pan.baidu.com）扫码或账号登录；登录后可直接点击「从本机 Firefox 读取登录态」或「保存登录」自动获取（无需手动 F12；远程访问也可手动粘贴 BDUSS）。"
                ),
            }
        elif provider_id == "aliyun_drive" and (
            str(config.get("auth_type") or "").strip().lower() == "web"
            or (
                str(config.get("auth_type") or "").strip().lower() != "openapi"
                and not str(config.get("client_id") or "").strip()
            )
        ):
            web_cfg = {**config, "auth_type": "web"}
            temp_provider = create_provider(provider_id, web_cfg)
            session_info = temp_provider.start_oauth(redirect_uri, state, mode=mode)
            session_info.setdefault("manual_token_allowed", True)
            config = web_cfg
        elif provider_id == "onedrive":
            temp_provider = create_provider(provider_id, config)
            session_info = temp_provider.start_oauth(redirect_uri, state, mode=mode)
            session_info.setdefault("manual_token_allowed", True)
        else:
            client_id = str(config.get("client_id") or "").strip()
            if not client_id:
                portal_url, portal_hint = WEB_LOGIN_PORTALS.get(provider_id, ("", ""))
                session_info = {
                    "mode": "setup_required",
                    "console_url": portal_url,
                    "redirect_uri": redirect_uri,
                    "needs_client_id": True,
                    "manual_code_allowed": False,
                    "manual_token_allowed": True,
                    "message": portal_hint,
                }
            else:
                temp_provider = create_provider(provider_id, config)
                session_info = temp_provider.start_oauth(redirect_uri, state, mode=mode)
                session_info.setdefault("manual_token_allowed", True)

        with self._lock:
            self._cleanup_oauth_sessions_locked()
            self._oauth_sessions[state] = {
                "state": state,
                "draft": target_id is None,
                "provider_id": provider_id,
                "target_id": target_id,
                "config_enc": self._box.encrypt_dict(config),
                "redirect_uri": session_info.get("redirect_uri") or redirect_uri,
                "mode": session_info.get("mode", mode),
                "data": session_info,
                "tokens_enc": "",
                "config_patch_enc": "",
                "status": "pending",
                "check": None,
                "created_at": time.time(),
            }
        public = {k: v for k, v in session_info.items() if k not in ("device_code", "t", "ck")}
        return {"state": state, "provider": provider_id, **public}

    def poll_web_login(self, state: str) -> dict[str, Any]:
        """Poll a web/QR/device-code login session (draft or saved target)."""
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(state)
            if not sess:
                raise StorageError("OAUTH_SESSION_EXPIRED", "登录会话已过期，请重新打开网页登录")
            if sess.get("status") == "authorized" and (
                sess.get("tokens_enc") or sess.get("config_patch_enc")
            ):
                tokens = self._box.decrypt_dict(sess["tokens_enc"]) if sess.get("tokens_enc") else {}
                patch = (
                    self._box.decrypt_dict(sess["config_patch_enc"])
                    if sess.get("config_patch_enc")
                    else {}
                )
                tok = str(tokens.get("access_token") or patch.get("token") or "")
                return {
                    "status": "authorized",
                    "state": state,
                    "has_access_token": bool(tok),
                    "token_preview": mask_preview(tok) if tok else "",
                    "expires_at": tokens.get("expires_at"),
                    "check": copy.deepcopy(sess.get("check")),
                }
            mode = sess.get("mode")
            provider_id = sess.get("provider_id") or ""
            target_id = sess.get("target_id")
            config_enc = sess.get("config_enc") or ""
            data = dict(sess.get("data") or {})

        if mode not in ("qrcode", "device_code"):
            return {"status": "pending", "state": state, "message": "等待在内置登录窗口完成登录…"}

        if target_id:
            return self.poll_oauth(target_id, state)

        config = self._box.decrypt_dict(config_enc) if config_enc else {}
        captured: dict[str, Any] = {}

        def _capture(new_tokens: dict[str, Any]) -> None:
            captured.update(new_tokens)

        provider = create_provider(provider_id, config, on_tokens_updated=_capture)
        result = provider.poll_oauth(data)
        if result.get("status") == "authorized":
            tokens = captured or dict(result.get("tokens") or {})
            check = self._test_provider_tokens(provider_id, config, tokens)
            tok = str(tokens.get("access_token") or "")
            patch_enc = ""
            if provider_id == "aliyun_drive" and tokens.get("auth_type") == "web":
                patch_enc = self._box.encrypt_dict({"auth_type": "web"})
            with self._lock:
                if state in self._oauth_sessions:
                    self._oauth_sessions[state]["tokens_enc"] = self._box.encrypt_dict(tokens)
                    if patch_enc:
                        self._oauth_sessions[state]["config_patch_enc"] = patch_enc
                    self._oauth_sessions[state]["status"] = "authorized"
                    self._oauth_sessions[state]["check"] = check
            return {
                "status": "authorized",
                "state": state,
                "has_access_token": bool(tok),
                "token_preview": mask_preview(tok) if tok else "",
                "expires_at": tokens.get("expires_at"),
                "check": check,
            }
        if result.get("status") == "expired":
            with self._lock:
                self._oauth_sessions.pop(state, None)
        return {k: v for k, v in result.items() if k != "tokens"}

    def _save_token_provider_login(
        self,
        *,
        provider_id: str,
        target_id: str | None,
        state: str,
        config: dict[str, Any],
        resolved_redirect: str,
        access_token: str,
        raw_input: str,
        existing_patch: dict[str, Any],
        wants_local_import: bool,
        allow_local_browser_import: bool,
    ) -> dict[str, Any]:
        imported_from = ""
        token_val = (
            access_token
            or raw_input
            or str(config.get("token") or existing_patch.get("token") or "").strip()
        )
        if wants_local_import and provider_id == "huggingface":
            if not allow_local_browser_import:
                raise StorageError(
                    "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                    "仅允许在本机浏览器访问控制台时从本机读取令牌；远程访问请手动粘贴 Access Token。",
                    status=403,
                )
            from .firefox_cookies import read_local_huggingface_token

            imported_from, token_val = read_local_huggingface_token()
        if not token_val:
            raise StorageError(
                "WEB_LOGIN_TOKEN_REQUIRED",
                "请先点击「从本机自动读取登录态」，或在打开的令牌页生成 Access Token 粘贴到下方后再点击「保存登录」",
            )
        config["token"] = token_val
        check = self._test_provider_tokens(provider_id, config, {})
        if wants_local_import and not check.get("ok"):
            raise StorageError(
                "HF_AUTH_FAILED",
                check.get("message") or "本机 Hugging Face 令牌校验失败，请重新生成或登录 huggingface-cli",
            )
        if not state:
            state = generate_token(24)
        patch_enc = self._box.encrypt_dict({"token": token_val})
        target_out = None
        with self._lock:
            self._oauth_sessions[state] = {
                "state": state,
                "draft": target_id is None,
                "provider_id": provider_id,
                "target_id": target_id,
                "config_enc": self._box.encrypt_dict(config),
                "redirect_uri": resolved_redirect,
                "mode": "web_portal",
                "data": {},
                "tokens_enc": "",
                "config_patch_enc": patch_enc,
                "status": "authorized",
                "check": check,
                "created_at": time.time(),
            }
            if target_id and target_id in self._state["targets"]:
                rec = self._state["targets"][target_id]
                rec["config"]["token"] = self._box.encrypt_str(token_val)
                rec["last_check"] = check
                rec["updated_at"] = _iso_now()
                self._save_state_locked()
                target_out = self._public_target(rec)
        return {
            "ok": True,
            "state": state,
            "imported_from": imported_from,
            "has_access_token": True,
            "token_preview": mask_preview(token_val),
            "check": check,
            "target": target_out,
        }

    def _save_baidu_cookie_login(
        self,
        *,
        provider_id: str,
        target_id: str | None,
        state: str,
        config: dict[str, Any],
        resolved_redirect: str,
        raw_input_text: str,
        existing_tokens: dict[str, Any],
        wants_local_import: bool,
        allow_local_browser_import: bool,
    ) -> dict[str, Any]:
        from .providers.baidu_pan import normalize_baidu_cookie

        cookie_hdr = ""
        bduss = ""
        check: dict[str, Any] = {}
        imported_from = ""

        if wants_local_import:
            if not allow_local_browser_import:
                raise StorageError(
                    "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                    "仅允许在本机浏览器访问控制台时从本机 Firefox 导入登录态；远程访问请手动粘贴 BDUSS。",
                    status=403,
                )
            from .firefox_cookies import read_local_firefox_baidu_cookies

            candidates = read_local_firefox_baidu_cookies()
            last_err = ""
            for profile_name, cand_hdr, cand_bduss in candidates:
                cand_cfg = {**config, "auth_type": "cookie", "web_cookie": cand_hdr}
                cand_check = self._test_provider_tokens(
                    provider_id, cand_cfg, {"web_cookie": cand_hdr}
                )
                if cand_check.get("ok"):
                    cookie_hdr, bduss, check = cand_hdr, cand_bduss, cand_check
                    imported_from = f"Firefox ({profile_name})"
                    break
                last_err = str(cand_check.get("message") or "")
            if not (cookie_hdr and bduss):
                raise StorageError(
                    "BAIDU_COOKIE_INVALID",
                    last_err
                    or "从本机 Firefox 读取到的百度网盘 Cookie 已过期，请先在 Firefox 重新扫码登录 pan.baidu.com 后重试",
                )
        else:
            candidate = (
                raw_input_text
                or str(config.get("web_cookie") or existing_tokens.get("web_cookie") or "").strip()
            )
            cookie_hdr, bduss = normalize_baidu_cookie(candidate)
            if not (cookie_hdr and bduss):
                raise StorageError(
                    "BAIDU_COOKIE_REQUIRED",
                    "请先在百度网盘主页（pan.baidu.com）登录，再点「从本机 Firefox 读取登录态」或手动粘贴 BDUSS 后点击「保存登录」",
                )
            cookie_cfg = {**config, "auth_type": "cookie", "web_cookie": cookie_hdr}
            check = self._test_provider_tokens(provider_id, cookie_cfg, {"web_cookie": cookie_hdr})
            if not check.get("ok"):
                raise StorageError(
                    "BAIDU_COOKIE_INVALID",
                    check.get("message") or "百度网盘 BDUSS / Cookie 校验失败，请确认已登录并复制完整值",
                )

        cookie_cfg = {**config, "auth_type": "cookie", "web_cookie": cookie_hdr}
        cookie_tokens = {"web_cookie": cookie_hdr}
        if not state:
            state = generate_token(24)
        tokens_enc = self._box.encrypt_dict(cookie_tokens)
        patch_enc = self._box.encrypt_dict({"auth_type": "cookie", "web_cookie": cookie_hdr})
        target_out = None
        with self._lock:
            self._oauth_sessions[state] = {
                "state": state,
                "draft": target_id is None,
                "provider_id": provider_id,
                "target_id": target_id,
                "config_enc": self._box.encrypt_dict(cookie_cfg),
                "redirect_uri": resolved_redirect,
                "mode": "web_cookie_portal",
                "data": {},
                "tokens_enc": tokens_enc,
                "config_patch_enc": patch_enc,
                "status": "authorized",
                "check": check,
                "created_at": time.time(),
            }
            if target_id and target_id in self._state["targets"]:
                rec = self._state["targets"][target_id]
                rec["config"]["auth_type"] = "cookie"
                rec["config"]["web_cookie"] = self._box.encrypt_str(cookie_hdr)
                rec["tokens_enc"] = tokens_enc
                rec["last_check"] = check
                rec["updated_at"] = _iso_now()
                self._save_state_locked()
                target_out = self._public_target(rec)
        return {
            "ok": True,
            "state": state,
            "auth_type": "cookie",
            "imported_from": imported_from,
            "has_access_token": True,
            "token_preview": f"BDUSS={mask_preview(bduss)}",
            "check": check,
            "target": target_out,
        }

    def _import_local_aliyun_login(
        self, provider_id: str, config: dict[str, Any], *, allow_local_browser_import: bool
    ) -> tuple[dict[str, Any], dict[str, Any], dict[str, Any], str, dict[str, Any]]:
        if not allow_local_browser_import:
            raise StorageError(
                "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                "仅允许在本机浏览器访问控制台时从本机 Firefox 导入登录态；远程访问请使用「弹窗内扫码登录」。",
                status=403,
            )
        from .firefox_cookies import read_local_firefox_alipan_tokens

        candidates = read_local_firefox_alipan_tokens()
        last_err = ""
        for profile_name, cand in candidates:
            cand_cfg = {**config, "auth_type": "web"}
            cand_tokens: dict[str, Any] = {
                "auth_type": "web",
                "refresh_token": cand.get("refresh_token", ""),
                "access_token": cand.get("access_token", ""),
                "backup_drive_id": cand.get("default_drive_id", ""),
                "resource_drive_id": cand.get("resource_drive_id", ""),
                "user_id": cand.get("user_id", ""),
                "user_name": cand.get("nick_name", ""),
                "device_id": cand.get("device_id", ""),
            }
            captured_cand: dict[str, Any] = dict(cand_tokens)
            try:
                prov = create_provider(
                    provider_id,
                    cand_cfg,
                    tokens=cand_tokens,
                    on_tokens_updated=captured_cand.update,
                )
                if not cand_tokens.get("access_token") and cand_tokens.get("refresh_token"):
                    prov.refresh_oauth()
                cand_check = prov.test_connection().to_dict()
                cand_check["checked_at"] = _iso_now()
                if cand_check.get("ok"):
                    return (
                        captured_cand,
                        cand_cfg,
                        {"auth_type": "web"},
                        f"Firefox ({profile_name})",
                        cand_check,
                    )
            except StorageError as exc:
                last_err = exc.message
            except Exception as exc:
                last_err = str(exc)
        raise StorageError(
            "ALIYUN_LOCAL_IMPORT_FAILED",
            last_err or "从本机 Firefox 读取到的阿里云盘登录态已失效，请直接点击「弹窗内扫码登录」",
        )

    def _import_local_onedrive_login(
        self, provider_id: str, config: dict[str, Any], *, allow_local_browser_import: bool
    ) -> tuple[dict[str, Any], dict[str, Any], str, dict[str, Any]]:
        if not allow_local_browser_import:
            raise StorageError(
                "LOCAL_BROWSER_IMPORT_FORBIDDEN",
                "仅允许在本机浏览器访问控制台时从本机读取登录态；远程访问请直接点击「设备码登录（免注册）」。",
                status=403,
            )
        from .firefox_cookies import read_local_onedrive_tokens

        candidates = read_local_onedrive_tokens()
        last_err = ""
        for src_label, cand in candidates:
            cand_cfg = dict(config)
            if cand.get("client_id") and not cand_cfg.get("client_id"):
                cand_cfg["client_id"] = cand["client_id"]
            if cand.get("client_secret") and not cand_cfg.get("client_secret"):
                cand_cfg["client_secret"] = cand["client_secret"]
            cand_tokens = {
                "access_token": cand.get("access_token", ""),
                "refresh_token": cand.get("refresh_token", ""),
                "client_id": cand.get("client_id", ""),
                "expires_at": cand.get("expires_at") or 0,
                "api_base": cand.get("api_base", ""),
                "drive_prefix": cand.get("drive_prefix", ""),
            }
            captured_cand = dict(cand_tokens)
            try:
                prov = create_provider(
                    provider_id,
                    cand_cfg,
                    tokens=cand_tokens,
                    on_tokens_updated=captured_cand.update,
                )
                cand_check = prov.test_connection().to_dict()
                cand_check["checked_at"] = _iso_now()
                if cand_check.get("ok"):
                    return captured_cand, cand_cfg, src_label, cand_check
            except StorageError as exc:
                last_err = exc.message
            except Exception as exc:
                last_err = str(exc)
        raise StorageError(
            "ONEDRIVE_LOCAL_IMPORT_FAILED",
            last_err or "本机未找到有效 OneDrive 令牌，请直接点击「设备码登录（免注册）」自动获取",
        )

    def save_web_login(
        self,
        payload: dict[str, Any],
        redirect_uri: str,
        *,
        allow_local_browser_import: bool = False,
    ) -> dict[str, Any]:
        """Confirm & save login from popup/QR/device-code/manual paste or local Firefox import."""
        if not isinstance(payload, dict):
            raise StorageError("REQUEST_INVALID", "请求格式无效")
        state = str(payload.get("state") or "").strip()
        target_id = str(payload.get("target_id") or "").strip() or None
        provider_id = str(payload.get("provider") or "").strip()

        sess: dict[str, Any] | None = None
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            if state and state in self._oauth_sessions:
                sess = copy.deepcopy(self._oauth_sessions[state])
                if not provider_id:
                    provider_id = str(sess.get("provider_id") or "")
                if not target_id:
                    target_id = sess.get("target_id")

        if target_id and not provider_id:
            with self._lock:
                rec = self._state["targets"].get(target_id)
                if rec is None:
                    raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
                provider_id = rec["provider"]
        cls = get_provider_class(provider_id)

        sess_cfg = (
            self._box.decrypt_dict(sess["config_enc"]) if sess and sess.get("config_enc") else {}
        )
        config = self._merge_draft_config(
            provider_id, {**sess_cfg, **(payload.get("config") or {})}, target_id
        )
        resolved_redirect = (
            str(payload.get("redirect_uri") or "").strip()
            or (sess.get("redirect_uri") if sess else "")
            or redirect_uri
        )

        parsed = _parse_web_login_input(str(payload.get("input_value") or ""))
        access_token = str(payload.get("access_token") or parsed.get("access_token") or "").strip()
        refresh_token = str(
            payload.get("refresh_token") or parsed.get("refresh_token") or ""
        ).strip()
        code = str(payload.get("code") or parsed.get("code") or "").strip()
        expires_in_raw = payload.get("expires_in") or parsed.get("expires_in")
        raw_input = str(parsed.get("raw") or "").strip()

        existing_tokens: dict[str, Any] = {}
        if sess and sess.get("tokens_enc"):
            existing_tokens = self._box.decrypt_dict(sess["tokens_enc"])
        existing_patch: dict[str, Any] = {}
        if sess and sess.get("config_patch_enc"):
            existing_patch = self._box.decrypt_dict(sess["config_patch_enc"])

        raw_input_text = str(payload.get("input_value") or "").strip()
        login_source = str(payload.get("source") or "").strip().lower()
        wants_local_import = login_source in ("firefox", "local") and not raw_input_text

        if cls.spec.auth_mode == "token":
            return self._save_token_provider_login(
                provider_id=provider_id,
                target_id=target_id,
                state=state,
                config=config,
                resolved_redirect=resolved_redirect,
                access_token=access_token,
                raw_input=raw_input,
                existing_patch=existing_patch,
                wants_local_import=wants_local_import,
                allow_local_browser_import=allow_local_browser_import,
            )

        is_baidu_cookie = provider_id == "baidu_pan" and (
            str(config.get("auth_type") or "").strip().lower() == "cookie"
            or (sess is not None and sess.get("mode") == "web_cookie_portal")
            or login_source in ("firefox", "local")
            or "BDUSS=" in raw_input_text
        )
        if is_baidu_cookie:
            return self._save_baidu_cookie_login(
                provider_id=provider_id,
                target_id=target_id,
                state=state,
                config=config,
                resolved_redirect=resolved_redirect,
                raw_input_text=raw_input_text,
                existing_tokens=existing_tokens,
                wants_local_import=wants_local_import,
                allow_local_browser_import=allow_local_browser_import,
            )

        tokens: dict[str, Any] = {}
        imported_from = ""
        extra_config_patch: dict[str, Any] = {}
        prechecked: dict[str, Any] | None = None
        if wants_local_import and provider_id == "aliyun_drive":
            tokens, config, extra_config_patch, imported_from, prechecked = (
                self._import_local_aliyun_login(
                    provider_id,
                    config,
                    allow_local_browser_import=allow_local_browser_import,
                )
            )
        elif wants_local_import and provider_id == "onedrive":
            tokens, config, imported_from, prechecked = self._import_local_onedrive_login(
                provider_id,
                config,
                allow_local_browser_import=allow_local_browser_import,
            )
        elif access_token:
            expires_at = 0
            if expires_in_raw:
                try:
                    expires_at = int(time.time()) + int(float(expires_in_raw))
                except (TypeError, ValueError):
                    expires_at = 0
            tokens = {
                "access_token": access_token,
                "refresh_token": refresh_token,
                "expires_at": expires_at,
            }
        elif code:
            captured: dict[str, Any] = {}
            provider = create_provider(provider_id, config, on_tokens_updated=captured.update)
            tokens = provider.exchange_oauth_code(code, resolved_redirect) or captured
        elif raw_input:
            if (
                provider_id == "aliyun_drive"
                and str(config.get("auth_type") or "").strip().lower() != "openapi"
                and not str(config.get("client_id") or "").strip()
            ):
                web_cfg = {**config, "auth_type": "web"}
                pasted_tokens: dict[str, Any] = {"auth_type": "web"}
                if raw_input.startswith("{"):
                    try:
                        obj = json.loads(raw_input)
                        if isinstance(obj, dict):
                            pasted_tokens["refresh_token"] = str(obj.get("refresh_token") or "")
                            pasted_tokens["access_token"] = str(obj.get("access_token") or "")
                            pasted_tokens["backup_drive_id"] = str(
                                obj.get("default_drive_id") or ""
                            )
                            pasted_tokens["user_id"] = str(obj.get("user_id") or "")
                            pasted_tokens["device_id"] = str(obj.get("device_id") or "")
                    except json.JSONDecodeError:
                        pass
                if not pasted_tokens.get("refresh_token") and not pasted_tokens.get("access_token"):
                    if "." in raw_input and len(raw_input) > 80:
                        pasted_tokens["access_token"] = raw_input
                    else:
                        pasted_tokens["refresh_token"] = raw_input
                captured_web: dict[str, Any] = dict(pasted_tokens)
                prov = create_provider(
                    provider_id,
                    web_cfg,
                    tokens=pasted_tokens,
                    on_tokens_updated=captured_web.update,
                )
                if not pasted_tokens.get("access_token") and pasted_tokens.get("refresh_token"):
                    prov.refresh_oauth()
                tokens = captured_web
                config = web_cfg
                extra_config_patch = {"auth_type": "web"}
            else:
                has_client = bool(str(config.get("client_id") or "").strip())
                has_secret = bool(str(config.get("client_secret") or "").strip())
                looks_like_code = (
                    has_client
                    and (has_secret or provider_id == "onedrive")
                    and "." not in raw_input
                    and len(raw_input) <= 128
                )
                if looks_like_code:
                    captured = {}
                    provider = create_provider(
                        provider_id, config, on_tokens_updated=captured.update
                    )
                    try:
                        tokens = provider.exchange_oauth_code(raw_input, resolved_redirect) or captured
                    except StorageError:
                        probe = self._test_provider_tokens(
                            provider_id, config, {"access_token": raw_input}
                        )
                        if probe.get("ok"):
                            tokens = {
                                "access_token": raw_input,
                                "refresh_token": "",
                                "expires_at": 0,
                            }
                        else:
                            raise
                else:
                    tokens = {"access_token": raw_input, "refresh_token": "", "expires_at": 0}
        elif existing_tokens.get("access_token"):
            tokens = existing_tokens
        elif sess and sess.get("mode") in ("qrcode", "device_code"):
            polled = self.poll_web_login(state)
            if polled.get("status") == "authorized":
                with self._lock:
                    cur = self._oauth_sessions.get(state)
                    if cur and cur.get("tokens_enc"):
                        tokens = self._box.decrypt_dict(cur["tokens_enc"])
            else:
                raise StorageError(
                    "WEB_LOGIN_PENDING",
                    polled.get("message") or "尚未检测到登录确认，请先完成扫码或设备码登录",
                )
        else:
            raise StorageError(
                "WEB_LOGIN_PENDING",
                "尚未收到网盘登录回调。请先完成扫码/设备码登录，或点击「从本机 Firefox 读取登录态」/ 粘贴授权凭证后再点击「保存登录」。",
            )

        tok_str = str(tokens.get("access_token") or "").strip()
        if not tok_str:
            raise StorageError("WEB_LOGIN_NO_TOKEN", "未获取到有效的 Access Token，请重新登录")

        check = prechecked or self._test_provider_tokens(provider_id, config, tokens)
        if not state:
            state = generate_token(24)
        tokens_enc = self._box.encrypt_dict(tokens)
        if provider_id == "aliyun_drive" and tokens.get("auth_type") == "web":
            extra_config_patch.setdefault("auth_type", "web")
        patch_enc = self._box.encrypt_dict(extra_config_patch) if extra_config_patch else ""
        target_out = None
        with self._lock:
            self._oauth_sessions[state] = {
                "state": state,
                "draft": target_id is None,
                "provider_id": provider_id,
                "target_id": target_id,
                "config_enc": self._box.encrypt_dict(config),
                "redirect_uri": resolved_redirect,
                "mode": sess.get("mode", "authorize") if sess else "authorize",
                "data": sess.get("data", {}) if sess else {},
                "tokens_enc": tokens_enc,
                "config_patch_enc": patch_enc,
                "status": "authorized",
                "check": check,
                "created_at": time.time(),
            }
            if target_id and target_id in self._state["targets"]:
                rec = self._state["targets"][target_id]
                for pk, pv in extra_config_patch.items():
                    rec["config"][pk] = pv
                rec["tokens_enc"] = tokens_enc
                rec["last_check"] = check
                rec["updated_at"] = _iso_now()
                self._save_state_locked()
                target_out = self._public_target(rec)

        return {
            "ok": True,
            "state": state,
            "imported_from": imported_from,
            "has_access_token": True,
            "token_preview": mask_preview(tok_str),
            "expires_at": tokens.get("expires_at"),
            "check": check,
            "target": target_out,
        }

    def complete_oauth_callback(self, state: str, code: str) -> dict[str, Any]:
        with self._lock:
            self._cleanup_oauth_sessions_locked()
            sess = self._oauth_sessions.get(state)
            if not sess:
                raise StorageError("OAUTH_STATE_INVALID", "无效或已过期的授权回调状态")
            target_id = sess.get("target_id")
            redirect_uri = sess.get("redirect_uri", "")
            provider_id = sess.get("provider_id") or ""
            config_enc = sess.get("config_enc") or ""
            if target_id:
                self._oauth_sessions.pop(state, None)
        if target_id:
            return self.exchange_oauth_code(target_id, code, redirect_uri=redirect_uri)

        if not str(code or "").strip():
            raise StorageError("OAUTH_CODE_REQUIRED", "回调缺少授权码 (code)")
        config = self._box.decrypt_dict(config_enc) if config_enc else {}
        captured: dict[str, Any] = {}
        provider = create_provider(provider_id, config, on_tokens_updated=captured.update)
        tokens = provider.exchange_oauth_code(code.strip(), redirect_uri) or captured
        check = self._test_provider_tokens(provider_id, config, tokens)
        tok = str(tokens.get("access_token") or "")
        with self._lock:
            if state in self._oauth_sessions:
                self._oauth_sessions[state]["tokens_enc"] = self._box.encrypt_dict(tokens)
                self._oauth_sessions[state]["status"] = "authorized"
                self._oauth_sessions[state]["check"] = check
        return {
            "ok": True,
            "draft": True,
            "state": state,
            "has_access_token": bool(tok),
            "token_preview": mask_preview(tok) if tok else "",
            "expires_at": tokens.get("expires_at"),
            "check": check,
        }

    def disconnect_oauth(self, target_id: str) -> dict[str, Any]:
        with self._lock:
            rec = self._state["targets"].get(target_id)
            if rec is None:
                raise StorageError("TARGET_NOT_FOUND", "存储目标不存在", status=404)
            rec["tokens_enc"] = ""
            rec["last_check"] = None
            rec["updated_at"] = _iso_now()
            self._save_state_locked()
            return self._public_target(rec)
