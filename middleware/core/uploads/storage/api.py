"""HTTP REST API routes for the universal storage & cloud-drive upload manager (/api/storage/*)."""
from __future__ import annotations

import asyncio
import hmac
import html
import json
from typing import Any, Callable

from aiohttp import web

from ...config import (
    check_write_origin,
    effective_request_origin,
    is_loopback_remote,
    resolve_server_security,
)
from .base import StorageError

SECURITY_CONFIG_KEY: web.AppKey[Callable[[], dict[str, Any]]] = web.AppKey(
    "hc_security_config", Callable
)
AUTH_TOKEN_PROVIDER_KEY: web.AppKey[Callable[[], str]] = web.AppKey(
    "hc_auth_token_provider", Callable
)


def _request_security(request: web.Request) -> dict[str, Any]:
    getter = request.app.get(SECURITY_CONFIG_KEY)
    if callable(getter):
        return getter()
    legacy = request.app.get("security_config")
    if isinstance(legacy, dict):
        return legacy
    return resolve_server_security({})


def _extract_header_token(request: web.Request) -> str:
    auth_header = str(request.headers.get("Authorization") or "").strip()
    if auth_header.lower().startswith("bearer "):
        return auth_header[7:].strip()
    return str(request.headers.get("X-HC-Auth-Token") or "").strip()


def _has_valid_header_token(request: web.Request, security: dict[str, Any]) -> bool:
    header_tok = _extract_header_token(request)
    if not header_tok:
        return False
    provider = request.app.get(AUTH_TOKEN_PROVIDER_KEY)
    expected_token = (
        str(provider() or "")
        if callable(provider)
        else str(security.get("auth_token") or "")
    )
    return bool(expected_token and hmac.compare_digest(header_tok, expected_token))


def _check_origin(request: web.Request) -> None:
    security = _request_security(request)
    ok, reason = check_write_origin(
        request,
        security,
        has_header_token=_has_valid_header_token(request, security),
    )
    if not ok:
        raise StorageError(
            "ORIGIN_FORBIDDEN",
            reason or "origin mismatch",
            status=403,
        )


def _is_local_request(request: web.Request) -> bool:
    """Allow local browser cookie import only for direct loopback requests (127.0.0.1 / ::1)."""
    if request.headers.get("X-Forwarded-For"):
        return False
    return is_loopback_remote(request.remote)


def _callback_url(request: web.Request) -> str:
    security = _request_security(request)
    public_base = str(security.get("public_base_url") or "").strip()
    if public_base:
        return f"{public_base.rstrip('/')}/api/storage/oauth/callback"
    scheme, host = effective_request_origin(request, security)
    return f"{scheme}://{host}/api/storage/oauth/callback"


def _oauth_callback_html(
    ok: bool,
    title: str,
    detail: str,
    payload: dict[str, Any],
    *,
    capture_hash: bool = False,
) -> str:
    safe_title = html.escape(title)
    safe_detail = html.escape(detail)
    serialized = json.dumps(payload, ensure_ascii=False).replace("</", "<\\/")
    color = "#389e0d" if ok else "#cf1322"
    hash_script = ""
    if capture_hash:
        hash_script = """
      const rawHash = (window.location.hash || '').replace(/^#/, '');
      const hashParams = new URLSearchParams(rawHash);
      const queryParams = new URLSearchParams(window.location.search || '');
      const accessToken = hashParams.get('access_token') || '';
      const hashState = hashParams.get('state') || queryParams.get('state') || '';
      const expiresIn = hashParams.get('expires_in') || '';
      if (accessToken) {
        const titleEl = document.getElementById('cbTitle');
        const detailEl = document.getElementById('cbDetail');
        if (titleEl) { titleEl.textContent = '已获取网页登录凭证'; titleEl.style.color = '#389e0d'; }
        if (detailEl) detailEl.textContent = '正在向本机安全保存 Access Token…';
        fetch('/api/storage/oauth/web-complete', {
          method: 'POST',
          credentials: 'same-origin',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ state: hashState, access_token: accessToken, expires_in: expiresIn }),
        })
          .then(r => r.json().then(d => ({ ok: r.ok, data: d })))
          .then(({ ok: savedOk, data }) => {
            if (titleEl) {
              titleEl.textContent = savedOk ? '网页登录已获取 Access Token' : '保存登录失败';
              titleEl.style.color = savedOk ? '#389e0d' : '#cf1322';
            }
            if (detailEl) {
              detailEl.textContent = savedOk
                ? '已加密捕获 Access Token，可点击下方「保存登录」或「保存目标」完成绑定。'
                : (data.error || '保存登录凭证失败');
            }
            notifyParent(savedOk, { state: hashState, ...data });
          })
          .catch(err => {
            if (detailEl) detailEl.textContent = '保存凭证失败：' + (err && err.message ? err.message : err);
            notifyParent(false, { error: String(err) });
          });
        return;
      }"""
    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <title>{safe_title}</title>
  <style>
    body {{ font-family: system-ui, -apple-system, sans-serif; background: #f5f5f5; color: #262626;
           display: grid; place-items: center; min-height: 100vh; margin: 0; padding: 16px; box-sizing: border-box; }}
    .card {{ background: #fff; border: 1px solid #e8e8e8; border-radius: 8px; padding: 24px 28px;
             max-width: 440px; text-align: center; box-shadow: 0 4px 16px rgba(0,0,0,.06); }}
    h1 {{ margin: 0 0 10px; font-size: 18px; color: {color}; }}
    p {{ margin: 0 0 16px; color: #595959; line-height: 1.6; font-size: 13px; }}
    button {{ padding: 8px 18px; border-radius: 5px; border: 1px solid #d9d9d9; background: #1677ff;
              color: #fff; font-weight: 600; cursor: pointer; }}
  </style>
</head>
<body>
  <div class="card">
    <h1 id="cbTitle">{safe_title}</h1>
    <p id="cbDetail">{safe_detail}</p>
    <button id="cbCloseBtn" onclick="window.close()">关闭窗口</button>
  </div>
  <script>
    (function () {{
      function notifyParent(isOk, data) {{
        const msg = {{ type: 'hc-storage-oauth', ok: Boolean(isOk), payload: data || {{}} }};
        try {{
          if (window.parent && window.parent !== window) {{
            window.parent.postMessage(msg, window.location.origin);
            const btn = document.getElementById('cbCloseBtn');
            if (btn) btn.style.display = 'none';
          }}
        }} catch (_) {{}}
        try {{
          if (window.opener && !window.opener.closed) {{
            window.opener.postMessage(msg, window.location.origin);
            setTimeout(() => window.close(), 1200);
          }}
        }} catch (_) {{}}
      }}
      {hash_script}
      notifyParent({str(ok).lower()}, {serialized});
    }})();
  </script>
</body>
</html>"""


def register_storage_routes(app: web.Application, runtime: Any) -> None:
    """Mount universal storage & upload management endpoints under /api/storage/*."""

    def _manager():
        mgr = getattr(runtime, "storage_uploads", None)
        if mgr is None:
            raise StorageError(
                "STORAGE_UNAVAILABLE", "通用上传服务尚未启动", status=503, retryable=True
            )
        return mgr

    def _wrap(handler):
        async def wrapper(request: web.Request) -> web.StreamResponse:
            try:
                if request.method in ("POST", "PUT", "DELETE"):
                    _check_origin(request)
                return await handler(request)
            except StorageError as exc:
                return web.json_response(
                    exc.to_dict(),
                    status=exc.status,
                    headers={"Cache-Control": "no-store"},
                )
            except (json.JSONDecodeError, ValueError, KeyError, TypeError) as exc:
                return web.json_response(
                    {"code": "STORAGE_REQUEST_INVALID", "error": f"请求参数无效：{exc}"},
                    status=400,
                    headers={"Cache-Control": "no-store"},
                )

        return wrapper

    def _wrap_html(handler):
        async def wrapper(request: web.Request) -> web.StreamResponse:
            try:
                resp = await handler(request)
            except StorageError as exc:
                body = _oauth_callback_html(False, "授权失败", exc.message, exc.to_dict())
                resp = web.Response(text=body, content_type="text/html", status=exc.status)
            except (ValueError, KeyError, TypeError) as exc:
                body = _oauth_callback_html(
                    False,
                    "授权失败",
                    f"回调参数无效：{exc}",
                    {"code": "OAUTH_CALLBACK_INVALID", "error": str(exc)},
                )
                resp = web.Response(text=body, content_type="text/html", status=400)
            resp.headers["Cache-Control"] = "no-store"
            resp.headers["Referrer-Policy"] = "no-referrer"
            return resp

        return wrapper

    async def get_providers(_request: web.Request) -> web.Response:
        mgr = _manager()
        return web.json_response(
            {"providers": await asyncio.to_thread(mgr.list_providers)},
            headers={"Cache-Control": "no-store"},
        )

    async def get_status(_request: web.Request) -> web.Response:
        mgr = _manager()
        return web.json_response(
            await asyncio.to_thread(mgr.status),
            headers={"Cache-Control": "no-store"},
        )

    async def post_settings(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(mgr.update_settings, body),
            headers={"Cache-Control": "no-store"},
        )

    async def get_targets(_request: web.Request) -> web.Response:
        mgr = _manager()
        return web.json_response(
            {"targets": await asyncio.to_thread(mgr.list_targets)},
            headers={"Cache-Control": "no-store"},
        )

    async def create_target(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json()
        target = await asyncio.to_thread(mgr.create_target, body)
        return web.json_response(
            {"ok": True, "target": target},
            status=201,
            headers={"Cache-Control": "no-store"},
        )

    async def update_target(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json()
        target_id = request.match_info["target_id"]
        target = await asyncio.to_thread(mgr.update_target, target_id, body)
        return web.json_response(
            {"ok": True, "target": target},
            headers={"Cache-Control": "no-store"},
        )

    async def delete_target(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        return web.json_response(
            await asyncio.to_thread(mgr.delete_target, target_id),
            headers={"Cache-Control": "no-store"},
        )

    async def test_unsaved_target(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(mgr.test_unsaved_target, body),
            headers={"Cache-Control": "no-store"},
        )

    async def test_target(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        return web.json_response(
            await asyncio.to_thread(mgr.test_target, target_id),
            headers={"Cache-Control": "no-store"},
        )

    async def browse_target(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        remote_path = request.query.get("path", "/")
        return web.json_response(
            await asyncio.to_thread(mgr.browse_target, target_id, remote_path),
            headers={"Cache-Control": "no-store"},
        )

    async def mkdir_target(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(mgr.mkdir_target, target_id, str(body.get("path") or "")),
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_start(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        body = await request.json() if request.can_read_body else {}
        mode = str((body or {}).get("mode") or "authorize")
        redirect_uri = str((body or {}).get("redirect_uri") or _callback_url(request))
        return web.json_response(
            await asyncio.to_thread(mgr.start_oauth, target_id, redirect_uri, mode=mode),
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_poll(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(mgr.poll_oauth, target_id, str(body.get("state") or "")),
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_exchange(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(
                mgr.exchange_oauth_code,
                target_id,
                str(body.get("code") or ""),
                state=str(body.get("state") or ""),
                redirect_uri=str(body.get("redirect_uri") or _callback_url(request)),
            ),
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_disconnect(request: web.Request) -> web.Response:
        mgr = _manager()
        target_id = request.match_info["target_id"]
        target = await asyncio.to_thread(mgr.disconnect_oauth, target_id)
        return web.json_response(
            {"ok": True, "target": target},
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_web_start(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json() if request.can_read_body else {}
        redirect_uri = str((body or {}).get("redirect_uri") or _callback_url(request))
        return web.json_response(
            await asyncio.to_thread(mgr.start_web_login, body or {}, redirect_uri),
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_web_poll(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(mgr.poll_web_login, str((body or {}).get("state") or "")),
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_web_complete(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json()
        redirect_uri = str((body or {}).get("redirect_uri") or _callback_url(request))
        allow_local = _is_local_request(request)
        return web.json_response(
            await asyncio.to_thread(
                lambda: mgr.save_web_login(
                    body or {}, redirect_uri, allow_local_browser_import=allow_local
                )
            ),
            headers={"Cache-Control": "no-store"},
        )

    async def oauth_callback(request: web.Request) -> web.Response:
        state = request.query.get("state", "")
        code = request.query.get("code", "")
        err = request.query.get("error", "")
        err_desc = request.query.get("error_description", "")
        if err:
            body = _oauth_callback_html(
                False, "网盘授权已取消或失败", err_desc or err, {"error": err_desc or err}
            )
            return web.Response(text=body, content_type="text/html", status=400)
        if not code:
            # Support OAuth implicit grant returning #access_token=... in URL fragment
            body = _oauth_callback_html(
                False,
                "等待解析登录凭证",
                "若网盘通过页面锚点返回了 Access Token，本页将自动提取并保存。",
                {"state": state},
                capture_hash=True,
            )
            return web.Response(text=body, content_type="text/html")
        try:
            mgr = _manager()
            res = await asyncio.to_thread(mgr.complete_oauth_callback, state, code)
            account = (res.get("check") or {}).get("account") or (res.get("target") or {}).get("name", "")
            detail = (
                f"已获取 Access Token（{account or res.get('token_preview') or '已加密保存'}），请点击下方「保存登录」或「保存目标」。"
                if res.get("draft")
                else f"已成功绑定存储目标「{account}」，窗口将自动关闭。"
            )
            body = _oauth_callback_html(
                True,
                "授权登录成功",
                detail,
                {
                    "state": res.get("state") or state,
                    "draft": bool(res.get("draft")),
                    "target_id": (res.get("target") or {}).get("id", ""),
                    "token_preview": res.get("token_preview", ""),
                    "check": res.get("check"),
                },
            )
            return web.Response(text=body, content_type="text/html")
        except StorageError as exc:
            body = _oauth_callback_html(False, "授权失败", exc.message, exc.to_dict())
            return web.Response(text=body, content_type="text/html", status=exc.status)

    async def get_jobs(_request: web.Request) -> web.Response:
        mgr = _manager()
        return web.json_response(
            {"jobs": await asyncio.to_thread(mgr.list_jobs)},
            headers={"Cache-Control": "no-store"},
        )

    async def create_jobs(request: web.Request) -> web.Response:
        mgr = _manager()
        body = await request.json()
        datasets = body.get("datasets")
        if datasets is None and body.get("dataset_id"):
            datasets = [body["dataset_id"]]
        res = await asyncio.to_thread(
            mgr.enqueue,
            datasets,
            target_id=body.get("target_id"),
            remote_dir=body.get("remote_dir"),
            upload_mode=body.get("upload_mode"),
        )
        return web.json_response(res, headers={"Cache-Control": "no-store"})

    async def job_action(request: web.Request) -> web.Response:
        mgr = _manager()
        job_id = request.match_info["job_id"]
        action = request.match_info["action"]
        mapping = {
            "pause": mgr.pause_job,
            "resume": mgr.resume_job,
            "retry": mgr.retry_job,
            "cancel": mgr.cancel_job,
        }
        fn = mapping.get(action)
        if fn is None:
            raise web.HTTPNotFound()
        return web.json_response(
            {"ok": True, "job": await asyncio.to_thread(fn, job_id)},
            headers={"Cache-Control": "no-store"},
        )

    async def delete_job(request: web.Request) -> web.Response:
        mgr = _manager()
        job_id = request.match_info["job_id"]
        return web.json_response(
            await asyncio.to_thread(mgr.delete_job, job_id),
            headers={"Cache-Control": "no-store"},
        )

    async def clear_jobs(_request: web.Request) -> web.Response:
        mgr = _manager()
        return web.json_response(
            await asyncio.to_thread(mgr.clear_finished_jobs),
            headers={"Cache-Control": "no-store"},
        )

    app.router.add_get("/api/storage/providers", _wrap(get_providers))
    app.router.add_get("/api/storage/status", _wrap(get_status))
    app.router.add_post("/api/storage/settings", _wrap(post_settings))

    app.router.add_get("/api/storage/targets", _wrap(get_targets))
    app.router.add_post("/api/storage/targets", _wrap(create_target))
    app.router.add_post("/api/storage/targets/test", _wrap(test_unsaved_target))
    app.router.add_put("/api/storage/targets/{target_id}", _wrap(update_target))
    app.router.add_delete("/api/storage/targets/{target_id}", _wrap(delete_target))
    app.router.add_post("/api/storage/targets/{target_id}/test", _wrap(test_target))
    app.router.add_get("/api/storage/targets/{target_id}/browse", _wrap(browse_target))
    app.router.add_post("/api/storage/targets/{target_id}/mkdir", _wrap(mkdir_target))

    app.router.add_post("/api/storage/targets/{target_id}/oauth/start", _wrap(oauth_start))
    app.router.add_post("/api/storage/targets/{target_id}/oauth/poll", _wrap(oauth_poll))
    app.router.add_post("/api/storage/targets/{target_id}/oauth/exchange", _wrap(oauth_exchange))
    app.router.add_post("/api/storage/targets/{target_id}/oauth/disconnect", _wrap(oauth_disconnect))
    app.router.add_post("/api/storage/oauth/web-start", _wrap(oauth_web_start))
    app.router.add_post("/api/storage/oauth/web-poll", _wrap(oauth_web_poll))
    app.router.add_post("/api/storage/oauth/web-complete", _wrap(oauth_web_complete))
    app.router.add_get("/api/storage/oauth/callback", _wrap_html(oauth_callback))

    app.router.add_get("/api/storage/jobs", _wrap(get_jobs))
    app.router.add_post("/api/storage/jobs", _wrap(create_jobs))
    app.router.add_post("/api/storage/jobs/clear", _wrap(clear_jobs))
    app.router.add_post("/api/storage/jobs/{job_id}/{action}", _wrap(job_action))
    app.router.add_delete("/api/storage/jobs/{job_id}", _wrap(delete_job))
