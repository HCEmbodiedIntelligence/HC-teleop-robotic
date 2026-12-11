"""Standalone HTTP service entrypoint for generic storage & cloud-drive uploads."""
from __future__ import annotations

import argparse
import asyncio
from pathlib import Path
import secrets
from types import SimpleNamespace
from typing import Any

from aiohttp import web

from ...app import _security_middleware_core
from ...config import resolve_server_security
from .api import register_storage_routes
from .keys import AUTH_TOKEN_PROVIDER_KEY, SECURITY_CONFIG_KEY
from .manager import GenericUploadManager


def create_standalone_app(
    state_dir: str | Path,
    data_dir: str | Path,
    *,
    security_config: dict[str, Any] | None = None,
    auth_token: str = "",
) -> web.Application:
    """Create a decoupled aiohttp app serving only generic storage & upload routes."""
    security = security_config or resolve_server_security({})
    expected_token = auth_token or security.get("auth_token") or secrets.token_urlsafe(24)
    manager = GenericUploadManager(Path(state_dir), Path(data_dir))
    runtime = SimpleNamespace(storage_uploads=manager)

    @web.middleware
    async def standalone_security(request: web.Request, handler: Any) -> web.StreamResponse:
        return await _security_middleware_core(
            request, handler, security, expected_token, enforce_auth=True
        )

    app = web.Application(middlewares=[standalone_security])
    app[SECURITY_CONFIG_KEY] = lambda: security
    app[AUTH_TOKEN_PROVIDER_KEY] = lambda: expected_token

    async def health(_request: web.Request) -> web.Response:
        return web.json_response({"status": "ok", "service": "hc-storage-standalone"})

    async def on_startup(_app: web.Application) -> None:
        manager.start()

    async def on_cleanup(_app: web.Application) -> None:
        await asyncio.to_thread(manager.stop)

    app.router.add_get("/health", health)
    register_storage_routes(app, runtime)
    static_dir = Path(__file__).resolve().parents[2] / "static"
    if static_dir.is_dir():
        app.router.add_static("/static/", static_dir)
    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    return app


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="HC Teleop standalone storage upload service")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=7886)
    parser.add_argument("--state-dir", default="runtime/upload_queue/storage")
    parser.add_argument("--data-dir", default="runtime/topic_recordings")
    args = parser.parse_args(argv)
    app = create_standalone_app(args.state_dir, args.data_dir)
    web.run_app(app, host=args.host, port=args.port)


if __name__ == "__main__":
    main()
