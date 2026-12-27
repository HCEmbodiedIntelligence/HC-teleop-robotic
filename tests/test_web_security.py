"""Security regression tests for CORS, Origin, auth, /ws ros_publish allowlist, and status push [S-1][P0-4]."""
from __future__ import annotations

import asyncio
from pathlib import Path
from unittest.mock import AsyncMock, MagicMock, patch

from aiohttp.test_utils import TestClient, TestServer
import pytest

from middleware.core.app import AUTH_TOKEN_PROVIDER_KEY, MiddlewareRuntime, create_app
from middleware.core.config import ConfigError, ConfigStore, DEFAULT_CONFIG, validate_config


def test_default_server_host_is_loopback_and_wildcard_cors_is_rejected():
    assert DEFAULT_CONFIG["server"]["host"] == "127.0.0.1"
    with pytest.raises(ConfigError):
        validate_config({"server": {"allowed_origins": ["*"]}})
    with pytest.raises(ConfigError):
        validate_config({"server": {"allowed_origins": ["https://good.example/path"]}})
    with pytest.raises(ConfigError):
        validate_config({"server": {"trusted_proxies": ["not-an-ip"]}})
    with pytest.raises(ConfigError):
        validate_config({"server": {"public_base_url": "ftp://bad.example"}})
    with pytest.raises(ConfigError):
        validate_config({"server": {"ws_ros_publish": {"allowed_topics": ["no_leading_slash"]}}})

    cfg = validate_config(
        {
            "server": {
                "allowed_origins": ["HTTPS://Console.Example:8443"],
                "trusted_proxies": ["10.0.0.0/8"],
                "public_base_url": "https://teleop.example/app/",
                "ws_ros_publish": {
                    "enabled": True,
                    "allowed_topics": ["/control/test"],
                    "allowed_topic_types": {"/control/test": "std_msgs/msg/String"},
                },
            }
        }
    )
    assert cfg["server"]["allowed_origins"] == ["https://console.example:8443"]
    assert cfg["server"]["public_base_url"] == "https://teleop.example/app"


def test_http_cors_origin_enforcement_and_auth_flows(tmp_path: Path):
    async def scenario():
        cfg_path = tmp_path / "config.yaml"
        cfg_path.write_text(
            "ros:\n  enabled: false\nvr:\n  enabled: false\n"
            "server:\n"
            "  host: 127.0.0.1\n"
            "  port: 7876\n"
            "  allowed_origins:\n"
            "    - https://trusted.example\n"
            "  auth:\n"
            "    enabled: true\n"
            "    token: secret-token-123\n"
            "    require_on_loopback: true\n",
            encoding="utf-8",
        )
        store = ConfigStore(cfg_path)
        with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
            MiddlewareRuntime, "stop", AsyncMock()
        ):
            app = create_app(store)
            async with TestClient(TestServer(app)) as client:
                # 1. Never emit Access-Control-Allow-Origin: *
                r_health = await client.get("/health", headers={"Origin": "https://evil.example"})
                assert r_health.status == 200
                assert r_health.headers.get("Access-Control-Allow-Origin") != "*"
                assert r_health.headers.get("Access-Control-Allow-Origin") is None

                # 2. Disallowed cross-origin OPTIONS / POST / PUT / DELETE -> 403
                r_opt = await client.options("/api/status", headers={"Origin": "https://evil.example"})
                assert r_opt.status == 403
                assert r_opt.headers.get("Access-Control-Allow-Origin") is None

                r_post_bad = await client.post(
                    "/api/safety/stop",
                    json={"reason": "csrf"},
                    headers={"Origin": "https://evil.example", "Authorization": "Bearer secret-token-123"},
                )
                assert r_post_bad.status == 403

                # 3. Allowlisted Origin gets matching ACAO + Vary: Origin (never *)
                r_opt_ok = await client.options(
                    "/api/status", headers={"Origin": "https://trusted.example"}
                )
                assert r_opt_ok.status == 204
                assert r_opt_ok.headers.get("Access-Control-Allow-Origin") == "https://trusted.example"
                assert "Origin" in (r_opt_ok.headers.get("Vary") or "")

                # 4. Unauthenticated requests to /api/* and /ws are rejected with 401
                assert (await client.get("/api/status")).status == 401
                assert (await client.get("/api/config")).status == 401
                assert (await client.get("/ws")).status == 401

                # 5. Header Bearer / X-HC-Auth-Token authentication works and masks secret token
                r_cfg = await client.get(
                    "/api/config", headers={"Authorization": "Bearer secret-token-123"}
                )
                assert r_cfg.status == 200
                cfg_json = await r_cfg.json()
                assert cfg_json["server"]["auth"]["token"] == "***"

                r_put_cfg = await client.put(
                    "/api/config",
                    json=cfg_json,
                    headers={"X-HC-Auth-Token": "secret-token-123"},
                )
                assert r_put_cfg.status == 200
                assert store.value["server"]["auth"]["token"] == "secret-token-123"

                # 6. Cookie session login & logout lifecycle
                r_bad_login = await client.post("/api/auth/login", json={"token": "wrong"})
                assert r_bad_login.status == 401

                r_login = await client.post("/api/auth/login", json={"token": "secret-token-123"})
                assert r_login.status == 200
                set_cookie = r_login.headers.get("Set-Cookie") or ""
                assert "HttpOnly" in set_cookie

                assert (await client.get("/api/status")).status == 200
                r_logout = await client.post("/api/auth/logout")
                assert r_logout.status == 200
                assert (await client.get("/api/status")).status == 401

                # 7. Simulated non-loopback via X-Forwarded-For requires auth even when require_on_loopback=False
                store.value["server"]["auth"]["require_on_loopback"] = False
                assert (await client.get("/api/status")).status == 200
                assert (
                    await client.get("/api/status", headers={"X-Forwarded-For": "192.168.1.44"})
                ).status == 401
                assert (
                    await client.get(
                        "/api/status",
                        headers={
                            "X-Forwarded-For": "192.168.1.44",
                            "Authorization": "Bearer secret-token-123",
                        },
                    )
                ).status == 200

    asyncio.run(scenario())


def test_websocket_origin_ros_publish_allowlist_and_status_push(tmp_path: Path):
    async def scenario():
        cfg_path = tmp_path / "config.yaml"
        cfg_path.write_text(
            "ros:\n  enabled: false\nvr:\n  enabled: false\n"
            "server:\n"
            "  host: 127.0.0.1\n"
            "  port: 7876\n",
            encoding="utf-8",
        )
        store = ConfigStore(cfg_path)
        fake_ros = MagicMock()
        fake_ros.publish.return_value = True
        fake_ros.status.return_value = {"state": "stopped"}
        fake_ros.get_topic_health.return_value = {}

        async def fake_start(self):
            self.ros = fake_ros

        with patch.object(MiddlewareRuntime, "start", fake_start), patch.object(
            MiddlewareRuntime, "stop", AsyncMock()
        ):
            app = create_app(store)
            assert app[AUTH_TOKEN_PROVIDER_KEY]()
            async with TestClient(TestServer(app)) as client:
                # 1. Cross-site Origin on /ws handshake is rejected with 403
                r_ws_bad = await client.get("/ws", headers={"Origin": "https://evil.example"})
                assert r_ws_bad.status == 403

                # 2. Same-origin /ws connects; ros_publish disabled by default
                same_origin = f"http://{client.server.host}:{client.server.port}"
                ws = await client.ws_connect("/ws", headers={"Origin": same_origin})
                connected = await ws.receive_json()
                assert connected["kind"] == "connected"

                await ws.send_json(
                    {
                        "kind": "ros_publish",
                        "topic": "/control/emergency_stop",
                        "msg_type": "std_msgs/msg/Bool",
                        "payload": {"data": True},
                    }
                )
                ack1 = await ws.receive_json()
                assert ack1["kind"] == "publish_ack"
                assert ack1["accepted"] is False
                assert "disabled" in ack1.get("error", "")
                fake_ros.publish.assert_not_called()

                # 3. Enable allowlist dynamically -> only allowlisted topic & msg_type accepted
                store.value["server"]["ws_ros_publish"] = {
                    "enabled": True,
                    "allowed_topics": ["/ui/safe_ping"],
                    "allowed_topic_types": {"/ui/safe_ping": "std_msgs/msg/String"},
                }
                await ws.send_json(
                    {
                        "kind": "ros_publish",
                        "topic": "/control/emergency_stop",
                        "msg_type": "std_msgs/msg/Bool",
                        "payload": {"data": True},
                    }
                )
                ack2 = await ws.receive_json()
                assert ack2["accepted"] is False

                await ws.send_json(
                    {
                        "kind": "ros_publish",
                        "topic": "/ui/safe_ping",
                        "msg_type": "std_msgs/msg/Bool",
                        "payload": {"data": True},
                    }
                )
                ack3 = await ws.receive_json()
                assert ack3["accepted"] is False

                await ws.send_json(
                    {
                        "kind": "ros_publish",
                        "topic": "/ui/safe_ping",
                        "msg_type": "std_msgs/msg/String",
                        "payload": {"data": "ok"},
                    }
                )
                ack4 = await ws.receive_json()
                assert ack4["accepted"] is True
                fake_ros.publish.assert_called_once_with(
                    "/ui/safe_ping", "std_msgs/msg/String", {"data": "ok"}
                )

                # 4. [P0-4] Backend pushes periodic kind='status' message over /ws
                status_msg = None
                for _ in range(10):
                    msg = await asyncio.wait_for(ws.receive_json(), timeout=2.5)
                    if msg.get("kind") == "status":
                        status_msg = msg
                        break
                assert status_msg is not None
                assert status_msg["payload"]["status"] == "ok"
                await ws.close()

    asyncio.run(scenario())



def test_ephemeral_token_logged_on_startup_and_cors_middleware_honors_app_config(
    tmp_path: Path, capsys
):
    from aiohttp import web
    from middleware.core.app import cors_middleware
    from middleware.core.config import resolve_server_security
    from middleware.core.uploads.storage.api import SECURITY_CONFIG_KEY

    # 1. No fixed token -> ephemeral token printed once on create_app
    cfg_ephemeral = tmp_path / "ephemeral.yaml"
    cfg_ephemeral.write_text("ros:\n  enabled: false\nvr:\n  enabled: false\n", encoding="utf-8")
    with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
        MiddlewareRuntime, "stop", AsyncMock()
    ):
        app = create_app(ConfigStore(cfg_ephemeral))
        out = capsys.readouterr().out
        expected_tok = app[AUTH_TOKEN_PROVIDER_KEY]()
        assert f"[auth] LAN session token (use to log in): {expected_tok}" in out

    # 2. Fixed token configured -> plaintext token is NOT printed
    cfg_fixed = tmp_path / "fixed.yaml"
    cfg_fixed.write_text(
        "ros:\n  enabled: false\nvr:\n  enabled: false\n"
        "server:\n  host: 127.0.0.1\n  port: 7876\n  auth:\n    token: static-secret-999\n",
        encoding="utf-8",
    )
    with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
        MiddlewareRuntime, "stop", AsyncMock()
    ):
        create_app(ConfigStore(cfg_fixed))
        out_fixed = capsys.readouterr().out
        assert "static-secret-999" not in out_fixed

    # 3. Standalone cors_middleware reads SECURITY_CONFIG_KEY from app
    async def check_cors():
        app = web.Application(middlewares=[cors_middleware])
        app[SECURITY_CONFIG_KEY] = lambda: resolve_server_security(
            {"server": {"allowed_origins": ["https://console.example"]}}
        )
        async def ping(_req):
            return web.json_response({"ok": True})

        app.router.add_get("/ping", ping)
        async with TestClient(TestServer(app)) as client:
            r_ok = await client.options("/ping", headers={"Origin": "https://console.example"})
            assert r_ok.status == 204
            assert r_ok.headers.get("Access-Control-Allow-Origin") == "https://console.example"
            r_bad = await client.options("/ping", headers={"Origin": "https://evil.example"})
            assert r_bad.status == 403

    asyncio.run(check_cors())


def test_health_is_minimal_and_app_shutdown_runs_once_without_task_leak(tmp_path: Path):
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text(
        "ros:\n  enabled: false\nvr:\n  enabled: false\n"
        "server:\n  host: 127.0.0.1\n  port: 7876\n"
        "  auth:\n    enabled: true\n    token: secret-health-123\n    require_on_loopback: true\n",
        encoding="utf-8",
    )
    store = ConfigStore(cfg_path)
    stop_mock = AsyncMock()

    async def exercise():
        with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
            MiddlewareRuntime, "stop", stop_mock
        ):
            app = create_app(store)
            async with TestClient(TestServer(app)) as client:
                r_health = await client.get("/health")
                assert r_health.status == 200
                body = await r_health.json()
                assert body == {"ok": True, "status": "ok"}
                # Must not leak runtime internals, paths, or logs without authentication.
                assert "ros" not in body and "logs" not in body and "recording" not in body
            # After TestServer exit (on_shutdown + on_cleanup), runtime.stop() must run ONCE.
            assert stop_mock.await_count == 1
            # status_pusher and viewer_sender tasks must be cleanly cancelled (none pending).
            current = asyncio.current_task()
            pending = [
                t for t in asyncio.all_tasks()
                if t is not current and not t.done()
                and any(name in repr(t.get_coro()) for name in ("_stream_status_updates", "_stream_simulation_frames"))
            ]
            assert pending == []

    asyncio.run(exercise())
