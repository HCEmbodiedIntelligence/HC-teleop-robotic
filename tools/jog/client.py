"""Middleware HTTP transport. Motion authority never implies permission to reset safety."""
from __future__ import annotations

from typing import Any
import http.cookiejar
import json
import ssl
import threading
import time
import urllib.error
import urllib.request
import uuid


class MiddlewareHttpClient:
    """带 Origin 校验头的中间件 HTTP(S) 客户端：支持查询配置与一键切换程序控制状态。"""

    def __init__(self, robot_ip: str, port: int = 7876) -> None:
        self.robot_ip = robot_ip
        self.port = port
        self._scheme: str | None = None
        self._cookies = http.cookiejar.CookieJar()
        self.ssl_context = ssl.create_default_context()
        self.ssl_context.check_hostname = False
        self.ssl_context.verify_mode = ssl.CERT_NONE
        self._opener = urllib.request.build_opener(
            urllib.request.HTTPSHandler(context=self.ssl_context),
            urllib.request.HTTPCookieProcessor(self._cookies),
        )

    @property
    def scheme(self) -> str:
        return self._scheme or "http"

    def origin_for(self, scheme: str) -> str:
        return f"{scheme}://{self.robot_ip}:{self.port}"

    def _request(
        self,
        method: str,
        path: str,
        payload: dict[str, Any] | None = None,
        timeout: float = 2.5,
    ) -> dict[str, Any]:
        schemes = [self._scheme] if self._scheme else ["http", "https"]
        body = json.dumps(payload).encode("utf-8") if payload is not None else None
        last_err: Exception | None = None
        for scheme in schemes:
            origin = self.origin_for(scheme)
            url = f"{origin}{path}"
            req = urllib.request.Request(url, data=body, method=method)
            # 满足中间件非回环请求 CSRF Origin 同源保护校验
            req.add_header("Origin", origin)
            req.add_header("Referer", f"{origin}/")
            if body is not None:
                req.add_header("Content-Type", "application/json")
            try:
                with self._opener.open(req, timeout=timeout) as resp:
                    self._scheme = scheme
                    raw = resp.read().decode("utf-8", errors="replace")
                    return json.loads(raw) if raw.strip() else {}
            except urllib.error.HTTPError as exc:
                self._scheme = scheme
                detail = exc.read().decode("utf-8", errors="replace").strip()
                if exc.code == 401:
                    raise RuntimeError(
                        "中间件开启了网页登录鉴权，请在下方填入中间件密码登录，或直接在已登录的浏览器后台点击「开始模型控制」"
                    ) from exc
                raise RuntimeError(f"HTTP {exc.code}: {detail or exc.reason}") from exc
            except (urllib.error.URLError, ssl.SSLError, OSError) as exc:
                last_err = exc
                continue
        raise RuntimeError(f"无法连接中间件 {self.robot_ip}:{self.port} ({last_err})")

    def detect_remote_domain_id(self) -> int | None:
        """启动前尝试从机器人中间件读取实际生效的 ros.domain_id，避免域号不匹配。"""
        for path in ("/api/status", "/api/config"):
            try:
                data = self._request("GET", path, timeout=1.2)
                ros_cfg = data.get("ros")
                if isinstance(ros_cfg, dict) and isinstance(ros_cfg.get("domain_id"), int):
                    return int(ros_cfg["domain_id"])
            except Exception:
                continue
        return None


    def cookie_header(self) -> str:
        return "; ".join(f"{c.name}={c.value}" for c in self._cookies)

    def login(self, username: str, password: str) -> None:
        self._request(
            "POST",
            "/api/auth/login",
            {"token": password.strip()},
        )

    def get_ownership(self) -> dict[str, Any]:
        return self._request("GET", "/api/control/ownership", timeout=1.5)

    def safety_resume(self) -> dict[str, Any]:
        return self._request("POST", "/api/safety/resume", {"reason": "waist_jog_panel_resume"})

    def intervention_action(self, action: str, cancelled: threading.Event | None = None) -> dict[str, Any]:
        snap = self.get_ownership()
        state = str(snap.get("state", "")).upper()
        if state in {"ESTOP", "FAULT"} and action in {"start_model", "return"}:
            return {"accepted": False, "state": state, "error": "请先检查设备，单独执行安全恢复"}
        if action == "start_model" and state == "HOLD":
            action = "return"
        last_exc: Exception | None = None
        res: dict[str, Any] = {}
        # X1L 第 7 轴静止编码器瞬时微分速度偶有 ±0.08 rad/s 抖动，短间隔重试即可命中稳态窗口
        attempts = 10 if action in ("start_model", "return") else 1
        for attempt in range(attempts):
            payload = {
                "request_id": uuid.uuid4().hex,
                "session_id": str(snap.get("session_id") or ""),
                "expected_epoch": int(snap.get("epoch") or 0),
            }
            if cancelled is not None and cancelled.is_set():
                raise RuntimeError("请求已取消")
            try:
                res = self._request("POST", f"/api/control/intervention/{action}", payload)
                last_exc = None
                break
            except RuntimeError as exc:
                last_exc = exc
                if "not ready" in str(exc) and attempt + 1 < attempts:
                    time.sleep(0.04)
                    updated = self.get_ownership()
                    if any(updated.get(k) != snap.get(k) for k in (
                        "controller_instance_id", "session_id", "epoch", "state"
                    )):
                        raise RuntimeError("控制权已变更，取消重试") from exc
                    continue
                raise
        if last_exc is not None:
            raise last_exc
        return res

    def emergency_stop(self) -> dict[str, Any]:
        return self._request("POST", "/api/safety/stop", {"reason": "waist_jog_panel_estop"})

    def publish_ros_string(self, topic: str, data_str: str) -> None:
        self._request(
            "POST",
            "/api/ros/publish",
            {
                "topic": topic,
                "type": "std_msgs/msg/String",
                "data": {"data": data_str},
            },
            timeout=1.5,
        )
