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


class MiddlewareHttpError(RuntimeError):
    """HTTP error from robot middleware with a beginner-friendly Chinese message."""

    def __init__(self, status_code: int, raw_detail: str, message: str) -> None:
        super().__init__(message)
        self.status_code = int(status_code)
        self.raw_detail = str(raw_detail or "")


def _contains_cjk(text: str) -> bool:
    return any("\u4e00" <= ch <= "\u9fff" for ch in text)


def format_middleware_error(
    status_code: int,
    detail: str,
    *,
    safety: dict[str, Any] | None = None,
) -> str:
    """Translate raw middleware HTTP errors into plain, actionable Chinese instructions."""
    clean = str(detail or "").strip()
    lower = clean.lower()

    if status_code == 401:
        return "中间件已开启登录保护：请在上方输入「中间件密码/令牌」后点击「登录中间件」。"
    if status_code == 403:
        return "请求被机器人中间件拒绝（访问校验未通过）。请检查是否已登录中间件，或点击「切换机器人」重新连接。"
    if status_code == 409:
        if "not ready" in lower:
            if isinstance(safety, dict):
                if safety.get("safety_stop_active") is True:
                    return (
                        "无法开启面板控制：机器人当前处于「安全锁定」状态（启动或急停后的默认保护）。"
                        "请确认周围安全后，先点击「① 解除安全锁」，再点击「② 开启面板控制 (AUTO)」。"
                    )
                missing_peers = safety.get("missing_peers") or []
                if missing_peers:
                    peer_labels = {
                        "solver": "运动解算服务 (solver)",
                        "teleop": "遥操控制服务 (teleop)",
                    }
                    names = "、".join(peer_labels.get(str(p), str(p)) for p in missing_peers)
                    return (
                        f"无法开启面板控制：机器人端控制服务尚未就绪（缺少：{names}），"
                        "请等待几秒后重试，或检查遥操中间件是否正常启动。"
                    )
                if safety.get("hardware_ready") is False:
                    return (
                        "无法开启面板控制：底层硬件驱动未就绪，请检查机器人端驱动是否启动、"
                        "机械臂是否存在报警或物理急停未松开。"
                    )
            return (
                "无法开启面板控制：关节反馈暂未稳定（可能仍在微动或反馈超时），"
                "请确认机器人静止后重试；若仍未解锁请先点击「① 解除安全锁」。"
            )
        if "start requires hold" in lower:
            return "当前控制状态不支持直接切换，请先等待准备完成或点击「交回 VR / 退出控制」后重试。"
        if "release the active manual grip" in lower:
            return "检测到 VR 手柄 Grip 键仍被按住，请先松开 VR 手柄后再开启面板控制。"
        if "stop replay" in lower:
            return "机器人正在执行轨迹回放，请先停止回放后再开启面板控制。"
        if "control configuration is not ready" in lower:
            return "机器人控制配置正在加载中，请等待 2~3 秒后再试。"
        if "control core is not running" in lower:
            return "机器人端控制核心未运行，请检查机器人中间件是否已正常启动。"
        if clean and _contains_cjk(clean):
            return clean
        return "当前状态暂不允许该操作，请核对上方状态指引后重试。"
    if status_code == 503:
        return "机器人端控制服务尚未启动或正在关闭，请检查机器人上的中间件是否正常运行。"
    if clean and _contains_cjk(clean):
        return clean
    return f"机器人中间件返回异常（状态码 {status_code}），请检查机器人端中间件状态。"


def _read_safety_snapshot(client: Any) -> dict[str, Any] | None:
    fn = getattr(client, "get_safety_snapshot", None)
    if not callable(fn):
        return None
    try:
        return fn()
    except Exception:
        return None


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
        self._observed_safety_generation: int | None = None
        self._opener = urllib.request.build_opener(
            urllib.request.ProxyHandler({}),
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
                detail = exc.read().decode("utf-8", errors="replace").strip() or str(exc.reason or "")
                raise MiddlewareHttpError(
                    exc.code,
                    detail,
                    format_middleware_error(exc.code, detail),
                ) from exc
            except (urllib.error.URLError, ssl.SSLError, OSError) as exc:
                last_err = exc
                continue
        raise RuntimeError(
            f"无法连接机器人中间件 ({self.robot_ip}:{self.port})，请检查网线连接与机器人端中间件是否已启动。（{last_err}）"
        )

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

    @property
    def observed_safety_generation(self) -> int | None:
        return self._observed_safety_generation

    def observe_safety_generation(self, generation: Any) -> None:
        if isinstance(generation, int) and not isinstance(generation, bool):
            self._observed_safety_generation = generation

    def get_safety_snapshot(self, timeout: float = 1.2) -> dict[str, Any] | None:
        """Read safety lock, hardware readiness, and missing control peers from /api/status."""
        try:
            data = self._request("GET", "/api/status", timeout=timeout)
        except Exception:
            return None
        if not isinstance(data, dict):
            return None
        ros_info = data.get("ros") if isinstance(data.get("ros"), dict) else {}
        mux = ros_info.get("command_mux") if isinstance(ros_info.get("command_mux"), dict) else {}
        own = ros_info.get("ownership") if isinstance(ros_info.get("ownership"), dict) else {}
        required = {str(p) for p in (own.get("required_peers") or []) if p}
        peers_raw = own.get("peers")
        present = {str(p) for p in peers_raw.keys()} if isinstance(peers_raw, dict) else set()
        raw_safety = data.get("safety_stop_active")
        raw_hw = mux.get("hardware_ready")
        raw_gen = data.get("safety_generation")
        self.observe_safety_generation(raw_gen)
        return {
            "safety_stop_active": raw_safety if isinstance(raw_safety, bool) else None,
            "safety_generation": (
                raw_gen
                if isinstance(raw_gen, int) and not isinstance(raw_gen, bool)
                else None
            ),
            "hardware_ready": raw_hw if isinstance(raw_hw, bool) else None,
            "missing_peers": sorted(required - present),
            "ownership_state": str(own.get("state") or "").upper(),
        }

    def safety_resume(self, *, safety_generation: int | None = None) -> dict[str, Any]:
        """Submit explicit safety resume bound to the operator-observed safety_generation (never re-fetching live)."""
        body: dict[str, Any] = {"reason": "waist_jog_panel_resume"}
        gen = (
            safety_generation
            if (isinstance(safety_generation, int) and not isinstance(safety_generation, bool))
            else self._observed_safety_generation
        )
        if isinstance(gen, int) and not isinstance(gen, bool):
            body["safety_generation"] = gen
        return self._request("POST", "/api/safety/resume", body)

    def intervention_action(self, action: str, cancelled: threading.Event | None = None) -> dict[str, Any]:
        snap = self.get_ownership()
        state = str(snap.get("state", "")).upper()
        if state in {"ESTOP", "FAULT"} and action in {"start_model", "return"}:
            return {
                "accepted": False,
                "state": state,
                "error": "当前处于急停/故障锁定状态，请确认现场安全后，先点击「① 解除安全锁」，再点击「② 开启面板控制 (AUTO)」。",
            }
        if action == "start_model" and state == "HOLD":
            action = "return"
        last_exc: Exception | None = None
        res: dict[str, Any] = {}
        # X1L 第 7 轴静止编码器瞬时微分速度偶有 ±0.08 rad/s 抖动，短间隔重试即可命中稳态窗口
        attempts = 10 if action in ("start_model", "return") else 1
        cached_safety: dict[str, Any] | None = None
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
                raw_detail = str(getattr(exc, "raw_detail", "") or str(exc))
                if "not ready" in raw_detail.lower():
                    if attempt == 0:
                        cached_safety = _read_safety_snapshot(self)
                        if isinstance(cached_safety, dict) and (
                            cached_safety.get("safety_stop_active") is True
                            or bool(cached_safety.get("missing_peers"))
                            or cached_safety.get("hardware_ready") is False
                        ):
                            raise RuntimeError(
                                format_middleware_error(409, raw_detail, safety=cached_safety)
                            ) from exc
                    if attempt + 1 < attempts:
                        time.sleep(0.04)
                        updated = self.get_ownership()
                        if any(updated.get(k) != snap.get(k) for k in (
                            "controller_instance_id", "session_id", "epoch", "state"
                        )):
                            raise RuntimeError("控制状态已变更，请重新点击操作") from exc
                        continue
                    if cached_safety is None:
                        cached_safety = _read_safety_snapshot(self)
                    raise RuntimeError(
                        format_middleware_error(409, raw_detail, safety=cached_safety)
                    ) from exc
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
