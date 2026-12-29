"""相机流构建及 WebRTC / 快照 / MJPEG HTTP 路由。"""
from __future__ import annotations

import asyncio
import json
import time
import traceback
from typing import Any

from aiohttp import web

from .camera_process import CameraProcessService as CameraService


def _encode_bgr_to_jpeg(frame: Any, quality: int) -> bytes:
    import cv2

    success, encoded = cv2.imencode(
        ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, int(quality)]
    )
    if not success:
        raise RuntimeError("failed to encode frame")
    return encoded.tobytes()


async def _fetch_jpeg_frame(camera: Any, quality: int) -> bytes | None:
    latest_jpeg = getattr(camera, "latest_jpeg", None)
    if callable(latest_jpeg):
        data = await asyncio.to_thread(latest_jpeg, quality)
        if data is None:
            return None
        return data if isinstance(data, bytes) else bytes(data)
    frame = await asyncio.to_thread(camera.latest)
    if frame is None:
        return None
    if isinstance(frame, (bytes, bytearray, memoryview)):
        return bytes(frame)
    return await asyncio.to_thread(_encode_bgr_to_jpeg, frame, quality)


def build_camera_services(
    camera_config: dict[str, Any], domain_id: int
) -> tuple[dict[str, CameraService], dict[str, list[CameraService]], CameraService | None]:
    """根据相机配置构建按 ID 与按话题索引的 CameraService 集合。"""
    base_config = {
        key: value for key, value in camera_config.items() if key != "streams"
    }
    configured_streams = camera_config.get("streams", [])
    if not configured_streams:
        configured_streams = [
            {
                "id": "main",
                "name": "主相机",
                "topic": base_config.get("custom_topic", "")
                or base_config.get(
                    "topic", "/observation/cameras/head/color/compressed"
                ),
                "enabled": base_config.get("enabled", False),
            }
        ]

    cameras: dict[str, CameraService] = {}
    cameras_by_topic: dict[str, list[CameraService]] = {}
    for stream in configured_streams:
        if not base_config.get("enabled", False) or not stream.get("enabled", True):
            continue
        stream_config = {**base_config, **stream, "enabled": True}
        stream_id = str(stream_config.get("id", "main"))
        service = CameraService(stream_config, domain_id=domain_id)
        cameras[stream_id] = service
        active_topic = str(
            stream_config.get("custom_topic", "")
            or stream_config.get("topic", "/observation/cameras/head/color/compressed")
        )
        cameras_by_topic.setdefault(active_topic, []).append(service)

    primary = next(iter(cameras.values()), None)
    return cameras, cameras_by_topic, primary


def register_camera_routes(app: web.Application, runtime: Any) -> None:
    """注册 WebRTC 信令、接收端质量报告、相机状态、快照与 MJPEG 视频流路由。"""
    unavailable_log_cooldown_sec = 60.0
    unavailable_log_state: dict[tuple[str, str, str], tuple[float, int]] = {}

    def camera_for_request(request: web.Request) -> tuple[str, CameraService | None]:
        camera_id = str(request.match_info.get("camera_id", "")).strip()
        if camera_id:
            return camera_id, runtime.cameras.get(camera_id)
        default_id = next(iter(runtime.cameras), "")
        return default_id, runtime.cameras.get(default_id)

    def log_rejected_offer(
        peer_ip: str, target: str, reason: str, level: str, message: str
    ) -> None:
        now = time.monotonic()
        key = (peer_ip, target, reason)
        previous = unavailable_log_state.get(key)
        if previous is not None and (now - previous[0]) < unavailable_log_cooldown_sec:
            unavailable_log_state[key] = (previous[0], previous[1] + 1)
            return
        suppressed = previous[1] if previous is not None else 0
        if len(unavailable_log_state) >= 64:
            cutoff = now - unavailable_log_cooldown_sec * 2.0
            for stale_key in [
                item_key
                for item_key, (logged_at, _count) in unavailable_log_state.items()
                if logged_at < cutoff
            ]:
                unavailable_log_state.pop(stale_key, None)
        unavailable_log_state[key] = (now, 0)
        suffix = f" (suppressed {suppressed} repeated offers)" if suppressed else ""
        full_message = f"{message}{suffix}"
        runtime._log(level, full_message)
        print(f"[WebRTC] {level.upper()}: {full_message}", flush=True)

    async def webrtc_offer(request: web.Request) -> web.Response:
        camera_id, camera = camera_for_request(request)
        peer_ip = request.remote or "unknown"
        if camera is None:
            camera_config = runtime.config.get("camera", {})
            camera_enabled = bool(camera_config.get("enabled", False))
            target = camera_id or request.path
            if not camera_enabled:
                reason = "disabled"
                response_text = "camera projection is disabled"
                level = "info"
                message = (
                    f"Ignored WebRTC offer from {peer_ip} for {target}: "
                    "camera projection is disabled"
                )
            elif not runtime.cameras:
                reason = "disabled"
                response_text = "camera projection has no enabled streams"
                level = "info"
                message = (
                    f"Ignored WebRTC offer from {peer_ip} for {target}: "
                    "no camera streams are enabled"
                )
            else:
                reason = "stream_disabled"
                response_text = f"camera stream is disabled or unavailable: {camera_id}"
                level = "warning"
                message = (
                    f"Rejected WebRTC offer from {peer_ip} for {target}: "
                    f"camera stream '{camera_id}' is not enabled"
                )
            log_rejected_offer(peer_ip, target, reason, level, message)
            raise web.HTTPServiceUnavailable(
                text=response_text,
                headers={"X-Camera-Reason": reason},
            )
        try:
            body = await request.json()
        except (json.JSONDecodeError, ValueError) as exc:
            runtime._log("warning", f"Rejected invalid WebRTC JSON from {peer_ip}: {exc}")
            raise web.HTTPBadRequest(text=f"invalid WebRTC offer JSON: {exc}") from exc
        if (
            not isinstance(body, dict)
            or not isinstance(body.get("sdp"), str)
            or not body["sdp"].strip()
            or not isinstance(body.get("type"), str)
            or not body["type"].strip()
        ):
            runtime._log("warning", f"Rejected malformed WebRTC offer from {peer_ip}: missing sdp/type")
            raise web.HTTPBadRequest(text="WebRTC offer requires non-empty string fields: sdp, type")
        try:
            print(f"[WebRTC:{camera_id}] Offer received from {peer_ip}", flush=True)
            runtime._log("info", f"WebRTC {camera_id} offer received from {peer_ip}")
            answer = await camera.offer(body)
            print(f"[WebRTC:{camera_id}] Answer generated for {peer_ip}", flush=True)
            runtime._log("info", f"WebRTC {camera_id} answer generated for {peer_ip}")
            return web.json_response(answer)
        except ValueError as exc:
            runtime._log("warning", f"Rejected invalid WebRTC offer from {peer_ip}: {exc}")
            raise web.HTTPBadRequest(text=f"invalid WebRTC offer: {exc}") from exc
        except Exception as exc:
            if isinstance(exc, RuntimeError) and str(exc).startswith("ValueError:"):
                runtime._log("warning", f"Rejected invalid WebRTC offer from {peer_ip}: {exc}")
                raise web.HTTPBadRequest(text=f"invalid WebRTC offer: {exc}") from exc
            tb = traceback.format_exc()
            print(f"[WebRTC] Offer failed for {peer_ip}: {exc}\n{tb}", flush=True)
            runtime._log("error", f"WebRTC offer failed for {peer_ip}: {exc}\n{tb}")
            raise web.HTTPServiceUnavailable(text=f"WebRTC offer failed: {exc}") from exc

    async def receiver_report(request: web.Request) -> web.Response:
        _camera_id, camera = camera_for_request(request)
        if camera is None:
            raise web.HTTPNotFound(text="camera stream not found")
        if request.content_length is not None and request.content_length > 16384:
            raise web.HTTPRequestEntityTooLarge(
                max_size=16384, actual_size=request.content_length
            )
        raw = bytearray()
        async for chunk in request.content.iter_chunked(4096):
            raw.extend(chunk)
            if len(raw) > 16384:
                raise web.HTTPRequestEntityTooLarge(
                    max_size=16384, actual_size=len(raw)
                )
        try:
            payload = json.loads(raw)
            accepted = await camera.receiver_report(payload)
        except (ValueError, TypeError, RuntimeError) as exc:
            raise web.HTTPBadRequest(text=str(exc)) from exc
        return web.json_response({"accepted": accepted})

    async def get_camera_status(request: web.Request) -> web.Response:
        camera_id = str(request.match_info.get("camera_id", "")).strip()
        if camera_id:
            camera = runtime.cameras.get(camera_id)
            if camera is None:
                raise web.HTTPNotFound(text=f"camera stream not found: {camera_id}")
            return web.json_response(camera.status())
        streams = [camera.status() for camera in runtime.cameras.values()]
        camera_enabled = bool(runtime.config.get("camera", {}).get("enabled", False))
        status = dict(streams[0]) if streams else {"state": "disabled"}
        status["enabled"] = camera_enabled and bool(streams)
        status["streams"] = streams
        return web.json_response(status)

    async def get_camera_snapshot(request: web.Request) -> web.Response:
        _camera_id, camera = camera_for_request(request)
        if camera is None:
            raise web.HTTPServiceUnavailable(text="camera service is unavailable")
        try:
            jpeg_bytes = await _fetch_jpeg_frame(camera, 85)
        except Exception as exc:
            raise web.HTTPInternalServerError(text=str(exc)) from exc
        if jpeg_bytes is None:
            raise web.HTTPNotFound(text="no frame available")
        return web.Response(body=jpeg_bytes, content_type="image/jpeg")

    async def get_camera_stream(request: web.Request) -> web.StreamResponse:
        _camera_id, camera = camera_for_request(request)
        if camera is None:
            raise web.HTTPServiceUnavailable(text="camera service is unavailable")
        response = web.StreamResponse(
            status=200,
            reason="OK",
            headers={"Content-Type": "multipart/x-mixed-replace; boundary=frame"},
        )
        await response.prepare(request)
        try:
            while True:
                jpeg_bytes = await _fetch_jpeg_frame(camera, 80)
                if jpeg_bytes is not None:
                    await response.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                        + jpeg_bytes
                        + b"\r\n"
                    )
                await asyncio.sleep(0.033)
        except (asyncio.CancelledError, ConnectionResetError):
            pass
        return response

    app.router.add_post("/api/webrtc/offer", webrtc_offer)
    app.router.add_post("/api/webrtc/offer/{camera_id}", webrtc_offer)
    app.router.add_post("/offer", webrtc_offer)
    app.router.add_post("/offer/{camera_id}", webrtc_offer)
    app.router.add_post("/api/webrtc/receiver/{camera_id}", receiver_report)
    app.router.add_get("/api/camera/status", get_camera_status)
    app.router.add_get("/api/camera/status/{camera_id}", get_camera_status)
    app.router.add_get("/api/camera/snapshot", get_camera_snapshot)
    app.router.add_get("/api/camera/snapshot/{camera_id}", get_camera_snapshot)
    app.router.add_get("/api/camera/stream", get_camera_stream)
    app.router.add_get("/api/camera/stream/{camera_id}", get_camera_stream)

