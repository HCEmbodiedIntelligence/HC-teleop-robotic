from __future__ import annotations

import asyncio
import io
from fractions import Fraction
import os
import threading
import time
import uuid
from typing import Any

from .camera_metrics import CameraPipelineMetrics, instrument_sender

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None


def _is_jpeg_payload(fmt: str, data: Any) -> bool:
    fmt_lower = fmt.lower()
    if "png" in fmt_lower or "16uc" in fmt_lower:
        return False
    try:
        if isinstance(data, (bytes, bytearray, memoryview)):
            return len(data) >= 2 and data[0] == 0xFF and data[1] == 0xD8
        return len(data) >= 2 and int(data[0]) == 0xFF and int(data[1]) == 0xD8
    except Exception:
        return False


class CameraService:
    """Multi-source camera streaming service with WebRTC projection for VR headsets.

    Supports:
      1. ROS 2 topic subscription (CompressedImage / Image, default or custom topics)
      2. Direct Intel RealSense USB pipeline fallback
      3. Real-time H.264 WebRTC streaming to PICO / Meta Quest VR headsets
      4. Fresh-frame-only WebRTC output paced by camera capture timestamps
    """

    def __init__(self, config: dict[str, Any], domain_id: int = 14):
        self._metrics = CameraPipelineMetrics()
        self._fec_sender = None
        from .receiver_metrics import ReceiverMetrics
        self._receiver_metrics = ReceiverMetrics()
        self.config = config
        self.domain_id = int(domain_id)
        self._rtc_loop = None
        self._rtc_thread = None
        self._rtc_ready = threading.Event()
        self._offer_lock = None
        self._latest: Any = None
        self._frame_sequence = 0
        self._frame_arrival_ns = 0
        self._frame_capture_ns = 0
        self._encoded_arrival_ns = 0
        self._encoded_capture_ns = 0
        self._last_capture_at = 0.0
        self._last_send_at = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._decode_thread: threading.Thread | None = None
        self._decode_event = threading.Event()
        self._encoded_latest: bytes | None = None
        self._latest_jpeg_frame: bytes | None = None
        self._latest_frame_is_jpeg = False
        self._hw_jpeg_disabled = False
        self._hw_jpeg_supported: bool | None = None
        self._passthrough_jpeg_data: Any = None
        self._passthrough_jpeg_arrival_ns = 0
        self._passthrough_jpeg_seq = 0
        self._passthrough_jpeg_cache_seq = 0
        self._passthrough_jpeg_cache_bytes: bytes | None = None
        self._jpeg_cache: dict[int, tuple[tuple[str, int], float, bytes]] = {}
        self._jpeg_consumer_until = 0.0
        max_mjpeg_fps = float(config.get("mjpeg_max_fps", 30.0) or 30.0)
        self._jpeg_cache_min_interval = (1.0 / max_mjpeg_fps) if max_mjpeg_fps > 0 else 0.0
        self._pcs: set[Any] = set()
        self._stats_tasks: set[asyncio.Task[Any]] = set()
        self._frame_waiters: set[tuple[asyncio.AbstractEventLoop, asyncio.Event]] = set()
        self._frames_received = 0
        self._last_decoded_at = 0.0
        self._webrtc_frames_sent = 0
        self._status: dict[str, Any] = {
            "state": "disabled" if not config.get("enabled", False) else "starting",
            "source": config.get("source", "ros"),
            "topic": config.get("topic", "/observation/cameras/head/color/compressed"),
            "custom_topic": config.get("custom_topic", ""),
            "capture_fps": 0.0,
            "decoded_fps": 0.0,
            "jpeg_decode_ms": 0.0,
            "jpeg_decode_backend": "opencv",
            "webrtc_send_fps": 0.0,
            "webrtc_frames_sent": 0,
            "webrtc_frames_skipped": 0,
            "decode_frames_overwritten": 0,
            "fresh_frames_only": True,
            "webrtc_feedback_received": False,
            "webrtc_frame_age_ms": 0.0,
            "webrtc_source_age_ms": None,
            "webrtc_codec": "",
            "webrtc_bitrate_mbps": 0.0,
            "webrtc_target_bitrate_mbps": 0.0,
            "webrtc_encode_ms": 0.0,
            "webrtc_encoded_frame_kb": 0.0,
            "webrtc_forced_keyframes": 0,
            "webrtc_packets_sent": 0,
            "webrtc_remote_packets_lost": 0,
            "webrtc_fraction_lost_pct": 0.0,
            "webrtc_rtt_ms": None,
            "peers": 0,
            "webrtc_state": "idle",
            "ice_state": "new",
            "webrtc_error": None,
            "remote_ice_candidates": 0,
            "local_ice_candidates": 0,
            "error": None,
            "id": str(config.get("id", "main")),
            "name": str(config.get("name", "主相机")),
            "is_stereo": bool(
                config.get("stereo", False)
                or "stereo" in str(config.get("id", "")).lower()
                or "双目" in str(config.get("name", "")).lower()
                or "sbs" in str(config.get("id", "")).lower()
                or "stereo" in str(config.get("topic", "")).lower()
            ),
        }
        self._left_frame: np.ndarray | None = None
        self._right_frame: np.ndarray | None = None

    def start(self) -> None:
        if not self.config.get("enabled", False):
            return
        source = str(self.config.get("source", "ros")).lower()
        if source == "realsense":
            self._thread = threading.Thread(
                target=self._capture_loop_realsense, name="camera-realsense", daemon=True
            )
            self._thread.start()
        else:
            self._decode_thread = threading.Thread(
                target=self._decode_loop_ros,
                name="camera-ros-decode",
                daemon=True,
            )
            self._decode_thread.start()
            self._set_status(state="running", error=None)

    def handle_ros_message(self, topic: str, msg: Any) -> None:
        if not self.config.get("enabled", False):
            return
        arrival_ns = time.monotonic_ns()
        capture_ns = self._message_capture_ns(msg) or arrival_ns
        try:
            active_topic = self.config.get("custom_topic", "") or self.config.get("topic", "/observation/cameras/head/color/compressed")
            if active_topic and topic != active_topic and not topic.endswith(
                active_topic.lstrip("/")
            ):
                return

            frame = None
            if hasattr(msg, "data") and hasattr(msg, "format"):
                self._record_capture_frame(topic)
                fmt = str(getattr(msg, "format", "") or "")
                is_jpeg = _is_jpeg_payload(fmt, msg.data)
                if is_jpeg:
                    with self._lock:
                        self._passthrough_jpeg_data = msg.data
                        self._passthrough_jpeg_arrival_ns = arrival_ns
                        self._passthrough_jpeg_seq += 1
                        self._passthrough_jpeg_cache_seq = 0
                        self._passthrough_jpeg_cache_bytes = None
                # 没有 VR 客户端观看该路画面时，只统计输入帧率，不做 JPEG
                # 解码。MJPEG/快照对原始 JPEG 直接透传；非 JPEG（如深度 PNG）仅在有近期快照/流消费者时按需解码。
                if not self._pcs and not self._frame_waiters and (
                    is_jpeg or time.monotonic() >= self._jpeg_consumer_until
                ):
                    return
                if is_jpeg and self._can_use_hw_jpeg_passthrough():
                    jpeg_payload = (
                        msg.data if isinstance(msg.data, bytes) else bytes(msg.data)
                    )
                    waiters = []
                    accepted = False
                    with self._lock:
                        if not self._hw_jpeg_disabled and arrival_ns >= self._frame_arrival_ns:
                            self._latest_jpeg_frame = jpeg_payload
                            self._latest_frame_is_jpeg = True
                            self._frame_sequence += 1
                            self._frame_arrival_ns = arrival_ns
                            self._frame_capture_ns = capture_ns
                            self._last_decoded_at = time.monotonic()
                            self._status["jpeg_decode_ms"] = None
                            self._status["jpeg_decode_backend"] = "nvjpegdec"
                            waiters = list(self._frame_waiters)
                            accepted = True
                    if accepted:
                        self._metrics.record("decode")
                        for loop, event in waiters:
                            if not loop.is_closed():
                                loop.call_soon_threadsafe(event.set)
                    return
                with self._lock:
                    if self._encoded_latest is not None:
                        self._status["decode_frames_overwritten"] += 1
                    self._encoded_latest = bytes(msg.data)
                    self._encoded_arrival_ns = arrival_ns
                    self._encoded_capture_ns = capture_ns
                self._decode_event.set()
                return
            elif hasattr(msg, "data") and hasattr(msg, "encoding"):
                self._record_capture_frame(topic)
                if (
                    not self._pcs
                    and not self._frame_waiters
                    and time.monotonic() >= self._jpeg_consumer_until
                ):
                    return
                if np is not None and cv2 is not None:
                    if msg.encoding in ("bgr8", "8UC3"):
                        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
                    elif msg.encoding == "rgb8":
                        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
                        frame = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                    elif msg.encoding == "mono8":
                        mono = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width))
                        frame = cv2.cvtColor(mono, cv2.COLOR_GRAY2BGR)

            if frame is not None:
                self._accept_frame(
                    frame,
                    topic,
                    count_capture=False,
                    arrival_ns=arrival_ns,
                    capture_ns=capture_ns,
                )
        except Exception as exc:
            self._set_status(error=f"decode error: {exc}")

    def _ensure_rtc_loop(self):
        if self._rtc_loop is not None:
            return
        def run():
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            self._rtc_loop = loop
            self._rtc_ready.set()
            try:
                loop.run_forever()
            finally:
                loop.run_until_complete(loop.shutdown_asyncgens())
                loop.run_until_complete(loop.shutdown_default_executor())
                loop.close()
        self._rtc_thread = threading.Thread(target=run, name="camera-webrtc", daemon=True)
        self._rtc_thread.start()
        self._rtc_ready.wait()

    async def _close_peers(self):
        tasks = list(self._stats_tasks)
        self._stats_tasks.clear()
        for task in tasks:
            task.cancel()
        pcs = list(self._pcs)
        self._pcs.clear()
        for pc in pcs:
            try:
                await pc.close()
            except Exception:
                pass
    async def stop(self) -> None:
        if self._rtc_loop is not None:
            await asyncio.wrap_future(asyncio.run_coroutine_threadsafe(
                self._close_peers(), self._rtc_loop))
            self._rtc_loop.call_soon_threadsafe(self._rtc_loop.stop)
            await asyncio.to_thread(self._rtc_thread.join, 5.0)
            self._rtc_loop = None
            self._rtc_thread = None
            self._rtc_ready.clear()
        else:
            await self._close_peers()
        self._stop.set()
        self._decode_event.set()
        if self._decode_thread is not None and self._decode_thread.is_alive():
            await asyncio.to_thread(self._decode_thread.join, 2.0)
            self._decode_thread = None
        if self._thread is not None and self._thread.is_alive():
            await asyncio.to_thread(self._thread.join, 2.0)
            self._thread = None
        with self._lock:
            waiters = list(self._frame_waiters)
            self._frame_waiters.clear()
            self._latest = None
            self._latest_jpeg_frame = None
            self._latest_frame_is_jpeg = False
            self._hw_jpeg_disabled = False
            self._passthrough_jpeg_data = None
            self._passthrough_jpeg_arrival_ns = 0
            self._passthrough_jpeg_seq = 0
            self._passthrough_jpeg_cache_seq = 0
            self._passthrough_jpeg_cache_bytes = None
            self._jpeg_cache.clear()
            self._jpeg_consumer_until = 0.0
            self._frames_received = 0
            self._status["state"] = "stopped"
            self._status["capture_fps"] = 0.0
            self._status["webrtc_send_fps"] = 0.0
            self._status["webrtc_frames_sent"] = 0
            self._status["peers"] = 0
        for loop, event in waiters:
            if not loop.is_closed():
                loop.call_soon_threadsafe(event.set)

    @staticmethod
    def _message_capture_ns(msg: Any) -> int:
        """Return the ROS capture stamp, or zero when the source has none."""
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        if stamp is None:
            return 0
        sec = int(getattr(stamp, "sec", 0) or 0)
        nanosec = int(getattr(stamp, "nanosec", 0) or 0)
        value = sec * 1_000_000_000 + nanosec
        return value if value > 0 else 0

    def status(self) -> dict[str, Any]:
        with self._lock:
            result = dict(self._status)
        now = time.monotonic()
        if now - self._last_capture_at > 1.8:
            result["capture_fps"] = 0.0
        if now - self._last_decoded_at > 1.8:
            result["decoded_fps"] = 0.0
        if now - self._last_send_at > 1.8:
            result["webrtc_send_fps"] = 0.0
        result.update(
            id=str(self.config.get("id", "main")),
            name=str(self.config.get("name", "主相机")),
            source=self.config.get("source", "ros"),
            topic=self.config.get("topic", "/observation/cameras/head/color/compressed"),
            custom_topic=self.config.get("custom_topic", ""),
            width=self.config.get("width", 640),
            height=self.config.get("height", 400),
            target_fps=self.config.get("fps", 30),
            codec=self.config.get("codec", "H264"),
            is_stereo=bool(
                self.config.get("stereo", False)
                or "stereo" in str(self.config.get("id", "")).lower()
                or "双目" in str(self.config.get("name", "")).lower()
                or "sbs" in str(self.config.get("id", "")).lower()
                or "stereo" in str(self.config.get("topic", "")).lower()
            ),
            peers=len(self._pcs),
        )
        if self._fec_sender is not None:
            result["webrtc_fec"] = self._fec_sender.snapshot()
        result.update(self._metrics.snapshot())
        result.update(self._receiver_metrics.snapshot())
        if result["state"] in ("disabled", "stopped"):
            for key in ("capture_fps", "decoded_fps", "webrtc_send_fps", "webrtc_submit_fps", "webrtc_output_fps"):
                result[key] = 0.0
        return result

    def receiver_report(self, payload):
        return self._receiver_metrics.ingest(payload)

    def set_frame(self, image: Any) -> None:
        """Manually push a BGR numpy image frame."""
        self._accept_frame(image, str(self.config.get("topic", "manual")),
                           arrival_ns=time.monotonic_ns())

    def _can_use_hw_jpeg_passthrough(self) -> bool:
        if self._hw_jpeg_disabled:
            return False
        if str(self.config.get("codec", "H264")).upper() != "H264":
            return False
        if str(self.config.get("encoder_backend", "x264")).lower() not in ("jetson", "auto"):
            return False
        if self._hw_jpeg_supported is None:
            try:
                from .jetson_h264 import jetson_jpeg_pipeline_available

                self._hw_jpeg_supported = bool(jetson_jpeg_pipeline_available())
            except Exception:
                self._hw_jpeg_supported = False
        return bool(self._hw_jpeg_supported)

    def _disable_hw_jpeg_passthrough(self, consumed_arrival_ns: int = 0) -> None:
        wake_decode = False
        with self._lock:
            self._hw_jpeg_disabled = True
            if self._latest_frame_is_jpeg:
                self._latest = None
            self._latest_frame_is_jpeg = False
            self._status["jpeg_decode_backend"] = "opencv"
            # The encoder is finishing the triggering JPEG. Keep any newer arrival.
            if (self._passthrough_jpeg_data is not None
                    and self._passthrough_jpeg_arrival_ns > consumed_arrival_ns
                    and self._encoded_latest is None):
                self._encoded_latest = (
                    self._passthrough_jpeg_data
                    if isinstance(self._passthrough_jpeg_data, bytes)
                    else bytes(self._passthrough_jpeg_data)
                )
                self._encoded_arrival_ns = self._passthrough_jpeg_arrival_ns
                self._encoded_capture_ns = self._frame_capture_ns or self._passthrough_jpeg_arrival_ns
                wake_decode = True
        if wake_decode:
            self._decode_event.set()

    def latest(self) -> Any:
        raw_jpeg = None
        jpeg_arrival = 0
        with self._lock:
            if (
                self._latest is not None
                and not self._latest_frame_is_jpeg
                and self._frame_arrival_ns >= self._passthrough_jpeg_arrival_ns
            ):
                return self._latest
            if self._passthrough_jpeg_data is not None:
                raw_jpeg = (
                    self._passthrough_jpeg_data
                    if isinstance(self._passthrough_jpeg_data, bytes)
                    else bytes(self._passthrough_jpeg_data)
                )
                jpeg_arrival = self._passthrough_jpeg_arrival_ns
            elif self._latest is not None:
                return self._latest
        if raw_jpeg is not None and cv2 is not None and np is not None:
            buf = np.frombuffer(raw_jpeg, dtype=np.uint8)
            decoded = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            decoded = self._normalize_frame(decoded)
            if decoded is not None:
                with self._lock:
                    if self._latest is None or jpeg_arrival >= self._frame_arrival_ns:
                        self._latest = decoded
                return decoded
        return self._generate_placeholder()

    def latest_jpeg(self, quality: int = 80) -> bytes | None:
        """Return JPEG bytes, passing through CompressedImage JPEG payloads or caching BGR encodes."""
        quality = max(1, min(100, int(quality)))
        now = time.monotonic()
        passthrough_raw: Any = None
        passthrough_seq = 0
        frame: Any = None
        source_tag: tuple[str, int] | None = None

        with self._lock:
            self._jpeg_consumer_until = now + 2.0
            if (
                self._passthrough_jpeg_data is not None
                and self._passthrough_jpeg_arrival_ns >= self._frame_arrival_ns
            ):
                if (
                    self._passthrough_jpeg_cache_seq == self._passthrough_jpeg_seq
                    and self._passthrough_jpeg_cache_bytes is not None
                ):
                    return self._passthrough_jpeg_cache_bytes
                passthrough_raw = self._passthrough_jpeg_data
                passthrough_seq = self._passthrough_jpeg_seq
            else:
                frame = self._latest
                source_tag = (
                    ("frame", self._frame_sequence)
                    if frame is not None
                    else ("placeholder", int(time.time()))
                )
                cached = self._jpeg_cache.get(quality)
                if cached is not None:
                    cached_tag, cached_at, cached_bytes = cached
                    if cached_tag == source_tag:
                        return cached_bytes
                    if (
                        source_tag[0] == "frame"
                        and cached_tag[0] == "frame"
                        and self._jpeg_cache_min_interval > 0.0
                        and (now - cached_at) < self._jpeg_cache_min_interval
                    ):
                        return cached_bytes

        if passthrough_raw is not None:
            jpeg_bytes = (
                passthrough_raw
                if isinstance(passthrough_raw, bytes)
                else bytes(passthrough_raw)
            )
            with self._lock:
                if self._passthrough_jpeg_seq == passthrough_seq:
                    self._passthrough_jpeg_cache_seq = passthrough_seq
                    self._passthrough_jpeg_cache_bytes = jpeg_bytes
            return jpeg_bytes

        if frame is None:
            frame = self._generate_placeholder()
        if frame is None or cv2 is None:
            return None
        success, encoded = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality]
        )
        if not success:
            return None
        jpeg_bytes = encoded.tobytes()
        with self._lock:
            if len(self._jpeg_cache) >= 8 and quality not in self._jpeg_cache:
                self._jpeg_cache.clear()
            self._jpeg_cache[quality] = (source_tag, now, jpeg_bytes)
        return jpeg_bytes

    def _generate_placeholder(self) -> Any:
        if np is None:
            return None
        w = int(self.config.get("width", 640) or 640)
        h = int(self.config.get("height", 400) or 400)
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[:] = (25, 25, 30)
        if cv2 is not None:
            topic = self.config.get("topic", "/observation/cameras/head/color/compressed")
            custom_topic = self.config.get("custom_topic", "")
            active_topic = custom_topic if custom_topic else topic
            fps = self.config.get("fps", 30)
            cv2.putText(
                img,
                "HC-Teleop Camera Stream",
                (20, h // 2 - 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 128),
                2,
            )
            cv2.putText(
                img,
                f"Awaiting Topic: {active_topic}",
                (20, h // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (220, 220, 220),
                1,
            )
            cv2.putText(
                img,
                f"Status: Ready | Target: {fps} FPS",
                (20, h // 2 + 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (160, 160, 160),
                1,
            )
            cv2.putText(
                img,
                f"Time: {time.strftime('%H:%M:%S')}",
                (20, h - 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (100, 100, 100),
                1,
            )
        return img

    def _set_status(self, **changes: Any) -> None:
        with self._lock:
            self._status.update(changes)

    def _record_capture_frame(self, topic: str) -> None:
        """Count source callbacks without decoding/copying their images."""
        self._metrics.record("capture")
        with self._lock:
            self._frames_received += 1
            self._last_capture_at = time.monotonic()
            self._status.update(topic=topic, state="running", error=None)

    def _accept_frame(
        self,
        frame: Any,
        topic: str,
        *,
        count_capture: bool = True,
        arrival_ns: int | None = None,
        capture_ns: int | None = None,
    ) -> None:
        arrival_ns = time.monotonic_ns() if arrival_ns is None else arrival_ns
        capture_ns = arrival_ns if capture_ns is None else capture_ns
        frame = self._normalize_frame(frame)
        if frame is None:
            return
        with self._lock:
            if arrival_ns < self._frame_arrival_ns:
                return  # A late decoder must not overwrite a newer frame.
            self._latest = frame
            self._latest_frame_is_jpeg = False
            self._frame_sequence += 1
            self._frame_arrival_ns = arrival_ns
            self._frame_capture_ns = capture_ns
            waiters = list(self._frame_waiters)
        for loop, event in waiters:
            if not loop.is_closed():
                loop.call_soon_threadsafe(event.set)
        if count_capture:
            self._record_capture_frame(topic)

    def _record_decoded_frame(self, decode_ms: float) -> None:
        self._metrics.record("decode")
        with self._lock:
            self._last_decoded_at = time.monotonic()
            self._status["jpeg_decode_ms"] = round(float(decode_ms), 2)
            self._status["jpeg_decode_backend"] = "opencv"

    def _normalize_frame(self, frame: Any) -> Any:
        """Make ROS frames match the configured WebRTC encoder dimensions."""
        if frame is None or cv2 is None:
            return frame
        target_w = max(2, int(self.config.get("width", 640) or 640))
        target_h = max(2, int(self.config.get("height", 400) or 400))
        # yuv420p requires even dimensions.
        target_w -= target_w % 2
        target_h -= target_h % 2
        height, width = frame.shape[:2]
        if width != target_w or height != target_h:
            interpolation = (
                cv2.INTER_AREA
                if width > target_w or height > target_h
                else cv2.INTER_LINEAR
            )
            frame = cv2.resize(frame, (target_w, target_h), interpolation=interpolation)
        if np is not None and not frame.flags.c_contiguous:
            frame = np.ascontiguousarray(frame)
        return frame

    def _record_webrtc_frame(self) -> None:
        """Count fresh frames handed to the encoder, not receiver display."""
        self._metrics.record("submit")
        with self._lock:
            self._last_send_at = time.monotonic()
            self._webrtc_frames_sent += 1

    def _reset_webrtc_rate(self) -> None:
        self._fec_sender = None
        self._set_status(webrtc_fec={"requested": bool(self.config.get("fec", {}).get("enabled", False)),
                                     "state": "inactive", "reason": None})
        self._metrics.reset_sender()
        with self._lock:
            self._webrtc_frames_sent = 0
            self._status["webrtc_send_fps"] = 0.0
            self._status["webrtc_frames_sent"] = 0
            self._status["webrtc_frames_skipped"] = 0
            self._status["jpeg_fallback_reason"] = None
            self._status["jpeg_decode_failed_frames"] = 0
            self._status["decode_frames_overwritten"] = 0
            self._status["webrtc_feedback_received"] = False
            self._status["webrtc_frame_age_ms"] = 0.0
            self._status["webrtc_source_age_ms"] = None
            self._status["webrtc_codec"] = ""
            self._status["webrtc_bitrate_mbps"] = 0.0
            self._status["webrtc_target_bitrate_mbps"] = 0.0
            self._status["webrtc_encode_ms"] = 0.0
            self._status["webrtc_encoded_frame_kb"] = 0.0
            self._status["webrtc_forced_keyframes"] = 0
            self._status["webrtc_packets_sent"] = 0
            self._status["webrtc_remote_packets_lost"] = 0
            self._status["webrtc_fraction_lost_pct"] = 0.0
            self._status["webrtc_rtt_ms"] = None

    async def _monitor_sender_stats(self, pc: Any, sender: Any) -> None:
        """Expose RTCP feedback so low headset FPS can be attributed correctly."""
        previous_bytes: int | None = None
        previous_at: float | None = None
        try:
            while pc in self._pcs and pc.connectionState not in ("failed", "closed"):
                report = await sender.getStats()
                outbound = next(
                    (item for item in report.values() if item.type == "outbound-rtp" and item.kind == "video"),
                    None,
                )
                remote = next(
                    (item for item in report.values() if item.type == "remote-inbound-rtp" and item.kind == "video"),
                    None,
                )
                now = time.monotonic()
                changes: dict[str, Any] = {}
                if outbound is not None:
                    sent_bytes = int(outbound.bytesSent)
                    if previous_bytes is not None and previous_at is not None and now > previous_at:
                        changes["webrtc_bitrate_mbps"] = round(
                            (sent_bytes - previous_bytes) * 8 / (now - previous_at) / 1_000_000,
                            3,
                        )
                    previous_bytes, previous_at = sent_bytes, now
                    changes["webrtc_packets_sent"] = int(outbound.packetsSent)
                if remote is not None:
                    changes.update(
                        webrtc_feedback_received=True,
                        webrtc_remote_packets_lost=int(remote.packetsLost),
                        # RTCP stores this as an unsigned 8-bit fraction of 256.
                        webrtc_fraction_lost_pct=round(
                            float(remote.fractionLost) * 100.0 / 256.0, 2
                        ),
                        webrtc_rtt_ms=(
                            round(float(remote.roundTripTime) * 1000, 1)
                            if remote.roundTripTime is not None
                            else None
                        ),
                    )
                encoder = getattr(sender, "_RTCRtpSender__encoder", None)
                if encoder is not None:
                    encoder_name = type(encoder).__name__
                    changes["webrtc_codec"] = (
                        "H264" if "H264" in encoder_name else "VP8" if "Vp8" in encoder_name else encoder_name
                    )
                    changes["encoder_backend_requested"] = getattr(encoder, "requested_backend", None)
                    changes["encoder_backend_actual"] = getattr(encoder, "actual_backend", "software-vp8" if "Vp8" in encoder_name else None)
                    changes["jpeg_decode_backend"] = "nvjpegdec" if getattr(encoder, "hardware_jpeg_decode", False) else "opencv"
                    changes["encoder_fallback_reason"] = getattr(encoder, "fallback_reason", "VP8 uses software encoding; Jetson/NVENC applies to H264." if "Vp8" in encoder_name and self.config.get("encoder_backend", "x264") != "x264" else None)
                    changes["jpeg_fallback_reason"] = getattr(encoder, "jpeg_fallback_reason", None)
                    changes["jpeg_decode_failed_frames"] = getattr(encoder, "jpeg_decode_failed_frames", 0)
                    changes["encoder_configured_bitrate"] = getattr(encoder, "configured_bitrate", None)
                    changes["encoder_reconfigurations"] = getattr(encoder, "reconfigurations", 0)
                    changes["encoder_dynamic_bitrate_updates"] = getattr(encoder, "dynamic_bitrate_updates", 0)
                    target_bitrate = getattr(encoder, "target_bitrate", None)
                    if target_bitrate is not None:
                        changes["webrtc_target_bitrate_mbps"] = round(
                            float(target_bitrate) / 1_000_000, 3
                        )
                    encode_ms = getattr(encoder, "average_encode_ms", None)
                    if encode_ms is not None:
                        changes["webrtc_encode_ms"] = round(float(encode_ms), 2)
                    encoded_bytes = getattr(encoder, "last_payload_bytes", None)
                    if encoded_bytes is not None:
                        changes["webrtc_encoded_frame_kb"] = round(
                            float(encoded_bytes) / 1024.0, 2
                        )
                    forced_keyframes = getattr(encoder, "forced_keyframes", None)
                    if forced_keyframes is not None:
                        changes["webrtc_forced_keyframes"] = int(forced_keyframes)
                if changes:
                    self._set_status(**changes)
                await asyncio.sleep(1.0)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self._set_status(webrtc_error=f"stats error: {type(exc).__name__}: {exc}")

    def _decode_loop_ros(self) -> None:
        active_topic = self.config.get("custom_topic", "") or self.config.get(
            "topic", "/observation/cameras/head/color/compressed"
        )
        while not self._stop.is_set():
            self._decode_event.wait(0.5)
            self._decode_event.clear()
            with self._lock:
                payload = self._encoded_latest
                arrival_ns = self._encoded_arrival_ns
                capture_ns = self._encoded_capture_ns
                self._encoded_latest = None
            if not payload or np is None or cv2 is None:
                continue
            try:
                decode_started = time.perf_counter()
                buf = np.frombuffer(payload, dtype=np.uint8)
                frame = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
                if frame is not None and frame.ndim == 2 and frame.dtype == np.uint16:
                    # X1 depth is a lossless PNG in millimetres. Visualize only
                    # the display copy; ROS recording retains the original data.
                    valid = frame > 0
                    intensity = (255 * (1 - np.clip(frame.astype(np.float32) / 5000, 0, 1))).astype(np.uint8)
                    frame = cv2.applyColorMap(intensity, cv2.COLORMAP_TURBO)
                    frame[~valid] = 0
                elif frame is not None and frame.ndim == 2:
                    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                elif frame is not None and frame.shape[2] == 4:
                    frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
                if frame is not None:
                    self._record_decoded_frame(
                        (time.perf_counter() - decode_started) * 1000.0
                    )
                    self._accept_frame(
                        frame,
                        str(active_topic),
                        count_capture=False,
                        arrival_ns=arrival_ns,
                        capture_ns=capture_ns,
                    )
            except Exception as exc:
                self._set_status(error=f"decode error: {exc}")



    def _capture_loop_realsense(self) -> None:
        """Direct Intel RealSense pipeline capture fallback."""
        pipeline = None
        try:
            import pyrealsense2 as rs

            pipeline = rs.pipeline()
            rs_config = rs.config()
            rs_config.enable_stream(
                rs.stream.color,
                int(self.config.get("width", 640)),
                int(self.config.get("height", 480)),
                rs.format.bgr8,
                int(self.config.get("fps", 30)),
            )
            pipeline.start(rs_config)
            self._set_status(state="running", error=None)
            frames = 0
            window_start = time.perf_counter()
            while not self._stop.is_set():
                frame_set = pipeline.wait_for_frames(1000)
                color = frame_set.get_color_frame()
                if not color:
                    continue
                arrival_ns = time.monotonic_ns()
                image = np.ascontiguousarray(np.asanyarray(color.get_data())).copy()
                self._accept_frame(image, "realsense", arrival_ns=arrival_ns)
                frames += 1
                elapsed = time.perf_counter() - window_start
                if elapsed >= 1.0:
                    self._set_status(capture_fps=round(frames / elapsed, 1))
                    frames = 0
                    window_start = time.perf_counter()
        except Exception as exc:
            self._set_status(state="error", error=f"{type(exc).__name__}: {exc}")
        finally:
            if pipeline is not None:
                try:
                    pipeline.stop()
                except Exception:
                    pass
            if self.status()["state"] != "error":
                self._set_status(state="stopped")

    def platform_video_track(self):
        """Subscribe to the native latest-frame buffer of this camera."""
        return self._create_video_track()

    def _create_video_track(self):
        import av
        from aiortc import VideoStreamTrack
        from aiortc.mediastreams import MediaStreamError

        camera = self

        class LatestFrameTrack(VideoStreamTrack):
            def __init__(self):
                super().__init__()
                self._sequence = 0
                self._pts = -1
                self._clock_origin_ns = None
                self._period = 1.0 / max(1.0, float(camera.config.get("fps", 30) or 30))
                self._next_send_at = None
                self._dimensions = None
                self._loop = asyncio.get_running_loop()
                self._frame_event = asyncio.Event()
                with camera._lock:
                    camera._frame_waiters.add((self._loop, self._frame_event))

            def stop(self):
                with camera._lock:
                    camera._frame_waiters.discard((self._loop, self._frame_event))
                self._frame_event.set()
                super().stop()

            async def recv(self):
                # Keep a real 90 kHz clock even when encoding/sending misses a
                # slot. Counting every delivered frame as 1/30 s makes a 20 FPS
                # stream's media clock run 33% slow and disrupts receiver playout.
                while self.readyState == "live" and not camera._stop.is_set():
                    if self._next_send_at is not None:
                        delay = self._next_send_at - self._loop.time()
                        if delay > 0:
                            await asyncio.sleep(delay)
                    self._frame_event.clear()
                    with camera._lock:
                        sequence = camera._frame_sequence
                        arrival_ns = camera._frame_arrival_ns
                        capture_ns = camera._frame_capture_ns
                        is_jpeg_frame = (
                            camera._latest_frame_is_jpeg and not camera._hw_jpeg_disabled
                        )
                        jpeg_payload = camera._latest_jpeg_frame if is_jpeg_frame else None
                        image = None if is_jpeg_frame else camera._latest
                    now_ns = time.monotonic_ns()
                    max_age_ns = int(max(1, float(camera.config.get("max_frame_age_ms", 250))) * 1_000_000)
                    if ((image is None and jpeg_payload is None) or sequence == self._sequence
                            or now_ns - arrival_ns > max_age_ns):
                        # Publication after clear() leaves the event set. An old
                        # frame is never repeated while the source is stalled.
                        await self._frame_event.wait()
                        continue
                    if self.readyState != "live" or camera._stop.is_set():
                        break
                    skipped = max(0, sequence - self._sequence - 1) if self._sequence else 0
                    self._sequence = sequence
                    if self._clock_origin_ns is None:
                        self._clock_origin_ns = now_ns
                    pts = max(self._pts + 1, (now_ns - self._clock_origin_ns) * 90000 // 1_000_000_000)
                    self._pts = pts
                    if jpeg_payload is not None:
                        from .jetson_h264 import attach_jpeg_frame

                        target_w = max(2, int(camera.config.get("width", 640) or 640))
                        target_h = max(2, int(camera.config.get("height", 400) or 400))
                        target_w -= target_w % 2
                        target_h -= target_h % 2
                        self._dimensions = (target_w, target_h)
                        frame = av.VideoFrame(2, 2, "yuv420p")
                        frame.pts = pts
                        frame.time_base = Fraction(1, 90000)
                        attach_jpeg_frame(
                            frame,
                            jpeg_payload,
                            target_w,
                            target_h,
                            on_fallback=lambda ts=arrival_ns: camera._disable_hw_jpeg_passthrough(ts),
                        )
                    else:
                        h, w = image.shape[:2]
                        if self._dimensions is None:
                            self._dimensions = (w, h)
                        elif self._dimensions != (w, h):
                            image = cv2.resize(image, self._dimensions)
                        frame = av.VideoFrame.from_ndarray(np.ascontiguousarray(image), format="bgr24")
                        frame.pts = pts
                        frame.time_base = Fraction(1, 90000)
                    source_age_ms = (time.time_ns() - capture_ns) / 1_000_000
                    with camera._lock:
                        camera._status["webrtc_frames_skipped"] += skipped
                        camera._status["webrtc_frame_age_ms"] = round((now_ns - arrival_ns) / 1_000_000, 2)
                        camera._status["webrtc_source_age_ms"] = round(source_age_ms, 2) if 0 <= source_age_ms < 60_000 else None
                    self._handoff_at = time.monotonic()
                    camera._record_webrtc_frame()
                    next_slot = (self._next_send_at + self._period
                                 if self._next_send_at is not None else self._loop.time() + self._period)
                    self._next_send_at = (next_slot if next_slot > self._loop.time()
                                          else self._loop.time() + self._period)
                    return frame
                raise MediaStreamError

        return LatestFrameTrack()

    async def offer(self, data: dict[str, Any]) -> dict[str, str]:
        # Keep RTP and encoder completions independent of HTTP/telemetry work.
        self._ensure_rtc_loop()
        return await asyncio.wrap_future(asyncio.run_coroutine_threadsafe(
            self._offer(data), self._rtc_loop))

    async def _offer(self, data: dict[str, Any]) -> dict[str, str]:
        if self._offer_lock is None:
            self._offer_lock = asyncio.Lock()
        async with self._offer_lock:
            from .fast_h264 import encoder_backend
            token = encoder_backend.set(self.config.get("encoder_backend", "x264"))
            try:
                return await self._offer_locked(data)
            finally:
                encoder_backend.reset(token)

    async def _offer_locked(self, data: dict[str, Any]) -> dict[str, str]:
        if self.status()["state"] not in ("running", "starting"):
            raise RuntimeError(self.status().get("error") or "camera service is not running")
        try:
            import av
            from aiortc import (
                RTCPeerConnection,
                RTCConfiguration,
                RTCIceServer,
                RTCRtpSender,
                RTCSessionDescription,
                VideoStreamTrack,
            )
        except ImportError as exc:
            raise RuntimeError(f"WebRTC dependencies unavailable: {exc}") from exc

        from .fast_h264 import install_fast_h264_encoder

        install_fast_h264_encoder()

        # Only exchange complete SDP: there is no trickle ICE endpoint.
        remote_candidates = sum(
            line.startswith("a=candidate:") for line in data.get("sdp", "").splitlines()
        )
        stream_id = self.config.get("id", "main")
        print(f"[WebRTC {stream_id}] offer candidates={remote_candidates}", flush=True)
        if remote_candidates == 0:
            message = "Offer has no ICE candidates; wait for ICE gathering before sending"
            self._set_status(webrtc_error=message, remote_ice_candidates=0)
            raise ValueError(message)

        # 清理旧连接，避免多会话冲突
        for old_pc in list(self._pcs):
            try:
                await old_pc.close()
            except Exception:
                pass
            self._pcs.discard(old_pc)

        remote = RTCSessionDescription(sdp=data["sdp"], type=data["type"])
        # Robot/headset pairing is normally on the LAN. Avoid aiortc's public
        # default STUN timeout on every connection; deployments needing NAT
        # traversal can explicitly configure their ICE servers.
        ice_servers = [RTCIceServer(**item) if isinstance(item, dict)
                       else RTCIceServer(urls=item)
                       for item in self.config.get("ice_servers", [])]
        pc = RTCPeerConnection(RTCConfiguration(iceServers=ice_servers))
        self._pcs.add(pc)
        self._reset_webrtc_rate()
        telemetry_session_id = uuid.uuid4().hex
        self._receiver_metrics.reset(telemetry_session_id)
        self._set_status(
            webrtc_state="connecting", ice_state="new", webrtc_error=None,
            remote_ice_candidates=remote_candidates, local_ice_candidates=0,
        )

        @pc.on("iceconnectionstatechange")
        def on_ice_state():
            print(f"[WebRTC {stream_id}] ICE -> {pc.iceConnectionState}", flush=True)
            if pc in self._pcs:
                self._set_status(ice_state=pc.iceConnectionState)
                if pc.iceConnectionState == "failed":
                    self._set_status(webrtc_error="ICE failed: check peer candidates and UDP connectivity")

        @pc.on("connectionstatechange")
        def on_conn_state():
            print(f"[WebRTC {stream_id}] peer -> {pc.connectionState}", flush=True)
            if pc in self._pcs:
                self._set_status(webrtc_state=pc.connectionState)
                if pc.connectionState == "failed":
                    self._set_status(webrtc_error="WebRTC connection failed; inspect ICE state and UDP connectivity")

        track = self._create_video_track()
        sender = pc.addTrack(track)
        stats_task = asyncio.create_task(self._monitor_sender_stats(pc, sender))
        self._stats_tasks.add(stats_task)
        stats_task.add_done_callback(self._stats_tasks.discard)

        try:
            transceiver = next(item for item in pc.getTransceivers() if item.sender == sender)
            requested_codec = str(self.config.get("codec", "H264")).lower()
            requested_mime = f"video/{requested_codec}"
            preferred = [
                codec
                for codec in RTCRtpSender.getCapabilities("video").codecs
                if codec.mimeType.lower() in (requested_mime, "video/rtx")
            ]
            if not any(codec.mimeType.lower() == requested_mime for codec in preferred):
                preferred = [
                    codec
                    for codec in RTCRtpSender.getCapabilities("video").codecs
                    if codec.mimeType.lower() in ("video/h264", "video/vp8", "video/rtx")
                ]
            if preferred:
                transceiver.setCodecPreferences(preferred)
        except Exception:
            pass

        @pc.on("connectionstatechange")
        async def connection_state_changed() -> None:
            if pc.connectionState in ("failed", "closed"):
                await pc.close()
                self._pcs.discard(pc)
                if not self._pcs:
                    self._receiver_metrics.reset(None)
                    self._reset_webrtc_rate()

        try:
            await pc.setRemoteDescription(remote)
            from .fec_sender import configure_fec
            self._fec_sender, fec_status = configure_fec(
                pc, transceiver, sender, remote.sdp, self.config.get("fec", {}))
            self._set_status(webrtc_fec=fec_status)
            if fec_status.get("requested") and fec_status["state"] != "enabled":
                print(f"[WebRTC {stream_id}] FEC unavailable: {fec_status.get('reason')}", flush=True)
            # Observe primary input above the FEC wrapper; repair packets must
            # not appear as extra displayed/output frames in pipeline metrics.
            instrument_sender(pc, sender, track, self._metrics)
            answer = await pc.createAnswer()
            await pc.setLocalDescription(answer)
            if "H264" not in (pc.localDescription.sdp or "").upper():
                self._disable_hw_jpeg_passthrough()
            from .media_qos import mark_media_transport
            self._set_status(media_qos=mark_media_transport(sender, self.config.get("dscp")))
            local_candidates = sum(
                line.startswith("a=candidate:") for line in pc.localDescription.sdp.splitlines()
            )
            self._set_status(local_ice_candidates=local_candidates)
            print(f"[WebRTC {stream_id}] answer candidates={local_candidates}", flush=True)
            return {"sdp": pc.localDescription.sdp, "type": pc.localDescription.type,
                    "telemetry_session_id": telemetry_session_id}
        except (Exception, asyncio.CancelledError) as exc:
            self._set_status(webrtc_error=f"{type(exc).__name__}: {exc}")
            await pc.close()
            self._pcs.discard(pc)
            raise
