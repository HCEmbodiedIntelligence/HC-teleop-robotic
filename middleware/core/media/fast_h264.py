from __future__ import annotations

from contextvars import ContextVar
import fractions
import io
import logging
import time

import av
from aiortc import codecs as aiortc_codecs
from aiortc.codecs import h264


# aiortc constructs its encoder in the RTP task before dispatching encode() to
# an executor. Task-local selection avoids cross-camera/global configuration.
encoder_backend: ContextVar[str] = ContextVar("teleop_encoder_backend", default="x264")


def _decode_jpeg_to_video_frame(
    jpeg_bytes: bytes,
    target_w: int,
    target_h: int,
    pts: int | None,
    time_base: fractions.Fraction | None,
    pict_type: av.video.frame.PictureType,
) -> av.VideoFrame:
    try:
        import cv2
        import numpy as np
    except ImportError:
        cv2 = None
        np = None
    if cv2 is not None and np is not None:
        arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
        try:
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        except cv2.error as exc:
            raise ValueError("Invalid fallback JPEG payload") from exc
        if bgr is None:
            raise ValueError("OpenCV failed to decode fallback JPEG payload")
        if bgr.shape[1] != target_w or bgr.shape[0] != target_h:
            interp = (
                cv2.INTER_AREA
                if bgr.shape[1] > target_w or bgr.shape[0] > target_h
                else cv2.INTER_LINEAR
            )
            bgr = cv2.resize(bgr, (target_w, target_h), interpolation=interp)
        out = av.VideoFrame.from_ndarray(np.ascontiguousarray(bgr), format="bgr24")
    else:
        with av.open(io.BytesIO(jpeg_bytes), format="mjpeg", mode="r") as container:
            decoded = next(container.decode(video=0))
        out = decoded.reformat(width=target_w, height=target_h, format="bgr24")
    out.pts = pts
    out.time_base = time_base
    out.pict_type = pict_type
    return out


class FastH264Encoder(h264.H264Encoder):
    """Low latency H.264 with bounded feedback reconfiguration and fallback."""

    reconfigure_interval = 2.0
    reconfigure_threshold = 0.20

    def __init__(self) -> None:
        super().__init__()
        self.requested_backend = encoder_backend.get()
        if self.requested_backend not in ("auto", "x264", "nvenc", "jetson"):
            raise ValueError(f"Unknown encoder backend: {self.requested_backend}")
        self.actual_backend = ""
        self.fallback_reason: str | None = None
        self.hardware_jpeg_decode = False
        self.jpeg_fallback_reason: str | None = None
        self.jpeg_decode_failed_frames = 0
        self._failed_backends = set()
        self.dynamic_bitrate_updates = 0
        self._configured_bitrate: int | None = None
        self._opening_bitrate: int | None = None
        self._nvenc_dynamic = True
        self._last_configuration = float("-inf")
        self.reconfigurations = 0
        self.average_encode_ms = 0.0
        self.last_payload_bytes = 0
        self.frames_encoded = 0
        self.force_keyframe_requests = 0
        self.forced_keyframes = 0

    @property
    def configured_bitrate(self) -> int | None:
        return self._configured_bitrate

    def _close_codec(self) -> None:
        self.buffer_data = b""
        self.buffer_pts = None
        codec = self.codec
        self.codec = None
        if codec is not None and callable(getattr(codec, "close", None)):
            codec.close()
        self.hardware_jpeg_decode = False
        self._configured_bitrate = None
        self._opening_bitrate = None

    def _create_codec(self, frame, backend):
        bitrate = int(self.target_bitrate)
        if backend == "jetson":
            from .jetson_h264 import JetsonH264Codec
            return JetsonH264Codec(frame.width, frame.height, bitrate, h264.MAX_FRAME_RATE)
        codec = av.CodecContext.create("h264_nvenc" if backend == "nvenc" else "libx264", "w")
        codec.width = frame.width
        codec.height = frame.height
        codec.bit_rate = bitrate
        codec.pix_fmt = "yuv420p"
        codec.framerate = fractions.Fraction(h264.MAX_FRAME_RATE, 1)
        codec.time_base = fractions.Fraction(1, 90000)
        codec.profile = "Baseline"
        if backend == "nvenc":
            codec.options = {
                "profile": "baseline", "preset": "p1", "tune": "ull", "rc": "cbr",
                "zerolatency": "1", "bf": "0", "rc-lookahead": "0",
                "delay": "0", "forced-idr": "1", "level": "3.1",
                "maxrate": str(bitrate), "bufsize": str(max(1, bitrate // 4)),
            }
        else:
            codec.thread_count = 2
            codec.options = {
                "level": "31", "preset": "ultrafast", "tune": "zerolatency",
                "x264-params": (
                    "threads=2:keyint=300:min-keyint=60:scenecut=0:intra-refresh=1:"
                    "bframes=0:ref=1:sliced-threads=1:slice-max-size=1100:"
                    f"vbv-maxrate={max(1, bitrate // 1000)}:"
                    f"vbv-bufsize={max(1, bitrate // 4000)}"
                ),
            }
        return codec

    def _select_backend(self):
        if self.requested_backend == "auto":
            from .jetson_h264 import jetson_platform
            candidates = (["jetson"] if jetson_platform()["is_jetson"] else []) + ["nvenc", "x264"]
        elif self.requested_backend in ("jetson", "nvenc"):
            candidates = [self.requested_backend, "x264"]
        else:
            candidates = ["x264"]
        return next(backend for backend in candidates if backend not in self._failed_backends)

    def _hardware_failure(self, backend, phase, exc):
        self._failed_backends.add(backend)
        reason = f"{backend.upper()} {phase} failed: {type(exc).__name__}: {exc}"
        self.fallback_reason = f"{self.fallback_reason}; {reason}" if self.fallback_reason else reason

    def _jpeg_hardware_failure(self, phase, exc):
        # A corrupt source frame alone does not establish a device failure.
        self.jpeg_fallback_reason = f"JETSON_JPEG {phase} failed: {type(exc).__name__}: {exc}"
        self.hardware_jpeg_decode = False

    def close(self):
        self._close_codec()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def _encode_frame(self, frame: av.VideoFrame, force_keyframe: bool):
        from .jetson_h264 import pop_jpeg_frame

        encode_started = time.perf_counter()
        if force_keyframe:
            self.force_keyframe_requests += 1
            self.forced_keyframes += 1
        now = time.monotonic()
        pict_type = av.video.frame.PictureType.I if force_keyframe else av.video.frame.PictureType.NONE
        jpeg_meta = pop_jpeg_frame(frame)

        if jpeg_meta is not None:
            jpeg_bytes, target_w, target_h, on_fallback = jpeg_meta
            pts_ns = (
                int(frame.pts * frame.time_base * 1_000_000_000)
                if frame.pts is not None and frame.time_base
                else None
            )
            can_hw_jpeg = (
                self.requested_backend in ("jetson", "auto")
                and "jetson_jpeg" not in self._failed_backends
                and "jetson" not in self._failed_backends
            )
            if can_hw_jpeg:
                if self.codec is not None and not getattr(self.codec, "is_jpeg_codec", False):
                    self._close_codec()
                    self.reconfigurations += 1
                dimensions_changed = bool(
                    self.codec and (target_w != self.codec.width or target_h != self.codec.height)
                )
                bitrate_changed = bool(
                    self._configured_bitrate
                    and abs(int(self.target_bitrate) - self._configured_bitrate)
                    / self._configured_bitrate
                    >= self.reconfigure_threshold
                    and now - self._last_configuration >= self.reconfigure_interval
                )
                if bitrate_changed and not dimensions_changed and self.codec is not None:
                    try:
                        if self.codec.set_bitrate(int(self.target_bitrate)):
                            self._configured_bitrate = int(self.codec.bit_rate)
                            self._last_configuration = now
                            self.dynamic_bitrate_updates += 1
                            bitrate_changed = False
                    except Exception as exc:
                        self._jpeg_hardware_failure("bitrate update", exc)
                        self._close_codec()
                        can_hw_jpeg = False
                if can_hw_jpeg and (dimensions_changed or bitrate_changed):
                    self._close_codec()
                    self.reconfigurations += 1

                data_to_send = None
                if can_hw_jpeg and self.codec is not None:
                    try:
                        data_to_send = b"".join(
                            bytes(packet)
                            for packet in self.codec.encode_jpeg(
                                jpeg_bytes, pts_ns=pts_ns, force_keyframe=force_keyframe
                            )
                        )
                        self.hardware_jpeg_decode = True
                    except Exception as exc:
                        self._jpeg_hardware_failure("encode", exc)
                        self._close_codec()
                        pict_type = av.video.frame.PictureType.I
                        force_keyframe = True
                        self.reconfigurations += 1
                        can_hw_jpeg = False

                if can_hw_jpeg and self.codec is None:
                    codec = None
                    try:
                        from .jetson_h264 import JetsonJpegH264Codec

                        codec = JetsonJpegH264Codec(
                            target_w, target_h, int(self.target_bitrate), h264.MAX_FRAME_RATE
                        )
                        data_to_send = b"".join(
                            bytes(packet)
                            for packet in codec.encode_jpeg(
                                jpeg_bytes, pts_ns=pts_ns, force_keyframe=force_keyframe
                            )
                        )
                        if not data_to_send:
                            raise RuntimeError("low-latency JPEG encoder buffered the first frame")
                        self.codec = codec
                        self.actual_backend = "jetson"
                        self.hardware_jpeg_decode = True
                        self._configured_bitrate = int(codec.bit_rate)
                        self._opening_bitrate = int(codec.bit_rate)
                        self._last_configuration = now
                    except Exception as exc:
                        if codec is not None and callable(getattr(codec, "close", None)):
                            codec.close()
                        self._jpeg_hardware_failure("probe", exc)
                        can_hw_jpeg = False

                if can_hw_jpeg and data_to_send is not None:
                    elapsed_ms = (time.perf_counter() - encode_started) * 1000.0
                    self.average_encode_ms = (
                        elapsed_ms
                        if not self.frames_encoded
                        else self.average_encode_ms * 0.9 + elapsed_ms * 0.1
                    )
                    self.last_payload_bytes = len(data_to_send)
                    self.frames_encoded += 1
                    if data_to_send:
                        yield from self._split_bitstream(data_to_send)
                    return

            try:
                frame = _decode_jpeg_to_video_frame(
                    jpeg_bytes, target_w, target_h, frame.pts, frame.time_base, pict_type
                )
            except (ValueError, av.error.FFmpegError, StopIteration):
                # No packets for this frame. aiortc will request the next frame.
                self.jpeg_decode_failed_frames += 1
                return
            # The JPEG is valid. Switch the source once and finish this frame here.
            self._failed_backends.add("jetson_jpeg")
            if callable(on_fallback):
                try:
                    on_fallback()
                except Exception:
                    logging.getLogger(__name__).exception("JPEG fallback notification failed")
        elif self.codec is not None and getattr(self.codec, "is_jpeg_codec", False):
            self._close_codec()
            self.reconfigurations += 1

        dimensions_changed = bool(self.codec and (
            frame.width != self.codec.width or frame.height != self.codec.height
        ))
        # Preserve the original rate-control interval for every backend.
        bitrate_changed = bool(self._configured_bitrate and
            abs(int(self.target_bitrate) - self._configured_bitrate) / self._configured_bitrate >= self.reconfigure_threshold and
            now - self._last_configuration >= self.reconfigure_interval)
        if bitrate_changed and not dimensions_changed and self.actual_backend == "jetson":
            try:
                if self.codec.set_bitrate(int(self.target_bitrate)):
                    self._configured_bitrate = int(self.codec.bit_rate)
                    self._last_configuration = now
                    self.dynamic_bitrate_updates += 1
                    bitrate_changed = False
            except Exception as exc:
                self._hardware_failure("jetson", "bitrate update", exc)
                self._close_codec()
        frame.pict_type = pict_type
        data_to_send = None
        feedback_rate = int(self.target_bitrate)
        if (bitrate_changed and not dimensions_changed and self.actual_backend == "nvenc"
                and self._nvenc_dynamic and not force_keyframe
                and feedback_rate >= self._opening_bitrate):
            # PyAV exposes the average rate, but not a writable VBV size.
            # Below the opening rate we must reopen to shrink the buffer.
            # FFmpeg forces an IDR when NVENC applies an in-place rate change.
            try:
                self.codec.bit_rate = feedback_rate
                packets = self.codec.encode(frame)
                if any(packet.is_keyframe for packet in packets):
                    data_to_send = b"".join(bytes(packet) for packet in packets)
                    self._configured_bitrate = feedback_rate
                    self._last_configuration = now
                    self.dynamic_bitrate_updates += 1
                    bitrate_changed = False
                else:
                    raise RuntimeError("no IDR after bitrate update")
            except Exception as exc:
                logging.getLogger(__name__).warning("NVENC bitrate update unavailable; reopening encoder: %s", exc)
                self._nvenc_dynamic = False
        if dimensions_changed or bitrate_changed:
            self._close_codec()
            self.reconfigurations += 1

        if self.codec is not None and data_to_send is None:
            try:
                data_to_send = b"".join(bytes(packet) for packet in self.codec.encode(frame))
            except Exception as exc:
                if self.actual_backend not in ("nvenc", "jetson"):
                    raise
                self._hardware_failure(self.actual_backend, "encode", exc)
                self._close_codec()
                frame.pict_type = av.video.frame.PictureType.I
                self.reconfigurations += 1
        if self.codec is None:
            while True:
                backend = self._select_backend()
                codec = None
                try:
                    codec = self._create_codec(frame, backend)
                    # Real first-frame probe. Its output is retained rather
                    # than discarding an AU or shifting RTP frame timestamps.
                    data_to_send = b"".join(bytes(packet) for packet in codec.encode(frame))
                    if not data_to_send:
                        raise RuntimeError("low-latency encoder buffered the first frame")
                    break
                except Exception as exc:
                    if codec is not None and callable(getattr(codec, "close", None)):
                        codec.close()
                    if backend == "x264":
                        raise
                    self._hardware_failure(backend, "probe", exc)
            self.codec = codec
            self.actual_backend = backend
            self._configured_bitrate = int(codec.bit_rate)
            self._opening_bitrate = int(codec.bit_rate)
            self._last_configuration = now
        elapsed_ms = (time.perf_counter() - encode_started) * 1000.0
        self.average_encode_ms = elapsed_ms if not self.frames_encoded else self.average_encode_ms * 0.9 + elapsed_ms * 0.1
        self.last_payload_bytes = len(data_to_send)
        self.frames_encoded += 1
        if data_to_send:
            yield from self._split_bitstream(data_to_send)


def install_fast_h264_encoder() -> None:
    """Install once; backend selection belongs to each RTP task's context."""
    if aiortc_codecs.H264Encoder is not FastH264Encoder:
        aiortc_codecs.H264Encoder = FastH264Encoder
