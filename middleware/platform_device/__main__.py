"""Standalone network probe or an opt-in session on the middleware camera worker."""

import argparse
import asyncio
import logging
import os
import signal

import av
from aiortc import VideoStreamTrack

from .agent import Agent, settings
from .sink import Observe, live_sink


class TestPattern(VideoStreamTrack):
    def __init__(self):
        super().__init__()
        self.n = 0

    async def recv(self):
        pts, base = await self.next_timestamp()
        self.n += 1
        frame = av.VideoFrame(640, 360, "yuv420p")
        # Moving vertical bar makes a frozen preview distinguishable on site.
        pos = (self.n * 8) % 576
        line = bytes([38]) * pos + bytes([208]) * 64 + bytes([38]) * (640 - pos - 64)
        y = frame.planes[0]
        y.update((line + bytes(y.line_size - 640)) * 360)
        for p in frame.planes[1:]:
            p.update(bytes([128]) * p.buffer_size)
        frame.pts, frame.time_base = pts, base
        return frame


async def run_camera(camera, cfg):
    from middleware.core.media.fast_h264 import encoder_backend, install_fast_h264_encoder

    install_fast_h264_encoder()
    token = encoder_backend.set(camera.config.get("encoder_backend", "x264"))
    try:
        sink = live_sink(cfg) if cfg.get("mode") == "live" else Observe()
        agent = Agent(cfg, camera.platform_video_track, sink)
        camera.platform_status = lambda: agent.status
        await agent.run()
    finally:
        encoder_backend.reset(token)


def camera_task(camera):
    path = os.environ.get("HC_TELEOP_DEVICE_CONFIG")
    if not path:
        return None
    cfg = settings(path)
    if cfg.get("video_source") == "gateway" or cfg.get("camera_id", "main") != camera.config.get("id", "main"):
        return None
    logger = logging.getLogger("platform-device")
    logger.setLevel(logging.INFO)
    if not logger.hasHandlers():
        logger.addHandler(logging.StreamHandler())
    task = asyncio.create_task(run_camera(camera, cfg))

    def stopped(future):
        if not future.cancelled() and future.exception() is not None:
            error = future.exception()
            camera.platform_status = lambda: {
                "state": "failed",
                "error": type(error).__name__,
            }
            logger.error(
                "device agent failed",
                exc_info=(type(error), error, error.__traceback__),
            )

    task.add_done_callback(stopped)
    return task


async def run_standalone(agent):
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
    if os.name == "posix":
        loop.add_signal_handler(signal.SIGTERM, task.cancel)
    try:
        await agent.run()
    except asyncio.CancelledError:
        # Agent.run has released the reservation and closed its sink.
        pass
    finally:
        if os.name == "posix":
            loop.remove_signal_handler(signal.SIGTERM)


def main():
    p = argparse.ArgumentParser(description="Platform teleoperation device test")
    p.add_argument("--config", required=True, help="device JSON configuration")
    p.add_argument("--gateway-port", type=int, help="local camera port of the owning middleware")
    p.add_argument("--managed-fd", type=int, help=argparse.SUPPRESS)
    args = p.parse_args()
    cfg = settings(args.config)
    gateway = cfg.get("video_source") == "gateway"
    if args.gateway_port is not None:
        if not gateway or not 1 <= args.gateway_port <= 65535:
            p.error("--gateway-port requires gateway mode and a valid local port")
        cfg["gateway_port"] = args.gateway_port
    live = cfg.get("mode") == "live"
    if live and not gateway:
        p.error("live mode requires the camera worker or video_source=gateway")
    if gateway:
        from middleware.core.media.fast_h264 import encoder_backend, install_fast_h264_encoder

        install_fast_h264_encoder()
        encoder_backend.set(cfg.get("encoder_backend", "x264"))
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    sink = live_sink(cfg) if live else Observe()
    if "observation_domain" in cfg:
        from .observation import GatewayObservation

        sink = GatewayObservation(cfg["observation_domain"], cfg["watchdog_ms"])
    if "observation_socket" in cfg:
        from .original_gateway import OriginalGatewaySink

        sink = OriginalGatewaySink(cfg["observation_socket"])
    managed = None
    if args.managed_fd is not None:
        from .managed_gateway import GatewayClient, managed_gateway

        if args.managed_fd < 3 or not managed_gateway(cfg):
            p.error("managed connection requires the full live gateway")
        managed = GatewayClient(args.managed_fd)
    asyncio.run(run_standalone(Agent(cfg, None if gateway else TestPattern, sink, managed=managed)))


if __name__ == "__main__":
    main()
