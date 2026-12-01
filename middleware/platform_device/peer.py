"""One platform lease owns a peer, its camera track, and its input admission."""

import asyncio
from collections import deque
import json
import logging
import time
from uuid import UUID

from aiortc import (
    MediaStreamTrack,
    RTCBundlePolicy,
    RTCPeerConnection,
    RTCSessionDescription,
)

from aiortc.sdp import SessionDescription

from .gateway_video import CAMERA_IDS, GatewayCamera, add_send_video
from .ice import rtc_configuration
from .input import InputWindow
from .pico_signaling import PicoSignaling

LOG = logging.getLogger("platform-device")


def candidate_types(description):
    return {media.rtp.muxId: sorted({c.type for c in media.ice_candidates})
            for media in description.media}


class WatchedVideo(MediaStreamTrack):
    kind = "video"

    def __init__(self, source):
        super().__init__()
        self.source = source
        self.frames = 0
        self.last = float("-inf")

    async def recv(self):
        frame = await self.source.recv()
        self.frames += 1
        self.last = time.monotonic()
        return frame

    def stop(self):
        self.source.stop()
        super().stop()


class Peer:
    def __init__(self, session_id, servers, track_factory, sink, settings):
        self.id = session_id
        self.servers = servers
        self.pico = self.pico_cleanup = None
        self.headset_only = False
        self.lease_valid = lambda: True
        configuration = rtc_configuration(servers)
        # Keep m-lines independent while aiortc parses the offer. With
        # BALANCED, secondary video sections overwrite their BUNDLE tag's ICE
        # candidates before transports are merged. MAX_COMPAT merges after
        # parsing and gathers only the surviving transport for a bundled offer.
        configuration.bundlePolicy = RTCBundlePolicy.MAX_COMPAT
        self.pc = RTCPeerConnection(configuration)
        self.gateway_port = settings.get("gateway_port", 7876)
        self.gateway_source = settings.get("video_source") == "gateway"
        self.tracks = {}
        self.track = None if self.gateway_source else self.add_camera("head", track_factory())
        self.sink = sink
        self.window = InputWindow(settings["max_lag_ms"], settings["watchdog_ms"])
        self.events = self.motion = self.profile = None
        self.closed = False
        self.enable_ids = deque(maxlen=256)
        self.ambiguous_restart = False
        self.pending = None
        self.flush_handle = None
        self.coalesced = self.invalid = 0
        self.last_ping = float("-inf")
        self.monitor = asyncio.create_task(self.watch())
        self.pc.on("datachannel", self.channel)
        self.pc.on("connectionstatechange", self.connection_change)

    def add_camera(self, camera_id, source):
        track = WatchedVideo(source)
        add_send_video(self.pc, track)
        self.tracks[camera_id] = track
        if camera_id == "head":
            self.track = track
        return track

    async def answer(self, offer):
        remote = SessionDescription.parse(offer)
        LOG.info("WAN offer candidates %s", candidate_types(remote))
        if self.gateway_source:
            videos = [m for m in remote.media if m.kind == "video"]
            self.headset_only = len(remote.media) == 1 and remote.media[0].kind == "application"
            if (not self.headset_only and len(videos) not in (1, 3)) or any(
                m.port == 0 or m.direction not in ("recvonly", "sendrecv") for m in videos
            ):
                raise ValueError("expected one or three active receive video sections")
            for camera_id in CAMERA_IDS[:len(videos)]:
                self.add_camera(camera_id, GatewayCamera(camera_id, self.gateway_port))

        await self.pc.setRemoteDescription(RTCSessionDescription(offer, "offer"))
        # The platform accepts one offer per lease and has no trickle API.
        await self.pc.addIceCandidate(None)
        if self.gateway_source:
            connections = [asyncio.create_task(t.source.connect()) for t in self.tracks.values()]
            try:
                await asyncio.gather(*connections)
            finally:
                for task in connections:
                    task.cancel()
                await asyncio.gather(*connections, return_exceptions=True)
        await self.pc.setLocalDescription(await self.pc.createAnswer())
        answer = self.pc.localDescription.sdp
        LOG.info("WAN answer candidates %s", candidate_types(SessionDescription.parse(answer)))
        return answer

    def ready(self):
        return (
            self.lease_valid()
            and self.sink.ready()
            and (not self.headset_only or (self.pico is not None and self.pico.fresh()))
            and all(time.monotonic() - video.last < 0.5 for video in self.tracks.values())
        )

    def connection_change(self):
        if self.pc.connectionState in ("failed", "closed", "disconnected"):
            self.stop("peer lost")

    def channel(self, ch):
        if (
            ch.label == "hc-operator.v1"
            and self.events is None
            and ch.ordered
            and ch.maxRetransmits is None
            and ch.maxPacketLifeTime is None
        ):
            self.events = ch
            ch.on("message", self.command)
        elif (
            ch.label == "vr-control.v1"
            and self.motion is None
            and not ch.ordered
            and ch.maxRetransmits == 0
        ):
            self.motion = ch
            ch.on("message", self.receive)
        elif (ch.label == "pico-signaling" and self.headset_only and ch.ordered
              and ch.maxRetransmits is None and ch.maxPacketLifeTime is None
              and (self.pico is None or self.pico.channel.readyState == "closed")
              and (self.pico_cleanup is None or self.pico_cleanup.done())):
            if self.pico:
                self.pico_cleanup = asyncio.create_task(self.pico.close())
            self.pico = PicoSignaling(
                ch, self.servers, self.gateway_port,
                lambda: not self.closed and self.pc.connectionState == "connected" and self.lease_valid(),
            )
        else:
            ch.close()
            return
        ch.on("close", lambda: self.stop("data channel closed"))

    def reply(self, kind, rid="", reason=""):
        if self.events and self.events.readyState == "open":
            self.events.send(
                json.dumps(
                    dict(
                        type=kind,
                        version=1,
                        session_id=self.id,
                        request_id=rid,
                        input_profile=self.profile,
                        reason=reason,
                    )
                )
            )

    def command(self, data):
        try:
            if not isinstance(data, str) or len(data) > 4096 or self.closed:
                return
            msg = json.loads(data)
            if msg["version"] != 1 or msg["session_id"] != self.id:
                return
            kind, rid, profile = msg["type"], msg["request_id"], msg["input_profile"]
            UUID(rid)
            if kind == "latency_probe" and time.monotonic() - self.last_ping >= 0.1:
                self.last_ping = time.monotonic()
                self.reply("latency_echo", rid)
            elif kind == "disable":
                self.stop("operator disabled", rid, notify=True)
            elif kind == "hello" and profile in self.sink.profiles:
                if self.profile and self.profile != profile:
                    self.stop("profile changed")
                self.profile = profile
                self.reply("ready", rid)
            elif kind == "enable" and self.profile and profile == self.profile:
                if rid in self.enable_ids or self.window.enabled:
                    return
                self.enable_ids.append(rid)
                if self.ambiguous_restart:
                    self.reply(
                        "disabled", rid, "reconnect after an enable with no input"
                    )
                    return
                if (
                    not self.motion
                    or self.motion.readyState != "open"
                    or not self.ready()
                ):
                    self.reply("disabled", rid, "device not ready")
                    return
                self.window.arm()
                self.reply("enabled", rid)
        except (ValueError, TypeError, KeyError, AttributeError, RecursionError):
            self.stop("invalid control message")

    def receive(self, data):
        if not self.window.enabled or self.closed:
            return
        arrived = time.monotonic()
        try:
            if not isinstance(data, str) or len(data) > 8192:
                raise ValueError("invalid frame size")
            msg = json.loads(data)
            if msg["session_id"] != self.id or msg["version"] != 1:
                return
            seq = msg["seq"]
            if type(seq) is not int:
                raise ValueError("invalid sequence")
            if self.pending and seq <= self.pending[0]["seq"]:
                self.window.reordered += 1
                return
            if self.pending:
                self.coalesced += 1
            self.pending = (msg, arrived)
            if self.flush_handle is None:
                self.flush_handle = asyncio.get_running_loop().call_soon(self.flush)
        except (ValueError, TypeError, KeyError, RecursionError):
            self.invalid += 1
            self.stop("malformed frame")

    def flush(self):
        (msg, arrived), self.pending = self.pending, None
        self.flush_handle = None
        if not self.window.enabled or self.closed:
            return
        try:
            if not self.ready():
                raise RuntimeError("local control interlock")
            packet = self.window.sample(
                msg, self.profile, getattr(self.sink, "reflect_z", False)
            )
            if packet:
                self.sink.send(packet)
                self.window.handling.add((time.monotonic() - arrived) * 1000)
        except (
            TypeError,
            KeyError,
            IndexError,
            ValueError,
            RuntimeError,
            TimeoutError,
            OSError,
            OverflowError,
        ) as exc:
            self.invalid += 1
            self.stop(str(exc))

    def stop(self, reason, rid="", notify=False):
        active = self.window.enabled
        self.window.enabled = False
        self.pending = None
        if self.flush_handle:
            self.flush_handle.cancel()
            self.flush_handle = None
        if active:
            if self.window.anchor is None:
                self.ambiguous_restart = True
            self.sink.stop()
            LOG.info("input stopped: %s", reason)
        if self.pico and (active or notify or reason in ("peer lost", "data channel closed")):
            self.pico.reset()
        if active or notify:
            self.reply("disabled", rid, reason)

    async def watch(self):
        while True:
            await asyncio.sleep(0.01)
            if self.window.expire() or (self.window.enabled and not self.ready()):
                self.stop("watchdog or local control interlock")

    def metrics(self):
        w = self.window
        # aiortc's public getStats has no selected-candidate-pair report yet.
        dtls = self.pc.sctp.transport if self.pc.sctp else next(
            (video.sender.transport for video in self.pc.getTransceivers()), None)
        ice = getattr(getattr(dtls, "transport", None), "_connection", None)
        pair = getattr(ice, "_nominated", {}).get(1)
        return dict(
            session=self.id,
            selected_pair=(
                dict(local=pair.local_candidate.type, remote=pair.remote_candidate.type,
                     local_address=pair.local_addr, remote_address=pair.remote_addr)
                if pair else None
            ),
            **({"native_pico": self.pico.summary()} if self.pico else {}),
            camera_frames={name: video.frames for name, video in self.tracks.items()},
            **({"observation": self.sink.observation_metrics()} if hasattr(self.sink, "observation_metrics") else {}),
            peer=self.pc.connectionState,
            enabled=w.enabled,
            accepted=w.accepted,
            sequence_gaps=w.skipped,
            reordered=w.reordered,
            coalesced=self.coalesced,
            expired=w.expired,
            invalid=self.invalid,
            input_age_upper_ms=w.age.report(),
            input_gap_ms=w.gaps.report(),
            device_handler_ms=w.handling.report(),
            last_input=w.last_values,
        )

    async def close(self):
        self.closed = True
        self.stop("session released")
        self.monitor.cancel()
        await asyncio.gather(self.monitor, return_exceptions=True)
        for video in self.tracks.values():
            video.stop()
        if self.pico:
            await self.pico.close()
        if self.pico_cleanup:
            await self.pico_cleanup
        await self.pc.close()
        if self.gateway_source:
            await asyncio.gather(*(video.source.close() for video in self.tracks.values()))
