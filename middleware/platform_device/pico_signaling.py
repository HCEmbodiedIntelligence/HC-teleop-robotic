"""Negotiate native PICO receive-only cameras through a platform-issued TURN allocation."""
import asyncio
from collections import deque
import json
import logging
import re
import time

from aioice import TransportPolicy
from aioice.turn import TurnTransport
from aiortc import MediaStreamError, MediaStreamTrack, RTCPeerConnection, RTCSessionDescription
from aiortc.sdp import SessionDescription

from .gateway_video import CAMERA_IDS, GatewayCamera, add_send_video
from .ice import rtc_configuration

LOG = logging.getLogger("platform-device")
REQUEST_ID = re.compile(r"[a-zA-Z0-9_-]{1,80}")
MAX_MESSAGE = 131072


def require_turn(ice):
    # aiortc has no per-PC iceTransportPolicy. In aioice, RELAY alone hides host
    # candidates from SDP but still opens host sockets, which accept prflx checks.
    # Restrict only this connection's gatherer; the workstation and camera gateway
    # PCs deliberately keep their own ordinary ICE transports.
    if not (ice.turn_server and ice.turn_username and ice.turn_password):
        raise ValueError("session has no TURN credentials")
    original = ice.get_component_candidates

    async def gather(component, addresses, timeout=5):
        # aioice gathers the TURN allocation in a child task. Let it finish or
        # time out before close() reclaims the allocation on a cancelled offer.
        allocated = asyncio.create_task(original(component=component, addresses=[], timeout=timeout))
        try:
            candidates = await asyncio.shield(allocated)
        except asyncio.CancelledError:
            await asyncio.gather(allocated, return_exceptions=True)
            raise
        if (not candidates or any(c.type != "relay" for c in candidates)
                or not ice._protocols or any(not isinstance(p.transport, TurnTransport)
                                            for p in ice._protocols)):
            raise RuntimeError("no dedicated TURN allocation")
        return candidates

    ice._transport_policy = TransportPolicy.RELAY
    ice.get_component_candidates = gather


def selected_relay(ice):
    pair = ice._nominated.get(1)
    if not pair or pair.local_candidate.type != "relay" or not isinstance(pair.protocol.transport, TurnTransport):
        return None
    return dict(local="relay", remote=pair.remote_candidate.type,
                local_address=pair.local_addr, remote_address=pair.remote_addr)


class PicoTrack(MediaStreamTrack):
    kind = "video"

    def __init__(self, camera, allowed):
        super().__init__()
        self.camera, self.allowed = camera, allowed
        self.frames, self.last = 0, float("-inf")

    async def recv(self):
        if not self.allowed():
            raise MediaStreamError
        frame = await self.camera.recv()
        if not self.allowed():
            raise MediaStreamError
        self.frames += 1
        self.last = time.monotonic()
        return frame


class HeadsetCamera:
    def __init__(self, owner, camera_id, request_id):
        self.owner, self.camera_id, self.id = owner, camera_id, request_id
        self.pc = self.source = self.track = self.ice = self.sender = self.task = None
        self.state = "connecting"
        self.rtcp_reports = 0
        self.stamp = self.rtcp_at = None
        self.pair = None

    def allowed(self):
        return (self.owner.valid() and self.owner.cameras.get(self.camera_id) is self
                and self.ice is not None and selected_relay(self.ice) is not None)

    async def answer(self, sdp):
        remote = SessionDescription.parse(sdp)
        if (len(remote.media) != 1 or remote.media[0].kind != "video"
                or remote.media[0].direction not in ("recvonly", "sendrecv")
                or not remote.media[0].rtcp_mux or remote.media[0].port == 0
                or len(remote.media[0].ice_candidates) > 64):
            raise ValueError("expected one active receive video track with RTCP mux")
        self.pc = RTCPeerConnection(rtc_configuration(self.owner.servers))
        self.source = GatewayCamera(self.camera_id, self.owner.port)
        self.track = PicoTrack(self.source, self.allowed)
        video = add_send_video(self.pc, self.track)
        self.sender = video.sender
        self.ice = self.sender.transport.transport._connection
        require_turn(self.ice)
        await self.pc.setRemoteDescription(RTCSessionDescription(sdp, "offer"))
        await self.pc.addIceCandidate(None)
        await self.source.connect()
        await self.pc.setLocalDescription(await self.pc.createAnswer())
        answer = SessionDescription.parse(self.pc.localDescription.sdp)
        candidates = answer.media[0].ice_candidates
        if not candidates or any(c.type != "relay" for c in candidates):
            raise RuntimeError("invalid relay-only answer")
        for candidate in candidates:
            candidate.relatedAddress = candidate.relatedPort = None
        return {"type": "answer", "sdp": str(answer)}

    async def run(self, sdp):
        async with self.owner.locks[self.camera_id]:
            await self.serve(sdp)

    async def serve(self, sdp):
        try:
            answer = await asyncio.wait_for(self.answer(sdp), 15)
            if not self.owner.valid() or self.owner.cameras.get(self.camera_id) is not self:
                return
            self.owner.send(dict(type="answer", id=self.id, camera_id=self.camera_id, answer=answer))
            deadline = time.monotonic() + 25
            while self.owner.valid():
                state = self.pc.connectionState
                if state in ("failed", "closed", "disconnected"):
                    raise RuntimeError("headset connection lost")
                if state == "connected":
                    if not self.allowed():
                        raise RuntimeError("headset route is not relayed")
                    self.state, self.pair = "connected", selected_relay(self.ice)
                    for stat in (await self.sender.getStats()).values():
                        if stat.type == "remote-inbound-rtp" and stat.timestamp != self.stamp:
                            self.stamp, self.rtcp_at = stat.timestamp, time.monotonic()
                            self.rtcp_reports += 1
                elif time.monotonic() >= deadline:
                    raise TimeoutError("headset ICE timed out")
                await asyncio.sleep(0.25)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            LOG.warning("native PICO %s negotiation failed (%s)", self.camera_id, type(exc).__name__)
            self.state, self.pair = "failed", None
            if self.owner.cameras.get(self.camera_id) is self:
                self.owner.error(self.id, self.camera_id)
        finally:
            cleanup = asyncio.create_task(self.close_media())
            try:
                await asyncio.shield(cleanup)
            except asyncio.CancelledError:
                await cleanup
                raise

    async def close_media(self):
        if self.track:
            self.track.stop()
        try:
            if self.pc:
                await self.pc.close()
        finally:
            if self.source:
                await self.source.close()

    def fresh(self):
        now = time.monotonic()
        return (self.state == "connected" and self.allowed() and self.track
                and now - self.track.last < 0.5 and self.rtcp_at is not None and now - self.rtcp_at < 3)

    def summary(self):
        return dict(id=self.id, state=self.state, frames=self.track.frames if self.track else 0,
                    rtcp_reports=self.rtcp_reports,
                    rtcp_age_ms=None if self.rtcp_at is None else round((time.monotonic() - self.rtcp_at) * 1000),
                    selected_pair=self.pair)


class PicoSignaling:
    def __init__(self, channel, servers, port, lease):
        self.channel, self.servers, self.port, self.lease = channel, servers, port, lease
        self.cameras, self.tasks, self.arrivals = {}, set(), deque()
        self.messages = deque()
        self.closed = False
        self.locks = {cid: asyncio.Lock() for cid in CAMERA_IDS}
        self.retiring = set()
        self.reporter = asyncio.create_task(self.report())
        channel.on("message", self.message)
        channel.on("close", self.reset)

    def valid(self):
        return not self.closed and self.channel.readyState == "open" and self.lease()

    def send(self, body):
        if not self.valid():
            return
        if self.channel.bufferedAmount > MAX_MESSAGE:
            if body["type"] != "status":
                self.channel.close()
            return
        self.channel.send(json.dumps(body, separators=(",", ":")))

    def retire(self, task):
        if not task.done() and task not in self.retiring:
            self.retiring.add(task)
            task.add_done_callback(self.retiring.discard)
            task.cancel()

    def error(self, request_id, camera_id):
        self.send(dict(type="error", id=request_id, camera_id=camera_id))

    def message(self, text):
        if not self.valid():
            return
        now = time.monotonic()
        while self.messages and now - self.messages[0] >= 10:
            self.messages.popleft()
        if not isinstance(text, str) or len(text) > MAX_MESSAGE or len(self.messages) >= 30:
            self.channel.close()
            return
        self.messages.append(now)
        try:
            msg = json.loads(text)
        except (ValueError, RecursionError):
            return
        if not isinstance(msg, dict):
            return
        rid, cid = msg.get("id"), msg.get("camera_id")
        if not isinstance(rid, str) or not REQUEST_ID.fullmatch(rid) or cid not in CAMERA_IDS:
            return
        old = self.cameras.get(cid)
        if msg.get("type") == "close":
            if old and old.id == rid:
                self.cameras.pop(cid)
                self.retire(old.task)
            return
        offer = msg.get("offer")
        if not (msg.get("type") == "offer" and isinstance(offer, dict)
                and offer.get("type") == "offer" and isinstance(offer.get("sdp"), str)
                and 0 < len(offer["sdp"]) <= 65536):
            return self.error(rid, cid)
        while self.arrivals and now - self.arrivals[0] >= 10:
            self.arrivals.popleft()
        if len(self.arrivals) >= 9 or (old and old.id == rid):
            return self.error(rid, cid)
        self.arrivals.append(now)
        if old:
            self.retire(old.task)
        camera = self.cameras[cid] = HeadsetCamera(self, cid, rid)
        camera.task = asyncio.create_task(camera.run(offer["sdp"]))
        self.tasks.add(camera.task)
        camera.task.add_done_callback(self.tasks.discard)

    def fresh(self):
        return all(cid in self.cameras and self.cameras[cid].fresh() for cid in CAMERA_IDS)

    def summary(self):
        if not self.valid():
            return {}
        return {cid: camera.summary() for cid, camera in self.cameras.items()}

    async def report(self):
        try:
            while self.valid():
                self.send(dict(type="status", cameras=self.summary()))
                await asyncio.sleep(0.5)
        finally:
            self.closed = True
            self.reset()

    def reset(self):
        self.cameras.clear()
        for task in tuple(self.tasks):
            self.retire(task)

    async def close(self):
        self.closed = True
        self.reporter.cancel()
        self.reset()
        await asyncio.gather(self.reporter, *self.tasks, return_exceptions=True)
