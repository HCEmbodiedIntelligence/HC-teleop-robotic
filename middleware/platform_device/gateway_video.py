"""Receive the three existing camera-worker streams through the loopback gateway."""

import asyncio

import aiohttp
from aiortc import MediaStreamTrack, RTCConfiguration, RTCPeerConnection, RTCRtpSender, RTCSessionDescription
from aiortc.contrib.media import MediaRelay

CAMERA_IDS = ("head", "d405_left", "d405_right")


def add_send_video(pc, track):
    video = pc.addTransceiver(track, direction="sendonly")
    codecs = RTCRtpSender.getCapabilities("video").codecs
    h264 = [codec for codec in codecs if codec.mimeType.lower() == "video/h264"]
    if h264:
        video.setCodecPreferences(h264 + [codec for codec in codecs if codec not in h264])
    return video


class GatewayCamera(MediaStreamTrack):
    kind = "video"

    def __init__(self, camera_id, port):
        super().__init__()
        self.url = f"http://127.0.0.1:{port}/offer/{camera_id}"
        self.pc = RTCPeerConnection(RTCConfiguration([]))
        self.subscription = None

    async def connect(self):
        video = self.pc.addTransceiver("video", direction="recvonly")
        await self.pc.setLocalDescription(await self.pc.createOffer())
        description = self.pc.localDescription
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=8)) as http:
            async with http.post(
                self.url, json={"type": description.type, "sdp": description.sdp},
                allow_redirects=False,
            ) as response:
                if response.status != 200:
                    raise RuntimeError(f"camera offer at {self.url} returned {response.status}")
                answer = await response.json()
        if answer.get("type") != "answer":
            raise ValueError("camera returned an invalid session description")
        await self.pc.setRemoteDescription(RTCSessionDescription(answer["sdp"], "answer"))
        if video.currentDirection != "recvonly" or video.receiver.track is None:
            raise ValueError("camera did not negotiate a video track")
        # Sample the latest frame if the WAN encoder falls behind the camera.
        self.subscription = MediaRelay().subscribe(video.receiver.track, buffered=False)
        # Start draining now, including during WAN ICE/DTLS setup. Waiting for
        # the first real frame also rejects offers for an inactive camera.
        await asyncio.wait_for(self.subscription.recv(), 4)

    async def recv(self):
        return await self.subscription.recv()

    def stop(self):
        if self.subscription:
            self.subscription.stop()
        super().stop()

    async def close(self):
        self.stop()
        await self.pc.close()
