import asyncio
import json
import os
import time
import unittest
from uuid import uuid4

import av
from aiohttp import web
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription, VideoStreamTrack
from aiortc.rtcicetransport import connection_kwargs

from middleware.platform_device.bench import frame, until
from middleware.platform_device.gateway_video import CAMERA_IDS
from middleware.platform_device.ice import rtc_configuration
from middleware.platform_device.observation import GatewayObservation
from middleware.platform_device.peer import Peer
from middleware.platform_device.sink import Observe


class CameraPattern(VideoStreamTrack):
    def __init__(self, camera_id):
        super().__init__()
        self.width = 160 + CAMERA_IDS.index(camera_id) * 16

    async def recv(self):
        pts, base = await self.next_timestamp()
        frame = av.VideoFrame(self.width, 120, "yuv420p")
        for plane in frame.planes:
            plane.update(bytes([100]) * plane.buffer_size)
        frame.pts, frame.time_base = pts, base
        return frame


def test_platform_turn_tcp_preference_preserves_credentials():
    common = "turn:127.0.0.1:3478?transport="
    config = rtc_configuration([
        {"urls": common + "udp", "username": "udp-user", "credential": "a"},
        {"urls": ["stun:127.0.0.1", common + "tcp"], "username": "tcp-user", "credential": "b"},
    ])
    selected = connection_kwargs(config.iceServers)
    assert selected["turn_username"] == "tcp-user"
    assert selected["turn_password"] == "b"
    assert selected["turn_transport"] == "tcp"
    assert selected["stun_server"][0] == "127.0.0.1"


class GatewayVideoTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.camera_peers = {}
        async def camera_offer(request):
            name = request.match_info["camera_id"]
            pc = self.camera_peers[name] = RTCPeerConnection(RTCConfiguration([]))
            pc.addTrack(CameraPattern(name))
            await pc.setRemoteDescription(RTCSessionDescription(**await request.json()))
            await pc.setLocalDescription(await pc.createAnswer())
            return web.json_response({"sdp": pc.localDescription.sdp, "type": "answer",
                                      "telemetry_session_id": "camera-local"})
        app = web.Application()
        app.router.add_post("/offer/{camera_id}", camera_offer)
        self.runner = web.AppRunner(app)
        await self.runner.setup()
        site = web.TCPSite(self.runner, "127.0.0.1", 0)
        await site.start()
        cfg = dict(video_source="gateway", gateway_port=self.runner.addresses[0][1],
                   max_lag_ms=100, watchdog_ms=180)
        self.peer = Peer(str(uuid4()), [], None, Observe(), cfg)
        self.operator = RTCPeerConnection(RTCConfiguration([]))

    async def asyncTearDown(self):
        await self.peer.close()
        await self.operator.close()
        for pc in self.camera_peers.values():
            await pc.close()
        await self.runner.cleanup()

    async def exchange(self, count, bundle_tag_only=False):
        videos = [self.operator.addTransceiver("video", direction="recvonly") for _ in range(count)]
        self.events = self.operator.createDataChannel("hc-operator.v1")
        self.motion = self.operator.createDataChannel("vr-control.v1", ordered=False, maxRetransmits=0)
        self.messages = []
        self.events.on("message", lambda text: self.messages.append(json.loads(text)))
        await self.operator.setLocalDescription(await self.operator.createOffer())
        offer = self.operator.localDescription.sdp
        if bundle_tag_only:
            # Chromium max-bundle can publish early with candidates only on
            # the BUNDLE tag and no end-of-candidates notification yet.
            media = offer.split("\r\nm=")
            media = [section.replace("a=end-of-candidates\r\n", "") for section in media]
            for i in range(2, len(media)):
                media[i] = "\r\n".join(line for line in media[i].split("\r\n")
                                      if not line.startswith(("a=candidate:", "a=end-of-candidates")))
            offer = "\r\nm=".join(media)
        answer = await self.peer.answer(offer)
        if bundle_tag_only:
            transport = self.peer.pc.getTransceivers()[0].sender.transport.transport
            self.assertTrue(transport.getRemoteCandidates(), "BUNDLE tag candidates were lost")
        await self.operator.setRemoteDescription(RTCSessionDescription(answer, "answer"))
        frames = await asyncio.wait_for(asyncio.gather(*(v.receiver.track.recv() for v in videos)), 5)
        self.assertEqual([f.width for f in frames], [160 + 16 * i for i in range(count)])
        self.assertEqual(set(self.camera_peers), set(CAMERA_IDS[:count]))
        self.assertTrue(self.peer.ready())
        stats = self.peer.metrics()
        self.assertEqual(stats["selected_pair"]["local"], "host")
        self.assertTrue(all(n > 0 for n in stats["camera_frames"].values()))

    async def test_ordered_three_streams_and_wrist_interlock(self):
        await self.exchange(3)
        self.peer.tracks["d405_left"].last = float("-inf")
        self.assertFalse(self.peer.ready())

    async def test_isolated_vrdata_and_watchdog(self):
        domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
        if not 200 <= domain <= 232 or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
            self.skipTest("requires an isolated ROS test domain and localhost-only DDS")
        sink = self.peer.sink = GatewayObservation(domain, 180)
        await sink.open()
        try:
            await self.exchange(3)
            await until(lambda: self.motion.readyState == "open")
            for kind, expected in (("hello", "ready"), ("enable", "enabled")):
                rid = str(uuid4())
                self.events.send(json.dumps(dict(
                    type=kind, version=1, session_id=self.peer.id, request_id=rid,
                    input_profile="hc-pico-v2")))
                await until(lambda: any(m["type"] == expected and m["request_id"] == rid
                                        for m in self.messages))

            for i, trigger in enumerate([0, 1, 0, 1, 0]):
                msg = frame(self.peer.id, i, time.monotonic() * 1000)
                for hand in msg["controllers"]:
                    hand["buttons"][0] = trigger
                self.motion.send(json.dumps(msg))
                await until(lambda: sink.observation_metrics()["vrdata"].get("frames", 0) == i + 1)
            await until(lambda: not self.peer.window.enabled and sink.observation_metrics()["gateway_timeout"])
            metrics = sink.observation_metrics()
            self.assertEqual(metrics["gateway"], metrics["vrdata"])
            for side in ("left", "right"):
                self.assertEqual(metrics["vrdata"][side], 5)
                self.assertEqual(metrics["vrdata"][side + "_pressed"], 2)
                self.assertEqual(metrics["vrdata"][side + "_released"], 2)
            self.assertEqual(metrics["gateway_received"], 5)
            self.assertEqual(metrics["gateway_processed"], 5)
            self.assertEqual(metrics["disables"], 1)
            self.assertEqual(sink.node.get_publishers_info_by_topic("/action/right_hand/joint_states"), [])
            print("isolated synthetic WebRTC input", json.dumps(metrics))
        finally:
            self.peer.stop("test ended")
            await sink.close()

    async def test_browser_bundle_tag_only_offer(self):
        await self.exchange(3, bundle_tag_only=True)

    async def test_single_head_offer(self):
        await self.exchange(1)

    async def test_wrong_track_count_never_connects_cameras(self):
        with self.assertRaisesRegex(ValueError, "one or three"):
            await self.exchange(2)
        self.assertFalse(self.camera_peers)
