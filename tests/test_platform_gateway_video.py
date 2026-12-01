import asyncio
from contextlib import asynccontextmanager
import json
import os
import secrets
import pytest
import shutil
import socket
import subprocess
import tempfile
from pathlib import Path
import time
import unittest
from unittest.mock import Mock
from uuid import uuid4

import av
from aiohttp import web
from aiortc import RTCBundlePolicy, RTCConfiguration, RTCPeerConnection, RTCSessionDescription, VideoStreamTrack
from aiortc.rtcicetransport import connection_kwargs

from middleware.platform_device.bench import frame, until
from middleware.platform_device.gateway_video import CAMERA_IDS
from middleware.platform_device.ice import (TURN_MARKER, require_turn, rtc_configuration,
                                            selected_relay)
from aiortc.sdp import SessionDescription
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


def test_strict_workstation_rejects_udp_and_preexisting_sockets():
    ice = Mock(turn_server=("127.0.0.1", 3478), turn_username="test", turn_password="test",
               turn_transport="udp", _protocols=[], local_candidates=[])
    addresses = frozenset({("127.0.0.1", 12345)})
    with pytest.raises(ValueError, match="TCP"):
        require_turn(ice, remote_relays=addresses)
    ice.turn_transport = "tcp"
    ice._protocols = [object()]
    with pytest.raises(ValueError, match="before gathering"):
        require_turn(ice, remote_relays=addresses)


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

    async def native_signaling(self):
        self.assertIsNone(self.peer.metrics()["selected_pair"])
        self.signal = self.operator.createDataChannel("pico-signaling")
        self.native_messages = []
        self.signal.on("message", lambda text: self.native_messages.append(json.loads(text)))
        await self.operator.setLocalDescription(await self.operator.createOffer())
        answer = await self.peer.answer(self.operator.localDescription.sdp)
        self.assertNotIn("m=video", answer)
        await self.operator.setRemoteDescription(RTCSessionDescription(answer, "answer"))
        await until(lambda: any(m.get("type") == "status" for m in self.native_messages))
        self.assertFalse(self.camera_peers)
        self.assertFalse(self.peer.ready())

    async def native_offer(self, cid, rid):
        receiver = RTCPeerConnection(RTCConfiguration([]))
        self.addAsyncCleanup(receiver.close)
        video = receiver.addTransceiver("video", direction="recvonly")
        # Simulate a PICO with host candidates only, on this loopback fixture.
        connection = video.sender.transport.transport._connection
        gather = connection.get_component_candidates

        async def loopback(component, addresses, timeout=5):
            return await gather(component, ["127.0.0.1"], timeout)

        connection.get_component_candidates = loopback
        await receiver.setLocalDescription(await receiver.createOffer())
        self.signal.send(json.dumps(dict(type="offer", camera_id=cid, id=rid,
                                         offer=dict(type="offer", sdp=receiver.localDescription.sdp))))
        await until(lambda: any(m.get("id") == rid for m in self.native_messages), timeout=18)
        reply = next(m for m in self.native_messages if m.get("id") == rid)
        return receiver, video, reply

    async def test_native_offer_without_turn_fails_closed(self):
        await self.native_signaling()
        _, _, reply = await self.native_offer("head", "head-1")
        self.assertEqual(reply, {"type": "error", "camera_id": "head", "id": "head-1"})
        self.assertFalse(self.camera_peers)
        self.assertFalse(self.peer.ready())

    async def test_native_invalid_requests_are_bounded(self):
        await self.native_signaling()
        for i in range(12):
            self.signal.send(json.dumps(dict(type="offer", id=str(i), camera_id="head",
                                             offer=dict(type="offer", sdp="not an SDP"))))
        await until(lambda: any(m.get("id") == "11" and m["type"] == "error" for m in self.native_messages))
        self.assertLessEqual(len(self.peer.pico.arrivals), 9)
        self.peer.stop("operator disabled", notify=True)
        await until(lambda: not self.peer.pico.tasks)
        self.assertFalse(self.peer.pico.cameras)
        for _ in range(20):
            self.signal.send("invalid json")
        await until(lambda: self.signal.readyState == "closed")
        self.assertFalse(self.camera_peers)

    @asynccontextmanager
    async def fixture_turn(self):
        executable = os.getenv("HC_TEST_TURNSERVER") or shutil.which("turnserver")
        if not executable:
            self.skipTest("set HC_TEST_TURNSERVER to run the loopback TURN allocation test")
        with tempfile.TemporaryDirectory() as temp, socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
            probe.close()
            password = secrets.token_hex(20)
            config = Path(temp) / "turn.conf"
            config.write_text(
                f"listening-ip=127.0.0.1\nrelay-ip=127.0.0.1\nlistening-port={port}\n"
                f"user=fixture:{password}\nrealm=localhost\nlt-cred-mech\npidfile={temp}/turn.pid\n"
                "relay-threads=1\nno-cli\nno-tls\nno-dtls\nno-udp\nno-tcp-relay\nallow-loopback-peers\n"
            )
            with (Path(temp) / "server.log").open("wb") as out:
                server = subprocess.Popen([executable, "-c", str(config), "--log-file=stdout"],
                                          stdout=out, stderr=subprocess.STDOUT)
            try:
                async def listen():
                    for _ in range(40):
                        if server.poll() is not None:
                            raise RuntimeError("fixture TURN server exited")
                        try:
                            _, writer = await asyncio.open_connection("127.0.0.1", port)
                            writer.close()
                            await writer.wait_closed()
                            return
                        except ConnectionRefusedError:
                            await asyncio.sleep(0.05)
                    self.fail("fixture TURN server did not start")

                await listen()
                yield [{"urls": f"turn:127.0.0.1:{port}?transport=tcp",
                                      "username": "fixture", "credential": password}]
            finally:
                server.terminate()
                server.wait(timeout=5)

    async def test_three_native_host_only_receivers_over_isolated_turn(self):
        async with self.fixture_turn() as servers:
            self.peer.servers = servers
            await self.native_signaling()
            for i, cid in enumerate(CAMERA_IDS):
                receiver, video, reply = await self.native_offer(cid, f"native-{i}")
                self.assertEqual(reply["type"], "answer")
                sdp = reply["answer"]["sdp"]
                candidates = [line for line in sdp.splitlines() if line.startswith("a=candidate:")]
                self.assertTrue(candidates)
                self.assertTrue(all(" typ relay" in c and "raddr" not in c for c in candidates))
                await receiver.setRemoteDescription(RTCSessionDescription(sdp, "answer"))
                frame = await asyncio.wait_for(video.receiver.track.recv(), 6)
                self.assertEqual(frame.width, 160 + i * 16)
            await until(self.peer.ready, timeout=8)
            stats = self.peer.metrics()["native_pico"]
            for cid in CAMERA_IDS:
                self.assertEqual(stats[cid]["selected_pair"]["local"], "relay")
                self.assertEqual(stats[cid]["selected_pair"]["remote"], "host")
                self.assertGreater(stats[cid]["frames"], 0)
                self.assertGreater(stats[cid]["rtcp_reports"], 0)
            print("native PICO protocol / fixture TURN", json.dumps(stats))
            old = self.peer.pico.cameras["head"]
            self.addAsyncCleanup(self.camera_peers["head"].close)
            receiver, video, reply = await self.native_offer("head", "replacement")
            await receiver.setRemoteDescription(RTCSessionDescription(reply["answer"]["sdp"], "answer"))
            await asyncio.wait_for(video.receiver.track.recv(), 6)
            self.assertEqual(old.pc.connectionState, "closed")
            self.signal.send(json.dumps(dict(type="close", camera_id="head", id="native-0")))
            # An old request's close cannot remove the current PICO view.
            await until(lambda: self.peer.pico.cameras["head"].state == "connected")
            self.signal.send(json.dumps(dict(type="close", camera_id="head", id="replacement")))
            await until(lambda: "head" not in self.peer.metrics()["native_pico"])
            self.assertFalse(self.peer.ready())
            self.peer.lease_valid = lambda: False
            await until(lambda: not self.peer.pico.tasks)
            self.assertFalse(self.peer.metrics()["native_pico"])

    async def test_strict_workstation_uses_two_real_tcp_relay_allocations(self):
        async with self.fixture_turn() as servers:
            await self.operator.close()
            cfg = rtc_configuration(servers)
            cfg.bundlePolicy = RTCBundlePolicy.MAX_BUNDLE
            self.operator = RTCPeerConnection(cfg)
            await self.peer.close()
            settings = dict(video_source="gateway", gateway_port=self.runner.addresses[0][1],
                            max_lag_ms=100, watchdog_ms=180)
            self.peer = Peer(str(uuid4()), servers, None, Observe(), settings)
            videos = [self.operator.addTransceiver("video", direction="recvonly") for _ in CAMERA_IDS]
            self.operator.createDataChannel("vr-control.v1", ordered=False, maxRetransmits=0)
            op_ice = self.operator.sctp.transport.transport._connection
            require_turn(op_ice)
            await self.operator.setLocalDescription(await self.operator.createOffer())
            offer = self.operator.localDescription.sdp.replace("\r\nm=", "\r\n" + TURN_MARKER + "\r\nm=", 1)
            # Chromium may publish only the BUNDLE tag's candidates.
            sections = offer.split("\r\nm=")
            for i in range(2, len(sections)):
                sections[i] = "\r\n".join(line for line in sections[i].split("\r\n")
                                             if not line.startswith("a=candidate:"))
            offer = "\r\nm=".join(sections)
            self.assertFalse(self.peer.window.enabled)
            answer = await self.peer.answer(offer)
            self.assertFalse(self.peer.route_ready())
            self.assertIn(TURN_MARKER, answer.split("\r\nm=", 1)[0])
            for media in SessionDescription.parse(answer).media:
                self.assertTrue(all(c.type == "relay" and c.relatedAddress is None
                                    for c in media.ice_candidates))
                self.assertIn((media.host, media.port), [(c.ip, c.port) for c in media.ice_candidates])
            await self.operator.setRemoteDescription(RTCSessionDescription(answer, "answer"))
            frames = await asyncio.wait_for(asyncio.gather(*(v.receiver.track.recv() for v in videos)), 6)
            self.assertEqual([f.width for f in frames], [160, 176, 192])
            self.assertTrue(self.peer.route_ready())
            self.assertTrue(self.peer.metrics()["verified_relay_pair"])
            for ice in (self.peer.workstation_ice, op_ice):
                pair = selected_relay(ice)
                self.assertEqual((pair["local"], pair["remote"], ice.turn_transport), ("relay", "relay", "tcp"))
            pair = self.peer.workstation_ice._nominated[1]
            # Unsignalled datagrams never enter aioice's DTLS/SRTP queue.
            with unittest.mock.patch.object(self.peer.workstation_ice, "data_received") as delivered:
                pair.protocol.datagram_received(b"fixture", ("192.0.2.1", 12345))
                delivered.assert_not_called()
                pair.protocol.datagram_received(b"fixture", pair.remote_addr)
                delivered.assert_called_once()
            remote_candidate = pair.remote_candidate
            with unittest.mock.patch.object(remote_candidate, "type", "prflx"):
                self.assertFalse(self.peer.route_ready())
            self.peer.remote_relays = frozenset()
            self.assertFalse(self.peer.route_ready())
            self.assertFalse(self.peer.ready())
            from aiortc import MediaStreamError
            with self.assertRaises(MediaStreamError):
                await self.peer.track.recv()
            self.assertEqual(self.peer.window.accepted, 0)
            self.assertEqual(pair.protocol.local_candidate.type, "relay")
            await self.peer.close()
            await self.operator.close()

    async def test_strict_wrong_relay_service_fails_before_camera_joins(self):
        async with self.fixture_turn() as servers:
            await self.peer.close()
            cfg = dict(video_source="gateway", gateway_port=self.runner.addresses[0][1],
                       max_lag_ms=100, watchdog_ms=180)
            self.peer = Peer(str(uuid4()), servers, None, Observe(), cfg)
            for _ in CAMERA_IDS:
                self.operator.addTransceiver("video", direction="recvonly")
            self.operator.createDataChannel("hc-operator.v1")
            await self.operator.setLocalDescription(await self.operator.createOffer())
            desc = SessionDescription.parse(self.operator.localDescription.sdp)
            for media in desc.media:
                for c in media.ice_candidates:
                    c.type, c.ip = "relay", "192.0.2.1"
            offer = str(desc).replace("\r\nm=", "\r\n" + TURN_MARKER + "\r\nm=", 1)
            with self.assertRaisesRegex(ValueError, "outside allocated TURN service"):
                await self.peer.answer(offer)
            self.assertFalse(self.camera_peers)
            self.assertFalse(self.peer.route_ready())
            self.assertEqual(self.peer.window.accepted, 0)
            await self.peer.close()

    async def test_strict_offer_fails_closed_before_camera_joins(self):
        for _ in CAMERA_IDS:
            self.operator.addTransceiver("video", direction="recvonly")
        self.operator.createDataChannel("hc-operator.v1")
        await self.operator.setLocalDescription(await self.operator.createOffer())
        original = self.operator.localDescription.sdp
        marked = original.replace("\r\nm=", "\r\n" + TURN_MARKER + "\r\nm=", 1)
        # Use syntactic fixtures only, without adding a remote candidate or sending packets.
        relay = marked.replace(" typ host", " typ relay")
        missing_tag = relay.split("\r\nm=")
        missing_tag[1] = "\r\n".join(line for line in missing_tag[1].split("\r\n")
                                          if not line.startswith("a=candidate:"))
        invalid = [marked, original + TURN_MARKER + "\r\n",
                   relay.replace(TURN_MARKER, TURN_MARKER + "\r\n" + TURN_MARKER),
                   relay.replace("a=group:BUNDLE ", "a=group:OTHER "),
                   relay.replace("a=recvonly", "a=sendonly", 1),
                   "\r\nm=".join(missing_tag)]
        for offer in invalid:
            with self.subTest(offer=invalid.index(offer)), self.assertRaises(ValueError):
                await self.peer.answer(offer)
        with self.assertRaisesRegex(ValueError, "TURN credentials"):
            await self.peer.answer(relay)
        self.assertFalse(self.camera_peers)
        self.assertEqual(self.peer.window.accepted, 0)

    async def test_single_head_offer(self):
        await self.exchange(1)

    async def test_wrong_track_count_never_connects_cameras(self):
        with self.assertRaisesRegex(ValueError, "one or three"):
            await self.exchange(2)
        self.assertFalse(self.camera_peers)
