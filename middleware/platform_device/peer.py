"""One platform lease owns a peer, its camera track, and its input admission."""

import asyncio
from collections import deque
import json
import logging
import time
from uuid import UUID, uuid4

from aiortc import (
    MediaStreamTrack,
    MediaStreamError,
    RTCBundlePolicy,
    RTCPeerConnection,
    RTCSessionDescription,
)

from aiortc.sdp import SessionDescription

from .gateway_video import CAMERA_IDS, GatewayCamera, add_send_video
from .ice import (require_turn, rtc_configuration, selected_relay,
                  workstation_relay_answer, workstation_relay_offer)
from .button_edges import ButtonEdges
from .input import InputWindow
from .pico_signaling import PicoSignaling

LOG = logging.getLogger("platform-device")


def candidate_types(description):
    return {media.rtp.muxId: sorted({c.type for c in media.ice_candidates})
            for media in description.media}


class WatchedVideo(MediaStreamTrack):
    kind = "video"

    def __init__(self, source, route_ready):
        super().__init__()
        self.source = source
        self.route_ready = route_ready
        self.frames = 0
        self.last = float("-inf")

    async def recv(self):
        if not self.route_ready():
            raise MediaStreamError
        frame = await self.source.recv()
        if not self.route_ready():
            raise MediaStreamError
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
        self.remote_relays = None
        self.workstation_ice = None
        self.tracks = {}
        self.track = None if self.gateway_source else self.add_camera("head", track_factory())
        self.sink = sink
        self.window = InputWindow(settings["max_lag_ms"], settings["watchdog_ms"])
        self.events = self.motion = self.profile = None
        self.operator_buttons = None
        self.button_edges = None
        self.button_tasks = set()
        self.button_lock = asyncio.Lock()
        self.button_generation = 0
        self.closed = False
        self.enable_ids = deque(maxlen=256)
        self.ambiguous_restart = False
        self.pending = None
        self.flush_handle = None
        self.coalesced = self.invalid = 0
        self.last_ping = float("-inf")
        self.motion_messages = self.motion_while_disabled = self.wrong_session = 0
        self.enable_at = self.first_motion_ms = self.first_motion_bytes = None
        self.enable_message_count = 0
        self.last_stop = None
        self.timing = self.clock_probe = self.enable_id = None
        self.last_clock_send = float("-inf")
        self.wrong_generation = 0
        self.monitor = asyncio.create_task(self.watch())
        self.pc.on("datachannel", self.channel)
        self.pc.on("connectionstatechange", self.connection_change)

    def add_camera(self, camera_id, source):
        track = WatchedVideo(source, self.route_ready)
        add_send_video(self.pc, track)
        self.tracks[camera_id] = track
        if camera_id == "head":
            self.track = track
        return track

    async def answer(self, offer):
        remote = SessionDescription.parse(offer)
        self.remote_relays = workstation_relay_offer(offer, remote)
        if self.remote_relays is not None and not self.gateway_source:
            raise ValueError("strict workstation requires the three-camera gateway")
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
        if self.remote_relays is not None:
            # setRemoteDescription has folded the BUNDLE onto its primary ICE
            # transport. Local gathering/checks only start in setLocalDescription.
            transports = {t.sender.transport.transport for t in self.pc.getTransceivers()}
            if self.pc.sctp is None:
                raise ValueError("strict workstation requires SCTP")
            transports.add(self.pc.sctp.transport.transport)
            if len(transports) != 1:
                raise ValueError("workstation BUNDLE did not share a single transport")
            transport, = transports
            if transport.iceGatherer.state != "new" or transport.state != "new":
                raise ValueError("strict workstation ICE already started")
            self.workstation_ice = transport._connection
            require_turn(self.workstation_ice, remote_relays=self.remote_relays)
            # Verify the real allocation before joining the original camera workers.
            await transport.iceGatherer.gather()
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
        return workstation_relay_answer(answer) if self.remote_relays is not None else answer

    def route_ready(self):
        if self.remote_relays is None:
            return True
        return self.workstation_ice is not None and selected_relay(
            self.workstation_ice, self.remote_relays) is not None

    def ready(self):
        return self.readiness_reason() is None

    def readiness_reason(self):
        if not self.lease_valid():
            return "platform lease expired"
        if not self.route_ready():
            return "workstation TURN route unverified"
        if not self.sink.ready():
            return "local control sink unavailable"
        if self.headset_only and not (self.pico and self.pico.fresh()):
            return "headset video feedback stale"
        now = time.monotonic()
        stale = [cid for cid, video in self.tracks.items() if now - video.last >= 0.5]
        if stale:
            return "camera frame stale: " + ",".join(stale)
        return None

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

    def reply(self, kind, rid="", reason="", **fields):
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
                        **fields,
                    )
                )
            )

    def probe_clock(self, now):
        if self.timing != "bounded-v1" or now - self.last_clock_send < 0.5:
            return
        self.last_clock_send = now
        nonce = str(uuid4())
        self.clock_probe = (nonce, now)
        self.reply("clock_probe", nonce)

    def button_route(self):
        return (not self.closed and self.pc.connectionState == "connected"
                and self.events and self.events.readyState == "open" and self.lease_valid()
                and self.remote_relays is not None and self.route_ready())

    def button_video_fresh(self):
        if self.headset_only:
            return self.pico is not None and self.pico.fresh()
        now = time.monotonic()
        return bool(self.tracks) and all(now - track.last < 0.5 for track in self.tracks.values())

    def button_message(self, msg, rid, profile):
        def reject(reason):
            self.reply("safety_button_ack", rid, reason, accepted=False)

        if (not self.button_edges or not self.operator_buttons or self.profile != profile
                or profile != "hc-pico-v2" or not self.button_route()):
            reject("operator buttons require a verified live session")
            return
        if len(self.button_tasks) >= 8:
            reject("operator button queue full")
            return
        try:
            now = time.monotonic()
            deadline = self.button_edges.accept(msg, self.window.clock, self.window.limit, now)
            if deadline is None:  # Send released baseline to the independent parent too.
                deadline = self.window.clock.interval(msg["time_ms"], now)[0] + self.window.limit / 1000
        except (KeyError, ValueError, TypeError, OverflowError) as exc:
            reject(str(exc))
            return
        button, edge = msg["button"], msg["edge"]
        if button == "A" and edge == "down" and not self.button_video_fresh():
            reject("camera feedback stale")
            return
        was_moving = button == "B" and edge == "down" and self.window.enabled
        if button == "B" and edge == "down":
            self.stop("operator B pressed", rid, notify=True, button_pause=True)
        generation = self.button_generation

        async def deliver():
            accepted = False
            reason = "operator button expired or authorization changed"
            try:
                async with self.button_lock:
                    if (time.monotonic() < deadline and generation == self.button_generation
                            and self.button_route()
                            and (button != "A" or edge != "down" or self.button_video_fresh())):
                        accepted, reason = await self.operator_buttons(self.id, button, edge, msg["seq"], deadline)
            except (OSError, ValueError, RuntimeError, asyncio.TimeoutError):
                reason = "operator button authorization unavailable"
            finally:
                # A failed voluntary stop must still close output through the normal halt path.
                if was_moving and not accepted:
                    self.sink.stop()
            self.reply("safety_button_ack", rid, reason, accepted=bool(accepted))

        task = asyncio.create_task(deliver())
        self.button_tasks.add(task)
        task.add_done_callback(self.button_tasks.discard)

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
            elif kind == "clock_reply" and self.clock_probe and self.profile == profile:
                nonce, sent = self.clock_probe
                if rid == nonce:
                    self.clock_probe = None
                    try:
                        self.window.clock.record(sent, time.monotonic(), msg["time_ms"])
                    except ValueError:
                        self.stop("inconsistent input clock")
            elif kind == "safety_button":
                self.button_message(msg, rid, profile)
            elif kind == "disable":
                self.stop("operator disabled", rid, notify=True)
            elif kind == "hello" and profile in self.sink.profiles:
                if self.profile and self.profile != profile:
                    self.stop("profile changed")
                # A duplicate hello cannot downgrade an already negotiated lease.
                if self.profile is None:
                    self.timing = "bounded-v1" if msg.get("input_timing") == "bounded-v1" else None
                self.profile = profile
                if (self.button_edges is None and self.operator_buttons and profile == "hc-pico-v2"
                        and self.timing == "bounded-v1" and msg.get("safety_buttons") == "edge-v1"):
                    self.button_edges = ButtonEdges()
                capabilities = {"input_timing": self.timing} if self.timing else {}
                if self.button_edges:
                    capabilities["safety_buttons"] = "edge-v1"
                self.reply("ready", rid, **capabilities)
                self.probe_clock(time.monotonic())
            elif kind == "enable" and self.profile and profile == self.profile:
                if self.button_tasks:
                    self.reply("disabled", rid, "operator button pending")
                    return
                if rid in self.enable_ids or self.window.enabled:
                    return
                self.enable_ids.append(rid)
                if self.ambiguous_restart and not self.timing:
                    self.reply(
                        "disabled", rid, "reconnect after an enable with no input"
                    )
                    return
                if not self.motion or self.motion.readyState != "open":
                    self.reply("disabled", rid, "motion channel not open")
                    return
                reason = self.readiness_reason()
                if reason:
                    self.reply("disabled", rid, reason)
                    return
                if getattr(self.sink, "requires_bounded_timing", False) and not self.timing:
                    self.reply("disabled", rid, "right-hand output requires bounded input timing")
                    return
                if self.timing and not self.window.clock.fresh(time.monotonic()):
                    self.reply("disabled", rid, "input clock proof unavailable")
                    return
                self.enable_id = str(uuid4()) if self.timing else None
                self.window.arm(bounded=bool(self.timing))
                self.enable_at = self.window.start
                self.enable_message_count = self.motion_messages
                self.first_motion_ms = self.first_motion_bytes = None
                self.reply("enabled", rid, **({"enable_id": self.enable_id} if self.enable_id else {}))
                LOG.info("enable acknowledged; first-frame budget %s ms, watchdog %s ms",
                         self.window.limit, round(self.window.watchdog * 1000))
        except (ValueError, TypeError, KeyError, AttributeError, RecursionError):
            self.stop("invalid control message")

    def receive(self, data):
        arrived = time.monotonic()
        self.motion_messages += 1
        if self.enable_at is not None and self.first_motion_ms is None:
            self.first_motion_ms = round((arrived - self.enable_at) * 1000, 2)
            self.first_motion_bytes = (len(data.encode()) if isinstance(data, str) and len(data) <= 8192
                                       else len(data) if isinstance(data, bytes) else None)
        if not self.window.enabled or self.closed:
            self.motion_while_disabled += 1
            return
        try:
            if not isinstance(data, str) or len(data) > 8192:
                raise ValueError("invalid frame size")
            msg = json.loads(data)
            if msg["session_id"] != self.id or msg["version"] != 1:
                self.wrong_session += 1
                return
            if self.timing and msg.get("enable_id") != self.enable_id:
                self.wrong_generation += 1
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
            reason = self.readiness_reason()
            if reason:
                raise RuntimeError(reason)
            packet = self.window.sample(
                msg, self.profile, getattr(self.sink, "reflect_z", False)
            )
            if packet:
                if getattr(self.sink, "requires_bounded_timing", False):
                    generation = self.enable_id

                    def authorized():
                        return (generation is not None and self.enable_id == generation
                                and self.window.enabled and not self.closed and not self.window.expire()
                                and self.ready())

                    self.sink.send_accepted(packet, self.window.sample_deadline, authorized)
                else:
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

    def stop(self, reason, rid="", notify=False, *, button_pause=False):
        if not button_pause:
            self.button_generation += 1
        active = self.window.enabled
        self.window.enabled = False
        self.enable_id = None
        self.pending = None
        if self.flush_handle:
            self.flush_handle.cancel()
            self.flush_handle = None
        if active:
            if self.window.base_stamp is None:
                self.ambiguous_restart = True
            if not button_pause:
                self.sink.stop()
            stopped = time.monotonic()
            self.last_stop = dict(
                reason=reason, elapsed_ms=round((stopped - self.window.start) * 1000, 2),
                since_last_input_ms=round((stopped - self.window.last) * 1000, 2),
                first_motion_ms=self.first_motion_ms, age_upper_ms=self.window.last_age_upper_ms,
                messages=self.motion_messages - self.enable_message_count,
            )
            LOG.info("input stopped: %s", self.last_stop)
        if not button_pause and self.pico and (active or notify or reason in ("peer lost", "data channel closed")):
            self.pico.reset()
        if active or notify:
            self.reply("disabled", rid, reason)

    async def watch(self):
        while True:
            await asyncio.sleep(0.01)
            self.probe_clock(time.monotonic())
            if self.window.enabled:
                reason = self.readiness_reason()
                if reason:
                    self.stop(reason)
                elif self.window.expire():
                    self.stop("first input watchdog" if self.window.base_stamp is None else "input stream watchdog")

    def metrics(self):
        w = self.window
        # aiortc's public getStats has no selected-candidate-pair report yet.
        dtls = self.pc.sctp.transport if self.pc.sctp else next(
            (video.sender.transport for video in self.pc.getTransceivers()), None)
        ice = getattr(getattr(dtls, "transport", None), "_connection", None)
        pair = getattr(ice, "_nominated", {}).get(1)
        return dict(
            session=self.id,
            **({"turn_policy": "relay-tcp-v1", "verified_relay_pair": self.route_ready(),
                "turn_transport": self.workstation_ice.turn_transport if self.workstation_ice else None}
               if self.remote_relays is not None else {}),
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
            motion_ingress=dict(messages=self.motion_messages, while_disabled=self.motion_while_disabled,
                                wrong_session=self.wrong_session, wrong_generation=self.wrong_generation,
                                timing=self.timing, clock_proofs=len(w.clock.points),
                                first_after_enable_ms=self.first_motion_ms,
                                first_bytes=self.first_motion_bytes,
                                channel=self.motion.readyState if self.motion else None,
                                last_stop=self.last_stop),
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
        await asyncio.gather(self.monitor, *self.button_tasks, return_exceptions=True)
        for video in self.tracks.values():
            video.stop()
        if self.pico:
            await self.pico.close()
        if self.pico_cleanup:
            await self.pico_cleanup
        await self.pc.close()
        if self.gateway_source:
            await asyncio.gather(*(video.source.close() for video in self.tracks.values()))
