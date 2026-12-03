"""Match per-camera PICO SDP requests to the currently paired operator session."""

import ipaddress
import json
import secrets
import threading
import time

from middleware.core.media.receiver_metrics import ReceiverMetrics
from windows_client.lan import HeadsetRequest, VideoEndpoint

CAMERAS = {"head": "头部相机", "d405_left": "左腕相机", "d405_right": "右腕相机"}
VIDEO_ROUTES = ("/video/start", "/video/poll", "/video/answer", "/video/stop")
MAX_SDP = 120000
BINDING_LEASE = 10
OFFER_TIMEOUT = 13


def description(value, kind):
    if not isinstance(value, dict) or value.get("type") != kind:
        raise ValueError("invalid SDP description")
    sdp = value.get("sdp")
    if not isinstance(sdp, str) or not sdp.startswith("v=0") or len(sdp.encode()) > MAX_SDP:
        raise ValueError("invalid SDP")
    return {"type": kind, "sdp": sdp}


class PlatformVideo:
    def __init__(self, headset=None, local_ip=None, *, port=7876):
        self.headset = str(ipaddress.IPv4Address(headset)) if headset else None
        self.bind_ip = str(ipaddress.IPv4Address(local_ip)) if local_ip else None
        self.port = port
        for value in (self.headset, self.bind_ip):
            if value and (ipaddress.IPv4Address(value).is_unspecified or ipaddress.IPv4Address(value).is_multicast):
                raise ValueError("PICO 和工位网卡应使用单播地址")
        if self.headset and self.headset == self.bind_ip:
            raise ValueError("工位与 PICO 地址须不同")
        self.local_ip = self.owner = None
        self.owner_until = 0.
        self.headset_generation = 0
        self.condition = threading.Condition()
        self.session_id = self.binding = ""
        self.until = 0
        self.requests = {}
        self.metrics = {camera: ReceiverMetrics() for camera in CAMERAS}
        self.counters = {}
        self.server = None
        self.receiver = None
        self.http_thread = None

    def start(self, receiver):
        self.receiver = receiver

    def attach(self, peer, local, until):
        # The receiver calls this only after a decoded pose matches its discovery.
        if self.server is None or self.local_ip != local:
            self._close_listener()
            self.server = VideoEndpoint((local, self.port), HeadsetRequest)
            self.server.relay = self
            self.http_thread = threading.Thread(
                target=self.server.serve_forever, kwargs={"poll_interval": .1}, daemon=True)
            self.http_thread.start()
        with self.condition:
            self.local_ip, self.owner, self.owner_until = local, peer, until

    def release_headset(self):
        with self.condition:
            if self.owner:
                self.owner = None
                self.owner_until = 0.
                self.headset_generation += 1
                self._reset_offers()

    def client_lease(self, peer, local):
        with self.condition:
            if self.owner and time.perf_counter() >= self.owner_until:
                self.release_headset()
            if peer == self.owner and local == self.local_ip and self.owner:
                return self.headset_generation
            return None

    def _reset_offers(self):
        self.requests.clear()
        self.counters.clear()
        for metric in self.metrics.values():
            metric.reset(None)
        self.condition.notify_all()

    def clear(self):
        with self.condition:
            self.session_id = self.binding = ""
            self._reset_offers()

    def _close_listener(self):
        if self.server:
            self.server.shutdown()
            self.server.server_close()
            self.server = None

    def _active(self):
        if self.binding and time.monotonic() >= self.until:
            self.clear()
        return bool(self.binding)

    def close(self):
        self.release_headset()
        self.clear()
        self._close_listener()

    def browser(self, path, body):
        with self.condition:
            session = body.get("session_id")
            if not isinstance(session, str) or not 0 < len(session) <= 128:
                return 400, {}
            if path == "/video/start":
                if body.get("cameras") != list(CAMERAS):
                    return 400, {}
                self.clear()
                self.session_id = session
                self.binding = secrets.token_urlsafe(24)
                self.until = time.monotonic() + BINDING_LEASE
                return 200, {"binding": self.binding}
            if not self._active() or session != self.session_id or body.get("binding") != self.binding:
                return 409, {}
            if path == "/video/stop":
                self.clear()
                return 200, {}
            if path == "/video/poll":
                self.until = time.monotonic() + BINDING_LEASE
                offers = []
                for key, item in self.requests.items():
                    if not item["claimed"]:
                        offers.append({"id": key, "camera_id": item["camera_id"], "offer": item["offer"]})
                        item["claimed"] = True
                return 200, {"offers": offers, "headset_generation": self.headset_generation}
            key = body.get("id")
            item = self.requests.get(key) if isinstance(key, str) else None
            if not item or not item["claimed"] or item["result"] is not None:
                return 409, {}
            if body.get("error") is True:
                item["result"] = (503, {})
            else:
                answer = description(body.get("answer"), "answer")
                answer["telemetry_session_id"] = key
                self.metrics[item["camera_id"]].reset(key)
                self.counters.pop(item["camera_id"], None)
                item["result"] = (200, answer)
            self.condition.notify_all()
            return 200, {}

    def headset_status(self, *, lease=None):
        status = self.receiver.input_status()
        # The native viewer opens its cameras once the workstation reports ownership.
        # Delay that transition until the browser is ready to answer all three offers.
        with self.condition:
            if not self._active() or lease != self.headset_generation:
                status["vr"].update(active_peer=None, is_locked=False)
        return status

    def request(self, method, path, data=None, *, client=None):
        camera = path.rsplit("/", 1)[-1] if path != "/offer" else "head"
        with self.condition:
            if client is not None:
                peer, local, lease = client
                if lease != self.client_lease(peer, local):
                    return 403, b'{}'
            active = self._active()
            if method == "GET":
                streams = [dict(id=key, name=name, enabled=True, state="running", is_stereo=False,
                                **self.metrics[key].snapshot(), **self.counters.get(key, {}))
                           for key, name in CAMERAS.items()] if active else []
                return 200, json.dumps({**(streams[0] if streams else {"state": "disabled"}),
                                        "streams": streams}).encode()
            if not active or camera not in CAMERAS:
                return 503, b"{}"
            if path.startswith("/api/webrtc/receiver/"):
                try:
                    payload = json.loads(data)
                    accepted = self.metrics[camera].ingest(payload)
                    if accepted:
                        self.counters[camera] = {"receiver_" + field: payload[field]
                                                  for field in ("frames_received", "frames_decoded", "packets_received")
                                                  if payload.get(field) is not None}
                except (ValueError, TypeError):
                    return 400, b"{}"
                return 200, json.dumps({"accepted": accepted}).encode()
            offer = description(json.loads(data), "offer")
            if any(item["camera_id"] == camera for item in self.requests.values()):
                return 409, b"{}"
            key = secrets.token_urlsafe(18)
            item = {"camera_id": camera, "offer": offer, "claimed": False, "result": None}
            self.requests[key] = item
            deadline = time.monotonic() + OFFER_TIMEOUT
            try:
                while self._active() and key in self.requests:
                    if item["result"] is not None:
                        code, result = item["result"]
                        return code, json.dumps(result).encode()
                    remaining = min(self.until, deadline) - time.monotonic()
                    if remaining <= 0:
                        break
                    self.condition.wait(remaining)
                return 503, b"{}"
            finally:
                self.requests.pop(key, None)
