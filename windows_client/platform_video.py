"""Match per-camera PICO SDP requests to the currently paired operator session."""

import ipaddress
import json
import secrets
import socket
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
    def __init__(self, headset, local_ip=None):
        self.headset = str(ipaddress.IPv4Address(headset))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect((self.headset, 5005))
            self.local_ip = str(ipaddress.IPv4Address(local_ip or route.getsockname()[0]))
        if (ipaddress.ip_address(self.headset).is_unspecified or ipaddress.ip_address(self.headset).is_multicast
                or self.local_ip == self.headset or ipaddress.ip_address(self.local_ip).is_unspecified):
            raise ValueError("请填写不同的工位网卡和 PICO 单播地址")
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
        self.server = VideoEndpoint((self.local_ip, 7876), HeadsetRequest)
        self.server.relay = self
        self.http_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.http_thread.start()

    def clear(self):
        with self.condition:
            self.session_id = self.binding = ""
            self.requests.clear()
            self.counters.clear()
            for metric in self.metrics.values():
                metric.reset(None)
            self.condition.notify_all()

    def _active(self):
        if self.binding and time.monotonic() >= self.until:
            self.clear()
        return bool(self.binding)

    def close(self):
        self.clear()
        if self.server:
            self.server.shutdown()
            self.server.server_close()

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
                return 200, {"offers": offers}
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

    def headset_status(self):
        status = self.receiver.input_status()
        # The native viewer opens its cameras once the workstation reports ownership.
        # Delay that transition until the browser is ready to answer all three offers.
        with self.condition:
            if not self._active():
                status["vr"].update(active_peer=None, is_locked=False)
        return status

    def request(self, method, path, data=None):
        camera = path.rsplit("/", 1)[-1] if path != "/offer" else "head"
        with self.condition:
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
