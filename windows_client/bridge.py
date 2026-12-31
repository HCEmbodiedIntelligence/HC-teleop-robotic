"""PICO UDP receiver and an origin-bound, loopback-only browser stream."""

from __future__ import annotations

import hmac
import json
import secrets
import selectors
import socket
import threading
import time
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, urlunsplit

from windows_client.platform_video import VIDEO_ROUTES
from windows_client.pico_network import InterfaceDatagrams, headset_interface

from middleware.core.protocol import (
    DISCOVERY_BUSY_PREFIX, DISCOVERY_REQUEST, DISCOVERY_RESPONSE_PREFIX,
    RELEASE_REQUEST, PacketError, decode_pose_packet, is_sequence_newer,
)


PORT = 47653
FRESH_SECONDS = 0.35
DEVICE_LEASE = 3.0
DEFAULT_SITE = "https://557268-proxy-8089.dsw-gateway-cn-beijing.data.aliyuncs.com/teleoperation"


def site_origin(site):
    parts = urlsplit(site)
    if parts.username or parts.password or not parts.hostname or parts.query or parts.fragment:
        raise ValueError("请输入平台遥操作页面的完整地址")
    if parts.scheme != "https" and not (
        parts.scheme == "http" and parts.hostname in {"localhost", "127.0.0.1"}
    ):
        raise ValueError("平台地址须使用 HTTPS，本机测试可用 localhost")
    return f"{parts.scheme}://{parts.netloc}"


def platform_page(site):
    site_origin(site)
    parts = urlsplit(site)
    if parts.path in ("", "/"):
        return urlunsplit((parts.scheme, parts.netloc, "/teleoperation", "", ""))
    return site


class Receiver:
    def __init__(self, pose_port=5005, discovery_port=5006, lan=None, platform_video=None):
        if lan and platform_video:
            raise ValueError("请选择一种连接模式")
        self.platform_video = platform_video
        self.headset = (lan or platform_video).headset if (lan or platform_video) else None
        self.lan = lan
        self.pose_port = pose_port
        self.discovery_port = discovery_port
        self.changed = threading.Condition()
        self.closed = threading.Event()
        self.peer = ""
        self.frame = None
        self.received = 0.0
        self.generation = 0
        self.error = ""
        self.thread = None
        self.candidates = {}
        self.peer_interface = None
        self.lease_end_id = 0
        self.lease_end_reason = None
        self.lease_end_at = 0.

    def start(self):
        self.thread = threading.Thread(target=self._receive, daemon=True)
        self.thread.start()

    def close(self):
        self.closed.set()
        with self.changed:
            self.changed.notify_all()
        if self.thread:
            self.thread.join(timeout=1)
        if self.lan:
            self.lan.release()
        if self.platform_video:
            self.release_peer("closed")

    def release_peer(self, reason):
        with self.changed:
            if self.peer:
                now = time.perf_counter()
                if reason == "release" and now - self.received >= DEVICE_LEASE:
                    reason = "timeout"
                self.lease_end_id += 1
                self.lease_end_reason = reason
                self.lease_end_at = now
            if self.lan:
                self.lan.release()
            if self.platform_video:
                self.platform_video.release_headset()
            self.peer, self.frame, self.peer_interface = "", None, None
            self.candidates.clear()
            self.generation += 1
            self.changed.notify_all()

    def discover(self, peer, index):
        now = time.perf_counter()
        with self.changed:
            busy = self.peer and now - self.received < DEVICE_LEASE and (
                self.peer != peer or self.platform_video and index != self.peer_interface)
            local = None
            if self.platform_video:
                local = headset_interface(peer, index, self.platform_video.bind_ip)
                if local is None:
                    return None, None
                if not busy:
                    self.candidates = {key: val for key, val in self.candidates.items() if val[1] > now}
                    if len(self.candidates) < 16 or (peer, index) in self.candidates:
                        self.candidates[peer, index] = local, now + DEVICE_LEASE
            reply = (DISCOVERY_BUSY_PREFIX + f"{self.pose_port}|{self.peer}".encode()
                     if busy else DISCOVERY_RESPONSE_PREFIX + str(self.pose_port).encode())
            return reply, local

    def _receive(self):
        while not self.closed.is_set():
            try:
                with ExitStack() as sockets:
                    inputs = []
                    network = {}
                    for port in (self.pose_port, self.discovery_port):
                        sock = sockets.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                            sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
                        sock.bind(("", port))
                        if self.platform_video:
                            network[sock] = InterfaceDatagrams(sock)
                        inputs.append(sock)
                    selector = sockets.enter_context(selectors.DefaultSelector())
                    for sock in inputs:
                        selector.register(sock, selectors.EVENT_READ)
                    self.error = ""
                    while not self.closed.is_set():
                        ready = {key.fileobj for key, _ in selector.select(0.1)}
                        if self.platform_video and self.peer and time.perf_counter() - self.received >= DEVICE_LEASE:
                            self.release_peer("timeout")
                        for sock in inputs:
                            if sock not in ready:
                                continue
                            if self.platform_video:
                                packet, sender, index, destination = network[sock].receive()
                            else:
                                packet, sender = sock.recvfrom(2048)
                                index, destination = None, None
                            if self.headset and sender[0] != self.headset:
                                continue
                            if packet == RELEASE_REQUEST:
                                with self.changed:
                                    if self.peer == sender[0] and index == self.peer_interface:
                                        self.release_peer("release")
                            elif sock is inputs[1] and packet.strip() == DISCOVERY_REQUEST:
                                reply, local = self.discover(sender[0], index)
                                if reply:
                                    if self.platform_video:
                                        network[sock].reply(reply, sender, index, local)
                                    else:
                                        sock.sendto(reply, sender)
                            elif sock is inputs[0]:
                                self.accept(packet, sender[0], index, destination)
            except OSError as exc:
                if self.platform_video:
                    self.release_peer("network_error")
                self.error = f"UDP {self.pose_port}/{self.discovery_port} 无法接收：{exc}"
                self.closed.wait(2)

    def accept(self, data, peer, index=None, destination=None):
        if self.headset and peer != self.headset:
            return
        # Python 3.12 on Windows uses QPC for perf_counter and a 15.625 ms
        # system tick for monotonic. Timestamp receipt before decoding the pose.
        now = time.perf_counter()
        try:
            frame = decode_pose_packet(data)
        except PacketError:
            return
        with self.changed:
            if self.frame is not None and now - self.received < DEVICE_LEASE:
                if peer != self.peer or not is_sequence_newer(frame.sequence, self.frame.sequence):
                    return
            if self.platform_video:
                if self.frame is not None and now - self.received >= DEVICE_LEASE:
                    self.release_peer("timeout")
                if self.peer:
                    if index != self.peer_interface or destination != self.platform_video.local_ip:
                        return
                    local = self.platform_video.local_ip
                else:
                    candidate = self.candidates.get((peer, index))
                    if not candidate or now >= candidate[1] or destination != candidate[0]:
                        return
                    local = candidate[0]
                self.platform_video.attach(peer, local, now + DEVICE_LEASE)
                self.peer_interface = index
            self.peer, self.frame, self.received = peer, frame, now
            if self.lan:
                self.lan.forward(data)
            self.generation += 1
            self.changed.notify_all()

    def snapshot(self):
        with self.changed:
            now = time.perf_counter()
            age = now - self.received
            fresh = self.frame is not None and age <= FRESH_SECONDS
            return {
                "version": 1, "workstation": socket.gethostname(),
                "pico_video": self.platform_video is not None,
                "pico_lease_end": ({"id": self.lease_end_id, "reason": self.lease_end_reason,
                                    "age_ms": round((now - self.lease_end_at) * 1000)}
                                   if self.lease_end_reason else None),
                "sent_ms": round(time.time() * 1000),
                "age_ms": round(age * 1000) if self.frame else None,
                "peer": self.peer if age < DEVICE_LEASE else "",
                "frame": self.frame.as_dict() if fresh else None, "error": self.error,
            }


    def input_status(self):
        view = self.snapshot()
        available = not self.closed.is_set() and not view["error"]
        peer = view["peer"] if available else None
        frame = view["frame"] if available else None
        return {
            "version": 1,
            "scope": "workstation_input",
            "vr": {
                "active_peer": peer or None,
                "is_locked": bool(peer),
                "fresh": frame is not None,
                "age_ms": view["age_ms"],
                "tracking": frame["tracking"] if frame else dict.fromkeys(("head", "left", "right"), False),
            },
        }


class BrowserBridge(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False

    def __init__(self, receiver, site, port=PORT):
        self.receiver = receiver
        self.origin = site_origin(site)
        self.lock = threading.Lock()
        self.ticket = self.grant = ""
        self.ticket_until = self.grant_until = 0.0
        self.active_stream = None
        self.threads_closed = threading.Event()
        super().__init__(("127.0.0.1", port), BrowserRequest)

    def issue(self):
        with self.lock:
            self.ticket = secrets.token_urlsafe(24)
            self.ticket_until = time.monotonic() + 180
            return self.ticket

    def exchange(self, ticket):
        with self.lock:
            if not ticket or time.monotonic() >= self.ticket_until or not hmac.compare_digest(self.ticket, ticket):
                return None
            self.ticket = ""
            self.grant = secrets.token_urlsafe(32)
            self.grant_until = time.monotonic() + 120
            self.active_stream = None
            if self.receiver.platform_video:
                self.receiver.platform_video.clear()
            return self.grant

    def valid_grant(self, grant):
        return bool(grant) and time.monotonic() < self.grant_until and hmac.compare_digest(self.grant, grant)

    def stop(self):
        self.threads_closed.set()
        with self.lock:
            self.active_stream = None
            self.grant = ""
            if self.receiver.platform_video:
                self.receiver.platform_video.clear()
        self.shutdown()
        self.server_close()


class BrowserRequest(BaseHTTPRequestHandler):
    timeout = 5
    server: BrowserBridge

    def log_message(self, *args):
        pass

    def _allowed(self):
        return (self.headers.get("Origin") == self.server.origin
                and self.headers.get("Host") == f"127.0.0.1:{self.server.server_port}")

    def _headers(self, status, media="application/json", length=None):
        self.send_response(status)
        if self._allowed():
            self.send_header("Access-Control-Allow-Origin", self.server.origin)
            self.send_header("Vary", "Origin")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Type", media)
        if length is not None:
            self.send_header("Content-Length", str(length))

    def _json(self, status, data):
        payload = json.dumps(data).encode()
        self._headers(status, length=len(payload))
        self.end_headers()
        self.wfile.write(payload)

    def do_OPTIONS(self):
        if not self._allowed() or self.path not in ("/pair", "/stream", *VIDEO_ROUTES):
            return self._json(403, {})
        self._headers(204, length=0)
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Authorization, Content-Type")
        self.send_header("Access-Control-Allow-Private-Network", "true")
        self.send_header("Access-Control-Max-Age", "300")
        self.end_headers()

    def _bearer(self):
        auth = self.headers.get("Authorization", "")
        return auth[7:] if auth.startswith("Bearer ") and auth.isascii() else ""

    def do_POST(self):
        if not self._allowed():
            return self._json(403, {})
        server = self.server
        if self.path == "/pair":
            grant = server.exchange(self._bearer())
            return self._json(200 if grant else 401, {"grant": grant} if grant else {})
        if self.path not in VIDEO_ROUTES:
            return self._json(403, {})
        video = server.receiver.platform_video
        if video is None:
            return self._json(404, {})
        try:
            lengths = self.headers.get_all("Content-Length", [])
            if (len(lengths) != 1 or self.headers.get("Transfer-Encoding")
                    or self.headers.get_content_type() != "application/json"):
                return self._json(400, {})
            length = int(lengths[0])
            if not 0 < length <= 131072:
                return self._json(400, {})
            body = json.loads(self.rfile.read(length))
            if not isinstance(body, dict):
                return self._json(400, {})
            with server.lock:
                if not server.valid_grant(self._bearer()):
                    code, value = 401, {}
                elif server.active_stream is None:
                    code, value = 409, {}
                else:
                    code, value = video.browser(self.path, body)
        except (ValueError, RecursionError, OSError):
            code, value = 400, {}
        self._json(code, value)

    def do_GET(self):
        if self.path in ("/workstation/input-status", "/workstation/video-status"):
            expected = f"127.0.0.1:{self.server.server_port}"
            if (self.client_address[0] != "127.0.0.1" or self.headers.get_all("Host") != [expected]
                    or "Origin" in self.headers or "Sec-Fetch-Site" in self.headers):
                return self._json(403, {})
            if self.path == "/workstation/video-status":
                video = self.server.receiver.platform_video
                if video is None:
                    return self._json(404, {})
                code, data = video.request("GET", "/api/camera/status")
                return self._json(code, json.loads(data))
            return self._json(200, self.server.receiver.input_status())
        if not self._allowed() or self.path != "/stream":
            return self._json(403, {})
        server = self.server
        grant = self._bearer()
        stream = object()
        with server.lock:
            if not server.valid_grant(grant):
                return self._json(401, {})
            if server.active_stream is not None:
                return self._json(409, {"error": "workstation already connected"})
            server.active_stream = stream
        try:
            self.connection.settimeout(1)
            self._headers(200, "application/x-ndjson")
            self.end_headers()
            while not server.threads_closed.is_set():
                with server.lock:
                    if server.active_stream is not stream:
                        break
                    server.grant_until = time.monotonic() + 120
                receiver = server.receiver
                with receiver.changed:
                    revision = receiver.generation
                    snapshot = receiver.snapshot()
                self.wfile.write(json.dumps(snapshot, separators=(",", ":")).encode() + b"\n")
                self.wfile.flush()
                with receiver.changed:
                    receiver.changed.wait_for(lambda: receiver.generation != revision or receiver.closed.is_set(), 0.15)
        except (ConnectionError, OSError):
            pass
        finally:
            with server.lock:
                if server.active_stream is stream:
                    server.active_stream = None
                    if server.receiver.platform_video:
                        server.receiver.platform_video.clear()
