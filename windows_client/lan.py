"""LAN forwarding for the workstation and the robot's existing hc-teleop gateway."""

import http.client
import ipaddress
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from middleware.core.protocol import RELEASE_REQUEST


def read_lan_config():
    root = os.environ.get("LOCALAPPDATA")
    if not root:
        return None
    path = Path(root) / "HC-Teleop" / "lan.json"
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
        return {key: str(ipaddress.IPv4Address(data[key])) for key in ("robot", "headset")} | {"ssh_user": data.get("ssh_user")}
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("工位局域网配置无效") from exc


class VideoEndpoint(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False


class HeadsetRequest(BaseHTTPRequestHandler):
    timeout = 5

    def log_message(self, *args):
        pass

    def answer(self, code, body):
        self.send_response_only(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)

    def forward(self):
        relay = self.server.relay
        client = None
        if hasattr(relay, "client_lease"):
            peer, local = self.client_address[0], self.connection.getsockname()[0]
            lease = relay.client_lease(peer, local)
            if lease is None:
                return self.answer(403, b'{}')
            client = (peer, local, lease)
        elif self.client_address[0] != relay.headset:
            return self.answer(403, b'{}')
        status = self.command == "GET" and self.path == "/api/status"
        camera = self.command == "GET" and self.path == "/api/camera/status"
        offer = self.command == "POST" and re.fullmatch(r"/offer(?:/[\w-]{1,64})?", self.path)
        report = self.command == "POST" and re.fullmatch(r"/api/webrtc/receiver/[\w-]{1,64}", self.path)
        if not (status or camera or offer or report):
            return self.answer(404, b'{}')
        try:
            lengths = self.headers.get_all("Content-Length", [])
            if self.headers.get("Transfer-Encoding") or self.headers.get("Expect") or len(lengths) > 1:
                return self.answer(400, b'{}')
            length = int(lengths[0]) if lengths else 0
            if length < 0 or length > (16384 if report else 131072) or bool(length) != bool(offer or report):
                return self.answer(400, b'{}')
            if status:
                # Use the robot gateway as authority. Translate its workstation
                # address into the PICO owner that this workstation represents.
                info = relay.headset_status(lease=lease) if client else relay.headset_status()
                return self.answer(200, json.dumps(info).encode())
            body = self.rfile.read(length) if length else None
            if length and len(body) != length:
                return self.answer(400, b'{}')
            options = {"client": client} if client else {}
            code, data = relay.request(self.command, self.path, body, **options)
            self.answer(code, data)
        except (OSError, ValueError, http.client.HTTPException):
            self.answer(503, b'{"error":"robot gateway unavailable"}')

    do_GET = forward
    do_POST = forward


class LanRelay:
    def __init__(self, cfg):
        self.robot = str(ipaddress.IPv4Address(cfg["robot"]))
        self.headset = str(ipaddress.IPv4Address(cfg["headset"]))
        self.user = cfg.get("ssh_user")
        if self.user and (not isinstance(self.user, str) or not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_-]{0,31}", self.user)):
            raise ValueError("机器人 SSH 用户名无效")
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.udp.connect((self.robot, 5005))
            self.local_ip = self.udp.getsockname()[0]
            if self.local_ip in (self.robot, self.headset) or self.robot == self.headset:
                raise ValueError("工位、机器人和头显须使用不同的局域网地址")
            self.udp.setblocking(False)
        except BaseException:
            self.udp.close()
            raise
        self.host, self.port = self.robot, 7876
        self.receiver = self.server = self.monitor = self.http_thread = self.tunnel = None
        self.closed = threading.Event()
        self.sent = 0
        self.has_lease = False
        self.gateway = None
        self.gateway_at = 0.0
        self.problem = ""

    def start(self, receiver):
        self.receiver = receiver
        self.server = VideoEndpoint((self.local_ip, 7876), HeadsetRequest)
        self.server.relay = self
        if self.user:
            self.host = "127.0.0.1"
            with socket.socket() as probe:
                probe.bind((self.host, 0))
                self.port = probe.getsockname()[1]
        self.http_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.monitor = threading.Thread(target=self._monitor, daemon=True)
        self.http_thread.start()
        self.monitor.start()

    def forward(self, packet):
        try:
            self.udp.send(packet)
            self.sent += 1
            self.has_lease = True
        except OSError:
            self.problem = "无法转发手柄数据"

    def release(self):
        if self.has_lease:
            try:
                self.udp.send(RELEASE_REQUEST)
            except OSError:
                pass
            self.has_lease = False

    def request(self, method, path, data=None):
        conn = http.client.HTTPConnection(self.host, self.port, timeout=12 if data else 2)
        try:
            conn.request(method, path, data, {"Content-Type": "application/json"} if data else {})
            res = conn.getresponse()
            body = res.read(2 * 1024 * 1024 + 1)
            if len(body) > 2 * 1024 * 1024:
                raise ValueError("robot reply too large")
            return res.status, body
        finally:
            conn.close()

    def _monitor(self):
        while not self.closed.is_set():
            try:
                if self.user and (self.tunnel is None or self.tunnel.poll() is not None):
                    ssh = Path(os.environ["SystemRoot"]) / "System32/OpenSSH/ssh.exe"
                    self.tunnel = subprocess.Popen(
                        [str(ssh), "-F", "none", "-N", "-T", "-o", "BatchMode=yes",
                         "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=5",
                         "-o", "ExitOnForwardFailure=yes", "-o", "ServerAliveInterval=10",
                         "-o", "ServerAliveCountMax=2", "-L",
                         f"127.0.0.1:{self.port}:127.0.0.1:7876", f"{self.user}@{self.robot}"],
                        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
                code, body = self.request("GET", "/api/status")
                if code != 200:
                    raise ValueError("status unavailable")
                vr = json.loads(body)["vr"]
                if not isinstance(vr.get("processed"), int):
                    raise ValueError("missing hc-teleop gateway metrics")
                self.gateway = {k:vr.get(k) for k in ("state","active_peer","is_locked","received","processed","timeout","sample_stale")}
                self.gateway_at = time.monotonic()
                self.problem = ""
            except (OSError, ValueError, TypeError, KeyError, http.client.HTTPException):
                self.problem = "等待机器人 hc-teleop"
            self.closed.wait(1.0)

    def headset_status(self):
        remote = self.gateway
        if remote is None or time.monotonic() - self.gateway_at > 3:
            raise ValueError("robot status unavailable")
        state = self.receiver.input_status()
        vr = state["vr"]
        owner = remote.get("active_peer")
        if owner == self.local_ip and vr["fresh"] and not remote.get("timeout") and not remote.get("sample_stale"):
            vr["is_locked"] = bool(remote.get("is_locked"))
        else:
            vr["active_peer"] = owner if owner != self.local_ip else None
            vr["is_locked"] = bool(owner and owner != self.local_ip)
        return state

    def summary(self):
        if self.gateway is None or time.monotonic() - self.gateway_at > 3:
            return self.problem or "正在连接机器人"
        vr = self.gateway
        return f"{self.robot}  工位已发 {self.sent}，机器人已处理 {vr['processed']}"

    def close(self):
        self.closed.set()
        if self.server:
            if self.http_thread and self.http_thread.is_alive():
                self.server.shutdown()
            self.server.server_close()
        if self.monitor:
            self.monitor.join(timeout=3)
        if self.tunnel and self.tunnel.poll() is None:
            self.tunnel.terminate()
            self.tunnel.wait(timeout=3)
        self.release()
        self.udp.close()
