"""Private input bridge for the camera-only original middleware launched by observe-realman."""
import json
import os
from pathlib import Path
import selectors
import socket
import struct
import time
from urllib.request import urlopen


class OriginalGateway:
    def __init__(self, work, gateway_proc, pose_port, server_program):
        self.work, self.process = work, gateway_proc
        self.pose_port, self.server_program = pose_port, str(server_program)
        self.owner = None
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.path = work / "observation.sock"
        self.sock.bind(str(self.path))
        os.chmod(self.path, 0o600)
        self.sock.listen(1)
        self.sock.setblocking(False)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.2", 0))
        self.client, self.last_sample = None, 0.0
        self.state, self.next_check = {}, 0.0
        self.io = selectors.DefaultSelector()
        self.io.register(self.sock, selectors.EVENT_READ)

    def alive(self):
        if self.owner is None or self.process.poll() is not None:
            return False
        try:
            return all(os.readlink(fd) == inode for fd, inode in self.owner)
        except OSError:
            return False

    def find_owner(self):
        # Accept only the loopback UDP socket held by our own middleware/server.py child.
        def sockets(proto, port):
            endpoint = f"0100007F:{port:04X}"
            return {"socket:[" + row.split()[9] + "]" for row in Path("/proc/net", proto).read_text().splitlines()[1:]
                    if row.split()[1] == endpoint and (proto == "udp" or row.split()[3] == "0A")}

        udp, http = sockets("udp", self.pose_port), sockets("tcp", 7876)
        if not udp or not http:
            return
        children = [self.process.pid]
        while children:
            pid = children.pop()
            proc = Path("/proc") / str(pid)
            try:
                args = (proc / "cmdline").read_bytes().split(b"\0")
                if os.fsencode(self.server_program) in args and os.fsencode(self.work / "config.yaml") in args:
                    descriptors = {os.readlink(fd): fd for fd in (proc / "fd").iterdir()}
                    udp_fd, tcp_fd = set(descriptors) & udp, set(descriptors) & http
                    if udp_fd and tcp_fd:
                        self.owner = [(descriptors[inode], inode) for inode in (udp_fd.pop(), tcp_fd.pop())]
                        return
                children.extend(map(int, (proc / f"task/{pid}/children").read_text().split()))
            except (FileNotFoundError, ProcessLookupError):
                continue

    def release(self):
        if self.last_sample and self.alive():
            from middleware.core.protocol import RELEASE_REQUEST
            self.udp.sendto(RELEASE_REQUEST, ("127.0.0.1", self.pose_port))
        self.last_sample = 0.0

    def disconnect(self):
        self.release()
        if self.client:
            self.io.unregister(self.client)
            self.client.close()
            self.client = None

    def status(self):
        if not self.alive():
            self.find_owner()
        if not self.alive():
            return {}
        with urlopen("http://127.0.0.1:7876/api/status", timeout=0.35) as response:
            s = json.load(response)
        vr, mux = s["vr"], s["ros"]["command_mux"]
        ready = (vr["state"] == "running" and vr["active_peer"] in (None, "127.0.0.2")
                 and s["runtime_profile"]["ros_domain_id"] == "108"
                 and s["control_runtime"]["state"] == "unmanaged"
                 and mux["hardware_ready"] is False and mux["output_enabled"] is False
                 and mux["forwarded"] == 0 and s["recording"].get("recording") is False
                 and self.alive())
        return dict(ready=ready, gateway_received=vr["received"], gateway_processed=vr["processed"],
                    gateway_timeout=vr["timeout"], forwarded=mux["forwarded"], domain=108)

    def run_once(self):
        now = time.monotonic()
        if now >= self.next_check:
            try:
                self.state = self.status()
            except (OSError, ValueError, KeyError, TypeError):
                self.state = {}
            self.next_check = now + 0.1
            if not self.state.get("ready") or now - self.last_sample >= 0.18:
                self.release()
            if self.client:
                try:
                    self.client.send(json.dumps(self.state).encode())
                except OSError:
                    self.disconnect()
        for key, _ in self.io.select(0.02):
            if key.fileobj is self.sock:
                client, _ = self.sock.accept()
                client.setblocking(False)
                _, uid, _ = struct.unpack("3i", client.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                if self.client or uid != os.getuid():
                    client.close()
                else:
                    self.client = client
                    self.io.register(client, selectors.EVENT_READ)
                continue
            try:
                data = self.client.recv(256)
                if not data:
                    self.disconnect()
                elif data == b"STOP":
                    self.release()
                elif self.state.get("ready") and self.alive():
                    from middleware.core.protocol import decode_pose_packet
                    pose = decode_pose_packet(data)
                    age = time.monotonic() - pose.vr_timestamp
                    if pose.protocol_version == 2 and 0 <= age < 0.1:
                        self.udp.sendto(data, ("127.0.0.1", self.pose_port))
                        self.last_sample = time.monotonic()
                    else:
                        self.release()
            except (OSError, ValueError):
                self.disconnect()

    def close(self):
        self.disconnect()
        self.io.close()
        self.sock.close()
        self.udp.close()
        self.path.unlink(missing_ok=True)
