"""Read the original gateway's ROS output while sending only through its private launcher."""
import asyncio
from collections import Counter
import json
import os
from pathlib import Path
import socket
import stat
import struct
import threading
import time

from .observation import count_pose
from .sink import Observe, native_packet


class OriginalGatewaySink(Observe):
    profiles = ("hc-pico-v2",)

    def __init__(self, path):
        self.path = Path(path)
        self.sock = self.reader = self.context = self.node = self.executor = self.spin = None
        self.state = {}
        self.baseline = None
        self.checked = float("-inf")
        self.sequence = int(time.monotonic() * 1000) & 0xffffffff
        self.lock = threading.Lock()
        self.counts = Counter()
        self.stops = 0

    async def open(self):
        directory, endpoint = self.path.parent.lstat(), self.path.lstat()
        if (not self.path.is_absolute() or self.path.resolve() != self.path
                or not stat.S_ISDIR(directory.st_mode) or not stat.S_ISSOCK(endpoint.st_mode)
                or any(s.st_uid != os.getuid() or s.st_mode & 0o077 for s in (directory, endpoint))):
            raise ValueError("expected a private observe-realman socket")
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        try:
            self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            self.sock.setblocking(False)
            await asyncio.get_running_loop().sock_connect(self.sock, str(self.path))
            _, uid, _ = struct.unpack("3i", self.sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
            if uid != os.getuid():
                raise ValueError("observation launcher user mismatch")
            self.context = Context()
            self.context.init(args=[], domain_id=108)
            self.node = Node("hc_original_gateway_readback", context=self.context,
                             use_global_arguments=False, enable_rosout=False, start_parameter_services=False)
            self.node.create_subscription(String, "/vrdata", self.read_pose, qos_profile_sensor_data)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self.spin = threading.Thread(target=self.executor.spin, daemon=True)
            self.spin.start()
            self.reader = asyncio.create_task(self.read_status())
        except BaseException:
            await self.close()
            raise

    def read_pose(self, msg):
        with self.lock:
            count_pose(self.counts, json.loads(msg.data))

    async def read_status(self):
        try:
            while True:
                packet = await asyncio.get_running_loop().sock_recv(self.sock, 8192)
                if not packet:
                    return
                self.state = json.loads(packet)
                if self.baseline is None and self.state.get("ready"):
                    self.baseline = {k: self.state[k] for k in ("gateway_received", "gateway_processed")}
                self.checked = time.monotonic()
        except (OSError, ValueError):
            pass
        finally:
            self.checked = float("-inf")

    def ready(self):
        return self.state.get("ready") is True and time.monotonic() - self.checked < 0.3

    def send(self, packet):
        if not self.ready():
            raise RuntimeError("original gateway observation unavailable")
        self.sequence = (self.sequence + 1) & 0xffffffff
        self.sock.send(native_packet(packet, self.sequence))

    def stop(self):
        self.stops += 1
        try:
            self.sock.send(b"STOP")
        except OSError:
            pass

    def observation_metrics(self):
        with self.lock:
            delta = {k: self.state[k] - value for k, value in (self.baseline or {}).items()
                     if k in self.state}
            return dict(self.state, since_attach=delta, source="original_middleware", ready=self.ready(),
                        vrdata=dict(self.counts), disables=self.stops)

    async def close(self):
        if self.reader:
            self.reader.cancel()
            await asyncio.gather(self.reader, return_exceptions=True)
        if self.sock:
            self.sock.close()
        if self.executor:
            self.executor.shutdown()
        if self.spin:
            self.spin.join()
        if self.node:
            self.node.destroy_node()
        if self.context and self.context.ok():
            self.context.shutdown()
