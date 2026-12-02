"""Run the native pose gateway and read back /vrdata in a local observation domain."""

import asyncio
from collections import Counter
import json
import logging
import os
import socket
import threading

from middleware.core.protocol import RELEASE_REQUEST
from middleware.core.media.vr_gateway import VrGateway
from .sink import Observe, native_packet

LOG = logging.getLogger("platform-device")


def count_pose(counts, pose):
    counts["frames"] += 1
    for side in ("left", "right"):
        counts[side] += int(pose["tracking"][side])
        inputs = pose["inputs"][side]
        counts[side + "_pressed"] += int(bool(inputs["pressed_mask"] & 8))
        counts[side + "_released"] += int(bool(inputs["released_mask"] & 8))
        counts[side + "_trigger"] = inputs["trigger"]


class GatewayObservation(Observe):
    profiles = ("hc-pico-v2",)

    def __init__(self, domain, watchdog_ms):
        if (type(domain) is not int or not 200 <= domain <= 232
                or str(domain) == os.environ.get("HC_HARDWARE_DOMAIN_ID")):
            raise ValueError("observation requires an isolated ROS domain (200-232)")
        self.domain = domain
        self.watchdog_ms = watchdog_ms
        self.context = self.node = self.executor = self.spin = None
        self.socket = self.gateway = None
        self.sequence = 0
        self.lock = threading.Lock()
        self.counts = {"gateway": Counter(), "vrdata": Counter()}
        self.stops = 0

    def count(self, stage, pose):
        with self.lock:
            counts = self.counts[stage]
            count_pose(counts, pose)

    async def open(self):
        # This node has no hardware interfaces. DDS stays on loopback in a
        # dedicated domain even if the shell previously ran the hardware stack.
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self.context = Context()
        try:
            self.context.init(args=[], domain_id=self.domain)
            self.node = rclpy.create_node(
                "hc_platform_observation", context=self.context, use_global_arguments=False,
                enable_rosout=False, start_parameter_services=False,
            )
            pub = self.node.create_publisher(String, "/vrdata", 32)
            self.node.create_subscription(
                String, "/vrdata", lambda msg: self.count("vrdata", json.loads(msg.data)), 32
            )

            def publish(_packet, pose):
                pub.publish(String(data=json.dumps(pose, separators=(",", ":"))))
                self.count("gateway", pose)

            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self.spin = threading.Thread(target=self.executor.spin, name="vrdata-readback", daemon=True)
            self.spin.start()
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.bind(("127.0.0.2", 0))
            self.gateway = VrGateway(
                dict(listen_host="127.0.0.1", pose_port=0, discovery_port=0,
                     pose_timeout_ms=self.watchdog_ms, exclusive_mode=True),
                publish, lambda *_: None, lambda reason: LOG.info("observation gateway: %s", reason),
            )
            self.gateway.start()
            for _ in range(100):
                status = self.gateway.status()
                if status["state"] == "running" and pub.get_subscription_count():
                    self.address = ("127.0.0.1", status["pose_port"])
                    LOG.info("observing /vrdata on localhost ROS domain %d", self.domain)
                    return
                if status["state"] == "error":
                    raise RuntimeError(status["error"])
                await asyncio.sleep(0.03)
            raise RuntimeError("observation gateway or /vrdata subscription did not start")
        except BaseException:
            await self.close()
            raise

    def ready(self):
        return self.gateway is not None and self.gateway.status()["state"] == "running"

    def send(self, packet):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        self.socket.sendto(native_packet(packet, self.sequence), self.address)

    def stop(self):
        self.stops += 1
        self.socket.sendto(RELEASE_REQUEST, self.address)

    def observation_metrics(self):
        state = self.gateway.status()
        with self.lock:
            return dict(scope="process_lifetime", domain=self.domain, gateway_received=state["received"],
                        gateway_processed=state["processed"], gateway_timeout=state["timeout"],
                        disables=self.stops, **{k: dict(v) for k, v in self.counts.items()})

    async def close(self):
        if self.gateway:
            self.gateway.stop()
        if self.socket:
            self.socket.close()
        if self.executor:
            self.executor.shutdown()
        if self.spin and self.spin.is_alive():
            self.spin.join()
        if self.node:
            self.node.destroy_node()
        if self.context and self.context.ok():
            self.context.shutdown()
