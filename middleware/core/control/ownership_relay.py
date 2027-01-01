"""Latest-only, read-only ownership heartbeat from the control actor to ROS."""

from __future__ import annotations

import json
import threading
import time

OWNERSHIP_TOPIC = "/status/control/ownership"
# Two nominal 100 ms heartbeat periods. Leave transport and receiver headroom
# inside the 500 ms client lease. Never refresh the actor's original stamp.
MAX_RELAY_NS = 200_000_000


def is_ownership_topic(topic: str) -> bool:
    """A relative ROS name also resolves to this topic in the root namespace."""
    return "/" + str(topic).strip().lstrip("/") == OWNERSHIP_TOPIC


class OwnershipRelay:
    """The parent owns the ROS handle. Only the dedicated reader calls publish."""

    def __init__(self):
        self.lock = threading.Lock()
        self._endpoint = None

    def bind(self, publisher, message_type, clock_ns):
        with self.lock:
            self._endpoint = publisher, message_type, clock_ns

    def unbind(self):
        with self.lock:
            self._endpoint = None

    def publish(self, payload, enqueued_ns, current):
        stamp = payload.get("published_stamp_ns")
        if type(stamp) is not int or stamp <= 0:
            raise ValueError("missing ownership source stamp")
        if not current():
            return "superseded"
        encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        with self.lock:
            if self._endpoint is None:
                return "unavailable"
            endpoint = self._endpoint
        publisher, message_type, clock_ns = endpoint
        message = message_type(data=encoded)
        age = clock_ns() - stamp
        if not -50_000_000 <= age <= MAX_RELAY_NS or time.monotonic_ns() - enqueued_ns > MAX_RELAY_NS:
            return "stale"
        # Recheck after encoding. Never hold a lock over a DDS write, including
        # during shutdown. rclpy protects an in-flight publisher handle.
        if endpoint is not self._endpoint or not current():
            return "superseded"
        publisher.publish(message)
        return "published"
