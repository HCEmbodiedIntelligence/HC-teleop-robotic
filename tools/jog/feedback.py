"""Per-axis feedback timestamps and robot clock conversion."""
from __future__ import annotations

import math
import time


class RobotClockAnchor:
    """跨机时钟锚定器：根据机器人侧消息时间戳对齐下发指令的 header.stamp，消除主机间 NTP 偏差。"""

    def __init__(self) -> None:
        self._robot_stamp_ns: int | None = None
        self._local_mono_ns: int = 0
        self._last_emitted_ns: int = 0

    def observe_robot_stamp(self, stamp_ns: int, local_mono_ns: int | None = None) -> None:
        if stamp_ns <= 0:
            return
        mono = time.monotonic_ns() if local_mono_ns is None else int(local_mono_ns)
        # 始终记录最新采样锚点（忽略乱序旧包）
        if self._robot_stamp_ns is None or stamp_ns > self._robot_stamp_ns:
            self._robot_stamp_ns = int(stamp_ns)
            self._local_mono_ns = mono

    def next_command_stamp_ns(
        self, fallback_ros_now_ns: int, local_mono_ns: int | None = None
    ) -> int:
        mono = time.monotonic_ns() if local_mono_ns is None else int(local_mono_ns)
        if self._robot_stamp_ns is not None:
            elapsed = max(0, mono - self._local_mono_ns)
            candidate = self._robot_stamp_ns + elapsed
        else:
            candidate = int(fallback_ros_now_ns)
        if candidate <= self._last_emitted_ns:
            candidate = self._last_emitted_ns + 1_000
        self._last_emitted_ns = candidate
        return candidate


class JointFeedback:
    """Keep arrival time and robot stamp per axis, across DDS and WebSocket."""

    def __init__(self, names, timeout: float):
        self.names = frozenset(names)
        self.timeout = timeout
        self.values: dict[str, float] = {}
        self.received: dict[str, float] = {}
        self.stamps: dict[str, int] = {}

    def ingest(self, positions, now: float, stamp_ns: int = 0) -> bool:
        if not math.isfinite(now) or stamp_ns < 0:
            return False
        updated = False
        for name, value in positions.items():
            if name not in self.names or now < self.received.get(name, -math.inf):
                continue
            if name in self.stamps and stamp_ns <= self.stamps[name]:
                continue
            if stamp_ns:
                self.stamps[name] = stamp_ns
            if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
                self.received.pop(name, None)
                continue
            self.values[name] = float(value)
            self.received[name] = now
            updated = True
        return updated

    def fresh(self, order, now: float) -> bool:
        return bool(order) and all(
            0.0 <= now - self.received.get(name, -math.inf) <= self.timeout for name in order
        )
