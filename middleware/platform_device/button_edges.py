"""Fresh right-controller edges carried by an authenticated ordered operator channel."""
import math
import time


class ButtonEdges:
    def __init__(self):
        self.sequences = {}
        self.held = {}
        self.stamps = {}
        self.started = time.monotonic()

    def accept(self, message, clock, limit_ms, now):
        key = message["button"]
        edge = message["edge"]
        seq, stamp = message["seq"], message["time_ms"]
        if key not in ("A", "B") or edge not in ("up", "down"):
            raise ValueError("Unknown button edge")
        if (type(seq) is not int or not 0 <= seq <= 2**53 - 1 or type(stamp) not in (float, int)
                or not math.isfinite(stamp) or stamp < 0):
            raise ValueError("Invalid button sample")
        interval = clock.interval(stamp, now)
        if interval is None:
            raise ValueError("Input clock proof unavailable")
        lower, upper = interval
        deadline = lower + limit_ms / 1000
        if lower > upper or lower > now or lower < self.started or now >= deadline:
            raise ValueError("Button sample expired or predates connection")
        if seq <= self.sequences.get(key, -1) or stamp <= self.stamps.get(key, -1):
            raise ValueError("Duplicate or reordered button sample")
        self.sequences[key], self.stamps[key] = seq, stamp
        old = self.held.get(key)
        self.held[key] = edge == "down"
        if edge == "up":
            return None
        if old is not False or (key == "A" and self.held.get("B") is not False):
            raise ValueError("Fresh release required before press")
        return deadline
