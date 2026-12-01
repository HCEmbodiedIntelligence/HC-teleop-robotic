import asyncio
import json
import time
from unittest.mock import Mock
from uuid import uuid4

import pytest

from middleware.platform_device.__main__ import TestPattern as CameraPattern
from middleware.platform_device.bench import BenchSink, frame
from middleware.platform_device.input import ClockBounds, InputWindow
from middleware.platform_device.peer import Peer


def test_asymmetric_clock_bounds_and_expiration():
    bounds = ClockBounds()
    # The browser handles the first challenge near the end of its round trip
    # and the second near the beginning. Intersect intervals without RTT/2.
    assert bounds.record(10, 10.080, 1000)
    assert bounds.record(11.065, 11.140, 2000)
    low, high = bounds.interval(2100, 11.2)
    assert 11.164 < low < 11.166
    assert 11.179 < high < 11.181
    assert not bounds.record(12, 12.28, 3000)
    assert bounds.interval(3000, 16.2) is None


def test_clock_jump_invalidates_existing_proofs():
    bounds = ClockBounds()
    bounds.record(2, 2.040, 1000)
    with pytest.raises(ValueError, match="inconsistent input clock"):
        bounds.record(3, 3.040, 8020)
    assert bounds.interval(3100, 3.1) is None


def window():
    now = [10.0]
    w = InputWindow(100, 180, lambda: now[0])
    w.clock.record(9.9, 9.93, 1000)
    w.arm(bounded=True)
    return w, now


def test_first_frame_excluding_ack_transit_and_reordering():
    w, now = window()
    now[0] += 0.141
    # The first frame arrives 141ms after arming, but it was captured between
    # device times 10.075 and 10.106, so its full age bound is under 67ms.
    assert w.sample(frame("s", 1, 1175), "hc-pico-v2")
    assert 65 < w.age.report()["max"] < 67
    assert w.sample(frame("s", 1, 1175), "hc-pico-v2") is None
    assert w.sample(frame("s", 2, 1170), "hc-pico-v2") is None
    assert w.accepted == 1
    now[0] += .181
    with pytest.raises(TimeoutError, match="input stream watchdog"):
        w.sample(frame("s", 3, 1320), "hc-pico-v2")


@pytest.mark.parametrize("elapsed,stamp,reason", [
    (.140, 1105, "input latency exceeds budget"),
    (.070, 1400, "input clock ahead of receiver"),
    (.181, 1270, "first input watchdog"),
])
def test_unprovable_first_frame_never_reaches_sink(elapsed, stamp, reason):
    w, now = window()
    now[0] += elapsed
    with pytest.raises(TimeoutError, match=reason):
        w.sample(frame("s", 1, stamp), "hc-pico-v2")
    assert w.accepted == 0


def test_possible_pre_enable_capture_does_not_refresh_watchdog():
    w, now = window()
    now[0] += .055
    assert w.sample(frame("s", 1, 1095), "hc-pico-v2") is None
    assert w.last == w.start
    now[0] += .065
    assert w.sample(frame("s", 2, 1170), "hc-pico-v2")
    now[0] = 16
    w.arm(bounded=True)
    with pytest.raises(TimeoutError, match="input clock proof expired"):
        w.sample(frame("s", 3, 7050), "hc-pico-v2")


def test_challenge_generation_and_reconnect_filter_before_coalescing():
    asyncio.run(check_generations())


async def check_generations():
    sid, profile = str(uuid4()), "hc-pico-v2"
    sink = BenchSink()
    peer = Peer(sid, [], CameraPattern, sink, {"max_lag_ms": 100, "watchdog_ms": 180})
    peer.events = Mock(readyState="open")
    peer.motion = Mock(readyState="open")
    peer.track.last = time.monotonic()
    now = [time.monotonic()]
    peer.window.now = lambda: now[0]

    def command(kind, rid=None, **fields):
        msg = dict(type=kind, request_id=rid or str(uuid4()), session_id=sid,
                   version=1, input_profile=profile, **fields)
        peer.command(json.dumps(msg))

    def last_reply():
        return json.loads(peer.events.send.call_args.args[0])

    def motion(seq, stamp, generation, session=sid):
        peer.receive(json.dumps(dict(frame(session, seq, stamp), enable_id=generation)))

    try:
        command("hello", input_timing="bounded-v1")
        challenge = last_reply()
        assert challenge["type"] == "clock_probe"
        command("clock_reply", time_ms=1000)
        command("enable")
        assert last_reply()["reason"] == "input clock proof unavailable"
        command("clock_reply", challenge["request_id"], time_ms=1000)
        command("clock_reply", challenge["request_id"], time_ms=5000)
        assert len(peer.window.clock.points) == 1
        command("hello")
        assert last_reply()["input_timing"] == "bounded-v1"
        command("enable")
        first = last_reply()["enable_id"]
        command("disable")
        command("enable")
        second = last_reply()["enable_id"]
        assert first != second
        now[0] += .045
        motion(1, 1025, second)
        motion(50, 1030, first)
        motion(90, 1040, None)
        motion(99, 1042, second, str(uuid4()))
        await asyncio.sleep(0)
        assert peer.window.accepted == sink.packets == 1
        assert peer.window.last_values["seq"] == 1
        assert peer.wrong_generation == 2
        assert peer.wrong_session == 1
        motion(2, 1030, second)
        command("disable")
        await asyncio.sleep(0)
        assert sink.packets == 1
        assert peer.enable_id is None
    finally:
        await peer.close()
