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

@pytest.mark.parametrize("previous_fresh", [False, True])
def test_late_samples_do_not_feed_watchdog_or_restart_peer(previous_fresh):
    asyncio.run(check_late_samples(previous_fresh))


async def check_late_samples(previous_fresh):
    sid = str(uuid4())
    sink = BenchSink()
    peer = Peer(sid, [], CameraPattern, sink, {"max_lag_ms": 100, "watchdog_ms": 180})
    peer.window, clock = window()
    peer.profile = "hc-pico-v2"
    peer.timing = "bounded-v1"
    epoch = peer.enable_id = str(uuid4())
    peer.track.last = time.monotonic()

    async def motion(seq, received_time, stamp):
        clock[0] = received_time
        peer.receive(json.dumps(dict(frame(sid, seq, stamp), enable_id=epoch)))
        await asyncio.sleep(0)

    try:
        if previous_fresh:
            await motion(1, 10.06, 1140)
            await motion(2, 10.08, 1160)
            assert peer.window.accepted == sink.packets == 2
            await motion(3, 10.178, 1170)  # Upper age bound is 108 ms.
            assert peer.window.enabled and peer.invalid == 0
            assert peer.window.accepted == sink.packets == 2
            assert peer.window.last == 10.08 and peer.window.prev_seq == 2
            assert 108 < peer.window.last_age_upper_ms < 109
            await motion(4, 10.19, 1270)
            assert peer.window.accepted == sink.packets == 3
            assert peer.window.last == 10.19 and peer.window.prev_seq == 4

        previous = sink.packets
        last = peer.window.last
        for seq, delay in enumerate((.142, .160, .177), start=5):
            # Increasing sequence and capture times, consistently 130 ms old.
            stale_stamp = 1000 + 1000 * (last + delay - .130 - 9.9)
            await motion(seq, last + delay, stale_stamp)
            assert peer.window.enabled
            assert peer.window.last == last and sink.packets == previous

        assert peer.window.expired >= 3
        clock[0] = last + .181
        assert peer.window.expire()
        # A genuinely fresh packet delivered after the deadline cannot restart input,
        # even if the periodic watchdog callback has not run yet.
        fresh_stamp = 1000 + 1000 * (clock[0] - .020 - 9.9)
        await motion(8, clock[0], fresh_stamp)
        assert not peer.window.enabled and peer.enable_id is None
        reason = "input stream watchdog" if previous_fresh else "first input watchdog"
        assert peer.last_stop["reason"] == reason
        await motion(9, clock[0] + .010, fresh_stamp + 10)
        assert sink.packets == previous and not peer.window.enabled
    finally:
        await peer.close()
