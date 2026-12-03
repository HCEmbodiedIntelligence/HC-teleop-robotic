"""Check feedback-based ordinary VR commands at the unified Motion output boundary."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("humanoid_motion_interfaces.action")

from rclpy.time import Time
from sensor_msgs.msg import JointState

from adapters.core.teleop_state import MeasuredHoldCadence
from adapters.nodes.motion_teleop_bridge import MotionCache
from adapters.nodes.unified_motion_teleop import UnifiedMotionTeleopBridge
from middleware.core.robot.robot_api import RobotApiProfile


@pytest.fixture(params=["HC_REALMAN", "x1", "openarmx"])
def router(request):
    profile = Path(__file__).resolve().parents[1] / "adapters/robots" / request.param
    api = RobotApiProfile(profile)
    groups = {s: api.groups[s + "_arm"] for s in ("right", "left")}
    cache = MotionCache(groups)
    cache.hardware, cache.hardware_time = True, 10.
    cache.update_status({
        "enabled": True, "control_source": "vr", "source_feedback_pending": False,
        "feedback_fresh": True, "stop_reason": "", "collision_avoidance": {"blocked": False},
        "mode": "hold", "arms": {s: {"active": False} for s in groups},
    }, 10., 100.)
    bridge = SimpleNamespace(
        api=api, idle_holds=MeasuredHoldCadence(100.), cache=cache, sides=tuple(groups), intervention=False, home_batch=None,
        cutoff=99., permit="vr:test", permit_time=float("inf"),
        times=lambda: (10., 100.), stamp=UnifiedMotionTeleopBridge.stamp,
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=100)),
        vr_pub=Mock(), state_pub=Mock(),
    )
    bridge.flush_idle_arms = lambda now=None: UnifiedMotionTeleopBridge.flush_idle_arms(bridge, now)
    bridge.authorized = lambda: UnifiedMotionTeleopBridge.authorized(bridge)
    bridge.publish_idle_arms = lambda msg, now: UnifiedMotionTeleopBridge.publish_idle_arms(bridge, msg, now)
    return bridge


def measured(bridge, age_ns=0):
    names = list(bridge.api.joints)
    positions = [i * .012 for i in range(len(names))]
    msg = JointState(name=names, position=positions)
    msg.header.stamp = Time(nanoseconds=100_000_000_000 - age_ns).to_msg()
    return msg


def test_only_measured_arm_positions_reach_vr_output(router):
    msg = measured(router, age_ns=30_000_000)
    UnifiedMotionTeleopBridge.feedback(router, msg)
    router.vr_pub.publish.assert_called_once()
    target = router.vr_pub.publish.call_args.args[0]
    model = router.api.convert_message(target, to_model=True)
    arms = {n for names in router.cache.arm_names.values() for n in names}
    assert set(model.name) == arms
    assert dict(zip(model.name, model.position)) == pytest.approx({
        name: pos for name, pos in zip(msg.name, msg.position) if name in arms})
    assert target.header.stamp == msg.header.stamp
    UnifiedMotionTeleopBridge.feedback(router, msg)
    router.vr_pub.publish.assert_called_once()


def test_idle_hold_latches_against_sag_and_clears_on_stop(router):
    first = measured(router, age_ns=10_000_000)
    UnifiedMotionTeleopBridge.feedback(router, first)
    first_target = router.vr_pub.publish.call_args.args[0]
    first_model = router.api.convert_message(first_target, to_model=True)
    router.vr_pub.publish.reset_mock()

    router.times = lambda: (10.02, 100.02)
    sagged = measured(router, age_ns=0)
    sagged.position = [p - 0.08 for p in sagged.position]
    UnifiedMotionTeleopBridge.feedback(router, sagged)
    router.vr_pub.publish.assert_called_once()
    second_target = router.vr_pub.publish.call_args.args[0]
    second_model = router.api.convert_message(second_target, to_model=True)
    assert second_target.header.stamp == sagged.header.stamp
    assert list(second_model.position) == pytest.approx(list(first_model.position))

    router.idle_holds.clear_latched()
    router.vr_pub.publish.reset_mock()
    router.times = lambda: (10.04, 100.04)
    resumed = measured(router, age_ns=-5_000_000)
    resumed.position = [p + 0.12 for p in resumed.position]
    UnifiedMotionTeleopBridge.feedback(router, resumed)
    resumed_model = router.api.convert_message(router.vr_pub.publish.call_args.args[0], to_model=True)
    arms = {n for names in router.cache.arm_names.values() for n in names}
    assert dict(zip(resumed_model.name, resumed_model.position)) == pytest.approx({
        n: p for n, p in zip(resumed.name, resumed.position) if n in arms})


@pytest.mark.parametrize(("scope", "field", "value"), [
    ("bridge", "permit", "motion:test"), ("bridge", "permit_time", float("-inf")),
    ("bridge", "home_batch", {}), ("bridge", "cutoff", 100.),
    ("cache", "estopped", True), ("cache", "guard_until", 11.),
    ("cache", "hardware", False), ("cache", "hardware_time", 9.),
    ("cache", "status_time", 9.),
    ("status", "mode", "homing"), ("status", "control_source", "motion"),
    ("status", "enabled", False), ("status", "source_feedback_pending", True),
    ("status", "stop_reason", "stopped"), ("status", "feedback_fresh", False),
    ("status", "collision_avoidance", {"blocked": True}),
    ("status", "arms", {"left": {"active": True}, "right": {"active": False}}),
])
def test_control_and_safety_gates(router, scope, field, value):
    if scope == "status":
        router.cache.status[field] = value
    else:
        setattr(router if scope == "bridge" else router.cache, field, value)
    UnifiedMotionTeleopBridge.feedback(router, measured(router))
    router.vr_pub.publish.assert_not_called()


@pytest.mark.parametrize("owner", ["vr", "motion"])
def test_dagger_grant_never_generates_ordinary_hold(router, owner):
    from middleware.core.control.control_ownership import ControlToken
    router.intervention = True
    router.ownership_phase = "grant"
    router.ownership_key = ControlToken("controller", "session", 1, owner, "segment").key()
    UnifiedMotionTeleopBridge.feedback(router, measured(router))
    router.vr_pub.publish.assert_not_called()


def test_old_future_and_incomplete_arm_samples(router):
    for age in (30_000_001, -20_000_001):
        router.publish_idle_arms(measured(router, age_ns=age), 10.)
    msg = measured(router)
    index = msg.name.index(router.cache.arm_names["left"][0])
    del msg.name[index]
    del msg.position[index]
    UnifiedMotionTeleopBridge.feedback(router, msg)
    router.vr_pub.publish.assert_not_called()


def test_motion_burst_coalesces_and_flushes_only_newest(router):
    now_ns = 100_000_000_000
    clock = Mock()
    router.get_clock = lambda: clock
    for i in range(25):
        ns = now_ns + i * 1_000_000
        clock.now.return_value = Time(nanoseconds=ns)
        router.times = lambda: (10. + i / 1000., ns / 1e9)
        msg = measured(router)
        msg.header.stamp = clock.now().to_msg()
        UnifiedMotionTeleopBridge.feedback(router, msg)
    assert router.vr_pub.publish.call_count == 3
    router.times = lambda: (10.032, 100.032)
    clock.now.return_value = Time(nanoseconds=now_ns + 32_000_000)
    router.flush_idle_arms()
    assert router.vr_pub.publish.call_count == 4
    assert router.vr_pub.publish.call_args.args[0].header.stamp == msg.header.stamp
    router.flush_idle_arms()
    assert router.vr_pub.publish.call_count == 4


def test_expired_pending_feedback_discarded_after_executor_stall(router):
    msg = measured(router)
    UnifiedMotionTeleopBridge.feedback(router, msg)
    msg = measured(router, age_ns=-1_000_000)
    UnifiedMotionTeleopBridge.feedback(router, msg)
    assert router.idle_holds.pending is msg
    router.times = lambda: (10.1, 100.1)
    router.get_clock = lambda: SimpleNamespace(now=lambda: Time(nanoseconds=100_100_000_000))
    router.flush_idle_arms()
    router.vr_pub.publish.assert_called_once()
    assert router.idle_holds.pending is None
