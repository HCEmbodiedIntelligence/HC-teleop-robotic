"""Regression tests for Batch 2 control refactoring, executor probe, and VR gateway hardening."""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from middleware.core import hand_protocol, protocol
from middleware.core.control.control_process import CoreProcessClient
from middleware.core.control.control_proxies import IsolatedRosBridge
from middleware.core.control.control_worker import ControlWorkerHost
from middleware.core.media.vr_gateway import _MAX_PEER_PACKET_INFO, VrGateway


def test_n5_hand_protocol_split_and_backward_reexports():
    for symbol in (
        "HAND_MAGIC",
        "HAND_PACKET_SIZE",
        "HAND_JOINT_COUNT",
        "HandJoint",
        "HandPacket",
        "HandFrameAssembler",
        "decode_hand_packet",
        "compact_hand_dict",
        "encode_vrhand_payload",
    ):
        assert getattr(hand_protocol, symbol) is getattr(protocol, symbol)

    import subprocess
    import sys

    for first_mod in ("middleware.core.hand_protocol", "middleware.core.protocol"):
        proc = subprocess.run(
            [sys.executable, "-c", f"import {first_mod}; import middleware.core.protocol, middleware.core.hand_protocol"],
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert proc.returncode == 0, proc.stderr


def test_r5_and_n4_vr_gateway_lock_order_and_bounded_peer_cache():
    gateway = VrGateway(
        {"enabled": True, "exclusive_mode": True, "lease_timeout_s": 2.0, "pose_timeout_ms": 200},
        lambda *_a: None,
        lambda *_a: None,
        lambda *_a: None,
    )

    lease_held_during_print: list[bool] = []
    lease_held_during_status: list[bool] = []
    orig_set_status = gateway._set_status

    def spy_set_status(**changes):
        lease_held_during_status.append(gateway._lease_lock._is_owned())
        return orig_set_status(**changes)

    def spy_print(*_args, **_kwargs):
        lease_held_during_print.append(gateway._lease_lock._is_owned())

    with patch.object(gateway, "_set_status", side_effect=spy_set_status), patch(
        "builtins.print", side_effect=spy_print
    ):
        assert gateway._authorize_peer(("192.168.1.10", 5000), 10.0, acquire_new=True) is True
    assert lease_held_during_print == [False]
    assert lease_held_during_status == [False]

    # _peer_packet_info local cache skips repeated _lock acquisitions and caps at 64 entries.
    local_cache: dict[str, bytes] = {}
    class _CountingLock:
        def __init__(self, inner):
            self._inner = inner
            self.entries = 0

        def __enter__(self):
            self.entries += 1
            return self._inner.__enter__()

        def __exit__(self, *args):
            return self._inner.__exit__(*args)

    counting_lock = _CountingLock(gateway._lock)
    with patch.object(gateway, "_lock", counting_lock):
        gateway._cache_peer_packet_info("10.0.0.1", b"info-1", local_cache)
        gateway._cache_peer_packet_info("10.0.0.1", b"info-1", local_cache)
        gateway._cache_peer_packet_info("10.0.0.1", b"info-1", local_cache)
    assert counting_lock.entries == 1

    for idx in range(_MAX_PEER_PACKET_INFO + 10):
        gateway._cache_peer_packet_info(f"10.0.1.{idx}", f"pkt-{idx}".encode("ascii"), local_cache)
    assert len(gateway._peer_packet_info) == _MAX_PEER_PACKET_INFO
    assert "10.0.0.1" not in gateway._peer_packet_info
    assert f"10.0.1.{_MAX_PEER_PACKET_INFO + 9}" in gateway._peer_packet_info


def test_p1_5_control_worker_uses_explicit_revoke_hook_without_monkey_patch():
    from middleware.core.control.ros_bridge import RosBridge

    hook_calls: list[bool] = []
    with patch("middleware.core.control.ros_bridge.RosBridge", wraps=RosBridge):
        bridge = RosBridge({"intervention": {"automatic_recording": False}}, lambda *_a: None)
    original_method = bridge._revoke_locked

    class _DummyParent:
        def __init__(self, _pid):
            self.parent = None

        def is_alive(self):
            return True

    host = ControlWorkerHost(
        {"intervention": {"automatic_recording": False}},
        {
            "parent_pid": 1,
            "parent_generation": SimpleNamespace(get_lock=lambda: _NoopLock(), value=0),
            "core_epoch": SimpleNamespace(get_lock=lambda: _NoopLock(), value=-1),
            "observer_ros_enabled": False,
            "capture_ready": SimpleNamespace(value=False),
            "capture_ready_at": SimpleNamespace(value=0.0),
            "failure_stop": SimpleNamespace(is_set=lambda: False),
            "boot": "b1",
        },
        None,
        bridge_factory=lambda _cfg, _emit: bridge,
        parent_liveness_cls=_DummyParent,
    )
    assert bridge._revoke_locked.__func__ is original_method.__func__
    assert host._original_revoke is None
    bridge.add_revoke_hook(lambda keep: hook_calls.append(keep))
    host._vr_release_fence = ("b1", 0, 1)
    with bridge._lock:
        bridge._revoke_locked(keep_replay=True)
    assert host._vr_release_fence is None
    assert host.channels["core_epoch"].value == bridge._output_epoch
    assert hook_calls == [True]


class _NoopLock:
    def __enter__(self):
        return self

    def __exit__(self, *_args):
        return False


def test_p1_5_isolated_bridge_forward_ops_and_fence_retry():
    calls: list[tuple] = []

    class _FakeClient:
        def __init__(self):
            self._failure = ""
            self.config = {}
            self.hooks = {}

        def snapshot(self):
            return {"control_ready": True}

        def revoke_intent(self):
            return 7

        def call(self, op, *args, **kwargs):
            calls.append((op, args, kwargs))
            return ("ok", op)

    proxy = IsolatedRosBridge.__new__(IsolatedRosBridge)
    proxy._client = _FakeClient()
    assert proxy.replay_alignment_status() == ("ok", "replay_alignment_status")
    assert proxy.begin_replay() == ("ok", "begin_replay")
    assert proxy.request_manual_home() == ("ok", "request_manual_home")
    assert proxy.end_replay(False) == ("ok", "end_replay")
    assert calls[-1][2]["negative_generation"] == 7
    assert calls[-1][2]["urgent"] is True
    with pytest.raises(AttributeError):
        getattr(proxy, "nonexistent_method_xyz")()

    # Transient lock contention (2 timeouts, 3rd succeeds) must NOT trip _failed()
    client = CoreProcessClient({}, fallback_stop=lambda _r: (_ for _ in ()).throw(AssertionError("unexpected stop")))
    shared_pg = client.channels["parent_generation"]
    real_pg_lock = shared_pg.get_lock()
    attempts = 0

    class _ContendedLock:
        def acquire(self, timeout=None):
            nonlocal attempts
            attempts += 1
            if attempts < 3:
                return False
            return real_pg_lock.acquire(timeout=timeout)

        def release(self):
            real_pg_lock.release()

    with patch.object(shared_pg, "get_lock", return_value=_ContendedLock()), patch(
        "middleware.core.control.control_process.time.sleep"
    ):
        fence = client.authorization_fence()
    assert attempts == 3
    assert fence == (client.boot, 0, -1)
    assert client._failure == ""

    from middleware.core.control import ownership_ros_wire
    assert not hasattr(ownership_ros_wire, "copy")
    assert hasattr(ownership_ros_wire, "OwnershipRosWiring")


def test_r2_cached_wait_set_executor_capability_probe_and_fallback():
    rclpy = pytest.importorskip("rclpy")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile
    from std_msgs.msg import String
    from middleware.core.control import ros_executor

    context = Context()
    rclpy.init(args=[], context=context, domain_id=118)
    node = rclpy.create_node(
        "probe_fallback_node",
        context=context,
        enable_rosout=False,
        start_parameter_services=False,
    )
    try:
        # Direct probe checks for missing private executor attributes & missing _rclpy.WaitSet
        assert "missing executor._context" in (
            ros_executor.probe_cached_wait_set_capabilities(SimpleNamespace()) or ""
        )
        with patch.object(ros_executor._rclpy, "WaitSet", None):
            assert ros_executor.probe_cached_wait_set_capabilities(SimpleNamespace()) == "missing _rclpy.WaitSet"

        # Simulate rclpy version drift removing private _ready_tasks/_tasks attributes
        with patch.object(
            ros_executor,
            "probe_cached_wait_set_capabilities",
            return_value="missing executor._ready_tasks",
        ), pytest.warns(RuntimeWarning, match="falling back to standard SingleThreadedExecutor"):
            executor = ros_executor.create_single_threaded_executor(
                SingleThreadedExecutor, context=context
            )

        assert isinstance(executor, ros_executor.CachedWaitSetExecutor)
        assert executor._cached_wait_set_supported is False
        assert executor._fallback_reason == "missing executor._ready_tasks"

        received: list[str] = []
        pub = node.create_publisher(String, "/test/r2/fallback", QoSProfile(depth=10))
        sub = node.create_subscription(
            String, "/test/r2/fallback", lambda m: received.append(m.data), QoSProfile(depth=10)
        )
        executor.add_node(node)
        pub.publish(String(data="fallback-ok"))
        for _ in range(25):
            executor.spin_once(timeout_sec=0.02)
            if received:
                break
        assert received == ["fallback-ok"]
        assert executor._cached_wait_set is None
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)
        executor.shutdown(timeout_sec=1.0)
    finally:
        node.destroy_node()
        context.try_shutdown()
