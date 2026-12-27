"""Default warning handlers move; their native endpoints and QoS do not."""
import threading
import time
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
import middleware.core.control.qos_event_observer as module


class Group:
    def __init__(self):
        self.members = []
    def add_entity(self, entity):
        self.members.append(entity)


class Handler:
    def __init__(self, group, event_type, callback):
        self.callback_group, self.event_type, self.callback = group, event_type, callback


class Owner:
    def __init__(self, context):
        self.context = context
        self.waitables, self.publishers, self.subscriptions = [], [], []
        self.destroyed = False
    def get_name(self):
        return 'control'
    def add_waitable(self, item):
        self.waitables.append(item)
    def remove_waitable(self, item):
        self.waitables.remove(item)
    def destroy_node(self):
        # This mirrors Humble's endpoint destruction requirement.
        for endpoint in self.publishers+self.subscriptions:
            for handler in endpoint.event_handlers:
                self.waitables.remove(handler)
        self.destroyed = True


class Executor:
    def __init__(self, context):
        self.stopped = threading.Event()
        self.entered = threading.Event()
    def add_node(self, node):
        self.node = node
    def spin(self):
        self.entered.set()
        self.stopped.wait(3)
    def wait_for_ready_callbacks(self, **kwargs):
        self.entered.set()
        raise module.TimeoutException()
    def shutdown(self, timeout_sec):
        self.stopped.set()
        return True


@pytest.fixture
def fake(monkeypatch):
    context, group = object(), Group()
    owner = Owner(context)
    observer = Owner(context)
    factory = Mock(return_value=observer)
    monkeypatch.setattr(module, 'Node', factory)
    monkeypatch.setattr(module, 'QoSEventHandler', Handler)
    monkeypatch.setattr(module, 'ReentrantCallbackGroup', Group)
    monkeypatch.setattr(module, 'SingleThreadedExecutor', Executor)
    def _default_incompatible_qos_callback(event):
        return event
    _default_incompatible_qos_callback.__module__ = 'rclpy.qos_event'
    _default_incompatible_qos_callback.__qualname__ = (
        'PublisherEventCallbacks.create_event_handlers.<locals>._default_incompatible_qos_callback')
    custom = lambda event: event
    default = Handler(group, module.QoSPublisherEventType.RCL_PUBLISHER_OFFERED_INCOMPATIBLE_QOS,
                      _default_incompatible_qos_callback)
    explicit = Handler(group, module.QoSPublisherEventType.RCL_PUBLISHER_OFFERED_INCOMPATIBLE_QOS, custom)
    deadline = Handler(group, module.QoSPublisherEventType.RCL_PUBLISHER_OFFERED_DEADLINE_MISSED,
                       _default_incompatible_qos_callback)
    qos = object()
    endpoint = SimpleNamespace(event_handlers=[default, explicit, deadline], qos_profile=qos)
    owner.publishers = [endpoint]
    owner.waitables = endpoint.event_handlers.copy()+[object()]
    return SimpleNamespace(owner=owner, observer=observer, group=group, default=default,
                           explicit=explicit, deadline=deadline, endpoint=endpoint, qos=qos, factory=factory)


def test_only_default_incompatible_moves_and_close_restores_original_destruction_contract(fake):
    observer = module.QosEventObserver([fake.owner], enabled=True)
    callback = fake.default.callback
    assert observer.start()
    assert observer._executor.entered.wait(1)
    assert observer.status()['moved'] == 1
    assert fake.default not in fake.owner.waitables
    assert fake.default in fake.observer.waitables
    assert fake.default.callback_group is not fake.group
    assert fake.default.callback is callback
    assert fake.explicit in fake.owner.waitables and fake.explicit.callback_group is fake.group
    assert fake.deadline in fake.owner.waitables and fake.deadline.callback_group is fake.group
    assert fake.endpoint.qos_profile is fake.qos
    assert fake.endpoint.event_handlers == [fake.default, fake.explicit, fake.deadline]
    fake.default._executor_event = True  # selected just before diagnostic stop
    assert fake.factory.call_args.kwargs == dict(context=fake.owner.context, enable_rosout=False,
                                                 start_parameter_services=False)
    observer.close()
    observer.close()
    assert not observer.status()['thread_alive']
    assert observer.status()['moved'] == 0
    assert observer.status()['restored'] == 1
    assert fake.default in fake.owner.waitables and fake.default.callback_group is fake.group
    assert fake.default._executor_event is False
    fake.owner.destroy_node()
    assert fake.owner.destroyed


def test_environment_fallback_keeps_original_events(fake, monkeypatch):
    monkeypatch.setenv('HC_QOS_EVENT_OBSERVER', '0')
    observer = module.QosEventObserver([fake.owner])
    assert observer.start() is False
    assert observer.status()['enabled'] is False
    assert fake.default in fake.owner.waitables
    fake.factory.assert_not_called()
    observer.close()
    fake.owner.destroy_node()


def test_partial_migration_failure_restores_every_handler(fake, monkeypatch):
    monkeypatch.setattr(fake.observer, 'add_waitable', Mock(side_effect=RuntimeError('cannot attach')))
    observer = module.QosEventObserver([fake.owner], enabled=True)
    assert observer.start() is False
    assert 'cannot attach' in observer.status()['error']
    assert fake.default in fake.owner.waitables
    assert fake.default.callback_group is fake.group
    observer.close()
    fake.owner.destroy_node()


def test_diagnostic_executor_failure_restores_original_events(fake, monkeypatch):
    class FailedExecutor(Executor):
        def wait_for_ready_callbacks(self, **kwargs):
            raise RuntimeError('diagnostic executor failed')
    monkeypatch.setattr(module, 'SingleThreadedExecutor', FailedExecutor)
    observer = module.QosEventObserver([fake.owner], enabled=True)
    observer.start()
    observer._thread.join(1)
    assert not observer.status()['thread_alive']
    assert 'diagnostic executor failed' in observer.status()['error']
    assert fake.default in fake.owner.waitables and fake.default.callback_group is fake.group
    observer.close()
    fake.owner.destroy_node()


def test_different_contexts_fall_back_without_migration(fake):
    observer = module.QosEventObserver([fake.owner, Owner(object())], enabled=True)
    assert observer.start() is False
    assert fake.default in fake.owner.waitables
    assert 'share one ROS context' in observer.status()['error']
    fake.factory.assert_not_called()


def test_busy_diagnostic_thread_defers_endpoint_destruction_until_join(fake, monkeypatch):
    release = threading.Event()
    class BusyExecutor(Executor):
        def wait_for_ready_callbacks(self, **kwargs):
            self.entered.set()
            release.wait(5)
            raise module.TimeoutException()
    monkeypatch.setattr(module, 'SingleThreadedExecutor', BusyExecutor)
    observer = module.QosEventObserver([fake.owner], enabled=True)
    assert observer.start()
    assert observer._executor.entered.wait(1)
    try:
        with pytest.raises(RuntimeError, match='endpoint destruction deferred'):
            observer.close()
        assert fake.default not in fake.owner.waitables
        assert observer.status()['thread_alive']
    finally:
        release.set()
        observer._thread.join(1)
        observer.close()
    assert fake.default in fake.owner.waitables
    fake.owner.destroy_node()


def test_custom_callback_with_similar_name_does_not_move(fake):
    fake.explicit.callback.__qualname__ = 'custom.default_incompatible_qos_callback'
    observer = module.QosEventObserver([fake.owner], enabled=True)
    assert observer.start()
    observer.close()
    assert fake.explicit in fake.owner.waitables
    assert fake.explicit.callback_group is fake.group


def test_diagnostic_poll_drains_ready_batch_then_sleeps_instead_of_busy_spin(fake, monkeypatch):
    done = threading.Event()
    calls, executed = [], []
    for _ in range(2):
        handler = Handler(fake.group, fake.default.event_type, fake.default.callback)
        fake.endpoint.event_handlers.append(handler)
        fake.owner.waitables.append(handler)
    def task():
        executed.append(threading.get_ident())
        if len(executed) == 3:
            done.set()
    task.exception = lambda: None
    class ReadyExecutor(Executor):
        def __init__(self, context):
            super().__init__(context)
            self.tasks = deque([task]*3)
        def wait_for_ready_callbacks(self, **kwargs):
            calls.append(kwargs['timeout_sec'])
            if not self.tasks:
                raise module.TimeoutException()
            return self.tasks.popleft(), None, None
    monkeypatch.setattr(module, 'SingleThreadedExecutor', ReadyExecutor)
    observer = module.QosEventObserver([fake.owner], enabled=True)
    try:
        assert observer.start()
        assert done.wait(1)
        time.sleep(.02)
        assert calls == [0., 0., 0.]
        assert all(ident != threading.get_ident() for ident in executed)
    finally:
        observer.close()
    fake.owner.destroy_node()


def test_adapter_sends_base_zero_before_waiting_for_diagnostic_shutdown(monkeypatch):
    import adapters.core.arm_teleop_node as arm_module
    order = []
    node = arm_module.RobotArmTeleopNode.__new__(arm_module.RobotArmTeleopNode)
    def stop_base(message):
        assert list(message.data) == [0., 0., 0.]
        order.append('base zero')
    def blocked_close():
        order.append('diagnostic close')
        raise RuntimeError('endpoint destruction deferred')
    node.base_pub = SimpleNamespace(publish=stop_base)
    node._qos_event_observer = SimpleNamespace(close=blocked_close)
    destroy = Mock()
    monkeypatch.setattr(arm_module.Node, 'destroy_node', destroy)
    with pytest.raises(RuntimeError, match='deferred'):
        node.destroy_node()
    assert order == ['base zero', 'diagnostic close']
    destroy.assert_not_called()


def test_detach_endpoint_restores_waitables_before_destroy(fake):
    observer = module.QosEventObserver([fake.owner], enabled=True)
    assert observer.start()
    try:
        assert fake.default not in fake.owner.waitables
        assert observer.status()['moved'] == 1
        assert observer.detach_endpoint(fake.owner, fake.endpoint) == 1
        assert fake.default in fake.owner.waitables
        assert fake.default.callback_group is fake.group
        assert observer.status()['moved'] == 0
        # Calling detach_endpoint a second time is safely idempotent.
        assert observer.detach_endpoint(fake.owner, fake.endpoint) == 0
    finally:
        observer.close()


def test_real_cached_waitset_executor_destroy_subscription_after_iterator_reset():
    import os
    import rclpy
    from rclpy.context import Context
    from std_msgs.msg import String
    from middleware.core.control.ros_executor import CachedWaitSetExecutor, reset_executor_iterator
    from middleware.core.recording.ros_recording_executor import _reset_recording_executor_iterator

    domain_id = int(os.environ.get('ROS_DOMAIN_ID', '78'))
    ctx = Context()
    rclpy.init(args=[], context=ctx, domain_id=domain_id)
    node = rclpy.create_node('test_waitset_reset_node', context=ctx, enable_rosout=False, start_parameter_services=False)
    ex = CachedWaitSetExecutor(context=ctx)
    ex.add_node(node)
    received: list[str] = []
    try:
        pub1 = node.create_publisher(String, '/test/ws_reset_1', 10)
        pub2 = node.create_publisher(String, '/test/ws_reset_2', 10)
        sub1 = node.create_subscription(String, '/test/ws_reset_1', lambda m: received.append(m.data), 10)
        sub2 = node.create_subscription(String, '/test/ws_reset_2', lambda m: received.append(m.data), 10)
        ex.spin_once(timeout_sec=0.05)
        deadline = time.monotonic() + 2.0
        while ex._cb_iter is None and time.monotonic() < deadline:
            pub1.publish(String(data='m1'))
            pub2.publish(String(data='m2'))
            time.sleep(0.02)
            # Consuming 1 callback when 2 subscriptions are ready leaves _cb_iter suspended.
            ex.spin_once(timeout_sec=0.05)
        assert ex._cb_iter is not None, 'expected CachedWaitSetExecutor._cb_iter to be suspended with a pending ready entity'
        _reset_recording_executor_iterator(ex)
        reset_executor_iterator(ex)
        assert ex._cb_iter is None
        node.destroy_subscription(sub2)
        # Subsequent non-blocking poll must not raise InvalidHandle on destroyed sub2!
        ex.spin_once(timeout_sec=0.0)
        node.destroy_subscription(sub1)
        node.destroy_publisher(pub1)
        node.destroy_publisher(pub2)
    finally:
        ex.shutdown()
        node.destroy_node()
        if ctx.ok():
            ctx.shutdown()


def test_real_rclpy_degraded_qos_close_salvages_waitables_before_destroy_subscription():
    import os
    import rclpy
    from rclpy.context import Context
    from std_msgs.msg import String
    from middleware.core.recording.ros_recording_executor import (
        _salvage_node_waitables,
        _salvage_subscription_waitables,
    )

    domain_id = int(os.environ.get('ROS_DOMAIN_ID', '78'))
    ctx = Context()
    rclpy.init(args=[], context=ctx, domain_id=domain_id)
    node = rclpy.create_node(
        'test_rec_qos_salvage',
        context=ctx,
        enable_rosout=False,
        start_parameter_services=False,
    )
    try:
        sub = node.create_subscription(String, '/test/qos_salvage', lambda _m: None, 10)
        obs = module.QosEventObserver([node], enabled=True)
        assert obs.start() is True
        moved_handlers = [h for o, h, _g in obs._entries if o is node]
        assert len(moved_handlers) >= 1
        assert all(h not in tuple(node.waitables) for h in moved_handlers)

        # Simulate _restore failing while thread stops cleanly, so obs.close() raises RuntimeError
        # with handlers (both sub and built-in /parameter_events publisher) STILL absent from node.waitables!
        obs._restore = lambda: obs._update(error='simulated restore failure')
        with pytest.raises(RuntimeError, match='simulated restore failure'):
            obs.close()
        assert obs.status()['thread_alive'] is False
        assert obs._observer is None  # observer node disposed without destroying owner handlers
        assert all(h not in tuple(node.waitables) for h in moved_handlers)

        # Production salvage restores both subscription and node publisher waitables so
        # real rclpy node.destroy_subscription(sub) & node.destroy_node() succeed with zero ValueError!
        _salvage_subscription_waitables(node, sub, obs)
        _salvage_node_waitables(node, obs)
        assert all(h in tuple(node.waitables) for h in moved_handlers)
        assert node.destroy_subscription(sub) is True
    finally:
        node.destroy_node()
        if ctx.ok():
            ctx.shutdown()


def test_real_rclpy_salvaged_waitables_spin_cleanly_under_mutually_exclusive_group_and_concurrent_shutdown():
    import os
    import rclpy
    from rclpy.context import Context
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from middleware.core.control.ros_executor import CachedWaitSetExecutor
    from middleware.core.recording.ros_recording_executor import (
        _salvage_node_waitables,
        _salvage_subscription_waitables,
    )

    domain_id = int(os.environ.get('ROS_DOMAIN_ID', '78'))
    ctx = Context()
    rclpy.init(args=[], context=ctx, domain_id=domain_id)
    node = rclpy.create_node(
        'test_rec_qos_spin_after_salvage',
        context=ctx,
        enable_rosout=False,
        start_parameter_services=False,
    )
    pub_node = rclpy.create_node(
        'test_rec_qos_incompat_pub',
        context=ctx,
        enable_rosout=False,
        start_parameter_services=False,
    )
    ex = CachedWaitSetExecutor(context=ctx)
    try:
        sub_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pub_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        sub = node.create_subscription(String, '/test/qos_salvage_spin', lambda _m: None, sub_qos)
        obs = module.QosEventObserver([node], enabled=True)
        assert obs.start() is True

        # Simulate degraded restore leaving handler callback_group pointing to dead obs._group with cleared entities!
        def _broken_restore():
            for _o, h, _orig_g in obs._entries:
                module._discard_group_entity(obs._group, h)
            obs._update(error='simulated half-restored group')

        obs._restore = _broken_restore
        with pytest.raises(RuntimeError, match='simulated half-restored group'):
            obs.close()

        _salvage_subscription_waitables(node, sub, obs)
        _salvage_node_waitables(node, obs)

        # Now attach node to real CachedWaitSetExecutor and trigger a REAL DDS QoS incompatibility event!
        # Humble MutuallyExclusiveCallbackGroup.can_execute() asserts weakref.ref(entity) in default_group.entities!
        ex.add_node(node)
        incompat_pub = pub_node.create_publisher(String, '/test/qos_salvage_spin', pub_qos)
        deadline = time.monotonic() + 0.35
        while time.monotonic() < deadline:
            ex.spin_once(timeout_sec=0.02)

        # Also stress concurrent CachedWaitSetExecutor.shutdown() while another thread spins!
        spin_errors: list[BaseException] = []
        stop_spin = threading.Event()

        def _spin_worker():
            try:
                while not stop_spin.is_set():
                    try:
                        ex.spin_once(timeout_sec=0.05)
                    except Exception as exc:
                        if 'shutdown' not in str(exc).lower():
                            spin_errors.append(exc)
                        break
            except BaseException as exc:
                spin_errors.append(exc)

        t = threading.Thread(target=_spin_worker, daemon=True)
        t.start()
        time.sleep(0.03)
        ex.shutdown(timeout_sec=1.0)
        stop_spin.set()
        t.join(timeout=1.0)
        assert spin_errors == []
        pub_node.destroy_publisher(incompat_pub)
        node.destroy_subscription(sub)
    finally:
        ex.shutdown()
        pub_node.destroy_node()
        node.destroy_node()
        if ctx.ok():
            ctx.shutdown()


def test_blind_review2_qos_observer_and_runner_teardown_fixes(fake, monkeypatch):
    from middleware.core.control.ros_bridge_runner import RosBridgeRunner

    # 1. [P1-13] QosEventObserver resets _cb_iter after draining exact batch size and on refresh()!
    reset_events: list[str] = []

    class TrackingExecutor(Executor):
        def __init__(self, context):
            super().__init__(context)
            self._cb_iter = iter([1, 2, 3])
            self.wait_calls = 0

        def wait_for_ready_callbacks(self, **kwargs):
            self.wait_calls += 1
            if self.wait_calls == 1:
                def _task():
                    pass
                _task.exception = lambda: None
                return _task, None, None
            raise module.TimeoutException()

    monkeypatch.setattr(module, "SingleThreadedExecutor", TrackingExecutor)
    observer = module.QosEventObserver([fake.owner], enabled=True)
    try:
        assert observer.start()
        time.sleep(0.05)
        # After draining exact len(self._entries)==1 ready task without raising TimeoutException,
        # _run() MUST reset _cb_iter to None so C-level QoSEvent in_use is never held across 100ms sleep!
        assert observer._executor._cb_iter is None
        # Setting a fake _cb_iter and calling refresh() with a newly added endpoint handler MUST also reset _cb_iter!
        observer._executor._cb_iter = iter([9])
        new_handler = Handler(fake.group, fake.default.event_type, fake.default.callback)
        fake.endpoint.event_handlers.append(new_handler)
        fake.owner.waitables.append(new_handler)
        observer.refresh()
        assert observer._executor._cb_iter is None
    finally:
        observer.close()

    # 2. [P1-13] Abnormal _run() exit skips mutating a spinning owner's CallbackGroup.entities (deferred to close())!
    class CrashingExecutor(Executor):
        def wait_for_ready_callbacks(self, **kwargs):
            raise RuntimeError("boom in diagnostic thread")

    monkeypatch.setattr(module, "SingleThreadedExecutor", CrashingExecutor)
    fake.owner.executor = SimpleNamespace()  # simulate actively spinning owner executor
    obs_crash = module.QosEventObserver([fake.owner], enabled=True)
    assert obs_crash.start()
    obs_crash._thread.join(timeout=1.0)
    # Waitable stays detached from spinning owner until explicit close()!
    assert fake.default not in fake.owner.waitables
    assert "boom in diagnostic thread" in obs_crash.status()["error"]
    obs_crash.close()
    assert fake.default in fake.owner.waitables

    # 3. [P1-13] RosBridgeRunner._teardown() skips destroy_node() when qos_observer.close() times out,
    # and catches Actor remove_node ValueError without aborting teardown!
    destroyed_nodes: list[str] = []

    class _FakeNode:
        def __init__(self, name: str):
            self.name = name
            self.publishers = ["pub1"]
            self.subscriptions = []

        def destroy_node(self):
            destroyed_nodes.append(self.name)

    node_main = _FakeNode("main")
    state_box = {"state": "running"}
    runner_bridge = SimpleNamespace(
        _control_actor_mode=True,
        _lock=threading.RLock(),
        _command_output_enabled=True,
        _revoke_locked=lambda: None,
        _publish_hardware_enable_locked=lambda *_a: None,
        _actor_wake=None,
        _actor_flush_commands=None,
        _permit_sender=None,
        _control_clock=None,
        _qos_event_observer=SimpleNamespace(
            close=lambda: (_ for _ in ()).throw(RuntimeError("endpoint destruction deferred")),
            status=lambda: {"thread_alive": True},
        ),
        status=lambda: dict(state_box),
        _set_status=lambda **kw: state_box.update(kw),
    )
    runner = RosBridgeRunner(runner_bridge)
    runner.node = node_main
    runner.executor = SimpleNamespace(
        remove_node=lambda _n: (_ for _ in ()).throw(ValueError("already removed")),
        shutdown=lambda **_kw: None,
    )
    runner._teardown()
    assert destroyed_nodes == [], "must skip destroy_node() while qos_observer thread is still alive"
    assert state_box["state"] == "stopped"


def test_real_ros2_qos_graph_inspector_and_diagnostics_array_publisher():
    """Step 1 & 3: standard ROS 2 Graph API QoS compatibility inspector + /diagnostics DiagnosticArray."""
    import os
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from middleware.core.control.qos_graph_inspector import inspect_node_qos_mismatches
    from middleware.core.control.ros_diagnostics_publisher import (
        LEVEL_ERROR,
        LEVEL_WARN,
        build_diagnostic_entries,
        publish_diagnostic_array,
    )

    context = rclpy.Context()
    context.init(args=[])
    pub_node = sub_node = diag_sub_node = None
    try:
        pub_node = Node("hc_qos_graph_pub", context=context, enable_rosout=False, start_parameter_services=False)
        sub_node = Node("hc_qos_graph_sub", context=context, enable_rosout=False, start_parameter_services=False)
        topic = f"/hc_test_qos_graph_{os.getpid()}"
        pub_node.create_publisher(String, topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        sub_node.create_subscription(
            String,
            topic,
            lambda _m: None,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        mismatches = []
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            mismatches = inspect_node_qos_mismatches(sub_node)
            if any(m["topic"] == topic for m in mismatches):
                break
            time.sleep(0.05)
        matched = [m for m in mismatches if m["topic"] == topic]
        assert matched, "Graph API inspector should detect BEST_EFFORT pub vs RELIABLE sub mismatch"
        assert matched[0]["event_type"] == "GRAPH_INCOMPATIBLE_QOS"
        assert matched[0]["offered_reliability"] == "BEST_EFFORT"
        assert matched[0]["requested_reliability"] == "RELIABLE"
        assert "RELIABILITY" in matched[0]["reason"]

        # Real /diagnostics publish & receive via DiagnosticArray
        diag_topic = f"/hc_test_diagnostics_{os.getpid()}"
        diag_pub = pub_node.create_publisher(DiagnosticArray, diag_topic, 10)
        received = []
        diag_sub_node = Node("hc_diag_sub", context=context, enable_rosout=False, start_parameter_services=False)
        diag_sub_node.create_subscription(DiagnosticArray, diag_topic, received.append, 10)
        ex = SingleThreadedExecutor(context=context)
        ex.add_node(diag_sub_node)

        sample_status = {
            "active_blockers": {
                "state": "blocked",
                "headline": "急停已触发",
                "items": [{"code": "safety_stop"}],
            },
            "hardware_manifest": {"active_profile_id": "x1", "controllable_groups": {"right_arm": True}},
            "ros": {
                "state": "running",
                "domain_id": 229,
                "qos_events": {"mismatch_total": 1, "mismatches": matched},
                "topic_health": {"/action/joint_states": {"state": "ok", "hz": 100.0, "min_hz": 50.0}},
            },
            "performance": {"bottleneck": {"state": "warning", "source": "cpu", "headline": "CPU 偏高"}},
        }
        entries = build_diagnostic_entries(sample_status)
        by_name = {e["name"]: e for e in entries}
        assert by_name["HC/ActiveBlockers"]["level"] == LEVEL_ERROR
        assert by_name["HC/QoS"]["level"] == LEVEL_ERROR
        assert by_name["HC/Performance"]["level"] == LEVEL_WARN

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not received:
            assert publish_diagnostic_array(pub_node, diag_pub, sample_status) == 5
            ex.spin_once(timeout_sec=0.05)
        ex.shutdown(timeout_sec=1.0)
        assert received, "Expected at least one real DiagnosticArray message"
        names = {st.name for st in received[-1].status}
        assert {"HC/ActiveBlockers", "HC/HardwareManifest", "HC/QoS", "HC/Performance"} <= names
    finally:
        for n in (diag_sub_node, sub_node, pub_node):
            if n is not None:
                try:
                    n.destroy_node()
                except Exception:
                    pass
        context.shutdown()


def test_qos_graph_inspector_deduplicates_against_native_dds_mismatch():
    """Graph API findings must not double-count or re-emit topics already recorded by native DDS events."""
    from middleware.core.control.qos_event_observer import QosEventObserver

    class _FakeQos:
        def __init__(self, rel):
            self.reliability = SimpleNamespace(name=rel)
            self.durability = SimpleNamespace(name="VOLATILE")
            self.liveliness = SimpleNamespace(name="AUTOMATIC")

    class _FakeOwner:
        def __init__(self):
            self.publishers = [SimpleNamespace(topic_name="/cam/color")]
            self.subscriptions = []

        def get_publishers_info_by_topic(self, topic):
            if topic == "/cam/color":
                return [SimpleNamespace(node_name="pub_node", qos_profile=_FakeQos("BEST_EFFORT"))]
            return []

        def get_subscriptions_info_by_topic(self, topic):
            if topic == "/cam/color":
                return [SimpleNamespace(node_name="sub_node", qos_profile=_FakeQos("RELIABLE"))]
            return []

    reported = []
    obs = QosEventObserver([_FakeOwner()], enabled=False, on_mismatch=reported.append)
    # 1. Before any native DDS mismatch is recorded, inspect_graph surfaces the incompatibility.
    obs.inspect_graph()
    assert obs.status()["mismatch_total"] == 1
    assert len(obs.status()["mismatches"]) == 1
    assert len(reported) == 1

    # 2. Once native DDS records a mismatch on the same topic, graph duplicate is suppressed.
    obs._record_mismatch(
        None,
        meta={
            "node": "sub_node",
            "topic": "/cam/color",
            "endpoint_kind": "subscription",
            "event_type": "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS",
        },
    )
    assert obs.status()["mismatch_total"] == 1
    assert len(obs.status()["mismatches"]) == 1
    assert obs.status()["mismatches"][0]["endpoint_kind"] == "subscription"
    reported_before = len(reported)
    obs._last_reported.clear()
    obs.inspect_graph()
    assert len(reported) == reported_before
    assert obs.status()["mismatch_total"] == 1


def test_inspect_graph_uses_observer_node_without_touching_owner_and_preserves_multi_pair(fake):
    """When running, inspect_graph queries self._observer (never owner) and preserves multiple pairs per topic."""

    class _FakeQos:
        def __init__(self, rel, dur="VOLATILE"):
            self.reliability = SimpleNamespace(name=rel)
            self.durability = SimpleNamespace(name=dur)
            self.liveliness = SimpleNamespace(name="AUTOMATIC")

    owner_graph_calls = []

    def _forbidden_owner_query(topic):
        owner_graph_calls.append(topic)
        raise AssertionError(f"owner graph API must not be called cross-thread for {topic}")

    fake.endpoint.topic_name = "/cam/color"
    fake.owner.get_publishers_info_by_topic = _forbidden_owner_query
    fake.owner.get_subscriptions_info_by_topic = _forbidden_owner_query

    observer_queries = []

    def _obs_pubs(topic):
        observer_queries.append(("pub", topic))
        if topic == "/cam/color":
            return [SimpleNamespace(node_name="cam_pub", qos_profile=_FakeQos("BEST_EFFORT"))]
        if topic == "/late/topic":
            return [SimpleNamespace(node_name="late_pub", qos_profile=_FakeQos("RELIABLE", "VOLATILE"))]
        return []

    def _obs_subs(topic):
        observer_queries.append(("sub", topic))
        if topic == "/cam/color":
            return [
                SimpleNamespace(node_name="sub_a", qos_profile=_FakeQos("RELIABLE")),
                SimpleNamespace(node_name="sub_b", qos_profile=_FakeQos("RELIABLE")),
            ]
        if topic == "/late/topic":
            return [SimpleNamespace(node_name="late_sub", qos_profile=_FakeQos("RELIABLE", "TRANSIENT_LOCAL"))]
        return []

    fake.observer.get_publishers_info_by_topic = _obs_pubs
    fake.observer.get_subscriptions_info_by_topic = _obs_subs
    fake.observer.get_publisher_names_and_types_by_node = lambda name, ns: [("/late/topic", ["std_msgs/msg/String"])]
    fake.observer.get_subscriber_names_and_types_by_node = lambda name, ns: []

    reported = []
    obs = module.QosEventObserver([fake.owner], enabled=True, on_mismatch=reported.append)
    assert obs.start()
    try:
        results = obs.inspect_graph()
        assert owner_graph_calls == []
        assert any(t == "/cam/color" for _, t in observer_queries)
        assert any(t == "/late/topic" for _, t in observer_queries)
        cam_pairs = sorted(
            (m["publisher_node"], m["subscriber_node"])
            for m in obs.status()["mismatches"]
            if m["topic"] == "/cam/color"
        )
        assert cam_pairs == [("cam_pub", "sub_a"), ("cam_pub", "sub_b")]
        late_items = [m for m in obs.status()["mismatches"] if m["topic"] == "/late/topic"]
        assert len(late_items) == 1
        assert obs.status()["mismatch_total"] == 3
        assert len(results) == 3
    finally:
        obs.close()


def test_cross_process_qos_merge_and_active_blockers_dedup_graph_pairs():
    """IsolatedRosBridge cross-process merge deduplicates native vs graph and avoids summing duplicate graph pairs."""
    from middleware.core.control.active_blockers import _collect_qos_mismatches
    from middleware.core.control.control_proxies import merge_qos_event_snapshots

    pair_a = {
        "topic": "/cam/color",
        "endpoint_kind": "graph_pair",
        "event_type": "GRAPH_INCOMPATIBLE_QOS",
        "node": "cam_pub->sub_a",
        "publisher_node": "cam_pub",
        "subscriber_node": "sub_a",
        "reason": "RELIABILITY(BEST_EFFORT->RELIABLE)",
        "count": 1,
        "first_seen": 100.0,
        "last_seen": 101.0,
    }
    pair_b = {
        "topic": "/cam/color",
        "endpoint_kind": "graph_pair",
        "event_type": "GRAPH_INCOMPATIBLE_QOS",
        "node": "cam_pub->sub_b",
        "publisher_node": "cam_pub",
        "subscriber_node": "sub_b",
        "reason": "RELIABILITY(BEST_EFFORT->RELIABLE)",
        "count": 1,
        "first_seen": 100.5,
        "last_seen": 102.0,
    }
    graph_on_native_topic = {
        "topic": "/action/joint_states",
        "endpoint_kind": "graph_pair",
        "event_type": "GRAPH_INCOMPATIBLE_QOS",
        "node": "pub->sub",
        "publisher_node": "pub",
        "subscriber_node": "sub",
        "reason": "RELIABILITY(BEST_EFFORT->RELIABLE)",
        "count": 1,
        "first_seen": 100.0,
        "last_seen": 100.0,
    }
    native_on_joint = {
        "topic": "/action/joint_states",
        "endpoint_kind": "subscription",
        "event_type": "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS",
        "node": "control_node",
        "count": 2,
        "first_seen": 99.0,
        "last_seen": 103.0,
    }

    local_qos = {
        "enabled": True,
        "running": True,
        "thread_alive": True,
        "moved": 1,
        "moved_total": 1,
        "restored": 0,
        "mismatches": [dict(pair_a), dict(pair_b), dict(graph_on_native_topic)],
    }
    core_qos = {
        "enabled": True,
        "running": True,
        "thread_alive": True,
        "moved": 2,
        "moved_total": 2,
        "restored": 0,
        "mismatches": [
            {**pair_a, "first_seen": 98.0, "last_seen": 104.0},
            dict(native_on_joint),
        ],
    }

    merged = merge_qos_event_snapshots(local_qos, core_qos)
    by_topic = {}
    for m in merged["mismatches"]:
        by_topic.setdefault(m["topic"], []).append(m)

    # 1. Both distinct graph pairs on /cam/color survive; duplicate pair_a across parent+child keeps count=1 (max).
    assert len(by_topic["/cam/color"]) == 2
    pair_a_merged = next(m for m in by_topic["/cam/color"] if m["subscriber_node"] == "sub_a")
    assert pair_a_merged["count"] == 1
    assert pair_a_merged["first_seen"] == 98.0
    assert pair_a_merged["last_seen"] == 104.0
    assert pair_a_merged["node"] == "cam_pub->sub_a"

    # 2. Native DDS mismatch in child suppresses parent's GRAPH_INCOMPATIBLE_QOS on /action/joint_states.
    assert len(by_topic["/action/joint_states"]) == 1
    assert by_topic["/action/joint_states"][0]["endpoint_kind"] == "subscription"
    assert merged["mismatch_topics"] == 2
    assert merged["mismatch_total"] == 4  # 1 (pair_a) + 1 (pair_b) + 2 (native)

    # 3. active_blockers preserves both distinct graph pairs and suppresses graph duplicate when native exists.
    collected = _collect_qos_mismatches(
        {
            "ros": {"qos_events": local_qos, "control_actor": {"qos_events": core_qos}},
        }
    )
    assert len(collected) == 3
    assert sum(1 for m in collected if m["topic"] == "/cam/color") == 2
    assert [m["endpoint_kind"] for m in collected if m["topic"] == "/action/joint_states"] == ["subscription"]


def test_real_rclpy_observer_inspect_graph_discovers_late_multi_pair_via_observer_node():
    """Real rclpy QosEventObserver discovers late-created endpoints & multiple pairs purely via self._observer."""
    import os
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    domain_id = int(os.environ.get("ROS_DOMAIN_ID", "231"))
    ctx = rclpy.Context()
    ctx.init(args=[], domain_id=domain_id)
    owner = peer_a = peer_b = None
    obs = None
    try:
        owner = Node("hc_qos_late_owner", context=ctx, enable_rosout=False, start_parameter_services=False)
        peer_a = Node("hc_qos_late_sub_a", context=ctx, enable_rosout=False, start_parameter_services=False)
        peer_b = Node("hc_qos_late_sub_b", context=ctx, enable_rosout=False, start_parameter_services=False)
        obs = module.QosEventObserver([owner], enabled=True)
        assert obs.start() is True

        # Ensure inspect_graph never touches owner's graph API cross-thread.
        def _forbid(*_args, **_kwargs):
            raise AssertionError("owner graph API must not be called while observer node is active")

        owner.get_publishers_info_by_topic = _forbid
        owner.get_subscriptions_info_by_topic = _forbid

        topic = f"/hc_test_qos_late_{os.getpid()}"
        # Late-created publisher AFTER obs.start() + two distinct incompatible subscribers on the same topic.
        owner.create_publisher(String, topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        peer_a.create_subscription(String, topic, lambda _m: None, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        peer_b.create_subscription(String, topic, lambda _m: None, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

        deadline = time.monotonic() + 3.0
        matched = []
        while time.monotonic() < deadline:
            obs.inspect_graph()
            matched = [m for m in obs.status()["mismatches"] if m.get("topic") == topic]
            if len(matched) >= 2:
                break
            time.sleep(0.05)

        sub_nodes = sorted(m.get("subscriber_node") for m in matched)
        assert sub_nodes == ["hc_qos_late_sub_a", "hc_qos_late_sub_b"], matched
    finally:
        if obs is not None:
            obs.close()
        for n in (peer_b, peer_a, owner):
            if n is not None:
                try:
                    n.destroy_node()
                except Exception:
                    pass
        if ctx.ok():
            ctx.shutdown()
