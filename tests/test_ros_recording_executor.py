import unittest
import queue
import struct
import sys
import threading
from types import SimpleNamespace
from unittest.mock import patch

from middleware.core.recording import ros_recording_executor as recording_module

from middleware.core.recording.ros_recording_executor import (
    RateGate,
    StatePreroll,
    RosRecordingExecutor,
    _should_release_subscriptions,
    idle_monitoring_subscriptions,
    recording_subscriptions,
)


class FakeRecorder:
    def __init__(self, active=True):
        self.active = active
        self.events = []

    def is_recording(self):
        return self.active

    def record(self, event):
        self.events.append(event)
        return True


class RosRecordingExecutorTests(unittest.TestCase):
    def test_selects_only_enabled_record_topics(self):
        selected = recording_subscriptions(
            {
                "subscriptions": [
                    {"topic": "/keep", "enabled": True, "outputs": ["record"]},
                    {"topic": "/disabled", "enabled": False, "outputs": ["record"]},
                    {"topic": "/web", "enabled": True, "outputs": ["websocket"]},
                ]
            }
        )
        self.assertEqual([item["topic"] for item in selected], ["/keep"])

    def test_public_grip_and_command_evidence_is_scoped_to_ordinary_body_capture(self):
        body = [dict(topic='/'+kind+'/joint_states', type='sensor_msgs/msg/JointState', outputs=['record'])
                for kind in ('observation', 'action')]
        cfg = dict(servo_j_profile='x1', subscriptions=body)
        command = '/status/motion/commanded_joint_states'
        hand = '/status/motion/hand_joint_states'
        self.assertEqual([x['topic'] for x in recording_subscriptions(cfg) if x.get('ordinary_public')],
                         [command, hand])
        self.assertEqual(recording_subscriptions(cfg, include_public=False), body)
        cfg['subscriptions'] = body[:1]
        self.assertEqual(recording_subscriptions(cfg), body[:1])
        cfg['subscriptions'] = [*body, dict(body[0], topic=command), dict(body[0], topic=hand, enabled=False)]
        self.assertEqual([x['topic'] for x in recording_subscriptions(cfg)], [x['topic'] for x in body]+[command])

    def test_idle_monitor_keeps_only_dashboard_and_proprioception(self):
        subscriptions = [
            {
                "topic": "/observation/joint_states",
                "type": "sensor_msgs/msg/JointState",
                "outputs": ["record"],
            },
            {
                "topic": "/control/solver/joint_targets",
                "type": "sensor_msgs/msg/JointState",
                "outputs": ["record"],
            },
            {
                "topic": "/action/joint_states",
                "type": "sensor_msgs/msg/JointState",
                "outputs": ["record"],
            },
            {
                "topic": "/observation/cameras/head/color/compressed",
                "type": "sensor_msgs/msg/CompressedImage",
                "outputs": ["record"],
            },
        ]

        selected = idle_monitoring_subscriptions(subscriptions)

        self.assertEqual(
            [item["topic"] for item in selected],
            ["/observation/joint_states", "/control/solver/joint_targets"],
        )

    def test_preroll_preserves_real_cdr_and_both_timestamps(self):
        buffer = StatePreroll()
        event = dict(topic='/observation/joint_states', _raw=b'exact-cdr',
                     stamp_ns=123456789, msg_type='sensor_msgs/msg/JointState')
        buffer.remember(10.0, event)
        self.assertEqual(buffer.snapshot(10.04), [(10.0, event)])
        self.assertIs(buffer.snapshot(10.04)[0][1], event)
        self.assertEqual(buffer.snapshot(10.04)[0][1]['_raw'], b'exact-cdr')
        self.assertEqual(buffer.snapshot(10.04)[0][1]['stamp_ns'], 123456789)

    def test_preroll_bounds_time_bytes_and_never_buffers_images(self):
        buffer = StatePreroll(byte_budget=8)
        state = lambda n: dict(topic='/observation/joint_states', _raw=n)
        buffer.remember(1.0, state(b'12345'))
        buffer.remember(1.1, state(b'67890'))
        self.assertEqual([x[1]['_raw'] for x in buffer.snapshot(1.1)], [b'67890'])
        buffer.remember(1.15, dict(topic='/camera', _raw=b'x' * 100000))
        self.assertEqual(buffer.buffered_bytes, 5)
        self.assertEqual(buffer.snapshot(1.36), [])
        self.assertEqual(buffer.buffered_bytes, 0)

    def test_preroll_repeated_snapshot_is_not_a_deferred_old_capture(self):
        buffer = StatePreroll()
        buffer.remember(1.0, dict(topic='/observation/joint_states', _raw=b'a'))
        self.assertEqual(len(buffer.snapshot(1.1)), 1)
        # A later recording gets only genuinely recent history, not the earlier
        # capture's sample or a synthetic replacement.
        self.assertEqual(buffer.snapshot(2.0), [])

    def test_preroll_configured_rate_uses_original_receive_times(self):
        buffer = StatePreroll()
        for n in range(6):
            buffer.remember(1 + n * .01,
                dict(topic='/observation/joint_states', _raw=bytes([n])))
        gate = RateGate()
        selected = [event['_raw'] for received, event in buffer.snapshot(1.06)
                    if gate.allow(event['topic'], 50, received)]
        self.assertEqual(selected, [b'\0', b'\2', b'\4'])

    def test_real_process_callback_prerolls_before_delayed_first_camera_once(self):
        """Simulate only ROS transport, exercise the actual raw process flow."""
        accepting = threading.Event()
        stop = threading.Event()
        reset = threading.Event()
        ready = threading.Event()
        subscriptions = {}
        recorded = []
        clock = [100.]
        phase = [0]
        capture = [0]
        state = '/observation/joint_states'
        camera = '/observation/cameras/head/color/compressed'

        class Node:
            def create_subscription(self, kind, topic, callback, qos, **kwargs):
                subscriptions[topic] = callback
                return topic
            def destroy_subscription(self, subscription):
                subscriptions.pop(subscription, None)
            def destroy_node(self):
                pass

        def raw_stamp(value):
            ns = round(value * 1_000_000_000)
            sec, nano = divmod(ns, 1_000_000_000)
            return b'\0\1\0\0' + struct.pack('<iI', sec, nano)

        class Executor:
            def __init__(self, **kwargs):
                pass
            def add_node(self, node):
                pass
            def remove_node(self, node):
                pass
            def shutdown(self, **kwargs):
                pass
            def spin_once(self, **kwargs):
                n = phase[0]
                clock[0] = 100 + n * .01
                if n < 30:
                    subscriptions[state](raw_stamp(clock[0]))
                elif n == 30:
                    reset.set()  # Normal prepare_recording before start.
                elif n == 31:
                    capture[0] = 1
                    accepting.set()
                    # Acquisition predates recording by 40 ms, like the real
                    # image transport. The corresponding state was received idle.
                    subscriptions[camera](raw_stamp(clock[0] - .04))
                elif n < 37:
                    subscriptions[state](raw_stamp(clock[0]))
                elif n == 37:
                    accepting.clear()
                elif n < 70:
                    subscriptions[state](raw_stamp(clock[0]))
                elif n == 70:
                    reset.set()
                elif n == 71:
                    capture[0] = 2
                    accepting.set()
                    subscriptions[camera](raw_stamp(clock[0] - .04))
                elif n < 77:
                    subscriptions[state](raw_stamp(clock[0]))
                else:
                    accepting.clear()
                    stop.set()
                phase[0] += 1

        node = Node()
        modules = {
            'middleware.core.control.qos_event_observer': SimpleNamespace(
                QosEventObserver=lambda nodes: SimpleNamespace(start=lambda: None, close=lambda: None)),
            'rclpy': SimpleNamespace(init=lambda **kw: None,
                                     create_node=lambda *a, **kw: node),
            'rclpy.context': SimpleNamespace(Context=lambda: SimpleNamespace(
                try_shutdown=lambda: None)),
            'rclpy.executors': SimpleNamespace(SingleThreadedExecutor=Executor),
            'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=object()),
            'rosidl_runtime_py.utilities': SimpleNamespace(get_message=lambda x: bytes),
            'middleware.core.control.ros_executor': SimpleNamespace(
                create_single_threaded_executor=lambda factory, **kw: factory(**kw)),
            'middleware.core.control.ros_qos': SimpleNamespace(
                recording_subscription_qos=lambda item: object()),
        }
        items = [dict(topic=state, type='sensor_msgs/msg/JointState'),
                 dict(topic=camera, type='sensor_msgs/msg/CompressedImage')]
        statuses = queue.Queue()
        def record_ingress(resources, event):
            # Only one real ingress rejection in the second capture.
            if event['_raw'] == raw_stamp(100.73):
                return False
            recorded.append({**event, '_test_capture': capture[0]})
            return True

        with patch.dict(sys.modules, modules), \
             patch.object(recording_module, '_lower_recording_priority'), \
             patch.object(recording_module, '_health_snapshot', return_value={}), \
             patch('middleware.core.recording.topic_recorder.enqueue_record',
                   side_effect=record_ingress), \
             patch.object(recording_module.time, 'monotonic', side_effect=lambda: clock[0]), \
             patch.object(recording_module.time, 'monotonic_ns',
                          side_effect=lambda: round(clock[0] * 1_000_000_000)), \
             patch.object(recording_module.time, 'time_ns',
                          side_effect=lambda: round(clock[0] * 1_000_000_000)):
            recording_module._raw_recording_process(
                {}, items, None, accepting, None, stop, reset, ready, statuses, None)
        snapshots = []
        while not statuses.empty():
            snapshots.append(statuses.get_nowait())
        self.assertFalse([item["error"] for item in snapshots if item.get("error")])
        self.assertEqual(snapshots[-1]['rejected'], 1)
        state_events = [event for event in recorded if event['topic'] == state]
        def stamp(event):
            sec, nano = struct.unpack_from('<iI', event['_raw'], 4)
            return sec + nano * 1e-9
        self.assertTrue(state_events)
        for capture_id in (1, 2):
            camera_event = next(event for event in recorded
                if event['topic'] == camera and event['_test_capture'] == capture_id)
            captured_states = [event for event in state_events
                               if event['_test_capture'] == capture_id]
            self.assertLessEqual(min(abs(stamp(event) - stamp(camera_event))
                                     for event in captured_states), .02)
            # Raw CDR/header and historical ingress receipt times are retained.
            self.assertTrue(any(event['stamp_ns'] < camera_event['stamp_ns']
                                for event in captured_states))
            self.assertTrue(all(event['stamp_ns'] >= camera_event['stamp_ns']
                                - 250_000_000 for event in captured_states))
        stamps = [stamp(event) for event in state_events]
        self.assertEqual(len(stamps), len(set(stamps)))

    def test_all_profiles_use_page_selection_without_historical_topic_filter(self):
        subscriptions = [
            dict(topic='/action/base/command', type='std_msgs/msg/Float64MultiArray', outputs=['record']),
            dict(topic='/observation/hands/triggers', type='geometry_msgs/msg/PoseArray', outputs=['record']),
            dict(topic='/action/joint_states', type='std_msgs/msg/String', outputs=['record']),
            dict(topic='/events/control/intervention', type='std_msgs/msg/String', outputs=['record']),
            dict(topic='/custom/sensor', type='std_msgs/msg/String', outputs=['record']),
            dict(topic='/disabled', type='std_msgs/msg/String', outputs=['record'], enabled=False),
            dict(topic='/unselected', type='std_msgs/msg/String', outputs=['websocket']),
        ]
        for profile in ('/robots/x1', '/robots/other', ''):
            with self.subTest(profile=profile):
                self.assertEqual(recording_subscriptions(dict(legacy_control_profile=profile,
                                                              subscriptions=subscriptions)), subscriptions[:5])

    def test_rate_gate_does_not_halve_jittery_30_hz_input(self):
        gate = RateGate()
        timestamps = [0.0, 0.0325, 0.0650, 0.0975, 0.1300]
        self.assertTrue(all(gate.allow("/camera", 30.0, now) for now in timestamps))

    def test_rate_gate_still_limits_60_hz_input_to_30_hz(self):
        gate = RateGate()
        timestamps = [0.0, 0.0167, 0.0334, 0.0501, 0.0668]
        accepted = [gate.allow("/camera", 30.0, now) for now in timestamps]
        self.assertEqual(accepted, [True, False, True, False, True])

    def test_subscriptions_release_as_soon_as_capture_stops(self):
        self.assertTrue(
            _should_release_subscriptions(
                has_subscriptions=True,
                capture_seen=True,
                accepting=False,
                now=5.0,
                prepared_until=30.0,
            )
        )

    def test_precheck_subscriptions_wait_until_grace_period_expires(self):
        arguments = dict(
            has_subscriptions=True,
            capture_seen=False,
            accepting=False,
            prepared_until=30.0,
        )
        self.assertFalse(_should_release_subscriptions(now=29.9, **arguments))
        self.assertTrue(_should_release_subscriptions(now=30.0, **arguments))

    def test_forwards_raw_cdr_only_while_recording(self):
        recorder = FakeRecorder(active=False)
        executor = RosRecordingExecutor(
            {"enabled": True, "domain_id": 14, "subscriptions": []}, recorder
        )
        executor._handle_message(
            b"ignored-cdr",
            topic="/camera",
            msg_type="sensor_msgs/msg/CompressedImage",
            max_hz=0.0,
        )
        self.assertEqual(recorder.events, [])

        recorder.active = True
        executor._handle_message(
            b"cdr",
            topic="/camera",
            msg_type="sensor_msgs/msg/CompressedImage",
            max_hz=0.0,
        )
        self.assertEqual(recorder.events[0]["_raw"], b"cdr")
        self.assertEqual(executor.status()["recorded"], 1)


if __name__ == "__main__":
    unittest.main()


def test_outside_window_cannot_consume_first_in_window_rate_slot():
    recorder = FakeRecorder()
    recorder._capture_window = SimpleNamespace(
        enabled=lambda: True,
        allows=lambda event: (event["_raw"] == b"in", "header"),
        reset=lambda *args: None,
    )
    reader = RosRecordingExecutor({"enabled": True, "subscriptions": []}, recorder)
    with patch.object(recording_module.time, "monotonic", return_value=5.0):
        for raw in (b"early", b"in", b"in"):
            reader._handle_message(raw, topic="/camera", msg_type="sensor_msgs/msg/Image", max_hz=30)
    assert [event["_raw"] for event in recorder.events] == [b"in"]
    assert reader.status()["outside_capture_window"] == 1
    assert reader.status()["throttled"] == 1


def test_reset_executor_iterator_closes_suspended_waitset_generator_before_destroy():
    from middleware.core.recording.ros_recording_executor import _reset_recording_executor_iterator

    closed_handles: list[str] = []

    def _suspended_cb_gen():
        try:
            yield ("handler_1", "sub_1", "node")
            yield ("handler_2_destroyed", "sub_2", "node")
        finally:
            closed_handles.append("exited_cleanly")

    gen = _suspended_cb_gen()
    assert next(gen)[0] == "handler_1"
    fake_exec = SimpleNamespace(
        _cb_iter=gen,
        _cached_wait_set="cached_ws",
        _cached_counts=(2, 0, 0, 0, 0, 0),
    )
    _reset_recording_executor_iterator(fake_exec)
    assert closed_handles == ["exited_cleanly"]
    assert fake_exec._cb_iter is None
    assert fake_exec._cached_wait_set is None
    assert fake_exec._cached_counts is None


def test_recording_executor_refresh_status_preserves_multi_pair_graph_qos_mismatches():
    import queue as _queue

    recorder = SimpleNamespace(is_recording=lambda: False)
    executor = RosRecordingExecutor({"enabled": True, "subscriptions": []}, recorder)
    q1: _queue.Queue = _queue.Queue()
    q2: _queue.Queue = _queue.Queue()
    m1 = {
        "topic": "/observation/cameras/head/color/compressed",
        "endpoint_kind": "subscription",
        "event_type": "GRAPH_INCOMPATIBLE_QOS",
        "policy": "RELIABILITY",
        "publisher_node": "/cam_a",
        "subscription_node": "/rec_1",
        "count": 1,
    }
    m2 = {
        "topic": "/observation/cameras/head/color/compressed",
        "endpoint_kind": "subscription",
        "event_type": "GRAPH_INCOMPATIBLE_QOS",
        "policy": "DURABILITY",
        "publisher_node": "/cam_b",
        "subscription_node": "/rec_2",
        "count": 1,
    }
    alive_proc = SimpleNamespace(is_alive=lambda: True, exitcode=None)
    executor._workers = [
        {"name": "media_0", "process": alive_proc, "status_queue": q1, "status": {"state": "ready", "qos_mismatches": [m1, m2]}},
        {"name": "media_1", "process": alive_proc, "status_queue": q2, "status": {"state": "ready", "qos_mismatches": [dict(m1, count=2)]}},
    ]
    executor._refresh_status()
    merged = executor._status["qos_mismatches"]
    assert len(merged) == 2
    by_pub = {item["publisher_node"]: item for item in merged}
    assert set(by_pub) == {"/cam_a", "/cam_b"}
    assert by_pub["/cam_a"]["count"] == 2


def test_raw_recording_process_early_startup_failure_has_no_unbound_local_error():
    statuses: queue.Queue = queue.Queue()
    stop = threading.Event()
    accepting = threading.Event()
    reset = threading.Event()
    ready = threading.Event()

    class _FakeNode:
        def destroy_node(self):
            pass

    def _boom_executor(*_a, **_kw):
        raise RuntimeError("simulated early executor init failure")

    modules = {
        "rclpy": SimpleNamespace(init=lambda **kw: None, create_node=lambda *a, **kw: _FakeNode()),
        "rclpy.context": SimpleNamespace(Context=lambda: SimpleNamespace(try_shutdown=lambda: None)),
        "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=object),
        "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
        "rosidl_runtime_py.utilities": SimpleNamespace(get_message=lambda _t: bytes),
        "middleware.core.control.ros_executor": SimpleNamespace(create_single_threaded_executor=_boom_executor),
        "middleware.core.control.qos_event_observer": SimpleNamespace(QosEventObserver=object),
        "middleware.core.control.ros_qos": SimpleNamespace(recording_subscription_qos=lambda _i: object()),
    }
    with patch.dict(sys.modules, modules), patch.object(recording_module, "_lower_recording_priority"):
        recording_module._raw_recording_process(
            {}, [], None, accepting, None, stop, reset, ready, statuses, None
        )
    snapshots = []
    while not statuses.empty():
        snapshots.append(statuses.get_nowait())
    assert snapshots
    assert snapshots[-1]["state"] == "error"
    assert "simulated early executor init failure" in (snapshots[-1]["error"] or "")


def test_recording_executor_refresh_status_is_thread_safe():
    recorder = SimpleNamespace(is_recording=lambda: False)
    executor = RosRecordingExecutor({"enabled": True, "subscriptions": []}, recorder)
    q1: queue.Queue = queue.Queue()
    alive_proc = SimpleNamespace(is_alive=lambda: True, exitcode=None)
    executor._workers = [
        {"name": "all", "process": alive_proc, "status_queue": q1, "status": {"state": "ready", "received": 0}}
    ]
    errors: list[Exception] = []

    def _producer():
        for i in range(1, 201):
            q1.put({"state": "recording", "active": True, "received": i, "topic_health": {f"/t{i % 4}": {"hz": 30}}})

    def _poller():
        try:
            for _ in range(100):
                executor.status()
        except Exception as exc:
            errors.append(exc)

    threads = [threading.Thread(target=_producer), *(threading.Thread(target=_poller) for _ in range(4))]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=5.0)
    assert errors == []
    assert executor.status()["received"] == 200
