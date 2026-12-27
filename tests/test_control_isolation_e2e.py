"""Spawned control owner against localhost DDS, with real publication recording.

These tests never discover the robot domain. They exercise the process boundary
and immutable CDR capture while the parent observer and writer ingress stall.
Collision, freshness and motion limits use the shipped X1 implementation.
"""
from pathlib import Path
import queue
import threading
import time

import pytest

pytest.importorskip('rclpy')
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import yaml

from middleware.core.control.control_process import CoreProcessClient, RemotePublicationCapture
from middleware.core.recording.topic_recorder import TopicRecorder


ROOT = Path(__file__).resolve().parents[1]


def test_shipped_x1_uses_control_process_without_a_temporary_environment_flag(monkeypatch):
    from middleware.core.config import ConfigStore, isolated_control_process_enabled
    monkeypatch.delenv('HC_ISOLATED_CONTROL_PROCESS', raising=False)
    settings = ConfigStore(ROOT/'middleware/config.yaml').load()['ros']
    assert isolated_control_process_enabled(settings) is True


def wait_until(predicate, timeout=5.):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.005)
    assert predicate(), 'condition did not become true'


def joint(values, stamp):
    message = JointState(name=list(values), position=list(values.values()),
                         velocity=[0.]*len(values))
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    return message


class LoopbackRobot:
    def __init__(self):
        profile = ROOT/'adapters/robots/x1'
        teleop = yaml.safe_load((profile/'arm_teleop.yaml').read_text())
        self.values = {n:float(v) for n,v in teleop['robot']['initial_joints'].items()}
        self.arms = {n:self.values[n] for side in ('right', 'left')
                     for n in teleop['arms'][side]['joint_names']}
        self.hands = {side:dict(zip(teleop['grippers'][side]['finger_joint_names'],
                                   teleop['grippers'][side]['finger_open']))
                      for side in ('right', 'left')}
        self.context = Context()
        rclpy.init(args=[], context=self.context, domain_id=231)
        self.node = rclpy.create_node('test_isolated_robot_fixture', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        def publisher(kind, topic):
            return self.node.create_publisher(kind, topic, qos_profile_sensor_data)
        self.ready = self.node.create_publisher(Bool, '/status/hardware/ready', 10)
        self.feedback = publisher(JointState, '/observation/joint_states')
        self.hand_feedback = publisher(JointState, '/observation/hands/joint_states')
        self.source = publisher(JointState, '/control/vr/joint_states')
        self.hand_sources = {side:publisher(JointState, '/control/vr/'+side+'_hand/joint_states')
                             for side in self.hands}
        self.actual = []
        self.homes = []
        self.node.create_subscription(Bool, '/teleop/arm/home', self.homes.append, 10)
        self.subscription = self.node.create_subscription(
            JointState, '/action/joint_states',
            lambda raw:self.actual.append((time.monotonic_ns(), bytes(raw))), 1000, raw=True)
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self.run, name='loopback-robot', daemon=True)
        self.thread.start()

    def run(self):
        next_publish = 0.
        while not self.stopped.is_set():
            now = time.monotonic()
            if now >= next_publish:
                next_publish = now+.01
                stamp = time.time_ns()
                self.ready.publish(Bool(data=True))
                self.feedback.publish(joint(self.values, stamp))
                hand_values = {n:v for values in self.hands.values() for n,v in values.items()}
                self.hand_feedback.publish(joint(hand_values, stamp))
                self.source.publish(joint(self.arms, stamp))
                for side, values in self.hands.items():
                    self.hand_sources[side].publish(joint(values, stamp))
            self.executor.spin_once(timeout_sec=.001)

    def close(self):
        self.stopped.set()
        self.thread.join(2.)
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.try_shutdown()


@pytest.fixture
def loopback(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '231')
    robot = LoopbackRobot()
    try:
        yield robot
    finally:
        robot.close()


def config():
    return {'domain_id':231, 'node_name':'test_isolated_control_owner',
            'legacy_control_profile':str(ROOT/'adapters/robots/x1'),
            'intervention':{'automatic_recording':False},
            'dataset_topics':{'enabled':False}, 'subscriptions':[]}


def test_replay_home_is_available_after_normal_parent_revoke_but_not_after_estop(loopback):
    from middleware.core.control.control_process import IsolatedRosBridge

    client = CoreProcessClient(config())
    proxy = IsolatedRosBridge.__new__(IsolatedRosBridge)
    proxy._client = client
    try:
        client.start()
        wait_until(lambda:client.snapshot().get('control_ready'))
        wait_until(lambda:loopback.node.count_publishers('/teleop/arm/home') == 1)
        client.call('set_command_output_enabled', True)
        assert proxy.begin_replay()
        stale = client.authorization_fence()
        proxy.end_replay()
        with pytest.raises(ValueError, match='authorization revoked'):
            proxy.request_replay_home(output_resumed=False, expected_fence=stale)
        assert proxy.request_replay_home(
            output_resumed=False, expected_fence=client.authorization_fence())
        wait_until(lambda:len(loopback.homes) == 1)
        assert loopback.homes[0].data is True

        assert proxy.begin_replay()
        proxy.emergency_stop('/control/emergency_stop', 'test estop during replay')
        proxy.end_replay()
        with pytest.raises(ValueError, match='先人工恢复'):
            proxy.request_replay_home(
                output_resumed=False, expected_fence=client.authorization_fence())
        assert len(loopback.homes) == 1

        proxy.resume_output('/control/emergency_stop', expected_fence=client.authorization_fence())
        assert proxy.request_replay_home(
            output_resumed=True, expected_fence=client.authorization_fence())
        wait_until(lambda:len(loopback.homes) == 2)
    finally:
        client.stop()


def test_observer_and_recording_stall_do_not_block_actual_control(loopback, tmp_path):
    from mcap.reader import make_reader
    blocked, release = threading.Event(), threading.Event()
    def observer(*_):
        blocked.set()
        release.wait(5.)
    client = CoreProcessClient(config(), on_event=observer)
    recorder = TopicRecorder({'directory':'recordings'}, tmp_path,
                            topics=[{'topic':'/action/joint_states', 'type':'sensor_msgs/msg/JointState'}])
    client.capture_spec = {'resources':recorder.ipc_resources(), 'finish':recorder._finish_event}
    capture = RemotePublicationCapture(client, lambda:True)
    recorder.publication_capture = capture
    try:
        client.start()
        assert client.process.pid != __import__('os').getpid()
        wait_until(lambda:client.snapshot().get('control_ready'))
        client.call('set_command_output_enabled', True)
        wait_until(lambda:len(loopback.actual) >= 5)
        recorder.start('isolated.mcap', {'profile_id':'x1'})
        # Block the real parent observer thread, then fill its bounded mailbox.
        # This is independent of the IPC reply/cache thread and control actor.
        client.channels['observers'].put_nowait(({'kind':'test'}, []))
        assert blocked.wait(1.)
        for _ in range(512):
            try:
                client.channels['observers'].put_nowait(({'kind':'test'}, []))
            except queue.Full:
                break
        # Hold the actual recorder ingress lock: its child capture worker waits
        # here, while the actuator sender must continue with unchanged targets.
        with recorder._ingress_lock:
            before = len(loopback.actual)
            started = time.monotonic()
            time.sleep(.8)
            assert len(loopback.actual)-before >= 40
            assert time.monotonic()-started < 1.5
            client.call('control_ready', timeout=.5)
        wait_until(lambda:capture.status()['enqueued'] >= 40)
        result = recorder.stop()
        assert not result['error'], result
        assert result['accepted'] == result['messages']
        assert result['dropped'] == 0
        assert capture.status()['dropped'] == capture.status()['failed'] == 0
        with recorder.path.open('rb') as stream:
            recorded = list(make_reader(stream).iter_messages())
        assert len(recorded) >= 40
        actual = {raw for _,raw in loopback.actual}
        assert all(record.data in actual for _,_,record in recorded)
        assert len({record.data for _,_,record in recorded}) == len(recorded)
        # This regression detects a parent stall coupled into the sender. The
        # strict 40 ms acceptance bound is measured separately on real hardware.
        stamps = [stamp for stamp,_ in loopback.actual[before:]]
        assert max(b-a for a,b in zip(stamps, stamps[1:])) < 300_000_000
        original_fence = client.authorization_fence()
        client.revoke_intent()
        with pytest.raises(ValueError, match='authorization revoked'):
            client.call('resume_output', '/control/emergency_stop', expected_fence=original_fence)
        wait_until(lambda:not client.snapshot()['command_mux']['output_enabled'])
        time.sleep(.05)
        stopped_count = len(loopback.actual)
        time.sleep(.12)
        assert len(loopback.actual) == stopped_count
    finally:
        release.set()
        recorder.stop()
        capture.close()
        client.stop()
        recorder.shutdown()


def test_dead_core_stops_and_marks_capture_incomplete_without_auto_recovery(loopback, tmp_path):
    fallbacks = []
    client = CoreProcessClient(config(), fallback_stop=fallbacks.append)
    recorder = TopicRecorder({'directory':'recordings'}, tmp_path,
                            topics=[{'topic':'/action/joint_states', 'type':'sensor_msgs/msg/JointState'}])
    client.capture_spec = {'resources':recorder.ipc_resources(), 'finish':recorder._finish_event}
    capture = RemotePublicationCapture(client, lambda:True)
    recorder.publication_capture = capture
    try:
        client.start()
        wait_until(lambda:client.snapshot().get('control_ready'))
        client.call('set_command_output_enabled', True)
        recorder.start('core-died.mcap', {'profile_id':'x1'})
        wait_until(lambda:capture.status()['enqueued'] >= 8)
        old_fence = client.authorization_fence()
        client.process.terminate()
        client.process.join(2.)
        wait_until(lambda:client.snapshot()['state'] == 'error')
        assert not client.snapshot()['command_mux']['output_enabled']
        assert len(fallbacks) == 1
        with pytest.raises(RuntimeError):
            client.call('resume_output', '/control/emergency_stop', expected_fence=old_fence)
        time.sleep(.08)
        stopped_count = len(loopback.actual)
        time.sleep(.15)
        assert len(loopback.actual) == stopped_count
        result = recorder.stop()
        assert result['error'], 'core loss must not produce a successful recording audit'
        assert 'incomplete' in capture.status()['error']
        assert not recorder.is_recording()
    finally:
        recorder.stop()
        capture.close()
        client.stop()
        recorder.shutdown()


def test_isolated_intervention_estop_and_fault_safety_resume_unlatches_parent_and_child(loopback):
    import json
    from types import SimpleNamespace
    from std_msgs.msg import String
    from middleware.core.control.control_proxies import IsolatedRosBridge
    from middleware.core.control.safety_controller import SafetyController

    estop_msgs = []
    hw_enable_msgs = []
    estop_sub = loopback.node.create_subscription(
        Bool, '/control/emergency_stop', lambda m: estop_msgs.append(bool(m.data)), 20
    )
    hw_sub = loopback.node.create_subscription(
        Bool, '/control/hardware/enabled', lambda m: hw_enable_msgs.append(bool(m.data)), 20
    )
    ack_pub = loopback.node.create_publisher(String, '/status/control/ack', 100)

    stop_heartbeats = threading.Event()

    def publish_peer_heartbeats():
        while not stop_heartbeats.is_set():
            now_ns = time.time_ns()
            for participant, instance in (
                ('solver', 'sim-solver-1'),
                ('motion', 'sim-motion-1'),
                ('teleop', 'sim-teleop-1'),
            ):
                ack_pub.publish(
                    String(
                        data=json.dumps(
                            {'participant': participant, 'instance': instance, 'stamp_ns': now_ns}
                        )
                    )
                )
            time.sleep(0.05)

    hb_thread = threading.Thread(target=publish_peer_heartbeats, name='peer-hb', daemon=True)
    hb_thread.start()

    emitted = []
    proxy = IsolatedRosBridge(config(), lambda ev, outs: emitted.append((ev, outs)))
    runtime = SimpleNamespace(
        _stopping=False,
        _safety_reason='middleware startup',
        _safety_event_lock=threading.RLock(),
        _safety_event_generation=1,
        _operator_button_claim=None,
        _vr_release_receipt=None,
        control_runtime=None,
        player=None,
        recorder=None,
        config={'safety': {'stop_topic': '/control/emergency_stop'}, 'ros': {'command_mux': {'source': 'vr'}}},
        ros=proxy,
        vr=None,
        emit=lambda ev, outs: emitted.append((ev, outs)),
        _log=lambda *_a, **_kw: None,
    )
    runtime._on_safety_event = lambda reason, force=False, cause_event_id=None: SafetyController.trigger_stop(
        runtime, reason, force=force, cause_event_id=cause_event_id
    )
    runtime._on_safety_resume = lambda reason, *, expected_fence=None, origin='dashboard': SafetyController.resume(
        runtime, reason, expected_fence=expected_fence, origin=origin
    )

    try:
        proxy.start()
        wait_until(lambda: proxy.control_ready())
        wait_until(
            lambda: {'solver', 'teleop'} <= set((proxy.status().get('ownership') or {}).get('peers') or {})
        )

        # Enable intervention session -> enters HOLD while startup _safety_reason is still latched.
        own0 = proxy.ownership.snapshot()
        res_en = proxy.apply_intervention(
            'enable',
            {'request_id': 'r2-en-1', 'session_id': own0['session_id'], 'expected_epoch': own0['epoch']},
            expected_fence=proxy.authorization_fence(),
        )
        assert res_en['ownership']['state'] == 'HOLD'
        wait_until(lambda: (proxy.status().get('ownership') or {}).get('state') == 'HOLD')

        # 1. HOLD resume: clears _safety_reason and publishes /control/emergency_stop=False & /control/hardware/enabled=True.
        estop_msgs.clear()
        hw_enable_msgs.clear()
        assert runtime._on_safety_resume(
            'dashboard safety resume in HOLD', expected_fence=proxy.authorization_fence()
        ) is True
        assert runtime._safety_reason == ''
        wait_until(lambda: False in estop_msgs and True in hw_enable_msgs)

        # 2. Trigger real E-Stop during active intervention -> child enters ESTOP, parent latches _safety_reason.
        runtime._on_safety_event('dashboard emergency stop', force=True)
        assert runtime._safety_reason == 'dashboard emergency stop'
        wait_until(lambda: (proxy.status().get('ownership') or {}).get('state') == 'ESTOP')
        wait_until(lambda: bool(estop_msgs) and estop_msgs[-1] is True)

        estop_fence = proxy.authorization_fence()
        estop_msgs.clear()
        hw_enable_msgs.clear()

        # Single-click SafetyController.resume from ESTOP in real IsolatedRosBridge MUST succeed on attempt 1!
        assert runtime._on_safety_resume(
            'dashboard safety resume from ESTOP', expected_fence=estop_fence
        ) is True
        assert runtime._safety_reason == ''
        assert (proxy.status().get('ownership') or {}).get('state') == 'HOLD'
        post_fence = proxy.authorization_fence()
        assert post_fence[:2] == estop_fence[:2]
        assert post_fence[2] == estop_fence[2] + 1
        wait_until(lambda: False in estop_msgs and True in hw_enable_msgs)

        # 3. Real FAULT state in child -> SafetyController.resume also succeeds on attempt 1!
        proxy._client.call('owner.fault', 'simulated feedback glitch')
        runtime._safety_reason = 'simulated feedback glitch'
        wait_until(lambda: (proxy.status().get('ownership') or {}).get('state') == 'FAULT')
        fault_fence = proxy.authorization_fence()
        estop_msgs.clear()
        assert runtime._on_safety_resume(
            'dashboard safety resume from FAULT', expected_fence=fault_fence
        ) is True
        assert runtime._safety_reason == ''
        assert (proxy.status().get('ownership') or {}).get('state') == 'HOLD'
        wait_until(lambda: False in estop_msgs)

        # 4. Concurrent safety stop revoking parent_generation MUST reject stale expected_fence!
        proxy._client.call('owner.fault', 'fault before concurrent stop')
        runtime._safety_reason = 'fault before concurrent stop'
        wait_until(lambda: (proxy.status().get('ownership') or {}).get('state') == 'FAULT')
        stale_fault_fence = proxy.authorization_fence()
        runtime._on_safety_event('concurrent stop revokes fence', force=True)
        assert runtime._on_safety_resume(
            'stale resume must fail', expected_fence=stale_fault_fence
        ) is False
        assert runtime._safety_reason == 'concurrent stop revokes fence'

        # 5. [P1-2 & P2-1] Even AFTER child applies negative generation (applied_negative_generation == parent_generation),
        # child _estop_latched blocks direct /events/teleop/clutch resume_requested=True, while disabling drag teaching
        # (op='drag', all False) STILL succeeds as a negative/non-motion safety action!
        wait_until(
            lambda: (proxy.status().get('control_process') or {}).get('pending_negative_generation') is None
        )
        clutch_pub = loopback.node.create_publisher(String, '/events/teleop/clutch', 10)
        drag_received = []
        drag_sub = loopback.node.create_subscription(
            String, '/control/arms/drag', lambda m: drag_received.append(m.data), 10
        )
        try:
            clutch_pub.publish(
                String(
                    data=json.dumps(
                        {
                            'device_instance': 'vr-iso-bypass-test',
                            'sequence': 1,
                            'valid': True,
                            'gripped': False,
                            'stamp_ns': time.time_ns(),
                            'pause_requested': False,
                            'resume_requested': True,
                        }
                    )
                )
            )
            time.sleep(0.15)
            assert (proxy.status().get('ownership') or {}).get('state') == 'ESTOP'
            assert proxy.status()['command_mux']['output_enabled'] is False

            # Enabling drag must be rejected during ESTOP, while disabling drag must be accepted and published!
            assert proxy.submit_jog_command({'op': 'drag', 'cmd_json': '{"left":true,"right":false}'}) is False
            assert proxy.submit_jog_command({'op': 'drag', 'cmd_json': '{"left":false,"right":false}'}) is True
            wait_until(lambda: any('"left":false' in d for d in drag_received))
        finally:
            loopback.node.destroy_subscription(drag_sub)
            loopback.node.destroy_publisher(clutch_pub)
    finally:
        stop_heartbeats.set()
        hb_thread.join(timeout=1.0)
        proxy.stop()
        loopback.node.destroy_subscription(estop_sub)
        loopback.node.destroy_subscription(hw_sub)
        loopback.node.destroy_publisher(ack_pub)


def test_blind_review2_isolated_estop_publish_block_zero_base_and_source_snapshot(loopback):
    from std_msgs.msg import Float64MultiArray
    from middleware.core.control.control_proxies import IsolatedRosBridge

    base_cmds: list[list[float]] = []
    base_sub = loopback.node.create_subscription(
        Float64MultiArray,
        '/action/base/command',
        lambda m: base_cmds.append([float(x) for x in m.data]),
        20,
    )
    emitted: list[tuple[dict, list[str]]] = []
    proxy = IsolatedRosBridge(config(), lambda ev, outs: emitted.append((ev, outs)))
    try:
        proxy.start()
        wait_until(lambda: proxy.control_ready())

        # P1-4: Switch from motion (output_enabled=True) -> vr must IMMEDIATELY update parent snapshot
        # (output_enabled=False, source='vr') without waiting 150ms!
        proxy.set_control_source('motion')
        proxy.set_command_output_enabled(True)
        assert proxy.status()['command_mux']['output_enabled'] is True
        proxy.set_control_source('vr')
        st_immediately = proxy.status()
        assert st_immediately['command_mux']['source'] == 'vr'
        assert st_immediately['command_mux']['output_enabled'] is False

        # P0-2: Under latched E-Stop, IsolatedRosBridge.publish() blocks authoritative & positive control topics!
        proxy.emergency_stop('/control/emergency_stop', 'e2e estop publish gate')
        assert proxy.publish('/control/hardware/enabled', 'std_msgs/msg/Bool', {'data': True}) is False
        assert proxy.publish('/control/emergency_stop', 'std_msgs/msg/Bool', {'data': False}) is False
        assert proxy.publish('/control/teleop/enabled', 'std_msgs/msg/Bool', {'data': True}) is False
        assert proxy.publish('/teleop/arm/home', 'std_msgs/msg/Bool', {'data': True}) is False

        # P1-3: Even with a revoked fence (pending negative generation), zero-velocity base [0,0,0] brake MUST succeed!
        proxy._client.revoke_intent()
        assert proxy.submit_jog_command({'op': 'base', 'data': [0.0, 0.0, 0.0]}) is True
        wait_until(lambda: any(cmd == [0.0, 0.0, 0.0] for cmd in base_cmds))
        # Non-zero base velocity MUST still be rejected under revoked fence!
        assert proxy.submit_jog_command({'op': 'base', 'data': [0.3, 0.0, 0.0]}) is False
        # P2-6: request_manual_home() MUST be rejected when fence is revoked!
        with pytest.raises((ValueError, RuntimeError)):
            proxy.request_manual_home()
    finally:
        proxy.stop()
        loopback.node.destroy_subscription(base_sub)


def test_isolated_initial_safety_latch_resume_stays_enabled_and_publishes_diagnostics(loopback):
    """Production _initial_safety_latched=True must not let parent telemetry spam hardware/enabled=False."""
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import String
    from middleware.core.control.control_proxies import IsolatedRosBridge, publish_readonly_observation

    hw_enable_msgs: list[bool] = []
    evidence_msgs: list[str] = []
    diag_msgs: list[DiagnosticArray] = []
    hw_sub = loopback.node.create_subscription(
        Bool, '/control/hardware/enabled', lambda m: hw_enable_msgs.append(bool(m.data)), 50
    )
    ev_sub = loopback.node.create_subscription(
        String, '/internal/control/action_evidence', lambda m: evidence_msgs.append(m.data), 20
    )
    diag_sub = loopback.node.create_subscription(
        DiagnosticArray, '/diagnostics', diag_msgs.append, 10
    )

    cfg = {**config(), '_initial_safety_latched': True, 'publish_ros_diagnostics': True}
    proxy = IsolatedRosBridge(cfg, lambda *_a: None)
    proxy._diagnostics_status_provider = lambda: {
        'active_blockers': {'state': 'ready', 'headline': '系统就绪', 'items': []},
        'hardware_manifest': {'active_profile_id': 'x1', 'controllable_groups': {'right_arm': True}},
        'performance': {'bottleneck': {'state': 'ok', 'source': 'none', 'headline': '正常'}},
        'ros': proxy.status(),
    }
    try:
        proxy.start()
        wait_until(lambda: proxy.control_ready())
        wait_until(lambda: False in hw_enable_msgs)

        # Resume output: child publishes /control/hardware/enabled=True and parent telemetry MUST NOT override with False!
        hw_enable_msgs.clear()
        proxy.resume_output('/control/emergency_stop', expected_fence=proxy.authorization_fence())
        wait_until(lambda: True in hw_enable_msgs)
        # Wait >300ms (3+ telemetry 10Hz ticks) and confirm zero rogue False messages arrived after True.
        time.sleep(0.35)
        assert hw_enable_msgs and hw_enable_msgs[-1] is True, f'Rogue hardware disable after resume: {hw_enable_msgs}'
        assert all(v is True for v in hw_enable_msgs[hw_enable_msgs.index(True):])

        # Read-only observation on /internal/control/action_evidence must not be blocked on parent telemetry.
        assert publish_readonly_observation(proxy._telemetry, '/internal/control/action_evidence', {'seq': 1}) is True
        wait_until(lambda: any('"seq": 1' in d or '"seq":1' in d for d in evidence_msgs))

        # Full runtime diagnostics provider must be forwarded through IsolatedRosBridge to /diagnostics.
        wait_until(lambda: bool(diag_msgs), timeout=4.0)
        names = {st.name for st in diag_msgs[-1].status}
        assert {'HC/ActiveBlockers', 'HC/HardwareManifest', 'HC/Performance'} <= names
    finally:
        proxy.stop()
        loopback.node.destroy_subscription(hw_sub)
        loopback.node.destroy_subscription(ev_sub)
        loopback.node.destroy_subscription(diag_sub)
