"""Hardware execution permission must be independent of VR input selection."""
import copy
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

pytest.importorskip('std_msgs.msg')
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message

from middleware.core.app import MiddlewareRuntime
from middleware.core.config import ConfigError, validate_config
from middleware.core.control.ros_bridge import RosBridge


class Wire:
    def __init__(self):
        self.messages = []
        self.publishers = {}
        self.node = Mock()
        self.node.create_publisher.side_effect = lambda _type, topic, _qos: SimpleNamespace(
            publish=lambda msg: self.messages.append((topic, copy.deepcopy(msg))))

    def drain(self, bridge):
        bridge._drain_commands(self.node, self.publishers, get_message, set_message_fields)

    def values(self, topic='/control/hardware/enabled'):
        return [msg.data for name, msg in self.messages if name == topic]


def bridge_for(source='vr'):
    return RosBridge({'enabled': True, 'command_mux': {'source': source}}, lambda *a: None)


@pytest.mark.parametrize('source', ['vr', 'motion', 'exoskeleton'])
def test_resume_enables_hardware_for_every_source_but_only_selected_vr(source):
    bridge, wire = bridge_for(source), Wire()
    runtime = SimpleNamespace(
        config={'safety': {}, 'ros': {'command_mux': {'source': source}}},
        ros=bridge, player=None, emit=Mock(), _safety_reason='stopped')
    MiddlewareRuntime._on_safety_resume(runtime, 'test resume')
    wire.drain(bridge)
    assert wire.values() == [True]
    assert wire.values('/control/teleop/enabled') == [source == 'vr']
    assert wire.values('/control/emergency_stop') == [False]
    wire.drain(bridge)
    assert wire.values() == [True]  # No periodic re-enable of a subsequently stopped adapter.


@pytest.mark.parametrize('revoke', ['source', 'stop', 'ready_loss'])
def test_queued_enable_cannot_survive_a_later_revocation(revoke):
    bridge, wire = bridge_for(), Wire()
    bridge.receive_hardware_ready(True)
    bridge.set_command_output_enabled(True)
    if revoke == 'source':
        bridge.set_control_source('motion')
    elif revoke == 'stop':
        bridge.emergency_stop('/control/emergency_stop', 'test')
    else:
        bridge.receive_hardware_ready(False)
    wire.drain(bridge)
    assert wire.values() == [False]
    assert bridge.status()['command_mux']['output_enabled'] is False


def test_switch_ready_timeout_and_replay_end_propagate_disable():
    bridge, wire = bridge_for(), Wire()
    bridge.set_control_source('motion')
    wire.drain(bridge)
    assert wire.values() == [False]
    bridge.receive_hardware_ready(True)
    bridge.set_command_output_enabled(True)
    wire.drain(bridge)
    assert wire.values()[-1] is True
    assert bridge.begin_replay()
    bridge.publish('/control/teleop/enabled', 'std_msgs/msg/Bool', {'data': False})
    wire.drain(bridge)
    assert wire.values() == [False, True]  # Pausing VR must not stop replay hardware.
    bridge.end_replay()
    wire.drain(bridge)
    assert wire.values()[-1] is False
    bridge.set_command_output_enabled(True)
    wire.drain(bridge)
    with patch('middleware.core.control.ros_bridge.time.monotonic',
               return_value=bridge._hardware_ready_last + 1):
        wire.drain(bridge)
    assert wire.values()[-1] is False


def test_older_queued_stop_does_not_overwrite_later_explicit_resume():
    bridge, wire = bridge_for('motion'), Wire()
    bridge.emergency_stop('/control/emergency_stop', 'test stop')
    bridge.set_command_output_enabled(True)
    wire.drain(bridge)
    assert wire.values('/control/emergency_stop') == [True]
    assert wire.values() == [True]
    assert bridge.status()['command_mux']['output_enabled'] is True


def test_stop_is_reasserted_after_discovery_but_enable_is_never_repeated():
    bridge, wire = bridge_for('motion'), Wire()
    with patch('middleware.core.control.ros_bridge.time.monotonic', return_value=100.):
        bridge.emergency_stop('/control/emergency_stop', 'before discovery')
        wire.drain(bridge)
    with patch('middleware.core.control.ros_bridge.time.monotonic', return_value=100.2):
        wire.drain(bridge)
        assert wire.values() == [False, False]
        bridge.receive_hardware_ready(True)
        bridge.set_command_output_enabled(True)
        wire.drain(bridge)
    with patch('middleware.core.control.ros_bridge.time.monotonic', return_value=100.4):
        wire.drain(bridge)
        assert wire.values() == [False, False, True]


@pytest.mark.parametrize('topic', ['/control/teleop/enabled', '/control/emergency_stop'])
def test_config_cannot_alias_vr_or_stop_to_hardware_enable(topic):
    with pytest.raises(ConfigError, match='hardware_enable_topic'):
        validate_config({'ros': {'command_mux': {'hardware_enable_topic': topic}}})


def test_disable_then_start_model_reenables_hardware_output():
    import time
    from std_msgs.msg import Header
    from middleware.core.control.ownership_ros_wire import setup_ownership_ros

    bridge, wire = bridge_for('vr'), Wire()
    wire.node.get_clock.return_value.now.side_effect = lambda: SimpleNamespace(
        nanoseconds=time.time_ns(), to_msg=lambda: Header().stamp
    )
    bridge._ownership_callback_group = None
    bridge._command_callback_group = None
    bridge._telemetry_callback_group = None
    permit_pub = SimpleNamespace(publish=Mock())
    output_pub = SimpleNamespace(publish=Mock())
    subscriptions = []
    wiring = setup_ownership_ros(bridge, wire.node, wire.publishers, permit_pub, output_pub, subscriptions)
    bridge._handover_control_ready_locked = lambda: True

    bridge.receive_hardware_ready(True)
    bridge.set_command_output_enabled(True)
    wire.drain(bridge)
    assert wire.values() == [True]

    peers = tuple(sorted(bridge.ownership.required_peers))
    for peer in peers:
        bridge.ownership.peer(peer, f'{peer}-1')

    def complete_grant():
        for phase in ('revoke', 'grant'):
            token = bridge.ownership.token
            for peer in peers:
                bridge.ownership.acknowledge(token, phase, peer, f'{peer}-1', True, '')
            wiring.tick()

    bridge.ownership.start_model(control_ready=True, recording_ready=False)
    complete_grant()
    assert bridge.ownership.state == 'AUTO'

    bridge.ownership.disable()
    wiring.tick()
    wire.drain(bridge)
    assert bridge.ownership.state == 'OFF'
    assert wire.values()[-1] is False

    for peer in peers:
        bridge.ownership.peer(peer, f'{peer}-1')
    bridge.ownership.start_model(control_ready=True, recording_ready=False)
    complete_grant()
    wire.drain(bridge)
    assert bridge.ownership.state == 'AUTO'
    assert wire.values()[-1] is True
    count_after_grant = len(wire.values())
    wiring.tick()
    wire.drain(bridge)
    assert len(wire.values()) == count_after_grant


def test_passive_telemetry_bridge_never_publishes_hardware_disable_when_mux_disabled():
    """Parent telemetry bridge in isolated mode must never spam /control/hardware/enabled=False."""
    bridge = RosBridge(
        {
            'enabled': True,
            '_initial_safety_latched': True,
            'command_mux': {'enabled': False, 'source': 'vr'},
        },
        lambda *a: None,
    )
    wire = Wire()
    with patch('middleware.core.control.ros_bridge.time.monotonic', return_value=200.0):
        wire.drain(bridge)
    with patch('middleware.core.control.ros_bridge.time.monotonic', return_value=200.2):
        wire.drain(bridge)
    assert wire.values() == []
