import pytest
from types import SimpleNamespace
from unittest.mock import Mock
from middleware.core.app import MiddlewareRuntime


def snapshot(
    enabled,
    state='running',
    ownership=None,
    source='vr',
    safety_reason='no VR pose data for 602 ms',
):
    runtime = SimpleNamespace(ros=Mock(), vr=Mock(), _safety_reason=safety_reason)
    ros_status = {
        'state': state,
        'command_mux': {'output_enabled': enabled, 'source': source},
    }
    if ownership is not None:
        ros_status['ownership'] = ownership
    runtime.ros.status.return_value = ros_status
    MiddlewareRuntime._send_safety_snapshot(runtime)
    runtime.ros.set_command_output_enabled.assert_not_called()
    runtime.ros.publish.assert_not_called()
    return runtime


def test_repeats_authoritative_stop_for_lost_events():
    runtime = snapshot(False)
    event = runtime.vr.send_event.call_args.args[0]
    assert event['kind'] == 'safety_stop'
    assert event['payload']['reason'] == 'no VR pose data for 602 ms'


def test_normal_state_never_auto_clears_headset_estop():
    runtime = snapshot(True, safety_reason='')
    runtime.vr.send_event.assert_not_called()


def test_disable_returning_to_vr_without_estop_does_not_emit_safety_stop():
    runtime = snapshot(
        False,
        source='vr',
        safety_reason='',
        ownership={'state': 'OFF', 'reason': 'session disabled; output remains closed'},
    )
    runtime.vr.send_event.assert_not_called()


def test_unknown_or_stopped_bridge_does_not_clear_headset():
    for enabled, state in [(None, 'running'), (True, 'error'), (True, 'stopped')]:
        snapshot(enabled, state).vr.send_event.assert_not_called()


@pytest.mark.parametrize('ownership_state', ['TAKEOVER', 'RETURNING'])
def test_dagger_handover_does_not_emit_false_safety_stop(ownership_state):
    runtime = snapshot(False, ownership={'state': ownership_state, 'reason': 'manual request'})
    runtime.vr.send_event.assert_not_called()


@pytest.mark.parametrize('ownership_state,reason', [
    ('HOLD', 'VR controller B button pressed'),
    ('FAULT', 'teleop input timeout'),
    ('ESTOP', 'dashboard emergency stop'),
])
def test_real_ownership_stop_states_still_emit_safety_stop(ownership_state, reason):
    runtime = snapshot(False, ownership={'state': ownership_state, 'reason': reason})
    event = runtime.vr.send_event.call_args.args[0]
    assert event['kind'] == 'safety_stop'
    assert event['payload']['reason'] == reason


@pytest.mark.parametrize('source,expected_reason', [
    ('exoskeleton', '无法控制在外骨骼控制类型下'),
    ('motion', '无法控制在程序控制类型下'),
])
def test_non_vr_mux_source_emits_control_locked_not_safety_stop(source, expected_reason):
    runtime = snapshot(True, source=source, safety_reason='')
    event = runtime.vr.send_event.call_args.args[0]
    assert event['kind'] == 'control_locked'
    assert event['payload']['reason'] == expected_reason
    assert event['payload']['control_locked'] is True


@pytest.mark.parametrize('ownership_state', ['AUTO', 'RETURNING', 'HOLD'])
def test_non_dagger_program_ownership_emits_control_locked_not_safety_stop(ownership_state):
    runtime = snapshot(
        True,
        safety_reason='',
        ownership={
            'state': ownership_state,
            'dagger_enabled': False,
            'reason': 'explicit start',
        },
    )
    event = runtime.vr.send_event.call_args.args[0]
    assert event['kind'] == 'control_locked'
    assert event['payload']['reason'] == '无法控制在程序控制类型下'
    assert event['payload']['control_locked'] is True


def test_dagger_enabled_auto_does_not_auto_send_udp_safety_resume():
    runtime = snapshot(
        True,
        safety_reason='',
        ownership={
            'state': 'AUTO',
            'dagger_enabled': True,
            'reason': 'explicit start',
        },
    )
    runtime.vr.send_event.assert_not_called()


@pytest.mark.parametrize('source,expected_notice', [
    ('vr', None),
    ('exoskeleton', '无法控制在外骨骼控制类型下'),
])
def test_dashboard_resume_never_sends_udp_safety_resume(source, expected_notice):
    runtime = SimpleNamespace(
        _stopping=False,
        _safety_reason='stopped',
        _operator_button_claim=None,
        _vr_release_receipt=None,
        control_runtime=None,
        player=None,
        config={'safety': {'stop_topic': '/control/emergency_stop'}, 'ros': {'command_mux': {'source': source}}},
        ros=SimpleNamespace(
            isolated_control_process=False,
            ownership=SimpleNamespace(active=False),
            _command_source=source,
            set_command_output_enabled=Mock(),
            publish=Mock(),
        ),
        vr=Mock(),
        emit=Mock(),
    )
    assert MiddlewareRuntime._on_safety_resume(runtime, 'dashboard safety resume') is True
    runtime.ros.set_command_output_enabled.assert_called_once_with(True)
    emit_event, emit_outputs = runtime.emit.call_args.args
    assert emit_event['kind'] == 'safety_resume'
    assert emit_outputs == ['websocket']
    if expected_notice is None:
        runtime.vr.send_event.assert_not_called()
    else:
        vr_event = runtime.vr.send_event.call_args.args[0]
        assert vr_event['kind'] == 'control_locked'
        assert vr_event['payload']['reason'] == expected_notice


def test_vr_initiated_resume_in_vr_mode_emits_udp_safety_resume():
    runtime = SimpleNamespace(
        _stopping=False,
        _safety_reason='stopped',
        _operator_button_claim=None,
        _vr_release_receipt=None,
        control_runtime=None,
        player=None,
        config={'safety': {'stop_topic': '/control/emergency_stop'}, 'ros': {'command_mux': {'source': 'vr'}}},
        ros=SimpleNamespace(
            isolated_control_process=False,
            ownership=SimpleNamespace(active=False),
            _command_source='vr',
            set_command_output_enabled=Mock(),
            publish=Mock(),
        ),
        vr=Mock(),
        emit=Mock(),
    )
    assert MiddlewareRuntime._on_safety_resume(runtime, 'VR controller A button pressed') is True
    emit_event, emit_outputs = runtime.emit.call_args.args
    assert emit_event['kind'] == 'safety_resume'
    assert emit_outputs == ['websocket', 'udp']
