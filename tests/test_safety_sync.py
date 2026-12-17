import pytest
from types import SimpleNamespace
from unittest.mock import Mock
from middleware.core.app import MiddlewareRuntime


def snapshot(enabled, state='running', ownership=None, source='vr'):
    runtime = SimpleNamespace(
        ros=Mock(), vr=Mock(), _safety_reason='no VR pose data for 602 ms')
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


def test_normal_state_repairs_headset_latch_without_enabling_robot():
    runtime = snapshot(True)
    assert runtime.vr.send_event.call_args.args[0]['kind'] == 'safety_resume'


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
def test_non_vr_mux_source_emits_control_type_lock_even_when_output_enabled(source, expected_reason):
    runtime = snapshot(True, source=source)
    event = runtime.vr.send_event.call_args.args[0]
    assert event['kind'] == 'safety_stop'
    assert event['payload']['reason'] == expected_reason
    assert event['payload']['control_locked'] is True


@pytest.mark.parametrize('ownership_state', ['AUTO', 'RETURNING', 'HOLD'])
def test_non_dagger_program_ownership_locks_vr_with_program_prompt(ownership_state):
    runtime = snapshot(
        True,
        ownership={
            'state': ownership_state,
            'dagger_enabled': False,
            'reason': 'explicit start',
        },
    )
    event = runtime.vr.send_event.call_args.args[0]
    assert event['kind'] == 'safety_stop'
    assert event['payload']['reason'] == '无法控制在程序控制类型下'
    assert event['payload']['control_locked'] is True


def test_dagger_enabled_auto_keeps_vr_unlocked_for_grip_takeover():
    runtime = snapshot(
        True,
        ownership={
            'state': 'AUTO',
            'dagger_enabled': True,
            'reason': 'explicit start',
        },
    )
    event = runtime.vr.send_event.call_args.args[0]
    assert event['kind'] == 'safety_resume'


def test_dashboard_resume_in_exoskeleton_mode_does_not_send_udp_safety_resume():
    runtime = SimpleNamespace(
        _stopping=False,
        _safety_reason='stopped',
        _operator_button_claim=None,
        _vr_release_receipt=None,
        control_runtime=None,
        player=None,
        config={'safety': {'stop_topic': '/control/emergency_stop'}, 'ros': {'command_mux': {'source': 'exoskeleton'}}},
        ros=SimpleNamespace(
            isolated_control_process=False,
            ownership=SimpleNamespace(active=False),
            _command_source='exoskeleton',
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
    vr_event = runtime.vr.send_event.call_args.args[0]
    assert vr_event['kind'] == 'safety_stop'
    assert vr_event['payload']['reason'] == '无法控制在外骨骼控制类型下'
