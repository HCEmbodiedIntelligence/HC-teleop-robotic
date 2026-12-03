"""Stop-only handoff receipts. All control output and hardware feedback are fakes."""
from multiprocessing import Value
from types import SimpleNamespace
from threading import Event, RLock
import time
from unittest.mock import Mock

import pytest
from middleware.core.control.control_worker import ControlWorkerHost
from middleware.core.control.safety_controller import SafetyController
from middleware.core.media.vr_gateway import VrGateway


def rig():
    core = ControlWorkerHost.__new__(ControlWorkerHost)
    core.channels = {"boot": "boot1", "parent_generation": Value("q", 0), "failure_stop": Event()}
    core.applied_parent = 0
    core.owner = SimpleNamespace(active=False)
    core.config = {}
    core._vr_release_fence = None
    bridge = core.bridge = SimpleNamespace(_output_epoch=18, _command_output_enabled=True, _replay_active=False,
                                           _command_source="vr", _ready_locked=Mock(return_value=True))
    def stop(topic, reason):
        bridge._command_output_enabled = False
        bridge._output_epoch += 1
        return True
    bridge._revoke_locked = lambda: setattr(bridge, "_output_epoch", bridge._output_epoch + 1)
    def set_output(value):
        bridge._revoke_locked()
        bridge._command_output_enabled = value
    bridge.set_command_output_enabled = Mock(side_effect=set_output)
    bridge.publish = Mock(return_value=True)
    core.owner.snapshot = Mock(return_value={})
    bridge.emergency_stop = Mock(side_effect=stop)
    bridge._actor_flush_commands = Mock()
    proxy = SimpleNamespace(isolated_control_process=True, authorization_fence=core.fence,
                            pause_on_vr_release=lambda expected_fence: core.dispatch(
                                {"op": "pause_on_vr_release", "fence": expected_fence}))
    runtime = SimpleNamespace(ros=proxy, _safety_event_lock=RLock(), _safety_reason="",
                              _safety_event_generation=4, _vr_release_receipt=None)
    proxy.consume_vr_release = lambda deadline, expected_fence: core.dispatch(
        {"op": "consume_vr_release", "args": [deadline], "fence": expected_fence})
    runtime.emit = Mock()
    runtime._on_safety_event = Mock(side_effect=lambda reason, force: bridge.emergency_stop("/stop", reason))
    runtime.vr = active_source(runtime)
    runtime.vr._active_peer = None
    return core, runtime


def active_source(runtime):
    gateway = VrGateway({"exclusive_mode": True, "pose_timeout_ms": 200},
                        Mock(), Mock(), Mock())
    gateway._active_peer = ("192.0.2.7", 1111)
    gateway._lease_expires_at = time.monotonic()+2
    gateway._last_owner_sample = ("192.0.2.7", time.monotonic())
    gateway.on_owner_release = Mock(side_effect=lambda: SafetyController.pause_on_vr_release(runtime))
    return gateway


def test_only_owner_release_confirms_a_new_software_stop_once():
    core, runtime = rig()
    gateway = active_source(runtime)
    assert not gateway._release_owner(("192.0.2.8", 1111))
    assert gateway._release_owner(("192.0.2.7", 2222))
    assert gateway._active_peer is None
    assert not core.bridge._command_output_enabled
    assert core.current_vr_release_receipt() == ("boot1", 0, 19)
    assert SafetyController.current_vr_release_receipt(runtime) == (5, ("boot1", 0, 19))
    assert not gateway._release_owner(("192.0.2.7", 2222))
    core.bridge.emergency_stop.assert_called_once()
    core.bridge._actor_flush_commands.assert_called_once()


@pytest.mark.parametrize("change", ["expired", "no_pose", "other_pose", "stale", "proxy"])
def test_unproved_native_release_never_mints_receipt(change):
    core, runtime = rig()
    gateway = active_source(runtime)
    if change == "expired":
        gateway._lease_expires_at = time.monotonic() - 1
    elif change == "no_pose":
        gateway._last_owner_sample = None
    elif change == "other_pose":
        gateway._last_owner_sample = ("192.0.2.8", time.monotonic())
    elif change == "stale":
        gateway._last_owner_sample = ("192.0.2.7", time.monotonic()-2)
    else:
        gateway._active_peer = ("127.0.0.2", 1111)
        gateway._last_owner_sample = ("127.0.0.2", time.monotonic())
    assert not gateway._release_owner(gateway._active_peer)
    gateway.on_owner_release.assert_not_called()
    assert core.current_vr_release_receipt() is None


@pytest.mark.parametrize("condition", ["hardware", "source", "replay", "intervention", "already_stopped",
                                       "startup", "dashboard", "revoke_pending", "shutdown"])
def test_existing_interlocks_cannot_be_reclassified(condition):
    core, runtime = rig()
    bridge = core.bridge
    if condition == "hardware":
        bridge._ready_locked.return_value = False
    elif condition == "source":
        bridge._command_source = "motion"
    elif condition == "replay":
        bridge._replay_active = True
    elif condition == "intervention":
        core.owner.active = True
    elif condition == "already_stopped":
        bridge._command_output_enabled = False
    elif condition == "revoke_pending":
        core.channels["parent_generation"].value += 1
    elif condition == "shutdown":
        runtime._stopping = True
    else:
        runtime._safety_reason = condition
    assert not SafetyController.pause_on_vr_release(runtime)
    bridge.emergency_stop.assert_not_called()
    assert core.current_vr_release_receipt() is None
    assert SafetyController.current_vr_release_receipt(runtime) is None


@pytest.mark.parametrize("barrier", ["core", "parent", "boot", "failure", "hardware_loss"])
def test_new_stop_fault_or_boot_invalidates_previously_issued_receipt(barrier):
    core, runtime = rig()
    assert SafetyController.pause_on_vr_release(runtime)
    if barrier in ("core", "hardware_loss"):
        core.bridge._output_epoch += 1   # real bridge revokes even while output is stopped
        core.bridge._ready_locked.return_value = barrier != "hardware_loss"
    elif barrier == "parent":
        core.channels["parent_generation"].value += 1
    elif barrier == "boot":
        core.channels["boot"] = "boot2"
    else:
        core.channels["failure_stop"].set()
        runtime.ros.authorization_fence = lambda: ("boot1", -1, -1)
    assert core.current_vr_release_receipt() is None
    assert SafetyController.current_vr_release_receipt(runtime) is None


def test_concurrent_dashboard_stop_wins_over_release():
    core, runtime = rig()
    def external_stop():
        core.channels["parent_generation"].value += 1
        runtime._safety_event_generation += 1
        runtime._safety_reason = "local dashboard"
    core.bridge._actor_flush_commands.side_effect = external_stop
    assert not SafetyController.pause_on_vr_release(runtime)
    assert runtime._safety_reason == "local dashboard"
    assert SafetyController.current_vr_release_receipt(runtime) is None
    assert not core.bridge._command_output_enabled


def test_no_receipt_without_confirmed_stop():
    core, runtime = rig()
    core.bridge.emergency_stop.side_effect = lambda *args: False
    assert not SafetyController.pause_on_vr_release(runtime)
    assert SafetyController.current_vr_release_receipt(runtime) is None


def test_only_fresh_authorized_explicit_a_can_consume_and_only_once():
    core, runtime = rig()
    deadline = time.monotonic()+1
    assert SafetyController.operator_button(runtime, "B", deadline, lambda: True)[0]
    origin = runtime._vr_release_at
    for fresh, allowed in [(origin-.01, True), (origin+.001, False)]:
        assert not SafetyController.operator_button(runtime, "A", deadline, lambda: allowed, earliest=fresh)[0]
        core.bridge.set_command_output_enabled.assert_not_called()
    assert SafetyController.operator_button(runtime, "A", deadline, lambda: True, earliest=time.monotonic())[0]
    core.bridge.set_command_output_enabled.assert_called_once_with(True)
    assert not SafetyController.operator_button(runtime, "A", deadline, lambda: True, earliest=time.monotonic())[0]
    assert not SafetyController.current_vr_release_receipt(runtime)


def test_direct_headset_keeps_slot_and_does_not_share_resume_with_remote_owner():
    core, runtime = rig()
    gateway = active_source(runtime)
    runtime.vr = gateway
    assert gateway._release_owner(gateway._active_peer)
    gateway._active_peer = ("192.0.2.8", 5555)
    accepted, _ = SafetyController.operator_button(runtime, "A", time.monotonic()+1,
                                                   lambda: True, earliest=time.monotonic())
    assert not accepted
    core.bridge.set_command_output_enabled.assert_not_called()


def test_parent_losing_lease_while_actor_reply_in_flight_restops():
    core, runtime = rig()
    allowed = [True]
    assert SafetyController.pause_on_vr_release(runtime)
    core.bridge._actor_flush_commands.side_effect = lambda: allowed.__setitem__(0, False)
    result = SafetyController.operator_button(runtime, "A", time.monotonic()+1,
                                             lambda: allowed[0], earliest=time.monotonic())
    assert not result[0]
    assert not core.bridge._command_output_enabled
    runtime._on_safety_event.assert_called_once()
    assert core.current_vr_release_receipt() is None


@pytest.mark.parametrize("condition", ["deadline", "other_source", "fresh_local_stop", "hardware_fault",
                                       "replay", "model_owner"])
def test_no_internal_consume_without_current_actor_receipt_and_interlocks(condition):
    core, runtime = rig()
    assert SafetyController.pause_on_vr_release(runtime)
    fence = core.fence()
    deadline = time.monotonic() + (1 if condition != "deadline" else -1)
    if condition == "other_source":
        core.bridge._command_source = "motion"
    elif condition == "fresh_local_stop":
        core.channels["parent_generation"].value += 1
    elif condition == "hardware_fault":
        core.bridge._ready_locked.return_value = False
    elif condition == "replay":
        core.bridge._replay_active = True
    elif condition == "model_owner":
        core.owner.active = True
    with pytest.raises((ValueError, RuntimeError)):
        core.dispatch({"op": "consume_vr_release", "args": [deadline], "fence": fence})
    core.bridge.set_command_output_enabled.assert_not_called()


@pytest.mark.parametrize("port_kind", ["pose_port", "discovery_port"])
def test_native_udp_release_on_both_sockets_stops_fake_core_once(port_kind):
    import socket
    from test_exclusive_session import make_dummy_pose_packet
    from middleware.core.protocol import RELEASE_REQUEST

    core, runtime = rig()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as a, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as b:
        a.bind(("127.0.0.1", 0))
        b.bind(("127.0.0.1", 0))
        ports = {"pose_port": a.getsockname()[1], "discovery_port": b.getsockname()[1]}
    timeouts = []
    gateway = VrGateway({**ports, "listen_host": "127.0.0.1", "outbound_host": "",
                         "outbound_port": 0, "enabled": True, "pose_timeout_ms": 150,
                         "lease_timeout_s": 1, "exclusive_mode": True}, Mock(), Mock(), timeouts.append)
    runtime.vr = gateway
    gateway.on_owner_release = lambda: SafetyController.pause_on_vr_release(runtime)
    gateway.start()
    try:
        deadline = time.monotonic()+2
        while gateway.status()["state"] != "running" and time.monotonic() < deadline:
            time.sleep(.002)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as headset:
            headset.bind(("127.0.0.1", 0))
            headset.sendto(make_dummy_pose_packet(), ("127.0.0.1", ports["pose_port"]))
            while not gateway.status()["received"] and time.monotonic() < deadline:
                time.sleep(.002)
            headset.sendto(RELEASE_REQUEST, ("127.0.0.1", ports[port_kind]))
            while not SafetyController.current_vr_release_receipt(runtime) and time.monotonic() < deadline:
                time.sleep(.002)
            assert SafetyController.current_vr_release_receipt(runtime)
            time.sleep(.2)
        assert not timeouts
        assert not gateway.status()["is_locked"]
        core.bridge.emergency_stop.assert_called_once()
        core.bridge.set_command_output_enabled.assert_not_called()
    finally:
        gateway.stop()


def test_lease_loss_after_a_but_before_any_motion_stops_only_same_recovered_output():
    core, runtime = rig()
    valid = [True]
    assert SafetyController.pause_on_vr_release(runtime)
    assert SafetyController.operator_button(runtime, "A", time.monotonic()+1,
                                            lambda: valid[0], earliest=time.monotonic())[0]
    assert runtime.vr._active_peer is None
    SafetyController.revoke_operator_button(runtime)
    runtime._on_safety_event.assert_not_called()
    valid[0] = False
    SafetyController.revoke_operator_button(runtime)
    assert not core.bridge._command_output_enabled
    SafetyController.revoke_operator_button(runtime)
    runtime._on_safety_event.assert_called_once()


def test_new_local_source_epoch_is_never_stopped_by_old_remote_lease():
    core, runtime = rig()
    valid = [True]
    assert SafetyController.pause_on_vr_release(runtime)
    assert SafetyController.operator_button(runtime, "A", time.monotonic()+1,
                                            lambda: valid[0], earliest=time.monotonic())[0]
    core.bridge._command_source = "motion"
    core.bridge._output_epoch += 1
    valid[0] = False
    SafetyController.revoke_operator_button(runtime)
    runtime._on_safety_event.assert_not_called()
