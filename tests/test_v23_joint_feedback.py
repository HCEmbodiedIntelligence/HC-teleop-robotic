"""Joint feedback policy and pending-transition diagnostics without any ROS context."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest


ENV = "HC_V23_JOINT_FEEDBACK_QOS"


@pytest.mark.parametrize(
    "value,expected",
    [(None, "reliable"), ("", "reliable"), ("  \t", "reliable"),
     (" ReLiAbLe ", "reliable"), (" best_EFFORT ", "best_effort")],
)
def test_full_body_feedback_mode(monkeypatch, value, expected):
    from adapters.core.joint_feedback import feedback_qos_mode

    if value is None:
        monkeypatch.delenv(ENV, raising=False)
    else:
        monkeypatch.setenv(ENV, value)
    assert feedback_qos_mode("v23", True) == expected


@pytest.mark.parametrize("backend,full_body", [("motion", True), ("generic", True), ("v23", False)])
def test_unsupported_paths_ignore_the_override(monkeypatch, backend, full_body):
    from adapters.core.joint_feedback import feedback_qos_mode

    for value in ("best_effort", "typo"):
        monkeypatch.setenv(ENV, value)
        assert feedback_qos_mode(backend, full_body) is None


def test_unknown_feedback_mode_refuses_startup(monkeypatch):
    from adapters.core.joint_feedback import feedback_qos_mode

    monkeypatch.setenv(ENV, "best-effort")
    with pytest.raises(ValueError, match=ENV):
        feedback_qos_mode("v23", True)


@pytest.fixture
def node():
    return SimpleNamespace(
        backend="v23", cpp_full_body_active=True,
        joint_state_source_ns=1_000_000_000, joint_state_stamp=1.0,
        control={"joint_state_timeout": 0.5}, joint_state={"L": 0, "R": 0},
        _homing_joint_names=lambda: ["L", "R"],
        _monotonic=Mock(return_value=1.125), get_logger=Mock(),
        source_cutoff_ns=1_380_153_000,
    )


@pytest.mark.parametrize(
    "source_age_ns,receive_age,missing,reason",
    [(380_153_000, 0.125, False, "stale_source"),
     (-50_000_001, 0.125, False, "future_source"),
     (250_000_000, 0.501, False, "receive_timeout"),
     (-50_000_000, 0.5, True, "missing_joints")],
)
def test_failure_details(node, source_age_ns, receive_age, missing, reason):
    from adapters.core.joint_feedback import warn_feedback_pending

    node.source_cutoff_ns = node.joint_state_source_ns + source_age_ns
    node._monotonic.return_value = node.joint_state_stamp + receive_age
    if missing:
        del node.joint_state["L"]
    warn_feedback_pending(node)
    text = node.get_logger().warning.call_args.args[0]
    assert f"reason={reason}" in text
    assert f"source_age_ms={source_age_ns / 1e6:.3f}" in text
    assert f"receive_age_ms={receive_age * 1000:.3f}" in text
    assert f"missing={'L' if missing else '-'}" in text


def test_warning_is_throttled_per_node(node):
    from adapters.core.joint_feedback import warn_feedback_pending

    warn_feedback_pending(node)
    node._monotonic.return_value += 1.99
    warn_feedback_pending(node)
    assert node.get_logger().warning.call_count == 1
    node._monotonic.return_value += 0.02
    warn_feedback_pending(node)
    assert node.get_logger().warning.call_count == 2


def test_logger_failure_cannot_interrupt_feedback_recovery(node):
    from adapters.core.joint_feedback import warn_feedback_pending

    node.get_logger().warning.side_effect = RuntimeError("logger unavailable")
    warn_feedback_pending(node)
    node.get_logger().warning.assert_called_once()


def test_warning_uses_one_feedback_snapshot(node):
    from contextlib import contextmanager
    from adapters.core.joint_feedback import warn_feedback_pending

    @contextmanager
    def state_lock():
        yield
        # A new feedback callback can run as soon as the lock is released.
        node.joint_state_source_ns = 1_380_000_000
        node.joint_state = {}

    node._command_state_lock = state_lock()
    warn_feedback_pending(node)
    assert node.joint_state_source_ns == 1_380_000_000
    text = node.get_logger().warning.call_args.args[0]
    assert "reason=stale_source" in text
    assert "source_ns=1000000000" in text
    assert "missing=-" in text
