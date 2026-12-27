"""High-rate sensor events must not consume log capacity or rescan saved files."""
import threading
import time

from middleware.core.diagnostic_logs import DiagnosticLogs


def test_ignored_telemetry_leaves_capacity_for_actual_fault(tmp_path):
    service = DiagnosticLogs(tmp_path, queue_size=1)
    # Freeze the worker, as with a slow disk: ignored traffic cannot fill it.
    for _ in range(5000):
        assert service.emit({'kind': 'ros_message', 'payload': {'data': 'not a log'}})
    assert service._queue.empty()
    assert service.log('error', 'original control fault')
    assert service._dropped == 0
    service.start()
    service.close()
    entries = service.snapshot(priority=False)['entries']
    assert len(entries) == 1
    assert entries[0]['message'] == 'original control fault'


def test_actual_log_burst_does_not_poll_journald_per_event(tmp_path, monkeypatch):
    service = DiagnosticLogs(tmp_path, queue_size=256, poll_interval=.25)
    calls = []
    consumed = threading.Event()
    original = service._append

    def append(entry, **kwargs):
        original(entry, **kwargs)
        if entry and entry.get('message') == 'log 99':
            consumed.set()

    monkeypatch.setattr(service, '_append', append)
    monkeypatch.setattr(service, '_poll_journald', lambda: calls.append(time.monotonic()))
    for i in range(100):
        assert service.log('info', f'log {i}')
    service.start()
    try:
        assert consumed.wait(3)
        assert len(service.snapshot(limit=200, priority=False)['entries']) == 100
    finally:
        service.close()
    # This is a cadence invariant, independent of the test machine's speed.
    assert all(b-a >= service.poll_interval*.95 for a, b in zip(calls, calls[1:]))


def test_default_journald_poll_cadence_is_decoupled_from_fast_queue_interval(tmp_path, monkeypatch):
    monkeypatch.delenv('HC_DIAGNOSTIC_JOURNALD_POLL_INTERVAL', raising=False)
    service = DiagnosticLogs(tmp_path)
    assert service.poll_interval == 0.25
    assert service.journald_poll_interval >= 2.0
    assert service.journald_status()['poll_interval'] == service.journald_poll_interval

    # Fast unit-test poll_interval (<0.25) keeps tests responsive unless overridden.
    fast = DiagnosticLogs(tmp_path, poll_interval=0.02)
    assert fast.journald_poll_interval == 0.02

    # Environment variable overrides default journald poll interval.
    monkeypatch.setenv('HC_DIAGNOSTIC_JOURNALD_POLL_INTERVAL', '3.0')
    env_svc = DiagnosticLogs(tmp_path)
    assert env_svc.journald_poll_interval == 3.0

    # Explicit journald_poll_interval parameter wins over env and governs worker cadence.
    custom = DiagnosticLogs(tmp_path, poll_interval=0.02, journald_poll_interval=0.16)
    assert custom.journald_poll_interval == 0.16
    poll_times = []
    monkeypatch.setattr(custom, '_poll_journald', lambda: poll_times.append(time.monotonic()))
    custom.start()
    try:
        time.sleep(0.26)
    finally:
        custom.close()
    assert 1 <= len(poll_times) <= 3
    assert all(b - a >= 0.14 for a, b in zip(poll_times, poll_times[1:]))
