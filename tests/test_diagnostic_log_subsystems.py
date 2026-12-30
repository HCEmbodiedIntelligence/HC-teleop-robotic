"""Per-subsystem log sources (systemd journald + /rosout) and dashboard health cards."""
import json
import time
from types import SimpleNamespace

from middleware.core.diagnostic_logs import DiagnosticLogs, RosoutLogFilter


def wait_for(service, predicate, timeout=5.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = service.snapshot(limit=500, priority=False)
        if predicate(result):
            return result
        time.sleep(.05)
    raise AssertionError(result)


def _jline(cursor, ts, prio, message, *, unit='', ident=''):
    obj = {
        '__CURSOR': cursor,
        '__REALTIME_TIMESTAMP': str(int(ts * 1_000_000)),
        'PRIORITY': str(prio),
        'MESSAGE': message,
    }
    if unit:
        obj['_SYSTEMD_UNIT'] = unit
    if ident:
        obj['SYSLOG_IDENTIFIER'] = ident
    return json.dumps(obj)


def test_logs_are_grouped_by_subsystem_and_journald_filters_routine_info(tmp_path):
    project = tmp_path / 'project'
    session = project / 'runtime/teleop_logs/session_20261116_105459/middleware'
    session.mkdir(parents=True)
    now = time.time()
    batches = [
        SimpleNamespace(
            returncode=0,
            stdout='\n'.join([
                _jline('s=g1;i=1', now, 6, f'[INFO] [{now:.6f}] [solver]: ready', unit='user@1000.service', ident='hc-v23-solver'),
                _jline('s=g1;i=2', now, 6, f'[ERROR] [{now:.6f}] [solver]: IK rejected right arm', unit='user@1000.service', ident='hc-v23-solver'),
                _jline('s=g1;i=3', now, 4, f'[WARN] [{now:.6f}] [mw]: Emergency stop: startup', unit='user@1000.service', ident='hc-middleware'),
                _jline('s=g1;i=4', now, 6, f'[INFO] [{now:.6f}] [smoother]: stream resumed', unit='hc-x1.service', ident='hc-x1'),
                _jline('s=g1;i=5', now, 4, f'[WARN] [{now:.6f}] [smoother]: feedback tracking lag detected', unit='hc-x1.service', ident='hc-x1'),
                _jline('s=g1;i=6', now, 3, f'[ERROR] [{now:.6f}] [chassis]: SLAM Init Localization Failed', unit='hc-x1.service', ident='hc-x1'),
            ]),
        )
    ]

    def fake_runner(_cmd):
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout='')

    service = DiagnosticLogs(
        project,
        session,
        poll_interval=.02,
        journald_units=['hc-x1.service'],
        journald_identifiers=['hc-v23-solver', 'hc-middleware'],
        journald_runner=fake_runner,
    ).start()
    try:
        result = wait_for(service, lambda r: {e['source'] for e in r['entries']} >= {
            'journald:hc-v23-solver', 'journald:hc-middleware', 'journald:hc-x1.service'})
        entries = result['entries']
        hardware_entries = [e for e in entries if e['subsystem'] == 'hardware']
        assert {e['level'] for e in hardware_entries} == {'warning', 'error'}
        assert not any('stream resumed' in e['message'] for e in entries)
        assert not any('[solver]: ready' in e['message'] for e in entries)

        summary = {group['subsystem']: group for group in result['summary']}
        assert summary['control']['errors'] == 1 and summary['control']['state'] == 'error'
        assert 'IK rejected' in summary['control']['latest_error']['message']
        assert summary['middleware']['state'] == 'warning' and summary['middleware']['errors'] == 0
        assert summary['hardware']['recent_errors'] == 1
        assert [group['state'] for group in result['summary']][:2] == ['error', 'error']

        only_control = service.snapshot(subsystem='control', limit=500)
        assert {e['subsystem'] for e in only_control['entries']} == {'control'}
        # The summary describes the whole session, not the filtered view.
        assert {g['subsystem'] for g in only_control['summary']} == set(summary)
    finally:
        service.close()


def test_old_errors_are_counted_but_do_not_raise_the_alarm():
    old = time.time() - 3600
    from datetime import datetime, timezone
    stamp = datetime.fromtimestamp(old, timezone.utc).isoformat()
    groups = DiagnosticLogs._summary([
        {'id': 1, 'time': stamp, 'level': 'error', 'source': 'journald:hc-v23-solver', 'subsystem': 'control',
         'message': 'old', 'kind': 'journald'}])
    assert groups[0]['errors'] == 1
    assert groups[0]['recent_errors'] == 0
    assert groups[0]['state'] == 'warning'


def test_disk_log_files_are_not_tailed_and_failing_journalctl_is_ignored(tmp_path):
    project = tmp_path / 'project'
    session = project / 'runtime/teleop_logs/session_no_tail'
    (session / 'control').mkdir(parents=True)
    (session / 'middleware').mkdir(parents=True)
    (session / 'control/v23_solver.log').write_text('[ERROR] stale file on disk must never be tailed\n')
    (session / 'middleware/middleware.log').write_text('[ERROR] middleware file must never be tailed\n')

    def failing_runner(_cmd):
        return SimpleNamespace(returncode=1, stdout='', stderr='journal unavailable')

    service = DiagnosticLogs(
        project,
        session / 'middleware',
        poll_interval=.02,
        journald_units=['hc-x1.service'],
        journald_runner=failing_runner,
    ).start()
    try:
        service.log('warning', 'structured in-process warning')
        result = wait_for(service, lambda r: any('structured in-process warning' in e['message'] for e in r['entries']))
        assert {e['subsystem'] for e in result['entries']} == {'middleware'}
        assert not any('must never be tailed' in e['message'] for e in result['entries'])
    finally:
        service.close()


def test_journald_starts_at_session_epoch_with_zero_backfill_by_default(tmp_path):
    project = tmp_path / 'project'
    session = project / 'runtime/teleop_logs/session_20261123_092058/middleware'
    session.mkdir(parents=True)
    seen_cmds = []
    now = time.time()
    batches = [
        SimpleNamespace(returncode=0, stdout=''),
        SimpleNamespace(
            returncode=0,
            stdout=_jline(
                's=fresh1;i=1',
                now + 1.0,
                4,
                f'[hc_tj_marvin_bridge_node-1] [WARN] [{now:.6f}] [bridge]: fresh current warning',
                unit='hc-x1.service',
                ident='hc-hardware',
            ),
        ),
    ]

    def fake_runner(cmd):
        seen_cmds.append(list(cmd))
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout='')

    service = DiagnosticLogs(
        project,
        session,
        poll_interval=.02,
        journald_units=['hc-x1.service'],
        journald_runner=fake_runner,
    ).start()
    try:
        result = wait_for(service, lambda r: any('fresh current warning' in e['message'] for e in r['entries']))
        # Initial poll starts at >= _started_at - 1s (default grace is 0s, never 300s backfill).
        since_args = [a for a in seen_cmds[0] if a.startswith('--since=@')]
        assert len(since_args) == 1
        since_val = int(since_args[0].split('@', 1)[1])
        assert abs(since_val - int(service._started_at)) <= 1
        summary = {group['subsystem']: group for group in result['summary']}
        assert summary['hardware']['warnings'] == 1
        assert summary['hardware']['latest_warning'] is not None
        assert 'fresh current warning' in summary['hardware']['latest_warning']['message']
    finally:
        service.close()


def test_ansi_codes_are_stripped_from_journald_and_byte_array_messages(tmp_path):
    project = tmp_path / 'project'
    session = project / 'runtime/teleop_logs/session_ansi/middleware'
    session.mkdir(parents=True)
    now = time.time()
    byte_msg = list('\x1b[1;33m[HC-Control WARN]\x1b[0m byte array warning'.encode('utf-8'))
    batches = [
        SimpleNamespace(
            returncode=0,
            stdout='\n'.join([
                _jline('s=a1;i=1', now, 4, '\x1b[1;34m[HC-Control]\x1b[0m colored warning', ident='hc-control'),
                json.dumps({
                    '__CURSOR': 's=a1;i=2',
                    '__REALTIME_TIMESTAMP': str(int(now * 1_000_000)),
                    'PRIORITY': '4',
                    'SYSLOG_IDENTIFIER': 'hc-control',
                    'MESSAGE': byte_msg,
                }),
            ]),
        )
    ]

    def fake_runner(_cmd):
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout='')

    service = DiagnosticLogs(
        project,
        session,
        poll_interval=.02,
        journald_identifiers=['hc-control'],
        journald_runner=fake_runner,
    ).start()
    try:
        result = wait_for(service, lambda r: any('byte array warning' in e['message'] for e in r['entries']))
        assert any('[HC-Control] colored warning' in e['message'] for e in result['entries'])
        assert all('\x1b[' not in e['message'] for e in result['entries'])
    finally:
        service.close()


def test_rosout_filter_captures_inference_fault_clipping_and_skips_local_nodes(tmp_path):
    now_box = [100.0]
    filt = RosoutLogFilter(clock=lambda: now_box[0])
    # Local nodes captured via journald/in-process diagnostics must be skipped to prevent duplication.
    assert filt.process('hc_robot_vr_teleop', 40, 'Teleop disabled by emergency stop') == []
    assert filt.process('hc_tj_marvin_bridge', 30, 'Marvin SDK warning') == []
    assert filt.process('_ros2cli_daemon_13_abc', 40, 'cli error') == []

    # Exact [motion-diag] INFO heartbeat carrying a latched inference fault.
    fault_text = (
        'inference/protocol failure: first action jumps 0.021554 rad from feedback; '
        'limit is 0.020000 rad; joint=Joint7_R target_rad=-0.107931 feedback_rad=-0.086377'
    )
    diag_msg = '[motion-diag] ' + json.dumps({
        'inference_wait': 'fault', 'control_wait': 'disabled_or_fault',
        'fault': fault_text, 'feedback_pause': None, 'max_clip_rad': 0.0,
        'ownership_timing_rejections': 0, 'allowed': True, 'gate_reason': '',
    })
    first = filt.process('holobrain_hc_tj_async_client_32b8618a', 20, diag_msg, stamp_sec=1795417381, stamp_nanosec=0)
    assert len(first) == 1
    assert first[0]['kind'] == 'inference_fault'
    assert first[0]['subsystem'] == 'inference'
    assert first[0]['source'] == 'inference/holobrain_hc_tj_async_client'
    assert first[0]['payload']['level'] == 'error'
    assert 'Joint7_R' in first[0]['payload']['message']

    # Repeated 1 Hz heartbeats with the same latched fault must not spam.
    now_box[0] += 1.0
    assert filt.process('holobrain_hc_tj_async_client_32b8618a', 20, diag_msg, stamp_sec=1795417382) == []

    # Normal 100 Hz micro-smoothing (< 0.05 rad, e.g. 0.0068 or 0.049 rad) must NOT trigger a warning.
    now_box[0] += 1.0
    micro_smooth_msg = '[motion-diag] ' + json.dumps({
        'fault': None, 'feedback_pause': None, 'max_clip_rad': 0.0068,
        'ownership_timing_rejections': 0, 'allowed': True, 'gate_reason': '',
    })
    only_recovered = filt.process('holobrain_hc_tj_async_client_32b8618a', 20, micro_smooth_msg, stamp_sec=1795417383)
    assert [e['kind'] for e in only_recovered] == ['inference_recovered']

    near_threshold_msg = '[motion-diag] ' + json.dumps({
        'fault': None, 'feedback_pause': None, 'max_clip_rad': 0.0499,
        'ownership_timing_rejections': 0, 'allowed': True, 'gate_reason': '',
    })
    assert filt.process('holobrain_hc_tj_async_client_32b8618a', 20, near_threshold_msg, stamp_sec=1795417384) == []

    # Significant action rate-limiting (>= 0.05 rad) reported inside [motion-diag] surfaces as warning.
    clip_msg = '[motion-diag] ' + json.dumps({
        'fault': None, 'feedback_pause': None, 'max_clip_rad': 0.125,
        'ownership_timing_rejections': 0, 'allowed': True, 'gate_reason': '',
    })
    clip_events = filt.process('holobrain_hc_tj_async_client_32b8618a', 20, clip_msg, stamp_sec=1795417385)
    kinds = {e['kind']: e for e in clip_events}
    assert 'inference_clip' in kinds
    assert kinds['inference_clip']['payload']['level'] == 'warning'
    assert 'inference action rate-limited: max_clip_rad=0.1250 rad' == kinds['inference_clip']['payload']['message']

    # Direct remote ROS2 ERROR/WARN logs are also captured and deduplicated.
    now_box[0] += 10.0
    direct = filt.process('holobrain_hc_tj_async_client_32b8618a', 40, 'inference HTTP request timed out')
    assert len(direct) == 1 and direct[0]['kind'] == 'rosout' and direct[0]['payload']['level'] == 'error'
    assert filt.process('holobrain_hc_tj_async_client_32b8618a', 40, 'inference HTTP request timed out') == []

    # End-to-end ingestion into DiagnosticLogs creates an explicit inference incident and card.
    service = DiagnosticLogs(tmp_path, poll_interval=.02).start()
    try:
        for ev in first + only_recovered + clip_events:
            service.emit(ev)
        result = wait_for(service, lambda r: any(e['kind'] == 'inference_clip' for e in r['entries']))
        assert any(i['subsystem'] == 'inference' and i['relation'] == 'explicit' and 'Joint7_R' in i['root_message']
                   for i in result['incidents'])
        summary = {g['subsystem']: g for g in result['summary']}
        assert summary['inference']['errors'] == 1
        assert summary['inference']['warnings'] == 1
    finally:
        service.close()
