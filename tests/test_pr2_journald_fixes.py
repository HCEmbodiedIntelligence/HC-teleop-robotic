"""Regression tests for PR 9: journald initial poll --lines=+N and query cursor consistency."""
from __future__ import annotations

import json
import os
import shutil
import time
from types import SimpleNamespace

import pytest

from middleware.core.diagnostic_logs import JournaldLogSource, JournaldWriter


def _jrow(cursor: str, ts_us: int, prio: int, msg: str, *, ident: str = 'hc-middleware', unit: str = 'hc-teleop.service') -> str:
    return json.dumps({
        '__CURSOR': cursor,
        '__REALTIME_TIMESTAMP': str(ts_us),
        'PRIORITY': str(prio),
        '_SYSTEMD_UNIT': unit,
        'SYSLOG_IDENTIFIER': ident,
        'MESSAGE': msg,
    })


def test_initial_poll_uses_forward_lines_and_drains_startup_backlog():
    now_us = int(time.time() * 1_000_000)
    all_rows = [
        _jrow(f's=boot;i={i}', now_us + i * 1000, 3 if i in (0, 1, 7) else 6, f'startup-msg-{i}')
        for i in range(8)
    ]
    seen_cmds: list[list[str]] = []

    def sim_journalctl(cmd: list[str]):
        seen_cmds.append(list(cmd))
        lines_arg = next((a for a in cmd if a.startswith('--lines=')), '')
        after_arg = next((a for a in cmd if a.startswith('--after-cursor=')), '')
        if after_arg:
            cur = after_arg.split('=', 1)[1]
            idx = next(i for i, r in enumerate(all_rows) if json.loads(r)['__CURSOR'] == cur)
            limit = int(lines_arg.split('=', 1)[1].lstrip('+'))
            selected = all_rows[idx + 1: idx + 1 + limit]
        else:
            raw_limit = lines_arg.split('=', 1)[1]
            if raw_limit.startswith('+'):
                limit = int(raw_limit[1:])
                selected = all_rows[:limit]
            else:
                limit = int(raw_limit)
                selected = all_rows[-limit:]
        return SimpleNamespace(returncode=0, stdout='\n'.join(selected), stderr='')

    src = JournaldLogSource(
        identifiers=['hc-middleware'],
        since_epoch=time.time() - 5.0,
        max_lines=3,
        min_level='warning',
        runner=sim_journalctl,
    )

    batch1 = src.poll()
    assert '--lines=+3' in seen_cmds[0]
    assert any(a.startswith('--since=@') for a in seen_cmds[0])
    assert [r['payload']['message'] for r in batch1] == ['startup-msg-0', 'startup-msg-1']
    assert src.has_backlog is True

    batch2 = src.poll()
    assert '--lines=3' in seen_cmds[1]
    assert '--after-cursor=s=boot;i=2' in seen_cmds[1]
    assert batch2 == []
    assert src.has_backlog is True

    batch3 = src.poll()
    assert '--after-cursor=s=boot;i=5' in seen_cmds[2]
    assert [r['payload']['message'] for r in batch3] == ['startup-msg-7']
    assert src.has_backlog is False


def test_initial_poll_falls_back_cleanly_on_older_systemd_without_plus_lines():
    now_us = int(time.time() * 1_000_000)
    seen_cmds: list[list[str]] = []

    def old_systemd_runner(cmd: list[str]):
        seen_cmds.append(list(cmd))
        if any(a.startswith('--lines=+') for a in cmd):
            return SimpleNamespace(returncode=1, stdout='', stderr="Failed to parse lines '+2': Invalid argument")
        rows = [
            _jrow('s=old;i=8', now_us, 3, 'late-error-8'),
            _jrow('s=old;i=9', now_us + 1000, 3, 'late-error-9'),
        ]
        return SimpleNamespace(returncode=0, stdout='\n'.join(rows), stderr='')

    src = JournaldLogSource(
        identifiers=['hc-middleware'],
        since_epoch=time.time() - 5.0,
        max_lines=2,
        min_level='warning',
        runner=old_systemd_runner,
    )
    batch1 = src.poll()
    assert len(seen_cmds) == 2
    assert '--lines=+2' in seen_cmds[0]
    assert '--lines=2' in seen_cmds[1]
    assert [r['payload']['message'] for r in batch1] == ['late-error-8', 'late-error-9']
    # Fallback jumped to the tail, so has_backlog must be False (no wasted immediate repoll).
    assert src.has_backlog is False
    assert src._supports_forward_lines is False


def test_initial_poll_live_systemd_journald_preserves_early_startup_errors():
    if not (os.path.exists('/run/systemd/journal/socket') and shutil.which('journalctl')):
        pytest.skip('live systemd-journald not available')

    tag = f'hc-pr2-fwd-{int(time.time() * 1000)}'
    t0 = time.time() - 2.0
    writer = JournaldWriter(enabled=True, identifier=tag)
    try:
        for idx in range(6):
            ok = writer.write(
                {
                    'level': 'error',
                    'source': 'middleware',
                    'subsystem': 'middleware',
                    'kind': 'log',
                    'message': f'{tag} boot-err-{idx}',
                },
                session_id='fwdtest',
            )
            assert ok is True

        src = JournaldLogSource(identifiers=[tag], since_epoch=t0, max_lines=2, min_level='warning')
        collected: list[str] = []
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and len(collected) < 6:
            recs = src.poll()
            for r in recs:
                msg = r['payload']['message']
                if tag in msg:
                    collected.append(msg)
            if not src.has_backlog:
                time.sleep(0.05)

        if collected:
            assert collected == [f'{tag} boot-err-{idx}' for idx in range(6)]
    finally:
        writer.close()


def test_query_incremental_after_cursor_skips_fallback_and_keeps_cursor_monotonic():
    now_us = int(time.time() * 1_000_000)
    seen_cmds: list[list[str]] = []

    def incremental_runner(cmd: list[str]):
        seen_cmds.append(list(cmd))
        after_arg = next((a for a in cmd if a.startswith('--after-cursor=')), '')
        if after_arg == '--after-cursor=s=inc;i=0':
            # Page 1: 4000 routine INFO lines saturating fetch_limit.
            rows = [
                _jrow(f's=inc;i={i}', now_us + i * 10, 6, f'[INFO] tick {i}')
                for i in range(1, 4001)
            ]
            return SimpleNamespace(returncode=0, stdout='\n'.join(rows), stderr='')
        if after_arg == '--after-cursor=s=inc;i=4000':
            # Page 2: interleaved systemd-cat [ERROR] (PRIORITY=6) + native PRIORITY=3 error.
            rows = [
                _jrow('s=inc;i=4002', now_us + 4002 * 10, 6, '[ERROR] systemd-cat fault'),
                _jrow('s=inc;i=4005', now_us + 4005 * 10, 3, 'native syslog fault'),
            ]
            return SimpleNamespace(returncode=0, stdout='\n'.join(rows), stderr='')
        return SimpleNamespace(returncode=0, stdout='', stderr='')

    src = JournaldLogSource(identifiers=['hc-middleware'], runner=incremental_runner)

    page1 = src.query(scope='hc', priority='error', after_cursor='s=inc;i=0', lines=10)
    # Must NOT execute a native-priority fallback on forward after_cursor pagination.
    assert len(seen_cmds) == 1
    assert '--priority=0..6' in seen_cmds[0]
    assert page1['entries'] == []
    assert page1['cursor'] == 's=inc;i=4000'

    page2 = src.query(scope='hc', priority='error', after_cursor=page1['cursor'], lines=10)
    assert len(seen_cmds) == 2
    assert [e['message'] for e in page2['entries']] == ['[ERROR] systemd-cat fault', 'native syslog fault']
    assert page2['cursor'] == 's=inc;i=4005'


def test_query_reverse_fallback_bounds_entries_to_primary_snapshot_cursor():
    now_us = int(time.time() * 1_000_000)

    def reverse_race_runner(cmd: list[str]):
        if '--priority=0..6' in cmd:
            rows = [
                _jrow(f's=rev;i={i}', now_us - i * 100, 6, f'[INFO] flood {i}')
                for i in range(4000)
            ]
            return SimpleNamespace(returncode=0, stdout='\n'.join(rows), stderr='')
        # Native fallback returns one earlier buried error and one newly arrived error
        # strictly newer than primary snapshot (now_us).
        rows = [
            _jrow('s=rev;i=future', now_us + 2_000_000, 3, 'concurrent error newer than primary cursor'),
            _jrow('s=rev;i=buried', now_us - 5_000_000, 3, 'buried earlier error'),
        ]
        return SimpleNamespace(returncode=0, stdout='\n'.join(rows), stderr='')

    src = JournaldLogSource(identifiers=['hc-middleware'], runner=reverse_race_runner)
    res = src.query(scope='hc', priority='error', lines=10)
    assert res['cursor'] == 's=rev;i=0'
    msgs = [e['message'] for e in res['entries']]
    assert msgs == ['buried earlier error']


def test_initial_poll_does_not_double_spawn_on_unrelated_permission_error():
    seen_cmds: list[list[str]] = []

    def perm_denied_runner(cmd: list[str]):
        seen_cmds.append(list(cmd))
        return SimpleNamespace(returncode=1, stdout='', stderr='Failed to open journal: Permission denied')

    src = JournaldLogSource(
        identifiers=['hc-middleware'],
        since_epoch=time.time() - 5.0,
        max_lines=10,
        min_level='warning',
        runner=perm_denied_runner,
    )
    assert src.poll() == []
    assert len(seen_cmds) == 1
    assert '--lines=+10' in seen_cmds[0]
    assert 'Permission denied' in src.status()['last_error']


def test_query_reverse_fallback_filters_same_microsecond_and_newer_burst_before_limit():
    now_us = int(time.time() * 1_000_000)

    def burst_runner(cmd: list[str]):
        if '--priority=0..6' in cmd:
            rows = [
                _jrow(f's=burst;i={i}', now_us - i * 100, 6, f'[INFO] flood {i}')
                for i in range(4000)
            ]
            return SimpleNamespace(returncode=0, stdout='\n'.join(rows), stderr='')
        # 5 concurrent newer/same-microsecond native errors arrive ahead of the buried error
        # with limit=2: pre-limit filtering must skip all 5 and still return the buried errors.
        rows = [
            _jrow('s=burst;i=fut4', now_us + 4000, 3, 'newer-4'),
            _jrow('s=burst;i=fut3', now_us + 3000, 3, 'newer-3'),
            _jrow('s=burst;i=fut2', now_us + 2000, 3, 'newer-2'),
            _jrow('s=burst;i=fut1', now_us + 1000, 3, 'newer-1'),
            _jrow('s=burst;i=same_us', now_us, 3, 'same-microsecond-after-cursor'),
            _jrow('s=burst;i=old1', now_us - 4_000_000, 3, 'buried-1'),
            _jrow('s=burst;i=old2', now_us - 5_000_000, 3, 'buried-2'),
        ]
        return SimpleNamespace(returncode=0, stdout='\n'.join(rows), stderr='')

    src = JournaldLogSource(identifiers=['hc-middleware'], runner=burst_runner)
    res = src.query(scope='hc', priority='error', lines=2)
    assert res['cursor'] == 's=burst;i=0'
    assert [e['message'] for e in res['entries']] == ['buried-2', 'buried-1']


def test_multiline_exception_dedup_matches_error_line_not_trailing_context(tmp_path):
    import logging
    import sys
    from middleware.core.diagnostic_logs import DiagnosticLogHandler, DiagnosticLogs

    folder = tmp_path / 'runtime/teleop_logs/session_ml/middleware'
    folder.mkdir(parents=True)
    now_us = int(time.time() * 1_000_000)
    batches: list[SimpleNamespace] = []
    service = DiagnosticLogs(
        tmp_path,
        folder,
        poll_interval=0.02,
        journald_identifiers=['hc-middleware'],
        journald_runner=lambda _c: batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout=''),
    ).start()
    try:
        handler = DiagnosticLogHandler(service)
        try:
            raise ValueError('bad joint limit exceeded\nfield=shoulder_pitch')
        except ValueError:
            ei = sys.exc_info()
        handler.handle(logging.LogRecord('middleware.core.app', logging.ERROR, __file__, 1, 'op failed', (), ei))
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not service.snapshot(limit=500, priority=False)['entries']:
            time.sleep(0.02)

        batches.append(
            SimpleNamespace(
                returncode=0,
                stdout='\n'.join([
                    _jrow(
                        's=ml;i=1',
                        now_us,
                        3,
                        'Traceback (most recent call last):\n  File "x.py", line 1\nValueError: bad joint limit exceeded\nfield=shoulder_pitch',
                    ),
                    _jrow('s=ml;i=2', now_us + 1000, 3, 'distinct fatal error sentinel'),
                ]),
            )
        )
        deadline = time.monotonic() + 2.0
        entries = []
        while time.monotonic() < deadline:
            entries = service.snapshot(limit=500, priority=False)['entries']
            if any('distinct fatal error sentinel' in e['message'] for e in entries):
                break
            time.sleep(0.02)
        mw_j = [e['message'] for e in entries if str(e.get('source') or '').startswith('journald:')]
        assert len(mw_j) == 1 and 'distinct fatal error sentinel' in mw_j[0]
    finally:
        service.close()
