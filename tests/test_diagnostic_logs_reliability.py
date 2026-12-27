"""Logging must survive bad data and preserve safe, complete view cursors."""
import asyncio
import json
import logging
from pathlib import Path
import threading
import time
from types import SimpleNamespace

from aiohttp import web
from aiohttp.test_utils import make_mocked_request
import pytest

from middleware.core.diagnostic_logs import (
    DiagnosticLogHandler, DiagnosticLogs, _text, register_log_routes,
)


def wait_for(service, predicate, timeout=3):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = service.snapshot(limit=500, priority=False)
        if predicate(result):
            return result
        time.sleep(.01)
    raise AssertionError(result)


@pytest.mark.parametrize('text,secret', [
    ('password=not-for-log', 'not-for-log'),
    ('{"token":"not-for-log"}', 'not-for-log'),
    ('Authorization: Bearer not-for-log', 'not-for-log'),
    ('Authorization: Basic dXNlcjpwYXNz', 'dXNlcjpwYXNz'),
    ('--control-token not-for-log', 'not-for-log'),
    ('https://username:not-for-log@example.com/path', 'not-for-log'),
    ('[auth] LAN session token (use to log in): AbCdEf123456_SECRET_TOKEN', 'AbCdEf123456_SECRET_TOKEN'),
])
def test_secrets_are_redacted_without_formatting_errors(text, secret):
    clean = _text(text)
    assert secret not in clean
    assert '[REDACTED]' in clean


def test_secret_in_journald_keeps_worker_alive_and_never_reaches_disk(tmp_path):
    folder = tmp_path / 'runtime/teleop_logs/session_test/middleware'
    folder.mkdir(parents=True)
    # Disk .log files are never tailed; secrets arrive via systemd journald instead.
    (folder / 'middleware.log').write_text('[ERROR] ignored-disk-tail-line\n')
    now_us = str(int(time.time() * 1_000_000))
    batches = [
        SimpleNamespace(
            returncode=0,
            stdout='\n'.join([
                json.dumps({
                    '__CURSOR': 's=sec1;i=1',
                    '__REALTIME_TIMESTAMP': now_us,
                    'PRIORITY': '3',
                    'SYSLOG_IDENTIFIER': 'hc-middleware',
                    'MESSAGE': '[ERROR] Authorization: Bearer never-write-this',
                }),
                json.dumps({
                    '__CURSOR': 's=sec1;i=2',
                    '__REALTIME_TIMESTAMP': now_us,
                    'PRIORITY': '4',
                    'SYSLOG_IDENTIFIER': 'hc-middleware',
                    'MESSAGE': '[WARN] journald ready',
                }),
            ]),
        )
    ]

    def fake_runner(_cmd):
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout='')

    service = DiagnosticLogs(
        tmp_path, folder, poll_interval=.02,
        journald_identifiers=['hc-middleware'],
        journald_runner=fake_runner,
    ).start()
    try:
        wait_for(service, lambda r: len(r['entries']) >= 2)
        service.log('error', 'new error after credential line')
        result = wait_for(service, lambda r: any('new error after' in e['message'] for e in r['entries']))
        assert service._thread.is_alive()
        assert 'never-write-this' not in json.dumps(result)
        assert 'never-write-this' not in service.journal.read_text()
        assert 'ignored-disk-tail-line' not in json.dumps(result)
    finally:
        service.close()


def test_malformed_journald_record_does_not_kill_worker_or_erase_error(tmp_path, monkeypatch):
    folder = tmp_path / 'runtime/teleop_logs/session_test/middleware'
    folder.mkdir(parents=True)
    now_us = str(int(time.time() * 1_000_000))
    batches = [
        SimpleNamespace(
            returncode=0,
            stdout='\n'.join([
                json.dumps({
                    '__CURSOR': 's=bad1;i=1',
                    '__REALTIME_TIMESTAMP': now_us,
                    'PRIORITY': '3',
                    'SYSLOG_IDENTIFIER': 'hc-control',
                    'MESSAGE': '[ERROR] bad record',
                }),
                json.dumps({
                    '__CURSOR': 's=bad1;i=2',
                    '__REALTIME_TIMESTAMP': now_us,
                    'PRIORITY': '4',
                    'SYSLOG_IDENTIFIER': 'hc-control',
                    'MESSAGE': '[WARN] good record',
                }),
            ]),
        )
    ]

    def fake_runner(_cmd):
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout='')

    service = DiagnosticLogs(
        tmp_path, folder, poll_interval=.02,
        journald_identifiers=['hc-control'],
        journald_runner=fake_runner,
    )
    original = service._normalize

    def normalize(event):
        payload = event.get('payload') if isinstance(event, dict) else {}
        if isinstance(payload, dict) and 'bad record' in str(payload.get('message') or ''):
            raise ValueError('unreadable record token=private-value')
        return original(event)

    monkeypatch.setattr(service, '_normalize', normalize)
    service.start()
    try:
        wait_for(service, lambda r: r['processing_failures'] > 0)
        service.log('info', 'subsequent write succeeded')
        result = wait_for(service, lambda r: any('subsequent write' in e['message'] for e in r['entries']))
        assert service._thread.is_alive()
        assert result['persistence_error']
        assert result['processing_error']
        assert 'private-value' not in result['processing_error']
        assert service.persistence_error == ''  # Last disk write succeeded.
    finally:
        service.close()


def test_python_warning_and_standard_runtime_warning_keep_severity(tmp_path):
    service = DiagnosticLogs(tmp_path, poll_interval=.02).start()
    try:
        handler = DiagnosticLogHandler(service)
        handler.handle(logging.LogRecord('example', logging.WARNING, __file__, 1,
                                         'python warning', (), None))
        service.log('warning', 'runtime warning')
        wait_for(service, lambda r: len(r['entries']) >= 2)
        rows = service.snapshot(level='warning')['entries']
        assert len(rows) == 2 and all(r['level'] == 'warning' for r in rows)
    finally:
        service.close()


def test_unwritable_log_directory_keeps_in_memory_service_available(tmp_path, monkeypatch):
    folder = tmp_path / 'runtime/middleware_logs/denied_session'
    service = DiagnosticLogs(tmp_path, folder, poll_interval=.02)
    original_mkdir = Path.mkdir

    def deny_log_directory(path, *args, **kwargs):
        if path == folder:
            raise PermissionError('log directory is read-only')
        return original_mkdir(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'mkdir', deny_log_directory)
    assert service.start() is service
    try:
        assert service.persistence_error
        assert service.log('error', 'available without a writable journal')
        result = wait_for(service, lambda r: bool(r['entries']))
        assert service._thread.is_alive()
        assert result['entries'][0]['message'] == 'available without a writable journal'
        assert result['persistence_error']
        assert not service.journal.exists()
    finally:
        service.close()


def test_blocked_file_writer_cannot_block_producers_and_overflow_is_visible(tmp_path, monkeypatch):
    service = DiagnosticLogs(tmp_path, queue_size=1, poll_interval=.02)
    entered, release = threading.Event(), threading.Event()
    original = service._write

    def blocked_write(entry):
        if not entered.is_set():
            entered.set()
            assert release.wait(2)
        original(entry)

    monkeypatch.setattr(service, '_write', blocked_write)
    service.start()
    try:
        assert service.log('error', 'first')
        assert entered.wait(1)
        began = time.monotonic()
        assert service.log('info', 'second')
        assert not service.log('warning', 'third')
        assert time.monotonic() - began < .1
        assert service._dropped == 1
        release.set()
        result = wait_for(service, lambda r: any(e['kind'] == 'log_gap' for e in r['entries']))
        assert result['dropped'] == 1
    finally:
        release.set()
        service.close()


def test_historical_rotated_journals_keep_monotonic_unique_cursor_ids(tmp_path):
    root = tmp_path / 'runtime/teleop_logs/session_old'
    mw = root / 'middleware'
    mw.mkdir(parents=True)
    ts = '2026-12-27T01:00:00.000+00:00'
    (mw / 'diagnostic_events.jsonl.1').write_text(''.join(
        json.dumps({'id': i + 1, 'time': ts, 'level': 'info', 'source': 'middleware',
                    'subsystem': 'middleware', 'kind': 'log', 'message': f'a{i}'}) + '\n'
        for i in range(30)
    ))
    (mw / 'diagnostic_events.jsonl').write_text(''.join(
        json.dumps({'id': 31 + i, 'time': ts, 'level': 'info', 'source': 'middleware',
                    'subsystem': 'middleware', 'kind': 'log', 'message': f'b{i}'}) + '\n'
        for i in range(5)
    ))
    # Unrelated disk .log files must NOT be read as historical fallback.
    (root / 'ignored.log').write_text('[ERROR] never-read-from-disk\n')
    service = DiagnosticLogs(tmp_path, max_entries=10)
    session = service._session_id(root)
    cursor, entries = 0, []
    while True:
        page = service.snapshot(session, after=cursor, limit=3, priority=False)
        entries.extend(page['entries'])
        assert page['cursor'] > cursor
        cursor = page['cursor']
        if not page['has_more']:
            break
    assert [e['id'] for e in entries] == list(range(26, 36))
    assert [e['message'] for e in entries][-5:] == [f'b{i}' for i in range(5)]
    assert not any('never-read-from-disk' in e['message'] for e in entries)
    exported = [json.loads(line) for line in service.export(session).splitlines()]
    assert [e['id'] for e in exported] == list(range(26, 36))


def test_error_preview_is_global_filtered_and_never_skips_cursor(tmp_path):
    service = DiagnosticLogs(tmp_path, max_entries=500)
    for i in range(250):
        event = {'kind': 'log', 'source': 'control' if i == 249 else 'middleware',
                 'payload': {'level': 'error' if i == 249 else 'info', 'message': f'row-{i}'}}
        service._append(service._normalize(event), persist=False)
    first = service.snapshot(limit=10)
    assert first['cursor'] == 10 and first['has_more']
    assert [e['id'] for e in first['priority_entries']] == [250]
    assert service.snapshot(after=first['cursor'], limit=10)['cursor'] == 20
    assert service.snapshot(q='does not exist')['priority_entries'] == []
    assert service.snapshot(subsystem='hardware')['priority_entries'] == []
    assert service.snapshot(level='critical')['priority_entries'] == []


def test_rotation_restart_recovers_sanitized_journal_and_next_id(tmp_path):
    folder = tmp_path / 'runtime/middleware_logs/session_one'
    service = DiagnosticLogs(tmp_path, folder, max_bytes=512, backups=3, poll_interval=.02).start()
    for i in range(15):
        service.log('info', f'line {i} password=never-store-this')
    service.close()
    paths = sorted(folder.glob('diagnostic_events.jsonl*'))
    assert 1 < len(paths) <= 4
    assert all('never-store-this' not in path.read_text() for path in paths)
    service = DiagnosticLogs(tmp_path, folder, max_bytes=512, backups=3, poll_interval=.02).start()
    try:
        before = service.snapshot()['cursor']
        assert before == 15
        service.log('error', 'after restart')
        result = wait_for(service, lambda r: any(e['message'] == 'after restart' for e in r['entries']))
        assert result['cursor'] == 16
        assert len({e['id'] for e in result['entries']}) == len(result['entries'])
    finally:
        service.close()


def test_api_rejects_path_queries_symlink_source_and_unsafe_journal_args(tmp_path):
    async def exercise():
        root = tmp_path / 'runtime/teleop_logs/session_history'
        root.mkdir(parents=True)
        outside = tmp_path / 'private.log'
        outside.write_text('[ERROR] do-not-read-private-source\n')
        (root / 'escape.log').symlink_to(outside)
        now_us = str(int(time.time() * 1_000_000))
        seen_cmds = []

        def fake_runner(cmd):
            seen_cmds.append(list(cmd))
            return SimpleNamespace(
                returncode=0,
                stdout=json.dumps({
                    '__CURSOR': 's=j1;i=1',
                    '__REALTIME_TIMESTAMP': now_us,
                    'PRIORITY': '3',
                    'SYSLOG_IDENTIFIER': 'hc-middleware',
                    '_PID': '4321',
                    'MESSAGE': 'Authorization: Bearer leak-attempt-secret',
                }),
            )

        service = DiagnosticLogs(
            tmp_path,
            journald_identifiers=['hc-middleware'],
            journald_runner=fake_runner,
        )
        app = web.Application()
        register_log_routes(app, service)

        async def get(url):
            request = make_mocked_request('GET', url)
            route = await app.router.resolve(request)
            return await route.handler(request)

        with pytest.raises(web.HTTPBadRequest):
            await get('/api/logs?session=../../private.log')
        with pytest.raises(web.HTTPBadRequest):
            await get('/api/logs/export?session=' + str(outside))
        with pytest.raises(web.HTTPBadRequest):
            await get('/api/logs/journal?scope=invalid')
        with pytest.raises(web.HTTPBadRequest):
            await get('/api/logs/journal?scope=unit&unit=--system')
        with pytest.raises(web.HTTPBadRequest):
            await get('/api/logs/journal?after_cursor=;rm%20-rf')
        with pytest.raises(web.HTTPBadRequest):
            await get('/api/logs/journal?since=99y')
        with pytest.raises(web.HTTPForbidden):
            await get('/api/logs/journal?scope=system')
        with pytest.raises(web.HTTPForbidden):
            await get('/api/logs/journal?scope=kernel')
        with pytest.raises(web.HTTPForbidden):
            await get('/api/logs/journal?scope=unit&unit=sshd.service')
        with pytest.raises(web.HTTPForbidden):
            await get('/api/logs/journal/export?scope=system')

        response = await get('/api/logs?session=' + service._session_id(root))
        assert response.status == 200
        body = json.loads(response.text)
        assert body['entries'] == []
        assert 'do-not-read-private-source' not in json.dumps(body)

        jresp = await get('/api/logs/journal?scope=hc&priority=all&since=15m&lines=50')
        assert jresp.status == 200
        jbody = json.loads(jresp.text)
        assert jbody['available'] is True
        assert len(jbody['entries']) == 1
        assert jbody['entries'][0]['pid'] == 4321
        assert 'leak-attempt-secret' not in jresp.text
        assert '[REDACTED]' in jbody['entries'][0]['message']

        jexp = await get('/api/logs/journal/export?scope=hc')
        assert jexp.status == 200
        assert 'leak-attempt-secret' not in jexp.text
        assert '[REDACTED]' in jexp.text
    asyncio.run(exercise())


def test_journald_query_returns_newest_entries_and_isolates_poll_error():
    import os
    import shutil
    from middleware.core.diagnostic_logs import JournaldLogSource, JournaldWriter

    now_us = int(time.time() * 1_000_000)
    seen_cmds: list[list[str]] = []

    def fake_runner(cmd):
        seen_cmds.append(list(cmd))
        if '--unit-fail-boom' in cmd or '-u' in cmd and 'boom.service' in cmd:
            raise OSError('simulated journalctl failure')
        if '--reverse' in cmd:
            # Newest -> oldest from journalctl --reverse
            rows = [
                {
                    '__CURSOR': f's=rev;i={idx}',
                    '__REALTIME_TIMESTAMP': str(now_us + idx * 1000),
                    'PRIORITY': '6',
                    'SYSLOG_IDENTIFIER': 'hc-middleware',
                    'MESSAGE': f'seq-{idx} ' + ('needle' if idx in (3, 5, 7) else 'other'),
                }
                for idx in (9, 8, 7, 6, 5, 4, 3)
            ]
        else:
            # Forward after-cursor order: oldest -> newest
            rows = [
                {
                    '__CURSOR': f's=fwd;i={idx}',
                    '__REALTIME_TIMESTAMP': str(now_us + idx * 1000),
                    'PRIORITY': '6',
                    'SYSLOG_IDENTIFIER': 'hc-middleware',
                    'MESSAGE': f'seq-{idx}',
                }
                for idx in (10, 11)
            ]
        return SimpleNamespace(returncode=0, stdout='\n'.join(json.dumps(r) for r in rows))

    src = JournaldLogSource(identifiers=['hc-middleware'], since_epoch=time.time() - 60, runner=fake_runner)

    # 1. Window query without after_cursor MUST pass --reverse and return newest `lines` chronologically.
    res = src.query(scope='hc', since='15m', lines=3)
    assert '--reverse' in seen_cmds[-1]
    assert [e['message'].split()[0] for e in res['entries']] == ['seq-7', 'seq-8', 'seq-9']
    assert res['cursor'] == 's=rev;i=9'

    # 2. Substring filter `q` expands fetch_limit to 4000 and returns the newest `lines` matches chronologically.
    qres = src.query(scope='hc', since='15m', lines=2, q='needle')
    assert '--reverse' in seen_cmds[-1]
    assert '--lines=4000' in seen_cmds[-1]
    assert [e['message'].split()[0] for e in qres['entries']] == ['seq-5', 'seq-7']
    assert qres['cursor'] == 's=rev;i=9'

    # 3. Incremental cursor query MUST NOT pass --reverse.
    fres = src.query(scope='hc', after_cursor='s=rev;i=9', lines=10)
    assert '--reverse' not in seen_cmds[-1]
    assert '--after-cursor=s=rev;i=9' in seen_cmds[-1]
    assert [e['message'] for e in fres['entries']] == ['seq-10', 'seq-11']
    assert fres['cursor'] == 's=fwd;i=11'

    # 4. Failing ad-hoc query() must NOT pollute background poll() status()['last_error'].
    assert src.status()['last_error'] == ''
    src_with_boom = JournaldLogSource(
        units=['boom.service'],
        identifiers=['hc-middleware'],
        since_epoch=time.time() - 60,
        runner=fake_runner,
    )
    err_res = src_with_boom.query(scope='unit', unit='boom.service', since='15m', lines=10)
    assert 'simulated journalctl failure' in err_res['error']
    assert src_with_boom.status()['last_error'] == ''

    # 5. Live host journalctl verification: writing 6 entries and requesting lines=2 returns the NEWEST 2.
    if os.path.exists('/run/systemd/journal/socket') and shutil.which('journalctl'):
        tag = f'hc-revtest-{int(time.time() * 1000)}'
        t0 = time.time() - 2.0
        writer = JournaldWriter(enabled=True, identifier=tag)
        try:
            for idx in range(6):
                assert writer.write(
                    {'level': 'info', 'source': 'middleware', 'subsystem': 'middleware', 'kind': 'log',
                     'message': f'{tag} seq-{idx}'},
                    session_id='revtest',
                )
            live = JournaldLogSource(identifiers=[tag], since_epoch=t0)
            deadline = time.monotonic() + 2.5
            msgs: list[str] = []
            while time.monotonic() < deadline:
                out = live.query(scope='unit', unit=tag, priority='all', since='15m', lines=2)
                if out.get('error'):
                    break
                msgs = [e['message'] for e in out.get('entries', [])]
                if len(msgs) == 2 and msgs[-1].endswith('seq-5'):
                    break
                time.sleep(0.05)
            if msgs:
                assert msgs == [f'{tag} seq-4', f'{tag} seq-5']
        finally:
            writer.close()
            # Closed writer must be a safe no-op.
            assert writer.write({'level': 'info', 'source': 'middleware', 'message': 'after close'}) is False


def test_journal_stream_detection_and_sigpipe_resilient_launchers(tmp_path):
    import subprocess
    from pathlib import Path

    repo = Path(__file__).resolve().parents[1]
    common_env = repo / 'tools/runtime/common_env.sh'
    out_file = tmp_path / 'redirected.log'

    # 1. Spoofed/inherited JOURNAL_STREAM when stdout is redirected to a file MUST return false (non-zero).
    proc_redirected = subprocess.run(
        [
            'bash', '-c',
            f'source "{common_env}"; export JOURNAL_STREAM="8:999999"; '
            f'if hc_stdout_is_journal_stream; then echo YES; else echo NO; fi',
        ],
        stdout=out_file.open('wb'),
        stderr=subprocess.PIPE,
        check=True,
    )
    assert proc_redirected.returncode == 0
    assert out_file.read_text().strip() == 'NO'

    # 2. When JOURNAL_STREAM actually matches fd 1 st_dev:st_ino, hc_stdout_is_journal_stream MUST return 0.
    match_file = tmp_path / 'matched.log'
    proc_match = subprocess.run(
        [
            'bash', '-c',
            f'source "{common_env}"; '
            f'exec {{_fd}}>&1; export JOURNAL_STREAM="$(stat -Lc "%d:%i" "/proc/self/fd/${{_fd}}")"; exec {{_fd}}>&-; '
            f'if hc_stdout_is_journal_stream; then echo YES; else echo NO; fi',
        ],
        stdout=match_file.open('wb'),
        stderr=subprocess.PIPE,
        check=True,
    )
    assert proc_match.returncode == 0
    assert match_file.read_text().strip() == 'YES'

    # 3. SIGPIPE resilience: producer survives even when BOTH >(sink) AND outer stdout close early.
    marker = tmp_path / 'survived.txt'
    sigpipe_cmd = (
        '('
        f'  /usr/bin/python3 -u -c "import time; [print(f\\"l {{i}}\\", flush=True) or time.sleep(0.03) for i in range(10)]; '
        f'open(\\"{marker}\\", \\"w\\").write(\\"OK\\")" '
        '  > >(tee --output-error=warn >(head -n 1 >/dev/null) /dev/null 2>/dev/null) 2>&1'
        ') | head -n 1 >/dev/null'
    )
    subprocess.run(['bash', '-c', sigpipe_cmd], check=True)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and not marker.exists():
        time.sleep(0.05)
    assert marker.read_text() == 'OK'

    # 4. Launchers and ControlRuntime use the hardened patterns.
    adapters_sh = (repo / 'adapters/start.sh').read_text(encoding='utf-8')
    middleware_sh = (repo / 'middleware/start.sh').read_text(encoding='utf-8')
    ctrl_rt = (repo / 'middleware/core/control/control_runtime.py').read_text(encoding='utf-8')
    assert 'hc_stdout_is_journal_stream' in adapters_sh
    assert 'hc_stdout_is_journal_stream' in middleware_sh
    assert 'tee --output-error=warn' in adapters_sh
    assert 'tee --output-error=warn' in middleware_sh
    assert '| systemd-cat' not in adapters_sh
    assert '"JOURNAL_STREAM"' in ctrl_rt


def test_journald_security_redacts_lan_token_gates_system_scopes_and_honors_disable(tmp_path, monkeypatch):
    from middleware.core.diagnostic_logs import JournaldLogSource

    now_us = str(int(time.time() * 1_000_000))
    invoked: list[list[str]] = []

    def fake_runner(cmd):
        invoked.append(list(cmd))
        return SimpleNamespace(
            returncode=0,
            stdout=json.dumps({
                '__CURSOR': 's=tok1;i=1',
                '__REALTIME_TIMESTAMP': now_us,
                'PRIORITY': '6',
                'SYSLOG_IDENTIFIER': 'hc-middleware',
                'MESSAGE': '[auth] LAN session token (use to log in): SuperSecretLanToken987',
            }),
        )

    # 1. HC_DIAGNOSTIC_JOURNALD=0 disables both poll() and query() without invoking journalctl.
    monkeypatch.setenv('HC_DIAGNOSTIC_JOURNALD', '0')
    disabled_src = JournaldLogSource(identifiers=['hc-middleware'], runner=fake_runner)
    assert disabled_src.enabled is False
    assert disabled_src.poll() == []
    disabled_res = disabled_src.query(scope='hc', since='15m', lines=10)
    assert disabled_res['available'] is False
    assert 'HC_DIAGNOSTIC_JOURNALD=0' in disabled_res['error']
    assert invoked == []

    # 2. Default mode redacts ephemeral LAN session token in query() and blocks system/kernel/arbitrary units.
    monkeypatch.delenv('HC_DIAGNOSTIC_JOURNALD', raising=False)
    monkeypatch.delenv('HC_DIAGNOSTIC_JOURNALD_ALLOW_SYSTEM', raising=False)
    default_src = JournaldLogSource(identifiers=['hc-middleware'], runner=fake_runner)
    hc_res = default_src.query(scope='hc', since='15m', lines=10)
    assert hc_res['available'] is True
    assert hc_res['allow_system_scopes'] is False
    assert len(hc_res['entries']) == 1
    assert 'SuperSecretLanToken987' not in hc_res['entries'][0]['message']
    assert '[REDACTED]' in hc_res['entries'][0]['message']
    for bad_kwargs in (
        {'scope': 'system'},
        {'scope': 'kernel'},
        {'scope': 'unit', 'unit': 'sshd.service'},
    ):
        with pytest.raises(PermissionError):
            default_src.query(**bad_kwargs)

    # 3. Opt-in HC_DIAGNOSTIC_JOURNALD_ALLOW_SYSTEM=1 allows system/kernel/arbitrary unit queries.
    monkeypatch.setenv('HC_DIAGNOSTIC_JOURNALD_ALLOW_SYSTEM', '1')
    opt_in_src = JournaldLogSource(identifiers=['hc-middleware'], runner=fake_runner)
    sys_res = opt_in_src.query(scope='system', since='15m', lines=10)
    assert sys_res['allow_system_scopes'] is True
    assert len(sys_res['entries']) == 1
    assert 'SuperSecretLanToken987' not in sys_res['entries'][0]['message']
    assert opt_in_src.query(scope='unit', unit='sshd.service', since='15m', lines=10)['available'] is True


def test_journald_query_preserves_systemd_cat_errors_and_filters_debug_on_info(monkeypatch):
    from middleware.core.diagnostic_logs import JournaldLogSource

    monkeypatch.delenv('HC_DIAGNOSTIC_JOURNALD', raising=False)
    monkeypatch.setenv('HC_DIAGNOSTIC_JOURNALD_ALLOW_SYSTEM', '1')
    now_us = int(time.time() * 1_000_000)
    seen_cmds: list[list[str]] = []

    def fake_runner(cmd):
        seen_cmds.append(list(cmd))
        # Reverse order (newest -> oldest) matching journalctl --reverse.
        rows = [
            {
                '__CURSOR': 's=lvl;i=5',
                '__REALTIME_TIMESTAMP': str(now_us + 5000),
                'PRIORITY': '6',
                'SYSLOG_IDENTIFIER': 'hc-control',
                'MESSAGE': '[ERROR] solver failed to converge',
            },
            {
                '__CURSOR': 's=lvl;i=4',
                '__REALTIME_TIMESTAMP': str(now_us + 4000),
                'PRIORITY': '6',
                'SYSLOG_IDENTIFIER': 'hc-middleware',
                'MESSAGE': 'Traceback (most recent call last):',
            },
            {
                '__CURSOR': 's=lvl;i=3',
                '__REALTIME_TIMESTAMP': str(now_us + 3000),
                'PRIORITY': '6',
                'SYSLOG_IDENTIFIER': 'hc-control',
                'MESSAGE': '[WARN] tracking lag detected',
            },
            {
                '__CURSOR': 's=lvl;i=2',
                '__REALTIME_TIMESTAMP': str(now_us + 2000),
                'PRIORITY': '6',
                'SYSLOG_IDENTIFIER': 'hc-control',
                'MESSAGE': '[INFO] routine heartbeat',
            },
            {
                '__CURSOR': 's=lvl;i=1',
                '__REALTIME_TIMESTAMP': str(now_us + 1000),
                'PRIORITY': '6',
                'SYSLOG_IDENTIFIER': 'hc-control',
                'MESSAGE': '[DEBUG] verbose trace',
            },
        ]
        return SimpleNamespace(returncode=0, stdout='\n'.join(json.dumps(r) for r in rows))

    src = JournaldLogSource(identifiers=['hc-control', 'hc-middleware'], runner=fake_runner)

    # 1. priority=error must fetch PRIORITY=0..6 and return systemd-cat [ERROR]/Traceback lines.
    err_res = src.query(scope='hc', priority='error', since='15m', lines=20)
    assert '--priority=0..6' in seen_cmds[-1]
    assert '--lines=4000' in seen_cmds[-1]
    assert [e['level'] for e in err_res['entries']] == ['error', 'error']
    assert 'Traceback' in err_res['entries'][0]['message']
    assert 'solver failed to converge' in err_res['entries'][1]['message']

    # 2. priority=warning returns warnings + errors, dropping info and debug.
    warn_res = src.query(scope='hc', priority='warning', since='15m', lines=20)
    assert [e['level'] for e in warn_res['entries']] == ['warning', 'error', 'error']

    # 3. priority=info drops [DEBUG] lines even though their syslog PRIORITY is 6.
    info_res = src.query(scope='hc', priority='info', since='15m', lines=20)
    assert all(e['level'] != 'debug' for e in info_res['entries'])
    assert len(info_res['entries']) == 4

    # 4. scope=kernel still uses native syslog priority range directly.
    src.query(scope='kernel', priority='error', since='15m', lines=20)
    assert '--priority=0..3' in seen_cmds[-1]
    assert '--lines=20' in seen_cmds[-1]


def test_inproc_python_warnings_are_not_reingested_from_middleware_journald(tmp_path):
    folder = tmp_path / 'runtime/teleop_logs/session_dedup/middleware'
    folder.mkdir(parents=True)
    now_us = str(int(time.time() * 1_000_000))
    batches: list[SimpleNamespace] = []

    def fake_runner(_cmd):
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout='')

    service = DiagnosticLogs(
        tmp_path,
        folder,
        poll_interval=.02,
        journald_identifiers=['hc-middleware', 'hc-control'],
        journald_runner=fake_runner,
    ).start()
    try:
        handler = DiagnosticLogHandler(service)
        try:
            raise RuntimeError('camera stream socket reset')
        except RuntimeError:
            exc_info = (RuntimeError, RuntimeError('camera stream socket reset'), None)
        handler.handle(
            logging.LogRecord(
                'middleware.core.app',
                logging.WARNING,
                __file__,
                10,
                'Platform connection component could not load: upload_client',
                (),
                None,
            )
        )
        handler.handle(
            logging.LogRecord(
                'middleware.core.app',
                logging.ERROR,
                __file__,
                20,
                'Failed to report an accepted ServoJ command',
                (),
                exc_info,
            )
        )
        wait_for(service, lambda r: len(r['entries']) >= 2)

        # Now systemd-cat -t hc-middleware echoes those same warnings/errors via stderr,
        # alongside a genuine uncaptured middleware stderr error and a control process warning.
        batches.append(
            SimpleNamespace(
                returncode=0,
                stdout='\n'.join([
                    json.dumps({
                        '__CURSOR': 's=dup;i=1',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '6',
                        'SYSLOG_IDENTIFIER': 'hc-middleware',
                        'MESSAGE': 'WARNING:middleware.core.app:Platform connection component could not load: upload_client',
                    }),
                    json.dumps({
                        '__CURSOR': 's=dup;i=2',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '6',
                        'SYSLOG_IDENTIFIER': 'hc-middleware',
                        'MESSAGE': 'ERROR:middleware.core.app:Failed to report an accepted ServoJ command',
                    }),
                    json.dumps({
                        '__CURSOR': 's=dup;i=3',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '6',
                        'SYSLOG_IDENTIFIER': 'hc-middleware',
                        'MESSAGE': 'RuntimeError: camera stream socket reset',
                    }),
                    json.dumps({
                        '__CURSOR': 's=dup;i=4',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '6',
                        'SYSLOG_IDENTIFIER': 'hc-middleware',
                        'MESSAGE': '[ERROR] uncaptured native FastDDS transport error',
                    }),
                    json.dumps({
                        '__CURSOR': 's=dup;i=5',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '6',
                        'SYSLOG_IDENTIFIER': 'hc-control',
                        'MESSAGE': '[WARN] Platform connection component could not load: upload_client',
                    }),
                ]),
            )
        )
        result = wait_for(
            service,
            lambda r: any('uncaptured native FastDDS' in e['message'] for e in r['entries'])
            and any(e['source'] == 'journald:hc-control' for e in r['entries']),
        )
        mw_journald_msgs = [
            e['message'] for e in result['entries'] if e['source'] == 'journald:hc-middleware'
        ]
        assert mw_journald_msgs == ['[ERROR] uncaptured native FastDDS transport error']
        # Total entries: 2 in-process + 1 uncaptured hc-middleware + 1 separate hc-control.
        assert len(result['entries']) == 4
    finally:
        service.close()


def test_journald_systemd_service_subsystem_not_masked_by_generic_identifier():
    from middleware.core.diagnostic_logs import JournaldLogSource

    now_us = str(int(time.time() * 1_000_000))
    cases = [
        # System service with generic python3/bash identifier must classify by _SYSTEMD_UNIT, not 'system'.
        (
            {'_SYSTEMD_UNIT': 'hc-teleop.service', 'SYSLOG_IDENTIFIER': 'python3', 'PRIORITY': '3', 'MESSAGE': 'crash'},
            'middleware',
            'journald:hc-teleop.service',
        ),
        (
            {'_SYSTEMD_UNIT': 'hc-hardware.service', 'SYSLOG_IDENTIFIER': 'bash', 'PRIORITY': '3', 'MESSAGE': 'arm fault'},
            'hardware',
            'journald:hc-hardware.service',
        ),
        (
            {'_SYSTEMD_UNIT': 'hc-control.service', 'SYSLOG_IDENTIFIER': 'python3', 'PRIORITY': '4', 'MESSAGE': 'ik warn'},
            'control',
            'journald:hc-control.service',
        ),
        # More specific child identifier under a broader HC service keeps the child's subsystem.
        (
            {'_SYSTEMD_UNIT': 'hc-teleop.service', 'SYSLOG_IDENTIFIER': 'hc-control', 'PRIORITY': '3', 'MESSAGE': 'solver err'},
            'control',
            'journald:hc-teleop.service',
        ),
        # systemd --user service (user@1000.service + _SYSTEMD_USER_UNIT) must not be masked by user@1000.service or python3.
        (
            {
                '_SYSTEMD_UNIT': 'user@1000.service',
                '_SYSTEMD_USER_UNIT': 'hc-middleware.service',
                'SYSLOG_IDENTIFIER': 'python3',
                'PRIORITY': '3',
                'MESSAGE': 'user unit error',
            },
            'middleware',
            'journald:hc-middleware.service',
        ),
        # Unrelated daemon still classifies as system.
        (
            {'_SYSTEMD_UNIT': 'sshd.service', 'SYSLOG_IDENTIFIER': 'sshd', 'PRIORITY': '3', 'MESSAGE': 'auth failed'},
            'system',
            'journald:sshd',
        ),
    ]
    for idx, (row, want_sub, want_source) in enumerate(cases, start=1):
        rec_row = {'__CURSOR': f's=svc;i={idx}', '__REALTIME_TIMESTAMP': now_us, **row}
        _cur, parsed = JournaldLogSource._parse_json_record(
            rec_row, skip_emitted=False, strip_echo=False, min_rank=0
        )
        assert parsed is not None
        assert parsed['subsystem'] == want_sub, (row, parsed)
        assert parsed['source'] == want_source, (row, parsed)


def test_transient_hc_scope_and_hc_teleop_service_dedup_and_no_double_echo(tmp_path):
    """hc-move-to-slice transient scopes and hc-teleop.service must dedup in-proc logs and suppress [HC-DIAG] re-echo."""
    import io

    folder = tmp_path / 'runtime/teleop_logs/session_scope_dedup/middleware'
    folder.mkdir(parents=True)
    now_us = str(int(time.time() * 1_000_000))
    batches: list[SimpleNamespace] = []
    term_buf = io.StringIO()

    def fake_runner(_cmd):
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout='')

    service = DiagnosticLogs(
        tmp_path,
        folder,
        poll_interval=.02,
        terminal_echo=True,
        terminal_stream=term_buf,
        journald_units=['hc-teleop.service'],
        journald_identifiers=['hc-middleware', 'hc-control', 'hc-session-monitor'],
        journald_runner=fake_runner,
    ).start()
    try:
        handler = DiagnosticLogHandler(service)
        handler.handle(
            logging.LogRecord(
                'middleware.core.app',
                logging.ERROR,
                __file__,
                42,
                'VR pose socket timeout on port 5005',
                (),
                None,
            )
        )
        # Wait for async worker to ingest the in-proc error -> 1 [HC-DIAG ERROR] on terminal so far.
        wait_for(
            service,
            lambda r: any('VR pose socket timeout on port 5005' in e['message'] for e in r['entries']),
        )
        assert term_buf.getvalue().count('VR pose socket timeout on port 5005') == 1

        batches.append(
            SimpleNamespace(
                returncode=0,
                stdout='\n'.join([
                    # Middleware moved into transient scope with systemd-cat -t hc-middleware
                    json.dumps({
                        '__CURSOR': 's=sc;i=1',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '6',
                        '_SYSTEMD_UNIT': 'hc-hc-middleware-12345-1798354000-9876.scope',
                        'SYSLOG_IDENTIFIER': 'hc-middleware',
                        'MESSAGE': '[ERROR] VR pose socket timeout on port 5005',
                    }),
                    # Middleware moved into transient scope with generic python3 identifier
                    json.dumps({
                        '__CURSOR': 's=sc;i=2',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '3',
                        '_SYSTEMD_UNIT': 'hc-hc-middleware-12345-1798354000-9876.scope',
                        'SYSLOG_IDENTIFIER': 'python3',
                        'MESSAGE': 'ERROR: VR pose socket timeout on port 5005',
                    }),
                    # Middleware running under hc-teleop.service with generic python3 identifier
                    json.dumps({
                        '__CURSOR': 's=sc;i=3',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '3',
                        '_SYSTEMD_UNIT': 'hc-teleop.service',
                        'SYSLOG_IDENTIFIER': 'python3',
                        'MESSAGE': 'ERROR: VR pose socket timeout on port 5005',
                    }),
                    # Uncaptured native stderr under hc-teleop.service: ingested once, NEVER re-echoed to terminal
                    json.dumps({
                        '__CURSOR': 's=sc;i=4',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '3',
                        '_SYSTEMD_UNIT': 'hc-teleop.service',
                        'SYSLOG_IDENTIFIER': 'python3',
                        'MESSAGE': '[RTPS_TRANSPORT_SHM Error] native shm ring overflow',
                    }),
                    # Distinct sibling child under hc-teleop.service (hc-control): NOT deduped and STILL echoed
                    json.dumps({
                        '__CURSOR': 's=sc;i=5',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '3',
                        '_SYSTEMD_UNIT': 'hc-teleop.service',
                        'SYSLOG_IDENTIFIER': 'hc-control',
                        'MESSAGE': 'VR pose socket timeout on port 5005',
                    }),
                    # Control process moved into transient scope: source uses identifier, subsystem is control
                    json.dumps({
                        '__CURSOR': 's=sc;i=6',
                        '__REALTIME_TIMESTAMP': now_us,
                        'PRIORITY': '3',
                        '_SYSTEMD_UNIT': 'hc-hc-teleop-ctrl-9999-1798354000-1234.scope',
                        'SYSLOG_IDENTIFIER': 'hc-teleop-controller',
                        'MESSAGE': 'solver watchdog missed deadline',
                    }),
                ]),
            )
        )
        result = wait_for(
            service,
            lambda r: any('solver watchdog missed deadline' in e['message'] for e in r['entries']),
        )
        entries = result['entries']
        timeout_entries = [e for e in entries if 'VR pose socket timeout on port 5005' in e['message']]
        # Exactly 2: the 1 in-proc middleware entry + the 1 distinct hc-control child entry (0 middleware journald duplicates).
        assert len(timeout_entries) == 2, timeout_entries
        assert sum(1 for e in timeout_entries if e['subsystem'] == 'middleware') == 1
        assert sum(1 for e in timeout_entries if e['subsystem'] == 'control') == 1

        # Uncaptured native stderr under hc-teleop.service was ingested once, without terminal re-echo.
        shm_entries = [e for e in entries if 'native shm ring overflow' in e['message']]
        assert len(shm_entries) == 1 and shm_entries[0]['subsystem'] == 'middleware'
        assert 'native shm ring overflow' not in term_buf.getvalue()

        # Transient control scope preserves clean identifier source and control subsystem + echoes once.
        wd_entries = [e for e in entries if 'solver watchdog missed deadline' in e['message']]
        assert len(wd_entries) == 1
        assert wd_entries[0]['source'] == 'journald:hc-teleop-controller'
        assert wd_entries[0]['subsystem'] == 'control'
        assert term_buf.getvalue().count('solver watchdog missed deadline') == 1
        # Middleware's own timeout was printed once in-proc + once for distinct hc-control (never for middleware journald).
        assert '[journald:hc-middleware]' not in term_buf.getvalue()
        assert '[journald:hc-hc-middleware' not in term_buf.getvalue()
        assert term_buf.getvalue().count('VR pose socket timeout on port 5005') == 2
    finally:
        service.close()


def test_journald_user_unit_traceback_dedup_and_info_flood_fallback(tmp_path):
    import sys
    from middleware.core.diagnostic_logs import JournaldLogSource

    # 1. Units-only match args and scope='unit' include --user-unit alongside -u.
    match_args = JournaldLogSource._build_match_args(['hc-teleop.service'], [])
    assert '-u' in match_args and '--user-unit' in match_args
    seen_cmds: list[list[str]] = []
    now_us = int(time.time() * 1_000_000)

    def flood_runner(cmd):
        seen_cmds.append(list(cmd))
        if '--priority=0..6' in cmd:
            # Simulate 4000 routine INFO lines drowning out older native errors.
            rows = [
                {
                    '__CURSOR': f's=flood;i={i}',
                    '__REALTIME_TIMESTAMP': str(now_us - i * 100),
                    'PRIORITY': '6',
                    'SYSLOG_IDENTIFIER': 'hc-middleware',
                    'MESSAGE': f'[INFO] heartbeat {i}',
                }
                for i in range(4000)
            ]
            return SimpleNamespace(returncode=0, stdout='\n'.join(json.dumps(r) for r in rows))
        # Native priority fallback (0..3) returns the buried error.
        rows = [
            {
                '__CURSOR': 's=flood;i=99999',
                '__REALTIME_TIMESTAMP': str(now_us - 5_000_000),
                'PRIORITY': '3',
                'SYSLOG_IDENTIFIER': 'hc-middleware',
                'MESSAGE': 'critical driver fault buried behind info flood',
            }
        ]
        return SimpleNamespace(returncode=0, stdout='\n'.join(json.dumps(r) for r in rows))

    src = JournaldLogSource(units=['hc-teleop.service'], identifiers=['hc-middleware'], runner=flood_runner)
    unit_res = src.query(scope='unit', unit='hc-teleop.service', priority='error', lines=10)
    assert any('-u' in c and '--user-unit' in c and 'hc-teleop.service' in c for c in seen_cmds)
    assert any('--priority=0..3' in c for c in seen_cmds)
    assert any('buried behind info flood' in e['message'] for e in unit_res['entries'])

    # 2. Recording an in-process exception must NOT suppress a DIFFERENT journald traceback
    # simply because both contain "Traceback (most recent call last):".
    folder = tmp_path / 'runtime/teleop_logs/session_tb/middleware'
    folder.mkdir(parents=True)
    batches: list[SimpleNamespace] = []
    service = DiagnosticLogs(
        tmp_path,
        folder,
        poll_interval=.02,
        journald_identifiers=['hc-middleware'],
        journald_runner=lambda _c: batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout=''),
    ).start()
    try:
        handler = DiagnosticLogHandler(service)
        try:
            raise RuntimeError('first failure socket closed')
        except RuntimeError:
            ei = sys.exc_info()
        handler.handle(logging.LogRecord('middleware.core.app', logging.ERROR, __file__, 1, 'op A failed', (), ei))
        wait_for(service, lambda r: len(r['entries']) >= 1)

        batches.append(
            SimpleNamespace(
                returncode=0,
                stdout='\n'.join([
                    # Same traceback echoed -> should be deduped.
                    json.dumps({
                        '__CURSOR': 's=tb;i=1',
                        '__REALTIME_TIMESTAMP': str(now_us),
                        'PRIORITY': '3',
                        'SYSLOG_IDENTIFIER': 'hc-middleware',
                        'MESSAGE': 'Traceback (most recent call last):\n  File "a.py", line 1\nRuntimeError: first failure socket closed',
                    }),
                    # Different traceback -> MUST NOT be deduped!
                    json.dumps({
                        '__CURSOR': 's=tb;i=2',
                        '__REALTIME_TIMESTAMP': str(now_us + 1000),
                        'PRIORITY': '3',
                        'SYSLOG_IDENTIFIER': 'hc-middleware',
                        'MESSAGE': 'Traceback (most recent call last):\n  File "b.py", line 2\nValueError: unrelated crash in worker',
                    }),
                ]),
            )
        )
        res = wait_for(service, lambda r: any('unrelated crash in worker' in e['message'] for e in r['entries']))
        mw_j = [e['message'] for e in res['entries'] if e['source'] == 'journald:hc-middleware']
        assert len(mw_j) == 1 and 'unrelated crash in worker' in mw_j[0]
    finally:
        service.close()
