"""Parallel bundle checksums retain the serial inventory and a single read limit."""
import threading

from mcap.writer import Writer
import pytest

from middleware.core.recording import video_bundle as bundle


def test_large_files_run_first_but_inventory_stays_in_path_order(tmp_path, monkeypatch):
    paths = [tmp_path / name for name in ('a.mcap', 'b.mp4', 'c.mkv', 'd.mkv', 'e.mkv')]
    for i, path in enumerate(paths):
        path.write_bytes(bytes([i]) * ((i + 1) * 100_000))
    original = bundle.checksum
    expected = [dict(path=p.name, **original(p)) for p in paths]
    first = []
    seen_limits = []
    started = []
    barrier = threading.Barrier(3, timeout=3)
    cpus = frozenset(range(5, 12))
    monkeypatch.setattr(bundle, 'configure_bundle_encoder', started.append)

    def checked(path, limiter):
        seen_limits.append(limiter)
        if len(first) < 3:
            first.append(path)
            barrier.wait()
        return original(path, limiter)

    monkeypatch.setattr(bundle, 'checksum', checked)
    limiter = bundle._SharedReadLimiter(256 * 1024**2)
    assert bundle._committed_assets(tmp_path, limiter, cpus) == expected
    assert set(first) == set(paths[-3:])
    assert started == [cpus] * 3
    assert seen_limits == [limiter] * len(paths)
    assert limiter.count == sum(p.stat().st_size for p in paths)


@pytest.mark.parametrize('pool', [frozenset(), frozenset({9})])
def test_single_core_and_explicit_cpu_policies_stay_serial(tmp_path, monkeypatch, pool):
    for name in ('b.mp4', 'a.mkv'):
        (tmp_path / name).write_bytes(b'data')
    def forbidden(*args):
        pytest.fail('no new worker should start')
    monkeypatch.setattr(bundle, 'configure_bundle_encoder', forbidden)
    result = bundle._committed_assets(tmp_path, bundle._SharedReadLimiter(2**20), pool)
    assert [entry['path'] for entry in result] == ['a.mkv', 'b.mp4']


def test_worker_checksum_error_retains_source_and_never_publishes_target(tmp_path, monkeypatch):
    source = tmp_path / 'source.mcap'
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start()
        writer.finish()
    source.with_suffix('.correction.json').write_text('{}')
    original = bundle.checksum
    def checked(path, limiter):
        if path.name == 'correction.json':
            assert threading.current_thread() is not threading.main_thread()
            raise OSError('checksum read failed')
        return original(path, limiter)

    monkeypatch.setattr(bundle, 'bundle_encode_cpus', lambda job: frozenset({8, 9}))
    monkeypatch.setattr(bundle, 'checksum', checked)
    target = tmp_path / 'bundle'
    job = dict(recording_id='failed', started_at='2026-01-01T00:00:00Z', ended_at='2026-01-01T00:00:01Z')
    with pytest.raises(OSError, match='checksum read failed'):
        bundle.prepare(source, target, job)
    assert source.is_file()
    assert not target.exists()
    assert not list(tmp_path.glob('.export-*/manifest.json'))
