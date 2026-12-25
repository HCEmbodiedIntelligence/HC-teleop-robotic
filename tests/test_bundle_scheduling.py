"""Regression tests for isolated, per-stream X1L bundle scheduling."""

import os
import threading

import pytest

from middleware.core.recording import background_process as bg
from middleware.core.recording import video_bundle as vb

X1L = {"local_robot": {"profile_id": "x1l"}}


@pytest.fixture
def media_pool(monkeypatch, tmp_path):
    for key in list(os.environ):
        if key.startswith("HC_") and ("CPU" in key or "ENCODE_THREADS" in key):
            monkeypatch.delenv(key)
    topology = tmp_path / "topology.env"
    topology.write_text("HC_RECORDING_CPUS=8-11\nHC_MEDIA_CPUS=8-11\n")
    monkeypatch.setenv("HC_CPU_TOPOLOGY_FILE", str(topology))
    monkeypatch.setattr(bg, "_artifact_cpus", frozenset(range(12)), raising=False)


def test_x1l_bundle_uses_only_inherited_media_cores(media_pool, monkeypatch):
    assert bg.bundle_encode_cpus(X1L) == {8, 9, 10, 11}
    monkeypatch.setattr(bg, "_artifact_cpus", frozenset({7, 9, 10, 11}))
    monkeypatch.setenv("HC_RECORDING_CPUS", "1-10")
    assert bg.bundle_encode_cpus(X1L) == {9, 10}
    monkeypatch.setenv("HC_CONTROL_CPU", "10")
    monkeypatch.setenv("HC_MEDIA_CPUS", "0-11")
    monkeypatch.setenv("HC_SAFE_SYSTEM_CPUS", "0-11")
    assert bg.bundle_encode_cpus(X1L) == {9}
    monkeypatch.setenv("HC_RECORDING_CPUS", "broken")
    assert not bg.bundle_encode_cpus(X1L)


def test_non_x1l_or_explicit_affinity_keeps_previous_policy(media_pool, monkeypatch):
    # Unified humanoid capabilities enable idle-pool transcoding for both x1 and x1l;
    # non-humanoid profiles and explicit HC_TRANSCODE_CPUS overrides keep the legacy policy.
    assert bg.bundle_encode_cpus({"local_robot": {"profile_id": "x1"}}) == {8, 9, 10, 11}
    assert not bg.bundle_encode_cpus({"local_robot": {"profile_id": "hc_realman"}})
    assert not bg.bundle_encode_cpus({"local_robot": {"profile_id": "openarmx"}})
    assert not bg.bundle_encode_cpus({})
    for spec in ("11", "8-9", "off", "false", "none"):
        monkeypatch.setenv("HC_TRANSCODE_CPUS", spec)
        assert not bg.bundle_encode_cpus(X1L)
    monkeypatch.setenv("HC_TRANSCODE_CPUS", "auto")
    monkeypatch.setattr(bg, "_artifact_cpus", frozenset())
    assert not bg.bundle_encode_cpus(X1L)


def test_x1l_quota_per_stream_preserves_overrides(media_pool, monkeypatch):
    for kind in ("rgb", "depth"):
        assert vb.resolve_encode_thread_count(kind, X1L, cpu_count=12, idle_pool=True) == 1
    monkeypatch.setenv("HC_DEPTH_ENCODE_THREADS", "2")
    assert vb.resolve_encode_thread_count("depth", X1L, cpu_count=12, idle_pool=True) == 2
    assert vb.resolve_encode_thread_count("rgb", dict(X1L, video_encode_threads=3), cpu_count=12, idle_pool=True) == 3
    assert vb.resolve_encode_thread_count("rgb", X1L, cpu_count=12, idle_pool=False) == 4


def test_only_stream_thread_sets_idle_policy(media_pool, monkeypatch):
    calls = []
    def record(*args):
        calls.append((threading.get_ident(), args))

    monkeypatch.setattr(os, "sched_setscheduler", record, raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", record, raising=False)
    monkeypatch.setattr(os, "SCHED_IDLE", 5, raising=False)
    monkeypatch.setattr(os, "sched_param", lambda n: n, raising=False)
    cpus = bg.bundle_encode_cpus(X1L)
    thread = threading.Thread(target=bg.configure_bundle_encoder, args=(cpus,))
    thread.start()
    thread.join(timeout=2)
    assert calls == [(thread.ident, (0, 5, 0)), (thread.ident, (0, cpus))]
    assert thread.ident != threading.get_ident()

    def denied(*args):
        raise PermissionError

    monkeypatch.setattr(os, "sched_setscheduler", denied)
    bg.configure_bundle_encoder(cpus)
    assert len(calls) == 2  # With no idle priority, keep the existing mask.
