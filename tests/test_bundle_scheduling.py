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
    monkeypatch.setattr(bg, "_artifact_online_cpus", frozenset(), raising=False)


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
    # Only sets SCHED_IDLE on the stream thread; CPU isolation is enforced solely by systemd slices.
    assert calls == [(thread.ident, (0, 5, 0))]
    assert thread.ident != threading.get_ident()

    def denied(*args):
        raise PermissionError

    monkeypatch.setattr(os, "sched_setscheduler", denied)
    bg.configure_bundle_encoder(cpus)
    assert len(calls) == 1


def test_bundle_encode_cpus_and_worker_init_succeed_on_4_core_ci_host(media_pool, monkeypatch, tmp_path):
    # Simulate GitHub Actions 4-core runner (/sys/devices/system/cpu/online == 0-3).
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: {0, 1, 2, 3})
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: {0, 1, 2, 3})

    # Fixture-injected _artifact_cpus (both full 12-core and 4-core taskset slices) must not be
    # truncated by the 4-core host's /sys/devices/system/cpu/online.
    assert bg.bundle_encode_cpus(X1L) == {8, 9, 10, 11}
    monkeypatch.setattr(bg, "_artifact_cpus", frozenset({7, 9, 10, 11}))
    monkeypatch.setenv("HC_RECORDING_CPUS", "1-10")
    assert bg.bundle_encode_cpus(X1L) == {9, 10}
    monkeypatch.delenv("HC_RECORDING_CPUS")

    # _init_artifact_worker_scheduling must forward the parsed online_path CPUs into
    # apply_process_role and persist _artifact_online_cpus for bundle_encode_cpus.
    pinned: list[frozenset[int]] = []
    monkeypatch.setattr(os, "sched_getaffinity", lambda _pid: {8, 9, 10, 11}, raising=False)
    monkeypatch.setattr(
        os,
        "sched_setaffinity",
        lambda _pid, mask: pinned.append(frozenset(mask)),
        raising=False,
    )
    monkeypatch.setattr(bg, "_ensure_min_nice", lambda _target=10: None)

    online_12 = tmp_path / "online_12"
    online_12.write_text("0-11\n", encoding="utf-8")
    bg._init_artifact_worker_scheduling(
        process_name="hc-artifact-worker",
        online_path=str(online_12),
    )
    # Zero user-space sched_setaffinity; systemd hc-background.slice owns CPU isolation.
    assert pinned == []
    assert bg._artifact_cpus == frozenset({8, 9, 10, 11})
    assert bg._artifact_online_cpus == frozenset(range(12))
    assert bg.bundle_encode_cpus(X1L) == {8, 9, 10, 11}

    # On a genuinely small 4-core host (< min_cores=12), worker scheduling degrades cleanly
    # and resets both _artifact_cpus and _artifact_online_cpus.
    pinned.clear()
    online_4 = tmp_path / "online_4"
    online_4.write_text("0-3\n", encoding="utf-8")
    bg._init_artifact_worker_scheduling(
        process_name="hc-artifact-worker",
        online_path=str(online_4),
    )
    assert pinned == []
    assert bg._artifact_cpus == frozenset()
    assert bg._artifact_online_cpus == frozenset()
    assert bg.bundle_encode_cpus(X1L) == frozenset()


def test_artifact_worker_enters_hc_background_slice_first_and_keeps_sched_idle(media_pool, monkeypatch):
    import builtins
    from types import SimpleNamespace
    from unittest.mock import mock_open

    real_open = builtins.open
    call_order: list[str] = []
    slice_state = {"name": "hc-media.slice", "affinity": {8, 9}}

    def fake_apply_role(role, **_kw):
        call_order.append(f"apply:{role}")
        assert role == "artifact_worker"
        # Simulate migrating from hc-media.slice (8-9) into hc-background.slice (8-11)
        slice_state["name"] = "hc-background.slice"
        slice_state["affinity"] = {8, 9, 10, 11}
        return SimpleNamespace(applied_affinity=False, applied_nice=True, applied_slice=True, slice_unit="hc-background.slice")

    def fake_getaffinity(_pid):
        call_order.append("getaffinity")
        return set(slice_state["affinity"])

    monkeypatch.setattr(
        builtins,
        "open",
        lambda p, *a, **kw: mock_open(read_data="0-11\n")() if str(p) == "/sys/devices/system/cpu/online" else real_open(p, *a, **kw),
    )
    monkeypatch.setattr("tools.runtime.process_policy.apply_process_role", fake_apply_role)
    monkeypatch.setattr("tools.runtime.process_policy.current_systemd_slice", lambda *_a, **_kw: slice_state["name"])
    monkeypatch.setattr("tools.runtime.process_policy._detect_online_cpus", lambda: set(range(12)))
    # 4-core slice cgroup cpuset (len == 4 < min_cores=12) MUST NOT disable SCHED_IDLE!
    monkeypatch.setattr("tools.runtime.process_policy._detect_cgroup_cpuset", lambda: {8, 9, 10, 11})
    monkeypatch.setattr(os, "sched_getaffinity", fake_getaffinity, raising=False)

    bg._init_artifact_worker_scheduling(
        process_name="hc-artifact-worker",
        online_path="/sys/devices/system/cpu/online",
    )
    assert call_order == ["apply:artifact_worker", "getaffinity"]
    assert bg._artifact_cpus == frozenset({8, 9, 10, 11})
    assert bg._artifact_online_cpus == frozenset(range(12))
    assert bg.bundle_encode_cpus(X1L) == {8, 9, 10, 11}

    # Verify configure_bundle_encoder actually applies SCHED_IDLE using that pool
    idle_calls = []
    monkeypatch.setattr(os, "SCHED_IDLE", 5, raising=False)
    monkeypatch.setattr(os, "sched_param", lambda n: n, raising=False)
    monkeypatch.setattr(os, "sched_setscheduler", lambda pid, pol, p: idle_calls.append((pid, pol, p)), raising=False)
    bg.configure_bundle_encoder(bg.bundle_encode_cpus(X1L))
    assert idle_calls == [(0, 5, 0)]

    # Also verify fallback when worker stays in 4-core hc-media.slice on a 12-core host
    call_order.clear()
    slice_state["name"] = "hc-media.slice"
    slice_state["affinity"] = {8, 9, 10, 11}
    monkeypatch.setattr(
        "tools.runtime.process_policy.apply_process_role",
        lambda role, **_kw: SimpleNamespace(applied_affinity=False, applied_nice=True, applied_slice=False, slice_unit="hc-background.slice"),
    )
    bg._init_artifact_worker_scheduling(
        process_name="hc-artifact-worker",
        online_path="/sys/devices/system/cpu/online",
    )
    assert bg._artifact_cpus == frozenset({8, 9, 10, 11})
    assert bg.bundle_encode_cpus(X1L) == {8, 9, 10, 11}


def test_inherit_nice_only_inside_verified_x1l_background_pool(monkeypatch):
    from types import SimpleNamespace
    cpus = frozenset(range(8, 12))
    media = set(range(5, 12))
    topo = SimpleNamespace(media_cpus=media, recording_cpus=media, rt_exclusive_cpus={1, 2, 3, 4},
                           control_cpu=3, v23_cpu=2, ecat_cpu=1, marvin_rt_cpu=4, fence_daemon_cpu=0)
    monkeypatch.setattr('tools.runtime.cpu_topology.load_cpu_topology', lambda **kwargs: topo)
    monkeypatch.setenv('HC_TOPOLOGY_ACTIVE', '1')
    monkeypatch.delenv('HC_BUNDLE_SCHEDULING', raising=False)
    monkeypatch.setattr('tools.runtime.process_policy.current_systemd_slice', lambda: 'hc-background.slice')
    monkeypatch.setattr(os, 'sched_getaffinity', lambda _: media)
    monkeypatch.setattr(os, 'sched_getscheduler', lambda _: os.SCHED_OTHER)
    monkeypatch.setattr(os, 'getpriority', lambda *_: 10)
    assert vb._inherit_background_policy(X1L, cpus)
    assert vb._inherit_background_policy({'profile_id': 'x1l'}, cpus)
    assert not vb._inherit_background_policy({'profile_id': 'x1'}, cpus)
    assert not vb._inherit_background_policy(X1L, frozenset())
    assert not vb._inherit_background_policy(X1L, cpus | {12})
    monkeypatch.setattr(os, 'sched_getaffinity', lambda _: cpus)
    assert not vb._inherit_background_policy(X1L, cpus)
    monkeypatch.setattr(os, 'sched_getaffinity', lambda _: media | {3})
    assert not vb._inherit_background_policy(X1L, cpus)
    monkeypatch.setattr(os, 'sched_getaffinity', lambda _: media)
    topo.control_cpu = 5
    assert not vb._inherit_background_policy(X1L, cpus)
    topo.control_cpu = 3
    monkeypatch.delenv('HC_TOPOLOGY_ACTIVE')
    assert not vb._inherit_background_policy(X1L, cpus)
    monkeypatch.setenv('HC_TOPOLOGY_ACTIVE', '1')
    monkeypatch.setenv('HC_BUNDLE_SCHEDULING', 'idle')
    assert not vb._inherit_background_policy(X1L, cpus)
    monkeypatch.setenv('HC_BUNDLE_SCHEDULING', 'auto')
    monkeypatch.setattr(os, 'getpriority', lambda *_: 0)
    assert not vb._inherit_background_policy(X1L, cpus)
    monkeypatch.setattr(os, 'getpriority', lambda *_: 10)
    monkeypatch.setattr('tools.runtime.process_policy.current_systemd_slice', lambda: 'hc-media.slice')
    assert not vb._inherit_background_policy(X1L, cpus)
    monkeypatch.setattr('tools.runtime.process_policy.current_systemd_slice', lambda: 'hc-background.slice')
    monkeypatch.setattr(os, 'sched_getscheduler', lambda _: os.SCHED_FIFO)
    assert not vb._inherit_background_policy(X1L, cpus)
    def denied(_):
        raise PermissionError()
    monkeypatch.setattr(os, 'sched_getscheduler', denied)
    assert not vb._inherit_background_policy(X1L, cpus)


@pytest.mark.parametrize("profile", ["x1", "x1l"])
@pytest.mark.parametrize("inherited,expected", [
    ({19, 20, 21, 22, 23}, set()),
    ({8, 9}, {10, 11}),
    ({8}, set()),
])
def test_disjoint_affinity_only_expands_exact_launcher_pools(
    media_pool, monkeypatch, profile, inherited, expected
):
    monkeypatch.setenv("HC_TOPOLOGY_ACTIVE", "1")
    monkeypatch.setenv("HC_MEDIA_CPUS", "8-9")
    monkeypatch.setenv("HC_RECORDING_CPUS", "10-11")
    monkeypatch.setattr(bg, "_artifact_online_cpus", frozenset(range(24)))
    monkeypatch.setattr(bg, "_artifact_cpus", frozenset(inherited))
    assert bg.bundle_encode_cpus({"profile_id": profile}) == expected
