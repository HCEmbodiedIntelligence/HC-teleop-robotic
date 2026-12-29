"""Unit and integration tests for disk capacity guard, verified bundle-source cleanup, and teleop_logs rotation."""
from __future__ import annotations

from collections import namedtuple
import asyncio
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer
from aiohttp import web
from mcap.writer import Writer
import pytest

from middleware.core.config import ConfigError, ConfigStore, validate_config
from middleware.core.control.active_blockers import evaluate_active_blockers
from middleware.core.recording import video_bundle
from middleware.core.recording.recording_api import register_recording_routes
from middleware.core.recording.recording_controller import RecordingController
from middleware.core.recording.topic_recorder import TopicRecorder
from middleware.core.storage_guard import (
    DiskSpaceLowError,
    StorageMonitor,
    StoragePolicy,
    inspect_disk_usage,
    prune_runtime_logs,
    reclaim_verified_bundle_source,
    sweep_verified_bundle_sources,
    verify_committed_bundle,
)

_Usage = namedtuple("usage", ["total", "used", "free"])
_GIB = 1024 * 1024 * 1024


def _make_usage(total_gb: float, free_gb: float):
    total = int(total_gb * _GIB)
    free = int(free_gb * _GIB)
    used = max(0, total - free)
    return _Usage(total=total, used=used, free=free)


def _write_valid_mcap(path: Path, count: int = 3) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as stream:
        writer = Writer(stream)
        writer.start()
        channel = writer.register_channel("/event", "json", 0)
        for i in range(count):
            writer.add_message(channel, i + 1, json.dumps({"seq": i}).encode(), i + 1, i)
        writer.finish()


def _create_committed_bundle(rec_dir: Path, stem: str, recording_id: str = "rec-1") -> tuple[Path, Path]:
    src = rec_dir / ".bundle_sources" / f"{stem}.mcap"
    _write_valid_mcap(src, count=4)
    bundle = rec_dir / "bundles" / stem
    video_bundle.prepare(
        src,
        bundle,
        {
            "recording_id": recording_id,
            "started_at": "2026-12-29T00:00:00Z",
            "ended_at": "2026-12-29T00:00:01Z",
        },
        read_bytes_per_second=1e9,
    )
    return src, bundle


def test_disk_watermarks_warning_critical_emergency_and_env_override(tmp_path):
    pol = StoragePolicy.from_sources(
        {"warn_free_gb": 40.0, "block_start_free_gb": 12.0, "auto_stop_free_gb": 6.0},
        env={
            "HC_DISK_WARN_FREE_GB": "30",
            "HC_DISK_WARN_FREE_PCT": "10",
            "HC_DISK_MIN_FREE_GB": "10",
            "HC_DISK_STOP_FREE_GB": "5",
        },
    )
    assert pol.warn_free_gb == 30.0
    assert pol.block_start_free_gb == 10.0
    assert pol.auto_stop_free_gb == 5.0

    ok = inspect_disk_usage(tmp_path, pol, disk_usage_fn=lambda _: _make_usage(500, 120))
    assert ok["level"] == "ok" and ok["can_record"] is True and ok["should_stop_recording"] is False

    warn = inspect_disk_usage(tmp_path, pol, disk_usage_fn=lambda _: _make_usage(500, 25))
    assert warn["level"] == "warning" and warn["can_record"] is True and warn["code"] == "DISK_SPACE_WARNING"

    warn_pct = inspect_disk_usage(tmp_path, pol, disk_usage_fn=lambda _: _make_usage(1000, 80))
    assert warn_pct["level"] == "warning" and warn_pct["can_record"] is True

    crit = inspect_disk_usage(tmp_path, pol, disk_usage_fn=lambda _: _make_usage(500, 8))
    assert crit["level"] == "critical" and crit["can_record"] is False and crit["should_stop_recording"] is False
    assert crit["code"] == "DISK_SPACE_LOW"

    emerg = inspect_disk_usage(tmp_path, pol, disk_usage_fn=lambda _: _make_usage(500, 4))
    assert emerg["level"] == "emergency" and emerg["can_record"] is False and emerg["should_stop_recording"] is True
    assert emerg["code"] == "DISK_SPACE_CRITICAL"


def test_verify_committed_bundle_and_safe_source_reclamation(tmp_path):
    rec_dir = tmp_path / "recordings"
    src, bundle = _create_committed_bundle(rec_dir, "demo_01", recording_id="id-01")
    ok, reason = verify_committed_bundle(bundle, expected_recording_id="id-01", verify_sha256=True)
    assert ok is True, reason

    # Wrong recording_id must refuse deletion
    bad_id = reclaim_verified_bundle_source(rec_dir, src, bundle_dir=bundle, expected_recording_id="other-id")
    assert bad_id["reclaimed"] is False
    assert src.is_file()

    # Top-level recordings/*.mcap must NEVER be deleted by bundle-source reclaimer
    top_mcap = rec_dir / "demo_01.mcap"
    _write_valid_mcap(top_mcap)
    outside = reclaim_verified_bundle_source(rec_dir, top_mcap, bundle_dir=bundle)
    assert outside["reclaimed"] is False
    assert top_mcap.is_file()

    # Valid verified source inside .bundle_sources is cleanly deleted while bundle stays intact
    res = reclaim_verified_bundle_source(rec_dir, src, bundle_dir=bundle, expected_recording_id="id-01", verify_sha256=True)
    assert res["reclaimed"] is True
    assert res["freed_bytes"] > 0
    assert not src.exists()
    assert (bundle / "raw.mcap").is_file() and (bundle / "manifest.json").is_file()

    # Tampered bundle must NEVER allow source deletion
    src2, bundle2 = _create_committed_bundle(rec_dir, "demo_02", recording_id="id-02")
    with (bundle2 / "raw.mcap").open("ab") as fh:
        fh.write(b"corrupted")
    tampered = reclaim_verified_bundle_source(rec_dir, src2, bundle_dir=bundle2)
    assert tampered["reclaimed"] is False
    assert src2.is_file()


def test_sweep_verified_bundle_sources_policies_and_protections(tmp_path):
    rec_dir = tmp_path / "recordings"
    now = time.time()

    # 3 verified bundles + 1 unverified + 1 protected
    s1, _ = _create_committed_bundle(rec_dir, "cap_01", "r1")
    s2, _ = _create_committed_bundle(rec_dir, "cap_02", "r2")
    s3, _ = _create_committed_bundle(rec_dir, "cap_03", "r3")
    s_prot, _ = _create_committed_bundle(rec_dir, "cap_prot", "r4")
    s_unverified = rec_dir / ".bundle_sources" / "cap_unverified.mcap"
    _write_valid_mcap(s_unverified)

    os.utime(s1, (now - 3600 * 3, now - 3600 * 3))
    os.utime(s2, (now - 3600 * 2, now - 3600 * 2))
    os.utime(s3, (now - 60, now - 60))
    os.utime(s_prot, (now - 3600 * 5, now - 3600 * 5))

    # keep_recent with keep_count=1 retains newest (cap_03), removes cap_01 & cap_02, protects cap_prot & unverified
    pol_recent = StoragePolicy(
        bundle_source_policy="keep_recent",
        bundle_source_keep_count=1,
        bundle_source_max_age_hours=24.0,
        bundle_source_max_gb=10.0,
    )
    res = sweep_verified_bundle_sources(
        rec_dir,
        pol_recent,
        protected_stems={"cap_prot"},
        now_ts=now,
    )
    assert res["reclaimed_count"] == 2
    assert not s1.exists() and not s2.exists()
    assert s3.is_file() and s_prot.is_file() and s_unverified.is_file()

    # Aggressive sweep under low disk reclaims remaining verified (cap_03) while still respecting protection & unverified
    res2 = sweep_verified_bundle_sources(
        rec_dir,
        pol_recent,
        protected_stems={"cap_prot"},
        aggressive=True,
        now_ts=now,
    )
    assert res2["reclaimed_count"] == 1
    assert not s3.exists()
    assert s_prot.is_file() and s_unverified.is_file()


def test_prune_runtime_logs_age_count_size_and_protects_latest_and_active(tmp_path):
    rt = tmp_path / "runtime"
    logs = rt / "teleop_logs"
    logs.mkdir(parents=True)
    now = time.time()

    def make_session(name: str, age_days: float, size_kb: int = 32) -> Path:
        d = logs / name
        (d / "middleware").mkdir(parents=True)
        f = d / "middleware" / "run.log"
        f.write_bytes(b"x" * (size_kb * 1024))
        ts = now - age_days * 86400.0
        os.utime(f, (ts, ts))
        os.utime(d / "middleware", (ts, ts))
        os.utime(d, (ts, ts))
        return d

    old_expired = make_session("session_20261201_000001", age_days=12.0, size_kb=64)
    old_count = make_session("session_20261224_000001", age_days=4.0, size_kb=64)
    keep_mid = make_session("session_20261226_000001", age_days=2.0, size_kb=64)
    active_latest = make_session("session_20261228_000001", age_days=10.0, size_kb=64)
    recent_grace = make_session("session_20261229_000001", age_days=0.001, size_kb=64)
    custom_dir = logs / "custom_user_notes"
    custom_dir.mkdir()
    (logs / "latest").symlink_to(active_latest)

    pol = StoragePolicy(
        log_rotation_enabled=True,
        log_max_age_days=7.0,
        log_max_sessions=3,
        log_max_total_mb=10.0,
        log_active_grace_sec=300.0,
    )
    res = prune_runtime_logs(rt, pol, now_ts=now)
    assert not old_expired.exists()
    assert not old_count.exists()
    assert keep_mid.is_file() or keep_mid.is_dir()
    assert active_latest.is_dir()  # Protected via `latest` symlink even though 10 days old
    assert recent_grace.is_dir()  # Protected by active grace window
    assert custom_dir.is_dir()  # Non-session directory untouched
    assert res["removed_count"] == 2
    assert res["freed_bytes"] >= 128 * 1024

    # CLI entrypoint check
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "middleware.core.storage_guard",
            "--prune-logs",
            "--runtime-dir",
            str(rt),
            "--current-log-dir",
            str(keep_mid / "middleware"),
            "--json",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    cli_out = json.loads(proc.stdout)
    assert cli_out["enabled"] is True


def test_topic_recorder_blocks_start_on_low_disk_and_recovers_after_reclaim(tmp_path):
    rec_dir = tmp_path / "recordings"
    rec = TopicRecorder(
        {"directory": str(rec_dir), "format": "mcap_mp4"},
        tmp_path,
    )
    try:
        # Simulate critical disk that stays low even after reclaim
        rec.storage_monitor = StorageMonitor(
            rec_dir,
            tmp_path / "runtime",
            StoragePolicy(warn_free_gb=30.0, block_start_free_gb=10.0, auto_stop_free_gb=5.0),
            disk_usage_fn=lambda _: _make_usage(500.0, 6.0),
        )
        with pytest.raises(DiskSpaceLowError) as exc_info:
            rec.start("blocked.mcap")
        assert exc_info.value.code == "DISK_SPACE_LOW"
        assert not rec.is_recording()

        # Simulate disk recovering once verified bundle source is reclaimed
        src, _bundle = _create_committed_bundle(rec_dir, "reclaimable_01", "r-reclaim")
        assert src.is_file()
        rec.storage_monitor = StorageMonitor(
            rec_dir,
            tmp_path / "runtime",
            StoragePolicy(warn_free_gb=30.0, block_start_free_gb=10.0, auto_stop_free_gb=5.0),
            disk_usage_fn=lambda _: _make_usage(500.0, 6.0 if src.exists() else 40.0),
        )
        started_path = rec.start("recovered.mcap")
        assert rec.is_recording()
        assert not src.exists()
        assert Path(started_path).parent.name == ".bundle_sources"
        rec.stop(start_export=False)
    finally:
        rec.shutdown()


def test_recording_api_507_blocks_even_with_force_and_reclaim_endpoint(tmp_path):
    async def _run():
        rec_dir = tmp_path / "recordings"
        src, _bundle = _create_committed_bundle(rec_dir, "api_reclaim_01", "r-api-1")
        assert src.is_file()

        monitor = StorageMonitor(
            rec_dir,
            tmp_path / "runtime",
            StoragePolicy(warn_free_gb=30.0, block_start_free_gb=10.0, auto_stop_free_gb=5.0),
            disk_usage_fn=lambda _: _make_usage(500.0, 6.0),
        )

        class _FakeRecorder:
            directory = rec_dir
            storage_monitor = monitor

            def ensure_disk_space_for_start(self):
                return monitor.ensure_can_start_recording()

            def status(self):
                return {"recording": False, "storage": monitor.status()}

            def start(self, *_args, **_kwargs):
                raise AssertionError("recorder.start must not be reached when disk is low")

        cfg_path = tmp_path / "config.yaml"
        cfg_path.write_text("ros:\n  subscriptions:\n    - topic: /observation/joint_states\n      type: sensor_msgs/msg/JointState\n      enabled: true\n      outputs: [record]\n", encoding="utf-8")
        store = ConfigStore(cfg_path)
        store.load()

        runtime = SimpleNamespace(
            recorder=_FakeRecorder(),
            recording_ros=None,
            platform=None,
            upload_error=None,
            player=None,
            session_profile_metadata={},
            topic_health=lambda: {"/observation/joint_states": {"state": "ok", "hz": 100.0, "has_data": True}},
            storage_status=monitor.status,
            reclaim_storage=monitor.reclaim,
        )

        app = web.Application()
        register_recording_routes(app, store, runtime)
        async with TestClient(TestServer(app)) as client:
            # Precheck reports disk_low and ready=False
            resp = await client.get("/api/recording/precheck")
            assert resp.status == 200
            pre = await resp.json()
            assert pre["ready"] is False
            assert any(i.get("kind") == "disk_low" for i in pre["issues"])

            # POST /api/recording/start with force=True STILL returns 507
            resp = await client.post("/api/recording/start", json={"force": True, "filename": "x.mcap"})
            assert resp.status == 507
            body = await resp.json()
            assert body["ok"] is False and body["can_force"] is False and body["code"] == "DISK_SPACE_LOW"

            # GET /api/recording/storage and POST /api/recording/storage/reclaim
            resp = await client.get("/api/recording/storage")
            assert resp.status == 200
            st = await resp.json()
            assert st["ok"] is True and st["storage"]["level"] == "critical"

            resp = await client.post("/api/recording/storage/reclaim", json={"aggressive": True})
            assert resp.status == 200
            reclaimed = await resp.json()
            assert reclaimed["ok"] is True
            assert not src.exists()

    asyncio.run(_run())


def test_task_recorder_mcap_mp4_auto_cleans_verified_bundle_source(tmp_path, monkeypatch):
    from middleware.core.uploads.platform_connection import PlatformConnection
    from middleware.core.uploads.task_recording import TaskRecorder

    rec_dir = tmp_path / "recordings"
    cfg = {
        "ros": {"recording": {"directory": str(rec_dir), "format": "mcap_mp4"}},
        "uploads": {"queue_directory": str(tmp_path / "upload_queue")},
    }
    local_identity = {
        "local_robot_id": "robot-test-1",
        "profile_id": "x1l",
        "config_fingerprint": "a" * 64,
        "serial_no": None,
        "model_version_id": None,
    }
    platform = PlatformConnection(cfg, tmp_path, rec_dir, identity_provider=lambda: dict(local_identity))
    base = TopicRecorder(cfg["ros"]["recording"], tmp_path)
    base.storage_monitor = StorageMonitor(
        rec_dir,
        tmp_path / "runtime",
        StoragePolicy(bundle_source_policy="delete_verified", warn_free_gb=1.0, block_start_free_gb=0.5, auto_stop_free_gb=0.2),
        disk_usage_fn=lambda _: _make_usage(500.0, 200.0),
    )
    task_rec = TaskRecorder(base, platform)
    try:
        src_path = Path(task_rec.start("auto_clean_demo.mcap", {"profile_id": "x1l"}, {"mode": "local"}))
        assert src_path.parent.name == ".bundle_sources"
        assert task_rec.record({"topic": "/event", "payload": {"frame": 1}, "stamp_ns": time.time_ns()})
        task_rec.stop()
        deadline = time.monotonic() + 20.0
        while task_rec.pending and time.monotonic() < deadline:
            time.sleep(0.05)
        jobs = task_rec.records()
        assert len(jobs) == 1
        assert jobs[0]["state"] == "ready", jobs[0]
        assert jobs[0].get("bundle_source_freed_bytes", 0) > 0
        assert not src_path.exists(), "verified .bundle_sources/*.mcap should be automatically reclaimed"
        bundle_dir = rec_dir / "bundles" / src_path.stem
        ok, detail = verify_committed_bundle(bundle_dir, verify_sha256=True)
        assert ok is True, detail
    finally:
        task_rec.close()
        platform.stop()


def test_emergency_stop_for_disk_and_active_blockers():
    emitted = []
    stopped = []

    class _ActiveRec:
        def is_recording(self):
            return True

        def stop(self):
            stopped.append(True)
            return {"recording": False, "path": "/tmp/a.mcap"}

    rt = SimpleNamespace(
        recorder=_ActiveRec(),
        ros=None,
        platform=None,
        storage_uploads=None,
        _log=lambda *_args, **_kwargs: None,
        emit=lambda event, outputs: emitted.append((event, outputs)),
    )
    ctrl = RecordingController(rt)
    snap = {"level": "emergency", "code": "DISK_SPACE_CRITICAL", "reason": "磁盘空间耗尽"}
    ctrl.emergency_stop_for_disk(snap)
    assert stopped == [True]
    kinds = [ev["kind"] for ev, _ in emitted]
    assert "recording_stopped" in kinds and "recording_error" in kinds

    blockers_crit = evaluate_active_blockers(
        {"storage": {"enabled": True, "level": "critical", "reason": "仅剩 7.0 GB"}}
    )
    assert blockers_crit["state"] == "blocked"
    crit_item = next(i for i in blockers_crit["items"] if i["code"] == "disk_space_critical")
    assert crit_item["actions"][0]["id"] == "reclaim_storage"

    blockers_warn = evaluate_active_blockers(
        {"storage": {"enabled": True, "level": "warning", "reason": "剩余 22.0 GB"}}
    )
    assert blockers_warn["state"] == "warning"
    assert any(i["code"] == "disk_space_low" for i in blockers_warn["items"])


def test_config_validation_for_recording_storage():
    valid = validate_config(
        {
            "ros": {
                "recording": {
                    "format": "mcap_mp4",
                    "storage": {
                        "warn_free_gb": 25,
                        "block_start_free_gb": 8,
                        "auto_stop_free_gb": 4,
                        "bundle_source_policy": "keep_recent",
                        "bundle_source_keep_count": 2,
                        "log_max_age_days": 14,
                        "log_max_sessions": 20,
                        "log_max_total_mb": 512,
                    },
                }
            }
        }
    )
    assert valid["ros"]["recording"]["storage"]["bundle_source_policy"] == "keep_recent"

    with pytest.raises(ConfigError, match="bundle_source_policy"):
        validate_config({"ros": {"recording": {"storage": {"bundle_source_policy": "invalid_mode"}}}})

    with pytest.raises(ConfigError, match="warn_free_gb"):
        validate_config({"ros": {"recording": {"storage": {"warn_free_gb": -5}}}})
