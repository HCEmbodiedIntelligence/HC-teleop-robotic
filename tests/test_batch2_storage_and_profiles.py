"""Batch 2 regression tests: storage decoupling/WAL/TTL [SLIM-1][P1-1][R-3], profile logging & async store.save [P1-4], queue WAL/user_version [R-6]."""
from __future__ import annotations

import asyncio
from datetime import datetime, timedelta, timezone
import json
import logging
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import threading
from unittest.mock import AsyncMock, MagicMock, patch

from aiohttp.test_utils import TestClient, TestServer
import pytest

from middleware.core.app import MiddlewareRuntime, create_app
from middleware.core.config import ConfigStore, validate_config
from middleware.core.robot.robot_profiles import RobotProfileManager
from middleware.core.uploads.storage.manager import GenericUploadManager
from middleware.core.uploads.storage.standalone import create_standalone_app
from humanoid_upload.queue import Queue, SCHEMA_VERSION


def test_storage_decoupling_disable_skips_imports_and_routes(tmp_path: Path):
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text(
        "ros:\n  enabled: false\nvr:\n  enabled: false\n"
        "server:\n  host: 127.0.0.1\n  port: 7876\n  enable_generic_storage: false\n",
        encoding="utf-8",
    )
    probe = (
        "import json, sys; from unittest.mock import AsyncMock, patch; "
        "from middleware.core.config import ConfigStore; "
        "from middleware.core.app import MiddlewareRuntime, create_app; "
        "store = ConfigStore(sys.argv[1]); "
        "app = create_app(store); "
        "rt = MiddlewareRuntime(store.load(), store.path.parent); "
        "rt._init_storage_uploads(type('R', (), {'directory': store.path.parent})()); "
        "heavy = [m for m in ('middleware.core.uploads.storage.manager', "
        "'middleware.core.uploads.storage.api', "
        "'middleware.core.uploads.storage.firefox_cookies', "
        "'middleware.core.uploads.storage.qr_svg', "
        "'middleware.core.uploads.storage.providers.sftp') if m in sys.modules]; "
        "print(json.dumps({'heavy': heavy, 'storage_uploads': rt.storage_uploads is None}))"
    )
    proc = subprocess.run(
        [sys.executable, "-c", probe, str(cfg_path)],
        capture_output=True,
        text=True,
        check=True,
    )
    info = json.loads(proc.stdout.strip().splitlines()[-1])
    assert info["heavy"] == []
    assert info["storage_uploads"] is True

    async def check_http():
        with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
            MiddlewareRuntime, "stop", AsyncMock()
        ):
            app = create_app(ConfigStore(cfg_path))
            async with TestClient(TestServer(app)) as client:
                r = await client.get("/api/storage/status")
                assert r.status in (404, 405)  # catch-all OPTIONS route yields 405 when GET route is absent

    asyncio.run(check_http())


def test_lazy_provider_loading_and_standalone_app(tmp_path: Path):
    probe = (
        "import json, sys; "
        "from middleware.core.uploads.storage import create_provider; "
        "create_provider('webdav', {'endpoint': 'https://dav.example', 'username': 'u', 'password': 'p'}); "
        "unwanted = [m for m in ('middleware.core.uploads.storage.providers.sftp', "
        "'middleware.core.uploads.storage.providers.aliyun_drive', "
        "'middleware.core.uploads.storage.firefox_cookies', "
        "'middleware.core.uploads.storage.qr_svg', 'paramiko') if m in sys.modules]; "
        "print(json.dumps(unwanted))"
    )
    proc = subprocess.run(
        [sys.executable, "-c", probe], capture_output=True, text=True, check=True
    )
    assert json.loads(proc.stdout.strip().splitlines()[-1]) == []

    async def check_standalone():
        data_dir = tmp_path / "data"
        data_dir.mkdir()
        app = create_standalone_app(tmp_path / "storage", data_dir)
        async with TestClient(TestServer(app)) as client:
            rh = await client.get("/health")
            assert rh.status == 200
            assert (await rh.json())["service"] == "hc-storage-standalone"
            rp = await client.get("/api/storage/providers")
            assert rp.status == 200
            assert len((await rp.json())["providers"]) >= 7

    asyncio.run(check_standalone())


def test_storage_manager_sqlite_wal_migration_and_ttl_cap_pruning(tmp_path: Path):
    storage_dir = tmp_path / "storage"
    storage_dir.mkdir()
    data_dir = tmp_path / "recordings"
    data_dir.mkdir()

    # 1. Legacy jobs.json auto-migrates once into jobs.db (WAL) and recovers uploading -> paused
    legacy_jobs = {
        "version": 1,
        "jobs": {
            "job_active": {
                "id": "job_active",
                "dataset_id": "a.mcap",
                "dataset_name": "a.mcap",
                "dataset_format": "MCAP",
                "target_id": "t1",
                "target_name": "T1",
                "provider": "s3",
                "remote_dir": "/",
                "remote_path": "/a.mcap",
                "upload_mode": "preserve_tree",
                "state": "uploading",
                "total_files": 1,
                "completed_files": 0,
                "current_file": "",
                "total_bytes": 100,
                "uploaded_bytes": 50,
                "speed_bps": 10,
                "files": [{"relative_path": "a.mcap", "local_path": str(data_dir / "a.mcap"), "size": 100, "done": False, "checkpoint": {"part": 1}}],
                "error": "",
                "error_code": "",
                "retryable": True,
                "created_at": datetime.now(timezone.utc).isoformat(),
                "started_at": datetime.now(timezone.utc).isoformat(),
                "completed_at": "",
                "updated_at": datetime.now(timezone.utc).isoformat(),
            },
            "job_expired": {
                "id": "job_expired",
                "dataset_id": "old.mcap",
                "dataset_name": "old.mcap",
                "dataset_format": "MCAP",
                "target_id": "t1",
                "target_name": "T1",
                "provider": "s3",
                "remote_dir": "/",
                "remote_path": "/old.mcap",
                "upload_mode": "preserve_tree",
                "state": "completed",
                "total_files": 1,
                "completed_files": 1,
                "current_file": "",
                "total_bytes": 10,
                "uploaded_bytes": 10,
                "speed_bps": 0,
                "files": [],
                "error": "",
                "error_code": "",
                "retryable": True,
                "created_at": (datetime.now(timezone.utc) - timedelta(hours=48)).isoformat(),
                "started_at": "",
                "completed_at": (datetime.now(timezone.utc) - timedelta(hours=48)).isoformat(),
                "updated_at": (datetime.now(timezone.utc) - timedelta(hours=48)).isoformat(),
            },
        },
    }
    (storage_dir / "jobs.json").write_text(json.dumps(legacy_jobs), encoding="utf-8")

    mgr = GenericUploadManager(
        storage_dir, data_dir, terminal_ttl_sec=3600, max_terminal_jobs=2
    )
    try:
        assert (storage_dir / "jobs.db").is_file()
        assert (storage_dir / "jobs.json.migrated").is_file()
        assert not (storage_dir / "jobs.json").exists()

        with mgr._db_lock:
            conn = mgr._ensure_jobs_db_locked()
            assert conn.execute("PRAGMA journal_mode").fetchone()[0].lower() == "wal"
            assert conn.execute("PRAGMA synchronous").fetchone()[0] == 1

        ids = {j["id"]: j for j in mgr.list_jobs()}
        assert "job_active" in ids
        assert ids["job_active"]["state"] == "paused"
        assert "job_expired" not in ids

        # 2. Cap pruning keeps active jobs untouched and trims oldest terminal jobs to cap=2
        now = datetime.now(timezone.utc)
        with mgr._lock:
            for idx in range(4):
                ts = (now - timedelta(minutes=10 - idx)).isoformat()
                jid = f"term_{idx}"
                job = {
                    "id": jid,
                    "dataset_id": f"{jid}.mcap",
                    "dataset_name": f"{jid}.mcap",
                    "dataset_format": "MCAP",
                    "target_id": "t1",
                    "target_name": "T1",
                    "provider": "s3",
                    "remote_dir": "/",
                    "remote_path": f"/{jid}.mcap",
                    "upload_mode": "preserve_tree",
                    "state": "completed",
                    "total_files": 1,
                    "completed_files": 1,
                    "current_file": "",
                    "total_bytes": 1,
                    "uploaded_bytes": 1,
                    "speed_bps": 0,
                    "files": [],
                    "error": "",
                    "error_code": "",
                    "retryable": True,
                    "created_at": ts,
                    "started_at": ts,
                    "completed_at": ts,
                    "updated_at": ts,
                }
                mgr._jobs[jid] = job
                mgr._save_job_locked(job)
            pruned = mgr._prune_terminal_jobs_locked(now.timestamp())
            assert pruned == 2

        remaining = {j["id"] for j in mgr.list_jobs()}
        assert remaining == {"job_active", "term_2", "term_3"}
    finally:
        mgr.stop()


def test_robot_profiles_logs_corrupt_files_and_routes_save_off_event_loop(
    tmp_path: Path, caplog
):
    profiles_dir = tmp_path / "robots"
    bad_bot = profiles_dir / "bad_bot"
    bad_bot.mkdir(parents=True)
    (bad_bot / "urdf").mkdir()
    (bad_bot / "urdf" / "broken.urdf").write_text("<not-valid-xml", encoding="utf-8")

    mgr = RobotProfileManager(profiles_dir)
    with caplog.at_level(logging.WARNING, logger="middleware.core.robot.robot_profiles"):
        listed = mgr.list()
    assert any(item["id"] == "bad_bot" and item["schema"] == "invalid" for item in listed)
    assert any("URDF" in rec.message or "bad_bot" in rec.message for rec in caplog.records)

    # Verify async routes invoke store.save on a non-event-loop worker thread
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text("ros:\n  enabled: false\nvr:\n  enabled: false\n", encoding="utf-8")

    async def verify_async_save():
        store = ConfigStore(cfg_path)
        save_threads: list[int] = []
        orig_save = store.save

        def tracked_save(val):
            save_threads.append(threading.get_ident())
            return orig_save(val)

        store.save = tracked_save  # type: ignore[method-assign]
        with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
            MiddlewareRuntime, "stop", AsyncMock()
        ):
            app = create_app(store)
            main_tid = threading.get_ident()
            async with TestClient(TestServer(app)) as client:
                r_sim = await client.put(
                    "/api/simulation/options",
                    json={"headless": True, "with_control": False, "debug_joints": False},
                )
                assert r_sim.status == 200
                cfg = await (await client.get("/api/config")).json()
                r_cfg = await client.put("/api/config", json=cfg)
                assert r_cfg.status == 200
        assert len(save_threads) == 2
        assert all(tid != main_tid for tid in save_threads)

    asyncio.run(verify_async_save())


def test_upload_client_queue_uses_wal_user_version_and_persistent_connection(tmp_path: Path):
    q_dir = tmp_path / "upload_queue"
    q = Queue(q_dir)
    try:
        with q.connect() as db:
            assert db.execute("PRAGMA user_version").fetchone()[0] == SCHEMA_VERSION
            assert db.execute("PRAGMA journal_mode").fetchone()[0].lower() == "wal"
            assert db.execute("PRAGMA synchronous").fetchone()[0] == 1
        conn_obj = q._db
        assert conn_obj is not None
        with q.connect() as db2:
            assert db2 is conn_obj
    finally:
        q.close()
        assert q._db is None

    # Re-opening an already-migrated queue must NOT re-run _migrate_schema_locked
    with patch.object(Queue, "_migrate_schema_locked") as mock_mig:
        q2 = Queue(q_dir)
        try:
            mock_mig.assert_not_called()
        finally:
            q2.close()
