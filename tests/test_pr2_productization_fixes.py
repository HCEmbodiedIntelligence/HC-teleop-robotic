"""Regression tests for P0/P1/P2 productization fixes."""
from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_hc_teleop_default_and_service_unit_contracts():
    default_txt = (REPO_ROOT / "tools/packaging/systemd/hc-teleop.default").read_text(encoding="utf-8")
    assert "\nROS_DOMAIN_ID=0\n" in default_txt
    assert "\nHC_AUTH_ENABLED=false\n" in default_txt
    assert "lan_session_token" in default_txt
    assert "HC_LEROBOT_VENV" in default_txt

    svc_txt = (REPO_ROOT / "tools/packaging/systemd/hc-teleop.service").read_text(encoding="utf-8")
    assert "hc-x1.service" in svc_txt
    assert "watchdog-camera-driver.service" in svc_txt

    shm_xml = REPO_ROOT / "tools/runtime/shm_profile.default.xml"
    assert shm_xml.is_file()
    xml_txt = shm_xml.read_text(encoding="utf-8")
    assert "<type>SHM</type>" in xml_txt
    assert "<type>UDPv4</type>" in xml_txt
    assert "192.168." not in xml_txt


def test_common_env_readonly_lerobot_venv_and_bundled_shm_fallback(tmp_path: Path):
    ro_root = tmp_path / "ro_pkg"
    (ro_root / "tools/runtime").mkdir(parents=True)
    for fname in ("common_env.sh", "shm_profile.default.xml"):
        (ro_root / "tools/runtime" / fname).write_text(
            (REPO_ROOT / "tools/runtime" / fname).read_text(encoding="utf-8"),
            encoding="utf-8",
        )
    rt_dir = tmp_path / "var_lib_hc"
    rt_dir.mkdir()
    fake_home = tmp_path / "empty_home"
    fake_home.mkdir()

    ro_root.chmod(0o555)
    try:
        env = {
            "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
            "HOME": str(fake_home),
            "HC_TELEOP_RUNTIME_DIR": str(rt_dir),
        }
        proc = subprocess.run(
            [
                "bash",
                "-c",
                (
                    f'source "{ro_root}/tools/runtime/common_env.sh"; '
                    f'hc_init_runtime_paths "{ro_root}"; '
                    'hc_configure_rmw; '
                    'printf "%s|%s" "$HC_LEROBOT_VENV" "$FASTRTPS_DEFAULT_PROFILES_FILE"'
                ),
            ],
            env=env,
            capture_output=True,
            text=True,
            check=True,
        )
    finally:
        ro_root.chmod(0o755)

    venv_val, shm_val = proc.stdout.split("|", 1)
    assert Path(venv_val) == rt_dir / ".venv-lerobot"
    assert Path(shm_val) == ro_root / "tools/runtime/shm_profile.default.xml"


def test_lerobot_writer_python_finds_runtime_dir_venv(tmp_path: Path, monkeypatch):
    from middleware.core.recording import lerobot_export

    rt_dir = tmp_path / "var_lib_hc"
    py_bin = rt_dir / ".venv-lerobot/bin/python"
    py_bin.parent.mkdir(parents=True)
    py_bin.write_text("#!/bin/sh\n", encoding="utf-8")
    py_bin.chmod(0o755)

    monkeypatch.delenv("LEROBOT_PYTHON", raising=False)
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(rt_dir))
    monkeypatch.setenv("HC_LEROBOT_VENV", str(tmp_path / "nonexistent/.venv-lerobot"))
    monkeypatch.setattr(lerobot_export, "ROOT", tmp_path / "ro_opt")

    assert lerobot_export.writer_python() == py_bin


def test_ephemeral_lan_token_persisted_0600_and_cleaned_on_shutdown(tmp_path: Path, monkeypatch, capsys):
    from middleware.core.app import create_app
    from middleware.core.config import ConfigStore

    rt_dir = tmp_path / "runtime"
    rt_dir.mkdir()
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text(
        "server:\n"
        "  host: 127.0.0.1\n"
        "  port: 7876\n"
        "  auth:\n"
        "    enabled: true\n"
        "ros:\n"
        "  enabled: false\n"
        "vr:\n"
        "  enabled: false\n",
        encoding="utf-8",
    )
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(rt_dir))
    monkeypatch.delenv("HC_AUTH_ENABLED", raising=False)
    monkeypatch.delenv("HC_AUTH_TOKEN", raising=False)

    app = create_app(ConfigStore(cfg_path))
    out = capsys.readouterr().out
    tok_file = rt_dir / "lan_session_token"
    assert tok_file.is_file()
    mode = stat.S_IMODE(tok_file.stat().st_mode)
    assert mode == 0o600
    token = tok_file.read_text(encoding="utf-8").strip()
    assert len(token) >= 16
    assert f"[auth] LAN session token (use to log in): {token}" in out
    assert f"[auth] Ephemeral token file (mode 0600): {tok_file}" in out

    # Verify start.sh redaction regex redacts the secret line but preserves the path hint line
    redact_re = re.compile(r"(\[auth\] LAN session token[^:]*:[ \t]*).*")
    redacted = "\n".join(redact_re.sub(r"\1[REDACTED]", line) for line in out.splitlines())
    assert token not in redacted
    assert f"[auth] Ephemeral token file (mode 0600): {tok_file}" in redacted

    async def _exercise_shutdown():
        async with TestClient(TestServer(app)) as client:
            resp = await client.get("/health")
            assert resp.status == 200
        # shutdown hook removes ephemeral token file
        assert not tok_file.exists()

    asyncio.run(_exercise_shutdown())


def test_storage_guard_cleans_real_inspection_json_sidecar(tmp_path: Path):
    from middleware.core.storage_guard import (
        canonical_json_bytes,
        reclaim_verified_bundle_source,
        sweep_verified_bundle_sources,
        StoragePolicy,
    )
    import hashlib

    rec_dir = tmp_path / "topic_recordings"
    src_dir = rec_dir / ".bundle_sources"
    bundle_dir = rec_dir / "bundles" / "ros2_20261229_133000_abcd1234"
    src_dir.mkdir(parents=True)
    bundle_dir.mkdir(parents=True)

    mcap_magic = b"\x89MCAP0\r\n"
    raw_bytes = mcap_magic + b"payload" + mcap_magic
    src = src_dir / "ros2_20261229_133000_abcd1234.mcap"
    src.write_bytes(raw_bytes)
    insp = src_dir / f".{src.name}.inspection.json"
    insp.write_text('{"ok": true}', encoding="utf-8")

    raw_mcap = bundle_dir / "raw.mcap"
    raw_mcap.write_bytes(raw_bytes)
    session = {"schema_version": "v1", "session_id": "rec1", "videos": []}
    (bundle_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
    manifest = {
        "state": "completed",
        "session_sha256": hashlib.sha256(canonical_json_bytes(session)).hexdigest(),
        "committed": [
            {
                "path": "raw.mcap",
                "size_bytes": len(raw_bytes),
                "sha256": hashlib.sha256(raw_bytes).hexdigest(),
                "crc64": "0",
            }
        ],
    }
    (bundle_dir / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")

    res = reclaim_verified_bundle_source(rec_dir, src)
    assert res["reclaimed"] is True
    assert not src.exists()
    assert not insp.exists()

    # Orphaned .inspection.json left without .mcap is also swept cleanly
    orphan = src_dir / ".ros2_orphan.mcap.inspection.json"
    orphan.write_text("{}", encoding="utf-8")
    sweep = sweep_verified_bundle_sources(rec_dir, StoragePolicy(bundle_sidecar_max_age_hours=0.0))
    assert not orphan.exists()
    assert sweep["freed_bytes"] >= 2


def test_bundle_export_progress_visible_and_cleanup_removes_sidecars(tmp_path: Path):
    from middleware.core.recording.export_progress import ExportProgress, progress_path
    from middleware.core.recording.topic_recorder import TopicRecorder

    rec_dir = tmp_path / "topic_recordings"
    recorder = TopicRecorder({"directory": str(rec_dir), "format": "mcap_mp4"}, tmp_path)
    src_dir = rec_dir / ".bundle_sources"
    src_dir.mkdir(parents=True, exist_ok=True)
    src = src_dir / "ros2_demo.mcap"
    src.write_bytes(b"\x89MCAP0\r\n\x89MCAP0\r\n")
    insp = src_dir / f".{src.name}.inspection.json"
    insp.write_text("{}", encoding="utf-8")
    recorder.path = src

    recorder._mark_bundle_export_pending()
    st = recorder.status()
    assert st["export_state"] == "exporting"
    assert st["export_progress"].get("state") == "exporting"

    listing = recorder.list_recordings("all")
    assert any(item["id"] == "bundle:ros2_demo" and item["export_state"] == "exporting" for item in listing)
    assert recorder.recording_format_counts()["bundle"] == 1

    # Simulate progress advance then commit
    bundle_dir = rec_dir / "bundles" / "ros2_demo"
    ExportProgress(progress_path(bundle_dir)).update("正在封装视频与传感器数据", 55, 55, 100, "B", force=True)
    assert recorder.export_progress()["percent"] == 55.0

    bundle_dir.mkdir(parents=True, exist_ok=True)
    (bundle_dir / "session.json").write_text(
        json.dumps(
            {
                "schema_version": "v1",
                "session_id": "s1",
                "capture_started_at": "2026-12-29T00:00:00+00:00",
                "capture_ended_at": "2026-12-29T00:00:05+00:00",
                "videos": [],
            }
        ),
        encoding="utf-8",
    )
    (bundle_dir / "raw.mcap").write_bytes(b"\x89MCAP0\r\n\x89MCAP0\r\n")
    progress_path(bundle_dir).unlink(missing_ok=True)

    st_done = recorder.status()
    assert st_done["export_state"] == "completed"
    assert st_done["export_progress"]["percent"] == 100.0

    recorder.delete_recording("bundle:ros2_demo")
    assert not bundle_dir.exists()
    assert not insp.exists()


def test_malformed_webrtc_offer_returns_400_without_error_traceback():
    from middleware.core.media.camera_api import register_camera_routes

    class _Camera:
        async def offer(self, body):
            if "candidate" not in body.get("sdp", ""):
                raise RuntimeError("ValueError: Offer has no ICE candidates")
            return {"sdp": "v=0", "type": "answer"}

    class _Runtime:
        def __init__(self):
            self.config = {"camera": {"enabled": True}}
            self.cameras = {"head": _Camera()}
            self.logs = []

        def _log(self, level, message):
            self.logs.append((level, message))

    async def _scenario():
        rt = _Runtime()
        app = web.Application()
        register_camera_routes(app, rt)
        async with TestClient(TestServer(app)) as client:
            r1 = await client.post("/offer/head", data="not-json", headers={"Content-Type": "application/json"})
            assert r1.status == 400
            r2 = await client.post("/offer/head", json={})
            assert r2.status == 400
            r3 = await client.post("/offer/head", json={"sdp": "v=0\r\n", "type": "offer"})
            assert r3.status == 400
            r4 = await client.post("/offer/head", json={"sdp": "v=0\r\na=candidate:1\r\n", "type": "offer"})
            assert r4.status == 200
        assert all(level != "error" for level, _ in rt.logs)

    asyncio.run(_scenario())
