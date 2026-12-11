"""Comprehensive tests for universal storage providers, encrypted store, upload queue, and /api/storage/*."""
from __future__ import annotations

import asyncio
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import stat
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock, patch
from urllib.parse import parse_qs, urlsplit

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from middleware.core.uploads.storage import (
    ConnectionResult,
    FieldSpec,
    GenericUploadManager,
    ProviderCapabilities,
    ProviderSpec,
    RemoteEntry,
    StorageError,
    StorageProvider,
    UploadResult,
    create_provider,
    list_provider_specs,
    register_storage_routes,
)
from middleware.core.uploads.storage.credentials import SecretBox
from middleware.core.uploads.storage.providers.s3 import S3Provider, _sign_v4
from middleware.core.uploads.storage.providers.webdav import WebDavProvider


# ── Helpers: Local mock S3 & WebDAV HTTP servers ─────────────────────────────


class _MockS3State:
    def __init__(self) -> None:
        self.objects: dict[str, bytes] = {}
        self.multipart: dict[str, dict[int, bytes]] = {}
        self.upload_calls: list[tuple[str, str]] = []
        self.fail_part_once: int | None = None


def _start_mock_s3():
    state = _MockS3State()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _parse(self):
            parsed = urlsplit(self.path)
            parts = parsed.path.lstrip("/").split("/", 1)
            bucket = parts[0]
            key = parts[1] if len(parts) > 1 else ""
            qs = parse_qs(parsed.query, keep_blank_values=True)
            return bucket, key, qs

        def do_GET(self):
            bucket, key, qs = self._parse()
            assert self.headers.get("Authorization", "").startswith("AWS4-HMAC-SHA256")
            if "list-type" in qs:
                prefix = (qs.get("prefix") or [""])[0]
                delimiter = (qs.get("delimiter") or [""])[0]
                folders: set[str] = set()
                contents: list[tuple[str, int]] = []
                for k, data in sorted(state.objects.items()):
                    if not k.startswith(prefix):
                        continue
                    rest = k[len(prefix) :]
                    if delimiter and delimiter in rest:
                        folders.add(prefix + rest.split(delimiter, 1)[0] + delimiter)
                    elif rest:
                        contents.append((k, len(data)))
                xml = ['<ListBucketResult xmlns="http://s3.amazonaws.com/doc/2006-03-01/">']
                for f in sorted(folders):
                    xml.append(f"<CommonPrefixes><Prefix>{f}</Prefix></CommonPrefixes>")
                for k, sz in contents:
                    xml.append(f"<Contents><Key>{k}</Key><Size>{sz}</Size></Contents>")
                xml.append("</ListBucketResult>")
                body = "".join(xml).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/xml")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_response(404)
            self.end_headers()

        def do_POST(self):
            _, key, qs = self._parse()
            length = int(self.headers.get("Content-Length") or 0)
            _ = self.rfile.read(length) if length else b""
            if "uploads" in qs:
                uid = f"upload-{len(state.multipart) + 1}"
                state.multipart[uid] = {}
                body = f"<InitiateMultipartUploadResult><UploadId>{uid}</UploadId></InitiateMultipartUploadResult>".encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/xml")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if "uploadId" in qs:
                uid = qs["uploadId"][0]
                chunks = state.multipart.pop(uid)
                assembled = b"".join(chunks[n] for n in sorted(chunks))
                state.objects[key] = assembled
                body = b'<CompleteMultipartUploadResult><ETag>"combined-etag"</ETag></CompleteMultipartUploadResult>'
                self.send_response(200)
                self.send_header("Content-Type", "application/xml")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_response(400)
            self.end_headers()

        def do_PUT(self):
            _, key, qs = self._parse()
            length = int(self.headers.get("Content-Length") or 0)
            data = self.rfile.read(length) if length else b""
            if "uploadId" in qs and "partNumber" in qs:
                uid = qs["uploadId"][0]
                part_num = int(qs["partNumber"][0])
                state.upload_calls.append(("part", f"{uid}:{part_num}"))
                if state.fail_part_once == part_num:
                    state.fail_part_once = None
                    self.send_response(503)
                    self.end_headers()
                    return
                state.multipart[uid][part_num] = data
                self.send_response(200)
                self.send_header("ETag", f'"etag-{part_num}"')
                self.end_headers()
                return
            state.upload_calls.append(("put", key))
            state.objects[key] = data
            self.send_response(200)
            self.send_header("ETag", '"single-etag"')
            self.end_headers()

        def do_DELETE(self):
            _, _, qs = self._parse()
            if "uploadId" in qs:
                state.multipart.pop(qs["uploadId"][0], None)
            self.send_response(204)
            self.end_headers()

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, state


def _start_mock_webdav():
    files: dict[str, bytes] = {}
    dirs: set[str] = {"/"}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _rel(self):
            raw = urlsplit(self.path).path
            if raw.startswith("/dav"):
                raw = raw[4:] or "/"
            return "/" + raw.strip("/") if raw.strip("/") else "/"

        def _auth_ok(self):
            return self.headers.get("Authorization") == "Basic dXNlcjpwYXNz"  # user:pass

        def do_PROPFIND(self):
            if not self._auth_ok():
                self.send_response(401)
                self.end_headers()
                return
            length = int(self.headers.get("Content-Length") or 0)
            if length:
                self.rfile.read(length)
            rel = self._rel()
            depth = self.headers.get("Depth", "1")
            responses = [
                f"<d:response><d:href>/dav{rel}</d:href><d:propstat><d:prop>"
                f"<d:resourcetype><d:collection/></d:resourcetype>"
                f"<d:quota-used-bytes>1000</d:quota-used-bytes>"
                f"<d:quota-available-bytes>9000</d:quota-available-bytes>"
                f"</d:prop></d:propstat></d:response>"
            ]
            if depth == "1":
                prefix = "" if rel == "/" else rel
                for d in sorted(dirs):
                    if d != rel and d.startswith(prefix + "/") and "/" not in d[len(prefix) + 1 :]:
                        responses.append(
                            f"<d:response><d:href>/dav{d}/</d:href><d:propstat><d:prop>"
                            f"<d:resourcetype><d:collection/></d:resourcetype>"
                            f"</d:prop></d:propstat></d:response>"
                        )
                for fpath, content in sorted(files.items()):
                    if fpath.startswith(prefix + "/") and "/" not in fpath[len(prefix) + 1 :]:
                        responses.append(
                            f"<d:response><d:href>/dav{fpath}</d:href><d:propstat><d:prop>"
                            f"<d:resourcetype/><d:getcontentlength>{len(content)}</d:getcontentlength>"
                            f"</d:prop></d:propstat></d:response>"
                        )
            body = (
                '<?xml version="1.0" encoding="utf-8"?>'
                '<d:multistatus xmlns:d="DAV:">' + "".join(responses) + "</d:multistatus>"
            ).encode("utf-8")
            self.send_response(207)
            self.send_header("Content-Type", "application/xml")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_MKCOL(self):
            if not self._auth_ok():
                self.send_response(401)
                self.end_headers()
                return
            rel = self._rel()
            if rel in dirs:
                self.send_response(405)
            else:
                dirs.add(rel)
                self.send_response(201)
            self.end_headers()

        def do_PUT(self):
            if not self._auth_ok():
                self.send_response(401)
                self.end_headers()
                return
            length = int(self.headers.get("Content-Length") or 0)
            data = self.rfile.read(length) if length else b""
            files[self._rel()] = data
            self.send_response(201)
            self.send_header("ETag", '"dav-etag"')
            self.end_headers()

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, files, dirs


def _make_sample_datasets(data_dir: Path) -> None:
    (data_dir / "demo_run.mcap").write_bytes(b"MCAP-DATA-" * 200)
    (data_dir / "demo_run.takeovers.json").write_text('{"events":[]}', encoding="utf-8")
    lerobot = data_dir / "lerobot" / "x1l_pick"
    (lerobot / "meta").mkdir(parents=True)
    (lerobot / "data").mkdir(parents=True)
    (lerobot / "videos" / "cam_head").mkdir(parents=True)
    (lerobot / "meta" / "info.json").write_text(
        json.dumps({"total_frames": 10, "total_episodes": 1, "fps": 15, "features": {}}),
        encoding="utf-8",
    )
    (lerobot / "data" / "chunk-000.parquet").write_bytes(b"PARQUET" * 50)
    (lerobot / "videos" / "cam_head" / "ep0.mp4").write_bytes(b"MP4BYTES" * 100)


# ── Unit Tests ───────────────────────────────────────────────────────────────


def test_secret_box_0600_and_roundtrip(tmp_path):
    key_file = tmp_path / "creds" / ".master.key"
    box = SecretBox(key_file)
    assert key_file.exists()
    assert stat.S_IMODE(key_file.stat().st_mode) == 0o600
    enc = box.encrypt_str("super-secret-sk")
    assert enc.startswith("enc:v1:")
    assert "super-secret-sk" not in enc
    assert box.decrypt_str(enc) == "super-secret-sk"
    # Re-loading with the persisted key decrypts cleanly
    box2 = SecretBox(key_file)
    assert box2.decrypt_str(enc) == "super-secret-sk"
    enc_dict = box.encrypt_dict({"access_token": "tok_123", "refresh_token": "ref_456"})
    assert box2.decrypt_dict(enc_dict) == {"access_token": "tok_123", "refresh_token": "ref_456"}


def test_provider_registry_lists_all_builtin_providers():
    specs = {spec["id"]: spec for spec in list_provider_specs()}
    assert {"s3", "baidu_pan", "aliyun_drive", "onedrive", "webdav", "sftp", "huggingface"} <= set(specs)
    assert specs["s3"]["category"] == "object_storage"
    assert len(specs["s3"]["presets"]) >= 5
    assert specs["baidu_pan"]["capabilities"]["oauth_authorize"] is True
    assert specs["aliyun_drive"]["capabilities"]["oauth_qrcode"] is True
    assert specs["onedrive"]["capabilities"]["oauth_device_code"] is True
    assert specs["webdav"]["capabilities"]["browse_dirs"] is True
    assert specs["sftp"]["capabilities"]["resumable"] is True
    assert specs["huggingface"]["category"] == "dataset_hub"


def test_s3_provider_single_and_resumable_multipart_upload(tmp_path):
    server, state = _start_mock_s3()
    try:
        endpoint = f"http://127.0.0.1:{server.server_port}"
        provider = create_provider(
            "s3",
            {
                "endpoint": endpoint,
                "bucket": "robotics",
                "region": "us-east-1",
                "access_key_id": "AKIA_TEST",
                "secret_access_key": "SECRET_TEST",
                "base_path": "teleop",
                "force_path_style": True,
            },
        )
        conn = provider.test_connection()
        assert conn.ok is True

        # Single-part PUT
        small = tmp_path / "small.mcap"
        small.write_bytes(b"hello-s3")
        res = provider.upload_file(small, "/teleop/small.mcap")
        assert res.size == 8
        assert state.objects["teleop/small.mcap"] == b"hello-s3"

        # Directory listing
        entries = provider.list_dir("/")
        assert any(e.is_dir and e.name == "teleop" for e in entries)
        sub_entries = provider.list_dir("/teleop")
        assert any(not e.is_dir and e.name == "small.mcap" for e in sub_entries)

        # Multipart resumable upload: simulate failure on part 2, then resume without re-uploading part 1!
        big = tmp_path / "big.bin"
        big_data = (b"A" * 512) + (b"B" * 512) + (b"C" * 200)
        big.write_bytes(big_data)
        checkpoints: list[dict] = []
        state.fail_part_once = 2

        with patch("middleware.core.uploads.storage.providers.s3.MIN_PART_SIZE_BYTES", 512), \
             patch.object(provider, "config", {**provider.config, "part_size_mb": 1}):
            # Force part_size = 512 by patching max(MIN_PART_SIZE_BYTES, ...) via a tiny wrapper
            with patch("middleware.core.uploads.storage.providers.s3.DEFAULT_PART_SIZE_MB", 0):
                pass
        # Direct test with 11 MiB > 5 MiB part size using real 5 MiB minimum
        real_big = tmp_path / "real_big.bin"
        chunk1 = os.urandom(5 * 1024 * 1024)
        chunk2 = os.urandom(2 * 1024 * 1024)
        real_big.write_bytes(chunk1 + chunk2)
        provider.config["part_size_mb"] = 5
        state.upload_calls.clear()
        state.fail_part_once = 2
        with pytest.raises(StorageError) as exc_info:
            provider.upload_file(
                real_big,
                "/teleop/real_big.bin",
                save_checkpoint=lambda ckpt: checkpoints.append(dict(ckpt)),
            )
        assert exc_info.value.retryable is True
        assert checkpoints and "1" in checkpoints[-1]["parts"]

        # Resume from saved checkpoint: part 1 must NOT be uploaded again!
        state.upload_calls.clear()
        res2 = provider.upload_file(
            real_big,
            "/teleop/real_big.bin",
            checkpoint=checkpoints[-1],
            save_checkpoint=lambda ckpt: checkpoints.append(dict(ckpt)),
        )
        assert res2.size == len(chunk1) + len(chunk2)
        assert state.upload_calls == [("part", f"{checkpoints[-1]['upload_id']}:2")]
        assert state.objects["teleop/real_big.bin"] == chunk1 + chunk2
    finally:
        server.shutdown()


def test_webdav_provider_browse_mkdir_and_streaming_upload(tmp_path):
    server, files, dirs = _start_mock_webdav()
    try:
        provider = create_provider(
            "webdav",
            {
                "endpoint": f"http://127.0.0.1:{server.server_port}/dav",
                "username": "user",
                "password": "pass",
                "base_path": "/teleop_datasets",
            },
        )
        check = provider.test_connection()
        assert check.ok is True
        assert check.quota_used == 1000
        assert check.quota_total == 10000

        provider.ensure_dir("/teleop_datasets/x1l")
        assert "/teleop_datasets" in dirs
        assert "/teleop_datasets/x1l" in dirs

        sample = tmp_path / "clip.mcap"
        sample.write_bytes(b"WEBDAV-BYTES" * 1000)
        progress_points: list[int] = []
        res = provider.upload_file(
            sample,
            "/teleop_datasets/x1l/clip.mcap",
            progress_cb=lambda sent, _total: progress_points.append(sent),
        )
        assert res.size == len(b"WEBDAV-BYTES" * 1000)
        assert files["/teleop_datasets/x1l/clip.mcap"] == sample.read_bytes()
        assert progress_points[-1] == res.size

        entries = provider.list_dir("/teleop_datasets/x1l")
        assert [e.name for e in entries] == ["clip.mcap"]
    finally:
        server.shutdown()


def test_oauth_cloud_drives_authorize_exchange_refresh_and_poll(tmp_path):
    data_dir = tmp_path / "data"
    data_dir.mkdir()
    mgr = GenericUploadManager(tmp_path / "storage", data_dir)

    # 1. Baidu Pan OAuth2 authorize -> callback -> encrypted token persistence
    baidu = mgr.create_target(
        {
            "name": "个人百度网盘",
            "provider": "baidu_pan",
            "config": {
                "client_id": "baidu_app_key",
                "client_secret": "baidu_secret_key",
                "base_path": "/apps/hc_teleop",
            },
        }
    )
    assert baidu["oauth_connected"] is False
    assert "client_secret" in baidu["configured_secrets"]
    assert baidu["config"]["client_secret"] == ""

    started = mgr.start_oauth(baidu["id"], "http://127.0.0.1:7876/api/storage/oauth/callback")
    assert "openapi.baidu.com/oauth/2.0/authorize" in started["auth_url"]
    assert started["state"]

    fake_token_resp = MagicMock(status_code=200)
    fake_token_resp.json.return_value = {
        "access_token": "bd_access_1",
        "refresh_token": "bd_refresh_1",
        "expires_in": 3600,
    }
    fake_uinfo_resp = MagicMock(status_code=200)
    fake_uinfo_resp.json.return_value = {"errno": 0, "netdisk_name": "RobotUser", "vip_type": 2}
    fake_quota_resp = MagicMock(status_code=200)
    fake_quota_resp.json.return_value = {"errno": 0, "used": 500, "total": 5000}

    with patch("requests.get", return_value=fake_token_resp), \
         patch("requests.request", side_effect=[fake_uinfo_resp, fake_quota_resp]):
        completed = mgr.complete_oauth_callback(started["state"], "auth_code_xyz")
    assert completed["ok"] is True
    assert completed["target"]["oauth_connected"] is True
    assert completed["check"]["account"] == "RobotUser (超级会员)"
    # Verify raw token is NOT stored in plaintext on disk
    raw_disk = (tmp_path / "storage" / "targets.json").read_text(encoding="utf-8")
    assert "bd_access_1" not in raw_disk
    assert "baidu_secret_key" not in raw_disk
    assert "enc:v1:" in raw_disk

    # Reusing CSRF state must fail
    with pytest.raises(StorageError) as err:
        mgr.complete_oauth_callback(started["state"], "auth_code_xyz")
    assert err.value.code == "OAUTH_STATE_INVALID"

    # 2. OneDrive Device Code flow polling
    od = mgr.create_target(
        {
            "name": "实验室 OneDrive",
            "provider": "onedrive",
            "config": {"client_id": "azure-client-id", "tenant_id": "common", "base_path": "/robots"},
        }
    )
    dc_resp = MagicMock(status_code=200)
    dc_resp.json.return_value = {
        "device_code": "secret_dc",
        "user_code": "ABCD-1234",
        "verification_uri": "https://microsoft.com/devicelogin",
        "interval": 2,
    }
    with patch("requests.post", return_value=dc_resp):
        dc_started = mgr.start_oauth(od["id"], "", mode="device_code")
    assert dc_started["user_code"] == "ABCD-1234"
    assert "device_code" not in dc_started  # never leaked to browser

    pending_resp = MagicMock(status_code=400)
    pending_resp.json.return_value = {"error": "authorization_pending"}
    with patch("requests.post", return_value=pending_resp):
        polled1 = mgr.poll_oauth(od["id"], dc_started["state"])
    assert polled1["status"] == "pending"

    done_resp = MagicMock(status_code=200)
    done_resp.json.return_value = {"access_token": "od_tok", "refresh_token": "od_ref", "expires_in": 3600}
    drive_resp = MagicMock(status_code=200)
    drive_resp.json.return_value = {
        "driveType": "personal",
        "owner": {"user": {"displayName": "Alice"}},
        "quota": {"used": 100, "total": 1000},
    }
    with patch("requests.post", return_value=done_resp), patch("requests.request", return_value=drive_resp):
        polled2 = mgr.poll_oauth(od["id"], dc_started["state"])
    assert polled2["status"] == "authorized"
    assert polled2["target"]["oauth_connected"] is True

    # 3. Aliyun Drive QR code login
    ali = mgr.create_target(
        {
            "name": "阿里云盘备份",
            "provider": "aliyun_drive",
            "config": {"client_id": "ali_id", "client_secret": "ali_sec", "base_path": "/datasets"},
        }
    )
    qr_resp = MagicMock(status_code=200)
    qr_resp.json.return_value = {"sid": "qr_sid_1", "qrCodeUrl": "https://example.invalid/qr.png"}
    with patch("requests.post", return_value=qr_resp):
        qr_started = mgr.start_oauth(ali["id"], "", mode="qrcode")
    assert qr_started["mode"] == "qrcode"
    assert qr_started["qr_code_url"] == "https://example.invalid/qr.png"


def test_manager_end_to_end_preserve_tree_zip_and_auto_upload(tmp_path):
    server, state = _start_mock_s3()
    try:
        data_dir = tmp_path / "recordings"
        data_dir.mkdir()
        _make_sample_datasets(data_dir)

        mgr = GenericUploadManager(tmp_path / "storage", data_dir)
        mgr.start()
        try:
            target = mgr.create_target(
                {
                    "name": "本地 MinIO",
                    "provider": "s3",
                    "preset": "minio",
                    "config": {
                        "endpoint": f"http://127.0.0.1:{server.server_port}",
                        "bucket": "datasets",
                        "region": "us-east-1",
                        "access_key_id": "minioadmin",
                        "secret_access_key": "minioadmin",
                        "base_path": "x1l",
                        "force_path_style": True,
                    },
                    "set_default": True,
                }
            )
            # Update target without re-sending secret -> secret must be preserved!
            updated = mgr.update_target(target["id"], {"name": "本地 MinIO 主桶", "config": {**target["config"], "base_path": "x1l_v2"}})
            assert updated["name"] == "本地 MinIO 主桶"
            assert "secret_access_key" in updated["configured_secrets"]

            # Default upload master switch must be OFF until user explicitly enables it
            assert mgr.status()["settings"]["enabled"] is False
            with pytest.raises(StorageError) as dis_err:
                mgr.enqueue(["demo_run.mcap"], target_id=target["id"])
            assert dis_err.value.code == "UPLOAD_DISABLED"
            mgr.update_settings({"enabled": True})

            # Enqueue mixed batch: single MCAP (with sidecar) + LeRobot directory (preserve_tree)
            enq = mgr.enqueue(["demo_run.mcap", "lerobot:x1l_pick"], target_id=target["id"])
            assert enq["ok"] is True
            assert len(enq["jobs"]) == 2

            # Wait for completion
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                jobs = mgr.list_jobs()
                if all(j["state"] == "completed" for j in jobs):
                    break
                time.sleep(0.05)
            jobs = mgr.list_jobs()
            assert all(j["state"] == "completed" and j["percent"] == 100 for j in jobs), jobs
            assert "x1l_v2/demo_run.mcap" in state.objects
            assert "x1l_v2/demo_run.takeovers.json" in state.objects
            assert "x1l_v2/x1l_pick/meta/info.json" in state.objects
            assert "x1l_v2/x1l_pick/videos/cam_head/ep0.mp4" in state.objects

            # Also test zip_archive mode for LeRobot directory
            enq_zip = mgr.enqueue(
                ["lerobot:x1l_pick"],
                target_id=target["id"],
                remote_dir="/archives",
                upload_mode="zip_archive",
            )
            assert enq_zip["ok"] is True
            zip_job_id = enq_zip["jobs"][0]["id"]
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                cur = next(j for j in mgr.list_jobs() if j["id"] == zip_job_id)
                if cur["state"] == "completed":
                    break
                time.sleep(0.05)
            assert "archives/x1l_pick.zip" in state.objects
            assert state.objects["archives/x1l_pick.zip"][:2] == b"PK"

            # Auto-upload skips already completed dataset on same target, enqueues new one
            (data_dir / "fresh_capture.mcap").write_bytes(b"FRESH" * 50)
            mgr.update_settings({"auto_upload": True})
            auto_jobs = mgr.enqueue_if_auto(["demo_run.mcap", "fresh_capture.mcap"])
            assert [j["dataset_id"] for j in auto_jobs] == ["fresh_capture.mcap"]
        finally:
            mgr.stop()
    finally:
        server.shutdown()


def test_storage_http_api_routes(tmp_path):
    import asyncio

    async def _run():
        server, _files, _dirs = _start_mock_webdav()
        try:
            data_dir = tmp_path / "recordings"
            data_dir.mkdir()
            _make_sample_datasets(data_dir)
            mgr = GenericUploadManager(tmp_path / "storage", data_dir)
            mgr.start()
            runtime = SimpleNamespace(storage_uploads=mgr)
            app = web.Application()
            register_storage_routes(app, runtime)

            async with TestClient(TestServer(app)) as client:
                # Providers list
                resp = await client.get("/api/storage/providers")
                assert resp.status == 200
                provs = await resp.json()
                assert len(provs["providers"]) >= 7

                # Create WebDAV target
                resp = await client.post(
                    "/api/storage/targets",
                    json={
                        "name": "测试 WebDAV",
                        "provider": "webdav",
                        "config": {
                            "endpoint": f"http://127.0.0.1:{server.server_port}/dav",
                            "username": "user",
                            "password": "pass",
                            "base_path": "/robots",
                        },
                    },
                )
                assert resp.status == 201
                target = (await resp.json())["target"]
                tid = target["id"]
                assert target["config"]["password"] == ""
                assert "password" in target["configured_secrets"]

                # Test connection & mkdir & browse
                resp = await client.post(f"/api/storage/targets/{tid}/test")
                assert resp.status == 200
                assert (await resp.json())["ok"] is True

                resp = await client.post(f"/api/storage/targets/{tid}/mkdir", json={"path": "/robots/x1l"})
                assert resp.status == 200
                resp = await client.get(f"/api/storage/targets/{tid}/browse?path=/robots")
                assert resp.status == 200
                entries = (await resp.json())["entries"]
                assert any(e["name"] == "x1l" and e["is_dir"] for e in entries)

                # Default master switch is OFF -> enqueue returns 409 until enabled via /api/storage/settings
                st0 = await (await client.get("/api/storage/status")).json()
                assert st0["settings"]["enabled"] is False
                blocked = await client.post(
                    "/api/storage/jobs",
                    json={"datasets": ["demo_run.mcap"], "target_id": tid, "remote_dir": "/robots/x1l"},
                )
                assert blocked.status == 409
                en_resp = await client.post("/api/storage/settings", json={"enabled": True})
                assert en_resp.status == 200
                assert (await en_resp.json())["settings"]["enabled"] is True

                # Enqueue job via API
                resp = await client.post(
                    "/api/storage/jobs",
                    json={"datasets": ["demo_run.mcap"], "target_id": tid, "remote_dir": "/robots/x1l"},
                )
                assert resp.status == 200
                job_id = (await resp.json())["jobs"][0]["id"]

                # Wait for completion via GET /api/storage/status
                for _ in range(100):
                    st = await (await client.get("/api/storage/status")).json()
                    job = next(j for j in st["jobs"] if j["id"] == job_id)
                    if job["state"] == "completed":
                        break
                    await asyncio.sleep(0.05)
                assert job["state"] == "completed"
                assert job["percent"] == 100

                # Clear finished jobs
                resp = await client.post("/api/storage/jobs/clear")
                assert resp.status == 200
                assert (await resp.json())["removed"] == 1
            mgr.stop()
        finally:
            server.shutdown()

    asyncio.run(_run())


def test_interrupted_uploading_job_recovers_as_paused_with_checkpoint(tmp_path):
    data_dir = tmp_path / "recordings"
    data_dir.mkdir()
    _make_sample_datasets(data_dir)
    storage_dir = tmp_path / "storage"
    mgr = GenericUploadManager(storage_dir, data_dir)
    mgr.update_settings({"enabled": False})
    target = mgr.create_target(
        {
            "name": "MinIO",
            "provider": "s3",
            "config": {
                "endpoint": "http://127.0.0.1:9000",
                "bucket": "bkt",
                "region": "us-east-1",
                "access_key_id": "ak",
                "secret_access_key": "sk",
            },
        }
    )
    mgr.update_settings({"enabled": True})
    job_id = mgr.enqueue(["lerobot:x1l_pick"], target_id=target["id"])["jobs"][0]["id"]
    # Simulate an abrupt server stop mid-upload with a saved checkpoint
    jobs_file = storage_dir / "jobs.json"
    saved = json.loads(jobs_file.read_text(encoding="utf-8"))
    saved["jobs"][job_id]["state"] = "uploading"
    saved["jobs"][job_id]["files"][0]["done"] = True
    saved["jobs"][job_id]["files"][1]["checkpoint"] = {"upload_id": "uid-1", "parts": {"1": "etag-1"}}
    jobs_file.write_text(json.dumps(saved), encoding="utf-8")

    # Reload manager -> job must recover as paused and preserve checkpoints
    mgr2 = GenericUploadManager(storage_dir, data_dir)
    recovered = next(j for j in mgr2.list_jobs() if j["id"] == job_id)
    assert recovered["state"] == "paused"
    assert mgr2._jobs[job_id]["files"][0]["done"] is True
    assert mgr2._jobs[job_id]["files"][1]["checkpoint"]["upload_id"] == "uid-1"


def test_huggingface_provider_small_and_lfs_commit(tmp_path):
    provider = create_provider(
        "huggingface",
        {
            "endpoint": "https://hf-mirror.com",
            "repo_id": "robotlab/x1l-demo",
            "token": "hf_secret_tok",
            "base_path": "batch1",
        },
    )
    meta = tmp_path / "info.json"
    meta.write_text('{"fps": 15}', encoding="utf-8")
    video = tmp_path / "ep0.mp4"
    video.write_bytes(b"FAKE-MP4-DATA")

    def fake_get(url, **kwargs):
        resp = MagicMock(status_code=200)
        if url.endswith("/api/whoami-v2"):
            resp.json.return_value = {"name": "robotlab"}
        else:
            resp.json.return_value = {"id": "robotlab/x1l-demo"}
        return resp

    committed_bodies: list[str] = []

    def fake_post(url, **kwargs):
        resp = MagicMock(status_code=200)
        if "/lfs/objects/batch" in url:
            resp.json.return_value = {
                "transfer": "basic",
                "objects": [{"actions": {"upload": {"href": "https://lfs.invalid/put", "header": {}}}}],
            }
        elif "/commit/" in url:
            committed_bodies.append(kwargs["data"].decode("utf-8"))
            resp.json.return_value = {"commitOid": "abc123"}
        return resp

    put_calls: list[str] = []

    def fake_put(url, **kwargs):
        put_calls.append(url)
        return MagicMock(status_code=200)

    with patch("requests.Session.get", side_effect=fake_get), \
         patch("requests.Session.post", side_effect=fake_post), \
         patch("requests.put", side_effect=fake_put):
        check = provider.test_connection()
        assert check.ok is True and "robotlab" in check.account
        r1 = provider.upload_file(meta, "/batch1/meta/info.json")
        assert r1.remote_path == "/batch1/meta/info.json"
        r2 = provider.upload_file(video, "/batch1/videos/ep0.mp4")
        assert r2.remote_path == "/batch1/videos/ep0.mp4"

    assert len(committed_bodies) == 2
    assert '"key": "file"' in committed_bodies[0]
    assert '"key": "lfsFile"' in committed_bodies[1]
    assert put_calls == ["https://lfs.invalid/put"]


def test_embedded_web_login_draft_flow_and_token_capture(tmp_path):
    from middleware.core.uploads.storage.manager import _parse_web_login_input

    assert _parse_web_login_input("http://127.0.0.1:7876/cb?code=c123&state=s1")["code"] == "c123"
    parsed_hash = _parse_web_login_input("https://example.com/cb#access_token=tok_hash&expires_in=3600&state=s2")
    assert parsed_hash["access_token"] == "tok_hash"
    assert parsed_hash["expires_in"] == "3600"
    assert _parse_web_login_input("Bearer my_tok")["access_token"] == "my_tok"

    mgr = GenericUploadManager(tmp_path / "state", tmp_path / "data")

    # 1. Baidu Pan draft web login without client_secret uses implicit grant (response_type=token)
    started_implicit = mgr.start_web_login(
        {"provider": "baidu_pan", "config": {"client_id": "app_only", "base_path": "/apps/hc"}},
        "http://127.0.0.1:7876/api/storage/oauth/callback",
    )
    assert started_implicit["mode"] == "authorize"
    assert "response_type=token" in started_implicit["auth_url"]

    # Save login by pasting callback URL containing #access_token=...
    with patch("requests.request") as mock_req:
        r_uinfo = MagicMock(status_code=200)
        r_uinfo.json.return_value = {"errno": 0, "netdisk_name": "RobotUser", "vip_type": 2}
        r_quota = MagicMock(status_code=200)
        r_quota.json.return_value = {"errno": 0, "used": 100, "total": 1000}
        mock_req.side_effect = [r_uinfo, r_quota]
        saved_login = mgr.save_web_login(
            {
                "state": started_implicit["state"],
                "provider": "baidu_pan",
                "input_value": "http://127.0.0.1:7876/api/storage/oauth/callback#access_token=bd_implicit_tok_9999&expires_in=2592000",
            },
            "http://127.0.0.1:7876/api/storage/oauth/callback",
        )
    assert saved_login["ok"] is True
    assert saved_login["has_access_token"] is True
    assert "bd_implicit_tok_9999" not in json.dumps(saved_login)
    assert saved_login["check"]["ok"] is True
    assert "RobotUser" in saved_login["check"]["account"]

    # Create target attaching the captured oauth_session_id -> immediately oauth_connected=True
    created = mgr.create_target(
        {
            "name": "我的百度网盘",
            "provider": "baidu_pan",
            "config": {"client_id": "app_only", "base_path": "/apps/hc"},
            "oauth_session_id": saved_login["state"],
        }
    )
    assert created["oauth_connected"] is True
    assert "bd_implicit_tok_9999" not in (tmp_path / "state" / "targets.json").read_text(encoding="utf-8")

    # 2. Baidu Pan draft OAuth callback (?code=...) then explicit save_web_login confirmation
    started_code = mgr.start_web_login(
        {
            "provider": "baidu_pan",
            "config": {"client_id": "ak1", "client_secret": "sk1", "base_path": "/apps/hc"},
        },
        "http://127.0.0.1:7876/api/storage/oauth/callback",
    )
    assert "response_type=code" in started_code["auth_url"]
    with patch("requests.get") as mock_get, patch("requests.request") as mock_req:
        tok_resp = MagicMock(status_code=200)
        tok_resp.json.return_value = {"access_token": "bd_code_tok_8888", "refresh_token": "bd_ref_8888", "expires_in": 3600}
        mock_get.return_value = tok_resp
        r_uinfo = MagicMock(status_code=200)
        r_uinfo.json.return_value = {"errno": 0, "netdisk_name": "CodeUser", "vip_type": 0}
        r_quota = MagicMock(status_code=200)
        r_quota.json.return_value = {"errno": 0, "used": 10, "total": 100}
        mock_req.side_effect = [r_uinfo, r_quota, r_uinfo, r_quota]
        cb = mgr.complete_oauth_callback(started_code["state"], "code_abc")
        assert cb["draft"] is True and cb["has_access_token"] is True
        confirmed = mgr.save_web_login(
            {"state": started_code["state"], "provider": "baidu_pan"},
            "http://127.0.0.1:7876/api/storage/oauth/callback",
        )
    assert confirmed["ok"] is True and confirmed["has_access_token"] is True

    # 3. Baidu Pan official device_code / QR flow (no callback URL or iframe needed)
    with patch("requests.get") as mock_get:
        dc_resp = MagicMock(status_code=200)
        dc_resp.json.return_value = {
            "device_code": "bd_dev_code_777",
            "user_code": "BAIDU888",
            "verification_url": "https://openapi.baidu.com/device",
            "qrcode_url": "https://openapi.baidu.com/device/qrcode/abc/BAIDU888",
            "expires_in": 300,
            "interval": 5,
        }
        mock_get.return_value = dc_resp
        qr_started = mgr.start_web_login(
            {
                "provider": "baidu_pan",
                "mode": "qrcode",
                "config": {"client_id": "ak1", "client_secret": "sk1", "base_path": "/apps/hc"},
            },
            "http://127.0.0.1:7876/api/storage/oauth/callback",
        )
    assert qr_started["mode"] == "qrcode"
    assert qr_started["user_code"] == "BAIDU888"
    assert qr_started["qr_code_url"].endswith("BAIDU888")
    assert "device_code" not in qr_started

    with patch("requests.get") as mock_get, patch("requests.request") as mock_req:
        pending_resp = MagicMock(status_code=400)
        pending_resp.json.return_value = {"error": "authorization_pending"}
        ok_resp = MagicMock(status_code=200)
        ok_resp.json.return_value = {"access_token": "bd_qr_tok_555", "refresh_token": "bd_qr_ref_555", "expires_in": 2592000}
        mock_get.side_effect = [pending_resp, ok_resp]
        r_uinfo = MagicMock(status_code=200)
        r_uinfo.json.return_value = {"errno": 0, "netdisk_name": "QrUser", "vip_type": 1}
        r_quota = MagicMock(status_code=200)
        r_quota.json.return_value = {"errno": 0, "used": 20, "total": 200}
        mock_req.side_effect = [r_uinfo, r_quota]
        p1 = mgr.poll_web_login(qr_started["state"])
        assert p1["status"] == "pending"
        p2 = mgr.poll_web_login(qr_started["state"])
        assert p2["status"] == "authorized"
        assert p2["has_access_token"] is True
        assert "QrUser" in p2["check"]["account"]

    # 4. Hugging Face web portal login captures token without requiring user to retype token on save
    hf_start = mgr.start_web_login(
        {"provider": "huggingface", "config": {"endpoint": "https://hf-mirror.com"}},
        "http://127.0.0.1:7876/api/storage/oauth/callback",
    )
    assert hf_start["mode"] == "web_portal"
    assert hf_start["auth_url"] == "https://hf-mirror.com/settings/tokens"
    with patch("requests.get") as mock_get:
        who = MagicMock(status_code=200)
        who.json.return_value = {"name": "hf_tester"}
        mock_get.return_value = who
        hf_saved = mgr.save_web_login(
            {"state": hf_start["state"], "provider": "huggingface", "input_value": "hf_captured_token_123"},
            "http://127.0.0.1:7876/api/storage/oauth/callback",
        )
    assert hf_saved["ok"] is True and hf_saved["check"]["account"] == "hf_tester"
    hf_target = mgr.create_target(
        {
            "name": "HF 镜像",
            "provider": "huggingface",
            "config": {"endpoint": "https://hf-mirror.com", "repo_id": "hf_tester/demo"},
            "oauth_session_id": hf_saved["state"],
        }
    )
    assert "token" in hf_target["configured_secrets"]
    assert hf_target["config"]["token"] == ""


def test_storage_web_login_http_endpoints_and_iframe_callback(tmp_path):
    async def scenario():
        mgr = GenericUploadManager(tmp_path / "state", tmp_path / "data")
        mgr.start()
        runtime = SimpleNamespace(storage_uploads=mgr)
        app = web.Application()
        register_storage_routes(app, runtime)
        try:
            async with TestClient(TestServer(app)) as client:
                r = await client.post(
                    "/api/storage/oauth/web-start",
                    json={"provider": "baidu_pan", "config": {"base_path": "/apps/hc"}},
                )
                assert r.status == 200
                started = await r.json()
                assert started["mode"] == "setup_required"
                assert started["needs_client_id"] is True
                assert "pan.baidu.com" in started["console_url"]

                # Server env default OAuth app enables one-click login without typing client_id
                with patch.dict(
                    os.environ,
                    {"HC_BAIDU_CLIENT_ID": "env_ak", "HC_BAIDU_CLIENT_SECRET": "env_sk"},
                ):
                    r_env = await client.post(
                        "/api/storage/oauth/web-start",
                        json={"provider": "baidu_pan", "config": {"base_path": "/apps/hc"}},
                    )
                    assert r_env.status == 200
                    started_env = await r_env.json()
                    assert started_env["mode"] == "authorize"
                    assert "client_id=env_ak" in started_env["auth_url"]

                # Callback without ?code= serves hash-capture HTML that posts to window.parent & window.opener
                cb_resp = await client.get("/api/storage/oauth/callback?state=st1")
                assert cb_resp.status == 200
                cb_html = await cb_resp.text()
                assert "window.parent.postMessage" in cb_html
                assert "/api/storage/oauth/web-complete" in cb_html
                assert "queryParams.get('state')" in cb_html
        finally:
            mgr.stop()

    asyncio.run(scenario())


def test_baidu_web_cookie_login_list_mkdir_and_chunked_upload(tmp_path):
    from middleware.core.uploads.storage.providers.baidu_pan import normalize_baidu_cookie

    hdr, bduss = normalize_baidu_cookie("Cookie: BAIDUID=111; BDUSS=SECRET_BDUSS_VALUE_123456; STOKEN=st1")
    assert bduss == "SECRET_BDUSS_VALUE_123456"
    assert "BDUSS=SECRET_BDUSS_VALUE_123456" in hdr and "STOKEN=st1" in hdr
    hdr2, bduss2 = normalize_baidu_cookie("BARE_BDUSS_VALUE_9876543210")
    assert hdr2 == "BDUSS=BARE_BDUSS_VALUE_9876543210" and bduss2 == "BARE_BDUSS_VALUE_9876543210"
    assert normalize_baidu_cookie("short") == ("", "")

    mgr = GenericUploadManager(tmp_path / "state", tmp_path / "data")
    started = mgr.start_web_login(
        {"provider": "baidu_pan", "config": {"auth_type": "cookie", "base_path": "/teleop_datasets"}},
        "http://127.0.0.1:7876/api/storage/oauth/callback",
    )
    assert started["mode"] == "web_cookie_portal"
    assert started["auth_url"] == "https://pan.baidu.com/"

    def fake_get(url, **kwargs):
        resp = MagicMock(status_code=200)
        if "/api/gettemplatevariable" in url:
            assert "BDUSS=SECRET_BDUSS_VALUE_123456" in kwargs["headers"]["Cookie"]
            resp.json.return_value = {"errno": 0, "result": {"bdstoken": "bds_tok_777", "username": "一剑飘雪009"}}
        return resp

    def fake_request(method, url, **kwargs):
        resp = MagicMock(status_code=200)
        if "/api/quota" in url:
            resp.json.return_value = {"errno": 0, "used": 512, "total": 2048}
        elif "/rest/2.0/xpan/file" in url and kwargs.get("params", {}).get("method") == "list":
            resp.json.return_value = {
                "errno": 0,
                "list": [{"server_filename": "x1l", "path": "/teleop_datasets/x1l", "isdir": 1, "size": 0}],
            }
        elif "/api/create" in url and kwargs.get("params", {}).get("a") == "commit":
            assert kwargs["params"]["bdstoken"] == "bds_tok_777"
            resp.json.return_value = {"errno": 0}
        elif "/api/precreate" in url:
            assert kwargs["params"]["bdstoken"] == "bds_tok_777"
            resp.json.return_value = {"errno": 0, "uploadid": "web_up_01", "return_type": 1}
        elif "/api/create" in url:
            resp.json.return_value = {"errno": 0, "path": "/teleop_datasets/ep0.mcap", "md5": "abc"}
        return resp

    def fake_post(url, **kwargs):
        assert "pcs/superfile2" in url
        assert kwargs["params"]["BDUSS"] == "SECRET_BDUSS_VALUE_123456"
        resp = MagicMock(status_code=200)
        resp.json.return_value = {"md5": "part0"}
        return resp

    with patch("requests.get", side_effect=fake_get), \
         patch("requests.request", side_effect=fake_request), \
         patch("requests.post", side_effect=fake_post):
        saved_login = mgr.save_web_login(
            {
                "state": started["state"],
                "provider": "baidu_pan",
                "config": {"auth_type": "cookie", "base_path": "/teleop_datasets"},
                "input_value": "BDUSS=SECRET_BDUSS_VALUE_123456; STOKEN=st1",
            },
            "http://127.0.0.1:7876/api/storage/oauth/callback",
        )
        assert saved_login["ok"] is True
        assert saved_login["auth_type"] == "cookie"
        assert "SECRET_BDUSS_VALUE_123456" not in json.dumps(saved_login)
        assert "一剑飘雪009" in saved_login["check"]["account"]

        target = mgr.create_target(
            {
                "name": "百度网盘 Cookie",
                "provider": "baidu_pan",
                "preset": "baidu_web_cookie",
                "config": {"auth_type": "cookie", "base_path": "/teleop_datasets"},
                "oauth_session_id": saved_login["state"],
            }
        )
        assert target["oauth_connected"] is True
        assert "SECRET_BDUSS_VALUE_123456" not in (tmp_path / "state" / "targets.json").read_text(encoding="utf-8")

        listed = mgr.browse_target(target["id"], "/teleop_datasets")
        assert [e["name"] for e in listed["entries"]] == ["x1l"]

        mgr.mkdir_target(target["id"], "/teleop_datasets/new_dir")

        provider = mgr._build_provider(target["id"])
        sample = tmp_path / "ep0.mcap"
        sample.write_bytes(b"DEMO-MCAP-BYTES")
        res = provider.upload_file(sample, "/teleop_datasets/ep0.mcap")
        assert res.remote_path == "/teleop_datasets/ep0.mcap"
        assert res.size == len(b"DEMO-MCAP-BYTES")


def test_local_firefox_baidu_cookie_importer_wal_and_local_guard(tmp_path):
    import sqlite3
    import time

    from middleware.core.uploads.storage.firefox_cookies import (
        discover_firefox_profiles,
        read_local_firefox_baidu_cookies,
    )

    ff_root = tmp_path / "snap_firefox"
    prof = ff_root / "abcd1234.default"
    prof.mkdir(parents=True)
    db_path = prof / "cookies.sqlite"

    # Build a synthetic live WAL-mode Firefox cookies.sqlite (never touches user's real Firefox)
    conn = sqlite3.connect(str(db_path))
    conn.execute("PRAGMA journal_mode=WAL")
    conn.execute(
        """
        CREATE TABLE moz_cookies (
            id INTEGER PRIMARY KEY,
            originAttributes TEXT NOT NULL DEFAULT '',
            name TEXT,
            value TEXT,
            host TEXT,
            path TEXT,
            expiry INTEGER,
            lastAccessed INTEGER
        )
        """
    )
    now_sec = int(time.time())
    # Commit initial rows, then insert live WAL row WITHOUT checkpointing while conn stays open
    conn.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, path, expiry, lastAccessed) VALUES (?, ?, ?, ?, ?, ?, ?)",
        ("", "SESSION", "SECRET_OTHER_SITE", ".example.com", "/", now_sec + 3600, 100),
    )
    conn.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, path, expiry, lastAccessed) VALUES (?, ?, ?, ?, ?, ?, ?)",
        ("", "H_PS_PSSID", "NOISY_TRACKING_COOKIE", ".baidu.com", "/", now_sec + 3600, 100),
    )
    conn.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, path, expiry, lastAccessed) VALUES (?, ?, ?, ?, ?, ?, ?)",
        ("", "BDUSS", "EXPIRED_BDUSS_VALUE_000000", ".baidu.com", "/", now_sec - 10, 50),
    )
    conn.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, path, expiry, lastAccessed) VALUES (?, ?, ?, ?, ?, ?, ?)",
        ("", "STOKEN", "stoken_root_low_prio", ".baidu.com", "/", now_sec + 3600, 100),
    )
    conn.commit()
    # Keep conn open with fresh WAL writes (uncheckpointed) simulating live Firefox login!
    conn.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, path, expiry, lastAccessed) VALUES (?, ?, ?, ?, ?, ?, ?)",
        ("", "BDUSS", "LIVE_WAL_BDUSS_SECRET_987654", ".baidu.com", "/", now_sec + 7200, 999),
    )
    conn.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, path, expiry, lastAccessed) VALUES (?, ?, ?, ?, ?, ?, ?)",
        ("", "STOKEN", "stoken_pan_preferred", ".pan.baidu.com", "/", now_sec + 7200, 998),
    )
    conn.commit()
    assert (prof / "cookies.sqlite-wal").is_file()

    try:
        discovered = discover_firefox_profiles(roots=[ff_root])
        assert [p.name for p in discovered] == ["abcd1234.default"]

        found = read_local_firefox_baidu_cookies(roots=[ff_root])
        assert len(found) == 1
        prof_name, cookie_hdr, bduss = found[0]
        assert prof_name == "abcd1234.default"
        assert bduss == "LIVE_WAL_BDUSS_SECRET_987654"
        assert "STOKEN=stoken_pan_preferred" in cookie_hdr
        assert "SECRET_OTHER_SITE" not in cookie_hdr
        assert "NOISY_TRACKING_COOKIE" not in cookie_hdr
        assert "EXPIRED_BDUSS_VALUE_000000" not in cookie_hdr
    finally:
        conn.close()

    # Second profile with only BDUSS_BFESS verifies fallback normalization
    ff_root2 = tmp_path / "snap_firefox_bfess"
    prof2 = ff_root2 / "bfess.default"
    prof2.mkdir(parents=True)
    c2 = sqlite3.connect(str(prof2 / "cookies.sqlite"))
    c2.execute("CREATE TABLE moz_cookies (name TEXT, value TEXT, host TEXT, expiry INTEGER)")
    c2.execute(
        "INSERT INTO moz_cookies (name, value, host, expiry) VALUES (?, ?, ?, ?)",
        ("BDUSS_BFESS", "BFESS_ONLY_BDUSS_VALUE_1234", ".baidu.com", now_sec + 3600),
    )
    c2.commit()
    c2.close()
    found2 = read_local_firefox_baidu_cookies(roots=[ff_root2])
    assert found2[0][2] == "BFESS_ONLY_BDUSS_VALUE_1234"
    assert "BDUSS=BFESS_ONLY_BDUSS_VALUE_1234" in found2[0][1]

    # Third profile: persistent STOKEN/BAIDUID in cookies.sqlite, session BDUSS/csrfToken ONLY in recovery.jsonlz4!
    import struct
    from middleware.core.uploads.storage.firefox_cookies import MOZLZ4_MAGIC, decompress_mozlz4

    def _encode_mozlz4_literal(raw: bytes) -> bytes:
        # Valid LZ4 block consisting solely of a single literal run
        out = bytearray(MOZLZ4_MAGIC)
        out.extend(struct.pack("<I", len(raw)))
        if len(raw) < 15:
            out.append(len(raw) << 4)
        else:
            out.append(15 << 4)
            rem = len(raw) - 15
            while rem >= 255:
                out.append(255)
                rem -= 255
            out.append(rem)
        out.extend(raw)
        return bytes(out)

    # Also test LZ4 back-reference decoding directly (4-byte literal "abcd" + match offset=4 len=6 -> "abcdabcdab")
    sample_lz4 = MOZLZ4_MAGIC + struct.pack("<I", 10) + bytes([(4 << 4) | 2]) + b"abcd" + struct.pack("<H", 4)
    assert decompress_mozlz4(sample_lz4) == b"abcdabcdab"

    ff_root3 = tmp_path / "snap_firefox_session"
    prof3 = ff_root3 / "sess.default"
    (prof3 / "sessionstore-backups").mkdir(parents=True)
    c3 = sqlite3.connect(str(prof3 / "cookies.sqlite"))
    c3.execute("CREATE TABLE moz_cookies (originAttributes TEXT, name TEXT, value TEXT, host TEXT, expiry INTEGER)")
    c3.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, expiry) VALUES (?, ?, ?, ?, ?)",
        ("", "STOKEN", "stoken_from_sqlite", ".pan.baidu.com", now_sec + 3600),
    )
    c3.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, expiry) VALUES (?, ?, ?, ?, ?)",
        ("^partitionKey=%28http%2C127.0.0.1%29", "BAIDUID", "partitioned_baiduid", ".baidu.com", now_sec + 3600),
    )
    c3.execute(
        "INSERT INTO moz_cookies (originAttributes, name, value, host, expiry) VALUES (?, ?, ?, ?, ?)",
        ("", "BAIDUID", "primary_baiduid", ".baidu.com", now_sec + 3600),
    )
    c3.commit()
    c3.close()
    session_payload = json.dumps(
        {
            "cookies": [
                {"host": ".other.com", "name": "SESSION", "value": "DO_NOT_READ"},
                {
                    "host": "pan.baidu.com",
                    "name": "csrfToken",
                    "value": "partitioned_csrf",
                    "originAttributes": {"partitionKey": "(http,127.0.0.1)", "privateBrowsingId": 0, "userContextId": 0},
                },
                {
                    "host": "pan.baidu.com",
                    "name": "csrfToken",
                    "value": "primary_csrf",
                    "originAttributes": {"partitionKey": "", "privateBrowsingId": 0, "userContextId": 0},
                },
                {
                    "host": ".baidu.com",
                    "name": "BDUSS",
                    "value": "SESSION_STORE_BDUSS_SECRET_5555",
                    "originAttributes": {"partitionKey": "", "privateBrowsingId": 0, "userContextId": 0},
                },
            ]
        }
    ).encode("utf-8")
    (prof3 / "sessionstore-backups" / "recovery.jsonlz4").write_bytes(_encode_mozlz4_literal(session_payload))

    found3 = read_local_firefox_baidu_cookies(roots=[ff_root3])
    assert len(found3) == 1
    assert found3[0][0] == "sess.default"
    assert found3[0][2] == "SESSION_STORE_BDUSS_SECRET_5555"
    assert "BDUSS=SESSION_STORE_BDUSS_SECRET_5555" in found3[0][1]
    assert "STOKEN=stoken_from_sqlite" in found3[0][1]
    assert "BAIDUID=primary_baiduid" in found3[0][1]
    assert "csrfToken=primary_csrf" in found3[0][1]
    assert "DO_NOT_READ" not in found3[0][1]
    assert "partitioned_csrf" not in found3[0][1]

    # Manager guard: remote request MUST be rejected with 403 LOCAL_BROWSER_IMPORT_FORBIDDEN
    mgr = GenericUploadManager(tmp_path / "state", tmp_path / "data")
    with pytest.raises(StorageError) as exc_info:
        mgr.save_web_login(
            {"provider": "baidu_pan", "source": "firefox", "config": {"auth_type": "cookie"}},
            "http://127.0.0.1:7876/api/storage/oauth/callback",
            allow_local_browser_import=False,
        )
    assert exc_info.value.status == 403
    assert exc_info.value.code == "LOCAL_BROWSER_IMPORT_FORBIDDEN"

    # Local request via manager & HTTP endpoint succeeds, verifies cookie, and never leaks plaintext
    def fake_get(url, **kwargs):
        resp = MagicMock(status_code=200)
        if "/api/gettemplatevariable" in url:
            assert "BDUSS=LIVE_WAL_BDUSS_SECRET_987654" in kwargs["headers"]["Cookie"]
            resp.json.return_value = {"errno": 0, "result": {"bdstoken": "bds_ff_1", "username": "FirefoxUser"}}
        return resp

    def fake_request(method, url, **kwargs):
        resp = MagicMock(status_code=200)
        if "/api/quota" in url:
            resp.json.return_value = {"errno": 0, "used": 100, "total": 1000}
        return resp

    async def http_scenario():
        mgr.start()
        runtime = SimpleNamespace(storage_uploads=mgr)
        app = web.Application()
        register_storage_routes(app, runtime)
        try:
            with patch(
                "middleware.core.uploads.storage.firefox_cookies.read_local_firefox_baidu_cookies",
                return_value=[("abcd1234.default", "BDUSS=LIVE_WAL_BDUSS_SECRET_987654; STOKEN=stoken_pan_preferred", "LIVE_WAL_BDUSS_SECRET_987654")],
            ), patch("requests.get", side_effect=fake_get), patch("requests.request", side_effect=fake_request):
                async with TestClient(TestServer(app)) as client:
                    # 1. Loopback request allowed -> HTTP 200
                    resp = await client.post(
                        "/api/storage/oauth/web-complete",
                        json={
                            "provider": "baidu_pan",
                            "source": "firefox",
                            "config": {"auth_type": "cookie", "base_path": "/teleop_datasets"},
                        },
                    )
                    assert resp.status == 200
                    body = await resp.json()
                    assert body["ok"] is True
                    assert body["auth_type"] == "cookie"
                    assert body["imported_from"] == "Firefox (abcd1234.default)"
                    assert "FirefoxUser" in body["check"]["account"]
                    assert "LIVE_WAL_BDUSS_SECRET_987654" not in json.dumps(body)

                    # Attach imported session to a new target -> oauth_connected=True & encrypted on disk
                    t_resp = await client.post(
                        "/api/storage/targets",
                        json={
                            "name": "百度网盘 Firefox",
                            "provider": "baidu_pan",
                            "preset": "baidu_web_cookie",
                            "config": {"auth_type": "cookie", "base_path": "/teleop_datasets"},
                            "oauth_session_id": body["state"],
                        },
                    )
                    assert t_resp.status == 201
                    target = (await t_resp.json())["target"]
                    assert target["oauth_connected"] is True
                    assert "LIVE_WAL_BDUSS_SECRET_987654" not in (tmp_path / "state" / "targets.json").read_text(encoding="utf-8")

                    # 2. Simulated remote host -> HTTP 403
                    with patch("middleware.core.uploads.storage.api._is_local_request", return_value=False):
                        denied = await client.post(
                            "/api/storage/oauth/web-complete",
                            json={"provider": "baidu_pan", "source": "firefox"},
                        )
                        assert denied.status == 403
                        denied_body = await denied.json()
                        assert denied_body["code"] == "LOCAL_BROWSER_IMPORT_FORBIDDEN"
        finally:
            mgr.stop()

    asyncio.run(http_scenario())


def test_aliyun_web_qr_firefox_snappy_onedrive_public_and_hf_local(tmp_path):
    import base64
    import sqlite3

    from middleware.core.uploads.storage.firefox_cookies import (
        decompress_snappy,
        read_local_firefox_alipan_tokens,
        read_local_huggingface_token,
        read_local_onedrive_tokens,
    )
    from middleware.core.uploads.storage.providers.onedrive import ONEDRIVE_PUBLIC_CLIENT_ID

    # 1. Pure-Python Snappy block decompressor (literal + copy1 back-reference: "hellohello")
    # varint len=10 (0x0A), literal 5 bytes "hello" ((4<<2)|0 = 0x10), copy1 len=5 offset=5 (((5-4)<<2)|1 = 0x05, 0x05)
    snappy_sample = bytes([10, 0x10]) + b"hello" + bytes([0x05, 0x05])
    assert decompress_snappy(snappy_sample) == b"hellohello"

    # Build synthetic Firefox LocalStorage (Snappy-compressed) for Aliyun Drive
    def _snappy_literal(raw: bytes) -> bytes:
        out = bytearray()
        v = len(raw)
        while v >= 0x80:
            out.append((v & 0x7F) | 0x80)
            v >>= 7
        out.append(v)
        n = len(raw)
        if n <= 60:
            out.append((n - 1) << 2)
        elif n <= 256:
            out.append(60 << 2)
            out.append(n - 1)
        else:
            out.append(61 << 2)
            out.extend((n - 1).to_bytes(2, "little"))
        out.extend(raw)
        return bytes(out)

    ff_root = tmp_path / "ff_alipan"
    prof = ff_root / "user1.default"
    ls_dir = prof / "storage" / "default" / "https+++www.alipan.com" / "ls"
    ls_dir.mkdir(parents=True)
    # Also create empty cookies.sqlite so profile is discovered
    sqlite3.connect(str(prof / "cookies.sqlite")).close()
    ls_conn = sqlite3.connect(str(ls_dir / "data.sqlite"))
    ls_conn.execute(
        "CREATE TABLE data (key TEXT, value BLOB, compression_type INTEGER, conversion_type INTEGER)"
    )
    tok_json = json.dumps(
        {
            "refresh_token": "alipan_ff_refresh_123456",
            "access_token": "alipan_ff_access_123456",
            "default_drive_id": "drv_bkp_1",
            "user_id": "uid_ali_1",
            "device_id": "dev_ali_1",
            "nick_name": "阿里测试号",
        }
    ).encode("utf-8")
    ls_conn.execute(
        "INSERT INTO data VALUES (?, ?, ?, ?)",
        ("token", _snappy_literal(tok_json), 1, 1),
    )
    ls_conn.commit()
    ls_conn.close()

    ali_found = read_local_firefox_alipan_tokens(roots=[ff_root])
    assert len(ali_found) == 1
    assert ali_found[0][0] == "user1.default"
    assert ali_found[0][1]["refresh_token"] == "alipan_ff_refresh_123456"
    assert ali_found[0][1]["default_drive_id"] == "drv_bkp_1"

    # 2. Aliyun Drive zero-AppKey Web QR login + poll + Web API (list/upload)
    mgr = GenericUploadManager(tmp_path / "state", tmp_path / "data")
    with patch("requests.get") as mock_get:
        r_gen = MagicMock(status_code=200)
        r_gen.json.return_value = {
            "content": {
                "data": {
                    "t": "1796113900",
                    "ck": "ck_secret_1",
                    "codeContent": "https://www.aliyundrive.com/o/oauth/authorize?t=1796113900&ck=ck_secret_1",
                }
            }
        }
        mock_get.return_value = r_gen
        qr = mgr.start_web_login(
            {"provider": "aliyun_drive", "config": {"auth_type": "web", "base_path": "/teleop_datasets"}},
            "http://127.0.0.1:7876/api/storage/oauth/callback",
        )
    assert qr["mode"] == "qrcode"
    assert qr["web_qr"] is True
    assert qr["qr_code_url"].startswith("data:image/svg+xml;base64,")
    assert "ck" not in qr and "t" not in qr

    biz_ext = base64.b64encode(
        json.dumps(
            {
                "pds_login_result": {
                    "refreshToken": "ali_qr_ref_999",
                    "accessToken": "ali_qr_acc_999",
                    "defaultDriveId": "drv_qr_1",
                    "userId": "uid_qr_1",
                    "nickName": "扫码阿里号",
                    "deviceId": "dev_qr_1",
                    "expiresIn": 7200,
                }
            }
        ).encode("utf-8")
    ).decode("ascii")

    def fake_ali_post(url, **kwargs):
        resp = MagicMock(status_code=200, content=b"{}")
        if "qrcode/query.do" in url:
            resp.json.return_value = {"content": {"data": {"qrCodeStatus": "CONFIRMED", "bizExt": biz_ext}}}
        elif "/v2/user/get" in url:
            resp.json.return_value = {"user_id": "uid_qr_1", "nick_name": "扫码阿里号", "default_drive_id": "drv_qr_1"}
        elif "/v2/databox/get_personal_info" in url:
            resp.json.return_value = {"personal_space_info": {"used_size": 100, "total_size": 2000}}
        elif "/device/create_session" in url:
            assert "x-signature" in kwargs["headers"] and len(kwargs["headers"]["x-signature"]) == 130
            resp.json.return_value = {"result": True}
        elif "/adrive/v3/file/list" in url:
            resp.json.return_value = {"items": [{"name": "clip1", "type": "folder", "file_id": "fid_1"}]}
        return resp

    with patch("requests.post", side_effect=fake_ali_post):
        polled = mgr.poll_web_login(qr["state"])
        assert polled["status"] == "authorized"
        assert "扫码阿里号" in polled["check"]["account"]
        ali_target = mgr.create_target(
            {
                "name": "阿里云盘免密",
                "provider": "aliyun_drive",
                "preset": "aliyun_web_backup",
                "config": {"auth_type": "web", "drive_type": "backup", "base_path": "/teleop_datasets"},
                "oauth_session_id": qr["state"],
            }
        )
        assert ali_target["oauth_connected"] is True
        entries = mgr.browse_target(ali_target["id"], "/")
        assert [e["name"] for e in entries["entries"]] == ["clip1"]

    # 3. OneDrive zero-registration Device Code flow (empty client_id uses built-in public client)
    with patch("requests.post") as mock_post:
        r_dc = MagicMock(status_code=200)
        r_dc.json.return_value = {
            "device_code": "od_dev_123",
            "user_code": "OD888999",
            "verification_uri": "https://microsoft.com/devicelogin",
            "interval": 5,
            "expires_in": 900,
        }
        mock_post.return_value = r_dc
        od_start = mgr.start_web_login(
            {"provider": "onedrive", "config": {"tenant_id": "common", "base_path": "/teleop"}},
            "http://127.0.0.1:7876/api/storage/oauth/callback",
        )
        assert mock_post.call_args.kwargs["data"]["client_id"] == ONEDRIVE_PUBLIC_CLIENT_ID
    assert od_start["mode"] == "device_code"
    assert od_start["user_code"] == "OD888999"
    assert "device_code" not in od_start

    # OneDrive local Firefox Identity.OAuth LocalStorage auto-import + v2.0 web API routing
    ff_od_root = tmp_path / "ff_onedrive"
    od_prof = ff_od_root / "od.default"
    od_ls = od_prof / "storage" / "default" / "https+++onedrive.live.com" / "ls"
    od_ls.mkdir(parents=True)
    sqlite3.connect(str(od_prof / "cookies.sqlite")).close()
    od_conn = sqlite3.connect(str(od_ls / "data.sqlite"))
    od_conn.execute("CREATE TABLE data (key TEXT, value BLOB, compression_type INTEGER, conversion_type INTEGER)")
    od_exp_ms = (int(time.time()) + 3600) * 1000
    od_conn.execute(
        "INSERT INTO data VALUES (?, ?, ?, ?)",
        (
            "Identity.OAuth.i:0h.f|membership|abc@live.comoauth|https://api.onedrive.com||",
            json.dumps({"expiration": od_exp_ms, "value": "OD_WEB_BEARER_SECRET_999"}).encode("utf-8"),
            0,
            1,
        ),
    )
    od_conn.commit()
    od_conn.close()
    od_ff = read_local_onedrive_tokens(roots=[ff_od_root], rclone_conf=tmp_path / "no_rclone")
    assert len(od_ff) == 1
    assert od_ff[0][1]["access_token"] == "OD_WEB_BEARER_SECRET_999"
    assert od_ff[0][1]["api_base"] == "https://onedrive.live.com/_api/v2.0"
    assert od_ff[0][1]["drive_prefix"] == "/drive"

    with patch("requests.request") as mock_req:
        r_drv = MagicMock(status_code=200)
        r_drv.json.return_value = {
            "driveType": "personal",
            "owner": {"user": {"displayName": "OD Tester"}},
            "quota": {"used": 1024, "total": 5368709120},
        }
        r_list = MagicMock(status_code=200)
        r_list.json.return_value = {"value": [{"name": "Documents", "folder": {}}]}
        mock_req.side_effect = [r_drv, r_list]
        od_prov = create_provider("onedrive", {"base_path": "/teleop"}, tokens=od_ff[0][1])
        od_check = od_prov.test_connection()
        assert od_check.ok is True and "OD Tester" in od_check.account
        assert mock_req.call_args_list[0].args[1] == "https://onedrive.live.com/_api/v2.0/drive"
        od_entries = od_prov.list_dir("/")
        assert [e.name for e in od_entries] == ["Documents"]
        assert mock_req.call_args_list[1].args[1] == "https://onedrive.live.com/_api/v2.0/drive/root/children"

    # OneDrive local rclone.conf auto-import
    rclone_conf = tmp_path / "rclone.conf"
    rclone_conf.write_text(
        '[my_od]\ntype = onedrive\ntoken = {"access_token":"od_rclone_acc","refresh_token":"od_rclone_ref"}\n',
        encoding="utf-8",
    )
    od_local = read_local_onedrive_tokens(roots=[tmp_path / "no_ff"], rclone_conf=rclone_conf)
    assert od_local[0][0] == "rclone (my_od)"
    assert od_local[0][1]["access_token"] == "od_rclone_acc"

    # 4. Hugging Face local token auto-import (~/.cache/huggingface/token) + remote 403 guard
    hf_home = tmp_path / "fake_home"
    (hf_home / ".cache" / "huggingface").mkdir(parents=True)
    (hf_home / ".cache" / "huggingface" / "token").write_text("hf_local_cached_secret_777\n", encoding="utf-8")
    with patch.dict(os.environ, {"HF_TOKEN": "", "HUGGING_FACE_HUB_TOKEN": "", "HF_HOME": ""}):
        src, tok = read_local_huggingface_token(home=hf_home)
    assert tok == "hf_local_cached_secret_777"
    assert ".cache/huggingface/token" in src

    with pytest.raises(StorageError) as hf_err:
        mgr.save_web_login(
            {"provider": "huggingface", "source": "local"},
            "http://127.0.0.1:7876/api/storage/oauth/callback",
            allow_local_browser_import=False,
        )
    assert hf_err.value.status == 403

    with patch(
        "middleware.core.uploads.storage.firefox_cookies.read_local_huggingface_token",
        return_value=("~/.cache/huggingface/token", "hf_local_cached_secret_777"),
    ), patch("requests.get") as mock_get:
        who = MagicMock(status_code=200)
        who.json.return_value = {"name": "local_hf_robot"}
        mock_get.return_value = who
        hf_res = mgr.save_web_login(
            {"provider": "huggingface", "source": "local", "config": {"endpoint": "https://hf-mirror.com"}},
            "http://127.0.0.1:7876/api/storage/oauth/callback",
            allow_local_browser_import=True,
        )
    assert hf_res["ok"] is True
    assert hf_res["imported_from"] == "~/.cache/huggingface/token"
    assert hf_res["check"]["account"] == "local_hf_robot"
    assert "hf_local_cached_secret_777" not in json.dumps(hf_res)



# ── [S-2] SFTP hardening: private key path restriction, host-key TOFU/mismatch, session reuse ──


def test_sftp_rejects_arbitrary_host_key_paths_and_allows_inline_or_managed(tmp_path):
    import io
    import paramiko
    from middleware.core.uploads.storage.providers.sftp import _load_private_key

    # Generate an in-memory Ed25519 or RSA key for testing without touching host ~/.ssh
    rsa_key = paramiko.RSAKey.generate(2048)
    buf = io.StringIO()
    rsa_key.write_private_key(buf)
    pem_text = buf.getvalue()

    loaded_inline = _load_private_key(pem_text, None)
    assert loaded_inline.get_name() == "ssh-rsa"

    # Arbitrary host paths must be rejected cleanly
    for bad_path in ("~/.ssh/id_rsa", "/etc/passwd", "../secret.pem", "./id_ed25519", "/tmp/any_key"):
        with pytest.raises(StorageError) as err:
            _load_private_key(bad_path, None)
        assert err.value.code == "SFTP_KEY_PATH_FORBIDDEN"

    # Managed keys directory works for plain filenames, blocks traversal & symlinks
    managed_dir = tmp_path / "managed_keys"
    managed_dir.mkdir()
    key_file = managed_dir / "cluster_a.pem"
    key_file.write_text(pem_text, encoding="utf-8")
    outside_file = tmp_path / "outside.pem"
    outside_file.write_text(pem_text, encoding="utf-8")
    symlink_file = managed_dir / "link.pem"
    symlink_file.symlink_to(outside_file)

    with patch.dict(os.environ, {"HC_SFTP_KEYS_DIR": str(managed_dir)}):
        loaded_managed = _load_private_key("managed:cluster_a.pem", None)
        assert loaded_managed.get_name() == "ssh-rsa"
        for escaped in ("managed:../outside.pem", "managed:sub/key.pem", "managed:.hidden", "managed:link.pem"):
            with pytest.raises(StorageError) as err:
                _load_private_key(escaped, None)
            assert err.value.code == "SFTP_KEY_PATH_FORBIDDEN"


def test_sftp_host_key_policy_blocks_unknown_persists_tofu_and_rejects_mismatch(tmp_path):
    import paramiko
    from middleware.core.uploads.storage.providers.sftp import (
        SftpProvider,
        _ManagedKnownHostsPolicy,
        _key_fingerprint_sha256,
    )

    kh_path = tmp_path / "sftp_known_hosts"
    host_key_1 = paramiko.RSAKey.generate(2048)
    host_key_2 = paramiko.RSAKey.generate(2048)
    fp1 = _key_fingerprint_sha256(host_key_1)
    fp2 = _key_fingerprint_sha256(host_key_2)
    assert fp1 != fp2

    # 1. Unknown host without fingerprint or TOFU -> SFTP_HOST_KEY_UNKNOWN with SHA256 fingerprint
    client = paramiko.SSHClient()
    policy_strict = _ManagedKnownHostsPolicy(kh_path)
    with pytest.raises(StorageError) as unk_err:
        policy_strict.missing_host_key(client, "gpu.internal", host_key_1)
    assert unk_err.value.code == "SFTP_HOST_KEY_UNKNOWN"
    assert fp1 in unk_err.value.message
    assert not kh_path.exists()

    # 2. Wrong expected fingerprint -> SFTP_HOST_KEY_MISMATCH
    policy_wrong_fp = _ManagedKnownHostsPolicy(kh_path, expected_fingerprint=fp2)
    with pytest.raises(StorageError) as mis_err:
        policy_wrong_fp.missing_host_key(client, "gpu.internal", host_key_1)
    assert mis_err.value.code == "SFTP_HOST_KEY_MISMATCH"
    assert not kh_path.exists()

    # 3. Matching fingerprint -> trusts & persists to known_hosts with 0600
    policy_match_fp = _ManagedKnownHostsPolicy(kh_path, expected_fingerprint=fp1)
    policy_match_fp.missing_host_key(client, "gpu.internal", host_key_1)
    assert kh_path.is_file()
    assert (kh_path.stat().st_mode & 0o777) == 0o600

    # 4. Subsequent load + mismatched host key -> BadHostKeyException mapped to SFTP_HOST_KEY_MISMATCH
    provider = SftpProvider(
        {
            "host": "gpu.internal",
            "port": 22,
            "username": "trainer",
            "password": "secret",
            "base_path": "/data",
            "_known_hosts_path": str(kh_path),
        }
    )

    def fake_connect(**kwargs):
        raise paramiko.BadHostKeyException("gpu.internal", host_key_2, host_key_1)

    with patch("paramiko.SSHClient.connect", side_effect=fake_connect):
        with pytest.raises(StorageError) as bad_err:
            provider._connect()
        assert bad_err.value.code == "SFTP_HOST_KEY_MISMATCH"


def test_sftp_reuses_session_and_reconnects_after_drop(tmp_path):
    from middleware.core.uploads.storage.providers.sftp import SftpProvider

    src_a = tmp_path / "a.bin"
    src_b = tmp_path / "b.bin"
    src_a.write_bytes(b"hello-a")
    src_b.write_bytes(b"hello-b")

    connect_calls = 0
    sessions = []

    class FakeFile:
        def __init__(self, store: dict[str, bytes], path: str) -> None:
            self.store = store
            self.path = path
            self.buf = bytearray()

        def set_pipelined(self, _flag: bool) -> None:
            pass

        def write(self, data: bytes) -> None:
            self.buf.extend(data)

        def __enter__(self):
            return self

        def __exit__(self, *_exc):
            self.store[self.path] = bytes(self.buf)

    class FakeSftp:
        def __init__(self) -> None:
            self.files: dict[str, bytes] = {}
            self.dirs: set[str] = {"/"}
            self.closed = False

        def get_channel(self):
            return SimpleNamespace(closed=self.closed)

        def stat(self, p: str):
            if p in self.dirs:
                return SimpleNamespace(st_mode=stat.S_IFDIR | 0o755, st_size=0)
            if p in self.files:
                return SimpleNamespace(st_mode=stat.S_IFREG | 0o644, st_size=len(self.files[p]))
            raise FileNotFoundError(p)

        def mkdir(self, p: str) -> None:
            self.dirs.add(p)

        def open(self, p: str, _mode: str):
            return FakeFile(self.files, p)

        def posix_rename(self, src: str, dst: str) -> None:
            self.files[dst] = self.files.pop(src)

        def close(self) -> None:
            self.closed = True

    class FakeClient:
        def __init__(self, active: bool = True) -> None:
            self.active = active
            self.closed = False

        def get_transport(self):
            return SimpleNamespace(is_active=lambda: self.active)

        def close(self) -> None:
            self.closed = True
            self.active = False

    provider = SftpProvider(
        {"host": "10.0.0.5", "port": 22, "username": "u", "password": "p", "base_path": "/data"}
    )

    def fake_connect():
        nonlocal connect_calls
        connect_calls += 1
        c, s = FakeClient(), FakeSftp()
        sessions.append((c, s))
        return c, s

    with patch.object(provider, "_connect", side_effect=fake_connect):
        provider.ensure_dir("/data/run1")
        res_a = provider.upload_file(src_a, "/data/run1/a.bin")
        res_b = provider.upload_file(src_b, "/data/run1/b.bin")
        assert connect_calls == 1
        assert res_a.size == 7 and res_b.size == 7
        assert sessions[0][1].files["/data/run1/a.bin"] == b"hello-a"
        assert sessions[0][1].files["/data/run1/b.bin"] == b"hello-b"

        # Simulate dropped transport -> test_connection transparently reconnects once
        sessions[0][0].active = False
        conn = provider.test_connection()
        assert conn.ok is True
        assert connect_calls == 2
        provider.close()
        assert sessions[1][0].closed is True


# ── [S-3] & [S-4] Storage API: X-Forwarded-* trust, Origin enforcement, local loopback guard ──


def test_storage_api_callback_url_origin_and_local_guard(tmp_path):
    from middleware.core.config import resolve_server_security
    from middleware.core.uploads.storage.api import (
        SECURITY_CONFIG_KEY,
        _callback_url,
        _is_local_request,
    )

    def make_req(
        *,
        remote="127.0.0.1",
        host="127.0.0.1:7876",
        scheme="http",
        headers=None,
        app_security=None,
    ):
        app = {}
        if app_security is not None:
            app[SECURITY_CONFIG_KEY] = lambda: app_security
        return SimpleNamespace(
            remote=remote,
            host=host,
            scheme=scheme,
            headers=headers or {},
            app=app,
        )

    # 1. Untrusted remote cannot spoof X-Forwarded-Host / X-Forwarded-Proto
    spoofed_req = make_req(
        remote="192.168.1.99",
        host="robot.local:7876",
        headers={
            "X-Forwarded-Proto": "https",
            "X-Forwarded-Host": "evil.attacker.com",
        },
        app_security=resolve_server_security({"server": {"trusted_proxies": ["10.0.0.0/8"]}}),
    )
    assert _callback_url(spoofed_req) == "http://robot.local:7876/api/storage/oauth/callback"

    # 2. Trusted proxy honors validated X-Forwarded-Proto/Host (and rejects CRLF/path injection)
    proxied_req = make_req(
        remote="10.0.0.2",
        host="127.0.0.1:7876",
        headers={
            "X-Forwarded-Proto": "https",
            "X-Forwarded-Host": "teleop.corp.example:8443",
        },
        app_security=resolve_server_security({"server": {"trusted_proxies": ["10.0.0.0/8"]}}),
    )
    assert _callback_url(proxied_req) == "https://teleop.corp.example:8443/api/storage/oauth/callback"

    injected_req = make_req(
        remote="10.0.0.2",
        host="127.0.0.1:7876",
        headers={
            "X-Forwarded-Proto": "javascript",
            "X-Forwarded-Host": "evil.com/steal?x=1",
        },
        app_security=resolve_server_security({"server": {"trusted_proxies": ["10.0.0.0/8"]}}),
    )
    assert _callback_url(injected_req) == "http://127.0.0.1:7876/api/storage/oauth/callback"

    # 3. public_base_url takes precedence
    pub_req = make_req(
        remote="10.0.0.2",
        host="127.0.0.1:7876",
        headers={"X-Forwarded-Host": "other.example"},
        app_security=resolve_server_security(
            {"server": {"trusted_proxies": ["10.0.0.0/8"], "public_base_url": "https://portal.example/sub"}}
        ),
    )
    assert _callback_url(pub_req) == "https://portal.example/sub/api/storage/oauth/callback"

    # 4. _is_local_request strictly allows loopback without X-Forwarded-For, rejects LAN IPs
    assert _is_local_request(make_req(remote="127.0.0.1")) is True
    assert _is_local_request(make_req(remote="::1")) is True
    assert _is_local_request(make_req(remote="::ffff:127.0.0.1")) is True
    assert _is_local_request(make_req(remote="127.0.0.1", headers={"X-Forwarded-For": "192.168.1.50"})) is False
    assert _is_local_request(make_req(remote="192.168.1.50")) is False
    assert _is_local_request(make_req(remote="172.168.200.227")) is False


def test_storage_http_origin_and_callback_headers(tmp_path):
    async def _run():
        data_dir = tmp_path / "recordings"
        data_dir.mkdir()
        mgr = GenericUploadManager(tmp_path / "storage", data_dir)
        mgr.start()
        runtime = SimpleNamespace(storage_uploads=mgr)
        app = web.Application()
        register_storage_routes(app, runtime)

        try:
            async with TestClient(TestServer(app)) as client:
                # Forged Origin & Origin: null rejected with 403
                r_bad = await client.post(
                    "/api/storage/settings",
                    json={"enabled": True},
                    headers={"Origin": "https://evil.example"},
                )
                assert r_bad.status == 403
                assert (await r_bad.json())["code"] == "ORIGIN_FORBIDDEN"

                r_null = await client.post(
                    "/api/storage/settings",
                    json={"enabled": True},
                    headers={"Origin": "null"},
                )
                assert r_null.status == 403

                # Cross-site Sec-Fetch-Site without Origin rejected with 403
                r_sec = await client.post(
                    "/api/storage/settings",
                    json={"enabled": True},
                    headers={"Sec-Fetch-Site": "cross-site"},
                )
                assert r_sec.status == 403

                # Browser Sec-Fetch-Mode without Origin header rejected with 403
                r_no_orig = await client.post(
                    "/api/storage/settings",
                    json={"enabled": True},
                    headers={"Sec-Fetch-Mode": "cors"},
                )
                assert r_no_orig.status == 403

                # Non-loopback simulated via X-Forwarded-For without Origin/token rejected with 403
                r_xff = await client.post(
                    "/api/storage/settings",
                    json={"enabled": True},
                    headers={"X-Forwarded-For": "192.168.1.50"},
                )
                assert r_xff.status == 403

                # OAuth callback HTML sets Cache-Control: no-store & Referrer-Policy: no-referrer
                cb = await client.get("/api/storage/oauth/callback?state=s1")
                assert cb.status == 200
                assert cb.headers.get("Cache-Control") == "no-store"
                assert cb.headers.get("Referrer-Policy") == "no-referrer"
        finally:
            mgr.stop()

    asyncio.run(_run())



def test_storage_forged_authorization_header_cannot_bypass_origin_check(tmp_path):
    from middleware.core.uploads.storage.api import AUTH_TOKEN_PROVIDER_KEY

    async def _run():
        data_dir = tmp_path / "recordings"
        data_dir.mkdir()
        mgr = GenericUploadManager(tmp_path / "storage", data_dir)
        mgr.start()
        runtime = SimpleNamespace(storage_uploads=mgr)
        app = web.Application()
        app[AUTH_TOKEN_PROVIDER_KEY] = lambda: "real-secret-token"
        register_storage_routes(app, runtime)

        try:
            async with TestClient(TestServer(app)) as client:
                # Forged Bearer / X-HC-Auth-Token on non-loopback (X-Forwarded-For) without Origin -> 403
                for hdrs in (
                    {"Authorization": "Bearer fake-token", "X-Forwarded-For": "192.168.1.50"},
                    {"X-HC-Auth-Token": "fake-token", "X-Forwarded-For": "192.168.1.50"},
                ):
                    r = await client.post("/api/storage/settings", json={"enabled": True}, headers=hdrs)
                    assert r.status == 403
                    assert (await r.json())["code"] == "ORIGIN_FORBIDDEN"

                # Valid token passes origin check
                r_ok = await client.post(
                    "/api/storage/settings",
                    json={"enabled": True},
                    headers={"Authorization": "Bearer real-secret-token", "X-Forwarded-For": "192.168.1.50"},
                )
                assert r_ok.status == 200
        finally:
            mgr.stop()

    asyncio.run(_run())


def test_sftp_upload_file_retries_once_on_stale_session_before_writing(tmp_path):
    from middleware.core.uploads.storage.providers.sftp import SftpProvider

    src = tmp_path / "clip.bin"
    src.write_bytes(b"payload-123")
    connect_calls = 0

    class FakeFile:
        def __init__(self, store: dict[str, bytes], p: str) -> None:
            self.store = store
            self.path = p
            self.buf = bytearray()

        def set_pipelined(self, _flag: bool) -> None:
            pass

        def write(self, data: bytes) -> None:
            self.buf.extend(data)

        def __enter__(self):
            return self

        def __exit__(self, *_exc):
            self.store[self.path] = bytes(self.buf)

    class StaleThenHealthySftp:
        def __init__(self, fail_first_stat: bool) -> None:
            self.fail_first_stat = fail_first_stat
            self.files: dict[str, bytes] = {}
            self.dirs: set[str] = {"/"}
            self.closed = False

        def get_channel(self):
            return SimpleNamespace(closed=self.closed)

        def stat(self, p: str):
            if self.fail_first_stat:
                raise EOFError("stale sftp channel")
            if p in self.dirs:
                return SimpleNamespace(st_mode=stat.S_IFDIR | 0o755, st_size=0)
            if p in self.files:
                return SimpleNamespace(st_mode=stat.S_IFREG | 0o644, st_size=len(self.files[p]))
            raise FileNotFoundError(p)

        def mkdir(self, p: str) -> None:
            self.dirs.add(p)

        def open(self, p: str, _mode: str):
            return FakeFile(self.files, p)

        def posix_rename(self, s: str, d: str) -> None:
            self.files[d] = self.files.pop(s)

        def close(self) -> None:
            self.closed = True

    class FakeClient:
        def __init__(self) -> None:
            self.active = True

        def get_transport(self):
            return SimpleNamespace(is_active=lambda: self.active)

        def close(self) -> None:
            self.active = False

    provider = SftpProvider(
        {"host": "10.0.0.5", "port": 22, "username": "u", "password": "p", "base_path": "/data"}
    )
    sessions = []

    def fake_connect():
        nonlocal connect_calls
        connect_calls += 1
        c = FakeClient()
        s = StaleThenHealthySftp(fail_first_stat=False)
        sessions.append((c, s))
        return c, s

    with patch.object(provider, "_connect", side_effect=fake_connect):
        # Prime cached session, then make it fail at stat stage during upload_file
        provider.test_connection()
        sessions[0][1].fail_first_stat = True
        res = provider.upload_file(src, "/data/run1/clip.bin")
        assert connect_calls == 2
        assert res.size == 11
        assert sessions[1][1].files["/data/run1/clip.bin"] == b"payload-123"
        provider.close()
