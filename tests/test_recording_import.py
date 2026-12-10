"""Tests for hardened /api/recordings/upload MCAP import validation."""
from __future__ import annotations

import asyncio
from pathlib import Path
import tempfile
from types import SimpleNamespace

from aiohttp import FormData, web
from aiohttp.test_utils import TestClient, TestServer

from middleware.core.recording.recording_api import register_recording_routes


def test_import_mcap_rejects_invalid_magic_and_accepts_valid_mcap():
    async def scenario():
        with tempfile.TemporaryDirectory() as tmpdir:
            rec_dir = Path(tmpdir)
            runtime = SimpleNamespace(
                recorder=SimpleNamespace(directory=rec_dir, status=lambda: {}),
                downloader=SimpleNamespace(list_jobs=lambda: []),
                storage_uploader=None,
                cloud_uploader=None,
                config={"recording": {}},
                _log=lambda *_a, **_kw: None,
            )
            store = SimpleNamespace(path=rec_dir / "config.yaml")
            app = web.Application()
            register_recording_routes(app, store, runtime)

            async with TestClient(TestServer(app)) as client:
                bad_form = FormData()
                bad_form.add_field("file", b"NOT_AN_MCAP_FILE", filename="bad.mcap")
                bad_resp = await client.post("/api/recordings/upload", data=bad_form)
                assert bad_resp.status == 400
                assert list(rec_dir.glob("*")) == []

                good_form = FormData()
                good_form.add_field("file", b"\x89MCAP0\r\nPAYLOAD", filename="good.mcap")
                good_resp = await client.post("/api/recordings/upload", data=good_form)
                assert good_resp.status == 201
                body = await good_resp.json()
                assert body["filename"] == "good.mcap"
                assert (rec_dir / "good.mcap").read_bytes() == b"\x89MCAP0\r\nPAYLOAD"
                assert not list(rec_dir.glob(".import_*.tmp"))

    asyncio.run(scenario())
