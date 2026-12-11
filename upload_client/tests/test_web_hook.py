"""Active middleware upload routes end-to-end tests."""
import asyncio
import shutil

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from conftest import G0
from humanoid_upload.bundle import checksum
from humanoid_upload.common import atomic_json
from middleware.core.uploads.upload_api import register_upload_routes
from middleware.core.uploads.upload_service import UploadService


def _write_ready_mcap_descriptor(tmp_path):
    data_dir = tmp_path / "data"
    state_dir = tmp_path / "artifact_state"
    data_dir.mkdir(parents=True, exist_ok=True)
    state_dir.mkdir(parents=True, exist_ok=True)
    src = G0 / "fixtures/valid-openarm/export.json"
    mcap_path = data_dir / "teleop_sample.mcap"
    mcap_path.write_bytes(b"\x89MCAP0\r\n" + src.read_bytes() + b"\x89MCAP0\r\n")
    recording_id = "rec-webhook-001"
    artifact_id = recording_id + "-mcap"
    file_entry = {"path": mcap_path.name, **{k: v for k, v in checksum(mcap_path).items() if k != "crc64"}}
    descriptor = {
        "schema_version": "hc-artifact-ready/v1",
        "kind": "hc_mcap",
        "artifact_id": artifact_id,
        "recording_id": recording_id,
        "root": str(data_dir),
        "profile_id": "synthetic-openarmx-01",
        "capture_started_at": "2026-10-21T00:00:00Z",
        "capture_ended_at": "2026-10-21T00:01:00Z",
        "completed_at": "2026-10-21T00:01:00Z",
        "files": [file_entry],
        "config_fingerprint": "a" * 64,
        "source_artifact_id": None,
        "native_session_id": None,
        "binding_id": None,
        "native_completion_marker": None,
    }
    atomic_json(state_dir / f"{artifact_id}.json", descriptor)
    return data_dir, state_dir, artifact_id


def test_active_upload_routes_status_binding_enqueue_retry_and_cancel(tmp_path, cfg):
    data_dir, state_dir, artifact_id = _write_ready_mcap_descriptor(tmp_path)
    service_cfg = {k: v for k, v in dict(cfg, enabled=True).items() if k not in ("artifact_state_dir", "binding_id")}
    service = UploadService(service_cfg, artifact_state_dir=state_dir, data_directory=data_dir)

    async def scenario():
        app = web.Application()
        register_upload_routes(app, service)
        async with TestClient(TestServer(app)) as client:
            res = await client.get("/api/uploads")
            assert res.status == 200
            assert res.headers["Cache-Control"] == "no-store"
            status_body = await res.json()
            assert status_body["enabled"] is True
            assert status_body["jobs"] == []
            assert "synthetic-test-token" not in (await res.text())

            # Unknown operation / secret injection rejected cleanly
            bad_res = await client.post(
                "/api/uploads/binding",
                json={
                    "platform_base_url": cfg["platform_base_url"],
                    "credential_ref": "env:OTHER",
                    "robot_id": "r1",
                    "local_robot_id": "lr1",
                    "task_id": "t1",
                    "token": "secret",
                },
            )
            assert bad_res.status == 400
            assert "secret" not in (await bad_res.text())

            # Valid binding update
            bind_res = await client.post(
                "/api/uploads/binding",
                json={
                    "platform_base_url": cfg["platform_base_url"],
                    "credential_ref": cfg["credential_ref"],
                    "robot_id": cfg["robot_id"],
                    "local_robot_id": cfg["local_robot_id"],
                    "task_id": "new-task",
                },
            )
            assert bind_res.status == 200
            binding = await bind_res.json()
            assert binding["collection_task_id"] == "new-task"

            # Enqueue artifact and verify public job shape omits raw internals & tokens
            enq_res = await client.post("/api/uploads/enqueue", json={"artifact_id": artifact_id})
            assert enq_res.status == 200
            job = await enq_res.json()
            assert job["state"] == "queued"
            assert job["task_id"] == "new-task"
            assert "frozen" not in job and "manifest" not in job

            jobs_body = await (await client.get("/api/uploads")).json()
            assert len(jobs_body["jobs"]) == 1
            assert "frozen" not in jobs_body["jobs"][0] and "manifest" not in jobs_body["jobs"][0]

            # Cancel & scan idempotency
            cancel_res = await client.post("/api/uploads/cancel", json={"artifact_id": artifact_id})
            assert cancel_res.status == 200
            assert await cancel_res.json() == {
                "artifact_id": artifact_id,
                "reading": False,
                "deleted": False,
                "jobs": [job["id"]],
            }
            after_cancel = await (await client.get("/api/uploads")).json()
            assert service.queue.cancelled(job["id"]) is True

            scan_res = await client.post("/api/uploads/scan", json={})
            assert scan_res.status == 200
            assert (await scan_res.json())["enqueued"] == 0

            # Invalid retry flags return 400
            retry_bad = await client.post("/api/uploads/retry", json={"job_id": job["id"], "resume": "yes"})
            assert retry_bad.status == 400

    asyncio.run(scenario())
