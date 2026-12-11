import copy
import hashlib
import json
import os
import shutil
import socket
import struct
import sys
import tempfile
import threading
import uuid
from collections import Counter
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

_TESTS_DIR = str(Path(__file__).resolve().parent)
if _TESTS_DIR not in sys.path:
    sys.path.insert(0, _TESTS_DIR)

from humanoid_upload.bundle import checksum
from humanoid_upload.common import DEFAULTS, atomic_json, canonical, validate
from humanoid_upload.queue import Queue


def _mp4_box(kind: bytes, payload: bytes) -> bytes:
    return struct.pack(">I4s", 8 + len(payload), kind) + payload


def _minimal_mp4_bytes(payload_size: int = 128) -> bytes:
    # Minimal finalized ISO BMFF with ftyp + moov + mdat (> 64 bytes so [:64] truncations fail finalized_mp4).
    ftyp = _mp4_box(b"ftyp", b"isom\x00\x00\x02\x00isom")
    moov = _mp4_box(b"moov", b"\x00" * 32)
    mdat = _mp4_box(b"mdat", b"S" * max(64, payload_size))
    return ftyp + moov + mdat


def _reseal_fixture(root: Path) -> None:
    context = json.loads((root / "capture-context.json").read_text())
    assets = [
        {"path": p.relative_to(root).as_posix(), **checksum(p)}
        for p in sorted(root.rglob("*"))
        if p.is_file() and p.name != "export-complete.json"
    ]
    marker = {
        "schema_version": "openarm-export-complete/v1",
        "contract_version": "openarm-capture/v1",
        "export_id": context["export_id"],
        "session_id": context["session_id"],
        "collection_task_id": context["collection_task_id"],
        "robot_id": context["robot_id"],
        "synthetic": True,
        "status": "COMPLETE",
        "completed_at": "2026-10-21T00:02:00Z",
        "assets": assets,
        "content_sha256": hashlib.sha256(canonical(assets)).hexdigest(),
    }
    validate(marker, "export-complete")
    atomic_json(root / "export-complete.json", marker)


def _write_valid_fixture(
    root: Path,
    *,
    robot_id: str,
    local_robot_id: str,
    export_id: str,
    camera_ids: tuple[str, ...],
) -> None:
    root.mkdir(parents=True, exist_ok=True)
    axes = [
        {"name": "left_joint_1", "unit": "rad", "group": "arm"},
        {"name": "left_gripper_1", "unit": "m", "group": "gripper"},
    ]
    axis_names = [a["name"] for a in axes]
    context = {
        "contract_version": "openarm-capture/v1",
        "profile": {
            "profile_version": "1.0",
            "robot_type": "openarmx",
            "fps": 30,
            "axes": axes,
            "cameras": [
                {"id": cid, "width": 640, "height": 480, "calibration_ref": f"calib://{cid}"}
                for cid in camera_ids
            ],
            "action_stage": "sent",
            "command_boundary": "motion_or_teleop_to_driver_request",
            "validity": {
                "arm": {"mode": "periodic", "max_age_ms": 200, "invalidate_on": ["fault"]},
                "gripper": {"mode": "periodic", "max_age_ms": 200, "invalidate_on": ["fault"]},
            },
        },
        "synthetic": True,
        "local_robot_id": local_robot_id,
        "robot_id": robot_id,
        "collection_task_id": "synthetic-task-001",
        "session_id": f"session-{export_id}",
        "export_id": export_id,
        "capture_started_at": "2026-10-21T00:00:00Z",
        "capture_ended_at": "2026-10-21T00:01:00Z",
        "configuration_sha256": "1" * 64,
        "model_sha256": "2" * 64,
        "physical_sync": "verified",
        "episodes": [
            {
                "episode_index": 0,
                "source_episode_id": "ep-000",
                "start_frame": 0,
                "end_frame": 2,
                "task": "synthetic pick",
                "outcome": "success",
                "export_qualified": True,
            }
        ],
        "invalid_intervals": [],
    }
    validate(context, "capture-context")
    atomic_json(root / "capture-context.json", context)

    features = {
        "action": {"dtype": "float32", "shape": [len(axes)], "names": axis_names},
        "observation.state": {"dtype": "float32", "shape": [len(axes)], "names": axis_names},
    }
    for cid in camera_ids:
        features[f"observation.images.{cid}"] = {
            "dtype": "video",
            "shape": [480, 640, 3],
            "info": {"video.codec": "h264"},
        }
        video_path = root / "videos" / f"observation.images.{cid}" / "chunk-000" / "file-000.mp4"
        video_path.parent.mkdir(parents=True, exist_ok=True)
        video_path.write_bytes(_minimal_mp4_bytes())

    (root / "meta").mkdir(parents=True, exist_ok=True)
    atomic_json(
        root / "meta/info.json",
        {
            "codebase_version": "v3.0",
            "fps": 30,
            "total_episodes": 1,
            "total_frames": 2,
            "features": features,
        },
    )
    atomic_json(root / "export.json", {"export_id": export_id, "synthetic": True})

    mappings = []
    for idx in range(2):
        target_ns = 1_000_000_000 + idx * 33_333_333
        row = {
            "session_id": context["session_id"],
            "source_episode_id": "ep-000",
            "source_frame": idx,
            "episode_index": 0,
            "frame_index": idx,
            "clock_epoch": 1,
            "target_ns": target_ns,
            "receive_ns": target_ns,
            "action_source_ns": [target_ns - 5_000_000, target_ns - 5_000_000],
            "action_valid": [True, True],
            "state_brackets_ns": [[target_ns - 5_000_000, target_ns], [target_ns - 5_000_000, target_ns]],
            "state_valid": [True, True],
            "cameras": {
                cid: {
                    "source_frame": idx,
                    "capture_ns": target_ns - 2_000_000,
                    "receive_ns": target_ns - 1_000_000,
                    "pts": idx,
                    "time_base": [1, 30],
                }
                for cid in camera_ids
            },
        }
        validate(row, "source-mapping")
        mappings.append(json.dumps(row, separators=(",", ":"), sort_keys=True))
    (root / "source_mapping.jsonl").write_text("\n".join(mappings) + "\n", encoding="utf-8")
    _reseal_fixture(root)


def _build_upload_example(
    processing_status: str,
    quality_status: str,
    *,
    state: str = "COMMITTED",
    raw_source_id: str | None = "raw-synthetic-001",
) -> dict:
    uid = "11111111-1111-4111-8111-111111111111"
    ts = "2026-10-21T00:00:00Z"
    manifest = {
        "schema_version": "robot-ingest/v1",
        "client_upload_id": uid,
        "collection_task_id": "synthetic-task-001",
        "robot_id": "synthetic-platform-robot-01",
        "capture_mode": "PRESEGMENTED",
        "source_format": "LEROBOT_V3",
        "source_format_version": "v3.0",
        "capture_started_at": ts,
        "capture_ended_at": "2026-10-21T00:01:00Z",
        "assets": [
            {
                "asset_id": "asset-000",
                "path": "export.json",
                "role": "RAW",
                "media_type": "application/octet-stream",
                "size_bytes": 16,
                "sha256": "0" * 64,
                "crc64": "1",
            }
        ],
        "cameras": [],
    }
    envelope = {
        "data": {
            "upload_id": uid,
            "client_upload_id": uid,
            "ingest_identity_id": "ingest-synthetic-01",
            "authenticated_robot_id": "synthetic-platform-robot-01",
            "request_robot_id": "synthetic-platform-robot-01",
            "credential_id": "cred-synthetic-01",
            "credential_version": 1,
            "target": {
                "collection_task_id": "synthetic-task-001",
                "organization_id": "org-synthetic",
                "project_id": "proj-synthetic",
                "dataset_id": "ds-synthetic",
                "region_code": "cn-beijing",
                "task_status": "ACTIVE",
            },
            "collection_job_id": "job-synthetic-01",
            "capture_mode": "PRESEGMENTED",
            "source_format": "LEROBOT_V3",
            "source_format_version": "v3.0",
            "capture_started_at": ts,
            "capture_ended_at": "2026-10-21T00:01:00Z",
            "total_bytes": 16,
            "state": state,
            "processing_status": processing_status,
            "quality_status": quality_status,
            "raw_source_id": raw_source_id,
            "manifest_fingerprint": "a" * 64,
            "manifest": manifest,
            "assets": [
                {
                    "asset_id": "asset-000",
                    "path": "export.json",
                    "role": "RAW",
                    "media_type": "application/octet-stream",
                    "object_key": "export.json",
                    "multipart_upload_id": "multipart-asset-000",
                    "state": "COMPLETED" if state == "COMMITTED" else "UPLOADING",
                    "expected_size_bytes": 16,
                    "expected_sha256": "0" * 64,
                    "expected_crc64": "1",
                }
            ],
            "cameras": [],
            "created_at": ts,
            "expires_at": "2026-10-22T00:00:00Z",
            "updated_at": ts,
        },
        "resumed": False,
    }
    validate(envelope, "robot-ingest-upload-response")
    return envelope


def _ensure_synthetic_g0() -> Path:
    g0_root = Path(tempfile.gettempdir()) / f"hc-synthetic-g0-{os.getuid()}"
    ready_marker = g0_root / ".synthetic-g0-v1.ready"
    if ready_marker.is_file():
        return g0_root
    stage = g0_root.with_name(f"{g0_root.name}.tmp-{os.getpid()}-{uuid.uuid4().hex}")
    if stage.exists():
        shutil.rmtree(stage)

    valid_openarm = stage / "fixtures/valid-openarm"
    _write_valid_fixture(
        valid_openarm,
        robot_id="synthetic-platform-robot-01",
        local_robot_id="synthetic-openarmx-01",
        export_id="export-openarm-001",
        camera_ids=("head", "wrist"),
    )
    _write_valid_fixture(
        stage / "fixtures/valid-generic",
        robot_id="synthetic-generic-robot-01",
        local_robot_id="synthetic-generic-01",
        export_id="export-generic-001",
        camera_ids=("head",),
    )

    neg_specs = [
        "missing-video",
        "wrong-hash",
        "incomplete-export",
        "invalid-segment",
        "wrong-dimension",
        "future-action",
        "single-arm-paused",
    ]
    for name in neg_specs:
        target = stage / "fixtures" / name
        shutil.copytree(valid_openarm, target)
        if name == "missing-video":
            next(target.rglob("*.mp4")).unlink()
        elif name == "wrong-hash":
            (target / "export.json").write_text('{"corrupted":true}', encoding="utf-8")
        elif name == "incomplete-export":
            (target / ".export-tmp").mkdir()
            (target / ".export-tmp/partial").write_text("partial", encoding="utf-8")
        elif name == "invalid-segment":
            ctx = json.loads((target / "capture-context.json").read_text())
            ctx["episodes"][0]["export_qualified"] = False
            atomic_json(target / "capture-context.json", ctx)
            _reseal_fixture(target)
        elif name == "wrong-dimension":
            info = json.loads((target / "meta/info.json").read_text())
            info["features"]["action"]["shape"] = [99]
            atomic_json(target / "meta/info.json", info)
            _reseal_fixture(target)
        elif name == "future-action":
            rows = [json.loads(line) for line in (target / "source_mapping.jsonl").read_text().splitlines() if line]
            rows[0]["action_source_ns"] = [rows[0]["target_ns"] + 50_000_000, rows[0]["target_ns"]]
            (target / "source_mapping.jsonl").write_text(
                "\n".join(json.dumps(r, separators=(",", ":"), sort_keys=True) for r in rows) + "\n",
                encoding="utf-8",
            )
            _reseal_fixture(target)
        elif name == "single-arm-paused":
            rows = [json.loads(line) for line in (target / "source_mapping.jsonl").read_text().splitlines() if line]
            rows[0]["action_valid"] = [False, True]
            (target / "source_mapping.jsonl").write_text(
                "\n".join(json.dumps(r, separators=(",", ":"), sort_keys=True) for r in rows) + "\n",
                encoding="utf-8",
            )
            _reseal_fixture(target)

    examples_dir = stage / "examples"
    examples_dir.mkdir(parents=True, exist_ok=True)
    examples = {
        "get-upload-pending-pending.json": _build_upload_example("PENDING", "PENDING", state="UPLOADING", raw_source_id=None),
        "get-upload-processing-pending.json": _build_upload_example("PROCESSING", "PENDING"),
        "get-upload-ready-pass.json": _build_upload_example("READY", "PASS"),
        "get-upload-ready-risk.json": _build_upload_example("READY", "RISK"),
        "get-upload-ready-reject.json": _build_upload_example("READY", "REJECT"),
        "get-upload-failed-pending.json": _build_upload_example("FAILED", "PENDING"),
    }
    for fname, data in examples.items():
        atomic_json(examples_dir / fname, data)

    processing_proposed = {
        "schema_version": "openarm-processing-result/v1",
        "upload_id": "11111111-1111-4111-8111-111111111111",
        "raw_source_id": "raw-11111111",
        "processing_status": "PARTIALLY_FAILED",
        "quality_status": "PENDING",
        "terminal": True,
        "poll_after_seconds": 0,
        "episodes": [
            {
                "source_episode_id": "ep-000",
                "source_episode_index": 0,
                "episode_id": "ep-000",
                "dataset_id": "ds-001",
                "status": "READY",
                "quality_status": "PASS",
                "error_code": None,
                "error_detail": None,
                "retryable": False,
                "next_action": "open_episode",
            },
            {
                "source_episode_id": "ep-001",
                "source_episode_index": 1,
                "episode_id": None,
                "dataset_id": None,
                "status": "FAILED",
                "quality_status": "PENDING",
                "error_code": "OPENARM_VIDEO_MISSING",
                "error_detail": "missing stream",
                "retryable": True,
                "next_action": "retry_processing",
            },
        ],
    }
    validate(processing_proposed, "processing-result-proposed")
    atomic_json(examples_dir / "processing-result-proposed.json", processing_proposed)
    (stage / ".synthetic-g0-v1.ready").write_text("ok", encoding="utf-8")

    if not ready_marker.is_file():
        if g0_root.exists():
            shutil.rmtree(g0_root, ignore_errors=True)
        try:
            stage.rename(g0_root)
        except OSError:
            shutil.rmtree(stage, ignore_errors=True)
    else:
        shutil.rmtree(stage, ignore_errors=True)
    return g0_root


_DEFAULT_G0 = Path(os.environ.get("OPENARM_G0", "/home/hc_op/workspace/openarm-data-integration-plan/g0"))
G0 = _DEFAULT_G0 if _DEFAULT_G0.is_dir() else _ensure_synthetic_g0()


class ContractServer:
    """HTTP contract service only. It does NOT represent C's worker or database."""
    def __init__(self):
        self.uploads, self.parts, self.bodies = {}, {}, {}
        self.calls, self.raws = Counter(), set()
        self.faults, self.statuses = {}, {}
        self.processing, self.quality = "PENDING", "PENDING"
        self.episode_result = None
        self.token = "synthetic-test-token"
        self.delay_put = 0
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                self.handle_request()

            def do_POST(self):
                self.handle_request()

            def do_PUT(self):
                self.handle_request()

            def handle_request(self):
                try:
                    owner.handle(self)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.base = "http://127.0.0.1:" + str(self.server.server_port)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()

    def send(self, request, payload, status=200, headers=None):
        data = canonical(payload)
        request.send_response(status)
        request.send_header("Content-Length", str(len(data)))
        for key, value in (headers or {}).items():
            request.send_header(key, value)
        request.end_headers()
        request.wfile.write(data)

    def handle(self, r):
        path = r.path.split("?")[0]
        action = ("put" if r.command == "PUT" else "create" if path.endswith("/uploads") else
                  "authorize" if path.endswith(":authorize-parts") else "complete" if path.endswith(":complete") else
                  "commit" if path.endswith(":commit") else "resume" if path.endswith(":resume") else
                  "retry-processing" if path.endswith(":retry-processing") else
                  "processing" if path.endswith("/processing") else "get")
        self.calls[action] += 1
        raw = r.rfile.read(int(r.headers.get("Content-Length", 0)))
        if len(raw) != int(r.headers.get("Content-Length", 0)):
            return  # An interrupted PUT is not a durable object-storage part.
        if action != "put" and r.headers.get("Authorization") != "Bearer " + self.token:
            return self.send(r, {"code": "ROBOT_CREDENTIAL_INVALID"}, 401)
        if action == "put":
            assert "Authorization" not in r.headers
        if self.statuses.get(action):
            status = self.statuses[action].pop(0)
            if status:
                return self.send(r, {"code": "INJECTED_FAILURE", "detail": "secret never echoed"}, status,
                                 {"Retry-After": "2"} if status == 429 else None)
        if action == "create":
            manifest = json.loads(raw)
            validate(manifest, "robot-ingest-manifest")
            uid = manifest["client_upload_id"]
            if uid not in self.uploads:
                upload = copy.deepcopy(json.loads((G0/"examples/get-upload-pending-pending.json").read_text())["data"])
                upload.update(manifest=manifest, client_upload_id=uid, upload_id=uid,
                    authenticated_robot_id=manifest["robot_id"], request_robot_id=manifest["robot_id"],
                    state="UPLOADING", raw_source_id=None,
                    total_bytes=sum(a["size_bytes"] for a in manifest["assets"]))
                upload["target"]["collection_task_id"] = manifest["collection_task_id"]
                upload["assets"] = [dict(asset_id=a["asset_id"], path=a["path"], role=a["role"], media_type=a["media_type"],
                     object_key=a["path"], multipart_upload_id="multipart-"+a["asset_id"], state="UPLOADING",
                     expected_size_bytes=a["size_bytes"], expected_sha256=a["sha256"], expected_crc64=a["crc64"]) for a in manifest["assets"]]
                self.uploads[uid] = upload
            else:
                assert self.uploads[uid]["manifest"] == manifest
            payload = {"data": self.uploads[uid], "resumed": self.calls["create"] > 1}
        elif action == "put":
            import time
            time.sleep(self.delay_put)
            _, _, uid, asset, number = path.split("/")
            number = int(number)
            self.calls[f"put:{asset}:{number}"] += 1
            self.bodies[(uid, asset, number)] = raw
            self.parts[(uid, asset, number)] = dict(part_number=number, size_bytes=len(raw), etag=hashlib.md5(raw).hexdigest())
            payload = {}
        else:
            uid = path.split("/uploads/")[1].split("/")[0].split(":")[0]
            upload = self.uploads[uid]
            if action == "get" and upload["state"] == "COMMITTED":
                upload.update(processing_status=self.processing, quality_status=self.quality)
            if action in {"authorize", "complete"}:
                asset_id = path.split("/assets/")[1].split(":")[0]
                asset = next(a for a in upload["assets"] if a["asset_id"] == asset_id)
                parts = [v for (u, a, _), v in self.parts.items() if (u, a) == (uid, asset_id)]
                if action == "authorize":
                    payload = dict(upload_id=uid, asset_id=asset_id, uploaded_parts=parts,
                        authorizations=[dict(part_number=n, url=self.base+f"/objects/{uid}/{asset_id}/{n}?signature=synthetic-secret",
                         expires_at="2099-01-01T00:00:00Z") for n in json.loads(raw)["part_numbers"]])
                else:
                    from humanoid_upload.bundle import CRC_TABLE
                    submitted = json.loads(raw)["parts"]
                    assert submitted == [dict(part_number=p["part_number"], etag=p["etag"]) for p in sorted(parts, key=lambda p:p["part_number"])]
                    data = b"".join(self.bodies[(uid, asset_id, p["part_number"])] for p in submitted)
                    assert len(data) == asset["expected_size_bytes"]
                    assert hashlib.sha256(data).hexdigest() == asset["expected_sha256"]
                    crc = 2**64-1
                    for b in data:
                        crc = CRC_TABLE[(crc ^ b)&255] ^ (crc>>8)
                    assert str(crc ^ (2**64-1)) == asset["expected_crc64"]
                    asset["state"] = "COMPLETED"
                    payload = {"data": upload, "resumed": False}
            elif action == "commit":
                assert all(a["state"] == "COMPLETED" for a in upload["assets"])
                self.raws.add(uid)
                upload.update(state="COMMITTED", raw_source_id="raw-"+uid)
                payload = {"data": upload, "resumed": False}
            elif action in {"processing", "retry-processing"}:
                if action == "retry-processing":
                    from uuid import UUID
                    request_id = str(UUID(json.loads(raw)["request_id"]))
                    if hasattr(self, "retry_request_id"):
                        assert self.retry_request_id == request_id
                    self.retry_request_id = request_id
                payload = copy.deepcopy(self.episode_result or json.loads((G0/"examples/processing-result-proposed.json").read_text()))
                payload.update(upload_id=uid, raw_source_id="raw-"+uid)
            else:
                if action == "resume":
                    upload["state"] = "UPLOADING"
                payload = {"data": upload, "resumed": False}
        if self.faults.get(action, 0):
            self.faults[action] -= 1
            r.connection.shutdown(socket.SHUT_RDWR)
            r.connection.close()
            return
        self.send(r, payload, headers={"ETag": "synthetic-etag"} if action == "put" else None)


@pytest.fixture
def server():
    instance = ContractServer()
    yield instance
    instance.close()


@pytest.fixture
def cfg(tmp_path, server, monkeypatch):
    monkeypatch.setenv("UPLOAD_TEST_TOKEN", server.token)
    monkeypatch.setenv("NO_PROXY", "127.0.0.1,localhost")
    monkeypatch.setenv("no_proxy", "127.0.0.1,localhost")
    return {**DEFAULTS, "platform_base_url": server.base, "credential_ref": "env:UPLOAD_TEST_TOKEN",
            "robot_id": "synthetic-platform-robot-01", "local_robot_id": "synthetic-openarmx-01",
            "task_id": "synthetic-task-001", "data_directory": str(G0/"fixtures"),
            "queue_directory": str(tmp_path/"queue"), "read_bytes_per_second": 1e9,
            "bandwidth_bytes_per_second": 1e9, "timeout_seconds": 2}


def due(queue):
    for job in queue.jobs():
        if not job["terminal"]:
            job["next_at"] = 0
            queue.save(job)
        platform = (job.get("frozen") or {}).get("platform_base_url")
        if platform:
            queue.clear_platform_backoff(platform)


@pytest.fixture
def queue(cfg):
    return Queue(cfg["queue_directory"])
