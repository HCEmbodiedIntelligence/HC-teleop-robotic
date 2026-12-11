"""Consume produced ready records and verify delete-lease isolation without platform HTTP."""
from datetime import datetime, timezone
import hashlib
import os
from pathlib import Path
import sys
import uuid

import pytest

_TESTS_DIR = str(Path(__file__).resolve().parent)
if _TESTS_DIR not in sys.path:
    sys.path.insert(0, _TESTS_DIR)

from humanoid_upload.artifacts import ArtifactLocks
from humanoid_upload.bundle import checksum
from humanoid_upload.common import DEFAULTS, atomic_json, read_json
from humanoid_upload.queue import Queue
from humanoid_upload.worker import Worker
from test_hc_artifacts import OfflinePlatform


def _prepare_synthetic_handoff(tmp_path: Path) -> tuple[Path, Path]:
    import shutil

    state = tmp_path / "handoff-ready"
    data = tmp_path / "handoff-data"
    state.mkdir(parents=True, exist_ok=True)
    data.mkdir(parents=True, exist_ok=True)

    # 1. hc_mcap ready descriptor
    mcap_id = uuid.uuid4().hex
    mcap_root = data / f"mcap_{mcap_id}"
    mcap_root.mkdir(parents=True, exist_ok=True)
    mcap_file = mcap_root / "capture.mcap"
    mcap_file.write_bytes(b"\x89MCAP0\r\n" + b"synthetic-mcap" * 4 + b"\x89MCAP0\r\n")
    ts0 = "2026-10-21T00:00:00Z"
    ts1 = "2026-10-21T00:00:05Z"
    atomic_json(
        state / f"{mcap_id}-mcap.json",
        {
            "schema_version": "hc-artifact-ready/v1",
            "kind": "hc_mcap",
            "artifact_id": f"{mcap_id}-mcap",
            "recording_id": mcap_id,
            "root": str(mcap_root),
            "profile_id": "x1",
            "capture_started_at": ts0,
            "capture_ended_at": ts1,
            "completed_at": ts1,
            "files": [{"path": mcap_file.name, **{k: v for k, v in checksum(mcap_file).items() if k != "crc64"}}],
            "config_fingerprint": "1" * 64,
            "source_artifact_id": None,
            "native_session_id": None,
            "binding_id": None,
            "native_completion_marker": None,
        },
    )

    # 2. platform_raw ready descriptor reusing openarm-raw-v1 fixture
    raw_id = uuid.uuid4().hex
    raw_root = data / f"raw_{raw_id}"
    shutil.copytree(Path(__file__).parent / "fixtures/openarm-raw-v1", raw_root)
    marker = read_json(raw_root / "recording-complete.json")
    raw_files = [
        {"path": p.relative_to(raw_root).as_posix(), **{k: v for k, v in checksum(p).items() if k != "crc64"}}
        for p in sorted(raw_root.rglob("*"))
        if p.is_file()
    ]
    atomic_json(
        state / f"{raw_id}-raw.json",
        {
            "schema_version": "hc-artifact-ready/v1",
            "kind": "platform_raw",
            "artifact_id": f"{raw_id}-raw",
            "recording_id": raw_id,
            "root": str(raw_root),
            "profile_id": "x1",
            "capture_started_at": ts0,
            "capture_ended_at": ts1,
            "completed_at": ts1,
            "files": raw_files,
            "config_fingerprint": "2" * 64,
            "source_artifact_id": None,
            "native_session_id": marker["session_id"],
            "binding_id": None,
            "native_completion_marker": "recording-complete.json",
        },
    )
    return state, data


def test_b_produced_artifacts(tmp_path, monkeypatch):
    if os.environ.get("HC_HANDOFF_READY_DIR"):
        state = Path(os.environ["HC_HANDOFF_READY_DIR"])
        data = Path(os.environ["HC_HANDOFF_DATA_DIR"])
    else:
        state, data = _prepare_synthetic_handoff(tmp_path)
    receipts = []
    paths = sorted(state.glob("*.json"))
    assert paths, "handoff must contain atomic ready descriptors"
    for index, path in enumerate(paths):
        descriptor = read_json(path)
        cfg = dict(
            DEFAULTS,
            platform_base_url="http://example.invalid",
            credential_ref="env:NEVER_USED_IN_OFFLINE_TEST",
            robot_id="synthetic-platform-robot",
            local_robot_id=descriptor["profile_id"],
            task_id="synthetic-task",
            data_directory=str(data),
            queue_directory=str(tmp_path / f"queue-{index}"),
            artifact_state_dir=str(tmp_path / "locks"),
            binding_id=descriptor.get("binding_id") or "synthetic-binding",
            read_bytes_per_second=1e9,
            bandwidth_bytes_per_second=1e9,
        )
        if descriptor["kind"] == "platform_raw":
            marker = read_json(Path(descriptor["root"]) / "recording-complete.json")
            cfg.update(
                robot_id=marker["robot_id"],
                local_robot_id=marker["local_robot_id"],
                task_id=marker["collection_task_id"],
            )
        queue = Queue(cfg["queue_directory"])
        job = queue.enqueue_artifact(descriptor, cfg)
        assert queue.enqueue_artifact(descriptor, cfg)["id"] == job["id"]
        api = OfflinePlatform()
        api.fail_commit = True
        monkeypatch.setattr("humanoid_upload.worker.Http", lambda _cfg: api)
        Worker(queue, cfg).tick()
        assert queue.jobs()[0]["state"] == "retry_wait"
        count = api.puts
        restarted = Queue(cfg["queue_directory"])
        restarted.retry(job["id"])
        Worker(restarted, dict(cfg, task_id="changed-default")).tick()
        result = restarted.jobs()[0]
        assert result["server_state"] == "COMMITTED" and result["id"] == job["id"]
        assert result["frozen"]["task_id"] == cfg["task_id"] and api.creates == 1 and api.puts == count
        assert result["quality_status"] == "PENDING"
        assert result["state"] == ("awaiting_slice" if descriptor["kind"] == "platform_raw" else "raw_committed")
        receipts.append(
            dict(
                artifact_id=descriptor["artifact_id"],
                kind=descriptor["kind"],
                descriptor_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                files=len(descriptor["files"]),
                bytes=sum(a["size_bytes"] for a in job["manifest"]["assets"]),
                upload_state=result["state"],
                creates=api.creates,
                puts=api.puts,
                quality_status=result["quality_status"],
                transport="offline in-process mock",
                restart_reconciled=True,
            )
        )
    if os.environ.get("HC_HANDOFF_RECEIPTS"):
        atomic_json(os.environ["HC_HANDOFF_RECEIPTS"], receipts)


@pytest.mark.parametrize("delete_entry", ["delete_recording", "delete_artifact"])
def test_b_recorder_to_uploader_delete_lease(tmp_path, monkeypatch, delete_entry):
    """Verify delete-lease exclusion between active recorder and upload worker without ROS/HTTP."""
    import threading
    import time
    from humanoid_upload.common import UploadError
    from middleware.core.recording.topic_recorder import TopicRecorder
    from middleware.core.uploads.upload_service import UploadService

    worktree = Path(os.environ.get("HC_RECORDING_WORKTREE") or Path(__file__).resolve().parents[2]).resolve()
    monkeypatch.syspath_prepend(str(worktree))

    recorder = TopicRecorder(
        dict(
            directory=str(tmp_path / "data"),
            job_state_dir=str(tmp_path / "jobs"),
            artifact_state_dir=str(tmp_path / "ready"),
            min_free_bytes=1,
            format="mcap",
            max_pending_jobs=4,
        ),
        tmp_path,
        topics=[{"topic": "/observation/joint_states", "type": "sensor_msgs/msg/JointState", "outputs": ["record"]}],
    )
    cfg = dict(
        DEFAULTS,
        enabled=True,
        auto_enqueue=True,
        platform_base_url="https://example.invalid",
        credential_ref="env:NEVER_USED",
        robot_id="synthetic-robot",
        local_robot_id="synthetic-local",
        task_id="synthetic-task",
        queue_directory=str(tmp_path / "queue"),
        read_bytes_per_second=1e9,
        bandwidth_bytes_per_second=1e9,
    )
    svc = UploadService(
        cfg,
        artifact_state_dir=recorder.artifact_state_dir,
        data_directory=recorder.directory,
    )
    recorder.upload_service = svc
    recorder.binding_snapshot = svc.binding_snapshot
    entered = threading.Event()
    release = threading.Event()
    worker = None

    def attempt_delete(job_id: str, src: Path) -> None:
        if delete_entry == "delete_recording":
            recorder.delete_recording(src.name)
        else:
            with ArtifactLocks(recorder.artifact_state_dir).delete(job_id):
                src.unlink(missing_ok=True)

    try:
        source = Path(recorder.start(metadata={"profile_id": "synthetic-local"}))
        recorder.record({"kind": "event", "payload": {"test": "upload-delete-race"}})
        recorder.stop()
        deadline = time.monotonic() + 15
        while not list(recorder.artifact_state_dir.glob("*.json")):
            assert time.monotonic() < deadline
            time.sleep(0.02)
        svc.scan()
        jobs = svc.queue.jobs()
        assert len(jobs) == 1
        job = jobs[0]
        api = OfflinePlatform()
        api.put_hook = lambda: (entered.set(), release.wait(10))
        monkeypatch.setattr("humanoid_upload.worker.Http", lambda _cfg: api)
        worker = threading.Thread(target=Worker(svc.queue, svc._config()).tick)
        worker.start()
        assert entered.wait(5)
        svc.queue.cancel(job["id"])
        with pytest.raises(UploadError, match="ARTIFACT_BUSY"):
            attempt_delete(job["artifact_id"], source)
        assert source.is_file() and svc.artifact_usage(job["artifact_id"])["reading"]
        release.set()
        worker.join(5)
        assert not worker.is_alive()
        assert svc.queue.jobs()[0]["state"] == "cancelled"
        attempt_delete(job["artifact_id"], source)
        assert not source.exists()
        svc.queue.retry(job["id"])
        Worker(svc.queue, svc._config()).tick()
        assert svc.queue.jobs()[0]["code"] == "ARTIFACT_DELETED"
        assert api.upload["state"] != "COMMITTED"
    finally:
        release.set()
        if worker:
            worker.join(5)
        recorder.shutdown()
