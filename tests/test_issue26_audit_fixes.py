"""Regression suite for GitHub Issue #26 audit findings (P0-1, P1-1..P1-5, P2-2..P2-6, P3-1..P3-3)."""
from __future__ import annotations

import errno
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import signal
import stat
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from humanoid_upload.bundle import _load_fast_crc64, checksum
from humanoid_upload.common import atomic_json
from middleware.core.config import ConfigError, ConfigStore
from middleware.core.control.ros_bridge_runner import RosBridgeRunner
from middleware.core.recording.background_process import BackgroundProcess
from middleware.core.recording.export_progress import ExportProgress, progress_path, read_progress
from middleware.core.recording.mcap_writer_worker import _apply_recording_cpu_affinity
from middleware.core.recording.recording_controller import RecordingController
from middleware.core.recording.recording_datasets import pending_datasets
from middleware.core.recording.topic_recorder import TopicRecorder
from middleware.core.recording import video_bundle
from middleware.core.uploads.task_recording import TaskRecorder
from middleware.core.uploads.upload_service import UploadService
from tools.runtime import verify_checkout

REPO_ROOT = Path(__file__).resolve().parents[1]


def _echo_work(x: int) -> int:
    time.sleep(0.004)
    return x + 1


@pytest.mark.skipif(sys.platform != "linux", reason="POSIX SIGSTOP/SIGCONT")
def test_p0_1_background_process_concurrent_pause_resume_call_never_deadlocks():
    worker = BackgroundProcess("test-p0-1-race")
    stop_toggler = threading.Event()
    errors: list[BaseException] = []

    def _toggler():
        try:
            for _ in range(80):
                if stop_toggler.is_set():
                    break
                worker.pause()
                time.sleep(0.001)
                worker.resume()
                time.sleep(0.001)
        except BaseException as exc:
            errors.append(exc)
        finally:
            worker.resume()

    t = threading.Thread(target=_toggler, daemon=True)
    try:
        assert worker.call(_echo_work, 0) == 1
        t.start()
        for idx in range(25):
            res_box: list[int] = []
            call_err: list[BaseException] = []

            def _do_call(val=idx):
                try:
                    res_box.append(worker.call(_echo_work, val))
                except BaseException as exc:
                    call_err.append(exc)

            ct = threading.Thread(target=_do_call, daemon=True)
            ct.start()
            ct.join(timeout=5.0)
            if ct.is_alive():
                stop_toggler.set()
                worker.resume()
                pytest.fail(f"BackgroundProcess.call deadlocked on iteration {idx} (child stuck in TASK_STOPPED)")
            assert not call_err, call_err
            assert res_box == [idx + 1]
        stop_toggler.set()
        t.join(timeout=3.0)
        assert not errors
        # Idempotent resume recovers even an externally SIGSTOPped child
        pid = worker.status()["pid"]
        assert pid is not None
        os.kill(pid, signal.SIGSTOP)
        worker.resume()
        assert worker.call(_echo_work, 41) == 42
    finally:
        stop_toggler.set()
        worker.close(timeout=2)


@pytest.mark.skipif(sys.platform != "linux", reason="POSIX SIGSTOP/SIGCONT")
def test_p1_1_detached_and_batch_lerobot_exports_pause_during_next_recording(tmp_path):
    rec = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, config_dir=tmp_path)
    sleeper = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(30)"],
        start_new_session=True,
    )
    try:
        rec._export_process = sleeper
        rec._lerobot_path = str(tmp_path / "lerobot" / "ep1")
        # Simulate back-to-back TopicRecorder.start(): _detach_export() runs BEFORE _pause_background_exports()
        rec._detach_export()
        assert rec._export_process is None
        assert sleeper in rec._active_export_processes

        rec._pause_background_exports()
        time.sleep(0.05)
        stat_text = Path(f"/proc/{sleeper.pid}/stat").read_text(encoding="utf-8")
        proc_state = stat_text.rsplit(")", 1)[1].split()[0]
        assert proc_state == "T", f"Detached export process was not SIGSTOPped: state={proc_state}"

        rec._resume_background_exports()
        time.sleep(0.05)
        stat_text2 = Path(f"/proc/{sleeper.pid}/stat").read_text(encoding="utf-8")
        proc_state2 = stat_text2.rsplit(")", 1)[1].split()[0]
        assert proc_state2 in {"S", "R"}, f"Detached export process did not resume: state={proc_state2}"
    finally:
        try:
            os.killpg(sleeper.pid, signal.SIGKILL)
        except OSError:
            pass
        sleeper.wait(timeout=3)
        rec.shutdown()


def test_p1_2_emergency_disk_stop_skips_export_and_enospc_cleans_staging(tmp_path, monkeypatch):
    stop_kwargs_seen: list[dict] = []

    class _FakeRecorder:
        def is_recording(self) -> bool:
            return True

        def stop(self, **kwargs):
            stop_kwargs_seen.append(kwargs)
            return {"recording": False, "path": str(tmp_path / "ep.mcap")}

    emitted: list[tuple[dict, list[str]]] = []
    runtime = SimpleNamespace(
        recorder=_FakeRecorder(),
        _log=lambda *_a: None,
        emit=lambda env, outs: emitted.append((env, outs)),
        vr=None,
    )
    ctrl = RecordingController(runtime)
    ctrl.emergency_stop_for_disk({"code": "DISK_SPACE_CRITICAL", "reason": "low disk < 5GB"})
    assert len(stop_kwargs_seen) == 1
    assert stop_kwargs_seen[0].get("start_export") is False
    assert any(env.get("kind") == "recording_error" for env, _ in emitted)

    # video_bundle.prepare() must delete `.export-*` staging immediately on ENOSPC
    src = tmp_path / "src.mcap"
    src.write_bytes(b"fake-mcap")
    target = tmp_path / "bundles" / "ep_enospc"
    target.parent.mkdir(parents=True, exist_ok=True)

    def _boom_reader(*_a, **_kw):
        raise OSError(errno.ENOSPC, "No space left on device")

    monkeypatch.setattr("mcap.stream_reader.StreamReader", _boom_reader)
    with pytest.raises(OSError) as exc_info:
        video_bundle.prepare(
            src,
            target,
            {"recording_id": "rec1", "started_at": "t0", "ended_at": "t1"},
        )
    assert exc_info.value.errno == errno.ENOSPC
    leftovers = list(target.parent.glob(".export-*"))
    assert leftovers == [], f"ENOSPC left partial staging dir(s) behind: {leftovers}"
    prog = read_progress(progress_path(target))
    assert prog.get("state") == "error"


def test_p1_3_and_p2_5_no_ghost_pending_bundle_progress_and_orphan_delete(tmp_path):
    # 1. Standalone TopicRecorder (task_managed=False) or stop(start_export=False) never writes ghost progress
    rec = TopicRecorder({"directory": str(tmp_path), "format": "mcap_mp4"}, config_dir=tmp_path)
    try:
        mcap_path = Path(rec.start("ep_standalone.mcap"))
        assert mcap_path.exists()
        rec.stop(start_export=False)
        ghost = progress_path(tmp_path / "bundles" / "ep_standalone")
        assert not ghost.exists()

        # 2. Task-managed pending progress writes pid=None + queued_by_pid; if queuer PID dies,
        # pending_datasets transitions it to state='error' with is_current=False!
        rec.task_managed = True
        rec.path = mcap_path
        rec._mark_bundle_export_pending()
        assert ghost.is_file()
        raw_prog = read_progress(ghost)
        assert raw_prog["pid"] is None
        assert raw_prog["queued_by_pid"] == os.getpid()

        # Simulate dead queuer PID (e.g. crashed server before worker started)
        ExportProgress(ghost).update(
            "等待打包", 0, state="exporting", force=True, reset=True, pid=None, queued_by_pid=999_999_991
        )
        items = pending_datasets(tmp_path / "bundles", set(), prefix="bundle:", format_label="CAPTURE_BUNDLE")
        assert len(items) == 1
        assert items[0]["export_state"] == "error"
        assert items[0]["is_current"] is False

        # 3. Deleting failed orphan (via both TopicRecorder and TaskRecorder wrapper!)
        # removes `.progress.json` while preserving raw `.bundle_sources/*.mcap`!
        rec.delete_recording("bundle:ep_standalone")
        assert not ghost.exists()
        assert mcap_path.is_file()

        ExportProgress(ghost).update(
            "打包失败", 0, state="error", error="disk full", force=True, reset=True, pid=None, queued_by_pid=1
        )
        assert ghost.is_file()
        tr_proxy = TaskRecorder.__new__(TaskRecorder)
        tr_proxy.lock = threading.RLock()
        tr_proxy.directory = tmp_path
        tr_proxy.state_dir = tmp_path / "task_state"
        tr_proxy.jobs = {}
        tr_proxy.pending = set()
        tr_proxy.recorder = rec
        tr_proxy.platform = SimpleNamespace(upload=SimpleNamespace(queue=SimpleNamespace(jobs=lambda: [])))
        tr_proxy.delete_recording("bundle:ep_standalone")
        assert not ghost.exists()
        assert mcap_path.is_file()
    finally:
        rec.shutdown()


@pytest.mark.skipif(shutil.which("gcc") is None, reason="gcc required for runtime CRC64 fallback test")
def test_p1_4_crc64_compiles_to_writable_runtime_cache_when_package_root_readonly(tmp_path, monkeypatch):
    ro_pkg = tmp_path / "ro_humanoid_upload"
    ro_pkg.mkdir()
    c_src = REPO_ROOT / "upload_client/humanoid_upload/_crc64.c"
    shutil.copyfile(c_src, ro_pkg / "_crc64.c")
    cache_rt = tmp_path / "var_lib_runtime"
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(cache_rt))

    # Make package dir read-only (simulating /opt/hc-teleop-robotic without prebuilt .so)
    (ro_pkg / "_crc64.c").chmod(0o444)
    ro_pkg.chmod(0o555)
    try:
        fn = _load_fast_crc64(ro_pkg)
        assert fn is not None, "Expected fallback compilation into writable HC_TELEOP_RUNTIME_DIR/.cache"
        arch = platform.machine().lower()
        cached_so = cache_rt / ".cache" / "humanoid_upload" / f"_crc64_{arch}.so"
        assert cached_so.is_file() and cached_so.stat().st_size > 0

        sample = tmp_path / "payload.bin"
        sample.write_bytes(b"hc-teleop-crc64-verification-" * 1024)
        facts = checksum(sample)
        assert facts["size_bytes"] == sample.stat().st_size
        assert isinstance(facts["crc64"], str) and int(facts["crc64"]) > 0
    finally:
        ro_pkg.chmod(0o755)
        (ro_pkg / "_crc64.c").chmod(0o644)


def test_p1_5_teardown_and_task_recorder_new_proxy_guards():
    # RosBridgeRunner._teardown() handles minimal mock bridges without _direct_publish_lock
    runner = RosBridgeRunner.__new__(RosBridgeRunner)
    runner.bridge = SimpleNamespace()
    runner._diagnostics_stop = threading.Event()
    runner.discovery_thread = None
    runner.diagnostics_thread = None
    runner.qos_observer = None
    runner.dataset_process = None
    runner.executors = []
    runner.nodes = []
    runner.context = None
    runner._teardown()

    # TaskRecorder.__new__ proxy handles status() without __init__'s _status_lock
    proxy = TaskRecorder.__new__(TaskRecorder)
    proxy.recorder = SimpleNamespace(
        status=lambda: {"recording": False, "messages": 7},
        is_recording=lambda: False,
        corrections=None,
    )
    proxy.platform = SimpleNamespace(recording_selection=lambda: {"mode": "local"})
    proxy.jobs = {"r1": {"recording_id": "r1", "state": "recording"}}
    proxy.active = "r1"
    st = proxy.status()
    assert st["messages"] == 7
    assert st["task_recording"]["recording_id"] == "r1"


@pytest.mark.skipif(sys.platform != "linux", reason="POSIX SIGSTOP/SIGCONT")
def test_p2_2_upload_enqueue_uses_upload_process_while_artifact_process_is_paused(tmp_path):
    data_dir = tmp_path / "data"
    state_dir = tmp_path / "artifact_state"
    queue_dir = tmp_path / "upload_queue"
    data_dir.mkdir()
    state_dir.mkdir()
    payload = data_dir / "ep.mcap"
    payload.write_bytes(b"\x89MCAP0\r\nmcap-payload\x89MCAP0\r\n")

    svc = UploadService(
        {
            "enabled": True,
            "queue_directory": str(queue_dir),
            "platform_base_url": "https://example.invalid",
            "credential_ref": "env:HC_TEST_TOKEN",
            "robot_id": "rob1",
            "local_robot_id": "x1l",
            "task_id": "task1",
        },
        artifact_state_dir=state_dir,
        data_directory=data_dir,
    )
    try:
        # Spawn & SIGSTOP artifact_process to simulate active recording
        assert svc.artifact_process.call(_echo_work, 1) == 2
        svc.artifact_process.pause()
        assert svc.artifact_process.status()["paused"] is True

        descriptor = {
            "schema_version": "hc-artifact-ready/v1",
            "recording_id": "ep1",
            "artifact_id": "ep1",
            "kind": "hc_mcap",
            "root": str(data_dir),
            "files": [{"path": payload.name, **checksum(payload)}],
            "profile_id": "x1l",
            "config_fingerprint": "a" * 64,
            "source_artifact_id": None,
            "native_session_id": None,
            "native_completion_marker": None,
            "binding_id": svc.default_binding_id,
            "capture_started_at": "2026-12-30T00:00:00+00:00",
            "capture_ended_at": "2026-12-30T00:00:05+00:00",
            "completed_at": "2026-12-30T00:00:06+00:00",
        }
        atomic_json(state_dir / "ep1.json", descriptor)

        t0 = time.monotonic()
        job = svc.enqueue("ep1")
        elapsed = time.monotonic() - t0
        assert elapsed < 3.0, f"enqueue blocked on paused artifact_process ({elapsed:.2f}s)"
        assert job["artifact_id"] == "ep1"
        assert svc.upload_process.status()["running"] is True
    finally:
        svc.close()


def test_p2_4_standalone_v23_fallback_and_run_motion_tempdir_cleanup(tmp_path):
    # 1. Standalone V23_CPP_BIN fallback zeroes HC_V23_RTPRIO outside isolated hc-rt.slice
    fake_proj = tmp_path / "proj"
    (fake_proj / "tools/runtime").mkdir(parents=True)
    (fake_proj / "middleware").mkdir(parents=True)
    (fake_proj / "adapters/v23/cpp/build").mkdir(parents=True)
    (fake_proj / "adapters/robots/x1").mkdir(parents=True)
    for rel in ("tools/runtime/common_env.sh", "tools/runtime/motion_paths.sh", "run_generic_controller.sh"):
        dst = fake_proj / rel
        dst.write_bytes((REPO_ROOT / rel).read_bytes())
        dst.chmod(0o755)
    (fake_proj / "adapters/robots/x1/controller_v23.yml").write_text("joints: []\n", encoding="utf-8")
    stub_v23 = fake_proj / "adapters/v23/cpp/build/controller_v2_3_ros2_cpp"
    stub_v23.write_text(
        '#!/usr/bin/env bash\nprintf "V23=%s SUP=%s RT=%s\\n" "${HC_V23_CPU:-}" "${HC_SUPPORT_CPUS:-}" "${HC_V23_RTPRIO:-}"\n',
        encoding="utf-8",
    )
    stub_v23.chmod(0o755)
    status_all = tmp_path / "status_all"
    status_all.write_text("Cpus_allowed_list:\t0-11\n", encoding="utf-8")
    cg_user = tmp_path / "cg_user"
    cg_user.write_text("0::/user.slice/session.scope\n", encoding="utf-8")
    res = subprocess.run(
        [str(fake_proj / "run_generic_controller.sh"), "--run"],
        env={
            "PATH": "/usr/bin:/bin",
            "HOME": str(tmp_path),
            "HC_ROBOT_CONFIG_ROOT": str(fake_proj / "adapters/robots"),
            "HC_ROBOT_NAME": "x1",
            "HC_CONTROLLER_CONFIG": str(fake_proj / "adapters/robots/x1/controller_v23.yml"),
            "_HC_PROC_STATUS_FILE": str(status_all),
            "_HC_PROC_CGROUP_FILE": str(cg_user),
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert "V23=off SUP=0-11 RT=0" in res.stdout, res.stdout

    # 2. tools/run_motion.sh uses node_prefix wrapper and trap cleanup for /tmp/hc-robot-api.*
    motion_sh = (REPO_ROOT / "tools/run_motion.sh").read_text(encoding="utf-8")
    assert "trap _cleanup_motion_runtime EXIT" in motion_sh
    assert "node_prefix:=${NODE_WRAPPER}" in motion_sh


def test_p2_6_verify_checkout_strict_manifest_and_uninitialized_submodule(tmp_path):
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    bin_rel = "adapters/v23/cpp/build/controller_v2_3_ros2_cpp"
    bin_file = pkg / bin_rel
    bin_file.parent.mkdir(parents=True)
    bin_file.write_bytes(b"\x7fELF-valid-binary")
    good_sha = hashlib.sha256(b"\x7fELF-valid-binary").hexdigest()

    base_manifest = {
        "schema_version": "hc-teleop-package-manifest/v1",
        "package": "hc-teleop-robotic",
        "package_version": "2.0.0+strict",
        "main_commit": "2e9e843dd55e0d7c7d33f05516eace5668bd45a6",
        "motion_server_commit": "12a5c6ae48ac5d8479d3b36f4f91688a2f7cdd8a",
        "allow_missing_native": False,
        "required_artifacts": [bin_rel],
        "artifact_sha256": {bin_rel: good_sha},
    }
    (pkg / "PACKAGE_MANIFEST.json").write_text(json.dumps(base_manifest), encoding="utf-8")
    assert verify_checkout.verify_checkout(pkg)["source"] == "package_manifest"

    # Reject allow_missing_native: true
    (pkg / "PACKAGE_MANIFEST.json").write_text(
        json.dumps({**base_manifest, "allow_missing_native": True}), encoding="utf-8"
    )
    with pytest.raises(ValueError, match="allow_missing_native=true"):
        verify_checkout.verify_checkout(pkg)

    # Reject "unknown" commit
    (pkg / "PACKAGE_MANIFEST.json").write_text(
        json.dumps({**base_manifest, "main_commit": "unknown"}), encoding="utf-8"
    )
    with pytest.raises(ValueError, match="non-SHA commit pin"):
        verify_checkout.verify_checkout(pkg)

    # Reject tampered sha256
    (pkg / "PACKAGE_MANIFEST.json").write_text(
        json.dumps({**base_manifest, "artifact_sha256": {bin_rel: "0" * 64}}), encoding="utf-8"
    )
    with pytest.raises(ValueError, match="sha256 mismatch"):
        verify_checkout.verify_checkout(pkg)

    # Reject 0-byte artifact
    bin_file.write_bytes(b"")
    (pkg / "PACKAGE_MANIFEST.json").write_text(json.dumps(base_manifest), encoding="utf-8")
    with pytest.raises(ValueError, match="empty"):
        verify_checkout.verify_checkout(pkg)


def test_p3_1_and_p3_3_docstring_and_storage_config_validation(tmp_path):
    assert "hc-media.slice" in (_apply_recording_cpu_affinity.__doc__ or "")

    cfg_file = tmp_path / "config.yaml"
    shutil.copyfile(REPO_ROOT / "middleware/config.yaml", cfg_file)
    store = ConfigStore(cfg_file)
    cfg = store.load()

    # Reject non-boolean `enabled`
    bad_bool = json.loads(json.dumps(cfg))
    bad_bool.setdefault("ros", {}).setdefault("recording", {})["storage"] = {"enabled": "yes"}
    with pytest.raises(ConfigError, match="ros.recording.storage.enabled must be a boolean"):
        store.save(bad_bool)

    # Reject out-of-range `check_interval_sec`
    bad_interval = json.loads(json.dumps(cfg))
    bad_interval.setdefault("ros", {}).setdefault("recording", {})["storage"] = {"check_interval_sec": 0.1}
    with pytest.raises(ConfigError, match="check_interval_sec"):
        store.save(bad_interval)

    # Reject unknown storage key
    bad_key = json.loads(json.dumps(cfg))
    bad_key.setdefault("ros", {}).setdefault("recording", {})["storage"] = {"typo_threshold_gb": 12}
    with pytest.raises(ConfigError, match="Unknown ros.recording.storage setting"):
        store.save(bad_key)
