from __future__ import annotations

from datetime import datetime, timezone
import json
import logging
import math
import multiprocessing as mp
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
from typing import Any

from .capture_window import (
    CaptureWindow,
    buffered_sensor,
    read_capture_metadata,
)
from .correction_support import CorrectionSupport
from .mcap_schema_inspect import (
    PUBLISHED_WIRE_METADATA,
    RECORDING_METADATA_NAME,
    _PRIMITIVE_TYPES,
    _get_msg_def,
    _index_mcap_files,
    _inspect_mcap_file,
    _inspection_cache_path,
    _metadata_fields,
    _ordinary_capture,
    _write_inspection_cache,
    read_recording_metadata,
)
from .mcap_writer_worker import (
    _PendingBytes,
    _StartupTopicAligner,
    _apply_recording_cpu_affinity,
    _cancel_failed_feeders,
    _counter_add,
    _counter_get,
    _counter_set,
    _lower_recording_priority,
    _matches_recording_topics,
    _mcap_writer_process,
    _parent_exited,
    _parse_cpu_list,
    _resolve_parent_guard,
    _resolve_recording_cpu_affinity,
    _resolve_recording_nice,
    _reusable_writer_process,
    enqueue_record,
    enqueue_records_batch,
)
from .recorder_catalog_mixin import TopicRecorderCatalogMixin
from .recording_datasets import file_identity
from .takeover_log import takeover_file, takeover_path

_DEFAULT_WRITER_READY_TIMEOUT_SEC = 15.0
_LOG = logging.getLogger(__name__)


class _WriterSignal:
    """Single-setter signal, reset only between jobs with no waiters.

    On Linux a semaphore post cannot leave an Event condition locked if the
    writer is killed. Only the parent waits, the writer never takes the token.
    """
    def __init__(self, ctx):
        self._token = ctx.Semaphore(0)

    def is_set(self):
        return self._token.get_value() > 0

    def set(self):
        if not self.is_set():
            self._token.release()

    def clear(self):
        while self._token.acquire(False):
            pass

    def wait(self, timeout=None):
        if not self._token.acquire(timeout=timeout):
            return False
        self._token.release()
        return True


def _writer_signal(ctx):
    # sem_getvalue is unavailable on macOS.
    return _WriterSignal(ctx) if sys.platform.startswith("linux") else ctx.Event()


def _standby_writer(commands, primed, resources, schema_types, finished=None):
    """Reuse process setup only. Each request gets a new writer and file state."""
    from .background_process import background_environment

    guard = _resolve_parent_guard()
    os.environ.update(background_environment())
    _lower_recording_priority()  # Do the prewarm work in the same media slice as recording.
    from . import recording_action_labels, x1l_recording_action  # noqa: F401

    schemas = {kind: _get_msg_def(kind) for kind in schema_types}
    primed.set()
    while not _parent_exited(*guard):
        try:
            job = commands.get(timeout=0.5)
        except queue.Empty:
            continue
        except (EOFError, OSError):
            return
        if job is None or _parent_exited(*guard):
            return
        if not _mcap_writer_process(**resources, **job, prepared_schemas=schemas):
            return
        if finished is None or not resources["finish_event"].is_set():
            return
        del job
        finished.set()


def _resolve_writer_ready_timeout_sec(config: dict[str, Any]) -> float:
    raw = config.get("writer_ready_timeout_sec")
    if raw is None or raw == "":
        raw = os.environ.get("HC_MCAP_WRITER_READY_TIMEOUT_SEC", "").strip()
        if not raw:
            return _DEFAULT_WRITER_READY_TIMEOUT_SEC
    if isinstance(raw, bool):
        return _DEFAULT_WRITER_READY_TIMEOUT_SEC
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return _DEFAULT_WRITER_READY_TIMEOUT_SEC
    if not math.isfinite(value) or value <= 0.0:
        return _DEFAULT_WRITER_READY_TIMEOUT_SEC
    return value


class _ClosedRecording(dict):
    """Keep the sealed file identity local to the stop caller, out of JSON."""

    def __init__(self, status, sealed_stat):
        super().__init__(status)
        self.sealed_identity = file_identity(sealed_stat) if sealed_stat is not None else None
        self.sealed_files = {}
        if self.sealed_identity is not None:
            source = Path(self["path"])
            self.sealed_files[source.name] = self.sealed_identity
            try:
                sidecar = takeover_file(source)
                if sidecar:
                    self.sealed_files[sidecar.name] = file_identity(sidecar.lstat())
            except OSError:
                self.sealed_files.clear()

    def owns_file(self) -> bool:
        if not self.sealed_files:
            return False
        try:
            current = Path(self["path"]).lstat()
        except OSError:
            return False
        return file_identity(current) == self.sealed_identity


class TopicRecorder(TopicRecorderCatalogMixin, CorrectionSupport):
    """Process-isolated MCAP recorder for ROS 2 CDR messages and telemetry."""

    def __init__(self, config: dict[str, Any], config_dir: Path, *, topics=None):
        self.config, self.config_dir = dict(config), config_dir
        self.publication_capture = None
        self.action_label_policy = None
        topics = None if topics is None else list(topics)
        self._public_servo_contract = next(
            (item["public_servo_contract"] for item in topics or () if "public_servo_contract" in item),
            None,
        )
        self._servo_topics = {item["topic"] for item in topics or () if item.get("public_servo")}
        self._servo_ordinary_only = self._servo_topics | {
            item["topic"] for item in topics or () if item.get("public_grip_state")
        }
        self._optional_align_topics = frozenset(
            str(item["topic"])
            for item in (topics or ())
            if item.get("ordinary_public") or item.get("optional") or item.get("public_grip_state")
        )
        selected = (
            None
            if topics is None
            else {
                (str(item["topic"]), str(item["type"])): bool(item.get("ordinary_public"))
                for item in topics
            }
        )
        self._ordinary_topics = None if selected is None else tuple(selected)
        self._frozen_topics = (
            None
            if selected is None
            else tuple(pair for pair, ordinary_only in selected.items() if not ordinary_only)
        )
        self._recording_topics = self._ordinary_topics
        from ..host_state import REPO_ROOT, resolve_runtime_path, resolve_runtime_root
        from ..storage_guard import DiskSpaceLowError, StorageMonitor, StoragePolicy

        self.directory = resolve_runtime_path(
            config.get("directory", "runtime/topic_recordings"),
            config_dir,
        )
        self._disk_space_low_error_cls = DiskSpaceLowError
        cfg_dir_resolved = Path(config_dir).resolve()
        if os.environ.get("HC_TELEOP_RUNTIME_DIR", "").strip() or cfg_dir_resolved.is_relative_to(REPO_ROOT):
            storage_runtime_root = resolve_runtime_root()
        else:
            storage_runtime_root = self.directory.parent
        self.storage_monitor = StorageMonitor(
            self.directory,
            storage_runtime_root,
            StoragePolicy.from_sources(config.get("storage")),
            active_paths_provider=self._active_recording_paths,
        )
        from .recording_grips import hand_selection, hand_selection_label

        sides = hand_selection(config.get("record_hands", "none"))
        self.record_hands = (
            None if config.get("record_hands") is None else hand_selection_label(sides)
        )
        self.action_sources = config.get("action_sources", [])
        self.save_format = str(config.get("format", "mcap"))
        self.lerobot_fps = int(config.get("lerobot_fps", 15))
        self.lerobot_task = str(config.get("lerobot_task", "遥操作"))
        self._export_process = None
        self._active_export_processes: set[Any] = set()
        self._export_proc_lock = threading.RLock()
        self._export_state = "idle"
        self._export_error = None
        self._export_log = None
        self._lerobot_path = ""
        self._bundle_export_path = ""
        self._bg_exports_paused = False
        self.path: Path | None = None
        self.takeovers = None
        self._mp = mp.get_context("spawn")
        default_bulk_cap = 4096 if (os.cpu_count() or 1) >= 12 else 2048
        default_byte_budget = (
            int(os.environ.get("HC_RECORDING_QUEUE_BYTES", "0"))
            or ((512 if (os.cpu_count() or 1) >= 12 else 128) * 1024**2)
        )
        self._queue = self._mp.Queue(maxsize=int(config.get("queue_capacity", 8192)))
        self._bulk_queue = self._mp.Queue(
            maxsize=int(config.get("bulk_queue_capacity", config.get("queue_capacity", default_bulk_cap)))
        )
        self._ingress_lock = self._mp.RLock()
        self._accepted = self._mp.Value("Q", 0)
        self._ingress_stats = self._mp.Array("Q", 5, lock=False)
        self._queued_bytes = _PendingBytes(self._mp)
        self._byte_budget = int(config.get("queue_bytes", default_byte_budget))
        self._finish_event = _writer_signal(self._mp)
        self._sealing = self._mp.Value("b", False, lock=False)
        self._capture_window = CaptureWindow(self._mp)
        self._capture_window.buffered_topics = tuple(
            topic
            for topic, kind in (self._recording_topics or ())
            if topic in self._servo_topics or buffered_sensor({"topic": topic, "type": kind})
        )
        self._capture_evidence: dict[str, Any] = {}
        self._reusable = bool(config.get("reuse_writer_process", False))
        self._writer_control = self._mp.Queue(maxsize=1)
        self._finished_event = _writer_signal(self._mp)
        self._accepting_event = self._mp.Event()
        self._messages = self._mp.Value("Q", 0)
        self._dropped = self._mp.Value("Q", 0)
        self._error_queue = self._mp.Queue(maxsize=4)
        self._ready_event = _writer_signal(self._mp)
        self._process: Any = None
        self._standby = None
        self._active_standby = None
        self._writer_generation = 0
        self._timing_log = None
        self._prewarm_enabled = (
            os.environ.get("HC_MCAP_PREWARM_WRITER") == "1"
            and self.save_format == "mcap_mp4" and not self._reusable
        )
        # Handshakes publish these values only after each open / seal completes.
        self._seal_times = self._mp.Array("d", 2, lock=False) if self._prewarm_enabled else None
        self._writer_progress = self._mp.Array("Q", 2, lock=False)
        self._writer_faulted = False
        self._ipc_failed = self._mp.Value("b", False, lock=False)
        self._lifecycle_lock = threading.RLock()
        self._capture_generation = 0
        self._lock = threading.Lock()
        self._last_error: str | None = None
        self._active_metadata: dict[str, str] = {}
        from .recording_artifacts import RecordingArtifacts

        self._artifacts = RecordingArtifacts(config, config_dir, self.directory)
        self.artifact_state_dir = self._artifacts.state_dir
        self.binding_snapshot = None
        self.upload_service = None
        self._capture_identity = None
        self.task_managed = False
        try:
            raw_align = config.get("startup_align_timeout_sec")
            if raw_align is None:
                raw_align = os.environ.get("HC_RECORDING_STARTUP_ALIGN_SEC", "0.35")
            self._startup_align_timeout_sec = max(0.0, float(raw_align))
        except (TypeError, ValueError):
            self._startup_align_timeout_sec = 0.35
        self._writer_ready_timeout_sec = _resolve_writer_ready_timeout_sec(config)
        self._inspection_cache: dict[str, tuple[tuple[int, int], dict[str, Any]]] = {}
        self._inspection_process: Any = None

    def ipc_resources(self) -> tuple:
        """Resources inherited by the raw ROS subscription process."""
        return (
            self._queue,
            self._accepting_event,
            self._dropped,
            self._ingress_lock,
            self._accepted,
            self._queued_bytes,
            self._byte_budget,
            self._ingress_stats,
            None if self._reusable else self._bulk_queue,
            self._ipc_failed,
        )

    def _quarantine_writer(self) -> None:
        # get_nowait() cannot see messages still held by other producers'
        # feeder threads. Only rebuilding the recorder and its readers can
        # establish a clean IPC boundary after an incomplete generation.
        self._writer_faulted = True
        self._ipc_failed.value = True
        self._discard_standby()
        _cancel_failed_feeders(self.ipc_resources())
        self._writer_control.cancel_join_thread()

    def _drain_queue(self, target: Any) -> None:
        while True:
            try:
                target.get_nowait()
            except queue.Empty:
                return

    def _active_recording_paths(self) -> set[Path]:
        with self._lock:
            path = self.path
            active = self.is_recording()
        if path is not None and active:
            try:
                return {path.resolve()}
            except OSError:
                return {path}
        return set()

    def storage_status(self, *, force: bool = False) -> dict[str, Any]:
        return self.storage_monitor.status(force=force)

    def ensure_disk_space_for_start(self) -> dict[str, Any]:
        return self.storage_monitor.ensure_can_start_recording()

    @staticmethod
    def _signal_one_export_proc(proc: Any, sig: int) -> None:
        if proc is None or proc.poll() is not None:
            return
        pid = getattr(proc, "pid", None)
        if not isinstance(pid, int) or isinstance(pid, bool) or pid <= 0 or os.name != "posix":
            if sig == getattr(signal, "SIGTERM", 15) and callable(getattr(proc, "terminate", None)):
                proc.terminate()
            elif sig == getattr(signal, "SIGKILL", 9) and callable(getattr(proc, "kill", None)):
                proc.kill()
            return
        try:
            pgid = os.getpgid(pid)
        except OSError:
            pgid = None
        try:
            if pgid == pid and pgid != os.getpgrp():
                os.killpg(pgid, sig)
            else:
                os.kill(pid, sig)
        except OSError:
            pass

    def _register_export_subprocess(self, proc: Any) -> None:
        if proc is None:
            return
        with self._export_proc_lock:
            self._active_export_processes.add(proc)
            if self._bg_exports_paused:
                self._signal_one_export_proc(proc, signal.SIGSTOP)

    def _unregister_export_subprocess(self, proc: Any) -> None:
        if proc is None:
            return
        with self._export_proc_lock:
            self._active_export_processes.discard(proc)

    def _signal_export_subprocess(self, sig: int) -> None:
        if os.name != "posix":
            return
        with self._export_proc_lock:
            targets = set(self._active_export_processes)
            if self._export_process is not None:
                targets.add(self._export_process)
            dead = [p for p in targets if p.poll() is not None]
            for p in dead:
                self._active_export_processes.discard(p)
            for p in targets:
                if p not in dead:
                    self._signal_one_export_proc(p, sig)

    def _pause_background_exports(self) -> None:
        """Pause background video/LeRobot export while live capture writes to disk."""
        with self._export_proc_lock:
            if self._bg_exports_paused:
                return
            self._bg_exports_paused = True
            upload = getattr(self, "upload_service", None)
            artifact_proc = getattr(upload, "artifact_process", None) if upload is not None else None
            if artifact_proc is not None and callable(getattr(artifact_proc, "pause", None)):
                try:
                    artifact_proc.pause()
                except Exception:
                    pass
            self._signal_export_subprocess(signal.SIGSTOP)

    def _resume_background_exports(self) -> None:
        """Resume background video/LeRobot export once live capture stops."""
        with self._export_proc_lock:
            if not self._bg_exports_paused:
                return
            self._bg_exports_paused = False
            upload = getattr(self, "upload_service", None)
            artifact_proc = getattr(upload, "artifact_process", None) if upload is not None else None
            if artifact_proc is not None and callable(getattr(artifact_proc, "resume", None)):
                try:
                    artifact_proc.resume()
                except Exception:
                    pass
            self._signal_export_subprocess(signal.SIGCONT)

    def _writer_resources(self):
        return dict(
            event_queue=self._queue, bulk_queue=self._bulk_queue, messages=self._messages,
            error_queue=self._error_queue, ready_event=self._ready_event, finish_event=self._finish_event,
            accepted=self._accepted, queued_bytes=self._queued_bytes, ingress_lock=self._ingress_lock,
            capture_window=self._capture_window, sealing=self._sealing,
            seal_times=self._seal_times, writer_progress=self._writer_progress,
        )

    def _report_timing(self, message: str) -> None:
        if self._timing_log is None:
            _LOG.info(message)
            return
        try:
            self._timing_log("info", message)
        except Exception:
            _LOG.warning("Failed to report MCAP timing", exc_info=True)

    def prewarm_writer(self, timing_log=None):
        """Prepare one ordinary bundle writer. Start still owns all preflight checks."""
        with self._lifecycle_lock:
            if (not self._prewarm_enabled or self._writer_faulted
                    or self._process is not None or self._standby is not None):
                return
            if timing_log is not None:
                self._timing_log = timing_log
            try:
                from .video_bundle import ensure_available

                ensure_available()
                commands = self._mp.Queue(maxsize=1)
                primed = _writer_signal(self._mp)
                kinds = {kind for _, kind in self._ordinary_topics or ()}
                resources = self._writer_resources()
                process = self._mp.Process(
                    target=_standby_writer,
                    args=(commands, primed, resources, kinds, self._finished_event),
                    name="mcap-writer",
                    daemon=True,
                )
                process.start()
                commands.cancel_join_thread()  # A lost reader must not pin shutdown.
                self._standby = (process, commands, primed)
            except Exception:
                _LOG.warning("MCAP writer prewarm unavailable, using cold start", exc_info=True)

    def _discard_standby(self):
        if self._standby is None:
            return
        process, commands, _ = self._standby
        self._standby = None
        if process.is_alive():
            try:
                commands.put_nowait(None)
            except queue.Full:
                pass
            process.join(timeout=2)
            if process.is_alive():
                process.kill()
        process.join(timeout=1)
        commands.close()

    def _return_standby(self, *, healthy: bool) -> None:
        if self._active_standby is not None:
            self._standby, self._active_standby = self._active_standby, None
            if not healthy or not self._prewarm_enabled:
                self._discard_standby()

    def start_for_notification(self, filename, metadata):
        # File names and reusable writer PIDs can both outlive one capture.
        receipt = {}
        path = self.start(filename, metadata, _receipt=receipt)
        return path, receipt["generation"]

    def confirm_stop(self, stopped, notify):
        """Serialize stop events against starts, including a reused file name."""
        with self._lifecycle_lock:
            if stopped.get("capture_generation") != self._capture_generation or self.is_recording():
                return False
            notify()
            return True

    def start(
        self,
        filename: str = "",
        metadata: dict[str, Any] | None = None,
        *,
        _receipt: dict | None = None,
    ) -> str:
        with self._lifecycle_lock:
            started = time.monotonic()
            if self.corrections:
                raise ValueError("correction capture owns recording; exit the intervention session first")
            if self._writer_faulted:
                raise RuntimeError("MCAP writer faulted; restart recorder before reuse")
            self.ensure_disk_space_for_start()
            self.stop()
            if self._writer_faulted:
                raise RuntimeError("MCAP writer faulted; restart recorder before reuse")
            if self.status()["export_state"] == "exporting":
                self._detach_export()
            if self.save_format in ("lerobot", "both"):
                from .lerobot_export import ensure_export_available

                ensure_export_available()
            if self.save_format == "mcap_mp4":
                from .video_bundle import ensure_available

                ensure_available()
            with self._lock:
                self._export_state, self._export_error, self._lerobot_path, self._bundle_export_path = (
                    "idle",
                    None,
                    "",
                    "",
                )
            self.directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            fname = filename.strip() if filename else f"ros2_{stamp}.mcap"
            if not fname.endswith(".mcap"):
                fname += ".mcap"
            # Keep the complete source, including /vrdata, for recovery and audit.
            source_dir = (
                self.directory / ".lerobot_sources"
                if self.save_format == "lerobot"
                else self.directory / ".bundle_sources"
                if self.save_format == "mcap_mp4"
                else self.directory
            )
            source_dir.mkdir(parents=True, exist_ok=True)
            fname = Path(fname).name
            target_path = source_dir / fname
            if target_path.exists():
                raise FileExistsError(f"录制文件已存在: {target_path}")
            if takeover_path(target_path).exists():
                raise FileExistsError(f"接管标注文件已存在: {takeover_path(target_path)}")
            with self._lock:
                self.path = target_path
            # Freeze the platform task at capture start, never at conversion/upload time.
            binding = self.binding_snapshot() if self.binding_snapshot else None
            self._capture_identity = (
                None
                if self.task_managed
                else self._artifacts.begin(self.path, self.save_format, metadata or {}, binding)
            )
            self._active_metadata = {
                str(key): str(value)
                for key, value in (metadata or {}).items()
                if value is not None
            }
            frozen = self._active_metadata.get("capture_snapshot") or self._active_metadata.get("capture_snapshots")
            from .capture_formats import frozen_motion_projection

            motion = frozen_motion_projection(self._active_metadata)
            self._recording_topics = self._frozen_topics if frozen and motion is None else self._ordinary_topics
            from .public_servo import RECORDING_KEY, public_servo_topics

            self._active_metadata.pop(RECORDING_KEY, None)
            if not self._reusable and _ordinary_capture(self._active_metadata):
                if self._public_servo_contract:
                    info = json.loads(self._active_metadata.get("robot_api_info") or "{}")
                    contract = (
                        self._public_servo_contract
                        if set(public_servo_topics(info)) == self._servo_topics
                        else "partial"
                    )
                    self._active_metadata[RECORDING_KEY] = contract
            elif self._recording_topics is not None and self._servo_ordinary_only:
                self._recording_topics = tuple(
                    pair for pair in self._recording_topics if pair[0] not in self._servo_ordinary_only
                )
            self._capture_window.motion_snapshot.value = motion is not None
            # Snapshot captures and prearmed correction slots own their boundaries.
            self._capture_window.reset(
                not self._reusable and _ordinary_capture(self._active_metadata),
                action_at_publication=self.publication_capture is not None
                and self.records_topic("/action/joint_states", "sensor_msgs/msg/JointState"),
            )
            with self._lock:
                self._capture_evidence = {}
            self._pause_background_exports()
            preparing = time.monotonic()
            try:
                prepare_window = getattr(self, "prepare_capture_window", None)
                if prepare_window is not None:
                    prepare_window()
            except BaseException:
                self._resume_background_exports()
                raise
            with self._lock:
                self._drain_queue(self._queue)
                self._drain_queue(self._bulk_queue)
                self._drain_queue(self._error_queue)
                self._ready_event.clear()
                self._finish_event.clear()
                self._sealing.value = False
                if self._seal_times is not None:
                    self._seal_times[:] = [0., 0.]
                self._finished_event.clear()
                _counter_set(self._accepted, 0)
                _counter_set(self._queued_bytes, 0)
                self._last_error = None
                _counter_set(self._messages, 0)
                _counter_set(self._dropped, 0)
                process = self._process if self._reusable else None
            launching = time.monotonic()
            mode = "cold"
            self._writer_generation += 1
            if self._reusable:
                if process is None or not process.is_alive():
                    process = self._mp.Process(
                        target=_reusable_writer_process,
                        args=(
                            self._writer_control,
                            self._queue,
                            self._messages,
                            self._error_queue,
                            self._ready_event,
                            self._finish_event,
                            self._accepted,
                            self._queued_bytes,
                            self._ingress_lock,
                            self._finished_event,
                            self._capture_window,
                        ),
                        kwargs={"sealing": self._sealing, "writer_progress": self._writer_progress},
                        name="correction-writer",
                        daemon=True,
                    )
                    process.start()
                    with self._lock:
                        self._process = process
                self._writer_control.put_nowait((
                    str(self.path), self._active_metadata, self._recording_topics, self._writer_generation))
            else:
                # These values belong to this start, never to the standby process.
                job = dict(
                    path=str(self.path), metadata=self._active_metadata,
                    writer_generation=self._writer_generation,
                    recording_topics=self._recording_topics,
                    action_label_policy=self.action_label_policy if self._capture_window.enabled() else None,
                    startup_align_timeout_sec=self._startup_align_timeout_sec,
                    optional_align_topics=self._optional_align_topics,
                )
                if self._standby is not None and not self._standby[0].is_alive():
                    self._discard_standby()
                if self._standby is not None and self._capture_window.enabled():
                    process, commands, primed = self._standby
                    mode = "warm" if primed.is_set() else "warming"
                    commands.put_nowait(job)
                    self._active_standby, self._standby = self._standby, None
                else:
                    process = self._mp.Process(
                        target=_mcap_writer_process,
                        kwargs={**self._writer_resources(), **job},
                        name="mcap-writer",
                        daemon=True,
                    )
                    process.start()
            ready_timeout = self._writer_ready_timeout_sec
            deadline = time.monotonic() + ready_timeout
            while True:
                remaining = max(0., deadline - time.monotonic())
                signaled = self._ready_event.wait(timeout=min(.05, remaining))
                if signaled or not process.is_alive() or time.monotonic() >= deadline:
                    break
            if not signaled and process.is_alive():
                process.terminate()
                process.join(timeout=2.0)
                if process.is_alive():
                    process.kill()
                    process.join(timeout=1.0)
                with self._lock:
                    self._process = None
                    self._last_error = f"MCAP writer did not become ready within {ready_timeout:g} seconds"
                self._return_standby(healthy=False)
                self._quarantine_writer()
                self._resume_background_exports()
                raise TimeoutError(self._last_error)
            if not process.is_alive() or self._writer_progress[0] != self._writer_generation:
                # A failed open also wakes ready_event. Wait for the child to
                # flush its error before consulting the asynchronous queue.
                process.join(timeout=1)
                if process.is_alive():
                    process.kill()
                    process.join(timeout=1)
                self._return_standby(healthy=False)
                self._quarantine_writer()
                try:
                    last_error = self._error_queue.get_nowait()
                except queue.Empty:
                    last_error = self._last_error or "MCAP writer exited during startup"
                with self._lock:
                    self._last_error = last_error
                    self._process = None
                self._resume_background_exports()
                raise RuntimeError(last_error)
            with self._lock:
                self._process = process
            ready = time.monotonic()
            self._artifacts.mark_started(self._capture_identity)
            if self.takeovers and not self._reusable:
                self.takeovers.begin(self.path)
            with self._ingress_lock:
                self._ingress_stats[:] = [0] * 5
                self._capture_window.open()
            capture = self.publication_capture
            if capture is not None:
                try:
                    window = self._capture_window.snapshot()
                    capture.begin_generation(
                        **({"window_start_ns": window["window_start_ns"]} if window else {})
                    )
                except Exception:
                    self.stop()
                    raise
            with self._ingress_lock:
                self._capture_generation += 1
                self._accepting_event.set()
            if _receipt is not None:
                _receipt["generation"] = self._capture_generation
            if self._prewarm_enabled and self._capture_window.enabled():
                timing = (
                    f"MCAP start mode={mode} setup_ms={(preparing - started) * 1000:.1f} "
                    f"prepare_ms={(launching - preparing) * 1000:.1f} writer_ms={(ready - launching) * 1000:.1f} "
                    f"admission_ms={(time.monotonic() - ready) * 1000:.1f}"
                )
                self._report_timing(timing)
            return str(self.path)

    def request_capture_stop(self):
        """Fence recorder admission at intent time, before task-state fsync/drain."""
        if self._process is not None:
            # The raw producer rechecks its source-time window while holding
            # this same ingress barrier. No sensor packet can pass using a
            # stale pre-stop decision between the action fence and window write.
            with self._ingress_lock:
                if self.publication_capture is not None:
                    wall, mono = self.publication_capture.close_admission()
                    self._capture_window.request_stop(wall, now_monotonic_ns=mono)
                else:
                    self._capture_window.request_stop()
        return self._capture_window.snapshot()

    def stop(self, *, start_export: bool = True) -> dict[str, Any]:
        with self._lifecycle_lock:
            window = self.request_capture_stop()
            capture = self.publication_capture
            if capture is not None:
                capture.close_admission()
            with self._lock:
                process = self._process
            if process is None:
                self._resume_background_exports()
                return self.status()
            if self._reusable and self._finished_event.is_set():
                self._resume_background_exports()
                return self.status()
            # This intent precedes draining and sealing. New actuator publications
            # were fenced above; only the recorder's sensor ingress remains open.
            capture_ended_at = datetime.now(timezone.utc).isoformat()
            if self._capture_window.enabled():
                min_deadline = time.monotonic() + self._capture_window.late_remaining_seconds()
                raw_extra = self.config.get(
                    "max_stop_backlog_drain_sec",
                    os.environ.get("HC_RECORDING_MAX_STOP_DRAIN_SEC", "1.0"),
                )
                try:
                    max_extra = max(0.0, float(raw_extra))
                except (TypeError, ValueError):
                    max_extra = 1.0
                hard_deadline = min_deadline + max_extra
                last_accepted = _counter_get(self._accepted)
                last_advance = time.monotonic()
                quiescent_sec = 0.15
                while process.is_alive():
                    now_mono = time.monotonic()
                    cur_accepted = _counter_get(self._accepted)
                    if cur_accepted != last_accepted:
                        last_accepted = cur_accepted
                        last_advance = now_mono
                    if now_mono >= hard_deadline:
                        break
                    if now_mono >= min_deadline and (now_mono - last_advance) >= quiescent_sec:
                        break
                    target_wait = min_deadline if now_mono < min_deadline else min(
                        hard_deadline, last_advance + quiescent_sec
                    )
                    time.sleep(min(0.01, max(0.002, target_wait - now_mono)))
            # Stop ordinary DDS ingress immediately. Reserved action publications
            # have a separate admission path so a delayed writer cannot extend the
            # video/state tail after action admission has already stopped.
            with self._ingress_lock:
                self._capture_window.close_raw()
                self._accepting_event.clear()
            raw_closed = time.monotonic()
            if capture is not None:
                capture.end_generation()
                capture_error = capture.status().get("error")
                if capture_error:
                    with self._lock:
                        self._last_error = self._last_error or capture_error
            # Separate end signal; accepted counts include packets still in a
            # multiprocessing feeder. A full queue never loses data to make room
            # for a sentinel, nor can Queue.empty() finish before a feeder flushes.
            with self._ingress_lock:
                self._accepting_event.clear()
                takeover_write = None
                if self.takeovers:
                    try:
                        takeover_write = self.takeovers.finish(self.path)
                    except (RuntimeError, OSError, ValueError) as exc:
                        with self._lock:
                            self._last_error = (
                                self._last_error
                                or f"Failed to finish takeover times: {exc}"
                            )
                finishing = time.monotonic()
                self._finish_event.set()
            # A truncated multiprocessing pipe can block the writer inside recv,
            # before its own drain watchdog can run. Bound *idle* time, not file size.
            progress = (_counter_get(self._messages), time.monotonic())
            sealing_since = None
            while process.is_alive():
                if self._reusable or self._active_standby is not None:
                    if self._finished_event.wait(timeout=0.1):
                        break
                else:
                    process.join(timeout=0.1)
                written = _counter_get(self._messages)
                now = time.monotonic()
                if self._sealing.value:
                    # Slow storage can spend minutes writing indexes and flushing.
                    # Use a separate bounded deadline starting at this transition.
                    if sealing_since is None:
                        sealing_since = now
                    expired = now - sealing_since >= 300
                else:
                    if written != progress[0]:
                        progress = (written, now)
                    expired = now - progress[1] >= 30
                if expired and process.is_alive():
                    phase = "seal" if sealing_since is not None else "drain"
                    self._last_error = f"MCAP {phase} timed out; restart recorder before reuse"
                    self._writer_faulted = True
                    process.terminate()
                    process.join(timeout=2)
                    if process.is_alive():
                        process.kill()
                        process.join(timeout=2)
                    break
            joined = time.monotonic()
            if self._reusable and not process.is_alive():
                self._last_error = self._last_error or "MCAP slot exited before completing accepted data"
                self._writer_faulted = True
            if not self._reusable or not process.is_alive():
                with self._lock:
                    self._process = None
            if process.exitcode not in (None, 0):
                with self._lock:
                    self._last_error = self._last_error or f"MCAP writer exited with code {process.exitcode}"
            self.status()  # Drain writer errors before exporting a closed source.
            sealed = self._writer_progress[1] == self._writer_generation
            if self._active_standby is not None or self._reusable:
                sealed = sealed and self._finished_event.is_set()
            balanced = (_counter_get(self._messages) == _counter_get(self._accepted)
                        and _counter_get(self._queued_bytes) == 0)
            if not balanced:
                self._last_error = self._last_error or "Incomplete MCAP: accepted records or bytes do not balance"
            if not sealed:
                self._last_error = self._last_error or "MCAP writer exited before sealing this capture"
            if not sealed or not balanced or process.exitcode not in (None, 0) or self._writer_faulted:
                self._quarantine_writer()
            if self._active_standby is not None:
                self._return_standby(healthy=not self._last_error and process.is_alive())
            evidence = read_capture_metadata(self.path) if not self._last_error else {}
            with self._lock:
                self._capture_evidence = evidence
            if takeover_write is not None:
                try:
                    takeover_write.result()
                except OSError as exc:
                    with self._lock:
                        self._last_error = f"Failed to save takeover times: {exc}"
            with self._lock:
                last_error = self._last_error
            self._artifacts.close(self._capture_identity, last_error, capture_ended_at)
            self._capture_identity = None
            # The dataset page deliberately uses a compact listing so hundreds of
            # historical MCAP files do not get opened on every refresh. Cache the
            # one file that just closed, including its embedded robot metadata, so
            # the compact row is complete immediately and after a server restart.
            sealed_stat = None
            if self.path is not None and not last_error and self.path.is_file():
                try:
                    sealed_stat = self.path.stat()
                    # A bundle's temporary source never appears in the compact
                    # file catalog. Its sealed identity and audit are still required.
                    if self.save_format != "mcap_mp4":
                        cache_key = "file:" + str(self.path.resolve())
                        self._cached_inspection(
                            cache_key,
                            (sealed_stat.st_size, sealed_stat.st_mtime_ns),
                            lambda: _inspect_mcap_file(self.path),
                            self._inspection_cache_path(self.path),
                        )
                except OSError:
                    pass
            self._resume_background_exports()
            if start_export and self.save_format in ("lerobot", "both") and not last_error:
                self._start_lerobot_export()
            elif (
                start_export
                and self.task_managed
                and self.save_format == "mcap_mp4"
                and self.path is not None
                and not last_error
            ):
                self._mark_bundle_export_pending()
            if not last_error and self._capture_window.enabled():
                self.prewarm_writer()
            closed = _ClosedRecording(self.status(), sealed_stat)
            if self._seal_times is not None and window and not last_error:
                requested = window["stop_requested_monotonic_ns"] / 1e9
                sealing, sealed = self._seal_times
                if 0 < requested <= raw_closed <= finishing <= sealing <= sealed <= joined:
                    end = time.monotonic()
                    self._report_timing(
                        f"MCAP stop wait_ms={(raw_closed-requested)*1000:.1f} "
                        f"handoff_ms={(finishing-raw_closed)*1000:.1f} writer_ms={(sealing-finishing)*1000:.1f} "
                        f"seal_ms={(sealed-sealing)*1000:.1f} exit_ms={(joined-sealed)*1000:.1f} "
                        f"post_ms={(end-joined)*1000:.1f} total_ms={(end-requested)*1000:.1f}"
                    )
            return closed

    def close_writer(self):
        with self._lifecycle_lock:
            self.stop()
            self._discard_standby()
            with self._lock:
                process = self._process
            if self._reusable and process:
                self._writer_control.put(None, timeout=1.0)
                process.join(timeout=5.0)
                if process.is_alive():
                    raise TimeoutError("prepared MCAP writer did not exit")
                with self._lock:
                    self._process = None

    def writer_needs_stop(self) -> bool:
        """A dead active writer still owns a task until its stop is finalized."""
        process = self._process
        return self._accepting_event.is_set() and process is not None and not process.is_alive()

    def is_recording(self) -> bool:
        process = self._process
        return self._accepting_event.is_set() and (
            process is None or process.is_alive()
        )

    def records_topic(self, topic: str, msg_type: str) -> bool:
        """Whether the page-selected recording accepts this exact ROS channel."""
        return self._recording_topics is None or (topic, msg_type) in self._recording_topics

    def record(self, event: dict[str, Any]) -> bool:
        if not _matches_recording_topics(event, self._recording_topics):
            return False
        window = None
        if isinstance(event.get("_raw"), bytes) and event.get("topic") and event.get("msg_type"):
            window = self._capture_window
            if event.get("stamp_ns") is None and window.enabled():
                event = {**event, "stamp_ns": time.time_ns()}
        return enqueue_record(self.ipc_resources(), event, capture_window=window)

    def record_publication(self, event: dict[str, Any]) -> bool:
        """Admit only the capture worker's already-reserved action messages.

        Normal ingress may be closed during stop, but finish cannot be signaled
        until the publication generation drains. Selection and byte/count queue
        bounds remain identical to ordinary recording.
        """
        if (
            event.get("topic") != "/action/joint_states"
            or event.get("msg_type") != "sensor_msgs/msg/JointState"
            or not _matches_recording_topics(event, self._recording_topics)
            or self._process is None
            or not self._process.is_alive()
        ):
            return False
        return enqueue_record(
            self.ipc_resources(),
            event,
            allow_closed=True,
            finished=self._finish_event,
        )

    def status(self) -> dict[str, Any]:
        capture_status = (
            self.publication_capture.status()
            if self.publication_capture is not None
            else None
        )
        self._poll_export()
        while True:
            try:
                err = self._error_queue.get_nowait()
            except queue.Empty:
                break
            with self._lock:
                self._last_error = err
        with self._lock:
            process = self._process
            path = self.path
            last_error = self._last_error
            capture_evidence = self._capture_evidence
            export_state = self._export_state
            export_error = self._export_error
            lerobot_path = self._lerobot_path
            accepting = self._accepting_event.is_set() and process is not None
            active = accepting and process.is_alive()
            needs_stop = accepting and not active
            if needs_stop:
                last_error = last_error or "MCAP writer exited during recording; stop and restart recorder"
            return {
                "recording": active,
                "writer_faulted": self._writer_faulted or needs_stop,
                "writer_needs_stop": needs_stop,
                "capture_generation": self._capture_generation,
                "path": str(path) if path else "",
                "active_file": path.name if path and active else "",
                "corrections": self.corrections.status() if self.corrections else None,
                "messages": _counter_get(self._messages),
                "accepted": _counter_get(self._accepted),
                "queued_bytes": _counter_get(self._queued_bytes),
                "queue_byte_budget": self._byte_budget,
                "ingress_diagnostics": dict(
                    zip(
                        (
                            "queue_capacity_rejections",
                            "byte_budget_rejections",
                            "closed_rejections",
                            "finished_rejections",
                            "peak_queued_bytes",
                        ),
                        self._ingress_stats,
                    )
                ),
                "dropped": _counter_get(self._dropped) + (capture_status or {}).get("dropped", 0),
                "writer_pid": process.pid if process is not None else None,
                "writer_priority": "low",
                "upload_handoff_errors": dict(self._artifacts.recovery_errors),
                "format": self.save_format,
                "export_state": export_state,
                "export_progress": self.export_progress(),
                "export_error": export_error,
                "lerobot_path": lerobot_path,
                "publication_capture": capture_status,
                "capture_window": self._capture_window.snapshot(),
                "capture_audit": capture_evidence.get("capture_audit"),
                "storage": self.storage_status(),
                "source_error": last_error,
                "error": last_error or (capture_status or {}).get("error") or None,
            }

    def shutdown(self):
        with self._lifecycle_lock:
            self._prewarm_enabled = False
            self._discard_standby()
        if self.corrections:
            try:
                self.stop_corrections(force=True)
            except Exception:
                pass
        try:
            try:
                result = self.stop(start_export=False)
            except (RuntimeError, ValueError, OSError):
                result = self.status()
            if self.publication_capture is not None:
                try:
                    self.publication_capture.close()
                except Exception:
                    pass
            return result
        finally:
            self._resume_background_exports()
            with self._export_proc_lock:
                tracked = list(self._active_export_processes)
                if self._export_process is not None and self._export_process not in tracked:
                    tracked.append(self._export_process)
            for proc in tracked:
                try:
                    if proc.poll() is None:
                        self._signal_one_export_proc(proc, signal.SIGCONT)
                        self._signal_one_export_proc(proc, signal.SIGTERM)
                        try:
                            proc.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            self._signal_one_export_proc(proc, signal.SIGKILL)
                            proc.wait(timeout=2)
                except Exception:
                    pass
                finally:
                    self._unregister_export_subprocess(proc)
                self._export_process = None
            if self._export_log is not None:
                try:
                    self._export_log.close()
                except Exception:
                    pass
                self._export_log = None
            if self._inspection_process is not None:
                try:
                    self._inspection_process.terminate()
                    self._inspection_process.join(timeout=2)
                except Exception:
                    pass
                self._inspection_process = None
            self._artifacts.shutdown()
            if self.takeovers and not self._reusable:
                self.takeovers.shutdown()


__all__ = [
    "PUBLISHED_WIRE_METADATA",
    "RECORDING_METADATA_NAME",
    "TopicRecorder",
    "_PRIMITIVE_TYPES",
    "_StartupTopicAligner",
    "_apply_recording_cpu_affinity",
    "_counter_add",
    "_counter_get",
    "_counter_set",
    "_get_msg_def",
    "_index_mcap_files",
    "_inspect_mcap_file",
    "_inspection_cache_path",
    "_lower_recording_priority",
    "_matches_recording_topics",
    "_mcap_writer_process",
    "_metadata_fields",
    "_ordinary_capture",
    "_parse_cpu_list",
    "_resolve_recording_cpu_affinity",
    "_resolve_recording_nice",
    "_reusable_writer_process",
    "_write_inspection_cache",
    "enqueue_record",
    "enqueue_records_batch",
    "read_recording_metadata",
    "subprocess",
]
