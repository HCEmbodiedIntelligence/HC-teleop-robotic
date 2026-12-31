"""中间件组合根（MiddlewareRuntime）与 HTTP/WebSocket 应用装配入口（create_app）。"""
from __future__ import annotations

import asyncio
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import copy
import hashlib
import hmac
import json
import logging
import math
import os
from pathlib import Path
import secrets
import socket
import sys
import threading
import time
from typing import Any

from aiohttp import WSMsgType, web

from adapters.core.runtime_config import unified_profile
from .config import (
    ConfigError,
    ConfigStore,
    check_write_origin,
    effective_request_origin,
    is_loopback_remote,
    is_origin_allowed,
    isolated_control_process_enabled,
    resolve_safety_tuning_defaults,
    resolve_server_security,
    validate_config,
)
from .control.active_blockers import evaluate_active_blockers
from .control.intervention_api import register_intervention_routes
from .control.ros_bridge import RosBridge
from .control.safety_controller import SafetyController
from .control.system_metrics import SystemPerformanceSampler, summarize_runtime_performance
from .control.teleop_api import external_publish_rejection, register_teleop_routes
from .robot.hardware_manifest import infer_manifest_from_observations
from .diagnostic_logs import (
    DEFAULT_JOURNALD_IDENTIFIERS,
    DEFAULT_JOURNALD_UNITS,
    DiagnosticLogHandler,
    DiagnosticLogs,
    register_log_routes,
)
from .media.camera_api import build_camera_services, register_camera_routes
from .media.camera_process import CameraProcessService as CameraService
from .media.vr_gateway import VrGateway
from .media.vr_pose_handler import VrPoseHandler
from .media.ws_broadcaster import WebSocketBroadcaster
from .protocol import envelope
from .recording import recording_readiness
from .recording.public_servo import public_servo_topics
from .recording.recording_api import register_recording_routes
from .recording.recording_controller import (
    RecordingController,
    configure_publication_capture,
)
from .recording.replay_api import format_replay_state_payload, register_replay_routes
from .recording.ros_recording_executor import (
    RosRecordingExecutor,
    recording_subscriptions,
)
from .recording.takeover_log import TakeoverLog
from .recording.topic_player import TopicPlayer
from .recording.topic_recorder import TopicRecorder
from .robot.profile_api import register_profile_routes
from .robot.profile_metadata import load_session_profile_metadata
from .robot.robot_api import RobotApiProfile, selected_profile, selected_profile_root
from .robot.robot_profiles import RobotProfileManager
from .robot.simulation import SimulationService, register_simulation_routes
from .runtime_mode import configure_environment
from .control.startup_readiness import StartupReadiness
from .uploads.platform_api import register_platform_routes
from .uploads.storage.keys import AUTH_TOKEN_PROVIDER_KEY, SECURITY_CONFIG_KEY
from .uploads.upload_integration import (
    register_runtime_upload_routes,
    start_runtime_uploads,
    upload_failure as _upload_failure,
    upload_failure_status as _upload_failure_status,
)


def control_bridge_class(_ros_config: dict[str, Any] | None = None):
    from .control.control_process import IsolatedRosBridge

    return IsolatedRosBridge


def local_ip() -> str:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("8.8.8.8", 80))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


class _TaskReentrantAsyncLock:
    """asyncio.Lock that allows re-entry by the same asyncio.Task without deadlocking."""

    def __init__(self) -> None:
        self._lock = asyncio.Lock()
        self._owner: asyncio.Task[Any] | None = None
        self._depth = 0

    def locked(self) -> bool:
        return self._lock.locked()

    async def acquire(self) -> bool:
        cur = asyncio.current_task()
        if cur is not None and self._owner is cur:
            self._depth += 1
            return True
        await self._lock.acquire()
        self._owner = cur
        self._depth = 1
        return True

    def release(self) -> None:
        if self._depth > 1:
            self._depth -= 1
            return
        self._depth = 0
        self._owner = None
        self._lock.release()

    async def __aenter__(self) -> "_TaskReentrantAsyncLock":
        await self.acquire()
        return self

    async def __aexit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.release()


class MiddlewareRuntime:
    """中间件运行时组合根：负责子系统生命周期编排，并将具体逻辑委托给各领域协作者。"""

    def __init__(self, config: dict[str, Any], config_dir: Path):
        self.config = copy.deepcopy(config)
        self._configured_domain = config.get("ros", {}).get("domain_id", 14)
        self.config_dir = config_dir
        self.ros: RosBridge | None = None
        self.recording_ros: RosRecordingExecutor | None = None
        self.vr: VrGateway | None = None
        self.camera: CameraService | None = None
        self.cameras: dict[str, CameraService] = {}
        self._cameras_by_topic: dict[str, list[CameraService]] = {}
        self.recorder: TopicRecorder | None = None
        self.platform = None
        self._record_commands = None
        self._record_command_slots = threading.BoundedSemaphore(8)
        self._control_commands = None
        self._control_command_slots = threading.BoundedSemaphore(4)
        self._stopping = False
        self.uploads = None
        self.storage_uploads = None
        self.upload_error = None
        self.player: TopicPlayer | None = None
        self.loop: asyncio.AbstractEventLoop | None = None
        self.broadcaster = WebSocketBroadcaster(
            send_event=lambda event: self._broadcast(event)
        )
        self.websockets: set[web.WebSocketResponse] = self.broadcaster.clients
        self._broadcast_pending: dict[str, dict[str, Any]] = self.broadcaster.pending
        self.events: deque[dict[str, Any]] = deque(maxlen=300)
        self.started_at = time.time()
        self._restart_lock = _TaskReentrantAsyncLock()
        self._intervention_lifecycle_lock = asyncio.Lock()
        self._safety_sync_task = None
        self.startup_readiness = None
        self._readiness_task = None
        self._safety_reason = ""
        self._safety_event_lock = threading.RLock()
        self._safety_event_generation = 0
        self._vr_release_receipt = None
        self.session_profile_metadata: dict[str, str] = {}
        self.control_runtime = None
        self._control_watch_task = None
        self._storage_watch_task = None
        self._last_storage_alert_level = "ok"
        self._last_storage_alert_mono = 0.0
        self._manifest_yaml_cache: tuple[Any, list[str], list[str], list[str], list[str]] | None = None
        self._diag_summary_cache: tuple[tuple[int, int], list[dict[str, Any]]] | None = None
        self._last_status_snapshot: tuple[float, dict[str, Any]] | None = None
        self._perf_sampler = SystemPerformanceSampler()

        # 领域协作者（组合替代上帝类）
        self.vr_pose_handler = VrPoseHandler(self)
        self.recording_controller = RecordingController(self)
        self.safety_controller = SafetyController(self)

    def _load_session_profile_metadata(self) -> dict[str, str]:
        return load_session_profile_metadata(self.config, self.config_dir)

    async def _init_recorder_and_uploads(self) -> TopicRecorder:
        base_recorder = TopicRecorder(
            self.config["ros"]["recording"],
            self.config_dir,
            topics=recording_subscriptions(self.config["ros"]),
        )
        self.recorder = base_recorder
        try:
            from .uploads.platform_connection import PlatformConnection
            from .uploads.task_recording import TaskRecorder

            self.platform = PlatformConnection(
                self.config, self.config_dir, base_recorder.directory
            )
            self.recorder = TaskRecorder(base_recorder, self.platform)
            self.platform.activity_provider = (
                lambda: "COLLECTING"
                if self.recorder.is_recording()
                else (
                    "UPLOADING"
                    if any(
                        job["state"] == "uploading"
                        for job in self.platform.upload.jobs()
                    )
                    else "IDLE"
                )
            )
            self.platform.start()
            self.uploads = self.platform.upload
        except ImportError as exc:
            logging.getLogger(__name__).warning(
                "Platform connection component could not load: %s",
                exc.name or type(exc).__name__,
            )
            self.platform = None
            await self._start_uploads()
            self.recorder.binding_snapshot = None
        self._init_storage_uploads(base_recorder)
        if self.platform is not None and self.storage_uploads is not None:
            self.recorder.on_recording_ready = self.storage_uploads.enqueue_if_auto
        return base_recorder

    def _init_storage_uploads(self, base_recorder: TopicRecorder) -> None:
        if not resolve_server_security(self.config)["enable_generic_storage"]:
            self.storage_uploads = None
            return
        try:
            from .host_state import resolve_runtime_path
            from .uploads.storage.manager import GenericUploadManager

            upload_cfg = self.config.get("uploads") or {}
            queue_dir = resolve_runtime_path(
                upload_cfg.get("queue_directory", "../runtime/upload_queue"),
                self.config_dir,
            )
            storage_dir = queue_dir / "storage"
            manager = GenericUploadManager(
                storage_dir,
                base_recorder.directory,
            )
            manager.start()
            self.storage_uploads = manager
        except Exception as exc:
            self.storage_uploads = None
            logging.getLogger(__name__).warning(
                "Generic storage upload manager could not start: %s", exc
            )

    def _configure_profile_on_ros_config(self) -> None:
        profile_dir = (
            selected_profile(self.config, self.config_dir)
            if os.environ.get("HC_ROBOT_NAME")
            or self.config.get("robot_profiles", {}).get("active")
            else None
        )
        self.config["ros"].pop("robot_api_profile", None)
        self.config["ros"].pop("legacy_control_profile", None)
        self.config["ros"].pop("servo_j_profile", None)
        self.config["ros"].pop("active_profile_dir", None)
        self.config["ros"].pop("grip_targets", None)
        self.config["ros"].pop("grip_states", None)
        if profile_dir is not None and unified_profile(profile_dir):
            RobotApiProfile(profile_dir)
            self.config["ros"]["robot_api_profile"] = str(profile_dir)
        elif profile_dir is not None:
            self.config["ros"]["active_profile_dir"] = str(profile_dir)
            if (profile_dir / "robot_api.yaml").is_file():
                self.config["ros"]["servo_j_profile"] = str(profile_dir)
                self.config["ros"]["legacy_control_profile"] = str(profile_dir)
            elif self.config["ros"].get("intervention", {}).get("legacy_topics", False):
                self.config["ros"]["legacy_control_profile"] = str(profile_dir)

        info = json.loads(self.session_profile_metadata.get('robot_api_info') or '{}')
        self.config['ros']['public_servo_recording_topics'] = public_servo_topics(info)
        if state_topic := info.get('endpoints', {}).get('grip_states'):
            self.config['ros']['grip_states'] = state_topic
        if grip_topic := info.get('endpoints', {}).get('grip_targets'):
            self.config['ros']['grip_targets'] = grip_topic

    def _wire_ros_and_recorder(self, base_recorder: TopicRecorder) -> None:
        dataset_config = self.config["ros"].get("dataset_topics", {})
        if dataset_config.get("enabled", False):
            from .media.camera_metadata import load_camera_metadata
            from .recording.dataset_topics import (
                load_arm_kinematics_config,
                load_joint_groups,
            )
            from .recording.x1_recording import is_x1

            dataset_config["x1_recording_fk"] = is_x1(self.config["ros"])
            dataset_config["joint_groups"] = load_joint_groups(
                self.config, self.config_dir
            )
            dataset_config["arm_kinematics"] = load_arm_kinematics_config(
                self.config, self.config_dir
            )
            dataset_config["camera_metadata"] = load_camera_metadata(
                self.config, self.config_dir
            )
        self.config["ros"]["stop_topic"] = str(
            self.config.get("safety", {}).get("stop_topic", "/control/emergency_stop")
        )
        control_enabled = self.control_runtime is not None and self.control_runtime.enabled
        stop_on_startup = bool(self.config.get("safety", {}).get("stop_on_startup", True))
        self.config["ros"]["_initial_safety_latched"] = bool(
            self._safety_reason or control_enabled or stop_on_startup or self.startup_readiness
        )
        self.config["ros"]["_startup_feedback_guard"] = self.startup_readiness is not None
        self.config["ros"]["_startup_stable_sec"] = (
            self.startup_readiness.stable_sec if self.startup_readiness else 0
        )
        self.config["ros"]["_required_sensor_topics"] = (
            self.startup_readiness.topics if self.startup_readiness else ()
        )
        self.ros = control_bridge_class(self.config["ros"])(
            self.config["ros"],
            self.emit,
            on_frame=self._handle_camera_ros_message,
            camera_topics=list(self._cameras_by_topic),
        )
        self.ros._diagnostics_status_provider = self.diagnostics_status
        self.ros._has_ws_clients = lambda: bool(getattr(self.broadcaster, "clients", False))
        _wired_bridge = self.ros
        _wired_bridge._external_estop_hook = (
            lambda reason, _b=_wired_bridge: self._on_safety_event(reason, force=True)
            if self.ros is _b and not self._stopping
            else None
        )
        self.recorder.configure_corrections(self.config["ros"])
        base_recorder.takeovers = TakeoverLog(self.ros.ownership.ros_clock)
        self.ros.ownership.manual_changed = base_recorder.takeovers.manual_changed
        self.ros.ownership.dagger_changed = base_recorder.takeovers.dagger_changed
        self.ros.ownership.open_segment = self.recorder.correction_open
        self.ros.ownership.close_segment = self.recorder.correction_close

        def capture_ready() -> bool:
            capture = self.recorder.corrections
            return bool(capture and capture.status()["ready"])

        self.ros.ownership.capture_ready = capture_ready
        self.ros._action_sink = self.recorder.correction_action
        self._configure_publication_capture(base_recorder)
        self.recording_ros = RosRecordingExecutor(self.config["ros"], self.recorder)
        self.recorder.prepare_recording = self.recording_ros.prepare_recording
        if self.platform is not None:
            self.recorder.capture_health = self.recording_ros.get_topic_health

    async def start(self) -> None:
        self._stopping = False
        self.started_at = time.time()
        self.loop = asyncio.get_running_loop()
        configured_domain_id = int(self.config.get("ros", {}).get("domain_id", 14))
        domain_id = configure_environment(configured_domain_id)
        self.startup_readiness = StartupReadiness.from_environment()
        # 所有 ROS 上下文（VR、安全、录制、相机）统一使用当前运行时域 ID。
        self.config.setdefault("ros", {})["domain_id"] = domain_id
        try:
            import rclpy

            if not rclpy.ok():
                rclpy.init(args=[], domain_id=domain_id)
        except Exception:
            pass

        self._record_commands = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="recording-command"
        )
        self._control_commands = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="control-command"
        )
        from .recording.sensor_sources import configure_sources
        sensor_metadata = await asyncio.to_thread(configure_sources, self.config, self.config_dir)
        self.session_profile_metadata = self._load_session_profile_metadata()
        self.session_profile_metadata.update(sensor_metadata)
        self._configure_profile_on_ros_config()
        base_recorder = await self._init_recorder_and_uploads()
        self.player = TopicPlayer(
            self.recorder.directory,
            lambda: self.ros,
            self._on_replay_state,
            lambda: self.session_profile_metadata.get("profile_id", ""),
            lambda: self.session_profile_metadata,
        )
        self.cameras, self._cameras_by_topic, self.camera = build_camera_services(
            self.config.get("camera", {}), domain_id=domain_id
        )
        self._wire_ros_and_recorder(base_recorder)
        self.vr = VrGateway(
            self.config["vr"],
            self._on_pose,
            self.emit,
            self._on_vr_timeout,
            on_hand=self._on_hand,
        )
        self.vr.on_native_owner = lambda: SafetyController.revoke_operator_button(self, local_owner=True)
        self.vr.on_owner_release = lambda: SafetyController.pause_on_vr_release(self)
        await asyncio.to_thread(self.ros.start)
        await asyncio.to_thread(self.recording_ros.start)
        await asyncio.to_thread(base_recorder.prewarm_writer, self._log)
        await asyncio.to_thread(self.vr.start)
        for camera in self.cameras.values():
            await asyncio.to_thread(camera.start)
        self._log("info", "runtime started")
        control_enabled = self.control_runtime is not None and self.control_runtime.enabled
        if control_enabled:
            self._on_safety_event(
                "loading control configuration; explicit resume required", force=True
            )
        elif self._safety_reason:
            self._on_safety_event(self._safety_reason, force=True)
        elif self.startup_readiness or self.config["safety"].get("stop_on_startup", True):
            self._on_safety_event("middleware startup", force=True)
        if self.startup_readiness:
            self._readiness_task = asyncio.create_task(self.startup_readiness.watch(self))
        self._safety_sync_task = asyncio.create_task(self._sync_safety_state())
        self._storage_watch_task = asyncio.create_task(self._watch_storage())
        if control_enabled:
            await self.control_runtime.start(self.config)
            if self.control_runtime.status()["state"] != "running":
                self._on_safety_event(self.control_runtime.error, force=True)
            else:
                self._control_watch_task = asyncio.create_task(self._watch_control())

    def _storage_monitor(self):
        recorder = self.recorder
        if recorder is not None:
            monitor = getattr(recorder, "storage_monitor", None)
            if monitor is not None:
                return monitor
        from .host_state import REPO_ROOT, resolve_runtime_path, resolve_runtime_root
        from .storage_guard import StorageMonitor, StoragePolicy

        rec_cfg = self.config.get("ros", {}).get("recording", {})
        rec_dir = resolve_runtime_path(
            rec_cfg.get("directory", "runtime/topic_recordings"),
            self.config_dir,
        )
        cfg_dir_resolved = Path(self.config_dir).resolve()
        if os.environ.get("HC_TELEOP_RUNTIME_DIR", "").strip() or cfg_dir_resolved.is_relative_to(REPO_ROOT):
            rt_root = resolve_runtime_root()
        else:
            rt_root = rec_dir.parent
        return StorageMonitor(
            rec_dir,
            rt_root,
            StoragePolicy.from_sources(rec_cfg.get("storage")),
        )

    def storage_status(self, *, force: bool = False) -> dict[str, Any]:
        return self._storage_monitor().status(force=force)

    def reclaim_storage(
        self,
        *,
        aggressive: bool = False,
        manual: bool = False,
        reason: str = "manual",
    ) -> dict[str, Any]:
        result = self._storage_monitor().reclaim(
            aggressive=aggressive,
            manual=manual,
            reason=reason,
        )
        freed = int(result.get("freed_bytes") or 0)
        if freed > 0:
            msg = (
                f"[storage] reclaimed {result.get('freed_human', '0 B')} "
                f"(reason={reason}, bundle_sources={result.get('bundle_sources', {}).get('reclaimed_count', 0)}, "
                f"teleop_logs={result.get('teleop_logs', {}).get('removed_count', 0)})"
            )
            if manual or aggressive:
                self._log("info", msg)
            else:
                logging.getLogger(__name__).info("%s", msg)
        return result

    async def _watch_storage(self) -> None:
        """Periodically monitor disk watermarks, enforce mid-recording stop, and reclaim space."""
        monitor = self._storage_monitor()
        policy = monitor.policy
        last_sweep_mono = 0.0
        # Perform one gentle startup sweep (verified bundle sources & expired teleop_logs).
        try:
            await asyncio.to_thread(
                self.reclaim_storage,
                aggressive=False,
                manual=False,
                reason="startup",
            )
            last_sweep_mono = time.monotonic()
        except Exception as exc:
            self._log("warning", f"[storage] startup cleanup failed: {exc}")

        while not self._stopping:
            await asyncio.sleep(policy.check_interval_sec)
            if self._stopping:
                break
            try:
                snap = await asyncio.to_thread(self.storage_status, force=True)
            except Exception:
                continue
            now_mono = time.monotonic()
            level = str(snap.get("level") or "ok")
            if level in {"warning", "critical", "emergency"}:
                should_alert = (
                    level != self._last_storage_alert_level
                    or (now_mono - self._last_storage_alert_mono) >= 60.0
                )
                if should_alert:
                    self._last_storage_alert_level = level
                    self._last_storage_alert_mono = now_mono
                    log_level = "error" if level in {"critical", "emergency"} else "warning"
                    self._log(log_level, f"[storage] {snap.get('reason') or level}")
                    self.emit(
                        envelope("storage_alert", "middleware", snap),
                        ["websocket", "udp"],
                    )
                if (now_mono - last_sweep_mono) >= 30.0:
                    last_sweep_mono = now_mono
                    try:
                        reclaim_res = await asyncio.to_thread(
                            self.reclaim_storage,
                            aggressive=True,
                            manual=False,
                            reason=f"low_disk_{level}",
                        )
                        snap = reclaim_res.get("storage") or snap
                    except Exception as exc:
                        self._log("warning", f"[storage] low-disk reclaim failed: {exc}")
                if (
                    snap.get("should_stop_recording")
                    and self.recorder is not None
                    and self.recorder.is_recording()
                ):
                    self._dispatch_recording(
                        lambda s=dict(snap): self.recording_controller.emergency_stop_for_disk(s)
                    )
            else:
                if self._last_storage_alert_level != "ok":
                    self._last_storage_alert_level = "ok"
                    self._log(
                        "info",
                        f"[storage] 磁盘可用空间已恢复正常 ({snap.get('disk', {}).get('free_gb', 0):.2f} GB)",
                    )
                if (now_mono - last_sweep_mono) >= policy.sweep_interval_sec:
                    last_sweep_mono = now_mono
                    try:
                        await asyncio.to_thread(
                            self.reclaim_storage,
                            aggressive=False,
                            manual=False,
                            reason="scheduled",
                        )
                    except Exception as exc:
                        self._log("warning", f"[storage] periodic cleanup failed: {exc}")

    async def _watch_control(self) -> None:
        process = self.control_runtime.process
        await process.wait()
        self.control_runtime.status()
        self._on_safety_event(
            "control process exited; see control runtime status", force=True
        )

    async def _start_uploads(self) -> None:
        await start_runtime_uploads(self)

    async def stop(self) -> None:
        self._stopping = True
        stopped_with_safety_event = False
        # 在排空排队授权前立即撤销输出，隔离核心栅栏也会拒绝头显已提交的恢复请求。
        if self.ros is not None and getattr(self.ros, "isolated_control_process", False) is True:
            self._on_safety_event(
                "middleware stopping; explicit resume required", force=True
            )
            stopped_with_safety_event = True
        elif self.ros is not None and getattr(self.ros, "ownership", None) and self.ros.ownership.active:
            self.ros.ownership.disable()
        # 持有生命周期锁等待在途的介入采集准备/清理完成；急停本身绝不竞争此锁。
        async with self._intervention_lifecycle_lock:
            await self._stop_after_intervention(already_stopped=stopped_with_safety_event)

    async def _stop_after_intervention(self, *, already_stopped: bool = False) -> None:
        if getattr(self, "_readiness_task", None) is not None:
            self._readiness_task.cancel()
            await asyncio.gather(self._readiness_task, return_exceptions=True)
            self._readiness_task = None
        if self.control_runtime is not None and self.control_runtime.enabled:
            if not already_stopped:
                self._on_safety_event(
                    "control configuration reload; explicit resume required", force=True
                )
            if self._control_watch_task is not None:
                self._control_watch_task.cancel()
                await asyncio.gather(self._control_watch_task, return_exceptions=True)
                self._control_watch_task = None
            await self.control_runtime.stop()
        await self.broadcaster.stop()
        if self.ros is not None and getattr(self.ros, "ownership", None) and self.ros.ownership.active:
            if getattr(self.ros, "isolated_control_process", False) is True:
                try:
                    await asyncio.to_thread(self.ros.ownership.disable)
                except RuntimeError as exc:
                    self._log("warning", str(exc))
            else:
                self.ros.ownership.disable()
        if self._safety_sync_task is not None:
            self._safety_sync_task.cancel()
            try:
                await self._safety_sync_task
            except asyncio.CancelledError:
                pass
            self._safety_sync_task = None
        storage_watch_task = getattr(self, "_storage_watch_task", None)
        if storage_watch_task is not None:
            storage_watch_task.cancel()
            try:
                await storage_watch_task
            except asyncio.CancelledError:
                pass
            self._storage_watch_task = None
        if self.player is not None:
            try:
                await asyncio.to_thread(self.player.stop, False)
            except Exception as exc:
                self._log("warning", f"replay stop during shutdown: {exc}")
        if self.vr is not None:
            await asyncio.to_thread(self.vr.stop)
        if self._control_commands is not None:
            await asyncio.to_thread(
                self._control_commands.shutdown, wait=True, cancel_futures=True
            )
            self._control_commands = None
        for camera in self.cameras.values():
            await camera.stop()
        self.cameras.clear()
        self._cameras_by_topic.clear()
        self.camera = None
        # 在关闭 ROS 录制读取器与控制核心之前，先排空所有排队的 VR 录制启停命令。
        if self._record_commands is not None:
            await asyncio.to_thread(self._record_commands.shutdown, wait=True)
            self._record_commands = None
        if (
            self.recorder is not None
            and self.ros is not None
            and getattr(self.ros, "isolated_control_process", False) is True
        ):
            def _stop_recorder_for_shutdown() -> None:
                try:
                    self.recorder.stop(start_export=False)
                except TypeError:
                    self.recorder.stop()

            try:
                await asyncio.to_thread(_stop_recorder_for_shutdown)
            except (RuntimeError, ValueError, OSError) as exc:
                self._log("warning", f"recording stop during shutdown: {exc}")
        if self.recording_ros is not None:
            await asyncio.to_thread(self.recording_ros.stop)
        if self.ros is not None:
            await asyncio.to_thread(self.ros.stop)
        if self.recorder is not None:
            try:
                await asyncio.to_thread(self.recorder.shutdown)
            except Exception as exc:
                self._log("warning", f"recorder shutdown error: {exc}")
        if self.storage_uploads is not None:
            await asyncio.to_thread(self.storage_uploads.stop)
            self.storage_uploads = None
        if self.platform is not None:
            await asyncio.to_thread(self.platform.stop)
        elif self.uploads is not None:
            await asyncio.to_thread(getattr(self.uploads, "close", self.uploads.stop))
        self.uploads = None
        try:
            import rclpy

            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        self._log("info", "runtime stopped")

    def _handle_camera_ros_message(self, topic: str, message: Any) -> None:
        for camera in self._cameras_by_topic.get(topic, []):
            camera.handle_ros_message(topic, message)

    async def restart(self, config: dict[str, Any]) -> None:
        async with self._restart_lock:
            await self.stop()
            self._diag_summary_cache = None
            self._last_status_snapshot = None
            diagnostics = getattr(self, "diagnostics", None)
            if callable(getattr(diagnostics, "mark_runtime_restart", None)):
                diagnostics.mark_runtime_restart()
            # A recovery or unrelated web save must keep the effective site
            # domain, even when the host YAML still contains a factory default.
            incoming_domain = config["ros"]["domain_id"]
            if self.control_runtime is not None and self.control_runtime.enabled:
                changed = incoming_domain != self._configured_domain
                domain = incoming_domain if changed else self.config["ros"]["domain_id"]
                os.environ["ROS_DOMAIN_ID"] = os.environ.get("HC_ROS_DOMAIN_ID") or str(domain)
            self._configured_domain = incoming_domain
            self.config = copy.deepcopy(config)
            await self.start()

    def _configure_publication_capture(self, recorder: Any) -> None:
        configure_publication_capture(self, recorder)

    def emit(self, event: dict[str, Any], outputs: list[str]) -> None:
        self.events.append(event)
        diagnostics = getattr(self, "diagnostics", None)
        if diagnostics is not None:
            diagnostics.emit(event)
        if "record" in outputs and self.recorder is not None:
            self.recorder.record(event)
        if "udp" in outputs and self.vr is not None:
            self.vr.send_event(event)
        if "websocket" in outputs and self.loop is not None:
            # Skip cross-thread asyncio wakeups for high-rate streaming frames when no browser is connected.
            broadcaster = getattr(self, "broadcaster", None)
            has_clients = bool(getattr(broadcaster, "clients", True))
            if has_clients or event.get("kind") not in ("ros_message", "vr_pose"):
                self.loop.call_soon_threadsafe(self._schedule_broadcast, event)

    def _schedule_broadcast(self, event: dict[str, Any]) -> None:
        self.broadcaster.schedule(event)

    async def _broadcast(self, event: dict[str, Any]) -> None:
        await self.broadcaster.broadcast(event)

    def _on_pose(
        self, packet: Any, pose_dict: dict[str, Any] | None = None
    ) -> None:
        self.vr_pose_handler.handle(packet, pose_dict)

    def _on_hand(self, hand_snapshot: dict[str, Any]) -> None:
        self.vr_pose_handler.handle_hand(hand_snapshot)

    def _dispatch_recording(self, operation: Any) -> None:
        self.recording_controller.dispatch(operation)

    def _dispatch_safety_resume(self, reason: str, *, origin: str = "dashboard") -> None:
        SafetyController.dispatch_resume(self, reason, origin=origin)

    def _handle_vr_record_start(self) -> None:
        self.recording_controller.vr_start()

    def _handle_vr_record_stop(self) -> None:
        self.recording_controller.vr_stop()

    def _handle_vr_record_mark(self) -> None:
        self.recording_controller.vr_mark()

    def _send_safety_snapshot(self) -> None:
        SafetyController.send_snapshot(self)

    async def _sync_safety_state(self) -> None:
        await SafetyController.sync_loop(self)

    def _on_vr_timeout(self, reason: str) -> None:
        SafetyController.handle_vr_timeout(self, reason)

    def _on_safety_event(
        self,
        reason: str,
        *,
        force: bool = False,
        cause_event_id: str | None = None,
    ) -> None:
        SafetyController.trigger_stop(
            self, reason, force=force, cause_event_id=cause_event_id
        )

    def _on_safety_resume(
        self,
        reason: str,
        *,
        expected_fence: Any = None,
        expected_safety_generation: int | None = None,
        origin: str = "dashboard",
    ) -> bool:
        return SafetyController.resume(
            self,
            reason,
            expected_fence=expected_fence,
            expected_safety_generation=expected_safety_generation,
            origin=origin,
        )

    def _on_replay_state(self, event_type: str, status: dict[str, Any]) -> None:
        self.emit(
            envelope(
                event_type, "middleware", format_replay_state_payload(event_type, status)
            ),
            ["websocket", "udp"],
        )

    def _log(self, level: str, message: str) -> None:
        self.emit(
            envelope("log", "middleware", {"level": level, "message": message}),
            ["websocket"],
        )

    def topic_health(self) -> dict[str, Any]:
        recording_health = (
            self.recording_ros.get_topic_health()
            if self.recording_ros is not None
            else {}
        )
        bridge_health = self.ros.get_topic_health() if self.ros is not None else {}
        # 独立原始订阅器直接统计话题到达率，避免受控制、WS 序列化或相机回调干扰。
        return {**bridge_health, **recording_health}

    def _build_hardware_manifest(self) -> dict[str, Any]:
        profile_meta = self.session_profile_metadata or {}
        active_id = str(profile_meta.get("profile_id") or self.config.get("robot_profiles", {}).get("active") or "")
        exp_arms: list[str] = []
        exp_waist: list[str] = []
        pub_arms: list[str] = []
        pub_waist: list[str] = []
        try:
            pdir = selected_profile(self.config, self.config_dir)
            teleop_path = pdir / "arm_teleop.yaml"
            api_path = pdir / "robot_api.yaml"
            if teleop_path.is_file():
                stat = teleop_path.stat()
                api_sig = None
                if api_path.is_file():
                    api_stat = api_path.stat()
                    api_sig = (str(api_path), api_stat.st_mtime_ns, api_stat.st_size)
                cache_key = (str(teleop_path), stat.st_mtime_ns, stat.st_size, api_sig)
                cached = self._manifest_yaml_cache
                if cached is not None and cached[0] == cache_key:
                    exp_arms, exp_waist, pub_arms, pub_waist = (
                        list(cached[1]),
                        list(cached[2]),
                        list(cached[3]),
                        list(cached[4]),
                    )
                else:
                    import yaml

                    try:
                        loaded = yaml.safe_load(teleop_path.read_text(encoding="utf-8")) or {}
                    except yaml.YAMLError:
                        loaded = {}
                    teleop = loaded if isinstance(loaded, dict) else {}
                    arms_cfg = teleop.get("arms") if isinstance(teleop.get("arms"), dict) else {}
                    side_arm_counts: dict[str, int] = {}
                    for side in ("right", "left"):
                        side_cfg = arms_cfg.get(side) if isinstance(arms_cfg.get(side), dict) else {}
                        side_joints = list(side_cfg.get("joint_names") or ())
                        exp_arms.extend(side_joints)
                        side_arm_counts[side] = len(side_joints)
                    body_cfg = teleop.get("body") if isinstance(teleop.get("body"), dict) else {}
                    exp_waist.extend(body_cfg.get("waist_joint_names") or ())
                    if api_sig is not None:
                        try:
                            api_loaded = yaml.safe_load(api_path.read_text(encoding="utf-8")) or {}
                        except yaml.YAMLError:
                            api_loaded = {}
                        api_groups = api_loaded.get("groups") if isinstance(api_loaded, dict) else None
                        if isinstance(api_groups, dict):
                            for side in ("right", "left"):
                                gspec = api_groups.get(f"{side}_arm")
                                if isinstance(gspec, dict) and side_arm_counts.get(side, 0) > 0:
                                    prefix = str(gspec.get("public_name_prefix") or f"{side}_joint_")
                                    pub_arms.extend(
                                        f"{prefix}{idx}" for idx in range(1, side_arm_counts[side] + 1)
                                    )
                            wspec = api_groups.get("waist")
                            if isinstance(wspec, dict) and exp_waist:
                                wprefix = str(wspec.get("public_name_prefix") or "waist_joint_")
                                pub_waist.extend(
                                    f"{wprefix}{idx}" for idx in range(1, len(exp_waist) + 1)
                                )
                    self._manifest_yaml_cache = (
                        cache_key,
                        list(exp_arms),
                        list(exp_waist),
                        list(pub_arms),
                        list(pub_waist),
                    )
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        ros = self.ros
        now_mono = time.monotonic()
        obs_names = list(getattr(ros, "_latest_observed_joint_names", ()) or ()) if ros else []
        obs_mono = getattr(ros, "_latest_observed_joints_mono", None) if ros else None
        obs_age_s = (
            max(0.0, now_mono - float(obs_mono))
            if isinstance(obs_mono, (int, float))
            else None
        )
        drag = getattr(ros, "_latest_drag_status", None) if ros else None
        drag_mono = getattr(ros, "_latest_drag_status_mono", None) if ros else None
        drag_age_s = (
            max(0.0, now_mono - float(drag_mono))
            if isinstance(drag_mono, (int, float))
            else None
        )
        caps = getattr(ros, "_latest_teleop_capabilities", None) if ros else None
        caps_mono = getattr(ros, "_latest_teleop_capabilities_mono", None) if ros else None
        caps_age_s = (
            max(0.0, now_mono - float(caps_mono))
            if isinstance(caps_mono, (int, float))
            else None
        )
        domain_id = self.config.get("ros", {}).get("domain_id")
        return infer_manifest_from_observations(
            active_profile_id=active_id,
            expected_arm_joints=exp_arms,
            expected_waist_joints=exp_waist,
            expected_public_arm_joints=pub_arms,
            expected_public_waist_joints=pub_waist,
            observed_joint_names=obs_names,
            observed_joint_age_s=obs_age_s,
            drag_status=drag,
            drag_status_age_s=drag_age_s,
            teleop_capabilities=caps,
            teleop_capabilities_age_s=caps_age_s,
            ros_domain_id=int(domain_id) if isinstance(domain_id, int) else None,
        )

    def recording_input_status(self) -> dict[str, Any]:
        """Sample live recording gates without polling dashboard-only services."""
        recording_executor_status = (
            self.recording_ros.status()
            if self.recording_ros
            else {"state": "stopped", "topic_health": {}}
        )
        # Ensure safety_generation, safety_reason, and ros.command_mux.output_enabled
        # come from a consistent generation (no torn pre-resume output_enabled tagged
        # with post-resume safety_generation).
        safety_lock = getattr(self, "_safety_event_lock", None)
        ros_status: dict[str, Any] = {"state": "stopped"}
        safety_reason = self._safety_reason
        safety_generation = int(getattr(self, "_safety_event_generation", 0))
        for _attempt in range(3):
            if safety_lock is not None:
                with safety_lock:
                    gen_before = int(getattr(self, "_safety_event_generation", 0))
            else:
                gen_before = int(getattr(self, "_safety_event_generation", 0))
            ros_status = self.ros.status() if self.ros else {"state": "stopped"}
            if safety_lock is not None:
                with safety_lock:
                    safety_reason = self._safety_reason
                    safety_generation = int(getattr(self, "_safety_event_generation", 0))
            else:
                safety_reason = self._safety_reason
                safety_generation = int(getattr(self, "_safety_event_generation", 0))
            if safety_generation == gen_before:
                break
        ros_status["topic_health"] = {
            **ros_status.get("topic_health", {}),
            **recording_executor_status.get("topic_health", {}),
        }
        return {
            "startup_readiness": self.startup_readiness.status(ros_status) if self.startup_readiness else None,
            "safety_stop_active": bool(safety_reason),
            "safety_reason": safety_reason,
            "safety_generation": safety_generation,
            "ros": ros_status,
            "recording_executor": recording_executor_status,
            "replay": self.player.status() if self.player else {"state": "idle", "is_active": False},
        }

    def status(self) -> dict[str, Any]:
        inputs = MiddlewareRuntime.recording_input_status(self)
        ros_status = inputs["ros"]
        camera_streams = [camera.status() for camera in self.cameras.values()]
        camera_enabled = bool(self.config.get("camera", {}).get("enabled", False))
        camera_status = (
            dict(camera_streams[0])
            if camera_streams
            else {"state": "disabled" if not camera_enabled else "stopped"}
        )
        camera_status["enabled"] = camera_enabled and bool(camera_streams)
        camera_status["streams"] = camera_streams
        manifest = self._build_hardware_manifest()
        diagnostics = getattr(self, "diagnostics", None)
        diag_summary = None
        if diagnostics is not None:
            try:
                now_bucket = int(time.time() // 5)
                diag_version = getattr(diagnostics, "_version", None)
                cache_key = (diag_version, now_bucket) if diag_version is not None else None
                cached_summary = self._diag_summary_cache
                if cache_key is not None and cached_summary is not None and cached_summary[0] == cache_key:
                    diag_summary = cached_summary[1]
                else:
                    with diagnostics._lock:
                        merged = {e["id"]: e for e in diagnostics._protected_alerts}
                        for e in diagnostics._entries:
                            merged[e["id"]] = e
                        entries = [merged[k] for k in sorted(merged)]
                    causes_fn = getattr(diagnostics, "_causes", None)
                    if callable(causes_fn):
                        entries, _ = causes_fn(
                            entries, getattr(diagnostics, "current_session_id", "")
                        )
                    floor_id = int(
                        getattr(diagnostics, "_recent_error_floor_id", 0) or 0
                    )
                    if floor_id > 0:
                        try:
                            diag_summary = diagnostics._summary(
                                entries, min_recent_id=floor_id
                            )
                        except TypeError:
                            diag_summary = diagnostics._summary(entries)
                    else:
                        diag_summary = diagnostics._summary(entries)
                    if cache_key is not None:
                        self._diag_summary_cache = (cache_key, diag_summary)
            except Exception:
                diag_summary = None
        recording_status = (
            self.recorder.status()
            if self.recorder
            else {"recording": False, "enabled": False}
        )
        storage_snapshot = (
            recording_status.get("storage")
            if isinstance(recording_status.get("storage"), dict)
            else self.storage_status()
        )
        perf_summary = summarize_runtime_performance(
            self._perf_sampler.sample(recording_status=recording_status),
            ros_status=ros_status,
            camera_status=camera_status,
            recording_status=recording_status,
        )
        payload = {
            "status": "ok",
            "version": 1,
            "runtime_mode": os.environ.get("HC_RUNTIME_MODE", "simulation"),
            **inputs,
            "jog_ws_control": True,
            "runtime_profile": self.session_profile_metadata,
            "control_runtime": (
                self.control_runtime.status()
                if self.control_runtime
                else {"state": "unmanaged"}
            ),
            "control_backend": os.environ.get("HC_CONTROL_BACKEND") or None,
            "uptime_seconds": round(time.time() - self.started_at, 1),
            "websocket_clients": len(self.websockets),
            "vr": self.vr.status() if self.vr else {"state": "stopped"},
            "camera": camera_status,
            "hardware_manifest": manifest,
            "recording": recording_status,
            "storage": storage_snapshot,
            "performance": perf_summary,
        }
        raw_drag = getattr(self.ros, "_latest_drag_status", None) if self.ros else None
        raw_drag_mono = getattr(self.ros, "_latest_drag_status_mono", None) if self.ros else None
        live_drag_for_blockers = (
            None
            if (isinstance(raw_drag_mono, (int, float)) and (time.monotonic() - float(raw_drag_mono)) > 10.0)
            else raw_drag
        )
        blockers = evaluate_active_blockers(
            payload,
            diagnostics_summary=diag_summary,
            hardware_manifest=manifest,
            drag_status=live_drag_for_blockers,
            session_id=str(getattr(diagnostics, "current_session_id", "") or ""),
        )
        session_started_at = getattr(diagnostics, "current_session_started_at", None)
        if session_started_at is None:
            session_started_at = getattr(diagnostics, "_started_at", None)
        if isinstance(session_started_at, (int, float)) and session_started_at > 0:
            blockers["session_started_at"] = float(session_started_at)
        payload["active_blockers"] = blockers
        if recording_readiness.enabled(self):
            payload["recording_readiness"] = recording_readiness.status_summary(self, payload)
        self._last_status_snapshot = (time.monotonic(), payload)
        return payload

    def diagnostics_status(self, *, max_age_s: float = 2.0) -> dict[str, Any]:
        """Return a recent status snapshot for /diagnostics without redundant full status recomputation."""
        cached = self._last_status_snapshot
        if self._stopping:
            return cached[1] if cached is not None else {}
        if cached is not None and (time.monotonic() - cached[0]) < max_age_s:
            return cached[1]
        return self.status()


_PUBLIC_PATHS = frozenset(
    {
        "/",
        "/dashboard/",
        "/health",
        "/api/auth/status",
        "/api/auth/login",
        "/api/auth/logout",
        "/api/storage/oauth/callback",
    }
)
_WRITE_METHODS = frozenset({"POST", "PUT", "DELETE", "PATCH"})
_SESSION_TTL_SEC = 86400


def _is_public_path(path: str) -> bool:
    return path in _PUBLIC_PATHS or path.startswith("/static/")


def _extract_header_token(request: web.Request) -> str:
    auth_header = str(request.headers.get("Authorization") or "").strip()
    if auth_header.lower().startswith("bearer "):
        return auth_header[7:].strip()
    return str(request.headers.get("X-HC-Auth-Token") or "").strip()


def _sign_session_payload(payload: str, secret: str) -> str:
    return hmac.new(
        secret.encode("utf-8"), payload.encode("utf-8"), hashlib.sha256
    ).hexdigest()


def _make_session_cookie(secret: str, ttl_sec: int = _SESSION_TTL_SEC) -> str:
    expires = int(time.time()) + ttl_sec
    nonce = secrets.token_hex(12)
    payload = f"{expires}.{nonce}"
    sig = _sign_session_payload(payload, secret)
    return f"{payload}.{sig}"


def _verify_session_cookie(cookie_value: str | None, secret: str) -> bool:
    if not cookie_value or not secret:
        return False
    parts = str(cookie_value).split(".")
    if len(parts) != 3:
        return False
    expires_raw, nonce, sig = parts
    if not expires_raw.isdigit() or not nonce or not sig:
        return False
    if int(expires_raw) < int(time.time()):
        return False
    expected_sig = _sign_session_payload(f"{expires_raw}.{nonce}", secret)
    return hmac.compare_digest(sig, expected_sig)


def _is_authenticated_request(
    request: web.Request,
    expected_token: str,
    cookie_name: str,
    *,
    allow_query_token: bool = False,
) -> bool:
    if not expected_token:
        return False
    header_tok = _extract_header_token(request)
    if header_tok and hmac.compare_digest(header_tok, expected_token):
        return True
    if _verify_session_cookie(request.cookies.get(cookie_name), expected_token):
        return True
    if allow_query_token:
        query_tok = str(request.query.get("token") or "").strip()
        if query_tok and hmac.compare_digest(query_tok, expected_token):
            return True
    return False


def _auth_required_for_request(
    request: web.Request, security: dict[str, Any]
) -> bool:
    if not security.get("auth_enabled", True):
        return False
    if security.get("auth_require_loopback", False):
        return True
    if request.headers.get("X-Forwarded-For"):
        return True
    return not is_loopback_remote(request.remote)


def _apply_cors_headers(
    response: web.StreamResponse,
    origin: str | None,
    origin_allowed: bool,
) -> None:
    if origin and origin_allowed:
        response.headers["Access-Control-Allow-Origin"] = origin
        response.headers["Access-Control-Allow-Credentials"] = "true"
        response.headers["Access-Control-Allow-Headers"] = (
            "Content-Type, Authorization, X-HC-Auth-Token"
        )
        response.headers["Access-Control-Allow-Methods"] = (
            "GET,POST,PUT,DELETE,OPTIONS"
        )
    vary = response.headers.get("Vary")
    if vary:
        if "Origin" not in [item.strip() for item in vary.split(",")]:
            response.headers["Vary"] = f"{vary}, Origin"
    else:
        response.headers["Vary"] = "Origin"


async def _security_middleware_core(
    request: web.Request,
    handler: Any,
    security: dict[str, Any],
    expected_token: str,
    *,
    enforce_auth: bool,
) -> web.StreamResponse:
    origin = request.headers.get("Origin")
    origin_allowed = bool(origin and is_origin_allowed(request, origin, security))
    if origin is not None and not origin_allowed:
        if request.method in _WRITE_METHODS or request.method == "OPTIONS" or request.path == "/ws":
            resp = web.json_response(
                {
                    "ok": False,
                    "code": "ORIGIN_FORBIDDEN",
                    "error": "origin not allowed",
                },
                status=403,
                headers={"Cache-Control": "no-store"},
            )
            _apply_cors_headers(resp, origin, False)
            return resp

    if request.method == "OPTIONS":
        resp = web.Response(status=204)
        _apply_cors_headers(resp, origin, origin_allowed)
        return resp

    header_tok = _extract_header_token(request)
    has_valid_header_token = bool(
        expected_token and header_tok and hmac.compare_digest(header_tok, expected_token)
    )

    if enforce_auth and request.method in _WRITE_METHODS and request.path.startswith("/api/"):
        ok_origin, reason = check_write_origin(
            request, security, has_header_token=has_valid_header_token
        )
        if not ok_origin:
            resp = web.json_response(
                {
                    "ok": False,
                    "code": "ORIGIN_FORBIDDEN",
                    "error": reason or "origin mismatch",
                },
                status=403,
                headers={"Cache-Control": "no-store"},
            )
            _apply_cors_headers(resp, origin, origin_allowed)
            return resp

    if enforce_auth and not _is_public_path(request.path) and (
        request.path.startswith("/api/") or request.path == "/ws"
    ):
        if _auth_required_for_request(request, security) and not _is_authenticated_request(
            request,
            expected_token,
            security["auth_cookie_name"],
            allow_query_token=(request.path == "/ws"),
        ):
            resp = web.json_response(
                {
                    "ok": False,
                    "code": "AUTH_REQUIRED",
                    "error": "authentication required",
                },
                status=401,
                headers={
                    "WWW-Authenticate": "Bearer",
                    "Cache-Control": "no-store",
                },
            )
            _apply_cors_headers(resp, origin, origin_allowed)
            return resp

    try:
        response = await handler(request)
    except web.HTTPException as exc:
        _apply_cors_headers(exc, origin, origin_allowed)
        raise
    _apply_cors_headers(response, origin, origin_allowed)
    return response


def _build_security_middleware(
    store: ConfigStore,
    get_expected_token: Any,
):
    @web.middleware
    async def security_middleware(
        request: web.Request, handler: Any
    ) -> web.StreamResponse:
        security = resolve_server_security(store.value)
        expected_token = str(get_expected_token() or "")
        return await _security_middleware_core(
            request, handler, security, expected_token, enforce_auth=True
        )

    return security_middleware


@web.middleware
async def cors_middleware(request: web.Request, handler: Any) -> web.StreamResponse:
    sec_getter = request.app.get(SECURITY_CONFIG_KEY)
    security = sec_getter() if callable(sec_getter) else resolve_server_security({})
    tok_getter = request.app.get(AUTH_TOKEN_PROVIDER_KEY)
    expected_token = str(tok_getter() or "") if callable(tok_getter) else str(security.get("auth_token") or "")
    return await _security_middleware_core(
        request, handler, security, expected_token, enforce_auth=False
    )


def redact_config_for_client(config: dict[str, Any]) -> dict[str, Any]:
    snapshot = copy.deepcopy(config)
    if isinstance(snapshot, dict):
        server_cfg = snapshot.get("server")
        auth_cfg = server_cfg.get("auth") if isinstance(server_cfg, dict) else None
        if isinstance(auth_cfg, dict) and auth_cfg.get("token"):
            auth_cfg["token"] = "***"
    return snapshot


def runtime_mutation_conflict(runtime: Any) -> tuple[str, str] | None:
    """Return (code, reason) when recording, background export, replay, or intervention forbids runtime reload."""
    recorder = getattr(runtime, "recorder", None)
    if recorder is not None:
        if callable(getattr(recorder, "is_recording", None)) and recorder.is_recording():
            return (
                "RECORDING_ACTIVE",
                "请先停止录制，再修改配置或机器人型号",
            )
        status_fn = getattr(recorder, "status", None)
        if callable(status_fn):
            try:
                rec_status = status_fn()
            except Exception:
                return (
                    "RECORDING_STATUS_ERROR",
                    "无法确认录制或后台导出状态，请稍后重试",
                )
            if isinstance(rec_status, dict):
                export_state = str(rec_status.get("export_state") or "").strip().lower()
                corr = rec_status.get("corrections")
                corr_active = isinstance(corr, dict) and bool(corr.get("active"))
                if (
                    rec_status.get("recording")
                    or rec_status.get("writer_pid") is not None
                    or export_state in {"pending", "exporting", "draining", "queued", "running"}
                    or corr_active
                ):
                    return (
                        "EXPORT_ACTIVE",
                        "录制或后台导出尚未完成，请等待完成后再修改配置或机器人型号",
                    )
    player = getattr(runtime, "player", None)
    if player is not None and callable(getattr(player, "status", None)):
        try:
            player_status = player.status()
        except Exception:
            return (
                "REPLAY_STATUS_ERROR",
                "无法确认数据集回放状态，请稍后重试",
            )
        if isinstance(player_status, dict) and bool(player_status.get("is_active")):
            return (
                "REPLAY_ACTIVE",
                "请先停止当前数据集回放，再修改配置或机器人型号",
            )
    ros_obj = getattr(runtime, "ros", None)
    own_obj = getattr(ros_obj, "ownership", None) if ros_obj is not None else None
    if own_obj is not None and bool(getattr(own_obj, "active", False)):
        return (
            "INTERVENTION_ACTIVE",
            "请先退出人工干预会话，再修改配置或机器人型号",
        )
    return None


def _build_simulation_guard_middleware(
    store: ConfigStore, runtime: MiddlewareRuntime, simulation: SimulationService
):
    @web.middleware
    async def serialize_simulation_changes(request: web.Request, handler: Any):
        # 串行化配置/型号写入与仿真启动，避免运行中模型读到半导入资产或不一致的配置。
        if request.method in {"POST", "PUT", "DELETE"} and (
            request.path.startswith("/api/robot-profiles")
            or request.path == "/api/config"
        ):
            conflict = runtime_mutation_conflict(runtime)
            if conflict is not None and request.path != "/api/config":
                raise web.HTTPConflict(text=conflict[1])
            async with simulation.lock:
                conflict = runtime_mutation_conflict(runtime)
                if conflict is not None:
                    if request.path != "/api/config":
                        raise web.HTTPConflict(text=conflict[1])
                    # Let put_config return its structured JSON 409 without stopping simulation.
                    return await handler(request)
                stop_required = True
                if request.path == "/api/config":
                    try:
                        proposed = validate_config(await request.json())
                        stop_required = (
                            proposed["robot_profiles"] != store.value["robot_profiles"]
                            or proposed["ros"]["domain_id"] != store.value["ros"]["domain_id"]
                            or proposed["simulation"] != store.value["simulation"]
                        )
                    except (ConfigError, ValueError, TypeError):
                        stop_required = False
                elif request.path.endswith("/activate"):
                    stop_required = True
                elif request.method == "DELETE":
                    stop_required = (
                        request.match_info["profile_id"] == simulation.profile_id
                    )
                if simulation.processes and stop_required:
                    await simulation.stop()
                return await handler(request)
        return await handler(request)

    return serialize_simulation_changes


async def _stream_simulation_frames(
    simulation: SimulationService, broadcaster: WebSocketBroadcaster | None = None
) -> None:
    last_frame = None
    while True:
        await asyncio.sleep(1.0 / 30.0)
        frame = simulation.latest_frame
        if frame is last_frame or frame is None or simulation.state != "running":
            continue
        last_frame = frame
        event = {
            "type": "simulation_frame",
            "data": {**frame, "profile_id": simulation.profile_id},
        }
        for viewer in tuple(simulation.viewers):
            try:
                if broadcaster is not None:
                    await broadcaster.send_json(viewer, event, timeout=0.5)
                else:
                    await asyncio.wait_for(viewer.send_json(event), timeout=0.5)
            except (ConnectionError, RuntimeError, asyncio.TimeoutError):
                simulation.set_viewer(viewer, False)
                try:
                    await asyncio.wait_for(viewer.close(), timeout=0.2)
                except (ConnectionError, RuntimeError, asyncio.TimeoutError):
                    pass


def create_app(store: ConfigStore, *, listen_port: int | None = None) -> web.Application:
    config = store.load()
    runtime = MiddlewareRuntime(config, store.path.parent)
    journald_disabled = os.environ.get("HC_DIAGNOSTIC_JOURNALD", "").strip().lower() in {
        "0",
        "false",
        "off",
        "no",
    }
    if journald_disabled or os.environ.get("PYTEST_CURRENT_TEST"):
        journald_units: tuple[str, ...] | list[str] = ()
        journald_identifiers: tuple[str, ...] | list[str] = ()
    else:
        env_units = os.environ.get("HC_DIAGNOSTIC_JOURNALD_UNITS", "").strip()
        env_idents = os.environ.get("HC_DIAGNOSTIC_JOURNALD_IDENTIFIERS", "").strip()
        journald_units = (
            [u.strip() for u in env_units.split(",") if u.strip()]
            if env_units
            else DEFAULT_JOURNALD_UNITS
        )
        journald_identifiers = (
            [i.strip() for i in env_idents.split(",") if i.strip()]
            if env_idents
            else DEFAULT_JOURNALD_IDENTIFIERS
        )
    diagnostics = DiagnosticLogs(
        Path(__file__).resolve().parents[2],
        os.environ.get("HC_MIDDLEWARE_LOG_DIR"),
        journald_units=journald_units,
        journald_identifiers=journald_identifiers,
        journald_passthrough=(not journald_disabled),
    )
    runtime.diagnostics = diagnostics
    diagnostic_handler = DiagnosticLogHandler(diagnostics)
    diagnostic_handler.setLevel(logging.WARNING)

    from .control.control_runtime import ControlRuntime

    runtime.control_runtime = ControlRuntime(store.path)
    profiles = RobotProfileManager(selected_profile_root(config, store.path.parent))
    simulation = SimulationService(store, profiles)

    ephemeral_auth_token = secrets.token_urlsafe(24)
    initial_security = resolve_server_security(config)
    ephemeral_token_file: Path | None = None
    _manage_token_file = bool(
        os.environ.get("HC_TELEOP_RUNTIME_DIR", "").strip()
        or not os.environ.get("PYTEST_CURRENT_TEST")
    )
    if _manage_token_file:
        from .host_state import resolve_runtime_root

        _candidate_token_file = resolve_runtime_root() / "lan_session_token"
        if initial_security["auth_enabled"] and not initial_security["auth_token"]:
            try:
                _candidate_token_file.parent.mkdir(parents=True, exist_ok=True)
                _tmp_tok = _candidate_token_file.with_name(
                    f".{_candidate_token_file.name}.{os.getpid()}.tmp"
                )
                _fd = os.open(str(_tmp_tok), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
                try:
                    os.write(_fd, f"{ephemeral_auth_token}\n".encode("utf-8"))
                finally:
                    os.close(_fd)
                os.chmod(_tmp_tok, 0o600)
                os.replace(_tmp_tok, _candidate_token_file)
                ephemeral_token_file = _candidate_token_file
            except OSError:
                ephemeral_token_file = None
        else:
            try:
                if _candidate_token_file.is_file() and not _candidate_token_file.is_symlink():
                    _candidate_token_file.unlink()
            except OSError:
                pass
    if initial_security["auth_enabled"] and not initial_security["auth_token"]:
        msg = f"[auth] LAN session token (use to log in): {ephemeral_auth_token}"
        print(msg, flush=True)
        if ephemeral_token_file is not None:
            print(
                f"[auth] Ephemeral token file (mode 0600): {ephemeral_token_file}",
                flush=True,
            )

    def get_security_config() -> dict[str, Any]:
        return resolve_server_security(store.value)

    def get_expected_token() -> str:
        return get_security_config()["auth_token"] or ephemeral_auth_token

    app = web.Application(
        client_max_size=100 * 1024 * 1024,
        middlewares=[
            _build_security_middleware(store, get_expected_token),
            _build_simulation_guard_middleware(store, runtime, simulation),
        ],
    )
    app[SECURITY_CONFIG_KEY] = get_security_config
    app[AUTH_TOKEN_PROVIDER_KEY] = get_expected_token

    async def _set_static_cache_headers(
        request: web.Request, response: web.StreamResponse
    ) -> None:
        if request.path.startswith("/static/"):
            response.headers.setdefault("Cache-Control", "no-cache")

    app.on_response_prepare.append(_set_static_cache_headers)
    static_dir = Path(__file__).parent / "static"
    status_executor = ThreadPoolExecutor(
        max_workers=4, thread_name_prefix="status-query"
    )

    async def _read_runtime_status() -> dict[str, Any]:
        return await asyncio.get_running_loop().run_in_executor(
            status_executor, runtime.status
        )

    async def index(_request: web.Request) -> web.FileResponse:
        return web.FileResponse(
            static_dir / "index.html",
            headers={"Cache-Control": "no-cache"},
        )

    async def get_status(_request: web.Request) -> web.Response:
        return web.json_response(await _read_runtime_status())

    async def auth_status(request: web.Request) -> web.Response:
        security = get_security_config()
        expected = get_expected_token()
        required = _auth_required_for_request(request, security)
        authenticated = (not required) or _is_authenticated_request(
            request, expected, security["auth_cookie_name"]
        )
        return web.json_response(
            {
                "authenticated": authenticated,
                "auth_required": required,
                "is_loopback": is_loopback_remote(request.remote)
                and not bool(request.headers.get("X-Forwarded-For")),
            },
            headers={"Cache-Control": "no-store"},
        )

    async def auth_login(request: web.Request) -> web.Response:
        security = get_security_config()
        expected = get_expected_token()
        try:
            body = await request.json()
        except (json.JSONDecodeError, ValueError, TypeError) as exc:
            raise web.HTTPBadRequest(text="invalid JSON") from exc
        supplied = str((body or {}).get("token") or "").strip() if isinstance(body, dict) else ""
        if not expected or not supplied or not hmac.compare_digest(supplied, expected):
            return web.json_response(
                {"ok": False, "code": "AUTH_INVALID", "error": "invalid token"},
                status=401,
                headers={"Cache-Control": "no-store"},
            )
        resp = web.json_response(
            {"ok": True, "authenticated": True},
            headers={"Cache-Control": "no-store"},
        )
        scheme, _host = effective_request_origin(request, security)
        resp.set_cookie(
            security["auth_cookie_name"],
            _make_session_cookie(expected),
            max_age=_SESSION_TTL_SEC,
            httponly=True,
            samesite="Lax",
            secure=(scheme == "https"),
            path="/",
        )
        return resp

    async def auth_logout(_request: web.Request) -> web.Response:
        security = get_security_config()
        resp = web.json_response(
            {"ok": True, "authenticated": False},
            headers={"Cache-Control": "no-store"},
        )
        resp.del_cookie(security["auth_cookie_name"], path="/")
        return resp

    async def get_config_defaults(request: web.Request) -> web.Response:
        requested_profile = request.query.get("profile")
        try:
            result = await asyncio.to_thread(
                resolve_safety_tuning_defaults,
                store.value,
                store.path.parent,
                profile_override=(
                    requested_profile
                    if requested_profile is not None and requested_profile != ""
                    else None
                ),
            )
        except ConfigError as exc:
            return web.json_response(
                {"ok": False, "code": "INVALID_PROFILE", "error": str(exc)},
                status=400,
                headers={"Cache-Control": "no-store"},
            )
        return web.json_response(result, headers={"Cache-Control": "no-store"})

    async def get_config(_request: web.Request) -> web.Response:
        return web.json_response(redact_config_for_client(store.value))

    def _put_config_conflict_response(code: str, reason: str) -> web.Response:
        msg = (
            "请先停止录制，再保存配置；新保存方式用于下一段录制"
            if code == "RECORDING_ACTIVE"
            else reason
        )
        return web.json_response(
            {
                "ok": False,
                "code": code,
                "reason": msg,
                "error": msg,
            },
            status=409,
            dumps=lambda obj: json.dumps(obj, ensure_ascii=False),
        )

    async def put_config(request: web.Request) -> web.Response:
        pre_conflict = runtime_mutation_conflict(runtime)
        if pre_conflict is not None:
            return _put_config_conflict_response(*pre_conflict)
        try:
            proposed = await request.json()
            old_server: dict[str, Any] = {}
            old_profile_root = ""

            def _save_full_config(current: dict[str, Any]) -> dict[str, Any]:
                nonlocal old_server, old_profile_root
                old_server = dict(current["server"])
                old_profile_root = str(current["robot_profiles"]["root"])
                candidate = copy.deepcopy(proposed) if isinstance(proposed, dict) else proposed
                if isinstance(candidate, dict):
                    p_server = candidate.get("server")
                    cur_auth = current.get("server", {}).get("auth")
                    if (
                        isinstance(p_server, dict)
                        and isinstance(p_server.get("auth"), dict)
                        and p_server["auth"].get("token") == "***"
                    ):
                        if isinstance(cur_auth, dict) and cur_auth.get("token"):
                            p_server["auth"]["token"] = cur_auth["token"]
                        else:
                            p_server["auth"]["token"] = ""
                return candidate

            async with runtime._restart_lock:
                locked_conflict = runtime_mutation_conflict(runtime)
                if locked_conflict is not None:
                    return _put_config_conflict_response(*locked_conflict)
                saved = await asyncio.to_thread(store.update, _save_full_config)
                await runtime.restart(saved)
            redacted_saved = redact_config_for_client(saved)
            control_status = runtime.control_runtime.status()
            if control_status["state"] == "failed":
                return web.json_response(
                    {
                        "ok": False,
                        "config": redacted_saved,
                        "error": "配置已保存，但控制进程启动失败；输出保持停止",
                        "control_runtime": control_status,
                    },
                    status=503,
                )
            restart_required = (
                saved["server"] != old_server
                or saved["robot_profiles"]["root"] != old_profile_root
            )
            return web.json_response(
                {
                    "ok": True,
                    "config": redacted_saved,
                    "server_restart_required": restart_required,
                    "control_runtime": control_status,
                }
            )
        except (ConfigError, json.JSONDecodeError, TypeError) as exc:
            raise web.HTTPBadRequest(text=str(exc)) from exc

    async def websocket(request: web.Request) -> web.WebSocketResponse:
        security = get_security_config()
        origin = request.headers.get("Origin")
        if origin is not None and not is_origin_allowed(request, origin, security):
            raise web.HTTPForbidden(text="origin not allowed")
        # 遥测与 RTP 共享事件循环；同步 deflate 压缩会卡顿视频。
        ws = web.WebSocketResponse(
            heartbeat=20, max_msg_size=1024 * 1024, compress=False
        )
        await ws.prepare(request)
        runtime.broadcaster.begin_handshake(ws)
        jog_base_moving = False
        jog_last_base_mono = 0.0
        jog_base_seq = 0
        jog_ws_closed = False
        jog_base_lock = asyncio.Lock()
        jog_watchdog_task: asyncio.Task[None] | None = None

        def _ros_control_unavailable() -> bool:
            ros_obj = getattr(runtime, "ros", None)
            if ros_obj is None:
                return True
            status_fn = getattr(ros_obj, "status", None)
            if not callable(status_fn):
                return False
            try:
                st = status_fn()
            except Exception:
                return True
            if not isinstance(st, dict):
                return False
            return str(st.get("state") or "").strip().lower() in {"stopped", "disabled", "error"}

        async def _jog_watchdog() -> None:
            nonlocal jog_base_moving
            try:
                while not jog_ws_closed:
                    await asyncio.sleep(0.08)
                    async with jog_base_lock:
                        if not jog_base_moving or (time.monotonic() - jog_last_base_mono) <= 0.28:
                            continue
                        seen_seq = jog_base_seq
                        submit_fn = getattr(runtime.ros, "submit_jog_command", None) if runtime.ros else None
                        if not callable(submit_fn):
                            jog_base_moving = False
                            continue
                    stopped = False
                    try:
                        stopped = bool(await asyncio.to_thread(submit_fn, {"op": "base_stop"}))
                    except Exception as exc:
                        runtime._log("warning", f"jog base deadman stop failed, will retry: {exc}")
                    async with jog_base_lock:
                        if jog_base_seq == seen_seq and (stopped or _ros_control_unavailable()):
                            jog_base_moving = False
            except asyncio.CancelledError:
                return

        try:
            initial_status = await _read_runtime_status()
            ok = await runtime.broadcaster.finish_handshake(
                ws, envelope("connected", "middleware", initial_status)
            )
            if not ok:
                return ws
            async def _ws_reply(payload: dict[str, Any]) -> None:
                await runtime.broadcaster.send_json(ws, payload, timeout=1.0)

            jog_watchdog_task = asyncio.create_task(_jog_watchdog())
            async for message in ws:
                if message.type == WSMsgType.TEXT:
                    try:
                        data = json.loads(message.data)
                    except json.JSONDecodeError:
                        try:
                            await _ws_reply({"error": "invalid JSON"})
                        except (asyncio.TimeoutError, ConnectionError, RuntimeError):
                            break
                        continue
                    try:
                        if data.get("kind") == "ping":
                            await _ws_reply(envelope("pong", "middleware", {}))
                        elif data.get("type") == "simulation_viewer":
                            if data.get("data", {}).get("enabled", True):
                                simulation.set_viewer(
                                    ws, True, data.get("data", {}).get("render_mode", "native")
                                )
                            else:
                                simulation.set_viewer(ws, False)
                            await _ws_reply(
                                {
                                    "type": "simulation_viewer_ack",
                                    "data": {"registered": ws in simulation.viewers},
                                }
                            )
                        elif data.get("kind") == "jog_command":
                            payload = data.get("payload")
                            want_ack = bool(data.get("want_ack"))
                            if not isinstance(payload, dict):
                                if want_ack:
                                    await _ws_reply({"kind": "jog_ack", "accepted": False})
                                continue
                            op = str(payload.get("op") or "").strip()
                            if op == "estop":
                                async with jog_base_lock:
                                    jog_base_seq += 1
                                    jog_base_moving = False
                                try:
                                    runtime._on_safety_event(
                                        "waist_jog_panel_ws_estop", force=True
                                    )
                                except TypeError:
                                    runtime._on_safety_event("waist_jog_panel_ws_estop")
                                submit_fn = (
                                    getattr(runtime.ros, "submit_jog_command", None)
                                    if runtime.ros
                                    else None
                                )
                                if callable(submit_fn):
                                    try:
                                        await asyncio.to_thread(submit_fn, {"op": "base_stop"})
                                    except Exception:
                                        pass
                                if want_ack:
                                    await _ws_reply({"kind": "jog_ack", "accepted": True})
                            else:
                                submit_fn = (
                                    getattr(runtime.ros, "submit_jog_command", None)
                                    if runtime.ros
                                    else None
                                )
                                if op in ("base", "base_stop"):
                                    is_nz = False
                                    if op == "base":
                                        raw_d = payload.get("data")
                                        try:
                                            is_nz = (
                                                isinstance(raw_d, (list, tuple))
                                                and len(raw_d) == 3
                                                and all(math.isfinite(float(x)) for x in raw_d)
                                                and any(abs(float(x)) > 1e-6 for x in raw_d)
                                            )
                                        except (TypeError, ValueError):
                                            is_nz = False
                                    async with jog_base_lock:
                                        if jog_ws_closed:
                                            accepted = False
                                            my_seq = None
                                        else:
                                            jog_base_seq += 1
                                            my_seq = jog_base_seq
                                            prev_jog_base_moving = jog_base_moving
                                            prev_jog_last_base_mono = jog_last_base_mono
                                            if op == "base" and is_nz:
                                                jog_base_moving = True
                                                jog_last_base_mono = time.monotonic()
                                    if my_seq is not None:
                                        accepted = (
                                            bool(await asyncio.to_thread(submit_fn, payload))
                                            if callable(submit_fn)
                                            else False
                                        )
                                        async with jog_base_lock:
                                            if jog_base_seq == my_seq:
                                                if op == "base":
                                                    if accepted:
                                                        jog_base_moving = bool(is_nz)
                                                        if jog_base_moving:
                                                            jog_last_base_mono = time.monotonic()
                                                    else:
                                                        jog_base_moving = prev_jog_base_moving
                                                        jog_last_base_mono = prev_jog_last_base_mono
                                                elif op == "base_stop" and accepted:
                                                    jog_base_moving = False
                                else:
                                    accepted = (
                                        bool(await asyncio.to_thread(submit_fn, payload))
                                        if callable(submit_fn)
                                        else False
                                    )
                                if want_ack:
                                    await _ws_reply({"kind": "jog_ack", "accepted": accepted})
                        elif data.get("kind") == "ros_publish":
                            security = get_security_config()
                            if not security["ws_ros_publish_enabled"]:
                                await _ws_reply(
                                    {
                                        "kind": "publish_ack",
                                        "accepted": False,
                                        "error": "ros_publish disabled",
                                    }
                                )
                                continue
                            topic = data.get("topic", "")
                            msg_type = data.get("msg_type", "")
                            payload = data.get("payload", {})
                            allowed_topics = security["ws_ros_publish_topics"]
                            allowed_types = security["ws_ros_publish_topic_types"]
                            if (
                                not isinstance(topic, str)
                                or topic not in allowed_topics
                                or not isinstance(msg_type, str)
                                or msg_type.count("/") != 2
                                or not isinstance(payload, dict)
                            ):
                                await _ws_reply(
                                    {
                                        "kind": "publish_ack",
                                        "accepted": False,
                                        "error": "topic not in ros_publish allowlist",
                                    }
                                )
                                continue
                            expected_type = allowed_types.get(topic)
                            if expected_type and expected_type != msg_type:
                                await _ws_reply(
                                    {
                                        "kind": "publish_ack",
                                        "accepted": False,
                                        "error": "msg_type not allowed for topic",
                                    }
                                )
                                continue
                            rejected = external_publish_rejection(
                                runtime, topic, msg_type, payload
                            )
                            if rejected is not None:
                                await _ws_reply(
                                    {
                                        "kind": "publish_ack",
                                        "accepted": False,
                                        "error": rejected[1],
                                    }
                                )
                                continue
                            accepted = bool(
                                runtime.ros
                                and await asyncio.to_thread(
                                    runtime.ros.publish, topic, msg_type, payload
                                )
                            )
                            await _ws_reply({"kind": "publish_ack", "accepted": accepted})
                    except (asyncio.TimeoutError, ConnectionError, RuntimeError):
                        break
                elif message.type == WSMsgType.ERROR:
                    break
        finally:
            async with jog_base_lock:
                jog_ws_closed = True
                jog_base_seq += 1
                should_stop_base = jog_base_moving
                jog_base_moving = False
            if jog_watchdog_task is not None:
                jog_watchdog_task.cancel()
                try:
                    await jog_watchdog_task
                except asyncio.CancelledError:
                    pass
            if should_stop_base:
                submit_fn = getattr(runtime.ros, "submit_jog_command", None) if runtime.ros else None
                if callable(submit_fn):
                    try:
                        await asyncio.to_thread(submit_fn, {"op": "base_stop"})
                    except Exception:
                        pass
            runtime.broadcaster.discard(ws)
            simulation.set_viewer(ws, False)
        return ws

    viewer_sender: asyncio.Task | None = None
    status_pusher: asyncio.Task | None = None
    shutdown_done = False

    async def _stream_status_updates() -> None:
        while True:
            await asyncio.sleep(1.0)
            if not runtime.websockets:
                continue
            try:
                snapshot = await _read_runtime_status()
            except Exception:
                continue
            runtime.broadcaster.schedule(envelope("status", "middleware", snapshot))

    platform_local = platform_gateway = managed_owner = None

    async def stop_gateway():
        nonlocal platform_gateway, managed_owner
        if platform_gateway is not None:
            if platform_gateway.returncode is None:
                try:
                    platform_gateway.terminate()
                except ProcessLookupError:
                    pass
            # The project supervisor terminates the owned group after its grace.
            await platform_gateway.wait()
            platform_gateway = None
        if managed_owner is not None:
            await managed_owner.close()
            managed_owner = None

    async def startup(_app: web.Application) -> None:
        nonlocal platform_gateway, platform_local, viewer_sender, status_pusher, managed_owner, shutdown_done
        shutdown_done = False
        await asyncio.to_thread(diagnostics.start)
        logging.getLogger().addHandler(diagnostic_handler)
        logging.getLogger(__name__).propagate = True
        runtime_started = False
        try:
            platform_config = os.environ.get("HC_TELEOP_DEVICE_CONFIG")
            if platform_config:
                from middleware.platform_device.agent import credential, settings
                from middleware.platform_device.local import LocalServer

                cfg = settings(platform_config)
                credential(cfg)
                if cfg.get("mode") == "live":
                    platform_local = LocalServer(runtime, cfg)
                    await platform_local.start()
            await runtime.start()
            runtime_started = True
            if platform_config:
                from middleware.platform_device.gateway_video import CAMERA_IDS

                required = CAMERA_IDS if cfg.get("video_source") == "gateway" else (cfg.get("camera_id", "main"),)
                # A scoped acceptance stack can consume the running loopback camera
                # gateway while its native controls remain isolated in another DDS domain.
                external_port = cfg.get("gateway_port") if "right_gripper_output" in cfg else None
                missing = [] if external_port else [name for name in required if name not in runtime.cameras]
                if missing:
                    raise ValueError(f"configured platform cameras are not active: {missing}")
                if cfg.get("video_source") == "gateway":
                    root = Path(__file__).resolve().parents[2]
                    port = external_port or (listen_port if listen_port is not None else config["server"]["port"])
                    from middleware.platform_device.managed_gateway import ManagedGateway, managed_gateway

                    child_socket = None
                    supervisor_fds, gateway_fds, inherited = [], [], ()
                    if managed_gateway(cfg):
                        managed_owner = ManagedGateway(cfg, runtime)
                        child_socket = managed_owner.start()
                        fd = child_socket.fileno()
                        supervisor_fds = ["--pass-fd", str(fd)]
                        gateway_fds = ["--managed-fd", str(fd)]
                        inherited = (fd,)
                    try:
                        platform_gateway = await asyncio.create_subprocess_exec(
                            sys.executable, str(root / "tools/runtime/process_supervisor.py"),
                            "--parent", str(os.getpid()), "--grace", "8", *supervisor_fds, "--",
                            sys.executable, "-m", "middleware.platform_device",
                            "--config", str(Path(platform_config).expanduser().resolve()),
                            *gateway_fds, "--gateway-port", str(port),
                            cwd=root, start_new_session=True, pass_fds=inherited,
                        )
                    finally:
                        if child_socket is not None:
                            child_socket.close()
            viewer_sender = asyncio.create_task(
                _stream_simulation_frames(simulation, runtime.broadcaster)
            )
            status_pusher = asyncio.create_task(_stream_status_updates())
        except BaseException:
            # aiohttp does not complete normal startup/cleanup if a startup
            # signal raises. Do not leave a handler/worker attached to a failed
            # application (or duplicate them on the next launch).
            for _bg_task in (status_pusher, viewer_sender):
                if _bg_task is not None:
                    _bg_task.cancel()
                    await asyncio.gather(_bg_task, return_exceptions=True)
            status_pusher = None
            viewer_sender = None
            await stop_gateway()
            try:
                await runtime.stop()
            except Exception:
                logging.getLogger(__name__).exception('middleware runtime cleanup after startup failure')
            if platform_local is not None:
                await platform_local.close()
                platform_local = None
            logging.getLogger(__name__).exception('middleware startup failed')
            logging.getLogger().removeHandler(diagnostic_handler)
            await asyncio.to_thread(diagnostics.close)
            raise

    async def shutdown(_app: web.Application) -> None:
        nonlocal viewer_sender, status_pusher, shutdown_done
        if shutdown_done:
            return
        shutdown_done = True
        # Keep cameras and the interlock available until the gateway releases its lease.
        await stop_gateway()
        if status_pusher is not None:
            status_pusher.cancel()
            await asyncio.gather(status_pusher, return_exceptions=True)
            status_pusher = None
        if viewer_sender is not None:
            viewer_sender.cancel()
            await asyncio.gather(viewer_sender, return_exceptions=True)
            viewer_sender = None
        await runtime.broadcaster.close_all()
        async with simulation.lock:
            await simulation.stop()
        await runtime.stop()
        if platform_local is not None:
            await platform_local.close()
        if ephemeral_token_file is not None:
            try:
                if ephemeral_token_file.is_file() and not ephemeral_token_file.is_symlink():
                    ephemeral_token_file.unlink()
            except OSError:
                pass

    async def close_diagnostics(_app: web.Application) -> None:
        status_executor.shutdown(wait=False, cancel_futures=True)
        logging.getLogger().removeHandler(diagnostic_handler)
        await asyncio.to_thread(diagnostics.close)

    async def options(_request: web.Request) -> web.Response:
        return web.Response(status=204)

    # 核心页面、状态、配置与 WebSocket
    app.router.add_get("/", index)
    app.router.add_get("/dashboard/", index)
    app.router.add_static("/static/", static_dir)
    async def get_hardware_manifest(_request: web.Request) -> web.Response:
        return web.json_response(await asyncio.to_thread(runtime._build_hardware_manifest))

    async def health(_request: web.Request) -> web.Response:
        # Public liveness probe only; never expose unauthenticated runtime status, paths, or logs.
        return web.json_response({"ok": True, "status": "ok"})

    app.router.add_get("/api/status", get_status)
    app.router.add_get("/api/hardware/manifest", get_hardware_manifest)
    app.router.add_get("/health", health)
    app.router.add_get("/api/auth/status", auth_status)
    app.router.add_post("/api/auth/login", auth_login)
    app.router.add_post("/api/auth/logout", auth_logout)
    app.router.add_get("/api/config", get_config)
    app.router.add_get("/api/config/defaults", get_config_defaults)
    app.router.add_put("/api/config", put_config)
    app.router.add_get("/ws", websocket)

    # 按领域模块注册其余 API 路由
    register_log_routes(app, diagnostics)
    register_intervention_routes(app, runtime)
    register_simulation_routes(app, simulation)
    register_profile_routes(app, store, runtime, profiles, profile_lock=simulation.lock)
    register_teleop_routes(app, store, runtime, simulation=simulation)
    register_runtime_upload_routes(app, store, runtime)
    if get_security_config()["enable_generic_storage"]:
        from .uploads.storage.api import register_storage_routes

        register_storage_routes(app, runtime)
    register_platform_routes(app, runtime)
    register_recording_routes(app, store, runtime)
    register_replay_routes(app, runtime)
    register_camera_routes(app, runtime)

    app.router.add_options("/{tail:.*}", options)
    app.on_startup.append(startup)
    app.on_shutdown.append(shutdown)
    app.on_cleanup.append(shutdown)
    app.on_cleanup.append(close_diagnostics)
    return app
