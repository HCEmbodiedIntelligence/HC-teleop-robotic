"""录制控制业务逻辑：统一话题预检、状态广播、VR 按键录制与发布点采集挂载。"""
from __future__ import annotations

from contextlib import nullcontext
import inspect
import json
import time
from typing import Any

from ..protocol import envelope
from . import recording_readiness
from ..storage_guard import DiskSpaceLowError
from ..uploads.upload_integration import upload_failure


def _is_depth_topic(item: dict[str, Any]) -> bool:
    topic = str(item.get("topic", "")).lower()
    return "/depth/" in topic or topic.endswith("/depth")


def _extract_clock_skew_info(
    item_stat: dict[str, Any],
    *,
    max_skew: float,
    wall_time_sec: float | None,
) -> tuple[bool, float | None, float | None]:
    state = item_stat.get("state", "no_data")
    has_data = bool(item_stat.get("has_data", state != "no_data"))
    hdr_sec = item_stat.get("header_stamp_sec")
    if hdr_sec is None and item_stat.get("header_stamp_ns") is not None:
        hdr_sec = float(item_stat["header_stamp_ns"]) / 1e9
    if hdr_sec is not None:
        hdr_sec = float(hdr_sec)

    offset = item_stat.get("clock_offset_sec")
    if offset is not None:
        offset = float(offset)
    elif hdr_sec is not None:
        ref_wall = item_stat.get("wall_time_sec")
        ref_wall = float(ref_wall) if ref_wall is not None else (
            float(wall_time_sec) if wall_time_sec is not None else time.time()
        )
        offset = hdr_sec - ref_wall

    if not has_data:
        return False, hdr_sec, offset
    skewed = (
        state == "clock_skew"
        or item_stat.get("clock_ok") is False
        or (offset is not None and abs(offset) >= max_skew)
    )
    return skewed, hdr_sec, offset


def check_recording_topics(
    subscriptions: list[dict[str, Any]],
    topic_health: dict[str, Any],
    *,
    detailed: bool = False,
    max_clock_skew_sec: float | None = None,
    wall_time_sec: float | None = None,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    """统一检查已勾选录制话题的健康度、时钟域一致性与深度流在线状态。

    返回 ``(recording_topics, checked, issues)``，供 ``/api/recording/precheck``
    与 ``/api/recording/start`` 共同复用，避免两套检查逻辑分叉。
    """
    from ..control.ros_bridge import DEFAULT_TOPIC_STANDARDS
    from ..control.topic_health import resolve_max_clock_skew_sec

    max_skew = resolve_max_clock_skew_sec(max_clock_skew_sec)
    recording_topics = [
        item
        for item in subscriptions
        if item.get("enabled", True) and "record" in item.get("outputs", [])
    ]
    checked: list[dict[str, Any]] = []
    issues: list[dict[str, Any]] = []

    for item in recording_topics:
        topic = item["topic"]
        info = topic_health.get(topic)
        std = DEFAULT_TOPIC_STANDARDS.get(topic, {"target_hz": 10.0, "min_hz": 1.0})
        is_depth = _is_depth_topic(item)

        if info is None:
            target_hz = float(item.get("target_hz", 0) or std["target_hz"])
            min_hz = float(item.get("min_hz", 0) or std["min_hz"])
            item_stat = {
                "topic": topic,
                "type": item.get("type", "std_msgs/msg/String"),
                "messages": 0,
                "hz": 0.0,
                "target_hz": target_hz,
                "min_hz": min_hz,
                "has_data": False,
                "state": "no_data",
                "message": "深度流缺失 (0 Hz)" if is_depth else "未检测到消息发布 (0 Hz)",
            }
        else:
            item_stat = dict(info)

        item_stat["is_depth"] = is_depth
        skewed, hdr_sec, offset = _extract_clock_skew_info(
            item_stat, max_skew=max_skew, wall_time_sec=wall_time_sec
        )
        if skewed:
            item_stat["state"] = "clock_skew"
            item_stat["clock_ok"] = False
            if offset is not None:
                item_stat["clock_offset_sec"] = round(offset, 4)
            if hdr_sec is not None:
                item_stat["header_stamp_sec"] = round(hdr_sec, 6)

        checked.append(item_stat)
        state = item_stat.get("state", "no_data")
        hz = float(item_stat.get("hz", 0.0))
        min_hz = float(item.get("min_hz", 0) or item_stat.get("min_hz", std["min_hz"]))

        if skewed:
            offset_desc = f"{offset:+.3f}s" if offset is not None else "未知偏差"
            hdr_desc = f"header.stamp={hdr_sec:.3f}s, " if hdr_sec is not None else ""
            prefix = "深度流时钟域异常" if is_depth else "时钟域异常"
            issues.append(
                {
                    "topic": topic,
                    "state": "clock_skew",
                    "kind": "depth_clock_skew" if is_depth else "clock_skew",
                    "is_depth": is_depth,
                    "hz": hz,
                    "min_hz": min_hz,
                    "header_stamp_sec": hdr_sec,
                    "clock_offset_sec": round(offset, 4) if offset is not None else None,
                    "max_clock_skew_sec": max_skew,
                    "reason": (
                        f"{topic}: {prefix} ({hdr_desc}与墙钟偏差 {offset_desc}，超过 ±{max_skew:.1f}s 阈值)"
                    ),
                }
            )
        elif state == "no_data":
            issues.append(
                {
                    "topic": topic,
                    "state": "no_data",
                    "kind": "depth_missing" if is_depth else "no_data",
                    "is_depth": is_depth,
                    "hz": 0.0,
                    "min_hz": min_hz,
                    "reason": (
                        f"{topic}: 深度流缺失/未检测到消息发布 (0 Hz，标准: ≥ {min_hz:.1f} Hz)"
                        if is_depth
                        else (
                            f"{topic}: 未检测到消息发布 (0 Hz，标准: ≥ {min_hz:.1f} Hz)"
                            if detailed
                            else f"{topic}: 未检测到消息发布 (0 Hz)"
                        )
                    ),
                }
            )
        elif state == "low_rate" or (not detailed and state != "ok"):
            issues.append(
                {
                    "topic": topic,
                    "state": state,
                    "kind": "depth_low_rate" if is_depth else state,
                    "is_depth": is_depth,
                    "hz": hz,
                    "min_hz": min_hz,
                    "reason": (
                        f"{topic}: 深度流消息频率偏低 ({hz:.1f} Hz < 标准 {min_hz:.1f} Hz)"
                        if is_depth
                        else (
                            f"{topic}: 消息频率偏低 ({hz:.1f} Hz < 标准 {min_hz:.1f} Hz)"
                            if detailed
                            else f"{topic}: 频率不足 ({hz:.1f} Hz < 标准 {min_hz:.1f} Hz)"
                        )
                    ),
                }
            )

    return recording_topics, checked, issues


def wait_for_recording_topics_ready(
    runtime: Any,
    required_topics: list[str] | None = None,
    *,
    timeout: float | None = None,
) -> dict[str, Any]:
    """Wait boundedly for required ROS recording topics before opening capture."""
    rec_ros = getattr(runtime, "recording_ros", None)
    waiter = getattr(rec_ros, "wait_for_required_topics", None) if rec_ros is not None else None
    if not callable(waiter):
        return {
            "ready": True,
            "waited_sec": 0.0,
            "timeout_sec": 0.0,
            "required_count": 0,
            "ready_topics": [],
            "missing_topics": [],
            "reason": "",
        }
    result = waiter(required_topics, timeout=timeout)
    if not result.get("ready", True) and hasattr(runtime, "_log"):
        runtime._log("warning", result.get("reason", "录制启动就绪等待超时"))
    return result


def configure_publication_capture(runtime: Any, recorder: Any) -> None:
    """将发布点采集钩子挂载到基础录制写入器（而非 TaskRecorder 代理）。"""
    action_max_hz = next(
        (
            float(item.get("max_hz", 0))
            for item in runtime.config["ros"].get("subscriptions", [])
            if item.get("topic") == "/action/joint_states"
        ),
        0.0,
    )
    action_capture = bool(
        runtime.config["ros"].get("legacy_control_profile") and action_max_hz <= 0
    )
    runtime.config["ros"]["record_action_at_publication"] = action_capture
    from .recording_action_labels import action_label_policy

    recorder.action_label_policy = (
        action_label_policy(runtime.config["ros"]) if action_capture else None
    )
    if action_capture:
        selected = lambda: recorder.records_topic(
            "/action/joint_states", "sensor_msgs/msg/JointState"
        )
        factory = getattr(runtime.ros, "create_publication_capture", None)
        if callable(factory):
            recorder.publication_capture = factory(recorder, selected=selected)
        else:
            from .publication_capture import PublicationCapture

            recorder.publication_capture = PublicationCapture(recorder, selected=selected)
            runtime.ros._publication_capture = recorder.publication_capture


def start_capture(recorder, filename, metadata, *selection):
    """Keep the resolved task ID or the local writer generation."""
    if callable(getattr(type(recorder), "start_for_notification", None)):
        return recorder.start_for_notification(filename, metadata, *selection)
    return recorder.start(filename, metadata, *selection), None


class RecordingController:
    """统一收口 VR 手柄与 HTTP API 共享的录制控制、状态发布与命令派发逻辑。"""

    def __init__(self, runtime: Any) -> None:
        self._runtime = runtime

    def dispatch(self, operation: Any) -> None:
        if self._runtime._record_commands is None or self._runtime._stopping:
            # 绝不在位姿接收线程上执行写入器初始化或 IPC 栅栏。
            return
        if not self._runtime._record_command_slots.acquire(blocking=False):
            self._runtime._log("error", "recording command queue is full")
            return
        try:
            future = self._runtime._record_commands.submit(operation)
        except Exception:
            self._runtime._record_command_slots.release()
            raise
        future.add_done_callback(lambda _: self._runtime._record_command_slots.release())

    def publish_state(self, payload: dict[str, Any], *, ensure_ascii: bool = True) -> None:
        if getattr(self._runtime, "ros", None) is not None:
            self._runtime.ros.publish(
                "/teleop/recording_state",
                "std_msgs/msg/String",
                {"data": json.dumps(payload, ensure_ascii=ensure_ascii)},
            )

    def notify_started(self, filename: str, path: Any) -> None:
        self.publish_state({"recording": True, "filename": filename})
        self._runtime.emit(
            envelope(
                "recording_started",
                "middleware",
                {
                    "recording": True,
                    "filename": filename,
                    "path": str(path),
                    "action": "start",
                    "message": "Recording started",
                },
            ),
            ["websocket", "udp"],
        )

    def confirm_started(self, recorder, filename, path, recording_id):
        """Only announce the generation that actually owns the live writer."""
        def notify():
            self.notify_started(filename, path)

        if callable(getattr(type(recorder), "confirm_start", None)):
            # Read status outside the lifecycle lock. confirm_start checks the
            # generation again under that lock before emitting either event.
            status = recorder.status()
            job = status.get("task_recording") or {}
            if job.get("state") == "stopping":
                return "stop_retry_pending" if job.get("stop_retry_pending") else "stopping"
            if (not status.get("recording") or status.get("path") != path
                    or job.get("path") != path or job.get("recording_id") != recording_id):
                return "replayed"
            return recorder.confirm_start(recording_id, path, notify)

        # Local-only TopicRecorder has no task service. It serializes starts
        # and stops with its own lifecycle lock.
        with getattr(recorder, "_lifecycle_lock", nullcontext()):
            status = recorder.status()
            if (not status.get("recording") or status.get("path") != path
                    or status.get("capture_generation") != recording_id):
                return "replayed"
            notify()
            return "started"

    def notify_stop_failed(self, reason: str, *, storage: dict[str, Any] | None = None) -> dict[str, Any]:
        payload = {
            "recording": bool(self._runtime.recorder.is_recording()),
            "action": "stop_failed", "error": reason,
        }
        self.publish_state(payload)
        if storage is not None:
            payload.update(reason=reason, storage=storage, code=storage.get("code") or "DISK_SPACE_CRITICAL")
        self._runtime.emit(envelope("recording_error", "middleware", payload), ["websocket", "udp"])
        return payload

    def notify_stopped(self, stopped_status: Any, *, storage=None) -> bool:
        """Return whether the completed stop still describes the live recorder."""
        if isinstance(stopped_status, dict) and stopped_status.get("error"):
            self.notify_stop_failed(str(stopped_status["error"]), storage=storage)
            return False

        def notify():
            self._publish_stopped(stopped_status, storage)

        recorder = self._runtime.recorder
        current = True
        if callable(getattr(type(recorder), "confirm_stop", None)):
            current = recorder.confirm_stop(stopped_status, notify)
        else:
            notify()

        # An old file still needs its local handoff even if a different file
        # has started. Keep potentially slow storage work outside the lock.
        if (
            getattr(self._runtime, "platform", None) is None
            and getattr(self._runtime, "storage_uploads", None) is not None
            and isinstance(stopped_status, dict)
        ):
            from pathlib import Path

            raw_path = stopped_status.get("path") or stopped_status.get("last_file")
            owns_file = getattr(stopped_status, "owns_file", None)
            # Idle stop returns a status snapshot. It cannot authorize a new
            # handoff of whatever happens to occupy the last file name.
            if raw_path and owns_file and owns_file():
                try:
                    name = Path(str(raw_path)).name
                    self._runtime.storage_uploads.enqueue_if_auto(
                        [name], expected_files=stopped_status.sealed_files
                    )
                except Exception:
                    pass
        return current

    def _publish_stopped(self, stopped_status, storage_snapshot):
        self.publish_state({"recording": False, "status": stopped_status})
        self._runtime.emit(
            envelope(
                "recording_stopped",
                "middleware",
                {
                    "recording": False,
                    "status": stopped_status,
                    "action": "stop",
                    "message": "Recording stopped",
                },
            ),
            ["websocket", "udp"],
        )
        if storage_snapshot is None:
            return
        reason = str(storage_snapshot.get("reason") or "磁盘空间严重不足，触发自动停录保护")
        code = str(storage_snapshot.get("code") or "DISK_SPACE_CRITICAL")
        self._runtime.emit(
            envelope(
                "recording_error",
                "middleware",
                {
                    "recording": False,
                    "action": "disk_auto_stopped",
                    "code": code,
                    "reason": reason,
                    "error": reason,
                    "storage": storage_snapshot,
                },
            ),
            ["websocket", "udp"],
        )

    def vr_start(self) -> None:
        recorder = self._runtime.recorder
        if recorder is None:
            return
        if getattr(recorder, "corrections", None):
            self._runtime._log("info", "DAgger 会话按所选范围录制，X/Y 普通录制已停用")
            return
        status = recorder.status()
        if status.get("writer_needs_stop"):
            self.notify_stop_failed("录制写入进程异常退出，请先停录，再重启中间件")
            return
        if (status.get("task_recording") or {}).get("stop_retry_pending"):
            self.notify_stop_failed("上次停录未完成，请先重试停录")
            return
        if status.get("recording", False):
            self._runtime._log("info", "VR requested record start, but already recording")
            self._runtime.emit(
                envelope(
                    "recording_status",
                    "middleware",
                    {
                        "recording": True,
                        "filename": status.get("active_file", ""),
                        "action": "already_recording",
                        "message": "Already recording",
                    },
                ),
                ["websocket", "udp"],
            )
            return
        try:
            if reason := recording_readiness.writer_denial(recorder):
                raise RuntimeError(reason)
            filename = f"teleop_{time.strftime('%Y%m%d_%H%M%S')}.mcap"
            if recording_readiness.enabled(self._runtime):
                path, identity = recording_readiness.start_checked(self._runtime, filename)
                filename = str(path).rsplit("/", 1)[-1]
            else:
                if self._runtime.platform is None and self._runtime.recording_ros is not None:
                    self._runtime.recording_ros.prepare_recording()
                    wait_for_recording_topics_ready(self._runtime)
                path, identity = start_capture(recorder, filename, self._runtime.session_profile_metadata)
            self._runtime._log("info", f"Checking VR X recording request: {filename}")
            outcome = self.confirm_started(recorder, filename, path, identity)
            if outcome == "stop_retry_pending":
                self.notify_stop_failed("上次停录未完成，请先检查停录状态")
        except DiskSpaceLowError as exc:
            error_text = f"{exc.code}: {exc}"
            self._runtime._log("error", f"Blocked VR recording start due to low disk: {error_text}")
            self._runtime.emit(
                envelope(
                    "recording_error",
                    "middleware",
                    {
                        "recording": False,
                        "error": str(exc),
                        "action": "start_failed",
                        "code": exc.code,
                        "reason": str(exc),
                        "storage": exc.storage,
                    },
                ),
                ["websocket", "udp"],
            )
        except Exception as exc:
            failure = upload_failure(exc)
            # A concurrent stop can time out after the initial VR status read,
            # while start waits for the task lock. Keep the stop retry available.
            if failure and failure["code"] == "RECORDING_INTERRUPTED":
                self.notify_stop_failed(failure["reason"])
                return
            error_text = (
                f"{failure['code']}: {failure['reason']}" if failure else str(exc)
            )
            self._runtime._log("error", f"Failed to start recording on VR X button: {error_text}")
            self._runtime.emit(
                envelope(
                    "recording_error",
                    "middleware",
                    {
                        "recording": False,
                        "error": error_text,
                        "action": "start_failed",
                        **(
                            {"code": failure["code"], "reason": failure["reason"]}
                            if failure
                            else {}
                        ),
                    },
                ),
                ["websocket", "udp"],
            )

    def emergency_stop_for_disk(self, storage_snapshot: dict[str, Any]) -> None:
        """Gracefully stop an active capture when free disk drops below emergency threshold."""
        recorder = self._runtime.recorder
        if recorder is None or not recorder.is_recording():
            return
        reason = str(
            storage_snapshot.get("reason")
            or "磁盘空间严重不足，触发自动停录保护"
        )
        code = str(storage_snapshot.get("code") or "DISK_SPACE_CRITICAL")
        self._runtime._log("error", f"[storage] {reason}")
        try:
            # Select the legacy call shape before invoking stop. A TypeError
            # inside a writer is a real failure, not permission to stop twice.
            stop = recorder.stop
            signature = inspect.signature(stop)
            options = dict(start_export=False, defer_reason=reason, defer_code=code)
            try:
                signature.bind(**options)
            except TypeError:
                options = {"start_export": False}
                try:
                    signature.bind(**options)
                except TypeError:
                    options = {}
            stopped_status = stop(**options)
        except Exception as exc:
            self._runtime._log("error", f"Failed to auto-stop recording on critical disk: {exc}")
            self.notify_stop_failed("磁盘空间不足，自动停录失败，请检查停录状态和原始文件", storage=storage_snapshot)
            return
        self.notify_stopped(stopped_status, storage=storage_snapshot)

    def vr_stop(self) -> None:
        recorder = self._runtime.recorder
        if recorder is not None and getattr(recorder, "corrections", None):
            self._runtime._log("info", "纠正采集使用 Grip 自动分段，X/Y 不结束纠正会话")
            return
        if recorder is None:
            return
        status = recorder.status()
        if not status.get("recording", False) and not status.get("writer_needs_stop"):
            self._runtime._log("info", "VR requested record stop, but not currently recording")
            self._runtime.emit(
                envelope(
                    "recording_status",
                    "middleware",
                    {
                        "recording": False,
                        "action": "not_recording",
                        "message": "Not recording",
                    },
                ),
                ["websocket", "udp"],
            )
            return
        try:
            stopped_status = recorder.stop()
            if stopped_status.get("error"):
                raise RuntimeError(stopped_status["error"])
            self._runtime._log("info", f"Recording stopped by VR Y button: {stopped_status}")
            self.notify_stopped(stopped_status)
        except Exception as exc:
            self._runtime._log("error", f"Failed to stop recording on VR Y button: {exc}")
            self.notify_stop_failed(str(exc))

    def vr_mark(self) -> None:
        recorder = self._runtime.recorder
        if recorder is None:
            return
        try:
            result = recorder.mark_current_or_latest("vr_dual_thumbstick")
            filename = str(result.get("filename", ""))
            message = f"已标记录制文件: {filename}"
            self._runtime._log("info", message)
            self.publish_state(result, ensure_ascii=False)
            self._runtime.emit(
                envelope(
                    "recording_marked",
                    "middleware",
                    {**result, "action": "mark", "message": message},
                ),
                ["websocket", "udp"],
            )
        except Exception as exc:
            self._runtime._log("error", f"Failed to mark recording from VR: {exc}")
            self._runtime.emit(
                envelope(
                    "recording_mark_error",
                    "middleware",
                    {
                        "action": "mark_failed",
                        "error": str(exc),
                        "message": "没有可标记的录制文件",
                    },
                ),
                ["websocket", "udp"],
            )

