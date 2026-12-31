"""录制控制与数据集管理 HTTP 路由。"""
from __future__ import annotations

import asyncio
from datetime import datetime
import errno
import json
import os
from pathlib import Path
import tempfile
import time
from typing import Any
from urllib.parse import quote
from uuid import uuid4

from aiohttp import web

from ..config import ConfigStore
from ..storage_guard import DiskSpaceLowError
from ..uploads.upload_integration import upload_failure, upload_failure_status
from . import recording_readiness
from .recording_controller import (
    RecordingController,
    check_recording_topics,
    start_capture,
    wait_for_recording_topics_ready,
)
from .recording_downloads import register_download_routes

MCAP_MAGIC = b"\x89MCAP0\r\n"
DEFAULT_MAX_MCAP_IMPORT_BYTES = 8 * 1024 * 1024 * 1024


def _resolve_max_mcap_import_bytes(store: ConfigStore) -> int:
    raw = os.environ.get("HC_MAX_MCAP_IMPORT_BYTES", "").strip()
    if raw:
        try:
            val = int(raw)
            if val > 0:
                return val
        except ValueError:
            pass
    cfg_val = store.value.get("recording", {}).get("max_import_bytes")
    if cfg_val is not None:
        try:
            val = int(cfg_val)
            if val > 0:
                return val
        except (TypeError, ValueError):
            pass
    return DEFAULT_MAX_MCAP_IMPORT_BYTES


def _issues_summary_reason(issues: list[dict[str, Any]], *, fallback: str) -> str:
    disk_issue = next((item for item in issues if item.get("kind") == "disk_low"), None)
    if disk_issue is not None:
        return str(disk_issue.get("reason") or "磁盘可用空间不足，已阻断录制")
    has_clock = any(item.get("state") == "clock_skew" for item in issues)
    has_depth_missing = any(item.get("kind") == "depth_missing" for item in issues)
    if has_clock and has_depth_missing:
        return "待录制话题存在时钟域异常与深度流缺失，已阻断录制"
    if has_clock:
        return "待录制话题存在时钟域异常 (header.stamp 与墙钟不一致)，已阻断录制"
    if has_depth_missing:
        return "必选深度图像流缺失或未上线，已阻断录制"
    return fallback


def _validate_mcap_file(path: Path) -> None:
    from mcap.exceptions import McapError
    from mcap.reader import make_reader
    from mcap.stream_reader import StreamReader

    size = path.stat().st_size
    if size < len(MCAP_MAGIC) * 2:
        raise ValueError("MCAP file is too small or truncated")
    with path.open("rb") as handle:
        head = handle.read(len(MCAP_MAGIC))
        if head != MCAP_MAGIC:
            raise ValueError("invalid MCAP header magic")
        handle.seek(size - len(MCAP_MAGIC))
        tail = handle.read(len(MCAP_MAGIC))
        if tail != MCAP_MAGIC:
            raise ValueError("invalid or truncated MCAP footer magic")
        handle.seek(0)
        try:
            summary = make_reader(handle).get_summary()
            if summary is None:
                handle.seek(0)
                next(iter(StreamReader(handle, validate_crcs=True).records), None)
        except (McapError, EOFError, StopIteration, OSError, ValueError) as exc:
            raise ValueError(f"corrupted MCAP structure: {exc}") from exc


def _finalize_temp_mcap(handle: Any, tmp_path: Path, target_path: Path) -> None:
    handle.flush()
    os.fsync(handle.fileno())
    handle.close()
    _validate_mcap_file(tmp_path)
    os.replace(tmp_path, target_path)


def _require_recorder(runtime: Any, text: str = "recorder not available") -> Any:
    if runtime.recorder is None:
        raise web.HTTPServiceUnavailable(text=text)
    return runtime.recorder


def _format_size(total_bytes: int) -> str:
    if total_bytes < 1024:
        return f"{total_bytes} B"
    if total_bytes < 1024 * 1024:
        return f"{total_bytes / 1024:.1f} KB"
    if total_bytes < 1024 * 1024 * 1024:
        return f"{total_bytes / (1024 * 1024):.2f} MB"
    return f"{total_bytes / (1024 * 1024 * 1024):.2f} GB"


async def _stream_zip_archive(
    request: web.Request, archive: Path, content_disposition: str
) -> web.StreamResponse:
    """流式回传临时 ZIP 归档并在结束后清理临时文件。"""
    try:
        response = web.StreamResponse(
            headers={
                "Content-Disposition": content_disposition,
                "Content-Type": "application/zip",
                "Content-Length": str(archive.stat().st_size),
            }
        )
        await response.prepare(request)
        with archive.open("rb") as handle:
            while chunk := await asyncio.to_thread(handle.read, 256 * 1024):
                await response.write(chunk)
        await response.write_eof()
        return response
    finally:
        archive.unlink(missing_ok=True)


def _recording_controller(runtime: Any) -> RecordingController:
    controller = getattr(runtime, "recording_controller", None)
    return controller if controller is not None else RecordingController(runtime)


def register_recording_routes(
    app: web.Application, store: ConfigStore, runtime: Any
) -> None:
    """注册录制预检、启停、数据集列举、导入、下载与批量操作路由。"""

    async def precheck_recording(_request: web.Request) -> web.Response:
        managed = recording_readiness.enabled(runtime)
        summary = {}
        try:
            if managed:
                recording_topics, checked, issues, summary = await asyncio.to_thread(
                    recording_readiness.prepare, runtime
                )
            else:
                if reason := recording_readiness.writer_denial(getattr(runtime, "recorder", None)):
                    raise RuntimeError(reason)
                if runtime.recording_ros is not None:
                    await asyncio.to_thread(runtime.recording_ros.prepare_recording)
                    # 频率统计需要多个样本，在后台预热的同时避免阻塞媒体线程。
                    await asyncio.sleep(1.9)
                subs = store.value.get("ros", {}).get("subscriptions", [])
                recording_topics, checked, issues = check_recording_topics(
                    subs, runtime.topic_health(), detailed=True
                )
        except (RuntimeError, TimeoutError) as exc:
            return web.json_response(
                {"ok": False, "ready": False, "can_force": False, "reason": str(exc), "issues": []},
                status=503,
            )
        storage_fn = getattr(runtime, "storage_status", None)
        storage_snap = (
            await asyncio.to_thread(storage_fn, force=True)
            if callable(storage_fn)
            else None
        )
        if isinstance(storage_snap, dict) and not storage_snap.get("can_record", True):
            issues = [
                {
                    "topic": "disk",
                    "state": "disk_low",
                    "kind": "disk_low",
                    "code": storage_snap.get("code") or "DISK_SPACE_LOW",
                    "reason": storage_snap.get("reason") or "磁盘可用空间不足，已阻断录制",
                },
                *issues,
            ]
        ready = len(issues) == 0 and len(recording_topics) > 0
        can_force = not managed and bool(recording_topics) and not any(
            item.get("kind") == "disk_low" or item.get("state") == "disk_low"
            for item in issues
        )
        return web.json_response(
            {
                **summary,
                "ok": True,
                "ready": ready,
                "can_force": can_force,
                "topic_count": len(recording_topics),
                "topics": checked,
                "issues": issues,
                "storage": storage_snap,
                "reason": (
                    ""
                    if ready
                    else (
                        "未勾选任何录制话题"
                        if not recording_topics and not issues
                        else _issues_summary_reason(
                            issues, fallback=summary.get("reason") or f"{len(issues)} 个待录制话题未达标"
                        )
                    )
                ),
            }
        )

    async def start_recording(request: web.Request) -> web.Response:
        recorder = _require_recorder(runtime, "recorder is not initialized")
        data: dict[str, Any] = {}
        if request.can_read_body:
            try:
                data = await request.json()
            except Exception:
                pass
        readiness: dict[str, Any] | None = None
        managed = recording_readiness.enabled(runtime)
        if reason := recording_readiness.writer_denial(recorder):
            return web.json_response(
                {"ok": False, "can_force": False, "code": "RECORDING_INTERRUPTED", "reason": reason},
                status=409,
            )
        if not managed and runtime.recording_ros is not None:
            try:
                await asyncio.to_thread(runtime.recording_ros.prepare_recording)
                readiness = await asyncio.to_thread(wait_for_recording_topics_ready, runtime)
            except (RuntimeError, TimeoutError) as exc:
                return web.json_response({"ok": False, "reason": str(exc)}, status=503)
        if runtime.platform is None and runtime.upload_error:
            if (data.get("selection") or {}).get("mode", "local") != "local":
                return web.json_response(
                    {
                        "ok": False,
                        "code": "PLATFORM_UNAVAILABLE",
                        "reason": "平台模块尚未安装，可暂不关联平台任务录制到本机",
                    },
                    status=409,
                )
        force = bool(data.get("force", False))
        filename = str(data.get("filename", "")).strip()

        ensure_disk = getattr(recorder, "ensure_disk_space_for_start", None)
        if callable(ensure_disk):
            try:
                await asyncio.to_thread(ensure_disk)
            except DiskSpaceLowError as exc:
                return web.json_response(
                    {
                        "ok": False,
                        "can_force": False,
                        "code": exc.code,
                        "reason": str(exc),
                        "storage": exc.storage,
                    },
                    status=507,
                )

        if not managed and not force:
            subs = store.value.get("ros", {}).get("subscriptions", [])
            recording_topics, _checked, issues = check_recording_topics(
                subs, runtime.topic_health(), detailed=False
            )
            if issues and runtime.recording_ros is not None and any(
                item.get("kind") in {"low_rate", "no_data"} for item in issues
            ):
                settle_deadline = asyncio.get_running_loop().time() + 1.8
                while issues and asyncio.get_running_loop().time() < settle_deadline:
                    await asyncio.sleep(0.25)
                    recording_topics, _checked, issues = check_recording_topics(
                        subs, runtime.topic_health(), detailed=False
                    )
            if not recording_topics:
                return web.json_response(
                    {
                        "ok": False,
                        "can_force": True,
                        "reason": "尚未勾选任何需要录制的话题，请先在下方勾选录制话题",
                        "issues": [{"topic": "none", "reason": "未勾选录制话题"}],
                    },
                    status=400,
                )
            if issues:
                return web.json_response(
                    {
                        "ok": False,
                        "can_force": True,
                        "reason": _issues_summary_reason(
                            issues, fallback="待录制话题未检测到消息或频率未达标"
                        ),
                        "issues": issues,
                    },
                    status=400,
                )

        try:
            if managed:
                path, identity = await asyncio.to_thread(
                    recording_readiness.start_checked, runtime, filename, data.get("selection")
                )
                filename = Path(path).name
            else:
                path, identity = await asyncio.to_thread(
                    start_capture,
                    recorder,
                    filename,
                    runtime.session_profile_metadata,
                    *([data.get("selection")] if runtime.platform is not None else []),
                )
        except recording_readiness.ReadinessError as exc:
            return web.json_response(
                {"ok": False, "can_force": False, "reason": str(exc), "issues": exc.issues,
                 "code": exc.issues[0]["kind"]}, status=exc.status,
            )
        except TimeoutError as exc:
            return web.json_response({"ok": False, "can_force": False, "reason": str(exc)}, status=503)
        except DiskSpaceLowError as exc:
            return web.json_response(
                {
                    "ok": False,
                    "can_force": False,
                    "code": exc.code,
                    "reason": str(exc),
                    "storage": exc.storage,
                },
                status=507,
            )
        except (ValueError, RuntimeError, FileExistsError, ImportError) as exc:
            return web.json_response({"ok": False, "reason": str(exc)}, status=400)
        except Exception as exc:
            failure = upload_failure(exc)
            if failure is None:
                raise
            if managed and failure["code"] in {"RECORDING_ACTIVE", "RECORDING_INTERRUPTED", "RECORDING_REQUEST_CONFLICT"}:
                return web.json_response(failure, status=409)
            return web.json_response(
                failure, status=upload_failure_status(failure["code"])
            )
        outcome = await asyncio.to_thread(
            _recording_controller(runtime).confirm_started, recorder, filename, path, identity
        )
        if outcome in ("stopping", "stop_retry_pending"):
            return web.json_response(
                {"ok": False, "code": "RECORDING_INTERRUPTED", "reason": "上次停录未完成，请检查停录状态"},
                status=409,
            )
        if outcome != "started":
            return web.json_response(
                {"ok": True, "recording": False, "path": path, "replayed": True}
            )
        payload: dict[str, Any] = {"ok": True, "recording": True, "path": path}
        if readiness is not None and not readiness.get("ready", True):
            payload["startup_readiness"] = readiness
        return web.json_response(payload)

    async def stop_recording(_request: web.Request) -> web.Response:
        recorder = _require_recorder(runtime, "recorder is not initialized")
        controller = _recording_controller(runtime)
        try:
            rec_status = await asyncio.to_thread(recorder.stop)
            if rec_status.get("error"):
                raise RuntimeError(rec_status["error"])
        except (OSError, RuntimeError, ValueError) as exc:
            full = isinstance(exc, OSError) and exc.errno in (errno.ENOSPC, getattr(errno, "EDQUOT", errno.ENOSPC))
            reason = "磁盘空间不足，停录未完整保存" if full else "停录未完整保存，请检查录制日志和原始文件"
            payload = controller.notify_stop_failed(reason)
            return web.json_response(
                {"ok": False, "reason": reason, **payload}, status=507 if full else 500
            )
        current = await asyncio.to_thread(controller.notify_stopped, rec_status)
        payload = {"ok": True, "recording": False, "status": rec_status}
        if not current:
            payload["superseded"] = True
        return web.json_response(payload)

    async def get_recording_status(_request: web.Request) -> web.Response:
        if runtime.recorder is None:
            return web.json_response({"recording": False, "enabled": False})
        return web.json_response(await asyncio.to_thread(runtime.recorder.status))

    async def get_recordings(request: web.Request) -> web.Response:
        if runtime.recorder is None:
            return web.json_response(
                {
                    "files": [],
                    "directory": "",
                    "total_count": 0,
                    "total_size_bytes": 0,
                    "total_size_human": "0 B",
                }
            )
        format_filter = request.query.get("format", "all")
        identifier = request.query.get("identifier", "")
        compact = request.query.get("compact") == "1"
        try:
            files, format_counts = await asyncio.gather(
                asyncio.to_thread(
                    runtime.recorder.list_recordings, format_filter, identifier, compact
                ),
                asyncio.to_thread(runtime.recorder.recording_format_counts),
            )
        except ValueError as exc:
            raise web.HTTPBadRequest(text=str(exc)) from exc
        if compact:
            files = [
                {
                    key: value
                    for key, value in item.items()
                    if key not in {"channels", "videos"}
                }
                for item in files
            ]
        total_bytes = sum(f["size_bytes"] for f in files)
        storage_fn = getattr(runtime, "storage_status", None)
        storage_snap = (
            await asyncio.to_thread(storage_fn)
            if callable(storage_fn)
            else None
        )
        return web.json_response(
            {
                "files": files,
                "directory": str(runtime.recorder.directory),
                "total_count": len(files),
                "total_size_bytes": total_bytes,
                "total_size_human": _format_size(total_bytes),
                "format": format_filter,
                "format_counts": format_counts,
                "storage": storage_snap,
            }
        )

    async def get_recording_storage(_request: web.Request) -> web.Response:
        storage_fn = getattr(runtime, "storage_status", None)
        if callable(storage_fn):
            snap = await asyncio.to_thread(storage_fn, force=True)
            return web.json_response({"ok": True, "storage": snap})
        if runtime.recorder is not None and hasattr(runtime.recorder, "storage_status"):
            snap = await asyncio.to_thread(runtime.recorder.storage_status, force=True)
            return web.json_response({"ok": True, "storage": snap})
        return web.json_response({"ok": False, "reason": "storage monitor unavailable"}, status=503)

    async def reclaim_recording_storage(request: web.Request) -> web.Response:
        data: dict[str, Any] = {}
        if request.can_read_body:
            try:
                parsed = await request.json()
                if isinstance(parsed, dict):
                    data = parsed
            except Exception:
                pass
        aggressive = bool(data.get("aggressive", True))
        reclaim_fn = getattr(runtime, "reclaim_storage", None)
        if callable(reclaim_fn):
            result = await asyncio.to_thread(
                reclaim_fn,
                aggressive=aggressive,
                manual=True,
                reason="manual_api",
            )
            return web.json_response(result)
        monitor = getattr(runtime.recorder, "storage_monitor", None) if runtime.recorder else None
        if monitor is not None:
            result = await asyncio.to_thread(
                monitor.reclaim,
                aggressive=aggressive,
                manual=True,
                reason="manual_api",
            )
            return web.json_response(result)
        return web.json_response({"ok": False, "reason": "storage monitor unavailable"}, status=503)

    async def import_mcap_file(request: web.Request) -> web.Response:
        if not request.can_read_body:
            raise web.HTTPBadRequest(text="multipart form data required")
        reader = await request.multipart()
        from ..host_state import resolve_runtime_path

        rec_dir = (
            runtime.recorder.directory
            if runtime.recorder
            else resolve_runtime_path("runtime/topic_recordings", store.path.parent)
        )
        rec_dir.mkdir(parents=True, exist_ok=True)
        max_bytes = _resolve_max_mcap_import_bytes(store)
        uploaded_name = ""
        while True:
            field = await reader.next()
            if field is None:
                break
            if field.name in {"file", "archive"}:
                raw_name = Path(field.filename or "imported.mcap").name.lstrip(".")
                if not raw_name or raw_name in {".", ".."}:
                    raw_name = "imported.mcap"
                if not raw_name.endswith(".mcap"):
                    raw_name += ".mcap"

                tmp_path: Path | None = None
                handle: Any = None
                try:
                    tmp_file = tempfile.NamedTemporaryFile(
                        mode="wb",
                        prefix=".import-",
                        suffix=".mcap.part",
                        dir=rec_dir,
                        delete=False,
                    )
                    tmp_path = Path(tmp_file.name)
                    handle = tmp_file

                    head_buf = bytearray()
                    total_bytes = 0
                    while chunk := await field.read_chunk(256 * 1024):
                        if total_bytes + len(chunk) > max_bytes:
                            raise web.HTTPRequestEntityTooLarge(
                                max_size=max_bytes,
                                actual_size=total_bytes + len(chunk),
                                text=f"MCAP file exceeds maximum size limit ({max_bytes} bytes)",
                            )
                        if len(head_buf) < len(MCAP_MAGIC):
                            need = len(MCAP_MAGIC) - len(head_buf)
                            head_buf.extend(chunk[:need])
                            if len(head_buf) >= len(MCAP_MAGIC) and bytes(head_buf) != MCAP_MAGIC:
                                raise web.HTTPBadRequest(text="invalid MCAP magic header")
                        await asyncio.to_thread(handle.write, chunk)
                        total_bytes += len(chunk)

                    if total_bytes < len(MCAP_MAGIC) * 2 or bytes(head_buf) != MCAP_MAGIC:
                        raise web.HTTPBadRequest(text="invalid or truncated MCAP file")

                    target_path = rec_dir / raw_name
                    if target_path.exists():
                        target_path = rec_dir / f"{target_path.stem}_{int(time.time())}.mcap"
                        if target_path.exists():
                            target_path = rec_dir / f"{Path(raw_name).stem}_{uuid4().hex[:8]}.mcap"
                    try:
                        await asyncio.to_thread(_finalize_temp_mcap, handle, tmp_path, target_path)
                    except (ValueError, OSError) as exc:
                        raise web.HTTPBadRequest(text=f"invalid MCAP file: {exc}") from exc
                    handle = None
                    tmp_path = None
                    uploaded_name = target_path.name
                finally:
                    if handle is not None:
                        try:
                            handle.close()
                        except OSError:
                            pass
                    if tmp_path is not None:
                        try:
                            await asyncio.to_thread(tmp_path.unlink, missing_ok=True)
                        except OSError:
                            pass

        if not uploaded_name:
            raise web.HTTPBadRequest(text="no file uploaded")
        return web.json_response({"ok": True, "filename": uploaded_name}, status=201)

    async def download_recording(request: web.Request) -> web.StreamResponse:
        from .recording_datasets import archive_dataset, archive_datasets, resolve_dataset
        from .takeover_log import takeover_file

        recorder = _require_recorder(runtime)
        identifier = request.match_info["filename"]
        try:
            target = resolve_dataset(recorder.directory, identifier)
        except (ValueError, FileNotFoundError) as exc:
            raise web.HTTPNotFound(text=str(exc)) from exc
        if target.is_file():
            if recorder.is_recording() and recorder.path == target:
                raise web.HTTPConflict(text="recording is still being written")
            if request.query.get("with_tags") != "1" or not takeover_file(target):
                return web.FileResponse(
                    target,
                    headers={
                        "Content-Disposition": f"attachment; filename*=UTF-8''{quote(target.name)}",
                        "Content-Type": "application/octet-stream",
                    },
                )
        try:
            if target.is_file():
                archive = await asyncio.to_thread(
                    archive_datasets, target.parent, [identifier]
                )
            else:
                archive = await asyncio.to_thread(archive_dataset, target)
        except ValueError as exc:
            raise web.HTTPBadRequest(text=str(exc)) from exc
        return await _stream_zip_archive(
            request,
            archive,
            f"attachment; filename*=UTF-8''{quote(target.name + '.zip')}",
        )

    async def get_dataset_video(request: web.Request) -> web.FileResponse:
        from .recording_datasets import dataset_video, resolve_dataset

        recorder = _require_recorder(runtime)
        identifier = request.match_info["filename"]
        if not identifier.startswith(("lerobot:", "bundle:")):
            raise web.HTTPNotFound(text="not a LeRobot dataset")
        try:
            target = resolve_dataset(recorder.directory, identifier)
            video = dataset_video(target, request.query.get("path", ""))
        except (ValueError, FileNotFoundError) as exc:
            raise web.HTTPNotFound(text=str(exc)) from exc
        content_type = "video/x-matroska" if video.suffix == ".mkv" else "video/mp4"
        headers = {"Content-Type": content_type}
        if video.suffix == ".mkv":
            headers["Content-Disposition"] = f"attachment; filename*=UTF-8''{quote(video.name)}"
        return web.FileResponse(video, headers=headers)

    async def delete_recording(request: web.Request) -> web.Response:
        recorder = _require_recorder(runtime)
        filename = request.match_info["filename"]
        try:
            await asyncio.to_thread(recorder.delete_recording, filename)
            return web.json_response({"ok": True, "deleted": filename})
        except FileNotFoundError as exc:
            raise web.HTTPNotFound(text=str(exc)) from exc
        except ValueError as exc:
            raise web.HTTPBadRequest(text=str(exc)) from exc
        except Exception as exc:
            failure = upload_failure(exc)
            if failure is None:
                raise
            return web.json_response(
                failure, status=upload_failure_status(failure["code"])
            )

    async def update_recording(request: web.Request) -> web.Response:
        from .dataset_metadata import RecordingConflictError

        recorder = _require_recorder(runtime)
        identifier = request.match_info["filename"]
        if not request.can_read_body:
            return web.json_response({"ok": False, "error": "缺少请求体"}, status=400)
        try:
            data = await request.json()
        except Exception:
            return web.json_response({"ok": False, "error": "请求体不是有效的 JSON"}, status=400)
        if not isinstance(data, dict):
            return web.json_response({"ok": False, "error": "请求体必须为 JSON 对象"}, status=400)

        requested_name = data.get("filename")
        normalized_requested = requested_name.strip() if isinstance(requested_name, str) else ""
        if normalized_requested and identifier.endswith((".mcap", ".jsonl")) and not normalized_requested.endswith(Path(identifier).suffix):
            normalized_requested += Path(identifier).suffix
        if (
            normalized_requested
            and normalized_requested != identifier
            and runtime.player is not None
        ):
            replay_status = runtime.player.status()
            if (
                replay_status.get("is_active")
                or replay_status.get("state") in {"playing", "paused"}
            ) and replay_status.get("filename") == identifier:
                return web.json_response(
                    {"ok": False, "error": "文件正在重放中，请先停止重放后再重命名"},
                    status=409,
                )

        try:
            result = await asyncio.to_thread(recorder.update_recording, identifier, data)
            return web.json_response(result)
        except FileNotFoundError as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=404)
        except (FileExistsError, RecordingConflictError) as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=409)
        except ValueError as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=400)
        except Exception as exc:
            failure = upload_failure(exc)
            if failure is None:
                raise
            return web.json_response(
                failure, status=upload_failure_status(failure["code"])
            )

    async def batch_update_recordings(request: web.Request) -> web.Response:
        from .dataset_metadata import validate_metadata_updates

        recorder = _require_recorder(runtime)
        if not request.can_read_body:
            return web.json_response({"ok": False, "error": "缺少请求体"}, status=400)
        try:
            data = await request.json()
        except Exception:
            return web.json_response({"ok": False, "error": "请求体不是有效的 JSON"}, status=400)
        if not isinstance(data, dict):
            return web.json_response({"ok": False, "error": "请求体必须为 JSON 对象"}, status=400)

        raw_filenames = data.get("filenames")
        updates = data.get("updates")
        if not isinstance(raw_filenames, list) or not raw_filenames or len(raw_filenames) > 1000:
            return web.json_response({"ok": False, "error": "请选择 1–1000 个数据集"}, status=400)
        if not isinstance(updates, dict) or not updates:
            return web.json_response({"ok": False, "error": "请至少指定一项需要修改的内容"}, status=400)
        if "filename" in updates:
            return web.json_response({"ok": False, "error": "批量修改不支持重命名文件名"}, status=400)
        try:
            validate_metadata_updates(updates)
        except ValueError as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=400)

        filenames = list(dict.fromkeys(str(name) for name in raw_filenames if isinstance(name, str) and name))
        updated = []
        failed = []
        for fname in filenames:
            try:
                res = await asyncio.to_thread(recorder.update_recording, fname, updates)
                updated.append(res["id"])
            except Exception as exc:
                failure = upload_failure(exc)
                failed.append(
                    {
                        "filename": fname,
                        "error": str(exc),
                        **(
                            {"code": failure["code"], "reason": failure["reason"]}
                            if failure
                            else {}
                        ),
                    }
                )
        return web.json_response({"ok": True, "updated": updated, "failed": failed})

    async def batch_delete_recordings(request: web.Request) -> web.Response:
        recorder = _require_recorder(runtime)
        data = await request.json() if request.can_read_body else {}
        filenames = list(data.get("filenames", []))
        deleted = []
        failed = []
        for fname in filenames:
            try:
                await asyncio.to_thread(recorder.delete_recording, fname)
                deleted.append(fname)
            except Exception as exc:
                failure = upload_failure(exc)
                failed.append(
                    {
                        "filename": fname,
                        "error": str(exc),
                        **(
                            {"code": failure["code"], "reason": failure["reason"]}
                            if failure
                            else {}
                        ),
                    }
                )
        return web.json_response({"ok": True, "deleted": deleted, "failed": failed})

    async def batch_convert_lerobot(request: web.Request) -> web.Response:
        recorder = _require_recorder(runtime)
        data = await request.json() if request.can_read_body else {}
        try:
            result = await asyncio.to_thread(
                recorder.convert_recordings_to_lerobot,
                data.get("filenames"),
                data.get("training_schema", "auto"),
                data.get("record_hands"),
            )
            return web.json_response(
                result, status=202 if result.get("accepted") else 200
            )
        except (ValueError, RuntimeError, FileNotFoundError) as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=400)

    async def batch_download_recordings(request: web.Request) -> web.StreamResponse:
        from .recording_datasets import archive_datasets, validate_download_selection

        recorder = _require_recorder(runtime)
        if request.content_type == "application/json":
            data = await request.json() if request.can_read_body else {}
            filenames = data.get("filenames") if isinstance(data, dict) else None
        else:
            form = await request.post()
            try:
                filenames = json.loads(str(form.get("filenames", "[]")))
            except (TypeError, ValueError):
                filenames = None
        try:
            filenames = validate_download_selection(filenames)
            if (
                recorder.is_recording()
                and recorder.path is not None
                and recorder.path.name in filenames
            ):
                raise web.HTTPConflict(text="recording is still being written")
            archive = await asyncio.to_thread(
                archive_datasets, recorder.directory, filenames
            )
        except (ValueError, FileNotFoundError) as exc:
            raise web.HTTPBadRequest(text=str(exc)) from exc
        return await _stream_zip_archive(
            request,
            archive,
            f'attachment; filename="hc-datasets-{datetime.now().strftime("%Y%m%d-%H%M%S")}.zip"',
        )

    app.router.add_post("/api/recording/precheck", precheck_recording)
    app.router.add_get("/api/recording/precheck", precheck_recording)
    app.router.add_post("/api/recording/start", start_recording)
    app.router.add_post("/api/recording/stop", stop_recording)
    app.router.add_get("/api/recording/status", get_recording_status)
    app.router.add_get("/api/recording/storage", get_recording_storage)
    app.router.add_post("/api/recording/storage/reclaim", reclaim_recording_storage)
    app.router.add_get("/api/recordings", get_recordings)
    app.router.add_post("/api/recordings/upload", import_mcap_file)
    register_download_routes(app, lambda: runtime.recorder)
    app.router.add_get("/api/recordings/{filename}/download", download_recording)
    app.router.add_get("/api/recordings/{filename}/video", get_dataset_video)
    app.router.add_patch("/api/recordings/{filename}", update_recording)
    app.router.add_delete("/api/recordings/{filename}", delete_recording)
    app.router.add_post("/api/recordings/batch-metadata", batch_update_recordings)
    app.router.add_post("/api/recordings/batch-delete", batch_delete_recordings)
    app.router.add_post("/api/recordings/batch-convert-lerobot", batch_convert_lerobot)
    app.router.add_post("/api/recordings/batch-download", batch_download_recordings)

