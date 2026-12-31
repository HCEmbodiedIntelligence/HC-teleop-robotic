"""Resumable upload job queue, dataset file staging, and background worker dispatcher."""
from __future__ import annotations

from contextlib import ExitStack
import copy
import errno
import logging
import os
from pathlib import Path
import stat
import tempfile
import threading
import time
from typing import Any
from uuid import uuid4

from ...recording.recording_datasets import (
    archive_dataset,
    dataset_files,
    file_identity,
    resolve_dataset,
)
from ...recording.recording_readiness import dataset_local_only
from ...recording.takeover_log import takeover_file, takeover_path
from .base import (
    StorageError,
    StorageProvider,
    UploadCancelled,
    join_remote_path,
    normalize_remote_path,
)
from .jobs_store import _iso_now, _parse_iso_ts

logger = logging.getLogger(__name__)


def _detect_dataset_meta(identifier: str, target_path: Path) -> tuple[str, str]:
    if identifier.startswith("lerobot:"):
        return target_path.name, "LeRobot"
    if identifier.startswith("bundle:"):
        return target_path.name, "CAPTURE_BUNDLE"
    return target_path.name, "MCAP"


def _pin_sources(job, stack: ExitStack) -> dict[str, Path]:
    """Keep one verified inode per auto-upload source across provider reopens."""
    files = job["files"]
    pinned = {}
    if not any(entry.get("sealed_identity") for entry in files):
        return pinned
    # Providers use the original extension and may reopen after remote I/O.
    # A private alias keeps those paths stable without copying large MCAPs.
    directory = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="hc-upload-")))
    for entry in files:
        path = Path(entry["local_path"])
        try:
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        except OSError as exc:
            if exc.errno in (errno.ENOENT, errno.ENOTDIR):
                raise StorageError("LOCAL_FILE_MISSING", "录制文件已移除", retryable=False) from exc
            if exc.errno == errno.ELOOP:
                raise StorageError("LOCAL_FILE_CHANGED", "录制文件已更换", retryable=False) from exc
            raise
        stack.callback(os.close, fd)
        info = os.fstat(fd)
        expected = entry.get("sealed_identity")
        matches = file_identity(info) == expected
        if expected is None and len(files) == 2 and entry is files[1]:
            # The first receipt format covered only the MCAP. An old companion
            # must match its recorded size and predate the persisted job.
            primary = Path(files[0]["local_path"])
            created_us = round(_parse_iso_ts(job["created_at"]) * 1_000_000)
            matches = (primary.suffix == ".mcap" and path == takeover_path(primary)
                       and stat.S_ISREG(info.st_mode) and info.st_size == entry["size"] and info.st_ctime_ns // 1000 <= created_us)
        if not matches:
            raise StorageError("LOCAL_FILE_CHANGED", "录制文件已更换，请重新确认上传内容", retryable=False)
        alias = directory / path.name
        alias.symlink_to(f"/proc/self/fd/{fd}")
        pinned[str(path)] = alias
    return pinned


class StorageJobQueueMixin:
    """Enqueue, pause/resume/cancel, and execute multi-file resumable storage upload jobs."""

    def _public_job(self, job: dict[str, Any]) -> dict[str, Any]:
        total = int(job.get("total_bytes") or 0)
        uploaded = int(job.get("uploaded_bytes") or 0)
        if job["state"] == "completed":
            percent = 100
        elif total > 0:
            percent = max(
                0,
                min(99 if job["state"] != "completed" else 100, int(uploaded * 100 / total)),
            )
        else:
            percent = 0
        return {
            "id": job["id"],
            "dataset_id": job["dataset_id"],
            "dataset_name": job["dataset_name"],
            "dataset_format": job["dataset_format"],
            "target_id": job["target_id"],
            "target_name": job["target_name"],
            "provider": job["provider"],
            "remote_dir": job["remote_dir"],
            "remote_path": job["remote_path"],
            "upload_mode": job["upload_mode"],
            "state": job["state"],
            "percent": percent,
            "total_files": job["total_files"],
            "completed_files": job["completed_files"],
            "current_file": job.get("current_file", ""),
            "total_bytes": total,
            "uploaded_bytes": uploaded,
            "speed_bps": int(job.get("speed_bps") or 0),
            "error": job.get("error", ""),
            "error_code": job.get("error_code", ""),
            "retryable": bool(job.get("retryable", True)),
            "created_at": job.get("created_at", ""),
            "started_at": job.get("started_at", ""),
            "completed_at": job.get("completed_at", ""),
            "updated_at": job.get("updated_at", ""),
        }

    def list_jobs(self) -> list[dict[str, Any]]:
        with self._lock:
            ordered = sorted(
                self._jobs.values(),
                key=lambda item: item.get("created_at", ""),
                reverse=True,
            )
            return [self._public_job(item) for item in ordered]

    def enqueue(
        self,
        datasets: list[str] | str,
        *,
        target_id: str | None = None,
        remote_dir: str | None = None,
        upload_mode: str | None = None,
        _expected_files: dict[str, list[int]] | None = None,
    ) -> dict[str, Any]:
        items = [datasets] if isinstance(datasets, str) else list(datasets or [])
        if not items or not all(isinstance(i, str) and i.strip() for i in items):
            raise StorageError("DATASET_REQUIRED", "请至少选择一个本地数据集")
        if len(items) > 200:
            raise StorageError("BATCH_TOO_LARGE", "单次批量入队最多 200 个数据集")

        with self._lock:
            if not self._state["settings"].get("enabled", False):
                raise StorageError("UPLOAD_DISABLED", "上传总开关已关闭，请先开启上传功能", status=409)
            tid = target_id or self._state["settings"].get("default_target_id")
            if not tid or tid not in self._state["targets"]:
                raise StorageError("TARGET_REQUIRED", "请先添加并选择上传目标", status=409)
            target_rec = self._state["targets"][tid]
            target_cfg = target_rec.get("config") or {}
            resolved_dir = normalize_remote_path(
                remote_dir if remote_dir not in (None, "") else str(target_cfg.get("base_path") or "/"),
                leading_slash=True,
            )
            mode = upload_mode or self._state["settings"].get("default_upload_mode", "preserve_tree")
            if mode not in ("preserve_tree", "zip_archive"):
                raise StorageError("UPLOAD_MODE_INVALID", "上传方式无效")

        created: list[dict[str, Any]] = []
        failed: list[dict[str, Any]] = []
        for raw_id in items:
            identifier = raw_id.strip()
            try:
                local_target = resolve_dataset(self.data_directory, identifier)
            except (ValueError, FileNotFoundError) as exc:
                failed.append({"dataset_id": identifier, "error": str(exc)})
                continue
            if dataset_local_only(local_target):
                failed.append({"dataset_id": identifier, "error": "模拟或锁定观测数据只能保存在本机"})
                continue
            ds_name, ds_format = _detect_dataset_meta(identifier, local_target)
            file_entries: list[dict[str, Any]] = []
            if mode == "zip_archive" and local_target.is_dir():
                total_bytes = sum(p.stat().st_size for p in dataset_files(local_target))
                remote_path = join_remote_path(resolved_dir, ds_name + ".zip", leading_slash=True)
                file_entries.append(
                    {
                        "relative_path": ds_name + ".zip",
                        "local_path": "",  # created dynamically during upload
                        "size": total_bytes,
                        "done": False,
                        "checkpoint": {},
                        "remote_path": remote_path,
                    }
                )
            elif local_target.is_file():
                fsize = local_target.stat().st_size
                remote_path = join_remote_path(resolved_dir, local_target.name, leading_slash=True)
                file_entries.append(
                    {
                        "relative_path": local_target.name,
                        "local_path": str(local_target),
                        "size": fsize,
                        "done": False,
                        "checkpoint": {},
                        "remote_path": remote_path,
                    }
                )
                sidecar = takeover_file(local_target)
                if sidecar and sidecar.is_file():
                    file_entries.append(
                        {
                            "relative_path": sidecar.name,
                            "local_path": str(sidecar),
                            "size": sidecar.stat().st_size,
                            "done": False,
                            "checkpoint": {},
                            "remote_path": join_remote_path(
                                resolved_dir, sidecar.name, leading_slash=True
                            ),
                        }
                    )
                total_bytes = sum(e["size"] for e in file_entries)
            else:
                files = dataset_files(local_target)
                if not files:
                    failed.append({"dataset_id": identifier, "error": "数据集目录为空"})
                    continue
                remote_path = join_remote_path(resolved_dir, ds_name, leading_slash=True)
                for fpath in files:
                    rel = fpath.relative_to(local_target).as_posix()
                    file_entries.append(
                        {
                            "relative_path": rel,
                            "local_path": str(fpath),
                            "size": fpath.stat().st_size,
                            "done": False,
                            "checkpoint": {},
                            "remote_path": join_remote_path(remote_path, rel, leading_slash=True),
                        }
                    )
                total_bytes = sum(e["size"] for e in file_entries)

            now = _iso_now()
            job_id = uuid4().hex[:12]
            job = {
                "id": job_id,
                "dataset_id": identifier,
                "dataset_name": ds_name,
                "dataset_format": ds_format,
                "target_id": tid,
                "target_name": target_rec["name"],
                "provider": target_rec["provider"],
                "remote_dir": resolved_dir,
                "remote_path": remote_path,
                "upload_mode": mode,
                "state": "queued",
                "total_files": len(file_entries),
                "completed_files": 0,
                "current_file": "",
                "total_bytes": total_bytes,
                "uploaded_bytes": 0,
                "speed_bps": 0,
                "files": file_entries,
                "error": "",
                "error_code": "",
                "retryable": True,
                "created_at": now,
                "started_at": "",
                "completed_at": "",
                "updated_at": now,
            }
            with self._lock:
                # A stop receipt may have waited behind another job. Resolve
                # its name again only if the original file still owns it.
                if _expected_files is not None:
                    names = {raw_id}
                    sidecar = takeover_path(local_target).name
                    if sidecar in _expected_files:
                        names.add(sidecar)
                    try:
                        actual = {
                            f["relative_path"]: file_identity(Path(f["local_path"]).lstat())
                            for f in file_entries
                        }
                    except OSError:
                        actual = {}
                    if actual != {name: _expected_files.get(name) for name in names}:
                        failed.append({"dataset_id": identifier, "error": "录制文件已更换或移除"})
                        continue
                    for entry in file_entries:
                        entry["sealed_identity"] = actual[entry["relative_path"]]
                    # Deduplicate a repeated receipt atomically. A genuinely new
                    # same-name capture gets its own remote directory.
                    previous = [
                        other for other in self._jobs.values()
                        if other["target_id"] == tid and other["dataset_id"] == identifier
                    ]
                    if any(other["state"] in ("queued", "uploading", "paused", "completed")
                           and other.get("files") and other["files"][0].get("sealed_identity") == actual[raw_id]
                           for other in previous):
                        continue
                    if previous:
                        folder = join_remote_path(resolved_dir, "capture-" + job_id)
                        job["remote_dir"] = folder
                        for entry in file_entries:
                            entry["remote_path"] = join_remote_path(folder, entry["relative_path"])
                        job["remote_path"] = file_entries[0]["remote_path"]
                self._jobs[job_id] = job
                self._prune_terminal_jobs_locked()
                self._save_job_locked(job)
                created.append(self._public_job(job))

        if created:
            self._wake.set()
        return {"ok": not failed, "jobs": created, "failed": failed}

    def enqueue_if_auto(
        self, identifiers: list[str], *, expected_files: dict[str, list[int]] | None = None
    ) -> list[dict[str, Any]]:
        """Auto-enqueue newly finalized local recordings if auto_upload is active."""
        with self._lock:
            settings = self._state["settings"]
            if not (
                settings.get("enabled", False)
                and settings.get("auto_upload", False)
                and settings.get("default_target_id") in self._state["targets"]
            ):
                return []
            target_id = settings["default_target_id"]
            existing = {
                job["dataset_id"]
                for job in self._jobs.values()
                if job["target_id"] == target_id
                and job["state"] in ("queued", "uploading", "paused", "completed")
            }
        fresh = [ident for ident in identifiers if ident and (expected_files is not None or ident not in existing)]
        if not fresh:
            return []
        try:
            res = self.enqueue(fresh, target_id=target_id, _expected_files=expected_files)
            return res.get("jobs", [])
        except StorageError as exc:
            logger.warning("Auto-upload skipped: %s", exc.message)
            return []

    def pause_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] == "queued":
                job["state"] = "paused"
                job["updated_at"] = _iso_now()
                self._save_job_locked(job)
            elif job["state"] == "uploading":
                ctrl = self._active.get(job_id)
                if ctrl:
                    ctrl["pause"].set()
            return self._public_job(job)

    def resume_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] in ("paused", "failed", "cancelled"):
                job["state"] = "queued"
                job["error"] = ""
                job["error_code"] = ""
                job["updated_at"] = _iso_now()
                self._save_job_locked(job)
                self._wake.set()
            return self._public_job(job)

    def retry_job(self, job_id: str) -> dict[str, Any]:
        return self.resume_job(job_id)

    def cancel_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] in ("queued", "paused", "failed"):
                job["state"] = "cancelled"
                job["speed_bps"] = 0
                job["updated_at"] = _iso_now()
                self._save_job_locked(job)
                self._prune_terminal_jobs_locked()
            elif job["state"] == "uploading":
                ctrl = self._active.get(job_id)
                if ctrl:
                    ctrl["cancel"].set()
            return self._public_job(job)

    def delete_job(self, job_id: str) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise StorageError("JOB_NOT_FOUND", "上传任务不存在", status=404)
            if job["state"] in ("queued", "uploading"):
                raise StorageError("JOB_ACTIVE", "请先取消或暂停进行中的任务再删除", status=409)
            del self._jobs[job_id]
            self._delete_job_rows([job_id])
            return {"ok": True, "deleted": job_id}

    def clear_finished_jobs(self) -> dict[str, Any]:
        with self._lock:
            removable = [
                jid
                for jid, job in self._jobs.items()
                if job["state"] in ("completed", "cancelled", "failed")
            ]
            for jid in removable:
                del self._jobs[jid]
            self._delete_job_rows(removable)
            return {"ok": True, "removed": len(removable)}

    def _dispatch_loop(self) -> None:
        while not self._stop.is_set():
            self._wake.wait(timeout=1.0)
            self._wake.clear()
            if self._stop.is_set():
                break
            with self._lock:
                if not self._state["settings"].get("enabled", False):
                    continue
                max_conc = int(self._state["settings"].get("max_concurrency", 2))
                done_ids = [
                    jid for jid, ctrl in self._active.items() if not ctrl["thread"].is_alive()
                ]
                for jid in done_ids:
                    self._active.pop(jid, None)
                slots = max(0, max_conc - len(self._active))
                if slots <= 0:
                    continue
                queued = sorted(
                    (j for j in self._jobs.values() if j["state"] == "queued"),
                    key=lambda item: item.get("created_at", ""),
                )
                for job in queued[:slots]:
                    job_id = job["id"]
                    job["state"] = "uploading"
                    if not job.get("started_at"):
                        job["started_at"] = _iso_now()
                    job["error"] = ""
                    job["error_code"] = ""
                    job["updated_at"] = _iso_now()
                    cancel_ev = threading.Event()
                    pause_ev = threading.Event()
                    thread = threading.Thread(
                        target=self._run_job,
                        args=(job_id, cancel_ev, pause_ev),
                        name=f"hc-upload-{job_id[:6]}",
                        daemon=True,
                    )
                    self._active[job_id] = {
                        "cancel": cancel_ev,
                        "pause": pause_ev,
                        "thread": thread,
                    }
                    self._save_job_locked(job)
                    thread.start()

    def _run_job(
        self,
        job_id: str,
        cancel_event: threading.Event,
        pause_event: threading.Event,
    ) -> None:
        temp_archive: Path | None = None
        provider: StorageProvider | None = None
        sources = ExitStack()
        try:
            with self._lock:
                job = self._jobs.get(job_id)
                if job is None:
                    return
                target_id = job["target_id"]
                upload_mode = job["upload_mode"]
                dataset_id = job["dataset_id"]
                remote_dir = job["remote_dir"]
            pinned = _pin_sources(job, sources)
            provider = self._build_provider(target_id)

            if not pinned and upload_mode == "zip_archive":
                local_target = resolve_dataset(self.data_directory, dataset_id)
                if local_target.is_dir():
                    temp_archive = archive_dataset(local_target)
                    with self._lock:
                        job = self._jobs[job_id]
                        job["files"][0]["local_path"] = str(temp_archive)
                        job["files"][0]["size"] = temp_archive.stat().st_size
                        job["total_bytes"] = temp_archive.stat().st_size
                        self._save_job_locked(job)

            if provider.spec.capabilities.mkdir and remote_dir and remote_dir != "/":
                provider.ensure_dir(remote_dir)

            last_speed_t = time.monotonic()
            last_speed_bytes = 0
            with self._lock:
                done_prefix_bytes = sum(
                    int(f["size"]) for f in self._jobs[job_id]["files"] if f.get("done")
                )
                last_speed_bytes = done_prefix_bytes

            with self._lock:
                file_count = len(self._jobs[job_id]["files"])

            for index in range(file_count):
                if cancel_event.is_set():
                    raise UploadCancelled("上传任务已取消", paused=False)
                if pause_event.is_set():
                    raise UploadCancelled("上传任务已暂停", paused=True)

                with self._lock:
                    job = self._jobs[job_id]
                    entry = job["files"][index]
                    if entry.get("done"):
                        continue
                    local_path = pinned.get(entry["local_path"]) or Path(entry["local_path"])
                    remote_file_path = entry["remote_path"]
                    checkpoint = copy.deepcopy(entry.get("checkpoint") or {})
                    job["current_file"] = entry["relative_path"]
                    job["updated_at"] = _iso_now()
                    done_prefix_bytes = sum(
                        int(f["size"]) for f in job["files"] if f.get("done")
                    )

                if not local_path.is_file():
                    raise StorageError(
                        "LOCAL_FILE_MISSING",
                        f"本地文件不存在：{entry['relative_path']}",
                        retryable=False,
                    )

                def save_ckpt(ckpt: dict[str, Any], idx: int = index) -> None:
                    snapshot = None
                    with self._lock:
                        current_job = self._jobs.get(job_id)
                        if current_job is not None:
                            current_job["files"][idx]["checkpoint"] = copy.deepcopy(ckpt)
                            current_job["updated_at"] = _iso_now()
                            snapshot = copy.deepcopy(current_job)
                    if snapshot is not None:
                        self._upsert_job_row(snapshot)

                def on_progress(file_sent: int, _file_total: int) -> None:
                    nonlocal last_speed_t, last_speed_bytes
                    total_sent = done_prefix_bytes + file_sent
                    now_t = time.monotonic()
                    dt = now_t - last_speed_t
                    with self._lock:
                        current_job = self._jobs.get(job_id)
                        if current_job is None:
                            return
                        current_job["uploaded_bytes"] = min(
                            int(current_job["total_bytes"]), total_sent
                        )
                        if dt >= 0.3:
                            delta = max(0, total_sent - last_speed_bytes)
                            current_job["speed_bps"] = int(delta / dt)
                            last_speed_t = now_t
                            last_speed_bytes = total_sent
                        current_job["updated_at"] = _iso_now()

                provider.upload_file(
                    local_path,
                    remote_file_path,
                    progress_cb=on_progress,
                    cancel_event=cancel_event,
                    pause_event=pause_event,
                    checkpoint=checkpoint,
                    save_checkpoint=save_ckpt,
                )

                with self._lock:
                    job = self._jobs[job_id]
                    job["files"][index]["done"] = True
                    job["files"][index]["checkpoint"] = {}
                    job["completed_files"] = sum(1 for f in job["files"] if f.get("done"))
                    job["uploaded_bytes"] = sum(
                        int(f["size"]) for f in job["files"] if f.get("done")
                    )
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)

            with self._lock:
                job = self._jobs[job_id]
                job["state"] = "completed"
                job["uploaded_bytes"] = job["total_bytes"]
                job["completed_files"] = job["total_files"]
                job["current_file"] = ""
                job["speed_bps"] = 0
                job["completed_at"] = _iso_now()
                job["updated_at"] = job["completed_at"]
                self._save_job_locked(job)
                self._prune_terminal_jobs_locked()
            self._emit("storage_job_completed", {"job_id": job_id})

        except UploadCancelled as exc:
            with self._lock:
                job = self._jobs.get(job_id)
                if job is not None:
                    job["state"] = "paused" if exc.paused else "cancelled"
                    job["speed_bps"] = 0
                    job["error"] = exc.message if exc.paused else ""
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)
                    self._prune_terminal_jobs_locked()
        except StorageError as exc:
            logger.warning("Storage upload job %s failed (%s): %s", job_id, exc.code, exc.message)
            with self._lock:
                job = self._jobs.get(job_id)
                if job is not None:
                    job["state"] = "failed"
                    job["speed_bps"] = 0
                    job["error"] = exc.message
                    job["error_code"] = exc.code
                    job["retryable"] = exc.retryable
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)
                    self._prune_terminal_jobs_locked()
        except Exception as exc:
            logger.exception("Unexpected error in storage upload job %s", job_id)
            with self._lock:
                job = self._jobs.get(job_id)
                if job is not None:
                    job["state"] = "failed"
                    job["speed_bps"] = 0
                    job["error"] = f"上传异常：{exc}"
                    job["error_code"] = "UPLOAD_INTERNAL_ERROR"
                    job["retryable"] = True
                    job["updated_at"] = _iso_now()
                    self._save_job_locked(job)
                    self._prune_terminal_jobs_locked()
        finally:
            sources.close()
            if provider is not None and hasattr(provider, "close"):
                try:
                    provider.close()
                except Exception:
                    pass
            if temp_archive is not None:
                try:
                    temp_archive.unlink(missing_ok=True)
                except OSError:
                    pass
            with self._lock:
                self._active.pop(job_id, None)
            self._wake.set()
