from __future__ import annotations

from copy import deepcopy
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import threading
from typing import Any
from uuid import uuid4

from .background_process import background_environment
from .mcap_schema_inspect import (
    _index_mcap_files,
    _inspection_cache_path,
    _metadata_fields,
    _write_inspection_cache,
)
from .mcap_writer_worker import _counter_get
from .takeover_log import read_dagger_info, takeover_path


class TopicRecorderCatalogMixin:
    """LeRobot export workers, dataset catalog inspection, marking, rename, and deletion."""

    def convert_recordings_to_lerobot(self, identifiers, training_schema="auto", record_hands=None):
        """Validate and enqueue a sequential, detached historical conversion batch."""
        from . import topic_recorder as _tr
        from .export_progress import progress_path, read_progress
        from .lerobot_export import ensure_export_available
        from .recording_datasets import resolve_dataset
        from .recording_grips import HAND_COMMANDS, SIDES, hand_selection, hand_selection_label

        if training_schema not in ("auto", "shared"):
            raise ValueError("training_schema must be auto or shared")
        hands = self.record_hands if record_hands is None else record_hands
        if hands is None:
            inferred = {HAND_COMMANDS.get(source["topic"]) for source in self.action_sources}
            sides = tuple(side for side in SIDES if side in inferred)
        else:
            sides = hand_selection(hands)
        hand_label = hand_selection_label(sides)
        if not isinstance(identifiers, list) or not identifiers or len(identifiers) > 100:
            raise ValueError("请选择 1–100 个数据集")
        ensure_export_available()
        accepted, skipped, items = [], [], []
        active_path = self.path.resolve() if self.is_recording() and self.path else None
        for identifier in dict.fromkeys(str(value) for value in identifiers):
            try:
                target = resolve_dataset(self.directory, identifier)
                if target.suffix != ".mcap" or not target.is_file():
                    raise ValueError("仅 MCAP 文件可以转换为 LeRobot")
                if active_path and target.resolve() == active_path:
                    raise ValueError("文件仍在录制中")
                suffix = ".shared" if training_schema == "shared" else ""
                if suffix and sides:
                    suffix += "-" + hand_label
                destination = self.directory / "lerobot" / (target.stem + suffix)
                if (destination / "meta/info.json").is_file():
                    skipped.append({"id": identifier, "reason": "LeRobot 数据集已存在"})
                    continue
                progress = read_progress(progress_path(destination))
                if progress.get("state") == "exporting" and progress.get("pid"):
                    try:
                        os.kill(int(progress["pid"]), 0)
                        skipped.append({"id": identifier, "reason": "正在转换或排队中"})
                        continue
                    except (OSError, ValueError):
                        pass
                if destination.exists():
                    raise ValueError("存在未完成的同名 LeRobot 目录，请先检查或删除")
                metadata = _tr.read_recording_metadata(target)
                from .dataset_metadata import read_dataset_metadata

                sidecar_meta = read_dataset_metadata(target)
                task = sidecar_meta.get("task") if sidecar_meta.get("task") else self.lerobot_task
                if metadata.get("platform_task"):
                    try:
                        task = json.loads(metadata["platform_task"])["task"]["name"]
                    except (KeyError, TypeError, ValueError):
                        pass
                robot_type = metadata.get("profile_id") or metadata.get("robot_name") or "x1"
                items.append({
                    "source": str(target.resolve()),
                    "destination": str(destination.resolve()),
                    "fps": self.lerobot_fps,
                    "task": str(task),
                    "robot_type": str(robot_type),
                    "action_sources": deepcopy(self.action_sources),
                    "record_hands": hands,
                    "training_schema": training_schema,
                })
                accepted.append(identifier)
            except (ValueError, FileNotFoundError) as error:
                skipped.append({"id": identifier, "reason": str(error)})
        if not items:
            return {"ok": True, "accepted": accepted, "skipped": skipped, "pid": None}
        batch_dir = self.directory / ".batch_jobs"
        batch_dir.mkdir(parents=True, exist_ok=True)
        spec_path = batch_dir / f"lerobot-{uuid4().hex}.json"
        temporary = spec_path.with_suffix(".json.tmp")
        temporary.write_text(json.dumps({"items": items}, ensure_ascii=False), encoding="utf-8")
        temporary.replace(spec_path)
        root = Path(__file__).resolve().parents[3]
        log_path = spec_path.with_suffix(".log")
        with log_path.open("ab") as log:
            command = [
                sys.executable,
                "-m",
                "middleware.core.recording.batch_lerobot_export",
                str(spec_path),
            ]
            if sys.platform.startswith("linux"):
                command = ["nice", "-n", "10", *command]
            process = _tr.subprocess.Popen(
                command,
                cwd=root,
                env=background_environment(),
                stdout=log,
                stderr=_tr.subprocess.STDOUT,
                start_new_session=(os.name == "posix"),
            )
            self._register_export_subprocess(process)

            def _reap_batch(proc=process):
                try:
                    wait_fn = getattr(proc, "wait", None) or getattr(proc, "join", None)
                    if callable(wait_fn):
                        wait_fn()
                finally:
                    self._unregister_export_subprocess(proc)

            threading.Thread(target=_reap_batch, name="lerobot-batch-reap", daemon=True).start()
        return {"ok": True, "accepted": accepted, "skipped": skipped, "pid": process.pid}

    def _detach_export(self) -> None:
        """Keep a closed capture converting while the next capture uses the IPC."""
        process, log, destination = self._export_process, self._export_log, Path(self._lerobot_path)
        self._export_process, self._export_log = None, None
        if process is None:
            return  # An independently resumed converter owns its progress file.
        self._register_export_subprocess(process)

        def finish():
            from .export_progress import ExportProgress, progress_path

            try:
                code = process.wait()
                success = code == 0 and (destination / "meta/info.json").is_file()
                ExportProgress(progress_path(destination)).update(
                    "转换完成" if success else "转换失败",
                    100 if success else 0,
                    state="completed" if success else "error",
                    error="" if success else "LeRobot 保存失败，原始 MCAP 已保留",
                    force=True,
                )
            finally:
                self._unregister_export_subprocess(process)
                if log is not None:
                    log.close()

        threading.Thread(target=finish, name="lerobot-finalize", daemon=True).start()

    def _start_lerobot_export(self) -> None:
        from .export_progress import ExportProgress, progress_path

        try:
            self._launch_lerobot_export()
        except Exception as exc:
            self._export_state, self._export_error = "error", str(exc)
            if self._export_log is not None:
                try:
                    self._export_log.close()
                except OSError:
                    pass
                self._export_log = None
            try:
                ExportProgress(progress_path(Path(self._lerobot_path))).update(
                    "转换失败", 0, state="error", error=str(exc), force=True, pid=None
                )
            except OSError:
                pass

    def _launch_lerobot_export(self) -> None:
        from . import topic_recorder as _tr
        from .capture_formats import lerobot_snapshot
        from .export_progress import ExportProgress, progress_path

        assert self.path is not None
        destination = self.directory / "lerobot" / self.path.stem
        self._lerobot_path = str(destination)
        self._export_state = "exporting"
        self._export_error = None
        log_path = self.path.with_suffix(".lerobot-export.log")
        ExportProgress(progress_path(destination)).update("等待转换", 0, force=True, reset=True, pid=None, queued_by_pid=os.getpid())
        self._export_log = log_path.open("w", encoding="utf-8")
        fps, task = self.lerobot_fps, self.lerobot_task
        snapshot = lerobot_snapshot(self._active_metadata)
        if snapshot:
            from humanoid_upload.capture_plan import validate_snapshot

            snapshot = validate_snapshot(snapshot, source_format="LEROBOT_V3")
            task = json.loads(self._active_metadata["platform_task"])["task"]["name"]
        command = [
            sys.executable,
            "-m",
            "middleware.core.recording.lerobot_export",
            str(self.path),
            str(destination),
            "--fps",
            str(fps),
            "--task",
            task,
            "--robot-type",
            self._active_metadata.get("profile_id", "robot"),
            "--action-sources",
            json.dumps(self.action_sources),
        ]
        if self.record_hands is not None:
            command.extend(["--record-hands", self.record_hands])
        # Export runs outside the ROS and video workers at lower priority.
        if sys.platform.startswith("linux"):
            command = ["nice", "-n", "10", *command]
        self._export_process = _tr.subprocess.Popen(
            command,
            cwd=Path(__file__).resolve().parents[3],
            stdout=self._export_log,
            stderr=_tr.subprocess.STDOUT,
            env=background_environment(),
            start_new_session=(os.name == "posix"),
        )
        self._register_export_subprocess(self._export_process)
        try:
            ExportProgress(progress_path(destination)).update(
                "等待转换", 0, force=True, pid=self._export_process.pid
            )
        except OSError:
            pass  # The child is live and owns subsequent progress updates.

    def _mark_bundle_export_pending(self) -> None:
        from .export_progress import ExportProgress, progress_path

        if self.path is None:
            return
        destination = self.directory / "bundles" / self.path.stem
        with self._lock:
            self._bundle_export_path = str(destination)
            self._export_state = "exporting"
            self._export_error = None
        try:
            ExportProgress(progress_path(destination)).update(
                "等待打包",
                0,
                state="exporting",
                force=True,
                reset=True,
                pid=None,
                queued_by_pid=os.getpid(),
            )
        except OSError:
            pass

    def _poll_export(self) -> None:
        process = self._export_process
        if process is None:
            bundle_path = getattr(self, "_bundle_export_path", "")
            if bundle_path and not self._lerobot_path:
                target = Path(bundle_path)
                if (target / "session.json").is_file():
                    self._export_state, self._export_error = "completed", None
                    return
                progress = self.export_progress()
                state = progress.get("state")
                if state == "exporting":
                    self._export_state, self._export_error = "exporting", None
                elif state == "error":
                    self._export_state, self._export_error = "error", progress.get("error")
                return
            # A preserved source can be retried by the export CLI. Its progress
            # must replace the cached failure from the original managed worker.
            progress = self.export_progress()
            state = progress.get("state")
            if state == "completed" and (Path(self._lerobot_path) / "meta/info.json").is_file():
                self._export_state, self._export_error = "completed", None
            elif state == "exporting":
                self._export_state, self._export_error = "exporting", None
            elif state == "error":
                self._export_state, self._export_error = "error", progress.get("error")
            return
        if process.poll() is None:
            return
        self._unregister_export_subprocess(process)
        self._export_process = None
        if self._export_log is not None:
            log_path = Path(self._export_log.name)
            self._export_log.close()
            self._export_log = None
        else:
            log_path = self.path.with_suffix(".lerobot-export.log")
        from .export_progress import ExportProgress, progress_path

        if process.returncode == 0 and (Path(self._lerobot_path) / "meta" / "info.json").is_file():
            self._export_state = "completed"
            ExportProgress(progress_path(Path(self._lerobot_path))).update(
                "转换完成", 100, state="completed", force=True
            )
        else:
            self._export_state = "error"
            detail = (
                log_path.read_text(encoding="utf-8", errors="replace")[-2000:]
                if log_path.exists()
                else ""
            )
            self._export_error = f"LeRobot 保存失败，原始 MCAP 已保留。{detail}"
            ExportProgress(progress_path(Path(self._lerobot_path))).update(
                "转换失败", 0, state="error", error=self._export_error, force=True
            )

    def export_progress(self) -> dict:
        from .export_progress import progress_path, read_progress

        if self._lerobot_path:
            return read_progress(progress_path(Path(self._lerobot_path)))
        bundle_path = getattr(self, "_bundle_export_path", "")
        if bundle_path:
            target = Path(bundle_path)
            data = read_progress(progress_path(target))
            if data:
                return data
            if (target / "session.json").is_file():
                return {"state": "completed", "stage": "打包完成", "percent": 100.0}
        return {}

    def _mark_path(self, recording_path: Path) -> Path:
        return self.directory / f".{recording_path.name}.mark.json"

    def _read_mark(self, recording_path: Path) -> dict[str, Any]:
        mark_path = self._mark_path(recording_path)
        try:
            value = json.loads(mark_path.read_text(encoding="utf-8"))
            return value if isinstance(value, dict) else {}
        except (OSError, ValueError, TypeError):
            return {}

    def mark_current_or_latest(self, source: str = "manual") -> dict[str, Any]:
        """Mark the active recording, or the latest completed recording."""
        self.directory.mkdir(parents=True, exist_ok=True)
        active = self.path if self.path and self.is_recording() else None
        candidates = [
            path
            for path in self.directory.iterdir()
            if path.is_file() and path.suffix in {".mcap", ".jsonl"}
        ]
        target = active or (
            max(candidates, key=lambda path: path.stat().st_mtime) if candidates else None
        )
        if target is None:
            raise FileNotFoundError("no recording is available to mark")

        marked_at = datetime.now().astimezone().isoformat(timespec="seconds")
        result = {
            "recording": bool(active),
            "filename": target.name,
            "path": str(target.resolve()),
            "marked": True,
            "marked_at": marked_at,
            "mark_source": source,
        }
        mark_path = self._mark_path(target)
        mark_path.write_text(
            json.dumps(result, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        if active is not None:
            self.record(
                {
                    "kind": "recording_marker",
                    "topic": "/teleop/recording_marker",
                    "payload": result,
                }
            )
        return result

    @staticmethod
    def _inspection_cache_path(recording_path: Path) -> Path:
        return _inspection_cache_path(recording_path)

    def _load_persistent_inspection(
        self,
        key: str,
        signature: tuple[int, int],
        persistent_path: Path,
    ) -> dict[str, Any] | None:
        try:
            stored = json.loads(persistent_path.read_text(encoding="utf-8"))
            stored_signature = tuple(stored.get("signature", ()))
            stored_value = stored.get("value")
            if stored_signature == signature and isinstance(stored_value, dict):
                self._inspection_cache[key] = (signature, stored_value)
                return stored_value
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            pass
        return None

    def _schedule_compact_index(self, paths: list[Path]) -> None:
        process = self._inspection_process
        if process is not None and process.is_alive():
            return
        if process is not None:
            process.join(timeout=0)
        unique = sorted(
            {path.resolve() for path in paths if path.is_file()},
            key=lambda path: path.stat().st_mtime_ns,
            reverse=True,
        )
        if not unique:
            self._inspection_process = None
            return
        self._inspection_process = self._mp.Process(
            target=_index_mcap_files,
            args=([str(path) for path in unique],),
            name="mcap-indexer",
            daemon=True,
        )
        self._inspection_process.start()

    def _cached_inspection(
        self,
        key: str,
        signature: tuple[int, int],
        inspect,
        persistent_path: Path | None = None,
    ) -> dict[str, Any]:
        cached = self._inspection_cache.get(key)
        if cached and cached[0] == signature:
            return cached[1]
        if persistent_path is not None:
            stored_value = self._load_persistent_inspection(
                key, signature, persistent_path
            )
            if stored_value is not None:
                return stored_value
        value = inspect()
        self._inspection_cache[key] = (signature, value)
        if persistent_path is not None:
            try:
                _write_inspection_cache(Path(key.removeprefix("file:")), signature, value)
            except OSError:
                pass
        return value

    def recording_format_counts(self) -> dict[str, int]:
        """Count top-level artifacts without parsing their contents."""
        self.directory.mkdir(parents=True, exist_ok=True)
        counts = {"mcap": 0, "lerobot": 0, "bundle": 0}
        counts["mcap"] = sum(
            1
            for path in self.directory.iterdir()
            if path.is_file()
            and not path.name.startswith(".")
            and path.suffix in {".mcap", ".jsonl"}
        )
        for key, folder, marker in (
            ("lerobot", self.directory / "lerobot", Path("meta/info.json")),
            ("bundle", self.directory / "bundles", Path("session.json")),
        ):
            if folder.is_dir() and not folder.is_symlink():
                counts[key] = sum(
                    1
                    for path in folder.iterdir()
                    if path.is_dir()
                    and not path.is_symlink()
                    and not path.name.startswith(".")
                    and (path / marker).is_file()
                )
        from .export_progress import read_progress

        for key, progress_dir, marker in (
            ("lerobot", self.directory / "lerobot", Path("meta/info.json")),
            ("bundle", self.directory / "bundles", Path("session.json")),
        ):
            if progress_dir.is_dir() and not progress_dir.is_symlink():
                ready = {
                    path.name
                    for path in progress_dir.iterdir()
                    if path.is_dir() and (path / marker).is_file()
                }
                counts[key] += sum(
                    1
                    for path in progress_dir.glob(".*.progress.json")
                    if path.name[1 : -len(".progress.json")] not in ready
                    and read_progress(path).get("state") in {"exporting", "error"}
                )
        return counts

    def list_recordings(
        self,
        format_filter: str = "all",
        identifier: str = "",
        compact: bool = False,
    ) -> list[dict[str, Any]]:
        from . import topic_recorder as _tr
        from .dataset_metadata import apply_dataset_metadata

        self._poll_export()
        self.directory.mkdir(parents=True, exist_ok=True)
        if format_filter not in {"all", "mcap", "lerobot", "bundle"}:
            raise ValueError("invalid recording format filter")
        files = []
        compact_index_queue: list[Path] = []
        active_path = (
            self.path.resolve() if (self.path and self.is_recording()) else None
        )

        for p in self.directory.iterdir() if format_filter in {"all", "mcap"} else ():
            if not p.is_file() or p.name.startswith("."):
                continue
            if p.suffix not in {".mcap", ".jsonl"}:
                continue
            if identifier and identifier != p.name:
                continue
            try:
                stat = p.stat()
            except OSError:
                continue
            size = stat.st_size
            is_cur = active_path is not None and p.resolve() == active_path

            if size < 1024:
                human_size = f"{size} B"
            elif size < 1024 * 1024:
                human_size = f"{size / 1024:.1f} KB"
            elif size < 1024 * 1024 * 1024:
                human_size = f"{size / (1024 * 1024):.2f} MB"
            else:
                human_size = f"{size / (1024 * 1024 * 1024):.2f} GB"

            created_iso = datetime.fromtimestamp(stat.st_ctime).strftime("%Y-%m-%d %H:%M:%S")
            modified_iso = datetime.fromtimestamp(stat.st_mtime).strftime("%Y-%m-%d %H:%M:%S")

            cache_key = "file:" + str(p.resolve())
            cached = self._inspection_cache.get(cache_key)
            persistent_cache = self._inspection_cache_path(p)
            if compact and not cached and persistent_cache.is_file():
                self._load_persistent_inspection(
                    cache_key, (stat.st_size, stat.st_mtime_ns), persistent_cache
                )
                cached = self._inspection_cache.get(cache_key)
            inspection_pending = bool(
                compact
                and p.suffix == ".mcap"
                and not is_cur
                and not (cached and cached[0] == (stat.st_size, stat.st_mtime_ns))
            )
            if inspection_pending:
                compact_index_queue.append(p)
            meta = (
                (
                    cached[1]
                    if compact and cached and cached[0] == (stat.st_size, stat.st_mtime_ns)
                    else self._cached_inspection(
                        cache_key,
                        (stat.st_size, stat.st_mtime_ns),
                        lambda p=p: _tr._inspect_mcap_file(p),
                        persistent_cache,
                    )
                )
                if (p.suffix == ".mcap" and not is_cur and (not compact or cached))
                else {
                    "duration_sec": 0.0,
                    "duration_human": "正在写入…" if is_cur else "--",
                    "message_count": _counter_get(self._messages) if is_cur else 0,
                    "topic_count": 0,
                    "channels": [],
                    "avg_rate_hz": 0.0,
                    **_metadata_fields(self._active_metadata if is_cur else {}),
                }
            )
            mark = self._read_mark(p)

            files.append(
                apply_dataset_metadata(
                    {
                        "id": p.name,
                        "filename": p.name,
                        "size_bytes": size,
                        "size_human": human_size,
                        "created_at": created_iso,
                        "modified_at": modified_iso,
                        "timestamp": stat.st_mtime,
                        "is_current": is_cur,
                        "format": p.suffix.lstrip(".").upper(),
                        "duration_sec": meta["duration_sec"],
                        "duration_human": meta["duration_human"],
                        "message_count": meta["message_count"],
                        "topic_count": meta["topic_count"],
                        "channels": meta["channels"],
                        "avg_rate_hz": meta["avg_rate_hz"],
                        "profile_id": meta["profile_id"],
                        "profile_display_name": meta["profile_display_name"],
                        "robot_name": meta["robot_name"],
                        "controller_config": meta["controller_config"],
                        "free_joints": meta["free_joints"],
                        "details_available": p.suffix == ".mcap" and not is_cur,
                        "inspection_pending": inspection_pending,
                        "marked": bool(mark.get("marked", False)),
                        "marked_at": str(mark.get("marked_at", "")),
                        "mark_source": str(mark.get("mark_source", "")),
                        **read_dagger_info(p),
                    },
                    p,
                )
            )
        from .recording_datasets import inspect_bundle, inspect_dataset, pending_datasets

        datasets_dir = self.directory / "lerobot"
        if format_filter in {"all", "lerobot"} and datasets_dir.is_dir() and not datasets_dir.is_symlink():
            for dataset in datasets_dir.iterdir():
                if dataset.is_dir() and not dataset.is_symlink() and not dataset.name.startswith("."):
                    if identifier and identifier != "lerobot:" + dataset.name:
                        continue
                    try:
                        marker = dataset / "meta/info.json"
                        stat = marker.stat()
                        entry = dict(
                            self._cached_inspection(
                                "lerobot:" + str(dataset.resolve()),
                                (stat.st_size, stat.st_mtime_ns),
                                lambda dataset=dataset: inspect_dataset(dataset),
                            )
                        )
                        files.append(apply_dataset_metadata(entry, dataset))
                    except (OSError, ValueError, KeyError, TypeError):
                        continue  # Incomplete/invalid exports are not ready datasets.
            pending = pending_datasets(datasets_dir, {item.get("id") for item in files})
            files.extend(
                item for item in pending if not identifier or item.get("id") == identifier
            )
        bundles_dir = self.directory / "bundles"
        if format_filter in {"all", "bundle"} and bundles_dir.is_dir() and not bundles_dir.is_symlink():
            for bundle in bundles_dir.iterdir():
                if bundle.is_dir() and not bundle.is_symlink() and not bundle.name.startswith("."):
                    if identifier and identifier != "bundle:" + bundle.name:
                        continue
                    try:
                        marker = bundle / "session.json"
                        stat = marker.stat()
                        tk = bundle / "takeovers.json"
                        tk_key = (tk.stat().st_size, tk.stat().st_mtime_ns) if tk.is_file() else (0, 0)
                        entry = dict(
                            self._cached_inspection(
                                "bundle:" + str(bundle.resolve()),
                                (stat.st_size, stat.st_mtime_ns, tk_key),
                                lambda bundle=bundle: inspect_bundle(bundle),
                            )
                        )
                        files.append(apply_dataset_metadata(entry, bundle))
                    except (OSError, ValueError, KeyError, TypeError):
                        continue
            pending_bundles = pending_datasets(
                bundles_dir,
                {item.get("id") for item in files},
                prefix="bundle:",
                format_label="CAPTURE_BUNDLE",
            )
            files.extend(
                item for item in pending_bundles if not identifier or item.get("id") == identifier
            )
        if compact_index_queue:
            self._schedule_compact_index(compact_index_queue)
        files.sort(key=lambda x: x["timestamp"], reverse=True)
        return self._artifacts.annotate(files)

    def update_recording(self, identifier: str, updates: dict[str, Any]) -> dict[str, Any]:
        """Update editable dataset metadata and/or safely rename a dataset."""
        from .artifact_state import atomic_json
        from .dataset_metadata import (
            RecordingConflictError,
            merge_metadata_updates,
            read_dataset_metadata,
            rename_dataset_files,
            validate_metadata_updates,
            validate_new_filename,
            write_dataset_metadata,
        )
        from .export_progress import progress_path, read_progress
        from .recording_datasets import resolve_dataset

        cleaned = validate_metadata_updates(updates)
        target = resolve_dataset(self.directory, identifier)
        resolved_target = target.resolve()

        if self.is_recording() and self.path and resolved_target == self.path.resolve():
            raise RecordingConflictError("文件正在录制中，不能修改信息")
        if self._export_state == "exporting" and (
            (self._lerobot_path and resolved_target == Path(self._lerobot_path).resolve())
            or (self.path and resolved_target == self.path.resolve())
        ):
            raise RecordingConflictError("数据集正在转换中，不能修改信息")

        is_dataset_dir = identifier.startswith(("lerobot:", "bundle:"))
        if identifier.startswith("lerobot:") and read_progress(progress_path(target)).get("state") == "exporting":
            raise RecordingConflictError("数据集正在转换中，不能修改信息")

        current_target = target
        new_identifier = identifier
        renamed = False
        if "filename" in cleaned:
            validated_name, _candidate_id = validate_new_filename(
                identifier, target, cleaned["filename"]
            )
            if validated_name != target.name:
                if self._artifacts.is_rename_blocked(target):
                    raise RecordingConflictError(
                        "该数据集已生成上传记录或正在整理，不能重命名文件名；仍可修改任务、标签和备注"
                    )
                old_resolved = resolved_target
                current_target, new_identifier = rename_dataset_files(
                    self.directory,
                    identifier,
                    target,
                    validated_name,
                    mark_path_fn=self._mark_path,
                    inspection_cache_path_fn=self._inspection_cache_path,
                )
                renamed = True
                if identifier.startswith("lerobot:"):
                    self._inspection_cache.pop("lerobot:" + str(old_resolved), None)
                elif identifier.startswith("bundle:"):
                    self._inspection_cache.pop("bundle:" + str(old_resolved), None)
                else:
                    cached = self._inspection_cache.pop("file:" + str(old_resolved), None)
                    if cached is not None:
                        self._inspection_cache["file:" + str(current_target.resolve())] = cached

        existing_meta = read_dataset_metadata(current_target)
        merged_meta = merge_metadata_updates(existing_meta, cleaned, is_dataset_dir=is_dataset_dir)
        write_dataset_metadata(current_target, merged_meta)

        if "marked" in cleaned and not is_dataset_dir:
            mark_file = self._mark_path(current_target)
            if cleaned["marked"]:
                existing_mark = self._read_mark(current_target)
                atomic_json(
                    mark_file,
                    {
                        "recording": False,
                        "filename": current_target.name,
                        "path": str(current_target.resolve()),
                        "marked": True,
                        "marked_at": existing_mark.get("marked_at")
                        or datetime.now().astimezone().isoformat(timespec="seconds"),
                        "mark_source": existing_mark.get("mark_source") or "ui",
                    },
                )
            else:
                mark_file.unlink(missing_ok=True)

        fmt = (
            "lerobot"
            if new_identifier.startswith("lerobot:")
            else "bundle"
            if new_identifier.startswith("bundle:")
            else "mcap"
        )
        items = self.list_recordings(fmt, new_identifier, compact=True)
        item = items[0] if items else {"id": new_identifier, "filename": current_target.name}
        return {
            "ok": True,
            "id": new_identifier,
            "previous_id": identifier,
            "renamed": renamed,
            "item": item,
        }

    def delete_recording(self, filename: str) -> None:
        from .recording_datasets import resolve_dataset

        try:
            target = resolve_dataset(self.directory, filename)
        except FileNotFoundError:
            if self._delete_failed_export_orphan(filename):
                return
            raise
        if self.is_recording() and self.path and target == self.path.resolve():
            raise ValueError("cannot delete actively recording file")
        if self._export_state == "exporting" and (
            target == Path(self._lerobot_path).resolve()
            or (self.path and target == self.path.resolve())
        ):
            raise ValueError("cannot delete source or dataset while exporting")
        with self._artifacts.deleting(target):
            self._delete_recording(filename, target)

    def _delete_failed_export_orphan(self, identifier: str) -> bool:
        """Allow dismissing failed `.progress.json` / partial export dir without touching preserved raw MCAP."""
        import shutil
        from .dataset_metadata import remove_dataset_metadata
        from .export_progress import progress_path, read_progress

        prefix = next((p for p in ("lerobot:", "bundle:") if identifier.startswith(p)), "")
        if not prefix:
            return False
        name = identifier[len(prefix):]
        if not name or name in (".", "..") or "/" in name or "\\" in name or name.startswith("."):
            raise ValueError("invalid recording identifier")
        parent = self.directory / ("bundles" if prefix == "bundle:" else "lerobot")
        target = parent / name
        if parent.is_symlink() or target.is_symlink():
            raise ValueError("recording path escapes storage directory")
        p_file = progress_path(target)
        if p_file.is_symlink() or not p_file.is_file():
            return False
        prog = read_progress(p_file)
        if prog.get("state") == "exporting":
            pid = prog.get("pid") or prog.get("queued_by_pid")
            if pid:
                try:
                    os.kill(int(pid), 0)
                    raise ValueError("cannot delete dataset while exporting")
                except ProcessLookupError:
                    pass
                except (PermissionError, ValueError):
                    raise ValueError("cannot delete dataset while exporting")
        if target.exists() and target.is_dir() and not target.is_symlink():
            from .recording_datasets import dataset_files

            dataset_files(target)
            shutil.rmtree(target)
        remove_dataset_metadata(target)
        p_file.unlink(missing_ok=True)
        with self._lock:
            if self._bundle_export_path and Path(self._bundle_export_path) == target and self._export_state == "error":
                self._export_state, self._export_error, self._bundle_export_path = "idle", None, ""
            if self._lerobot_path and Path(self._lerobot_path) == target and self._export_state == "error":
                self._export_state, self._export_error, self._lerobot_path = "idle", None, ""
        return True

    def _delete_recording(self, filename: str, target: Path) -> None:
        from .dataset_metadata import remove_dataset_metadata

        if filename.startswith(("lerobot:", "bundle:")):
            from .export_progress import progress_path, read_progress

            if read_progress(progress_path(target)).get("state") == "exporting":
                raise ValueError("cannot delete dataset while exporting")
            from .recording_datasets import dataset_files

            dataset_files(target)  # Refuse symlink-containing trees.
            import shutil

            shutil.rmtree(target)
            remove_dataset_metadata(target)
            try:
                progress_path(target).unlink(missing_ok=True)
            except OSError:
                pass
            if filename.startswith("bundle:"):
                src_dir = self.directory / ".bundle_sources"
                for cache_name in (
                    f".{target.name}.mcap.inspection.json",
                    f".{target.name}.mcap.inspect.json",
                ):
                    try:
                        cache_file = src_dir / cache_name
                        if cache_file.is_file() and not cache_file.is_symlink():
                            cache_file.unlink()
                    except OSError:
                        pass
            return
        active_path = (
            self.path.resolve() if (self.path and self.is_recording()) else None
        )
        if active_path is not None and target == active_path:
            raise ValueError(f"cannot delete actively recording file: {filename}")
        target.unlink()
        if target.suffix == ".mcap":
            takeover_path(target).unlink(missing_ok=True)
        remove_dataset_metadata(target)
        self._inspection_cache.pop("file:" + str(target.resolve()), None)
        try:
            self._inspection_cache_path(target).unlink()
        except FileNotFoundError:
            pass
        try:
            self._mark_path(target).unlink()
        except FileNotFoundError:
            pass
