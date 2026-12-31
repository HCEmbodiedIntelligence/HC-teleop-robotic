"""Serialize all capture starts and durably freeze each recording's upload target."""
from __future__ import annotations

import copy
import json
import logging
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

from humanoid_upload.common import UploadError, atomic_json, read_json

from ..host_state import site_root
from ..recording.capture_formats import SOURCE_FORMATS, artifact_formats, artifact_identity, upload_formats, job_artifact_formats
from ..recording.background_process import BackgroundProcess, BackgroundProcessError, BackgroundProcessStopped


def now():
    return datetime.now(timezone.utc).isoformat()


def _format_incompatible(save_format, upload_format):
    """Return an error message if ``upload_format`` cannot be built from ``save_format``."""
    if upload_format in ('lerobot', 'both') and save_format not in ('lerobot', 'both'):
        return '上传 LeRobot 需要在话题录制页将本地保存方式设为 LeRobot 或 MCAP + LeRobot'
    if save_format == 'lerobot' and upload_format != 'lerobot':
        return '本地保存格式为 LeRobot 时，上传格式只能选择 LeRobot'
    return None


from ..recording.correction_support import CorrectionSupport
from ..recording.recording_readiness import (
    SIMULATED_PREFIX, dataset_local_only, local_only, simulated, writer_denial, writer_needs_stop,
)


class TaskRecorder(CorrectionSupport):
    def __init__(self, recorder, platform):
        self.recorder, self.platform = recorder, platform
        if platform.upload.artifact_process.closed:
            platform.upload.artifact_process = BackgroundProcess('hc-artifact-worker')
        self.recorder.task_managed = True
        self.recorder.upload_service = platform.upload
        self.default_lerobot_task = recorder.lerobot_task
        self.prepare_recording = None
        self.on_recording_ready = None
        self.capture_health = getattr(platform, 'capture_health', None)
        self.directory = recorder.directory
        self.state_dir = platform.directory / 'task-recordings'
        self.state_dir.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self._status_lock = threading.Lock()
        self._active_job_snapshot = None
        self._snapshot_revision = 0
        self.finalizer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='recording-seal')
        self.jobs = {}
        self.active = None
        self.pending = set()
        self.closing = threading.Event()
        storage_monitor = getattr(self.recorder, 'storage_monitor', None)
        if storage_monitor is not None:
            storage_monitor.set_providers(
                active_paths_provider=self._active_source_paths,
                protected_stems_provider=self.protected_bundle_source_stems,
            )
        for path in sorted(self.state_dir.glob('*.json')):
            job = read_json(path)
            self.jobs[job['recording_id']] = job
            if job['state'] in ('starting', 'armed', 'recording', 'stopping'):
                job.pop('stop_retry_pending', None)  # No live writer survives a restart.
                job.update(state='interrupted', error='录制中断，原始数据已保留；请检查完整性后处理')
                self.save(job)
            elif job['state'] in ('finalizing', 'upload_pending'):
                self.submit(job)
            elif job.get('format') == 'both' and not job.get('artifacts') and job['state'] in ('ready', 'queued'):
                job.update(state='finalizing')
                self.save(job)
                self.submit(job)

    def __getattr__(self, name):
        return getattr(self.recorder, name)

    def save(self, job):
        atomic_json(self.state_dir / (job['recording_id'] + '.json'), job)

    def _sync_active_snapshot(self):
        job = self.jobs.get(self.active) if self.active else None
        snap = copy.deepcopy(job) if job is not None else None
        status_lock = self.__dict__.get('_status_lock')
        if status_lock is not None:
            with status_lock:
                self._active_job_snapshot = snap
                self._snapshot_revision = self.__dict__.get('_snapshot_revision', 0) + 1
        else:
            self._active_job_snapshot = snap

    def set_selection(self, selection):
        with self.lock:
            if self.active or self.recorder.is_recording() or self.corrections:
                raise UploadError('RECORDING_ACTIVE', '请停止当前录制后修改任务')
            return self.platform.set_recording_selection(selection)

    def set_upload_format(self, value):
        with self.lock:
            if self.active or self.recorder.is_recording() or self.corrections:
                raise UploadError('RECORDING_ACTIVE', '请停止当前录制后修改上传格式')
            return self.platform.set_upload_format(value)

    @staticmethod
    def upload_format(job):
        return job.get('upload_format') or ('mcap' if job['format'] == 'both' else job['format'])

    def prepare_and_check(self, snapshots, writer, motion=None):
        """Wake recorder-owned ROS inputs before validating their live data."""
        warmup = self.prepare_recording is not None
        if warmup:
            self.prepare_recording()
        deadline = time.monotonic() + (2.0 if warmup else 0.0)
        from ..recording.capture_requirements import check_device
        while True:
            try:
                health = self.capture_health() if self.capture_health else {}
                for snapshot in snapshots:
                    check_device(snapshot, self.platform.config, writer, health, motion=motion)
                return
            except UploadError as error:
                if error.code != 'CAPTURE_REQUIRED_DATA_MISSING' or time.monotonic() >= deadline:
                    raise
                time.sleep(.05)

    def _active_source_paths(self) -> set[Path]:
        paths: set[Path] = set()
        base_fn = getattr(self.recorder, '_active_recording_paths', None)
        if callable(base_fn):
            paths.update(base_fn())
        with self.lock:
            for job in self.jobs.values():
                if job.get('state') in ('starting', 'armed', 'recording', 'stopping', 'finalizing', 'upload_pending'):
                    raw = job.get('path')
                    if raw:
                        try:
                            paths.add(Path(raw).resolve())
                        except OSError:
                            pass
        return paths

    def protected_bundle_source_stems(self) -> set[str]:
        stems: set[str] = set()
        with self.lock:
            for identity, job in self.jobs.items():
                raw = job.get('path')
                if not raw:
                    continue
                stem = Path(raw).stem
                state = job.get('state')
                fmts = set(job_artifact_formats(job))
                if (
                    identity in self.pending
                    or state not in ('ready', 'queued', 'deleted')
                    or 'mcap' in fmts
                    or 'lerobot' in fmts
                    or job.get('upload_format') in ('mcap', 'lerobot', 'both')
                ):
                    stems.add(stem)
        try:
            sources_dir = (self.directory / '.bundle_sources').resolve()
            for queued_job in self.platform.upload.queue.jobs():
                root = Path(queued_job['root']).resolve()
                if root == sources_dir or root.is_relative_to(sources_dir):
                    for asset in queued_job.get('manifest', {}).get('assets', []):
                        stems.add(Path(asset.get('path', '')).stem)
        except Exception:
            pass
        return stems

    def _maybe_reclaim_verified_bundle_source(self, job: dict) -> None:
        storage_monitor = getattr(self.recorder, 'storage_monitor', None)
        if storage_monitor is None:
            return
        if job.get('format') != 'mcap_mp4':
            return
        fmts = set(job_artifact_formats(job))
        if fmts != {'mcap_mp4'} or job.get('upload_format') in ('mcap', 'lerobot', 'both'):
            return
        source = Path(job['path'])
        bundle_name = (
            Path(job['bundle_path']).name
            if job.get('bundle_path')
            else (source.stem + '-' + job['recording_id'] if job.get('source_recording_id') else source.stem)
        )
        bundle_dir = self.directory / 'bundles' / bundle_name
        res = storage_monitor.handle_bundle_committed(
            source,
            bundle_dir=bundle_dir,
            expected_recording_id=job.get('recording_id'),
        )
        if res.get('reclaimed') and int(res.get('freed_bytes') or 0) > 0:
            with self.lock:
                current = self.jobs.get(job['recording_id'])
                if current is not None:
                    current['bundle_source_reclaimed_at'] = now()
                    current['bundle_source_freed_bytes'] = int(res.get('freed_bytes') or 0)
                    self.save(current)

    def start_for_notification(self, filename, metadata, selection=None, *, preflight=None):
        """Return the resolved task ID even on replay or a resumed preparation."""
        receipt = {}
        if preflight is None:
            path = self.start(filename, metadata, selection, receipt)
        else:
            path = self.start(filename, metadata, selection, receipt, _preflight=preflight)
        return path, receipt.get('recording_id')

    def start(self, filename='', metadata=None, selection=None, _receipt=None, *, _prepared_writer=None, _preflight=None):
        with self.lock:
            # A retransmission of the last start must not replay its path as a
            # live recording after admission has closed. Only stop can retry.
            if self.active and self.jobs[self.active].get('stop_retry_pending'):
                raise UploadError('RECORDING_INTERRUPTED', '上次停录未完成，请先重试停录')
            if self.corrections and _prepared_writer is None:
                raise ValueError('correction capture owns recording; exit the intervention session first')
            writer = _prepared_writer or self.recorder
            if reason := writer_denial(writer):
                raise UploadError('RECORDING_INTERRUPTED', reason)
            ensure_disk = getattr(self.recorder, 'ensure_disk_space_for_start', None)
            if callable(ensure_disk):
                ensure_disk()
            selection = copy.deepcopy(selection if selection is not None else self.platform.recording_selection())
            if not isinstance(selection, dict) or selection.get('mode') not in ('local', 'platform'):
                raise UploadError('RECORDING_SELECTION_REQUIRED', '请选择平台任务或“暂不关联平台任务”')
            request_id = selection.get('request_id') or uuid4().hex
            intent = {k: v for k, v in selection.items() if k != 'request_id'}
            pending_states = ('preparing', 'prepared', 'prepare_failed')
            job = next((j for j in self.jobs.values() if j.get('request_id') == request_id), None)
            if job:
                if job['intent'] != intent or job['requested_filename'] != filename:
                    raise UploadError('RECORDING_REQUEST_CONFLICT', '重复启动请求的任务或文件名发生变化')
                if job['state'] in ('failed', 'interrupted', 'deleted'):
                    raise UploadError('RECORDING_INTERRUPTED', job.get('error') or '原录制需要处理')
                if job['state'] not in pending_states:
                    if _receipt is not None:
                        _receipt['recording_id'] = job['recording_id']
                    return job['path']
            else:
                # Browser refresh/controller restart may lose its request UUID.
                # An unfinished identical start still owns the original recording ID.
                job = next((j for j in self.jobs.values() if j['state'] in pending_states
                            and j['intent'] == intent and j['requested_filename'] == filename), None)
            if self.active or self.recorder.is_recording():
                raise UploadError('RECORDING_ACTIVE', '已有录制正在进行，请先停止')
            # A retry that already owns a path must never reset the active ROS readers.
            if _preflight is not None:
                metadata = _preflight(selection)
                if job is not None:
                    if job['metadata'].get('sensor_sources') != metadata.get('sensor_sources'):
                        raise UploadError('RECORDING_REQUEST_CONFLICT', '录制来源已变更，请重新发起录制')
                    for key in ('recording_start_scope', 'recording_waiting_for_actions'):
                        job['metadata'][key] = metadata[key]
            if intent['mode'] != 'local' and local_only(metadata):
                raise UploadError('LOCAL_RECORDING_ONLY', '模拟或锁定观测数据只能保存在本机')
            uploads_enabled = bool(self.platform.state.get('uploads_enabled', False))
            if intent['mode'] == 'platform':
                self.platform.require_uploads_enabled()
                upload_format = self.upload_format(job) if job is not None else self.platform.state['upload_format']
                reason = _format_incompatible(writer.save_format, upload_format)
                if reason:
                    raise UploadError('UPLOAD_FORMAT_UNAVAILABLE', reason)
            else:
                local_default = 'mcap' if writer.save_format == 'both' else writer.save_format
                if not uploads_enabled:
                    upload_format = local_default
                else:
                    candidate = self.upload_format(job) if job is not None else self.platform.state['upload_format']
                    upload_format = local_default if _format_incompatible(writer.save_format, candidate) else candidate
            if job is None:
                identity = uuid4().hex
                chosen = filename or ('ros2_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + identity[:8])
                chosen = Path(chosen).name
                if simulated(metadata):
                    chosen = SIMULATED_PREFIX + chosen
                if not chosen.endswith('.mcap'): chosen += '.mcap'
                job = dict(recording_id=identity, request_id=request_id, intent=intent,
                           requested_filename=filename, chosen_filename=chosen,
                           path=str((self.directory / '.lerobot_sources' if writer.save_format == 'lerobot' else self.directory / '.bundle_sources' if writer.save_format == 'mcap_mp4' else self.directory) / chosen),
                           state='preparing', error=None, binding=None, started_at=None, ended_at=None,
                           format=writer.save_format, upload_format=upload_format, video_fps=writer.lerobot_fps, metadata=copy.deepcopy(metadata or {}),
                           local_robot=None, upload_requested=False)
                if intent['mode'] == 'platform':
                    from ..recording.capture_formats import prepare_motion_metadata
                    if prepare_motion_metadata(job['metadata'], self.platform.config.get('ros', {})):
                        job['motion_capture_candidate'] = True
                # fsync before preflight/prepare: no network request can precede identity.
                self.save(job)
                self.jobs[identity] = job
            identity = job['recording_id']
            inputs_prepared = False
            motion = None
            try:
                if job['format'] != writer.save_format:
                    raise UploadError('CAPTURE_FORMAT_MISMATCH', '准备重试期间录制格式已变化，请恢复原格式')
                if intent['mode'] == 'platform':
                    source_format = SOURCE_FORMATS[upload_formats(job)[0]]
                    if job['format'] not in ('mcap', 'lerobot', 'both', 'mcap_mp4'):
                        raise UploadError('CAPTURE_FORMAT_UNSUPPORTED', '该保存方式尚未接入平台任务')
                    if not job.get('preparation'):
                        checked = self.platform.preflight(intent, source_format=source_format)
                        plan = checked['task'].get('capture_plan')
                        if not plan:
                            raise UploadError('CAPTURE_PLAN_REQUIRED', '任务采集方案待配置；不会使用默认方案或本地模式')
                        revision = intent.get('expected_plan_revision', plan['revision'])
                        if revision != plan['revision']:
                            raise UploadError('CAPTURE_REVISION_CONFLICT', '任务计划已变更；请刷新并明确重新选择方案')
                        job['preparation'] = {'checked': checked, 'command': {
                            'expected_plan_revision': revision, 'recording_id': identity,
                            'source_format': source_format}}
                        job['local_robot'] = checked['local_robot']
                        self.save(job)
                    preparation = job['preparation']
                    if self.upload_format(job) == 'both' and not job.get('lerobot_preparation'):
                        checked = self.platform.preflight(intent, source_format='LEROBOT_V3')
                        first, second = preparation['checked']['task']['capture_plan'], checked['task']['capture_plan']
                        if any(first[k] != second[k] for k in ('revision', 'scheme', 'output', 'mapping_version', 'mapping_sha256')):
                            raise UploadError('CAPTURE_REVISION_CONFLICT', '两种格式必须使用同一任务方案与设备映射；请刷新任务后重试')
                        job['lerobot_preparation'] = {'checked': checked, 'command': {
                            'expected_plan_revision': preparation['command']['expected_plan_revision'],
                            'recording_id': artifact_identity(job, 'lerobot'), 'source_format': 'LEROBOT_V3'}}
                        self.save(job)
                    if self.platform.identity_provider() != preparation['checked']['local_robot']:
                        raise UploadError('LOCAL_ROBOT_MISMATCH', '准备重试期间设备配置发生变化，请恢复原配置')
                    if not job.get('capture_snapshot'):
                        job['capture_snapshot'] = self.platform.prepare(preparation['checked'], preparation['command'])
                        job['state'] = 'prepared'
                        self.save(job)
                    snapshots_to_check = [job['capture_snapshot']]
                    if self.upload_format(job) == 'both':
                        snapshots = job.setdefault('capture_snapshots', {'MCAP': job['capture_snapshot']})
                        if 'LEROBOT_V3' not in snapshots:
                            other = job['lerobot_preparation']
                            snapshots['LEROBOT_V3'] = self.platform.prepare(other['checked'], other['command'])
                            self.save(job)
                        snapshots_to_check.append(snapshots['LEROBOT_V3'])
                    if job.get('motion_capture_candidate'):
                        from ..recording.motion_capture_projection import (
                            MOTION_CAPTURE_KEY, MOTION_CAPTURE_VERSION, projection_for_capture, standard_motion_mapping)
                        if all(standard_motion_mapping(item) for item in snapshots_to_check):
                            try:
                                motion = projection_for_capture(
                                    {**job['metadata'], 'recording_id': identity, MOTION_CAPTURE_KEY: MOTION_CAPTURE_VERSION},
                                    snapshots_to_check[0], snapshots_to_check[-1] if len(snapshots_to_check) > 1 else None)
                            except (KeyError, TypeError, ValueError) as exc:
                                raise UploadError('CAPTURE_STRUCTURE_MISMATCH', str(exc)) from exc
                    self.prepare_and_check(snapshots_to_check, writer, motion)
                    inputs_prepared = True
                    if not job['binding']:
                        job['binding'] = self.platform.bind(preparation['checked'])
                        self.save(job)
                else:
                    try:
                        job['local_robot'] = self.platform.identity_provider()
                    except UploadError:
                        job['local_robot'] = dict(local_robot_id='unconfigured', profile_id='unconfigured',
                            config_fingerprint='0'*64, serial_no=None, model_version_id=None)
            except UploadError as error:
                job.update(state='prepared' if job.get('capture_snapshot') else 'prepare_failed',
                           error=error.action, code=error.code)
                self.save(job)
                raise
            binding = job['binding']
            capture_metadata = {**job['metadata'], 'recording_id': identity,
                                'platform_task': json.dumps(binding, ensure_ascii=False) if binding else ''}
            from ..recording.motion_capture_projection import MOTION_CAPTURE_KEY, MOTION_CAPTURE_VERSION
            capture_metadata.pop(MOTION_CAPTURE_KEY, None)
            if motion is not None:
                capture_metadata[MOTION_CAPTURE_KEY] = MOTION_CAPTURE_VERSION
            capture_metadata.pop('capture_snapshot', None)
            capture_metadata.pop('capture_snapshots', None)
            if job.get('capture_snapshot'):
                capture_metadata['capture_snapshot'] = json.dumps(job['capture_snapshot'], ensure_ascii=False)
            if job.get('capture_snapshots'):
                capture_metadata['capture_snapshots'] = json.dumps(job['capture_snapshots'], ensure_ascii=False)
            try:
                # After this transition a crash is an interrupted capture, not a
                # permission to start again over possibly existing raw bytes.
                job.update(state='starting', started_at=now(), error=None, code=None)
                self.save(job)
                if (
                    not inputs_prepared
                    and self.prepare_recording is not None
                    and getattr(writer, 'prepare_capture_window', None) != self.prepare_recording
                    and getattr(writer, 'preflight_recording', None) != self.prepare_recording
                ):
                    self.prepare_recording()
                writer.lerobot_task = binding['task']['name'] if binding else self.default_lerobot_task
                job['path'] = writer.start(job['chosen_filename'], capture_metadata)
                window = getattr(writer, '_capture_window', None)
                window = window.snapshot() if window is not None else {}
                if window:
                    job['capture_window'] = window
                    job['started_at'] = datetime.fromtimestamp(
                        window['admission_start_ns']/1e9, timezone.utc).isoformat()
                job['state'] = 'armed' if _prepared_writer else 'recording'
                if _prepared_writer:
                    job['started_at'] = None
                else:
                    self.active = identity
                    self._sync_active_snapshot()
                self.save(job)
                if _receipt is not None:
                    _receipt['recording_id'] = identity
                return job['path']
            except Exception:
                job.update(state='failed', error='录制启动失败；请检查采集配置和保存目录')
                self.save(job)
                raise

    def _fail_pending_bundle_progress(self, job: dict | None, error_msg: str) -> None:
        if not job or 'mcap_mp4' not in job_artifact_formats(job):
            return
        raw_path = job.get('path')
        if not raw_path:
            return
        from ..recording.export_progress import ExportProgress, progress_path, read_progress

        target = Path(job.get('bundle_path') or self.directory / 'bundles' / Path(raw_path).stem)
        if (target / 'session.json').is_file():
            return
        p_file = progress_path(target)
        if not p_file.is_file():
            return
        if read_progress(p_file).get('state') == 'exporting':
            try:
                ExportProgress(p_file).update(
                    '打包失败', 0, state='error', error=error_msg, force=True, pid=None
                )
            except OSError:
                pass

    def stop(self, *, start_export: bool = True, defer_reason: str | None = None, defer_code: str | None = None):
        with self.lock:
            if not self.active:
                return self.status()
            job = self.jobs[self.active]
            if job.get('stop_retry_pending'):
                # Admission is closed, but the writer still owns the generation.
                # If draining fails again, leave the same task available for retry.
                self.recorder.stop(start_export=False)
                job.pop('stop_retry_pending')
                job.update(state='interrupted', ended_at=now())
                self.active = None
                self._sync_active_snapshot()
                self.save(job)
                return {**self.status(), 'error': job['error']}

            job['state'] = 'stopping'
            # For MCAP+video, start_export only announces a pending bundle.
            # Do that after the durable checkpoint, before submitting the worker.
            queue_bundle = start_export and job.get('format') == 'mcap_mp4'
            try:
                try:
                    stop_capture = getattr(self.recorder, 'request_capture_stop', None)
                    window = stop_capture() if stop_capture is not None else {}
                    if window:
                        job['capture_window'] = window
                        job['stop_requested_at'] = datetime.fromtimestamp(
                            window['stop_requested_ns']/1e9, timezone.utc).isoformat()
                    self._sync_active_snapshot()
                    self.save(job)
                except Exception as checkpoint_error:
                    # A failed checkpoint (notably ENOSPC) must never skip the
                    # actual stop, nor launch a second large export on a full disk.
                    try:
                        self.recorder.stop(start_export=False)
                    except Exception as cleanup_error:
                        job['stop_retry_pending'] = True
                        raise checkpoint_error from cleanup_error
                    raise
                try:
                    result = self.recorder.stop(start_export=start_export and not queue_bundle)
                except TimeoutError:
                    job['stop_retry_pending'] = True
                    raise
                job.update(ended_at=job.get('stop_requested_at') or now(), state='finalizing')
                # Preserve the writer receipt across background processing and
                # restarts. A ready artifact name alone cannot identify a file.
                if job.get('format') in ('mcap', 'both') and hasattr(result, 'sealed_files'):
                    job['_sealed_files'] = result.sealed_files
                if result.get('capture_window'):
                    job.update(capture_window=result['capture_window'],
                        capture_audit=result.get('capture_audit'), drained_at=now())
                if result.get('error'):
                    err_text = '录制未完整关闭，请检查原始文件'
                    job.update(state='interrupted', error=err_text)
                    self._fail_pending_bundle_progress(job, err_text)
                elif not start_export:
                    defer_msg = defer_reason or '磁盘空间不足，已暂停后台打包并保留原始 MCAP；清理空间后可重试整理'
                    job.update(
                        state='needs_attention',
                        code=defer_code or 'DISK_SPACE_LOW',
                        error=defer_msg,
                    )
                    self._fail_pending_bundle_progress(job, defer_msg)
                self.save(job)
            except Exception as exc:
                job['error'] = str(exc) or '录制未完整关闭，请检查原始文件'
                if not job.get('stop_retry_pending'):
                    job.update(state='interrupted', ended_at=now())
                try:
                    self.save(job)
                except Exception:
                    # Preserve the primary error if the state volume is still unavailable.
                    pass
                raise
            finally:
                if not job.get('stop_retry_pending'):
                    self.active = None
                self._sync_active_snapshot()
            if job['state'] == 'finalizing':
                if queue_bundle:
                    self.recorder._mark_bundle_export_pending()
                self.submit(job)
            elif job['state'] == 'interrupted':
                # The idle writer's status may already have cleared the error.
                return {**self.status(), 'error': job['error']}
            return self.status()

    def submit(self, job):
        if job['recording_id'] not in self.pending:
            self.pending.add(job['recording_id'])
            self.finalizer.submit(self.finish, job['recording_id'])

    def finish(self, identity):
        try:
            if self.closing.is_set():
                return
            with self.lock:
                job = copy.deepcopy(self.jobs[identity])
            source = Path(job['path'])
            if job.get('capture_snapshot'):
                from ..recording.topic_recorder import read_recording_metadata
                metadata = read_recording_metadata(source)
                if (metadata.get('recording_id') != identity or
                        json.loads(metadata.get('capture_snapshot', 'null')) != job['capture_snapshot'] or
                        json.loads(metadata.get('capture_snapshots', '{}')) != job.get('capture_snapshots', {})):
                    raise UploadError('CAPTURE_SNAPSHOT_MISMATCH', '源 MCAP 与已保存录制快照不一致，不能封存或改用默认方案')
            errors = []
            for fmt in job_artifact_formats(job):
                if fmt in job.get('deleted_formats', []):
                    continue
                try:
                    state = self.finish_artifact(job, fmt)
                    if state is None:
                        return
                    result = {'artifact_id': artifact_identity(job, fmt), 'state': state, 'error': None}
                except UploadError as error:
                    result = {'artifact_id': artifact_identity(job, fmt), 'state': 'needs_attention',
                              'error': error.action, 'code': error.code}
                    errors.append(result)
                    if fmt == 'mcap_mp4':
                        self._fail_pending_bundle_progress(job, error.action)
                with self.lock:
                    self.jobs[identity].setdefault('artifacts', {})[fmt] = result
                    self.save(self.jobs[identity])
            with self.lock:
                current = self.jobs[identity]
                states = [entry['state'] for entry in current['artifacts'].values()]
                current.update(state='needs_attention' if errors else 'queued' if 'queued' in states else 'ready',
                               error='；'.join(item['error'] for item in errors) if errors else None,
                               code=errors[0]['code'] if errors else None)
                self.save(current)
                ready_snapshot = copy.deepcopy(current) if not errors else None
            if ready_snapshot is not None:
                try:
                    self._maybe_reclaim_verified_bundle_source(ready_snapshot)
                except Exception:
                    pass
            if (ready_snapshot is not None and callable(self.on_recording_ready)
                    and not local_only(ready_snapshot.get('metadata'))):
                ready_ids = []
                src_path = Path(ready_snapshot['path'])
                for fmt in ready_snapshot.get('artifacts', {}):
                    if fmt == 'mcap':
                        if '_sealed_files' in ready_snapshot:
                            try:
                                self.on_recording_ready(
                                    [src_path.name], expected_files=ready_snapshot['_sealed_files']
                                )
                            except Exception:
                                logging.getLogger(__name__).exception("Cannot enqueue finalized MCAP")
                        else:
                            ready_ids.append(src_path.name)
                    elif fmt == 'lerobot':
                        ds_name = Path(ready_snapshot['dataset_path']).name if ready_snapshot.get('dataset_path') else src_path.stem
                        ready_ids.append('lerobot:' + ds_name)
                    elif fmt == 'mcap_mp4':
                        b_name = Path(ready_snapshot['bundle_path']).name if ready_snapshot.get('bundle_path') else src_path.stem
                        ready_ids.append('bundle:' + b_name)
                if ready_ids:
                    try:
                        self.on_recording_ready(ready_ids)
                    except Exception:
                        pass
        except BackgroundProcessStopped:
            # Keep finalizing/upload_pending durable so restart can resume the
            # same recording and upload identity after bounded shutdown.
            pass
        except BackgroundProcessError:
            err_msg = '后台整理进程异常，原始数据已保留，可重试整理'
            with self.lock:
                self.jobs[identity].update(state='needs_attention', code='ARTIFACT_WORKER_FAILED', error=err_msg)
                self.save(self.jobs[identity])
                failed_job = copy.deepcopy(self.jobs[identity])
            self._fail_pending_bundle_progress(failed_job, err_msg)
        except UploadError as error:
            with self.lock:
                self.jobs[identity].update(state='needs_attention', error=error.action, code=error.code)
                self.save(self.jobs[identity])
                failed_job = copy.deepcopy(self.jobs[identity])
            self._fail_pending_bundle_progress(failed_job, error.action)
        except Exception:
            err_msg = '整理失败，数据已保留，请检查文件后重试'
            with self.lock:
                self.jobs[identity].update(state='needs_attention', error=err_msg)
                self.save(self.jobs[identity])
                failed_job = copy.deepcopy(self.jobs[identity])
            self._fail_pending_bundle_progress(failed_job, err_msg)
        finally:
            with self.lock:
                self.pending.discard(identity)

    def finish_artifact(self, job, fmt):
        if self.closing.is_set():
            return None
        if fmt == 'lerobot':
            source = Path(job['path'])
            target = Path(job.get('dataset_path') or self.directory / 'lerobot' / source.stem)
            from ..recording.export_progress import progress_path
            import time
            # The converter is the existing recorder's independent process.
            # Wait on its durable progress, not the next recording's settings.
            while not job.get('adopted_dataset'):
                if self.closing.is_set():
                    return None  # Durable finalizing state will resume on next start.
                progress_file = progress_path(target)
                progress = read_json(progress_file) if progress_file.exists() else {}
                if progress.get('state') == 'completed': break
                if progress.get('state') == 'error':
                    raise UploadError('EXPORT_FAILED', 'LeRobot 整理失败，原始 MCAP 已保留')
                if progress.get('state') == 'exporting':
                    import os
                    try: os.kill(int(progress.get('pid', 0)), 0)
                    except (OSError, ValueError):
                        raise UploadError('EXPORT_INTERRUPTED', '转换进程已停止，源数据已保留，请恢复转换后重试') from None
                if progress.get('state') != 'exporting':
                    raise UploadError('EXPORT_INTERRUPTED', '转换尚未完成，原始 MCAP 已保留；请恢复转换后重试')
                time.sleep(0.2)
        from ..recording.artifact_jobs import seal_task_artifact
        upload = self.platform.upload
        cfg = upload._config(job['binding']['binding_id']) if job.get('binding') else upload.cfg
        return upload.artifact_process.call(seal_task_artifact, job, fmt,
            str(self.directory), str(upload.state_dir), cfg)

    def upload_recording(self, identity, selection=None, source_format=None, new_upload=False):
        self.platform.require_uploads_enabled()
        with self.lock:
            requested = identity
            job = self.jobs.get(identity)
            if job is None:
                job = next((j for j in self.jobs.values() if Path(j['path']).name == identity
                            or 'lerobot:' + (Path(j['dataset_path']).name if j.get('dataset_path') else Path(j['path']).stem) == identity
                            or 'bundle:' + (Path(j['bundle_path']).name if j.get('bundle_path') else Path(j['path']).stem) == identity
                            or any(artifact_identity(j, fmt) == identity for fmt in job_artifact_formats(j))), None)
            if job is None:
                job = self.adopt_history(identity)
            if local_only(job.get('metadata')) or Path(job['path']).name.startswith(SIMULATED_PREFIX):
                raise UploadError('LOCAL_RECORDING_ONLY', '模拟或锁定观测数据只能保存在本机')
            identity = job['recording_id']
            formats = upload_formats(job)
            if requested != identity:
                formats = ('lerobot',) if requested.startswith('lerobot:') or requested.endswith('-lerobot') else ('mcap_mp4',) if requested.startswith('bundle:') or requested.endswith('-mcap_mp4') else ('mcap',)
            if set(formats) & set(job.get('deleted_formats', [])):
                raise UploadError('ARTIFACT_MISSING', '该格式的本地文件已删除')
            if job['state'] in ('preparing', 'prepared', 'prepare_failed', 'starting', 'armed', 'recording', 'stopping', 'interrupted', 'failed', 'deleted'):
                raise UploadError('RECORDING_NOT_READY', '录制尚未完整关闭，原始数据已保留')
            if identity in self.pending:
                raise UploadError('ARTIFACT_BUSY', '正在整理本段数据，请稍后重试')
            if new_upload:
                format_by_source = {value: key for key, value in SOURCE_FORMATS.items()}
                if source_format not in format_by_source:
                    raise UploadError('UPLOAD_FORMAT_INVALID', '请选择有效的上传格式')
                if not selection or selection.get('mode') != 'platform':
                    raise UploadError('TASK_REQUIRED', '请选择目标任务')
                binding = self.platform.freeze(selection, remember=False, source_format=source_format)
                if binding['local_robot'].get('profile_id') != job['local_robot'].get('profile_id'):
                    raise UploadError('LOCAL_ROBOT_MISMATCH', '历史录制的机器人配置与当前配置不同')
                fmt = format_by_source[source_format]
                source_id = job.get('source_recording_id', identity)
                existing = next((j for j in self.jobs.values()
                    if j.get('source_recording_id', j['recording_id']) == source_id
                    and j.get('binding') and j['binding']['binding_id'] == binding['binding_id']
                    and self.upload_format(j) == fmt), None)
                if existing:
                    job = existing
                else:
                    source = Path(job['path'])
                    dataset = Path(job.get('dataset_path') or self.directory / 'lerobot' / source.stem)
                    if fmt == 'lerobot':
                        from ..recording.export_progress import progress_path
                        progress = read_json(progress_path(dataset)) if progress_path(dataset).exists() else {}
                        if not (dataset / 'meta/info.json').is_file() or progress.get('state') in ('exporting', 'error'):
                            raise UploadError('EXPORT_INCOMPLETE', 'LeRobot 数据集未完成，不能上传')
                    elif not source.is_file():
                        if source.parent.name == '.bundle_sources':
                            raise UploadError(
                                'MCAP_INCOMPLETE',
                                '原始 .bundle_sources 源包已回收，无法再次投递。'
                                f'如需保留后续录制的源包，请在 {site_root() / "hc-teleop"} 中设置 '
                                'HC_BUNDLE_SOURCE_POLICY=keep_recent 或 keep',
                            )
                        raise UploadError('MCAP_INCOMPLETE', '本地 MCAP 文件不存在')
                    job = copy.deepcopy(job)
                    job.update(recording_id=uuid4().hex, request_id=uuid4().hex,
                        source_recording_id=source_id, binding=binding, intent=copy.deepcopy(selection),
                        upload_format=fmt, upload_requested=True, state='upload_pending', error=None)
                    for field in ('artifacts', 'capture_snapshot', 'capture_snapshots', 'deleted_formats'):
                        job.pop(field, None)
                    if fmt == 'lerobot':
                        job.update(dataset_path=str(dataset), adopted_dataset=True)
                    self.save(job)
                    self.jobs[job['recording_id']] = job
                identity = job['recording_id']
                formats = (fmt,)
            if not job['binding']:
                if not selection or selection.get('mode') != 'platform':
                    raise UploadError('TASK_REQUIRED', '请为这条历史录制明确选择任务')
                checked = None
                for fmt in formats:
                    checked = self.platform.preflight(selection, remember=False, source_format=SOURCE_FORMATS[fmt])
                binding = self.platform.bind(checked, remember=False)
                # A manual association uploads the files explicitly selected here.
                binding['auto_upload'] = False
                if binding['local_robot'] != job['local_robot']:
                    raise UploadError('LOCAL_ROBOT_MISMATCH', '历史录制的机器人配置不同，不能自动改绑')
                descriptor_path = self.platform.upload.state_dir / (job['recording_id'] + '.json')
                if descriptor_path.exists():
                    descriptor = read_json(descriptor_path)
                    if descriptor.get('binding_id'):
                        raise UploadError('TASK_BINDING_MISMATCH', '已封存归属不能改变')
                # One durable intent, then finish() reconciles descriptor/queue.
                job.update(binding=binding, upload_requested=True, state='upload_pending')
                self.save(job)
            elif selection and (selection.get('task_id') != job['binding']['collection_task_id']
                                or selection.get('connection_id') != job['binding']['connection_id']):
                raise UploadError('TASK_BINDING_MISMATCH', '录制已固定任务，不能改投另一任务')
            job['upload_formats'] = sorted(set(job.get('upload_formats', [])) | set(formats))
            missing = False
            for fmt in formats:
                queued = next((j for j in self.platform.upload.queue.jobs()
                               if j.get('local_recording_id') == artifact_identity(job, fmt)), None)
                if queued:
                    self.platform.upload.queue.retry(queued['id'])
                else:
                    missing = True
            self.save(job)
            if missing:
                job.update(upload_requested=True, state='upload_pending', error=None)
                self.save(job)
                self.submit(job)
            # Explicit manual upload may enable the worker, but never the automatic switch.
            self.platform.state['worker_enabled'] = True
            self.platform.save()
            self.platform.upload.start()
            return {'ok': True, 'recording_id': job['recording_id']}

    def adopt_history(self, identifier):
        from ..recording.recording_datasets import resolve_dataset
        from ..recording.topic_recorder import read_recording_metadata
        target = resolve_dataset(self.directory, identifier)
        if dataset_local_only(target):
            raise UploadError('LOCAL_RECORDING_ONLY', '模拟数据只能保存在本机')
        dataset = target if identifier.startswith('lerobot:') else None
        if dataset:
            from ..recording.export_progress import progress_path, read_progress
            if read_progress(progress_path(dataset)).get('state') in ('exporting', 'error'):
                raise UploadError('EXPORT_INCOMPLETE', '历史数据集尚未完整整理，源文件已保留')
            # 1. Exact match by dataset name
            target = next((p for p in (self.directory / '.lerobot_sources' / (dataset.name+'.mcap'),
                                      self.directory / (dataset.name+'.mcap')) if p.is_file()), None)
            # 2. Match standard timestamp pattern (teleop_YYYYMMDD_HHMMSS)
            if target is None:
                import re
                match = re.search(r'teleop_\d{8}_\d{6}', dataset.name)
                if match:
                    base = match.group(0)
                    target = next((p for p in (self.directory / '.lerobot_sources' / (base+'.mcap'),
                                              self.directory / (base+'.mcap')) if p.is_file()), None)
            # 3. Match candidate stem before trailing suffixes (e.g. _sync_fixed, _full_timeline)
            if target is None and '_' in dataset.name:
                parts = dataset.name.split('_')
                for i in range(len(parts) - 1, 0, -1):
                    cand = '_'.join(parts[:i])
                    target = next((p for p in (self.directory / '.lerobot_sources' / (cand+'.mcap'),
                                              self.directory / (cand+'.mcap')) if p.is_file()), None)
                    if target:
                        break

            # 4. Fallback if source MCAP is truly missing/deleted: use dataset metadata directly
            if target is None:
                info_path = dataset / 'meta/info.json'
                if not info_path.is_file():
                    raise UploadError('LEGACY_OWNERSHIP_UNKNOWN', '缺少历史数据集的源 MCAP 或元数据，无法确认设备与采集时间')
                info = read_json(info_path)
                local = self.platform.identity_provider()
                robot_type = info.get('robot_type')
                if robot_type and robot_type != local.get('profile_id'):
                    raise UploadError('LOCAL_ROBOT_MISMATCH', '历史数据集的机器人配置不匹配')
                stamp = lambda ns: datetime.fromtimestamp(ns / 1e9, timezone.utc).isoformat()
                started_at, ended_at = None, None
                sync_file = dataset / 'meta/teleop_sync.json'
                if sync_file.is_file():
                    try:
                        sync_data = read_json(sync_file)
                        if sync_data.get('grid_start_log_time_ns') and sync_data.get('grid_end_log_time_ns'):
                            started_at = stamp(sync_data['grid_start_log_time_ns'])
                            ended_at = stamp(sync_data['grid_end_log_time_ns'])
                        elif sync_data.get('origin_log_time_ns'):
                            started_at = stamp(sync_data['origin_log_time_ns'])
                            ended_at = stamp(sync_data['origin_log_time_ns'] + int(1e9))
                    except Exception:
                        pass
                if not started_at or not ended_at:
                    mtime = dataset.stat().st_mtime
                    started_at = datetime.fromtimestamp(mtime, timezone.utc).isoformat()
                    ended_at = datetime.fromtimestamp(mtime + 1, timezone.utc).isoformat()

                identity = uuid4().hex
                job = dict(recording_id=identity, request_id=uuid4().hex, intent={'mode': 'local'},
                           requested_filename=dataset.name, path=str(dataset), state='ready', error=None,
                           binding=None, started_at=started_at, ended_at=ended_at,
                           format='lerobot', metadata={'profile_id': robot_type or local.get('profile_id')},
                           local_robot=local, upload_requested=False,
                           dataset_path=str(dataset), adopted_dataset=True)
                self.jobs[identity] = job
                self.save(job)
                return job

        if not target.is_file() or target.suffix != '.mcap':
            raise UploadError('LEGACY_RECORDING_UNSUPPORTED', '该历史格式需要原来的封存/上传流程')
        if target.is_symlink() or any(p.is_symlink() for p in target.parents):
            raise UploadError('UNSAFE_PATH')
        metadata = read_recording_metadata(target)
        local = self.platform.identity_provider()
        if metadata.get('profile_id') and metadata.get('profile_id') != local.get('profile_id'):
            raise UploadError('LOCAL_ROBOT_MISMATCH', '历史录制的机器人配置不匹配')
        from mcap.reader import make_reader
        with target.open('rb') as stream:
            summary = make_reader(stream).get_summary()
        if not summary or not summary.statistics or not summary.statistics.message_count:
            raise UploadError('MCAP_INCOMPLETE', '历史录制不完整或没有可确认的采集时间')
        statistics = summary.statistics
        stamp = lambda ns: datetime.fromtimestamp(ns / 1e9, timezone.utc).isoformat()
        binding = None
        if metadata.get('platform_task'):
            try:
                binding = json.loads(metadata['platform_task'])
            except Exception:
                binding = None
        identity = uuid4().hex
        job = dict(recording_id=identity, request_id=uuid4().hex, intent={'mode': 'platform' if binding else 'local'},
                   requested_filename=dataset.name if dataset else target.name, path=str(target), state='ready', error=None,
                   binding=binding, started_at=stamp(statistics.message_start_time),
                   ended_at=stamp(statistics.message_end_time), format='lerobot' if dataset else 'mcap', metadata=metadata,
                   local_robot=local, upload_requested=False)
        if dataset:
            info = read_json(dataset/'meta/info.json')
            if info.get('robot_type') != local['profile_id']:
                raise UploadError('LOCAL_ROBOT_MISMATCH', '历史数据集的机器人配置不匹配')
            job.update(dataset_path=str(dataset), adopted_dataset=True)
        self.jobs[identity] = job
        self.save(job)
        return job

    def confirm_start(self, recording_id, path, notify):
        """Serialize the final admission check and event with start and stop."""
        with self.lock:
            job = self.jobs.get(self.active)
            if job and job['state'] == 'stopping':
                return 'stop_retry_pending' if job.get('stop_retry_pending') else 'stopping'
            if (not job or self.active != recording_id or job['state'] != 'recording'
                    or job['path'] != path or not self.recorder.is_recording()):
                return 'replayed'
            notify()
            return 'started'

    def confirm_stop(self, stopped, notify):
        with self.lock:
            if self.active:
                return False
            if callable(getattr(type(self.recorder), 'confirm_stop', None)):
                return self.recorder.confirm_stop(stopped, notify)
            notify()
            return True

    def _read_active_snapshot(self):
        status_lock = self.__dict__.get('_status_lock')
        if status_lock is not None:
            with status_lock:
                return self.__dict__.get('_snapshot_revision', 0), self._active_job_snapshot
        if '_active_job_snapshot' in self.__dict__:
            return 0, self._active_job_snapshot
        return 0, self.jobs.get(self.active) if self.active else None

    def status(self):
        # No lifecycle lock across slow writer/platform reads. Track revisions
        # even for an idle -> active -> idle transition during a single read.
        selection = self.platform.recording_selection()
        corrections = self.corrections
        correction_status = corrections.status() if corrections else None
        for _ in range(3):
            revision, before = self._read_active_snapshot()
            writer_status = self.recorder.status()
            # Do not re-sample is_recording() after reading the path. Another
            # writer can already be accepting while its task is still starting.
            capturing = bool(writer_status.get('recording'))
            current, active_snap = self._read_active_snapshot()
            if current == revision and before is active_snap:
                break
        else:
            # Under sustained churn don't attach stale writer data to a new task.
            capturing = bool(active_snap and active_snap['state'] == 'recording')
            path = active_snap.get('path', '') if active_snap else ''
            writer_status = {'path': path, 'active_file': Path(path).name if capturing else ''}
        task_job = copy.deepcopy(active_snap) if active_snap is not None else None
        needs_stop = bool(task_job and (task_job.get('stop_retry_pending') or writer_status.get('writer_needs_stop')))
        return {
            **writer_status,
            'task_recording': task_job,
            'recording': capturing or needs_stop or bool(correction_status and correction_status.get('active')),
            'recording_selection': selection,
            'corrections': correction_status,
        }

    def _capture_active(self):
        return self.recorder.is_recording() or bool(self.corrections and self.corrections.active)

    def is_recording(self):
        # Web and VR use this flag to offer stop. TopicRecorder stops accepting
        # samples before draining, so it can already report idle on a timeout.
        capturing = self._capture_active()
        active = self.__dict__.get('_active_job_snapshot')
        return capturing or bool(active and (active.get('stop_retry_pending') or writer_needs_stop(self.recorder)))

    def records(self):
        with self.lock:
            rows = [copy.deepcopy(job) for job in self.jobs.values() if job['state'] not in ('armed', 'discarded')]
            for row in rows:
                row.pop('_sealed_files', None)
            return rows

    def upload_records(self):
        rows = []
        for job in self.records():
            # This table is an upload history, so only expose the format(s)
            # frozen for upload. Other locally saved artifacts remain visible
            # in the local recording list and must not look queued here.
            for fmt in upload_formats(job):
                artifact = job.get('artifacts', {}).get(fmt, {})
                row = {**job, **artifact, 'recording_id': artifact_identity(job, fmt), 'format': fmt}
                row['upload_target'] = ('lerobot:' + Path(job['path']).stem if fmt == 'lerobot' else
                                        'bundle:' + Path(job['path']).stem if fmt == 'mcap_mp4' else Path(job['path']).name)
                row['display_name'] = (Path(job.get('dataset_path') or job['path']).stem
                                       if fmt == 'lerobot' else Path(job['path']).stem
                                       if fmt == 'mcap_mp4' else Path(job['path']).name)
                rows.append(row)
        return rows

    def upload_record_summaries(self):
        """Return only fields rendered by the live upload-history table.

        Unlike ``upload_records``, this deliberately avoids deep-copying each
        capture plan and metadata snapshot.  The dashboard polls this view
        during teleoperation, when copying those immutable documents would
        otherwise contend with the video encoder for the Python GIL.
        """
        rows = []
        with self.lock:
            jobs = tuple(self.jobs.values())
            for job in jobs:
                if job['state'] in ('armed', 'discarded'):
                    continue
                for fmt in upload_formats(job):
                    artifact = job.get('artifacts', {}).get(fmt, {})
                    source = Path(job['path'])
                    row = {
                        'recording_id': artifact_identity(job, fmt),
                        'path': str(artifact.get('path') or job['path']),
                        'state': artifact.get('state', job['state']),
                        'format': fmt,
                        'upload_target': (
                            'lerobot:' + source.stem if fmt == 'lerobot' else
                            'bundle:' + source.stem if fmt == 'mcap_mp4' else source.name
                        ),
                        'display_name': (
                            Path(job.get('dataset_path') or job['path']).stem
                            if fmt == 'lerobot' else source.stem
                            if fmt == 'mcap_mp4' else source.name
                        ),
                    }
                    for key in ('source_recording_id', 'error', 'upload_format'):
                        value = artifact.get(key, job.get(key))
                        if value is not None:
                            row[key] = value
                    task = (job.get('binding') or {}).get('task') or {}
                    if task.get('name'):
                        row['binding'] = {'task': {'name': task['name']}}
                    checked_task = ((job.get('preparation') or {}).get('checked') or {}).get('task') or {}
                    if checked_task.get('name'):
                        row['preparation'] = {'checked': {'task': {'name': checked_task['name']}}}
                    rows.append(row)
        return rows

    def list_recordings(self, format_filter='all', identifier='', compact=False):
        files = self.recorder.list_recordings(format_filter, identifier, compact)
        with self.lock:
            hidden = {Path(job['path']).name for job in self.jobs.values() if job['state'] == 'armed'}
            files = [item for item in files if item['filename'] not in hidden]
            by_identifier = {}
            for job in self.jobs.values():
                source = Path(job['path'])
                by_identifier[source.name] = job
                lerobot_name = Path(job['dataset_path']).name if job.get('dataset_path') else source.stem
                by_identifier['lerobot:' + lerobot_name] = job
                bundle_name = Path(job['bundle_path']).name if job.get('bundle_path') else source.stem
                by_identifier['bundle:' + bundle_name] = job
            for item in files:
                identifier = item.get('id') or item['filename']
                job = by_identifier.get(identifier)
                if job:
                    if job['state'] in ('starting', 'recording', 'stopping'):
                        item['is_current'] = True
                    projection = copy.deepcopy(job)
                    fmt = 'lerobot' if identifier.startswith('lerobot:') else 'mcap_mp4' if identifier.startswith('bundle:') else 'mcap'
                    projection.update(projection.get('artifacts', {}).get(fmt, {}))
                    projection['artifact_id'] = artifact_identity(job, fmt)
                    item['platform_recording'] = projection
        return files

    def update_recording(self, identifier, updates):
        from ..recording.dataset_metadata import (
            RecordingConflictError,
            validate_metadata_updates,
            validate_new_filename,
        )
        from ..recording.recording_datasets import resolve_dataset

        cleaned = validate_metadata_updates(updates)
        with self.lock:
            target = resolve_dataset(self.directory, identifier)
            resolved_target = target.resolve()
            fmt = 'lerobot' if identifier.startswith('lerobot:') else 'mcap_mp4' if identifier.startswith('bundle:') else 'mcap'
            job = next((
                j for j in self.jobs.values()
                if Path(j['path']).name == identifier
                or 'lerobot:' + (Path(j['dataset_path']).name if j.get('dataset_path') else Path(j['path']).stem) == identifier
                or 'bundle:' + (Path(j['bundle_path']).name if j.get('bundle_path') else Path(j['path']).stem) == identifier
            ), None)
            if job and job['state'] in ('starting', 'armed', 'recording', 'stopping'):
                raise RecordingConflictError('录制尚未结束，不能修改信息')

            wants_rename = False
            new_name = target.name
            if 'filename' in cleaned:
                new_name, _ = validate_new_filename(identifier, target, cleaned['filename'])
                wants_rename = new_name != target.name

            if wants_rename:
                for queued_job in self.platform.upload.queue.jobs():
                    root = Path(queued_job['root'])
                    if root.resolve() == resolved_target or any(
                        (root / a['path']).resolve() == resolved_target
                        for a in queued_job['manifest']['assets']
                    ):
                        raise RecordingConflictError('录制仍被上传队列引用，不能重命名文件名；仍可修改任务、标签和备注')
                if job:
                    if job['state'] in ('finalizing', 'upload_pending') or job['recording_id'] in self.pending:
                        raise RecordingConflictError('录制仍在整理中，不能重命名文件名；仍可修改任务、标签和备注')
                    if job.get('binding'):
                        raise RecordingConflictError('录制已绑定平台上传任务，不能重命名文件名；仍可修改任务、标签和备注')
                    ids = {artifact_identity(job, f) for f in job_artifact_formats(job)}
                    queued = any(j.get('local_recording_id') in ids for j in self.platform.upload.queue.jobs())
                    if queued:
                        raise RecordingConflictError('录制有上传记录，不能重命名文件名；仍可修改任务、标签和备注')

            result = self.recorder.update_recording(identifier, updates)
            if result.get('renamed') and job:
                new_id = result['id']
                if new_id.startswith('lerobot:'):
                    job['dataset_path'] = str((self.directory / 'lerobot' / new_name).resolve())
                elif new_id.startswith('bundle:'):
                    job['bundle_path'] = str((self.directory / 'bundles' / new_name).resolve())
                else:
                    job['path'] = str((self.directory / new_name).resolve())
                    job['chosen_filename'] = new_name
                descriptor_path = self.platform.upload.state_dir / (artifact_identity(job, fmt) + '.json')
                if descriptor_path.is_file() and not descriptor_path.is_symlink():
                    try:
                        descriptor = read_json(descriptor_path)
                        if not descriptor.get('binding_id'):
                            descriptor_path.unlink(missing_ok=True)
                    except (OSError, ValueError, TypeError):
                        pass
                self.save(job)

        list_fmt = 'lerobot' if result['id'].startswith('lerobot:') else 'bundle' if result['id'].startswith('bundle:') else 'mcap'
        items = self.list_recordings(list_fmt, result['id'], compact=True)
        if items:
            result['item'] = items[0]
        return result

    def delete_recording(self, filename):
        with self.lock:
            from ..recording.recording_datasets import resolve_dataset
            job = next((job for job in self.jobs.values() if Path(job['path']).name == filename
                        or 'lerobot:' + (Path(job['dataset_path']).name if job.get('dataset_path') else Path(job['path']).stem) == filename
                        or 'bundle:' + (Path(job['bundle_path']).name if job.get('bundle_path') else Path(job['path']).stem) == filename), None)
            target = None
            try:
                target = resolve_dataset(self.directory, filename)
            except FileNotFoundError:
                if job and (job.get('started_at') is None or job.get('state') in ('prepared', 'prepare_failed')):
                    job.update(state='deleted', error=None)
                    (self.state_dir / f"{job['recording_id']}.json").unlink(missing_ok=True)
                    self.jobs.pop(job['recording_id'], None)
                    return {'deleted': filename, 'freed_bytes': 0}
                if not str(filename).startswith(('lerobot:', 'bundle:')):
                    raise
            if target is not None:
                for queued_job in self.platform.upload.queue.jobs():
                    root = Path(queued_job['root'])
                    if root == target or any(root/a['path'] == target for a in queued_job['manifest']['assets']):
                        raise ValueError('录制仍被上传队列引用，不能删除')
            if job:
                if job['state'] in ('starting', 'armed', 'recording', 'stopping'):
                    raise ValueError('录制尚未结束，不能删除')
                ids = {artifact_identity(job, fmt) for fmt in job_artifact_formats(job)}
                queued = any(j.get('local_recording_id') in ids for j in self.platform.upload.queue.jobs())
                if queued or job['recording_id'] in self.pending:
                    raise ValueError('录制有上传记录或仍在整理，不能删除；请先处理该录制作业')
            result = self.recorder.delete_recording(filename)
            if job:
                fmt = 'lerobot' if filename.startswith('lerobot:') else 'mcap_mp4' if filename.startswith('bundle:') else 'mcap'
                job['deleted_formats'] = sorted(set(job.get('deleted_formats', [])) | {fmt})
                job.setdefault('artifacts', {})[fmt] = {'artifact_id': artifact_identity(job, fmt), 'state': 'deleted'}
                if set(job['deleted_formats']) == set(job_artifact_formats(job)):
                    job.update(state='deleted', error=None)
                self.save(job)
            return result

    def close(self):
        if self.corrections: self.stop_corrections()
        self.stop()
        self.closing.set()
        self.platform.upload.artifact_process.close()
        self.finalizer.shutdown(wait=True)
        self.recorder.shutdown()

    shutdown = close
