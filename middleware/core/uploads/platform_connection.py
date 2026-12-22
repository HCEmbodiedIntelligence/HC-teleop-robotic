"""Service-owned platform connections; browser requests never carry long-lived tokens."""
from __future__ import annotations

import copy
import hashlib
import json
import os
import stat
import threading
from pathlib import Path
from urllib.parse import parse_qs, quote, urlencode, urlsplit, urlunsplit
from uuid import uuid4

from humanoid_upload.common import UploadError, atomic_json, canonical, read_json
from humanoid_upload.http import Http
from humanoid_upload.capture_plan import OWNERSHIP_FIELDS, validate_snapshot

from .upload_service import UploadService


def local_robot(config, config_dir):
    """Read the profile actually selected by the running service, never a recording file."""
    import yaml
    profile_id = str(os.environ.get('HC_ROBOT_NAME') or config.get('robot_profiles', {}).get('active', '')).strip()
    root = Path(os.environ.get('HC_ROBOT_CONFIG_ROOT') or config.get('robot_profiles', {}).get('root', '../adapters/robots'))
    root = root if root.is_absolute() else Path(config_dir) / root
    path = root / profile_id
    try:
        profile = yaml.safe_load((path / 'profile.yaml').read_text())
        controller_name = profile.get('primary_config', 'controller_v23.yml')
        controller = yaml.safe_load((path / controller_name).read_text())
        # Fingerprint the hardware model and selected profile, excluding connection
        # settings, camera rates and other operational preferences.
        hardware = {'profile_id': profile_id, 'robot_name': profile.get('robot_name'),
                    'model': controller.get('model', {})}
        urdf = path / profile.get('urdf', '')
        if urdf.is_file():
            hardware['urdf_sha256'] = hashlib.sha256(urdf.read_bytes()).hexdigest()
        identity = str(profile.get('local_robot_id') or profile.get('robot_name') or profile_id)
        return dict(local_robot_id=identity, profile_id=profile_id,
                    config_fingerprint=hashlib.sha256(canonical(hardware)).hexdigest(),
                    serial_no=profile.get('serial_no'), model_version_id=profile.get('model_version_id'))
    except (OSError, ValueError, TypeError, AttributeError):
        raise UploadError('LOCAL_ROBOT_CONFIG_INVALID', '无法读取正在使用的机器人配置，请先检查机器人配置') from None


def _credential_filename(base, organization_id, robot_id, identity):
    key = hashlib.sha256(canonical([base, organization_id, robot_id, identity])).hexdigest()
    return key + '.token'


class PlatformConnection:
    def __init__(self, config, config_dir, data_directory, *, identity_provider=None):
        self.config, self.config_dir = copy.deepcopy(config), Path(config_dir)
        legacy = copy.deepcopy(config.get('uploads', {}))
        queue = Path(legacy.get('queue_directory', '../runtime/upload_queue')).expanduser()
        queue = queue if queue.is_absolute() else self.config_dir / queue
        self.directory = queue.resolve()
        self._lock = threading.RLock()
        self._selection_lock = threading.Lock()
        self._connection_generation = 0
        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread = None
        self.activity_provider = lambda: 'IDLE'
        self.identity_provider = identity_provider or (lambda: local_robot(self.config, self.config_dir))
        artifact_dir = config['ros']['recording'].get('artifact_state_dir')
        artifact_dir = Path(artifact_dir) if artifact_dir else self.directory / 'artifacts'
        if not artifact_dir.is_absolute(): artifact_dir = self.config_dir / artifact_dir
        self.legacy_auto = bool(legacy.get('enabled') and legacy.get('auto_enqueue'))
        self.upload = UploadService({**legacy, 'enabled': True, 'auto_enqueue': False,
                                    'queue_directory': str(self.directory)},
                                   artifact_state_dir=artifact_dir, data_directory=data_directory)
        self.path = self.directory / 'connections.json'
        self.state = read_json(self.path) if self.path.exists() else {
            'version': 1, 'connections': {}, 'current': None, 'recent': None,
            'auto_upload': bool(legacy.get('auto_enqueue', False)),
            'worker_enabled': bool(legacy.get('enabled', False)),
            'uploads_enabled': bool(legacy.get('enabled', True)),
        }
        if 'uploads_enabled' not in self.state:
            self.state['uploads_enabled'] = bool(legacy.get('enabled', True))
            self.save()
        if 'upload_format' not in self.state:
            saved = config['ros']['recording'].get('format', 'mcap')
            self.state['upload_format'] = saved if saved in ('lerobot', 'mcap_mp4') else 'mcap'
            self.save()
        self.error = None
        for entry in self.state['connections'].values():
            entry['verified'] = False
        if not self.state['current'] and self.upload.default_binding_id:
            binding = self.upload.bindings[self.upload.default_binding_id]
            connection = {k: binding[k] for k in self.upload.binding_fields if k != 'task_id'}
            connection.update(robot_name=binding['robot_id'], platform_name='HC DataPlatform',
                              organization_id=None, local_robot=None, verified=False)
            identity = hashlib.sha256(canonical(connection)).hexdigest()
            self.state['connections'][identity] = connection
            self.state['current'] = identity
            self.state['recent'] = {'connection_id': identity, 'task_id': binding['task_id']}
            self.save()

    def save(self):
        atomic_json(self.path, self.state)

    def require_uploads_enabled(self):
        if not self.state.get('uploads_enabled', False):
            raise UploadError('UPLOAD_DISABLED', '上传总开关已关闭；本地录制仍可使用')

    def connection(self, identity=None):
        with self._lock:
            identity = identity or self.state['current']
            if identity not in self.state['connections']:
                raise UploadError('CONNECTION_REQUIRED', '请先粘贴平台连接链接')
            connection = copy.deepcopy(self.state['connections'][identity])
            connection['credential_ref'] = self._credential_ref(connection)
            return connection

    def _credential_ref(self, connection):
        # A moved queue retains absolute paths to its original managed credentials.
        ref = connection['credential_ref']
        identity = connection.get('ingest_identity_id')
        if not identity or not ref.startswith('file:/'):
            return ref
        old = Path(ref[5:])
        name = _credential_filename(connection['platform_base_url'], connection['organization_id'],
                                    connection['robot_id'], identity)
        current = self.directory / 'credentials' / name
        if (old == current or old.parts[-3:] != current.parts[-3:] or old.exists()
                or old.is_symlink() or any(p.is_symlink() for p in old.parents)):
            return ref
        if current.parent.is_symlink() or current.is_symlink():
            raise UploadError('CREDENTIAL_FILE_PERMISSIONS')
        try:
            info = current.lstat()
        except FileNotFoundError:
            return ref
        except OSError:
            raise UploadError('CREDENTIAL_FILE_PERMISSIONS') from None
        if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077 or info.st_uid != os.getuid():
            raise UploadError('CREDENTIAL_FILE_PERMISSIONS')
        return 'file:' + str(current)

    def request(self, connection, method, endpoint, payload=None, *, redeem=False):
        cfg = {**self.upload.cfg, **connection}
        http = Http(cfg)
        url = connection['platform_base_url'] + '/api/v1/robot-ingest/' + endpoint
        if redeem:
            # One-time ticket in POST body, without old platform Authorization.
            return http.request(method, url, payload=payload, anonymous=True)
        return http.request(method, url, payload=payload)

    def connect(self, link):
        self.require_uploads_enabled()
        try:
            parts = urlsplit(link.strip())
            ticket = parse_qs(parts.fragment, strict_parsing=True)['robot-connect'][0]
            if (parts.scheme not in ('http', 'https') or not parts.hostname or parts.username
                    or parts.password or parts.query or len(ticket) < 32 or len(link) > 4096):
                raise ValueError()
            base = urlunsplit((parts.scheme, parts.netloc, parts.path.rstrip('/'), '', ''))
        except (ValueError, KeyError, TypeError, AttributeError):
            raise UploadError('CONNECTION_LINK_INVALID', '请粘贴平台“接入详情”复制的完整连接链接') from None
        with self._lock:
            local = self.identity_provider()
            key = hashlib.sha256(canonical([base, ticket])).hexdigest()
            pending_path = self.directory / 'connection-attempts' / (key + '.json')
            # Persist only a hash of the ticket. The operator can paste the same
            # link after a crash; the original request ID and configuration survive.
            if pending_path.exists():
                pending = read_json(pending_path)
                if pending['local_robot'] != local:
                    raise UploadError('LOCAL_ROBOT_MISMATCH', '连接重试期间机器人配置已变化')
            else:
                pending = {'request_id': uuid4().hex, 'local_robot': local}
                atomic_json(pending_path, pending)
            response = self.request({'platform_base_url': base}, 'POST', 'connections:redeem',
                                    {**pending, 'ticket': ticket}, redeem=True)
            token = response.get('token')
            if (not isinstance(token, str) or not token.startswith('hcri_')
                    or response.get('local_robot') != local or not response.get('robot_id')):
                raise UploadError('CONNECTION_RESPONSE_INVALID')
            # A managed credential slot is scoped to one platform/org/identity.
            # Renewing that identity repairs old jobs without rewriting their
            # frozen target. External legacy credential references stay intact.
            filename = _credential_filename(base, response['organization_id'], response['robot_id'],
                                            response.get('ingest_identity_id') or key)
            credential_path = self.directory / 'credentials' / filename
            if credential_path.parent.is_symlink() or not credential_path.parent.resolve().is_relative_to(self.directory):
                raise UploadError('CREDENTIAL_FILE_PERMISSIONS', '凭据目录不能使用外部链接')
            credential_path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
            if credential_path.is_symlink():
                raise UploadError('CREDENTIAL_FILE_PERMISSIONS')
            import tempfile
            fd, tmp = tempfile.mkstemp(dir=credential_path.parent)
            try:
                with os.fdopen(fd, 'w') as out:
                    out.write(token); out.flush(); os.fsync(out.fileno())
                os.replace(tmp, credential_path)
                parent_fd = os.open(credential_path.parent, os.O_RDONLY | os.O_DIRECTORY)
                try: os.fsync(parent_fd)
                finally: os.close(parent_fd)
            finally:
                if os.path.exists(tmp): os.unlink(tmp)
            connection = {k: response[k] for k in ('organization_id', 'robot_id', 'robot_name', 'platform_name', 'local_robot')}
            connection.update(platform_base_url=base, credential_ref='file:' + str(credential_path),
                              local_robot_id=local['local_robot_id'], verified=True,
                              ingest_identity_id=response.get('ingest_identity_id'))
            identity = hashlib.sha256(canonical(connection)).hexdigest()
            first = not self.state['connections']
            next_state = copy.deepcopy(self.state)
            next_state['connections'][identity] = connection
            next_state['current'] = identity
            if identity != self.state['current']:
                next_state['recent'] = None
                next_state['recording_selection'] = {'mode': 'local'}
            if first:
                next_state['auto_upload'] = True
            next_state['worker_enabled'] = True
            atomic_json(self.path, next_state)
            with self._selection_lock:
                self.state = next_state
            self._connection_generation += 1
            self.error = None
            self.upload.start()
        # Failure to list tasks doesn't destroy a successfully saved connection.
        return self.status()

    def verify(self):
        self.require_uploads_enabled()
        with self._lock:
            connection_id = self.state['current']
            generation = self._connection_generation
            if not connection_id:
                return self.status()
            connection = self.connection(connection_id)
        try:
            info = self.request(connection, 'GET', 'me')
            if info['robot_id'] != connection['robot_id']:
                raise UploadError('ROBOT_IDENTITY_MISMATCH')
            local = self.identity_provider()
            if info.get('local_robot') and info['local_robot'] != local:
                raise UploadError('LOCAL_ROBOT_MISMATCH', '请检查当前机器人配置，不能以连接绕过模型校验')
        except UploadError as error:
            with self._lock:
                if generation != self._connection_generation:
                    return self.status()
                self.state['connections'][connection_id]['verified'] = False
                self.error = error.code
            raise
        with self._lock:
            if generation == self._connection_generation:
                saved = self.state['connections'][connection_id]
                saved.update({k: info[k] for k in ('organization_id', 'robot_name', 'platform_name')})
                saved['verified'] = True
                self.save()
                self.error = None
        return self.status()

    def tasks(self, **query):
        self.require_uploads_enabled()
        identity = query.pop('connection_id', None) or self.state['current']
        connection = self.connection(identity)
        source_format = self.source_format
        result = self.request(connection, 'GET', 'tasks?' + urlencode({'source_format': source_format, **query}))
        return {**result, 'connection_id': identity}

    @property
    def source_format(self):
        from ..recording.capture_formats import SOURCE_FORMATS, artifact_formats
        return SOURCE_FORMATS[artifact_formats(self.state['upload_format'])[0]]

    def preflight(self, selection, *, remember=True, source_format=None):
        """Read availability only. A form selection cannot create bindings or lock plans."""
        if not isinstance(selection, dict) or selection.get('mode') not in ('local', 'platform'):
            raise UploadError('RECORDING_SELECTION_REQUIRED', '请选择平台任务或留空保存到本机')
        if selection['mode'] == 'local':
            return None
        self.require_uploads_enabled()
        identity = selection.get('connection_id')
        if not identity or not selection.get('task_id'):
            raise UploadError('TASK_REQUIRED', '请先选择采集任务')
        if remember and identity != self.state['current']:
            raise UploadError('CONNECTION_CHANGED', '平台连接已变化，请刷新页面并重新选择任务')
        connection = self.connection(identity)
        local = self.identity_provider()
        if connection.get('local_robot') and local != connection['local_robot']:
            raise UploadError('LOCAL_ROBOT_MISMATCH', '当前配置与连接设备不一致，请检查机器人配置')
        task = self.request(connection, 'POST', 'tasks/' + quote(selection['task_id'], safe='') + ':preflight',
                            {'source_format': source_format or self.source_format, 'local_robot': local})
        if not task.get('selectable') or task['collection_task_id'] != selection['task_id']:
            reason = task.get('reason') or 'TASK_UNAVAILABLE'
            raise UploadError(reason, '任务不可用：' + reason + '；请检查任务方案与设备映射')
        ownership = task['ownership']
        if connection.get('organization_id') and ownership['organization_id'] != connection['organization_id']:
            raise UploadError('ROBOT_IDENTITY_MISMATCH')
        return {'platform_base_url': connection['platform_base_url'], 'robot_id': connection['robot_id'],
                'collection_task_id': selection['task_id'], 'connection_id': identity,
                'task': task, 'local_robot': local,
                'auto_upload': self.state['auto_upload'] and self.state['worker_enabled']}

    def bind(self, checked, *, remember=True):
        self.require_uploads_enabled()
        with self._lock:
            identity = checked['connection_id']
            if remember and identity != self.state['current']:
                raise UploadError('CONNECTION_CHANGED', '平台连接已变化，请刷新页面并重新选择任务')
            connection = self.connection(identity)
            if connection['robot_id'] != checked['robot_id'] or connection['platform_base_url'] != checked['platform_base_url']:
                raise UploadError('ROBOT_IDENTITY_MISMATCH')
            values = {k: connection[k] for k in self.upload.binding_fields if k != 'task_id'}
            binding = self.upload.set_binding({**values, 'task_id': checked['collection_task_id']})
            if remember:
                self.state['recent'] = {'connection_id': identity, 'task_id': checked['collection_task_id']}
                self.save()
            return {**copy.deepcopy(checked), **binding}

    def freeze(self, selection, *, remember=True, source_format=None):
        """Explicit legacy history association, without inventing a historical snapshot."""
        checked = self.preflight(selection, remember=remember, source_format=source_format)
        return self.bind(checked, remember=remember) if checked else None

    def prepare(self, checked, command):
        """Caller must durably save checked and command before this network call."""
        self.require_uploads_enabled()
        connection = self.connection(checked['connection_id'])
        if self.identity_provider() != checked['local_robot']:
            raise UploadError('LOCAL_ROBOT_MISMATCH', '准备重试期间设备配置发生变化，请恢复原配置')
        snapshot = self.request(connection, 'POST', 'tasks/' + quote(checked['collection_task_id'], safe='') + ':prepare-recording', command)
        plan = checked['task']['capture_plan']
        expected = {key: checked['task']['ownership'][key] for key in OWNERSHIP_FIELDS}
        expected.update(robot_id=checked['robot_id'], recording_id=command['recording_id'],
                        source_format=command['source_format'], plan_revision=command['expected_plan_revision'])
        expected.update({key: plan[key] for key in ('plan_sha256', 'scheme', 'mapping_version', 'mapping_sha256', 'output')})
        return validate_snapshot(snapshot, **expected)

    def recording_selection(self):
        with self._selection_lock:
            state = self.state
            if not state.get('uploads_enabled', False):
                return {'mode': 'local'}
            # Older releases only remembered a recent upload task. That is not
            # consent to use it for future captures, so default to local capture.
            return copy.deepcopy(state.get('recording_selection', {'mode': 'local'}))

    def set_recording_selection(self, selection):
        with self._lock:
            checked = self.preflight(selection)
            value = {'mode': selection['mode']}
            if value['mode'] == 'platform':
                value.update(connection_id=selection['connection_id'], task_id=selection['task_id'])
                plan = checked['task'].get('capture_plan')
                if not plan:
                    raise UploadError('CAPTURE_PLAN_REQUIRED', '任务采集方案待配置；请在平台配置后重新选择')
                if selection.get('expected_plan_revision', plan['revision']) != plan['revision']:
                    raise UploadError('CAPTURE_REVISION_CONFLICT', '任务计划已变更；请刷新并明确重新选择方案')
                value['expected_plan_revision'] = plan['revision']
            next_state = {**self.state, 'recording_selection': value}
            atomic_json(self.path, next_state)
            with self._selection_lock:
                self.state = next_state
            return {'recording_selection': copy.deepcopy(value)}

    def set_upload_format(self, value):
        self.require_uploads_enabled()
        if value not in ('mcap', 'mcap_mp4', 'lerobot', 'both'):
            raise UploadError('UPLOAD_FORMAT_INVALID', '请选择 MCAP、MCAP＋MP4 原始包、LeRobot 或双份上传')
        with self._lock:
            self.state['upload_format'] = value
            self.save()
        return self.status()

    def set_auto(self, enabled):
        self.require_uploads_enabled()
        if type(enabled) is not bool:
            raise UploadError('UPLOAD_REQUEST_INVALID')
        with self._lock:
            self.state['auto_upload'] = enabled
            if enabled: self.state['worker_enabled'] = True
            self.save()
        if enabled: self.upload.start()
        return self.status()

    def set_enabled(self, enabled):
        if type(enabled) is not bool:
            raise UploadError('UPLOAD_REQUEST_INVALID')
        with self._lock:
            with self._selection_lock:
                self.state['uploads_enabled'] = enabled
                self.state['worker_enabled'] = enabled
            self.save()
        if enabled:
            self.upload.start()
            self._start_heartbeat()
        else:
            self._stop_heartbeat()
            # The artifact helper also finalizes local recordings; keep it
            # available while stopping the network upload worker completely.
            self.upload.stop()
        return self.status()

    def status(self):
        with self._lock:
            current = self.state['current']
            connection = self.state['connections'].get(current)
            enabled = self.state.get('uploads_enabled', False)
            return {'connection': ({k: connection[k] for k in
                    ('platform_base_url', 'platform_name', 'robot_id', 'robot_name', 'organization_id', 'verified')}
                    | {'id': current}) if connection else None,
                    'recent': copy.deepcopy(self.state['recent']), 'error': self.error,
                    'recording_selection': self.recording_selection(),
                    'processes': {'artifacts': self.upload.artifact_process.status(), 'upload': self.upload.upload_process.status()},
                    'uploads_enabled': enabled,
                    'auto_upload': enabled and self.state['auto_upload'],
                    'upload_format': self.state['upload_format'],
                    'jobs': self.upload.jobs() if enabled else []}

    def start(self):
        if not self.state.get('uploads_enabled', False):
            return
        self._resume_legacy()
        if self.state['worker_enabled']: self.upload.start()
        self._start_heartbeat()

    def _start_heartbeat(self):
        if self._heartbeat_thread is None or not self._heartbeat_thread.is_alive():
            self._heartbeat_stop.clear()
            self._heartbeat_thread = threading.Thread(target=self._heartbeat, name='platform-heartbeat', daemon=True)
            self._heartbeat_thread.start()

    def _stop_heartbeat(self):
        self._heartbeat_stop.set()
        if self._heartbeat_thread:
            self._heartbeat_thread.join(timeout=1)
            self._heartbeat_thread = None

    def _heartbeat(self):
        while not self._heartbeat_stop.wait(60):
            self._resume_legacy()
            if not self.state['current']: continue
            try:
                self.request(self.connection(), 'POST', 'heartbeat', {'activity': self.activity_provider()})
            except UploadError as error:
                self.error = error.code
            except Exception:
                self.error = 'HEARTBEAT_UNAVAILABLE'

    def _resume_legacy(self):
        if (not self.state.get('uploads_enabled', False) or not self.legacy_auto
                or not self.state['worker_enabled']): return
        queued = {job.get('artifact_id') for job in self.upload.queue.jobs()}
        for path in self.upload.state_dir.glob('*.json'):
            if self._heartbeat_stop.is_set(): return
            if path.stem in queued: continue
            try:
                descriptor = read_json(path)
                # Only complete legacy captures with an existing frozen binding.
                if not descriptor.get('binding_id'): continue
                if (self.directory/'task-recordings'/(descriptor['recording_id']+'.json')).exists(): continue
                self.upload.enqueue(descriptor['artifact_id'], descriptor['binding_id'])
            except (UploadError, KeyError):
                continue  # Preserve the original evidence for operator review.

    def stop(self):
        self._stop_heartbeat()
        self.upload.close()
