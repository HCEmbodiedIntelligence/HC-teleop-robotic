"""One reusable, low-priority child for expensive non-realtime work.

Only small job descriptions/results cross the pipe; recordings stay on disk.
Calls are serialized, children use spawn (never fork a running ROS runtime),
and shutdown is bounded even during a blocked HTTP request or native encoder.
"""
from __future__ import annotations

import multiprocessing as mp
import os
import signal
import threading


class BackgroundProcessError(RuntimeError):
    pass


class BackgroundProcessStopped(BackgroundProcessError):
    pass


_stop_requested = None
_artifact_cpus: frozenset[int] = frozenset()
_artifact_online_cpus: frozenset[int] = frozenset()


def bundle_encode_cpus(job: dict) -> frozenset[int]:
    """Auto-mode encoders for humanoid profiles may share unused capacity on the recording pool."""
    profile_id = str(
        (job.get('local_robot') or {}).get('profile_id') or job.get('profile_id') or ''
    ).strip().lower()
    if not _artifact_cpus or profile_id not in {'x1', 'x1l'}:
        return frozenset()
    if os.environ.get('HC_TRANSCODE_CPUS', '').strip().lower() not in ('', 'auto'):
        return frozenset()
    from tools.runtime.cpu_topology import load_cpu_topology, parse_cpu_list
    from tools.runtime.process_policy import resolve_role_policy

    rec_override = os.environ.get('HC_RECORDING_CPUS', '').strip().lower()
    if rec_override and rec_override != 'auto':
        try:
            if not parse_cpu_list(rec_override):
                return frozenset()
        except ValueError:
            return frozenset()
    try:
        # _artifact_cpus is only populated once _init_artifact_worker_scheduling() has
        # verified len(online) >= topo.min_cores (or when injected by test fixtures).
        # Pass a spanning online_cpus set so small CI hosts do not truncate allowed_cpus,
        # while allowed_cpus=set(_artifact_cpus) strictly bounds assignable cores.
        topo = load_cpu_topology(prefer_mode_specific=True)
        allowed_set = set(_artifact_cpus)
        effective_online = set(_artifact_online_cpus) | allowed_set
        if len(effective_online) < topo.min_cores:
            effective_online.update(range(topo.min_cores))
        if (
            topo.recording_cpus
            and os.environ.get('HC_TOPOLOGY_ACTIVE', '').strip() != '0'
            and not (allowed_set & set(topo.recording_cpus))
            and allowed_set in {
                set(topo.media_cpus) & effective_online,
                set(topo.support_cpus) & effective_online,
            }
        ):
            allowed_set |= set(topo.recording_cpus) & effective_online
        policy = resolve_role_policy(
            'artifact_worker',
            online_cpus=effective_online,
            allowed_cpus=allowed_set,
        )
    except (OSError, ValueError):
        return frozenset()
    return policy.transcode_pool_cpus


def configure_bundle_encoder(cpus: frozenset[int]) -> None:
    """Set SCHED_IDLE on the calling transcode thread; CPU isolation stays in systemd slices."""
    if not cpus or not hasattr(os, 'SCHED_IDLE'):
        return
    try:
        os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0))
    except (AttributeError, OSError, ValueError):
        return


def stopping():
    return _stop_requested is not None and _stop_requested.is_set()


def background_environment():
    return {**os.environ, **{key: '1' for key in (
        'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
        'NUMEXPR_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS', 'BLIS_NUM_THREADS')}}


def _signal_process(process, sig):
    if os.name == 'posix':
        pid = getattr(process, 'pid', None)
        if pid:
            try:
                pgid = os.getpgid(pid)
            except ProcessLookupError:
                return
            except OSError:
                pgid = None
            if pgid == pid and pgid != os.getpgrp():
                try:
                    os.killpg(pgid, sig)
                    return
                except ProcessLookupError:
                    return
            if sig not in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    pass
                return
    if process.is_alive():
        if sig == signal.SIGTERM:
            process.terminate()
        elif sig == signal.SIGKILL:
            process.kill()


def _exit_with_parent():
    parent = mp.parent_process()
    if parent is not None:
        parent.join()
        # Also reap an external encoder in our private process group.
        if os.name == 'posix' and os.getpgrp() == os.getpid():
            os.killpg(os.getpid(), signal.SIGTERM)
        os._exit(1)


def _ensure_min_nice(target_nice: int = 10) -> None:
    if os.name != 'posix':
        return
    try:
        cur = os.nice(0)
        if cur < target_nice:
            os.nice(target_nice - cur)
    except OSError:
        pass


def _init_artifact_worker_scheduling(
    *,
    process_name: str | None = None,
    online_path: str = '/sys/devices/system/cpu/online',
) -> None:
    global _artifact_cpus, _artifact_online_cpus
    if os.name != 'posix':
        return
    try:
        from tools.runtime.cpu_topology import load_cpu_topology, parse_cpu_list
        from tools.runtime.process_policy import (
            _detect_cgroup_cpuset,
            _detect_online_cpus,
            apply_process_role,
            current_systemd_slice,
            is_hc_slice_or_fenced_cgroup,
        )

        with open(online_path, encoding='utf-8') as f:
            host_online = parse_cpu_list(f.read())

        # Enter hc-background.slice FIRST so os.sched_getaffinity(0) and
        # current_systemd_slice() reflect the worker's actual target slice
        # (not server.py's inherited hc-media.slice).
        policy = apply_process_role('artifact_worker', online_cpus=set(host_online))
        if not policy.applied_nice:
            _ensure_min_nice(10)

        active_slice = current_systemd_slice()
        in_hc_slice = online_path == '/sys/devices/system/cpu/online' and (
            policy.applied_slice or active_slice in {'hc-background.slice', 'hc-media.slice'}
        )
        online = set(host_online)
        if online_path == '/sys/devices/system/cpu/online' and not in_hc_slice:
            # Outside our own HC slices (e.g. a small Docker container cpuset),
            # honor the container's cgroup ceiling when checking min_cores,
            # but never let --fence-system fenced user.slice/system.slice disable SCHED_IDLE.
            cg = _detect_cgroup_cpuset()
            real_online = _detect_online_cpus()
            if (
                cg
                and (not real_online or (cg & real_online) != real_online)
                and not is_hc_slice_or_fenced_cgroup(cgroup_set=cg, online_cpus=real_online or online)
            ):
                online = online & cg

        topo = load_cpu_topology(prefer_mode_specific=True)
        proc_name = mp.current_process().name if process_name is None else process_name
        # When running inside an HC slice (or fenced user/system slice), `online`
        # keeps full `host_online` so the slice cpuset does not defeat `min_cores`,
        # while degraded `<min_cores` hosts still skip hard partitioning.
        enough_cores = len(online) >= topo.min_cores
        if proc_name == 'hc-artifact-worker' and enough_cores and hasattr(os, 'sched_getaffinity'):
            inherited = frozenset(os.sched_getaffinity(0)) & online
            launcher_media = frozenset(topo.media_cpus) & online
            launcher_support = frozenset(topo.support_cpus) & online
            if (
                inherited
                and os.environ.get('HC_TOPOLOGY_ACTIVE', '').strip() != '0'
                and (inherited == launcher_media or inherited == launcher_support)
                and topo.recording_cpus
            ):
                _artifact_cpus = frozenset(inherited | (frozenset(topo.recording_cpus) & online))
            else:
                _artifact_cpus = inherited
            _artifact_online_cpus = frozenset(online)
        else:
            _artifact_cpus = frozenset()
            _artifact_online_cpus = frozenset()
    except (OSError, ValueError):
        _ensure_min_nice(10)


def _serve(connection, stop):
    global _stop_requested
    _stop_requested = stop
    if os.name == 'posix':
        os.setsid()
        _init_artifact_worker_scheduling()
    os.environ.update(background_environment())
    threading.Thread(target=_exit_with_parent, name='parent-watch', daemon=True).start()
    try:
        while not stop.is_set():
            if not connection.poll(.1):
                continue
            function, args, kwargs = connection.recv()
            try:
                result = {'result': function(*args, **kwargs)}
            except Exception as error:
                from humanoid_upload.common import UploadError
                if isinstance(error, UploadError):
                    result = {'upload_error': {key: getattr(error, key) for key in (
                        'code', 'action', 'retry', 'after', 'conflict', 'platform_retry')}}
                else:
                    # Never pass a transport body or credential into the UI.
                    result = {'error': type(error).__name__}
            connection.send(result)
    except (EOFError, BrokenPipeError, ConnectionResetError):
        pass
    finally:
        connection.close()


class BackgroundProcess:
    def __init__(self, name):
        self.name = name
        self._context = mp.get_context('spawn')
        self._calls = threading.Lock()
        self._shutdown = threading.Lock()
        self._state = threading.RLock()
        self._process = self._connection = self._stop = None
        self._closed = False
        self._busy = False
        self._broken = False
        self._paused = False
        self._ever_paused = False
        self._unpaused = threading.Event()
        self._unpaused.set()

    @property
    def closed(self):
        return self._closed

    def _start_locked(self):
        if self._closed:
            raise BackgroundProcessStopped(self.name + ' stopped')
        if self._process is not None and self._process.is_alive() and not self._broken:
            return
        if self._process is not None:
            # A broken pipe is not reusable even if the OS has not yet
            # reported child exit. Include any encoder descendants in cleanup.
            if os.name == 'posix' and self._process.is_alive():
                _signal_process(self._process, signal.SIGCONT)
            _signal_process(self._process, signal.SIGTERM)
            self._process.join(1)
            if self._process.is_alive():
                _signal_process(self._process, signal.SIGKILL)
                self._process.join(1)
            if self._process.is_alive():
                raise BackgroundProcessError(self.name + ' could not be reaped')
            self._process.close()
            self._connection.close()
            self._process = self._connection = self._stop = None
        parent, child = self._context.Pipe()
        stop = self._context.Event()
        process = self._context.Process(target=_serve, args=(child, stop), name=self.name, daemon=True)
        try:
            process.start()
        except BaseException:
            parent.close()
            raise
        finally:
            child.close()
        self._process, self._connection, self._stop = process, parent, stop
        self._broken = False

    def pause(self):
        """Suspend background CPU/I/O work while a live recording is capturing."""
        with self._state:
            if self._closed or self._paused:
                return
            self._paused = True
            self._ever_paused = True
            self._unpaused.clear()
            process = self._process
            if os.name == 'posix' and process is not None and process.is_alive():
                _signal_process(process, signal.SIGSTOP)

    def resume(self):
        """Resume suspended background work after live recording stops."""
        with self._state:
            self._paused = False
            self._unpaused.set()
            process = self._process
            if os.name == 'posix' and process is not None and process.is_alive():
                _signal_process(process, signal.SIGCONT)

    def call(self, function, *args, **kwargs):
        with self._calls:
            while not self._unpaused.wait(0.1):
                if self._closed:
                    raise BackgroundProcessStopped(self.name + ' stopped')
            with self._state:
                if self._closed:
                    raise BackgroundProcessStopped(self.name + ' stopped')
                self._start_locked()
                process, connection = self._process, self._connection
                self._busy = True
                if os.name == 'posix' and process is not None and process.is_alive():
                    if self._paused:
                        _signal_process(process, signal.SIGSTOP)
                    elif self._ever_paused:
                        _signal_process(process, signal.SIGCONT)
            try:
                connection.send((function, args, kwargs))
                while not connection.poll(.1):
                    if self._closed:
                        raise BackgroundProcessStopped(self.name + ' stopped')
                    if not process.is_alive():
                        raise BackgroundProcessError(self.name + ' exited')
                response = connection.recv()
            except (EOFError, OSError) as error:
                self._broken = True
                failure = BackgroundProcessStopped if self._closed else BackgroundProcessError
                raise failure(self.name + ' disconnected') from error
            finally:
                with self._state:
                    self._busy = False
            if 'upload_error' in response:
                from humanoid_upload.common import UploadError
                raise UploadError(**response['upload_error'])
            if 'error' in response:
                raise BackgroundProcessError(self.name + ': ' + response['error'])
            return response['result']

    def status(self):
        with self._state:
            running = bool(self._process is not None and self._process.is_alive())
            return {'pid': self._process.pid if running else None, 'running': running,
                    'busy': self._busy, 'paused': self._paused, 'priority': 'low', 'native_threads': 1}

    def close(self, timeout=3):
        with self._shutdown:
            self._close(timeout)

    def _close(self, timeout):
        with self._state:
            self._closed = True
            self._paused = False
            self._unpaused.set()
            process = self._process
            if process is None:
                return
            self._stop.set()
            if os.name == 'posix' and process.is_alive():
                _signal_process(process, signal.SIGCONT)
        # Do not wait for the RPC lock: its owner may be in a long upload.
        process.join(timeout)
        if process.is_alive():
            _signal_process(process, signal.SIGTERM)
            process.join(1)
        if process.is_alive():
            _signal_process(process, signal.SIGKILL)
            process.join(1)
        if not process.is_alive() and self._calls.acquire(timeout=1):
            try:
                with self._state:
                    self._connection.close()
                    process.close()
                    self._process = self._connection = self._stop = None
            finally:
                self._calls.release()
