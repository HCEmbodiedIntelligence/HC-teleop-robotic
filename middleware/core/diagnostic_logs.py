"""Bounded diagnostics, independent of control/recording and their locks.

Producers only enqueue references; callers must not mutate emitted event objects.
Formatting, redaction, causal indexing and disk I/O run on the worker. Existing
session log files are read from an allowlisted catalog, never from API paths.
"""
from __future__ import annotations

import asyncio
from collections import deque
import hashlib
import itertools
import json
import logging
import os
from pathlib import Path
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
import traceback
from datetime import datetime, timezone
from typing import Any, Callable

from aiohttp import web

_SECRET = re.compile(r'(?:^|[_-])(token|password|passwd|secret|authorization|credential|api[_-]?key)(?:$|[_-])', re.I)
_TEXT_SECRET = re.compile(r'''(?ix)
 (?<![\w-])(?P<prefix>["']?[\w-]*(?:token|password|passwd|secret|authorization|api[_-]?key)["']?\s*[:=]\s*)
 (?:"[^"\n]*"|'[^'\n]*'|(?:Bearer|Basic)\s+[^\s,;}]+|[^\s,;}]+)
 ''')
_CLI_SECRET = re.compile(r'(?i)(--[\w-]*(?:token|password|secret|api-key)\s+)(\S+)')
_AUTH = re.compile(r'(?i)(\b(?:Bearer|Basic)\s+)\S+')
_URL_AUTH = re.compile(r'(https?://)[^\s/@:]+:[^\s/@]+@', re.I)
_ANSI = re.compile(r'\x1b\[[0-9;?]*[ -/]*[@-~]')
_EPOCH_STAMP = re.compile(r'\[(\d{9,}\.\d+)\]')
_LOCAL_STAMP = re.compile(
    r'\[?(\d{4}-\d{2}-\d{2})[ T](\d{2}:\d{2}:\d{2}(?:[.,]\d{1,9})?)(Z|[+-]\d{2}:?\d{2})?\]?'
)
_LEVELS = {'debug': 10, 'info': 20, 'warning': 30, 'error': 40, 'critical': 50}
_SKIP = {'vr_pose', 'ros_message', 'camera_frame', 'camera_status', 'status'}
_CONTROL_DIAGNOSTICS = {'manual_input_timeout', 'heartbeat_timeout', 'recording_failed'}
_ROUTINE_SAFETY_EXACT = frozenset({
    'middleware startup',
    'loading control configuration; explicit resume required',
    'middleware stopping; explicit resume required',
    'control configuration reload; explicit resume required',
})
_ROUTINE_SAFETY_PREFIXES = ('robot profile applied:',)
_RECENT_ERROR_SECONDS = 300
_EXTERNAL_HISTORY_GRACE_SECONDS = 300.0
_NOISE_SUBSTRINGS = (
    'NvMMLiteOpen',
    'NvMMLiteBlockCreate',
    'NVMEDIA: Need to set EMC bandwidth',
    'NvVideo: bBlitMode is set to TRUE',
    '===== NvVideo: NVENC =====',
    'Opening in BLOCKING MODE',
    'H264: extProfile =',
)
_HIGH_BRACKET_LEVEL_RE = re.compile(
    r'\[(?P<lvl>WARN(?:ING)?|ERR(?:OR)?|FATAL|CRITICAL)'
    r'(?:\]|:(?!\s*(?:0+(?:\.0+)?|none|null|false|ok|no)(?:\s*[,\]])))',
    re.I,
)
_LOW_PREFIX_BRACKET_LEVEL_RE = re.compile(
    r'(?:^|\n)\s*(?:\[\d[^\]]*\]\s*)*\[(?:DEBUG|INFO)(?:\]|:)', re.I
)
_HC_DIAG_ECHO_RE = re.compile(r'\[HC-DIAG\s+(?:DEBUG|INFO|WARNING|ERROR|CRITICAL)\]')
_MODULE_BRACKET_LEVEL_RE = re.compile(
    r'\[(?!(?i:0|no|zero|none|without)\s+(?i:err(?:or)?|warn(?:ing)?)\s*\])(?:'
    r'[A-Za-z0-9_./-]+(?:\s+[A-Za-z0-9_./-]+){0,4}:\s*(?P<colon_lvl>(?i:DEBUG|INFO|WARN(?:ING)?|ERR(?:OR)?|FATAL|CRITICAL))'
    r'|[A-Za-z0-9_./-]+\s+(?P<space_lvl>DEBUG|INFO|WARN(?:ING)?|ERR(?:OR)?|FATAL|CRITICAL)'
    r'|(?:[A-Z0-9_./-]{2,}|[A-Za-z]*[_./0-9-][A-Za-z0-9_./-]*)\s+(?P<title_lvl>Debug|Info|Warn(?:ing)?|Err(?:or)?|Fatal|Critical)'
    r')\s*\]'
)
_TRACEBACK_END_RE = re.compile(
    r'^(?:[A-Za-z_][A-Za-z0-9_.]*(?:Error|Exception|Fault|Interrupt|Exit|Warning)|BaseException|StopIteration|KeyboardInterrupt|SystemExit)(?:\s*:.*|\s*$)'
)
_UNBRACKETED_EXC_RE = re.compile(
    r'(?:^|\n)\s*(?:'
    r'(?:(?:\[?\d{4}-\d{2}-\d{2}[T ]\d{2}:\d{2}:\d{2}(?:[.,]\d+)?(?:Z|[+-]\d{2}:?\d{2})?\]?|\[\d{9,}\.\d+\])\s+)+'
    r'(?:-\s+[A-Za-z0-9_./-]+\s+-\s+)?'
    r'(?:(?P<ts_lvl>WARN(?:ING)?|ERR(?:OR)?|FATAL|CRITICAL)(?:[:\s-]\s*)|(?:Traceback \(most recent call last\)|(?:[a-z_][a-z0-9_]*\.)*[A-Z][A-Za-z0-9_]*(?:Error|Exception|Fault):))'
    r'|'
    r'(?:(?P<bare_lvl>WARN(?:ING)?|ERR(?:OR)?|FATAL|CRITICAL):|(?:Traceback \(most recent call last\)|(?:[a-z_][a-z0-9_]*\.)*[A-Z][A-Za-z0-9_]*(?:Error|Exception|Fault):))'
    r')'
)
_TERMINAL_DEDUP_SECONDS = 3.0
_ROSOUT_LEVELS = {10: 'debug', 20: 'info', 30: 'warning', 40: 'error', 50: 'critical'}
_LOCAL_ROSOUT_PREFIXES = (
    'hc_teleop_middleware',
    'hc_teleop_recording',
    'hc_robot_vr_teleop',
    'controller_v2_3',
    'hc_tj_marvin_bridge',
    'hc_x1_joint_command_smoother',
    'omnihand_',
    'camera_bridge_',
    'depth_png_compressor',
    '_ros2cli_',
    'ros2cli',
    'launch_ros',
)
_INFERENCE_NODE_HINTS = ('holobrain', 'async_client', 'policy', 'infer', 'vla', 'model', 'motion')
_NODE_HEX_SUFFIX = re.compile(r'_[0-9a-f]{8}$')


def _is_routine_safety_stop(message):
    text = str(message or '').strip().lower()
    return text in _ROUTINE_SAFETY_EXACT or text.startswith(_ROUTINE_SAFETY_PREFIXES)


def _format_control_diagnostic(payload):
    counts = payload.get('counts') if isinstance(payload.get('counts'), dict) else {}
    recent = str(payload.get('recent_rejection') or '').strip()
    total = sum(int(v) for v in counts.values() if isinstance(v, (int, float)))
    if recent:
        suffix = f' ({total}x)' if total > 1 else ''
        return f'control command rejected{suffix}: {recent}'
    if counts:
        summary = ', '.join(f'{k}={v}' for k, v in list(counts.items())[:6])
        return f'control command rejected: {summary}'
    return 'control command rejected'


def _format_control_clip(payload):
    count = int(payload.get('count') or 1)
    clip = payload.get('last_clip') if isinstance(payload.get('last_clip'), dict) else {}
    joint = clip.get('joint')
    if joint:
        req = clip.get('requested')
        sent = clip.get('sent')
        delta = clip.get('delta_rad')
        limit = clip.get('limit_rad_s')
        if all(isinstance(v, (int, float)) for v in (req, sent, delta, limit)):
            return (f'arm velocity clipped ({count}x): {joint} requested={req:.4f} '
                    f'sent={sent:.4f} delta={delta:+.4f} rad (limit={limit:g} rad/s)')
        return f'arm velocity clipped ({count}x): {joint}'
    return f'arm velocity clipped ({count}x)'


class RosoutLogFilter:
    """Filter remote ROS 2 /rosout messages (e.g. inference clients) into diagnostic events.

    Ignores local middleware/control/hardware nodes already tailed from disk,
    extracts latched faults and clipping from `[motion-diag]` INFO heartbeats on
    state transitions, and rate-limits burst duplicates so a failing remote node
    cannot saturate the bounded diagnostic queue.
    """

    def __init__(self, *, dedup_window_s=2.0, clip_window_s=5.0, clock=time.monotonic):
        self._dedup_window_s = float(dedup_window_s)
        self._clip_window_s = float(clip_window_s)
        self._clock = clock
        self._motion_state = {}
        self._recent = {}

    @staticmethod
    def _clean_node(name):
        node = str(name or '').strip().lstrip('/')
        return node

    @classmethod
    def _is_local_node(cls, node):
        lower = node.lower()
        return not lower or any(lower.startswith(prefix) for prefix in _LOCAL_ROSOUT_PREFIXES)

    @staticmethod
    def _classify_node(node, file_path='', is_motion_diag=False):
        lower = (node + ' ' + str(file_path or '')).lower()
        subsystem = 'inference' if (is_motion_diag or any(h in lower for h in _INFERENCE_NODE_HINTS)) else 'ros'
        short = _NODE_HEX_SUFFIX.sub('', node) or node
        return subsystem, f'{subsystem}/{short}'

    def _allow_dedup(self, key, now):
        last = self._recent.get(key)
        if last is not None and now - last < self._dedup_window_s:
            return False
        if len(self._recent) >= 256:
            cutoff = now - self._dedup_window_s
            self._recent = {k: ts for k, ts in self._recent.items() if ts >= cutoff}
            if len(self._recent) >= 256:
                self._recent.clear()
        self._recent[key] = now
        return True

    def process(self, name, level, msg, *, stamp_sec=None, stamp_nanosec=0, file='', function='', line=0):
        node = self._clean_node(name)
        if self._is_local_node(node):
            return []
        text = str(msg or '').strip()
        if not text:
            return []
        now = self._clock()
        timestamp = (float(stamp_sec) + float(stamp_nanosec or 0) * 1e-9
                     if stamp_sec is not None and float(stamp_sec) > 0 else time.time())
        if text.startswith('[motion-diag] '):
            return self._process_motion_diag(node, text[len('[motion-diag] '):], timestamp, now)
        try:
            numeric_level = int(level)
        except (TypeError, ValueError):
            numeric_level = 20
        if numeric_level < 30:
            return []
        severity = _ROSOUT_LEVELS.get(numeric_level, 'error' if numeric_level >= 40 else 'warning')
        subsystem, source = self._classify_node(node, file_path=file)
        if not self._allow_dedup((source, severity, text[:240]), now):
            return []
        return [{
            'kind': 'rosout',
            'source': source,
            'subsystem': subsystem,
            'timestamp': timestamp,
            'payload': {
                'level': severity,
                'message': text,
                'node': node,
                'file': str(file or ''),
                'function': str(function or ''),
                'line': int(line or 0),
            },
        }]

    def _process_motion_diag(self, node, raw_json, timestamp, now):
        try:
            data = json.loads(raw_json)
        except ValueError:
            return []
        if not isinstance(data, dict):
            return []
        subsystem, source = self._classify_node(node, is_motion_diag=True)
        if len(self._motion_state) >= 64 and node not in self._motion_state:
            self._motion_state.clear()
        state = self._motion_state.setdefault(node, {
            'fault': '', 'feedback_pause': '', 'gate_reason': '',
            'last_clip_emit': -1e9, 'timing_rejections': 0, 'last_timing_emit': -1e9,
        })
        events = []
        fault = str(data.get('fault') or '').strip()
        if fault:
            if fault != state['fault']:
                state['fault'] = fault
                self._recent[(source, 'error', fault[:240])] = now
                events.append({
                    'kind': 'inference_fault',
                    'source': source,
                    'subsystem': subsystem,
                    'timestamp': timestamp,
                    'payload': {
                        'level': 'error',
                        'message': fault,
                        'node': node,
                        'inference_wait': data.get('inference_wait'),
                        'control_wait': data.get('control_wait'),
                        'request_ms': data.get('request_ms'),
                        'max_clip_rad': data.get('max_clip_rad'),
                        'tracking_error_max_rad': data.get('tracking_error_max_rad'),
                        'feedback_timing': data.get('feedback_timing'),
                        'ownership': data.get('ownership'),
                    },
                })
        elif state['fault']:
            previous = state['fault']
            state['fault'] = ''
            events.append({
                'kind': 'inference_recovered',
                'source': source,
                'subsystem': subsystem,
                'timestamp': timestamp,
                'payload': {'level': 'info', 'message': 'inference fault cleared',
                            'node': node, 'previous_fault': previous},
            })

        pause = str(data.get('feedback_pause') or '').strip()
        if pause and pause != state['feedback_pause']:
            state['feedback_pause'] = pause
            events.append({
                'kind': 'inference_pause',
                'source': source,
                'subsystem': subsystem,
                'timestamp': timestamp,
                'payload': {'level': 'warning', 'message': f'inference feedback pause: {pause}',
                            'node': node, 'feedback_timing': data.get('feedback_timing')},
            })
        elif not pause and state['feedback_pause']:
            state['feedback_pause'] = ''

        try:
            max_clip = float(data.get('max_clip_rad') or 0.0)
        except (TypeError, ValueError):
            max_clip = 0.0
        if max_clip > 1e-4 and now - state['last_clip_emit'] >= self._clip_window_s:
            state['last_clip_emit'] = now
            events.append({
                'kind': 'inference_clip',
                'source': source,
                'subsystem': subsystem,
                'timestamp': timestamp,
                'payload': {
                    'level': 'warning',
                    'message': f'inference action clipped: max_clip_rad={max_clip:.4f} rad',
                    'node': node,
                    'max_clip_rad': max_clip,
                    'tracking_error_max_rad': data.get('tracking_error_max_rad'),
                    'request_ms': data.get('request_ms'),
                },
            })

        try:
            timing_rej = int(data.get('ownership_timing_rejections') or 0)
        except (TypeError, ValueError):
            timing_rej = 0
        if timing_rej > state['timing_rejections'] and now - state['last_timing_emit'] >= self._clip_window_s:
            delta = timing_rej - state['timing_rejections']
            state['timing_rejections'] = timing_rej
            state['last_timing_emit'] = now
            events.append({
                'kind': 'inference_timing_rejection',
                'source': source,
                'subsystem': subsystem,
                'timestamp': timestamp,
                'payload': {
                    'level': 'warning',
                    'message': f'inference ownership timing rejected (+{delta}, total={timing_rej})',
                    'node': node,
                    'ownership_timing': data.get('ownership_timing'),
                },
            })
        elif timing_rej < state['timing_rejections']:
            state['timing_rejections'] = timing_rej

        ownership = data.get('ownership') if isinstance(data.get('ownership'), dict) else {}
        gate_reason = str(data.get('gate_reason') or '').strip()
        if (not fault and data.get('allowed') is False and gate_reason
                and ownership.get('state') == 'AUTO'):
            if gate_reason != state['gate_reason']:
                state['gate_reason'] = gate_reason
                events.append({
                    'kind': 'inference_gate_blocked',
                    'source': source,
                    'subsystem': subsystem,
                    'timestamp': timestamp,
                    'payload': {'level': 'warning', 'message': f'inference output blocked in AUTO: {gate_reason}',
                                'node': node, 'ownership': ownership},
                })
        elif state['gate_reason'] and (data.get('allowed') is not False or not gate_reason):
            state['gate_reason'] = ''
        return events


def _extract_log_epoch(text):
    match = _EPOCH_STAMP.search(text)
    if match:
        try:
            stamp = float(match[1])
            if stamp > 1e12:
                stamp /= 1e9
            if 0 < stamp < 32503680000:
                return stamp
        except (TypeError, ValueError, OverflowError):
            pass
    local = _LOCAL_STAMP.search(text)
    if local:
        try:
            time_part = local[2].replace(',', '.')
            if '.' in time_part:
                hms, frac = time_part.split('.', 1)
                time_part = f"{hms}.{frac[:6].ljust(6, '0')}"
            tz_part = local[3] or ''
            if tz_part == 'Z':
                tz_part = '+00:00'
            elif len(tz_part) == 5 and tz_part[0] in '+-' and ':' not in tz_part:
                tz_part = f'{tz_part[:3]}:{tz_part[3:]}'
            return datetime.fromisoformat(f'{local[1]}T{time_part}{tz_part}').timestamp()
        except ValueError:
            pass
    return None


def _subsystem_source(file, label=None):
    """`control/reload_1/v23_solver.log` -> ('control', 'control/v23_solver')."""
    parts = Path(file).parts
    subsystem = label or (parts[0] if len(parts) > 1 else 'middleware')
    return subsystem, f'{subsystem}/{Path(file).stem}'


def _entry_epoch(entry):
    try:
        return datetime.fromisoformat(str(entry.get('time'))).timestamp()
    except ValueError:
        return 0.


def _text(value, limit=16384):
    text = _ANSI.sub('', str(value))[:limit]
    text = _TEXT_SECRET.sub(lambda m: m.group('prefix') + '[REDACTED]', text)
    text = _CLI_SECRET.sub(r'\1[REDACTED]', text)
    text = _AUTH.sub(r'\1[REDACTED]', text)
    return _URL_AUTH.sub(r'\1[REDACTED]@', text)


def _clean(value, depth=0):
    if depth > 6:
        return '[truncated]'
    if isinstance(value, dict):
        return {str(k)[:128]: ('[REDACTED]' if _SECRET.search(str(k)) else _clean(v, depth + 1))
                for k, v in list(value.items())[:64]}
    if isinstance(value, (tuple, list)):
        return [_clean(v, depth + 1) for v in value[:64]]
    if value is None or type(value) in (bool, int):
        return value
    if isinstance(value, float):
        return value if float('-inf') < value < float('inf') else str(value)
    return _text(value, 16384 if depth < 2 else 4096)


def _stamp(value):
    try:
        stamp = float(value)
        if stamp > 1e12:
            stamp /= 1e9
        if not 0 < stamp < 32503680000:
            raise ValueError()
        return datetime.fromtimestamp(stamp, timezone.utc).isoformat(timespec='milliseconds')
    except (TypeError, ValueError, OverflowError):
        return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


class DiagnosticLogHandler(logging.Handler):
    """No formatting, traceback work or file operations on the logging caller."""
    def __init__(self, service, level=logging.WARNING):
        super().__init__(level)
        self.service = service

    def emit(self, record):
        if not record.name.startswith(__name__):
            self.service._offer(('python', record))


class JournaldLogSource:
    """Cursor-tracked systemd-journald JSON reader for configured HC service units.

    Zero-overhead when `units` is empty or `journalctl` is absent: never spawns
    subprocesses unless units are explicitly configured.
    """

    _PRIORITY_TO_LEVEL = {
        0: 'critical',
        1: 'critical',
        2: 'critical',
        3: 'error',
        4: 'warning',
    }

    def __init__(
        self,
        units: list[str] | tuple[str, ...] | None = None,
        *,
        since_epoch: float | None = None,
        max_lines: int = 64,
        runner: Callable[..., Any] | None = None,
    ) -> None:
        raw_units = list(units or ())
        if not raw_units:
            env_units = os.environ.get('HC_DIAGNOSTIC_JOURNALD_UNITS', '').strip()
            if env_units:
                raw_units = [u.strip() for u in env_units.split(',') if u.strip()]
        self.units = [u for u in raw_units if re.fullmatch(r'[A-Za-z0-9_.@-]{1,128}', u)]
        self.since_epoch = time.time() if since_epoch is None else float(since_epoch)
        self.max_lines = max(1, int(max_lines))
        self._runner = runner
        self._cursor: str | None = None
        self._available = bool(self.units) and (
            runner is not None or shutil.which('journalctl') is not None
        )

    @property
    def enabled(self) -> bool:
        return self._available and bool(self.units)

    def poll(self) -> list[dict[str, Any]]:
        if not self.enabled:
            return []
        cmd = [
            'journalctl',
            '--no-pager',
            '--quiet',
            '--output=json',
            '--priority=0..4',
            f'--lines={self.max_lines}',
        ]
        for unit in self.units:
            cmd.extend(['-u', unit])
        if self._cursor:
            cmd.append(f'--after-cursor={self._cursor}')
        else:
            since_ts = max(0, int(self.since_epoch - _EXTERNAL_HISTORY_GRACE_SECONDS))
            cmd.append(f'--since=@{since_ts}')
        try:
            if self._runner is not None:
                proc = self._runner(cmd)
            else:
                proc = subprocess.run(
                    cmd,
                    capture_output=True,
                    text=True,
                    timeout=1.0,
                    check=False,
                )
        except (OSError, subprocess.SubprocessError):
            return []
        if getattr(proc, 'returncode', 1) != 0:
            return []
        stdout = getattr(proc, 'stdout', '') or ''
        records: list[dict[str, Any]] = []
        for raw_line in stdout.splitlines():
            line = raw_line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except ValueError:
                continue
            if not isinstance(obj, dict):
                continue
            cursor = str(obj.get('__CURSOR') or '').strip()
            if cursor:
                self._cursor = cursor
            raw_msg = obj.get('MESSAGE')
            if isinstance(raw_msg, list):
                try:
                    msg_text = bytes(int(b) & 0xFF for b in raw_msg).decode('utf-8', 'replace')
                except (TypeError, ValueError):
                    msg_text = str(raw_msg)
            else:
                msg_text = str(raw_msg or '').strip()
            if not msg_text or '[HC-DIAG]' in msg_text:
                continue
            try:
                prio = int(obj.get('PRIORITY', 4))
            except (TypeError, ValueError):
                prio = 4
            level = self._PRIORITY_TO_LEVEL.get(prio)
            if not level:
                continue
            try:
                ts_us = int(obj.get('__REALTIME_TIMESTAMP', 0))
                stamp = ts_us / 1_000_000.0 if ts_us > 0 else time.time()
            except (TypeError, ValueError):
                stamp = time.time()
            unit_name = str(
                obj.get('_SYSTEMD_UNIT')
                or obj.get('SYSLOG_IDENTIFIER')
                or 'systemd'
            ).strip()
            event_key = (
                f'journald:{cursor}'
                if cursor
                else 'journald:' + hashlib.sha256(f'{unit_name}:{stamp}:{msg_text}'.encode()).hexdigest()
            )
            records.append(
                {
                    'kind': 'saved_log',
                    'source': f'journald:{unit_name}',
                    'timestamp': stamp,
                    'event_id': event_key,
                    'payload': {
                        'level': level,
                        'message': _text(msg_text, 4000),
                        'unit': unit_name,
                        'priority': prio,
                    },
                }
            )
        return records


class DiagnosticLogs:
    def __init__(self, project_root, log_dir=None, *, queue_size=1024,
                 max_entries=2000, max_bytes=5 * 1024 * 1024, backups=4,
                 poll_interval=.25, external_roots=(), terminal_echo=None,
                 terminal_stream=None, journald_units=None, journald_runner=None):
        self.project = Path(project_root).resolve()
        self.max_entries = max(10, min(int(max_entries), 10000))
        self.max_bytes = max(512, min(int(max_bytes), 20 * 1024 * 1024))
        self.backups = max(1, min(int(backups), 8))
        self.poll_interval = max(.02, float(poll_interval))
        if terminal_echo is None:
            env_echo = os.environ.get('HC_DIAGNOSTIC_TERMINAL_ECHO', '').strip().lower()
            if env_echo in {'0', 'false', 'off', 'no'}:
                terminal_echo = False
            elif env_echo in {'1', 'true', 'on', 'yes'}:
                terminal_echo = True
            else:
                terminal_echo = not bool(os.environ.get('PYTEST_CURRENT_TEST'))
        self.terminal_echo = bool(terminal_echo)
        self._terminal_stream = terminal_stream
        self._terminal_recent: dict[tuple[str, str, str], float] = {}
        if log_dir is None:
            label = datetime.now().strftime('session_%Y%m%d_%H%M%S') + '_' + os.urandom(3).hex()
            log_dir = self.project / 'runtime/middleware_logs' / label
        path = Path(log_dir).absolute()
        if path.is_symlink() or any(p.is_symlink() for p in path.parents):
            raise ValueError('log directory must not contain symlinks')
        self.log_dir = path
        # (label, base): the newest session_* folder under each base is tailed
        # too, e.g. the separately started HC_X1 hardware stack. Only warnings
        # and errors are kept from it so verbose drivers cannot evict evidence.
        self.external_roots = [(re.sub(r'[^a-zA-Z0-9_-]', '_', str(label))[:32], Path(base).absolute())
                               for label, base in external_roots]
        self.current_root = path.parent if path.name == 'middleware' else path
        self._boot_nonce = os.urandom(8).hex()
        self.current_session_id = hashlib.sha256(
            f'{self.current_root}:{self._boot_nonce}'.encode()
        ).hexdigest()[:20]
        self.journal = path / 'diagnostic_events.jsonl'
        self._queue = queue.Queue(maxsize=max(1, int(queue_size)))
        self._entries = deque(maxlen=self.max_entries)
        protected_cap = max(50, self.max_entries // 4)
        self._protected_errors = deque(maxlen=protected_cap)
        self._protected_warnings = deque(maxlen=protected_cap)
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self._closed = False
        self._drop_seq = itertools.count(1)
        self._dropped = 0
        self._reported_dropped = 0
        self.persistence_error = ''
        # Keep parsing/processing failures separate from a recoverable disk
        # write error. A later successful write must not erase evidence that
        # a source log or queued event was lost.
        self.processing_error = ''
        self.processing_failures = 0
        self._next_id = 1
        self._recent_error_floor_id = 0
        self._seen = set()
        self._tails = {}
        self._tail_paths = []
        self._next_catalog = 0.
        self._started_at = time.time()
        self._initial_external_scan_done = False
        self._version = 0
        self._journald = JournaldLogSource(
            journald_units,
            since_epoch=self._started_at,
            runner=journald_runner,
        )

    @property
    def _protected_alerts(self):
        return [*self._protected_warnings, *self._protected_errors]

    def _record_protected(self, entry):
        rank = _LEVELS.get(entry.get('level'), 20)
        if rank >= _LEVELS['error']:
            self._protected_errors.append(entry)
        elif rank >= _LEVELS['warning']:
            self._protected_warnings.append(entry)

    @staticmethod
    def _session_id(path):
        return hashlib.sha256(str(path).encode()).hexdigest()[:20]

    def _offer(self, item):
        if self._closed:
            return False
        try:
            self._queue.put_nowait(item)
            return True
        except queue.Full:
            # No other lock or formatting is allowed on the producer path.
            self._dropped = next(self._drop_seq)
            return False

    def emit(self, event):
        # These high-rate payloads were already discarded by _normalize.
        # Reject before waking the worker: queueing each ROS/camera sample
        # used to trigger another saved-log scan and compete with control.
        if isinstance(event, dict) and event.get('kind') in _SKIP:
            return not self._closed
        return self._offer(('event', event))

    def log(self, level, message, source='middleware', **details):
        return self._offer(('event', {'kind': 'log', 'source': source,
            'payload': {'level': level, 'message': message, **details}}))

    def start(self):
        if self._thread is not None:
            return self
        try:
            self.log_dir.mkdir(parents=True, mode=0o700, exist_ok=True)
        except OSError as exc:
            # Diagnostics must not prevent the control runtime from starting.
            # Keep serving the bounded in-memory log; subsequent writes retry
            # persistence and expose their failure through the same API field.
            self.persistence_error = _text(f'{type(exc).__name__}: {exc}', 512)
        # Recovery is startup-only; the control threads are not running yet.
        recovered = self._read_journal(self.current_root)
        with self._lock:
            self._entries.extend(recovered[-self.max_entries:])
            for item in recovered:
                self._record_protected(item)
            self._version += 1
        self._next_id = max((e['id'] for e in recovered), default=0) + 1
        self._seen = {e.get('event_key') for e in recovered if e.get('event_key')}
        self._thread = threading.Thread(target=self._run, name='diagnostic-log-worker', daemon=True)
        self._thread.start()
        return self

    def close(self):
        self._closed = True
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
            if self._thread.is_alive():
                self.persistence_error = 'diagnostic worker shutdown timed out; final queue may be incomplete'

    def _catalog(self):
        paths = {self.current_session_id: self.current_root}
        candidates = []
        for name in ('teleop_logs', 'middleware_logs'):
            base = self.project / 'runtime' / name
            if not self._safe(base, self.project / 'runtime'):
                continue
            try:
                candidates.extend(p for p in base.iterdir() if p.is_dir() and not p.is_symlink())
            except OSError:
                pass
        candidates.sort(key=lambda p: p.name, reverse=True)
        for path in candidates[:32]:
            if path == self.current_root:
                continue
            paths[self._session_id(path)] = path
        return paths

    def sessions(self):
        return {'sessions': [{'id': key, 'label': path.name,
                              'current': key == self.current_session_id}
                             for key, path in self._catalog().items()],
                'current_session_id': self.current_session_id}

    @staticmethod
    def _safe(path, root):
        try:
            path.relative_to(root)
            if root.is_symlink():
                return False
            current = path
            while current != root:
                if current.is_symlink():
                    return False
                current = current.parent
            return True
        except ValueError:
            return False

    def _session(self, session):
        session = session or self.current_session_id
        if not isinstance(session, str) or not re.fullmatch(r'[0-9a-f]{20}', session):
            raise ValueError('unknown log session')
        path = self._catalog().get(session)
        if path is None:
            raise ValueError('unknown log session')
        return session, path

    def _journals(self, root):
        folder = self.log_dir if root == self.current_root else root / 'middleware'
        if not folder.exists():
            folder = root
        for index in range(self.backups, -1, -1):
            name = 'diagnostic_events.jsonl' + ('.' + str(index) if index else '')
            path = folder / name
            if self._safe(path, root):
                yield path

    def _read_journal(self, root):
        entries = deque(maxlen=self.max_entries)
        protected_cap = max(50, self.max_entries // 4)
        protected_errors = deque(maxlen=protected_cap)
        protected_warnings = deque(maxlen=protected_cap)
        budget = self.max_bytes * (self.backups + 1)
        for path in self._journals(root):
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
                with os.fdopen(fd, 'rb') as stream:
                    # Bound even files maliciously enlarged outside this service.
                    size = os.fstat(stream.fileno()).st_size
                    if size > self.max_bytes:
                        stream.seek(size - self.max_bytes)
                        stream.readline(65536)
                    while budget > 0:
                        line = stream.readline(min(65536, budget))
                        if not line:
                            break
                        budget -= len(line)
                        try:
                            entry = json.loads(line)
                            if isinstance(entry, dict) and type(entry.get('id')) is int:
                                cleaned = _clean(entry)
                                entries.append(cleaned)
                                rank = _LEVELS.get(cleaned.get('level'), 20)
                                if rank >= _LEVELS['error']:
                                    protected_errors.append(cleaned)
                                elif rank >= _LEVELS['warning']:
                                    protected_warnings.append(cleaned)
                        except (ValueError, UnicodeDecodeError):
                            pass
            except OSError:
                continue
        merged = {e['id']: e for e in protected_warnings}
        for e in protected_errors:
            merged[e['id']] = e
        for e in entries:
            merged[e['id']] = e
        return [merged[k] for k in sorted(merged)]

    def _raw_files(self, root):
        files = []
        # Session-local files only; do not traverse artifacts, other sessions or symlinks.
        stack = [(root, 0)]
        while stack and len(files) < 64:
            folder, depth = stack.pop()
            try:
                children = sorted(folder.iterdir())[:128]
            except OSError:
                continue
            for path in children:
                if not self._safe(path, root) or path.is_symlink():
                    continue
                if path.is_file() and path.suffix == '.log':
                    files.append(path)
                elif depth < 3 and path.is_dir() and path.name not in {'artifacts', 'topic_recordings'}:
                    stack.append((path, depth + 1))
        return files[:64]

    def _external_files(self):
        for label, base in self.external_roots:
            try:
                if base.is_symlink() or not base.is_dir():
                    continue
                sessions = sorted((p for p in base.iterdir()
                                   if p.name.startswith('session_') and p.is_dir() and not p.is_symlink()),
                                  key=lambda p: p.name)
            except OSError:
                continue
            if sessions:
                yield from ((path, sessions[-1], label) for path in self._raw_files(sessions[-1]))

    def _normalize(self, event):
        if not isinstance(event, dict):
            return None
        kind = str(event.get('kind', 'log'))
        if kind in _SKIP:
            return None
        wrapper = event
        payload = event.get('payload', {})
        payload = payload if isinstance(payload, dict) else {'message': payload}
        if kind == 'control_event':
            event = payload
            kind = str(event.get('kind', 'control_event'))
            payload = event
        level = str(payload.get('level', 'info')).lower()
        level = {'warn': 'warning', 'fatal': 'critical'}.get(level, level)
        if level not in _LEVELS:
            level = 'info'
        message = payload.get('message') or payload.get('reason') or kind
        if kind == 'control_diagnostic':
            level = 'error'
            message = _format_control_diagnostic(payload)
        elif kind == 'control_clip':
            level = 'warning'
            message = _format_control_clip(payload)
        is_routine_stop = kind == 'safety_stop' and _is_routine_safety_stop(message)
        is_fault_state = event.get('state') in {'FAULT', 'ESTOP'} and kind != 'ack'
        if (kind in {'vr_input_fault', 'inference_fault', 'qos_mismatch'}
                or (kind == 'safety_stop' and not is_routine_stop)
                or is_fault_state
                or kind in _CONTROL_DIAGNOSTICS):
            level = 'error'
        if kind == 'qos_mismatch' and not wrapper.get('subsystem') and not payload.get('subsystem'):
            payload = dict(payload)
            wrapper = {**wrapper, 'subsystem': 'ros'}
        if kind == 'manual_input_timeout' and 'input_gap_ms' in payload:
            message = (f"{payload.get('reason', 'teleop input timeout')}: "
                       f"{payload['input_gap_ms']} ms > {payload.get('limit_ms', '?')} ms")
        elif kind == 'heartbeat_timeout':
            # A watchdog reports this before changing state/epoch. Its reason
            # still describes the preceding grant (e.g. 'manual request'), not
            # the failure observed here, so display the actual typed evidence.
            message = (f"{payload.get('participant', 'unknown')} heartbeat timeout: "
                       f"{payload.get('gap_ms', '?')} ms > {payload.get('limit_ms', '?')} ms")
        owner = [event.get(k) for k in ('controller_instance_id', 'session_id', 'epoch')]
        control = all(v is not None and v != '' for v in owner)
        event_key = event.get('event_id') or wrapper.get('event_id')
        if control and 'sequence' in event:
            event_key = 'control:' + ':'.join(map(str, owner[:2])) + ':' + str(event['sequence'])
        raw_subsystem = wrapper.get('subsystem') or payload.get('subsystem')
        subsystem = _text(raw_subsystem, 64) if raw_subsystem else 'middleware'
        return {'time': _stamp(event.get('stamp_ns', wrapper.get('timestamp', time.time()))),
                'level': level, 'source': _text(wrapper.get('source', 'middleware'), 128),
                'subsystem': subsystem,
                'message': _text(message), 'kind': kind,
                'details': _clean(payload), 'file': None, 'line': None,
                'event_key': _text(event_key, 256) if event_key else None,
                'cause_key': payload.get('cause_event_id') or event.get('cause_event_id'),
                'owner_key': ':'.join(map(str, owner)) if control else None,
                'incident_id': event.get('incident_id') or payload.get('incident_id')}

    def _raw_entry(self, text, file, line, raw_key=None, label=None):
        if not text or not text.strip():
            return []
        stripped_full = _ANSI.sub('', text)
        if _HC_DIAG_ECHO_RE.search(stripped_full.splitlines()[0] if stripped_full.splitlines() else stripped_full):
            if len(stripped_full.splitlines()) <= 1:
                return []
        # Strip ANSI escape codes before checking self-echoes or benign noise lines so
        # colored or timestamp-prefixed TTY [HC-DIAG ...] output can never be re-ingested as a new error.
        kept_lines = []
        for ln in text.splitlines():
            clean_ln = _ANSI.sub('', ln)
            if _HC_DIAG_ECHO_RE.search(clean_ln):
                continue
            if any(noise in clean_ln for noise in _NOISE_SUBSTRINGS):
                continue
            kept_lines.append(clean_ln)
        if not kept_lines:
            return []
        text = '\n'.join(kept_lines)
        if not text.strip():
            return []
        # Structured control errors are also printed into middleware.log. Reuse
        # their original identity rather than count them twice.
        if '[control-event] ' in text:
            try:
                events = json.loads(text.split('[control-event] ', 1)[1])
                if isinstance(events, list):
                    return [self._normalize({'kind': 'control_event', 'source': 'ros_bridge', 'payload': e})
                            for e in events if isinstance(e, dict)]
            except ValueError:
                pass
        candidate_levels: list[str] = []
        for high_match in _HIGH_BRACKET_LEVEL_RE.finditer(text):
            candidate_levels.append(high_match.group('lvl').lower())
        for low_match in _LOW_PREFIX_BRACKET_LEVEL_RE.finditer(text):
            token = low_match[0].rsplit('[', 1)[-1][:-1].lower()
            candidate_levels.append(token)
        for mod_match in _MODULE_BRACKET_LEVEL_RE.finditer(text):
            candidate_levels.append(
                (
                    mod_match.group('colon_lvl')
                    or mod_match.group('space_lvl')
                    or mod_match.group('title_lvl')
                ).lower()
            )
        for exc_match in _UNBRACKETED_EXC_RE.finditer(text):
            raw_lvl = exc_match.group('ts_lvl') or exc_match.group('bare_lvl')
            candidate_levels.append(raw_lvl.lower() if raw_lvl else 'error')
        norm_candidates = [
            {'warn': 'warning', 'err': 'error', 'fatal': 'critical'}.get(lv, lv)
            for lv in candidate_levels
        ]
        level = (
            max(norm_candidates, key=lambda lv: _LEVELS.get(lv, 20))
            if norm_candidates
            else 'info'
        )
        if 'Traceback (most recent call last)' in text:
            level = 'error'
        timestamp = _extract_log_epoch(text)
        subsystem, source = _subsystem_source(file, label)
        entry = {'time': _stamp(timestamp if timestamp is not None else time.time()), 'level': level,
                 'source': source, 'subsystem': subsystem, 'message': _text(text),
                 'kind': 'control_rejection' if '[control-diag]' in text else 'saved_log',
                 'details': {}, 'file': file, 'line': line, 'event_key': raw_key,
                 'cause_key': None, 'owner_key': None, 'incident_id': None}
        return [entry]

    def _echo_to_terminal(self, entry):
        if not self.terminal_echo or entry is None:
            return
        level = str(entry.get('level') or 'info').lower()
        if _LEVELS.get(level, 20) < _LEVELS['warning']:
            return
        if entry.get('kind') == 'safety_stop' and _is_routine_safety_stop(entry.get('message')):
            return
        source_str = str(entry.get('source') or '')
        file_str = str(entry.get('file') or '')
        if entry.get('kind') == 'saved_log' and (
            source_str == 'middleware/middleware'
            or source_str.endswith('/middleware')
            or file_str == 'middleware.log'
            or file_str.endswith('/middleware.log')
        ):
            return
        source = str(entry.get('source') or 'middleware')
        message = str(entry.get('message') or '').strip()
        if not message:
            return
        first_line = message.splitlines()[0][:320]
        dedup_key = (source, level, first_line[:200])
        now = time.monotonic()
        last = self._terminal_recent.get(dedup_key)
        if last is not None and (now - last) < _TERMINAL_DEDUP_SECONDS:
            return
        if len(self._terminal_recent) >= 256:
            cutoff = now - _TERMINAL_DEDUP_SECONDS
            self._terminal_recent = {k: ts for k, ts in self._terminal_recent.items() if ts >= cutoff}
            if len(self._terminal_recent) >= 256:
                self._terminal_recent.clear()
        self._terminal_recent[dedup_key] = now
        stream = self._terminal_stream if self._terminal_stream is not None else (sys.__stderr__ or sys.stderr)
        if stream is None:
            return
        tag = f'[HC-DIAG {level.upper()}] [{source}] {first_line}\n'
        try:
            isatty = bool(getattr(stream, 'isatty', lambda: False)())
        except Exception:
            isatty = False
        if isatty:
            color = '\033[1;31m' if _LEVELS.get(level, 20) >= _LEVELS['error'] else '\033[1;33m'
            tag = f'{color}{tag.rstrip()}\033[0m\n'
        try:
            stream.write(tag)
            stream.flush()
        except Exception:
            pass

    def _append(self, entry, *, persist=True):
        if entry is None or entry.get('event_key') in self._seen:
            return
        entry = _clean(entry)
        entry['id'] = self._next_id
        self._next_id += 1
        with self._lock:
            self._entries.append(entry)
            self._record_protected(entry)
            if entry.get('event_key'):
                self._seen.add(entry['event_key'])
            if len(self._seen) > self.max_entries * 2:
                self._seen = {
                    e['event_key']
                    for e in (*self._protected_warnings, *self._protected_errors, *self._entries)
                    if e.get('event_key')
                }
            self._version += 1
        self._echo_to_terminal(entry)
        if persist:
            self._write(entry)

    def _write(self, entry):
        try:
            if self.journal.is_symlink():
                raise OSError('journal symlink refused')
            if self.journal.exists() and self.journal.stat().st_size >= self.max_bytes:
                for index in range(self.backups, 0, -1):
                    source = self.journal if index == 1 else Path(str(self.journal) + '.' + str(index - 1))
                    destination = Path(str(self.journal) + '.' + str(index))
                    if source.is_symlink() or destination.is_symlink():
                        raise OSError('journal rotation symlink refused')
                    if source.exists():
                        source.replace(destination)
            fd = os.open(self.journal, os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW, 0o600)
            with os.fdopen(fd, 'a', encoding='utf-8') as stream:
                stream.write(json.dumps(entry, ensure_ascii=False, allow_nan=False) + '\n')
            self.persistence_error = ''
        except OSError as exc:
            self.persistence_error = _text(f'{type(exc).__name__}: {exc}', 512)

    def _processing_failed(self, exc, source):
        self.processing_failures += 1
        try:
            message = _text(str(exc), 320)
        except Exception:
            message = '异常信息无法格式化'
        self.processing_error = f'{source}: {type(exc).__name__}: {message}'

    def _tail(self):
        now = time.monotonic()
        if now >= self._next_catalog:
            self._tail_paths = ([(path, self.current_root, None) for path in self._raw_files(self.current_root)]
                                + list(self._external_files()))
            active_paths = {p for p, _r, _l in self._tail_paths}
            for stale_path in [p for p in self._tails if p not in active_paths]:
                self._tails.pop(stale_path, None)
            self._next_catalog = now + 1.
        for path, root, label in self._tail_paths:
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
                with os.fdopen(fd, 'rb') as stream:
                    stat = os.fstat(stream.fileno())
                    state = self._tails.get(path)
                    if state is None or state['inode'] != stat.st_ino or stat.st_size < state['offset']:
                        preexisting = False
                        preexisting_end = 0
                        if label and state is None:
                            if stat.st_mtime < self._started_at - _EXTERNAL_HISTORY_GRACE_SECONDS:
                                # Dormant external logs older than the grace window are skipped.
                                start_offset = stat.st_size
                                preexisting_end = stat.st_size
                            else:
                                # Active external stacks (e.g. HC_X1) may have started minutes before
                                # middleware and keep writing past _started_at; mark all bytes already
                                # present on disk during the initial external scan (or predating startup)
                                # as preexisting backfill so un-timestamped historical lines are ignored
                                # while timestamped recent alerts and post-scan bytes are still ingested.
                                start_offset = max(0, stat.st_size - 65536)
                                if (not self._initial_external_scan_done) or (stat.st_mtime < self._started_at):
                                    preexisting = start_offset < stat.st_size
                                    preexisting_end = stat.st_size
                        else:
                            start_offset = max(0, stat.st_size - self.max_bytes)
                        need_align = 0 < start_offset < stat.st_size
                        skip_orphan_cont = False
                        if need_align:
                            stream.seek(start_offset - 1)
                            if stream.read(1) == b'\n':
                                need_align = False
                                skip_orphan_cont = True
                        state = {'inode': stat.st_ino, 'offset': start_offset,
                                 'line': 0, 'partial': b'', 'pending': [], 'pending_line': 1,
                                 'in_traceback': False,
                                 'preexisting': preexisting, 'preexisting_end': preexisting_end,
                                 'align_line': need_align, 'skip_orphan_cont': skip_orphan_cont}
                        self._tails[path] = state
                    if state.get('align_line'):
                        if state['offset'] >= stat.st_size:
                            continue
                        stream.seek(state['offset'])
                        while True:
                            skipped = stream.readline(65536)
                            if not skipped:
                                break
                            if skipped.endswith(b'\n'):
                                state['align_line'] = False
                                state['skip_orphan_cont'] = True
                                break
                        state['offset'] = stream.tell()
                        if state.get('preexisting') and state['offset'] >= state.get('preexisting_end', 0):
                            state['preexisting'] = False
                        if state.get('align_line'):
                            continue
                    read_start_offset = state['offset']
                    prev_partial_len = len(state['partial'])
                    stream.seek(read_start_offset)
                    chunk = stream.read(65536)
                    state['offset'] += len(chunk)
                    lines = (state['partial'] + chunk).split(b'\n')
                    state['partial'] = lines.pop()[:65536]
                    line_cursor = read_start_offset - prev_partial_len
                    for raw in lines:
                        line_start_offset = line_cursor
                        line_cursor += len(raw) + 1
                        state['line'] += 1
                        text = raw.decode('utf-8', 'replace')[:16384]
                        is_indented = bool(text[:1].isspace())
                        is_chained_sep = text.startswith(('During handling', 'The above exception'))
                        is_tb_start = text.startswith('Traceback ')
                        is_orphan_cont = bool(is_indented or is_chained_sep)
                        if state.get('skip_orphan_cont'):
                            if is_orphan_cont and not state['pending']:
                                continue
                            state['skip_orphan_cont'] = False
                        if is_indented or is_chained_sep:
                            continuation = True
                        elif is_tb_start:
                            last_non_empty = next((ln for ln in reversed(state['pending']) if ln.strip()), '')
                            continuation = bool(
                                state['pending']
                                and last_non_empty.startswith(('During handling', 'The above exception'))
                            )
                        elif state.get('in_traceback') and _TRACEBACK_END_RE.match(text):
                            continuation = True
                        else:
                            continuation = False
                        if (
                            state.get('preexisting')
                            and line_start_offset >= state.get('preexisting_end', 0)
                            and not continuation
                        ):
                            if state['pending']:
                                self._flush_raw(path, state, root, label)
                            state['preexisting'] = False
                        if state['pending'] and not continuation:
                            self._flush_raw(path, state, root, label)
                        if not state['pending']:
                            state['pending_line'] = state['line']
                        state['pending'].append(text)
                        if is_tb_start:
                            state['in_traceback'] = True
                        elif state.get('in_traceback') and not is_indented and not is_chained_sep:
                            state['in_traceback'] = False
                        if sum(map(len, state['pending'])) > 32768:
                            self._flush_raw(path, state, root, label)
                    if not chunk and state['pending']:
                        self._flush_raw(path, state, root, label)
                    if (
                        state.get('preexisting')
                        and state['offset'] >= state.get('preexisting_end', stat.st_size)
                        and not state['partial']
                    ):
                        if state['pending']:
                            self._flush_raw(path, state, root, label)
                        state['preexisting'] = False
            except OSError:
                continue
            except Exception as exc:
                # One malformed or unformattable source must not terminate
                # collection for all the other sources and future events.
                self._processing_failed(exc, 'saved log processing failed')
        self._initial_external_scan_done = True

    def _flush_raw(self, path, state, root=None, label=None):
        text = '\n'.join(state['pending'])
        state['pending'] = []
        state['in_traceback'] = False
        if label:
            line_epoch = _extract_log_epoch(text)
            if line_epoch is not None and line_epoch < self._started_at - _EXTERNAL_HISTORY_GRACE_SECONDS:
                return
            if state.get('preexisting') and line_epoch is None:
                return
        relative = str(path.relative_to(root or self.current_root))
        shown = f'{label}/{relative}' if label else relative
        key = 'raw:' + hashlib.sha256(f"{shown}:{state['inode']}:{state['pending_line']}:{text}".encode()).hexdigest()
        for entry in self._raw_entry(text, relative, state['pending_line'], key, label):
            if label and entry is not None:
                if _LEVELS.get(entry['level'], 20) < _LEVELS['warning']:
                    continue
                entry['file'] = shown
            self._append(entry)

    def _run(self):
        next_tail = 0.
        while not self._stop.is_set() or not self._queue.empty():
            try:
                kind, value = self._queue.get(timeout=self.poll_interval)
                try:
                    if kind == 'python':
                        record = value
                        message = record.getMessage()
                        if record.exc_info:
                            message += '\n' + ''.join(traceback.format_exception(*record.exc_info))
                        entry = self._normalize({'kind': 'log', 'source': record.name,
                            'timestamp': record.created, 'payload': {'level': record.levelname.lower(), 'message': message}})
                    else:
                        entry = self._normalize(value)
                    self._append(entry)
                finally:
                    self._queue.task_done()
            except queue.Empty:
                pass
            except Exception as exc:
                # Never log recursively through DiagnosticLogHandler.
                self._processing_failed(exc, 'diagnostic processing failed')
            if self._dropped != self._reported_dropped:
                self._reported_dropped = self._dropped
                try:
                    self._append(self._normalize({'kind': 'log_gap', 'source': 'diagnostics',
                        'payload': {'level': 'warning', 'message': f'日志队列已丢弃 {self._dropped} 条，溯源可能不完整',
                                    'dropped': self._dropped}}))
                except Exception as exc:
                    self._processing_failed(exc, 'log gap processing failed')
            now = time.monotonic()
            if not self._stop.is_set() and now >= next_tail:
                next_tail = now + self.poll_interval
                try:
                    self._tail()
                except Exception as exc:
                    self._processing_failed(exc, 'saved log collection failed')
                if self._journald.enabled:
                    try:
                        for j_ev in self._journald.poll():
                            self._append(self._normalize(j_ev))
                    except Exception as exc:
                        self._processing_failed(exc, 'journald log collection failed')
        origins = {path: (root, label) for path, root, label in self._tail_paths}
        for path, state in self._tails.items():
            if state['partial']:
                state['pending'].append(state['partial'].decode('utf-8', 'replace'))
            if state['pending'] and path in origins:
                try:
                    self._flush_raw(path, state, *origins[path])
                except Exception as exc:
                    self._processing_failed(exc, 'final saved log processing failed')

    @staticmethod
    def _causes(entries, session):
        aliases = {e['event_key']: e['id'] for e in entries if e.get('event_key')}
        by_id = {e['id']: e for e in entries}
        incident_roots = {}
        for entry in entries:
            if entry['kind'] in _CONTROL_DIAGNOSTICS and entry.get('owner_key'):
                incident_roots[entry['owner_key']] = entry
        output = []
        incidents = {}
        for saved in entries:
            entry = dict(saved)
            explicit_cause = aliases.get(entry.get('cause_key'))
            entry.update(incident_id=entry.get('incident_id'), cause_id=explicit_cause,
                         root_cause_id=explicit_cause)
            seen = set()
            root = by_id.get(explicit_cause)
            while root and root['id'] not in seen:
                seen.add(root['id'])
                parent = by_id.get(aliases.get(root.get('cause_key')))
                if parent is None:
                    break
                root = parent
            is_routine_stop = entry['kind'] == 'safety_stop' and _is_routine_safety_stop(entry.get('message'))
            if is_routine_stop and entry.get('level') == 'error':
                entry['level'] = 'info'
            elif (entry['kind'] == 'ack' and entry.get('level') == 'error'
                  and entry.get('details', {}).get('state') in {'FAULT', 'ESTOP'}):
                entry['level'] = 'info'
            elif entry['kind'] == 'control_diagnostic':
                entry['level'] = 'error'
                if entry.get('message') == 'control_diagnostic' and isinstance(entry.get('details'), dict):
                    entry['message'] = _text(_format_control_diagnostic(entry['details']))
            is_fault = ((entry['kind'] == 'safety_stop' and not is_routine_stop)
                        or entry['kind'] in {'inference_fault', 'qos_mismatch'}
                        or (entry['kind'] == 'revoked' and entry.get('details', {}).get('state') in {'FAULT', 'ESTOP'}))
            # Explicit event identity wins, even when its parent has fallen
            # outside retention. Only legacy records without a cause pointer
            # may use the narrowly scoped same-owner typed diagnostic fallback.
            if entry.get('owner_key') and not entry.get('cause_key'):
                evidence = incident_roots.get(entry['owner_key'])
                if evidence and evidence.get('details', {}).get('reason') == entry.get('details', {}).get('reason'):
                    root = evidence
                    entry['cause_id'] = evidence['id'] if evidence['id'] != entry['id'] else None
            if entry['kind'] == 'inference_fault' and root is None:
                root = entry
            if root:
                entry['root_cause_id'] = root['id']
            if is_fault:
                key = entry.get('incident_id') or entry.get('owner_key') or f"event:{entry['id']}"
                incident_id = hashlib.sha256(f'{session}:{key}'.encode()).hexdigest()[:20]
                entry['incident_id'] = incident_id
                chain_ids = list(dict.fromkeys([*(seen or []), *((root['id'],) if root else ()), entry['id']]))
                chain = [dict(by_id[i]) for i in sorted(chain_ids) if i in by_id]
                incidents[incident_id] = {'id': incident_id, 'title': entry['message'], 'level': entry['level'],
                    'time': entry['time'],
                    'source': root['source'] if root else entry['source'],
                    'subsystem': (root.get('subsystem') if root else entry.get('subsystem')) or 'middleware',
                    'root_cause_id': root['id'] if root else None,
                    'root_message': root['message'] if root else '底层原因未确认；仅记录到停止结果',
                    'chain': chain, 'relation': 'explicit' if root else 'unknown'}
            output.append(entry)
        return output, list(incidents.values())[-40:]

    def mark_runtime_restart(self) -> None:
        """Advance the active recent-error floor across MiddlewareRuntime.restart() while preserving log history."""
        with self._lock:
            max_id = self._next_id - 1
            if self._entries:
                max_id = max(max_id, int(self._entries[-1].get('id') or 0))
            if self._protected_errors:
                max_id = max(max_id, int(self._protected_errors[-1].get('id') or 0))
            self._recent_error_floor_id = max(self._recent_error_floor_id, max_id)
            self._version += 1

    @staticmethod
    def _summary(entries, now=None, *, min_recent_id=0):
        """Per-subsystem health for the overview cards; independent of filters."""
        now = time.time() if now is None else now
        floor_id = int(min_recent_id or 0)
        groups = {}
        for entry in entries:
            name = entry.get('subsystem') or 'middleware'
            group = groups.setdefault(name, {'subsystem': name, 'errors': 0, 'warnings': 0, 'recent_errors': 0,
                                             'total': 0, 'sources': {}, 'latest_error': None, 'latest_warning': None})
            group['total'] += 1
            rank = _LEVELS.get(entry['level'], 20)
            entry_id = int(entry.get('id') or 0)
            is_recent_err = (
                rank >= _LEVELS['error']
                and entry_id > floor_id
                and now - _entry_epoch(entry) <= _RECENT_ERROR_SECONDS
            )
            group['errors'] += rank >= _LEVELS['error']
            group['warnings'] += _LEVELS['warning'] <= rank < _LEVELS['error']
            group['recent_errors'] += is_recent_err
            source = group['sources'].setdefault(entry['source'], {'errors': 0, 'warnings': 0})
            source['errors'] += rank >= _LEVELS['error']
            source['warnings'] += _LEVELS['warning'] <= rank < _LEVELS['error']
            if rank >= _LEVELS['error'] and (group['latest_error'] is None or entry['id'] > group['latest_error']['id']):
                if floor_id <= 0 or entry_id > floor_id:
                    group['latest_error'] = {
                        **{key: entry.get(key) for key in ('id', 'time', 'source', 'message', 'kind', 'level')},
                        'subsystem': name,
                    }
                    group['latest_error']['message'] = _text(entry['message'], 600)
            elif (_LEVELS['warning'] <= rank < _LEVELS['error']
                  and (group['latest_warning'] is None or entry['id'] > group['latest_warning']['id'])):
                group['latest_warning'] = {
                    **{key: entry.get(key) for key in ('id', 'time', 'source', 'message', 'kind', 'level')},
                    'subsystem': name,
                }
                group['latest_warning']['message'] = _text(entry['message'], 600)
        for group in groups.values():
            latest = group['latest_error']
            group['state'] = ('error' if latest and group['recent_errors'] > 0 and now - _entry_epoch(latest) <= _RECENT_ERROR_SECONDS
                              else 'warning' if group['errors'] or group['warnings'] else 'ok')
        order = {'error': 0, 'warning': 1, 'ok': 2}
        return sorted(groups.values(), key=lambda g: (order[g['state']], g['subsystem']))

    def snapshot(self, session=None, after=0, limit=200, level='all', q='', priority=True, subsystem=''):
        session, root = self._session(session)
        after, limit = max(0, int(after)), max(1, min(int(limit), 500))
        if level not in {'all', *_LEVELS}:
            raise ValueError('invalid log level')
        if session == self.current_session_id:
            with self._lock:
                merged = {e['id']: e for e in self._protected_alerts}
                for e in self._entries:
                    merged[e['id']] = e
                entries = [merged[k] for k in sorted(merged)]
        else:
            entries = self._read_journal(root)
            if not entries:
                next_id = 1
                for file in self._raw_files(root):
                    try:
                        fd = os.open(file, os.O_RDONLY | os.O_NOFOLLOW)
                        with os.fdopen(fd, 'rb') as stream:
                            size = os.fstat(stream.fileno()).st_size
                            if size > 262144:
                                stream.seek(size - 262144)
                                stream.readline(65536)
                            text = stream.read(262144).decode('utf-8', 'replace')
                        for number, line in enumerate(text.splitlines(), 1):
                            for entry in self._raw_entry(line, str(file.relative_to(root)), number):
                                if entry:
                                    # Retention shrinks the list, not the
                                    # session's sequence. Resetting IDs to its
                                    # length makes later files overwrite pages.
                                    entry['id'] = next_id
                                    next_id += 1
                                    entries.append(entry)
                        entries = entries[-self.max_entries:]
                    except OSError:
                        continue
        entries, incidents = self._causes(entries, session)
        floor_id = self._recent_error_floor_id if session == self.current_session_id else 0
        summary = self._summary(entries, min_recent_id=floor_id)
        subsystem = str(subsystem or '')[:64]
        q = str(q).lower()[:256]
        def matches(entry):
            return ((level == 'all' or _LEVELS.get(entry['level'], 20) >= _LEVELS[level])
                    and (not subsystem or (entry.get('subsystem') or 'middleware') == subsystem)
                    and (not q or q in (entry['message'] + ' ' + entry['source']).lower()))

        # An error at the end of a long session must be visible immediately,
        # even while chronological pages are still loading. This preview never
        # moves the chronological cursor and obeys all the same view filters.
        priority_entries = sorted(
            (entry for entry in entries if matches(entry)
             and _LEVELS.get(entry['level'], 20) >= _LEVELS['error']),
            key=lambda entry: entry['id'], reverse=True)[:50]
        # Advance over nonmatching rows as well; cursor always follows ingest
        # order, never severity order, so priority cannot skip unseen records.
        remaining = [e for e in entries if e['id'] > after]
        scanned, selected = [], []
        for entry in remaining:
            scanned.append(entry)
            if matches(entry):
                selected.append(entry)
            if len(selected) >= limit:
                break
        cursor = scanned[-1]['id'] if scanned else after
        if priority:
            selected.sort(key=lambda e: (-_LEVELS.get(e['level'], 20), -e['id']))
        return {'session_id': session, 'entries': selected, 'priority_entries': priority_entries,
                'incidents': incidents, 'summary': summary,
                'cursor': cursor, 'has_more': bool(remaining and cursor < remaining[-1]['id']),
                'dropped': self._dropped if session == self.current_session_id else 0,
                'persistence_error': (self.persistence_error or self.processing_error)
                                     if session == self.current_session_id else '',
                'processing_error': self.processing_error if session == self.current_session_id else '',
                'processing_failures': self.processing_failures if session == self.current_session_id else 0}

    def export(self, session=None):
        max_export = self.max_entries + self._protected_errors.maxlen + self._protected_warnings.maxlen
        result = self.snapshot(session, limit=500, priority=False)
        rows, cursor = list(result['entries']), result['cursor']
        while result['has_more'] and len(rows) < max_export:
            result = self.snapshot(session, after=cursor, limit=500, priority=False)
            rows.extend(result['entries'])
            cursor = result['cursor']
        return ''.join(json.dumps(_clean(e), ensure_ascii=False, allow_nan=False) + '\n' for e in rows)


def register_log_routes(app, service):
    async def sessions(_request):
        return web.json_response(await asyncio.to_thread(service.sessions))

    async def entries(request):
        try:
            values = request.query
            result = await asyncio.to_thread(service.snapshot, values.get('session'),
                int(values.get('after', 0)), int(values.get('limit', 200)),
                values.get('level', 'all'), values.get('q', ''), values.get('priority', '1') != '0',
                values.get('subsystem', ''))
            return web.json_response(result)
        except (ValueError, TypeError):
            raise web.HTTPBadRequest(text='invalid log query or unknown session')

    async def export(request):
        try:
            session, _ = await asyncio.to_thread(service._session, request.query.get('session'))
            body = await asyncio.to_thread(service.export, session)
            return web.Response(text=body, content_type='application/x-ndjson',
                headers={'Content-Disposition': f'attachment; filename="logs-{session}.jsonl"'})
        except (ValueError, TypeError):
            raise web.HTTPBadRequest(text='unknown log session')

    app.router.add_get('/api/logs/sessions', sessions)
    app.router.add_get('/api/logs', entries)
    app.router.add_get('/api/logs/export', export)
