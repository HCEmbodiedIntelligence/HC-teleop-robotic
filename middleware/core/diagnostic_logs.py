"""Bounded diagnostics, independent of control/recording and their locks.

Producers only enqueue references; callers must not mutate emitted event objects.
Formatting, redaction, causal indexing, systemd-journald ingestion/emission, and
session JSONL persistence run on the worker thread. Disk `.log` file tailing is
not used; external service logs are read directly from systemd journald and ROS 2
`/rosout`.
"""
from __future__ import annotations

import asyncio
from collections import deque
from datetime import datetime, timezone
import hashlib
import itertools
import json
import logging
import os
from pathlib import Path
import queue
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
import traceback
from typing import Any, Callable

from aiohttp import web

_SECRET = re.compile(r'(?:^|[_-])(token|password|passwd|secret|authorization|credential|api[_-]?key)(?:$|[_-])', re.I)
_TEXT_SECRET = re.compile(r'''(?ix)
 (?<![\w-])(?P<prefix>["']?[\w-]*(?:token|password|passwd|secret|authorization|api[_-]?key)["']?(?:\s*\([^)\n]{1,64}\))?\s*[:=]\s*)
 (?:"[^"\n]*"|'[^'\n]*'|(?:Bearer|Basic)\s+[^\s,;}]+|[^\s,;}]+)
 ''')
_CLI_SECRET = re.compile(r'(?i)(--[\w-]*(?:token|password|secret|api-key)\s+)(\S+)')
_AUTH = re.compile(r'(?i)(\b(?:Bearer|Basic)\s+)\S+')
_URL_AUTH = re.compile(r'(https?://)[^\s/@:]+:[^\s/@]+@', re.I)
_ANSI = re.compile(r'\x1b\[[0-9;?]*[ -/]*[@-~]')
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
_DEFAULT_JOURNALD_POLL_INTERVAL = 2.0
_INPROC_JOURNALD_DEDUP_SECONDS = 6.0
_MIDDLEWARE_JOURNALD_SOURCES = frozenset({
    'journald:hc-middleware',
    'journald:hc-middleware.service',
    'journald:hc-teleop',
    'journald:hc-teleop.service',
})
_MIDDLEWARE_JOURNALD_IDENTIFIERS = frozenset({
    'hc-middleware',
    'hc-teleop',
})
_MIDDLEWARE_TRANSIENT_SCOPE_RE = re.compile(
    r'^hc-(?:hc-)?middleware(?:-[0-9a-z_-]+)?\.scope$',
    re.I,
)
_DEDUP_PREFIX_RE = re.compile(
    r'^(?:'
    r'(?:\[?\d{4}-\d{2}-\d{2}[T ]\d{2}:\d{2}:\d{2}(?:[.,]\d+)?(?:Z|[+-]\d{2}:?\d{2})?\]?|\[\d{9,}\.\d+\])\s*'
    r'|(?:\[(?:DEBUG|INFO|WARN(?:ING)?|ERR(?:OR)?|FATAL|CRITICAL)\])\s*'
    r'|(?:\[[A-Za-z0-9_./-]+\]:?)\s*'
    r'|(?:-\s+[A-Za-z0-9_./-]+\s+-\s*)'
    r'|(?:(?:DEBUG|INFO|WARN(?:ING)?|ERR(?:OR)?|FATAL|CRITICAL)(?:\s*-\s*|(?::[A-Za-z0-9_./-]+)?:))\s*'
    r')+',
    re.I,
)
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

DEFAULT_JOURNALD_UNITS: tuple[str, ...] = (
    'hc-teleop.service',
    'hc-middleware.service',
    'hc-control.service',
    'hc-x1.service',
)
DEFAULT_JOURNALD_IDENTIFIERS: tuple[str, ...] = (
    'hc-middleware',
    'hc-session-monitor',
    'hc-control',
    'hc-v23-solver',
    'hc-motion-solver',
    'hc-teleop-controller',
    'hc-motion-bridge',
    'hc-hardware',
    'hc-x1',
)
_JOURNALD_SOCKET = '/run/systemd/journal/socket'
_JOURNAL_UNIT_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.@:-]{0,127}$')
_GENERIC_SYSTEMD_UNIT_RE = re.compile(
    r'^(?:user@\d+\.service|session-[^.]+\.scope|hc-[^.]+\.scope|init\.scope|sshd\.service|systemd-journald\.service)$'
)
_JOURNAL_CURSOR_RE = re.compile(r'^[A-Za-z0-9_;=:+/.-]{1,256}$')
_JOURNAL_FIELD_KEY_RE = re.compile(r'^[A-Z0-9_]{1,64}$')
_JOURNAL_SINCE_PRESETS = {
    '15m': '-15m',
    '1h': '-1h',
    '6h': '-6h',
    '24h': '-24h',
}
_JOURNAL_PRIORITY_MAP = {
    'all': '0..7',
    'debug': '0..7',
    'info': '0..6',
    'warning': '0..4',
    'error': '0..3',
    'critical': '0..2',
}
_SYSLOG_TO_LEVEL = {
    0: 'critical',
    1: 'critical',
    2: 'critical',
    3: 'error',
    4: 'warning',
    5: 'info',
    6: 'info',
    7: 'debug',
}
_LEVEL_TO_SYSLOG = {
    'critical': 2,
    'error': 3,
    'warning': 4,
    'info': 6,
    'debug': 7,
}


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


def _infer_text_level(text: str) -> str:
    """Infer severity from plain-text ROS/Python stdout lines logged at journald PRIORITY=5..6."""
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
    return level


def _normalize_dedup_line(line: str) -> str:
    clean = _ANSI.sub('', str(line or '')).strip()
    if not clean:
        return ''
    stripped = _DEDUP_PREFIX_RE.sub('', clean).strip()
    return ' '.join((stripped or clean).lower().split())[:240]


def _classify_journal_unit(unit_or_ident: str) -> tuple[str, str]:
    """Map a systemd unit or syslog identifier to `(subsystem, source)`."""
    name = str(unit_or_ident or 'systemd').strip() or 'systemd'
    lower = name.lower()
    if any(tok in lower for tok in ('hardware', 'hc-x1', 'hc_x1', 'marvin', 'omnihand', 'chassis', 'smoother', 'camera')):
        subsystem = 'hardware'
    elif any(tok in lower for tok in ('control', 'v23', 'solver', 'teleop-controller', 'teleop-ctrl', 'motion-bridge', 'motion_bridge', 'arm_controller')):
        subsystem = 'control'
    elif any(tok in lower for tok in ('infer', 'holobrain', 'policy', 'vla')):
        subsystem = 'inference'
    elif any(tok in lower for tok in ('middleware', 'hc-teleop', 'dashboard', 'session-monitor')):
        subsystem = 'middleware'
    else:
        subsystem = 'system'
    return subsystem, f'journald:{name}'


def _is_middleware_journald_entry(entry: dict[str, Any]) -> bool:
    """Return True when a journald entry originated from the middleware process itself.

    Covers `hc-middleware`, `hc-middleware.service`, `hc-teleop.service`, and
    `hc-move-to-slice` transient scopes (`hc-hc-middleware-*.scope`), while
    preserving distinct child processes (e.g. `hc-control`, `hc-teleop-controller`)
    even if they share `hc-teleop.service`.
    """
    source = str(entry.get('source') or '')
    if not source.startswith('journald:'):
        return False
    details = entry.get('details')
    details = details if isinstance(details, dict) else {}
    pid = details.get('pid')
    if isinstance(pid, int) and pid == os.getpid():
        return True
    ident = str(details.get('identifier') or '').strip()
    if ident:
        lower_ident = ident.lower()
        if lower_ident in _MIDDLEWARE_JOURNALD_IDENTIFIERS:
            return True
        if lower_ident.startswith('hc-'):
            return False
        ident_sub, _ = _classify_journal_unit(ident)
        if ident_sub not in {'system', 'middleware'}:
            return False
    if source in _MIDDLEWARE_JOURNALD_SOURCES:
        return True
    unit = str(details.get('unit') or '').strip()
    if unit in {'hc-middleware.service', 'hc-teleop.service'}:
        return True
    if _MIDDLEWARE_TRANSIENT_SCOPE_RE.match(unit) or _MIDDLEWARE_TRANSIENT_SCOPE_RE.match(
        source[len('journald:'):]
    ):
        return True
    return False


def _filter_journal_message(raw_msg: Any, *, strip_echo: bool = True) -> str:
    """Decode journald MESSAGE (str or byte array), strip ANSI, drop HC-DIAG echoes & GPU noise."""
    if isinstance(raw_msg, list):
        try:
            msg_text = bytes(int(b) & 0xFF for b in raw_msg).decode('utf-8', 'replace')
        except (TypeError, ValueError):
            msg_text = str(raw_msg)
    else:
        msg_text = str(raw_msg or '')
    kept_lines: list[str] = []
    for ln in msg_text.splitlines():
        clean_ln = _ANSI.sub('', ln)
        if strip_echo and (_HC_DIAG_ECHO_RE.search(clean_ln) or '[HC-DIAG]' in clean_ln):
            continue
        if any(noise in clean_ln for noise in _NOISE_SUBSTRINGS):
            continue
        kept_lines.append(clean_ln)
    return '\n'.join(kept_lines).strip()


DEFAULT_INFERENCE_CLIP_WARN_RAD = 0.05


class RosoutLogFilter:
    """Filter remote ROS 2 /rosout messages (e.g. inference clients) into diagnostic events.

    Ignores local middleware/control/hardware nodes already captured via systemd
    journald or in-process diagnostics, extracts latched faults and significant
    rate/acceleration smoothing from `[motion-diag]` INFO heartbeats on state
    transitions, and rate-limits burst duplicates so a failing remote node cannot
    saturate the bounded queue.
    """

    def __init__(
        self,
        *,
        dedup_window_s=2.0,
        clip_window_s=5.0,
        clip_warn_rad=None,
        clock=time.monotonic,
    ):
        self._dedup_window_s = float(dedup_window_s)
        self._clip_window_s = float(clip_window_s)
        if clip_warn_rad is None:
            env_val = os.environ.get('HC_INFERENCE_CLIP_WARN_RAD', '').strip()
            try:
                clip_warn_rad = float(env_val) if env_val else DEFAULT_INFERENCE_CLIP_WARN_RAD
            except ValueError:
                clip_warn_rad = DEFAULT_INFERENCE_CLIP_WARN_RAD
        self._clip_warn_rad = max(0.0, float(clip_warn_rad))
        self._clock = clock
        self._motion_state = {}
        self._recent = {}

    @staticmethod
    def _clean_node(name):
        return str(name or '').strip().lstrip('/')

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
        if max_clip >= self._clip_warn_rad and max_clip > 0.0 and now - state['last_clip_emit'] >= self._clip_window_s:
            state['last_clip_emit'] = now
            events.append({
                'kind': 'inference_clip',
                'source': source,
                'subsystem': subsystem,
                'timestamp': timestamp,
                'payload': {
                    'level': 'warning',
                    'message': f'inference action rate-limited: max_clip_rad={max_clip:.4f} rad',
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


class JournaldWriter:
    """Non-blocking native systemd-journald AF_UNIX datagram emitter.

    Runs exclusively on the diagnostic worker thread. Tags emitted records with
    `HC_DIAG_EMITTED=1` so `JournaldLogSource.poll()` structurally skips
    re-ingesting middleware's own entries while direct `/api/logs/journal`
    passthrough still surfaces the unified HC journal stream.
    """

    def __init__(
        self,
        *,
        enabled: bool | None = None,
        identifier: str = 'hc-middleware',
        socket_path: str = _JOURNALD_SOCKET,
    ) -> None:
        if enabled is None:
            env_val = os.environ.get('HC_JOURNALD_WRITE', '').strip().lower()
            if env_val in {'0', 'false', 'off', 'no'}:
                enabled = False
            elif env_val in {'1', 'true', 'on', 'yes'}:
                enabled = True
            else:
                enabled = not bool(os.environ.get('PYTEST_CURRENT_TEST'))
        self.identifier = identifier if _JOURNAL_UNIT_RE.match(identifier or '') else 'hc-middleware'
        self.socket_path = str(socket_path)
        self._enabled = bool(enabled) and os.path.exists(self.socket_path)
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()

    @property
    def enabled(self) -> bool:
        return self._enabled

    @staticmethod
    def encode_fields(fields: dict[str, Any]) -> bytes:
        chunks: list[bytes] = []
        for key, val in fields.items():
            key_str = str(key)
            if not _JOURNAL_FIELD_KEY_RE.fullmatch(key_str):
                continue
            raw = str(val).encode('utf-8', 'replace')
            if b'\n' in raw or b'\x00' in raw:
                chunks.append(key_str.encode('ascii') + b'\n' + struct.pack('<Q', len(raw)) + raw + b'\n')
            else:
                chunks.append(key_str.encode('ascii') + b'=' + raw + b'\n')
        return b''.join(chunks)

    def write(self, entry: dict[str, Any], *, session_id: str = '') -> bool:
        if not self._enabled or not isinstance(entry, dict):
            return False
        source = str(entry.get('source') or '')
        if source.startswith('journald:'):
            return False
        level = str(entry.get('level') or 'info').lower()
        prio = _LEVEL_TO_SYSLOG.get(level, 6)
        msg = _text(entry.get('message') or '', 4000).strip()
        if not msg:
            return False
        fields: dict[str, Any] = {
            'MESSAGE': msg,
            'PRIORITY': str(prio),
            'SYSLOG_IDENTIFIER': self.identifier,
            'HC_DIAG_EMITTED': '1',
            'HC_SUBSYSTEM': str(entry.get('subsystem') or 'middleware')[:64],
            'HC_SOURCE': source[:128],
            'HC_KIND': str(entry.get('kind') or 'log')[:64],
        }
        if session_id:
            fields['HC_SESSION_ID'] = str(session_id)[:64]
        payload = self.encode_fields(fields)
        with self._lock:
            if not self._enabled:
                return False
            try:
                if self._sock is None:
                    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                    sock.setblocking(False)
                    self._sock = sock
                self._sock.sendto(payload, self.socket_path)
                return True
            except OSError:
                return False

    def close(self) -> None:
        with self._lock:
            self._enabled = False
            if self._sock is not None:
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None


class JournaldLogSource:
    """Cursor-tracked systemd-journald JSON reader and direct passthrough query client.

    Supports both systemd units (`_SYSTEMD_UNIT` / `_SYSTEMD_USER_UNIT`) and
    syslog identifiers (`SYSLOG_IDENTIFIER`, e.g. from `systemd-cat` or native
    journald writers). Zero-overhead when neither units nor identifiers are
    configured or `journalctl` is absent.
    """

    def __init__(
        self,
        units: list[str] | tuple[str, ...] | None = None,
        *,
        identifiers: list[str] | tuple[str, ...] | None = None,
        since_epoch: float | None = None,
        since_grace_seconds: float | None = None,
        max_lines: int = 128,
        min_level: str | None = None,
        runner: Callable[..., Any] | None = None,
        passthrough_enabled: bool | None = None,
        allow_system_scopes: bool | None = None,
    ) -> None:
        if units is None:
            env_units = os.environ.get('HC_DIAGNOSTIC_JOURNALD_UNITS', '').strip()
            raw_units = [u.strip() for u in env_units.split(',') if u.strip()] if env_units else []
        else:
            raw_units = list(units)
        if identifiers is None:
            env_idents = os.environ.get('HC_DIAGNOSTIC_JOURNALD_IDENTIFIERS', '').strip()
            raw_idents = [i.strip() for i in env_idents.split(',') if i.strip()] if env_idents else []
        else:
            raw_idents = list(identifiers)
        self.units = [u for u in raw_units if _JOURNAL_UNIT_RE.fullmatch(u)]
        self.identifiers = [i for i in raw_idents if _JOURNAL_UNIT_RE.fullmatch(i)]
        self.since_epoch = time.time() if since_epoch is None else float(since_epoch)
        if since_grace_seconds is None:
            try:
                since_grace_seconds = float(os.environ.get('HC_DIAGNOSTIC_JOURNALD_GRACE_SECONDS', '0') or 0.0)
            except ValueError:
                since_grace_seconds = 0.0
        self.since_grace_seconds = max(0.0, float(since_grace_seconds))
        self.max_lines = max(1, min(int(max_lines), 500))
        raw_min = (
            min_level
            if min_level is not None
            else os.environ.get('HC_DIAGNOSTIC_JOURNALD_MIN_LEVEL', 'warning')
        )
        norm_min = str(raw_min or 'warning').strip().lower()
        self.min_level = norm_min if norm_min in _LEVELS else 'warning'
        self._min_rank = _LEVELS[self.min_level]
        self._runner = runner
        if passthrough_enabled is None:
            env_enabled = os.environ.get('HC_DIAGNOSTIC_JOURNALD', '1').strip().lower()
            passthrough_enabled = env_enabled not in {'0', 'false', 'off', 'no'}
        self._passthrough_enabled = bool(passthrough_enabled)
        if allow_system_scopes is None:
            env_allow_sys = os.environ.get('HC_DIAGNOSTIC_JOURNALD_ALLOW_SYSTEM', '').strip().lower()
            allow_system_scopes = env_allow_sys in {'1', 'true', 'on', 'yes'}
        self._allow_system_scopes = bool(allow_system_scopes)
        self._cursor: str | None = None
        self._journalctl_available = (runner is not None) or (shutil.which('journalctl') is not None)
        self._available = self._passthrough_enabled and bool(self.units or self.identifiers) and self._journalctl_available
        self._has_backlog = False
        self._ingested_count = 0
        self._last_error = ''
        self._supports_forward_lines = True

    @property
    def has_backlog(self) -> bool:
        return self._has_backlog

    @property
    def enabled(self) -> bool:
        return self._passthrough_enabled and self._available and bool(self.units or self.identifiers)

    @property
    def journalctl_available(self) -> bool:
        return self._journalctl_available

    @property
    def allow_system_scopes(self) -> bool:
        return self._allow_system_scopes

    def status(self) -> dict[str, Any]:
        return {
            'enabled': self.enabled,
            'passthrough_enabled': self._passthrough_enabled,
            'allow_system_scopes': self._allow_system_scopes,
            'journalctl_available': self._journalctl_available,
            'units': list(self.units),
            'identifiers': list(self.identifiers),
            'min_level': self.min_level,
            'cursor_active': bool(self._cursor),
            'ingested_count': self._ingested_count,
            'last_error': self._last_error,
        }

    @staticmethod
    def _build_match_args(units: list[str] | tuple[str, ...], identifiers: list[str] | tuple[str, ...]) -> list[str]:
        if units and not identifiers:
            args: list[str] = []
            for unit in units:
                args.extend(['-u', unit, '--user-unit', unit])
            return args
        if identifiers and not units:
            args = []
            for ident in identifiers:
                args.extend(['-t', ident])
            return args
        terms: list[str] = []
        for unit in units:
            terms.append(f'_SYSTEMD_UNIT={unit}')
            terms.append(f'_SYSTEMD_USER_UNIT={unit}')
        for ident in identifiers:
            terms.append(f'SYSLOG_IDENTIFIER={ident}')
        args = []
        for idx, term in enumerate(terms):
            if idx > 0:
                args.append('+')
            args.append(term)
        return args

    def _run_journalctl(self, cmd: list[str], *, timeout: float = 1.5) -> tuple[Any | None, str]:
        try:
            if self._runner is not None:
                return self._runner(cmd), ''
            return (
                subprocess.run(
                    cmd,
                    capture_output=True,
                    text=True,
                    timeout=timeout,
                    check=False,
                ),
                '',
            )
        except (OSError, subprocess.SubprocessError) as exc:
            return None, _text(f'{type(exc).__name__}: {exc}', 256)

    @staticmethod
    def _parse_json_record(
        obj: dict[str, Any],
        *,
        skip_emitted: bool,
        strip_echo: bool,
        min_rank: int,
    ) -> tuple[str, dict[str, Any] | None]:
        cursor = str(obj.get('__CURSOR') or '').strip()
        if skip_emitted and str(obj.get('HC_DIAG_EMITTED') or '').strip() == '1':
            return cursor, None
        clean_msg = _filter_journal_message(obj.get('MESSAGE'), strip_echo=strip_echo)
        if not clean_msg:
            return cursor, None
        try:
            prio = int(obj.get('PRIORITY', 6))
        except (TypeError, ValueError):
            prio = 6
        sys_level = _SYSLOG_TO_LEVEL.get(prio, 'info')
        text_level = _infer_text_level(clean_msg)
        if prio <= 4:
            level = (
                text_level
                if _LEVELS.get(text_level, 20) > _LEVELS.get(sys_level, 20)
                else sys_level
            )
        elif prio >= 7:
            level = text_level if _LEVELS.get(text_level, 20) > _LEVELS['info'] else 'debug'
        else:
            level = text_level
        if _LEVELS.get(level, 20) < min_rank:
            return cursor, None
        try:
            ts_us = int(obj.get('__REALTIME_TIMESTAMP', 0))
            stamp = ts_us / 1_000_000.0 if ts_us > 0 else time.time()
        except (TypeError, ValueError):
            stamp = time.time()
        raw_sys_unit = str(obj.get('_SYSTEMD_UNIT') or '').strip()
        user_unit = str(obj.get('_SYSTEMD_USER_UNIT') or '').strip()
        if raw_sys_unit and not _GENERIC_SYSTEMD_UNIT_RE.match(raw_sys_unit):
            sys_unit = raw_sys_unit
        elif user_unit and not _GENERIC_SYSTEMD_UNIT_RE.match(user_unit):
            sys_unit = user_unit
        else:
            sys_unit = raw_sys_unit or user_unit
        ident = str(obj.get('SYSLOG_IDENTIFIER') or '').strip()
        if sys_unit and not _GENERIC_SYSTEMD_UNIT_RE.match(sys_unit):
            source_name = sys_unit
        elif ident:
            source_name = ident
        elif sys_unit:
            source_name = sys_unit
        elif str(obj.get('_TRANSPORT') or '') == 'kernel':
            source_name = 'kernel'
        else:
            source_name = 'systemd'
        unit_name = sys_unit or ident or source_name
        explicit_sub = str(obj.get('HC_SUBSYSTEM') or '').strip()
        if explicit_sub:
            subsystem = explicit_sub[:64]
        else:
            subsystem = 'system'
            for candidate in (ident, source_name, user_unit, raw_sys_unit):
                if not candidate:
                    continue
                cand_sub, _ = _classify_journal_unit(candidate)
                if cand_sub != 'system':
                    subsystem = cand_sub
                    break
        pid_raw = obj.get('_PID')
        try:
            pid = int(pid_raw) if pid_raw is not None and str(pid_raw).strip() else None
        except (TypeError, ValueError):
            pid = None
        event_key = (
            f'journald:{cursor}'
            if cursor
            else 'journald:' + hashlib.sha256(f'{source_name}:{stamp}:{clean_msg}'.encode()).hexdigest()
        )
        kind = 'control_rejection' if '[control-diag]' in clean_msg else 'journald'
        payload: dict[str, Any] = {
            'level': level,
            'message': _text(clean_msg, 4000),
            'unit': unit_name,
            'identifier': ident,
            'priority': prio,
        }
        if pid is not None:
            payload['pid'] = pid
        if cursor:
            payload['cursor'] = cursor
        record = {
            'kind': kind,
            'source': f'journald:{source_name}',
            'subsystem': subsystem,
            'timestamp': stamp,
            'event_id': event_key,
            'payload': payload,
        }
        return cursor, record

    def _build_poll_cmd(self, prio_range: str, lines_arg: str, had_cursor: bool) -> list[str]:
        cmd = [
            'journalctl',
            '--no-pager',
            '--quiet',
            '--output=json',
            f'--priority={prio_range}',
            lines_arg,
        ]
        cmd.extend(self._build_match_args(self.units, self.identifiers))
        if had_cursor:
            cmd.append(f'--after-cursor={self._cursor}')
        else:
            since_ts = max(0, int(self.since_epoch - self.since_grace_seconds))
            cmd.append(f'--since=@{since_ts}')
        return cmd

    @staticmethod
    def _looks_like_forward_lines_unsupported(stderr_text: str) -> bool:
        low = str(stderr_text or '').strip().lower()
        if not low:
            return True
        return any(tok in low for tok in ('lines', 'invalid', 'unrecognized', 'parse', 'option'))

    def poll(self) -> list[dict[str, Any]]:
        self._has_backlog = False
        if not self.enabled:
            return []
        prio_range = '0..7' if self._min_rank <= _LEVELS['debug'] else '0..6'
        had_cursor = bool(self._cursor)
        use_forward_lines = (not had_cursor) and self._supports_forward_lines
        lines_arg = f'--lines=+{self.max_lines}' if use_forward_lines else f'--lines={self.max_lines}'
        cmd = self._build_poll_cmd(prio_range, lines_arg, had_cursor)
        used_forward_order = had_cursor or use_forward_lines
        proc, run_err = self._run_journalctl(cmd, timeout=1.5)
        if (
            use_forward_lines
            and proc is not None
            and getattr(proc, 'returncode', 1) != 0
            and self._looks_like_forward_lines_unsupported(getattr(proc, 'stderr', ''))
        ):
            # Older systemd (< 248) rejects `--lines=+N`; verify whether plain `--lines=N`
            # succeeds and cache the fallback to avoid double-spawning on future polls.
            fallback_cmd = self._build_poll_cmd(prio_range, f'--lines={self.max_lines}', had_cursor)
            fb_proc, fb_err = self._run_journalctl(fallback_cmd, timeout=1.5)
            if fb_proc is not None and getattr(fb_proc, 'returncode', 1) == 0:
                self._supports_forward_lines = False
                used_forward_order = False
                proc, run_err = fb_proc, fb_err
        if proc is None:
            if run_err:
                self._last_error = run_err
            return []
        if getattr(proc, 'returncode', 1) != 0:
            err_text = str(getattr(proc, 'stderr', '') or '').strip()
            if err_text:
                self._last_error = _text(err_text, 256)
            return []
        self._last_error = ''
        stdout = getattr(proc, 'stdout', '') or ''
        records: list[dict[str, Any]] = []
        raw_records = 0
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
            raw_records += 1
            cursor, record = self._parse_json_record(
                obj,
                skip_emitted=True,
                strip_echo=True,
                min_rank=self._min_rank,
            )
            if cursor:
                self._cursor = cursor
            if record is not None:
                records.append(record)
        self._has_backlog = used_forward_order and bool(self._cursor) and (raw_records >= self.max_lines)
        self._ingested_count += len(records)
        return records

    def query(
        self,
        *,
        scope: str = 'hc',
        unit: str = '',
        priority: str = 'all',
        since: str = 'session',
        lines: int = 200,
        after_cursor: str = '',
        q: str = '',
    ) -> dict[str, Any]:
        """Direct read-only systemd journal passthrough with strict input allowlisting & redaction."""
        scope_norm = str(scope or 'hc').strip().lower()
        if scope_norm not in {'hc', 'unit', 'kernel', 'system'}:
            raise ValueError('invalid journal scope')
        prio_norm = str(priority or 'all').strip().lower()
        if prio_norm not in _JOURNAL_PRIORITY_MAP:
            raise ValueError('invalid journal priority')
        since_norm = str(since or 'session').strip().lower()
        if since_norm not in {'session', 'boot', *_JOURNAL_SINCE_PRESETS}:
            raise ValueError('invalid journal since window')
        unit_norm = str(unit or '').strip()
        if scope_norm == 'unit':
            if not unit_norm or not _JOURNAL_UNIT_RE.fullmatch(unit_norm):
                raise ValueError('invalid journal unit or identifier')
        elif unit_norm and not _JOURNAL_UNIT_RE.fullmatch(unit_norm):
            raise ValueError('invalid journal unit or identifier')
        cursor_norm = str(after_cursor or '').strip()
        if cursor_norm and not _JOURNAL_CURSOR_RE.fullmatch(cursor_norm):
            raise ValueError('invalid journal cursor')
        limit = max(1, min(int(lines), 500))
        q_norm = str(q or '').strip().lower()[:256]

        configured_units = list(self.units) if self.units else list(DEFAULT_JOURNALD_UNITS)
        configured_idents = list(self.identifiers) if self.identifiers else list(DEFAULT_JOURNALD_IDENTIFIERS)
        base_meta = {
            'available': self._passthrough_enabled and self._journalctl_available,
            'allow_system_scopes': self._allow_system_scopes,
            'error': '',
            'scope': scope_norm,
            'unit': unit_norm,
            'priority': prio_norm,
            'since': since_norm,
            'configured_units': configured_units,
            'configured_identifiers': configured_idents,
            'cursor': cursor_norm,
            'entries': [],
        }
        if not self._passthrough_enabled:
            base_meta['error'] = 'systemd journald 透传已禁用（HC_DIAGNOSTIC_JOURNALD=0）'
            return base_meta
        if not self._allow_system_scopes:
            if scope_norm in {'system', 'kernel'}:
                raise PermissionError(
                    'system/kernel journal scopes are disabled by default; '
                    'set HC_DIAGNOSTIC_JOURNALD_ALLOW_SYSTEM=1 to enable'
                )
            if scope_norm == 'unit' and unit_norm not in (set(configured_units) | set(configured_idents)):
                raise PermissionError(
                    'requested unit is outside configured HC journal allowlist; '
                    'set HC_DIAGNOSTIC_JOURNALD_ALLOW_SYSTEM=1 to inspect arbitrary units'
                )
        if not self._journalctl_available:
            base_meta['error'] = 'journalctl 不可用（当前环境未安装或未启用 systemd-journald）'
            return base_meta

        reverse_fetch = not bool(cursor_norm)
        # systemd-cat pipes stdout/stderr errors/warnings at PRIORITY=6 (info),
        # so non-kernel queries fetch PRIORITY 0..6 (or 0..7 for all/debug) and
        # apply inferred severity filtering via min_rank in _parse_json_record().
        if scope_norm == 'kernel':
            prio_arg = _JOURNAL_PRIORITY_MAP[prio_norm]
        else:
            prio_arg = '0..7' if prio_norm in {'all', 'debug'} else '0..6'
        min_rank = 0 if prio_norm == 'all' else _LEVELS[prio_norm]
        needs_post_filter = bool(q_norm) or (
            scope_norm != 'kernel' and prio_norm not in {'all', 'debug'}
        )
        fetch_limit = max(limit, 4000) if needs_post_filter else limit
        base_cmd = [
            'journalctl',
            '--no-pager',
            '--quiet',
            '--output=json',
        ]
        filter_args: list[str] = []
        if reverse_fetch:
            filter_args.append('--reverse')
        if scope_norm == 'kernel':
            filter_args.append('-k')
        elif scope_norm == 'unit':
            if unit_norm.endswith(('.service', '.slice', '.scope', '.timer', '.socket', '.target')):
                filter_args.extend(['-u', unit_norm, '--user-unit', unit_norm])
            else:
                filter_args.extend(self._build_match_args([unit_norm], [unit_norm]))
        elif scope_norm == 'hc':
            filter_args.extend(self._build_match_args(configured_units, configured_idents))

        if cursor_norm:
            filter_args.append(f'--after-cursor={cursor_norm}')
        elif since_norm == 'boot':
            filter_args.append('-b')
        elif since_norm == 'session':
            filter_args.append(f'--since=@{max(0, int(self.since_epoch))}')
        else:
            filter_args.append(f'--since={_JOURNAL_SINCE_PRESETS[since_norm]}')

        cmd = [*base_cmd, f'--priority={prio_arg}', f'--lines={fetch_limit}', *filter_args]

        proc, run_err = self._run_journalctl(cmd, timeout=2.5)
        if proc is None:
            base_meta['error'] = run_err or '调用 journalctl 失败'
            return base_meta
        if getattr(proc, 'returncode', 1) != 0:
            err_text = _text(getattr(proc, 'stderr', '') or f'journalctl exited {proc.returncode}', 300)
            base_meta['error'] = err_text
            return base_meta

        def _parse_rows(
            stdout_text: str,
            *,
            max_ts: float | None = None,
            strict_before_ts: bool = False,
        ) -> tuple[list[dict[str, Any]], int, str, str, float]:
            parsed_items: list[dict[str, Any]] = []
            parsed_raw = 0
            row_last_cursor = cursor_norm
            row_newest_cursor = ''
            row_newest_ts = 0.0
            for raw_line in stdout_text.splitlines():
                line = raw_line.strip()
                if not line:
                    continue
                try:
                    obj = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(obj, dict):
                    continue
                parsed_raw += 1
                cursor, rec = self._parse_json_record(
                    obj,
                    skip_emitted=False,
                    strip_echo=True,
                    min_rank=min_rank,
                )
                if cursor:
                    if reverse_fetch:
                        if not row_newest_cursor:
                            row_newest_cursor = cursor
                            try:
                                rt_raw = obj.get('__REALTIME_TIMESTAMP')
                                if rt_raw is not None:
                                    row_newest_ts = float(rt_raw) / 1_000_000.0
                            except (TypeError, ValueError):
                                pass
                    else:
                        row_last_cursor = cursor
                if rec is None:
                    continue
                if max_ts is not None and max_ts > 0.0:
                    rec_ts = float(rec['timestamp'])
                    if strict_before_ts:
                        if rec_ts >= max_ts:
                            continue
                    elif rec_ts > max_ts:
                        continue
                payload = rec['payload']
                item = {
                    'cursor': cursor,
                    'time': _stamp(rec['timestamp']),
                    'level': payload['level'],
                    'priority': payload['priority'],
                    'unit': payload['unit'],
                    'identifier': payload['identifier'],
                    'pid': payload.get('pid'),
                    'subsystem': rec['subsystem'],
                    'source': rec['source'],
                    'kind': rec['kind'],
                    'message': payload['message'],
                    '_ts': rec['timestamp'],
                }
                if q_norm:
                    haystack = f"{item['message']} {item['unit']} {item['identifier']} {item['source']}".lower()
                    if q_norm not in haystack:
                        continue
                parsed_items.append(item)
                if len(parsed_items) >= limit:
                    break
            return parsed_items, parsed_raw, row_last_cursor, row_newest_cursor, row_newest_ts

        entries, raw_count, last_cursor, newest_cursor, newest_ts = _parse_rows(getattr(proc, 'stdout', '') or '')

        # If high-volume INFO lines saturated the initial reverse window before filling `limit`
        # error/warning results, issue one targeted native-priority fallback so genuine
        # syslog errors/warnings from earlier in the window are never truncated away.
        # Incremental forward (`after_cursor`) polls already scan priority 0..6 chronologically
        # (a superset of native 0..4); skipping fallback there prevents returning entries past
        # `last_cursor` (which would cause duplicates on the next poll or skip interleaved
        # systemd-cat errors if `last_cursor` jumped ahead).
        if (
            reverse_fetch
            and scope_norm != 'kernel'
            and prio_norm in {'critical', 'error', 'warning'}
            and len(entries) < limit
            and raw_count >= fetch_limit
        ):
            native_prio = _JOURNAL_PRIORITY_MAP[prio_norm]
            native_lines = max(limit * 4, 500) if q_norm else max(limit * 4, 200)
            fb_cmd = [*base_cmd, f'--priority={native_prio}', f'--lines={native_lines}', *filter_args]
            fb_proc, _ = self._run_journalctl(fb_cmd, timeout=2.5)
            if fb_proc is not None and getattr(fb_proc, 'returncode', 1) == 0:
                fb_items, _, _, _, _ = _parse_rows(
                    getattr(fb_proc, 'stdout', '') or '',
                    max_ts=newest_ts if newest_ts > 0.0 else None,
                    strict_before_ts=True,
                )
                seen_keys = {
                    (e['cursor'] if e.get('cursor') else (e['time'], e['source'], e['message']))
                    for e in entries
                }
                for item in fb_items:
                    key = item['cursor'] if item.get('cursor') else (item['time'], item['source'], item['message'])
                    if key not in seen_keys:
                        seen_keys.add(key)
                        entries.append(item)
                entries.sort(key=lambda e: float(e.get('_ts') or 0.0), reverse=reverse_fetch)
                entries = entries[:limit]

        for item in entries:
            item.pop('_ts', None)

        if reverse_fetch:
            entries.reverse()
            last_cursor = newest_cursor or cursor_norm

        base_meta['cursor'] = last_cursor
        base_meta['entries'] = entries
        return base_meta


class DiagnosticLogs:
    def __init__(self, project_root, log_dir=None, *, queue_size=1024,
                 max_entries=2000, max_bytes=5 * 1024 * 1024, backups=4,
                 poll_interval=.25, journald_poll_interval=None,
                 terminal_echo=None,
                 terminal_stream=None, journald_units=None,
                 journald_identifiers=None, journald_min_level=None,
                 journald_grace_seconds=None, journald_runner=None,
                 journald_write=None, journald_passthrough=None,
                 journald_allow_system=None):
        self.project = Path(project_root).resolve()
        self.max_entries = max(10, min(int(max_entries), 10000))
        self.max_bytes = max(512, min(int(max_bytes), 20 * 1024 * 1024))
        self.backups = max(1, min(int(backups), 8))
        self.poll_interval = max(.02, float(poll_interval))
        if journald_poll_interval is not None:
            self.journald_poll_interval = max(.02, float(journald_poll_interval))
        else:
            env_jpoll = os.environ.get('HC_DIAGNOSTIC_JOURNALD_POLL_INTERVAL', '').strip()
            if env_jpoll:
                try:
                    self.journald_poll_interval = max(.02, float(env_jpoll))
                except ValueError:
                    self.journald_poll_interval = max(self.poll_interval, _DEFAULT_JOURNALD_POLL_INTERVAL)
            elif self.poll_interval < .25:
                self.journald_poll_interval = self.poll_interval
            else:
                self.journald_poll_interval = max(self.poll_interval, _DEFAULT_JOURNALD_POLL_INTERVAL)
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
        self._inproc_recent: dict[str, float] = {}
        if log_dir is None:
            from .host_state import resolve_runtime_root

            label = datetime.now().strftime('session_%Y%m%d_%H%M%S') + '_' + os.urandom(3).hex()
            log_dir = resolve_runtime_root() / 'middleware_logs' / label
        path = Path(log_dir).absolute()
        if path.is_symlink() or any(p.is_symlink() for p in path.parents):
            raise ValueError('log directory must not contain symlinks')
        self.log_dir = path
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
        # a journald record or queued event was lost.
        self.processing_error = ''
        self.processing_failures = 0
        self._next_id = 1
        self._recent_error_floor_id = 0
        self._seen = set()
        self._started_at = time.time()
        self._version = 0
        self._journald = JournaldLogSource(
            journald_units,
            identifiers=journald_identifiers,
            since_epoch=self._started_at,
            since_grace_seconds=journald_grace_seconds,
            min_level=journald_min_level,
            runner=journald_runner,
            passthrough_enabled=journald_passthrough,
            allow_system_scopes=journald_allow_system,
        )
        self._journald_writer = JournaldWriter(enabled=journald_write)

    @property
    def _protected_alerts(self):
        return [*self._protected_warnings, *self._protected_errors]

    def journald_status(self) -> dict[str, Any]:
        status = self._journald.status()
        status['writer_enabled'] = self._journald_writer.enabled
        status['poll_interval'] = self.journald_poll_interval
        return status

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
        self._journald_writer.close()

    def _catalog(self):
        from .host_state import resolve_runtime_root

        paths = {self.current_session_id: self.current_root}
        candidates = []
        runtime_roots = [resolve_runtime_root()]
        repo_rt = (self.project / 'runtime').resolve()
        if repo_rt not in runtime_roots:
            runtime_roots.append(repo_rt)
        for rt_root in runtime_roots:
            for name in ('teleop_logs', 'middleware_logs'):
                base = rt_root / name
                if not self._safe(base, rt_root):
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
                'current_session_id': self.current_session_id,
                'current_session_started_at': self._started_at,
                'journald': self.journald_status()}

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

    def _echo_to_terminal(self, entry):
        if not self.terminal_echo or entry is None:
            return
        level = str(entry.get('level') or 'info').lower()
        if _LEVELS.get(level, 20) < _LEVELS['warning']:
            return
        if entry.get('kind') == 'safety_stop' and _is_routine_safety_stop(entry.get('message')):
            return
        source = str(entry.get('source') or 'middleware')
        if _is_middleware_journald_entry(entry):
            return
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

    def _prune_inproc_recent(self, now: float) -> None:
        cutoff = now - _INPROC_JOURNALD_DEDUP_SECONDS
        self._inproc_recent = {
            key: ts for key, ts in self._inproc_recent.items() if ts >= cutoff
        }
        if len(self._inproc_recent) >= 256:
            # Keep only the newest half when flooded with unique messages.
            newest = sorted(self._inproc_recent.items(), key=lambda item: item[1])[-128:]
            self._inproc_recent = dict(newest)

    @staticmethod
    def _is_generic_dedup_line(norm: str) -> bool:
        if not norm:
            return True
        if norm.startswith(
            (
                'traceback (most recent call last)',
                'stack (most recent call last)',
                'during handling of the above exception',
                'the above exception was the direct cause',
            )
        ):
            return True
        return norm in {'traceback:', 'traceback'}

    def _record_inproc_fingerprint(self, entry: dict[str, Any]) -> None:
        source = str(entry.get('source') or '')
        if source.startswith('journald:'):
            return
        rank = _LEVELS.get(str(entry.get('level') or 'info').lower(), 20)
        if rank < min(_LEVELS['warning'], self._journald._min_rank):
            return
        msg = str(entry.get('message') or '').strip()
        if not msg:
            return
        now = time.monotonic()
        if len(self._inproc_recent) >= 256:
            self._prune_inproc_recent(now)
        lines = [ln.strip() for ln in msg.splitlines() if ln.strip()]
        if not lines:
            return
        first_norm = _normalize_dedup_line(lines[0])
        if first_norm and not self._is_generic_dedup_line(first_norm):
            self._inproc_recent[first_norm] = now
        if len(lines) > 1:
            for extra in lines[1:]:
                if _LEVELS.get(_infer_text_level(extra), 20) >= _LEVELS['warning']:
                    extra_norm = _normalize_dedup_line(extra)
                    if extra_norm and not self._is_generic_dedup_line(extra_norm):
                        self._inproc_recent[extra_norm] = now

    def _is_inproc_journald_duplicate(self, entry: dict[str, Any]) -> bool:
        if not _is_middleware_journald_entry(entry) or not self._inproc_recent:
            return False
        now = time.monotonic()
        cutoff = now - _INPROC_JOURNALD_DEDUP_SECONDS
        lines = [ln.strip() for ln in str(entry.get('message') or '').splitlines() if ln.strip()]
        if not lines:
            return False
        norm_first = _normalize_dedup_line(lines[0])
        candidate = norm_first
        if self._is_generic_dedup_line(norm_first):
            # Never deduplicate unrelated stack traces just because both start with
            # "Traceback (most recent call last):". Prefer the last warning/error line
            # (matching _record_inproc_fingerprint) before falling back to the final
            # non-generic line, and never drop a bare header line.
            warning_or_higher = [
                _normalize_dedup_line(ln)
                for ln in reversed(lines[1:])
                if _LEVELS.get(_infer_text_level(ln), 20) >= _LEVELS['warning']
                and not self._is_generic_dedup_line(_normalize_dedup_line(ln))
            ]
            if warning_or_higher:
                candidate = warning_or_higher[0]
            else:
                concrete = [
                    _normalize_dedup_line(ln)
                    for ln in reversed(lines[1:])
                    if not self._is_generic_dedup_line(_normalize_dedup_line(ln))
                ]
                if not concrete:
                    return False
                candidate = concrete[0]
        if not candidate:
            return False
        expired = []
        matched = False
        for fp, ts in self._inproc_recent.items():
            if ts < cutoff:
                expired.append(fp)
                continue
            if candidate == fp or (len(fp) >= 16 and fp in candidate):
                matched = True
                break
        for fp in expired:
            self._inproc_recent.pop(fp, None)
        return matched

    def _append(self, entry, *, persist=True):
        if entry is None or entry.get('event_key') in self._seen:
            return
        entry = _clean(entry)
        entry['id'] = self._next_id
        self._next_id += 1
        self._record_inproc_fingerprint(entry)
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
        self._journald_writer.write(entry, session_id=self.current_session_id)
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

    def _poll_journald(self):
        if not self._journald.enabled:
            return
        for j_ev in self._journald.poll():
            try:
                entry = self._normalize(j_ev)
                if entry is not None and self._is_inproc_journald_duplicate(entry):
                    continue
                self._append(entry)
            except Exception as exc:
                self._processing_failed(exc, 'journald log processing failed')

    def _run(self):
        next_poll = 0.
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
            if not self._stop.is_set() and now >= next_poll:
                try:
                    self._poll_journald()
                except Exception as exc:
                    self._processing_failed(exc, 'journald log collection failed')
                next_poll = time.monotonic() + (
                    self.poll_interval
                    if self._journald.has_backlog
                    else self.journald_poll_interval
                )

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
        entries, incidents = self._causes(entries, session)
        floor_id = self._recent_error_floor_id if session == self.current_session_id else 0
        summary = self._summary(entries, min_recent_id=floor_id)
        subsystem = str(subsystem or '')[:64]
        q = str(q).lower()[:256]

        def matches(entry):
            return ((level == 'all' or _LEVELS.get(entry['level'], 20) >= _LEVELS[level])
                    and (not subsystem or (entry.get('subsystem') or 'middleware') == subsystem)
                    and (not q or q in (entry['message'] + ' ' + entry['source']).lower()))

        priority_entries = sorted(
            (entry for entry in entries if matches(entry)
             and _LEVELS.get(entry['level'], 20) >= _LEVELS['error']),
            key=lambda entry: entry['id'], reverse=True)[:50]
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
        return {'session_id': session,
                'session_started_at': self._started_at if session == self.current_session_id else None,
                'entries': selected, 'priority_entries': priority_entries,
                'incidents': incidents, 'summary': summary,
                'journald': self.journald_status(),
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

    def query_journal(
        self,
        *,
        scope: str = 'hc',
        unit: str = '',
        priority: str = 'all',
        since: str = 'session',
        lines: int = 200,
        after_cursor: str = '',
        q: str = '',
    ) -> dict[str, Any]:
        return self._journald.query(
            scope=scope,
            unit=unit,
            priority=priority,
            since=since,
            lines=lines,
            after_cursor=after_cursor,
            q=q,
        )

    def export_journal(
        self,
        *,
        scope: str = 'hc',
        unit: str = '',
        priority: str = 'all',
        since: str = 'session',
        lines: int = 500,
        q: str = '',
    ) -> str:
        result = self.query_journal(
            scope=scope,
            unit=unit,
            priority=priority,
            since=since,
            lines=lines,
            q=q,
        )
        return ''.join(
            json.dumps(_clean(row), ensure_ascii=False, allow_nan=False) + '\n'
            for row in result.get('entries', [])
        )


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

    async def journal(request):
        try:
            values = request.query
            result = await asyncio.to_thread(
                service.query_journal,
                scope=values.get('scope', 'hc'),
                unit=values.get('unit', ''),
                priority=values.get('priority', 'all'),
                since=values.get('since', 'session'),
                lines=int(values.get('lines', 200)),
                after_cursor=values.get('after_cursor', ''),
                q=values.get('q', ''),
            )
            return web.json_response(result)
        except PermissionError as exc:
            raise web.HTTPForbidden(text=str(exc))
        except (ValueError, TypeError):
            raise web.HTTPBadRequest(text='invalid journal query')

    async def journal_export(request):
        try:
            values = request.query
            scope = values.get('scope', 'hc')
            body = await asyncio.to_thread(
                service.export_journal,
                scope=scope,
                unit=values.get('unit', ''),
                priority=values.get('priority', 'all'),
                since=values.get('since', 'session'),
                lines=int(values.get('lines', 500)),
                q=values.get('q', ''),
            )
            safe_scope = re.sub(r'[^a-zA-Z0-9_-]', '_', str(scope))[:32] or 'hc'
            return web.Response(
                text=body,
                content_type='application/x-ndjson',
                headers={'Content-Disposition': f'attachment; filename="journal-{safe_scope}.jsonl"'},
            )
        except PermissionError as exc:
            raise web.HTTPForbidden(text=str(exc))
        except (ValueError, TypeError):
            raise web.HTTPBadRequest(text='invalid journal export query')

    app.router.add_get('/api/logs/sessions', sessions)
    app.router.add_get('/api/logs', entries)
    app.router.add_get('/api/logs/export', export)
    app.router.add_get('/api/logs/journal', journal)
    app.router.add_get('/api/logs/journal/export', journal_export)
