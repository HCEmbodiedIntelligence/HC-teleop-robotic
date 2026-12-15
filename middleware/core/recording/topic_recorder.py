from __future__ import annotations

import json
import multiprocessing as mp
import os
import queue
import select
import subprocess
import sys
import threading
import time
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from typing import Any
from uuid import uuid4

from mcap.well_known import MessageEncoding, SchemaEncoding
from mcap.writer import Writer as McapWriter
from .background_process import background_environment
from .takeover_log import read_dagger_info, takeover_path
from .recording_cdr import write_string
from ..robot.robot_api import GRIP_TARGETS, SERVO_J_HAND_STATE
from .x1_recording import ordinary_x1_capture
from .capture_window import (
    AUDIT_METADATA, WINDOW_METADATA, CaptureAudit, CaptureWindow, JointSourceIntervals,
    buffered_sensor, read_capture_metadata, sample_time,
)


_PRIMITIVE_TYPES = {
    "bool", "byte", "char", "float32", "float64",
    "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "uint64",
    "string", "wstring",
}

RECORDING_METADATA_NAME = "hc_teleop.session"
PUBLISHED_WIRE_METADATA = "hc_teleop.published_action/v1"


def _ordinary_capture(metadata):
    return not any(metadata.get(key) for key in ('capture_mode', 'capture_snapshot', 'capture_snapshots'))


def _parse_cpu_list(text: str) -> set[int]:
    cpus: set[int] = set()
    for part in str(text).split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            start_s, end_s = part.split("-", 1)
            start, end = int(start_s), int(end_s)
            if end < start:
                raise ValueError(f"invalid cpu range: {part}")
            cpus.update(range(start, end + 1))
        else:
            cpus.add(int(part))
    return cpus


def _resolve_recording_cpu_affinity(
    allowed: set[int] | None = None,
    *,
    cpu_count: int | None = None,
    isolated_text: str | None = None,
    control_cpu_env: str | None = None,
    recording_cpus_env: str | None = None,
) -> set[int] | None:
    """Pick non-control CPUs for recording workers when >= 4 cores are available."""
    if allowed is None:
        if not hasattr(os, "sched_getaffinity"):
            return None
        try:
            allowed = set(os.sched_getaffinity(0))
        except OSError:
            return None
    else:
        allowed = set(allowed)
    if not allowed:
        return None

    rec_choice = (
        os.environ.get("HC_RECORDING_CPUS", "auto")
        if recording_cpus_env is None
        else recording_cpus_env
    ).strip().lower()
    if rec_choice in {"off", "none", "false", ""}:
        return None
    if rec_choice != "auto":
        try:
            requested = _parse_cpu_list(rec_choice)
        except ValueError:
            return None
        candidate = allowed & requested
        return candidate if candidate and candidate != allowed else None

    total_cpus = cpu_count if cpu_count is not None else (os.cpu_count() or len(allowed))
    if total_cpus < 4 or len(allowed) < 4:
        return None

    if isolated_text is None:
        try:
            isolated_text = Path("/sys/devices/system/cpu/isolated").read_text(encoding="utf-8")
        except OSError:
            isolated_text = ""
    try:
        isolated_cpus = _parse_cpu_list(isolated_text)
    except ValueError:
        isolated_cpus = set()

    control_cpus = set(isolated_cpus)
    ctrl_choice = (
        os.environ.get("HC_CONTROL_CPU", "auto")
        if control_cpu_env is None
        else control_cpu_env
    ).strip().lower()
    if ctrl_choice == "auto":
        if isolated_cpus:
            control_cpus.add(3 if 3 in isolated_cpus else max(isolated_cpus))
        else:
            control_cpus.add(max(allowed))
    elif ctrl_choice not in {"off", "none", "false", ""}:
        try:
            control_cpus.add(int(ctrl_choice))
        except ValueError:
            pass

    candidate = allowed - (control_cpus | {0})
    if not candidate:
        candidate = allowed - control_cpus
    if not candidate or candidate == allowed:
        return None
    return candidate


def _apply_recording_cpu_affinity() -> set[int] | None:
    """Best-effort CPU pinning away from CPU 0 and control/isolated cores."""
    if not hasattr(os, "sched_setaffinity"):
        return None
    target = _resolve_recording_cpu_affinity()
    if not target:
        return None
    try:
        os.sched_setaffinity(0, target)
        return target
    except OSError:
        return None


def _resolve_recording_nice(nice_delta: int | None = None) -> int:
    raw = os.environ.get("HC_RECORDING_NICE", "").strip()
    if raw:
        try:
            return max(0, min(19, int(raw)))
        except ValueError:
            pass
    if nice_delta is not None:
        return max(0, min(19, int(nice_delta)))
    return 5


def _lower_recording_priority(nice_delta: int | None = None) -> None:
    """Best-effort process priority reduction and CPU isolation for recording workers."""
    try:
        if os.name == "posix":
            os.nice(_resolve_recording_nice(nice_delta))
        elif os.name == "nt":
            import ctypes

            below_normal_priority_class = 0x00004000
            ctypes.windll.kernel32.SetPriorityClass(
                ctypes.windll.kernel32.GetCurrentProcess(),
                below_normal_priority_class,
            )
    except Exception:
        pass
    try:
        _apply_recording_cpu_affinity()
    except Exception:
        pass


def _counter_get(counter: Any) -> int:
    with counter.get_lock():
        return int(counter.get_obj().value)


def _counter_set(counter: Any, value: int) -> None:
    with counter.get_lock():
        counter.get_obj().value = int(value)


def _counter_add(counter: Any, value: int = 1) -> None:
    with counter.get_lock():
        counter.get_obj().value += int(value)


def enqueue_record(resources, event, *, allow_closed=False, finished=None, capture_window=None):
    """Bound both message count and payload bytes under the ingress barrier."""
    target, accepting, dropped, lock, accepted, queued_bytes, budget = resources[:7]
    stats = resources[7] if len(resources) > 7 else None
    bulk_target = resources[8] if len(resources) > 8 else None
    raw = event.get('_raw')
    size = len(raw)+1024 if isinstance(raw, bytes) else len(json.dumps(event, ensure_ascii=False).encode())+1024
    dest = bulk_target if (bulk_target is not None and size > 16384) else target
    with lock:
        if not accepting.is_set() and not allow_closed:
            if stats is not None: stats[2] += 1
            return False
        if allow_closed and (finished is None or finished.is_set()):
            if stats is not None: stats[3] += 1
            return False
        if capture_window is not None and capture_window.enabled() and not capture_window.allows(event)[0]:
            return False
        next_bytes = _counter_get(queued_bytes)+size
        if next_bytes > budget:
            _counter_add(dropped)
            if stats is not None: stats[1] += 1
            return False
        payload = {**event, '_queue_bytes': size}
        _counter_set(queued_bytes, next_bytes)
        if stats is not None: stats[4] = max(stats[4], next_bytes)
        _counter_add(accepted)
    try:
        dest.put_nowait(payload)
        return True
    except queue.Full:
        with lock:
            _counter_add(queued_bytes, -size)
            _counter_add(accepted, -1)
            _counter_add(dropped)
            if stats is not None: stats[0] += 1
        return False


def _get_msg_def(msg_type: str) -> bytes:
    """Recursively resolve ROS 2 message definition and all nested type definitions."""
    try:
        import re
        import ament_index_python

        parts = msg_type.strip().split("/")
        if len(parts) == 3 and parts[1] == "msg":
            top_pkg, _, top_name = parts
        elif len(parts) == 2:
            top_pkg, top_name = parts
        else:
            return b""

        visited = set()

        def get_file(pkg: str, name: str) -> tuple[str, str] | None:
            try:
                share_dir = Path(ament_index_python.get_package_share_directory(pkg))
                msg_file = share_dir / "msg" / f"{name}.msg"
                if msg_file.is_file():
                    return f"{pkg}/msg/{name}", msg_file.read_text(encoding="utf-8")
            except Exception:
                pass
            return None

        def find_dependencies(text: str, current_pkg: str) -> list[tuple[str, str]]:
            deps = []
            for line in text.splitlines():
                line = line.split("#")[0].strip()
                if not line or "=" in line:
                    continue
                field_type = line.split()[0]
                base_type = re.sub(r"\[.*?\]", "", field_type)
                if base_type in _PRIMITIVE_TYPES or base_type.startswith("string<") or base_type.startswith("wstring<"):
                    continue
                type_parts = base_type.split("/")
                if len(type_parts) == 3 and type_parts[1] == "msg":
                    dep_pkg, dep_name = type_parts[0], type_parts[2]
                elif len(type_parts) == 2:
                    dep_pkg, dep_name = type_parts[0], type_parts[1]
                elif len(type_parts) == 1:
                    dep_pkg, dep_name = current_pkg, type_parts[0]
                else:
                    continue
                deps.append((dep_pkg, dep_name))
            return deps

        top_res = get_file(top_pkg, top_name)
        if not top_res:
            return b""
        _, top_text = top_res
        visited.add((top_pkg, top_name))

        queue = find_dependencies(top_text, top_pkg)
        sub_defs = []

        while queue:
            dep_pkg, dep_name = queue.pop(0)
            key = (dep_pkg, dep_name)
            if key in visited:
                continue
            visited.add(key)
            res = get_file(dep_pkg, dep_name)
            if not res:
                continue
            _, text = res
            sub_defs.append((dep_pkg, dep_name, text))
            queue.extend(find_dependencies(text, dep_pkg))

        out = [top_text.rstrip()]
        sep = "=" * 80
        for dep_pkg, dep_name, text in sub_defs:
            out.append(f"\n{sep}\nMSG: {dep_pkg}/{dep_name}\n{text.rstrip()}")

        return "\n".join(out).encode("utf-8")
    except Exception:
        return b""


def _matches_recording_topics(event, topics):
    """Page-configured recordings accept only their selected ROS messages."""
    return topics is None or (
        isinstance(event.get('_raw'), bytes)
        and (event.get('topic'), event.get('msg_type')) in topics
    )


class _StartupTopicAligner:
    """Buffer startup messages up to max_wait_sec and trim leading transition gaps."""

    def __init__(
        self,
        required_topics: set[str],
        max_wait_sec: float,
        *,
        max_buffer_bytes: int = 32 * 1024 * 1024,
        lead_tolerance_ns: int = 35_000_000,
    ) -> None:
        self.required_topics = set(required_topics)
        self.max_wait_sec = max(0.0, float(max_wait_sec))
        self.max_buffer_bytes = int(max_buffer_bytes)
        self.lead_tolerance_ns = max(0, int(lead_tolerance_ns))
        self.first_seen_ns: dict[str, int] = {}
        self.buffer: list[dict[str, Any]] = []
        self.buffer_bytes = 0
        self.released = False
        self.started_mono = time.monotonic()
        self.summary: dict[str, Any] = {
            "state": "pending",
            "aligned_start_ns": None,
            "trimmed_events": 0,
            "missing_topics": sorted(self.required_topics),
            "reason": "",
        }

    def offer(self, event: dict[str, Any], now_mono: float | None = None) -> list[dict[str, Any]]:
        if self.released:
            return [event]
        now = time.monotonic() if now_mono is None else float(now_mono)
        self.buffer.append(event)
        self.buffer_bytes += int(event.get("_queue_bytes") or len(event.get("_raw") or b""))
        topic = str(event.get("topic") or "")
        if topic in self.required_topics and topic not in self.first_seen_ns:
            ev_stamp, _ = sample_time(event) if "stamp_ns" in event else (0, "receive")
            self.first_seen_ns[topic] = int(ev_stamp or event.get("stamp_ns") or time.time_ns())
        if len(self.first_seen_ns) >= len(self.required_topics):
            aligned_start_ns = max(self.first_seen_ns.values())
            cutoff_ns = aligned_start_ns - self.lead_tolerance_ns
            kept = [
                item
                for item in self.buffer
                if int((sample_time(item)[0] if "stamp_ns" in item else 0) or item.get("stamp_ns") or 0) >= cutoff_ns
            ]
            trimmed = len(self.buffer) - len(kept)
            self.summary = {
                "state": "aligned",
                "aligned_start_ns": aligned_start_ns,
                "trimmed_events": trimmed,
                "missing_topics": [],
                "reason": "",
            }
            self.buffer.clear()
            self.buffer_bytes = 0
            self.released = True
            return kept
        if (now - self.started_mono) >= self.max_wait_sec or self.buffer_bytes >= self.max_buffer_bytes:
            return self.flush_timeout()
        return []

    def poll_timeout(self, now_mono: float | None = None) -> list[dict[str, Any]]:
        if self.released:
            return []
        now = time.monotonic() if now_mono is None else float(now_mono)
        if (now - self.started_mono) >= self.max_wait_sec:
            return self.flush_timeout()
        return []

    def flush_timeout(self) -> list[dict[str, Any]]:
        if self.released:
            return []
        missing = sorted(self.required_topics - set(self.first_seen_ns))
        self.summary = {
            "state": "timeout",
            "aligned_start_ns": None,
            "trimmed_events": 0,
            "missing_topics": missing,
            "reason": (
                f"启动话题对齐等待超时 ({self.max_wait_sec:.2f}s)，缺失必选话题: {', '.join(missing)}"
                if missing
                else ""
            ),
        }
        flushed = list(self.buffer)
        self.buffer.clear()
        self.buffer_bytes = 0
        self.released = True
        return flushed


def _mcap_writer_process(
    path: str,
    event_queue: Any,
    messages: Any,
    error_queue: Any,
    ready_event: Any,
    metadata: dict[str, str],
    finish_event: Any,
    accepted: Any,
    queued_bytes: Any,
    ingress_lock: Any,
    recording_topics: tuple[tuple[str, str], ...] | None = None,
    capture_window: Any = None,
    action_label_policy: dict | None = None,
    bulk_queue: Any = None,
    startup_align_timeout_sec: float = 0.0,
    optional_align_topics: Any = None,
) -> None:
    """Write MCAP in a process isolated from WebRTC and the dashboard."""
    os.environ.update(background_environment())
    _lower_recording_priority()
    record_only_topics = set()
    arm_samples = wire_copies = 0
    x1_capture = ordinary_x1_capture(metadata)
    from .recording_action_labels import ActionLabelBuffer, ACTION_TOPIC, PUBLISHED_TOPIC
    label_buffer = (
        ActionLabelBuffer(
            action_label_policy,
            delay_ns=150_000_000,
            skew_wait_ns=500_000_000,
            max_events=4096,
        )
        if x1_capture and action_label_policy else None
    )
    from .x1l_recording_action import X1lRecordingActionBuffer, ordinary_x1l_capture
    x1l_action_buffer = (
        X1lRecordingActionBuffer(synthesize_silent_holds=False)
        if label_buffer is None and ordinary_x1l_capture(metadata, recording_topics)
        else None
    )
    schemas: dict[str, int] = {}
    channels: dict[tuple[str, str], int] = {}
    capture_audit = (CaptureAudit(capture_window=capture_window)
                     if capture_window is not None and capture_window.enabled() else None)
    if capture_audit is not None and label_buffer is not None:
        capture_audit.action['topic'] = PUBLISHED_TOPIC
    interval_topics = set()
    ordinary = _ordinary_capture(metadata)
    has_logical_grips = (GRIP_TARGETS, 'sensor_msgs/msg/JointState') in (recording_topics or ())
    if ordinary:
        for selected, stored in (('/observation/joint_states', '/observation/joint_states'),
                                 (ACTION_TOPIC, PUBLISHED_TOPIC if label_buffer else ACTION_TOPIC)):
            if recording_topics is None or (selected, 'sensor_msgs/msg/JointState') in recording_topics:
                interval_topics.add(stored)
    intervals = {topic: JointSourceIntervals() for topic in interval_topics}
    try:
        with Path(path).open("wb") as stream:
            writer = McapWriter(stream)
            writer.start(profile="ros2")
            if metadata:
                writer.add_metadata(RECORDING_METADATA_NAME, metadata)
            # Keep silent required channels visible to QC. In an ordinary capture
            # with logical grippers, physical readback is optional and write_event
            # registers each readback channel when it receives its first sample.
            for topic, msg_type in recording_topics or ():
                if (ordinary and has_logical_grips and msg_type == 'sensor_msgs/msg/JointState'
                        and topic in ('/observation/hands/joint_states', SERVO_J_HAND_STATE)):
                    continue
                if msg_type not in schemas:
                    schemas[msg_type] = writer.register_schema(
                        name=msg_type, encoding=SchemaEncoding.ROS2, data=_get_msg_def(msg_type))
                channels[(topic, msg_type)] = writer.register_channel(
                    topic=topic, message_encoding=MessageEncoding.CDR, schema_id=schemas[msg_type])
            def write_event(event, *, allow_nan=True):
                nonlocal arm_samples, wire_copies
                topic = str(event.get("topic") or "/events")
                msg_type = str(
                    event.get("msg_type") or "std_msgs/msg/String"
                )
                raw_data = event.get("_raw")
                stamp_ns = int(event.get("stamp_ns") or time.time_ns())
                if (capture_audit is not None and isinstance(raw_data, bytes)
                        and (label_buffer is None or topic != ACTION_TOPIC)):
                    capture_audit.observe({**event, 'topic': ACTION_TOPIC}
                        if label_buffer is not None and topic == PUBLISHED_TOPIC else event)

                if not isinstance(raw_data, bytes):
                    payload = event.get("payload")
                    if payload is None:
                        payload = {k:v for k,v in event.items() if not k.startswith('_')}
                    raw_data = write_string(json.dumps(
                        payload, ensure_ascii=False, separators=(",", ":"), allow_nan=allow_nan))
                    msg_type = "std_msgs/msg/String"
                    # Diagnostic events stay visible in standard ROS tools but
                    # must never be replayed into a live control graph.
                    if topic not in record_only_topics:
                        writer.add_metadata('hc_teleop.record_only', {'topic': topic})
                        record_only_topics.add(topic)
                if ((not x1_capture and event.get('record_only')
                        or label_buffer is not None and topic == ACTION_TOPIC)
                        and topic not in record_only_topics):
                    writer.add_metadata('hc_teleop.record_only', {'topic': topic})
                    record_only_topics.add(topic)
                if msg_type not in schemas:
                    schemas[msg_type] = writer.register_schema(
                        name=msg_type,
                        encoding=SchemaEncoding.ROS2,
                        data=_get_msg_def(msg_type),
                    )
                schema_id = schemas[msg_type]
                chan_key = (topic, msg_type)
                if chan_key not in channels:
                    channels[chan_key] = writer.register_channel(
                        topic=topic,
                        message_encoding=MessageEncoding.CDR,
                        schema_id=schema_id,
                    )
                writer.add_message(
                    channel_id=channels[chan_key],
                    log_time=stamp_ns,
                    data=raw_data,
                    publish_time=stamp_ns,
                )
                if ordinary and not x1_capture and topic == ACTION_TOPIC:
                    arm_samples += 1
                    if (msg_type == 'sensor_msgs/msg/JointState'
                            and event.get('_driver_wire_copy') is True):
                        wire_copies += 1
                if topic in intervals and msg_type == 'sensor_msgs/msg/JointState':
                    intervals[topic].observe(raw_data, stamp_ns)
                provenance = event.get('_provenance')
                if provenance and not x1_capture and recording_topics is None:
                    write_event(dict(topic='/events/recording/sample_provenance',
                                     stamp_ns=stamp_ns, payload=provenance), allow_nan=False)

            # Do not report a recording as active until the destination file
            # has actually been opened and the MCAP header has been written.
            ready_event.set()
            excluded_align = set(optional_align_topics or ())
            required_align_topics = {
                topic
                for topic, _ in (recording_topics or ())
                if topic not in excluded_align
            }
            aligner = (
                _StartupTopicAligner(required_align_topics, startup_align_timeout_sec)
                if startup_align_timeout_sec > 0.0 and len(required_align_topics) >= 2
                else None
            )

            def emit_event(ev):
                if not _matches_recording_topics(ev, recording_topics):
                    return
                if label_buffer is not None and ev.get('topic') in label_buffer.TOPICS:
                    label_buffer.offer(ev)
                elif (
                    x1l_action_buffer is not None
                    and ev.get('topic') in x1l_action_buffer.TOPICS
                    and ev.get('msg_type') == 'sensor_msgs/msg/JointState'
                    and isinstance(ev.get('_raw'), bytes)
                ):
                    x1l_action_buffer.offer(ev)
                else:
                    write_event(ev)

            poller = None
            poll_fds = set()
            if bulk_queue is not None and hasattr(select, 'poll'):
                candidate_poller = select.poll()
                for q in (event_queue, bulk_queue):
                    reader = getattr(q, '_reader', None)
                    fd = reader.fileno() if reader is not None and hasattr(reader, 'fileno') else None
                    if isinstance(fd, int):
                        candidate_poller.register(fd, select.POLLIN)
                        poll_fds.add(fd)
                if poll_fds:
                    poller = candidate_poller
            try:
                while True:
                    if finish_event.is_set() and _counter_get(messages) >= _counter_get(accepted):
                        break
                    batch = []
                    while len(batch) < 256:
                        try:
                            batch.append(event_queue.get_nowait())
                        except queue.Empty:
                            break
                    if bulk_queue is not None:
                        bulk_cap = 8 if batch else 32
                        for _ in range(bulk_cap):
                            try:
                                batch.append(bulk_queue.get_nowait())
                            except queue.Empty:
                                break
                    if not batch:
                        if aligner is not None and not aligner.released:
                            for aligned in aligner.poll_timeout():
                                emit_event(aligned)
                        if label_buffer is not None:
                            for output in label_buffer.ready(time.time_ns()):
                                write_event(output)
                        if x1l_action_buffer is not None:
                            for output in x1l_action_buffer.ready(time.time_ns()):
                                write_event(output)
                        if bulk_queue is None:
                            try:
                                batch.append(event_queue.get(timeout=.1))
                            except queue.Empty:
                                continue
                            while len(batch) < 64:
                                try:
                                    batch.append(event_queue.get_nowait())
                                except queue.Empty:
                                    break
                        else:
                            if poller is not None and poll_fds:
                                for fd, mask in poller.poll(20):
                                    if mask & (select.POLLERR | select.POLLHUP | select.POLLNVAL) and not (mask & select.POLLIN):
                                        try:
                                            poller.unregister(fd)
                                        except (OSError, KeyError, ValueError):
                                            pass
                                        poll_fds.discard(fd)
                            else:
                                time.sleep(.005)
                            continue
                    batch_bytes = 0
                    for event in batch:
                        if aligner is not None and not aligner.released:
                            if _matches_recording_topics(event, recording_topics):
                                for aligned in aligner.offer(event):
                                    emit_event(aligned)
                        else:
                            emit_event(event)
                        batch_bytes += int(event.get('_queue_bytes', 0))
                    if label_buffer is not None:
                        for output in label_buffer.ready(time.time_ns()):
                            write_event(output)
                    if x1l_action_buffer is not None:
                        for output in x1l_action_buffer.ready(time.time_ns()):
                            write_event(output)
                    with ingress_lock:
                        _counter_add(messages, len(batch))
                        _counter_add(queued_bytes, -batch_bytes)
            finally:
                if aligner is not None:
                    if not aligner.released:
                        for aligned in aligner.flush_timeout():
                            emit_event(aligned)
                    writer.add_metadata('hc_teleop.startup_alignment', {
                        'json': json.dumps(aligner.summary, ensure_ascii=False, separators=(',', ':'))})
                if label_buffer is not None:
                    for output in label_buffer.ready(time.time_ns(), final=True):
                        write_event(output)
                    writer.add_metadata('hc_teleop.action_labels', {
                        'json': json.dumps(label_buffer.summary(), separators=(',', ':'))})
                if x1l_action_buffer is not None:
                    for output in x1l_action_buffer.ready(time.time_ns(), final=True):
                        write_event(output)
                    writer.add_metadata('hc_teleop.x1l_action_completion', {
                        'json': json.dumps(x1l_action_buffer.summary(), separators=(',', ':'))})
                if arm_samples and wire_copies == arm_samples:
                    writer.add_metadata(PUBLISHED_WIRE_METADATA, {
                        'topic': ACTION_TOPIC, 'source': 'driver_publish_cdr',
                        'message_count': str(wire_copies),
                    })
                window = capture_window.snapshot() if capture_window is not None else {}
                if window:
                    if label_buffer is not None:
                        window.update(action_at_publication='false',
                            real_publication_topic=PUBLISHED_TOPIC,
                            real_action_at_publication='true',
                            sample_clock='action: recorded label; see per-frame action_provenance; real publication: '+PUBLISHED_TOPIC)
                    writer.add_metadata(WINDOW_METADATA, {
                        key: json.dumps(value) if isinstance(value, (list, dict)) else str(value)
                        for key, value in window.items()})
                joint_intervals = {topic: tracker.snapshot() for topic, tracker in intervals.items()
                                   if recording_topics is not None or tracker.valid or tracker.invalid}
                if window or joint_intervals:
                    audit = capture_audit.snapshot() if window else dict(schema_version='hc-capture-audit/v1')
                    if joint_intervals:
                        audit['joint_source_intervals'] = joint_intervals
                    writer.add_metadata(AUDIT_METADATA, {
                        'json': json.dumps(audit, separators=(',', ':'))})
                writer.finish()
    except Exception as exc:
        ready_event.set()
        try:
            error_queue.put_nowait(f"{type(exc).__name__}: {exc}")
        except queue.Full:
            pass


def _reusable_writer_process(control, event_queue, messages, errors, ready, finish,
                             accepted, queued_bytes, ingress_lock, finished, capture_window=None):
    """Prepared correction slots reuse a warm writer process between files."""
    while True:
        request = control.get()
        if request is None:
            return
        path, metadata, recording_topics = request
        _mcap_writer_process(path, event_queue, messages, errors, ready, metadata,
                             finish, accepted, queued_bytes, ingress_lock, recording_topics, capture_window)
        finished.set()


def read_recording_metadata(path: Path) -> dict[str, str]:
    """Read HC Teleop session metadata; legacy/external MCAP files return {}."""
    try:
        from mcap.reader import make_reader

        with path.open("rb") as stream:
            reader = make_reader(stream)
            for record in reader.iter_metadata():
                if record.name == RECORDING_METADATA_NAME:
                    return dict(record.metadata)
    except Exception:
        pass
    return {}


def _metadata_fields(metadata: dict[str, str]) -> dict[str, Any]:
    free_joints: list[str] = []
    try:
        decoded = json.loads(metadata.get("free_joints", "[]"))
        if isinstance(decoded, list):
            free_joints = [str(value) for value in decoded]
    except (TypeError, ValueError, json.JSONDecodeError):
        pass
    return {
        "profile_id": str(metadata.get("profile_id", "")),
        "profile_display_name": str(metadata.get("profile_display_name", "")),
        "robot_name": str(metadata.get("robot_name", "")),
        "controller_config": str(metadata.get("controller_config", "")),
        "free_joints": free_joints,
    }


def _inspect_mcap_file(path: Path) -> dict[str, Any]:
    try:
        from mcap.reader import make_reader

        with path.open("rb") as f:
            reader = make_reader(f)
            session_metadata = {}
            for record in reader.iter_metadata():
                if record.name == RECORDING_METADATA_NAME:
                    session_metadata = dict(record.metadata)
                    break
            s = reader.get_summary()
            if not s or not s.statistics:
                return {
                    "duration_sec": 0.0,
                    "duration_human": "--",
                    "message_count": 0,
                    "topic_count": 0,
                    "channels": [],
                    "avg_rate_hz": 0.0,
                    **_metadata_fields(session_metadata),
                }
            start_ns = s.statistics.message_start_time
            end_ns = s.statistics.message_end_time
            duration = (end_ns - start_ns) / 1e9 if (end_ns > start_ns) else 0.0
            msg_count = s.statistics.message_count
            schemas = {s_id: sch.name for s_id, sch in s.schemas.items()}
            channels = []
            for chan_id, chan in sorted(s.channels.items()):
                count = s.statistics.channel_message_counts.get(chan_id, 0)
                channels.append({
                    "topic": chan.topic,
                    "type": schemas.get(chan.schema_id, "unknown"),
                    "count": count,
                    "rate_hz": round((count / duration) if duration > 0 else 0.0, 1),
                })
            avg_rate = (msg_count / duration) if duration > 0 else 0.0
            return {
                "duration_sec": round(duration, 2),
                "duration_human": f"{duration:.1f}s" if duration < 60 else f"{int(duration // 60)}m {int(duration % 60)}s",
                "message_count": msg_count,
                "topic_count": len(channels),
                "channels": channels,
                "avg_rate_hz": round(avg_rate, 1),
                **_metadata_fields(session_metadata),
            }
    except Exception:
        return {
            "duration_sec": 0.0,
            "duration_human": "--",
            "message_count": 0,
            "topic_count": 0,
            "channels": [],
            "avg_rate_hz": 0.0,
            **_metadata_fields({}),
        }


def _inspection_cache_path(recording_path: Path) -> Path:
    return recording_path.parent / f".{recording_path.name}.inspection.json"


def _write_inspection_cache(
    recording_path: Path,
    signature: tuple[int, int],
    value: dict[str, Any],
) -> None:
    destination = _inspection_cache_path(recording_path)
    temporary = destination.with_suffix(destination.suffix + ".tmp")
    temporary.write_text(
        json.dumps(
            {"signature": list(signature), "value": value},
            ensure_ascii=False,
            separators=(",", ":"),
        ),
        encoding="utf-8",
    )
    temporary.replace(destination)


def _index_mcap_files(paths: list[str]) -> None:
    """Build compact-list summaries away from WebRTC and control threads."""
    _lower_recording_priority()
    for value in paths:
        path = Path(value)
        try:
            stat = path.stat()
            signature = (stat.st_size, stat.st_mtime_ns)
            _write_inspection_cache(path, signature, _inspect_mcap_file(path))
        except (OSError, ValueError, TypeError):
            continue


from .correction_support import CorrectionSupport


class TopicRecorder(CorrectionSupport):
    """Process-isolated MCAP recorder for ROS 2 CDR messages and telemetry."""

    def __init__(self, config: dict[str, Any], config_dir: Path, *, topics=None):
        self.config, self.config_dir = dict(config), config_dir
        self.publication_capture = None
        self.action_label_policy = None
        topics = None if topics is None else list(topics)
        self._public_servo_contract = next((item['public_servo_contract'] for item in topics or ()
                                            if 'public_servo_contract' in item), None)
        self._servo_topics = {item['topic'] for item in topics or () if item.get('public_servo')}
        self._servo_ordinary_only = self._servo_topics | {item['topic'] for item in topics or ()
                                                       if item.get('public_grip_state')}
        self._optional_align_topics = frozenset(
            str(item['topic'])
            for item in (topics or ())
            if item.get('ordinary_public') or item.get('optional') or item.get('public_grip_state')
        )
        selected = None if topics is None else {
            (str(item['topic']), str(item['type'])): bool(item.get('ordinary_public')) for item in topics}
        self._ordinary_topics = None if selected is None else tuple(selected)
        self._frozen_topics = (None if selected is None else
                               tuple(pair for pair, ordinary_only in selected.items() if not ordinary_only))
        self._recording_topics = self._ordinary_topics
        directory = Path(str(config.get("directory", "runtime/topic_recordings"))).expanduser()
        if not directory.is_absolute():
            directory = config_dir / directory
        self.directory = directory.resolve()
        from .recording_grips import hand_selection, hand_selection_label
        sides = hand_selection(config.get('record_hands', 'none'))
        self.record_hands = (None if config.get('record_hands') is None else
                             hand_selection_label(sides))
        self.action_sources = config.get("action_sources", [])
        self.save_format = str(config.get("format", "mcap"))
        self.lerobot_fps = int(config.get("lerobot_fps", 15))
        self.lerobot_task = str(config.get("lerobot_task", "遥操作"))
        self._export_process = None
        self._export_state = "idle"
        self._export_error = None
        self._export_log = None
        self._lerobot_path = ""
        self.path: Path | None = None
        self.takeovers = None
        self._mp = mp.get_context("spawn")
        self._queue = self._mp.Queue(maxsize=int(config.get('queue_capacity', 8192)))
        self._bulk_queue = self._mp.Queue(maxsize=int(config.get('bulk_queue_capacity', config.get('queue_capacity', 2048))))
        self._ingress_lock = self._mp.RLock()
        self._accepted = self._mp.Value('Q', 0)
        self._ingress_stats = self._mp.Array('Q', 5, lock=False)
        self._queued_bytes = self._mp.Value('Q', 0)
        self._byte_budget = int(config.get('queue_bytes', 128*1024**2))
        self._finish_event = self._mp.Event()
        self._capture_window = CaptureWindow(self._mp)
        self._capture_window.buffered_topics = tuple(topic for topic, kind in (self._recording_topics or ())
            if topic in self._servo_topics or buffered_sensor({'topic': topic, 'type': kind}))
        self._capture_evidence: dict[str, Any] = {}
        self._reusable = bool(config.get('reuse_writer_process', False))
        self._writer_control = self._mp.Queue(maxsize=1)
        self._finished_event = self._mp.Event()
        self._accepting_event = self._mp.Event()
        self._messages = self._mp.Value("Q", 0)
        self._dropped = self._mp.Value("Q", 0)
        self._error_queue = self._mp.Queue(maxsize=4)
        self._ready_event = self._mp.Event()
        self._process: Any = None
        self._lock = threading.Lock()
        self._last_error: str | None = None
        self._active_metadata: dict[str, str] = {}
        from .recording_artifacts import RecordingArtifacts
        self._artifacts = RecordingArtifacts(config, config_dir, self.directory)
        self.artifact_state_dir = self._artifacts.state_dir
        self.binding_snapshot = None
        self.upload_service = None
        self._capture_identity = None
        self.task_managed = False
        try:
            raw_align = config.get("startup_align_timeout_sec")
            if raw_align is None:
                raw_align = os.environ.get("HC_RECORDING_STARTUP_ALIGN_SEC", "0.35")
            self._startup_align_timeout_sec = max(0.0, float(raw_align))
        except (TypeError, ValueError):
            self._startup_align_timeout_sec = 0.35
        self._inspection_cache: dict[str, tuple[tuple[int, int], dict[str, Any]]] = {}
        self._inspection_process: Any = None

    def ipc_resources(self) -> tuple:
        """Resources inherited by the raw ROS subscription process."""
        return (self._queue, self._accepting_event, self._dropped, self._ingress_lock,
                self._accepted, self._queued_bytes, self._byte_budget, self._ingress_stats,
                None if self._reusable else self._bulk_queue)

    def convert_recordings_to_lerobot(self, identifiers, training_schema='auto', record_hands=None):
        """Validate and enqueue a sequential, detached historical conversion batch."""
        from .export_progress import progress_path, read_progress
        from .lerobot_export import ensure_export_available
        from .recording_datasets import resolve_dataset

        if training_schema not in ('auto', 'shared'):
            raise ValueError('training_schema must be auto or shared')
        from .recording_grips import HAND_COMMANDS, SIDES, hand_selection, hand_selection_label
        hands = self.record_hands if record_hands is None else record_hands
        if hands is None:
            inferred = {HAND_COMMANDS.get(source['topic']) for source in self.action_sources}
            sides = tuple(side for side in SIDES if side in inferred)
        else:
            sides = hand_selection(hands)
        hand_label = hand_selection_label(sides)
        if not isinstance(identifiers, list) or not identifiers or len(identifiers) > 100:
            raise ValueError('请选择 1–100 个数据集')
        ensure_export_available()
        accepted, skipped, items = [], [], []
        active_path = self.path.resolve() if self.is_recording() and self.path else None
        for identifier in dict.fromkeys(str(value) for value in identifiers):
            try:
                target = resolve_dataset(self.directory, identifier)
                if target.suffix != '.mcap' or not target.is_file():
                    raise ValueError('仅 MCAP 文件可以转换为 LeRobot')
                if active_path and target.resolve() == active_path:
                    raise ValueError('文件仍在录制中')
                suffix = ('.shared' if training_schema == 'shared' else '')
                if suffix and sides:
                    suffix += '-' + hand_label
                destination = self.directory / 'lerobot' / (target.stem + suffix)
                if (destination / 'meta/info.json').is_file():
                    skipped.append({'id': identifier, 'reason': 'LeRobot 数据集已存在'})
                    continue
                progress = read_progress(progress_path(destination))
                if progress.get('state') == 'exporting' and progress.get('pid'):
                    try:
                        os.kill(int(progress['pid']), 0)
                        skipped.append({'id': identifier, 'reason': '正在转换或排队中'})
                        continue
                    except (OSError, ValueError):
                        pass
                if destination.exists():
                    raise ValueError('存在未完成的同名 LeRobot 目录，请先检查或删除')
                metadata = read_recording_metadata(target)
                from .dataset_metadata import read_dataset_metadata
                sidecar_meta = read_dataset_metadata(target)
                task = sidecar_meta.get('task') if sidecar_meta.get('task') else self.lerobot_task
                if metadata.get('platform_task'):
                    try:
                        task = json.loads(metadata['platform_task'])['task']['name']
                    except (KeyError, TypeError, ValueError):
                        pass
                robot_type = metadata.get('profile_id') or metadata.get('robot_name') or 'x1'
                items.append({'source': str(target.resolve()), 'destination': str(destination.resolve()),
                              'fps': self.lerobot_fps, 'task': str(task),
                              'robot_type': str(robot_type),
                              'action_sources': deepcopy(self.action_sources), 'record_hands': hands,
                              'training_schema': training_schema})
                accepted.append(identifier)
            except (ValueError, FileNotFoundError) as error:
                skipped.append({'id': identifier, 'reason': str(error)})
        if not items:
            return {'ok': True, 'accepted': accepted, 'skipped': skipped, 'pid': None}
        batch_dir = self.directory / '.batch_jobs'
        batch_dir.mkdir(parents=True, exist_ok=True)
        spec_path = batch_dir / f'lerobot-{uuid4().hex}.json'
        temporary = spec_path.with_suffix('.json.tmp')
        temporary.write_text(json.dumps({'items': items}, ensure_ascii=False), encoding='utf-8')
        temporary.replace(spec_path)
        root = Path(__file__).resolve().parents[3]
        log_path = spec_path.with_suffix('.log')
        with log_path.open('ab') as log:
            command = [sys.executable, '-m', 'middleware.core.recording.batch_lerobot_export', str(spec_path)]
            if sys.platform.startswith('linux'):
                command = ['nice', '-n', '10', *command]
            process = subprocess.Popen(command, cwd=root, env=background_environment(),
                                       stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=(os.name == 'posix'))
        return {'ok': True, 'accepted': accepted, 'skipped': skipped, 'pid': process.pid}

    def _drain_queue(self, target: Any) -> None:
        while True:
            try:
                target.get_nowait()
            except queue.Empty:
                return

    def start(
        self,
        filename: str = "",
        metadata: dict[str, Any] | None = None,
    ) -> str:
        if self.corrections:
            raise ValueError('correction capture owns recording; exit the intervention session first')
        self.stop()
        if self.status()["export_state"] == "exporting":
            self._detach_export()
        if self.save_format in ("lerobot", "both"):
            from .lerobot_export import ensure_export_available
            ensure_export_available()
        if self.save_format == "mcap_mp4":
            from .video_bundle import ensure_available
            ensure_available()
        self._export_state, self._export_error, self._lerobot_path = "idle", None, ""
        self.directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fname = filename.strip() if filename else f"ros2_{stamp}.mcap"
        if not fname.endswith(".mcap"):
            fname += ".mcap"
        # Keep the complete source, including /vrdata, for recovery and audit.
        source_dir = self.directory / ".lerobot_sources" if self.save_format == "lerobot" else self.directory / ".bundle_sources" if self.save_format == "mcap_mp4" else self.directory
        source_dir.mkdir(parents=True, exist_ok=True)
        fname = Path(fname).name
        self.path = source_dir / fname
        if self.path.exists():
            raise FileExistsError(f"录制文件已存在: {self.path}")
        if takeover_path(self.path).exists():
            raise FileExistsError(f"接管标注文件已存在: {takeover_path(self.path)}")
        # Freeze the platform task at capture start, never at conversion/upload time.
        binding = self.binding_snapshot() if self.binding_snapshot else None
        self._capture_identity = (None if self.task_managed else
            self._artifacts.begin(self.path, self.save_format, metadata or {}, binding))
        self._active_metadata = {
            str(key): str(value)
            for key, value in (metadata or {}).items()
            if value is not None
        }
        frozen = self._active_metadata.get('capture_snapshot') or self._active_metadata.get('capture_snapshots')
        from .capture_formats import frozen_motion_projection
        motion = frozen_motion_projection(self._active_metadata)
        self._recording_topics = self._frozen_topics if frozen and motion is None else self._ordinary_topics
        from .public_servo import RECORDING_KEY, public_servo_topics
        self._active_metadata.pop(RECORDING_KEY, None)
        if not self._reusable and _ordinary_capture(self._active_metadata):
            if self._public_servo_contract:
                info = json.loads(self._active_metadata.get('robot_api_info') or '{}')
                contract = self._public_servo_contract if set(public_servo_topics(info)) == self._servo_topics else 'partial'
                self._active_metadata[RECORDING_KEY] = contract
        elif self._recording_topics is not None and self._servo_ordinary_only:
            self._recording_topics = tuple(pair for pair in self._recording_topics if pair[0] not in self._servo_ordinary_only)
        self._capture_window.motion_snapshot.value = motion is not None
        # Snapshot captures and prearmed correction slots own their boundaries.
        self._capture_window.reset(not self._reusable and _ordinary_capture(self._active_metadata),
            action_at_publication=self.publication_capture is not None
                and self.records_topic('/action/joint_states', 'sensor_msgs/msg/JointState'))
        self._capture_evidence = {}
        prepare_window = getattr(self, 'prepare_capture_window', None)
        if prepare_window is not None:
            prepare_window()
        with self._lock:
            self._drain_queue(self._queue)
            self._drain_queue(self._bulk_queue)
            self._drain_queue(self._error_queue)
            self._ready_event.clear()
            self._finish_event.clear()
            self._finished_event.clear()
            _counter_set(self._accepted, 0)
            _counter_set(self._queued_bytes, 0)
            self._last_error = None
            _counter_set(self._messages, 0)
            _counter_set(self._dropped, 0)
            if self._reusable:
                if self._process is None or not self._process.is_alive():
                    self._process = self._mp.Process(target=_reusable_writer_process,
                        args=(self._writer_control, self._queue, self._messages, self._error_queue,
                              self._ready_event, self._finish_event, self._accepted, self._queued_bytes,
                              self._ingress_lock, self._finished_event, self._capture_window), name='correction-writer', daemon=True)
                    self._process.start()
                self._writer_control.put_nowait((str(self.path), self._active_metadata, self._recording_topics))
            else:
                self._process = self._mp.Process(
                target=_mcap_writer_process,
                args=(
                    str(self.path),
                    self._queue,
                    self._messages,
                    self._error_queue,
                    self._ready_event,
                    self._active_metadata,
                    self._finish_event,
                    self._accepted,
                    self._queued_bytes,
                    self._ingress_lock,
                    self._recording_topics,
                    self._capture_window,
                    (self.action_label_policy if self._capture_window.enabled() else None),
                    self._bulk_queue,
                    self._startup_align_timeout_sec,
                    self._optional_align_topics,
                ),
                name="mcap-writer",
                daemon=True,
                )
                self._process.start()
            if not self._ready_event.wait(timeout=5.0):
                self._process.terminate()
                self._process.join(timeout=2.0)
                self._process = None
                raise TimeoutError("MCAP writer did not become ready within 5 seconds")
            if not self._process.is_alive():
                try:
                    self._last_error = self._error_queue.get_nowait()
                except queue.Empty:
                    self._last_error = "MCAP writer exited during startup"
                self._process = None
                raise RuntimeError(self._last_error)
            self._artifacts.mark_started(self._capture_identity)
            if self.takeovers and not self._reusable:
                self.takeovers.begin(self.path)
            with self._ingress_lock:
                self._ingress_stats[:] = [0]*5
                self._capture_window.open()
            capture = self.publication_capture
            if capture is not None:
                try:
                    window = self._capture_window.snapshot()
                    capture.begin_generation(**({'window_start_ns': window['window_start_ns']} if window else {}))
                except Exception:
                    self.stop()
                    raise
            with self._ingress_lock:
                self._accepting_event.set()
        return str(self.path)

    def request_capture_stop(self):
        """Fence recorder admission at intent time, before task-state fsync/drain."""
        if self._process is not None:
            # The raw producer rechecks its source-time window while holding
            # this same ingress barrier. No sensor packet can pass using a
            # stale pre-stop decision between the action fence and window write.
            with self._ingress_lock:
                if self.publication_capture is not None:
                    wall, mono = self.publication_capture.close_admission()
                    self._capture_window.request_stop(wall, now_monotonic_ns=mono)
                else:
                    self._capture_window.request_stop()
        return self._capture_window.snapshot()

    def stop(self) -> dict[str, Any]:
        self.request_capture_stop()
        capture = self.publication_capture
        if capture is not None:
            capture.close_admission()
        process = self._process
        if process is None:
            return self.status()
        if self._reusable and self._finished_event.is_set():
            return self.status()
        # This intent precedes draining and sealing. New actuator publications
        # were fenced above; only the recorder's sensor ingress remains open.
        capture_ended_at = datetime.now(timezone.utc).isoformat()
        if self._capture_window.enabled():
            deadline = time.monotonic() + self._capture_window.late_remaining_seconds()
            while process.is_alive() and time.monotonic() < deadline:
                time.sleep(min(.01, max(0., deadline-time.monotonic())))
        # Stop ordinary DDS ingress immediately. Reserved action publications
        # have a separate admission path so a delayed writer cannot extend the
        # video/state tail after action admission has already stopped.
        with self._ingress_lock:
            self._capture_window.close_raw()
            self._accepting_event.clear()
        if capture is not None:
            capture.end_generation()
            capture_error = capture.status().get('error')
            if capture_error:
                self._last_error = self._last_error or capture_error
        # Separate end signal; accepted counts include packets still in a
        # multiprocessing feeder. A full queue never loses data to make room
        # for a sentinel, nor can Queue.empty() finish before a feeder flushes.
        with self._ingress_lock:
            self._accepting_event.clear()
            takeover_write = self.takeovers.finish(self.path) if self.takeovers else None
            self._finish_event.set()
        if self._reusable:
            while not self._finished_event.wait(timeout=.1):
                if not process.is_alive():
                    raise RuntimeError('MCAP slot exited before completing accepted data')
        else:
            process.join()
            self._process = None
        if process.exitcode not in (None, 0):
            self._last_error = f"MCAP writer exited with code {process.exitcode}"
        self.status()  # Drain writer errors before exporting a closed source.
        self._capture_evidence = read_capture_metadata(self.path)
        if takeover_write is not None:
            try:
                takeover_write.result()
            except OSError as exc:
                self._last_error = f"Failed to save takeover times: {exc}"
        if process.exitcode not in (None, 0) and not self._last_error:
            self._last_error = f"MCAP writer exited with code {process.exitcode}"
        self._artifacts.close(self._capture_identity, self._last_error, capture_ended_at)
        self._capture_identity = None
        # The dataset page deliberately uses a compact listing so hundreds of
        # historical MCAP files do not get opened on every refresh. Cache the
        # one file that just closed, including its embedded robot metadata, so
        # the compact row is complete immediately and after a server restart.
        if self.path is not None and not self._last_error and self.path.is_file():
            try:
                stat = self.path.stat()
                cache_key = "file:" + str(self.path.resolve())
                self._cached_inspection(
                    cache_key,
                    (stat.st_size, stat.st_mtime_ns),
                    lambda: _inspect_mcap_file(self.path),
                    self._inspection_cache_path(self.path),
                )
            except OSError:
                pass
        if self.save_format in ("lerobot", "both") and not self._last_error:
            self._start_lerobot_export()
        return self.status()

    def _detach_export(self) -> None:
        """Keep a closed capture converting while the next capture uses the IPC."""
        process, log, destination = self._export_process, self._export_log, Path(self._lerobot_path)
        self._export_process, self._export_log = None, None
        if process is None:
            return  # An independently resumed converter owns its progress file.

        def finish():
            from .export_progress import ExportProgress, progress_path
            try:
                code = process.wait()
                success = code == 0 and (destination / 'meta/info.json').is_file()
                ExportProgress(progress_path(destination)).update(
                    '转换完成' if success else '转换失败', 100 if success else 0,
                    state='completed' if success else 'error',
                    error='' if success else 'LeRobot 保存失败，原始 MCAP 已保留', force=True)
            finally:
                if log is not None: log.close()

        threading.Thread(target=finish, name='lerobot-finalize', daemon=True).start()

    def close_writer(self):
        self.stop()
        if self._reusable and self._process:
            self._writer_control.put(None, timeout=1.)
            self._process.join(timeout=5.)
            if self._process.is_alive():
                raise TimeoutError('prepared MCAP writer did not exit')
            self._process = None

    def _start_lerobot_export(self) -> None:
        assert self.path is not None
        destination = self.directory / "lerobot" / self.path.stem
        self._lerobot_path = str(destination)
        self._export_state = "exporting"
        self._export_error = None
        log_path = self.path.with_suffix(".lerobot-export.log")
        from .export_progress import ExportProgress, progress_path
        ExportProgress(progress_path(destination)).update('等待转换', 0, force=True, reset=True)
        self._export_log = log_path.open("w", encoding="utf-8")
        fps, task = self.lerobot_fps, self.lerobot_task
        from .capture_formats import lerobot_snapshot
        snapshot = lerobot_snapshot(self._active_metadata)
        if snapshot:
            from humanoid_upload.capture_plan import validate_snapshot
            snapshot = validate_snapshot(snapshot, source_format='LEROBOT_V3')
            task = json.loads(self._active_metadata['platform_task'])['task']['name']
        command = [sys.executable, "-m", "middleware.core.recording.lerobot_export",
                   str(self.path), str(destination), "--fps", str(fps),
                   "--task", task, "--robot-type",
                   self._active_metadata.get("profile_id", "robot"), "--action-sources", json.dumps(self.action_sources)]
        if self.record_hands is not None:
            command.extend(["--record-hands", self.record_hands])
        try:
            # Export runs outside the ROS and video workers at lower priority.
            if sys.platform.startswith("linux"):
                command = ["nice", "-n", "10", *command]
            self._export_process = subprocess.Popen(
                command, cwd=Path(__file__).resolve().parents[3],
                stdout=self._export_log, stderr=subprocess.STDOUT,
                env=background_environment(),
            )
        except Exception as exc:
            self._export_log.close()
            self._export_log = None
            self._export_state, self._export_error = "error", str(exc)
            ExportProgress(progress_path(destination)).update('转换失败', 0, state='error', error=str(exc), force=True)

    def _poll_export(self) -> None:
        process = self._export_process
        if process is None:
            # A preserved source can be retried by the export CLI. Its progress
            # must replace the cached failure from the original managed worker.
            progress = self.export_progress()
            state = progress.get('state')
            if state == 'completed' and (Path(self._lerobot_path) / 'meta/info.json').is_file():
                self._export_state, self._export_error = 'completed', None
            elif state == 'exporting':
                self._export_state, self._export_error = 'exporting', None
            elif state == 'error':
                self._export_state, self._export_error = 'error', progress.get('error')
            return
        if process.poll() is None:
            return
        self._export_process = None
        if self._export_log is not None:
            log_path = Path(self._export_log.name)
            self._export_log.close()
            self._export_log = None
        else:
            log_path = self.path.with_suffix(".lerobot-export.log")
        if process.returncode == 0 and (Path(self._lerobot_path) / "meta" / "info.json").is_file():
            self._export_state = "completed"
            from .export_progress import ExportProgress, progress_path
            ExportProgress(progress_path(Path(self._lerobot_path))).update('转换完成', 100, state='completed', force=True)
        else:
            self._export_state = "error"
            detail = log_path.read_text(encoding="utf-8", errors="replace")[-2000:] if log_path.exists() else ""
            self._export_error = f"LeRobot 保存失败，原始 MCAP 已保留。{detail}"
            from .export_progress import ExportProgress, progress_path
            ExportProgress(progress_path(Path(self._lerobot_path))).update('转换失败', 0, state='error', error=self._export_error, force=True)

    def is_recording(self) -> bool:
        process = self._process
        return self._accepting_event.is_set() and (
            process is None or process.is_alive()
        )

    def records_topic(self, topic: str, msg_type: str) -> bool:
        """Whether the page-selected recording accepts this exact ROS channel."""
        return self._recording_topics is None or (topic, msg_type) in self._recording_topics

    def record(self, event: dict[str, Any]) -> bool:
        if not _matches_recording_topics(event, self._recording_topics):
            return False
        window = None
        if isinstance(event.get('_raw'), bytes) and event.get('topic') and event.get('msg_type'):
            window = self._capture_window
            if event.get('stamp_ns') is None and window.enabled():
                event = {**event, 'stamp_ns': time.time_ns()}
        return enqueue_record(self.ipc_resources(), event, capture_window=window)

    def record_publication(self, event: dict[str, Any]) -> bool:
        """Admit only the capture worker's already-reserved action messages.

        Normal ingress may be closed during stop, but finish cannot be signaled
        until the publication generation drains. Selection and byte/count queue
        bounds remain identical to ordinary recording.
        """
        if (event.get('topic') != '/action/joint_states'
                or event.get('msg_type') != 'sensor_msgs/msg/JointState'
                or not _matches_recording_topics(event, self._recording_topics)
                or self._process is None or not self._process.is_alive()):
            return False
        return enqueue_record(self.ipc_resources(), event, allow_closed=True,
                              finished=self._finish_event)

    def status(self) -> dict[str, Any]:
        capture_status = (self.publication_capture.status()
                          if self.publication_capture is not None else None)
        self._poll_export()
        while True:
            try:
                self._last_error = self._error_queue.get_nowait()
            except queue.Empty:
                break
        process = self._process
        with self._lock:
            active = self._accepting_event.is_set() and process is not None and process.is_alive()
            return {
                "recording": active,
                "path": str(self.path) if self.path else "",
                "active_file": self.path.name if self.path and active else "",
                "corrections": self.corrections.status() if self.corrections else None,
                "messages": _counter_get(self._messages),
                "accepted": _counter_get(self._accepted),
                "queued_bytes": _counter_get(self._queued_bytes),
                "queue_byte_budget": self._byte_budget,
                "ingress_diagnostics": dict(zip(
                    ('queue_capacity_rejections', 'byte_budget_rejections', 'closed_rejections',
                     'finished_rejections', 'peak_queued_bytes'), self._ingress_stats)),
                "dropped": _counter_get(self._dropped) + (capture_status or {}).get('dropped', 0),
                "writer_pid": process.pid if process is not None else None,
                "writer_priority": "low",
                "upload_handoff_errors": dict(self._artifacts.recovery_errors),
                "format": self.save_format,
                "export_state": self._export_state,
                "export_progress": self.export_progress(),
                "export_error": self._export_error,
                "lerobot_path": self._lerobot_path,
                "publication_capture": capture_status,
                "capture_window": self._capture_window.snapshot(),
                "capture_audit": self._capture_evidence.get('capture_audit'),
                "error": self._last_error or (capture_status or {}).get('error') or None,
            }

    def export_progress(self) -> dict:
        if not self._lerobot_path:
            return {}
        from .export_progress import read_progress, progress_path
        return read_progress(progress_path(Path(self._lerobot_path)))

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
        target = active or (max(candidates, key=lambda path: path.stat().st_mtime) if candidates else None)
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
        counts = {'mcap': 0, 'lerobot': 0, 'bundle': 0}
        counts['mcap'] = sum(1 for path in self.directory.iterdir()
                              if path.is_file() and not path.name.startswith('.')
                              and path.suffix in {'.mcap', '.jsonl'})
        for key, folder, marker in (
            ('lerobot', self.directory / 'lerobot', Path('meta/info.json')),
            ('bundle', self.directory / 'bundles', Path('session.json')),
        ):
            if folder.is_dir() and not folder.is_symlink():
                counts[key] = sum(1 for path in folder.iterdir()
                                  if path.is_dir() and not path.is_symlink()
                                  and not path.name.startswith('.') and (path / marker).is_file())
        progress_dir = self.directory / 'lerobot'
        if progress_dir.is_dir() and not progress_dir.is_symlink():
            from .export_progress import read_progress
            ready = {path.name for path in progress_dir.iterdir()
                     if path.is_dir() and (path / 'meta/info.json').is_file()}
            counts['lerobot'] += sum(1 for path in progress_dir.glob('.*.progress.json')
                                     if path.name[1:-len('.progress.json')] not in ready
                                     and read_progress(path).get('state') in {'exporting', 'error'})
        return counts

    def list_recordings(self, format_filter: str = 'all', identifier: str = '', compact: bool = False) -> list[dict[str, Any]]:
        self._poll_export()
        self.directory.mkdir(parents=True, exist_ok=True)
        if format_filter not in {'all', 'mcap', 'lerobot', 'bundle'}:
            raise ValueError('invalid recording format filter')
        files = []
        compact_index_queue: list[Path] = []
        active_path = (
            self.path.resolve()
            if (self.path and self.is_recording())
            else None
        )

        from .dataset_metadata import apply_dataset_metadata
        for p in self.directory.iterdir() if format_filter in {'all', 'mcap'} else ():
            if not p.is_file() or p.name.startswith("."):
                continue
            if not (p.suffix in {".mcap", ".jsonl"}):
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

            cache_key = 'file:' + str(p.resolve())
            cached = self._inspection_cache.get(cache_key)
            persistent_cache = self._inspection_cache_path(p)
            if compact and not cached and persistent_cache.is_file():
                self._load_persistent_inspection(
                    cache_key, (stat.st_size, stat.st_mtime_ns), persistent_cache
                )
                cached = self._inspection_cache.get(cache_key)
            inspection_pending = bool(
                compact and p.suffix == ".mcap" and not is_cur
                and not (cached and cached[0] == (stat.st_size, stat.st_mtime_ns))
            )
            if inspection_pending:
                compact_index_queue.append(p)
            meta = (cached[1] if compact and cached and cached[0] == (stat.st_size, stat.st_mtime_ns)
                    else self._cached_inspection(cache_key, (stat.st_size, stat.st_mtime_ns),
                                                 lambda: _inspect_mcap_file(p),
                                                 persistent_cache)) \
                if (p.suffix == ".mcap" and not is_cur and (not compact or cached)) else {
                "duration_sec": 0.0,
                "duration_human": "正在写入…" if is_cur else "--",
                "message_count": _counter_get(self._messages) if is_cur else 0,
                "topic_count": 0,
                "channels": [],
                "avg_rate_hz": 0.0,
                **_metadata_fields(self._active_metadata if is_cur else {}),
            }
            mark = self._read_mark(p)

            files.append(apply_dataset_metadata({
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
                "details_available": p.suffix == '.mcap' and not is_cur,
                "inspection_pending": inspection_pending,
                "marked": bool(mark.get("marked", False)),
                "marked_at": str(mark.get("marked_at", "")),
                "mark_source": str(mark.get("mark_source", "")),
                **read_dagger_info(p),
            }, p))
        from .recording_datasets import inspect_dataset
        datasets_dir = self.directory / "lerobot"
        if format_filter in {'all', 'lerobot'} and datasets_dir.is_dir() and not datasets_dir.is_symlink():
            for dataset in datasets_dir.iterdir():
                if dataset.is_dir() and not dataset.is_symlink() and not dataset.name.startswith("."):
                    if identifier and identifier != 'lerobot:' + dataset.name:
                        continue
                    try:
                        marker = dataset / 'meta/info.json'
                        stat = marker.stat()
                        entry = dict(self._cached_inspection(
                            'lerobot:' + str(dataset.resolve()), (stat.st_size, stat.st_mtime_ns),
                            lambda dataset=dataset: inspect_dataset(dataset),
                        ))
                        files.append(apply_dataset_metadata(entry, dataset))
                    except (OSError, ValueError, KeyError, TypeError):
                        continue  # Incomplete/invalid exports are not ready datasets.
            from .recording_datasets import pending_datasets
            pending = pending_datasets(datasets_dir, {item.get('id') for item in files})
            files.extend(item for item in pending if not identifier or item.get('id') == identifier)
        from .recording_datasets import inspect_bundle
        bundles_dir = self.directory / "bundles"
        if format_filter in {'all', 'bundle'} and bundles_dir.is_dir() and not bundles_dir.is_symlink():
            for bundle in bundles_dir.iterdir():
                if bundle.is_dir() and not bundle.is_symlink() and not bundle.name.startswith('.'):
                    if identifier and identifier != 'bundle:' + bundle.name:
                        continue
                    try:
                        marker = bundle / 'session.json'
                        stat = marker.stat()
                        tk = bundle / 'takeovers.json'
                        tk_key = (tk.stat().st_size, tk.stat().st_mtime_ns) if tk.is_file() else (0, 0)
                        entry = dict(self._cached_inspection(
                            'bundle:' + str(bundle.resolve()), (stat.st_size, stat.st_mtime_ns, tk_key),
                            lambda bundle=bundle: inspect_bundle(bundle),
                        ))
                        files.append(apply_dataset_metadata(entry, bundle))
                    except (OSError, ValueError, KeyError, TypeError):
                        continue
        if compact_index_queue:
            self._schedule_compact_index(compact_index_queue)
        files.sort(key=lambda x: x["timestamp"], reverse=True)
        return self._artifacts.annotate(files)

    def shutdown(self):
        if self.corrections: self.stop_corrections()
        try:
            result = self.stop()
            if self.publication_capture is not None:
                self.publication_capture.close()
            return result
        finally:
            if self._inspection_process is not None:
                self._inspection_process.terminate()
                self._inspection_process.join(timeout=2)
                self._inspection_process = None
            self._artifacts.shutdown()
            if self.takeovers and not self._reusable:
                self.takeovers.shutdown()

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
            validated_name, candidate_id = validate_new_filename(identifier, target, cleaned["filename"])
            if validated_name != target.name:
                if self._artifacts.is_rename_blocked(target):
                    raise RecordingConflictError("该数据集已生成上传记录或正在整理，不能重命名文件名；仍可修改任务、标签和备注")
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
                atomic_json(mark_file, {
                    "recording": False,
                    "filename": current_target.name,
                    "path": str(current_target.resolve()),
                    "marked": True,
                    "marked_at": existing_mark.get("marked_at") or datetime.now().astimezone().isoformat(timespec="seconds"),
                    "mark_source": existing_mark.get("mark_source") or "ui",
                })
            else:
                mark_file.unlink(missing_ok=True)

        fmt = "lerobot" if new_identifier.startswith("lerobot:") else "bundle" if new_identifier.startswith("bundle:") else "mcap"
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
        target = resolve_dataset(self.directory, filename)
        if self.is_recording() and self.path and target == self.path.resolve():
            raise ValueError("cannot delete actively recording file")
        if self._export_state == "exporting" and (
            target == Path(self._lerobot_path).resolve() or
            (self.path and target == self.path.resolve())
        ):
            raise ValueError("cannot delete source or dataset while exporting")
        with self._artifacts.deleting(target):
            self._delete_recording(filename, target)

    def _delete_recording(self, filename: str, target: Path) -> None:
        from .dataset_metadata import remove_dataset_metadata
        if filename.startswith(("lerobot:", "bundle:")):
            from .export_progress import read_progress, progress_path
            if read_progress(progress_path(target)).get('state') == 'exporting':
                raise ValueError("cannot delete dataset while exporting")
            from .recording_datasets import dataset_files
            dataset_files(target)  # Refuse symlink-containing trees.
            import shutil
            shutil.rmtree(target)
            remove_dataset_metadata(target)
            return
        active_path = (
            self.path.resolve()
            if (self.path and self.is_recording())
            else None
        )
        if active_path is not None and target == active_path:
            raise ValueError(f"cannot delete actively recording file: {filename}")
        target.unlink()
        if target.suffix == '.mcap':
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
