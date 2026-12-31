from __future__ import annotations

import json
import multiprocessing as mp
import os
from pathlib import Path
import queue
import select
import sys
import time
from typing import Any

from mcap.well_known import MessageEncoding, SchemaEncoding
from mcap.writer import CompressionType, Writer as McapWriter

from ..robot.robot_api import GRIP_TARGETS, SERVO_J_HAND_STATE
from .background_process import background_environment
from .capture_window import (
    AUDIT_METADATA,
    WINDOW_METADATA,
    CaptureAudit,
    JointSourceIntervals,
    sample_time,
)
from .mcap_schema_inspect import (
    PUBLISHED_WIRE_METADATA,
    RECORDING_METADATA_NAME,
    _get_msg_def,
    _ordinary_capture,
)
from tools.runtime.cpu_topology import (
    is_auto_exported_topology_var as _is_auto_exported_topology_var,
    load_cpu_topology as _load_cpu_topology,
    parse_cpu_list as _parse_cpu_list,
)
from .recording_cdr import write_string
from .x1_recording import ordinary_x1_capture


def _resolve_recording_cpu_affinity(
    allowed: set[int] | None = None,
    *,
    cpu_count: int | None = None,
    isolated_text: str | None = None,
    control_cpu_env: str | None = None,
    recording_cpus_env: str | None = None,
) -> set[int] | None:
    """Pick non-control CPUs for recording workers when >= 4 cores are available."""
    explicit_allowed = allowed is not None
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

    assignable = set(allowed)
    if not explicit_allowed:
        try:
            from tools.runtime.process_policy import _detect_cgroup_cpuset, _detect_online_cpus

            on = _detect_online_cpus()
            cg = _detect_cgroup_cpuset()
            eff = (on & cg) if (on and cg) else (on or cg)
            if eff:
                assignable = eff
        except Exception:
            assignable = set(allowed)

    total_cpus = cpu_count if cpu_count is not None else (os.cpu_count() or len(assignable))
    topo = None
    try:
        topo = _load_cpu_topology(prefer_mode_specific=True)
    except Exception:
        topo = None
    topology_active_env = os.environ.get("HC_TOPOLOGY_ACTIVE", "").strip()
    if topology_active_env == "1":
        topology_active = True
    elif topology_active_env == "0":
        topology_active = False
    else:
        min_cores = max(1, int(topo.min_cores)) if topo is not None else 12
        host_avail = len(allowed) if explicit_allowed else len(assignable)
        topology_active = total_cpus >= min_cores and host_avail >= min_cores

    raw_rec_choice = (
        os.environ.get("HC_RECORDING_CPUS", "auto")
        if recording_cpus_env is None
        else recording_cpus_env
    )
    rec_choice = raw_rec_choice.strip().lower()
    if (
        recording_cpus_env is None
        and not topology_active
        and _is_auto_exported_topology_var("HC_RECORDING_CPUS", raw_rec_choice)
    ):
        rec_choice = "auto"
    if rec_choice in {"off", "none", "false", ""}:
        return None
    if rec_choice != "auto":
        try:
            requested = _parse_cpu_list(rec_choice)
        except ValueError:
            return None
        pool = allowed if explicit_allowed else assignable
        candidate = pool & requested
        return candidate if candidate and candidate != allowed else None

    if total_cpus < 4 or len(allowed) < 4:
        return None

    if isolated_text is None:
        try:
            with open("/sys/devices/system/cpu/isolated", encoding="utf-8") as f:
                isolated_text = f.read()
        except OSError:
            isolated_text = ""
    try:
        isolated_cpus = _parse_cpu_list(isolated_text)
    except ValueError:
        isolated_cpus = set()

    if topology_active and topo is not None:
        pool = allowed if explicit_allowed else assignable
        if topo.recording_cpus:
            topo_cand = (pool & set(topo.recording_cpus)) - isolated_cpus
            if control_cpu_env is not None:
                ctrl_override = control_cpu_env.strip().lower()
                if ctrl_override not in {"auto", "off", "none", "false", ""}:
                    try:
                        topo_cand.discard(int(ctrl_override))
                    except ValueError:
                        pass
            if topo_cand:
                return topo_cand if topo_cand != allowed else None
        elif recording_cpus_env is None:
            # cpu_topology.local.env explicitly disabled HC_RECORDING_CPUS (e.g. "off").
            return None

    control_cpus = set(isolated_cpus)
    if topology_active and topo is not None:
        control_cpus.update(topo.rt_exclusive_cpus)
        for rt_cpu in (topo.marvin_rt_cpu, topo.v23_cpu, topo.control_cpu):
            if rt_cpu is not None:
                control_cpus.add(rt_cpu)
    raw_ctrl_choice = (
        os.environ.get("HC_CONTROL_CPU", "auto")
        if control_cpu_env is None
        else control_cpu_env
    )
    ctrl_choice = raw_ctrl_choice.strip().lower()
    if (
        control_cpu_env is None
        and not topology_active
        and _is_auto_exported_topology_var("HC_CONTROL_CPU", raw_ctrl_choice)
    ):
        ctrl_choice = "auto"
    if ctrl_choice == "auto":
        if isolated_cpus:
            control_cpus.add(3 if 3 in isolated_cpus else max(isolated_cpus))
        elif not (topology_active and topo is not None and control_cpus):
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


def _resolve_mcap_compression() -> CompressionType:
    """Select MCAP chunk compression.

    Default to NONE because live camera topics are already JPEG/PNG compressed;
    re-compressing 15-20 MB/s of JPEG+PNG with ZSTD burns ~50% extra CPU on arm64
    for ~0.1% size savings and starves the writer queue during multi-episode runs.
    """
    raw = os.environ.get("HC_MCAP_COMPRESSION", "none").strip().lower()
    if raw == "zstd":
        return CompressionType.ZSTD
    if raw == "lz4":
        return CompressionType.LZ4
    return CompressionType.NONE


def _apply_recording_cpu_affinity() -> set[int] | None:
    """Enter `hc-media.slice` (via `recording_writer` role) in systemd cgroup v2; never call user-space sched_setaffinity."""
    try:
        from tools.runtime.process_policy import apply_process_role

        apply_process_role("recording_writer", apply_nice=False, apply_slice=True)
    except Exception:
        pass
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
    try:
        from tools.runtime.process_policy import resolve_role_policy

        policy = resolve_role_policy("recording_writer")
        if policy.nice is not None:
            return max(0, min(19, int(policy.nice)))
    except Exception:
        pass
    return 0


def _lower_recording_priority(nice_delta: int | None = None) -> None:
    """Best-effort process priority reduction and CPU isolation for recording workers."""
    try:
        if os.name == "posix":
            target_nice = _resolve_recording_nice(nice_delta)
            cur_nice = os.nice(0)
            if isinstance(cur_nice, int) and not isinstance(cur_nice, bool):
                if cur_nice < target_nice:
                    os.nice(target_nice - cur_nice)
            else:
                os.nice(target_nice)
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
        tr_mod = sys.modules.get("middleware.core.recording.topic_recorder")
        apply_fn = getattr(tr_mod, "_apply_recording_cpu_affinity", _apply_recording_cpu_affinity)
        apply_fn()
    except Exception:
        pass


class _PendingBytes:
    """Producers reserve under ingress_lock. Only the writer retires bytes.

    The writer must never own a producer lock, even briefly: a killed process
    cannot release a multiprocessing lock. These aligned 64-bit counters each
    have one writer at a time on our x86_64 and arm64 targets. A stale retired
    count can only make admission more conservative.
    """
    def __init__(self, ctx):
        self.reserved = ctx.RawValue("Q", 0)
        self.retired = ctx.RawValue("Q", 0)

    @property
    def value(self):
        retired = self.retired.value
        return self.reserved.value - retired

    @value.setter
    def value(self, value):
        # Only reset between generations, with ingress closed and writer idle.
        self.retired.value = 0
        self.reserved.value = value


def _counter_get(counter: Any) -> int:
    return int(counter.value)


def _counter_set(counter: Any, value: int) -> None:
    counter.value = int(value)


def _counter_add(counter: Any, value: int = 1) -> None:
    if isinstance(counter, _PendingBytes):
        counter.reserved.value += int(value)
        return
    with counter.get_lock():
        counter.get_obj().value += int(value)


def _writer_ipc_failed(resources) -> bool:
    # Older callers supply only the original queue/counter tuple.
    return bool(resources and len(resources) > 9 and resources[9].value)


def _cancel_failed_feeders(resources) -> None:
    """Only the producer can cancel its exit-time wait for an abandoned pipe."""
    if _writer_ipc_failed(resources):
        for channel in (resources[0], resources[8]):
            if channel is not None:
                channel.cancel_join_thread()


def enqueue_record(resources, event, *, allow_closed=False, finished=None, capture_window=None):
    """Bound both message count and payload bytes under the ingress barrier."""
    if _writer_ipc_failed(resources):
        return False
    target, accepting, dropped, lock, accepted, queued_bytes, budget = resources[:7]
    stats = resources[7] if len(resources) > 7 else None
    bulk_target = resources[8] if len(resources) > 8 else None
    raw = event.get("_raw")
    size = (
        len(raw) + 1024
        if isinstance(raw, bytes)
        else len(json.dumps(event, ensure_ascii=False).encode()) + 1024
    )
    dest = bulk_target if (bulk_target is not None and size > 16384) else target
    with lock:
        if not accepting.is_set() and not allow_closed:
            if stats is not None:
                stats[2] += 1
            return False
        if allow_closed and (finished is None or finished.is_set()):
            if stats is not None:
                stats[3] += 1
            return False
        if capture_window is not None and capture_window.enabled() and not capture_window.allows(event)[0]:
            return False
        next_bytes = _counter_get(queued_bytes) + size
        effective_budget = (
            budget - 32 * 1024**2
            if (bulk_target is not None and size > 16384 and budget >= 96 * 1024**2)
            else budget
        )
        if next_bytes > effective_budget:
            _counter_add(dropped)
            if stats is not None:
                stats[1] += 1
            return False
        payload = {**event, "_queue_bytes": size}
        _counter_add(queued_bytes, size)
        if stats is not None:
            stats[4] = max(stats[4], next_bytes)
        _counter_add(accepted)
    try:
        dest.put_nowait(payload)
        return True
    except queue.Full:
        with lock:
            _counter_add(queued_bytes, -size)
            _counter_add(accepted, -1)
            _counter_add(dropped)
            if stats is not None:
                stats[0] += 1
        return False


def enqueue_records_batch(resources, events, *, capture_window=None) -> int:
    """Admit and enqueue a batch of events under a single ingress lock acquisition."""
    if not events or _writer_ipc_failed(resources):
        return 0
    if len(events) == 1:
        return 1 if enqueue_record(resources, events[0], capture_window=capture_window) else 0
    target, accepting, dropped, lock, accepted, queued_bytes, budget = resources[:7]
    stats = resources[7] if len(resources) > 7 else None
    bulk_target = resources[8] if len(resources) > 8 else None
    prepared: list[tuple[dict[str, Any], int, int]] = []
    check_window = capture_window is not None
    for event in events:
        raw = event.get("_raw")
        size = (
            len(raw) + 1024
            if isinstance(raw, bytes)
            else len(json.dumps(event, ensure_ascii=False).encode()) + 1024
        )
        stamp = sample_time(event)[0] if check_window else 0
        prepared.append((event, size, stamp))

    small_payloads: list[dict[str, Any]] = []
    bulk_payloads: list[dict[str, Any]] = []
    small_bytes = 0
    bulk_bytes = 0
    budget_drops = 0

    with lock:
        if not accepting.is_set():
            if stats is not None:
                stats[2] += len(events)
            return 0
        if check_window:
            win_enabled, win_start, win_end, _closed, win_preroll = capture_window.window_bounds()
        else:
            win_enabled = False
            win_start = win_end = win_preroll = 0
        cur_bytes = _counter_get(queued_bytes)
        for event, size, stamp in prepared:
            if win_enabled and not bool(
                win_start and stamp >= win_start - win_preroll and (not win_end or stamp <= win_end)
            ):
                continue
            is_bulk = bulk_target is not None and size > 16384
            effective_budget = (
                budget - 32 * 1024**2
                if (is_bulk and budget >= 96 * 1024**2)
                else budget
            )
            if cur_bytes + size > effective_budget:
                budget_drops += 1
                continue
            cur_bytes += size
            payload = {**event, "_queue_bytes": size}
            if is_bulk:
                bulk_payloads.append(payload)
                bulk_bytes += size
            else:
                small_payloads.append(payload)
                small_bytes += size
        if budget_drops:
            _counter_add(dropped, budget_drops)
            if stats is not None:
                stats[1] += budget_drops
        admitted_n = len(small_payloads) + len(bulk_payloads)
        if admitted_n:
            _counter_add(queued_bytes, small_bytes + bulk_bytes)
            if stats is not None:
                stats[4] = max(stats[4], cur_bytes)
            _counter_add(accepted, admitted_n)

    enqueued_total = admitted_n
    for payloads, total_bytes, dest_q in (
        (small_payloads, small_bytes, target),
        (bulk_payloads, bulk_bytes, bulk_target),
    ):
        if not payloads or dest_q is None:
            continue
        item = (
            payloads[0]
            if len(payloads) == 1
            else {"_batch": payloads, "_queue_bytes": total_bytes}
        )
        try:
            dest_q.put_nowait(item)
        except queue.Full:
            count = len(payloads)
            with lock:
                _counter_add(queued_bytes, -total_bytes)
                _counter_add(accepted, -count)
                _counter_add(dropped, count)
                if stats is not None:
                    stats[0] += count
            enqueued_total -= count
    return enqueued_total


def _matches_recording_topics(event, topics):
    """Page-configured recordings accept only their selected ROS messages."""
    return topics is None or (
        isinstance(event.get("_raw"), bytes)
        and (event.get("topic"), event.get("msg_type")) in topics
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


def _resolve_parent_guard(expected_ppid: int | None = None) -> tuple[int, Any]:
    parent = mp.parent_process()
    if expected_ppid is not None:
        return int(expected_ppid), parent
    if parent is not None and parent.pid is not None:
        return int(parent.pid), parent
    return os.getppid(), None


def _parent_exited(expected_ppid: int, parent_proc: Any) -> bool:
    if parent_proc is not None:
        try:
            if not parent_proc.is_alive():
                return True
        except Exception:
            pass
    return os.getppid() != expected_ppid


def _tune_bulk_pipe(bulk_queue: Any) -> None:
    """Reduce feeder/writer wakeups for camera frames larger than a default Linux pipe."""
    if bulk_queue is None:
        return
    try:
        from fcntl import F_GETPIPE_SZ, F_SETPIPE_SZ, fcntl

        fd = bulk_queue._reader.fileno()
        target = 1024 * 1024
        if fcntl(fd, F_GETPIPE_SZ) < target:
            # The pipe is shared with producers. Ingress byte/count limits still
            # cover each admitted frame until the writer processes its batch.
            fcntl(fd, F_SETPIPE_SZ, target)
    except (ImportError, AttributeError, OSError, TypeError, ValueError):
        # Unsupported queue/platform or kernel quota. Keep the original pipe.
        pass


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
    expected_ppid: int | None = None,
    sealing=None,
    prepared_schemas: dict[str, bytes] | None = None,
    seal_times=None,
    writer_progress=None,
    writer_generation: int = 0,
) -> bool:
    """Write MCAP in a process isolated from WebRTC and the dashboard."""
    if prepared_schemas is None:  # Standby already set the environment and process policy.
        os.environ.update(background_environment())
        _lower_recording_priority()
    _tune_bulk_pipe(bulk_queue)
    record_only_topics = set()
    arm_samples = wire_copies = 0
    x1_capture = ordinary_x1_capture(metadata)
    from .recording_action_labels import ACTION_TOPIC, PUBLISHED_TOPIC, ActionLabelBuffer

    label_buffer = (
        ActionLabelBuffer(
            action_label_policy,
            delay_ns=150_000_000,
            skew_wait_ns=500_000_000,
            max_events=4096,
        )
        if x1_capture and action_label_policy
        else None
    )
    from .x1l_recording_action import X1lRecordingActionBuffer, ordinary_x1l_capture

    x1l_action_buffer = (
        X1lRecordingActionBuffer(synthesize_silent_holds=False)
        if label_buffer is None and ordinary_x1l_capture(metadata, recording_topics)
        else None
    )
    schemas: dict[str, int] = {}
    channels: dict[tuple[str, str], int] = {}
    if capture_window is not None:
        capture_window = capture_window.writer_view()
    capture_audit = (
        CaptureAudit(capture_window=capture_window)
        if capture_window is not None and capture_window.enabled()
        else None
    )
    if capture_audit is not None and label_buffer is not None:
        capture_audit.action["topic"] = PUBLISHED_TOPIC
    interval_topics = set()
    ordinary = _ordinary_capture(metadata)
    has_logical_grips = (GRIP_TARGETS, "sensor_msgs/msg/JointState") in (recording_topics or ())
    if ordinary:
        for selected, stored in (
            ("/observation/joint_states", "/observation/joint_states"),
            (ACTION_TOPIC, PUBLISHED_TOPIC if label_buffer else ACTION_TOPIC),
        ):
            if recording_topics is None or (selected, "sensor_msgs/msg/JointState") in recording_topics:
                interval_topics.add(stored)
    intervals = {topic: JointSourceIntervals() for topic in interval_topics}
    try:
        with Path(path).open("wb") as stream:
            writer = McapWriter(stream, compression=_resolve_mcap_compression())
            writer.start(profile="ros2")
            if metadata:
                writer.add_metadata(RECORDING_METADATA_NAME, metadata)
            # Keep silent required channels visible to QC. In an ordinary capture
            # with logical grippers, physical readback is optional and write_event
            # registers each readback channel when it receives its first sample.
            for topic, msg_type in recording_topics or ():
                if (
                    ordinary
                    and has_logical_grips
                    and msg_type == "sensor_msgs/msg/JointState"
                    and topic in ("/observation/hands/joint_states", SERVO_J_HAND_STATE)
                ):
                    continue
                if msg_type not in schemas:
                    schemas[msg_type] = writer.register_schema(
                        name=msg_type, encoding=SchemaEncoding.ROS2,
                        data=(prepared_schemas or {}).get(msg_type) or _get_msg_def(msg_type),
                    )
                channels[(topic, msg_type)] = writer.register_channel(
                    topic=topic, message_encoding=MessageEncoding.CDR, schema_id=schemas[msg_type]
                )

            def write_event(event, *, allow_nan=True):
                nonlocal arm_samples, wire_copies
                topic = str(event.get("topic") or "/events")
                msg_type = str(event.get("msg_type") or "std_msgs/msg/String")
                raw_data = event.get("_raw")
                stamp_ns = int(event.get("stamp_ns") or time.time_ns())
                if (
                    capture_audit is not None
                    and isinstance(raw_data, bytes)
                    and (label_buffer is None or topic != ACTION_TOPIC)
                ):
                    capture_audit.observe(
                        {**event, "topic": ACTION_TOPIC}
                        if label_buffer is not None and topic == PUBLISHED_TOPIC
                        else event
                    )

                if not isinstance(raw_data, bytes):
                    payload = event.get("payload")
                    if payload is None:
                        payload = {k: v for k, v in event.items() if not k.startswith("_")}
                    raw_data = write_string(
                        json.dumps(
                            payload,
                            ensure_ascii=False,
                            separators=(",", ":"),
                            allow_nan=allow_nan,
                        )
                    )
                    msg_type = "std_msgs/msg/String"
                    # Diagnostic events stay visible in standard ROS tools but
                    # must never be replayed into a live control graph.
                    if topic not in record_only_topics:
                        writer.add_metadata("hc_teleop.record_only", {"topic": topic})
                        record_only_topics.add(topic)
                if (
                    (not x1_capture and event.get("record_only") or label_buffer is not None and topic == ACTION_TOPIC)
                    and topic not in record_only_topics
                ):
                    writer.add_metadata("hc_teleop.record_only", {"topic": topic})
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
                    if msg_type == "sensor_msgs/msg/JointState" and event.get("_driver_wire_copy") is True:
                        wire_copies += 1
                if topic in intervals and msg_type == "sensor_msgs/msg/JointState":
                    intervals[topic].observe(raw_data, stamp_ns)
                provenance = event.get("_provenance")
                if provenance and not x1_capture and recording_topics is None:
                    write_event(
                        dict(
                            topic="/events/recording/sample_provenance",
                            stamp_ns=stamp_ns,
                            payload=provenance,
                        ),
                        allow_nan=False,
                    )

            # Do not report a recording as active until the destination file
            # has actually been opened and the MCAP header has been written.
            if writer_progress is not None:
                writer_progress[0] = writer_generation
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
                if label_buffer is not None and ev.get("topic") in label_buffer.TOPICS:
                    label_buffer.offer(ev)
                elif (
                    x1l_action_buffer is not None
                    and ev.get("topic") in x1l_action_buffer.TOPICS
                    and ev.get("msg_type") == "sensor_msgs/msg/JointState"
                    and isinstance(ev.get("_raw"), bytes)
                ):
                    x1l_action_buffer.offer(ev)
                else:
                    write_event(ev)

            poller = None
            poll_fds = set()
            if bulk_queue is not None and hasattr(select, "poll"):
                candidate_poller = select.poll()
                for q in (event_queue, bulk_queue):
                    reader = getattr(q, "_reader", None)
                    fd = reader.fileno() if reader is not None and hasattr(reader, "fileno") else None
                    if isinstance(fd, int):
                        candidate_poller.register(fd, select.POLLIN)
                        poll_fds.add(fd)
                if poll_fds:
                    poller = candidate_poller
            def _append_dequeued(dst: list[dict[str, Any]], item: Any) -> None:
                if isinstance(item, dict) and isinstance(item.get("_batch"), list):
                    dst.extend(item["_batch"])
                else:
                    dst.append(item)

            guard_ppid, guard_parent = _resolve_parent_guard(expected_ppid)
            last_parent_check: float | None = None
            drain_progress = None
            try:
                while True:
                    now_mono = time.monotonic()
                    if finish_event.is_set():
                        # Finish fences new reservations. A producer can still
                        # roll back a full queue, so re-read accepted each poll.
                        written, admitted = messages.get_obj().value, accepted.get_obj().value
                        if written >= admitted:
                            break
                        # A producer can exit with admitted records still in its feeder.
                        if drain_progress is None or written != drain_progress[0]:
                            drain_progress = (written, now_mono)
                        elif now_mono - drain_progress[1] >= 5.0:
                            raise TimeoutError(f"MCAP drain stalled: {written}/{admitted} records")
                    if last_parent_check is None or (now_mono - last_parent_check) >= 0.25:
                        last_parent_check = now_mono
                        if _parent_exited(guard_ppid, guard_parent):
                            break
                    batch = []
                    while len(batch) < 256:
                        try:
                            _append_dequeued(batch, event_queue.get_nowait())
                        except queue.Empty:
                            break
                    if bulk_queue is not None:
                        bulk_cap = 64
                        for _ in range(bulk_cap):
                            try:
                                _append_dequeued(batch, bulk_queue.get_nowait())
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
                        if _parent_exited(guard_ppid, guard_parent):
                            break
                        if bulk_queue is None:
                            try:
                                _append_dequeued(batch, event_queue.get(timeout=0.1))
                            except queue.Empty:
                                continue
                            while len(batch) < 64:
                                try:
                                    _append_dequeued(batch, event_queue.get_nowait())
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
                                time.sleep(0.005)
                            continue
                    batch_bytes = 0
                    for event in batch:
                        if aligner is not None and not aligner.released:
                            if _matches_recording_topics(event, recording_topics):
                                for aligned in aligner.offer(event):
                                    emit_event(aligned)
                        else:
                            emit_event(event)
                        batch_bytes += int(event.get("_queue_bytes", 0))
                    if label_buffer is not None:
                        for output in label_buffer.ready(time.time_ns()):
                            write_event(output)
                    if x1l_action_buffer is not None:
                        for output in x1l_action_buffer.ready(time.time_ns()):
                            write_event(output)
                    if isinstance(queued_bytes, _PendingBytes):
                        queued_bytes.retired.value += batch_bytes
                        messages.get_obj().value += len(batch)
                    else:  # Legacy direct callers share one byte counter.
                        with ingress_lock:
                            _counter_add(messages, len(batch))
                            _counter_add(queued_bytes, -batch_bytes)
            finally:
                # Message counts cannot advance during index, footer and stream flush.
                if sealing is not None:
                    sealing.value = True
                if seal_times is not None:
                    seal_times[0] = time.monotonic()
                if aligner is not None:
                    if not aligner.released:
                        for aligned in aligner.flush_timeout():
                            emit_event(aligned)
                    writer.add_metadata(
                        "hc_teleop.startup_alignment",
                        {"json": json.dumps(aligner.summary, ensure_ascii=False, separators=(",", ":"))},
                    )
                if label_buffer is not None:
                    for output in label_buffer.ready(time.time_ns(), final=True):
                        write_event(output)
                    writer.add_metadata(
                        "hc_teleop.action_labels",
                        {"json": json.dumps(label_buffer.summary(), separators=(",", ":"))},
                    )
                if x1l_action_buffer is not None:
                    for output in x1l_action_buffer.ready(time.time_ns(), final=True):
                        write_event(output)
                    writer.add_metadata(
                        "hc_teleop.x1l_action_completion",
                        {"json": json.dumps(x1l_action_buffer.summary(), separators=(",", ":"))},
                    )
                if arm_samples and wire_copies == arm_samples:
                    writer.add_metadata(
                        PUBLISHED_WIRE_METADATA,
                        {
                            "topic": ACTION_TOPIC,
                            "source": "driver_publish_cdr",
                            "message_count": str(wire_copies),
                        },
                    )
                window = capture_window.snapshot() if capture_window is not None else {}
                if window:
                    if label_buffer is not None:
                        window.update(
                            action_at_publication="false",
                            real_publication_topic=PUBLISHED_TOPIC,
                            real_action_at_publication="true",
                            sample_clock="action: recorded label; see per-frame action_provenance; real publication: "
                            + PUBLISHED_TOPIC,
                        )
                    writer.add_metadata(
                        WINDOW_METADATA,
                        {
                            key: json.dumps(value) if isinstance(value, (list, dict)) else str(value)
                            for key, value in window.items()
                        },
                    )
                joint_intervals = {
                    topic: tracker.snapshot()
                    for topic, tracker in intervals.items()
                    if recording_topics is not None or tracker.valid or tracker.invalid
                }
                if window or joint_intervals:
                    audit = capture_audit.snapshot() if window else dict(schema_version="hc-capture-audit/v1")
                    if joint_intervals:
                        audit["joint_source_intervals"] = joint_intervals
                    writer.add_metadata(
                        AUDIT_METADATA,
                        {"json": json.dumps(audit, separators=(",", ":"))},
                    )
                writer.finish()
        # A clean exit is not enough. The footer and the file close must
        # both have succeeded for this exact request before it can be reused.
        if writer_progress is not None:
            writer_progress[1] = writer_generation
        if seal_times is not None:
            seal_times[1] = time.monotonic()
        return True
    except Exception as exc:
        try:
            # Fit a single Linux PIPE_BUF write even with four-byte UTF-8.
            # A partial error frame left by SIGKILL can block get_nowait().
            error_queue.put_nowait(f"{type(exc).__name__}: {exc}"[:768])
        except queue.Full:
            pass
        ready_event.set()
        return False


def _reusable_writer_process(
    control,
    event_queue,
    messages,
    errors,
    ready,
    finish,
    accepted,
    queued_bytes,
    ingress_lock,
    finished,
    capture_window=None,
    parent_poll_timeout: float = 0.5,
    sealing=None,
    writer_progress=None,
):
    """Prepared correction slots reuse a warm writer process between files."""
    guard_ppid, guard_parent = _resolve_parent_guard()
    while True:
        try:
            request = control.get(timeout=parent_poll_timeout)
        except queue.Empty:
            if _parent_exited(guard_ppid, guard_parent):
                return
            continue
        except (EOFError, OSError):
            return
        if request is None:
            return
        if _parent_exited(guard_ppid, guard_parent):
            return
        path, metadata, recording_topics, generation = request
        if not _mcap_writer_process(
            path,
            event_queue,
            messages,
            errors,
            ready,
            metadata,
            finish,
            accepted,
            queued_bytes,
            ingress_lock,
            recording_topics,
            capture_window,
            expected_ppid=guard_ppid,
            sealing=sealing,
            writer_progress=writer_progress,
            writer_generation=generation,
        ):
            return
        finished.set()
        if _parent_exited(guard_ppid, guard_parent):
            return
