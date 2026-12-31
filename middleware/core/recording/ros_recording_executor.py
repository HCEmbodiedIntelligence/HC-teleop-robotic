from __future__ import annotations

import logging
import math
import multiprocessing as mp
from multiprocessing.connection import wait as wait_connections
import os
import queue
import struct
import threading
import time
import traceback
from collections import deque
from pathlib import Path
from typing import Any

from .recording_ingress import (
    _STATE_PREROLL_TOPICS,
    RateGate,
    StatePreroll,
    admit_event,
    idle_monitoring_subscriptions,
    recording_inputs,
    recording_reader_groups,
    recording_subscriptions,
)
from .reader_affinity import apply_dataset_affinity
from .mcap_writer_worker import _cancel_failed_feeders
from .topic_recorder import (
    TopicRecorder,
    _apply_recording_cpu_affinity,
    _lower_recording_priority,
)
from .capture_window import SensorPreroll, buffered_sensor
from ..config import isolated_control_process_enabled
from ..control.topic_health import evaluate_clock_offset


from ..control.control_worker import _offer_latest as _put_latest

_LOG = logging.getLogger(__name__)
_DEFAULT_PREPARE_READY_TIMEOUT_SEC = 15.0


def _resident_topics(config, items):
    """Opt-in for dedicated X1L readers. Retain capture QoS and direct DDS sources."""
    if (os.environ.get('HC_MCAP_PREWARM_READERS') != '1'
            or Path(config.get('legacy_control_profile') or '').name != 'x1l'):
        return set()
    eligible = {
        f'/{role}/{arm}_arm/pose': 'geometry_msgs/msg/PoseStamped'
        for role in ('action', 'observation') for arm in ('left', 'right')
    }
    for arm in ('left', 'right'):
        eligible[f'/observation/{arm}_arm/twist'] = 'geometry_msgs/msg/TwistStamped'
    for camera in ('head', 'left_wrist', 'right_wrist'):
        root = '/observation/cameras/' + camera
        eligible[root + '/camera_info'] = 'sensor_msgs/msg/CameraInfo'
        eligible[root + '/extrinsics'] = 'geometry_msgs/msg/TransformStamped'
    if config.get('record_action_at_publication'):
        # Health only. Published actions continue to use the publication fence.
        eligible['/action/joint_states'] = 'sensor_msgs/msg/JointState'
    return {i['topic'] for i in items if i.get('topic') in eligible
            and eligible[i['topic']] == i.get('type') and not i.get('public_servo')
            and recording_inputs(i['topic'], config) == (i['topic'],)}


_CDR_HEADER_TYPES = {
    "sensor_msgs/msg/JointState",
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "sensor_msgs/msg/CameraInfo",
    "geometry_msgs/msg/PoseStamped",
    "geometry_msgs/msg/PoseArray",
    "geometry_msgs/msg/TwistStamped",
    "geometry_msgs/msg/WrenchStamped",
    "geometry_msgs/msg/TransformStamped",
    "nav_msgs/msg/Odometry",
    "std_msgs/msg/Header",
}


def _cdr_header_stamp_sec(raw_data: bytes, msg_type: str) -> float | None:
    """Extract leading ROS 2 CDR1 std_msgs/Header stamp in seconds, or None."""
    if msg_type not in _CDR_HEADER_TYPES or not isinstance(raw_data, bytes) or len(raw_data) < 12:
        return None
    representation = int.from_bytes(raw_data[:2], "big")
    if representation not in (0, 1):
        return None
    sec, nano = struct.unpack_from("<iI" if representation == 1 else ">iI", raw_data, 4)
    if sec < 0 or nano >= 1_000_000_000 or (sec == 0 and nano == 0):
        return None
    return sec + nano * 1e-9


def evaluate_required_topics_readiness(
    required_topics: list[str] | tuple[str, ...] | set[str],
    topic_health: dict[str, Any],
) -> tuple[list[str], list[str]]:
    """Split required topics into (ready_topics, missing_topics) based on first-frame receipt."""
    ready: list[str] = []
    missing: list[str] = []
    for topic in required_topics:
        info = topic_health.get(topic)
        if isinstance(info, dict) and (info.get("messages", 0) > 0 or info.get("has_data", False)):
            ready.append(topic)
        else:
            missing.append(topic)
    return ready, missing


def _health_snapshot(
    subscriptions: list[dict[str, Any]],
    timestamps: dict[str, deque[float]],
    message_counts: dict[str, int],
    now: float,
    active_topics: set[str] | None = None,
    clock_info: dict[str, tuple[float, float]] | None = None,
    max_clock_skew_sec: float | None = None,
) -> dict[str, dict[str, Any]]:
    from ..control.ros_bridge import DEFAULT_TOPIC_STANDARDS

    result: dict[str, dict[str, Any]] = {}
    for item in subscriptions:
        topic = str(item["topic"])
        if active_topics is not None and topic not in active_topics:
            continue
        samples = timestamps[topic]
        sample_times = list(samples)
        last_stamp = samples[-1] if samples else 0.0
        default = DEFAULT_TOPIC_STANDARDS.get(
            topic, {"target_hz": 10.0, "min_hz": 1.0}
        )
        target_hz = float(item.get("target_hz", 0.0) or default["target_hz"])
        min_hz = float(item.get("min_hz", 0.0) or default["min_hz"])
        if len(samples) >= 2 and now - last_stamp <= 1.8:
            elapsed = samples[-1] - samples[0]
            hz = (len(samples) - 1) / elapsed if elapsed > 0.0001 else 0.0
        else:
            hz = 0.0
        intervals = [
            later - earlier
            for earlier, later in zip(sample_times, sample_times[1:])
        ]
        max_gap_ms = round(max(intervals) * 1000.0, 1) if intervals else None
        if intervals:
            ordered = sorted(intervals)
            p95_gap_ms = round(
                ordered[int((len(ordered) - 1) * 0.95)] * 1000.0,
                1,
            )
        else:
            p95_gap_ms = None
        has_data = bool(samples) and now - last_stamp <= 1.8
        hdr_wall = clock_info.get(topic) if clock_info else None
        clock_eval = (
            evaluate_clock_offset(hdr_wall[0], hdr_wall[1], max_skew_sec=max_clock_skew_sec)
            if hdr_wall is not None
            else {"clock_ok": True, "header_stamp_sec": None, "clock_offset_sec": None, "max_clock_skew_sec": 1.0}
        )
        clock_ok = True if not has_data else bool(clock_eval["clock_ok"])
        if not has_data:
            state = "no_data"
            message = "未检测到消息发布 (0 Hz)"
        elif not clock_ok:
            state = "clock_skew"
            message = (
                f"时钟域异常 (header.stamp={clock_eval['header_stamp_sec']:.3f}s, "
                f"墙钟偏差 {clock_eval['clock_offset_sec']:+.3f}s, 阈值 ±{clock_eval['max_clock_skew_sec']:.1f}s)"
            )
        elif min_hz > 0 and hz < min_hz:
            state = "low_rate"
            message = f"频率偏低 ({hz:.1f} Hz < 标准 {min_hz:.1f} Hz)"
        else:
            state = "ok"
            message = f"正常 ({hz:.1f} Hz)"
        result[topic] = {
            "topic": topic,
            "type": str(item["type"]),
            "messages": message_counts[topic],
            "hz": round(hz, 1),
            "target_hz": target_hz,
            "min_hz": min_hz,
            "record_enabled": True,
            "has_data": has_data,
            "state": state,
            "message": message,
            "last_received_age": round(now - last_stamp, 2) if last_stamp else None,
            "max_gap_ms": max_gap_ms,
            "p95_gap_ms": p95_gap_ms,
            "header_stamp_sec": clock_eval["header_stamp_sec"],
            "clock_offset_sec": clock_eval["clock_offset_sec"],
            "clock_ok": clock_ok,
        }
    return result


def _should_release_subscriptions(
    *,
    has_subscriptions: bool,
    capture_seen: bool,
    accepting: bool,
    now: float,
    prepared_until: float,
) -> bool:
    """Release idle inputs after capture, or after an abandoned precheck."""
    return bool(
        has_subscriptions
        and not accepting
        and (capture_seen or now >= prepared_until)
    )


def _reset_recording_executor_iterator(executor: Any) -> None:
    """Close any suspended CachedWaitSetExecutor generator before destroying subscriptions."""
    if executor is None:
        return
    cb_iter = getattr(executor, "_cb_iter", None)
    if cb_iter is not None:
        try:
            cb_iter.close()
        except Exception:
            pass
        try:
            executor._cb_iter = None
        except Exception:
            pass
    for attr in ("_cached_wait_set", "_cached_counts"):
        if hasattr(executor, attr):
            try:
                setattr(executor, attr, None)
            except Exception:
                pass


def _salvage_subscription_waitables(
    node: Any, target_endpoint: Any, obs: Any = None
) -> None:
    """Restore or detach orphaned QoSEventHandlers so endpoint/node destruction never raises ValueError."""
    from contextlib import nullcontext

    try:
        from ..control.qos_event_observer import _add_group_entity, _discard_group_entity
    except ImportError:
        def _discard_group_entity(group: Any, entity: Any) -> None:
            entities = getattr(group, "entities", None)
            if entities is None:
                return
            for candidate in list(entities):
                resolved = candidate() if callable(candidate) else candidate
                if resolved is entity or resolved is None:
                    entities.discard(candidate)

        def _add_group_entity(group: Any, entity: Any) -> None:
            if group is not None and hasattr(group, "add_entity"):
                _discard_group_entity(group, entity)
                group.add_entity(entity)

    handlers = tuple(getattr(target_endpoint, "event_handlers", ()) or ())
    if not handlers:
        return
    obs_group = getattr(obs, "_group", None) if obs is not None else None
    if obs is not None:
        if bool((getattr(obs, "status", lambda: {})() or {}).get("thread_alive")):
            return
        obs_lock = getattr(obs, "_lock", None)
        obs_exec_lock = getattr(obs, "_exec_lock", None)
        with (
            obs_lock if obs_lock is not None else nullcontext()
        ), (
            obs_exec_lock if obs_exec_lock is not None else nullcontext()
        ):
            obs_node = getattr(obs, "_observer", None)
            if obs_node is not None:
                try:
                    obs_waitables = tuple(getattr(obs_node, "waitables", ()) or ())
                    for h in handlers:
                        if h in obs_waitables:
                            obs_node.remove_waitable(h)
                except Exception:
                    pass
            if obs_group is not None:
                try:
                    for h in handlers:
                        _discard_group_entity(obs_group, h)
                except Exception:
                    pass
            obs_entries = getattr(obs, "_entries", None)
            if isinstance(obs_entries, list):
                handler_set = set(handlers)
                obs_entries[:] = [
                    e for e in obs_entries if not (len(e) >= 2 and e[1] in handler_set)
                ]
            obs_meta = getattr(obs, "_handler_meta", None)
            if isinstance(obs_meta, dict):
                for h in handlers:
                    obs_meta.pop(h, None)
    try:
        cur_waitables = set(tuple(getattr(node, "waitables", ()) or ()))
    except Exception:
        cur_waitables = set()
    default_group = getattr(node, "default_callback_group", None)
    for h in handlers:
        if h in cur_waitables:
            cur_group = getattr(h, "callback_group", None)
            if default_group is not None and (
                cur_group is None or (obs_group is not None and cur_group is obs_group)
            ):
                cur_group = default_group
                h.callback_group = default_group
            if cur_group is not None:
                try:
                    _add_group_entity(cur_group, h)
                except Exception:
                    pass
            continue
        try:
            h._executor_event = False
        except Exception:
            pass
        try:
            target_group = getattr(h, "callback_group", None)
            if default_group is not None and (
                target_group is None
                or (obs_group is not None and target_group is obs_group)
            ):
                target_group = default_group
                h.callback_group = default_group
            if target_group is not None:
                _add_group_entity(target_group, h)
            node.add_waitable(h)
            cur_waitables.add(h)
        except Exception:
            ev_list = getattr(target_endpoint, "event_handlers", None)
            if isinstance(ev_list, list) and h in ev_list:
                ev_list.remove(h)


def _salvage_node_waitables(node: Any, obs: Any = None) -> None:
    """Restore orphaned QoSEventHandlers across all subscriptions and publishers (e.g. /parameter_events)."""
    if node is None:
        return
    for ep in (
        *list(getattr(node, "subscriptions", ()) or ()),
        *list(getattr(node, "publishers", ()) or ()),
    ):
        try:
            _salvage_subscription_waitables(node, ep, obs)
        except Exception:
            pass


def _resolve_parent_guard() -> tuple[int, Any]:
    """Capture initial parent PID and multiprocessing parent handle for orphan detection."""
    expected_ppid = os.getppid()
    parent_proc = mp.parent_process()
    if parent_proc is not None and getattr(parent_proc, "pid", None):
        expected_ppid = int(parent_proc.pid)
    return expected_ppid, parent_proc


def _parent_exited(expected_ppid: int, parent_proc: Any) -> bool:
    """Return True if the parent process that spawned this worker has exited."""
    if parent_proc is not None:
        try:
            if not parent_proc.is_alive():
                return True
        except Exception:
            pass
    if expected_ppid > 1 and os.getppid() != expected_ppid:
        return True
    return False


def _raw_recording_process(
    config: dict[str, Any],
    subscriptions: list[dict[str, Any]],
    event_queue: Any,
    accepting_event: Any,
    dropped_counter: Any,
    stop_event: Any,
    reset_event: Any,
    subscriptions_ready_event: Any,
    status_queue: Any,
    ingress_resources: Any,
    capture_window: Any = None,
) -> None:
    """Receive serialized ROS messages without deserializing them."""
    normal_priority = bool(config.get('_normal_recording_priority', False))
    reader_group = str(config.get('_recording_reader_group', 'all'))
    if not normal_priority:
        _lower_recording_priority()
    else:
        from tools.runtime.process_policy import apply_process_role

        if reader_group in {"small", "poses", "camera_meta"}:
            apply_process_role(
                "recording_reader_shared", apply_affinity=False, apply_nice=True
            )
        else:
            apply_process_role(
                "recording_reader_media", apply_affinity=False, apply_nice=True
            )
    # A custom capture may explicitly select a raw program input. Only inferred
    # ordinary Servo items use accepted-command mirrors.
    config = {**config, 'public_servo_recording_topics': {
        item['topic']: item['type'] for item in subscriptions if item.get('public_servo')}}
    context = None
    executor = None
    node = None
    qos_observer = None
    from .recording_frame_log import RecordingFrameLog
    frame_log = RecordingFrameLog('dds_'+str(config.get('_recording_reader_group', 'all')))
    counters = {
        "received": 0,
        "recorded": 0,
        "throttled": 0,
        "rejected": 0,
        "serialization_errors": 0,
        "preroll_recorded": 0,
        "outside_capture_window": 0,
        "invalid_header_fallbacks": 0,
    }
    timestamps = {str(item["topic"]): deque(maxlen=120) for item in subscriptions}
    message_counts = {str(item["topic"]): 0 for item in subscriptions}
    latest_clock_info: dict[str, tuple[float, float]] = {}
    seen_in_prepared: set[str] = set()
    local = None
    gate = RateGate()
    sensor_window = capture_window is not None
    # A publication-owned action has its own pre-roll. Its DDS copy is health only.
    resident_topics = _resident_topics(config, subscriptions) if sensor_window else set()
    idle_candidates = [item for item in subscriptions
                       if item['topic'] not in resident_topics
                       and (item['topic'] != '/action/joint_states' or not config.get('record_action_at_publication'))]
    idle_subscriptions = idle_monitoring_subscriptions(idle_candidates, buffer_sensors=sensor_window)
    warm_topics = {item['topic'] for item in idle_subscriptions if sensor_window and buffered_sensor(item)}
    idle_subscriptions.extend(item for item in subscriptions if item['topic'] in resident_topics)
    preroll = SensorPreroll(warm_topics | resident_topics) if sensor_window else StatePreroll()
    capture_active = False
    active_window = None
    max_rates = {str(item['topic']): float(item.get('max_hz', 0.))
                 for item in subscriptions}

    pending_live_events: list[dict[str, Any]] = []

    def flush_pending_events() -> None:
        if not pending_live_events:
            return
        batch = list(pending_live_events)
        pending_live_events.clear()
        from . import mcap_writer_worker as _mw_mod
        from . import topic_recorder as _tr_mod

        if (
            ingress_resources is not None
            and getattr(_tr_mod, "enqueue_record", None) is _mw_mod.enqueue_record
        ):
            accepted_n = _mw_mod.enqueue_records_batch(
                ingress_resources,
                batch,
                capture_window=capture_window if sensor_window else None,
            )
            counters["recorded"] += accepted_n
            counters["rejected"] += len(batch) - accepted_n
            return
        for event in batch:
            if enqueue(event):
                counters["recorded"] += 1
            else:
                counters["rejected"] += 1

    def record_event(event, received_at, *, historical=False):
        if not admit_event(event, received_at, max_rates[event["topic"]], capture_window, gate, counters):
            return
        if historical:
            flush_pending_events()
            if enqueue(event):
                counters['recorded'] += 1
                counters['preroll_recorded'] += 1
            else:
                # enqueue_record owns the shared drop counts and returns False
                # on rejection. Count the reader outcome without counting it twice.
                counters['rejected'] += 1
            return
        pending_live_events.append(event)
        if len(pending_live_events) >= 64:
            flush_pending_events()

    def window_id():
        return (capture_window.snapshot().get("admission_start_monotonic_ns")
                if sensor_window else None)

    def begin_capture():
        nonlocal capture_active, active_window
        if capture_active:
            return
        capture_active = True
        active_window = window_id()
        # Historical receive times also drive configured limits. Applying one
        # current time to the whole batch would incorrectly discard all but one.
        for received_at, event in preroll.snapshot(time.monotonic()):
            if sensor_window and not capture_window.enabled():
                if capture_window.motion_snapshot.value:
                    # Only pre-start evidence for the first live state row. Earlier
                    # state messages would create artificial leading snapshot rows.
                    from .motion_capture_projection import COMMAND, GRIPS
                    evidence = (event['topic'] in (COMMAND, GRIPS)
                                or event['msg_type'] in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'))
                    if not evidence or time.monotonic()-received_at > .25:
                        continue
                elif event['topic'] not in _STATE_PREROLL_TOPICS or time.monotonic()-received_at > .25:
                    continue
            record_event(event, received_at, historical=True)

    def enqueue(event):
        from .topic_recorder import enqueue_record
        if sensor_window:
            return enqueue_record(ingress_resources, event, capture_window=capture_window)
        return enqueue_record(ingress_resources, event)

    # The dictionary of ROS handles is keyed by DDS source, not by MCAP channel.
    idle_readers = [(item, source) for item in idle_subscriptions
                    for source in (recording_inputs(item['topic'], config) if item.get('public_servo')
                                   else (item['topic'],))]
    reliable_warm_sources = {source for item, source in idle_readers if item.get('public_servo')
                             or item['topic'] in {'/status/motion/grip_targets', '/status/motion/grip_states'}}
    idle_topics = {source for _, source in idle_readers}
    ros_subscriptions: dict[str, Any] = {}
    subscription_modes: dict[str, str] = {}
    prepared_until = 0.0
    capture_seen = False
    has_capture_subscriptions = False
    prepared_active = False
    warming_up = False
    prepare_gen = 0
    last_status = 0.0
    waiting_for_rate = False
    expected_ppid, parent_proc = _resolve_parent_guard()
    last_parent_check = time.monotonic() - 0.25
    parent_gone = False

    def parent_has_exited() -> bool:
        nonlocal last_parent_check, parent_gone
        if parent_gone:
            return True
        now_mono = time.monotonic()
        if now_mono - last_parent_check < 0.25:
            return False
        last_parent_check = now_mono
        if _parent_exited(expected_ppid, parent_proc):
            parent_gone = True
            return True
        return False

    def publish_status(state: str, error: str | None = None) -> None:
        nonlocal last_status, waiting_for_rate
        flush_pending_events()
        now = time.monotonic()
        last_status = now
        health = _health_snapshot(
            subscriptions,
            timestamps,
            message_counts,
            now,
            {source.removeprefix('/internal/recording') for source in ros_subscriptions},
            clock_info=latest_clock_info,
        )
        # The first two samples can be too far apart or arrive in one DDS
        # burst. Report recovery promptly rather than waiting for idle cadence.
        waiting_for_rate = state == "ready" and any(row["state"] == "low_rate" for row in health.values())
        _put_latest(
            status_queue,
            {
                "state": state,
                "reported_at": time.time(),
                "active": accepting_event.is_set(),
                "prepare_gen": prepare_gen,
                "active_subscriptions": len(ros_subscriptions),
                **({"simulated_hand_inputs": local.hand_inputs()} if local is not None else {}),
                "idle_monitor_subscriptions": len(
                    idle_topics.intersection(ros_subscriptions)
                ),
                "resident_topics": sorted(resident_topics),
                "capture_subscriptions": len(
                    set(ros_subscriptions).difference(idle_topics)
                ),
                "subscriptions": [str(item["topic"]) for item in subscriptions],
                "topic_health": health,
                "pid": __import__("os").getpid(),
                "priority": "normal" if normal_priority else "low",
                "reader_group": config.get('_recording_reader_group', 'all'),
                "frame_interval_log": frame_log.status(),
                "state_preroll_ms": 250. if sensor_window else preroll.seconds * 1000,
                "history_retention_ms": preroll.seconds * 1000,
                "capture_window": capture_window.snapshot() if sensor_window else {},
                "preroll_byte_budget": preroll.byte_budget,
                "preroll_budget_evicted_bytes": getattr(preroll, 'evicted_bytes', 0),
                "warm_qos_override": {
                    'reliability': 'BEST_EFFORT',
                    'topics': sorted(source for source, mode in subscription_modes.items()
                                     if mode == 'warm' and source not in reliable_warm_sources),
                    'scope': 'ordinary warm sensors excluding reliable Servo events and logical grip samples',
                } if sensor_window else None,
                "preroll_buffered_messages": len(preroll.samples),
                "qos_mismatches": (
                    qos_observer.status().get("mismatches", [])
                    if qos_observer is not None and callable(getattr(qos_observer, "status", None))
                    else []
                ),
                "error": error,
                **counters,
            },
        )

    fatal_error: str | None = None
    deferred_destroy_subscriptions: list[Any] = []
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from ..control.ros_executor import create_single_threaded_executor
        from ..control.qos_event_observer import QosEventObserver
        from rclpy.qos import qos_profile_sensor_data
        from ..control.ros_qos import recording_subscription_qos
        if sensor_window:
            from ..control.ros_qos import warm_recording_subscription_qos
        from rosidl_runtime_py.utilities import get_message

        from .participant_lock import participant_lock
        domain_id = int(config.get("domain_id", 14))
        context = Context()
        node_name = f"{config.get('node_name', 'hc_teleop_middleware')}_recorder"
        with participant_lock():
            rclpy.init(args=[], context=context, domain_id=domain_id)
            node = rclpy.create_node(
                node_name,
                context=context,
                enable_rosout=False,
                start_parameter_services=False,
            )
        executor = create_single_threaded_executor(SingleThreadedExecutor, context=context)
        executor.add_node(node)
        if reader_group == "simulated":
            from .simulated_sensors import LocalSensors
            local = LocalSensors(node, config, subscriptions)
        qos_observer = QosEventObserver([node])
        qos_observer.start()

        def _destroy_subscription_handle(target_sub: Any, obs: Any = None) -> None:
            _salvage_subscription_waitables(node, target_sub, obs)
            try:
                node.destroy_subscription(target_sub)
            except ValueError as val_exc:
                _LOG.warning(
                    "Fallback subscription destroy after waitable list mismatch: %s",
                    val_exc,
                )
                destroy_fn = getattr(target_sub, "destroy", None)
                if callable(destroy_fn):
                    try:
                        destroy_fn()
                    except Exception:
                        pass

        def destroy_subscription_safe(subscription: Any) -> None:
            nonlocal qos_observer
            if local is not None:
                local.sinks.pop(subscription, None)
                return
            # Close any suspended CachedWaitSetExecutor callback generator first so open
            # subscription handle contexts exit cleanly and stale ready pointers are dropped.
            _reset_recording_executor_iterator(executor)
            prev_observer = qos_observer
            if qos_observer is not None:
                try:
                    qos_observer.detach_endpoint(node, subscription)
                except Exception as exc:
                    _LOG.warning(
                        "Failed to detach QoS observer endpoint before destroy_subscription: %s",
                        exc,
                    )
                if callable(getattr(qos_observer, "has_endpoint_handlers", None)) and qos_observer.has_endpoint_handlers(node, subscription):
                    _LOG.warning("Closing QoS observer because endpoint handlers remained attached")
                    try:
                        qos_observer.close()
                    except Exception as close_exc:
                        _LOG.warning("Failed to close QoS observer cleanly: %s", close_exc)
                    still_alive = False
                    try:
                        still_alive = bool((qos_observer.status() or {}).get("thread_alive"))
                    except Exception:
                        still_alive = False
                    if still_alive:
                        _LOG.warning("Deferring destroy_subscription because QoS observer is still active")
                        deferred_destroy_subscriptions.append(subscription)
                        return
                    qos_observer = None
                    _salvage_node_waitables(node, prev_observer)
            _destroy_subscription_handle(subscription, prev_observer)

        def create_subscription(item: dict[str, Any], source: str, *, recording: bool,
                                warm: bool = False) -> None:
            topic = str(item["topic"])
            resident = topic in resident_topics
            mode = 'resident' if resident else 'warm' if warm else 'recording' if recording else 'idle'
            if source in ros_subscriptions:
                if subscription_modes[source] == mode:
                    return
                destroy_subscription_safe(ros_subscriptions.pop(source))
                subscription_modes.pop(source, None)
            msg_type = str(item["type"])
            max_hz = float(item.get("max_hz", 0.0))
            message_type = get_message(msg_type)

            def _handle_raw_sample(raw_data: bytes) -> None:
                nonlocal capture_active
                entry_mono_ns, entry_wall_ns = time.monotonic_ns(), time.time_ns()
                now = entry_mono_ns/1e9
                if accepting_event.is_set() or has_capture_subscriptions:
                    frame_log.offer(topic, source, msg_type, raw_data, entry_wall_ns, entry_mono_ns,
                                    active=accepting_event.is_set())
                counters["received"] += 1
                message_counts[topic] += 1
                timestamps[topic].append(now)
                if isinstance(raw_data, bytes):
                    hdr_sec = _cdr_header_stamp_sec(raw_data, msg_type)
                    if hdr_sec is not None:
                        latest_clock_info[topic] = (hdr_sec, entry_wall_ns / 1e9)
                if (
                    (prepared_active or has_capture_subscriptions)
                    and not warming_up
                    and not accepting_event.is_set()
                    # Readiness needs two samples to measure rate. Switching to
                    # idle status cadence after only one costs up to 500 ms.
                    and message_counts[topic] >= 2
                    and topic not in seen_in_prepared
                ):
                    seen_in_prepared.add(topic)
                    if len(seen_in_prepared) >= len(subscriptions):
                        publish_status("ready")
                if (topic == '/action/joint_states'
                        and config.get('record_action_at_publication', False)):
                    return  # Publication capture owns data; retain DDS health.
                if not isinstance(raw_data, bytes):
                    counters["serialization_errors"] += 1
                    return
                event = {
                    "kind": "ros_message",
                    "topic": topic,
                    "msg_type": msg_type,
                    "_raw": raw_data,
                    "record_only": source != topic,
                    "stamp_ns": entry_wall_ns,
                }
                if accepting_event.is_set():
                    begin_capture()
                    # Append after taking the start snapshot, so this live
                    # packet cannot be emitted twice in the current capture.
                    if sensor_window:
                        preroll.remember(now, event, allow_extra=has_capture_subscriptions)
                    else:
                        preroll.remember(now, event)
                    record_event(event, now)
                else:
                    capture_active = False
                    if sensor_window:
                        preroll.remember(now, event, allow_extra=has_capture_subscriptions)
                    else:
                        preroll.remember(now, event)

            if local is not None:
                local.sinks[topic] = _handle_raw_sample
                ros_subscriptions[source] = topic
                subscription_modes[source] = mode
                return
            sub_holder: list[Any] = [None]

            def callback(
                raw_data: bytes,
                *,
                source: str = source,
                message_type: Any = message_type,
                _holder: list[Any] = sub_holder,
            ) -> None:
                if _holder[0] is not None and ros_subscriptions.get(source) is not _holder[0]:
                    return
                _handle_raw_sample(raw_data)
                sub_obj = ros_subscriptions.get(source)
                sub_handle = getattr(sub_obj, "handle", None)
                if sub_handle is None or not callable(getattr(sub_handle, "take_message", None)):
                    return
                drain_limit = 3 if reader_group == "images" else 31
                for _ in range(drain_limit):
                    if stop_event.is_set() or reset_event.is_set():
                        break
                    try:
                        with sub_handle:
                            extra_info = sub_handle.take_message(message_type, True)
                    except Exception:
                        break
                    if not extra_info:
                        break
                    _handle_raw_sample(extra_info[0])

            sub_qos = (
                qos_profile_sensor_data
                if (topic == '/action/joint_states' and config.get('record_action_at_publication', False))
                else (
                    warm_recording_subscription_qos(item) if warm else recording_subscription_qos(item)
                    if recording or resident
                    else qos_profile_sensor_data
                )
            )
            created_sub = node.create_subscription(
                message_type,
                source,
                callback,
                sub_qos,
                raw=True,
            )
            sub_holder[0] = created_sub
            ros_subscriptions[source] = created_sub
            subscription_modes[source] = mode

        def destroy_subscriptions() -> None:
            for subscription in ros_subscriptions.values():
                destroy_subscription_safe(subscription)
            ros_subscriptions.clear()
            subscription_modes.clear()

        def activate_subscriptions() -> None:
            nonlocal prepared_until, capture_seen, capture_active, has_capture_subscriptions
            nonlocal prepared_active, warming_up, prepare_gen, last_status
            # A second prepare can arrive while spin_once is pre-filling the
            # first reader. If the first live callback already flushed this
            # exact window, acknowledge it without flushing or resetting twice.
            if (capture_active and accepting_event.is_set()
                    and active_window is not None and active_window == window_id()):
                prepare_gen += 1
                publish_status("recording")
                last_status = time.monotonic()
                subscriptions_ready_event.set()
                return
            prepare_gen += 1
            prepared_until = time.monotonic() + 30.0
            capture_seen = accepting_event.is_set()
            prepared_active = not capture_seen
            warming_up = True
            gate.reset()
            capture_active = False
            latest_clock_info.clear()
            seen_in_prepared.clear()
            for topic in timestamps:
                timestamps[topic].clear()
                message_counts[topic] = 0
            for key in counters:
                counters[key] = 0
            try:
                # Ordinary recording reuses its persistent warm readers with
                # unchanged DDS identity across capture boundaries. Other streams
                # and snapshot/correction modes use configured recording QoS.
                existing_sources = set(ros_subscriptions)
                newly_created: list[tuple[str, str]] = []
                ordinary = sensor_window and capture_window.enabled()
                for item in subscriptions:
                    topic_name = str(item["topic"])
                    for source in recording_inputs(topic_name, config):
                        was_new = source not in existing_sources
                        create_subscription(item, source, recording=True,
                                            warm=ordinary and item['topic'] in warm_topics)
                        if was_new:
                            newly_created.append((source, topic_name))
                # Even an all-camera worker needs to restore its warm QoS after a
                # frozen capture that subscribed to the same topics with different QoS.
                has_capture_subscriptions = any(source not in idle_topics or mode == 'recording'
                                                for source, mode in subscription_modes.items())
                # Move newly created incompatible-QoS handlers before discovery/preroll spin_once
                # so initial mismatch events are captured by qos_observer instead of swallowed.
                if qos_observer is not None:
                    try:
                        qos_observer.refresh()
                    except Exception:
                        pass
                # Wait briefly (up to 0.45s) for newly-added capture subscriptions that
                # already have active publishers to complete DDS discovery and receive a
                # first sample before opening the recording gate, then pre-fill SensorPreroll.
                if newly_created and not stop_event.is_set():
                    try:
                        pending_topics = {
                            topic_name
                            for source, topic_name in newly_created
                            if node.count_publishers(source) > 0 and message_counts.get(topic_name, 0) == 0
                        }
                    except Exception:
                        pending_topics = set()
                    if pending_topics:
                        wait_deadline = time.monotonic() + 0.45
                        while (
                            not stop_event.is_set()
                            and not parent_has_exited()
                            and not accepting_event.is_set()
                            and not reset_event.is_set()
                            and time.monotonic() < wait_deadline
                            and any(message_counts.get(t, 0) == 0 for t in pending_topics)
                        ):
                            executor.spin_once(timeout_sec=0.01)
                        flush_pending_events()
                    if sensor_window and capture_window.enabled():
                        preroll_deadline = time.monotonic() + 0.26
                        while (
                            not stop_event.is_set()
                            and not parent_has_exited()
                            and not accepting_event.is_set()
                            and not reset_event.is_set()
                            and time.monotonic() < preroll_deadline
                        ):
                            executor.spin_once(timeout_sec=0.01)
                        flush_pending_events()
                    if not accepting_event.is_set():
                        for t in timestamps:
                            timestamps[t].clear()
                            message_counts[t] = 0
                        for k in counters:
                            counters[k] = 0
                        seen_in_prepared.clear()
            finally:
                warming_up = False
            if accepting_event.is_set():
                prepared_active = False
            if not reset_event.is_set() and not parent_gone:
                if qos_observer is not None:
                    try:
                        qos_observer.refresh()
                    except Exception:
                        pass
                publish_status("recording" if accepting_event.is_set() else "ready")
                last_status = time.monotonic()
                subscriptions_ready_event.set()

        def deactivate_capture_subscriptions() -> None:
            nonlocal capture_seen, has_capture_subscriptions, prepared_active
            flush_pending_events()
            for source in list(ros_subscriptions):
                if source not in idle_topics:
                    destroy_subscription_safe(ros_subscriptions.pop(source))
                    subscription_modes.pop(source, None)
            for item, source in idle_readers:
                create_subscription(item, source, recording=False,
                                    warm=item['topic'] in warm_topics)
            if qos_observer is not None:
                try:
                    qos_observer.refresh()
                except Exception:
                    pass
            capture_seen = False
            has_capture_subscriptions = False
            prepared_active = False
            subscriptions_ready_event.clear()
            publish_status("monitoring")

        for item, source in idle_readers:
            create_subscription(item, source, recording=False,
                                warm=item['topic'] in warm_topics)
        if qos_observer is not None:
            try:
                qos_observer.refresh()
            except Exception:
                pass
        import gc

        gc.collect()
        if hasattr(gc, "freeze"):
            gc.freeze()
        gc.set_threshold(50000, 20, 20)
        publish_status("monitoring" if ros_subscriptions else "standby")
        last_status = time.monotonic()
        while not stop_event.is_set():
            if parent_has_exited():
                _LOG.warning(
                    "Parent process exited; stopping raw recording worker (%s)",
                    reader_group,
                )
                break
            if reset_event.is_set():
                reset_event.clear()
                activate_subscriptions()
                if parent_gone:
                    break
                if reset_event.is_set():
                    continue
            accepting = accepting_event.is_set()
            if accepting:
                capture_seen = True
                prepared_active = False
                begin_capture()
            elif _should_release_subscriptions(
                has_subscriptions=has_capture_subscriptions,
                capture_seen=capture_seen,
                accepting=accepting,
                now=time.monotonic(),
                prepared_until=prepared_until,
            ):
                deactivate_capture_subscriptions()
            elif prepared_active and (capture_seen or time.monotonic() >= prepared_until):
                prepared_active = False
                capture_seen = False
                subscriptions_ready_event.clear()
                publish_status("monitoring" if ros_subscriptions else "standby")
            if not accepting:
                capture_active = False
            if ros_subscriptions:
                before = counters["received"]
                executor.spin_once(timeout_sec=0.02)
                if counters["received"] != before or getattr(executor, "_cb_iter", None) is not None:
                    for _ in range(128):
                        if (
                            stop_event.is_set()
                            or accepting_event.is_set() != accepting
                            or reset_event.is_set()
                        ):
                            break
                        step_before = counters["received"]
                        executor.spin_once(timeout_sec=0.0)
                        if counters["received"] == step_before and getattr(executor, "_cb_iter", None) is None:
                            break
                flush_pending_events()
            else:
                stop_event.wait(0.05)
            now = time.monotonic()
            ready_active = prepared_active or has_capture_subscriptions
            status_interval = (
                0.05
                if (ready_active and not accepting
                    and (waiting_for_rate or len(seen_in_prepared) < len(subscriptions)))
                else 0.5
            )
            if now - last_status >= status_interval:
                publish_status(
                    "recording"
                    if accepting
                    else "ready"
                    if ready_active
                    else "monitoring"
                    if ros_subscriptions
                    else "standby"
                )
                last_status = now
    except Exception as exc:
        fatal_error = f"{type(exc).__name__}: {exc}\n{traceback.format_exc(limit=8)}"
        publish_status("error", fatal_error)
    finally:
        flush_pending_events()
        _cancel_failed_feeders(ingress_resources)
        frame_log.close()
        obs_still_alive = False
        if qos_observer is not None:
            try:
                qos_observer.close()
            except Exception:
                obs_still_alive = bool(
                    (qos_observer.status() or {}).get("thread_alive")
                )
        if executor is not None:
            try:
                if node is not None:
                    executor.remove_node(node)
                executor.shutdown(timeout_sec=2.0)
            except Exception:
                pass
        if node is not None and not obs_still_alive:
            _reset_recording_executor_iterator(executor)
            for deferred_sub in deferred_destroy_subscriptions:
                try:
                    if "_destroy_subscription_handle" in locals():
                        _destroy_subscription_handle(deferred_sub, qos_observer)
                    else:
                        node.destroy_subscription(deferred_sub)
                except Exception:
                    pass
            deferred_destroy_subscriptions.clear()
            _salvage_node_waitables(node, qos_observer)
            try:
                node.destroy_node()
            except Exception:
                pass
        if context is not None:
            try:
                context.try_shutdown()
            except Exception:
                pass
        if fatal_error is None:
            publish_status("stopped")
        else:
            publish_status("error", fatal_error)


def _idle_publication_error(status: dict[str, Any]) -> bool:
    # A dead control process also reports a publication error between captures.
    # Only ignore it for reader teardown when no source data can be outstanding.
    capture = status.get("publication_capture") or {}
    return (
        status.get("error") == capture.get("error")
        and capture.get("control_process_failed") is True
        and "source_error" in status and status["source_error"] is None
        and status.get("recording") is False
        and "writer_pid" in status and status["writer_pid"] is None
        and status.get("queued_bytes") == 0
        and status.get("accepted") is not None
        and status["accepted"] == status.get("messages")
        and capture.get("active") is False
        and all(capture.get(key) == 0 for key in ("queued", "inflight", "pending_ingress", "dropped", "failed"))
    )


class RosRecordingExecutor:
    """Independent raw readers share one immutable recording window/ingress."""

    def __init__(self, config: dict[str, Any], recorder: TopicRecorder):
        self.config = config
        self.recorder = recorder
        # The mode is known only after TaskRecorder freezes its capture plan.
        # Reconcile readers before opening ingress, never at the first frame.
        base = getattr(recorder, 'recorder', recorder)
        self._prepare_lock = threading.Lock()
        self._ordinary_preflight_until = 0.0
        base.preflight_recording = self.prepare_recording
        base.prepare_capture_window = self.prepare_capture_window
        self._capture_window = None if getattr(base, '_reusable', False) else getattr(base, '_capture_window', None)
        if self._capture_window is not None:
            # First ordinary preflight must not briefly replace the warm
            # readers with configured ones and then recreate them again when
            # the first writer freezes its ordinary capture metadata. Snapshot
            # metadata explicitly changes the mode before its final preflight.
            self._capture_window.reset(True)
        self.domain_id = int(config.get("domain_id", 14))
        self.subscriptions = recording_subscriptions(config)
        if self._capture_window is not None:
            extra = _resident_topics(config, self.subscriptions)
            if extra:
                self._capture_window.configured_reader_topics = tuple(sorted(extra - {'/action/joint_states'}))
                self._capture_window.buffered_topics = tuple(dict.fromkeys(
                    (*self._capture_window.buffered_topics, *sorted(extra))))
        self._mp = mp.get_context("spawn")
        self._stop_event = self._mp.Event()
        self._reset_event = self._mp.Event()
        self._subscriptions_ready_event = self._mp.Event()
        self._status_queue = self._mp.Queue(maxsize=4)
        self._process: Any = None
        from .sensor_sources import PREFIX
        simulated = [i for i in self.subscriptions if i["topic"].startswith(PREFIX + "/")]
        physical = [i for i in self.subscriptions if not i["topic"].startswith(PREFIX + "/")]
        if simulated and not config.get("_local_sensor_demo"):
            raise ValueError("Simulated channels require explicit sensors.yaml selection")
        groups = recording_reader_groups(config, physical) if physical or not simulated else []
        if simulated:
            groups.append(("simulated", simulated))
        self._isolated_readers = groups[0][0] != 'all'
        legacy_profile_name = Path(config.get('legacy_control_profile') or '').name
        self._normal_priority = (
            legacy_profile_name in {'x1', 'x1l'} and isolated_control_process_enabled(config)
        )
        self._workers = []
        for index, (name, items) in enumerate(groups):
            self._workers.append(dict(name=name, subscriptions=items, process=None, status={},
                expected_prepare_gen=0, last_prepare_gen=0,
                reset=self._reset_event if index == 0 else self._mp.Event(),
                ready=self._subscriptions_ready_event if index == 0 else self._mp.Event(),
                status_queue=self._status_queue if index == 0 else self._mp.Queue(maxsize=4)))
        self._gate = RateGate()
        self._lock = threading.Lock()
        self._refresh_lock = threading.Lock()
        self._status: dict[str, Any] = {
            "state": "disabled" if not config.get("enabled", True) else "starting",
            "domain_id": self.domain_id,
            "node_name": f"{config.get('node_name', 'hc_teleop_middleware')}_recorder",
            "subscriptions": [item["topic"] for item in self.subscriptions],
            "received": 0,
            "recorded": 0,
            "throttled": 0,
            "rejected": 0,
            "serialization_errors": 0,
            "preroll_recorded": 0,
            "state_preroll_ms": 250.0,
            "topic_health": {},
            "priority": "normal" if self._normal_priority else "low",
            "error": None,
        }

    def start(self) -> None:
        if not self.config.get("enabled", True):
            return
        with self._refresh_lock:
            if self._process is not None:
                return
            resources = self.recorder.ipc_resources()
            event_queue, accepting_event, dropped_counter = resources[:3]
            self._stop_event.clear()
            for worker in self._workers:
                while True:
                    try:
                        worker['status_queue'].get_nowait()
                    except queue.Empty:
                        break
                worker['status'] = {}
                worker['expected_prepare_gen'] = 0
                worker['last_prepare_gen'] = 0
                worker['reset'].clear()
                worker['ready'].clear()
            with self._lock:
                self._status.update(state="starting", active=False, error=None)
            for worker in self._workers:
                worker_config = {
                    **self.config,
                    '_normal_recording_priority': self._normal_priority,
                    '_recording_reader_group': worker['name'],
                }
                if self._isolated_readers:
                    worker_config['node_name'] = (
                        self.config.get('node_name', 'hc_teleop_middleware') + '_' + worker['name']
                    )
                proc = self._mp.Process(
                    target=_raw_recording_process,
                    args=(worker_config, worker['subscriptions'], event_queue, accepting_event,
                        dropped_counter, self._stop_event, worker['reset'], worker['ready'],
                        worker['status_queue'], resources, self._capture_window),
                    name='ros-cdr-recorder-'+worker['name'] if self._isolated_readers else 'ros-cdr-recorder',
                    daemon=True)
                proc.start()
                worker['process'] = proc
                if self._process is None:
                    self._process = proc  # Existing primary-reader diagnostics.

    def stop(self) -> None:
        with self._refresh_lock:
            processes = [worker['process'] for worker in self._workers if worker['process'] is not None]
        if not processes:
            return
        self._stop_event.set()
        self._ordinary_preflight_until = 0.0
        while any(process.is_alive() for process in processes):
            for process in processes:
                process.join(timeout=.05)
            self._refresh_status()
            # A multiprocessing feeder can still be flushing accepted image
            # bytes. Normal stop must not kill it and silently truncate them.
            with self._lock:
                self._status.update(state='draining', active=False)
            status = self.recorder.status()
            if (status.get('error') and not status.get('writer_faulted')
                    and not _idle_publication_error(status)):
                raise RuntimeError('writer failed while ROS input was draining; source is incomplete')
        self._refresh_status()
        with self._refresh_lock, self._lock:
            has_error = False
            for worker in self._workers:
                if worker['status'].get('state') == 'error' or worker['status'].get('error'):
                    has_error = True
                    worker['status']['active'] = False
                else:
                    worker['status'].update(state='stopped', active=False)
                worker['process'] = None
            self._process = None
            self._status.update(
                state="error" if has_error else "stopped",
                active=False,
                readers=[{**worker['status'], 'group': worker['name']} for worker in self._workers],
            )

    def _refresh_status(self) -> None:
        with self._refresh_lock:
            for worker in self._workers:
                expected_gen = int(worker.get('expected_prepare_gen', 0))
                while True:
                    try:
                        item = worker['status_queue'].get_nowait()
                    except queue.Empty:
                        break
                    if isinstance(item, dict) and 'prepare_gen' in item:
                        worker['last_prepare_gen'] = max(
                            int(worker.get('last_prepare_gen', 0)),
                            int(item['prepare_gen']),
                        )
                        if (
                            item.get('state') not in {'error', 'stopped'}
                            and int(item['prepare_gen']) < expected_gen
                        ):
                            continue
                    worker['status'] = item
                process = worker['process']
                if process is not None and not process.is_alive() and worker['status'].get('state') not in {'error', 'stopped'}:
                    if self._stop_event.is_set() and process.exitcode == 0:
                        worker['status'].update(state='stopped', active=False)
                    else:
                        worker['status'].update(state='error', error=(
                            f"{worker['name']} recording process exited with code {process.exitcode}"))
            states = [dict(worker['status']) for worker in self._workers if worker['status']]
            if not states:
                return
            if len(self._workers) == 1:
                combined = dict(states[0])
            else:
                combined = dict(states[0])
                for key in ('received', 'recorded', 'throttled', 'rejected', 'serialization_errors',
                            'preroll_recorded', 'outside_capture_window', 'invalid_header_fallbacks',
                            'active_subscriptions', 'idle_monitor_subscriptions', 'capture_subscriptions',
                            'preroll_buffered_messages', 'preroll_budget_evicted_bytes'):
                    combined[key] = sum(state.get(key, 0) for state in states)
                combined['topic_health'] = {topic: health for state in states for topic, health in state.get('topic_health', {}).items()}
                combined['subscriptions'] = [item['topic'] for item in self.subscriptions]
                errors = [state['error'] for state in states if state.get('error')]
                combined['error'] = '; '.join(errors) or None
                if errors:
                    combined['state'] = 'error'
                elif all(state.get('state') == 'stopped' for state in states):
                    combined['state'] = 'stopped'
                elif any(state.get('active') for state in states):
                    combined['state'] = 'recording'
                elif len(states) != len(self._workers) or any(state.get('state') == 'starting' for state in states):
                    combined['state'] = 'starting'
                elif all(state.get('state') == 'ready' for state in states):
                    combined['state'] = 'ready'
                else:
                    combined['state'] = 'monitoring'
                combined['active'] = any(state.get('active') for state in states)
                combined['warm_qos_override'] = (dict(reliability='BEST_EFFORT',
                    topics=[topic for state in states for topic in (state.get('warm_qos_override') or {}).get('topics', [])],
                    scope='ordinary warm sensors excluding reliable Servo events and logical grip samples')
                    if any(state.get('warm_qos_override') is not None for state in states) else None)
                from ..control.qos_graph_inspector import qos_mismatch_key

                dedup_qos: dict[tuple[str, ...], dict[str, Any]] = {}
                for state in states:
                    for item in (state.get('qos_mismatches') or ()):
                        if not isinstance(item, dict):
                            continue
                        qkey = qos_mismatch_key(item)
                        prev = dedup_qos.get(qkey)
                        if prev is None or int(item.get('count') or item.get('total_count') or 0) >= int(
                            prev.get('count') or prev.get('total_count') or 0
                        ):
                            dedup_qos[qkey] = dict(item)
                combined['qos_mismatches'] = list(dedup_qos.values())
            combined['readers'] = [
                {'group': worker['name'], 'state': 'starting', 'pid': getattr(worker['process'], 'pid', None),
                 **worker['status']} for worker in self._workers
            ]
            with self._lock:
                self._status.update(combined)

    def status(self) -> dict[str, Any]:
        self._refresh_status()
        with self._lock:
            result = dict(self._status)
            result["topic_health"] = dict(self._status.get("topic_health", {}))
            return result

    def get_topic_health(self) -> dict[str, Any]:
        return dict(self.status().get("topic_health", {}))

    def wait_for_reader_update(self, timeout: float) -> None:
        """Wait without consuming a status or holding the dashboard refresh lock."""
        readers = [getattr(worker["status_queue"], "_reader", None) for worker in self._workers]
        if readers and all(reader is not None for reader in readers):
            try:
                # Queue writes are asynchronous. A reset acknowledgement may
                # precede the status arriving on the actual multiprocessing pipe.
                wait_connections(readers, timeout=timeout)
                return
            except (OSError, ValueError):
                pass  # A concurrent shutdown may have closed the queue.
        self._stop_event.wait(timeout)

    def _ordinary_window(self) -> bool:
        window = self._capture_window
        return window is not None and window.enabled() and not window.motion_snapshot.value

    def prepare_recording(self) -> None:
        """External preflight always refreshes; the next ordinary open may consume it once."""
        with self._prepare_lock:
            self._ordinary_preflight_until = 0.0
            ordinary = self._ordinary_window()
            started = time.monotonic()
            self._reset_readers()
            if ordinary and not self.recorder.is_recording():
                # Shorter than the reader's 30 s subscription lease. A long
                # validation or mode change must perform a fresh prepare.
                self._ordinary_preflight_until = started + 5.0

    def prepare_capture_window(self) -> None:
        with self._prepare_lock:
            until, self._ordinary_preflight_until = self._ordinary_preflight_until, 0.0
            if (time.monotonic() < until and self._ordinary_window()
                    and not self._stop_event.is_set()
                    and all(w['process'] is not None and w['process'].is_alive()
                            and w['ready'].is_set() and not w['reset'].is_set()
                            and not w['status'].get('error') for w in self._workers)):
                return
            self._reset_readers()

    def _reset_readers(self) -> None:
        if not self.config.get("enabled", True):
            return
        self.start()
        self._gate.reset()
        with self._refresh_lock, self._lock:
            for worker in self._workers:
                if isinstance(worker.get('status'), dict) and 'prepare_gen' in worker['status']:
                    worker['last_prepare_gen'] = max(
                        int(worker.get('last_prepare_gen', 0)),
                        int(worker['status']['prepare_gen']),
                    )
                while True:
                    try:
                        drained = worker['status_queue'].get_nowait()
                    except queue.Empty:
                        break
                    if isinstance(drained, dict) and 'prepare_gen' in drained:
                        worker['last_prepare_gen'] = max(
                            int(worker.get('last_prepare_gen', 0)),
                            int(drained['prepare_gen']),
                        )
                worker['expected_prepare_gen'] = int(worker.get('last_prepare_gen', 0)) + 1
                worker['status'] = {'state': 'starting', 'pid': getattr(worker['process'], 'pid', None)}
                worker['ready'].clear()
                worker['reset'].set()
            self._status.update(
                received=0,
                recorded=0,
                throttled=0,
                rejected=0,
                serialization_errors=0,
                preroll_recorded=0,
                topic_health={},
            )
        prepare_timeout = self._resolve_prepare_timeout_sec()
        deadline = time.monotonic() + prepare_timeout
        for worker in self._workers:
            if not worker['ready'].wait(timeout=max(0., deadline - time.monotonic())):
                self._refresh_status()
                error = self._status.get('error')
                raise TimeoutError(
                    f"ROS {worker['name']} recording subscriptions did not become ready within {prepare_timeout:g} seconds"
                    + (f": {error}" if error else '')
                )
            with self._refresh_lock:
                worker['last_prepare_gen'] = max(
                    int(worker.get('last_prepare_gen', 0)),
                    int(worker.get('expected_prepare_gen', 0)),
                )
        self._refresh_status()

    def _resolve_prepare_timeout_sec(self) -> float:
        raw = self.config.get("prepare_ready_timeout_sec")
        if raw is None or raw == "":
            raw = os.environ.get("HC_RECORDING_PREPARE_TIMEOUT_SEC", "").strip()
            if not raw:
                return _DEFAULT_PREPARE_READY_TIMEOUT_SEC
        if isinstance(raw, bool):
            return _DEFAULT_PREPARE_READY_TIMEOUT_SEC
        try:
            value = float(raw)
        except (TypeError, ValueError):
            return _DEFAULT_PREPARE_READY_TIMEOUT_SEC
        if not math.isfinite(value) or value <= 0.0:
            return _DEFAULT_PREPARE_READY_TIMEOUT_SEC
        return value

    def _resolve_ready_timeout_sec(self, override: float | None = None) -> float:
        if override is not None:
            return max(0.0, float(override))
        raw = self.config.get("startup_ready_timeout_sec")
        if raw is None:
            raw = os.environ.get("HC_RECORDING_READY_TIMEOUT_SEC", "0.5")
        try:
            return max(0.0, float(raw))
        except (TypeError, ValueError):
            return 0.5

    def wait_for_required_topics(
        self,
        required_topics: list[str] | set[str] | tuple[str, ...] | None = None,
        *,
        timeout: float | None = None,
        poll_interval: float = 0.02,
    ) -> dict[str, Any]:
        """Wait boundedly for all required recording topics to receive at least one frame."""
        if required_topics is None:
            required = [
                str(item["topic"])
                for item in self.subscriptions
                if not item.get("optional", False) and not item.get("ordinary_public", False)
            ]
        else:
            required = list(dict.fromkeys(str(t) for t in required_topics))

        timeout_sec = self._resolve_ready_timeout_sec(timeout)
        if not required:
            return {
                "ready": True,
                "waited_sec": 0.0,
                "timeout_sec": timeout_sec,
                "required_count": 0,
                "ready_topics": [],
                "missing_topics": [],
                "reason": "",
            }

        start = time.monotonic()
        deadline = start + timeout_sec
        step = max(0.005, float(poll_interval))
        while True:
            health = self.get_topic_health()
            ready, missing = evaluate_required_topics_readiness(required, health)
            now = time.monotonic()
            if not missing or now >= deadline:
                waited = round(max(0.0, now - start), 3)
                reason = (
                    ""
                    if not missing
                    else f"录制启动就绪等待超时 ({timeout_sec:.2f}s)，以下必选话题未收到首帧: {', '.join(missing)}"
                )
                return {
                    "ready": not missing,
                    "waited_sec": waited,
                    "timeout_sec": timeout_sec,
                    "required_count": len(required),
                    "ready_topics": ready,
                    "missing_topics": missing,
                    "reason": reason,
                }
            time.sleep(min(step, max(0.0, deadline - now)))

    def _handle_message(
        self,
        raw_data: bytes,
        *,
        topic: str,
        msg_type: str,
        max_hz: float,
    ) -> None:
        """Exercise immediate live CDR ingress; pre-roll runs in the child."""
        if not self.recorder.is_recording():
            return
        now = time.monotonic()
        with self._lock:
            self._status["received"] += 1
            if not isinstance(raw_data, bytes):
                self._status["serialization_errors"] += 1
                return
            event = {
                "kind": "ros_message",
                "topic": topic,
                "msg_type": msg_type,
                "_raw": raw_data,
                "stamp_ns": time.time_ns(),
            }
            if not admit_event(event, now, max_hz, self._capture_window, self._gate, self._status):
                return
        accepted = self.recorder.record(event)
        with self._lock:
            self._status["recorded" if accepted else "rejected"] += 1
