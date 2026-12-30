"""Correction windows or full sessions using TopicRecorder and TaskRecorder.

Writers and subscriptions live before AUTO. The ownership callback only claims
a prepared slot and publishes an ordered boundary; normal close never joins a
writer, starts a process, scans a directory or waits for an encoder.
"""
from collections import deque
import copy
from dataclasses import asdict
from datetime import datetime, timezone
import json
import multiprocessing as mp
import os
from pathlib import Path
import queue
from functools import partial
import shutil
import threading
import time
import uuid

from .topic_recorder import TopicRecorder, enqueue_record
from .x1_recording import X1_JOINT_CONTRACT_KEY
from .ros_recording_executor import _CDR_HEADER_TYPES, recording_inputs, recording_subscriptions, _put_latest
import struct


def _cdr_header_stamp_ns(raw_data, msg_type: str):
    """Fast-path CDR1 std_msgs/Header timestamp extraction without Python deserialization."""
    if msg_type not in _CDR_HEADER_TYPES or raw_data is None or len(raw_data) < 12:
        return None
    view = memoryview(raw_data)
    if view[0] != 0 or view[1] not in (0, 1):
        return None
    sec, nano = struct.unpack_from('<iI' if view[1] == 1 else '>iI', view, 4)
    if sec < 0 or nano >= 1_000_000_000:
        return None
    return sec * 1_000_000_000 + nano


class SessionRouter:
    """One continuous capture, with explicit human-control intervals."""
    def __init__(self, sink, bounds, metadata, *, late_ns):
        self.sink, self.bounds, self.late_ns = sink, bounds, late_ns
        self.metadata = metadata
        self.windows = {'session': True}
        self.interventions = {}
        self.counts = {}
        self.rejected_time = self.bytes = self.rejected = 0
        self.required_topics = ()
        self.max_age_ns = 250_000_000
        self.ending = False
        self._event('session_open', self.bounds(0)[0], **metadata)

    def _event(self, kind, stamp_ns, **fields):
        accepted = self.sink(dict(topic='/events/control/intervention', stamp_ns=stamp_ns,
            payload=dict(fields, kind=kind, capture_mode='full_session')))
        self.rejected += not accepted
        return accepted

    def open(self, event):
        self.interventions[event['key']] = dict(event)
        self._event('manual_open', event['start_ns'], **event)

    def close(self, event):
        interval = self.interventions.get(event['key'])
        if interval is not None:
            interval.update(event)
        self._event('manual_close', event['end_ns'], **event)

    def observe(self, topic, kind, raw, stamp_ns, received_ns, *, record_only=False, **_kwargs):
        # Match ordinary continuous recording: preserve every received sample,
        # including sources with missing/stale headers. Raw CDR keeps the header.
        stamp_ns = received_ns
        start, end = self.bounds(0)
        if stamp_ns < start or (end and stamp_ns >= end):
            return
        accepted = self.sink(dict(topic=topic, msg_type=kind, _raw=raw, stamp_ns=stamp_ns, record_only=record_only))
        self.counts[topic] = self.counts.get(topic, 0) + int(accepted)
        self.rejected += not accepted

    def action(self, evidence, _make_action):
        # Full sessions subscribe to the actual outputs, including native hands.
        # A human receipt is evidence, not a second published command.
        accepted = self.sink(dict(topic='/events/control/action_evidence',
            stamp_ns=evidence['stamp_ns'], payload=evidence))
        self.rejected += not accepted
        return accepted

    def finish_due(self, now_ns):
        start, end = self.bounds(0)
        if not self.ending or now_ns < end + self.late_ns or not self.windows:
            return []
        quality = dict(counts=self.counts, rejected=self.rejected,
                       grade='warning' if self.rejected else 'ok', outcome='unknown')
        session = dict(self.metadata, start_ns=start, end_ns=end,
                       interventions=list(self.interventions.values()))
        if not self._event('session_close', end, **session, quality=quality):
            quality.update(grade='warning', end_event_in_mcap=False)
        self.windows.clear()
        return [dict(slot=0, boundary=session, quality=quality)]


class WindowRouter:
    """Source-time routing, first-observation snapshots and bounded lateness."""
    def __init__(self, sinks, bounds, *, max_age_ns=250_000_000, late_ns=200_000_000,
                 cache_bytes=64*1024**2, long_gap_ns=200_000_000, required_topics=()):
        self.sinks, self.bounds = sinks, bounds
        self.max_age_ns, self.late_ns = max_age_ns, late_ns
        self.byte_limit, self.bytes = cache_bytes, 0
        self.long_gap_ns = long_gap_ns
        self.required_topics = tuple(required_topics)
        self.latest = {}
        self.cache = deque()
        self.windows = {}
        self.receive_seq = 0
        self.rejected_time = 0

    def open(self, event):
        window = dict(event, counts={}, last={}, max_gaps={}, invalid_ranges=[],
                      copied={}, action_count=0, last_action_seq=0, missing_actions=0,
                      first_action_ns=None, last_action_ns=None, rejected=0, action_ranges=[])
        self.windows[event['key']] = window
        window['start_event_saved'] = self.sinks[event['slot']]({'topic': '/events/control/intervention',
            'stamp_ns': event['start_ns'], 'payload': {**event, 'kind': 'manual_open'}})
        initial = {}
        start, end = self.bounds(event['slot'])
        for sample in self.cache:
            stamp = sample['stamp_ns']
            if stamp <= start and start-stamp <= self.max_age_ns:
                previous = initial.get(sample['topic'])
                if previous is None or previous['stamp_ns'] < stamp:
                    initial[sample['topic']] = sample
        for sample in initial.values():
            self._write_observation(window, sample, 'initial_observation', replay=True)
        for sample in self.cache:
            if start < sample['stamp_ns'] and (not end or sample['stamp_ns'] < end):
                self._write_observation(window, sample, 'in_window', replay=True)

    def close(self, event):
        window = self.windows.get(event['key'])
        if window is None:
            raise ValueError('close without an ordered open boundary')
        window.update(end_ns=event['end_ns'], end_reason=event['reason'], last_command_seq=event['last_command_seq'])

    def observe(self, topic, kind, raw, stamp_ns, received_ns, *, time_quality='source_header', size=None):
        self.receive_seq += 1
        if stamp_ns <= 0 or stamp_ns > received_ns or received_ns-stamp_ns > self.max_age_ns+self.late_ns:
            self.rejected_time += 1
            return
        size = len(raw) if size is None else size
        sample = dict(topic=topic, msg_type=kind, _raw=raw, stamp_ns=stamp_ns, _sample_bytes=size,
                      received_ns=received_ns, receive_sequence=self.receive_seq, time_quality=time_quality)
        if size <= self.byte_limit:
            while self.cache and (self.bytes+size > self.byte_limit or
                    received_ns-self.cache[0]['received_ns'] > self.max_age_ns+self.late_ns):
                evicted = self.cache.popleft()
                self.bytes -= evicted['_sample_bytes']
            self.cache.append(sample)
            self.bytes += size
        for window in tuple(self.windows.values()):
            start, end = self.bounds(window['slot'])
            if start <= stamp_ns and (not end or stamp_ns < end) and (not end or received_ns <= end+self.late_ns):
                self._write_observation(window, sample, 'in_window')

    def _write_observation(self, window, sample, role, *, replay=False):
        topic, stamp = sample['topic'], sample['stamp_ns']
        if not replay and sample['receive_sequence'] <= window['copied'].get(topic, -1):
            return
        window['copied'][topic] = max(sample['receive_sequence'], window['copied'].get(topic, -1))
        accepted = self.sinks[window['slot']]({**sample, '_provenance': dict(
            topic=topic, role=role, source_stamp_ns=stamp, received_ns=sample['received_ns'],
            time_quality=sample['time_quality'], key=window['key'])})
        window['counts'][topic] = window['counts'].get(topic, 0)+int(accepted)
        window['rejected'] += not accepted
        if not accepted:
            return
        previous = window['last'].get(topic, window['start_ns'])
        if previous is not None:
            gap = max(0, stamp-previous)
            window['max_gaps'][topic] = max(gap, window['max_gaps'].get(topic, 0))
            if gap > self.long_gap_ns and len(window['invalid_ranges']) < 1024:
                window['invalid_ranges'].append(dict(topic=topic, start_ns=previous, end_ns=stamp, reason='long_source_gap'))
        window['last'][topic] = max(stamp, window['last'].get(topic, stamp))

    def action(self, evidence, make_action):
        window = self.windows.get(evidence['key'])
        if window is None:
            return False
        start, end = self.bounds(window['slot'])
        stamp, sequence = evidence['stamp_ns'], evidence['command_seq']
        if (evidence.get('control_source', evidence.get('source')) != 'vr' or
                not evidence.get('intervention') or stamp < start or (end and stamp >= end) or
                type(sequence) is not int or sequence < 1 or
                sequence > window.get('last_command_seq', sequence)):
            return False
        ranges = window['action_ranges']
        if any(lo <= sequence <= hi for lo, hi in ranges):
            return False
        ranges.append((sequence, sequence))
        merged = []
        for lo, hi in sorted(ranges):
            if merged and lo <= merged[-1][1]+1:
                merged[-1] = (merged[-1][0], max(hi, merged[-1][1]))
            else:
                merged.append((lo, hi))
        if len(merged) > 1024:
            ranges.pop()
            window['rejected'] += 1
            return False
        window['action_ranges'] = merged
        window['last_action_seq'] = max(sequence, window['last_action_seq'])
        window['action_count'] += 1
        window['first_action_ns'] = min(window['first_action_ns'] or stamp, stamp)
        window['last_action_ns'] = max(window['last_action_ns'] or stamp, stamp)
        accepted = self.sinks[window['slot']]({'topic': '/events/control/action_evidence',
            'stamp_ns': stamp, 'payload': evidence})
        accepted = make_action(window['slot'], evidence) and accepted
        window['rejected'] += not accepted
        return accepted

    def finish_due(self, now_ns):
        completed = []
        for key, window in tuple(self.windows.items()):
            if 'end_ns' not in window or now_ns < window['end_ns']+self.late_ns:
                continue
            missing_topics = [topic for topic in self.required_topics if not window['counts'].get(topic)]
            for topic in set(window['last']) | set(self.required_topics):
                previous = window['last'].get(topic, window['start_ns'])
                gap = max(0, window['end_ns']-previous)
                window['max_gaps'][topic] = max(gap, window['max_gaps'].get(topic, 0))
                if (gap > self.long_gap_ns or topic in missing_topics) and len(window['invalid_ranges']) < 1024:
                    window['invalid_ranges'].append(dict(topic=topic, start_ns=previous,
                        end_ns=window['end_ns'], reason='missing_source' if topic in missing_topics else 'long_tail_gap'))
            missing = max(0, window['last_command_seq']-window['action_count'])
            quality = dict(action_received=window['action_count'], action_emitted=window['last_command_seq'],
                missing_actions=missing, rejected=window['rejected'], counts=window['counts'],
                first_action_ns=window['first_action_ns'], last_action_ns=window['last_action_ns'],
                max_gap_ns=window['max_gaps'], invalid_ranges=window['invalid_ranges'], missing_topics=missing_topics,
                grade='review' if not window['action_count'] else 'warning' if missing or window['rejected'] or window['invalid_ranges'] else 'ok',
                source_frame_counter='unavailable; coverage uses source timestamps', outcome='unknown')
            quality['start_event_saved'] = window['start_event_saved']
            if not window['start_event_saved']:
                quality['grade'] = 'warning' if window['action_count'] else 'review'
            boundary = {k:window[k] for k in ('key', 'start_ns', 'end_ns', 'end_reason', 'last_command_seq')}
            if not self.sinks[window['slot']]({'topic': '/events/control/intervention',
                    'stamp_ns': window['end_ns'], 'payload': dict(boundary, kind='manual_close', quality=quality)}):
                # End metadata is also returned out-of-band and persisted by
                # TaskRecorder; a saturated data queue cannot erase it.
                quality['end_event_in_mcap'] = False
                quality['grade'] = 'warning' if window['action_count'] else 'review'
            else:
                quality['end_event_in_mcap'] = True
            completed.append(dict(slot=window['slot'], key=key, boundary=boundary, quality=quality))
            del self.windows[key]
        return completed


def correction_action_event(evidence, hand_names):
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState
    from .recording_cdr import trim_joint_state_cdr
    topic = evidence.get('command_topic', '/action/joint_states')
    if 'command_topic' in evidence:
        import math
        positions = evidence.get('positions') or ()
        names = tuple(evidence.get('names') or ())
        if (not isinstance(topic, str) or topic not in hand_names or names != hand_names[topic]
                or len(positions) != len(names) or not all(type(x) in (float, int) and math.isfinite(x) for x in positions)
                or type(evidence.get('command_stamp_ns')) is not int or evidence['command_stamp_ns'] <= 0):
            return None
    # Admission uses the ownership event time. A hand payload retains the source
    # header that was actually passed to its driver.
    stamp = evidence['command_stamp_ns'] if topic in hand_names else evidence['stamp_ns']
    msg = JointState(name=evidence['names'], position=evidence['positions'])
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    return dict(topic=topic, msg_type='sensor_msgs/msg/JointState', _raw=trim_joint_state_cdr(bytes(serialize_message(msg))),
                stamp_ns=evidence['stamp_ns'], _provenance=dict(key=evidence['key'],
                command_seq=evidence['command_seq'], action_boundary='hc_final'))


def _resolve_parent_guard():
    parent = None
    try:
        parent = mp.parent_process()
    except Exception:
        parent = None
    return parent, os.getppid()


def _parent_exited(parent, initial_ppid: int) -> bool:
    if parent is not None:
        try:
            if not parent.is_alive():
                return True
        except Exception:
            return True
    if initial_ppid > 1 and os.getppid() != initial_ppid:
        return True
    return False


def _capture_process(config, resources, shared_bounds, boundaries, actions, completed, health, stopped):
    import fcntl
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from ..robot.robot_api import RobotApiProfile, SERVO_J_COMMANDED_STATE
    from ..control.ros_executor import create_single_threaded_executor, reset_executor_iterator
    from ..control.ros_qos import recording_subscription_qos
    context = Context()
    node = executor = None
    try:
        domain_id = int(config.get('domain_id', 14))
        with open('/tmp/hc_fastrtps_participant.lock', 'a+') as _participant_lock:
            fcntl.flock(_participant_lock.fileno(), fcntl.LOCK_EX)
            rclpy.init(args=[], context=context, domain_id=domain_id)
            node = rclpy.create_node(
                'hc_correction_capture',
                context=context,
                enable_rosout=False,
                start_parameter_services=False,
            )
        executor = create_single_threaded_executor(SingleThreadedExecutor, context=context)
        executor.add_node(node)
        options = config.get('recording', {}).get('corrections', {})
        full_session = config.get('capture_mode') == 'full_session'
        bounds = lambda slot: tuple(shared_bounds[slot*2:slot*2+2])
        if full_session:
            router = SessionRouter(lambda event: enqueue_record(resources[0], event), bounds,
                config.get('session_metadata', {}), late_ns=int(options.get('late_message_sec', .2)*1e9))
        else:
            router = WindowRouter([lambda event, resource=resource: enqueue_record(resource, event) for resource in resources],
                bounds, max_age_ns=int(options.get('observation_max_age_sec', .25)*1e9),
                late_ns=int(options.get('late_message_sec', .2)*1e9),
                cache_bytes=int(options.get('observation_cache_bytes', 64*1024**2)),
                long_gap_ns=int(options.get('long_gap_sec', .2)*1e9))
        observations = [item for item in recording_subscriptions(config, include_public=False)
                         if not item['topic'].startswith(('/action/', '/control/', '/events/', '/status/'))
                         and item['type'].startswith(('sensor_msgs/', 'geometry_msgs/'))]
        subscriptions = recording_subscriptions(config, include_public=False) if full_session else observations
        grip_topic = config.get('grip_targets')
        if grip_topic:
            logical = next((item for item in recording_subscriptions(config) if item['topic'] == grip_topic), None)
            if logical and not any(item['topic'] == grip_topic for item in subscriptions):
                subscriptions.append(logical)
        hand_names = {}
        if config.get('robot_api_profile') and grip_topic:
            profile = RobotApiProfile(config['robot_api_profile'])
            for group, grip in profile.binary_grips.items():
                topic = profile.teleop['grippers'][group.removesuffix('_hand')]['finger_topic']
                hand_names[topic] = grip.command_names
            if full_session:
                existing = {item['topic'] for item in subscriptions}
                for topic in (*hand_names, SERVO_J_COMMANDED_STATE):
                    if topic not in existing:
                        subscriptions.append(dict(topic=topic, type='sensor_msgs/msg/JointState'))
        if full_session:
            for topic in ('/status/control/ownership', '/events/control/intervention'):
                if not any(item['topic'] == topic for item in subscriptions):
                    subscriptions.append(dict(topic=topic, type='std_msgs/msg/String'))
        router.max_age_ns = int(options.get('observation_max_age_sec', .25)*1e9)
        router.required_topics = tuple(item['topic'] for item in observations if item.get('required', True))
        seen = {}
        handles = []

        def commands():
            while True:
                try:
                    event = boundaries.get_nowait()
                except queue.Empty:
                    break
                if event['op'] == 'finish':
                    router.ending = True
                else:
                    (router.open if event['op'] == 'open' else router.close)(event)

        received_total = 0
        for item in subscriptions:
            msg_type = item['type']
            cls = get_message(msg_type)
            headerless_std = msg_type.startswith('std_msgs/') and msg_type != 'std_msgs/msg/Header'
            def receive(raw, item=item, msg_type=msg_type, cls=cls, headerless_std=headerless_std, *, record_only=False):
                nonlocal received_total
                received_total += 1
                commands()
                received = node.get_clock().now().nanoseconds
                raw_bytes = raw if isinstance(raw, bytes) else bytes(raw)
                if headerless_std:
                    stamp = 0
                else:
                    stamp = _cdr_header_stamp_ns(raw_bytes, msg_type)
                    if stamp is None:
                        message = deserialize_message(raw_bytes, cls)
                        header = getattr(message, 'header', None)
                        stamp = header.stamp.sec*1_000_000_000+header.stamp.nanosec if header else 0
                seen[item['topic']] = dict(stamp_ns=stamp, received_ns=received)
                if full_session:
                    router.observe(item['topic'], msg_type, raw_bytes, stamp, received, record_only=record_only)
                else:
                    router.observe(item['topic'], msg_type, raw_bytes, stamp, received)
            for source in recording_inputs(item['topic'], config):
                callback = partial(receive, record_only=source != item['topic'])
                handles.append(node.create_subscription(cls, source, callback, recording_subscription_qos(item), raw=True))

        def make_action(slot, evidence):
            event = correction_action_event(evidence, hand_names)
            return event is not None and enqueue_record(resources[slot], event)

        last_health = 0.
        parent_proc, initial_ppid = _resolve_parent_guard()
        last_parent_check = time.monotonic()
        while not stopped.is_set() or router.windows:
            now_mono = time.monotonic()
            if now_mono - last_parent_check >= .25:
                last_parent_check = now_mono
                if _parent_exited(parent_proc, initial_ppid):
                    break
            commands()
            while True:
                try:
                    router.action(actions.get_nowait(), make_action)
                except queue.Empty:
                    break
            before = received_total
            executor.spin_once(timeout_sec=.005)
            if received_total != before or getattr(executor, '_cb_iter', None) is not None:
                for _ in range(128):
                    if stopped.is_set() and not router.windows:
                        break
                    step_before = received_total
                    executor.spin_once(timeout_sec=0.0)
                    if received_total == step_before and getattr(executor, '_cb_iter', None) is None:
                        break
            while True:
                try:
                    router.action(actions.get_nowait(), make_action)
                except queue.Empty:
                    break
            now = node.get_clock().now().nanoseconds
            for result in router.finish_due(now):
                completed.put(result)
            if time.monotonic()-last_health >= .05:
                required = router.required_topics
                issues = [topic for topic in required if topic not in seen or
                          not 0 <= now-seen[topic]['stamp_ns'] <= router.max_age_ns]
                _put_latest(health, dict(ready=bool(required) and not issues, issues=issues,
                    seen=seen, state='running', stamp_ns=now, monotonic_ns=time.monotonic_ns(), cache_bytes=router.bytes,
                    time_rejected=router.rejected_time))
                last_health = time.monotonic()
    except Exception as exc:
        _put_latest(health, dict(ready=False, state='error', error=str(exc)))
    finally:
        if executor:
            reset_executor_iterator(executor)
            executor.shutdown()
        if node:
            node.destroy_node()
        context.try_shutdown()


class CorrectionSession:
    def __init__(self, service, metadata, capture_mode='corrections_only'):
        if capture_mode not in ('corrections_only', 'full_session'):
            raise ValueError('capture_mode must be corrections_only or full_session')
        self.capture_mode = capture_mode
        self.full_session = capture_mode == 'full_session'
        self.service, self.metadata = service, copy.deepcopy(metadata)
        # DAgger records ownership-selected commands under its own capture mode.
        self.metadata.pop(X1_JOINT_CONTRACT_KEY, None)
        self.task_managed = hasattr(service, 'platform')
        self.jobs = {}
        self.selection = copy.deepcopy(service.platform.recording_selection()) if self.task_managed else None
        if self.selection: self.selection.pop('request_id', None)
        self.config = service.config.get('corrections', {})
        self.count = int(self.config.get('prepared_slots', 4))
        if not 2 <= self.count <= 16:
            raise ValueError('corrections.prepared_slots must be between 2 and 16')
        if self.full_session:
            self.count = 1
        self.mp = mp.get_context('spawn')
        self.bounds = self.mp.Array('q', self.count*2)
        self.boundaries = self.mp.Queue(maxsize=256 if self.full_session else self.count*2+1)
        self.actions = self.mp.Queue(maxsize=int(self.config.get('action_queue_items', 4096)))
        self.completed = self.mp.Queue(maxsize=self.count)
        self.health = self.mp.Queue(maxsize=4)
        self.stopped = self.mp.Event()
        self.lock = threading.RLock()
        self.slots, self.prepared = [], deque()
        self.active = None
        self.manual_token = None
        self.state = 'PREPARING'
        self.error = ''
        self.source_health = {}
        self.process = None
        self.closing = False
        self.registry_events = deque()
        self.worker = threading.Thread(target=self._monitor, name='correction-slots', daemon=True)

    def prepare(self):
        self.service.directory.mkdir(parents=True, exist_ok=True)
        if self.service.config.get('derive_action_from_next_state', False):
            raise ValueError('corrections cannot derive actions from the next state')
        for index in range(self.count):
            recorder = TopicRecorder({**self.service.config, 'reuse_writer_process': True,
                'action_sources': [],
                # Slot writers do not recover or publish the ordinary recorder's
                # legacy artifact jobs; TaskRecorder owns this entire session.
                'upload_job_state_dir': str(self.service.directory/'.correction-slots'/str(index)),
                'queue_bytes': int(self.config.get('total_queue_bytes', 256*1024**2))//self.count}, self.service.config_dir)
            # TaskRecorder owns preparation, sealing and uploading. Standalone
            # captures remain local too; an unclaimed warm slot is not an artifact.
            recorder.task_managed = True
            recorder.takeovers = self.service.takeovers
            self.slots.append(dict(recorder=recorder, job=None, state='preparing'))
            self._prepare_slot(index)
        if self.full_session:
            self.prepared.clear()
            stamp = time.time_ns()
            self.bounds[0:2] = [stamp, 0]
            if self.service.takeovers:
                self.service.takeovers.begin(self.slots[0]['job']['path'], stamp)
            self.slots[0]['state'] = 'capturing'
            self.slots[0]['job'].update(state='recording', capture_state='capturing',
                started_at=datetime.fromtimestamp(stamp/1e9, timezone.utc).isoformat())
            self.active = (0, None)
            self.state = 'CAPTURING'
            self._save(copy.deepcopy(self.slots[0]['job']))
        config = copy.deepcopy(self.service.ros_config)
        config['recording'] = copy.deepcopy(self.service.config)
        config['capture_mode'] = self.capture_mode
        config['session_metadata'] = self.metadata
        self.process = self.mp.Process(target=_capture_process,
            args=(config, [slot['recorder'].ipc_resources() for slot in self.slots], self.bounds,
                  self.boundaries, self.actions, self.completed, self.health, self.stopped),
            name='correction-capture', daemon=True)
        self.process.start()
        self.worker.start()

    def _prepare_slot(self, index):
        pending = len(self.service.pending) if self.task_managed else 0
        if pending >= self.service.config.get('max_pending_jobs', 8):
            if self.process is None:
                raise ValueError('wait for pending recordings before preparing corrections')
            self.slots[index]['state'] = 'waiting'
            return
        if shutil.disk_usage(self.service.directory).free < self.service.config.get('min_free_bytes', 268435456):
            raise RuntimeError('insufficient space to prepare correction slot')
        ident = uuid.uuid4().hex
        metadata = {**self.metadata, 'capture_mode': self.capture_mode, 'outcome': 'unknown'}
        slot = self.slots[index]
        filename = ident+('_session.mcap' if self.full_session else '_correction.mcap')
        if self.task_managed:
            self.service.start(filename, metadata, selection=self.selection, _prepared_writer=slot['recorder'])
            job = next(job for job in self.service.jobs.values() if job['chosen_filename'] == filename)
        else:
            path = slot['recorder'].start(filename, {**metadata, 'recording_id': ident})
            job = dict(recording_id=ident, path=path, metadata=metadata, state='armed',
                       format=slot['recorder'].save_format, started_at=None, ended_at=None,
                       video_fps=slot['recorder'].lerobot_fps, binding=None)
        with self.lock:
            slot.update(job=job, state='prepared')
            self.prepared.append(index)

    def _save(self, job):
        current = self.jobs.get(job['recording_id'], {})
        if (current.get('capture_state') in {'source_complete', 'failed'} and
                job.get('capture_state') in {'capturing', 'draining'}):
            return  # A delayed lifecycle notification cannot reopen a closed file.
        self.jobs[job['recording_id']] = job
        if self.task_managed:
            with self.service.lock:
                self.service.jobs[job['recording_id']] = job
                self.service.save(job)

    def open(self, token, stamp_ns):
        with self.lock:
            if self.full_session:
                if self.closing or self.active is None or self.manual_token is not None:
                    raise RuntimeError('session capture is not available')
                self.boundaries.put_nowait(dict(op='open', key=token.key(), start_ns=stamp_ns, **asdict(token)))
                self.manual_token = token
                return self.slots[0]['job']['recording_id']
            if self.closing or self.active is not None or not self.prepared:
                raise RuntimeError('no prepared correction slot available')
            index = self.prepared.popleft()
            slot = self.slots[index]
            if slot['recorder'] is not None and not slot['recorder']._process.is_alive():
                raise RuntimeError('prepared correction writer exited')
            event = dict(op='open', slot=index, key=token.key(), start_ns=stamp_ns, **asdict(token))
            self.bounds[index*2:index*2+2] = [stamp_ns, 0]
            self.boundaries.put_nowait(event)
            slot['job']['metadata'].update(asdict(token))
            slot['job'].update(state='recording', capture_state='capturing', started_at=datetime.fromtimestamp(stamp_ns/1e9, timezone.utc).isoformat())
            slot['state'] = 'capturing'
            if self.service.takeovers:
                self.service.takeovers.begin(slot['job']['path'], stamp_ns, token.intervention_id)
            self.active = (index, token)
            self.registry_events.append(copy.deepcopy(slot['job']))
            self.state = 'CAPTURING'
            return slot['job']['recording_id']

    def close(self, token, stamp_ns, last_command_seq, reason):
        with self.lock:
            if self.full_session:
                if self.manual_token != token:
                    return
                self.boundaries.put_nowait(dict(op='close', key=token.key(), end_ns=stamp_ns,
                    last_command_seq=last_command_seq, reason=reason))
                self.manual_token = None
                return
            if self.active is None or self.active[1] != token:
                return
            index = self.active[0]
            self.bounds[index*2+1] = stamp_ns
            self.boundaries.put_nowait(dict(op='close', key=token.key(), end_ns=stamp_ns,
                last_command_seq=last_command_seq, reason=reason))
            slot = self.slots[index]
            slot['job'].update(state='stopping', capture_state='draining',
                ended_at=datetime.fromtimestamp(stamp_ns/1e9, timezone.utc).isoformat())
            slot['state'] = 'draining'
            self.registry_events.append(copy.deepcopy(slot['job']))
            self.active = None
            self.state = 'ARMED' if self.prepared else 'DEGRADED'

    def action(self, evidence):
        with self.lock:
            if self.active is None:
                return
            index, token = self.active
            if self.full_session:
                token = self.manual_token
                if token is None:
                    return
            if any(evidence.get(k) != v for k,v in asdict(token).items()):
                return
            try:
                self.actions.put_nowait({**evidence, 'key': token.key()})
            except queue.Full:
                job = self.slots[index]['job']
                job['action_queue_dropped'] = job.get('action_queue_dropped', 0)+1

    def status(self):
        with self.lock:
            available = bool(self.active) if self.full_session else bool(self.prepared)
            ready = (not self.closing and available and self.source_health.get('ready', False)
                     and 0 <= time.monotonic_ns()-self.source_health.get('monotonic_ns', 0) <= 1_000_000_000
                     and self.process is not None and self.process.is_alive() and not self.error)
            state = self.state if self.active or self.closing else 'ARMED' if ready else 'PREPARING' if not self.error else 'DEGRADED'
            return dict(state=state, ready=ready, capture_mode=self.capture_mode,
                        prepared_slots=len(self.prepared), error=self.error,
                        sources=copy.deepcopy(self.source_health),
                        active=copy.deepcopy(self.slots[self.active[0]]['job']) if self.active else None)

    def _monitor(self):
        try:
            while not self.closing or any(slot['state'] in {'capturing', 'draining'} for slot in self.slots):
                if not self.closing:
                    for index, slot in enumerate(self.slots):
                        if slot['state'] == 'waiting':
                            self._prepare_slot(index)
                while True:
                    try:
                        self.source_health = self.health.get_nowait()
                        if self.source_health.get('state') == 'error':
                            raise RuntimeError(self.source_health['error'])
                    except queue.Empty:
                        break
                with self.lock:
                    changes = list(self.registry_events)
                    self.registry_events.clear()
                for job in changes:
                    self._save(job)
                try:
                    result = self.completed.get(timeout=.02)
                except queue.Empty:
                    if self.process and not self.process.is_alive():
                        raise RuntimeError('correction receiver exited before shutdown')
                    continue
                index = result['slot']
                slot, job = self.slots[index], self.slots[index]['job']
                job['quality'] = result['quality']
                metadata_key = 'session' if self.full_session else 'correction'
                job['metadata'][metadata_key] = {**result['boundary'], 'quality': result['quality']}
                # The exporter started by stop() must see immutable correction
                # bounds before reading the closed MCAP.
                from .artifact_state import atomic_json
                atomic_json(Path(job['path']).with_suffix('.'+metadata_key+'.json'),
                    {**job['metadata'][metadata_key], 'capture_mode': self.capture_mode,
                     'outcome': 'unknown', **({} if self.full_session else {'intervention': True})})
                writer = slot['recorder'].stop()
                if writer.get('error') or writer['messages'] != writer['accepted']:
                    job.update(capture_state='failed', state='interrupted', error=writer.get('error') or 'writer did not drain all accepted events')
                else:
                    job.update(capture_state='source_complete', state='finalizing', error=None)
                if self.task_managed:
                    saved = copy.deepcopy(job)
                    with self.service.lock:
                        self.service.jobs[job['recording_id']] = saved
                        self.service.save(saved)
                        if job['capture_state'] == 'source_complete':
                            self.service.submit(saved)
                    # Report source completion only after finalization is queued.
                    self.jobs[job['recording_id']] = saved
                else:
                    if job['capture_state'] == 'source_complete':
                        if job['format'] == 'mcap_mp4':
                            from .video_bundle import prepare
                            bundle_dir = self.service.directory/'bundles'/Path(job['path']).stem
                            prepare(job['path'], bundle_dir, job)
                            storage_monitor = getattr(self.service, 'storage_monitor', None)
                            if storage_monitor is not None:
                                try:
                                    storage_monitor.handle_bundle_committed(
                                        job['path'],
                                        bundle_dir=bundle_dir,
                                        expected_recording_id=job.get('recording_id'),
                                    )
                                except Exception:
                                    pass
                        job['state'] = 'ready'
                    self._save(copy.deepcopy(job))
                slot['state'] = 'complete'
                if not self.closing and not self.full_session:
                    self._prepare_slot(index)
        except Exception as exc:
            self.error, self.state = str(exc), 'DEGRADED'
            for slot in self.slots:
                if slot['state'] in {'capturing', 'draining'}:
                    slot['job'].update(capture_state='failed', state='interrupted', error=self.error)
                    self._save(copy.deepcopy(slot['job']))

    def stop(self, *, force: bool = False):
        interrupted_jobs = []
        with self.lock:
            if (self.manual_token if self.full_session else self.active):
                if not force:
                    raise ValueError('revoke manual control before stopping correction capture')
                self.manual_token = None
                self.active = None
                for slot in self.slots:
                    if slot['state'] in {'capturing', 'draining'}:
                        slot['state'] = 'interrupted'
                        job = slot.get('job')
                        if isinstance(job, dict):
                            job.update(
                                capture_state='failed',
                                state='interrupted',
                                error='correction capture force-stopped during shutdown',
                            )
                            interrupted_jobs.append(copy.deepcopy(job))
            if self.full_session and self.active:
                stamp = time.time_ns()
                self.bounds[1] = stamp
                try:
                    self.boundaries.put_nowait(dict(op='finish'))
                except queue.Full:
                    pass
                self.slots[0]['state'] = 'draining'
                self.slots[0]['job'].update(state='stopping', capture_state='draining',
                    ended_at=datetime.fromtimestamp(stamp/1e9, timezone.utc).isoformat())
                self.active = None
            self.closing, self.state = True, 'STOPPED'
        for job in interrupted_jobs:
            try:
                self._save(job)
            except Exception:
                pass
        if force:
            self.stopped.set()
        if self.worker.ident is not None:
            self.worker.join(timeout=5.0 if force else None)
        self.stopped.set()
        if self.process:
            self.process.join(timeout=5.)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=2.)
            if self.process.is_alive() and hasattr(self.process, 'kill'):
                self.process.kill()
                self.process.join(timeout=1.)
        for slot in self.slots:
            writer = slot['recorder']
            # Empty preparation slots must never produce exports or uploads.
            if slot['state'] in {'preparing', 'prepared', 'waiting'}:
                writer.save_format = 'mcap'
            try:
                result = writer.stop(start_export=False) if force else writer.stop()
            except Exception:
                if not force:
                    raise
                result = {'messages': 0}
            job = slot['job']
            if job and slot['state'] in {'prepared', 'waiting'} and result['messages'] == 0:
                writer.path.unlink(missing_ok=True)
                if self.task_managed:
                    with self.service.lock:
                        self.service.jobs.pop(job['recording_id'], None)
                        (self.service.state_dir/(job['recording_id']+'.json')).unlink(missing_ok=True)
            try:
                writer.close_writer()
            except Exception:
                if not force:
                    raise
                proc = getattr(writer, '_process', None)
                if proc is not None and proc.is_alive():
                    try:
                        proc.terminate()
                        proc.join(timeout=1.0)
                        if proc.is_alive() and hasattr(proc, 'kill'):
                            proc.kill()
                            proc.join(timeout=1.0)
                    except Exception:
                        pass
            writer._artifacts.shutdown()
