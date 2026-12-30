"""Keep default QoS warnings off the control executor's entity scan.

Only existing default incompatible-QoS handlers move. Their native event,
callback, endpoint, and message QoS remain unchanged. Start before the owning
nodes spin; close before destroying any of their endpoints. Late-created
endpoints retain the normal owner-executor behaviour.
"""
from __future__ import annotations

import logging
import os
import threading
import time
import weakref

try:
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import (
        ExternalShutdownException, ShutdownException, SingleThreadedExecutor, TimeoutException,
    )
    from rclpy.node import Node
    from rclpy.qos_event import QoSEventHandler, QoSPublisherEventType, QoSSubscriptionEventType
    from .ros_executor import create_single_threaded_executor
except ImportError:  # Allow zero-ROS unit tests to exercise graph inspection/pruning with enabled=False.
    ReentrantCallbackGroup = None  # type: ignore[assignment,misc]
    ExternalShutdownException = ShutdownException = TimeoutException = RuntimeError  # type: ignore[assignment,misc]
    SingleThreadedExecutor = Node = QoSEventHandler = None  # type: ignore[assignment,misc]
    QoSPublisherEventType = QoSSubscriptionEventType = None  # type: ignore[assignment,misc]
    create_single_threaded_executor = None  # type: ignore[assignment]


def _discard_group_entity(group, entity):
    """Remove an entity reference from a CallbackGroup (ROS 2 Humble stores weakrefs in .entities)."""
    if group is None or entity is None:
        return
    remover = getattr(group, 'remove_entity', None)
    if callable(remover):
        try:
            remover(entity)
            return
        except Exception:
            pass
    entities = getattr(group, 'entities', None)
    if isinstance(entities, set):
        entities.discard(entity)
        try:
            entities.discard(weakref.ref(entity))
        except TypeError:
            pass


def _add_group_entity(group, entity):
    if group is None or entity is None:
        return
    adder = getattr(group, 'add_entity', None)
    if callable(adder):
        try:
            adder(entity)
        except Exception:
            pass


class QosEventObserver:
    def __init__(self, nodes, *, enabled=None, on_mismatch=None):
        self._nodes = tuple(nodes)
        self._enabled = enabled
        self._on_mismatch = on_mismatch
        self._observer = self._executor = self._thread = None
        self._entries = []
        self._handler_meta = {}
        self._mismatches = {}
        self._graph_mismatches = {}
        self._last_reported = {}
        self._owner_identities = []
        self._owner_topics = {}
        self._last_graph_scan = 0.0
        self._closing = False
        self._started = False
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._exec_lock = threading.Lock()
        self._state = dict(enabled=False, moved=0, moved_total=0, restored=0,
                           mismatch_total=0, mismatches=[],
                           error='', running=False, thread_alive=False, poll_interval_ms=100)

    def _update(self, **fields):
        with self._lock:
            self._state = {**self._state, **fields}

    @staticmethod
    def _is_default_incompatible(handler):
        if not isinstance(handler, QoSEventHandler):
            return False
        if handler.event_type not in (
                QoSPublisherEventType.RCL_PUBLISHER_OFFERED_INCOMPATIBLE_QOS,
                QoSSubscriptionEventType.RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS):
            return False
        callback = handler.callback
        return (getattr(callback, '__module__', '') == 'rclpy.qos_event' and
                getattr(callback, '__qualname__', '') in {
                    'PublisherEventCallbacks.create_event_handlers.<locals>._default_incompatible_qos_callback',
                    'SubscriptionEventCallbacks.create_event_handlers.<locals>._default_incompatible_qos_callback',
                })

    def status(self):
        # Status never waits for a native event callback or its logger.
        result = dict(self._state)
        result['thread_alive'] = self._thread is not None and self._thread.is_alive()
        return result

    def start(self):
        if self._started:
            return self._state['running']
        self._started = True
        try:
            enabled = self._enabled
            if enabled is None:
                value = os.environ.get('HC_QOS_EVENT_OBSERVER', '1').strip().lower()
                if value not in {'0', '1', 'false', 'true', 'off', 'on', 'no', 'yes'}:
                    raise ValueError('HC_QOS_EVENT_OBSERVER must be boolean')
                enabled = value in {'1', 'true', 'on', 'yes'}
            if enabled is not True:
                return False
            self._update(enabled=True)
            if not self._nodes:
                return False
            context = self._nodes[0].context
            if any(node.context is not context for node in self._nodes):
                raise ValueError('QoS observer nodes must share one ROS context')
            self._observer = Node(self._nodes[0].get_name()+'_qos_observer', context=context,
                                  enable_rosout=False, start_parameter_services=False)
            self._group = ReentrantCallbackGroup()
            self._executor = create_single_threaded_executor(SingleThreadedExecutor, context=context)
            self._executor.add_node(self._observer)
            owner_identities = []
            for owner in self._nodes:
                try:
                    owner_name = str(owner.get_name() or '').strip()
                except Exception:
                    owner_name = ''
                ns_fn = getattr(owner, 'get_namespace', None)
                try:
                    owner_ns = str(ns_fn() or '/').strip() if callable(ns_fn) else '/'
                except Exception:
                    owner_ns = '/'
                if owner_name:
                    owner_identities.append((owner_name, owner_ns or '/'))
                self._attach_owner_handlers(owner)
            self._owner_identities = owner_identities
            self._thread = threading.Thread(target=self._run,
                name='qos-event-observer', daemon=True)
            self._update(running=True)
            self._thread.start()
            return True
        except Exception as exc:
            self._update(error=str(exc), running=False)
            self._restore()
            self._dispose_observer()
            logging.getLogger(__name__).warning('QoS observer unavailable; original handlers retained: %s', exc)
            return False

    def _attach_owner_handlers(self, owner):
        attached = 0
        if self._observer is None:
            return 0
        pub_ids = {id(ep) for ep in owner.publishers}
        owner_topics: set[str] = set()
        for endpoint in (*owner.publishers, *owner.subscriptions):
            kind = 'publisher' if id(endpoint) in pub_ids else 'subscription'
            topic = str(getattr(endpoint, 'topic_name', '') or getattr(endpoint, 'topic', '') or '')
            if topic and topic not in {'/rosout', '/parameter_events'}:
                owner_topics.add(topic)
            try:
                node_name = str(owner.get_name())
            except Exception:
                node_name = ''
            for handler in endpoint.event_handlers:
                if not self._is_default_incompatible(handler):
                    continue
                if handler not in tuple(owner.waitables):
                    continue
                original_group = handler.callback_group
                owner.remove_waitable(handler)
                self._entries.append((owner, handler, original_group))
                ev_type = getattr(handler.event_type, 'name', str(handler.event_type))
                meta = {
                    'node': node_name,
                    'topic': topic,
                    'endpoint_kind': kind,
                    'event_type': str(ev_type),
                }
                _discard_group_entity(original_group, handler)
                handler.callback_group = self._group
                self._group.add_entity(handler)
                with self._exec_lock:
                    self._reset_executor_iterator_locked()
                    self._handler_meta[handler] = meta
                    self._observer.add_waitable(handler)
                attached += 1
        with self._lock:
            self._owner_topics[owner] = owner_topics
        self._update(moved=len(self._entries), moved_total=self._state['moved_total'] + attached)
        return attached

    def has_endpoint_handlers(self, owner, endpoint):
        """Return True if any QoS handler belonging to endpoint is still tracked by this observer."""
        handlers = set(getattr(endpoint, 'event_handlers', ()) or ())
        if not handlers:
            return False
        with self._lock:
            return any(
                entry_owner is owner and handler in handlers
                for entry_owner, handler, _ in self._entries
            )

    def _reset_executor_iterator_locked(self):
        """Close any suspended CachedWaitSetExecutor generator while holding _exec_lock."""
        if self._executor is None:
            return
        try:
            from .ros_executor import reset_executor_iterator

            reset_executor_iterator(self._executor)
            return
        except Exception:
            pass
        cb_iter = getattr(self._executor, '_cb_iter', None)
        if cb_iter is not None:
            try:
                cb_iter.close()
            except Exception:
                pass
            try:
                self._executor._cb_iter = None
            except Exception:
                pass
        for attr in ('_cached_wait_set', '_cached_counts'):
            if hasattr(self._executor, attr):
                try:
                    setattr(self._executor, attr, None)
                except Exception:
                    pass

    def detach_endpoint(self, owner, endpoint):
        """Restore moved QoS waitables to owner before destroying endpoint."""
        handlers = set(getattr(endpoint, 'event_handlers', ()) or ())
        if not handlers:
            return 0
        detached = 0
        detached_keys: set[tuple[str, str, str]] = set()
        with self._lock:
            kept = []
            for entry in self._entries:
                entry_owner, handler, original_group = entry
                if entry_owner is not owner or handler not in handlers:
                    kept.append(entry)
                    continue
                with self._exec_lock:
                    self._reset_executor_iterator_locked()
                    if self._observer is not None and handler in tuple(self._observer.waitables):
                        self._observer.remove_waitable(handler)
                    _discard_group_entity(self._group, handler)
                    handler._executor_event = False
                    handler.callback_group = original_group
                    _add_group_entity(original_group, handler)
                    if handler not in tuple(owner.waitables):
                        owner.add_waitable(handler)
                    popped_meta = self._handler_meta.pop(handler, None)
                    if popped_meta is not None:
                        detached_keys.add(
                            (
                                popped_meta['topic'],
                                popped_meta['endpoint_kind'],
                                popped_meta['event_type'],
                            )
                        )
                detached += 1
            if owner in self._owner_topics:
                try:
                    remaining_topics: set[str] = set()
                    for ep in (*getattr(owner, 'publishers', ()), *getattr(owner, 'subscriptions', ())):
                        if ep is endpoint:
                            continue
                        tname = str(getattr(ep, 'topic_name', '') or getattr(ep, 'topic', '') or '').strip()
                        if tname and tname not in {'/rosout', '/parameter_events'}:
                            remaining_topics.add(tname)
                    self._owner_topics[owner] = remaining_topics
                except Exception:
                    pass
            if detached:
                self._entries = kept
                with self._exec_lock:
                    active_keys = {
                        (m['topic'], m['endpoint_kind'], m['event_type'])
                        for m in self._handler_meta.values()
                    }
                pruned = False
                for key in detached_keys - active_keys:
                    if self._mismatches.pop(key, None) is not None:
                        pruned = True
                    self._last_reported.pop(key, None)
                if pruned:
                    self._publish_mismatches_locked()
                else:
                    self._update(moved=len(self._entries))
        return detached

    def _publish_mismatches_locked(self):
        merged = {}
        native_topics = set()
        for key, rec in self._mismatches.items():
            merged[key] = dict(rec)
            native_topics.add(rec.get('topic'))
        for key, rec in self._graph_mismatches.items():
            if key not in merged and rec.get('topic') not in native_topics:
                merged[key] = dict(rec)
        total = sum(int(item.get('count') or 0) for item in merged.values())
        snapshot = list(merged.values())
        self._update(
            moved=len(self._entries),
            mismatches=snapshot,
            mismatch_total=total,
        )

    @staticmethod
    def _is_graph_checked_native_mismatch(rec: dict) -> bool:
        """Return True only when the graph inspector checks this native mismatch's QoS policy."""
        policy = str(rec.get('last_policy_kind') or rec.get('policy_kind') or '').strip().upper()
        if policy:
            if '.' in policy:
                policy = policy.rsplit('.', 1)[-1]
            if policy.endswith('_QOS_POLICY'):
                policy = policy[:-len('_QOS_POLICY')]
            return policy in {'RELIABILITY', 'DURABILITY', 'LIVELINESS', 'UNKNOWN', 'INVALID'}
        event_type = str(rec.get('event_type') or '').upper()
        for non_graph in ('DEADLINE', 'LIFESPAN', 'OWNERSHIP'):
            if non_graph in event_type:
                return False
        return True

    def inspect_graph(self):
        """Non-intrusive ROS 2 Graph API QoS compatibility scan across owned nodes.

        When the dedicated `_observer` node is running, all graph RPCs execute on
        `_observer` (never touching control `owner` node or endpoint handles cross-thread).
        When called directly without a started observer, falls back to querying `self._nodes`.
        """
        from .qos_graph_inspector import (
            discover_node_topics_via_graph,
            inspect_node_qos_mismatches_with_scanned,
            qos_mismatch_key,
        )

        with self._lock:
            cached_topics: set[str] = set()
            for tset in self._owner_topics.values():
                cached_topics.update(tset)
            for rec in self._mismatches.values():
                tname = str(rec.get('topic') or '').strip()
                if tname:
                    cached_topics.add(tname)
            identities = list(self._owner_identities)

        found: dict[tuple[str, ...], dict] = {}
        scanned_topics: set[str] = set()
        graph_scanned = False
        has_observer = False
        with self._exec_lock:
            obs = self._observer
            if obs is not None:
                has_observer = True
                if (
                    callable(getattr(obs, 'get_publishers_info_by_topic', None))
                    and callable(getattr(obs, 'get_subscriptions_info_by_topic', None))
                ):
                    target_topics = set(cached_topics)
                    for node_name, node_ns in identities:
                        discovered = discover_node_topics_via_graph(obs, node_name, node_ns)
                        if discovered:
                            target_topics.update(discovered)
                    items, obs_scanned = inspect_node_qos_mismatches_with_scanned(
                        obs, topics=target_topics
                    )
                    scanned_topics.update(obs_scanned)
                    graph_scanned = bool(scanned_topics)
                    for item in items:
                        found[qos_mismatch_key(item)] = item

        if not has_observer:
            for owner in self._nodes:
                items, owner_scanned = inspect_node_qos_mismatches_with_scanned(owner)
                scanned_topics.update(owner_scanned)
                if owner_scanned:
                    graph_scanned = True
                for item in items:
                    found[qos_mismatch_key(item)] = item

        to_report = []
        now_mono = time.monotonic()
        now_wall = time.time()
        found_topics = {str(item.get('topic') or '') for item in found.values()}
        with self._lock:
            native_pruned = False
            if graph_scanned:
                for nkey, nrec in list(self._mismatches.items()):
                    ntopic = str(nrec.get('topic') or '')
                    last_mono = nrec.get('last_seen_mono')
                    if isinstance(last_mono, (int, float)):
                        age_s = now_mono - float(last_mono)
                    else:
                        age_s = now_wall - float(nrec.get('last_seen') or 0.0)
                    if (
                        ntopic
                        and ntopic in scanned_topics
                        and ntopic not in found_topics
                        and self._is_graph_checked_native_mismatch(nrec)
                        and age_s >= 2.5
                    ):
                        self._mismatches.pop(nkey, None)
                        self._last_reported.pop(nkey, None)
                        native_pruned = True
            native_topics = {rec.get('topic') for rec in self._mismatches.values()}
            changed = native_pruned or (set(found) != set(self._graph_mismatches))
            for stale_key in set(self._graph_mismatches) - set(found):
                self._last_reported.pop(stale_key, None)
            updated_graph = {}
            for key, item in found.items():
                prev = self._graph_mismatches.get(key)
                if prev is not None:
                    item['first_seen'] = prev.get('first_seen', item['first_seen'])
                    item['count'] = int(prev.get('count') or 1)
                updated_graph[key] = item
                if self._on_mismatch is not None and item.get('topic') not in native_topics:
                    last_rep = self._last_reported.get(key, -1e9)
                    if now_mono - last_rep >= 5.0:
                        self._last_reported[key] = now_mono
                        to_report.append(dict(item))
            self._graph_mismatches = updated_graph
            if changed or to_report:
                self._publish_mismatches_locked()
        for rec in to_report:
            try:
                self._on_mismatch(rec)
            except Exception:
                pass
        return list(found.values())

    def refresh(self):
        """Attach default incompatible-QoS handlers from newly created endpoints."""
        if self._closing or self._observer is None:
            return 0
        with self._lock:
            moved = 0
            for owner in self._nodes:
                moved += self._attach_owner_handlers(owner)
            return moved

    def _record_mismatch(self, entity, meta=None):
        with self._lock:
            if entity is not None:
                with self._exec_lock:
                    found = self._handler_meta.get(entity)
                    if found is None:
                        return False
                    if meta is None:
                        meta = dict(found)
            if not meta:
                return False
            key = (meta['topic'], meta['endpoint_kind'], meta['event_type'])
            now_wall = time.time()
            now_mono = time.monotonic()
            rec = self._mismatches.get(key)
            if rec is None:
                rec = {
                    **meta,
                    'count': 0,
                    'first_seen': now_wall,
                    'last_seen': now_wall,
                    'last_seen_mono': now_mono,
                }
                self._mismatches[key] = rec
            rec['count'] += 1
            rec['last_seen'] = now_wall
            rec['last_seen_mono'] = now_mono
            self._publish_mismatches_locked()
            callback = self._on_mismatch
            last_rep = self._last_reported.get(key, -1e9)
            should_report = callback is not None and (now_mono - last_rep >= 5.0)
            if should_report:
                self._last_reported[key] = now_mono
        if should_report:
            try:
                callback(dict(rec))
            except Exception:
                pass
        return True

    def _run(self):
        try:
            from tools.runtime.process_policy import apply_process_role
            apply_process_role('qos_observer')
        except Exception:
            pass
        try:
            # Some RMWs wake event-only wait sets on ordinary data activity.
            # Unbounded spin then just moves CPU consumption to this thread.
            # These are diagnostic warnings, never data or safety callbacks:
            # drain ready warnings at 10 Hz, using one cached ready iterator.
            while not self._stop.is_set():
                for _ in range(max(1, len(self._entries))):
                    if self._stop.is_set():
                        break
                    try:
                        with self._exec_lock:
                            handler, entity, _ = self._executor.wait_for_ready_callbacks(timeout_sec=0.)
                            found_meta = self._handler_meta.get(entity) if entity is not None else None
                            meta = dict(found_meta) if found_meta else None
                            # Execute handler() under _exec_lock so detach_endpoint() cannot return
                            # and allow endpoint destruction while a native event callback is running.
                            handler()
                            failure = handler.exception()
                    except TimeoutException:
                        break
                    if failure is not None:
                        raise failure
                    if meta is not None:
                        self._record_mismatch(entity, meta=meta)
                with self._exec_lock:
                    self._reset_executor_iterator_locked()
                now_mono = time.monotonic()
                if now_mono - self._last_graph_scan >= 1.0:
                    self._last_graph_scan = now_mono
                    try:
                        self.inspect_graph()
                    except Exception:
                        pass
                self._stop.wait(.1)
        except (ExternalShutdownException, ShutdownException):
            pass
        except Exception as exc:
            self._update(error=str(exc))
            logging.getLogger(__name__).warning('QoS observer stopped; restoring original handlers: %s', exc)
        finally:
            with self._exec_lock:
                self._reset_executor_iterator_locked()
            self._update(running=False)
            if not self._closing:
                # Never mutate CallbackGroup.entities / node.waitables on an owner
                # whose ROS executor is actively spinning on another thread; defer
                # those entries to close()/detach_endpoint() after owner stop.
                self._restore(skip_spinning_owners=True)

    @staticmethod
    def _owner_executor_active(owner):
        ex = getattr(owner, 'executor', None)
        return ex is not None and not bool(getattr(ex, '_is_shutdown', False))

    def _restore(self, *, skip_spinning_owners=False):
        with self._lock:
            remaining = []
            for owner, handler, original_group in reversed(self._entries):
                if skip_spinning_owners and self._owner_executor_active(owner):
                    remaining.append((owner, handler, original_group))
                    continue
                try:
                    with self._exec_lock:
                        self._reset_executor_iterator_locked()
                        if self._observer is not None and handler in tuple(self._observer.waitables):
                            self._observer.remove_waitable(handler)
                        # A diagnostic executor may have selected a task just before
                        # shutdown/failure. It is no longer executing here; leave
                        # the original executor able to take that native event.
                        _discard_group_entity(self._group, handler)
                        handler._executor_event = False
                        handler.callback_group = original_group
                        _add_group_entity(original_group, handler)
                        if handler not in tuple(owner.waitables):
                            owner.add_waitable(handler)
                        self._handler_meta.pop(handler, None)
                except Exception as exc:
                    remaining.append((owner, handler, original_group))
                    self._update(error='QoS handler restore failed: '+str(exc))
            restored = len(self._entries)-len(remaining)
            self._entries = list(reversed(remaining))
            self._update(moved=len(self._entries), restored=self._state['restored']+restored)

    def _dispose_observer(self):
        with self._exec_lock:
            if self._executor is not None:
                self._executor.shutdown(timeout_sec=2.)
            if self._observer is not None:
                self._observer.destroy_node()
                self._observer = None

    def close(self):
        self._closing = True
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.)
            if self._thread.is_alive():
                self._update(error='QoS observer is still executing; endpoint destruction deferred')
                raise RuntimeError(self._state['error'])
        with self._exec_lock:
            if self._executor is not None:
                self._executor.shutdown(timeout_sec=2.)
        self._restore()
        if self._entries and self._observer is not None:
            # Detach any un-restored owner handlers from _observer before destroying _observer
            # so _observer.destroy_node() cannot destroy a live owner endpoint's native handle.
            try:
                obs_waitables = set(tuple(self._observer.waitables))
                for _owner, handler, _orig_group in list(self._entries):
                    if handler in obs_waitables:
                        try:
                            self._observer.remove_waitable(handler)
                        except Exception:
                            pass
            except Exception:
                pass
        try:
            self._dispose_observer()
        finally:
            self._update(running=False)
        if self._entries:
            raise RuntimeError(self._state['error'])
