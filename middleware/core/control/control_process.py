"""独立子进程控制宿主客户端（CoreProcessClient）与父进程存活探针（_ParentLiveness）。

本模块保留全部对外导出符号（含子进程入口 _control_worker 及父进程代理类），
底层执行端与代理层分别实现于 control_worker.py 与 control_proxies.py。
"""
from __future__ import annotations

import copy
import math
import multiprocessing as mp
import os
import queue
import select
import threading
import time
import uuid

from .control_proxies import (
    _CONTROL_PREFIXES,
    _HOOKS,
    IsolatedRosBridge,
    RemoteOwnership,
    RemotePublicationCapture,
    publish_readonly_observation,
)
from .control_worker import (
    _BRIDGE_METHODS,
    _OWNER_METHODS,
    _POSITIVE_OWNER,
    _READONLY_ROS_TOPICS,
    ControlWorkerHost,
    _RecordingIngress,
    _generation,
    _negative_operation,
    _offer_latest,
    _parse_cpu_list,
    _pin_control_actor_cpu,
    run_control_worker,
)
from .ownership_relay import OWNERSHIP_TOPIC


def _clone_snapshot(value):
    """浅层递归克隆快照容器（dict/list/tuple），避免持锁或全量 copy.deepcopy 开销。"""
    if isinstance(value, dict):
        return {k: _clone_snapshot(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_clone_snapshot(v) for v in value]
    if isinstance(value, tuple):
        return tuple(_clone_snapshot(v) for v in value)
    return value


class _ParentLiveness:
    """复用单个 poller 在每个检查点检测父进程 sentinel 存活状态。"""

    def __init__(self, expected_pid: int) -> None:
        self.expected_pid = expected_pid
        self.parent = mp.parent_process()
        self.poller = None
        if self.parent is not None and hasattr(select, "poll"):
            poller = select.poll()
            poller.register(
                self.parent.sentinel, select.POLLIN | select.POLLHUP | select.POLLERR
            )
            self.poller = poller

    def is_alive(self) -> bool:
        if os.getppid() != self.expected_pid:
            return False
        if self.poller is not None:
            try:
                # sentinel 就绪（含 HUP/ERR/NVAL）均表示父进程不再是已验证的活跃宿主。
                return not self.poller.poll(0)
            except (OSError, ValueError):
                return False
        return self.parent is None or self.parent.is_alive()


def _control_worker(config, channels, capture_spec, bridge_factory=None):
    """子进程入口（可被 spawn 序列化），透传本模块 _ParentLiveness 以便单测替换。"""
    return run_control_worker(
        config,
        channels,
        capture_spec,
        bridge_factory=bridge_factory,
        parent_liveness_cls=_ParentLiveness,
    )


class CoreProcessClient:
    """维护控制子进程的缓存观测快照及有界同步管理请求。"""

    def __init__(
        self,
        config,
        *,
        on_event=lambda *a: None,
        hooks=None,
        fallback_stop=lambda *a: None,
        bridge_factory=None,
        on_observer_ros=None,
        ownership_relay=None,
    ):
        self.config = config
        self.context = mp.get_context("spawn")
        self.boot = uuid.uuid4().hex
        self.channels = {
            name: self.context.Queue(maxsize=size)
            for name, size in [
                ("requests", 64),
                ("urgent", 16),
                ("replay", 256),
                ("replies", 64),
                ("status", 2),
                ("observers", 256),
                ("observer_ros", 256),
                ("hooks", 2048),
                ("hook_replies", 8),
            ]
        }
        self.channels.update(
            boot=self.boot,
            parent_pid=os.getpid(),
            parent_generation=self.context.Value("Q", 0),
            core_epoch=self.context.Value("q", -1),
            ownership_active=self.context.Value("b", False),
            capture_ready=self.context.Value("b", False),
            capture_ready_at=self.context.Value("d", 0.0),
            failure_stop=self.context.Event(),
            observer_ros_enabled=on_observer_ros is not None or ownership_relay is not None,
        )
        self.on_event, self.hooks, self.fallback_stop = (
            on_event,
            hooks or {},
            fallback_stop,
        )
        self.bridge_factory = bridge_factory
        self.on_observer_ros = on_observer_ros
        self._ownership_relay = ownership_relay
        self._ownership_counts = {
            "ownership_ros_" + key: 0
            for key in ("published", "stale", "superseded", "unavailable")
        }
        self._ownership_peaks = {"ownership_ipc_max_ms": 0.0, "ownership_relay_max_ms": 0.0}
        if ownership_relay is not None:
            self.channels["ownership_ros"] = self.context.Queue(maxsize=4)
            # Advisory single-writer watermark, never an actuator permit.
            self.channels["ownership_latest"] = self.context.RawValue("Q", 0)
        self._observer_ros_errors = 0
        self._observer_ros_last_error = ""
        self.capture_spec = None
        self.process = None
        self._cache = dict(
            state="starting",
            ownership=dict(state="OFF"),
            command_mux=dict(output_enabled=False),
        )
        self._lock, self._pending_lock = threading.RLock(), threading.Lock()
        self._stop_lock = threading.Lock()
        self._pending, self._request_seq = {}, 0
        self._failure = ""
        self._fallback_completed = threading.Event()
        self._fallback_error = ""
        self._failure_signal_thread = None
        self._closing = False
        self._stopped = threading.Event()
        self._threads = []
        self._hook_condition = threading.Condition()
        self._last_hook_done = 0
        self._hook_context = threading.local()
        self._last_snapshot_received = time.monotonic()
        self._partial_field_mono = {
            "ownership": 0,
            "recovery_pending": 0,
            "authorization_fence": 0,
        }

    def snapshot(self):
        with self._lock:
            cache = self._cache
            failure = self._failure
            ownership_counts = {**self._ownership_counts, **self._ownership_peaks}
            observer_ros_errors = self._observer_ros_errors
            observer_ros_last_error = self._observer_ros_last_error
            fallback_stop_completed = self._fallback_completed.is_set()
            fallback_stop_error = self._fallback_error
        result = _clone_snapshot(cache)
        result.setdefault("control_process", {}).update(
            **ownership_counts,
            observer_ros_errors=observer_ros_errors,
            observer_ros_last_error=observer_ros_last_error,
            fallback_stop_completed=fallback_stop_completed,
            fallback_stop_error=fallback_stop_error,
        )
        if failure:
            result.update(state="error", error=failure)
            result.setdefault("command_mux", {})["output_enabled"] = False
            own = result.setdefault("ownership", {})
            if isinstance(own, dict) and str(own.get("state") or "").upper() not in {"", "OFF"}:
                own["state"] = "ESTOP"
                own["reason"] = failure
        result["isolated_control_process"] = True
        return result

    def authorization_fence(self):
        if self._failure:
            return self.boot, -1, -1
        try:
            result = (
                self.boot,
                int(self._shared_value("parent_generation")),
                int(self._shared_value("core_epoch")),
            )
        except RuntimeError:
            return self.boot, -1, -1
        return (self.boot, -1, -1) if self._failure else result

    def _acquire_shared_lock(
        self, shared, name: str, *, max_attempts: int = 3, attempt_timeout: float = 0.02
    ):
        """有界退避获取跨进程共享锁：容忍瞬时调度争抢，若子进程已死或预算耗尽则快速安全停机。"""
        lock = shared.get_lock()
        for attempt in range(max_attempts):
            if self._failure:
                return None
            if lock.acquire(timeout=attempt_timeout):
                return lock
            if self.process is not None and not self.process.is_alive():
                break
            if attempt + 1 < max_attempts:
                time.sleep(0.001)
        self._failed(
            "control shared " + name + " lock timed out; explicit restart required"
        )
        return None

    def _shared_value(self, name, value=None, *, write=False):
        """超时保护共享值访问，防止被强杀的子进程在孤儿锁上拖死父进程。"""
        if self._failure:
            raise RuntimeError(self._failure)
        shared = self.channels[name]
        lock = self._acquire_shared_lock(shared, name)
        if lock is None:
            raise RuntimeError(self._failure)
        try:
            if self._failure:
                raise RuntimeError(self._failure)
            if write:
                shared.get_obj().value = value
            return shared.get_obj().value
        finally:
            lock.release()

    def revoke_intent(self):
        if self._failure:
            return -1
        shared = self.channels["parent_generation"]
        lock = self._acquire_shared_lock(shared, "parent_generation")
        if lock is None:
            return -1
        try:
            if self._failure:
                return -1
            shared.get_obj().value += 1
            generation = int(shared.get_obj().value)
        finally:
            lock.release()
        with self._lock:
            mux = dict(self._cache.get("command_mux") or {})
            mux["output_enabled"] = False
            self._cache = {**self._cache, "command_mux": mux}
        return generation

    def _failed(self, reason):
        with self._lock:
            first = not self._failure
            self._failure = self._failure or reason
        if first:
            try:
                self.fallback_stop(reason)
            except Exception as exc:
                with self._lock:
                    self._fallback_error = str(exc)
            finally:
                self._fallback_completed.set()

            def signal_owner():
                self.channels["failure_stop"].set()
                shared = self.channels["parent_generation"]
                with shared.get_lock():
                    shared.get_obj().value += 1

            self._failure_signal_thread = threading.Thread(
                target=signal_owner, name="control-failure-signal", daemon=True
            )
            self._failure_signal_thread.start()

    def _cache_snapshot(self, value):
        if value:
            with self._lock:
                self._last_snapshot_received = time.monotonic()
                new_mono = int(value.get("snapshot_monotonic_ns") or 0)
                cur_mono = int(self._cache.get("snapshot_monotonic_ns") or 0)
                if new_mono >= cur_mono:
                    merged = dict(value)
                    for key, key_mono in self._partial_field_mono.items():
                        if key_mono > new_mono and key in self._cache:
                            merged[key] = self._cache[key]
                        else:
                            self._partial_field_mono[key] = max(key_mono, new_mono)
                    self._cache = merged

    def start(self, timeout=15.0):
        if self.process is not None:
            return
        self.process = self.context.Process(
            target=_control_worker,
            args=(
                copy.deepcopy(self.config),
                self.channels,
                self.capture_spec,
                self.bridge_factory,
            ),
            name="teleop-control-owner",
            daemon=True,
        )
        self.process.start()
        for name, target in [
            ("control-ipc-reader", self._receive),
            ("control-record-hooks", self._record_hooks),
            ("control-observers", self._observers),
            ("control-observer-ros", self._observer_ros),
            ("control-ownership-ros", self._ownership_ros),
            ("control-capture-ready", self._capture_readiness),
            ("control-watchdog", self._watchdog),
        ]:
            thread = threading.Thread(target=target, name=name, daemon=True)
            self._threads.append(thread)
            thread.start()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.snapshot()
            if status["state"] == "running":
                return
            if self._failure or status["state"] == "error":
                raise RuntimeError(status.get("error") or self._failure)
            time.sleep(0.01)
        self._failed("control process startup timed out")
        raise RuntimeError(self._failure)

    def call(
        self,
        op,
        *args,
        expected_fence=None,
        urgent=False,
        allow_failed=False,
        timeout=1.0,
        negative_generation=None,
        **kwargs,
    ):
        if self.process is None or not self.process.is_alive():
            self._failed("control process unavailable; explicit restart required")
            raise RuntimeError(self._failure)
        if self._failure:
            raise RuntimeError(self._failure)
        with self._pending_lock:
            self._request_seq += 1
            identifier = self._request_seq
            event = threading.Event()
            self._pending[identifier] = [event, None]
        request = dict(
            id=identifier,
            op=op,
            args=args,
            kwargs=kwargs,
            fence=(
                tuple(expected_fence)
                if expected_fence is not None
                else self.authorization_fence()
            ),
        )
        if _negative_operation(op, args):
            request["negative_generation"] = (
                request["fence"][1]
                if negative_generation is None
                else negative_generation
            )
        try:
            try:
                self.channels["urgent" if urgent else "requests"].put_nowait(request)
            except queue.Full:
                self._failed("control administrative queue full")
                raise RuntimeError(self._failure)
            if not event.wait(timeout):
                self._failed("control request timed out; authorization fenced")
                raise RuntimeError(self._failure)
            with self._pending_lock:
                reply = self._pending[identifier][1]
            if reply.get("error"):
                error = (
                    ValueError
                    if reply.get("error_type") in {"ValueError", "OwnershipConflict"}
                    else RuntimeError
                )
                raise error(reply["error"])
            return reply.get("result")
        finally:
            with self._pending_lock:
                self._pending.pop(identifier, None)

    def notify(self, op, *args, urgent=True, negative_generation=None, **kwargs):
        """负向输入边沿绝不在 VR 接收/超时线程上阻塞等待。"""
        if self.process is None or not self.process.is_alive() or self._failure:
            self._failed("control process unavailable; explicit restart required")
            return False
        request = dict(
            id=0, op=op, args=args, kwargs=kwargs, fence=self.authorization_fence()
        )
        if _negative_operation(op, args):
            request["negative_generation"] = (
                request["fence"][1]
                if negative_generation is None
                else negative_generation
            )
        try:
            self.channels["urgent" if urgent else "requests"].put_nowait(request)
            return True
        except queue.Full:
            self._failed("control administrative queue full")
            return False

    def submit_replay_raw(self, topic, msg_type, raw_data, *, expected_fence=None):
        """非阻塞投递带栅栏的回放数据包。"""
        if self.process is None or not self.process.is_alive() or self._failure:
            self._failed("control process unavailable; explicit restart required")
            return False
        fence = (
            tuple(expected_fence)
            if expected_fence is not None
            else self.authorization_fence()
        )
        try:
            self.channels["replay"].put_nowait(
                dict(topic=topic, msg_type=msg_type, raw_data=raw_data, fence=fence)
            )
            return True
        except queue.Full:
            return False

    def _receive(self):
        while not self._stopped.is_set():
            try:
                reply = self.channels["replies"].get(timeout=0.01)
                self._cache_snapshot(reply.get("snapshot"))
                with self._lock:
                    cur_mono = int(self._cache.get("snapshot_monotonic_ns") or 0)
                    reply_mono = int(reply.get("snapshot_monotonic_ns") or 0)
                    updates = {}
                    for key in ("ownership", "recovery_pending", "authorization_fence"):
                        if key in reply:
                            key_watermark = max(cur_mono, self._partial_field_mono[key])
                            if reply_mono >= key_watermark:
                                updates[key] = (
                                    bool(reply[key])
                                    if key == "recovery_pending"
                                    else reply[key]
                                )
                                self._partial_field_mono[key] = max(
                                    self._partial_field_mono[key], reply_mono
                                )
                    if updates:
                        self._cache = {**self._cache, **updates}
                with self._pending_lock:
                    pending = self._pending.get(reply["id"])
                    if pending is not None:
                        pending[1] = reply
                        pending[0].set()
            except queue.Empty:
                pass
            except (ValueError, OSError, EOFError):
                if self._stopped.is_set():
                    break
            while True:
                try:
                    self._cache_snapshot(self.channels["status"].get_nowait())
                except queue.Empty:
                    break
                except (ValueError, OSError, EOFError):
                    if self._stopped.is_set():
                        return
                    break
            if (
                not self._closing
                and self.process is not None
                and not self.process.is_alive()
            ):
                while True:
                    try:
                        self._cache_snapshot(self.channels["status"].get_nowait())
                    except (queue.Empty, ValueError, OSError, EOFError):
                        break
                child_err = self._cache.get("error") if self._cache.get("state") == "error" else ""
                msg = (
                    f"control process exited: {child_err}; explicit restart required"
                    if child_err
                    else "control process exited; explicit restart required"
                )
                self._failed(msg)
            if (
                not self._closing
                and self._cache.get("state") == "running"
                and time.monotonic() - self._last_snapshot_received > self._heartbeat_timeout_sec()
            ):
                self._drain_pending_status()
                if time.monotonic() - self._last_snapshot_received > self._heartbeat_timeout_sec():
                    self._failed(
                        "control process heartbeat timed out; explicit restart required"
                    )

    def _drain_pending_status(self) -> None:
        while True:
            try:
                self._cache_snapshot(self.channels["status"].get_nowait())
            except (queue.Empty, ValueError, OSError, EOFError):
                break

    def _heartbeat_timeout_sec(self) -> float:
        with self._lock:
            mux = self._cache.get("command_mux") or {}
            own = self._cache.get("ownership") or {}
            armed = bool(mux.get("output_enabled", False)) or (
                str(own.get("state") or "").upper() in {"AUTO", "MANUAL", "TAKEOVER", "HOLD"}
            )
        if armed:
            raw = os.environ.get("HC_CONTROL_HEARTBEAT_TIMEOUT_SEC", "1.0").strip()
            try:
                val = float(raw)
                return val if math.isfinite(val) and val >= 0.5 else 1.0
            except ValueError:
                return 1.0
        raw_idle = os.environ.get("HC_CONTROL_IDLE_HEARTBEAT_TIMEOUT_SEC", "5.0").strip()
        try:
            val = float(raw_idle)
            return val if math.isfinite(val) and val >= 1.0 else 5.0
        except ValueError:
            return 5.0

    def _capture_readiness(self):
        while not self._stopped.is_set():
            callback = self.hooks.get("capture_ready")
            if callback is not None:
                try:
                    ready = bool(callback())
                except Exception:
                    ready = False
                try:
                    self._shared_value("capture_ready", ready, write=True)
                    self._shared_value("capture_ready_at", time.monotonic(), write=True)
                except RuntimeError:
                    return
            self._stopped.wait(0.05)

    def _watchdog(self):
        while not self._stopped.wait(0.05):
            if self._closing:
                continue
            if self.process is not None and not self.process.is_alive():
                self._drain_pending_status()
                child_err = self._cache.get("error") if self._cache.get("state") == "error" else ""
                msg = (
                    f"control process exited: {child_err}; explicit restart required"
                    if child_err
                    else "control process exited; explicit restart required"
                )
                self._failed(msg)
            elif (
                self._cache.get("state") == "running"
                and time.monotonic() - self._last_snapshot_received > self._heartbeat_timeout_sec()
            ):
                self._drain_pending_status()
                if time.monotonic() - self._last_snapshot_received > self._heartbeat_timeout_sec():
                    self._failed(
                        "control process heartbeat timed out; explicit restart required"
                    )

    def _observers(self):
        while not self._stopped.is_set():
            try:
                event, outputs = self.channels["observers"].get(timeout=0.05)
                self.on_event(event, outputs)
            except queue.Empty:
                pass
            except (ValueError, OSError, EOFError):
                if self._stopped.is_set():
                    break
            except Exception:
                pass

    def _ownership_ros(self):
        if self._ownership_relay is None:
            return
        channel = self.channels["ownership_ros"]
        if getattr(self.process, "pid", None) is not None:
            # Only the spawned child writes. Keeping its duplicate in the parent
            # prevents EOF if the child dies partway through a large snapshot.
            # Queue.get(timeout) bounds the initial poll, not the frame read.
            channel._writer.close()
        latest = self.channels["ownership_latest"]
        parent = self.channels["parent_generation"]
        lock = parent.get_lock()
        while not self._stopped.is_set():
            try:
                try:
                    item = channel.get(timeout=0.05)
                except queue.Empty:
                    continue
                except (EOFError, OSError):
                    # The watchdog handles child death. Do not spin on EOF.
                    return
                dequeued = time.monotonic_ns()
                stamp, generation, payload = item
                if not isinstance(payload, dict):
                    raise ValueError("invalid ownership snapshot")

                def current():
                    # The child can exit before the watchdog reports failure.
                    owner = self.process
                    if owner is not None and not owner.is_alive():
                        return False
                    # A negative request fences snapshots even before the actor
                    # sees it. A contended or abandoned lock is not a permit.
                    if not lock.acquire(False):
                        return False
                    try:
                        return (
                            parent.get_obj().value == generation
                            and latest.value == stamp
                            and not self._closing
                            and not self._failure
                            and not self._stopped.is_set()
                        )
                    finally:
                        lock.release()

                outcome = self._ownership_relay.publish(payload, stamp, current)
                finished = time.monotonic_ns()
                with self._lock:
                    self._ownership_counts["ownership_ros_" + outcome] += 1
                    peaks = self._ownership_peaks
                    peaks["ownership_ipc_max_ms"] = max(
                        peaks["ownership_ipc_max_ms"], (dequeued - stamp) / 1e6
                    )
                    peaks["ownership_relay_max_ms"] = max(
                        peaks["ownership_relay_max_ms"], (finished - dequeued) / 1e6
                    )
            except Exception as exc:
                if self._stopped.is_set():
                    break
                with self._lock:
                    self._observer_ros_errors += 1
                    self._observer_ros_last_error = str(exc)

    def _observer_ros(self):
        while not self._stopped.is_set():
            try:
                topic, payload = self.channels["observer_ros"].get(timeout=0.05)
                if topic not in _READONLY_ROS_TOPICS or not isinstance(payload, dict):
                    raise ValueError("unsupported read-only control observation")
                if self._ownership_relay is not None and topic == OWNERSHIP_TOPIC:
                    raise ValueError("ownership cannot enter the ordinary telemetry queue")
                if self.on_observer_ros is not None:
                    if self.on_observer_ros(topic, payload) is False:
                        raise RuntimeError(
                            "read-only ROS observer rejected by telemetry queue"
                        )
            except queue.Empty:
                continue
            except (ValueError, OSError, EOFError) as exc:
                if self._stopped.is_set():
                    break
                with self._lock:
                    self._observer_ros_errors += 1
                    self._observer_ros_last_error = str(exc)
            except Exception as exc:
                with self._lock:
                    self._observer_ros_errors += 1
                    self._observer_ros_last_error = str(exc)

    def _record_hooks(self):
        opened = {}
        while not self._stopped.is_set():
            try:
                item = self.channels["hooks"].get(timeout=0.05)
            except queue.Empty:
                continue
            except (ValueError, OSError, EOFError):
                if self._stopped.is_set():
                    break
                continue
            sequence, kind, name = item["sequence"], item["kind"], item["name"]
            self._hook_context.clock_ns = item["clock_ns"]
            reply = dict(sequence=sequence)
            try:
                if kind in {"hook", "hook_request"}:
                    callback = self.hooks.get(name)
                    if callback is None and kind == "hook_request":
                        raise RuntimeError("recording hook unavailable: " + name)
                    if (
                        kind == "hook_request"
                        and name == "open_segment"
                        and tuple(item["fence"]) != self.authorization_fence()
                    ):
                        raise RuntimeError(
                            "recording hook belongs to revoked authorization"
                        )
                    result = callback(*item["args"]) if callback else None
                    reply["result"] = result
                    if name == "open_segment":
                        opened[sequence] = item
                elif kind == "hook_ack":
                    opened.pop(item["request_sequence"], None)
                elif kind == "hook_cancel":
                    original = opened.pop(item["request_sequence"], None)
                    if original is not None:
                        callback = self.hooks.get("close_segment")
                        if callback:
                            callback(
                                original["args"][0],
                                item["clock_ns"],
                                0,
                                "control revoked or recording preparation timed out",
                            )
            except Exception as exc:
                reply["error"] = str(exc)
            finally:
                self._hook_context.clock_ns = None
                if kind == "hook_request":
                    try:
                        self.channels["hook_replies"].put_nowait(reply)
                    except queue.Full:
                        self._failed(
                            "recording hook acknowledgements could not be delivered"
                        )
                with self._hook_condition:
                    self._last_hook_done = max(self._last_hook_done, sequence)
                    self._hook_condition.notify_all()

    def flush_recording_events(self, timeout=2.0):
        sequence = self.call("record_barrier", timeout=timeout, allow_failed=True)
        deadline = time.monotonic() + timeout
        with self._hook_condition:
            while self._last_hook_done < sequence:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(
                        "recording event drain timed out; capture incomplete"
                    )
                self._hook_condition.wait(remaining)

    def stop(self):
        with self._stop_lock:
            proc = self.process
            self._closing = True
            try:
                if proc is not None:
                    if proc.is_alive():
                        if not self._failure:
                            try:
                                self.call("shutdown", urgent=True)
                            except RuntimeError:
                                # Intentional shutdown: do not trigger spurious
                                # failure/fallback E-Stop if the child exited first.
                                pass
                        proc.join(3.0)
                    if proc.is_alive():
                        proc.terminate()
                        proc.join(2.0)
                    if proc.is_alive() and hasattr(proc, "kill"):
                        proc.kill()
                        proc.join(1.0)
            finally:
                self._stopped.set()
                for value in self.channels.values():
                    if hasattr(value, "cancel_join_thread"):
                        try:
                            value.cancel_join_thread()
                        except Exception:
                            pass
                still_alive = []
                for thread in list(self._threads):
                    thread.join(1.0)
                    if thread.is_alive():
                        still_alive.append(thread)
                self._threads = still_alive
                if not still_alive:
                    for value in self.channels.values():
                        if hasattr(value, "close"):
                            try:
                                value.close()
                            except Exception:
                                pass
                self.process = None
