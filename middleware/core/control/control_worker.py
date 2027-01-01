"""隔离控制子进程权威执行端（ControlWorkerHost）、CPU 绑核与队列辅助工具。"""
from __future__ import annotations

import copy
import ctypes
import gc
import logging
import math
import os
import queue
import select
import sys
import threading
import time
from typing import Any

from .ownership_relay import OWNERSHIP_TOPIC

_BRIDGE_METHODS = {
    "publish",
    "publish_raw",
    "publish_replay_servo",
    "submit_jog_command",
    "request_manual_home",
    "request_replay_home",
    "begin_replay",
    "replay_delivery_complete",
    "end_replay",
    "emergency_stop",
    "set_control_source",
    "set_command_output_enabled",
    "recover_intervention",
    "resume_safety_during_intervention",
    "control_ready",
    "start_replay_alignment",
    "replay_alignment_status",
    "pause_replay_alignment",
    "resume_replay_alignment",
    "cancel_replay_alignment",
}
_OWNER_METHODS = {
    "enable",
    "disable",
    "start_model",
    "set_dagger",
    "start_auto",
    "takeover",
    "release",
    "hold",
    "fault",
    "recover",
    "input_lost",
    "finish_capture_preparation",
}
_POSITIVE_OWNER = {
    "enable",
    "start_model",
    "start_auto",
    "takeover",
    "recover",
    "set_dagger",
}
_READONLY_ROS_TOPICS = frozenset(
    {
        OWNERSHIP_TOPIC,
        "/events/control/intervention",
        "/internal/control/action_evidence",
    }
)


def _negative_operation(op: str, args: tuple[Any, ...]) -> bool:
    return (
        op in {"emergency_stop", "end_replay", "shutdown", "owner.disable", "owner.hold", "owner.fault"}
        or (op == "set_command_output_enabled" and bool(args) and not args[0])
    )


def _offer_latest(target: Any, value: Any) -> None:
    """非阻塞投递最新快照：队列满时丢弃最旧元素再写入。"""
    try:
        target.put_nowait(value)
        return
    except queue.Full:
        pass
    try:
        target.get_nowait()
    except queue.Empty:
        pass
    try:
        target.put_nowait(value)
    except queue.Full:
        pass


def _generation(shared: Any) -> int:
    with shared.get_lock():
        return int(shared.value)


from tools.runtime.cpu_topology import (
    is_auto_exported_topology_var as _is_auto_exported_topology_var,
    parse_cpu_list as _parse_cpu_list,
)


def _load_topology_and_assignable(
    online: set[int], *, orig: set[int] | None = None
) -> tuple[Any, int, set[int]]:
    topo = None
    min_cores = 12
    try:
        from tools.runtime.cpu_topology import load_cpu_topology

        topo = load_cpu_topology(prefer_mode_specific=True)
        min_cores = max(1, int(topo.min_cores))
    except Exception:
        pass
    assignable = set(online)
    try:
        from tools.runtime import process_policy as _pp

        detect_cg = _pp._detect_cgroup_cpuset
        detect_on = _pp._detect_online_cpus
        cg_mocked = detect_cg is not getattr(_pp, "_ORIGINAL_DETECT_CGROUP_CPUSET", detect_cg)
        cg = detect_cg()
        real_online = detect_on()
        # Enforce cgroup cpuset ceiling when running inside a restricted cgroup sub-slice,
        # without letting a real container's cgroup wipe synthetic unit-test mocks where
        # mocked process affinity `orig` lies outside the host container's cgroup mask.
        if cg and (not real_online or (cg & real_online) != real_online):
            if cg_mocked or orig is None or orig <= cg:
                assignable = online & cg
    except Exception:
        pass
    return topo, min_cores, assignable


def _resolve_support_cpus(
    online: set[int],
    isolated: set[int],
    orig: set[int],
    target: int,
    *,
    topo: Any = None,
    min_cores: int | None = None,
    assignable: set[int] | None = None,
) -> set[int]:
    if topo is None or min_cores is None or assignable is None:
        loaded_topo, loaded_min, loaded_assign = _load_topology_and_assignable(online, orig=orig)
        if topo is None:
            topo = loaded_topo
        if min_cores is None:
            min_cores = loaded_min
        if assignable is None:
            assignable = loaded_assign
    avail = set(assignable)
    spec_raw = os.environ.get("HC_SUPPORT_CPUS", "")
    spec = spec_raw.strip().lower()
    if (
        spec
        and spec not in {"off", "none", "false", "auto"}
        and (len(avail) >= min_cores or not _is_auto_exported_topology_var("HC_SUPPORT_CPUS", spec_raw))
    ):
        try:
            parsed = (_parse_cpu_list(spec) & avail) - {target}
            if parsed:
                return parsed
        except ValueError:
            pass
    if len(avail) >= min_cores:
        if topo is not None:
            topo_support = (set(topo.support_cpus) & avail) - {target}
            if topo_support:
                return topo_support
        if min_cores >= 12 and {5, 6} <= (avail - isolated) and target not in {5, 6}:
            return {5, 6}
    non_isolated = ((avail - isolated) & orig) - {target}
    if not non_isolated:
        non_isolated = (avail - isolated - {0, target}) or ((orig & avail) - {target})
    if target not in orig and not non_isolated:
        non_isolated = non_isolated | (orig & avail)
    return non_isolated


def _set_linux_thread_name(name: bytes) -> None:
    try:
        ctypes.CDLL("libc.so.6").prctl(15, name[:15], 0, 0, 0)
    except Exception:
        pass


def _read_isolated_cpus() -> set[int]:
    path = os.environ.get("_HC_CPU_ISOLATED_FILE", "/sys/devices/system/cpu/isolated")
    try:
        with open(path, encoding="utf-8") as fh:
            return _parse_cpu_list(fh.read())
    except OSError:
        return set()


def _fence_control_worker_aux_threads(
    actor_tid: int,
    support_cpus: set[int] | None,
) -> int:
    """Keep non-actor FastDDS/helper threads on non-isolated support CPUs and SCHED_OTHER."""
    if (
        actor_tid <= 0
        or not support_cpus
        or not hasattr(os, "sched_setaffinity")
    ):
        return 0
    try:
        entries = os.listdir("/proc/self/task")
    except OSError:
        return 0
    moved = 0
    sched_other = getattr(os, "SCHED_OTHER", 0)
    rt_policies = {
        getattr(os, "SCHED_FIFO", 1),
        getattr(os, "SCHED_RR", 2),
    }
    for entry in entries:
        if not entry.isdigit():
            continue
        tid = int(entry)
        if tid <= 0 or tid == actor_tid:
            continue
        try:
            cur = os.sched_getaffinity(tid) if hasattr(os, "sched_getaffinity") else None
            if cur != support_cpus:
                os.sched_setaffinity(tid, support_cpus)
                moved += 1
        except OSError:
            pass
        if hasattr(os, "sched_getscheduler") and hasattr(os, "sched_setscheduler"):
            try:
                if os.sched_getscheduler(tid) in rt_policies:
                    os.sched_setscheduler(tid, sched_other, os.sched_param(0))
            except OSError:
                pass
    return moved


def _pin_control_actor_cpu() -> tuple[set[int] | None, set[int] | None, int | None]:
    """Slice-bounded intra-RT placement inside kernel-isolated `hc-rt.slice`.

    When `hc-rt.slice` spans `isolcpus` (e.g. AllowedCPUs=1-6 with isolcpus=1,2,3),
    leaving threads unpinned parks all FastDDS/helper threads onto CPU 1 (alongside
    1 kHz ecat_task) because `isolcpus` disables SMP load-balancing, while confining
    them to single-core CPU 4 contends with `hc_tj_marvin_bridge` (FF 45) + OS.
    Inside an isolated `hc-rt.slice`, pin the actor main thread to `control_cpu`
    (CPU 3) and prefer topology `support_cpus` (CPU 5-6) for FastDDS/helper threads.
    Outside an isolated `hc-rt.slice`, never call `sched_setaffinity` in user space.
    """
    if not hasattr(os, "sched_getaffinity") or not hasattr(os, "sched_setaffinity"):
        return None, None, None
    raw = os.environ.get("HC_CONTROL_CPU", "auto").strip().lower()
    if raw in {"off", "none", "false"}:
        return None, None, None
    requested_cpu: int | None = None
    if raw not in {"", "auto"}:
        try:
            requested_cpu = int(raw)
        except ValueError:
            return None, None, None
        if requested_cpu <= 0:
            return None, None, None
    try:
        from tools.runtime.process_policy import hc_rt_slice_is_isolated

        isolated_rt, _reason = hc_rt_slice_is_isolated()
        if not isolated_rt:
            return None, None, None
    except Exception:
        return None, None, None
    try:
        orig = set(os.sched_getaffinity(0))
    except OSError:
        return None, None, None
    if not orig:
        return None, None, None

    topo = None
    try:
        from tools.runtime.cpu_topology import load_cpu_topology

        topo = load_cpu_topology(prefer_mode_specific=True)
    except Exception:
        topo = None

    if requested_cpu is not None:
        if requested_cpu not in orig:
            return None, None, None
        target = requested_cpu
    else:
        topo_ctrl = (
            int(topo.control_cpu)
            if topo is not None and getattr(topo, "control_cpu", None)
            else None
        )
        if topo_ctrl is not None and topo_ctrl in orig and topo_ctrl > 0:
            target = topo_ctrl
        elif 3 in orig:
            target = 3
        else:
            non_zero = sorted(orig - {0})
            if not non_zero:
                return None, None, None
            target = non_zero[-1]

    isolated = _read_isolated_cpus()
    non_iso = (orig - isolated) - {0, target}
    # Prefer explicit HC_SUPPORT_CPUS or topology support_cpus (e.g. {5, 6}) strictly
    # inside hc-rt.slice and off isolcpus/nohz_full, avoiding CPU 4 (marvin FF 45 + OS).
    env_sup_raw = os.environ.get("HC_SUPPORT_CPUS", "").strip()
    env_sup: set[int] = set()
    if env_sup_raw and env_sup_raw.lower() not in {"off", "none", "false", "auto"}:
        try:
            env_sup = _parse_cpu_list(env_sup_raw) & non_iso
        except ValueError:
            env_sup = set()
    topo_sup = (
        (set(topo.support_cpus) & non_iso)
        if topo is not None and getattr(topo, "support_cpus", None)
        else set()
    )
    marvin_cpu = (
        int(topo.marvin_rt_cpu)
        if topo is not None and getattr(topo, "marvin_rt_cpu", None) is not None
        else None
    )
    non_iso_no_marvin = non_iso - ({marvin_cpu} if marvin_cpu is not None else set())
    aux_cpus = env_sup or topo_sup or non_iso_no_marvin or non_iso
    if not aux_cpus:
        # All slice CPUs are isolated (e.g. 1-3 w/ isolcpus=1-3): avoid CPU 1 (ECAT) & CPU 2 (v23).
        ecat_cpu = (
            int(topo.ecat_cpu)
            if topo is not None and getattr(topo, "ecat_cpu", None) is not None
            else 1
        )
        aux_cpus = (
            (orig - {0, target, ecat_cpu, 2})
            or (orig - {0, target, ecat_cpu})
            or (orig - {0, target})
            or set(orig)
        )
    try:
        os.sched_setaffinity(0, aux_cpus)
    except OSError:
        return None, None, None
    return orig, aux_cpus, target


def _elevate_control_rtprio() -> bool:
    """Only elevate SCHED_FIFO when running inside `hc-rt.slice` (kernel-isolated RT slice)."""
    if not hasattr(os, "sched_setscheduler") or not hasattr(os, "SCHED_FIFO"):
        return False
    choice = os.environ.get("HC_CONTROL_RTPRIO", "40").strip().lower()
    if choice in {"off", "none", "false", "", "0"}:
        return False
    try:
        from tools.runtime.process_policy import hc_rt_slice_is_isolated

        isolated_rt, reason = hc_rt_slice_is_isolated()
        if not isolated_rt:
            logging.getLogger(__name__).warning(
                "[control-rt] skipping SCHED_FIFO (%s); "
                "run `sudo ./tools/runtime/systemd/install_slices.sh --apply --fence-system --allow-user $USER`",
                reason,
            )
            return False
    except Exception:
        return False
    try:
        prio = int(choice)
    except ValueError:
        return False
    if not 1 <= prio <= 90:
        return False
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(prio))
        return True
    except OSError:
        return False


def _elevate_control_priority() -> int | None:
    """尽力降低控制子进程 nice 值以减少视频/FFV1 编码期间的调度抢占。"""
    if (
        not hasattr(os, "getpriority")
        or not hasattr(os, "setpriority")
        or not hasattr(os, "PRIO_PROCESS")
    ):
        return None
    choice = os.environ.get("HC_CONTROL_NICE", "-15").strip().lower()
    if choice in {"off", "none", "false", ""}:
        return None
    try:
        target_nice = int(choice)
    except ValueError:
        return None
    if not -20 <= target_nice <= 19:
        return None
    try:
        orig_nice = os.getpriority(os.PRIO_PROCESS, 0)
        if target_nice >= orig_nice:
            return None
        os.setpriority(os.PRIO_PROCESS, 0, target_nice)
        return orig_nice
    except OSError:
        return None


class _RecordingIngress:
    def __init__(self, resources: Any, finish: Any):
        from ..recording.topic_recorder import enqueue_record

        self.resources, self.finish = resources, finish
        self._enqueue_record = enqueue_record

    def record(self, event: dict[str, Any]) -> Any:
        return self.record_publication(event)

    def record_publication(self, event: dict[str, Any]) -> Any:
        return self._enqueue_record(
            self.resources, event, allow_closed=True, finished=self.finish
        )


class ControlWorkerHost:
    """运行在隔离控制子进程中的权威宿主，封装 RPC 分发、栅栏校验与 IPC 唤醒。"""

    def __init__(
        self,
        config: dict[str, Any],
        channels: dict[str, Any],
        capture_spec: dict[str, Any] | None,
        *,
        bridge_factory: Any = None,
        parent_liveness_cls: Any,
    ) -> None:
        from .ros_bridge import RosBridge

        self.config = config
        self.channels = channels
        self.counters = {
            "observer_dropped": 0,
            "observer_ros_dropped": 0,
            "ownership_ros_dropped": 0,
            "observer_ros_rejected": 0,
            "recording_events_dropped": 0,
            "rpc_replies_dropped": 0,
            "stale_queued_commands": 0,
        }
        self.hook_sequence = 0
        self.pumping = False
        self.hard_stopped = False
        self._vr_release_fence = None
        self.ipc_drained = threading.Event()
        self.ipc_stop_r: int | None = None
        self.ipc_stop_w: int | None = None
        self.ipc_wake_thread: threading.Thread | None = None
        self.parent_liveness = parent_liveness_cls(channels["parent_pid"])
        self.seen_parent = _generation(channels["parent_generation"])
        self.applied_parent = self.seen_parent
        self.last_snapshot = 0.0
        self.last_ownership_active: bool | None = None
        self.child_selected = True
        self.non_isolated_cpus: set[int] | None = None
        self._actor_os_tid: int = 0
        self._seen_task_tids: frozenset[str] = frozenset()

        core_config = copy.deepcopy(config)
        # Keep recording discovery available while isolating the control node from camera payloads.
        from ..recording.recording_cameras import recording_cameras

        core_config.update(
            _control_actor_mode=True,
            subscriptions=[],
            _recording_cameras=recording_cameras(config),
        )
        core_config["node_name"] = (
            config.get("node_name", "hc_teleop_middleware") + "_control_owner"
        )
        core_config["dataset_topics"] = {"enabled": False}

        factory = bridge_factory or RosBridge
        self.bridge = factory(core_config, self.emit)
        self.owner = self.bridge.ownership
        self._wire_bridge(capture_spec)

    def _wire_bridge(self, capture_spec: dict[str, Any] | None) -> None:
        if self.channels["observer_ros_enabled"]:
            self.bridge._observer_ros_publish = self.observer_ros_publish
        self._original_revoke = None
        add_revoke_hook = getattr(self.bridge, "add_revoke_hook", None)
        if callable(add_revoke_hook):
            add_revoke_hook(self._on_bridge_revoked)
        else:
            # Fallback only for minimal test stubs that omit add_revoke_hook().
            self._original_revoke = self.bridge._revoke_locked
            self.bridge._revoke_locked = self.revoke
        self.bridge._command_output_enabled = False
        if self.config.get("_initial_safety_latched"):
            self.bridge._estop_latched = True
        self.bridge._revoke_locked()

        self.owner.manual_changed = lambda *args: self.async_hook("manual_changed", *args)
        self.owner.dagger_changed = lambda *args: self.async_hook("dagger_changed", *args)
        self.owner.open_segment = lambda *args: self.blocking_hook("open_segment", *args)
        self.owner.close_segment = lambda *args: self.blocking_hook("close_segment", *args)
        self.owner.capture_ready = lambda: bool(
            self.channels["capture_ready"].value
            and 0 <= time.monotonic() - self.channels["capture_ready_at"].value <= 0.25
        )
        self.bridge._action_sink = lambda evidence: self.async_hook("action", evidence)
        if capture_spec:
            from ..recording.publication_capture import PublicationCapture

            self.bridge._publication_capture = PublicationCapture(
                _RecordingIngress(capture_spec["resources"], capture_spec["finish"]),
                selected=lambda: self.child_selected,
            )

        self.bridge._actor_pump = self.pump
        self.bridge._actor_pump_checkpoint = lambda allow_snapshot=False: self.pump(
            allow_snapshot=allow_snapshot
        )
        self.bridge._actor_urgent_check = self.urgent_check
        self.bridge._actor_authority_blocked = self.authority_blocked
        self.bridge._actor_ready = self.start_ipc_wake
        self.bridge._actor_command_fence = lambda: (
            _generation(self.channels["parent_generation"]),
            self.bridge._output_epoch,
        )
        self.bridge._actor_command_allowed = self._allowed_command
        self.bridge._on_state_snapshot_dirty = lambda: self.update_snapshot(True)

    def emit(self, event: dict[str, Any], outputs: list[str]) -> None:
        try:
            self.channels["observers"].put_nowait((event, outputs))
        except queue.Full:
            self.counters["observer_dropped"] += 1

    def observer_ros_publish(self, topic: str, payload: Any) -> bool:
        if topic not in _READONLY_ROS_TOPICS or not isinstance(payload, dict):
            self.counters["observer_ros_rejected"] += 1
            return False
        try:
            if topic == OWNERSHIP_TOPIC and "ownership_ros" in self.channels:
                # Single producer. Mark older snapshots obsolete even if the
                # bounded transport is full. Never read back a pipe on the actor.
                stamp = time.monotonic_ns()
                self.channels["ownership_latest"].value = stamp
                self.channels["ownership_ros"].put_nowait((stamp, self.applied_parent, payload))
            else:
                self.channels["observer_ros"].put_nowait((topic, payload))
            return True
        except queue.Full:
            if topic == OWNERSHIP_TOPIC:
                self.counters["ownership_ros_dropped"] += 1
            self.counters["observer_ros_dropped"] += 1
            return False

    def _on_bridge_revoked(self, _keep_replay: bool = False) -> None:
        # Invalidate any queued AUTO before the next status timer runs.
        latest = self.channels.get("ownership_latest")
        if latest is not None:
            latest.value = 0
        self._vr_release_fence = None
        with self.channels["core_epoch"].get_lock():
            self.channels["core_epoch"].value = self.bridge._output_epoch

    def revoke(self, *, keep_replay: bool = False) -> None:
        self._vr_release_fence = None
        if self._original_revoke is not None:
            self._original_revoke(keep_replay=keep_replay)
            self._on_bridge_revoked(keep_replay)
        else:
            self.bridge._revoke_locked(keep_replay=keep_replay)

    def fence(self) -> tuple[Any, int, int]:
        return (
            self.channels["boot"],
            _generation(self.channels["parent_generation"]),
            self.bridge._output_epoch,
        )

    def authority_blocked(self) -> bool:
        return (
            self.channels["failure_stop"].is_set()
            or _generation(self.channels["parent_generation"]) > self.applied_parent
        )

    def verify(self, expected: Any) -> None:
        if self.channels["failure_stop"].is_set():
            raise RuntimeError(
                "control host failed; restart and explicit authorization required"
            )
        fence = self.fence()
        if (
            expected is None
            or len(expected) != 3
            or tuple(expected[:2]) != fence[:2]
        ):
            raise ValueError(
                "authorization revoked while request was waiting; explicit fresh authorization required"
            )
        if self.authority_blocked():
            raise ValueError(
                "negative safety request is pending; fresh authorization required after stop completes"
            )
        if tuple(expected) != fence:
            raise ValueError(
                "authorization revoked while request was waiting; explicit fresh authorization required"
            )

    def record_event(self, kind: str, name: str = "", args: tuple[Any, ...] = (), **fields: Any) -> dict[str, Any]:
        self.hook_sequence += 1
        event = dict(
            sequence=self.hook_sequence,
            kind=kind,
            name=name,
            args=args,
            clock_ns=self.owner.ros_clock(),
            fence=self.fence(),
            **fields,
        )
        try:
            self.channels["hooks"].put_nowait(event)
            return event
        except queue.Full:
            self.counters["recording_events_dropped"] += 1
            self.owner.recording_error = (
                "control recording observer queue full; capture incomplete"
            )
            raise RuntimeError(self.owner.recording_error)

    def async_hook(self, name: str, *args: Any) -> None:
        try:
            self.record_event("hook", name, args)
        except RuntimeError:
            pass  # 显式标记证据不完整，绝不阻塞活跃发送线程。

    def blocking_hook(self, name: str, *args: Any) -> Any:
        if self.bridge._command_output_enabled:
            raise RuntimeError("recording preparation requires closed control output")
        request = self.record_event("hook_request", name, args)
        deadline = time.monotonic() + 0.5
        try:
            while time.monotonic() < deadline:
                if (
                    self.channels["failure_stop"].is_set()
                    or _generation(self.channels["parent_generation"]) != request["fence"][1]
                ):
                    raise RuntimeError("recording preparation revoked")
                try:
                    reply = self.channels["hook_replies"].get(timeout=0.005)
                except queue.Empty:
                    continue
                if reply.get("sequence") != request["sequence"]:
                    continue
                if reply.get("error"):
                    raise RuntimeError(reply["error"])
                self.record_event("hook_ack", request_sequence=request["sequence"])
                return reply.get("result")
            raise RuntimeError("recording preparation acknowledgement timed out")
        except Exception:
            try:
                self.record_event("hook_cancel", request_sequence=request["sequence"])
            except RuntimeError:
                pass
            raise

    def snapshot(self) -> dict[str, Any]:
        result = self.bridge.status()
        result["control_process"] = dict(
            pid=os.getpid(),
            boot_id=self.channels["boot"],
            actor=True,
            parent_pid=self.channels["parent_pid"],
            python_switch_interval_ms=sys.getswitchinterval() * 1000,
            applied_negative_generation=self.applied_parent,
            pending_negative_generation=(
                _generation(self.channels["parent_generation"])
                if self.authority_blocked()
                else None
            ),
            **self.counters,
        )
        result["control_ready"] = self.bridge.control_ready()
        result["recovery_pending"] = bool(getattr(self.bridge, "_recovery", None))
        capture = getattr(self.bridge, "_publication_capture", None)
        result["publication_capture"] = capture.status() if capture else None
        result["authorization_fence"] = self.fence()
        result["snapshot_monotonic_ns"] = time.monotonic_ns()
        return result

    def update_snapshot(self, force: bool = False) -> dict[str, Any] | None:
        active_now = bool(self.owner.active)
        if active_now != self.last_ownership_active:
            self.channels["ownership_active"].value = active_now
            self.last_ownership_active = active_now
        if force or time.monotonic() - self.last_snapshot >= 0.15:
            snap = self.snapshot()
            _offer_latest(self.channels["status"], snap)
            self.last_snapshot = time.monotonic()
            if self._actor_os_tid > 0 and self.non_isolated_cpus:
                try:
                    tids_now = frozenset(os.listdir("/proc/self/task"))
                except OSError:
                    tids_now = frozenset()
                if tids_now != self._seen_task_tids:
                    self._seen_task_tids = tids_now
                    _fence_control_worker_aux_threads(
                        self._actor_os_tid, self.non_isolated_cpus
                    )
            return snap
        return None

    def guarded(self, operation: Any, expected: Any) -> Any:
        # 录制准备可能等待父进程钩子，不可跨越该等待持有父进程紧急锁；执行后再复核共享栅栏。
        self.verify(expected)
        try:
            return operation()
        finally:
            with self.channels["parent_generation"].get_lock():
                changed = expected[1] != self.channels["parent_generation"].value
            if changed or self.channels["failure_stop"].is_set():
                self.bridge._command_output_enabled = False
                self.bridge._revoke_locked()
                raise ValueError(
                    "authorization revoked during request; explicit fresh authorization required"
                )

    def intervention(
        self,
        name: str,
        data: dict[str, Any],
        recording_ready: bool,
        preparing_capture: bool,
        expected: Any,
    ) -> dict[str, Any]:
        operations = {
            "enable": lambda: self.owner.enable(preparing_capture=preparing_capture),
            "start_model": lambda: self.owner.start_model(
                control_ready=self.bridge.control_ready(),
                recording_ready=recording_ready,
            ),
            "enable_dagger": lambda: self.owner.set_dagger(
                True, preparing_capture=preparing_capture
            ),
            "disable_dagger": lambda: self.owner.set_dagger(False),
            "takeover": self.owner.takeover,
            "hold": self.owner.hold,
            "disable": self.owner.disable,
            "recover": self.bridge.recover_intervention,
            "return": lambda: self.owner.start_auto(
                recording_ready=recording_ready,
                control_ready=self.bridge.control_ready(),
            ),
        }
        if name not in operations:
            raise ValueError("unknown intervention operation")
        applied = [False]

        def apply() -> None:
            if name in {"enable", "enable_dagger"} and not self.owner.required_peers <= self.owner.peers.keys():
                raise ValueError(
                    "DAgger requires control participants: "
                    + ", ".join(sorted(self.owner.required_peers))
                )
            if name in {"enable", "start_model", "enable_dagger", "takeover", "recover", "return"}:
                self.guarded(operations[name], expected)
            else:
                operations[name]()
            applied[0] = True

        result = self.owner.request(
            data.get("request_id"),
            data.get("session_id", ""),
            data.get("expected_epoch"),
            apply,
        )
        return dict(ownership=result, applied=applied[0], request_id=data.get("request_id"))

    def _dispatch_capture(self, op: str, kwargs: dict[str, Any]) -> Any:
        if op == "capture_begin":
            self.child_selected = bool(kwargs.pop("selected", True))
            return self.bridge._publication_capture.begin_generation(**kwargs)
        if op == "capture_fence":
            return self.bridge._publication_capture.close_admission()
        if op == "capture_status":
            return self.bridge._publication_capture.status()
        if self.bridge._command_output_enabled:
            raise RuntimeError("publication capture shutdown requires closed control output")
        state = self.bridge._publication_capture.status()
        if state["inflight"] or state["pending_ingress"]:
            raise RuntimeError("publication capture must be drained before close")
        self.bridge._publication_capture.close()
        return None

    def pause_on_vr_release(self, expected):
        """Confirm an active VR output actually closed because its UDP owner released it."""
        self.verify(expected)
        bridge = self.bridge
        if (self.owner.active or bridge._replay_active or bridge._command_source != "vr"
                or not bridge._command_output_enabled or not bridge._ready_locked(time.monotonic())):
            return None

        def pause():
            topic = self.config.get("stop_topic", "/control/emergency_stop")
            if not bridge.emergency_stop(topic, "active VR operator released control"):
                return None
            flush = getattr(bridge, "_actor_flush_commands", None)
            if flush is not None:
                flush()
            fence = self.fence()
            if bridge._command_output_enabled or fence != (*expected[:2], expected[2] + 1):
                return None
            return fence

        self._vr_release_fence = self.guarded(pause, expected)
        return self.current_vr_release_receipt()

    @staticmethod
    def _is_non_motion_jog_payload(payload: Any) -> bool:
        if not isinstance(payload, dict):
            return False
        op = payload.get("op")
        if op in {"base_stop", "clear_arms", "reset_inference"}:
            return True
        if op == "base":
            raw_vel = payload.get("data")
            if isinstance(raw_vel, (list, tuple)) and len(raw_vel) == 3:
                try:
                    vels = [float(x) for x in raw_vel]
                except (TypeError, ValueError):
                    return False
                return all(math.isfinite(x) and abs(x) <= 1e-6 for x in vels)
            return False
        if op == "drag":
            cmd_json = payload.get("cmd_json")
            if isinstance(cmd_json, str) and cmd_json.strip():
                try:
                    import json as _json
                    from .command_dispatcher import is_drag_disable_payload

                    parsed = _json.loads(cmd_json)
                    return is_drag_disable_payload(parsed)
                except ValueError:
                    return False
        return False
    def current_vr_release_receipt(self):
        """Read-only proof, private to the actor. Reading it never enables output."""
        if (self._vr_release_fence != self.fence() or self.authority_blocked()
                or self.owner.active or self.bridge._replay_active or self.bridge._command_source != "vr"
                or self.bridge._command_output_enabled or not self.bridge._ready_locked(time.monotonic())):
            self._vr_release_fence = None
        return self._vr_release_fence

    def dispatch(self, request: dict[str, Any]) -> Any:
        op, args, kwargs = request["op"], request.get("args", ()), request.get("kwargs", {})
        expected = request.get("fence")
        if op == "consume_vr_release":
            # Only the trusted parent may send this private IPC. No generic resume fallback.
            deadline, = args
            self.verify(expected)
            if (not time.monotonic() < deadline or not expected
                    or self.current_vr_release_receipt() != tuple(expected)):
                raise ValueError("voluntary pause expired or superseded")
            self._vr_release_fence = None
            topic = self.config.get("stop_topic", "/control/emergency_stop")
            return self.dispatch(dict(request, op="resume_output", args=(topic,)))
        if op == "pause_on_vr_release":
            return self.pause_on_vr_release(expected)
        if op == "clock":
            return self.owner.ros_clock()
        if op == "record_barrier":
            return self.record_event("barrier")["sequence"]
        if op in {"capture_begin", "capture_fence", "capture_status", "capture_close"}:
            return self._dispatch_capture(op, kwargs)
        if op == "shutdown":
            self.bridge._command_output_enabled = False
            self.bridge._revoke_locked()
            self.update_snapshot(True)
            self.bridge._stop.set()
            return None
        if op == "resume_output":
            def resume() -> dict[str, Any]:
                self.bridge.set_command_output_enabled(True)
                self.bridge.publish(args[0], "std_msgs/msg/Bool", {"data": False})
                self.bridge.publish(
                    "/control/teleop/enabled",
                    "std_msgs/msg/Bool",
                    {"data": self.bridge._command_source == "vr"},
                )
                flush = getattr(self.bridge, "_actor_flush_commands", None)
                if flush is not None:
                    flush()
                return dict(authorization_fence=self.fence(), ownership=self.owner.snapshot())

            return self.guarded(resume, expected)
        if op in {"resume_safety_during_intervention", "recover_intervention"}:
            def resume_intervention() -> dict[str, Any]:
                if op == "resume_safety_during_intervention":
                    topic = (
                        args[0]
                        if args
                        else self.config.get("stop_topic", "/control/emergency_stop")
                    )
                    fn = getattr(self.bridge, "resume_safety_during_intervention", None)
                    if callable(fn):
                        raw = fn(topic)
                    else:
                        self.bridge.recover_intervention()
                        raw = None
                else:
                    raw = self.bridge.recover_intervention(*args, **kwargs)
                flush = getattr(self.bridge, "_actor_flush_commands", None)
                if flush is not None:
                    flush()
                min_snap_mono_ns = time.monotonic_ns()
                self.update_snapshot(True)
                out = dict(raw) if isinstance(raw, dict) else {}
                out.setdefault(
                    "pending_recovery",
                    bool(
                        getattr(self.bridge, "_recovery", None)
                        and self.owner.state in {"FAULT", "ESTOP"}
                    ),
                )
                out.setdefault("state", self.owner.state)
                out.update(
                    authorization_fence=self.fence(),
                    ownership=self.owner.snapshot(),
                    snapshot_monotonic_ns=min_snap_mono_ns,
                )
                return out

            return self.guarded(resume_intervention, expected)
        if op == "apply_intervention":
            name, data = args
            return self.intervention(name, data, expected=expected, **kwargs)
        if op.startswith("owner."):
            method = op[6:]
            if method not in _OWNER_METHODS:
                raise ValueError("unsupported ownership operation")
            if method in {"start_model", "start_auto", "recover"}:
                kwargs["control_ready"] = self.bridge.control_ready()
            if method in _POSITIVE_OWNER and not (method == "set_dagger" and not args[0]):
                return self.guarded(lambda: getattr(self.owner, method)(*args, **kwargs), expected)
            return getattr(self.owner, method)(*args, **kwargs)
        if op not in _BRIDGE_METHODS:
            raise ValueError("unsupported control operation")
        positive = (
            op
            in {
                "begin_replay",
                "request_manual_home",
                "request_replay_home",
                "recover_intervention",
                "set_control_source",
                "start_replay_alignment",
                "resume_replay_alignment",
            }
            or (op == "set_command_output_enabled" and args[0])
        )
        is_non_motion_jog = (
            op == "submit_jog_command"
            and bool(args)
            and self._is_non_motion_jog_payload(args[0])
        )
        data_request = op in {"publish", "publish_raw", "publish_replay_servo"} or (
            op == "submit_jog_command" and not is_non_motion_jog
        )
        if positive or data_request:
            return self.guarded(lambda: getattr(self.bridge, op)(*args, **kwargs), expected)
        result = getattr(self.bridge, op)(*args, **kwargs)
        if is_non_motion_jog and result:
            flush = getattr(self.bridge, "_actor_flush_commands", None)
            if callable(flush):
                flush()
        return result

    def urgent_check(self) -> bool:
        if not self.parent_liveness.is_alive():
            self.channels["failure_stop"].set()
        if self.channels["failure_stop"].is_set():
            if not self.hard_stopped:
                self.hard_stopped = True  # 负向冲刷可能触发递归 checkpoint。
                self.bridge.emergency_stop(
                    self.config.get("stop_topic", "/control/emergency_stop"),
                    "control process host or IPC failed; manual restart required",
                )
                flush = getattr(self.bridge, "_actor_flush_commands", None)
                if flush is not None:
                    flush()
                self.bridge._stop.set()
                self.update_snapshot(True)
            return False
        parent_gen = _generation(self.channels["parent_generation"])
        if parent_gen != self.seen_parent or (
            parent_gen > self.applied_parent and self.bridge._command_output_enabled
        ):
            self.bridge._command_output_enabled = False
            # 保留 replay 标志以便正常结束回放后允许回零；安全停机/切换源时在 dispatch 清零。
            self.bridge._revoke_locked(keep_replay=True)
            self.seen_parent = parent_gen
        return not self.bridge._stop.is_set()

    def _drain_replay_channel(self) -> None:
        replay_channel = self.channels.get("replay")
        if replay_channel is None:
            return
        replay_reader = getattr(replay_channel, "_reader", None)
        replay_ready = True
        if replay_reader is not None:
            try:
                replay_ready = bool(replay_reader.poll(0))
            except (OSError, ValueError):
                replay_ready = True
        if not replay_ready:
            return
        replay_deadline = time.monotonic() + 0.002
        for _ in range(32):
            if time.monotonic() >= replay_deadline:
                break
            try:
                replay_item = replay_channel.get_nowait()
            except queue.Empty:
                break
            expected = replay_item.get("fence")
            if expected is None or tuple(expected) != self.fence() or self.authority_blocked():
                self.counters["stale_queued_commands"] += 1
                continue
            key = (replay_item["topic"], replay_item["msg_type"])
            if key in getattr(self.bridge, "_actor_replay", ()):
                flush = getattr(self.bridge, "_actor_flush_commands", None)
                if (
                    callable(flush)
                    and getattr(self.bridge, "_actor_thread_ident", None) == threading.get_ident()
                ):
                    if not self.urgent_check():
                        return
                    flush()
            try:
                self.bridge.publish_raw(
                    replay_item["topic"], replay_item["msg_type"], replay_item["raw_data"]
                )
            except Exception:
                pass

    def pump(self, *, allow_snapshot: bool = True) -> None:
        if self.pumping:
            return
        self.pumping = True
        try:
            if not self.urgent_check():
                return
            deadline = time.monotonic() + 0.001
            for source in ("urgent", "requests"):
                reader = getattr(self.channels[source], "_reader", None)
                if reader is not None:
                    try:
                        if not reader.poll(0):
                            continue
                    except (OSError, ValueError):
                        pass
                for _ in range(4 if source == "urgent" else 2):
                    if time.monotonic() >= deadline:
                        break
                    try:
                        request = self.channels[source].get_nowait()
                    except queue.Empty:
                        break
                    try:
                        value = self.dispatch(request)
                        if _negative_operation(request["op"], request.get("args", ())):
                            generation = request.get("negative_generation")
                            if (
                                type(generation) is int
                                and 0 <= generation <= request["fence"][1]
                                and request["fence"][0] == self.channels["boot"]
                            ):
                                self.applied_parent = max(self.applied_parent, generation)
                        response = dict(id=request["id"], result=value)
                        req_op = request["op"]
                        if req_op in {
                            "set_control_source",
                            "set_command_output_enabled",
                            "resume_output",
                            "consume_vr_release",
                            "pause_on_vr_release",
                            "resume_safety_during_intervention",
                            "recover_intervention",
                            "apply_intervention",
                            "emergency_stop",
                            "begin_replay",
                            "end_replay",
                        } or req_op.startswith("owner."):
                            fresh_snap = self.update_snapshot(True)
                            if fresh_snap is not None and request["id"]:
                                response["snapshot"] = fresh_snap
                    except Exception as exc:
                        response = dict(
                            id=request["id"], error=str(exc), error_type=type(exc).__name__
                        )
                    if not request["id"]:
                        continue
                    response["ownership"] = self.owner.snapshot()
                    response["recovery_pending"] = bool(getattr(self.bridge, "_recovery", None))
                    response["authorization_fence"] = self.fence()
                    response["snapshot_monotonic_ns"] = time.monotonic_ns()
                    try:
                        self.channels["replies"].put_nowait(response)
                    except queue.Full:
                        self.counters["rpc_replies_dropped"] += 1
                        self.channels["failure_stop"].set()
            if allow_snapshot:
                self.update_snapshot()
            self._drain_replay_channel()
        finally:
            self.pumping = False
            self.ipc_drained.set()

    def start_ipc_wake(self) -> None:
        self.update_snapshot(True)
        wake = getattr(self.bridge, "_actor_wake", None)
        if self.ipc_wake_thread is not None or not callable(wake) or not hasattr(select, "poll"):
            return
        poller = select.poll()
        queue_fds: set[int] = set()
        for source in ("urgent", "requests", "replay"):
            chan = self.channels.get(source)
            reader = getattr(chan, "_reader", None) if chan is not None else None
            fd = reader.fileno() if reader is not None and hasattr(reader, "fileno") else None
            if isinstance(fd, int):
                poller.register(fd, select.POLLIN)
                queue_fds.add(fd)
        sentinel = getattr(self.parent_liveness.parent, "sentinel", None)
        sentinel_fd = sentinel if isinstance(sentinel, int) else None
        if sentinel_fd is not None:
            poller.register(sentinel_fd, select.POLLIN | select.POLLHUP | select.POLLERR)
        if not queue_fds and sentinel_fd is None:
            return
        self.ipc_stop_r, self.ipc_stop_w = os.pipe()
        poller.register(self.ipc_stop_r, select.POLLIN)

        def wake_loop() -> None:
            nonlocal sentinel_fd
            while True:
                try:
                    events = poller.poll(500)
                except (OSError, ValueError):
                    break
                if not events:
                    continue
                if any(fd == self.ipc_stop_r for fd, _ in events):
                    break
                for fd, mask in list(events):
                    if fd == sentinel_fd or (mask & select.POLLNVAL):
                        try:
                            poller.unregister(fd)
                        except (OSError, KeyError, ValueError):
                            pass
                        queue_fds.discard(fd)
                        if fd == sentinel_fd:
                            sentinel_fd = None
                if any(fd in queue_fds for fd, _ in events):
                    self.ipc_drained.clear()
                    wake()
                    self.ipc_drained.wait(0.005)
                else:
                    wake()

        self.ipc_wake_thread = threading.Thread(
            target=wake_loop, name="control-ipc-wake", daemon=True
        )
        self.ipc_wake_thread.start()

    def _allowed_command(self, expected: Any, command: Any, data: Any) -> bool:
        result = tuple(expected) == self.bridge._actor_command_fence()
        if self.authority_blocked():
            negative = getattr(self.bridge, "_actor_negative_command", lambda c, d: c == "stop")
            if not negative(command, data):
                result = False
        if not result:
            self.counters["stale_queued_commands"] += 1
        return result

    def run(self) -> None:
        prev_switch_interval = (
            sys.getswitchinterval() if hasattr(sys, "getswitchinterval") else None
        )
        if hasattr(sys, "setswitchinterval"):
            try:
                sys.setswitchinterval(0.001)
            except ValueError:
                pass
        orig_nice = _elevate_control_priority()
        _orig_affinity, self.non_isolated_cpus, _actor_target_cpu = _pin_control_actor_cpu()
        gc_was_enabled = gc.isenabled()

        def _apply_actor_affinity(pin_actor: bool) -> None:
            if not pin_actor:
                if self.non_isolated_cpus and hasattr(os, "sched_setaffinity"):
                    try:
                        os.sched_setaffinity(0, self.non_isolated_cpus)
                    except OSError:
                        pass
                return
            self._actor_os_tid = (
                os.gettid() if hasattr(os, "gettid") else os.getpid()
            )
            if self.non_isolated_cpus:
                _fence_control_worker_aux_threads(
                    self._actor_os_tid, self.non_isolated_cpus
                )
            if _actor_target_cpu is not None and hasattr(os, "sched_setaffinity"):
                try:
                    os.sched_setaffinity(self._actor_os_tid, {_actor_target_cpu})
                except OSError:
                    pass
            _set_linux_thread_name(b"control-actor")
            _elevate_control_rtprio()
            if self.non_isolated_cpus:
                try:
                    self._seen_task_tids = frozenset(os.listdir("/proc/self/task"))
                except OSError:
                    self._seen_task_tids = frozenset()
                _fence_control_worker_aux_threads(
                    self._actor_os_tid, self.non_isolated_cpus
                )
            gc.collect()
            if hasattr(gc, "freeze"):
                gc.freeze()
            if os.environ.get("HC_CONTROL_DISABLE_GC", "1").strip() != "0":
                gc.disable()

        self.bridge._actor_setup_affinity = _apply_actor_affinity
        terminal_error = False
        try:
            self.bridge._run()
            final_status = self.bridge.status()
            if isinstance(final_status, dict) and final_status.get("state") == "error":
                terminal_error = True
                _offer_latest(
                    self.channels["status"],
                    dict(
                        state="error",
                        error=str(final_status.get("error") or "control bridge failed"),
                        traceback=final_status.get("traceback"),
                        snapshot_monotonic_ns=time.monotonic_ns(),
                    ),
                )
        except BaseException as exc:
            terminal_error = True
            _offer_latest(
                self.channels["status"],
                dict(
                    state="error",
                    error=type(exc).__name__ + ": " + str(exc),
                    snapshot_monotonic_ns=time.monotonic_ns(),
                ),
            )
        finally:
            if gc_was_enabled and not gc.isenabled():
                gc.enable()
            if prev_switch_interval is not None and hasattr(sys, "setswitchinterval"):
                try:
                    sys.setswitchinterval(prev_switch_interval)
                except ValueError:
                    pass
            if (
                orig_nice is not None
                and hasattr(os, "setpriority")
                and hasattr(os, "PRIO_PROCESS")
            ):
                try:
                    os.setpriority(os.PRIO_PROCESS, 0, orig_nice)
                except OSError:
                    pass
            if self.ipc_stop_w is not None:
                try:
                    os.write(self.ipc_stop_w, b"x")
                except OSError:
                    pass
            if self.ipc_wake_thread is not None:
                self.ipc_wake_thread.join(timeout=1.0)
            for pipe_fd in (self.ipc_stop_r, self.ipc_stop_w):
                if pipe_fd is not None:
                    try:
                        os.close(pipe_fd)
                    except OSError:
                        pass
            capture = getattr(self.bridge, "_publication_capture", None)
            if capture is not None:
                state = capture.status()
                if not state.get("pending_ingress") and not state.get("inflight"):
                    try:
                        capture.close()
                    except Exception:
                        pass
            for name in ("observers", "observer_ros", "ownership_ros", "status", "replay", "replies", "hooks", "hook_replies"):
                if name in self.channels:
                    flush_status = (
                        name == "status"
                        and terminal_error
                        and self.parent_liveness.is_alive()
                    )
                    flush_replies = (
                        name == "replies"
                        and not terminal_error
                        and self.parent_liveness.is_alive()
                    )
                    if flush_status or flush_replies:
                        try:
                            self.channels[name].close()
                            self.channels[name].join_thread()
                        except Exception:
                            self.channels[name].cancel_join_thread()
                    else:
                        self.channels[name].cancel_join_thread()


def _cap_soft_rtprio_for_fastdds() -> int | None:
    """Keep soft RLIMIT_RTPRIO below 80 so custom ros2-fdds-ec async threads cannot livelock at FIFO 80."""
    try:
        import resource
    except ImportError:
        return None
    rlim_rtprio = getattr(resource, "RLIMIT_RTPRIO", None)
    if rlim_rtprio is None:
        return None
    raw_cap = os.environ.get("HC_RLIMIT_RTPRIO_CAP", "60").strip().lower()
    if raw_cap in {"off", "none", "false", "", "0"}:
        return None
    try:
        cap = int(raw_cap)
    except ValueError:
        return None
    try:
        ctrl_prio = int(os.environ.get("HC_CONTROL_RTPRIO", "40").strip() or "40")
    except ValueError:
        ctrl_prio = 40
    if 1 <= ctrl_prio < 80:
        cap = max(cap, ctrl_prio)
    cap = max(1, min(cap, 79))
    try:
        soft, hard = resource.getrlimit(rlim_rtprio)
        if soft == resource.RLIM_INFINITY or soft > cap:
            resource.setrlimit(rlim_rtprio, (cap, hard))
            return cap
        return soft
    except (OSError, ValueError):
        return None


def run_control_worker(
    config: dict[str, Any],
    channels: dict[str, Any],
    capture_spec: dict[str, Any] | None,
    bridge_factory: Any = None,
    *,
    parent_liveness_cls: Any,
) -> None:
    """运行隔离控制子进程宿主循环（CPU 隔离完全由 systemd `hc-rt.slice` 托管）。"""
    os.environ.setdefault("RMW_FASTRTPS_PUBLICATION_MODE", "ASYNCHRONOUS")
    _cap_soft_rtprio_for_fastdds()
    try:
        from tools.runtime.process_policy import apply_process_role

        # Migrate the spawned control child out of server.py's `hc-media.slice`
        # into `hc-rt.slice` BEFORE ROS/FastDDS threads spawn or SCHED_FIFO runs.
        apply_process_role("control_rt", apply_nice=False, apply_slice=True)
    except Exception:
        pass
    ControlWorkerHost(
        config,
        channels,
        capture_spec,
        bridge_factory=bridge_factory,
        parent_liveness_cls=parent_liveness_cls,
    ).run()

