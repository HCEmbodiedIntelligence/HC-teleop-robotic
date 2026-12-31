"""Observe physical control readiness independently of dashboard polling."""
from __future__ import annotations

import asyncio
from concurrent.futures import ThreadPoolExecutor
import math
import os
import threading
import time
from typing import Any


# A paused observer cannot accumulate a successful startup or keep a stale grant.
_MAX_SAMPLE_GAP = 1.0
_SAMPLE_PERIOD = 0.2
_READER_MAX_AGE = 3.0


def readiness_denial(runtime: Any) -> str:
    gate = getattr(runtime, "startup_readiness", None)
    if gate is None:
        return ""
    try:
        ros = runtime.ros.status()
        if not isinstance(ros, dict):
            return "控制状态读取失败"
        return gate.status(ros)["reason"]
    except Exception as exc:
        return f"控制状态读取失败 ({type(exc).__name__})"


def _core_blocker(ros: dict) -> str:
    if ros.get("state") == "error":
        return "ROS 控制核心异常，请检查日志并手动重启控制进程"
    if ros.get("state") != "running" or ros.get("command_mux", {}).get("enabled") is not True:
        return "ROS 控制核心未运行"
    return ""


class StartupReadiness:
    """A positive observation permits a manual request only. Never enables output."""

    @classmethod
    def from_environment(cls) -> StartupReadiness | None:
        if os.environ.get("HC_RUNTIME_MODE") != "teleop":
            return None
        raw = os.environ.get("HC_STARTUP_STABLE_SEC", "10").strip()
        try:
            stable_sec = float(raw)
        except ValueError:
            stable_sec = math.nan
        topics = tuple(dict.fromkeys(
            t.strip() for t in os.environ.get("HC_REQUIRED_SENSOR_TOPICS", "").split(",")
            if t.strip()
        ))
        return cls(stable_sec, topics)

    def __init__(self, stable_sec: float, topics: tuple[str, ...]):
        self._invalid_config = not math.isfinite(stable_sec) or stable_sec <= 0
        self.stable_sec = 10.0 if self._invalid_config else stable_sec
        self.topics = topics
        self._lock = threading.Lock()
        self._since = self._last = self._identity = None
        self._blockers = ["等待首次控制状态采样"]
        self._ready = False
        self._watch_loss = False
        self._reader_reports: dict[tuple[str, int], float] = {}
        self._awaiting_hardware = None

    def _observe(self, runtime: Any) -> tuple[list[str], tuple]:
        ros = runtime.ros.status()
        mux = ros.get("command_mux", {})
        config = runtime.config["ros"]
        blockers = []
        if self._invalid_config:
            blockers.append("HC_STARTUP_STABLE_SEC 必须是有限正数")
        if reason := _core_blocker(ros):
            blockers.append(reason)
        snapshot_age = 0.0
        if ros.get("isolated_control_process"):
            snapshot_age = time.monotonic() - (ros.get("snapshot_monotonic_ns") or 0) / 1e9
            if not 0 <= snapshot_age <= _MAX_SAMPLE_GAP:
                blockers.append("控制核心快照过期")
        control = runtime.control_runtime
        managed = control.status() if control is not None and control.enabled else {}
        if managed and managed.get("state") != "running":
            blockers.append("托管运动控制启动失败，请检查日志并手动重启控制进程"
                            if managed.get("state") == "failed" else "托管运动控制未运行")
        if (mux.get("source", "vr") == "vr" and runtime.config.get("vr", {}).get("enabled", True)
                and runtime.vr.status()["state"] != "running"):
            blockers.append("VR 网关未运行")
        # A stopped robot may correctly report ready=false until manually enabled.
        # Require its heartbeat, not positive acknowledgement of a pending enable.
        age = mux.get("hardware_ready_age")
        timeout = float(config.get("command_mux", {}).get("hardware_ready_timeout_sec", 0.5))
        if not isinstance(age, (float, int)) or not 0 <= age + snapshot_age <= timeout:
            blockers.append("硬件状态心跳缺失或过期")
        if mux.get("output_enabled") and not mux.get("hardware_ready"):
            now = time.monotonic()
            if self._awaiting_hardware is None:
                self._awaiting_hardware = now
            elif now - self._awaiting_hardware > timeout:
                blockers.append("恢复输出后未收到硬件就绪确认")
        else:
            self._awaiting_hardware = None
        health = ros.get("topic_health", {})
        if config.get("legacy_control_profile") or config.get("robot_api_profile"):
            feedback_ok = mux.get("feedback_ready") is True
            if config.get("legacy_control_profile"):
                feedback_ok &= ros.get("legacy_control", {}).get("feedback_ready") is True
        else:
            topic = config.get("command_mux", {}).get("observation_topic", "/observation/joint_states")
            obs = health.get(topic, {})
            age = obs.get("last_received_age")
            feedback_ok = obs.get("state") == "ok" and isinstance(age, (float, int)) and 0 <= age <= 0.25
        if not feedback_ok:
            blockers.append("必要关节反馈缺失或过期")
        if mux.get("missing_control_peers"):
            blockers.append("控制心跳缺失 " + ", ".join(mux["missing_control_peers"]))
        for topic in self.topics:
            state = health.get(topic, {}).get("state", "missing")
            if state != "ok":
                blockers.append(f"必需传感器 {topic} ({state})")
        peers = (ros.get("ownership", {}).get("peers", {})
                 if config.get("intervention", {}).get("legacy_topics") else {})
        return blockers, (ros.get("control_process", {}).get("boot_id"), mux.get("feedback_generation"),
                          managed.get("pid"), tuple(sorted(peers.items())))

    def _readers_live(self, executor: dict) -> bool:
        live = {"monitoring", "standby", "ready", "recording"}
        readers = executor.get("readers") or []
        if not readers or executor.get("error") or executor.get("state") not in live | {"starting"}:
            self._reader_reports.clear()
            return False
        now = time.time()
        reports = {}
        preparing = False
        for reader in readers:
            key = (reader.get("group"), reader.get("pid"))
            if not key[0] or not key[1] or key in reports or reader.get("error"):
                self._reader_reports.clear()
                return False
            if reader.get("state") == "starting":
                # Prepare flushes readers independently. Never extend the last
                # heartbeat or borrow it for a different group or process.
                preparing = True
                stamp = self._reader_reports.get(key, 0)
            elif reader.get("state") in live:
                stamp = reader.get("reported_at") or 0
            else:
                self._reader_reports.clear()
                return False
            if not -0.1 <= now - stamp <= _READER_MAX_AGE:
                return False
            reports[key] = stamp
        if executor.get("state") == "starting" and not preparing:
            return False
        if preparing and reports.keys() != self._reader_reports.keys():
            return False
        changed = bool(self._reader_reports) and reports.keys() != self._reader_reports.keys()
        self._reader_reports = reports
        return not changed

    def _observe_services(self, runtime: Any) -> list[str]:
        blockers = []
        if runtime.config.get("vr", {}).get("enabled", True) and runtime.vr.status()["state"] != "running":
            blockers.append("VR 网关未运行")
        # An idle reader and an RTC service with no viewers are both healthy.
        if not self._readers_live(runtime.recording_ros.status()):
            blockers.append("录制读取进程未运行或心跳过期")
        for name, camera in runtime.cameras.items():
            status = camera.status()
            if status.get("state") != "running" or status.get("video_process_stale"):
                blockers.append(f"相机服务 {name} 未运行或心跳过期")
        return blockers

    def sample(self, runtime: Any) -> None:
        started = time.monotonic()
        try:
            blockers, identity = self._observe(runtime)
        except Exception as exc:
            blockers, identity = [f"控制状态读取失败 ({type(exc).__name__})"], None
        try:
            services = self._observe_services(runtime)
        except Exception as exc:
            services = [f"服务状态读取失败 ({type(exc).__name__})"]
        now = time.monotonic()
        if now - started > _MAX_SAMPLE_GAP:
            blockers.append("控制状态采样超时")
        with self._lock:
            if self._last is not None and now - self._last > _MAX_SAMPLE_GAP:
                blockers.append("控制状态采样中断")
            if self._identity is not None and identity is not None and identity != self._identity:
                blockers.append("控制核心或反馈发生中断")
            # A camera or recorder failure denies new grants, but must not
            # interrupt an existing movement. A later control loss still must.
            lost = self._watch_loss and bool(blockers)
            self._identity, self._last = identity, now
            self._blockers = list(dict.fromkeys(blockers + services))
            if self._blockers:
                self._since = None
            elif self._since is None:
                self._since = now
            ready = self._since is not None and now - self._since >= self.stable_sec
            self._ready = ready
            if ready or lost:
                self._watch_loss = ready
        if lost:
            # Invalidate queued resumes and voluntary handoff receipts as well.
            # An old sampling thread must never act on a reloaded runtime.
            with runtime._safety_event_lock:
                if runtime.startup_readiness is self and not runtime._stopping:
                    runtime._on_safety_event("控制就绪中断，需手动恢复，" + "，".join(blockers), force=True)

    async def watch(self, runtime: Any) -> None:
        # Keep both the timer and the observation off the dashboard event loop
        # and its shared executor. A slow request must not suspend the watchdog.
        stop = threading.Event()

        def poll() -> None:
            while not stop.is_set() and not runtime._stopping and runtime.startup_readiness is self:
                self.sample(runtime)
                stop.wait(_SAMPLE_PERIOD)

        pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hc-readiness")
        worker = asyncio.get_running_loop().run_in_executor(pool, poll)
        try:
            await asyncio.shield(worker)
        finally:
            stop.set()
            # A stalled status provider must not block shutdown or a reload.
            # sample() rechecks the runtime identity before acting on a loss.
            try:
                if not worker.done():
                    await asyncio.wait({worker}, timeout=_MAX_SAMPLE_GAP)
            finally:
                pool.shutdown(wait=worker.done(), cancel_futures=True)

    def status(self, ros: dict | None = None) -> dict[str, Any]:
        with self._lock:
            expired = self._last is not None and time.monotonic() - self._last > _MAX_SAMPLE_GAP
            ready = self._ready and not expired
            blockers = ["控制状态采样过期"] if expired else list(self._blockers)
            stable = self._last - self._since if not expired and self._since is not None else 0.0
            identity = self._identity
        # A live snapshot can veto a cached grant between watcher ticks. Only
        # the watcher advances stability time and raises safety events.
        if ros is not None:
            veto = _core_blocker(ros)
            if (not veto and identity is not None
                    and ros.get("control_process", {}).get("boot_id") != identity[0]):
                veto = "控制核心或反馈发生中断"
            if veto:
                blockers = list(dict.fromkeys([veto, *blockers]))
                ready, stable = False, 0.0
        remaining = max(0.0, self.stable_sec - stable)
        reason = "，".join(blockers)
        if not ready and not reason:
            reason = f"全部必需模块已上线，仍需连续稳定 {remaining:.1f} 秒"
        return dict(ready=ready, phase="ready" if ready else "waiting" if blockers else "stabilizing",
                    stable_sec=self.stable_sec, observed_sec=round(stable, 2),
                    remaining_sec=round(remaining, 2), required_sensor_topics=list(self.topics),
                    blockers=blockers, reason=reason)
