"""Admission for managed teleop captures. Never substitute bridge data for reader health."""
from __future__ import annotations

from contextlib import nullcontext
import json
import os
from pathlib import Path
import time
from typing import Any

SETTLE_SEC = 2.5
MAX_AGE_SEC = 1.2
SIMULATED_PREFIX = "simulated_"


class ReadinessError(ValueError):
    def __init__(self, issues, status=400):
        self.issues = issues
        self.status = status
        super().__init__("，".join(item["reason"] for item in issues[:4]))


def _issue(topic, kind, reason):
    return {"topic": topic, "kind": kind, "state": kind, "reason": reason}


def _sources(metadata):
    try:
        sources = json.loads(metadata.get("sensor_sources", "{}"))
    except (TypeError, ValueError):
        return None
    if not isinstance(sources, dict) or any(v not in ("physical", "simulated", "off") for v in sources.values()):
        return None
    return sources


def simulated(metadata):
    sources = _sources(metadata or {})
    return sources is None or "simulated" in sources.values() or bool((metadata or {}).get("hc7_simulated"))


def local_only(metadata):
    return simulated(metadata) or (metadata or {}).get("recording_start_scope") == "locked_observations"


def dataset_local_only(target: Path) -> bool:
    """Keep source provenance when a user renames a dataset or its MCAP."""
    from .mcap_schema_inspect import read_recording_metadata

    if target.name.startswith(SIMULATED_PREFIX):
        return True
    if target.is_dir():
        sync = target / "meta" / "teleop_sync.json"
        if sync.exists():
            try:
                info = json.loads(sync.read_text(encoding="utf-8"))
                return local_only(info.get("recording_profile"))
            except (OSError, ValueError, AttributeError):
                return True
        target = target / "raw.mcap"
    return target.is_file() and local_only(read_recording_metadata(target))


def enabled(runtime):
    return ((os.environ.get("HC_RUNTIME_MODE") == "teleop" and os.environ.get("HC_RECORDING_READINESS") == "1")
            or simulated(getattr(runtime, "session_profile_metadata", {})))


def _source_matches(topic, sources):
    from .sensor_sources import GROUPS, PREFIX

    simulated_topic = topic.startswith(PREFIX + "/")
    original = topic.removeprefix(PREFIX) if simulated_topic else topic
    group = next((k for k, items in GROUPS.items() if original in items), None)
    expected = sources.get(group)
    return expected == "simulated" if simulated_topic else expected in (None, "physical")


def _locked(status):
    ros = status.get("ros") or {}
    mux = ros.get("command_mux") or {}
    return (status.get("safety_stop_active") is True and ros.get("state") == "running"
            and (ros.get("ownership") or {}).get("state") == "OFF" and mux.get("source") == "vr"
            and mux.get("output_enabled") is False and mux.get("hardware_ready") is False
            and mux.get("replay_active") is False and (status.get("replay") or {}).get("is_active") is False
            and type(status.get("safety_generation")) is int)


def _fresh(stat, item, now):
    from .ros_recording_executor import _CDR_HEADER_TYPES

    header = stat.get("header_stamp_sec")
    age = stat.get("last_received_age")
    return (stat.get("topic") == item["topic"] and stat.get("type") == item.get("type")
            and stat.get("has_data") is True and stat.get("messages", 0) >= 2
            and stat.get("hz", 0) >= (item.get("min_hz") or stat.get("min_hz", 1))
            and age is not None and 0 <= age <= MAX_AGE_SEC
            and ((header is None and item.get("type") not in _CDR_HEADER_TYPES)
                 or (header is not None and -.1 <= now - header <= MAX_AGE_SEC)))


def inspect_inputs(runtime: Any, status: dict, selection=None):
    """Classify one status snapshot for the web banner, precheck or start."""
    from .recording_controller import check_recording_topics

    executor = status.get("recording_executor") or {}
    health = executor.get("topic_health") or {}
    subs = runtime.config.get("ros", {}).get("subscriptions", [])
    topics, checked, issues = check_recording_topics(subs, health)
    actions = {i["topic"] for i in topics if i["topic"].startswith("/action/")}
    now = time.time()
    readers = executor.get("readers") or []
    active = ("ready", "recording")
    if executor.get("state") in {"standby", "monitoring"} and not executor.get("error"):
        issues.insert(0, _issue("recorder", "idle", "录制读取进程待机中，点击开始录制后将自动预检"))
    elif (executor.get("error") or executor.get("state") not in active or not readers
            or any(r.get("error") or r.get("state") not in active
                   or not -.1 <= now - (r.get("reported_at") or 0) <= MAX_AGE_SEC for r in readers)):
        issues.append(_issue("recorder", "unavailable", "录制读取进程未就绪或状态已过期"))
    startup = status.get("startup_readiness")
    if startup is not None and startup.get("ready") is not True:
        issues.insert(0, _issue("startup", "not_ready", startup.get("reason") or "等待所有模块稳定"))
    if not topics or len({i["topic"] for i in topics}) != len(topics):
        issues.append(_issue("selection", "selection_invalid", "录制话题为空或存在重复选择"))
    for item, stat in zip(topics, checked):
        if stat.get("state") == "ok" and not _fresh(stat, item, now):
            issues.append(_issue(item["topic"], "stale", item["topic"] + " 缺少新鲜帧或频率不足"))

    # A missing reader is not a silent reader. The exception covers *all* or none
    # of the selected action topics and never filters any observation issue.
    waiting = []
    if actions and _locked(status):
        if len(topics) > len(actions) and all(
            health.get(t, {}).get("state") == "no_data" and health[t].get("messages") == 0
            and health[t].get("has_data") is False and health[t].get("topic") == t for t in actions
        ):
            waiting = sorted(actions)
            issues = [i for i in issues if i["topic"] not in actions or i["kind"] != "no_data"]
        else:
            issues.append(_issue("actions", "unexpected_output", "锁定时动作流不符合静默条件，或未选择观测话题"))

    sources = _sources(runtime.session_profile_metadata)
    if sources is None or any(not _source_matches(i["topic"], sources) for i in topics):
        issues.append(_issue("profile", "invalid_sources", "传感器来源标记无效，或与实际录制话题不一致"))
    if selection is None:
        selection = (status.get("recording") or {}).get("recording_selection")
        if selection is None and getattr(runtime, "platform", None) is None:
            selection = {"mode": "local"}
    if (waiting or simulated(runtime.session_profile_metadata)) and (
        not isinstance(selection, dict) or selection.get("mode") != "local"
    ):
        issues.append(_issue("selection", "local_only", "模拟数据或锁定时的观测录制仅支持本机保存"))
    scope = "locked_observations" if waiting else "with_actions" if actions else "observations_only"
    summary = dict(
        ready=not issues, topic_count=len(topics), scope=scope, waiting_for_actions=waiting,
        sensor_sources=sources or {}, motion_data_ready=bool(actions) and not issues and not waiting,
        observations_ready=len(topics) > len(actions) and not any(i["topic"] not in actions for i in issues),
        safety_generation=status.get("safety_generation"), reason=issues[0]["reason"] if issues else "",
    )
    return topics, checked, issues, summary


def status_summary(runtime, status):
    return inspect_inputs(runtime, status)[-1]


def prepare(runtime, selection=None):
    if runtime.recording_ros is None:
        raise RuntimeError("录制读取进程未运行")
    if runtime.recorder.status().get("recording"):
        # A precheck is not permission to reset a live reader.
        return inspect_inputs(runtime, runtime.status(), selection)
    runtime.recording_ros.prepare_recording()
    deadline = time.monotonic() + SETTLE_SEC
    while True:
        result = inspect_inputs(runtime, runtime.status(), selection)
        if not result[2] or time.monotonic() >= deadline:
            return result
        time.sleep(.1)


def start_checked(runtime, filename, selection=None):
    """Defer preflight until after task replay and active-writer conflict detection."""
    from .recording_controller import start_capture

    recorder = runtime.recorder

    def admit(resolved_selection):
        _, _, issues, summary = prepare(runtime, resolved_selection)
        if issues:
            raise ReadinessError(issues)
        if (summary["safety_generation"] is None or
                getattr(runtime, "_safety_event_generation", None) != summary["safety_generation"]):
            raise ReadinessError([_issue("safety", "state_changed", "预检期间控制状态发生变化，请重试")])
        return dict(runtime.session_profile_metadata, recording_start_scope=summary["scope"],
                    recording_waiting_for_actions=json.dumps(summary["waiting_for_actions"]))

    if runtime.platform is not None:
        return recorder.start_for_notification(filename, runtime.session_profile_metadata, selection, preflight=admit)
    with getattr(recorder, "_lifecycle_lock", nullcontext()):
        if recorder.status().get("recording"):
            raise ReadinessError([_issue("recorder", "RECORDING_ACTIVE", "已有录制正在进行，请先停止")], 409)
        metadata = admit(selection)
        if simulated(metadata):
            filename = SIMULATED_PREFIX + (Path(filename).name or time.strftime("teleop_%Y%m%d_%H%M%S.mcap"))
        return start_capture(recorder, filename, metadata)
