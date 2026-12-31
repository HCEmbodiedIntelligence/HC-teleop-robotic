"""Evaluate live active blockers from runtime status, diagnostics, and hardware manifest."""
from __future__ import annotations

import time
from typing import Any

from ..diagnostic_logs import _is_routine_safety_stop
from .qos_graph_inspector import is_graph_qos_mismatch, qos_mismatch_key


_GROUP_LABELS = {
    "right_arm": "右臂",
    "left_arm": "左臂",
    "right": "右臂",
    "left": "左臂",
    "waist": "腰部",
    "chassis": "底盘",
    "hands": "灵巧手",
}


def _collect_qos_mismatches(status_payload: dict[str, Any]) -> list[dict[str, Any]]:
    collected: list[dict[str, Any]] = []
    ros_status = status_payload.get("ros") or {}
    actor = ros_status.get("control_actor") or {}
    for obs in (
        ros_status.get("qos_observer"),
        ros_status.get("qos_events"),
        actor.get("qos_events") if isinstance(actor, dict) else None,
    ):
        if isinstance(obs, dict):
            items = obs.get("mismatches") or []
            if isinstance(items, list):
                collected.extend(item for item in items if isinstance(item, dict))
    rec_exec = status_payload.get("recording_executor") or {}
    rec_items = rec_exec.get("qos_mismatches") or []
    if isinstance(rec_items, list):
        collected.extend(item for item in rec_items if isinstance(item, dict))
    native_topics = {
        str(item.get("topic") or "")
        for item in collected
        if not is_graph_qos_mismatch(item) and item.get("topic")
    }
    seen: set[tuple[str, ...]] = set()
    unique: list[dict[str, Any]] = []
    for item in collected:
        if is_graph_qos_mismatch(item) and str(item.get("topic") or "") in native_topics:
            continue
        key = qos_mismatch_key(item)
        if key in seen:
            continue
        seen.add(key)
        unique.append(item)
    return unique


def _active_control_source(status_payload: dict[str, Any]) -> str:
    ros_status = status_payload.get("ros") or {}
    mux = ros_status.get("command_mux") or {}
    if isinstance(mux, dict):
        src = str(mux.get("active_source") or mux.get("source") or "").strip().lower()
        if src:
            return src
    return ""


def _intervention_active(status_payload: dict[str, Any]) -> bool:
    ros_status = status_payload.get("ros") or {}
    ownership = ros_status.get("ownership") or {}
    if not isinstance(ownership, dict):
        return False
    state = str(ownership.get("state") or "").strip().upper()
    if state and state != "OFF":
        return True
    return bool(ownership.get("dagger_enabled"))


def _arm_fault_summary(drag_status: dict[str, Any] | None) -> str:
    if not isinstance(drag_status, dict):
        return ""
    if drag_status.get("supported") is False:
        return ""
    reasons: list[str] = []
    if drag_status.get("robot_connected") is False:
        reasons.append("机械臂控制器未连接")
    for side, label in (("left", "左臂"), ("right", "右臂")):
        sub = drag_status.get(side)
        if not isinstance(sub, dict):
            continue
        if sub.get("has_error"):
            err_label = str(sub.get("err_label") or f"错误码 {sub.get('err_code') or '未知'}").strip()
            reasons.append(f"{label}故障: {err_label}")
        elif sub.get("control_enabled", True) and sub.get("mode_ok") is False:
            reasons.append(f"{label}控制模式异常")
    if not reasons and drag_status.get("any_fault"):
        reasons.append(str(drag_status.get("last_error") or "机械臂存在故障").strip())
    return "；".join(reasons)


def evaluate_active_blockers(
    status_payload: dict[str, Any],
    *,
    diagnostics_summary: list[dict[str, Any]] | None = None,
    hardware_manifest: dict[str, Any] | None = None,
    drag_status: dict[str, Any] | None = None,
    session_id: str = "",
) -> dict[str, Any]:
    """Compute a prioritized, human-readable list of active blockers for UI and CLI."""
    items: list[dict[str, Any]] = []
    ros_status = status_payload.get("ros") or {}
    ctrl_runtime = status_payload.get("control_runtime") or {}
    vr_status = status_payload.get("vr") or {}
    topic_health = ros_status.get("topic_health") or {}
    manifest = hardware_manifest if isinstance(hardware_manifest, dict) else status_payload.get("hardware_manifest")
    manifest = manifest if isinstance(manifest, dict) else {}

    # 1. Control runtime failed
    if str(ctrl_runtime.get("state") or "").lower() == "failed":
        err = str(ctrl_runtime.get("error") or "控制进程异常退出")
        items.append(
            {
                "code": "control_runtime_failed",
                "severity": "blocked",
                "title": "控制层启动失败",
                "detail": err,
                "subsystem": "control",
                "actions": [
                    {"id": "restart_control", "label": "重启控制进程", "primary": True},
                    {"id": "open_logs", "label": "查看日志"},
                ],
            }
        )

    # 1.5 Isolated control worker / ROS bridge crashed
    if str(ros_status.get("state") or "").lower() == "error":
        ros_err = str(ros_status.get("error") or "控制子进程异常退出，请重启控制核心或中间件")
        items.append(
            {
                "code": "ros_control_error",
                "severity": "blocked",
                "title": "控制核心进程异常",
                "detail": ros_err,
                "subsystem": "control",
                "actions": [
                    {"id": "restart_control", "label": "重启控制进程", "primary": True},
                    {"id": "open_logs", "label": "查看日志"},
                ],
            }
        )

    # 2. Profile vs live hardware mismatch
    mismatch = manifest.get("profile_mismatch")
    if isinstance(mismatch, dict) and mismatch.get("message"):
        items.append(
            {
                "code": "profile_hardware_mismatch",
                "severity": "blocked",
                "title": "机型配置与实机硬件不匹配",
                "detail": str(mismatch["message"]),
                "subsystem": "hardware",
                "actions": [
                    {"id": "open_config", "label": "打开系统配置", "primary": True},
                    {"id": "open_logs", "label": "查看日志"},
                ],
            }
        )
    elif isinstance(mismatch, str) and mismatch.strip():
        items.append(
            {
                "code": "profile_hardware_mismatch",
                "severity": "blocked",
                "title": "机型配置与实机硬件不匹配",
                "detail": mismatch.strip(),
                "subsystem": "hardware",
                "actions": [
                    {"id": "open_config", "label": "打开系统配置", "primary": True},
                    {"id": "open_logs", "label": "查看日志"},
                ],
            }
        )

    # 2.5 Arm driver fault from live /status/arms/drag
    arm_fault = _arm_fault_summary(drag_status)
    if arm_fault:
        items.append(
            {
                "code": "arm_driver_fault",
                "severity": "blocked",
                "title": "机械臂驱动报错",
                "detail": f"{arm_fault}。请确认实体急停已旋出后再点击清错。",
                "subsystem": "hardware",
                "actions": [
                    {"id": "clear_arms", "label": "机械臂清错", "primary": True},
                    {"id": "open_logs", "label": "查看日志"},
                ],
            }
        )

    # 3. QoS incompatibilities
    qos_mismatches = _collect_qos_mismatches(status_payload)
    if qos_mismatches:
        unique_topics = list(dict.fromkeys(str(m.get("topic") or "<unknown>") for m in qos_mismatches))
        topics = unique_topics[:4]
        more = f" 等 {len(unique_topics)} 个话题" if len(unique_topics) > 4 else ""
        detail = f"话题 {', '.join(topics)}{more} 存在 QoS 协议不兼容，请检查发布者与订阅者可靠性或持久化策略"
        items.append(
            {
                "code": "qos_mismatch",
                "severity": "blocked",
                "title": "DDS QoS 协议不匹配",
                "detail": detail,
                "subsystem": "ros",
                "count": len(qos_mismatches),
                "mismatches": qos_mismatches[:12],
                "actions": [
                    {"id": "open_logs", "label": "查看日志", "primary": True},
                    {"id": "open_topics", "label": "检查话题配置"},
                ],
            }
        )

    # 4. No joint feedback in teleop mode after startup grace
    runtime_mode = str(status_payload.get("runtime_mode") or ros_status.get("runtime_mode") or "").lower()
    uptime = float(status_payload.get("uptime_seconds") or 0.0)
    obs_health = topic_health.get("/observation/joint_states")
    if (
        runtime_mode == "teleop"
        and str(ros_status.get("state") or "").lower() == "running"
        and uptime >= 3.0
        and isinstance(obs_health, dict)
        and str(obs_health.get("state") or "") == "no_data"
    ):
        domain_id = ros_status.get("domain_id")
        items.append(
            {
                "code": "no_joint_feedback",
                "severity": "blocked",
                "title": "未收到实机关节反馈",
                "detail": (
                    f"/observation/joint_states 无数据，请检查 HC_X1 是否已启动、"
                    f"ROS_DOMAIN_ID={domain_id} 是否一致以及 FastDDS 网卡配置"
                ),
                "subsystem": "hardware",
                "actions": [
                    {"id": "open_config", "label": "检查 ROS 域", "primary": True},
                    {"id": "open_logs", "label": "查看日志"},
                ],
            }
        )

    # 5. Clock skew
    skewed_topics = [
        topic
        for topic, info in topic_health.items()
        if isinstance(info, dict) and str(info.get("state") or "") == "clock_skew"
    ]
    if skewed_topics:
        items.append(
            {
                "code": "clock_skew",
                "severity": "blocked",
                "title": "检测到时钟域偏差",
                "detail": f"话题 {', '.join(sorted(skewed_topics)[:4])} 时间戳偏差超限，请检查设备时钟同步",
                "subsystem": "ros",
                "actions": [
                    {"id": "open_logs", "label": "查看日志", "primary": True},
                ],
            }
        )

    # 5.5 Intervention FAULT/ESTOP latch
    ownership = ros_status.get("ownership") or {}
    own_state = str(ownership.get("state") or "").upper() if isinstance(ownership, dict) else ""
    safety_stop_latched = bool(status_payload.get("safety_stop_active"))
    if own_state in {"FAULT", "ESTOP"}:
        own_reason = str(ownership.get("reason") or "推理或人工接管链路异常暂停").strip()
        # When software E-Stop is also latched, route the primary recovery button through
        # SafetyController.resume (/api/safety/resume) so recovery cannot bypass safety unlatching.
        primary_recovery_action = (
            {"id": "resume_safety", "label": "解除急停", "primary": True}
            if safety_stop_latched
            else {"id": "recover_intervention", "label": "故障复位", "primary": True}
        )
        detail_hint = (
            f"{own_reason}。安全急停锁定中，请确认现场安全后点击解除急停；推理端自动重置待接入。"
            if safety_stop_latched
            else f"{own_reason}。请确认现场安全后点击故障复位；推理端自动重置待接入。"
        )
        # TODO(inference-reset): 待推理端订阅 /control/motion/reset 后将 reset_inference 升级为闭环动作。
        items.append(
            {
                "code": "intervention_fault",
                "severity": "blocked",
                "title": "模型控制或接管已暂停锁定",
                "detail": detail_hint,
                "subsystem": "control",
                "actions": [
                    primary_recovery_action,
                    {"id": "reset_inference", "label": "重置推理（待推理端支持）"},
                    {"id": "clear_arms", "label": "机械臂清错"},
                ],
            }
        )

    # 6. Safety stop active
    if bool(status_payload.get("safety_stop_active")):
        reason = str(status_payload.get("safety_reason") or ros_status.get("safety_reason") or "").strip()
        is_startup_lock = (not reason) or _is_routine_safety_stop(reason)
        items.append(
            {
                "code": "safety_stop_active",
                "severity": "warning" if is_startup_lock else "blocked",
                "title": "安全急停锁定中",
                "detail": reason or "解除急停前机器人不会运动，请在确认现场安全后恢复控制",
                "subsystem": "control",
                "actions": [
                    {"id": "resume_safety", "label": "解除急停", "primary": True},
                    {"id": "clear_arms", "label": "机械臂清错"},
                ],
            }
        )

    # 7. Non-VR control source while VR is connected
    active_source = _active_control_source(status_payload)
    vr_connected = bool(
        (vr_status.get("connected") or vr_status.get("peer"))
        and not vr_status.get("timeout")
    )
    if (
        vr_connected
        and active_source
        and active_source != "vr"
        and not _intervention_active(status_payload)
    ):
        items.append(
            {
                "code": "control_source_non_vr",
                "severity": "warning",
                "title": f"当前控制源为 {active_source}",
                "detail": "当前控制源不是 VR，手柄操作不会驱动机器人",
                "subsystem": "control",
                "actions": [
                    {"id": "switch_source_vr", "label": "切回 VR 控制", "primary": True},
                ],
            }
        )

    # 7.5 Disk capacity watermarks and recording protection
    storage_info = status_payload.get("storage")
    if not isinstance(storage_info, dict):
        rec_info = status_payload.get("recording")
        if isinstance(rec_info, dict) and isinstance(rec_info.get("storage"), dict):
            storage_info = rec_info["storage"]
    if isinstance(storage_info, dict) and storage_info.get("enabled", True):
        disk_level = str(storage_info.get("level") or "ok").lower()
        disk_detail = str(storage_info.get("reason") or "").strip()
        if disk_level in {"critical", "emergency"}:
            items.append(
                {
                    "code": "disk_space_critical",
                    "severity": "blocked",
                    "title": (
                        "磁盘空间耗尽，已自动停录并拦截录制"
                        if disk_level == "emergency"
                        else "磁盘可用空间不足，已拦截录制"
                    ),
                    "detail": disk_detail or "录制分区可用空间低于最小阈值，请立即回收源包或清理历史数据",
                    "subsystem": "recording",
                    "actions": [
                        {"id": "reclaim_storage", "label": "立即回收源包与旧日志", "primary": True},
                        {"id": "open_logs", "label": "查看日志"},
                    ],
                }
            )
        elif disk_level == "warning":
            items.append(
                {
                    "code": "disk_space_low",
                    "severity": "warning",
                    "title": "磁盘剩余空间偏低",
                    "detail": disk_detail or "录制分区剩余空间低于告警水位，建议及时清理或转移数据",
                    "subsystem": "recording",
                    "actions": [
                        {"id": "reclaim_storage", "label": "回收已验证源包与旧日志", "primary": True},
                    ],
                }
            )

    # 8. Hardware read-only groups (informational only; does not degrade ready state)
    controllable = manifest.get("controllable_groups")
    if isinstance(controllable, dict):
        readonly = [
            _GROUP_LABELS.get(str(group), str(group))
            for group, enabled in controllable.items()
            if enabled is False
        ]
        if readonly:
            items.append(
                {
                    "code": "hardware_readonly_groups",
                    "severity": "info",
                    "title": "部分关节组当前为只读模式",
                    "detail": f"以下分组未开启控制写入: {', '.join(readonly)}",
                    "subsystem": "hardware",
                }
            )

    # 9. Recent subsystem errors not already surfaced above
    covered_subsystems = {
        str(item.get("subsystem") or "")
        for item in items
        if item.get("severity") == "blocked"
    }
    for group in diagnostics_summary or ():
        if not isinstance(group, dict):
            continue
        sub = str(group.get("subsystem") or "middleware")
        recent_errors = int(group.get("recent_errors") or 0)
        if recent_errors <= 0 or sub in covered_subsystems:
            continue
        latest = group.get("latest_error") or {}
        lines = (
            str(latest.get("message") or "").strip().splitlines()
            if isinstance(latest, dict)
            else []
        )
        latest_msg = lines[0][:200] if lines else ""
        recent_actions = [{"id": "open_logs", "label": "查看日志", "primary": True}]
        if sub == "hardware":
            recent_actions.append({"id": "clear_arms", "label": "机械臂清错"})
        latest_err_id = (
            int(latest["id"])
            if isinstance(latest, dict)
            and not isinstance(latest.get("id"), bool)
            and isinstance(latest.get("id"), int)
            else None
        )
        items.append(
            {
                "code": "recent_subsystem_error",
                "severity": "warning",
                "title": f"{sub} 子系统近期有 {recent_errors} 条错误",
                "detail": latest_msg or "请切换至运行日志页查看详情",
                "subsystem": sub,
                "latest_error_id": latest_err_id,
                "actions": recent_actions,
            }
        )

    readiness = status_payload.get("startup_readiness")
    if isinstance(readiness, dict) and readiness.get("ready") is False:
        for item in items:
            if "actions" in item:
                item["actions"] = [
                    action for action in item["actions"]
                    if action["id"] not in {"resume_safety", "recover_intervention", "switch_source_vr"}
                ]
        position = sum(item["code"] in {"control_runtime_failed", "ros_control_error"} for item in items)
        items.insert(position, {
            "code": "startup_readiness",
            "severity": "blocked",
            "title": "正在等待控制就绪",
            "detail": readiness["reason"],
            "subsystem": "control",
            "actions": [{"id": "open_logs", "label": "查看日志", "primary": True}],
        })

    severities = {item["severity"] for item in items}
    if "blocked" in severities:
        state = "blocked"
        headline = next(item["title"] for item in items if item["severity"] == "blocked")
    elif "warning" in severities:
        state = "warning"
        headline = next(item["title"] for item in items if item["severity"] == "warning")
    else:
        state = "ready"
        headline = "系统就绪，未检测到阻塞项"

    out: dict[str, Any] = {
        "state": state,
        "headline": headline,
        "items": items,
        "updated_at": time.time(),
    }
    if session_id:
        out["session_id"] = str(session_id)
    return out
