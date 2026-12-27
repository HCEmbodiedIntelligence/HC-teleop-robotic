"""Standard ROS 2 diagnostic_msgs/DiagnosticArray publisher for /diagnostics.

Bridges HC middleware status (hardware_manifest, active_blockers, qos_events,
topic_health, performance) onto the standard ROS 2 `/diagnostics` topic so
`diagnostic_aggregator`, `rqt_robot_monitor`, and `foxglove_bridge` can consume
robot health without custom middleware-specific adapters.
"""
from __future__ import annotations

from typing import Any

# Standard diagnostic_msgs/DiagnosticStatus level constants (bytes in rclpy Humble)
LEVEL_OK = 0
LEVEL_WARN = 1
LEVEL_ERROR = 2
LEVEL_STALE = 3


def build_diagnostic_entries(status_payload: dict[str, Any]) -> list[dict[str, Any]]:
    """Build pure-Python DiagnosticStatus-compatible dicts from runtime or bridge status."""
    if not isinstance(status_payload, dict):
        return []
    ros_status = status_payload.get("ros") if isinstance(status_payload.get("ros"), dict) else status_payload
    entries: list[dict[str, Any]] = []

    # 1. Active blockers summary (when runtime-level status is supplied)
    blockers = status_payload.get("active_blockers")
    if isinstance(blockers, dict):
        b_state = str(blockers.get("state") or "ready").lower()
        b_items = [item for item in (blockers.get("items") or ()) if isinstance(item, dict)]
        level = LEVEL_ERROR if b_state == "blocked" else LEVEL_WARN if b_state == "warning" else LEVEL_OK
        entries.append(
            {
                "name": "HC/ActiveBlockers",
                "hardware_id": "hc_middleware",
                "level": level,
                "message": str(blockers.get("headline") or b_state),
                "values": {
                    "state": b_state,
                    "count": str(len(b_items)),
                    "codes": ",".join(str(it.get("code") or "") for it in b_items[:8]),
                },
            }
        )

    # 2. Live hardware manifest
    manifest = status_payload.get("hardware_manifest")
    if isinstance(manifest, dict):
        mismatch = manifest.get("profile_mismatch")
        has_mismatch = bool(
            (isinstance(mismatch, dict) and mismatch.get("message"))
            or (isinstance(mismatch, str) and mismatch.strip())
        )
        ctrl_groups = manifest.get("controllable_groups") if isinstance(manifest.get("controllable_groups"), dict) else {}
        readonly = [str(k) for k, v in ctrl_groups.items() if v is False]
        if has_mismatch:
            level = LEVEL_ERROR
            msg = str(mismatch.get("message") if isinstance(mismatch, dict) else mismatch)
        elif readonly:
            level = LEVEL_WARN
            msg = f"read-only groups: {', '.join(readonly)}"
        else:
            level = LEVEL_OK
            msg = f"profile={manifest.get('active_profile_id') or 'unknown'}"
        joint_names = manifest.get("joint_names")
        if not isinstance(joint_names, (list, tuple)):
            joint_names = manifest.get("observed_joints") or ()
        entries.append(
            {
                "name": "HC/HardwareManifest",
                "hardware_id": str(manifest.get("active_profile_id") or "hc_robot"),
                "level": level,
                "message": msg,
                "values": {
                    "active_profile_id": str(manifest.get("active_profile_id") or ""),
                    "robot_model": str(manifest.get("robot_model") or ""),
                    "observed_joint_count": str(len(joint_names)),
                    "readonly_groups": ",".join(readonly),
                },
            }
        )

    # 3. DDS QoS mismatches
    qos_events = ros_status.get("qos_events") if isinstance(ros_status, dict) else None
    if isinstance(qos_events, dict):
        mismatches = [m for m in (qos_events.get("mismatches") or ()) if isinstance(m, dict)]
        level = LEVEL_ERROR if mismatches else LEVEL_OK
        msg = (
            f"{len(mismatches)} incompatible QoS endpoint(s)"
            if mismatches
            else "all observed endpoints QoS-compatible"
        )
        entries.append(
            {
                "name": "HC/QoS",
                "hardware_id": "hc_dds",
                "level": level,
                "message": msg,
                "values": {
                    "mismatch_topics": str(len(mismatches)),
                    "mismatch_total": str(int(qos_events.get("mismatch_total") or 0)),
                    "topics": ",".join(str(m.get("topic") or "") for m in mismatches[:8]),
                },
            }
        )

    # 4. System & runtime performance bottleneck
    perf = status_payload.get("performance")
    if isinstance(perf, dict):
        bn = perf.get("bottleneck") if isinstance(perf.get("bottleneck"), dict) else {}
        bn_state = str(bn.get("state") or "ok").lower()
        level = LEVEL_ERROR if bn_state == "bottleneck" else LEVEL_WARN if bn_state == "warning" else LEVEL_OK
        cpu = perf.get("cpu") if isinstance(perf.get("cpu"), dict) else {}
        psi = perf.get("psi") if isinstance(perf.get("psi"), dict) else {}
        ctrl = perf.get("control") if isinstance(perf.get("control"), dict) else {}
        entries.append(
            {
                "name": "HC/Performance",
                "hardware_id": "hc_host",
                "level": level,
                "message": str(bn.get("headline") or bn_state),
                "values": {
                    "bottleneck_source": str(bn.get("source") or "none"),
                    "cpu_peak_pct": str(cpu.get("peak_pct", 0.0)),
                    "cpu_psi_avg10": str(psi.get("cpu_some_avg10", 0.0)),
                    "io_psi_avg10": str(psi.get("io_some_avg10", 0.0)),
                    "control_last_ms": str(ctrl.get("last_ms", 0.0)),
                },
            }
        )

    # 5. Core ROS topic health (bounded to avoid huge DiagnosticArray payloads)
    topic_health = ros_status.get("topic_health") if isinstance(ros_status, dict) else None
    if isinstance(topic_health, dict):
        for topic in sorted(topic_health)[:24]:
            info = topic_health.get(topic)
            if not isinstance(info, dict):
                continue
            st = str(info.get("state") or "ok").lower()
            if st == "clock_skew":
                level = LEVEL_ERROR
            elif st == "no_data":
                level = LEVEL_STALE
            elif st == "low_rate":
                level = LEVEL_WARN
            else:
                level = LEVEL_OK
            entries.append(
                {
                    "name": f"HC/Topic{topic}",
                    "hardware_id": "hc_ros",
                    "level": level,
                    "message": str(info.get("message") or st),
                    "values": {
                        "topic": str(topic),
                        "hz": str(info.get("hz", 0.0)),
                        "min_hz": str(info.get("min_hz", 0.0)),
                        "state": st,
                    },
                }
            )
    return entries


def publish_diagnostic_array(
    node: Any,
    publisher: Any,
    status_payload: dict[str, Any],
) -> int:
    """Serialize and publish a standard diagnostic_msgs/msg/DiagnosticArray message."""
    if node is None or publisher is None:
        return 0
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

    entries = build_diagnostic_entries(status_payload)
    if not entries:
        return 0
    msg = DiagnosticArray()
    try:
        msg.header.stamp = node.get_clock().now().to_msg()
    except Exception:
        pass
    statuses = []
    for item in entries:
        status = DiagnosticStatus()
        lvl = int(item.get("level", LEVEL_OK))
        # rclpy Humble uses bytes (b'\x00' .. b'\x03') for byte fields.
        status.level = bytes([max(0, min(3, lvl))])
        status.name = str(item.get("name") or "HC/Status")
        status.hardware_id = str(item.get("hardware_id") or "hc_middleware")
        status.message = str(item.get("message") or "")
        status.values = [
            KeyValue(key=str(k), value=str(v))
            for k, v in (item.get("values") or {}).items()
        ]
        statuses.append(status)
    msg.status = statuses
    publisher.publish(msg)
    return len(statuses)
