"""Standard ROS 2 Graph API QoS compatibility inspector (zero private rclpy mutation).

Inspects offered vs requested QoS profiles via `node.get_publishers_info_by_topic()` and
`node.get_subscriptions_info_by_topic()` at low frequency (e.g. 0.5-1 Hz). This provides
deterministic DDS QoS incompatibility detection without touching internal `rclpy`
waitables or callback-group entity sets, and also works when `HC_QOS_EVENT_OBSERVER=0`
or for late-created endpoints.
"""
from __future__ import annotations

import time
from typing import Any


def _policy_name(value: Any) -> str:
    if value is None:
        return "UNKNOWN"
    name = getattr(value, "name", None)
    if isinstance(name, str) and name:
        return name.upper()
    text = str(value).strip()
    if "." in text:
        text = text.rsplit(".", 1)[-1]
    return text.upper() or "UNKNOWN"


def _reliability_incompatible(offered: Any, requested: Any) -> bool:
    off = _policy_name(offered)
    req = _policy_name(requested)
    # DDS RxO rule: BEST_EFFORT publisher cannot satisfy RELIABLE subscriber.
    return off == "BEST_EFFORT" and req == "RELIABLE"


def _durability_incompatible(offered: Any, requested: Any) -> bool:
    off = _policy_name(offered)
    req = _policy_name(requested)
    # DDS RxO rule: VOLATILE publisher cannot satisfy TRANSIENT_LOCAL subscriber.
    return off == "VOLATILE" and req == "TRANSIENT_LOCAL"


def _liveliness_incompatible(offered: Any, requested: Any) -> bool:
    off = _policy_name(offered)
    req = _policy_name(requested)
    return off == "AUTOMATIC" and req in {"MANUAL_BY_TOPIC", "MANUAL_BY_NODE"}


def inspect_topic_qos_compatibility(
    publishers: list[Any],
    subscriptions: list[Any],
    *,
    topic: str,
) -> list[dict[str, Any]]:
    """Compare offered vs requested QoS across publisher/subscriber info lists for one topic."""
    findings: list[dict[str, Any]] = []
    seen: set[tuple[str, str, str, str]] = set()
    for pub in publishers:
        pub_qos = getattr(pub, "qos_profile", None)
        if pub_qos is None:
            continue
        pub_node = str(getattr(pub, "node_name", "") or "")
        for sub in subscriptions:
            sub_qos = getattr(sub, "qos_profile", None)
            if sub_qos is None:
                continue
            sub_node = str(getattr(sub, "node_name", "") or "")
            reasons: list[str] = []
            if _reliability_incompatible(
                getattr(pub_qos, "reliability", None),
                getattr(sub_qos, "reliability", None),
            ):
                reasons.append("RELIABILITY(BEST_EFFORT->RELIABLE)")
            if _durability_incompatible(
                getattr(pub_qos, "durability", None),
                getattr(sub_qos, "durability", None),
            ):
                reasons.append("DURABILITY(VOLATILE->TRANSIENT_LOCAL)")
            if _liveliness_incompatible(
                getattr(pub_qos, "liveliness", None),
                getattr(sub_qos, "liveliness", None),
            ):
                reasons.append("LIVELINESS")
            if not reasons:
                continue
            reason_str = ",".join(reasons)
            dedup_key = (topic, pub_node, sub_node, reason_str)
            if dedup_key in seen:
                continue
            seen.add(dedup_key)
            findings.append(
                {
                    "topic": topic,
                    "endpoint_kind": "graph_pair",
                    "event_type": "GRAPH_INCOMPATIBLE_QOS",
                    "node": f"{pub_node}->{sub_node}".strip("->"),
                    "publisher_node": pub_node,
                    "subscriber_node": sub_node,
                    "reason": reason_str,
                    "offered_reliability": _policy_name(getattr(pub_qos, "reliability", None)),
                    "requested_reliability": _policy_name(getattr(sub_qos, "reliability", None)),
                    "offered_durability": _policy_name(getattr(pub_qos, "durability", None)),
                    "requested_durability": _policy_name(getattr(sub_qos, "durability", None)),
                }
            )
    return findings


def inspect_node_qos_mismatches(
    node: Any,
    topics: list[str] | tuple[str, ...] | set[str] | None = None,
) -> list[dict[str, Any]]:
    """Query standard ROS 2 graph API on `node` for QoS incompatibilities across topics."""
    if node is None:
        return []
    get_pubs = getattr(node, "get_publishers_info_by_topic", None)
    get_subs = getattr(node, "get_subscriptions_info_by_topic", None)
    if not callable(get_pubs) or not callable(get_subs):
        return []
    if topics is None:
        topic_set: set[str] = set()
        for ep in (*getattr(node, "publishers", ()), *getattr(node, "subscriptions", ())):
            tname = str(getattr(ep, "topic_name", "") or getattr(ep, "topic", "") or "").strip()
            if tname and tname not in {"/rosout", "/parameter_events"}:
                topic_set.add(tname)
        target_topics = sorted(topic_set)
    else:
        target_topics = sorted({str(t).strip() for t in topics if str(t).strip()})

    now_wall = time.time()
    all_findings: list[dict[str, Any]] = []
    for topic in target_topics:
        try:
            pubs = list(get_pubs(topic) or ())
            subs = list(get_subs(topic) or ())
        except Exception:
            continue
        if not pubs or not subs:
            continue
        for item in inspect_topic_qos_compatibility(pubs, subs, topic=topic):
            item["count"] = 1
            item["first_seen"] = now_wall
            item["last_seen"] = now_wall
            all_findings.append(item)
    return all_findings
