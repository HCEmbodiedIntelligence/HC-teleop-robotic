"""Standard ROS 2 Graph API QoS compatibility inspector (zero private rclpy mutation).

Inspects offered vs requested QoS profiles via `get_publishers_info_by_topic()` and
`get_subscriptions_info_by_topic()` at low frequency (e.g. 0.5-1 Hz). When
`QosEventObserver` is enabled, periodic scanning runs on its dedicated observer node
without touching control owner handles and automatically covers late-created endpoints.
When `HC_QOS_EVENT_OBSERVER=0`, `QosEventObserver.start()` acts as a full kill-switch
(creating no observer node or background thread), while callers can still invoke
`inspect_node_qos_mismatches(node)` or `observer.inspect_graph()` directly on demand.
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


_INTERNAL_TOPICS = frozenset({"/rosout", "/parameter_events"})


def is_graph_qos_mismatch(item: dict[str, Any]) -> bool:
    return (
        str(item.get("event_type") or "") == "GRAPH_INCOMPATIBLE_QOS"
        or str(item.get("endpoint_kind") or "") == "graph_pair"
    )


def qos_mismatch_key(item: dict[str, Any]) -> tuple[str, ...]:
    """Canonical deduplication key for native DDS and Graph API QoS mismatches."""
    topic = str(item.get("topic") or "")
    endpoint_kind = str(item.get("endpoint_kind") or "")
    event_type = str(item.get("event_type") or "")
    if is_graph_qos_mismatch(item):
        return (
            topic,
            endpoint_kind,
            event_type,
            str(item.get("publisher_node") or ""),
            str(item.get("subscriber_node") or ""),
            str(item.get("reason") or ""),
        )
    return (topic, endpoint_kind, event_type)


def discover_node_topics_via_graph(
    query_node: Any,
    node_name: str,
    node_namespace: str = "/",
) -> set[str] | None:
    """Discover a target node's topics via `query_node`'s ROS Graph API without touching the target node."""
    if query_node is None or not node_name:
        return None
    get_pubs = getattr(query_node, "get_publisher_names_and_types_by_node", None)
    get_subs = getattr(query_node, "get_subscriber_names_and_types_by_node", None)
    if not callable(get_pubs) and not callable(get_subs):
        return None
    topics: set[str] = set()
    succeeded = False
    ns = str(node_namespace or "/").strip() or "/"
    for fn in (get_pubs, get_subs):
        if not callable(fn):
            continue
        try:
            entries = fn(node_name, ns) or ()
            succeeded = True
        except Exception:
            continue
        for entry in entries:
            tname = str(entry[0] if isinstance(entry, (tuple, list)) and entry else entry or "").strip()
            if tname and tname not in _INTERNAL_TOPICS:
                topics.add(tname)
    return topics if succeeded else None


def inspect_node_qos_mismatches_with_scanned(
    node: Any,
    topics: list[str] | tuple[str, ...] | set[str] | None = None,
    *,
    query_node: Any | None = None,
) -> tuple[list[dict[str, Any]], set[str]]:
    """Query standard ROS 2 graph API for QoS incompatibilities and return actually-scanned topics.

    When `query_node` is supplied, all graph RPCs execute on `query_node` rather than
    acquiring `node`'s handle. When `topics` is also supplied, `node.publishers` and
    `node.subscriptions` are never touched at all.
    Only topics where BOTH `get_publishers_info_by_topic` and `get_subscriptions_info_by_topic`
    succeeded without raising are included in the returned `scanned_topics` set.
    """
    graph_node = query_node if query_node is not None else node
    if graph_node is None:
        return [], set()
    get_pubs = getattr(graph_node, "get_publishers_info_by_topic", None)
    get_subs = getattr(graph_node, "get_subscriptions_info_by_topic", None)
    if not callable(get_pubs) or not callable(get_subs):
        return [], set()
    if topics is None:
        if node is None:
            return [], set()
        topic_set: set[str] = set()
        for attr in ("publishers", "subscriptions"):
            try:
                endpoints = tuple(getattr(node, attr, ()) or ())
            except Exception:
                endpoints = ()
            for ep in endpoints:
                try:
                    tname = str(getattr(ep, "topic_name", "") or getattr(ep, "topic", "") or "").strip()
                except Exception:
                    continue
                if tname and tname not in _INTERNAL_TOPICS:
                    topic_set.add(tname)
        target_topics = sorted(topic_set)
    else:
        target_topics = sorted(
            {str(t).strip() for t in topics if str(t).strip() and str(t).strip() not in _INTERNAL_TOPICS}
        )

    now_wall = time.time()
    all_findings: list[dict[str, Any]] = []
    scanned_topics: set[str] = set()
    for topic in target_topics:
        try:
            pubs = list(get_pubs(topic) or ())
            subs = list(get_subs(topic) or ())
        except Exception:
            continue
        scanned_topics.add(topic)
        if not pubs or not subs:
            continue
        for item in inspect_topic_qos_compatibility(pubs, subs, topic=topic):
            item["count"] = 1
            item["first_seen"] = now_wall
            item["last_seen"] = now_wall
            all_findings.append(item)
    return all_findings, scanned_topics


def inspect_node_qos_mismatches(
    node: Any,
    topics: list[str] | tuple[str, ...] | set[str] | None = None,
    *,
    query_node: Any | None = None,
) -> list[dict[str, Any]]:
    """Query standard ROS 2 graph API for QoS incompatibilities across topics."""
    findings, _ = inspect_node_qos_mismatches_with_scanned(
        node, topics=topics, query_node=query_node
    )
    return findings
