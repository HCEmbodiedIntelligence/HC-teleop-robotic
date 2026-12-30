"""V23 feedback transport selection and feedback-loss diagnostics."""

import os
from contextlib import nullcontext


def feedback_qos_mode(backend: str, cpp_full_body_active: bool) -> str | None:
    if backend != "v23" or not cpp_full_body_active:
        return None
    mode = os.environ.get("HC_V23_JOINT_FEEDBACK_QOS", "").strip().lower() or "reliable"
    if mode not in {"reliable", "best_effort"}:
        raise ValueError("HC_V23_JOINT_FEEDBACK_QOS must be reliable or best_effort")
    return mode


def warn_feedback_pending(node) -> None:
    """Report the transition only after the normal reset has fenced old input."""
    try:
        with getattr(node, "_command_state_lock", None) or nullcontext():
            now = node._monotonic()
            if now - getattr(node, "_last_feedback_pending_warning", float("-inf")) < 2.0:
                return
            node._last_feedback_pending_warning = now
            cutoff_ns = node.source_cutoff_ns
            source_ns = node.joint_state_source_ns
            receive_age = now - node.joint_state_stamp
            missing = [name for name in node._homing_joint_names() if name not in node.joint_state]
        age_ns = cutoff_ns - source_ns
        if not source_ns:
            reason = "no_feedback"
        elif age_ns < -50_000_000:
            reason = "future_source"
        elif age_ns > 250_000_000:
            reason = "stale_source"
        elif receive_age > float(node.control["joint_state_timeout"]):
            reason = "receive_timeout"
        elif missing:
            reason = "missing_joints"
        else:
            reason = "feedback_changed_during_reset"
        node.get_logger().warning(
            f"VR feedback pending reason={reason} source_age_ms={age_ns / 1e6:.3f} "
            f"receive_age_ms={receive_age * 1000:.3f} missing={','.join(missing) or '-'} "
            f"source_ns={source_ns} cutoff_ns={cutoff_ns}"
        )
    except Exception:
        # Diagnostics must never interrupt the feedback-loss or reset path.
        return
