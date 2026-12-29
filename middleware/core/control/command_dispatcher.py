"""实时指令多路复用转发、Actor 最新目标合并与 ROS 命令队列排空分发器。"""
from __future__ import annotations

import copy
import logging
import math
import queue
import threading
import time
from typing import Any, Callable

from .motion_grips import MotionGripPublication
from .servo_recording import ServoJRequest
from .handover_hold import _HANDOVER_HOLD_SPEC, _HOLD_ATTR_BY_SOURCE
from ..robot.action_hold import load_profile_action_schema, resolve_action_positions


_DRAG_SIDE_KEYS = frozenset({"left", "right", "both"})
_DRAG_ALLOWED_KEYS = frozenset({"left", "right", "both", "mode"})


def is_drag_disable_payload(parsed: Any) -> bool:
    """Return True iff *parsed* explicitly disables drag teaching without enabling any arm.

    Accepts optional ``mode`` (e.g. ``{"mode": 1, "both": false}``) alongside one or
    more side keys in ``{"left", "right", "both"}``, requiring every present side key
    to be strictly ``False`` and rejecting unknown keys conservatively.
    """
    if not isinstance(parsed, dict) or not parsed:
        return False
    if not set(parsed).issubset(_DRAG_ALLOWED_KEYS):
        return False
    if "mode" in parsed:
        mode = parsed["mode"]
        if isinstance(mode, bool) or not isinstance(mode, (int, str)):
            return False
    side_keys = [k for k in parsed if k in _DRAG_SIDE_KEYS]
    if not side_keys:
        return False
    return all(parsed[k] is False for k in side_keys)


def _copy_actor_message(message: Any) -> Any:
    """浅层复制 JointState 目标消息，避免 deepcopy 遍历开销。"""
    name = getattr(message, "name", None)
    position = getattr(message, "position", None)
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    velocity = getattr(message, "velocity", None)
    effort = getattr(message, "effort", None)
    if (
        header is None
        or stamp is None
        or name is None
        or position is None
        or velocity is None
        or effort is None
    ):
        return copy.deepcopy(message)
    try:
        cloned = type(message)()
        cloned.header.stamp.sec = stamp.sec
        cloned.header.stamp.nanosec = stamp.nanosec
        cloned.header.frame_id = header.frame_id
        cloned.name = list(name)
        cloned.position = list(position)
        cloned.velocity = list(velocity)
        cloned.effort = list(effort)
        return cloned
    except (AttributeError, TypeError, ValueError):
        return copy.deepcopy(message)


class CommandDispatcher:
    """封装控制指令通道路由、发布点采集记账、实时目标合并转发及命令队列排空。"""

    @staticmethod
    def expected_action_joints(bridge: Any) -> tuple[str, ...]:
        """Return fixed whole-body joint schema from ``expected_joints`` or active robot profile."""
        cfg = getattr(bridge, "config", None) or {}
        mux_cfg = cfg.get("command_mux", {})
        raw = mux_cfg.get("expected_joints")
        profile_dir = cfg.get("active_profile_dir") or cfg.get("legacy_control_profile")
        legacy_enabled = bool(getattr(bridge, "_legacy_enabled", False))
        cache_key = (
            tuple(str(name) for name in raw) if raw else None,
            str(profile_dir) if profile_dir else "",
            legacy_enabled,
        )
        if getattr(bridge, "_expected_action_joints_cache_key", None) == cache_key:
            return getattr(bridge, "_expected_action_joints_cache", ())
        arm_set: frozenset[str] = frozenset()
        if raw:
            raw_tuple = tuple(str(name) for name in raw if str(name))
            if len(raw_tuple) != len(raw) or len(set(raw_tuple)) != len(raw_tuple):
                raise ValueError("command_mux.expected_joints must contain unique non-empty names")
            if profile_dir:
                _, prof_arms, _ = load_profile_action_schema(profile_dir)
                arm_set = prof_arms
            if not arm_set:
                boundary_arms = getattr(getattr(bridge, "_boundary", None), "arms", None)
                if boundary_arms:
                    arm_set = frozenset(boundary_arms)
                else:
                    arm_set = frozenset(raw_tuple[:14]) if len(raw_tuple) > 14 else frozenset(raw_tuple)
        elif getattr(bridge, "_public_api", None) is not None and not legacy_enabled:
            raw_tuple = ()
        elif profile_dir:
            schema_joints, prof_arms, arm_layout = load_profile_action_schema(profile_dir)
            if arm_layout == "single_arm":
                raw_tuple = ()
            else:
                raw_tuple = schema_joints
                arm_set = prof_arms or frozenset(raw_tuple)
        else:
            raw_tuple = ()
        bridge._expected_action_joints_cache_key = cache_key
        bridge._expected_action_joints_cache = raw_tuple
        bridge._expected_action_joints_set = frozenset(raw_tuple)
        bridge._expected_arm_joints_set = arm_set
        return raw_tuple

    @staticmethod
    def expected_arm_joints(bridge: Any) -> frozenset[str]:
        """Return the set of primary arm joints for the active expected schema."""
        CommandDispatcher.expected_action_joints(bridge)
        return getattr(bridge, "_expected_arm_joints_set", frozenset())

    @staticmethod
    def observe_joint_state(
        bridge: Any,
        message: Any,
        *,
        now_monotonic: float | None = None,
    ) -> bool:
        """Cache fresh finite joint feedback for release-latched hold validation."""
        try:
            names = tuple(getattr(message, "name", ()))
            positions = getattr(message, "position", ())
            if (
                not names
                or len(names) != len(positions)
                or len(set(names)) != len(names)
                or not all(names)
            ):
                return False
            expected = CommandDispatcher.expected_action_joints(bridge)
            expected_set = frozenset(expected) if expected else None
            values: dict[str, float] = {}
            for name, val in zip(names, positions):
                fval = float(val)
                if math.isfinite(fval):
                    values[name] = fval
                elif math.isinf(fval) or expected_set is None or name in expected_set:
                    return False
            if not values:
                return False
        except (AttributeError, TypeError, ValueError):
            return False
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        with bridge._lock:
            bridge._mux_observation_joints = (values, now)
        return True

    @staticmethod
    def normalize_action_joint_state(
        bridge: Any,
        message: Any,
        *,
        expected_joints: tuple[str, ...],
        now_monotonic: float,
        out_latched_holds: dict[str, float] | None = None,
    ) -> tuple[Any | None, dict[str, float] | None, str | None]:
        """Normalize /action/joint_states to fixed full-schema order with release-latched hold."""
        if getattr(bridge, "_mux_schema_epoch", None) != bridge._output_epoch:
            bridge._mux_schema_epoch = bridge._output_epoch
            bridge._mux_schema_last_targets = {}
            bridge._release_latched_holds = {}
        expected_set = getattr(bridge, "_expected_action_joints_set", None)
        if expected_set is None or len(expected_set) != len(expected_joints):
            expected_set = frozenset(expected_joints)
            bridge._expected_action_joints_set = expected_set
        model_only = (
            getattr(getattr(bridge, "_boundary", None), "model_only_joints", frozenset())
            or frozenset()
        )

        try:
            names = tuple(getattr(message, "name", ()))
            positions = getattr(message, "position", ())
            if (
                not names
                or len(names) != len(positions)
                or len(set(names)) != len(names)
                or not all(names)
            ):
                return None, None, "invalid_target"
            allow_nan_placeholders = expected_set.issubset(names)
            incoming: dict[str, float] = {}
            for name, raw_val in zip(names, positions):
                fval = float(raw_val)
                if name not in expected_set:
                    if allow_nan_placeholders and name in model_only and math.isnan(fval):
                        continue
                    return None, None, "unexpected_joint_schema"
                if math.isfinite(fval):
                    incoming[name] = fval
                elif allow_nan_placeholders and math.isnan(fval):
                    # LegacyTopicControl.prepare() pads uncommanded slots with NaN when active.
                    continue
                else:
                    return None, None, "invalid_target"
            if not incoming:
                return None, None, "invalid_target"
        except (AttributeError, TypeError, ValueError):
            return None, None, "invalid_target"

        if names == expected_joints and len(incoming) == len(expected_joints):
            if out_latched_holds is not None:
                out_latched_holds.clear()
            return message, {}, None
        obs_map: dict[str, float] = {}
        obs_entry = getattr(bridge, "_mux_observation_joints", None)
        if isinstance(obs_entry, tuple) and len(obs_entry) == 2:
            raw_obs, obs_time = obs_entry
            ready_timeout = float(getattr(bridge, "_ready_timeout", 0.5))
            if isinstance(raw_obs, dict) and 0.0 <= now_monotonic - float(obs_time) <= ready_timeout:
                obs_map = raw_obs

        # Uncommanded axes latch measured feedback once per release and commit
        # only after send() succeeds, preventing both stale target overshoot and creep.
        res = resolve_action_positions(
            expected_joints,
            incoming,
            obs_map,
            getattr(bridge, "_release_latched_holds", None),
        )
        if res is None:
            return None, None, "incomplete_joint_schema"
        ordered, next_holds = res
        if out_latched_holds is not None:
            out_latched_holds.clear()
            out_latched_holds.update(next_holds)

        normalized = _copy_actor_message(message)
        normalized.name = list(expected_joints)
        normalized.position = ordered
        if hasattr(normalized, "velocity"):
            normalized.velocity = []
        if hasattr(normalized, "effort"):
            normalized.effort = []
        return normalized, {}, None

    @staticmethod
    def record_action_publish_gap_locked(
        bridge: Any,
        publication_monotonic: float,
    ) -> float | None:
        """统计同 epoch 下 /action/joint_states 发布间隔 >50 ms 次数并限频告警。"""
        if getattr(bridge, "_action_gap_epoch", None) != bridge._output_epoch:
            bridge._action_gap_epoch = bridge._output_epoch
            bridge._action_last_publish_monotonic = publication_monotonic
            return None
        prev = getattr(bridge, "_action_last_publish_monotonic", 0.0)
        bridge._action_last_publish_monotonic = publication_monotonic
        if not prev or publication_monotonic < prev:
            return None
        gap_ms = (publication_monotonic - prev) * 1000.0
        if gap_ms > 50.0:
            over_total = int(getattr(bridge, "_action_gap_over_50ms_total", 0)) + 1
            bridge._action_gap_over_50ms_total = over_total
            max_ms = max(float(getattr(bridge, "_action_gap_max_ms", 0.0)), gap_ms)
            bridge._action_gap_max_ms = max_ms
            actor_counts = getattr(bridge, "_actor_counts", None)
            if actor_counts is not None:
                actor_counts["action_gap_over_50ms"] += 1
            last_warn = float(getattr(bridge, "_action_gap_last_warn_monotonic", 0.0))
            if not last_warn or publication_monotonic - last_warn >= 2.0:
                bridge._action_gap_last_warn_monotonic = publication_monotonic
                topic = getattr(bridge, "_mux_output_topic", "/action/joint_states")
                logging.getLogger(__name__).warning(
                    "[action-gap] topic=%s gap_ms=%.1f over_50ms_total=%d max_gap_ms=%.1f",
                    topic,
                    gap_ms,
                    over_total,
                    max_ms,
                )
        return gap_ms

    @staticmethod
    def complete_publication_capture(
        capture: Any,
        ticket: Any,
        published: Any,
        wire_cdr: bytes | None,
        publication_ns: int | None,
        publication_monotonic: float | None,
    ) -> None:
        if ticket is None or capture is None:
            return
        if publication_ns is not None and wire_cdr is not None:
            capture.complete(
                ticket,
                serialized_cdr=wire_cdr,
                publication_ns=publication_ns,
                publication_monotonic=publication_monotonic,
            )
        else:
            capture.complete(
                ticket,
                published,
                publication_ns=publication_ns,
                publication_monotonic=publication_monotonic,
            )

    @staticmethod
    def record_forwarded_metrics_locked(
        bridge: Any, message: Any, publication_monotonic: float
    ) -> None:
        channel = bridge._command_channel(getattr(message, "name", ()))
        bridge._mux_forwarded += 1
        bridge._mux_forwarded_times.append(publication_monotonic)
        bridge._mux_channel_forwarded[channel] += 1
        bridge._mux_channel_forwarded_times[channel].append(publication_monotonic)

    @staticmethod
    def count_live_input_locked(
        bridge: Any, source: str, channel: str, now: float
    ) -> None:
        bridge._mux_received[source] += 1
        bridge._mux_last_received[source] = now
        bridge._mux_received_times[source].append(now)
        bridge._mux_channel_received[channel] += 1
        bridge._mux_channel_received_times[channel].append(now)

    @staticmethod
    def live_target_allowed_locked(
        bridge: Any, source: str, channel: str, token: Any, stamp: float
    ) -> bool:
        owner = bridge.ownership
        if bridge._legacy_enabled and channel == "right_hand" and owner.state == "AUTO":
            if stamp <= owner.right_gripper_cutoff_ns * 1e-9:
                return False
            if owner.right_gripper_source != "motion":
                return (
                    bridge._command_source == "motion"
                    and source == "vr"
                    and token is not None
                    and token == owner.right_gripper_token
                    and owner.dagger_enabled
                    and owner._input_fresh()
                )
        return bridge._command_source == source and (
            not owner.active or owner.allows(token)
        )

    @staticmethod
    def command_channel(bridge: Any, names: Any) -> str:
        if bridge._command_channel_boundary is not bridge._boundary:
            bridge._command_channel_boundary = bridge._boundary
            bridge._command_channel_cache.clear()
        try:
            key = names if isinstance(names, tuple) else tuple(names or ())
            cached = bridge._command_channel_cache.get(key)
            if cached is not None:
                return cached
            boundary = bridge._boundary
            arms = getattr(boundary, "arms", ())
            hands = getattr(boundary, "hands", {})
            if not isinstance(arms, (tuple, list, set, frozenset)):
                arms = ()
            if not isinstance(hands, dict):
                hands = {}
            if any(name in arms for name in key):
                channel = "arms"
                server = getattr(boundary, "servo_j", None)
                if server is not None:
                    for arm in ("left_arm", "right_arm"):
                        if all(name in server.members.get(arm, ()) for name in key):
                            channel = arm
                            break
            else:
                sides = [
                    side
                    for side, joints in hands.items()
                    if any(name in joints for name in key)
                ]
                channel = sides[0] + "_hand" if len(sides) == 1 else "other"
            if len(bridge._command_channel_cache) < 64:
                bridge._command_channel_cache[key] = channel
            return channel
        except (TypeError, ValueError):
            return "other"

    @staticmethod
    def live_command_route(bridge: Any, source: str, names: Any, publish: Callable | None):
        if isinstance(publish, MotionGripPublication):
            return publish.group, (source, publish.group)
        hand_side = getattr(publish, "hand_side", None)
        if isinstance(hand_side, str) and hand_side:
            channel = hand_side + "_hand"
            return channel, (source, channel)
        if bridge._public_api is not None and not bridge._legacy_enabled and source == "vr" and not bridge.ownership.active:
            # Ordinary Motion VR publishes independent arms and auxiliary targets.
            channel = "arms" if any(name in bridge._public_arm_names for name in names) else "other"
            return channel, (source, channel)
        if not bridge._legacy_enabled and CommandDispatcher.expected_action_joints(bridge):
            # Keep independent arm/body subsets from blocking each other's timestamps.
            arm_set = CommandDispatcher.expected_arm_joints(bridge)
            channel = (
                "arms"
                if (any(n in arm_set for n in names) if arm_set else len(names) >= 6)
                else "other"
            )
            return channel, (source, channel)
        channel = bridge._command_channel(names)
        return channel, (source, tuple(names)) if bridge._legacy_enabled else source

    @staticmethod
    def queue_actor_target(
        bridge: Any,
        source: str,
        message: Any,
        publish: Callable,
        token: Any,
        *,
        transfer: bool = False,
    ) -> bool:
        if source not in bridge._mux_received:
            return False
        now = time.monotonic()
        channel, stream = bridge._live_command_route(source, getattr(message, "name", ()), publish)
        with bridge._lock:
            bridge._count_live_input_locked(source, channel, now)
        try:
            target = message if transfer else _copy_actor_message(message)
            names = tuple(target.name)
            stamp = target.header.stamp.sec + target.header.stamp.nanosec * 1e-9
            valid = (
                bool(names)
                and len(names) == len(target.position)
                and len(set(names)) == len(names)
                and all(names)
                and all(math.isfinite(float(v)) for v in target.position)
                and math.isfinite(stamp)
                and stamp > 0
                and -0.05 <= bridge._ros_now() - stamp <= 0.3
            )
        except (AttributeError, TypeError, ValueError):
            return False
        key = source, channel
        with bridge._lock:
            bridge._actor_counts["offered"] += 1
            revision = (
                bridge.ownership.right_gripper_revision
                if channel == "right_hand"
                else None
            )
            pending = bridge._actor_targets.get(key)
            if pending is not None and pending[5] != revision:
                pending = None
            if (
                not valid
                or bridge._stop.is_set()
                or not bridge._ready_locked(time.monotonic())
                or not bridge._command_output_enabled
                or bridge._actor_output_blocked()
                or bridge._replay_active
                or stamp <= max(bridge._source_cutoff, bridge._source_stamps.get(stream, 0))
                or (pending is not None and stamp <= pending[0])
                or not bridge._live_target_allowed_locked(source, channel, token, stamp)
            ):
                bridge._actor_counts["discarded"] += 1
                return False
            if pending is not None:
                bridge._actor_counts["coalesced"] += 1
            bridge._actor_targets[key] = (
                stamp,
                bridge._output_epoch,
                target,
                publish,
                token,
                revision,
            )
            bridge._actor_callback_count += 1
            return True

    @staticmethod
    def drain_actor_targets(bridge: Any) -> None:
        if not bridge._control_actor_mode:
            return
        with bridge._lock:
            if not bridge._actor_targets or bridge._stop.is_set():
                return
            ready = []
            for source in ("vr", "exoskeleton", "motion"):
                for channel in bridge._command_channels:
                    pending = bridge._actor_targets.pop((source, channel), None)
                    if pending is not None and pending[1] == bridge._output_epoch:
                        ready.append((source, pending))
        for source, pending in ready:
            with bridge._lock:
                if pending[1] != bridge._output_epoch or bridge._stop.is_set():
                    continue
            _, _, target, publish, token, revision = pending
            bridge._actor_dispatching = True
            bridge._actor_dispatch_epoch = pending[1]
            bridge._actor_dispatch_gripper_revision = revision
            try:
                bridge.forward_live_command(source, target, publish, token)
            finally:
                bridge._actor_dispatching = False
                bridge._actor_dispatch_epoch = None
                bridge._actor_dispatch_gripper_revision = None

    @staticmethod
    def forward_live_command(
        bridge: Any,
        source: str,
        message: Any,
        publish: Callable,
        token: Any = None,
        *,
        transfer: bool = False,
    ) -> bool:
        if bridge._control_actor_mode and not (
            bridge._actor_dispatching
            and bridge._actor_thread_ident == threading.get_ident()
        ):
            return bridge._queue_actor_target(
                source, message, publish, token, transfer=transfer
            )
        bridge._command_timing_sequence += 1
        if bridge._command_timing_sequence % 8 != 1:
            return bridge._forward_live_command(source, message, publish, token)
        started = time.monotonic_ns(), time.thread_time_ns()
        timing = {"_previous": started}
        boundary = bridge._boundary
        channel = (
            "arms"
            if boundary is not None
            and set(getattr(message, "name", ())).intersection(
                getattr(boundary, "arms", ())
            )
            else "hands"
        )
        try:
            return bridge._forward_live_command(
                source, message, publish, token, timing=timing
            )
        finally:
            finished = time.monotonic_ns(), time.thread_time_ns()
            timing.pop("_previous", None)
            timing["total"] = dict(
                wall_ms=(finished[0] - started[0]) / 1e6,
                cpu_ms=(finished[1] - started[1]) / 1e6,
            )
            now_ns = time.time_ns()
            with bridge._callback_timing_lock:
                for stage, elapsed in timing.items():
                    for key in (source + ":" + stage, source + ":" + channel + ":" + stage):
                        value = bridge._command_stage_timings.setdefault(
                            key, dict(samples=0, max_ms=0.0, max_cpu_ms=0.0)
                        )
                        value.update(
                            samples=value["samples"] + 1,
                            last_ms=elapsed["wall_ms"],
                            last_cpu_ms=elapsed["cpu_ms"],
                            last_stamp_ns=now_ns,
                            max_ms=max(value["max_ms"], elapsed["wall_ms"]),
                            max_cpu_ms=max(value["max_cpu_ms"], elapsed["cpu_ms"]),
                        )
                if timing["total"]["wall_ms"] >= 10.0:
                    bridge._slow_command_stages.append(
                        dict(
                            source=source,
                            channel=channel,
                            stamp_ns=now_ns,
                            stages=timing,
                        )
                    )

    @staticmethod
    def forward_live_command_body(
        bridge: Any,
        source: str,
        message: Any,
        publish: Callable,
        token: Any = None,
        *,
        timing: dict[str, Any] | None = None,
    ) -> bool:
        bridge._actor_checkpoint(allow_snapshot=False)
        now = time.monotonic()
        channel, stream = "other", source
        motion_hand = isinstance(publish, MotionGripPublication)
        try:
            names, positions = message.name, message.position
            channel, stream = bridge._live_command_route(source, names, publish)
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            valid = (
                bool(names)
                and len(names) == len(positions)
                and len(set(names)) == len(names)
                and all(names)
                and all(math.isfinite(float(v)) for v in positions)
                and math.isfinite(stamp)
                and stamp > 0
                and -0.05 <= bridge._ros_now() - stamp <= 0.3
            )
            if valid and bridge._public_api is not None and not motion_hand:
                bridge._public_api.convert(
                    message.name,
                    message.position,
                    message.velocity,
                    message.effort,
                    to_model=True,
                )
        except (AttributeError, TypeError, ValueError):
            valid, stamp = False, 0.0
        initial_attempt = bridge._command_instant(timing)
        with bridge._lock:
            initial_acquired = bridge._command_instant(timing)
            if not bridge._control_actor_mode:
                bridge._count_live_input_locked(source, channel, now)
            ready = bridge._ready_locked(now)
            revision = (
                bridge.ownership.right_gripper_revision
                if channel == "right_hand"
                else None
            )
            receipt_epoch_changed = bridge._control_actor_mode and (
                bridge._actor_dispatch_epoch != bridge._output_epoch
                or bridge._actor_dispatch_gripper_revision != revision
            )
            if (
                not valid
                or receipt_epoch_changed
                or stamp <= max(bridge._source_cutoff, bridge._source_stamps.get(stream, 0))
                or not ready
                or not bridge._command_output_enabled
                or bridge._actor_output_blocked()
                or bridge._replay_active
                or not bridge._live_target_allowed_locked(source, channel, token, stamp)
            ):
                bridge._mux_rejected += 1
                reason = (
                    "invalid_target"
                    if not valid
                    else "receipt_epoch_changed"
                    if receipt_epoch_changed
                    else "stale_or_reordered"
                    if stamp <= max(bridge._source_cutoff, bridge._source_stamps.get(stream, 0))
                    else "hardware_not_ready"
                    if not ready
                    else "output_closed"
                    if not bridge._command_output_enabled
                    else "replay_active"
                    if bridge._replay_active
                    else "source_mismatch"
                    if bridge._command_source != source
                    else "ownership_denied"
                )
                bridge._mux_rejection_reasons[source + ":" + reason] += 1
                return False
            epoch = bridge._output_epoch
        bridge._command_interval(
            timing, "initial_lock_wait", initial_attempt, initial_acquired
        )
        bridge._command_checkpoint(timing, "initial_gate")
        if motion_hand:
            grip_intent, prepared = publish.intent, publish.target
        else:
            grip_intent = bridge._grip_targets.intent(channel, message) if bridge._grip_targets is not None else None
            hand_side = getattr(publish, "hand_side", None)
            if (
                hand_side in ("left", "right")
                and bridge._boundary
                and getattr(bridge._boundary, "gripper_mode", False)
            ):
                prepared = bridge._boundary.prepare(message, hand_side=hand_side)
            else:
                prepared = bridge._boundary.prepare(message) if bridge._boundary else message
        bridge._command_checkpoint(timing, "prepare")
        raw_send = publish.send if isinstance(publish, ServoJRequest) else publish
        send = raw_send
        wire_cdr = None
        prepare_publication = getattr(bridge._boundary, "prepare_publication", None)
        if bridge._legacy_enabled and prepared is not None and callable(prepare_publication):
            try:
                send, wire_cdr = prepare_publication(prepared[0], raw_send)
            except Exception as exc:
                bridge._boundary.reject("command serialization failed: " + str(exc))
                prepared = None
        bridge._command_checkpoint(timing, "prepare_publication")
        bridge._actor_checkpoint(allow_snapshot=False)
        capture = getattr(bridge, "_publication_capture", None)
        arm_target = (
            bridge._legacy_enabled
            and bridge._boundary
            and prepared is not None
            and set(prepared[0].name).intersection(bridge._boundary.arms)
        )
        ticket = capture.reserve() if capture is not None and arm_target else None
        bridge._command_checkpoint(timing, "capture_reserve")
        published, publication_ns, publication_monotonic = None, None, None
        evidence = None
        send_attempt = bridge._command_instant(timing)
        send_acquired = commit_done = publish_done = None
        try:
            with bridge._lock:
                send_acquired = bridge._command_instant(timing)
                if (
                    prepared is None
                    or epoch != bridge._output_epoch
                    or not bridge._command_output_enabled
                    or bridge._actor_output_blocked()
                    or (
                        bridge._control_actor_mode
                        and (
                            bridge._stop.is_set()
                            or bridge._actor_targets.get((source, channel), (0,))[0] > stamp
                        )
                    )
                    or (
                        revision is not None
                        and revision != bridge.ownership.right_gripper_revision
                    )
                    or not bridge._ready_locked(time.monotonic())
                    or bridge._replay_active
                    or stamp <= bridge._source_stamps.get(stream, 0)
                    or not bridge._live_target_allowed_locked(source, channel, token, stamp)
                ):
                    bridge._mux_rejected += 1
                    bridge._mux_rejection_reasons[
                        source
                        + (
                            ":boundary_rejected"
                            if prepared is None
                            else ":authority_changed_during_prepare"
                        )
                    ] += 1
                    return False
                hold_attr = _HOLD_ATTR_BY_SOURCE.get(source)
                hold = getattr(bridge, hold_attr) if hold_attr is not None else None
                closes_hold = (
                    hold is not None
                    and hold.token == token
                    and arm_target
                    and source == _HANDOVER_HOLD_SPEC[hold.mode]["source"]
                )
                if (
                    closes_hold
                    and _HANDOVER_HOLD_SPEC[hold.mode]["fault_on_deadline"]
                    and bridge.ownership.clock() >= hold.deadline_ns
                ):
                    bridge.ownership.fault(_HANDOVER_HOLD_SPEC[hold.mode]["deadline_reason"])
                    return False
                is_whole_body_action = (
                    not motion_hand
                    and not getattr(publish, "hand_side", None)
                    and not str(channel).endswith("_hand")
                )
                expected_joints = (
                    CommandDispatcher.expected_action_joints(bridge)
                    if is_whole_body_action
                    else ()
                )
                candidate_message = (
                    prepared[0] if (bridge._legacy_enabled and bridge._boundary) else message
                )
                normalized_message = candidate_message
                resolved_targets = None
                pending_latched_holds: dict[str, float] = {}
                has_driver_groups = bool(
                    bridge._legacy_enabled
                    and bridge._boundary
                    and getattr(bridge._boundary, "driver_arm_groups", None)
                )
                if expected_joints:
                    # Arm-only frames release auxiliary/waist control. An older
                    # auxiliary frame can be waiting in the actor's other slot.
                    arm_set = CommandDispatcher.expected_arm_joints(bridge)
                    aux_joints = frozenset(expected_joints) - arm_set
                    if aux_joints:
                        try:
                            has_finite_aux = any(
                                n in aux_joints and math.isfinite(float(q))
                                for n, q in zip(
                                    candidate_message.name, candidate_message.position
                                )
                            )
                        except (AttributeError, TypeError, ValueError):
                            has_finite_aux = False
                        if has_finite_aux and stamp <= max(
                            bridge._source_stamps.get((source, "arms"), 0),
                            bridge._source_stamps.get((source, "other"), 0),
                        ):
                            bridge._mux_rejected += 1
                            bridge._mux_rejection_reasons[source + ":stale_or_reordered"] += 1
                            return False
                if expected_joints and not has_driver_groups:
                    normalized_message, resolved_targets, schema_error = (
                        CommandDispatcher.normalize_action_joint_state(
                            bridge,
                            candidate_message,
                            expected_joints=expected_joints,
                            now_monotonic=time.monotonic(),
                            out_latched_holds=pending_latched_holds,
                        )
                    )
                    if schema_error is not None:
                        bridge._mux_rejected += 1
                        bridge._mux_rejection_reasons[source + ":" + schema_error] += 1
                        return False
                if motion_hand:
                    committed = bridge._boundary.feedback_fresh() and (
                        token is None or bridge.ownership.active and bridge.ownership.allows(token)
                    )
                else:
                    committed = not bridge._boundary or (
                        bridge._boundary.commit(prepared, intervention=True)
                        if bridge.ownership.active
                        else bridge._boundary.commit(prepared)
                    )
                if not committed:
                    bridge._mux_rejected += 1
                    bridge._mux_rejection_reasons[source + ":commit_rejected"] += 1
                    return False
                if expected_joints and has_driver_groups:
                    normalized_message, resolved_targets, schema_error = (
                        CommandDispatcher.normalize_action_joint_state(
                            bridge,
                            candidate_message,
                            expected_joints=expected_joints,
                            now_monotonic=time.monotonic(),
                            out_latched_holds=pending_latched_holds,
                        )
                    )
                    if schema_error is not None:
                        bridge._mux_rejected += 1
                        bridge._mux_rejection_reasons[source + ":" + schema_error] += 1
                        return False
                if bridge._motion_grips is not None and not motion_hand:
                    bridge._motion_grips.note_model_command(prepared[0])
                bridge._source_stamps[stream] = stamp
                if bridge._legacy_enabled and bridge._boundary:
                    message = prepared[0]
                if normalized_message is not candidate_message and normalized_message is not None:
                    message = normalized_message
                    wire_cdr = None
                    if bridge._legacy_enabled and callable(prepare_publication):
                        try:
                            send, wire_cdr = prepare_publication(message, raw_send)
                        except Exception as exc:
                            bridge._boundary.reject("command serialization failed: " + str(exc))
                            bridge._mux_rejected += 1
                            bridge._mux_rejection_reasons[source + ":serialization_failed"] += 1
                            return False
                    else:
                        send = raw_send
                commit_done = bridge._command_instant(timing)
                send(message)
                if resolved_targets:
                    bridge._mux_schema_last_targets.update(resolved_targets)
                if expected_joints:
                    bridge._release_latched_holds = dict(pending_latched_holds)
                if grip_intent is not None:
                    bridge._grip_targets.sent(grip_intent)
                if closes_hold:
                    setattr(bridge, hold_attr, None)
                    if hold.sent:
                        spec = _HANDOVER_HOLD_SPEC[hold.mode]
                        bridge.ownership._event(
                            spec["close_event"], end_reason=spec["close_reason"]
                        )
                publish_done = bridge._command_instant(timing)
                published, publication_ns = message, time.time_ns()
                publication_monotonic = time.monotonic()
                if is_whole_body_action:
                    CommandDispatcher.record_action_publish_gap_locked(
                        bridge, publication_monotonic
                    )
                if (
                    bridge.ownership.active
                    and token != bridge.ownership.right_gripper_token
                ):
                    evidence = bridge.ownership.sent(
                        token,
                        prepared if motion_hand else message,
                        int(bridge._ros_now() * 1e9),
                        arm_command=not motion_hand and (not bridge._legacy_enabled or arm_target),
                    )
                    if motion_hand and evidence is not None:
                        evidence["command_topic"] = bridge._public_api.teleop["grippers"][channel.removesuffix("_hand")]["finger_topic"]
                    if evidence is not None:
                        evidence["command_stamp_ns"] = (
                            message.header.stamp.sec * 1_000_000_000
                            + message.header.stamp.nanosec
                        )
                        if not bridge._control_actor_mode:
                            bridge._action_sink(evidence)
                bridge._mux_forwarded += 1
                bridge._mux_forwarded_times.append(time.monotonic())
                bridge._mux_channel_forwarded[channel] += 1
                bridge._mux_channel_forwarded_times[channel].append(
                    publication_monotonic
                )
                return True
        finally:
            released = bridge._command_instant(timing)
            bridge._command_interval(timing, "send_lock_wait", send_attempt, send_acquired)
            bridge._command_interval(timing, "commit_validate", send_acquired, commit_done)
            bridge._command_interval(timing, "dds_publish", commit_done, publish_done)
            bridge._command_interval(timing, "send_accounting", publish_done, released)
            bridge._command_checkpoint(timing, "commit_publish")
            if published is not None:
                bridge._report_commanded(published)
                # The gate has actually sent this packet. Rejected, replaced or
                # stale queue entries never originate training command events.
                try:
                    reporter = getattr(bridge._boundary, 'servo_j', None)
                    if bridge._legacy_enabled and reporter is not None:
                        reporter.record_selected(source, publish, published, channel, grip_intent)
                    elif motion_hand:
                        bridge._motion_grips.record_selected(publish)
                except Exception:
                    logging.getLogger(__name__).exception("Failed to report an accepted ServoJ command")
            bridge._complete_publication_capture(
                capture, ticket, published, wire_cdr, publication_ns, publication_monotonic
            )
            bridge._command_checkpoint(timing, "capture_complete")
            if bridge._control_actor_mode and evidence is not None:
                bridge._action_sink(evidence)

    @staticmethod
    def actor_negative_command(bridge: Any, command: str, args: Any) -> bool:
        if (
            command == "stop"
            or (command == "command_output" and not args[0])
            or (command == "_actor_permit" and (not args[3] or args[1] == "revoke"))
        ):
            return True
        if command == "jog_publish":
            topic, kind, data = args
            if topic in {"/control/arms/clear_errors", "/control/motion/reset"}:
                return True
            if (
                topic == "/action/base/command"
                and kind == "std_msgs/msg/Float64MultiArray"
                and isinstance(data, dict)
            ):
                raw_vel = data.get("data")
                if isinstance(raw_vel, (list, tuple)) and len(raw_vel) == 3:
                    try:
                        vels = [float(v) for v in raw_vel]
                    except (TypeError, ValueError):
                        return False
                    if all(math.isfinite(v) and abs(v) <= 1e-6 for v in vels):
                        return True
                return False
            if (
                topic == "/control/arms/drag"
                and kind == "std_msgs/msg/String"
                and isinstance(data, dict)
            ):
                try:
                    import json as _json

                    parsed_drag = _json.loads(str(data.get("data") or "{}"))
                    if is_drag_disable_payload(parsed_drag):
                        return True
                except Exception:
                    return False
            return False
        if command != "publish":
            return False
        topic, kind, data = args
        if not isinstance(data, dict):
            return False
        if topic in {"/control/arms/clear_errors", "/control/motion/reset"}:
            return True
        if topic == "/action/base/command" and kind == "std_msgs/msg/Float64MultiArray":
            raw_vel = data.get("data")
            if isinstance(raw_vel, (list, tuple)) and len(raw_vel) == 3:
                try:
                    vels = [float(v) for v in raw_vel]
                except (TypeError, ValueError):
                    return False
                if all(math.isfinite(v) and abs(v) <= 1e-6 for v in vels):
                    return True
            return False
        if topic == "/control/arms/drag" and kind == "std_msgs/msg/String":
            try:
                import json as _json

                parsed_drag = _json.loads(str(data.get("data") or "{}"))
                if is_drag_disable_payload(parsed_drag):
                    return True
            except Exception:
                return False
        stop_topic = bridge.config.get("stop_topic", "/control/emergency_stop")
        return kind == "std_msgs/msg/Bool" and (
            (
                (topic == stop_topic or topic == "/control/emergency_stop" or str(topic).endswith("/emergency_stop"))
                and data.get("data") is True
            )
            or (
                topic
                in {
                    "/control/teleop/enabled",
                    bridge.config.get("command_mux", {}).get(
                        "hardware_enable_topic", "/control/hardware/enabled"
                    ),
                }
                and data.get("data") is False
            )
        )

    @staticmethod
    def actor_queue_item_allowed(bridge: Any, item: tuple[Any, ...]) -> bool:
        if not bridge._control_actor_mode:
            return True
        if bridge._stop.is_set() and item[0] != "stop":
            return False
        if bridge._actor_output_blocked() and not bridge._actor_negative_command(
            *item[:2]
        ):
            return False
        if len(item) != 3:
            return False
        allowed = getattr(bridge, "_actor_command_allowed", None)
        return (
            allowed(item[2], item[0], item[1])
            if callable(allowed)
            else item[2] == bridge._output_epoch
        )

    @staticmethod
    def drain_commands(
        bridge: Any,
        node: Any,
        publishers: dict[tuple[str, str], Any],
        get_message: Callable[[str], Any],
        set_message_fields: Callable[[Any, dict[str, Any]], None],
        wait: float = 0.0,
    ) -> None:
        if (
            bridge._control_actor_mode
            and bridge._actor_thread_ident != threading.get_ident()
        ):
            raise RuntimeError("control DDS commands must be drained by the actor thread")
        for index in range(16 if bridge._control_actor_mode else 100):
            try:
                if bridge._control_actor_mode and bridge._actor_urgent:
                    item = bridge._actor_urgent.popleft()
                elif index == 0 and wait > 0:
                    item = bridge._commands.get(timeout=wait)
                else:
                    try:
                        item = bridge._commands.get_nowait()
                    except queue.Empty:
                        if not bridge._control_actor_mode or not bridge._actor_replay:
                            raise
                        _, item = bridge._actor_replay.popitem()
                command, args = item[:2]
            except queue.Empty:
                break
            replay_published = False
            replay_error = None
            try:
                if bridge._control_actor_mode and not bridge._actor_queue_item_allowed(item):
                    bridge._actor_counts["discarded_commands"] += 1
                    continue
                if command == "_actor_permit":
                    if bridge._permit_sender is not None:
                        bridge._permit_sender(*args)
                elif command == "manual_home":
                    with bridge._lock:
                        if (
                            args != bridge.ownership.token
                            or bridge.ownership.state != "MANUAL"
                            or not bridge._command_output_enabled
                            or not bridge._ready_locked(time.monotonic())
                        ):
                            continue
                        from std_msgs.msg import Header

                        message = Header(
                            stamp=node.get_clock().now().to_msg(), frame_id=args.key()
                        )
                        bridge._publisher(
                            node,
                            publishers,
                            "/internal/vr/home_request",
                            "std_msgs/msg/Header",
                            Header,
                        ).publish(message)
                elif command == "replay_home":
                    with bridge._lock:
                        epoch, output_resumed = args
                        if epoch != bridge._output_epoch or not bridge._replay_home_allowed_locked(
                            output_resumed=output_resumed
                        ):
                            continue
                        from std_msgs.msg import Bool

                        bridge._publisher(
                            node, publishers, "/teleop/arm/home", "std_msgs/msg/Bool", Bool
                        ).publish(Bool(data=True))
                        bridge._command_output_enabled = True
                elif command == "ownership_recover":
                    with bridge._lock:
                        if (
                            args != getattr(bridge, "_recovery", None)
                            or args[0] != bridge.ownership.token
                            or bridge._actor_output_blocked()
                        ):
                            continue
                        from std_msgs.msg import Bool

                        recover_stop_topic = str(
                            getattr(bridge, "_recovery_stop_topic", "")
                            or getattr(bridge, "_stop_topic", "")
                            or "/control/emergency_stop"
                        )
                        bridge._publisher(
                            node,
                            publishers,
                            recover_stop_topic,
                            "std_msgs/msg/Bool",
                            Bool,
                        ).publish(Bool(data=False))
                        bridge._hardware_enable_sent_epoch = None
                        bridge._publish_hardware_enable_locked(node, publishers, True)
                elif command == "resume_intervention_estop":
                    stop_topic, expected_token = args
                    with bridge._lock:
                        if (
                            not bridge.ownership.active
                            or bridge.ownership.state in {"FAULT", "ESTOP"}
                            or bridge.ownership.token != expected_token
                            or getattr(bridge, "_estop_latched", False)
                            or bridge._actor_output_blocked()
                        ):
                            continue
                        from std_msgs.msg import Bool

                        bridge._publisher(
                            node,
                            publishers,
                            str(stop_topic or "/control/emergency_stop"),
                            "std_msgs/msg/Bool",
                            Bool,
                        ).publish(Bool(data=False))
                        bridge._hardware_enable_sent_epoch = None
                        bridge._publish_hardware_enable_locked(node, publishers, True)
                elif command in {"publish", "jog_publish"}:
                    topic, msg_type_name, data = args
                    if str(topic) == "/control/joint_cmd" or "/msg/" not in str(
                        msg_type_name
                    ):
                        continue
                    if command == "publish":
                        if bridge._is_authoritative_control_topic(topic):
                            continue
                        if bridge.ownership.active and bridge._ownership_control_topic(topic):
                            continue
                        with bridge._lock:
                            if bridge._publish_blocked_by_safety_locked(
                                topic, msg_type_name, data
                            ):
                                continue
                    else:
                        requires_auto = False
                        if str(topic) == "/action/base/command" and isinstance(data, dict):
                            vels = data.get("data") or ()
                            requires_auto = any(abs(float(v)) > 1e-6 for v in vels)
                        elif str(topic) == "/control/arms/drag" and isinstance(data, dict):
                            try:
                                import json as _json

                                parsed_drag = _json.loads(str(data.get("data") or "{}"))
                                requires_auto = not is_drag_disable_payload(parsed_drag)
                            except Exception:
                                requires_auto = True
                        if requires_auto:
                            with bridge._lock:
                                if (
                                    not bridge._command_output_enabled
                                    or not bridge.ownership.active
                                    or bridge.ownership.state != "AUTO"
                                ):
                                    continue
                    message_type = get_message(msg_type_name)
                    publisher = bridge._publisher(
                        node, publishers, topic, msg_type_name, message_type
                    )
                    if (
                        msg_type_name == "std_msgs/msg/String"
                        and isinstance(data, dict)
                        and len(data) == 1
                        and isinstance(data.get("data"), str)
                    ):
                        message = message_type(data=data["data"])
                    else:
                        message = message_type()
                        set_message_fields(message, data)
                    bridge._actor_checkpoint()
                    if not bridge._actor_queue_item_allowed(item):
                        continue
                    publisher.publish(message)
                elif command in {"publish_raw", "replay_raw"}:
                    topic, msg_type_name, raw_bytes = args[:3]
                    if command == "replay_raw" and len(args) == 5:
                        # Only the control worker can enqueue a group-bound packet.
                        # The current registered publisher must still match at dispatch.
                        if (msg_type_name != "sensor_msgs/msg/JointState"
                                or topic != bridge._bound_servo_replay_topic(args[4])):
                            continue
                    elif (str(topic) == "/control/joint_cmd" or "/msg/" not in str(msg_type_name)
                          or not bridge._raw_replay_destination_allowed(topic)):
                        continue
                    if bridge.ownership.active and bridge._ownership_control_topic(topic):
                        continue
                    if command == "replay_raw":
                        with bridge._lock:
                            if not bridge._replay_allowed_locked(args[3]):
                                continue
                    message_type = get_message(msg_type_name)
                    from rclpy.serialization import deserialize_message

                    message = deserialize_message(raw_bytes, message_type)
                    if command == "replay_raw":
                        replay_published = bridge._publish_replay_joint_message(
                            node,
                            publishers,
                            topic,
                            msg_type_name,
                            message_type,
                            message,
                            epoch=args[3],
                            convert_public=True,
                        )
                    else:
                        publisher = bridge._publisher(
                            node, publishers, topic, msg_type_name, message_type
                        )
                        bridge._actor_checkpoint()
                        if bridge._actor_queue_item_allowed(item):
                            publisher.publish(message)
                elif command == "stop":
                    topic, reason = args
                    from std_msgs.msg import Bool

                    publisher = bridge._publisher(
                        node, publishers, topic, "std_msgs/msg/Bool", Bool
                    )
                    publisher.publish(Bool(data=True))
                    if not bridge._control_actor_mode:
                        node.get_logger().warning(f"Emergency stop: {reason}")
                elif command == "control_source":
                    if bridge.ownership.active:
                        continue
                    mux_config = bridge.config.get("command_mux", {})
                    topic = str(
                        mux_config.get("control_source_topic", "/control/source")
                    )
                    from std_msgs.msg import String

                    publisher = bridge._publisher(
                        node, publishers, topic, "std_msgs/msg/String", String
                    )
                    publisher.publish(String(data=str(args)))
                    if not bridge._control_actor_mode:
                        node.get_logger().info(f"Joint command source: {args}")
                elif command == "command_output":
                    if bridge.ownership.active:
                        continue
                    enabled, epoch = args
                    with bridge._lock:
                        if (
                            epoch != bridge._output_epoch
                            or enabled != bridge._command_output_enabled
                        ):
                            continue
                        bridge._publish_hardware_enable_locked(node, publishers, enabled)
                    if not bridge._control_actor_mode:
                        node.get_logger().info(
                            "Joint command output %s"
                            % ("enabled" if enabled else "disabled")
                        )
            except Exception as exc:
                bridge._set_status(error=f"publish failed: {type(exc).__name__}: {exc}")
                replay_error = str(exc)
            finally:
                if command == "replay_raw":
                    with bridge._lock:
                        if bridge._replay_epoch == args[3] and bridge._replay_active:
                            bridge._replay_pending -= 1
                            if not replay_published and not bridge._replay_error:
                                reason = replay_error or "command rejected before publication"
                                bridge._replay_error = f"replay output failed on {args[0]}: {reason}"

        with bridge._lock:
            bridge._ready_locked(time.monotonic())
            if (
                getattr(bridge, "_mux_enabled", True)
                and not getattr(bridge, "_recovery", None)
                and not bridge._command_output_enabled
                and (
                    not bridge.ownership.active
                    or bridge.ownership.state in {"FAULT", "ESTOP"}
                )
            ):
                bridge._publish_hardware_enable_locked(node, publishers, False)

    @staticmethod
    def publish_hardware_enable_locked(
        bridge: Any, node: Any, publishers: dict[tuple[str, str], Any], enabled: bool
    ) -> None:
        if not getattr(bridge, "_mux_enabled", True):
            return
        enabled = bool(enabled)
        if enabled and (
            bridge._actor_output_blocked()
            or (
                getattr(bridge, "_estop_latched", False)
                and not getattr(bridge, "_recovery", None)
            )
        ):
            return
        now = time.monotonic()
        sent_state = (bridge._output_epoch, enabled)
        if bridge._hardware_enable_sent_epoch == sent_state and (
            enabled
            or now - getattr(bridge, "_hardware_enable_last_sent", float("-inf")) < 0.1
        ):
            return
        from std_msgs.msg import Bool

        topic = str(
            bridge.config.get("command_mux", {}).get(
                "hardware_enable_topic", "/control/hardware/enabled"
            )
        )
        publisher = bridge._publisher(node, publishers, topic, "std_msgs/msg/Bool", Bool)
        publisher.publish(Bool(data=enabled))
        bridge._hardware_enable_sent_epoch = sent_state
        bridge._hardware_enable_last_sent = now

    @staticmethod
    def publisher(
        node: Any,
        publishers: dict[tuple[str, str], Any],
        topic: str,
        msg_type_name: str,
        message_type: Any,
    ) -> Any:
        key = (topic, msg_type_name)
        if key not in publishers:
            qos: Any = 10
            if topic in {
                "/status/control/ownership",
                "/events/control/intervention",
                "/internal/control/action_evidence",
            }:
                from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

                qos = QoSProfile(
                    depth=1 if topic == "/status/control/ownership" else 100,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=(
                        DurabilityPolicy.TRANSIENT_LOCAL
                        if topic == "/status/control/ownership"
                        else DurabilityPolicy.VOLATILE
                    ),
                )
            elif topic in {"/vrdata", "/vrhand"}:
                from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

                qos = QoSProfile(
                    depth=32,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.VOLATILE,
                )
            publishers[key] = node.create_publisher(message_type, topic, qos)
        return publishers[key]

