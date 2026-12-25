"""Recorder-only completion and idle-hold synthesis for X1L /action/joint_states."""

from __future__ import annotations

import heapq
import math
import time
from typing import Any

from .capture_window import header_stamp_ns
from .recording_cdr import position_label, read_joint_state

ACTION_TOPIC = "/action/joint_states"
OBSERVATION_TOPIC = "/observation/joint_states"
JOINT_TYPE = "sensor_msgs/msg/JointState"

X1L_ACTION_ORDER: tuple[str, ...] = (
    *(f"Joint{i}_R" for i in range(1, 8)),
    *(f"Joint{i}_L" for i in range(1, 8)),
    "JGJ_Joint",
    "QGJ_Joint",
    "YGJ_Joint",
    "QG_Joint",
)


def ordinary_x1l_capture(
    metadata: dict[str, Any] | None,
    recording_topics: Any = None,
) -> bool:
    """Return True when recording an ordinary X1L session with obs & action joints."""
    if not isinstance(metadata, dict):
        return False
    profile = metadata.get("profile_id") or metadata.get("robot_name")
    if profile != "x1l" or metadata.get("capture_mode"):
        return False
    if recording_topics is not None:
        topics_set = set(recording_topics)
        if (ACTION_TOPIC, JOINT_TYPE) not in topics_set or (
            OBSERVATION_TOPIC,
            JOINT_TYPE,
        ) not in topics_set:
            return False
    return True


def _event_sort_stamp_ns(event: dict[str, Any]) -> int:
    stamp = header_stamp_ns(event.get("_raw"), JOINT_TYPE)
    if stamp is not None and stamp > 0:
        return stamp
    return int(event.get("stamp_ns") or 0)


class X1lRecordingActionBuffer:
    """Reorder, fill NaN waist axes from observation, and synthesize silent idle holds.

    All outputs are strictly recorder-side; live ROS control channels and HC_X1
    waist timeout behavior remain untouched.
    """

    TOPICS = frozenset((OBSERVATION_TOPIC, ACTION_TOPIC))

    def __init__(
        self,
        *,
        delay_ns: int = 50_000_000,
        gap_fill_ns: int = 25_000_000,
        lookahead_ns: int = 15_000_000,
        max_events: int = 1024,
        max_pending_early: int = 64,
        joint_order: tuple[str, ...] = X1L_ACTION_ORDER,
        synthesize_silent_holds: bool = False,
    ) -> None:
        for name, value in (
            ("delay_ns", delay_ns),
            ("gap_fill_ns", gap_fill_ns),
            ("lookahead_ns", lookahead_ns),
            ("max_events", max_events),
        ):
            if value <= 0:
                raise ValueError(f"{name} must be positive")
        self.delay_ns = int(delay_ns)
        self.gap_fill_ns = int(gap_fill_ns)
        self.lookahead_ns = int(lookahead_ns)
        self.max_events = int(max_events)
        self.max_pending_early = max(0, int(max_pending_early))
        self.joint_order = tuple(joint_order)
        self.synthesize_silent_holds = bool(synthesize_silent_holds)

        self.heap: list[tuple[int, int, int, int, dict[str, Any]]] = []
        self.sequence = 0
        self.latest_obs: dict[str, float] = {}
        self.latest_obs_stamp_ns = 0
        self.last_real_action_sort_ns = 0
        self.last_emitted_action_sort_ns = 0
        self._pending_early_actions: list[tuple[int, int, dict[str, Any]]] = []

        self.real_action_frames = 0
        self.nan_filled_frames = 0
        self.synthesized_hold_frames = 0
        self.unfilled_action_frames = 0
        self.pressure_flushes = 0

    def offer(self, event: dict[str, Any], *, now_ns: int | None = None) -> None:
        """Buffer an observation or action JointState event ordered by stamp."""
        sort_ns = _event_sort_stamp_ns(event)
        raw_recv = event.get("stamp_ns")
        if raw_recv is not None:
            recv_ns = int(raw_recv)
        elif now_ns is not None:
            recv_ns = int(now_ns)
        else:
            recv_ns = time.time_ns()
        topic = event.get("topic")
        rank = 0 if topic == OBSERVATION_TOPIC else 1
        self.sequence += 1
        heapq.heappush(self.heap, (sort_ns, rank, self.sequence, recv_ns, event))

    def _has_upcoming_real_action(self, max_sort_ns: int) -> bool:
        return any(
            rank == 1 and sort_ns <= max_sort_ns
            for sort_ns, rank, _seq, _recv, _ev in self.heap
        )

    def _complete_action_event(
        self, sort_ns: int, recv_ns: int, event: dict[str, Any]
    ) -> dict[str, Any]:
        del recv_ns
        try:
            fields = read_joint_state(event["_raw"])
        except Exception:
            self.last_real_action_sort_ns = max(self.last_real_action_sort_ns, sort_ns)
            self.last_emitted_action_sort_ns = max(
                self.last_emitted_action_sort_ns, sort_ns
            )
            return event

        has_nan = any(math.isnan(float(v)) for v in fields.position)
        if not has_nan:
            self.real_action_frames += 1
            self.last_real_action_sort_ns = max(self.last_real_action_sort_ns, sort_ns)
            self.last_emitted_action_sort_ns = max(
                self.last_emitted_action_sort_ns, sort_ns
            )
            return event

        filled: list[float] = []
        missing = False
        for name, pos in zip(fields.name, fields.position):
            fpos = float(pos)
            if math.isnan(fpos):
                obs_val = self.latest_obs.get(name)
                if obs_val is not None and math.isfinite(obs_val):
                    filled.append(obs_val)
                else:
                    missing = True
                    filled.append(fpos)
            else:
                filled.append(fpos)

        self.last_real_action_sort_ns = max(self.last_real_action_sort_ns, sort_ns)
        self.last_emitted_action_sort_ns = max(
            self.last_emitted_action_sort_ns, sort_ns
        )

        if missing:
            self.unfilled_action_frames += 1
            return event

        filled_raw = position_label(fields.header_prefix, fields.name, filled)
        out = {**event, "_raw": filled_raw, "record_only": True}
        out.pop("_driver_wire_copy", None)
        self.nan_filled_frames += 1
        return out

    def _synthesize_hold_action(
        self, sort_ns: int, recv_ns: int, obs_fields: Any
    ) -> dict[str, Any]:
        positions = [self.latest_obs[name] for name in self.joint_order]
        raw_hold = position_label(obs_fields.header_prefix, self.joint_order, positions)
        stamp_ns = sort_ns if sort_ns > 0 else recv_ns
        self.last_emitted_action_sort_ns = max(self.last_emitted_action_sort_ns, sort_ns)
        self.synthesized_hold_frames += 1
        return {
            "kind": "ros_message",
            "topic": ACTION_TOPIC,
            "msg_type": JOINT_TYPE,
            "_raw": raw_hold,
            "record_only": True,
            "stamp_ns": stamp_ns,
            "_x1l_synthesized_hold": True,
        }

    def _can_fill_pending_event(self, event: dict[str, Any]) -> bool:
        try:
            fields = read_joint_state(event["_raw"])
        except Exception:
            return True
        for name, pos in zip(fields.name, fields.position):
            if math.isnan(float(pos)):
                obs_val = self.latest_obs.get(name)
                if obs_val is None or not math.isfinite(obs_val):
                    return False
        return True

    def ready(self, now_ns: int, *, final: bool = False):
        """Yield completed and synthesized events ready at or before now_ns."""
        while self.heap:
            sort_ns, rank, _seq, recv_ns, event = self.heap[0]
            if (
                not final
                and len(self.heap) <= self.max_events
                and recv_ns > now_ns - self.delay_ns
            ):
                break
            if len(self.heap) > self.max_events:
                self.pressure_flushes += 1
            heapq.heappop(self.heap)

            if event.get("topic") == OBSERVATION_TOPIC:
                obs_fields = None
                try:
                    obs_fields = read_joint_state(event["_raw"])
                except Exception:
                    obs_fields = None
                if obs_fields is not None:
                    for name, pos in zip(obs_fields.name, obs_fields.position):
                        fpos = float(pos)
                        if math.isfinite(fpos):
                            self.latest_obs[name] = fpos
                    self.latest_obs_stamp_ns = max(self.latest_obs_stamp_ns, sort_ns)

                if self._pending_early_actions and obs_fields is not None:
                    full_obs = all(
                        name in self.latest_obs and math.isfinite(self.latest_obs[name])
                        for name in self.joint_order
                    )
                    if full_obs or all(
                        self._can_fill_pending_event(p_ev)
                        for _ps, _pr, p_ev in self._pending_early_actions
                    ):
                        pending = list(self._pending_early_actions)
                        self._pending_early_actions.clear()
                        for p_sort, p_recv, p_ev in pending:
                            yield self._complete_action_event(p_sort, p_recv, p_ev)

                yield event

                if (
                    self.synthesize_silent_holds
                    and obs_fields is not None
                    and all(
                        name in self.latest_obs and math.isfinite(self.latest_obs[name])
                        for name in self.joint_order
                    )
                ):
                    if sort_ns > self.last_emitted_action_sort_ns:
                        real_silent = (
                            self.last_real_action_sort_ns == 0
                            or (sort_ns - self.last_real_action_sort_ns) >= self.gap_fill_ns
                        )
                        if real_silent and not self._has_upcoming_real_action(
                            sort_ns + self.lookahead_ns
                        ):
                            yield self._synthesize_hold_action(
                                sort_ns, recv_ns, obs_fields
                            )
            else:
                try:
                    fields = read_joint_state(event["_raw"])
                except Exception:
                    self.last_real_action_sort_ns = max(
                        self.last_real_action_sort_ns, sort_ns
                    )
                    self.last_emitted_action_sort_ns = max(
                        self.last_emitted_action_sort_ns, sort_ns
                    )
                    yield event
                    continue

                has_nan = any(math.isnan(float(v)) for v in fields.position)
                if (
                    has_nan
                    and not self.latest_obs
                    and not final
                    and len(self._pending_early_actions) < self.max_pending_early
                ):
                    self._pending_early_actions.append((sort_ns, recv_ns, event))
                    continue

                yield self._complete_action_event(sort_ns, recv_ns, event)

        if final and self._pending_early_actions:
            pending = list(self._pending_early_actions)
            self._pending_early_actions.clear()
            for p_sort, p_recv, p_ev in pending:
                yield self._complete_action_event(p_sort, p_recv, p_ev)

    def summary(self) -> dict[str, Any]:
        return {
            "schema_version": "hc-x1l-action-completion/v1",
            "real_action_frames": self.real_action_frames,
            "nan_filled_frames": self.nan_filled_frames,
            "synthesized_hold_frames": self.synthesized_hold_frames,
            "unfilled_action_frames": self.unfilled_action_frames,
            "pressure_flushes": self.pressure_flushes,
            "delay_ns": self.delay_ns,
            "gap_fill_ns": self.gap_fill_ns,
            "lookahead_ns": self.lookahead_ns,
            "synthesize_silent_holds": self.synthesize_silent_holds,
            "joint_order": list(self.joint_order),
        }
