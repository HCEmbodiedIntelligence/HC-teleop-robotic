"""Pure-Python WebSocket control and telemetry bridge for ROS-free jog panel builds."""
from __future__ import annotations

from collections import deque
import json
import threading
import time
from typing import Any, Callable

from tools.jog.safety import PanelInterlock
from .session import JogSession


class WaistJogWsBridge:
    """Drop-in replacement for WaistJogRosBridge using middleware /ws jog_command."""

    is_ws_transport: bool = True

    def __init__(self, session: JogSession) -> None:
        self.session = session
        self.lock = threading.RLock()
        self.guard = PanelInterlock(
            self.session.engine,
            self.session.hand_engine,
            self.session.chassis_engine,
            session.instance_id,
        )
        self.published_frames = 0
        self.published_hand_frames = 0
        self.published_base_frames = 0
        self.feedback_count = 0
        self.hand_feedback_count = 0
        self.feedback_transport = ""
        self.safety_stop_active: bool | None = None
        self.safety_stop_reason: str = ""
        self.ws_connected = False
        self.remote_supports_ws_control = True

        self._out_lock = threading.Lock()
        self._latest_cmds: dict[str, dict[str, Any]] = {}
        self._latest_order: list[str] = []
        self._event_cmds: deque[dict[str, Any]] = deque(maxlen=64)
        self._wakeup_cb: Callable[[], None] | None = None
        self._out_ws_connected: bool = False

    @staticmethod
    def _is_safety_stop_cmd(cmd: dict[str, Any]) -> bool:
        op = str(cmd.get("op") or "")
        if op in {"estop", "base_stop"}:
            return True
        if op == "drag":
            raw = cmd.get("cmd_json") if "cmd_json" in cmd else cmd.get("data")
            try:
                parsed = json.loads(raw) if isinstance(raw, str) else raw
                if (
                    isinstance(parsed, dict)
                    and parsed
                    and set(parsed).issubset({"left", "right", "both", "mode"})
                ):
                    side_vals = [parsed[k] for k in ("left", "right", "both") if k in parsed]
                    return bool(side_vals) and all(v is False for v in side_vals)
            except Exception:
                pass
        return False

    def clear_pending_motion_commands(self) -> None:
        """Purge queued motion/drag-enable targets on WS disconnect so reconnect never replays stale commands."""
        with self._out_lock:
            self._latest_cmds.clear()
            self._latest_order.clear()
            self._event_cmds = deque(
                (cmd for cmd in self._event_cmds if self._is_safety_stop_cmd(cmd)),
                maxlen=64,
            )

    def set_ws_wakeup(self, cb: Callable[[], None] | None) -> None:
        has_pending = False
        with self._out_lock:
            if cb is None:
                self._latest_cmds.clear()
                self._latest_order.clear()
                self._event_cmds = deque(
                    (cmd for cmd in self._event_cmds if self._is_safety_stop_cmd(cmd)),
                    maxlen=64,
                )
            self._wakeup_cb = cb
            has_pending = bool(self._event_cmds or self._latest_cmds)
        if cb is not None and has_pending:
            try:
                cb()
            except Exception:
                pass

    def set_ws_connected(self, connected: bool) -> None:
        flag = bool(connected)
        with self.lock:
            self.ws_connected = flag
            if not flag and hasattr(self.guard, "abort"):
                self.guard.abort()
        with self._out_lock:
            self._out_ws_connected = flag
            if not flag:
                self._latest_cmds.clear()
                self._latest_order.clear()
                self._event_cmds = deque(
                    (cmd for cmd in self._event_cmds if self._is_safety_stop_cmd(cmd)),
                    maxlen=64,
                )

    def set_remote_ws_control_supported(self, supported: bool) -> None:
        with self.lock:
            self.remote_supports_ws_control = bool(supported)

    def dds_control_connected(self) -> bool:
        with self.lock:
            return bool(self.ws_connected and self.remote_supports_ws_control)

    def _enqueue_latest(self, channel: str, cmd: dict[str, Any]) -> None:
        cb: Callable[[], None] | None
        with self._out_lock:
            if not self._out_ws_connected:
                return
            self._latest_cmds[channel] = cmd
            if channel not in self._latest_order:
                self._latest_order.append(channel)
            cb = self._wakeup_cb
        if cb is not None:
            try:
                cb()
            except Exception:
                pass

    def _enqueue_event(self, cmd: dict[str, Any], *, urgent: bool = False) -> None:
        is_stop = self._is_safety_stop_cmd(cmd)
        cb: Callable[[], None] | None
        with self._out_lock:
            if not is_stop and not self._out_ws_connected:
                return
            if urgent:
                self._latest_cmds.clear()
                self._latest_order.clear()
                self._event_cmds.appendleft(cmd)
            else:
                self._event_cmds.append(cmd)
            cb = self._wakeup_cb
        if cb is not None:
            try:
                cb()
            except Exception:
                pass

    def requeue_safety_stop_commands(self, cmds: list[dict[str, Any]]) -> None:
        """Re-enqueue unsent safety-stop commands to the front after a mid-batch send failure."""
        stops = [cmd for cmd in cmds if isinstance(cmd, dict) and self._is_safety_stop_cmd(cmd)]
        if not stops:
            return
        cb: Callable[[], None] | None
        with self._out_lock:
            cap = self._event_cmds.maxlen
            to_push = stops[:cap] if cap is not None else stops
            for cmd in reversed(to_push):
                self._event_cmds.appendleft(cmd)
            cb = self._wakeup_cb
        if cb is not None:
            try:
                cb()
            except Exception:
                pass

    def drain_outbound_commands(self) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        with self._out_lock:
            while self._event_cmds:
                out.append(self._event_cmds.popleft())
            for channel in self._latest_order:
                cmd = self._latest_cmds.pop(channel, None)
                if cmd is not None:
                    out.append(cmd)
            self._latest_order.clear()
        return out

    def ingest_feedback_sample(
        self,
        positions: dict[str, float],
        stamp_ns: int,
        transport: str,
    ) -> None:
        if not positions or stamp_ns <= 0:
            return
        now_mono = time.monotonic()
        now_mono_ns = time.monotonic_ns()
        with self.lock:
            if self.session.engine.update_feedback(positions, now_mono, stamp_ns):
                self.feedback_count += 1
                self.feedback_transport = transport
                self.session.clock_anchor.observe_robot_stamp(stamp_ns, now_mono_ns)

    def ingest_hand_feedback_sample(
        self,
        positions: dict[str, float],
        stamp_ns: int,
    ) -> None:
        if not positions or stamp_ns <= 0:
            return
        now_mono = time.monotonic()
        now_mono_ns = time.monotonic_ns()
        with self.lock:
            if self.session.hand_engine.update_feedback(positions, now_mono, stamp_ns):
                self.hand_feedback_count += 1
                self.session.clock_anchor.observe_robot_stamp(stamp_ns, now_mono_ns)

    def ingest_base_status_raw(self, raw_json: str) -> None:
        now_mono = time.monotonic()
        with self.lock:
            self.session.chassis_engine.update_status_json(raw_json, now_mono)

    def ingest_drag_status_raw(self, raw_json: str) -> None:
        with self.lock:
            self.session.drag_tracker.update_status_json(raw_json, time.monotonic())

    def apply_ownership_dict(self, data: dict[str, Any]) -> None:
        with self.lock:
            if self.guard.ownership(data, time.monotonic()):
                self.session.clock_anchor.observe_robot_stamp(data["published_stamp_ns"])

    def ingest_hardware_ready(self, ready: bool) -> None:
        with self.lock:
            self.guard.hardware(bool(ready), time.monotonic())

    def ingest_safety_state(self, active: bool | None, reason: str = "") -> None:
        with self.lock:
            self.safety_stop_active = active
            if reason or active is False:
                self.safety_stop_reason = str(reason or "")

    def send_tick(self, dt: float) -> None:
        with self.lock:
            now = time.monotonic()
            self.guard.refresh(now)
            cmd = self.session.engine.step(dt, now)
            if cmd is not None:
                self.publish_waist_targets(*cmd)
            for side, hand_cmd in self.session.hand_engine.step(dt, now).items():
                self.publish_hand_targets(side, *hand_cmd)
            base_cmd = self.session.chassis_engine.step()
            if base_cmd is not None:
                self.publish_base_command(*base_cmd)

    def _session_fields(self) -> tuple[str, int | None]:
        gen = self.guard.generation
        if isinstance(gen, tuple) and len(gen) >= 3:
            sid = str(gen[1] or "")
            epoch = int(gen[2]) if isinstance(gen[2], int) else None
            return sid, epoch
        return "", None

    def publish_waist_targets(self, names: list[str], positions_rad: list[float]) -> None:
        with self.lock:
            session_id, epoch = self._session_fields()
        self._enqueue_latest(
            "joints",
            {
                "op": "joints",
                "names": list(names),
                "positions": [float(p) for p in positions_rad],
                "session_id": session_id,
                "epoch": epoch,
            },
        )
        self.published_frames += 1

    def publish_hand_targets(
        self, side: str, names: list[str], positions_rad: list[float]
    ) -> None:
        with self.lock:
            session_id, epoch = self._session_fields()
        self._enqueue_latest(
            f"hand_{side}",
            {
                "op": "hand",
                "side": side,
                "names": list(names),
                "positions": [float(p) for p in positions_rad],
                "session_id": session_id,
                "epoch": epoch,
            },
        )
        self.published_hand_frames += 1

    def publish_base_command(
        self, yaw_rad_s: float, forward_m_s: float, lateral_m_s: float
    ) -> None:
        vels = [float(yaw_rad_s), float(forward_m_s), float(lateral_m_s)]
        self.published_base_frames += 1
        if all(abs(v) <= 1e-6 for v in vels):
            with self._out_lock:
                self._latest_cmds.pop("base", None)
                if "base" in self._latest_order:
                    self._latest_order.remove("base")
            self._enqueue_event({"op": "base_stop"})
            return
        with self.lock:
            session_id, epoch = self._session_fields()
        self._enqueue_latest(
            "base",
            {
                "op": "base",
                "data": vels,
                "session_id": session_id,
                "epoch": epoch,
            },
        )

    def publish_drag_command(self, cmd_json: str) -> None:
        with self.lock:
            session_id, epoch = self._session_fields()
        self._enqueue_event(
            {
                "op": "drag",
                "cmd_json": str(cmd_json),
                "session_id": session_id,
                "epoch": epoch,
            }
        )

    def publish_clear_arm_errors(self, cmd_json: str) -> None:
        self._enqueue_event({"op": "clear_arms", "cmd_json": str(cmd_json)})

    def publish_estop(self) -> None:
        self._enqueue_event({"op": "estop"}, urgent=True)

    def destroy_node(self) -> None:
        self.set_ws_wakeup(None)
        self.set_ws_connected(False)
