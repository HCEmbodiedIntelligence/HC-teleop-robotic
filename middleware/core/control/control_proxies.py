"""隔离控制父进程代理对象：RemoteOwnership、RemotePublicationCapture 与 IsolatedRosBridge。"""
from __future__ import annotations

import copy
import json
import threading
import time
from types import SimpleNamespace
from typing import Any

from .control_worker import ControlWorkerHost, _OWNER_METHODS, _READONLY_ROS_TOPICS
from .ownership_relay import OwnershipRelay, is_ownership_topic

_HOOKS = {"manual_changed", "dagger_changed", "open_segment", "close_segment", "capture_ready"}
_CONTROL_PREFIXES = ("/control/", "/internal/", "/teleop/", "/action/", "/hc_teleop/")


def publish_readonly_observation(telemetry: Any, topic: str, payload: Any) -> Any:
    """仅限父进程执行的只读观测序列化发布，绝不可触及执行器指令。"""
    if topic not in _READONLY_ROS_TOPICS or not isinstance(payload, dict):
        raise ValueError("unsupported read-only control observation")
    return telemetry.publish(
        topic,
        "std_msgs/msg/String",
        {"data": json.dumps(payload, ensure_ascii=False, allow_nan=False)},
    )


class RemoteOwnership:
    def __init__(self, client: Any) -> None:
        object.__setattr__(self, "_client", client)

    def __setattr__(self, name: str, value: Any) -> None:
        if name in _HOOKS:
            self._client.hooks[name] = value
        else:
            raise AttributeError("remote ownership attributes are read-only")

    def snapshot(self, **_kwargs: Any) -> dict[str, Any]:
        return self._client.snapshot().get("ownership", {"state": "OFF"})

    def ros_clock(self) -> int:
        stamp = getattr(self._client._hook_context, "clock_ns", None)
        if stamp is not None:
            return stamp
        cfg = getattr(self._client, "config", None)
        if isinstance(cfg, dict) and not cfg.get("enabled", True):
            return time.time_ns()
        if not self._client._closing and not self._client._failure:
            return self._client.call("clock")
        stamp = self.snapshot().get("published_stamp_ns")
        if not stamp:
            raise RuntimeError("control clock unavailable")
        return stamp

    def _ros_disabled(self) -> bool:
        cfg = getattr(self._client, "config", None)
        return isinstance(cfg, dict) and not cfg.get("enabled", True)

    @property
    def active(self) -> bool:
        if self._client._failure or self._ros_disabled():
            return False
        try:
            return bool(self._client._shared_value("ownership_active"))
        except RuntimeError:
            return False

    def __getattr__(self, name: str) -> Any:
        if name in _OWNER_METHODS:
            def invoke(*args: Any, expected_fence: Any = None, **kwargs: Any) -> Any:
                if self._ros_disabled():
                    return False
                urgent = name in {"disable", "hold", "fault", "input_lost"}
                negative_generation = None
                if name in {"disable", "hold", "fault"}:
                    negative_generation = self._client.revoke_intent()
                if name == "input_lost":
                    return self._client.notify("owner." + name, *args, **kwargs)
                return self._client.call(
                    "owner." + name,
                    *args,
                    expected_fence=expected_fence,
                    urgent=urgent,
                    negative_generation=negative_generation,
                    **kwargs,
                )

            return invoke
        aliases = {
            "instance": "controller_instance_id",
            "session": "session_id",
            "epoch": "epoch",
        }
        value = self.snapshot()
        if name == "token":
            from .control_ownership import ControlToken

            return ControlToken(
                *(
                    value.get(k, 0 if k == "epoch" else "")
                    for k in (
                        "controller_instance_id",
                        "session_id",
                        "epoch",
                        "source",
                        "intervention_id",
                    )
                )
            )
        if name == "required_peers":
            return frozenset(value.get(name, ("solver", "teleop")))
        if name == "recording_enabled":
            return value.get(
                name,
                self._client.config.get("intervention", {}).get(
                    "automatic_recording", True
                ),
            )
        if name == "peers":
            return value.get(name, {})
        if name in value or name in aliases:
            return value.get(aliases.get(name, name), "" if name != "epoch" else 0)
        raise AttributeError(name)


class RemotePublicationCapture:
    def __init__(self, client: Any, selected: Any) -> None:
        self.client, self.selected = client, selected
        self._closed = False
        self._error = ""
        self._admission_fence = None
        self._last_status_at = -1
        self._last = dict(
            generation=0,
            active=False,
            captured=0,
            enqueued=0,
            dropped=0,
            failed=0,
            outside_preroll=0,
            queued=0,
            inflight=0,
            pending_ingress=0,
            error="",
        )

    def status(self) -> dict[str, Any]:
        snapshot = self.client.snapshot()
        current = snapshot.get("publication_capture")
        observed_at = snapshot.get("snapshot_monotonic_ns", 0)
        if current and not self._closed and observed_at > self._last_status_at:
            self._last = current
        result = dict(self._last)
        if self.client._failure:
            result["control_process_failed"] = True
        if self._error or self.client._failure:
            result["error"] = self._error or self.client._failure
        return result

    def _ros_disabled(self) -> bool:
        cfg = getattr(self.client, "config", None)
        return isinstance(cfg, dict) and not cfg.get("enabled", True)

    def begin_generation(self, **kwargs: Any) -> Any:
        if self._closed:
            raise RuntimeError("publication capture is closed")
        if self._ros_disabled():
            gen = int(self._last.get("generation", 0)) + 1
            self._last["generation"] = gen
            self._admission_fence = None
            self._error = ""
            return gen
        generation = self.client.call(
            "capture_begin", selected=bool(self.selected()), **kwargs
        )
        self._admission_fence = None
        self._error = ""
        return generation

    def close_admission(self) -> tuple[int, int]:
        if self._admission_fence is not None:
            return self._admission_fence
        if self._closed or self._ros_disabled():
            self._admission_fence = time.time_ns(), time.monotonic_ns()
            return self._admission_fence
        try:
            self._admission_fence = tuple(
                self.client.call("capture_fence", urgent=True, allow_failed=True)
            )
        except RuntimeError as exc:
            self._error = (
                str(exc) + "; publication fence unavailable, capture incomplete"
            )
            self._admission_fence = time.time_ns(), time.monotonic_ns()
        return self._admission_fence

    def end_generation(self, timeout: float = 10.0) -> None:
        self.close_admission()
        if self._ros_disabled():
            return
        deadline = time.monotonic() + timeout
        while not self._closed:
            try:
                drained = self.client.call("capture_status", allow_failed=True)
                # The RPC can finish before the periodic snapshot catches up.
                # Keep its result until a strictly newer snapshot arrives.
                self._last_status_at = self.client.snapshot().get(
                    "snapshot_monotonic_ns", 0
                )
                self._last = drained
            except RuntimeError as exc:
                self._error = str(exc) + "; published action drain incomplete"
                return
            if not drained["inflight"] and not drained["pending_ingress"]:
                self._error = self._error or drained.get("error") or ""
                return
            if time.monotonic() >= deadline:
                self._error = "published action drain timed out; capture incomplete"
                return
            time.sleep(0.005)

    def close(self) -> None:
        if self._closed:
            return
        self.end_generation()
        if (
            not self._ros_disabled()
            and not self._error
            and not self._last["inflight"]
            and not self._last["pending_ingress"]
        ):
            try:
                self.client.call("capture_close", allow_failed=True)
            except RuntimeError as exc:
                self._error = str(exc) + "; publication capture incomplete"
        self._closed = True


class IsolatedRosBridge:
    """父进程门面：遥测保留在父进程，所有控制权与执行器发布均隔离在子进程内。"""

    isolated_control_process = True
    supports_replay_alignment = True

    def __init__(
        self,
        config: dict[str, Any],
        on_event: Any,
        on_frame: Any = None,
        camera_topic: str = "",
        camera_topics: list[str] | None = None,
        *,
        bridge_factory: Any = None,
    ) -> None:
        from .control_process import CoreProcessClient
        from .ros_bridge import RosBridge

        self.config, self.on_event = config, on_event
        self._legacy_enabled = bool(config.get("legacy_control_profile"))
        telemetry_config = copy.deepcopy(config)
        telemetry_config.pop("legacy_control_profile", None)
        telemetry_config.pop("servo_j_profile", None)
        telemetry_config.pop("robot_api_profile", None)
        telemetry_config.pop("_initial_safety_latched", None)
        telemetry_config["command_mux"] = {
            **telemetry_config.get("command_mux", {}),
            "enabled": False,
        }
        self._telemetry = RosBridge(
            telemetry_config, on_event, on_frame, camera_topic, camera_topics
        )
        self._telemetry._ownership_relay = OwnershipRelay()
        self._action_sink = lambda evidence: None
        hooks = {"action": lambda evidence: self._action_sink(evidence)}
        self._client = CoreProcessClient(
            config,
            on_event=on_event,
            hooks=hooks,
            fallback_stop=self._fallback_stop,
            bridge_factory=bridge_factory,
            ownership_relay=self._telemetry._ownership_relay,
            on_observer_ros=lambda topic, payload: publish_readonly_observation(
                self._telemetry, topic, payload
            ),
        )
        self.ownership = RemoteOwnership(self._client)
        self._boundary = SimpleNamespace(
            status=lambda: self._client.snapshot().get("legacy_control", {})
        )
        self._publication_capture = None
        self._external_estop_hook: Any = None

    def _fallback_stop(self, reason: str) -> None:
        # 仅做负向急停，任何降级路径都绝不重新开启输出。
        self._telemetry.publish(
            self.config.get("stop_topic", "/control/emergency_stop"),
            "std_msgs/msg/Bool",
            {"data": True},
        )
        closing = bool(getattr(self._client, "_closing", False))

        def log_failure() -> None:
            if not closing and not getattr(self._client, "_closing", False):
                hook = getattr(self, "_external_estop_hook", None)
                if callable(hook):
                    try:
                        hook(reason)
                    except Exception:
                        pass
            self.on_event(
                {
                    "kind": "log",
                    "source": "control_process",
                    "payload": {"level": "error", "message": reason},
                },
                ["websocket"],
            )

        threading.Thread(
            target=log_failure, name="control-failure-log", daemon=True
        ).start()

    def create_publication_capture(self, recorder: Any, selected: Any) -> RemotePublicationCapture:
        if self._client.process is not None:
            raise RuntimeError(
                "publication ingress must be configured before control process starts"
            )
        self._client.capture_spec = dict(
            resources=recorder.ipc_resources(), finish=recorder._finish_event
        )
        self._publication_capture = RemotePublicationCapture(self._client, selected)
        return self._publication_capture

    def start(self) -> None:
        if not self.config.get("enabled", True):
            self._telemetry.start()
            return
        self._telemetry.start()
        try:
            self._client.start()
        except Exception:
            self._client.stop()
            self._telemetry.stop()
            raise

    def stop(self) -> None:
        try:
            if self._client.process is not None and self._client.process.is_alive():
                try:
                    self.set_command_output_enabled(False)
                    self.flush_recording_events()
                except (ValueError, RuntimeError):
                    pass
            if self._publication_capture is not None:
                self._publication_capture.close()
        finally:
            self._client.stop()
            self._telemetry.stop()

    def status(self) -> dict[str, Any]:
        result = self._telemetry.status()
        cfg = getattr(self, "config", None)
        if isinstance(cfg, dict) and not cfg.get("enabled", True):
            result["isolated_control_process"] = True
            return result
        core = self._client.snapshot()
        for key in (
            "command_mux",
            "ownership",
            "legacy_control",
            "control_actor",
            "callback_timings",
            "slow_callbacks",
            "command_stage_timings",
            "slow_command_stages",
            "control_contention_samples",
            "control_process",
            "recovery_pending",
            "authorization_fence",
            "snapshot_monotonic_ns",
        ):
            if key in core:
                result[key] = core[key]
        if isinstance(core, dict) and isinstance(core.get("qos_events"), dict):
            core_qos = core["qos_events"]
            local_qos = result.get("qos_events") if isinstance(result.get("qos_events"), dict) else {}
            if not local_qos:
                result["qos_events"] = dict(core_qos)
            else:
                result["qos_events"] = merge_qos_event_snapshots(local_qos, core_qos)
        result["isolated_control_process"] = True
        if core.get("state") != "running":
            result.update(state=core.get("state", "starting"), error=core.get("error"))
        return result

    def get_topic_health(self) -> dict[str, Any]:
        return self._telemetry.get_topic_health()

    @property
    def _diagnostics_status_provider(self) -> Any:
        telemetry = getattr(self, "_telemetry", None)
        return getattr(telemetry, "_diagnostics_status_provider", None) if telemetry is not None else None

    @_diagnostics_status_provider.setter
    def _diagnostics_status_provider(self, value: Any) -> None:
        telemetry = getattr(self, "_telemetry", None)
        if telemetry is not None:
            telemetry._diagnostics_status_provider = value

    def authorization_fence(self) -> tuple[Any, int, int]:
        return self._client.authorization_fence()

    def publish(self, topic: str, msg_type: str, data: dict[str, Any], *, expected_fence: Any = None) -> Any:
        t = str(topic or "").strip()
        if not isinstance(data, dict) or "/msg/" not in str(msg_type):
            return False
        cfg = getattr(self, "config", None)
        mux_cfg = cfg.get("command_mux", {}) if isinstance(cfg, dict) else {}
        stop_topic = str(cfg.get("stop_topic", "/control/emergency_stop")) if isinstance(cfg, dict) else "/control/emergency_stop"
        if is_ownership_topic(t) or t in {
            "/control/joint_cmd",
            str(mux_cfg.get("hardware_enable_topic", "/control/hardware/enabled")),
            "/control/hardware/enabled",
            str(mux_cfg.get("motion_permit_topic", "/control/motion/permit")),
            "/control/motion/permit",
            str(mux_cfg.get("control_source_topic", "/control/source")),
            "/control/source",
        }:
            return False
        if t == stop_topic or t == "/control/emergency_stop" or t.endswith("/emergency_stop"):
            if data.get("data") is True:
                reason = "explicit emergency stop publication"
                if self._ros_disabled():
                    return self._telemetry.emergency_stop(t, reason)
                hook = getattr(self, "_external_estop_hook", None)
                if callable(hook):
                    hook(reason)
                    if t != stop_topic:
                        return self.emergency_stop(t, reason)
                    return not bool(self._client._failure)
                return self.emergency_stop(t, reason)
            return False
        if t.startswith(_CONTROL_PREFIXES) or t == "/io_teleop/joint_cmd":
            if self._ros_disabled():
                return self._telemetry.publish(t, msg_type, data)
            try:
                return self._client.call(
                    "publish", t, msg_type, data, expected_fence=expected_fence
                )
            except (ValueError, RuntimeError):
                return False
        return self._telemetry.publish(t, msg_type, data)

    def publish_raw(self, topic: str, msg_type: str, raw_data: Any, *, expected_fence: Any = None) -> Any:
        if str(topic).startswith(_CONTROL_PREFIXES) or str(topic) == "/io_teleop/joint_cmd":
            if self._ros_disabled():
                return self._telemetry.publish_raw(topic, msg_type, raw_data)
            if expected_fence is not None:
                return self._client.call(
                    "publish_raw", topic, msg_type, raw_data, expected_fence=expected_fence
                )
            return self._client.submit_replay_raw(topic, msg_type, raw_data)
        return self._telemetry.publish_raw(topic, msg_type, raw_data)

    @staticmethod
    def _is_non_motion_jog_payload(payload: Any) -> bool:
        return ControlWorkerHost._is_non_motion_jog_payload(payload)

    def submit_jog_command(self, payload: dict[str, Any], *, expected_fence: Any = None) -> bool:
        if self._ros_disabled():
            return False
        non_motion = self._is_non_motion_jog_payload(payload)
        fence = None if non_motion else (expected_fence or self.authorization_fence())
        try:
            ok = bool(
                self._client.call(
                    "submit_jog_command",
                    payload,
                    expected_fence=fence,
                    urgent=non_motion,
                )
            )
        except (ValueError, RuntimeError):
            ok = False
        if not ok and isinstance(payload, dict):
            op = str(payload.get("op") or "").strip()
            is_base_stop = op == "base_stop" or (op == "base" and non_motion)
            if is_base_stop:
                try:
                    return bool(
                        self._telemetry.publish(
                            "/action/base/command",
                            "std_msgs/msg/Float64MultiArray",
                            {"data": [0.0, 0.0, 0.0]},
                        )
                    )
                except Exception:
                    return False
        return ok

    _SIMPLE_FORWARD_OPS = frozenset(
        {
            "replay_alignment_status",
            "pause_replay_alignment",
            "resume_replay_alignment",
            "cancel_replay_alignment",
            "replay_delivery_complete",
            "begin_replay",
            "request_manual_home",
        }
    )

    _TELEMETRY_READONLY_ATTRS = frozenset(
        {
            "_latest_observed_joint_names",
            "_latest_observed_joints_mono",
            "_latest_drag_status",
            "_latest_drag_status_mono",
            "_latest_teleop_capabilities",
            "_latest_teleop_capabilities_mono",
        }
    )

    def _ros_disabled(self) -> bool:
        cfg = getattr(self, "config", None)
        return isinstance(cfg, dict) and not cfg.get("enabled", True)

    def _rpc(
        self,
        op: str,
        *args: Any,
        expected_fence: Any = None,
        urgent: bool = False,
        revoke: bool = False,
        **kwargs: Any,
    ) -> Any:
        if self._ros_disabled():
            target = getattr(self._telemetry, op, None)
            if callable(target):
                return target(*args, **kwargs)
            return False
        generation = self._client.revoke_intent() if revoke else None
        return self._client.call(
            op,
            *args,
            expected_fence=expected_fence,
            urgent=urgent,
            negative_generation=generation,
            **kwargs,
        )

    def __getattr__(self, name: str) -> Any:
        if name in self._SIMPLE_FORWARD_OPS:
            if self._ros_disabled():
                target = getattr(self._telemetry, name, None)
                if callable(target):
                    return target
            return lambda: self._client.call(name)
        if name in self._TELEMETRY_READONLY_ATTRS:
            try:
                telemetry = object.__getattribute__(self, "_telemetry")
            except AttributeError:
                return None
            return getattr(telemetry, name, None)
        raise AttributeError(name)

    def publish_replay_servo(self, group: str, raw_data: bytes) -> bool:
        # Synchronous admission keeps the groups ordered and reports revocation before completion.
        return self._rpc("publish_replay_servo", group, raw_data)

    def start_replay_alignment(self, arm_raw: Any, hand_raws: Any = None, *, expected_fence: Any = None) -> Any:
        return self._rpc("start_replay_alignment", arm_raw, hand_raws, expected_fence=expected_fence)

    def emergency_stop(self, topic: str, reason: str) -> bool:
        if self._ros_disabled():
            return self._telemetry.emergency_stop(topic, reason)
        generation = self._client.revoke_intent()
        return self._client.notify(
            "emergency_stop", topic, reason, negative_generation=generation
        )

    def set_command_output_enabled(self, enabled: bool, *, expected_fence: Any = None) -> Any:
        return self._rpc(
            "set_command_output_enabled",
            bool(enabled),
            expected_fence=expected_fence,
            urgent=not enabled,
            revoke=not enabled,
        )

    def consume_vr_release(self, deadline: Any, *, expected_fence: Any) -> Any:
        return self._rpc("consume_vr_release", deadline, expected_fence=expected_fence, urgent=True)

    def pause_on_vr_release(self, *, expected_fence: Any) -> Any:
        return self._rpc("pause_on_vr_release", expected_fence=expected_fence, urgent=True)

    def resume_output(self, stop_topic: str, *, expected_fence: Any) -> Any:
        return self._rpc("resume_output", stop_topic, expected_fence=expected_fence)

    def recover_intervention(self, *, expected_fence: Any = None) -> Any:
        return self._rpc("recover_intervention", expected_fence=expected_fence)

    def resume_safety_during_intervention(
        self, stop_topic: str = "/control/emergency_stop", *, expected_fence: Any = None
    ) -> Any:
        return self._rpc(
            "resume_safety_during_intervention",
            stop_topic,
            expected_fence=expected_fence,
        )

    def set_control_source(self, source: str) -> Any:
        source = str(source).strip().lower()
        if source not in {"vr", "exoskeleton", "motion"}:
            raise ValueError("control source must be vr, exoskeleton or motion")
        return self._rpc("set_control_source", source, urgent=True)

    def request_replay_home(self, *, output_resumed: bool, expected_fence: Any) -> Any:
        return self._rpc(
            "request_replay_home",
            output_resumed=output_resumed,
            expected_fence=expected_fence,
        )

    def end_replay(self, require_reset: bool = True) -> Any:
        return self._rpc("end_replay", require_reset, urgent=True, revoke=True)

    def control_ready(self) -> bool:
        if self._ros_disabled():
            return False
        return bool(self._client.snapshot().get("control_ready"))

    def apply_intervention(
        self,
        name: str,
        data: dict[str, Any],
        *,
        recording_ready: bool = False,
        preparing_capture: bool = False,
        expected_fence: Any = None,
    ) -> Any:
        return self._rpc(
            "apply_intervention",
            name,
            data,
            recording_ready=recording_ready,
            preparing_capture=preparing_capture,
            expected_fence=expected_fence,
            urgent=name in {"disable", "hold", "disable_dagger"},
        )

    def flush_recording_events(self, timeout: float = 2.0) -> None:
        if self._ros_disabled():
            return
        return self._client.flush_recording_events(timeout)


def merge_qos_event_snapshots(
    local_qos: dict[str, Any],
    core_qos: dict[str, Any],
) -> dict[str, Any]:
    """Merge parent and isolated-control-child QoS snapshots without double-counting graph scans."""
    from .qos_graph_inspector import is_graph_qos_mismatch, qos_mismatch_key

    native_topics = {
        str(item.get("topic") or "")
        for src in (local_qos, core_qos)
        for item in (src.get("mismatches") or ())
        if isinstance(item, dict) and not is_graph_qos_mismatch(item) and item.get("topic")
    }
    merged_map: dict[tuple[str, ...], dict[str, Any]] = {}
    for src in (local_qos, core_qos):
        for item in src.get("mismatches") or ():
            if not isinstance(item, dict):
                continue
            graph_item = is_graph_qos_mismatch(item)
            topic = str(item.get("topic") or "")
            if graph_item and topic in native_topics:
                continue
            mkey = qos_mismatch_key(item)
            cur_count = int(item.get("count") or item.get("total_count") or 0)
            prev = merged_map.get(mkey)
            if prev is None:
                entry = dict(item)
                entry["count"] = cur_count
                merged_map[mkey] = entry
            else:
                prev_count = int(prev.get("count") or 0)
                prev["count"] = max(prev_count, cur_count) if graph_item else (prev_count + cur_count)
                cur_first = item.get("first_seen")
                prev_first = prev.get("first_seen")
                if isinstance(cur_first, (int, float)) and cur_first > 0 and (
                    not isinstance(prev_first, (int, float)) or prev_first <= 0 or cur_first < prev_first
                ):
                    prev["first_seen"] = cur_first
                cur_last = item.get("last_seen")
                prev_last = prev.get("last_seen")
                if isinstance(cur_last, (int, float)) and (
                    not isinstance(prev_last, (int, float)) or cur_last > prev_last
                ):
                    prev["last_seen"] = cur_last
                prev_node = str(prev.get("node") or "").strip()
                cur_node = str(item.get("node") or "").strip()
                if cur_node:
                    nodes = [n for n in prev_node.split(",") if n]
                    if cur_node not in nodes:
                        nodes.append(cur_node)
                    prev["node"] = ",".join(nodes)
    merged_mismatches = list(merged_map.values())
    mismatch_total = sum(int(m.get("count") or 0) for m in merged_mismatches)
    unique_topics = {str(m.get("topic") or "") for m in merged_mismatches if m.get("topic")}
    merged_error = "; ".join(
        dict.fromkeys(
            part
            for part in (
                str(local_qos.get("error") or "").strip(),
                str(core_qos.get("error") or "").strip(),
            )
            if part
        )
    )
    merged_qos = {
        **local_qos,
        **core_qos,
        "enabled": bool(local_qos.get("enabled") or core_qos.get("enabled")),
        "running": bool(local_qos.get("running") or core_qos.get("running")),
        "thread_alive": bool(local_qos.get("thread_alive") or core_qos.get("thread_alive")),
        "moved": int(local_qos.get("moved") or 0) + int(core_qos.get("moved") or 0),
        "moved_total": int(local_qos.get("moved_total") or 0) + int(core_qos.get("moved_total") or 0),
        "restored": int(local_qos.get("restored") or 0) + int(core_qos.get("restored") or 0),
        "error": merged_error,
        "active": bool(core_qos.get("active") or local_qos.get("active") or merged_mismatches),
        "mismatches": merged_mismatches,
        "mismatch_topics": len(unique_topics) if unique_topics else len(merged_mismatches),
        "mismatch_total": mismatch_total,
    }
    if "total_events" in core_qos or "total_events" in local_qos:
        merged_qos["total_events"] = mismatch_total
    else:
        merged_qos.pop("total_events", None)
    return merged_qos

