"""安全急停、恢复授权、VR 超时故障链与头显状态同步控制器。"""
from __future__ import annotations

import asyncio
import math
from contextlib import nullcontext
import time
import uuid
from typing import Any

from ..protocol import envelope
from ..startup_readiness import readiness_denial

_CONTROL_SOURCE_LABELS: dict[str, str] = {
    "motion": "程序",
    "program": "程序",
    "model": "程序",
    "auto": "程序",
    "exoskeleton": "外骨骼",
}


class SafetyController:
    """集中管理安全停机/恢复状态机，避免运行时组合根混入复杂安全细节。"""

    def __init__(self, runtime: Any) -> None:
        self._runtime = runtime

    @staticmethod
    def vr_control_denied_reason(
        status: dict[str, Any] | None,
        config: dict[str, Any] | None = None,
        *,
        source_override: str | None = None,
    ) -> str | None:
        """若当前控制权不在 VR（且未开启 DAgger 人工接管），返回头显端禁止控制提示文案。"""
        ownership = status.get("ownership") if isinstance(status, dict) else None
        ownership_state = (
            str(ownership.get("state") or "").strip().upper()
            if isinstance(ownership, dict)
            else ""
        )
        if ownership_state and ownership_state != "OFF":
            dagger_flag = ownership.get("dagger_enabled") if isinstance(ownership, dict) else None
            if dagger_flag is True:
                return None
            if dagger_flag is False:
                if ownership_state in {"FAULT", "ESTOP"}:
                    raw_reason = str(ownership.get("reason") or "").strip()
                    if raw_reason:
                        return f"无法控制在程序控制类型下（{raw_reason}）"
                return "无法控制在程序控制类型下"
            return None

        if source_override is not None:
            source = str(source_override).strip().lower()
        else:
            mux = status.get("command_mux") if isinstance(status, dict) else None
            raw_source = mux.get("source") if isinstance(mux, dict) else None
            if not raw_source and isinstance(config, dict):
                raw_source = config.get("ros", {}).get("command_mux", {}).get("source")
            source = str(raw_source or "vr").strip().lower()

        if source and source != "vr":
            label = _CONTROL_SOURCE_LABELS.get(source, source)
            return f"无法控制在{label}控制类型下"
        return None

    @staticmethod
    def runtime_vr_denied_reason(
        runtime: Any, *, source_override: str | None = None
    ) -> str | None:
        """高频路径轻量读取当前非 VR 控制锁原因，避免每帧调用完整 ros.status()。"""
        ros = getattr(runtime, "ros", None)
        config = getattr(runtime, "config", None)
        status: dict[str, Any] = {}
        if ros is not None:
            client = getattr(ros, "_client", None)
            if client is not None and callable(getattr(client, "snapshot", None)):
                snap = client.snapshot()
                if isinstance(snap, dict):
                    status = snap
            else:
                own_obj = getattr(ros, "ownership", None)
                if callable(getattr(own_obj, "snapshot", None)):
                    status["ownership"] = own_obj.snapshot()
                elif isinstance(own_obj, dict):
                    status["ownership"] = own_obj
                elif (
                    own_obj is not None
                    and getattr(own_obj, "active", False) is True
                    and hasattr(own_obj, "dagger_enabled")
                ):
                    status["ownership"] = {
                        "state": getattr(own_obj, "state", "AUTO"),
                        "dagger_enabled": bool(getattr(own_obj, "dagger_enabled")),
                        "reason": getattr(own_obj, "reason", ""),
                    }
                cmd_src = getattr(ros, "_command_source", None)
                if isinstance(cmd_src, str) and cmd_src:
                    status["command_mux"] = {"source": cmd_src}
                elif "ownership" not in status and callable(getattr(ros, "status", None)):
                    st = ros.status()
                    if isinstance(st, dict):
                        status = st
        return SafetyController.vr_control_denied_reason(
            status, config, source_override=source_override
        )

    @staticmethod
    def send_snapshot(runtime: Any, *, source_override: str | None = None) -> None:
        """修复丢失的 UDP 安全事件或头显重连状态，不改变执行器使能状态。"""
        if runtime.ros is None or runtime.vr is None:
            return
        vr_status = runtime.vr.status() if callable(getattr(runtime.vr, "status", None)) else None
        if (
            isinstance(vr_status, dict)
            and not vr_status.get("peer")
            and not vr_status.get("active_peer")
        ):
            # 尚未收到当前会话头显连接时，不向旧地址或预填地址周期性空发 safety_stop。
            return
        status = runtime.ros.status()
        if status.get("state") != "running":
            return  # 未知状态绝不能清除头显急停锁存。
        denied_reason = SafetyController.vr_control_denied_reason(
            status, getattr(runtime, "config", None), source_override=source_override
        )
        if denied_reason:
            runtime.vr.send_event(
                envelope(
                    "safety_stop",
                    "middleware",
                    {
                        "reason": denied_reason,
                        "control_locked": True,
                        "state_snapshot": True,
                    },
                )
            )
            return
        enabled = status.get("command_mux", {}).get("output_enabled")
        if not isinstance(enabled, bool):
            return
        if enabled:
            # 后台状态同步绝不向头显下发 safety_resume，避免自动解除 VR 本地急停。
            return
        ownership = status.get("ownership")
        ownership_state = ownership.get("state") if isinstance(ownership, dict) else ""
        if ownership_state in {"TAKEOVER", "RETURNING"}:
            return  # 正常 DAgger 交接撤销旧控制源，不视为急停。
        if isinstance(ownership, dict) and ownership_state in {"HOLD", "FAULT", "ESTOP"}:
            ownership_reason = (
                str(ownership.get("reason") or "").strip()
                or f"ownership {ownership_state.lower()}"
            )
        else:
            ownership_reason = ""
        safety_reason = str(getattr(runtime, "_safety_reason", "") or "").strip()
        if not ownership_reason and not safety_reason:
            # 常规切源或结束模型控制切回 VR 时仅关闭输出门控，不向头显发送急停。
            return
        runtime.vr.send_event(
            envelope(
                "safety_stop",
                "middleware",
                {
                    "reason": ownership_reason or safety_reason,
                    "state_snapshot": True,
                },
            )
        )

    @staticmethod
    async def sync_loop(runtime: Any) -> None:
        while True:
            runtime._send_safety_snapshot()
            await asyncio.sleep(0.5)

    @staticmethod
    def handle_vr_timeout(runtime: Any, reason: str) -> None:
        # 保留原始检测原因，即使后续 watchdog 或输出关闭通知上报不同的最终停机消息。
        cause = envelope("vr_input_fault", "vr_gateway", {"reason": reason})
        cause["event_id"] = uuid.uuid4().hex
        diagnostics = getattr(runtime, "diagnostics", None)
        if diagnostics is not None:
            diagnostics.emit(cause)
        if runtime.ros and getattr(runtime.ros, "ownership", None) and runtime.ros.ownership.active:
            # 头显可用性仅约束人工接管，不影响模型推理或已授权的程序输出；人工期掉线仍触发故障。
            runtime.ros.ownership.input_lost(reason, cause_event_id=cause["event_id"])
            return
        source = (
            runtime.ros.status().get("command_mux", {}).get("source")
            if runtime.ros
            else None
        )
        if source is None:
            source = runtime.config.get("ros", {}).get("command_mux", {}).get("source", "vr")
        if source == "vr":
            runtime._on_safety_event(reason, cause_event_id=cause["event_id"])
        else:
            # VR 链路状态不能撤销用户显式选择的其他控制源。
            if runtime.ros:
                runtime.ros.publish("/control/teleop/enabled", "std_msgs/msg/Bool", {"data": False})
            runtime.emit(
                envelope("vr_timeout", "middleware", {"reason": reason}),
                ["websocket", "udp"],
            )

    @staticmethod
    def trigger_stop(
        runtime: Any,
        reason: str,
        *,
        force: bool = False,
        cause_event_id: str | None = None,
    ) -> None:
        cfg = getattr(runtime, "config", None)
        safety_cfg = cfg.get("safety") if isinstance(cfg, dict) else None
        safety_enabled = (
            bool(safety_cfg.get("enabled", True))
            if isinstance(safety_cfg, dict)
            else True
        )
        if not force and not safety_enabled:
            return
        stop_topic = (
            safety_cfg.get("stop_topic", "/control/emergency_stop")
            if isinstance(safety_cfg, dict)
            else "/control/emergency_stop"
        )
        with getattr(runtime, "_safety_event_lock", nullcontext()):
            runtime._safety_event_generation = getattr(runtime, "_safety_event_generation", 0) + 1
            runtime._vr_release_receipt = None
            runtime._operator_button_claim = None
            runtime._safety_reason = reason
            if runtime.ros is not None:
                runtime.ros.emergency_stop(stop_topic, reason)
            cause = envelope("safety_trigger", "middleware", {"reason": reason})
            if cause_event_id:
                cause["payload"]["cause_event_id"] = cause_event_id
            cause["event_id"] = uuid.uuid4().hex
            runtime.emit(cause, [])
            runtime.emit(
                envelope(
                    "safety_stop",
                    "middleware",
                    {
                        "reason": reason,
                        "cause_event_id": cause["event_id"],
                        "safety_generation": int(getattr(runtime, "_safety_event_generation", 0)),
                    },
                ),
                ["websocket", "udp"],
            )

    @staticmethod
    def current_vr_release_receipt(runtime):
        """Internal diagnostic only. Any newer control epoch makes the receipt invalid."""
        with runtime._safety_event_lock:
            receipt = getattr(runtime, "_vr_release_receipt", None)
            if (receipt is not None and runtime.ros is not None and not getattr(runtime, "_stopping", False)
                    and receipt == (runtime._safety_event_generation, runtime.ros.authorization_fence())):
                return receipt
            runtime._vr_release_receipt = None
            return None

    @staticmethod
    def pause_on_vr_release(runtime):
        bridge = runtime.ros
        if (getattr(bridge, "isolated_control_process", False) is not True
                or getattr(runtime, "_stopping", False)):
            return False
        with runtime._safety_event_lock:
            if runtime._safety_reason:
                return False
            generation = runtime._safety_event_generation
            expected = bridge.authorization_fence()
        try:
            receipt = bridge.pause_on_vr_release(expected_fence=expected)
        except (ValueError, RuntimeError):
            return False
        with runtime._safety_event_lock:
            if (not receipt or runtime._safety_event_generation != generation
                    or tuple(receipt) != bridge.authorization_fence()):
                return False
            runtime._safety_event_generation += 1
            runtime._operator_button_claim = None
            runtime._safety_reason = "active VR operator released control"
            runtime._vr_release_receipt = runtime._safety_event_generation, tuple(receipt)
            runtime._vr_release_at = time.monotonic()
        return True

    @staticmethod
    def revoke_operator_button(runtime, *, local_owner=False):
        """Only close output restored (or being restored) by the departed operator."""
        with runtime._safety_event_lock:
            claim = getattr(runtime, "_operator_button_claim", None)
            if claim is None:
                return
            valid, generation, fence, pending = claim
            if not local_owner and valid():
                return
            runtime._operator_button_claim = None
            actual = runtime.ros.authorization_fence()
            if (generation != runtime._safety_event_generation or actual[:2] != fence[:2]
                    or (actual != fence and not (pending and actual[2] == fence[2] + 1))):
                return
            runtime._on_safety_event("platform handoff ended", force=True)

    @staticmethod
    def operator_button(runtime, button, deadline, authorized, *, earliest=None):
        """Internal call from the parent lease verifier. There is no HTTP control route."""
        def current():
            return time.monotonic() < deadline and authorized() and not getattr(runtime, "_stopping", False)

        def apply():
            if not current():
                return False, "platform authorization expired"
            if button == "B":
                accepted = SafetyController.pause_on_vr_release(runtime)
                return accepted, "" if accepted else "no eligible running VR output"
            if (button != "A" or type(earliest) not in (float, int) or not math.isfinite(earliest)
                    or earliest > time.monotonic()):
                return False, "no proven A press"
            denied = readiness_denial(runtime)
            if denied:
                return False, denied
            with runtime._safety_event_lock:
                receipt = SafetyController.current_vr_release_receipt(runtime)
                if not receipt or earliest < runtime._vr_release_at or not current():
                    return False, "no preceding voluntary operator pause"
                player = getattr(runtime, "player", None)
                replay = player.status() if player else {}
                if replay.get("requires_reset") or replay.get("is_active"):
                    return False, "replay owns control"
                denied_vr = SafetyController.runtime_vr_denied_reason(runtime)
                if denied_vr:
                    return False, denied_vr
                runtime._vr_release_receipt = None
                runtime._operator_button_claim = (authorized, receipt[0], receipt[1], True)
            try:
                result = runtime.ros.consume_vr_release(deadline, expected_fence=receipt[1])
            except (OSError, RuntimeError, ValueError):
                return False, "controller refused stale or unavailable release"
            fence = tuple(result.get("authorization_fence", ()))
            with runtime._safety_event_lock:
                if (runtime._safety_event_generation != receipt[0]
                        or fence != runtime.ros.authorization_fence()):
                    return False, "controller generation changed"
                if not current():
                    runtime._on_safety_event("platform authorization ended during handoff", force=True)
                    return False, "platform authorization expired"
                runtime._safety_event_generation = int(getattr(runtime, "_safety_event_generation", 0)) + 1
                runtime._operator_button_claim = (authorized, runtime._safety_event_generation, fence, False)
                runtime._safety_reason = ""
                runtime.emit(envelope("safety_resume", "middleware", {"reason": "voluntary operator handoff"}),
                             ["websocket", "udp"])
            return True, ""

        if runtime.vr is None or not callable(authorized) or not current():
            return False, "platform authorization unavailable"
        return runtime.vr.while_platform_slot_free(apply)

    @staticmethod
    def resume(
        runtime: Any,
        reason: str,
        *,
        expected_fence: Any = None,
        expected_safety_generation: int | None = None,
        origin: str = "dashboard",
    ) -> bool:
        if getattr(runtime, "_stopping", False) or runtime.ros is None:
            return False
        denied = readiness_denial(runtime)
        if denied:
            runtime._log("warning", denied)
            return False
        cur_safety_generation = int(getattr(runtime, "_safety_event_generation", 0))
        if (
            expected_safety_generation is not None
            and int(expected_safety_generation) != cur_safety_generation
        ):
            runtime._log(
                "warning", "stale safety resume rejected after newer safety event"
            )
            return False
        control_runtime = getattr(runtime, "control_runtime", None)
        if (
            control_runtime is not None
            and control_runtime.enabled
            and control_runtime.status()["state"] != "running"
        ):
            runtime._on_safety_event(
                "control configuration is not ready; resume rejected", force=True
            )
            return False
        from_vr = origin == "vr"
        if from_vr:
            denied_vr = SafetyController.runtime_vr_denied_reason(runtime)
            if denied_vr:
                if getattr(runtime, "vr", None) is not None:
                    runtime.vr.send_event(
                        envelope(
                            "safety_stop",
                            "middleware",
                            {"reason": denied_vr, "control_locked": True},
                        )
                    )
                return False
        isolated = getattr(runtime.ros, "isolated_control_process", False) is True
        safety_generation = int(getattr(runtime, "_safety_event_generation", 0))
        if (
            expected_safety_generation is not None
            and int(expected_safety_generation) != safety_generation
        ):
            return False
        resumed_fence = None
        if isolated and runtime.ros.status().get("state") != "running":
            runtime._log("warning", "control core is not running; explicit resume rejected")
            return False
        if isolated and expected_fence is None:
            expected_fence = runtime.ros.authorization_fence()
        stop_topic = runtime.config["safety"].get("stop_topic", "/control/emergency_stop")
        completed_async_fault_recovery = False
        handled_by_intervention = False
        if (
            runtime.ros is not None
            and getattr(runtime.ros, "ownership", None)
            and runtime.ros.ownership.active
        ):
            pending_recovery = False
            min_snapshot_mono_ns = 0
            result_state = ""
            resume_iv_fn = getattr(runtime.ros, "resume_safety_during_intervention", None)
            try:
                if callable(resume_iv_fn):
                    result = (
                        resume_iv_fn(stop_topic, expected_fence=expected_fence)
                        if isolated
                        else resume_iv_fn(stop_topic)
                    )
                elif isolated:
                    result = runtime.ros.recover_intervention(expected_fence=expected_fence)
                else:
                    result = runtime.ros.recover_intervention()
                if isinstance(result, dict):
                    resumed_fence = result.get("authorization_fence")
                    pending_recovery = bool(result.get("pending_recovery"))
                    min_snapshot_mono_ns = int(result.get("snapshot_monotonic_ns") or 0)
                    result_state = str(result.get("state") or "").upper()
            except (ValueError, RuntimeError) as exc:
                runtime._log("warning", str(exc))
                return False

            if result_state == "OFF":
                # ownership.disable() concurrently closed the session before resume_safety_during_intervention
                # acquired the control lock; fall through to the standard OFF resume path.
                handled_by_intervention = False
                resumed_fence = None
            else:
                handled_by_intervention = True
                if pending_recovery:
                    deadline = time.monotonic() + 2.3
                    recovered_ok = False
                    while time.monotonic() < deadline:
                        if (
                            getattr(runtime, "_stopping", False)
                            or safety_generation != getattr(runtime, "_safety_event_generation", 0)
                        ):
                            return False
                        if isolated:
                            st = runtime.ros.status() or {}
                            snap_mono_ns = int(st.get("snapshot_monotonic_ns") or 0)
                            if min_snapshot_mono_ns > 0 and snap_mono_ns < min_snapshot_mono_ns:
                                time.sleep(0.01)
                                continue
                            own_dict = st.get("ownership") if isinstance(st.get("ownership"), dict) else {}
                            cur_state = str(own_dict.get("state") or "").upper()
                            still_pending = bool(st.get("recovery_pending", False))
                        else:
                            cur_state = str(getattr(runtime.ros.ownership, "state", "") or "").upper()
                            still_pending = bool(getattr(runtime.ros, "_recovery", None))
                        if cur_state and cur_state not in {"FAULT", "ESTOP"}:
                            recovered_ok = True
                            completed_async_fault_recovery = True
                            break
                        if not still_pending and cur_state in {"FAULT", "ESTOP"}:
                            runtime._log(
                                "warning",
                                "intervention fault recovery did not complete; safety stop remains active",
                            )
                            return False
                        time.sleep(0.02)
                    if not recovered_ok:
                        runtime._log(
                            "warning",
                            "intervention fault recovery timed out; safety stop remains active",
                        )
                        if (
                            runtime.ros is not None
                            and safety_generation == getattr(runtime, "_safety_event_generation", 0)
                        ):
                            try:
                                runtime.ros.emergency_stop(
                                    stop_topic,
                                    str(getattr(runtime, "_safety_reason", "") or "intervention fault recovery timed out"),
                                )
                            except Exception:
                                pass
                        return False
        if not handled_by_intervention and runtime.ros is not None:
            if isolated:
                try:
                    result = runtime.ros.resume_output(stop_topic, expected_fence=expected_fence)
                    if isinstance(result, dict):
                        resumed_fence = result.get("authorization_fence")
                except (ValueError, RuntimeError) as exc:
                    runtime._log("warning", str(exc))
                    return False
            else:
                safety_lock_inline = getattr(runtime, "_safety_event_lock", None)
                with (safety_lock_inline if safety_lock_inline is not None else nullcontext()):
                    if safety_generation != getattr(runtime, "_safety_event_generation", 0):
                        return False
                    try:
                        runtime.ros.set_command_output_enabled(True)
                    except (ValueError, RuntimeError) as exc:
                        runtime._log("warning", str(exc))
                        return False
                    runtime.ros.publish(stop_topic, "std_msgs/msg/Bool", {"data": False})
                    source = runtime.config.get("ros", {}).get("command_mux", {}).get("source", "vr")
                    runtime.ros.publish(
                        "/control/teleop/enabled", "std_msgs/msg/Bool", {"data": source == "vr"}
                    )
                    runtime._safety_event_generation = int(getattr(runtime, "_safety_event_generation", 0)) + 1
                    runtime._operator_button_claim = None
                    runtime._vr_release_receipt = None
                    runtime._safety_reason = ""
                    if runtime.player is not None:
                        runtime.player.acknowledge_reset()
                    denied_vr = SafetyController.runtime_vr_denied_reason(runtime)
                    outputs = ["websocket", "udp"] if (from_vr and not denied_vr) else ["websocket"]
                    runtime.emit(
                        envelope("safety_resume", "middleware", {"reason": reason}),
                        outputs,
                    )
                    if denied_vr and getattr(runtime, "vr", None) is not None:
                        runtime.vr.send_event(
                            envelope(
                                "safety_stop",
                                "middleware",
                                {
                                    "reason": denied_vr,
                                    "control_locked": True,
                                    "state_snapshot": True,
                                },
                            )
                        )
                    return True

        def notify_resumed() -> None:
            runtime._safety_event_generation = int(getattr(runtime, "_safety_event_generation", 0)) + 1
            runtime._operator_button_claim = None
            runtime._vr_release_receipt = None
            runtime._safety_reason = ""
            if runtime.player is not None:
                runtime.player.acknowledge_reset()
            denied_vr = SafetyController.runtime_vr_denied_reason(runtime)
            # 仅 VR 端主动发起的恢复才回传 UDP safety_resume，网页端解除急停不得自动解除 VR 急停。
            outputs = ["websocket", "udp"] if (from_vr and not denied_vr) else ["websocket"]
            runtime.emit(
                envelope("safety_resume", "middleware", {"reason": reason}),
                outputs,
            )
            if denied_vr and getattr(runtime, "vr", None) is not None:
                runtime.vr.send_event(
                    envelope(
                        "safety_stop",
                        "middleware",
                        {
                            "reason": denied_vr,
                            "control_locked": True,
                            "state_snapshot": True,
                        },
                    )
                )

        safety_lock = getattr(runtime, "_safety_event_lock", None)
        if isolated:
            # 较慢的 RPC 响应不得覆盖在其传输期间新到达的急停原因与 UI 事件。
            check_fence = resumed_fence if resumed_fence is not None else expected_fence
            with safety_lock:
                if safety_generation != runtime._safety_event_generation or check_fence is None:
                    return False
                base_fence = tuple(check_fence)
                live_fence = tuple(runtime.ros.authorization_fence())
                if completed_async_fault_recovery:
                    # OwnershipRosWiring.tick() -> ownership.recover(control_ready=True)
                    # calls _revoke_locked() on ESTOP/FAULT -> HOLD, advancing core_epoch
                    # by +1 while keeping (boot_id, parent_generation) unchanged.
                    fence_valid = (
                        len(base_fence) == 3
                        and len(live_fence) == 3
                        and live_fence[0] == base_fence[0]
                        and live_fence[1] == base_fence[1]
                        and live_fence[1] >= 0
                        and live_fence[2] in {base_fence[2], base_fence[2] + 1}
                    )
                    if fence_valid:
                        post_own = (runtime.ros.status() or {}).get("ownership") or {}
                        post_state = str(post_own.get("state") or "").upper()
                        if post_state in {"FAULT", "ESTOP"}:
                            fence_valid = False
                else:
                    fence_valid = live_fence == base_fence
                if not fence_valid:
                    return False
                notify_resumed()
        elif safety_lock is not None:
            with safety_lock:
                if safety_generation != getattr(runtime, "_safety_event_generation", 0):
                    return False
                notify_resumed()
        else:
            notify_resumed()
        return True

    @staticmethod
    def dispatch_resume(
        runtime: Any, reason: str, *, origin: str = "dashboard"
    ) -> None:
        if getattr(runtime, "_stopping", False) or runtime.ros is None:
            return
        if readiness_denial(runtime):
            return
        isolated = getattr(runtime.ros, "isolated_control_process", False) is True
        safety_lock = getattr(runtime, "_safety_event_lock", None)
        if safety_lock is not None:
            with safety_lock:
                safety_generation = int(getattr(runtime, "_safety_event_generation", 0))
                fence = runtime.ros.authorization_fence() if isolated else None
        else:
            safety_generation = int(getattr(runtime, "_safety_event_generation", 0))
            fence = runtime.ros.authorization_fence() if isolated else None
        executor = getattr(runtime, "_control_commands", None)
        slots = getattr(runtime, "_control_command_slots", None)
        if executor is None:
            if not isolated:
                runtime._on_safety_resume(
                    reason,
                    expected_safety_generation=safety_generation,
                    origin=origin,
                )
            return
        if slots is not None and not slots.acquire(blocking=False):
            runtime._log("warning", "control command queue is full; press A again to resume")
            return
        try:
            kwargs: dict[str, Any] = {
                "origin": origin,
                "expected_safety_generation": safety_generation,
            }
            if isolated:
                kwargs["expected_fence"] = fence
            future = executor.submit(runtime._on_safety_resume, reason, **kwargs)
        except RuntimeError:
            if slots is not None:
                slots.release()
            return
        if slots is not None:
            future.add_done_callback(lambda _: slots.release())

