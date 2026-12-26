"""ROS 发布、安全急停/恢复、遥操回零与控制源切换 HTTP 路由。"""
from __future__ import annotations

import asyncio
from contextlib import nullcontext
import copy
import json
import time
from typing import Any

from aiohttp import web

from ..config import ConfigStore
from ..protocol import envelope
from .safety_controller import SafetyController


def register_teleop_routes(
    app: web.Application,
    store: ConfigStore,
    runtime: Any,
    *,
    simulation: Any = None,
) -> None:
    """注册基础 ROS 话题发布、安全控制与遥操控制源接口。"""

    source_switch_lock = asyncio.Lock()
    fallback_restart_lock = asyncio.Lock()

    async def _read_json_object(
        request: web.Request,
    ) -> tuple[dict[str, Any] | None, web.Response | None]:
        raw = await request.read()
        if not raw or not raw.strip():
            return {}, None
        try:
            data = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return None, web.json_response({"error": "Invalid JSON body"}, status=400)
        if not isinstance(data, dict):
            return None, web.json_response({"error": "JSON body must be an object"}, status=400)
        return data, None

    async def get_topics(_request: web.Request) -> web.Response:
        status = runtime.ros.status() if runtime.ros else {}
        return web.json_response(status.get("discovered_topics", []))

    async def publish(request: web.Request) -> web.Response:
        data = await request.json()
        required = ("topic", "type", "data")
        if any(key not in data for key in required) or not isinstance(data["data"], dict):
            raise web.HTTPBadRequest(text="topic, type and object data are required")
        if runtime.ros is None or runtime.ros.status()["state"] != "running":
            raise web.HTTPServiceUnavailable(text="ROS bridge is not running")
        accepted = runtime.ros.publish(data["topic"], data["type"], data["data"])
        return web.json_response({"accepted": accepted}, status=202 if accepted else 429)

    async def emergency_stop(request: web.Request) -> web.Response:
        # Safety stop must always execute even when a caller sends malformed or non-object JSON,
        # and explicit human E-Stop must cut output even when software safety.enabled is false.
        reason = "dashboard emergency stop"
        try:
            raw = await request.read()
            if raw and raw.strip():
                parsed = json.loads(raw.decode("utf-8"))
                if isinstance(parsed, dict) and parsed.get("reason"):
                    reason = str(parsed["reason"])
        except Exception:
            pass
        try:
            runtime._on_safety_event(reason, force=True)
        except TypeError:
            runtime._on_safety_event(reason)
        return web.json_response({"accepted": True}, status=202)

    async def safety_resume(request: web.Request) -> web.Response:
        if (
            runtime.control_runtime.enabled
            and runtime.control_runtime.status()["state"] != "running"
        ):
            return web.json_response(
                {
                    "accepted": False,
                    "error": "控制进程尚未就绪，不能恢复输出",
                    "control_runtime": runtime.control_runtime.status(),
                },
                status=409,
            )
        isolated = getattr(runtime.ros, "isolated_control_process", False) is True
        fence = runtime.ros.authorization_fence() if isolated else None
        arrival_gen = getattr(runtime, "_safety_event_generation", None)
        data, err = await _read_json_object(request)
        if err is not None:
            return err
        req_gen = data.get("safety_generation")
        if req_gen is not None:
            if isinstance(req_gen, bool) or not isinstance(req_gen, int):
                return web.json_response(
                    {"accepted": False, "error": "safety_generation must be an integer"},
                    status=400,
                )
            cur_gen = getattr(runtime, "_safety_event_generation", None)
            if (arrival_gen is not None and req_gen != int(arrival_gen)) or (
                cur_gen is not None and req_gen != int(cur_gen)
            ):
                return web.json_response(
                    {
                        "accepted": False,
                        "error": "安全状态已更新（期间触发过急停），请确认后重新解除急停",
                    },
                    status=409,
                )
        elif arrival_gen is not None and arrival_gen != getattr(
            runtime, "_safety_event_generation", None
        ):
            return web.json_response(
                {
                    "accepted": False,
                    "error": "安全状态已更新（期间触发过急停），请确认后重新解除急停",
                },
                status=409,
            )
        reason = str(data.get("reason", "dashboard safety resume"))

        def _invoke_resume() -> bool:
            kwargs: dict[str, Any] = {"origin": "dashboard"}
            if isolated:
                kwargs["expected_fence"] = fence
            if arrival_gen is not None:
                try:
                    return bool(
                        runtime._on_safety_resume(
                            reason,
                            expected_safety_generation=int(arrival_gen),
                            **kwargs,
                        )
                    )
                except TypeError:
                    pass
            return bool(runtime._on_safety_resume(reason, **kwargs))

        accepted = await asyncio.to_thread(_invoke_resume)
        if not accepted:
            return web.json_response(
                {
                    "accepted": False,
                    "error": "安全恢复请求未被接收，请确认控制状态与授权围栏后重试",
                },
                status=409,
            )
        return web.json_response({"accepted": True}, status=202)

    def _teleop_enabled_for_source(target_source: str) -> bool:
        if target_source != "vr":
            return False
        if bool(getattr(runtime, "_safety_reason", "")):
            return False
        ros_status = runtime.ros.status() if runtime.ros is not None else {}
        mux = ros_status.get("command_mux") if isinstance(ros_status, dict) else None
        out_enabled = mux.get("output_enabled") if isinstance(mux, dict) else None
        if out_enabled is False:
            return False
        return True

    async def teleop_home(_request: web.Request) -> web.Response:
        if getattr(runtime, "_safety_reason", ""):
            raise web.HTTPConflict(text="安全停机仍有效，请先解除急停后再回零")
        if runtime.ros and runtime.ros.ownership.active:
            if not runtime.ros.request_manual_home():
                raise web.HTTPConflict(
                    text="请先握住右 Grip 完成人工接管，确认硬件就绪后再回零"
                )
            return web.json_response({"accepted": True}, status=202)
        ros_status = runtime.ros.status() if runtime.ros else {}
        command_mux = ros_status.get("command_mux", {}) if isinstance(ros_status, dict) else {}
        source = (
            command_mux.get("source", "vr")
            if runtime.ros
            else store.value.get("ros", {}).get("command_mux", {}).get("source", "vr")
        )
        if source != "vr":
            raise web.HTTPConflict(text="回零仅在 VR/IK 控制源下可用")
        if runtime.ros is not None and command_mux.get("hardware_ready") is False:
            raise web.HTTPConflict(text="硬件未就绪，暂不能回零")
        if runtime.ros is not None and command_mux.get("output_enabled") is False:
            raise web.HTTPConflict(text="控制输出未开启，请先解除急停或恢复控制后再回零")
        if runtime.ros is not None:
            runtime.ros.publish("/teleop/arm/home", "std_msgs/msg/Bool", {"data": True})
        return web.json_response({"accepted": True}, status=202)

    async def set_control_source(request: web.Request) -> web.Response:
        data, err = await _read_json_object(request)
        if err is not None:
            return err
        source = str(data.get("source", "")).strip().lower()
        if source not in {"vr", "exoskeleton", "motion"}:
            raise web.HTTPBadRequest(text="source must be vr, exoskeleton or motion")
        sim_lock = getattr(simulation, "lock", None) if simulation is not None else None
        restart_lock = sim_lock if sim_lock is not None else fallback_restart_lock
        rt_restart_lock = getattr(runtime, "_restart_lock", None)
        async with source_switch_lock:
            async with restart_lock:
                async with (rt_restart_lock if rt_restart_lock is not None else nullcontext()):
                    if runtime.ros is None or runtime.ros.status().get("state") != "running":
                        raise web.HTTPServiceUnavailable(text="ROS bridge is not running")
                    if runtime.ros.ownership.active:
                        raise web.HTTPConflict(text="人工干预会话正在管理控制来源")

                    ros_mux = (runtime.ros.status() or {}).get("command_mux") or {}
                    previous_source = str(
                        ros_mux.get("source")
                        or runtime.config.get("ros", {}).get("command_mux", {}).get("source")
                        or store.value.get("ros", {}).get("command_mux", {}).get("source")
                        or "vr"
                    ).strip().lower()
                    if previous_source not in {"vr", "exoskeleton", "motion"}:
                        previous_source = "vr"
                    expected_active_profile = str(
                        store.value.get("robot_profiles", {}).get("active") or ""
                    )

                    try:
                        accepted = bool(await asyncio.to_thread(runtime.ros.set_control_source, source))
                    except ValueError as exc:
                        return web.json_response(
                            {"accepted": False, "source": previous_source, "error": str(exc)},
                            status=409,
                        )
                    except (RuntimeError, TimeoutError, OSError) as exc:
                        return web.json_response(
                            {
                                "accepted": False,
                                "source": previous_source,
                                "error": f"控制进程通信失败，无法切换控制源: {exc}",
                            },
                            status=503,
                        )
                    if not accepted:
                        return web.json_response(
                            {
                                "accepted": False,
                                "source": previous_source,
                                "error": "控制源切换被拒绝或限流",
                            },
                            status=429,
                        )

                    profile_conflict = False
                    conflict_target_source = ""

                    def _apply_source_locked(draft: dict[str, Any]) -> dict[str, Any]:
                        nonlocal profile_conflict, conflict_target_source
                        current_active = str(draft.get("robot_profiles", {}).get("active") or "")
                        if current_active != expected_active_profile:
                            profile_conflict = True
                            cand_src = str(
                                draft.get("ros", {}).get("command_mux", {}).get("source") or ""
                            ).strip().lower()
                            if cand_src in {"vr", "exoskeleton", "motion"}:
                                conflict_target_source = cand_src
                            raise RuntimeError(
                                f"机器人配置已并发切换至 {current_active or '未激活'}，已取消旧控制源落盘"
                            )
                        draft["ros"]["command_mux"]["source"] = source
                        return draft

                    try:
                        await asyncio.to_thread(store.update, _apply_source_locked)
                    except Exception as exc:
                        rollback_source = (
                            conflict_target_source
                            if (profile_conflict and conflict_target_source)
                            else previous_source
                        )
                        rolled_back = rollback_source == source
                        if rollback_source != source:
                            try:
                                rolled_back = bool(
                                    await asyncio.to_thread(runtime.ros.set_control_source, rollback_source)
                                )
                            except Exception:
                                rolled_back = False
                        if rolled_back:
                            runtime.config["ros"]["command_mux"]["source"] = rollback_source
                            try:
                                await asyncio.to_thread(
                                    runtime.ros.publish,
                                    "/control/teleop/enabled",
                                    "std_msgs/msg/Bool",
                                    {"data": _teleop_enabled_for_source(rollback_source)},
                                )
                            except Exception:
                                pass
                            try:
                                runtime.emit(
                                    envelope("control_source", "middleware", {"source": rollback_source}),
                                    ["websocket"],
                                )
                                SafetyController.send_snapshot(runtime, source_override=rollback_source)
                            except Exception:
                                pass
                            return web.json_response(
                                {
                                    "accepted": False,
                                    "rolled_back": True,
                                    "source": rollback_source,
                                    "error": f"控制源配置保存失败: {exc}",
                                },
                                status=409 if profile_conflict else 500,
                            )
                        runtime.config["ros"]["command_mux"]["source"] = source
                        return web.json_response(
                            {
                                "accepted": False,
                                "rolled_back": False,
                                "source": source,
                                "error": f"控制源配置保存失败且回滚被拒绝，当前实时控制源仍为 {source}: {exc}",
                            },
                            status=500,
                        )

                    # store.update 已原子校验当前 profile 并完成落盘，再同步内存配置、头显状态与遥测快照。
                    runtime.config["ros"]["command_mux"]["source"] = source
                    try:
                        await asyncio.to_thread(
                            runtime.ros.publish,
                            "/control/teleop/enabled",
                            "std_msgs/msg/Bool",
                            {"data": _teleop_enabled_for_source(source)},
                        )
                    except (ValueError, RuntimeError, TimeoutError, OSError) as exc:
                        runtime._log(
                            "warning",
                            f"control source switched to {source}, but /control/teleop/enabled sync skipped: {exc}",
                        )
                    runtime.emit(
                        envelope("control_source", "middleware", {"source": source}),
                        ["websocket"],
                    )
                    SafetyController.send_snapshot(runtime, source_override=source)
                    return web.json_response({"accepted": True, "source": source}, status=202)

    async def clear_arm_errors(request: web.Request) -> web.Response:
        if runtime.ros is None or runtime.ros.status().get("state") != "running":
            return web.json_response(
                {"accepted": False, "error": "ROS 控制桥未运行，无法执行机械臂清错"},
                status=503,
            )
        submit_fn = getattr(runtime.ros, "submit_jog_command", None)
        if not callable(submit_fn):
            return web.json_response(
                {"accepted": False, "error": "当前控制桥未启用机械臂清错接口"},
                status=503,
            )
        data, err = await _read_json_object(request)
        if err is not None:
            return err
        side = str(data.get("side") or "both").strip().lower()
        if side not in {"both", "left", "right"}:
            return web.json_response(
                {"accepted": False, "error": "side 参数仅支持 both、left 或 right"},
                status=400,
            )
        cmd_json = json.dumps({"side": side}, ensure_ascii=False, separators=(",", ":"))
        accepted = bool(
            await asyncio.to_thread(submit_fn, {"op": "clear_arms", "cmd_json": cmd_json})
        )
        msg = "已下发机械臂清错指令，请确认现场急停已旋出" if accepted else "清错指令未被接收，请检查控制状态"
        body_out: dict[str, Any] = {
            "accepted": accepted,
            "side": side,
            "message": msg,
        }
        if not accepted:
            body_out["error"] = msg
        return web.json_response(body_out, status=202 if accepted else 409)

    async def reset_inference_session(request: web.Request) -> web.Response:
        # TODO(inference-reset): 待推理机 RoboOrchardLab hc_tj_async_client.py 订阅 /control/motion/reset 并回传确认后升级为完整闭环。
        if runtime.ros is None or runtime.ros.status().get("state") != "running":
            return web.json_response(
                {"accepted": False, "error": "ROS 控制桥未运行，无法发送推理重置信号"},
                status=503,
            )
        submit_fn = getattr(runtime.ros, "submit_jog_command", None)
        if not callable(submit_fn):
            return web.json_response(
                {"accepted": False, "error": "当前控制桥未启用推理会话重置接口"},
                status=503,
            )
        data, err = await _read_json_object(request)
        if err is not None:
            return err
        reason = str(data.get("reason") or "dashboard inference reset").strip()[:200]
        cmd_json = json.dumps(
            {
                "action": "reset_session",
                "reason": reason,
                "stamp_ns": time.time_ns(),
            },
            ensure_ascii=False,
            separators=(",", ":"),
        )
        accepted = bool(
            await asyncio.to_thread(submit_fn, {"op": "reset_inference", "cmd_json": cmd_json})
        )
        reset_msg = (
            "已向 /control/motion/reset 发送重置信号（TODO 待推理端接入订阅后自动生效；当前请先在推理机重启推理客户端）。"
            if accepted
            else "重置信号未被接收，请检查控制状态"
        )
        reset_out: dict[str, Any] = {
            "accepted": accepted,
            "pending_peer_support": True,
            "topic": "/control/motion/reset",
            "message": reset_msg,
        }
        if not accepted:
            reset_out["error"] = reset_msg
        return web.json_response(reset_out, status=202 if accepted else 409)

    def _check_restart_conflicts() -> web.Response | None:
        recorder = getattr(runtime, "recorder", None)
        if recorder is not None:
            if recorder.is_recording():
                return web.json_response(
                    {"ok": False, "error": "请先停止当前录制，再重启控制进程"},
                    status=409,
                )
            status_fn = getattr(recorder, "status", None)
            if callable(status_fn):
                try:
                    rec_status = status_fn()
                except Exception:
                    return web.json_response(
                        {"ok": False, "error": "无法确认录制或后台导出状态，已拒绝重启控制进程"},
                        status=409,
                    )
                if not isinstance(rec_status, dict):
                    return web.json_response(
                        {"ok": False, "error": "录制状态返回格式异常，已拒绝重启控制进程"},
                        status=409,
                    )
                export_state = str(rec_status.get("export_state") or "").strip().lower()
                corr = rec_status.get("corrections")
                corr_active = isinstance(corr, dict) and bool(corr.get("active"))
                if (
                    rec_status.get("recording")
                    or rec_status.get("writer_pid") is not None
                    or export_state in {"pending", "exporting", "draining", "queued", "running"}
                    or corr_active
                ):
                    return web.json_response(
                        {"ok": False, "error": "录制或后台导出尚未完成，请等待完成后再重启控制运行时"},
                        status=409,
                    )
        player = getattr(runtime, "player", None)
        if player is not None:
            player_status_fn = getattr(player, "status", None)
            if callable(player_status_fn):
                try:
                    player_status = player_status_fn()
                except Exception:
                    return web.json_response(
                        {"ok": False, "error": "无法确认数据集回放状态，已拒绝重启控制进程"},
                        status=409,
                    )
                if not isinstance(player_status, dict):
                    return web.json_response(
                        {"ok": False, "error": "回放状态返回格式异常，已拒绝重启控制进程"},
                        status=409,
                    )
                if bool(player_status.get("is_active")):
                    return web.json_response(
                        {"ok": False, "error": "请先停止当前数据集回放，再重启控制进程"},
                        status=409,
                    )
        if simulation is not None and getattr(simulation, "processes", None):
            return web.json_response(
                {"ok": False, "error": "请先停止当前仿真，再重启控制进程"},
                status=409,
            )
        ros_obj = getattr(runtime, "ros", None)
        own_obj = getattr(ros_obj, "ownership", None) if ros_obj is not None else None
        own_state = str(getattr(own_obj, "state", "") or "").upper()
        if own_state in {"HOLD", "AUTO", "MANUAL", "TAKEOVER", "RETURNING"}:
            return web.json_response(
                {"ok": False, "error": "请先结束当前模型控制与 DAgger 会话，再重启控制进程"},
                status=409,
            )
        return None

    async def restart_control_runtime(_request: web.Request) -> web.Response:
        conflict = _check_restart_conflicts()
        if conflict is not None:
            return conflict
        ctrl = getattr(runtime, "control_runtime", None)
        if ctrl is None or not getattr(ctrl, "enabled", False):
            return web.json_response(
                {
                    "ok": False,
                    "error": "当前为非托管模式，请在机器人终端手动重启启动脚本",
                    "control_runtime": ctrl.status() if ctrl else {"state": "unmanaged"},
                },
                status=409,
            )
        sim_lock = getattr(simulation, "lock", None) if simulation is not None else None
        restart_lock = sim_lock if sim_lock is not None else fallback_restart_lock
        rt_restart_lock = getattr(runtime, "_restart_lock", None)
        try:
            async with restart_lock:
                async with (rt_restart_lock if rt_restart_lock is not None else nullcontext()):
                    conflict = _check_restart_conflicts()
                    if conflict is not None:
                        return conflict
                    latest_cfg = copy.deepcopy(store.value)
                    await runtime.restart(latest_cfg)
        except Exception as exc:
            return web.json_response(
                {
                    "ok": False,
                    "error": f"控制进程重启异常: {exc}",
                    "control_runtime": ctrl.status(),
                },
                status=503,
            )
        status = ctrl.status()
        ok = status.get("state") == "running"
        restart_msg = "控制进程已重启，请人工确认安全后解除急停" if ok else (status.get("error") or "控制进程重启失败")
        restart_out: dict[str, Any] = {
            "ok": ok,
            "control_runtime": status,
            "message": restart_msg,
        }
        if not ok:
            restart_out["error"] = restart_msg
        return web.json_response(
            restart_out,
            status=200 if ok else 503,
        )

    app.router.add_get("/api/ros/topics", get_topics)
    app.router.add_post("/api/ros/publish", publish)
    app.router.add_post("/api/safety/stop", emergency_stop)
    app.router.add_post("/api/safety/resume", safety_resume)
    app.router.add_post("/api/teleop/home", teleop_home)
    app.router.add_post("/api/teleop/clear_errors", clear_arm_errors)
    app.router.add_post("/api/teleop/source", set_control_source)
    app.router.add_post("/api/control/inference/reset", reset_inference_session)
    app.router.add_post("/api/control/restart", restart_control_runtime)

