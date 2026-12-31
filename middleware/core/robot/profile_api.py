from __future__ import annotations

import asyncio
from contextlib import nullcontext
import copy
import logging
import os
from typing import Any

from aiohttp import web

from ..config import ConfigError, ConfigStore
from .robot_profiles import RobotProfileError, RobotProfileManager, STANDARD_TOPICS

logger = logging.getLogger(__name__)


def register_profile_routes(
    app: web.Application,
    store: ConfigStore,
    runtime: Any,
    profiles: RobotProfileManager,
    *,
    profile_lock: asyncio.Lock | None = None,
) -> None:
    """Register profile management without coupling it to the runtime module."""
    scan_lock = profile_lock if profile_lock is not None else asyncio.Lock()

    def read_profiles() -> dict[str, Any]:
        active = str(os.environ.get("HC_ROBOT_NAME") or store.value["robot_profiles"].get("active", ""))
        values = profiles.list()
        active_topics = dict(STANDARD_TOPICS)
        if active:
            try:
                active_topics = profiles.get_profile_topics(active)
            except (RobotProfileError, OSError, ValueError) as exc:
                logger.warning("读取活动型号 %s 的标准话题失败: %s", active, exc)
        for value in values:
            value["active"] = value["id"] == active
        return {
            "active": active,
            "root": str(profiles.root),
            "profiles": values,
            "standard_topics": active_topics,
        }

    async def get_robot_profiles(_request: web.Request) -> web.Response:
        # Scanning URDF/YAML can also fill missing metadata. Serialize with
        # profile writes without stalling the HTTP loop or safety requests.
        async with scan_lock:
            job = asyncio.create_task(asyncio.to_thread(read_profiles))
            try:
                result = await asyncio.shield(job)
            except asyncio.CancelledError:
                # An HTTP disconnect cannot cancel a running thread.
                while not job.done():
                    try:
                        await asyncio.wait({job})
                    except asyncio.CancelledError:
                        continue
                if not job.cancelled():
                    job.exception()
                raise
        return web.json_response(result)

    async def import_robot_profile(request: web.Request) -> web.Response:
        if not request.content_type.startswith("multipart/"):
            raise web.HTTPBadRequest(text="multipart form data is required")
        fields: dict[str, str] = {}
        uploads: dict[str, tuple[str, bytes]] = {}
        try:
            reader = await request.multipart()
            async for part in reader:
                if part.name in {"archive", "file", "zip", "urdf", "config"}:
                    if not part.filename:
                        raise RobotProfileError(f"{part.name} file is required")
                    uploads[part.name] = (
                        part.filename,
                        await part.read(decode=False),
                    )
                elif part.name in {"id", "display_name"}:
                    fields[part.name] = (await part.text()).strip()

            archive_key = next(
                (key for key in ("archive", "file", "zip") if key in uploads), None
            )
            if archive_key:
                archive_name, archive_payload = uploads[archive_key]
                profile = await asyncio.to_thread(
                    profiles.import_archive,
                    fields.get("id", ""),
                    fields.get("display_name", ""),
                    archive_payload,
                    archive_name,
                )
            elif "urdf" in uploads and "config" in uploads:
                urdf_name, urdf_payload = uploads["urdf"]
                config_name, config_payload = uploads["config"]
                profile = await asyncio.to_thread(
                    profiles.import_profile,
                    fields.get("id", ""),
                    fields.get("display_name", ""),
                    urdf_name,
                    urdf_payload,
                    config_name,
                    config_payload,
                )
            else:
                raise RobotProfileError("robot zip archive is required")
            return web.json_response({"ok": True, "profile": profile}, status=201)
        except RobotProfileError as exc:
            if "already exists" in str(exc):
                raise web.HTTPConflict(text=str(exc)) from exc
            raise web.HTTPBadRequest(text=str(exc)) from exc

    async def activate_robot_profile(request: web.Request) -> web.Response:
        profile_id = request.match_info["profile_id"]
        try:
            profile = profiles.get(profile_id)
        except RobotProfileError as exc:
            raise web.HTTPNotFound(text=str(exc)) from exc
        if profile.get("schema") == "invalid":
            raise web.HTTPBadRequest(text="invalid robot profile cannot be activated")
        if (profiles.root / profile_id / "robot_api.yaml").is_file() and not profile.get("unified_api", {}).get("available"):
            raise web.HTTPBadRequest(text=profile["unified_api"]["reason"])
        from ..app import redact_config_for_client, runtime_mutation_conflict

        rt_lock = getattr(runtime, "_restart_lock", None)
        async with (rt_lock if rt_lock is not None else nullcontext()):
            conflict = runtime_mutation_conflict(runtime)
            if conflict is not None:
                raise web.HTTPConflict(text=conflict[1])
            try:
                def _activate_mutator(draft: dict[str, Any]) -> dict[str, Any]:
                    draft["robot_profiles"]["active"] = profile_id
                    # Reapplying the same package must also reload updated runtime settings.
                    return store.apply_profile(draft)

                saved = await asyncio.to_thread(store.update, _activate_mutator)
            except ConfigError as exc:
                raise web.HTTPBadRequest(text=str(exc)) from exc
            try:
                runtime._on_safety_event(
                    f"robot profile applied: {profile_id}; restart teleop",
                    force=True,
                )
            except TypeError:
                runtime._on_safety_event(
                    f"robot profile applied: {profile_id}; restart teleop"
                )
            await runtime.restart(saved)
        redacted_saved = redact_config_for_client(saved)
        control = getattr(runtime, "control_runtime", None)
        control_status = control.status() if control else {"state": "unmanaged"}
        if control_status["state"] == "failed":
            return web.json_response({"ok": False, "active": profile_id, "config": redacted_saved,
                "error": "配置已保存，但控制进程启动失败；输出保持停止",
                "control_runtime": control_status}, status=503)
        return web.json_response(
            {
                "ok": True,
                "active": profile_id,
                "profile": profile,
                "config": redacted_saved,
                "restart_simulation_required": True,
                "control_runtime": control_status,
            }
        )

    async def delete_robot_profile(request: web.Request) -> web.Response:
        profile_id = request.match_info["profile_id"]
        rt_lock = getattr(runtime, "_restart_lock", None)
        async with (rt_lock if rt_lock is not None else nullcontext()):
            control = getattr(runtime, "control_runtime", None)
            if (control is not None and control.enabled
                    and profile_id == store.value["robot_profiles"].get("active")):
                raise web.HTTPConflict(text="请先切换到其他机器人配置，再删除当前控制配置")
            try:
                await asyncio.to_thread(profiles.delete_profile, profile_id)

                def _maybe_clear_active() -> bool:
                    with store._lock:
                        if str(store.value["robot_profiles"].get("active", "")) != profile_id:
                            return False

                        def _clear_if_active(draft: dict[str, Any]) -> dict[str, Any]:
                            draft["robot_profiles"]["active"] = ""
                            return draft

                        store.update(_clear_if_active)
                        return True

                cleared = await asyncio.to_thread(_maybe_clear_active)
                if cleared:
                    runtime.config["robot_profiles"]["active"] = ""
                    if hasattr(runtime, "session_profile_metadata"):
                        runtime.session_profile_metadata = {}
                return web.json_response(
                    {"ok": True, "deleted": profile_id, "cleared_active": cleared}
                )
            except RobotProfileError as exc:
                if "does not exist" in str(exc):
                    raise web.HTTPNotFound(text=str(exc)) from exc
                raise web.HTTPBadRequest(text=str(exc)) from exc

    async def export_robot_profile(request: web.Request) -> web.Response:
        profile_id = request.match_info["profile_id"]
        try:
            payload = await asyncio.to_thread(profiles.export_archive, profile_id)
        except RobotProfileError as exc:
            raise web.HTTPNotFound(text=str(exc)) from exc
        return web.Response(body=payload, content_type="application/zip",
                            headers={"Content-Disposition": f'attachment; filename="{profile_id}.zip"'})

    app.router.add_get("/api/robot-profiles", get_robot_profiles)
    app.router.add_post("/api/robot-profiles/import", import_robot_profile)
    app.router.add_get("/api/robot-profiles/{profile_id}/export", export_robot_profile)
    app.router.add_post(
        "/api/robot-profiles/{profile_id}/activate", activate_robot_profile
    )
    app.router.add_delete(
        "/api/robot-profiles/{profile_id}", delete_robot_profile
    )
