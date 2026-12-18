"""Read-only WebSocket and HTTP telemetry."""
from __future__ import annotations

import asyncio
from contextlib import suppress
import json
import threading
import time
from types import SimpleNamespace
from typing import Any

import aiohttp

from .safety import sample_positions
from .session import JogSession

OWNERSHIP_POLL_INTERVAL_S = 0.15


def ws_telemetry_worker(session_info: JogSession, ros_node, bg_stop: threading.Event) -> None:
    robot_ip = session_info.robot_ip
    http_client = session_info.http_client
    args = session_info.args
    if robot_ip in ("127.0.0.1", "localhost"):
        return

    async def _poll_ownership() -> None:
        last_safety_poll = 0.0
        while not bg_stop.is_set():
            t0 = time.monotonic()
            try:
                snap = await asyncio.to_thread(http_client.get_ownership)
                ros_node.apply_ownership_dict(snap)
            except Exception:
                pass
            safety_fn = getattr(http_client, "get_safety_snapshot", None)
            ingest_safety = getattr(ros_node, "ingest_safety_state", None)
            if callable(safety_fn) and callable(ingest_safety):
                cur_safety = getattr(ros_node, "safety_stop_active", None)
                hw_ready = bool(session_info.engine.hardware_ready)
                if (cur_safety is None or not hw_ready) and (t0 - last_safety_poll >= 1.5):
                    last_safety_poll = t0
                    try:
                        s_snap = await asyncio.to_thread(safety_fn)
                        if isinstance(s_snap, dict) and s_snap.get("safety_stop_active") is not None:
                            ingest_safety(bool(s_snap["safety_stop_active"]))
                    except Exception:
                        pass
            deadline = t0 + OWNERSHIP_POLL_INTERVAL_S
            while not bg_stop.is_set():
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                await asyncio.sleep(min(0.05, rem))

    async def _loop() -> None:
        poll_task = asyncio.create_task(_poll_ownership())
        try:
            while not bg_stop.is_set():
                schemes = (
                    [("wss" if http_client.scheme == "https" else "ws", http_client.scheme)]
                    if http_client._scheme
                    else [("ws", "http"), ("wss", "https")]
                )
                connected = False
                for ws_scheme, http_scheme in schemes:
                    if bg_stop.is_set():
                        return
                    ws_url = f"{ws_scheme}://{robot_ip}:{args.http_port}/ws"
                    headers = {"Origin": f"{http_scheme}://{robot_ip}:{args.http_port}"}
                    cookie = http_client.cookie_header()
                    if cookie:
                        headers["Cookie"] = cookie
                    ssl_arg: Any = http_client.ssl_context if ws_scheme == "wss" else False
                    try:
                        async with aiohttp.ClientSession() as session:
                            async with session.ws_connect(
                                ws_url,
                                headers=headers,
                                ssl=ssl_arg,
                                heartbeat=5.0,
                                timeout=2.5,
                            ) as ws:
                                connected = True
                                while not bg_stop.is_set():
                                    try:
                                        msg = await asyncio.wait_for(ws.receive(), timeout=0.25)
                                    except asyncio.TimeoutError:
                                        continue
                                    if msg.type in (
                                        aiohttp.WSMsgType.CLOSED,
                                        aiohttp.WSMsgType.ERROR,
                                    ):
                                        break
                                    if msg.type != aiohttp.WSMsgType.TEXT:
                                        continue
                                    try:
                                        pkt = json.loads(msg.data)
                                    except ValueError:
                                        continue
                                    if not isinstance(pkt, dict):
                                        continue
                                    topic = pkt.get("topic")
                                    payload = pkt.get("payload")
                                    if pkt.get("kind") == "ros_message" and isinstance(
                                        payload, dict
                                    ):
                                        if topic in (
                                            "/observation/joint_states",
                                            "/observation/waist/joint_states",
                                        ):
                                            names = payload.get("name") or []
                                            pos = payload.get("position") or []
                                            if len(names) == len(pos) and names:
                                                hdr = payload.get("header") or {}
                                                st = hdr.get("stamp") or {}
                                                stamp_ns = (
                                                    int(st.get("sec") or 0) * 1_000_000_000
                                                    + int(st.get("nanosec") or 0)
                                                )
                                                ros_node.ingest_feedback_sample(
                                                    sample_positions(names, pos), stamp_ns, "WS"
                                                )
                                        elif topic == "/observation/hands/joint_states":
                                            names = payload.get("name") or []
                                            pos = payload.get("position") or []
                                            if len(names) == len(pos) and names:
                                                hdr = payload.get("header") or {}
                                                st = hdr.get("stamp") or {}
                                                stamp_ns = (
                                                    int(st.get("sec") or 0) * 1_000_000_000
                                                    + int(st.get("nanosec") or 0)
                                                )
                                                ros_node.ingest_hand_feedback_sample(
                                                    sample_positions(names, pos), stamp_ns
                                                )
                                        elif topic == "/status/base" and isinstance(
                                            payload.get("data"), str
                                        ):
                                            ros_node.ingest_base_status_raw(payload["data"])
                                        elif topic == "/status/arms/drag" and isinstance(
                                            payload.get("data"), str
                                        ):
                                            ingest_drag = getattr(
                                                ros_node, "ingest_drag_status_raw", None
                                            )
                                            if callable(ingest_drag):
                                                ingest_drag(payload["data"])
                                        elif topic == "/status/hardware/ready" and isinstance(
                                            payload.get("data"), bool
                                        ):
                                            ingest_fn = getattr(
                                                ros_node, "ingest_hardware_ready", None
                                            )
                                            if callable(ingest_fn):
                                                ingest_fn(payload["data"])
                                            else:
                                                on_hw = getattr(ros_node, "_on_hw_ready", None)
                                                if callable(on_hw):
                                                    on_hw(SimpleNamespace(data=payload["data"]))
                                        elif topic == "/status/control/ownership" and isinstance(
                                            payload.get("data"), str
                                        ):
                                            try:
                                                own_data = json.loads(payload["data"])
                                            except ValueError:
                                                own_data = None
                                            if isinstance(own_data, dict):
                                                ros_node.apply_ownership_dict(own_data)
                                    elif pkt.get("kind") == "control_ownership" and isinstance(
                                        payload, dict
                                    ):
                                        ros_node.apply_ownership_dict(payload)
                                    elif pkt.get("kind") in ("safety_stop", "safety_resume"):
                                        ingest_safety = getattr(ros_node, "ingest_safety_state", None)
                                        if callable(ingest_safety):
                                            reason = (
                                                str(payload.get("reason") or "")
                                                if isinstance(payload, dict)
                                                else ""
                                            )
                                            ingest_safety(pkt.get("kind") == "safety_stop", reason)
                        break
                    except Exception:
                        continue
                if not connected:
                    for _ in range(12):
                        if bg_stop.is_set():
                            break
                        await asyncio.sleep(0.05)
        finally:
            poll_task.cancel()
            with suppress(asyncio.CancelledError):
                await poll_task

    asyncio.run(_loop())
