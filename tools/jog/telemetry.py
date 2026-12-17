"""Read-only WebSocket and HTTP telemetry."""
from __future__ import annotations

from .safety import sample_positions
from typing import Any
import asyncio
import json
import threading
import time
from .session import JogSession


import aiohttp


def ws_telemetry_worker(session_info: JogSession, ros_node, bg_stop: threading.Event) -> None:
    robot_ip = session_info.robot_ip
    http_client = session_info.http_client
    args = session_info.args
    """通过中间件 WebSocket + Ownership 轮询同步实时全身/灵巧手关节角与机器人时钟。"""
    if robot_ip in ("127.0.0.1", "localhost"):
        return

    async def _loop() -> None:
        last_poll = 0.0
        while not bg_stop.is_set():
            now_s = time.monotonic()
            if now_s - last_poll >= 0.5:
                last_poll = now_s
                try:
                    snap = await asyncio.to_thread(http_client.get_ownership)
                    ros_node.apply_ownership_dict(snap)
                except Exception:
                    pass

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
                                if time.monotonic() - last_poll >= 0.5:
                                    last_poll = time.monotonic()
                                    try:
                                        snap = await asyncio.to_thread(
                                            http_client.get_ownership
                                        )
                                        ros_node.apply_ownership_dict(snap)
                                    except Exception:
                                        pass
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
                                topic = pkt.get("topic")
                                payload = pkt.get("payload")
                                if (
                                    pkt.get("kind") == "ros_message"
                                    and topic
                                    in (
                                        "/observation/joint_states",
                                        "/observation/waist/joint_states",
                                    )
                                    and isinstance(payload, dict)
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
                                elif (
                                    pkt.get("kind") == "ros_message"
                                    and topic == "/observation/hands/joint_states"
                                    and isinstance(payload, dict)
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
                                        ros_node.ingest_hand_feedback_sample(
                                            sample_positions(names, pos), stamp_ns
                                        )
                                elif (
                                    pkt.get("kind") == "ros_message"
                                    and topic == "/status/base"
                                    and isinstance(payload, dict)
                                    and isinstance(payload.get("data"), str)
                                ):
                                    ros_node.ingest_base_status_raw(payload["data"])
                                elif pkt.get("kind") == "control_ownership" and isinstance(
                                    payload, dict
                                ):
                                    ros_node.apply_ownership_dict(payload)
                    break
                except Exception:
                    continue
            if not connected:
                await asyncio.sleep(0.6)

    asyncio.run(_loop())
