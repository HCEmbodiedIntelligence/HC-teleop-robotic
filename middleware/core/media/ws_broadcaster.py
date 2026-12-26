"""WebSocket 事件广播与高频遥测合并器。"""
from __future__ import annotations

import asyncio
from collections import deque
import json
import math
from typing import Any, Awaitable, Callable

from aiohttp import web


def _json_default(obj: Any) -> Any:
    if isinstance(obj, bytes):
        return obj.decode("utf-8", errors="replace")
    if hasattr(obj, "tolist"):
        return obj.tolist()
    return str(obj)


def _sanitize_json_numbers(obj: Any) -> Any:
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: _sanitize_json_numbers(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_sanitize_json_numbers(v) for v in obj]
    if hasattr(obj, "tolist"):
        return _sanitize_json_numbers(obj.tolist())
    return obj


def _dumps_strict_json(payload: dict[str, Any]) -> str:
    try:
        return json.dumps(
            payload,
            ensure_ascii=False,
            separators=(",", ":"),
            allow_nan=False,
            default=_json_default,
        )
    except ValueError:
        return json.dumps(
            _sanitize_json_numbers(payload),
            ensure_ascii=False,
            separators=(",", ":"),
            allow_nan=False,
            default=_json_default,
        )


class WebSocketBroadcaster:
    """管理 WebSocket 连接集合，并对高频遥测做最新帧合并与背压隔离。"""

    def __init__(
        self,
        send_event: Callable[[dict[str, Any]], Awaitable[None]] | None = None,
        *,
        send_timeout: float = 0.5,
        max_queue_size: int = 256,
    ) -> None:
        self.clients: set[web.WebSocketResponse] = set()
        self._handshaking: dict[web.WebSocketResponse, deque[str]] = {}
        self._send_locks: dict[web.WebSocketResponse, asyncio.Lock] = {}
        self.pending: dict[str, dict[str, Any]] = {}
        self._state_queue: deque[dict[str, Any]] = deque()
        self._max_queue_size = max(1, int(max_queue_size))
        self._send_timeout = max(0.01, float(send_timeout))
        self._drain_task: asyncio.Task[None] | None = None
        self._send_event = send_event
        self.dropped_events = 0

    def _sender(self) -> Callable[[dict[str, Any]], Awaitable[None]]:
        return self._send_event if self._send_event is not None else self.broadcast

    def schedule(self, event: dict[str, Any]) -> None:
        """合并高频遥测/状态快照事件，并用有界队列与单工作协程发送离散事件。"""
        kind = str(event.get("kind", ""))
        key = ""
        if kind in ("vr_pose", "status"):
            key = kind
        elif kind == "ros_message":
            key = f"ros_message:{event.get('topic', '')}"
        if key:
            self.pending[key] = event
        else:
            if len(self._state_queue) >= self._max_queue_size:
                self._state_queue.popleft()
                self.dropped_events += 1
            self._state_queue.append(event)
        if self._drain_task is None or self._drain_task.done():
            self._drain_task = asyncio.create_task(self._drain_pending())

    async def _drain_pending(self) -> None:
        send = self._sender()
        while self._state_queue or self.pending:
            while self._state_queue:
                await send(self._state_queue.popleft())
            if self.pending:
                batch = tuple(self.pending.values())
                self.pending.clear()
                for event in batch:
                    await send(event)
            # send_str 可能同步完成；让出事件循环以免遥测持续回填饿死 RTP/定时器。
            await asyncio.sleep(0)

    def send_lock(self, ws: web.WebSocketResponse) -> asyncio.Lock:
        lock = self._send_locks.get(ws)
        if lock is None:
            lock = asyncio.Lock()
            self._send_locks[ws] = lock
        return lock

    async def send_json(
        self,
        ws: web.WebSocketResponse,
        payload: dict[str, Any],
        *,
        timeout: float | None = None,
    ) -> None:
        safe_payload = {k: v for k, v in payload.items() if k != "_raw"}
        eff_timeout = self._send_timeout if timeout is None else max(0.01, float(timeout))
        async with self.send_lock(ws):
            if hasattr(ws, "send_str"):
                message = _dumps_strict_json(safe_payload)
                await asyncio.wait_for(ws.send_str(message), timeout=eff_timeout)
            else:
                await asyncio.wait_for(ws.send_json(safe_payload), timeout=eff_timeout)

    async def _send_one(self, ws: web.WebSocketResponse, message: str) -> web.WebSocketResponse | None:
        try:
            async with self.send_lock(ws):
                await asyncio.wait_for(ws.send_str(message), timeout=self._send_timeout)
            return None
        except Exception:
            return ws

    async def _close_client(
        self, ws: web.WebSocketResponse, *, code: int = 1008, message: bytes = b"slow consumer"
    ) -> None:
        close_timeout = min(0.2, self._send_timeout)
        try:
            await asyncio.wait_for(ws.close(code=code, message=message), timeout=close_timeout)
        except TypeError:
            try:
                await asyncio.wait_for(ws.close(), timeout=close_timeout)
            except Exception:
                pass
        except Exception:
            pass

    def begin_handshake(self, ws: web.WebSocketResponse) -> None:
        """Register client before sending its initial snapshot, buffering discrete events."""
        self._handshaking[ws] = deque(maxlen=64)
        self._send_locks.setdefault(ws, asyncio.Lock())
        self.clients.add(ws)

    def discard(self, ws: web.WebSocketResponse) -> None:
        """Remove a client and any handshake buffer."""
        self._handshaking.pop(ws, None)
        self._send_locks.pop(ws, None)
        self.clients.discard(ws)

    async def finish_handshake(
        self, ws: web.WebSocketResponse, connected_event: dict[str, Any]
    ) -> bool:
        """Send the initial connected snapshot, then flush buffered discrete events in FIFO order."""
        safe_event = {k: v for k, v in connected_event.items() if k != "_raw"}
        try:
            connected_msg = _dumps_strict_json(safe_event)
            async with self.send_lock(ws):
                await asyncio.wait_for(ws.send_str(connected_msg), timeout=self._send_timeout)
        except asyncio.CancelledError:
            self.discard(ws)
            raise
        except Exception:
            self.discard(ws)
            await self._close_client(ws)
            return False
        buffered_ref = self._handshaking.get(ws)
        max_flush = ((buffered_ref.maxlen or 64) if buffered_ref is not None else 64) * 2
        flushed = 0
        try:
            while ws in self.clients:
                buffered = self._handshaking.get(ws)
                if not buffered or flushed >= max_flush:
                    self._handshaking.pop(ws, None)
                    return True
                msg = buffered.popleft()
                flushed += 1
                failed = await self._send_one(ws, msg)
                if failed is not None:
                    self.discard(ws)
                    await self._close_client(ws)
                    return False
        except asyncio.CancelledError:
            self.discard(ws)
            raise
        self._handshaking.pop(ws, None)
        return False

    async def broadcast(self, event: dict[str, Any]) -> None:
        clients = tuple(self.clients)
        if not clients:
            return
        safe_event = {k: v for k, v in event.items() if k != "_raw"}
        try:
            message = _dumps_strict_json(safe_event)
        except Exception:
            return
        kind = str(event.get("kind", ""))
        is_discrete = kind not in ("vr_pose", "status", "ros_message")
        send_targets: list[web.WebSocketResponse] = []
        for ws in clients:
            if ws in self._handshaking:
                if is_discrete:
                    buf = self._handshaking[ws]
                    if len(buf) >= (buf.maxlen or 64):
                        self.dropped_events += 1
                    buf.append(message)
            else:
                send_targets.append(ws)
        if not send_targets:
            return
        results = await asyncio.gather(
            *(self._send_one(ws, message) for ws in send_targets),
            return_exceptions=False,
        )
        dead = [ws for ws in results if ws is not None]
        if dead:
            for ws in dead:
                self.discard(ws)
            await asyncio.gather(
                *(self._close_client(ws) for ws in dead),
                return_exceptions=True,
            )

    async def stop(self) -> None:
        if self._drain_task is not None:
            self._drain_task.cancel()
            try:
                await self._drain_task
            except asyncio.CancelledError:
                pass
            self._drain_task = None
        self.pending.clear()
        self._state_queue.clear()

    async def close_all(
        self, *, code: int = 1001, message: bytes = b"server shutdown"
    ) -> None:
        clients = tuple(self.clients)
        self.clients.clear()
        self._handshaking.clear()
        self._send_locks.clear()
        if not clients:
            return
        await asyncio.gather(
            *(self._close_client(ws, code=code, message=message) for ws in clients),
            return_exceptions=True,
        )
