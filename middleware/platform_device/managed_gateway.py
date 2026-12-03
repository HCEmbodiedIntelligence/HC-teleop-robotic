"""Anonymous, inherited capability for the HC-supervised full-live gateway."""
import asyncio
import json
import math
import os
import socket
import time
from contextlib import suppress
from urllib.parse import urlsplit
from uuid import UUID

from middleware.platform_sessions import PlatformHTTPError, RobotPlatform

from .ssh_tunnel import device_api_socket


# SDP can be 128 KiB and JSON escapes its newlines. Capture fields also share the stream.
FRAME_LIMIT = 1024 * 1024


def managed_gateway(cfg):
    return (cfg.get("mode") == "live" and cfg.get("video_source") == "gateway"
            and "right_gripper_output" not in cfg)


async def send(writer, payload):
    data = json.dumps(payload, allow_nan=False, separators=(",", ":")).encode()
    if len(data) + 1 > FRAME_LIMIT:
        raise ValueError("managed gateway frame is too large")
    writer.write(data + b"\n")
    await writer.drain()


class GatewayClient:
    """Used only by the supervised child. No named control listener is exposed."""

    def __init__(self, fd):
        self.sock = socket.socket(fileno=fd)
        os.set_inheritable(fd, False)
        if self.sock.family != socket.AF_UNIX or self.sock.getsockname():
            raise ValueError("expected an anonymous Unix socket")
        self.next_id = 0
        self.pending = {}
        self.reader_task = self.writer = None

    async def __aenter__(self):
        reader, self.writer = await asyncio.open_connection(sock=self.sock, limit=FRAME_LIMIT)
        self.reader_task = asyncio.create_task(self.read_responses(reader))
        return self

    async def __aexit__(self, *exc):
        if self.writer:
            self.writer.close()
        if self.reader_task:
            await asyncio.gather(self.reader_task, return_exceptions=True)

    async def read_responses(self, reader):
        try:
            while line := await reader.readline():
                response = json.loads(line)
                future = self.pending.get(response["id"])
                if not future or future.done():
                    continue
                if "http_status" in response:
                    future.set_exception(PlatformHTTPError(response["http_status"]))
                elif "error" in response:
                    future.set_exception(RuntimeError(response["error"]))
                else:
                    future.set_result(response["result"])
        finally:
            self.writer.close()
            for future in self.pending.values():
                if not future.done():
                    future.set_exception(ConnectionError("managed gateway disconnected"))

    async def request(self, op, **args):
        if self.writer is None or self.writer.is_closing():
            raise ConnectionError("managed gateway disconnected")
        self.next_id += 1
        rid = self.next_id
        future = self.pending[rid] = asyncio.get_running_loop().create_future()
        try:
            await send(self.writer, dict(id=rid, op=op, args=args))
            return await future
        finally:
            self.pending.pop(rid, None)

    async def sync(self, instance_id, name, **fields):
        return await self.request("sync", instance_id=instance_id, fields=fields)

    async def operator_button(self, session_id, button, edge, seq, deadline):
        result = await self.request("button", session_id=session_id, button=button, edge=edge,
                                    seq=seq, deadline=deadline)
        return tuple(result)


class ManagedGateway:
    """The parent owns the authenticated rendezvous and the local recovery authority."""

    def __init__(self, cfg, runtime):
        self.cfg, self.runtime = cfg, runtime
        self.instance = self.sid = None
        self.answered = False
        self.expires = 0.
        self.confirmed = 0.
        self.generation = 0
        self.sequences, self.held = {}, {}
        self.expiry_timer = self.task = None
        self.https = urlsplit(cfg["base_url"]).scheme == "https"
        self.sync_lock = asyncio.Lock()

    def revoke(self):
        was_live = self.expires > 0
        self.expires = 0.
        self.generation += 1
        self.sequences.clear()
        self.held.clear()
        if self.expiry_timer:
            self.expiry_timer.cancel()
            self.expiry_timer = None
        if was_live:
            from middleware.core.control.safety_controller import SafetyController

            SafetyController.revoke_operator_button(self.runtime)
        if was_live and self.runtime.vr and self.runtime.vr.status().get("active_peer") == "127.0.0.2":
            self.runtime._on_vr_timeout("platform operator lease lost")

    def record(self, fields, reply, sent):
        sid = reply.get("session_id")
        if self.sid != sid or fields.get("release"):
            self.revoke()
            self.sid, self.answered = sid, False
        if not sid or fields.get("release"):
            return
        if fields.get("session_id") == sid and fields.get("answer"):
            self.answered = True
        ttl = reply.get("lease_remaining_ms")
        if not self.https or not self.answered or type(ttl) is not int or ttl <= 0:
            self.revoke()
            return
        expires = sent + min(4., ttl / 1000)
        if time.monotonic() >= expires:
            self.revoke()
            return
        if self.expiry_timer:
            self.expiry_timer.cancel()
        self.expires, self.confirmed = expires, sent
        self.expiry_timer = asyncio.get_running_loop().call_later(expires - time.monotonic(), self.revoke)

    async def sync(self, platform, instance_id, fields):
        instance = str(UUID(instance_id))
        if self.instance is None:
            self.instance = instance
        if instance != self.instance:
            raise ValueError("managed gateway instance changed")
        async with self.sync_lock:
            if fields.get("release"):
                self.revoke()
            sent = time.monotonic()
            try:
                reply = await platform.sync(instance, self.cfg["name"], **fields)
                self.record(fields, reply, sent)
                return reply
            except BaseException:
                # Transport, TLS and conflict failures cannot extend a proof.
                self.revoke()
                raise

    async def button(self, session_id, button, edge, seq, deadline):
        now = time.monotonic()
        if (not self.sid or session_id != self.sid or now >= self.expires
                or type(deadline) not in (float, int) or not math.isfinite(deadline)
                or not now < deadline <= now + self.cfg["max_lag_ms"] / 1000
                or button not in ("A", "B") or edge not in ("up", "down")
                or type(seq) is not int or not 0 <= seq < 2**53
                or seq <= self.sequences.get(button, -1)):
            return False, "No fresh matching lease or button edge"
        self.sequences[button] = seq
        previous = self.held.get(button)
        self.held[button] = edge == "down"
        if edge == "up":
            return True, ""
        if previous is not False or (button == "A" and self.held.get("B") is True):
            return False, "Fresh release required before press"
        generation = self.generation
        def authorized():
            return (generation == self.generation and session_id == self.sid
                    and time.monotonic() < self.expires)
        from middleware.core.control.safety_controller import SafetyController
        return await asyncio.to_thread(SafetyController.operator_button, self.runtime,
                                       button, deadline, authorized,
                                       earliest=deadline - self.cfg["max_lag_ms"] / 1000)

    def start(self):
        parent, child = socket.socketpair()
        self.task = asyncio.create_task(self.serve(parent))
        return child

    async def close(self):
        if self.task:
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
            self.task = None

    async def serve(self, sock):
        from .agent import credential
        reader, writer = await asyncio.open_connection(sock=sock, limit=FRAME_LIMIT)
        jobs = set()
        async def dispatch(platform, msg):
            rid = msg["id"]
            try:
                if msg["op"] == "sync":
                    value = await self.sync(platform, **msg["args"])
                elif msg["op"] == "button":
                    value = await self.button(**msg["args"])
                else:
                    raise ValueError("unsupported managed gateway request")
                response = dict(id=rid, result=value)
            except PlatformHTTPError as exc:
                response = dict(id=rid, http_status=exc.status)
            except Exception as exc:
                # Neither credentials nor the command payload belong in IPC diagnostics.
                response = dict(id=rid, error=type(exc).__name__)
            with suppress(ConnectionError, OSError):
                await send(writer, response)

        try:
            async with device_api_socket(self.cfg) as path:
                async with RobotPlatform(self.cfg["base_url"], credential(self.cfg),
                                         api_unix_socket=path, api_ca_file=self.cfg.get("api_ca_file")) as platform:
                    while line := await reader.readline():
                        msg = json.loads(line)
                        if len(jobs) >= 16:
                            raise ValueError("too many pending gateway requests")
                        task = asyncio.create_task(dispatch(platform, msg))
                        jobs.add(task)
                        task.add_done_callback(jobs.discard)
        finally:
            self.revoke()
            self.sid, self.answered = None, False
            for task in jobs:
                task.cancel()
            await asyncio.gather(*jobs, return_exceptions=True)
            writer.close()
            with suppress(ConnectionError):
                await writer.wait_closed()
