"""Async clients for the HC v1 robot/session API, independent of ROS, VR and WebRTC.

Both clients manage their request transport inside an async context manager.
An operator (GUI or policy actor) reserves a device, posts its SDP offer and
polls sync() within the platform lease until it releases the device in finally.
Use the same request_id and revision when retrying a capture command.
"""

import asyncio
from contextlib import asynccontextmanager, closing, suppress
from http.client import HTTPSConnection, HTTPException
import json
import socket
import ssl
from threading import Event
from pathlib import Path
from urllib.parse import quote, urlencode, urlsplit

import aiohttp


def platform_url(value: str) -> str:
    base = value.rstrip("/")
    url = urlsplit(base)
    loopback = url.scheme == "http" and url.hostname in {
        "localhost",
        "127.0.0.1",
        "::1",
    }
    if (
        not url.hostname
        or (url.scheme != "https" and not loopback)
        or url.username is not None
        or url.password is not None
        or url.query
        or url.fragment
    ):
        raise ValueError("base_url must be an HTTPS API origin or loopback test server")
    return base


def check_device_socket(base_url, api_unix_socket):
    if api_unix_socket is not None:
        # Plain HTTP is still restricted to loopback by platform_url. HTTPS
        # verifies the URL host even though the transport is a local socket.
        platform_url(base_url)
        if not isinstance(api_unix_socket, str) or not Path(api_unix_socket).is_absolute():
            raise ValueError("api_unix_socket must be an absolute socket path")


def device_api_tls(base_url: str, api_ca_file: str | None):
    if api_ca_file is None:
        return True  # aiohttp's regular system trust store
    if urlsplit(base_url).scheme != "https":
        raise ValueError("api_ca_file requires an HTTPS device API")
    if not isinstance(api_ca_file, str) or not api_ca_file.strip():
        raise ValueError("api_ca_file must name a CA certificate file")
    context = ssl.create_default_context()
    context.load_verify_locations(cafile=str(Path(api_ca_file).expanduser()))
    return context


class _UnixHTTPSConnection(HTTPSConnection):
    """Use HTTP/1.1 over verified TLS to a single configured Unix endpoint."""

    def __init__(self, url, path, context, timeout):
        super().__init__(url.hostname, port=url.port, timeout=timeout, context=context)
        self.socket_path = path
        self.tls_context = context
        self.cancelled = Event()
        self.tls_socket = None

    def connect(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            if self.cancelled.is_set():
                raise OSError("device HTTPS request cancelled")
            self.sock.settimeout(self.timeout)
            self.sock.connect(self.socket_path)
            self.sock = self.tls_context.wrap_socket(
                self.sock, server_hostname=self.host, do_handshake_on_connect=False
            )
            if self.cancelled.is_set():
                raise OSError("device HTTPS request cancelled")
            self.tls_socket = self.sock
            self.sock.do_handshake()
        except BaseException:
            self.close()
            raise

    def cancel(self):
        # Stop a queued worker before it connects and interrupt a live TLS read.
        self.cancelled.set()
        # HTTPConnection may transfer ownership to the response for a close-delimited body.
        sock = self.tls_socket or self.sock
        if sock is not None:
            with suppress(OSError):
                sock.shutdown(socket.SHUT_RDWR)


@asynccontextmanager
async def api_json_session(base, unix_socket, tls, *, timeout, headers=None):
    """Yield a JSON request function pinned to the API origin, with no redirects."""
    origin = urlsplit(base)
    if unix_socket and origin.scheme == "https":
        # stdlib connections are confined to one request/thread. The poll loop
        # never replays a POST to recover a stale or interrupted connection.
        context = ssl.create_default_context() if tls is True else tls

        def send(conn, method, path, body, params):
            url = urlsplit(base + path)
            target = url.path + ("?" + urlencode(params, doseq=True) if params else "")
            content = None if body is None else json.dumps(body).encode()
            request_headers = dict(headers or {})
            if body is not None:
                request_headers["Content-Type"] = "application/json"
            with closing(conn):
                conn.request(method, target, body=content, headers=request_headers)
                with conn.getresponse() as response:
                    status = response.status
                    value = json.load(response) if 200 <= status < 300 and status != 204 else None
                    return status, value

        async def request(method, path, *, body=None, params=None):
            conn = _UnixHTTPSConnection(origin, unix_socket, context, timeout)
            job = asyncio.create_task(asyncio.to_thread(send, conn, method, path, body, params))
            try:
                # On Python 3.10 wait_for can swallow outer cancellation when the
                # worker completes in the same event-loop turn (including shutdown).
                done, _ = await asyncio.wait((job,), timeout=timeout)
                if not done:
                    raise asyncio.TimeoutError("device HTTPS request timed out")
                return job.result()
            except (asyncio.CancelledError, asyncio.TimeoutError):
                conn.cancel()
                job.cancel()
                await asyncio.gather(job, return_exceptions=True)
                raise
            except HTTPException as exc:
                raise aiohttp.ClientConnectionError("device HTTPS response interrupted") from exc

        yield request
    else:
        connector = aiohttp.UnixConnector(path=unix_socket) if unix_socket else None
        async with aiohttp.ClientSession(headers=headers, timeout=aiohttp.ClientTimeout(total=timeout),
                                         connector=connector) as http:
            async def request(method, path, *, body=None, params=None):
                async with http.request(method, base + path, json=body, params=params,
                                        allow_redirects=False, ssl=tls) as response:
                    status = response.status
                    value = await response.json() if 200 <= status < 300 and status != 204 else None
                    return status, value

            yield request


def _segment(value: str) -> str:
    if not value or value in {".", ".."} or "/" in value or "\\" in value:
        raise ValueError("expected one non-empty platform identifier")
    return quote(value, safe="")


class PlatformHTTPError(RuntimeError):
    def __init__(self, status: int):
        self.status = status
        super().__init__(f"platform session API returned HTTP {status}")


class _PlatformClient:
    def __init__(self, base_url: str, token: str, *, api_unix_socket: str | None = None,
                 api_ca_file: str | None = None):
        self._base = platform_url(base_url) + "/api/v1"
        check_device_socket(self._base, api_unix_socket)
        self._socket = api_unix_socket
        self._tls = device_api_tls(self._base, api_ca_file)
        if not token or not token.strip():
            raise ValueError("a platform bearer token is required")
        self._headers = {"Authorization": "Bearer " + token}
        self._http = None

    async def __aenter__(self):
        if self._http is not None:
            raise RuntimeError("platform client is already open")
        self._session = api_json_session(self._base, self._socket, self._tls,
                                         timeout=3, headers=self._headers)
        self._http = await self._session.__aenter__()
        return self

    async def __aexit__(self, *exc):
        await self._session.__aexit__(*exc)
        self._http = None

    async def _request(self, method, path, *, body=None, params=None):
        if self._http is None:
            raise RuntimeError("open the platform client with async with")
        status, value = await self._http(method, path, body=body, params=params)
        if not 200 <= status < 300:
            raise PlatformHTTPError(status)
        return value


class RobotPlatform(_PlatformClient):
    """Robot identity is derived from its credential by the platform."""

    async def identity(self) -> dict:
        return await self._request("GET", "/robot-ingest/me")

    async def sync(self, instance_id: str, name: str, **fields) -> dict:
        return await self._request(
            "POST",
            "/robot-ingest/teleoperation/sync",
            body=dict(instance_id=instance_id, name=name, **fields),
        )


class OperatorPlatform(_PlatformClient):
    """Organization-scoped discovery, signaling, leases and task-bound capture."""

    def __init__(self, base_url: str, token: str, organization_id: str):
        super().__init__(base_url, token)
        self._robots = (
            f"/organizations/{_segment(organization_id)}/teleoperation/robots"
        )
        self._headers["X-Organization-Id"] = organization_id

    def _robot(self, robot_id):
        return self._robots + "/" + _segment(robot_id)

    async def robots(self) -> list:
        return await self._request("GET", self._robots)

    async def reserve(self, robot_id: str) -> dict:
        return await self._request("POST", self._robot(robot_id) + "/sessions")

    async def sync(
        self, robot_id: str, session_id: str, offer: str | None = None
    ) -> dict:
        path = self._robot(robot_id) + "/sessions/" + _segment(session_id) + "/sync"
        return await self._request(
            "POST", path, body={} if offer is None else {"offer": offer}
        )

    async def release(self, robot_id: str, session_id: str) -> None:
        path = self._robot(robot_id) + "/sessions/" + _segment(session_id)
        await self._request("DELETE", path)

    async def capture_state(self, robot_id: str, project_id: str) -> dict:
        return await self._request(
            "GET", self._robot(robot_id) + "/capture", params={"project_id": project_id}
        )

    async def command_capture(
        self,
        robot_id: str,
        *,
        session_id: str,
        project_id: str,
        task_id: str,
        action: str,
        revision: int,
        request_id: str,
    ) -> dict:
        return await self._request(
            "POST",
            self._robot(robot_id) + "/capture",
            body={
                "session_id": session_id,
                "project_id": project_id,
                "task_id": task_id,
                "action": action,
                "revision": revision,
                "request_id": request_id,
            },
        )
