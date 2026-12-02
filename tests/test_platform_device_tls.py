import asyncio
import ssl
import subprocess
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

import aiohttp
from aiohttp import web

from middleware.platform_device.agent import Agent
from middleware.platform_device.enroll import enroll
from middleware.platform_device.sink import Observe
from middleware.platform_sessions import PlatformHTTPError, RobotPlatform, device_api_tls


def make_ip_certificate(directory):
    # Ephemeral test CA and IP-only server certificate. No private key is used by the client.
    def openssl(*args):
        subprocess.run(["openssl", *args], cwd=directory, check=True, capture_output=True)

    key = ["-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:prime256v1", "-nodes"]
    openssl("req", "-new", "-x509", *key, "-days", "1", "-subj", "/CN=Test Device CA",
            "-addext", "basicConstraints=critical,CA:TRUE", "-keyout", "ca.key", "-out", "ca.pem")
    openssl("req", "-new", *key, "-subj", "/CN=Device API fixture",
            "-keyout", "server.key", "-out", "server.csr")
    (directory / "extensions").write_text(
        "basicConstraints=critical,CA:FALSE\nextendedKeyUsage=serverAuth\nsubjectAltName=IP:127.0.0.1\n")
    openssl("x509", "-req", "-in", "server.csr", "-CA", "ca.pem", "-CAkey", "ca.key", "-CAcreateserial",
            "-days", "1", "-extfile", "extensions", "-out", "server.pem")
    server = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    server.load_cert_chain(directory / "server.pem", directory / "server.key")
    return directory / "ca.pem", server


class DeviceTLSIntegrationTests(unittest.IsolatedAsyncioTestCase):
    async def test_ip_san_enrollment_identity_and_lease_use_only_device_trust(self):
        await self.exercise_device_api(unix_socket=False)

    async def test_enrollment_identity_and_lease_over_verified_tls_on_unix_socket(self):
        await self.exercise_device_api(unix_socket=True)

    async def exercise_device_api(self, unix_socket):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            ca_file, server_tls = make_ip_certificate(root)
            local = {"local_robot_id": "test"}
            token = "hcri_local_test"
            calls = []
            redirect = False

            async def device(request):
                self.assertTrue(request.secure)
                self.assertEqual(request.host, base.removeprefix("https://"))
                calls.append(request.path)
                if redirect:
                    return web.Response(status=307, headers={"Location": "/unexpected"})
                if request.path.endswith(":redeem"):
                    self.assertNotIn("Authorization", request.headers)
                    payload = await request.json()
                    self.assertEqual(payload["local_robot"], local)
                    self.assertEqual(payload["ticket"], "a" * 48)
                    return web.json_response(dict(local_robot=local, token=token, robot_id="id"))
                self.assertEqual(request.headers["Authorization"], "Bearer " + token)
                if request.path.endswith("/sync"):
                    payload = await request.json()
                    self.assertEqual(payload["name"], "test")
                    if payload.get("release"):
                        self.assertEqual(payload["session_id"], "fixture")
                return web.json_response({"robot_id": "id"})

            app = web.Application()
            app.router.add_route("*", "/{path:.*}", device)
            runner = web.AppRunner(app)
            await runner.setup()
            try:
                transport = {}
                if unix_socket:
                    path = str(root / "device.sock")
                    await web.UnixSite(runner, path, ssl_context=server_tls).start()
                    port = 1  # The logical HTTPS origin has no TCP listener.
                    transport["api_unix_socket"] = path
                    cert_error = ssl.SSLCertVerificationError
                else:
                    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=server_tls).start()
                    port = runner.addresses[0][1]
                    cert_error = aiohttp.ClientConnectorCertificateError
                base = f"https://127.0.0.1:{port}"
                cfg = dict(name="test", base_url=base, api_ca_file=str(ca_file),
                           token_file=str(root / "device.token"), **transport)
                link = base + "/#robot-connect=" + "a" * 48
                secure = device_api_tls(base, str(ca_file))
                self.assertTrue(secure.check_hostname)
                self.assertEqual(secure.verify_mode, ssl.CERT_REQUIRED)
                system = set(ssl.create_default_context().get_ca_certs(binary_form=True))
                self.assertTrue(system <= set(secure.get_ca_certs(binary_form=True)))
                with self.assertRaises(ValueError):
                    device_api_tls("http://127.0.0.1", str(ca_file))

                async with RobotPlatform(base, token, **transport) as untrusted:
                    with self.assertRaises(cert_error):
                        await untrusted.identity()
                async with RobotPlatform(f"https://localhost:{port}", token,
                                         api_ca_file=str(ca_file), **transport) as mismatched:
                    with self.assertRaises(cert_error):
                        await mismatched.identity()
                if unix_socket:
                    other = root / "other"
                    other.mkdir()
                    other_ca, _ = make_ip_certificate(other)
                    with self.assertRaises(cert_error):
                        await enroll({**cfg, "api_ca_file": str(other_ca)}, local, link)
                    wrong_base = f"https://127.0.0.2:{port}"
                    wrong_link = link.replace(base, wrong_base)
                    with self.assertRaises(cert_error):
                        await enroll({**cfg, "base_url": wrong_base}, local, wrong_link)
                    self.assertFalse(Path(cfg["token_file"]).exists())
                self.assertFalse(calls)
                self.assertEqual(await enroll(cfg, local, link), "id")
                agent = Agent(cfg, None, Observe())
                async with agent.platform:
                    self.assertEqual((await agent.platform.identity())["robot_id"], "id")
                    self.assertEqual((await agent.sync())["robot_id"], "id")
                    self.assertEqual((await agent.sync(session_id="fixture", release=True))["robot_id"], "id")
                    redirect = True
                    with self.assertRaises(PlatformHTTPError) as blocked:
                        await agent.platform.identity()
                    self.assertEqual(blocked.exception.status, 307)
                    with self.assertRaisesRegex(ValueError, "307"):
                        await enroll(cfg, local, link)
                self.assertNotIn("/unexpected", calls)
            finally:
                await runner.cleanup()

    async def test_plain_unix_listener_only_receives_a_tls_client_hello(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = str(root / "plain.sock")
            messages = []

            async def plain(reader, writer):
                messages.append(await reader.read(8192))
                writer.close()
                await writer.wait_closed()

            server = await asyncio.start_unix_server(plain, path)
            async with server:
                token = "hcri_must_remain_encrypted"
                async with RobotPlatform("https://127.0.0.1:1", token, api_unix_socket=path) as robot:
                    with self.assertRaises((ssl.SSLError, ConnectionError)):
                        await robot.sync("sample", "test")
            self.assertEqual(len(messages), 1)
            self.assertTrue(messages[0].startswith(b"\x16\x03"))
            self.assertNotIn(token.encode(), messages[0])

    async def test_cancel_interrupts_pending_unix_tls_handshake(self):
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / "wait.sock")
            client_hello = asyncio.Event()
            disconnected = asyncio.Event()

            async def wait_for_close(reader, writer):
                await reader.read(8192)
                client_hello.set()
                try:
                    await reader.read()
                finally:
                    writer.close()
                    await writer.wait_closed()
                    disconnected.set()

            server = await asyncio.start_unix_server(wait_for_close, path)
            async with server:
                async with RobotPlatform("https://127.0.0.1:1", "test", api_unix_socket=path) as robot:
                    identity = asyncio.create_task(robot.identity())
                    await asyncio.wait_for(client_hello.wait(), 1)
                    identity.cancel()
                    with self.assertRaises(asyncio.CancelledError):
                        await identity
                    await asyncio.wait_for(disconnected.wait(), 1)

    async def test_device_agent_recovers_after_real_unix_tls_heartbeat_deadline(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            ca, tls = make_ip_certificate(root)
            path = str(root / "device.sock")
            calls = []
            recovered = asyncio.Event()
            finish_delayed = asyncio.Event()

            async def heartbeat(request):
                self.assertTrue(request.secure)
                calls.append(await request.json())
                if len(calls) == 1:
                    await finish_delayed.wait()
                else:
                    recovered.set()
                return web.json_response({})

            app = web.Application()
            app.router.add_post("/api/v1/robot-ingest/teleoperation/sync", heartbeat)
            runner = web.AppRunner(app)
            await runner.setup()
            try:
                await web.UnixSite(runner, path, ssl_context=tls).start()
                cfg = dict(name="test", base_url="https://127.0.0.1:1",
                           api_ca_file=str(ca), api_unix_socket=path)
                with patch.dict("os.environ", HC_TELEOP_ROBOT_TOKEN="fixture"):
                    agent = Agent(cfg, None, Observe())
                job = asyncio.create_task(agent.run())
                try:
                    await asyncio.wait_for(recovered.wait(), 8)
                    self.assertEqual({item["instance_id"] for item in calls}, {agent.instance})
                    self.assertFalse(job.done())
                finally:
                    finish_delayed.set()
                    job.cancel()
                    with self.assertRaises(asyncio.CancelledError):
                        await job
            finally:
                await runner.cleanup()

    async def test_cancellation_at_worker_completion_wins_over_response(self):
        # Explicitly reproduce the Python 3.10 wait_for completion/cancel race.
        async def finish(*args):
            asyncio.get_running_loop().call_soon(request.cancel)
            return 200, {"robot_id": "fixture"}

        async with RobotPlatform("https://127.0.0.1:1", "fixture", api_unix_socket="/unused.sock") as robot:
            with patch("middleware.platform_sessions.asyncio.to_thread", finish):
                request = asyncio.create_task(robot.identity())
                with self.assertRaises(asyncio.CancelledError):
                    await asyncio.wait_for(request, timeout=1)
