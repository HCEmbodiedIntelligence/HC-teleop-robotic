import ssl
import subprocess
import tempfile
import unittest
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
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            ca_file, server_tls = make_ip_certificate(root)
            local = {"local_robot_id": "test"}
            token = "hcri_local_test"
            calls = []
            redirect = False

            async def device(request):
                calls.append(request.path)
                if redirect:
                    return web.Response(status=307, headers={"Location": "/unexpected"})
                if request.path.endswith(":redeem"):
                    self.assertNotIn("Authorization", request.headers)
                    return web.json_response(dict(local_robot=local, token=token, robot_id="id"))
                self.assertEqual(request.headers["Authorization"], "Bearer " + token)
                return web.json_response({"robot_id": "id"})

            app = web.Application()
            app.router.add_route("*", "/{path:.*}", device)
            runner = web.AppRunner(app)
            await runner.setup()
            try:
                await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=server_tls).start()
                port = runner.addresses[0][1]
                base = f"https://127.0.0.1:{port}"
                cfg = dict(name="test", base_url=base, api_ca_file=str(ca_file),
                           token_file=str(root / "device.token"))
                link = base + "/#robot-connect=" + "a" * 48
                secure = device_api_tls(base, str(ca_file))
                self.assertTrue(secure.check_hostname)
                self.assertEqual(secure.verify_mode, ssl.CERT_REQUIRED)
                system = set(ssl.create_default_context().get_ca_certs(binary_form=True))
                self.assertTrue(system <= set(secure.get_ca_certs(binary_form=True)))
                with self.assertRaises(ValueError):
                    device_api_tls("http://127.0.0.1", str(ca_file))

                async with RobotPlatform(base, token) as untrusted:
                    with self.assertRaises(aiohttp.ClientConnectorCertificateError):
                        await untrusted.identity()
                async with RobotPlatform(f"https://localhost:{port}", token,
                                         api_ca_file=str(ca_file)) as mismatched:
                    with self.assertRaises(aiohttp.ClientConnectorCertificateError):
                        await mismatched.identity()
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
