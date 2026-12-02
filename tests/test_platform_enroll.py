import tempfile
import unittest
from pathlib import Path

from aiohttp import web

from middleware.platform_device.enroll import enroll


class EnrollmentTests(unittest.IsolatedAsyncioTestCase):
    async def test_tunnel_claim_retry_preserves_secret_and_device_identity(self):
        claims = []
        local = {"local_robot_id": "realman-local"}
        ticket = "a" * 64
        issued = "hcri_unit-test-result"
        trusted = "https://trusted.example"

        async def redeem(request):
            self.assertNotIn("Authorization", request.headers)
            claims.append(await request.json())
            if len(claims) == 1:
                return web.Response(status=503)
            return web.json_response({"local_robot": local, "robot_id": "robot", "token": issued})

        app = web.Application()
        app.router.add_post("/api/v1/robot-ingest/connections:redeem", redeem)
        runner = web.AppRunner(app)
        await runner.setup()
        try:
            with tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                token_path = root / "device.token"
                token_path.write_text("previous-device-token")
                sock = str(root / "forward.sock")
                cfg = dict(base_url="http://127.0.0.1", enrollment_origin=trusted,
                           token_file=str(token_path), api_unix_socket=sock)
                await web.UnixSite(runner, sock).start()
                with self.assertRaisesRegex(ValueError, "origin"):
                    await enroll(cfg, local, "https://untrusted.example/#robot-connect=" + ticket)
                self.assertFalse(claims)
                link = trusted + "/#robot-connect=" + ticket
                with self.assertRaisesRegex(ValueError, "503"):
                    await enroll(cfg, local, link)
                self.assertEqual(token_path.read_text(), "previous-device-token")
                result = await enroll(cfg, local, link)
                self.assertEqual(result, "robot")
                self.assertEqual(len(claims), 2)
                self.assertEqual(claims[0], claims[1])
                self.assertEqual(claims[0]["ticket"], ticket)
                self.assertEqual(token_path.read_text(), issued)
                self.assertEqual(token_path.stat().st_mode & 0o777, 0o600)
                for file in root.iterdir():
                    if file.is_file():
                        self.assertNotIn(ticket, file.read_text())
        finally:
            await runner.cleanup()
