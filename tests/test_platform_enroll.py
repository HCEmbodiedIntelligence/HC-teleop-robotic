import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

from aiohttp import web

from middleware.platform_device.enroll import enroll, main


class EnrollmentTests(unittest.IsolatedAsyncioTestCase):
    async def test_tunnel_claim_retry_preserves_secret_and_device_identity(self):
        claims = []
        local = {"local_robot_id": "serial-label", "profile_id": "HC_REALMAN"}
        ticket = "a" * 64
        issued = "hcri_unit-test-result"
        trusted = "https://trusted.example"

        async def redeem(request):
            self.assertNotIn("Authorization", request.headers)
            claims.append(await request.json())
            if len(claims) == 1:
                return web.Response(status=503)
            if len(claims) == 2:
                return web.json_response({"local_robot": {**local, "profile_id": "different"},
                                          "robot_id": "robot", "token": issued})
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
                path = root / "live.json"
                original = {**cfg, "robot_profile": "old_profile", "name": "display-only",
                            "mode": "live", "video_source": "gateway", "motion_install": "/local/overlay"}
                path.write_text(json.dumps(original))
                await web.UnixSite(runner, sock).start()
                with self.assertRaisesRegex(ValueError, "origin"):
                    await enroll(cfg, local, "https://untrusted.example/#robot-connect=" + ticket)
                self.assertFalse(claims)
                link = trusted + "/#robot-connect=" + ticket
                with self.assertRaisesRegex(ValueError, "503"):
                    await enroll(cfg, local, link, config_path=path)
                self.assertEqual(token_path.read_text(), "previous-device-token")
                self.assertEqual(json.loads(path.read_text()), original)
                with self.assertRaisesRegex(ValueError, "invalid device identity"):
                    await enroll(cfg, local, link, config_path=path)
                self.assertEqual(token_path.read_text(), "previous-device-token")
                self.assertEqual(json.loads(path.read_text()), original)
                with patch("middleware.platform_device.enroll.atomic_json", side_effect=OSError("disk full")):
                    with self.assertRaisesRegex(OSError, "disk full"):
                        await enroll(cfg, local, link, config_path=path)
                self.assertEqual(json.loads(path.read_text()), original)
                self.assertEqual(token_path.read_text(), "previous-device-token")
                result = await enroll(cfg, local, link, config_path=path)
                self.assertEqual(result, "robot")
                self.assertEqual(len(claims), 4)
                self.assertEqual(claims, [claims[0]] * 4)
                self.assertEqual(json.loads(path.read_text()), {**original, "robot_profile": "HC_REALMAN"})
                self.assertFalse(list(root.glob("*.previous-token")))
                self.assertEqual(claims[0]["ticket"], ticket)
                self.assertEqual(token_path.read_text(), issued)
                self.assertEqual(token_path.stat().st_mode & 0o777, 0o600)
                for file in root.iterdir():
                    if file.is_file():
                        self.assertNotIn(ticket, file.read_text())
        finally:
            await runner.cleanup()


def test_platform_device_exposes_enrollment_entry():
    wrapper = Path(__file__).resolve().parents[1] / "tools/platform-device"
    result = subprocess.run([str(wrapper), "enroll", "--help"], capture_output=True, text=True, timeout=6)
    assert result.returncode == 0, result.stderr
    assert "--middleware-config" in result.stdout


def test_enroll_main_uses_the_selected_local_profile_and_default_site(tmp_path, monkeypatch):
    persist = AsyncMock(return_value="robot")
    site = tmp_path / "hc-platform-teleop/live.json"
    site.parent.mkdir()
    site.write_text(json.dumps(dict(name="arbitrary label", base_url="http://127.0.0.1",
                                    robot_profile="HC_REALMAN", mode="live")))
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    for key in ("HC_TELEOP_DEVICE_CONFIG", "HC_MIDDLEWARE_CONFIG", "HC_ROBOT_CONFIG_ROOT", "HC_ROBOT_NAME"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setattr(sys, "argv", ["enroll"])
    with (patch.object(sys.stdin, "isatty", return_value=True),
          patch("middleware.platform_device.enroll.getpass.getpass", return_value="fixture"),
          patch("middleware.platform_device.enroll.enroll", persist)):
        main()
        assert persist.await_args.args[1]["profile_id"] == "HC_REALMAN"
        assert persist.await_args.kwargs["config_path"] == site
        assert persist.await_args.args[1]["config_fingerprint"]
        monkeypatch.setenv("HC_ROBOT_NAME", "x1l")
        main()
        assert persist.await_args.args[1]["profile_id"] == "x1l"
