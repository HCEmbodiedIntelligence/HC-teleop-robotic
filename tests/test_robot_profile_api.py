import asyncio
import os
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

import yaml

try:
    import aiohttp
    from aiohttp.test_utils import TestClient, TestServer
except ImportError:  # The base ROS Python lacks web dependencies before install.sh.
    aiohttp = None

from middleware.core.config import ConfigStore
from tests.test_robot_profiles import URDF, io_yaml


@unittest.skipIf(aiohttp is None, "aiohttp is installed by install.sh")
class RobotProfileApiTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from middleware.core.app import create_app

        self.directory = tempfile.TemporaryDirectory()
        root = Path(self.directory.name)
        self.store = ConfigStore(root / "middleware.yaml")
        value = self.store.load()
        value["robot_profiles"] = {"root": str(root / "profiles"), "active": ""}
        value["ros"]["enabled"] = False
        value["vr"]["enabled"] = False
        value["camera"]["enabled"] = False
        value["safety"]["enabled"] = False
        value["safety"]["stop_on_startup"] = False
        value["uploads"] = {"queue_directory": str(root / "queue")}
        self.store.save(value)
        self.client = TestClient(TestServer(create_app(self.store)))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        self.directory.cleanup()

    async def test_profile_reads_leave_status_responsive_and_serialize_scans(self):
        from middleware.core.robot.robot_profiles import RobotProfileManager

        loop = asyncio.get_running_loop()
        event_thread = threading.get_ident()
        entered = asyncio.Event()
        release = threading.Event()
        calls = []

        def read_profiles():
            calls.append(("list", threading.get_ident()))
            loop.call_soon_threadsafe(entered.set)
            if threading.get_ident() != event_thread:
                self.assertTrue(release.wait(5))
            return [{"id": "x1l"}]

        def read_topics(active):
            calls.append(("topics", threading.get_ident()))
            self.assertEqual(active, "x1l")
            return {"joint_state": "/observation/joint_states"}

        with patch.dict(os.environ, HC_ROBOT_NAME="x1l"), \
                patch.object(RobotProfileManager, "list", side_effect=read_profiles), \
                patch.object(RobotProfileManager, "get_profile_topics", side_effect=read_topics):
            first = asyncio.create_task(self.client.get("/api/robot-profiles"))
            await asyncio.wait_for(entered.wait(), 3)
            second = asyncio.create_task(self.client.get("/api/robot-profiles"))
            try:
                status = await asyncio.wait_for(self.client.get("/api/status"), 3)
                self.assertEqual(status.status, 200)
                self.assertEqual([name for name, _ in calls], ["list"])
            finally:
                release.set()
                replies = await asyncio.gather(first, second)
            for response in replies:
                body = await response.json()
                self.assertEqual(body["active"], "x1l")
                self.assertEqual(body["profiles"], [{"id": "x1l", "active": True}])
                self.assertEqual(body["standard_topics"]["joint_state"], "/observation/joint_states")
            self.assertEqual([name for name, _ in calls], ["list", "topics"] * 2)
            self.assertTrue(all(tid != event_thread for _, tid in calls))

    async def test_cancelled_profile_scan_keeps_write_lock_until_worker_exits(self):
        from aiohttp import web
        from middleware.core.robot.profile_api import register_profile_routes
        from middleware.core.robot.robot_profiles import RobotProfileManager

        lock = asyncio.Lock()
        app = web.Application()
        profiles = RobotProfileManager(Path(self.directory.name) / "profiles")
        register_profile_routes(app, self.store, None, profiles, profile_lock=lock)
        handler = next(r.handler for r in app.router.routes()
                       if r.method == "GET" and r.resource.canonical == "/api/robot-profiles")
        loop = asyncio.get_running_loop()
        entered = asyncio.Event()
        release = threading.Event()

        def scan():
            loop.call_soon_threadsafe(entered.set)
            self.assertTrue(release.wait(5))
            return []

        with patch.object(profiles, "list", side_effect=scan):
            request = asyncio.create_task(handler(None))
            try:
                await asyncio.wait_for(entered.wait(), 3)
                for _ in range(2):
                    request.cancel()
                    await asyncio.sleep(0)
                    self.assertTrue(lock.locked())
            finally:
                release.set()
                with self.assertRaises(asyncio.CancelledError):
                    await request
            self.assertFalse(lock.locked())

    async def test_import_list_and_activate_profile(self):
        form = aiohttp.FormData()
        form.add_field("id", "api_robot")
        form.add_field("display_name", "API Robot")
        form.add_field(
            "urdf", URDF, filename="robot.urdf", content_type="application/xml"
        )
        form.add_field(
            "config",
            io_yaml(),
            filename="vr_configs.yml",
            content_type="application/yaml",
        )
        response = await self.client.post("/api/robot-profiles/import", data=form)
        self.assertEqual(response.status, 201, await response.text())
        imported = await response.json()
        self.assertEqual(imported["profile"]["schema"], "hc-robot-config-v1")

        response = await self.client.get("/api/robot-profiles")
        listed = await response.json()
        self.assertEqual([item["id"] for item in listed["profiles"]], ["api_robot"])

        response = await self.client.post(
            "/api/robot-profiles/api_robot/activate"
        )
        self.assertEqual(response.status, 200, await response.text())
        activated = await response.json()
        self.assertTrue(activated["restart_simulation_required"])
        self.assertEqual(
            ConfigStore(self.store.path).load()["robot_profiles"]["active"],
            "api_robot",
        )

    async def test_import_zip_archive_api(self):
        import io
        import zipfile

        zip_buffer = io.BytesIO()
        with zipfile.ZipFile(zip_buffer, "w") as zf:
            zf.writestr("archive_bot/urdf/robot.urdf", URDF)
            zf.writestr("archive_bot/vr_configs.yml", io_yaml())
            zf.writestr("archive_bot/mesh/base.stl", b"mesh_data")

        form = aiohttp.FormData()
        form.add_field("id", "archive_bot")
        form.add_field("display_name", "Archive Bot")
        form.add_field(
            "archive",
            zip_buffer.getvalue(),
            filename="archive_bot.zip",
            content_type="application/zip",
        )
        response = await self.client.post("/api/robot-profiles/import", data=form)
        self.assertEqual(response.status, 201, await response.text())
        imported = await response.json()
        self.assertEqual(imported["profile"]["id"], "archive_bot")
        self.assertEqual(imported["profile"]["schema"], "hc-robot-config-v1")

    async def test_apply_and_reapply_package_reload_its_runtime_settings(self):
        from middleware.core.app import MiddlewareRuntime

        form = aiohttp.FormData()
        form.add_field("id", "runtime_bot")
        form.add_field("urdf", URDF, filename="robot.urdf")
        form.add_field("config", io_yaml(), filename="vr_configs.yml")
        response = await self.client.post("/api/robot-profiles/import", data=form)
        self.assertEqual(response.status, 201, await response.text())
        path = Path(self.directory.name) / "profiles/runtime_bot/middleware.yaml"
        settings = yaml.safe_load(path.read_text())
        with patch.object(MiddlewareRuntime, "restart", new_callable=AsyncMock) as restart:
            for timeout in (700, 900):
                settings["vr"]["pose_timeout_ms"] = timeout
                path.write_text(yaml.safe_dump(settings))
                response = await self.client.post("/api/robot-profiles/runtime_bot/activate")
                self.assertEqual(response.status, 200, await response.text())
                self.assertTrue((await response.json())["restart_simulation_required"])
                applied = restart.await_args.args[0]
                self.assertEqual(applied["vr"]["pose_timeout_ms"], timeout)
                self.assertTrue(applied["safety"]["stop_on_startup"])
                self.assertFalse(applied["ros"]["enabled"])
            self.assertEqual(restart.await_count, 2)

        settings["server"] = {"port": 1234}
        path.write_text(yaml.safe_dump(settings))
        with patch.object(MiddlewareRuntime, "restart", new_callable=AsyncMock) as restart:
            response = await self.client.post("/api/robot-profiles/runtime_bot/activate")
            self.assertEqual(response.status, 400)
            restart.assert_not_awaited()

    async def test_service_and_vr_settings_are_written_to_yaml(self):
        response = await self.client.get("/api/config")
        value = await response.json()
        value["server"]["host"] = "127.0.0.1"
        value["vr"]["pose_port"] = 5105
        value["vr"]["data_topic"] = "/vrdata"
        response = await self.client.put("/api/config", json=value)
        self.assertEqual(response.status, 200, await response.text())

        saved = ConfigStore(self.store.path).load()
        self.assertEqual(saved["server"]["host"], "127.0.0.1")
        self.assertEqual(saved["vr"]["pose_port"], 5105)
        self.assertEqual(saved["vr"]["data_topic"], "/vrdata")

    async def test_delete_robot_profile_api(self):
        form = aiohttp.FormData()
        form.add_field("id", "temp_robot")
        form.add_field("display_name", "Temp Robot")
        form.add_field("urdf", URDF, filename="robot.urdf", content_type="application/xml")
        form.add_field("config", io_yaml(), filename="vr_configs.yml", content_type="application/yaml")
        response = await self.client.post("/api/robot-profiles/import", data=form)
        self.assertEqual(response.status, 201)

        # Delete active profile clears active in config
        await self.client.post("/api/robot-profiles/temp_robot/activate")
        response = await self.client.delete("/api/robot-profiles/temp_robot")
        self.assertEqual(response.status, 200)
        json_data = await response.json()
        self.assertEqual(json_data["deleted"], "temp_robot")
        self.assertTrue(json_data["cleared_active"])
        self.assertEqual(
            ConfigStore(self.store.path).load()["robot_profiles"]["active"], ""
        )

    async def test_recording_precheck_api(self):
        # Precheck endpoint
        pre_res = await self.client.post("/api/recording/precheck")
        self.assertEqual(pre_res.status, 200)
        pre_data = await pre_res.json()
        self.assertTrue(pre_data["ok"])

        # Without force, start should be rejected if topics not ready or none configured
        start_fail = await self.client.post("/api/recording/start", json={"filename": "fail.mcap", "force": False})
        self.assertEqual(start_fail.status, 400)
        fail_data = await start_fail.json()
        self.assertFalse(fail_data["ok"])
        self.assertTrue(fail_data["can_force"])

    async def test_recording_api_start_stop(self):
        # Start recording with force=True
        res = await self.client.post("/api/recording/start", json={"filename": "api_test.mcap", "force": True, "selection": {"mode": "local"}})
        self.assertEqual(res.status, 200)
        data = await res.json()
        self.assertTrue(data["ok"])
        self.assertTrue(data["recording"])
        self.assertTrue(data["path"].endswith("api_test.mcap"))

        # Check status
        status_res = await self.client.get("/api/recording/status")
        self.assertEqual(status_res.status, 200)
        self.assertTrue((await status_res.json())["recording"])

        # Stop recording
        stop_res = await self.client.post("/api/recording/stop")
        self.assertEqual(stop_res.status, 200)
        stop_data = await stop_res.json()
        self.assertTrue(stop_data["ok"])
        self.assertFalse(stop_data["recording"])

    async def test_default_local_capture_and_shared_selection_api(self):
        response = await self.client.get('/api/platform/status')
        self.assertEqual((await response.json())['recording_selection'], {'mode': 'local'})
        response = await self.client.post('/api/platform/selection', json={'mode': 'local'})
        self.assertEqual(response.status, 200)
        self.assertEqual((await response.json())['recording_selection'], {'mode': 'local'})
        response = await self.client.post('/api/recording/start', json={'force': True})
        self.assertEqual(response.status, 200)
        self.assertTrue((await response.json())['recording'])
        response = await self.client.post('/api/platform/selection', json={'mode': 'local'})
        self.assertEqual(response.status, 409)
        self.assertEqual((await response.json())['code'], 'RECORDING_ACTIVE')
        response = await self.client.post('/api/recording/stop')
        self.assertEqual(response.status, 200)
        self.assertFalse((await response.json())['recording'])

    async def test_dataset_management_apis(self):
        # Start and stop recording to create a file
        await self.client.post("/api/recording/start", json={"filename": "ds_test.mcap", "force": True, "selection": {"mode": "local"}})
        await self.client.post("/api/recording/stop")

        # List recordings
        list_res = await self.client.get("/api/recordings")
        self.assertEqual(list_res.status, 200)
        list_data = await list_res.json()
        self.assertTrue(any(f["filename"] == "ds_test.mcap" for f in list_data["files"]))

        # Download recording
        down_res = await self.client.get("/api/recordings/ds_test.mcap/download")
        self.assertEqual(down_res.status, 200)
        content = await down_res.read()
        self.assertGreater(len(content), 0)

        # Finalization owns the source until its immutable inventory is written.
        # When platform uploads are disabled, /api/platform/recordings omits items,
        # so poll batch-delete briefly while finalization is still settling.
        import asyncio
        del_data = {"deleted": [], "failed": []}
        for _ in range(100):
            records = await (await self.client.get('/api/platform/recordings')).json()
            if not records.get('disabled') and any(
                item['state'] in ('finalizing', 'upload_pending') for item in records['items']
            ):
                await asyncio.sleep(.02)
                continue
            del_res = await self.client.post(
                "/api/recordings/batch-delete",
                json={"filenames": ["ds_test.mcap"]},
            )
            self.assertEqual(del_res.status, 200)
            del_data = await del_res.json()
            if "ds_test.mcap" in del_data["deleted"]:
                break
            if any("仍在整理" in item.get("error", "") for item in del_data.get("failed", [])):
                await asyncio.sleep(.02)
                continue
            break
        self.assertIn("ds_test.mcap", del_data["deleted"])

    async def test_replay_apis(self):
        # Create an MCAP file first
        await self.client.post("/api/recording/start", json={"filename": "replay_test.mcap", "force": True, "selection": {"mode": "local"}})
        await self.client.post("/api/recording/stop")

        # Start replay
        res = await self.client.post(
            "/api/replay/start",
            json={"filename": "replay_test.mcap", "speed": 2.0, "loop": False},
        )
        self.assertEqual(res.status, 200)
        data = await res.json()
        self.assertTrue(data["ok"])
        self.assertEqual(data["replay"]["filename"], "replay_test.mcap")

        # Check status
        st_res = await self.client.get("/api/replay/status")
        self.assertEqual(st_res.status, 200)

        # Pause replay
        p_res = await self.client.post("/api/replay/pause")
        self.assertEqual(p_res.status, 200)

        # Resume replay
        r_res = await self.client.post("/api/replay/resume")
        self.assertEqual(r_res.status, 200)

        # Stop replay
        stop_res = await self.client.post("/api/replay/stop")
        self.assertEqual(stop_res.status, 200)
        stop_data = await stop_res.json()
        self.assertEqual(stop_data["replay"]["state"], "stopped")
        self.assertTrue(stop_data["replay"]["requires_reset"])

    async def test_replay_home_endpoint_requires_reset_and_consumes_it(self):
        from middleware.core.control.ros_bridge import RosBridge

        await self.client.post("/api/recording/start", json={
            "filename": "replay_home.mcap", "force": True, "selection": {"mode": "local"},
        })
        await self.client.post("/api/recording/stop")
        status = RosBridge.status
        with (
            patch.object(RosBridge, "status", lambda bridge: {**status(bridge), "state": "running"}),
            patch.object(RosBridge, "request_replay_home", return_value=True) as home,
        ):
            response = await self.client.post("/api/replay/home")
            self.assertEqual(response.status, 409)
            home.assert_not_called()

            started = await self.client.post("/api/replay/start", json={"filename": "replay_home.mcap"})
            self.assertEqual(started.status, 200, await started.text())
            await self.client.post("/api/replay/stop")
            await self.client.post("/api/safety/stop", json={"reason": "test safety stop"})
            response = await self.client.post("/api/replay/home")
            self.assertEqual(response.status, 409)
            home.assert_not_called()
            resumed = await self.client.post("/api/safety/resume")
            self.assertEqual(resumed.status, 202, await resumed.text())
            state = await (await self.client.get("/api/replay/status")).json()
            self.assertFalse(state["requires_reset"])
            self.assertTrue(state["home_available"])
            response = await self.client.post("/api/replay/home")
            self.assertEqual(response.status, 202, await response.text())
            result = await response.json()
            self.assertTrue(result["accepted"])
            self.assertFalse(result["replay"]["requires_reset"])
            home.assert_called_once_with(output_resumed=True)


if __name__ == "__main__":
    unittest.main()
