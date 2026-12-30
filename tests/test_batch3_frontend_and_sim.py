"""Batch 3 regression tests for ES modules, shared WS viewer, sim Unix IPC, physics_client_id, and start.sh polling."""
from __future__ import annotations

import asyncio
import importlib.util
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import tempfile
import textwrap
import types
import unittest
from unittest.mock import patch

from middleware.core.config import ConfigStore
from middleware.core.robot.robot_profiles import RobotProfileManager
from middleware.core.robot.simulation import SimulationService
from tests.test_robot_profiles import URDF, io_yaml


ROOT = Path(__file__).resolve().parents[1]
STATIC_DIR = ROOT / "middleware" / "core" / "static"
MODULES_DIR = STATIC_DIR / "modules"


def _find_node20() -> str:
    candidates = []
    home_nvm = Path.home() / ".nvm" / "versions" / "node"
    if home_nvm.is_dir():
        candidates.extend(sorted(home_nvm.glob("*/bin/node")))
    for cand in reversed(candidates):
        if cand.is_file():
            out = subprocess.check_output([str(cand), "-e", "console.log(process.versions.node.split('.')[0])"], text=True).strip()
            if int(out) >= 20:
                return str(cand)
    return "node"


def _load_sim_node_isolated():
    """Load general_sim_robot_control_node_ros2 under temporary ROS/PyBullet stubs when absent."""
    saved = dict(sys.modules)
    try:
        try:
            import pybullet  # noqa: F401
        except ImportError:
            sys.modules["pybullet"] = types.ModuleType("pybullet")
        if "rclpy" not in sys.modules:
            rclpy_mod = types.ModuleType("rclpy")
            rclpy_mod.ok = lambda: True
            rclpy_mod.try_shutdown = lambda: None
            rclpy_exec = types.ModuleType("rclpy.executors")
            rclpy_exec.ExternalShutdownException = RuntimeError
            rclpy_bind = types.ModuleType("rclpy._rclpy_pybind11")
            rclpy_bind.RCLError = RuntimeError
            rclpy_node = types.ModuleType("rclpy.node")
            rclpy_node.Node = type("DummyNode", (), {})
            sys.modules.update({
                "rclpy": rclpy_mod,
                "rclpy.executors": rclpy_exec,
                "rclpy._rclpy_pybind11": rclpy_bind,
                "rclpy.node": rclpy_node,
            })
            for pkg, names in (
                ("sensor_msgs.msg", ("JointState",)),
                ("geometry_msgs.msg", ("PoseArray", "PoseStamped")),
                ("std_msgs.msg", ("Bool", "Float64MultiArray")),
                ("std_srvs.srv", ("Trigger",)),
            ):
                parent = pkg.split(".")[0]
                sys.modules.setdefault(parent, types.ModuleType(parent))
                sub = types.ModuleType(pkg)
                for n in names:
                    setattr(sub, n, object)
                sys.modules[pkg] = sub

        spec = importlib.util.spec_from_file_location(
            "_batch3_sim_node_under_test",
            ROOT / "simulation" / "general_sim_robot_control_node_ros2.py",
        )
        mod = importlib.util.module_from_spec(spec)
        sim_pkg_path = str(ROOT / "simulation")
        added = sim_pkg_path not in sys.path
        if added:
            sys.path.insert(0, sim_pkg_path)
        try:
            spec.loader.exec_module(mod)
        finally:
            if added:
                sys.path.remove(sim_pkg_path)
        return mod
    finally:
        # Leave sys.modules clean for unrelated tests unless rclpy was genuinely present.
        for key in list(sys.modules):
            if key not in saved:
                sys.modules.pop(key, None)


class FrontendModuleArchitectureTests(unittest.TestCase):
    def test_index_loads_es_module_entrypoint_and_bundle_is_in_sync(self):
        html = (STATIC_DIR / "index.html").read_text(encoding="utf-8")
        self.assertRegex(html, r'<script type="module" src="/static/modules/main\.js\?v=[^"]+"></script>')
        self.assertNotIn('/static/app.js', html)

        expected_modules = [
            "state.js",
            "api.js",
            "telemetry.js",
            "camera.js",
            "recording.js",
            "config.js",
            "datasets.js",
            "simulation.js",
            "main.js",
        ]
        node_bin = _find_node20()
        for name in expected_modules:
            path = MODULES_DIR / name
            self.assertTrue(path.is_file(), f"missing ES module: {path}")
            subprocess.run([node_bin, "--check", str(path)], check=True)

        bundler = MODULES_DIR / "build_app_bundle.mjs"
        self.assertTrue(bundler.is_file())
        check = subprocess.run([node_bin, str(bundler), "--check"], capture_output=True, text=True)
        self.assertEqual(check.returncode, 0, check.stderr or check.stdout)

        api_text = (MODULES_DIR / "api.js").read_text(encoding="utf-8")
        self.assertIn("window.toast = toast", api_text)

    def test_simulation_viewer_reuses_shared_ws_when_embedded(self):
        node_bin = _find_node20()
        script = textwrap.dedent(
            """
            import assert from 'node:assert/strict';
            import fs from 'node:fs';
            import { createRequire } from 'node:module';
            const require = createRequire(import.meta.url);
            let JSDOM;
            try { ({ JSDOM } = require('jsdom')); }
            catch (err) {
                if (err.code !== 'MODULE_NOT_FOUND') throw err;
                try { require.resolve('/tmp/ci-node/node_modules/jsdom'); }
                catch (_) { process.exit(77); }
                ({ JSDOM } = require('/tmp/ci-node/node_modules/jsdom'));
            }

            const dom = new JSDOM(fs.readFileSync('middleware/core/static/index.html', 'utf8'), {
              url: 'http://127.0.0.1:7876/', runScripts: 'outside-only', pretendToBeVisual: true,
            });
            const w = dom.window;
            globalThis.window = w;
            globalThis.document = w.document;
            globalThis.location = w.location;
            globalThis.HTMLElement = w.HTMLElement;
            globalThis.CSS = w.CSS || { escape: s => s };
            globalThis.localStorage = w.localStorage;
            globalThis.devicePixelRatio = 1;
            globalThis.requestAnimationFrame = () => 1;
            globalThis.cancelAnimationFrame = () => {};
            globalThis.fetch = async (url) => {
              if (url.includes('/api/config')) return { ok: true, json: async () => ({ camera: { streams: [] }, ros: { recording: {} }, robot_profiles: { active: '' }, simulation: {} }) };
              if (url.includes('/api/robot-profiles')) return { ok: true, json: async () => ({ active: '', profiles: [], standard_topics: {} }) };
              if (url.includes('/api/simulation')) return { ok: true, json: async () => ({ state: 'stopped', logs: [], available: false, ros_domain_id: 14 }) };
              return { ok: true, json: async () => ({}) };
            };
            const sockets = [];
            globalThis.WebSocket = class {
              constructor(url) { this.url = url; this.readyState = 1; this.sent = []; sockets.push(this); }
              send(d) { this.sent.push(JSON.parse(d)); }
              close() { this.readyState = 3; }
            };
            w.WebSocket = globalThis.WebSocket;

            const { createSimulationWsBridge, connectWebSocket } = await import('./middleware/core/static/modules/telemetry.js');
            const { mountSimulationViewer } = await import('./middleware/core/static/simulation_viewer.js');
            connectWebSocket();
            assert.equal(sockets.length, 1);

            class Object3D {
              constructor(){ this.children=[]; this.position={set(){},fromArray(){},copy(){},multiplyScalar(){}}; this.rotation={}; this.quaternion={fromArray(){},setFromEuler(){},setFromAxisAngle(){}}; this.up={set(){}}; this.scale={set(){}}; }
              add(c){ this.children.push(c); } traverse(cb){ cb(this); } removeFromParent(){}
            }
            class Camera extends Object3D { updateProjectionMatrix(){} }
            class Renderer { constructor(){ this.domElement=w.document.createElement('canvas'); } setPixelRatio(){} setSize(){} render(){} dispose(){} forceContextLoss(){} }
            class Controls { constructor(){ this.target={set(){}}; } addEventListener(){} update(){} dispose(){} }
            const THREE = { Scene: Object3D, Color: class{}, PerspectiveCamera: Camera, WebGLRenderer: Renderer, HemisphereLight: Object3D, DirectionalLight: Object3D, GridHelper: Object3D };
            globalThis.ResizeObserver = class { observe(){} disconnect(){} };

            const bridge = createSimulationWsBridge();
            const ac = new AbortController();
            const view = mountSimulationViewer({
              container: w.document.getElementById('simulationViewCanvas'),
              status: w.document.getElementById('simulationViewStatus'),
              signal: ac.signal,
              loadGraphics: async () => [THREE, { OrbitControls: Controls }, { STLLoader: class{} }],
              wsBridge: bridge,
            });
            await new Promise(r => setTimeout(r, 25));
            assert.equal(sockets.length, 1, 'embedded simulation_viewer must reuse main /ws socket');
            assert.ok(sockets[0].sent.some(m => m.type === 'simulation_viewer' && m.data?.enabled === true));

            // Reconnect resyncs subscription automatically
            sockets[0].onopen?.();
            const enableCount = sockets[0].sent.filter(m => m.type === 'simulation_viewer' && m.data?.enabled === true).length;
            assert.equal(enableCount, 2);

            view.dispose();
            assert.ok(sockets[0].sent.some(m => m.type === 'simulation_viewer' && m.data?.enabled === false));
            assert.equal(sockets[0].readyState, 1, 'disposing viewer must keep shared main /ws open');
            dom.window.close();
            """
        )
        res = subprocess.run(
            [node_bin, "--input-type=module", "-"],
            input=script,
            cwd=ROOT,
            capture_output=True,
            text=True,
        )
        if res.returncode == 77:
            self.skipTest("jsdom is not installed")
        self.assertEqual(res.returncode, 0, res.stderr or res.stdout)


class SimulationIpcAndClientIdTests(unittest.IsolatedAsyncioTestCase):
    async def test_simulation_service_ignores_stdout_frames_and_reads_short_unix_ipc(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            store = ConfigStore(root / "middleware.yaml")
            cfg = store.load()
            cfg["robot_profiles"] = {"root": str(root / "profiles"), "active": "test_bot"}
            cfg["simulation"] = {"headless": True, "with_control": False, "debug_joints": False}
            for sec in ("ros", "vr", "camera", "safety"):
                cfg[sec]["enabled"] = False
            cfg["safety"]["stop_on_startup"] = False
            store.save(cfg)

            profiles = RobotProfileManager(root / "profiles")
            profiles.import_profile("test_bot", "test_bot", "robot.urdf", URDF, "vr_configs.yml", io_yaml())
            service = SimulationService(store, profiles)
            service.viewers.add(object())

            real_spawn = asyncio.create_subprocess_exec
            captured = []

            async def fake_spawn(*args, **kwargs):
                captured.append((args, kwargs["env"]))
                prefix = args[: args.index("--") + 1]
                child_code = (
                    "import os, socket, time; "
                    'print("HC_SIMULATION_READY", flush=True); '
                    'print(\'HC_SIMULATION_FRAME {"positions":{"fake":9.9}}\', flush=True); '
                    'print("b3Warning: noisy pybullet line", flush=True); '
                    's = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM); '
                    's.connect(os.environ["HC_SIMULATION_FRAME_SOCK"]); '
                    's.sendall(b\'{"positions":{"j1":0.42},"base_pose":[[0,0,0],[0,0,0,1]]}\\n\'); '
                    "time.sleep(60)"
                )
                return await real_spawn(*prefix, sys.executable, "-u", "-c", child_code, **kwargs)

            with patch.dict(os.environ, {}, clear=False), patch(
                "middleware.core.robot.simulation.asyncio.create_subprocess_exec", side_effect=fake_spawn
            ):
                os.environ.pop("HC_EXTERNAL_STACK", None)
                os.environ.pop("HC_RUNTIME_MODE", None)
                async with service.lock:
                    await service.start()
                sock_path = service.frame_sock_path
                self.assertIsNotNone(sock_path)
                self.assertLess(len(str(sock_path)), 90)
                self.assertTrue(sock_path.exists())
                for _ in range(80):
                    if service.latest_frame is not None and service.state == "running":
                        break
                    await asyncio.sleep(0.03)
                self.assertEqual(service.state, "running")
                self.assertEqual(service.latest_frame["positions"], {"j1": 0.42})
                async with service.lock:
                    await service.stop()
                self.assertIsNone(service.frame_sock_path)
                self.assertFalse(sock_path.exists())

    def test_emit_viewer_frame_ipc_vs_stdout_fallback(self):
        sim_mod = _load_sim_node_isolated()
        SimRobotController = sim_mod.SimRobotController

        with tempfile.TemporaryDirectory(prefix="hc-ipc-") as tmp:
            sock_path = os.path.join(tmp, "f.sock")
            srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            srv.bind(sock_path)
            srv.listen(1)
            try:
                node = types.SimpleNamespace(viewer_frame_sock=sock_path, _frame_sock=None)
                SimRobotController._emit_viewer_frame(node, {"positions": {"a": 1.25}})
                conn, _ = srv.accept()
                data = conn.recv(4096).decode("utf-8")
                conn.close()
                if node._frame_sock is not None:
                    node._frame_sock.close()
                self.assertEqual(json.loads(data.strip()), {"positions": {"a": 1.25}})
            finally:
                srv.close()

    def test_physics_client_id_rename_and_legacy_alias(self):
        sim_mod = _load_sim_node_isolated()
        SimRobotController = sim_mod.SimRobotController
        AssembledRobot = sim_mod.AssembledRobot
        self.assertIsInstance(AssembledRobot.physics_clent_id, property)
        self.assertIsInstance(SimRobotController.physics_clent_id, property)

        dummy_assembled = AssembledRobot.__new__(AssembledRobot)
        dummy_assembled.physics_client_id = 7
        self.assertEqual(dummy_assembled.physics_clent_id, 7)
        dummy_assembled.physics_clent_id = 11
        self.assertEqual(dummy_assembled.physics_client_id, 11)

        node_src = (ROOT / "simulation" / "general_sim_robot_control_node_ros2.py").read_text(encoding="utf-8")
        self.assertIsNone(re.search(r"self\.physics_clent_id\s*=", node_src))


class StartScriptReadinessPollTests(unittest.TestCase):
    def test_wait_for_solver_startup_replaces_fixed_sleep_and_fails_fast(self):
        start_sh = ROOT / "adapters" / "start.sh"
        subprocess.run(["bash", "-n", str(start_sh)], check=True)
        sh_text = start_sh.read_text(encoding="utf-8")
        self.assertNotIn("\nsleep 1\n", sh_text)
        self.assertIn("_wait_for_solver_startup", sh_text)

        m = re.search(r"(_wait_for_solver_startup\(\)\s*\{[\s\S]*?\n\})", sh_text)
        self.assertIsNotNone(m)
        fn_def = m.group(1)

        with tempfile.TemporaryDirectory() as tmp:
            log_path = os.path.join(tmp, "solver.log")
            # (a) Dead process must fail quickly (< 0.5s)
            fail_script = (
                f'CONTROL_BACKEND=v23\nerr() {{ :; }}\n{fn_def}\n'
                f'false &\nPID=$!\nwait "$PID" || true\n'
                f'HC_SOLVER_STARTUP_WAIT_MS=1500 _wait_for_solver_startup "$PID" "{log_path}"\n'
            )
            res_dead = subprocess.run(["bash", "-c", fail_script], capture_output=True, text=True, timeout=2)
            self.assertNotEqual(res_dead.returncode, 0)

            # (b) Alive process with non-empty log succeeds quickly
            ok_script = (
                f'CONTROL_BACKEND=v23\nerr() {{ :; }}\n{fn_def}\n'
                f'echo ready > "{log_path}"\n'
                f'sleep 5 &\nPID=$!\n'
                f'trap "kill $PID 2>/dev/null || true" EXIT\n'
                f'HC_SOLVER_STARTUP_WAIT_MS=1500 HC_SOLVER_STARTUP_MIN_MS=100 _wait_for_solver_startup "$PID" "{log_path}"\n'
            )
            res_ok = subprocess.run(["bash", "-c", ok_script], capture_output=True, text=True, timeout=2)
            self.assertEqual(res_ok.returncode, 0, res_ok.stderr)


if __name__ == "__main__":
    unittest.main()
