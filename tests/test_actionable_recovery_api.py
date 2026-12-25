"""Tests for actionable blockers, recovery endpoints, and status caching."""
from __future__ import annotations

import asyncio
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from middleware.core.active_blockers import evaluate_active_blockers
from middleware.core.app import MiddlewareRuntime
from middleware.core.config import ConfigStore, validate_config
from middleware.core.control.ros_bridge import RosBridge
from middleware.core.control.teleop_api import register_teleop_routes


def test_active_blockers_surfaces_arm_fault_and_intervention_fault_with_actions():
    result = evaluate_active_blockers(
        {
            "runtime_mode": "teleop",
            "safety_stop_active": True,
            "safety_reason": "middleware startup",
            "ros": {
                "state": "running",
                "ownership": {"state": "FAULT", "reason": "feedback paused"},
                "topic_health": {},
            },
        },
        drag_status={
            "supported": True,
            "robot_connected": True,
            "any_fault": True,
            "right": {"has_error": True, "err_code": 7, "err_label": "SERVO_ERR"},
        },
    )
    assert result["state"] == "blocked"
    by_code = {item["code"]: item for item in result["items"]}
    assert "arm_driver_fault" in by_code
    assert [a["id"] for a in by_code["arm_driver_fault"]["actions"]] == ["clear_arms", "open_logs"]
    assert "intervention_fault" in by_code
    assert [a["id"] for a in by_code["intervention_fault"]["actions"]] == [
        "recover_intervention",
        "reset_inference",
        "clear_arms",
    ]
    reset_action = next(a for a in by_code["intervention_fault"]["actions"] if a["id"] == "reset_inference")
    assert "待推理端支持" in reset_action["label"]
    assert [a["id"] for a in by_code["safety_stop_active"]["actions"]] == [
        "resume_safety",
        "clear_arms",
    ]


def test_ros_bridge_submit_jog_command_reset_inference():
    bridge = RosBridge(validate_config({})["ros"], on_event=lambda *_a, **_kw: None)
    enqueued: list[tuple[str, tuple]] = []
    bridge._enqueue = lambda kind, payload: (enqueued.append((kind, payload)) or True)  # type: ignore[method-assign]

    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": "not-json"}) is False
    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": "[]"}) is False
    assert enqueued == []

    body = json.dumps({"action": "reset_session", "reason": "timeout"})
    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": body}) is True
    assert enqueued == [
        ("publish", ("/control/motion/reset", "std_msgs/msg/String", {"data": body}))
    ]


def test_recovery_endpoints_clear_errors_reset_inference_and_restart(tmp_path: Path):
    async def exercise():
        commands: list[dict] = []
        restarted: list[dict] = []

        class _FakeRos:
            def __init__(self):
                self.ownership = SimpleNamespace(state="OFF")

            def status(self):
                return {"state": "running"}

            def submit_jog_command(self, payload):
                commands.append(payload)
                return True

        class _FakeCtrl:
            def __init__(self):
                self.enabled = False
                self._state = "unmanaged"

            def status(self):
                return {"state": self._state}

        class _FakeRuntime:
            def __init__(self):
                self.ros = _FakeRos()
                self.recorder = None
                self.player = SimpleNamespace(status=lambda: {"is_active": False})
                self.control_runtime = _FakeCtrl()
                self.fail_restart = False

            async def restart(self, cfg):
                if self.fail_restart:
                    raise RuntimeError("boom during restart")
                restarted.append(cfg)
                self.control_runtime._state = "running"

        cfg_path = tmp_path / "config.yaml"
        store = ConfigStore(cfg_path)
        store.save(validate_config({}))
        runtime = _FakeRuntime()
        fake_sim = SimpleNamespace(processes=[], lock=asyncio.Lock())
        app = web.Application()
        register_teleop_routes(app, store, runtime, simulation=fake_sim)

        async with TestClient(TestServer(app)) as client:
            bad = await client.post("/api/teleop/clear_errors", json={"side": "invalid"})
            assert bad.status == 400

            ok_clear = await client.post("/api/teleop/clear_errors", json={"side": "right"})
            assert ok_clear.status == 202
            assert commands[-1]["op"] == "clear_arms"
            assert json.loads(commands[-1]["cmd_json"]) == {"side": "right"}

            ok_reset = await client.post("/api/control/inference/reset", json={"reason": "manual"})
            assert ok_reset.status == 202
            reset_body = await ok_reset.json()
            assert reset_body["pending_peer_support"] is True
            assert "TODO" in reset_body["message"]
            assert commands[-1]["op"] == "reset_inference"
            payload = json.loads(commands[-1]["cmd_json"])
            assert payload["action"] == "reset_session"
            assert payload["reason"] == "manual"

            unmanaged = await client.post("/api/control/restart")
            assert unmanaged.status == 409

            runtime.control_runtime.enabled = True
            runtime.recorder = SimpleNamespace(is_recording=lambda: True)
            recording = await client.post("/api/control/restart")
            assert recording.status == 409

            runtime.recorder = SimpleNamespace(is_recording=lambda: False)
            runtime.player = SimpleNamespace(status=lambda: {"is_active": True})
            replaying = await client.post("/api/control/restart")
            assert replaying.status == 409

            runtime.player = SimpleNamespace(status=lambda: {"is_active": False})
            fake_sim.processes = [object()]
            simulating = await client.post("/api/control/restart")
            assert simulating.status == 409

            fake_sim.processes = []
            runtime.ros.ownership.state = "AUTO"
            auto_running = await client.post("/api/control/restart")
            assert auto_running.status == 409

            # FAULT state is allowed to recover via restart; runtime exceptions return clean 503 JSON.
            runtime.ros.ownership.state = "FAULT"
            runtime.fail_restart = True
            failed_resp = await client.post("/api/control/restart")
            assert failed_resp.status == 503
            failed_body = await failed_resp.json()
            assert failed_body["ok"] is False
            assert "boom during restart" in failed_body["error"]

            runtime.fail_restart = False
            restarted_resp = await client.post("/api/control/restart")
            assert restarted_resp.status == 200
            assert len(restarted) == 1

    asyncio.run(exercise())


def test_runtime_status_caches_diagnostic_summary_and_invalidates_on_version(tmp_path: Path):
    import threading

    calls = 0

    class _FakeDiagnostics:
        def __init__(self):
            self._lock = threading.Lock()
            self._protected_alerts = []
            self._entries = [{"id": 1, "level": "error", "subsystem": "hardware", "message": "boom", "source": "s"}]
            self._version = 1

        def _summary(self, entries):
            nonlocal calls
            calls += 1
            return [{"subsystem": "hardware", "recent_errors": len(entries), "latest_error": entries[-1]}]

    runtime = MiddlewareRuntime(validate_config({}), tmp_path)
    diag = _FakeDiagnostics()
    runtime.diagnostics = diag  # type: ignore[attr-defined]

    runtime.status()
    runtime.status()
    assert calls == 1

    diag._version = 2
    runtime.status()
    assert calls == 2


def test_isolated_ros_bridge_forwards_telemetry_readonly_attributes(tmp_path: Path):
    from middleware.core.control.control_proxies import IsolatedRosBridge

    bare = IsolatedRosBridge.__new__(IsolatedRosBridge)
    assert bare._latest_drag_status is None
    with pytest.raises(AttributeError):
        _ = bare._nonexistent_private_attr

    proxy = IsolatedRosBridge.__new__(IsolatedRosBridge)
    proxy._telemetry = SimpleNamespace(
        _latest_observed_joint_names=["Joint1_R", "Joint2_R", "leg_1", "leg_2", "zhi"],
        _latest_drag_status={
            "supported": True,
            "robot_connected": True,
            "any_fault": True,
            "right": {"has_error": True, "err_code": 9, "err_label": "OVERCURRENT", "control_enabled": True},
        },
        _latest_teleop_capabilities={"waist": False, "right_arm": True},
        status=lambda: {"state": "running", "topic_health": {}},
    )
    proxy._client = SimpleNamespace(snapshot=lambda: {"state": "running"})

    runtime = MiddlewareRuntime(validate_config({}), tmp_path)
    runtime.ros = proxy  # type: ignore[assignment]
    snap = runtime.status()
    assert snap["hardware_manifest"]["source"] == "drag_status"
    assert snap["hardware_manifest"]["robot_model"] == "x1"
    codes = {item["code"]: item for item in snap["active_blockers"]["items"]}
    assert "arm_driver_fault" in codes
    assert "OVERCURRENT" in codes["arm_driver_fault"]["detail"]


def test_resolve_safety_tuning_defaults_is_profile_aware(tmp_path: Path):
    import yaml
    from middleware.core.config import resolve_safety_tuning_defaults

    repo_root = Path(__file__).resolve().parents[1]
    cfg_dir = repo_root / "middleware"
    base_cfg = validate_config({"robot_profiles": {"root": "../adapters/robots", "active": "x1"}})

    x1_res = resolve_safety_tuning_defaults(base_cfg, cfg_dir, profile_override="x1")
    assert x1_res["profile_id"] == "x1"
    assert x1_res["defaults"]["ros.intervention.legacy_topics"] is True
    assert x1_res["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 2.0
    assert x1_res["defaults"]["ros.command_mux.hardware_ready_timeout_sec"] == 2.0
    assert x1_res["defaults"]["ros.intervention.automatic_recording"] is False

    x1l_res = resolve_safety_tuning_defaults(base_cfg, cfg_dir, profile_override="x1l")
    assert x1l_res["defaults"]["ros.intervention.legacy_topics"] is True
    assert x1l_res["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 2.0
    assert x1l_res["defaults"]["ros.command_mux.hardware_ready_timeout_sec"] == 0.5
    assert x1l_res["defaults"]["ros.intervention.automatic_recording"] is True

    realman_res = resolve_safety_tuning_defaults(base_cfg, cfg_dir, profile_override="HC_REALMAN")
    assert realman_res["defaults"]["ros.intervention.legacy_topics"] is False
    assert realman_res["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 0.25
    assert realman_res["defaults"]["ros.command_mux.hardware_ready_timeout_sec"] == 0.5
    assert realman_res["defaults"]["ros.intervention.automatic_recording"] is True

    # Custom untracked profile preserves initial factory middleware.yaml in .middleware.defaults.yaml
    # so "restore defaults" returns the original value even after saving edits via ConfigStore.save().
    custom_root = tmp_path / "robots"
    bot_dir = custom_root / "custom_bot"
    bot_dir.mkdir(parents=True)
    mw_file = bot_dir / "middleware.yaml"
    mw_file.write_text(
        yaml.safe_dump({"ros": {"intervention": {"max_arm_velocity_rad_s": 0.85}}}, sort_keys=False),
        encoding="utf-8",
    )
    cfg_path = tmp_path / "config.yaml"
    store = ConfigStore(cfg_path)
    loaded = store.load()
    loaded["robot_profiles"] = {"root": str(custom_root), "active": "custom_bot"}
    loaded = store.save(loaded)
    loaded["ros"]["intervention"]["max_arm_velocity_rad_s"] = 1.75
    store.save(loaded)
    assert (bot_dir / ".middleware.defaults.yaml").is_file()
    restored = resolve_safety_tuning_defaults(store.value, cfg_path.parent, profile_override="custom_bot")
    assert restored["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 0.85


def test_set_control_source_rolls_back_live_state_when_save_fails(tmp_path: Path):
    async def exercise():
        source_calls: list[str] = []
        published: list[tuple[str, dict]] = []
        emitted: list[dict] = []

        class _FakeRos:
            def __init__(self):
                self.ownership = SimpleNamespace(active=False)

            def status(self):
                return {
                    "state": "running",
                    "command_mux": {"source": source_calls[-1] if source_calls else "vr"},
                }

            def set_control_source(self, src):
                source_calls.append(src)
                return True

            def publish(self, topic, _msg_type, data):
                published.append((topic, data))
                return True

        cfg_path = tmp_path / "config.yaml"
        store = ConfigStore(cfg_path)
        store.save(validate_config({"ros": {"command_mux": {"source": "vr"}}}))
        runtime = SimpleNamespace(
            config=validate_config({"ros": {"command_mux": {"source": "vr"}}}),
            ros=_FakeRos(),
            vr=None,
            emit=lambda ev, _outs: emitted.append(ev),
        )
        app = web.Application()
        register_teleop_routes(app, store, runtime)

        def _fail_save(_val):
            raise OSError("disk full")

        store.save = _fail_save  # type: ignore[method-assign]

        async with TestClient(TestServer(app)) as client:
            resp = await client.post("/api/teleop/source", json={"source": "motion"})
            assert resp.status == 500
            body = await resp.json()
            assert body["accepted"] is False
            assert body["source"] == "vr"
            assert "disk full" in body["error"]
            assert runtime.config["ros"]["command_mux"]["source"] == "vr"
            assert source_calls == ["motion", "vr"]
            assert published[-1] == ("/control/teleop/enabled", {"data": True})
            assert emitted[-1]["payload"]["source"] == "vr"

    asyncio.run(exercise())


def test_active_blockers_suppresses_non_vr_source_warning_across_active_ownership_states():
    for active_state in ("HOLD", "RETURNING", "AUTO", "TAKEOVER", "MANUAL", "FAULT", "ESTOP"):
        res = evaluate_active_blockers(
            {
                "vr": {"connected": True},
                "ros": {
                    "state": "running",
                    "command_mux": {"active_source": "motion"},
                    "ownership": {"state": active_state, "dagger_enabled": False},
                    "topic_health": {},
                },
            }
        )
        codes = [item["code"] for item in res["items"]]
        assert "control_source_non_vr" not in codes, f"unexpected warning for state={active_state}"

    off_res = evaluate_active_blockers(
        {
            "vr": {"connected": True},
            "ros": {
                "state": "running",
                "command_mux": {"active_source": "motion"},
                "ownership": {"state": "OFF", "dagger_enabled": False},
                "topic_health": {},
            },
        }
    )
    assert "control_source_non_vr" in [item["code"] for item in off_res["items"]]


def test_config_defaults_rejects_traversal_and_ws_connected_counts_current_client(tmp_path: Path):
    from unittest.mock import AsyncMock, patch
    from middleware.core.app import create_app
    from middleware.core.config import ConfigError, resolve_safety_tuning_defaults

    repo_root = Path(__file__).resolve().parents[1]
    base_cfg = validate_config({"robot_profiles": {"root": str(repo_root / "adapters" / "robots"), "active": "x1"}})
    for bad_profile in ("../etc", "x1/../../secret", ".hidden", "   "):
        with pytest.raises(ConfigError):
            resolve_safety_tuning_defaults(base_cfg, tmp_path, profile_override=bad_profile)

    async def scenario():
        cfg_path = tmp_path / "config.yaml"
        store = ConfigStore(cfg_path)
        store.save(
            validate_config(
                {
                    "ros": {"enabled": False},
                    "vr": {"enabled": False},
                    "robot_profiles": {"root": str(repo_root / "adapters" / "robots"), "active": "x1"},
                }
            )
        )
        with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
            MiddlewareRuntime, "stop", AsyncMock()
        ):
            app = create_app(store)
            async with TestClient(TestServer(app)) as client:
                bad_resp = await client.get("/api/config/defaults?profile=../../etc")
                assert bad_resp.status == 400
                bad_json = await bad_resp.json()
                assert bad_json["code"] == "INVALID_PROFILE"

                ws_resp = await client.get("/api/config/defaults?profile=%20%20")
                assert ws_resp.status == 400

                good_resp = await client.get("/api/config/defaults?profile=x1")
                assert good_resp.status == 200
                good_json = await good_resp.json()
                assert good_json["profile_id"] == "x1"

                ws1 = await client.ws_connect("/ws")
                first_msg = await ws1.receive_json()
                assert first_msg["kind"] == "connected"
                assert first_msg["payload"]["websocket_clients"] == 1

                ws2 = await client.ws_connect("/ws")
                second_msg = await ws2.receive_json()
                assert second_msg["kind"] == "connected"
                assert second_msg["payload"]["websocket_clients"] == 2

                await ws2.close()
                await ws1.close()

    asyncio.run(scenario())
