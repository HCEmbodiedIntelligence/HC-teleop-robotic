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
        "resume_safety",
        "reset_inference",
        "clear_arms",
    ]
    reset_action = next(a for a in by_code["intervention_fault"]["actions"] if a["id"] == "reset_inference")
    assert "待推理端支持" in reset_action["label"]
    assert [a["id"] for a in by_code["safety_stop_active"]["actions"]] == [
        "resume_safety",
        "clear_arms",
    ]

    # When software safety stop is NOT latched, intervention_fault routes primary action to recover_intervention.
    unlatched = evaluate_active_blockers(
        {
            "runtime_mode": "teleop",
            "safety_stop_active": False,
            "safety_reason": "",
            "ros": {
                "state": "running",
                "ownership": {"state": "FAULT", "reason": "feedback paused"},
                "topic_health": {},
            },
        }
    )
    by_code_unlatched = {item["code"]: item for item in unlatched["items"]}
    assert [a["id"] for a in by_code_unlatched["intervention_fault"]["actions"]] == [
        "recover_intervention",
        "reset_inference",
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
        ("jog_publish", ("/control/motion/reset", "std_msgs/msg/String", {"data": body}))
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


def test_active_blockers_empty_message_and_warning_does_not_mask_recent_errors():
    # P1-1: Empty / whitespace-only error message must never raise IndexError.
    res = evaluate_active_blockers(
        {
            "safety_stop_active": True,
            "safety_reason": "middleware startup",
            "ros": {"state": "running", "topic_health": {}},
        },
        diagnostics_summary=[
            {"subsystem": "hardware", "recent_errors": 2, "latest_error": {"message": "   \n  "}},
            {"subsystem": "middleware", "recent_errors": 1, "latest_error": {"message": ""}},
            # P2-9: control warning (startup safety lock) must NOT hide control recent_errors.
            {"subsystem": "control", "recent_errors": 3, "latest_error": {"message": "control loop fault"}},
        ],
    )
    recent_by_sub = {
        item["subsystem"]: item
        for item in res["items"]
        if item["code"] == "recent_subsystem_error"
    }
    assert set(recent_by_sub) == {"hardware", "middleware", "control"}
    assert recent_by_sub["control"]["detail"] == "control loop fault"
    assert recent_by_sub["hardware"]["detail"] == "请切换至运行日志页查看详情"

    # A blocked item in the same subsystem still deduplicates recent_subsystem_error.
    blocked_res = evaluate_active_blockers(
        {
            "safety_stop_active": True,
            "safety_reason": "estop pressed",
            "ros": {"state": "running", "topic_health": {}},
        },
        diagnostics_summary=[
            {"subsystem": "control", "recent_errors": 3, "latest_error": {"message": "control loop fault"}},
        ],
    )
    assert not any(
        item["code"] == "recent_subsystem_error" and item["subsystem"] == "control"
        for item in blocked_res["items"]
    )


def test_ws_broadcaster_buffers_discrete_events_during_handshake_and_closes_all():
    from middleware.core.media.ws_broadcaster import WebSocketBroadcaster

    class _FakeWS:
        def __init__(self):
            self.sent: list[dict] = []
            self.closed = False

        async def send_str(self, payload: str):
            self.sent.append(json.loads(payload))

        async def close(self, code=1000, message=b""):
            self.closed = True

    async def exercise():
        b = WebSocketBroadcaster()
        ws = _FakeWS()
        b.begin_handshake(ws)
        assert ws in b.clients

        # Discrete event during handshake is buffered; high-frequency status is skipped until connected.
        await b.broadcast({"kind": "status", "payload": {"tick": 1}})
        await b.broadcast({"kind": "safety_stop", "payload": {"reason": "estop during handshake"}})
        assert ws.sent == []

        ok = await b.finish_handshake(ws, {"kind": "connected", "payload": {"websocket_clients": 1}})
        assert ok is True
        assert [m["kind"] for m in ws.sent] == ["connected", "safety_stop"]
        assert ws.sent[1]["payload"]["reason"] == "estop during handshake"

        # close_all closes handshaking sockets cleanly as well.
        ws_hs = _FakeWS()
        b.begin_handshake(ws_hs)
        await b.close_all()
        assert ws.closed is True and ws_hs.closed is True
        assert not b.clients and not b._handshaking

    asyncio.run(exercise())


def test_teleop_api_rejects_non_object_json_rejected_source_and_restart_conflicts(tmp_path: Path):
    async def exercise():
        published: list[tuple[str, dict]] = []
        source_calls: list[str] = []
        restart_started = asyncio.Event()
        release_restart = asyncio.Event()
        restart_count = 0

        class _FakeRos:
            def __init__(self):
                self.ownership = SimpleNamespace(active=False, state="OFF", dagger_enabled=False)
                self.allow_source = False

            def status(self):
                return {"state": "running", "command_mux": {"source": "vr"}}

            def set_control_source(self, src):
                source_calls.append(src)
                return self.allow_source

            def publish(self, topic, _msg_type, data):
                published.append((topic, data))
                return True

            def submit_jog_command(self, _payload):
                return True

        cfg_path = tmp_path / "config.yaml"
        store = ConfigStore(cfg_path)
        store.save(validate_config({"ros": {"command_mux": {"source": "vr"}}}))
        saved_calls: list[dict] = []
        orig_save = store.save
        store.save = lambda val: (saved_calls.append(val) or orig_save(val))  # type: ignore[method-assign]

        class _FakeCtrl:
            enabled = True

            def status(self):
                return {"state": "running"}

        class _FakeRuntime:
            def __init__(self):
                self.config = validate_config({"ros": {"command_mux": {"source": "vr"}}})
                self.ros = _FakeRos()
                self.recorder = SimpleNamespace(
                    is_recording=lambda: False,
                    status=lambda: {"recording": False, "writer_pid": None, "export_state": "idle"},
                )
                self.player = SimpleNamespace(status=lambda: {"is_active": False})
                self.control_runtime = _FakeCtrl()
                self.vr = None
                self.events: list[dict] = []

            def emit(self, ev, _outs):
                self.events.append(ev)

            def _on_safety_event(self, _reason):
                pass

            def _on_safety_resume(self, _reason, **_kw):
                return True

            async def restart(self, _cfg):
                nonlocal restart_count
                restart_count += 1
                restart_started.set()
                await release_restart.wait()

        runtime = _FakeRuntime()
        app = web.Application()
        # No simulation object passed (sim_lock is None) to test fallback_restart_lock.
        register_teleop_routes(app, store, runtime, simulation=None)

        async with TestClient(TestServer(app)) as client:
            # P2-3: Non-object JSON bodies return 400 on non-estop endpoints.
            for ep in (
                "/api/teleop/clear_errors",
                "/api/control/inference/reset",
                "/api/teleop/source",
                "/api/safety/resume",
            ):
                for raw in (b"[]", b'"str"', b"123", b"{bad"):
                    resp = await client.post(ep, data=raw, headers={"Content-Type": "application/json"})
                    assert resp.status == 400, f"{ep} with {raw!r} returned {resp.status}"

            # P2-4: Emergency stop MUST still execute even with malformed or non-object bodies.
            estop_events: list[str] = []
            runtime._on_safety_event = estop_events.append
            for raw in (b"[]", b"{bad", b"plain"):
                resp = await client.post("/api/safety/stop", data=raw, headers={"Content-Type": "application/json"})
                assert resp.status == 202
            assert len(estop_events) == 3

            # P2-2: When set_control_source returns False, API returns 429 and mutates nothing.
            resp_rej = await client.post("/api/teleop/source", json={"source": "motion"})
            assert resp_rej.status == 429
            body_rej = await resp_rej.json()
            assert body_rej["accepted"] is False
            assert body_rej["source"] == "vr"
            assert runtime.config["ros"]["command_mux"]["source"] == "vr"
            assert published == [] and saved_calls == []

            # P2-4: When store.save fails AND rollback is rejected, keep runtime.config synced with live source.
            def _fail_save_exc(_val):
                raise OSError("disk read-only")

            store.save = _fail_save_exc  # type: ignore[method-assign]
            runtime.ros.allow_source = True
            orig_set_src = runtime.ros.set_control_source

            def _accept_forward_reject_rollback(src):
                if src == "motion":
                    source_calls.append(src)
                    return True
                source_calls.append(src)
                return False

            runtime.ros.set_control_source = _accept_forward_reject_rollback
            resp_rb_fail = await client.post("/api/teleop/source", json={"source": "motion"})
            assert resp_rb_fail.status == 500
            rb_body = await resp_rb_fail.json()
            assert rb_body["rolled_back"] is False
            assert rb_body["source"] == "motion"
            assert runtime.config["ros"]["command_mux"]["source"] == "motion"
            runtime.ros.set_control_source = orig_set_src
            store.save = lambda val: (saved_calls.append(val) or orig_save(val))  # type: ignore[method-assign]

            # P2-4: HOLD ownership state, exporting/writer_pid, and failing recorder.status() fail closed (409).
            runtime.ros.ownership.state = "HOLD"
            assert (await client.post("/api/control/restart")).status == 409
            runtime.ros.ownership.state = "OFF"

            runtime.recorder = SimpleNamespace(
                is_recording=lambda: False,
                status=lambda: {"recording": False, "writer_pid": 4242, "export_state": "exporting"},
            )
            assert (await client.post("/api/control/restart")).status == 409

            def _broken_rec_status():
                raise RuntimeError("ipc broken")

            runtime.recorder = SimpleNamespace(
                is_recording=lambda: False,
                status=_broken_rec_status,
            )
            assert (await client.post("/api/control/restart")).status == 409

            # P2-4: Concurrent restarts serialize under fallback_restart_lock when sim_lock is None.
            runtime.recorder = SimpleNamespace(
                is_recording=lambda: False,
                status=lambda: {"recording": False, "writer_pid": None, "export_state": "idle"},
            )
            t1 = asyncio.create_task(client.post("/api/control/restart"))
            await restart_started.wait()
            t2 = asyncio.create_task(client.post("/api/control/restart"))
            await asyncio.sleep(0.05)
            assert restart_count == 1
            release_restart.set()
            r1, r2 = await asyncio.gather(t1, t2)
            assert r1.status == 200 and r2.status == 200
            assert restart_count == 2

    asyncio.run(exercise())


def test_isolated_ros_bridge_forwards_top_level_qos_events_without_control_actor():
    from middleware.core.control.control_proxies import IsolatedRosBridge

    proxy = IsolatedRosBridge.__new__(IsolatedRosBridge)
    proxy._telemetry = SimpleNamespace(
        status=lambda: {
            "state": "running",
            "topic_health": {},
            "qos_events": {
                "active": True,
                "mismatch_total": 3,
                "mismatches": [
                    {
                        "node": "telemetry_node",
                        "topic": "/observation/joint_states",
                        "endpoint_kind": "subscription",
                        "event_type": "INCOMPATIBLE_QOS",
                        "count": 3,
                    }
                ],
            },
        }
    )
    proxy._client = SimpleNamespace(
        snapshot=lambda: {
            "state": "running",
            "qos_events": {
                "active": True,
                "mismatch_total": 2,
                "mismatches": [
                    {
                        "node": "control_node",
                        "topic": "/observation/joint_states",
                        "endpoint_kind": "subscription",
                        "event_type": "INCOMPATIBLE_QOS",
                        "count": 2,
                    }
                ],
            },
        }
    )
    snap = proxy.status()
    assert snap["qos_events"]["active"] is True
    assert len(snap["qos_events"]["mismatches"]) == 1
    assert snap["qos_events"]["mismatches"][0]["count"] == 5
    assert snap["qos_events"]["mismatch_total"] == 5
    assert "total_events" not in snap["qos_events"]
    blockers = evaluate_active_blockers({"runtime_mode": "teleop", "ros": snap})
    assert any(item["code"] == "qos_mismatch" for item in blockers["items"])


def test_active_blockers_does_not_downgrade_faults_containing_explicit_resume():
    fault = evaluate_active_blockers(
        {
            "safety_stop_active": True,
            "safety_reason": "control process exited; explicit resume required",
            "ros": {"state": "running", "topic_health": {}},
        }
    )
    assert fault["state"] == "blocked"
    safety_item = next(i for i in fault["items"] if i["code"] == "safety_stop_active")
    assert safety_item["severity"] == "blocked"

    routine = evaluate_active_blockers(
        {
            "safety_stop_active": True,
            "safety_reason": "loading control configuration; explicit resume required",
            "ros": {"state": "running", "topic_health": {}},
        }
    )
    assert routine["state"] == "warning"
    routine_item = next(i for i in routine["items"] if i["code"] == "safety_stop_active")
    assert routine_item["severity"] == "warning"


def test_build_hardware_manifest_handles_corrupt_yaml_without_crashing(tmp_path: Path):
    pdir = tmp_path / "robots" / "badbot"
    pdir.mkdir(parents=True)
    (pdir / "arm_teleop.yaml").write_text(":\n  - [\ninvalid\n", encoding="utf-8")
    cfg = validate_config({"robot_profiles": {"root": str(tmp_path / "robots"), "active": "badbot"}})
    runtime = MiddlewareRuntime(cfg, tmp_path)
    manifest = runtime._build_hardware_manifest()
    assert manifest["active_profile_id"] == "badbot"
    assert manifest["profile_mismatch"] is None


def test_resolve_safety_tuning_defaults_rejects_bool_and_caches_git_head(tmp_path: Path, monkeypatch):
    import yaml
    from middleware.core import config as cfg_mod

    custom_root = tmp_path / "robots"
    bot_dir = custom_root / "boolbot"
    bot_dir.mkdir(parents=True)
    (bot_dir / "middleware.yaml").write_text(
        yaml.safe_dump(
            {
                "vr": {"web_pose_hz": 999},
                "ros": {
                    "command_mux": {"hardware_ready_timeout_sec": 0.001},
                    "intervention": {
                        "max_arm_velocity_rad_s": True,
                        "max_target_error_rad": float("nan"),
                        "peer_heartbeat_timeout_sec": 99.0,
                        "automatic_recording": "yes",
                    },
                },
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    base_cfg = validate_config({"robot_profiles": {"root": str(custom_root), "active": "boolbot"}})
    res = cfg_mod.resolve_safety_tuning_defaults(base_cfg, tmp_path, profile_override="boolbot")
    assert res["defaults"]["vr.web_pose_hz"] == float(cfg_mod.ROBOT_MIDDLEWARE_DEFAULTS["vr"]["web_pose_hz"])
    assert res["defaults"]["ros.command_mux.hardware_ready_timeout_sec"] == 0.5
    assert res["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 0.25
    assert res["defaults"]["ros.intervention.max_target_error_rad"] == 0.30
    assert res["defaults"]["ros.intervention.peer_heartbeat_timeout_sec"] == 1.0
    assert res["defaults"]["ros.intervention.automatic_recording"] is True

    # Git HEAD bytes cache avoids repeated git subprocess spawns (isolated temp repo for Docker portability).
    git_repo = tmp_path / "git_cache_repo"
    mw_dir = git_repo / "adapters" / "robots" / "x1"
    mw_dir.mkdir(parents=True)
    mw_path = mw_dir / "middleware.yaml"
    mw_path.write_text("safety:\n  enabled: true\n", encoding="utf-8")
    real_run = cfg_mod.subprocess.run
    real_run(["git", "init", "-q"], cwd=git_repo, check=True)
    real_run(["git", "config", "user.email", "test@example.com"], cwd=git_repo, check=True)
    real_run(["git", "config", "user.name", "Test"], cwd=git_repo, check=True)
    real_run(["git", "add", "adapters/robots/x1/middleware.yaml"], cwd=git_repo, check=True)
    real_run(["git", "commit", "-q", "-m", "init"], cwd=git_repo, check=True)
    cfg_mod._GIT_HEAD_BYTES_CACHE.clear()
    calls = 0

    def _counting_run(*args, **kwargs):
        nonlocal calls
        calls += 1
        return real_run(*args, **kwargs)

    monkeypatch.setattr(cfg_mod.subprocess, "run", _counting_run)
    first = cfg_mod._read_git_head_bytes(mw_path)
    first_calls = calls
    second = cfg_mod._read_git_head_bytes(mw_path)
    assert first is not None and second == first
    assert first_calls > 0 and calls == first_calls


def test_static_assets_emit_no_cache_header(tmp_path: Path):
    from unittest.mock import AsyncMock, patch
    from middleware.core.app import create_app

    async def exercise():
        store = ConfigStore(tmp_path / "config.yaml")
        store.save(validate_config({"ros": {"enabled": False}, "vr": {"enabled": False}}))
        with patch.object(MiddlewareRuntime, "start", AsyncMock()), patch.object(
            MiddlewareRuntime, "stop", AsyncMock()
        ):
            app = create_app(store)
            async with TestClient(TestServer(app)) as client:
                resp = await client.get("/static/modules/main.js?v=1")
                assert resp.status == 200
                assert resp.headers.get("Cache-Control") == "no-cache"

    asyncio.run(exercise())


def test_step3_journald_source_read_journal_protected_and_ros_diagnostics(tmp_path):
    """Step 3: cursor-tracked JournaldLogSource, _read_journal protected alerts, and ROS /diagnostics."""
    import json as _json
    import time as _time
    from types import SimpleNamespace
    from middleware.core.diagnostic_logs import DiagnosticLogs, JournaldLogSource
    from middleware.core.control.ros_diagnostics_publisher import (
        LEVEL_ERROR,
        LEVEL_OK,
        LEVEL_WARN,
        build_diagnostic_entries,
    )

    # 1. JournaldLogSource disabled by default -> zero subprocess calls
    calls = []
    disabled_src = JournaldLogSource([], runner=lambda cmd: calls.append(cmd))
    assert disabled_src.enabled is False
    assert disabled_src.poll() == []
    assert calls == []

    # 2. Cursor-tracked journald polling filters priorities 0..4 and advances --after-cursor
    responses = [
        SimpleNamespace(
            returncode=0,
            stdout="\n".join([
                _json.dumps({
                    "__CURSOR": "s=cur1;i=1",
                    "__REALTIME_TIMESTAMP": str(int(_time.time() * 1_000_000)),
                    "PRIORITY": "3",
                    "_SYSTEMD_UNIT": "hc-teleop.service",
                    "MESSAGE": "ethercat slave fault detected",
                }),
                _json.dumps({
                    "__CURSOR": "s=cur2;i=2",
                    "__REALTIME_TIMESTAMP": str(int(_time.time() * 1_000_000)),
                    "PRIORITY": "6",
                    "_SYSTEMD_UNIT": "hc-teleop.service",
                    "MESSAGE": "routine info ignored",
                }),
            ]),
        ),
        SimpleNamespace(
            returncode=0,
            stdout=_json.dumps({
                "__CURSOR": "s=cur3;i=3",
                "__REALTIME_TIMESTAMP": str(int(_time.time() * 1_000_000)),
                "PRIORITY": "4",
                "_SYSTEMD_UNIT": "hc-teleop.service",
                "MESSAGE": "high jitter warning",
            }),
        ),
    ]
    seen_cmds = []

    def fake_runner(cmd):
        seen_cmds.append(list(cmd))
        return responses.pop(0)

    src = JournaldLogSource(["hc-teleop.service"], since_epoch=_time.time(), runner=fake_runner)
    assert src.enabled is True
    batch1 = src.poll()
    assert len(batch1) == 1
    assert batch1[0]["payload"]["level"] == "error"
    assert batch1[0]["source"] == "journald:hc-teleop.service"
    assert any(arg.startswith("--since=@") for arg in seen_cmds[0])

    batch2 = src.poll()
    assert len(batch2) == 1
    assert batch2[0]["payload"]["level"] == "warning"
    assert "--after-cursor=s=cur2;i=2" in seen_cmds[1]

    # 3. _read_journal preserves earlier errors/warnings even when > max_entries INFO lines follow
    log_dir = tmp_path / "runtime" / "middleware_logs" / "session_20261227_000001"
    log_dir.mkdir(parents=True)
    journal_path = log_dir / "diagnostic_events.jsonl"
    lines = [
        _json.dumps({"id": 1, "level": "error", "subsystem": "control", "message": "early fatal fault"}),
        _json.dumps({"id": 2, "level": "warning", "subsystem": "control", "message": "early warning"}),
    ]
    for idx in range(3, 45):
        lines.append(_json.dumps({"id": idx, "level": "info", "subsystem": "system", "message": f"info {idx}"}))
    journal_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    diag_logs = DiagnosticLogs(tmp_path, log_dir=log_dir, max_entries=10)
    recovered = diag_logs._read_journal(log_dir)
    recovered_ids = {item["id"] for item in recovered}
    assert 1 in recovered_ids and 2 in recovered_ids, "Historical errors/warnings must survive max_entries ring wrap"
    assert 44 in recovered_ids

    # 4. ROS /diagnostics pure-Python entry builder (verified against real infer_manifest_from_observations keys)
    from middleware.core.robot.hardware_manifest import infer_manifest_from_observations

    real_manifest = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=["arm_l1", "arm_r1"],
        expected_waist_joints=["leg_1", "leg_2", "zhi"],
        observed_joint_names=["leg_1", "leg_2", "zhi", "arm_l1", "arm_r1"],
    )
    entries = build_diagnostic_entries({
        "active_blockers": {"state": "ready", "headline": "系统就绪", "items": []},
        "hardware_manifest": real_manifest,
        "ros": {
            "state": "running",
            "domain_id": 14,
            "qos_events": {"mismatch_total": 0, "mismatches": []},
            "topic_health": {"/action/joint_states": {"state": "low_rate", "hz": 45.0, "min_hz": 50.0}},
        },
        "performance": {"bottleneck": {"state": "warning", "source": "disk_io", "headline": "磁盘 IO 偏高"}},
    })
    by_name = {e["name"]: e for e in entries}
    assert by_name["HC/ActiveBlockers"]["level"] == LEVEL_OK
    assert by_name["HC/HardwareManifest"]["level"] == LEVEL_OK
    assert by_name["HC/HardwareManifest"]["values"]["robot_model"] == "x1"
    assert by_name["HC/HardwareManifest"]["values"]["observed_joint_count"] == "5"
    assert "arm_mode" not in by_name["HC/HardwareManifest"]["values"]
    assert by_name["HC/Performance"]["level"] == LEVEL_WARN
    assert by_name["HC/Topic/action/joint_states"]["level"] == LEVEL_WARN

    mismatch_entries = build_diagnostic_entries({
        "hardware_manifest": {"profile_mismatch": {"message": "left arm missing"}, "controllable_groups": {}},
    })
    assert mismatch_entries[0]["level"] == LEVEL_ERROR

    # 4b. MiddlewareRuntime.diagnostics_status() reuses fresh status snapshot without recomputing
    rt = MiddlewareRuntime(validate_config({"ros": {"enabled": False}, "vr": {"enabled": False}}), tmp_path)
    status_calls = [0]
    orig_status = rt.status

    def _counting_status():
        status_calls[0] += 1
        return orig_status()

    rt.status = _counting_status  # type: ignore[method-assign]
    snap1 = rt.diagnostics_status(max_age_s=2.0)
    assert status_calls[0] == 1 and snap1["status"] == "ok"
    snap2 = rt.diagnostics_status(max_age_s=2.0)
    assert status_calls[0] == 1 and snap2 is snap1
    # Stale snapshot triggers a fresh status() call
    rt._last_status_snapshot = (rt._last_status_snapshot[0] - 5.0, snap1)
    rt.diagnostics_status(max_age_s=2.0)
    assert status_calls[0] == 2

    # 4c. RosBridgeRunner runs /diagnostics publishing on a dedicated thread, never on _spin_normal_loop
    import threading as _threading
    from middleware.core.control import ros_diagnostics_publisher as _rdp
    from middleware.core.control.ros_bridge_runner import RosBridgeRunner

    provider_threads: list[str] = []
    published_ev = _threading.Event()
    orig_pub_fn = _rdp.publish_diagnostic_array

    def _fake_publish(_node, _pub, _payload):
        published_ev.set()
        return 1

    _rdp.publish_diagnostic_array = _fake_publish  # type: ignore[assignment]
    try:
        stop_ev = _threading.Event()
        fake_bridge = SimpleNamespace(
            _stop=stop_ev,
            _control_actor_mode=False,
            _qos_event_observer=None,
            config={"publish_ros_diagnostics": True},
            _diagnostics_status_provider=lambda: (
                provider_threads.append(_threading.current_thread().name) or {"status": "ok"}
            ),
            status=lambda: {"status": "ok"},
        )
        runner = RosBridgeRunner(fake_bridge)
        runner.telemetry_node = SimpleNamespace()
        runner._diagnostics_stop.clear()
        runner.diagnostics_thread = _threading.Thread(
            target=runner._diagnostics_publish_loop,
            args=(object(),),
            name="ros-diagnostics-publisher",
            daemon=True,
        )
        runner.diagnostics_thread.start()
        assert published_ev.wait(timeout=2.0)
        assert provider_threads and all(name == "ros-diagnostics-publisher" for name in provider_threads)
        stop_ev.set()
        runner._diagnostics_stop.set()
        runner.diagnostics_thread.join(timeout=2.0)
        assert not runner.diagnostics_thread.is_alive()
    finally:
        _rdp.publish_diagnostic_array = orig_pub_fn  # type: ignore[assignment]

    # 5. JournaldLogSource filters [HC-DIAG ERROR]/[HC-DIAG WARNING] (including ANSI-colored echoes)
    echo_resp = SimpleNamespace(
        returncode=0,
        stdout="\n".join([
            _json.dumps({
                "__CURSOR": "s=cur4;i=1",
                "__REALTIME_TIMESTAMP": str(int(_time.time() * 1_000_000)),
                "PRIORITY": "3",
                "_SYSTEMD_UNIT": "hc-teleop.service",
                "MESSAGE": "\x1b[1;31m[HC-DIAG ERROR] [journald:hc-teleop.service] self echo\x1b[0m",
            }),
            _json.dumps({
                "__CURSOR": "s=cur4;i=2",
                "__REALTIME_TIMESTAMP": str(int(_time.time() * 1_000_000)),
                "PRIORITY": "4",
                "_SYSTEMD_UNIT": "hc-teleop.service",
                "MESSAGE": "[HC-DIAG WARNING] [control] warning echo",
            }),
            _json.dumps({
                "__CURSOR": "s=cur4;i=3",
                "__REALTIME_TIMESTAMP": str(int(_time.time() * 1_000_000)),
                "PRIORITY": "3",
                "_SYSTEMD_UNIT": "hc-teleop.service",
                "MESSAGE": "real kernel hardware fault",
            }),
        ]),
    )
    echo_src = JournaldLogSource(["hc-teleop.service"], since_epoch=_time.time(), runner=lambda _cmd: echo_resp)
    echo_batch = echo_src.poll()
    assert len(echo_batch) == 1
    assert echo_batch[0]["payload"]["message"] == "real kernel hardware fault"

    # 5b. Live Linux journald roundtrip when host /run/systemd/journal/socket + journalctl are readable
    import os as _os
    import shutil as _shutil
    from middleware.core.diagnostic_logs import JournaldWriter
    if _os.path.exists("/run/systemd/journal/socket") and _shutil.which("journalctl"):
        probe_tag = f"hc-pytest-{int(_time.time() * 1000)}"
        probe_t0 = _time.time() - 2.0
        writer = JournaldWriter(enabled=True, identifier=probe_tag)
        try:
            assert writer.write(
                {"level": "warning", "source": "ros_bridge", "subsystem": "control", "kind": "log",
                 "message": f"live journald roundtrip {probe_tag}"},
                session_id="testsession",
            ) is True
            live_src = JournaldLogSource(identifiers=[probe_tag], since_epoch=probe_t0)
            deadline = _time.monotonic() + 2.0
            found = []
            while _time.monotonic() < deadline and not found:
                q_res = live_src.query(scope="unit", unit=probe_tag, priority="all", since="15m", lines=10)
                if q_res.get("error"):
                    break
                found = [e for e in q_res.get("entries", []) if probe_tag in e.get("message", "")]
                if not found:
                    _time.sleep(0.05)
            if found:
                assert found[0]["subsystem"] == "control"
                assert found[0]["level"] == "warning"
                # poll() must structurally skip HC_DIAG_EMITTED=1 records from JournaldWriter
                assert live_src.poll() == []
        finally:
            writer.close()


def test_control_worker_forwards_terminal_bridge_error():
    import queue as _queue
    from middleware.core.control.control_worker import ControlWorkerHost

    class _FakeVal:
        def __init__(self, val):
            self.value = val
            self._lock = __import__("threading").Lock()

        def get_lock(self):
            return self._lock

    class _FakeEvent:
        def __init__(self):
            self._set = False

        def is_set(self):
            return self._set

        def set(self):
            self._set = True

    class _FakeQueue(_queue.Queue):
        def cancel_join_thread(self):
            pass

        def close(self):
            pass

        def join_thread(self):
            pass

    class _FailingBridge:
        def __init__(self, _cfg, _emit):
            self._output_epoch = 0
            self._command_output_enabled = False
            self._estop_latched = False
            self.ownership = SimpleNamespace(active=False, state="OFF", snapshot=lambda: {"state": "OFF"}, ros_clock=lambda: 0)
            self._status = {"state": "starting", "error": None}

        def _revoke_locked(self, **_kw):
            pass

        def status(self):
            return dict(self._status)

        def _run(self):
            # Mimic RosBridgeRunner.run() catching an Exception and setting state='error' without re-raising
            self._status = {"state": "error", "error": "RuntimeError: missing _v23_ik_cpp"}

    status_q = _FakeQueue(maxsize=2)
    channels = {
        "boot": "boot-err-test",
        "parent_pid": 1,
        "parent_generation": _FakeVal(0),
        "core_epoch": _FakeVal(-1),
        "ownership_active": _FakeVal(False),
        "capture_ready": _FakeVal(False),
        "capture_ready_at": _FakeVal(0.0),
        "failure_stop": _FakeEvent(),
        "observer_ros_enabled": False,
        "status": status_q,
        "observers": _FakeQueue(maxsize=4),
        "observer_ros": _FakeQueue(maxsize=4),
        "replay": _FakeQueue(maxsize=4),
        "hooks": _FakeQueue(maxsize=4),
        "hook_replies": _FakeQueue(maxsize=4),
    }
    host = ControlWorkerHost(
        {"node_name": "test_err_worker"},
        channels,
        None,
        bridge_factory=_FailingBridge,
        parent_liveness_cls=lambda _pid: SimpleNamespace(is_alive=lambda: True, parent=None),
    )
    host.run()
    posted = status_q.get_nowait()
    assert posted["state"] == "error"
    assert "missing _v23_ik_cpp" in posted["error"]
