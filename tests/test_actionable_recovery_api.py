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


def test_audit_regressions_logs_manifest_config_profiles_and_proxy(tmp_path: Path):
    import os
    import time
    from unittest.mock import Mock
    from middleware.core.config import ConfigError, ConfigStore, resolve_safety_tuning_defaults, validate_config
    from middleware.core.control.control_proxies import IsolatedRosBridge
    from middleware.core.diagnostic_logs import (
        DiagnosticLogs,
        _filter_journal_message,
        _infer_text_level,
    )
    from middleware.core.robot.hardware_manifest import infer_manifest_from_observations
    from middleware.core.robot.robot_profiles import RobotProfileError, RobotProfileManager

    # P1-2 + P2-8 + P3-7b: journald message filtering, severity precision,
    # separated protected errors/warnings, and non-truncating export (zero disk file tailing).
    project = tmp_path / "proj"
    mw_dir = project / "runtime/middleware_logs/session_20261225_000000/middleware"
    mw_dir.mkdir(parents=True)
    now_us = str(int(time.time() * 1_000_000))
    j_batches = [
        SimpleNamespace(
            returncode=0,
            stdout="\n".join([
                json.dumps({
                    "__CURSOR": "s=a1;i=1",
                    "__REALTIME_TIMESTAMP": now_us,
                    "PRIORITY": "6",
                    "_SYSTEMD_UNIT": "hc-x1.service",
                    "MESSAGE": "[ERROR] fresh wake-up failure",
                }),
                json.dumps({
                    "__CURSOR": "s=a1;i=2",
                    "__REALTIME_TIMESTAMP": now_us,
                    "PRIORITY": "6",
                    "_SYSTEMD_UNIT": "hc-x1.service",
                    "MESSAGE": "Traceback (most recent call last):\n  File \"real.py\", line 9\nRuntimeError: boom",
                }),
                json.dumps({
                    "__CURSOR": "s=a1;i=3",
                    "__REALTIME_TIMESTAMP": now_us,
                    "PRIORITY": "6",
                    "_SYSTEMD_UNIT": "hc-x1.service",
                    "MESSAGE": "WARN: live untimestamped warning",
                }),
            ]),
        )
    ]

    svc = DiagnosticLogs(
        project,
        mw_dir,
        max_entries=20,
        poll_interval=0.02,
        journald_units=["hc-x1.service"],
        journald_runner=lambda _cmd: j_batches.pop(0) if j_batches else SimpleNamespace(returncode=0, stdout=""),
    )
    assert not hasattr(svc, "_tail")
    svc._poll_journald()
    snap = svc.snapshot(level="error")
    assert any("fresh wake-up failure" in e["message"] for e in snap["entries"])
    assert any("real.py" in e["message"] for e in snap["entries"])
    assert any("live untimestamped warning" in e["message"] for e in svc.snapshot(level="warning")["entries"])

    # Severity regex precision & line-scoped noise/HC-DIAG filtering.
    def _lvl(line: str) -> str:
        filtered = _filter_journal_message(line)
        return _infer_text_level(filtered) if filtered else "filtered"

    assert _lvl("[ERROR: bad state] failed") == "error"
    assert _lvl("WARN: slow frame") == "warning"
    assert _lvl("ERR: socket closed") == "error"
    assert _lvl("FATAL: panic") == "critical"
    assert _lvl("maxError: 0.012") == "info"
    assert _lvl("positionError: 0.004") == "info"
    assert _lvl("[0 Error]") == "info"
    assert _lvl("[No Error]") == "info"
    assert _lvl("NvMMLiteOpen\n[ERROR] real gpu fault") == "error"
    assert _lvl("[HC-DIAG ERROR] echoed line") == "filtered"

    # Warnings cannot evict protected errors, and export() keeps newest entries past max_entries.
    svc._append(svc._normalize({"kind": "log", "source": "s", "payload": {"level": "error", "message": "critical keep me"}, "event_id": "keep_err"}))
    for i in range(80):
        svc._append(svc._normalize({"kind": "log", "source": "s", "payload": {"level": "warning", "message": f"warn {i}"}, "event_id": f"w_{i}"}))
    assert any("critical keep me" in e["message"] for e in svc.snapshot(level="error")["entries"])
    exported_lines = [line for line in svc.export().splitlines() if line.strip()]
    assert any("warn 79" in line for line in exported_lines)
    svc.close()

    # P2-10: hardware_manifest arm enabled consistency, tighter partial mismatch, and joint TTL.
    exp_arms = [f"Joint{i}_R" for i in range(1, 8)] + [f"Joint{i}_L" for i in range(1, 8)]
    m_disabled = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=exp_arms,
        observed_joint_names=exp_arms,
        drag_status={
            "left": {"enabled": False, "control_enabled": True},
            "right": {"enabled": True, "control_enabled": True},
        },
    )
    assert m_disabled["controllable_groups"]["left_arm"] is False
    assert m_disabled["controllable_groups"]["right_arm"] is True
    # Complete single arm (7/14) passes; partial 3/14 triggers missing_expected_arm_joints.
    m_single = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=exp_arms,
        observed_joint_names=exp_arms[:7],
    )
    assert m_single["profile_mismatch"] is None
    m_partial = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=exp_arms,
        observed_joint_names=exp_arms[:3],
    )
    assert m_partial["profile_mismatch"]["kind"] == "missing_expected_arm_joints"
    # Stale observations are flagged and cleared.
    m_stale = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=exp_arms,
        observed_joint_names=exp_arms,
        observed_joint_age_s=9.0,
    )
    assert m_stale["joint_observation_stale"] is True
    assert m_stale["joint_names"] == []

    # P3-3: IsolatedRosBridge.status preserves local_qos error/running/moved fields.
    proxy = IsolatedRosBridge.__new__(IsolatedRosBridge)
    proxy._client = Mock()
    proxy._client.snapshot.return_value = {
        "state": "running",
        "qos_events": {
            "enabled": False,
            "running": False,
            "moved": 0,
            "moved_total": 0,
            "restored": 0,
            "error": "",
            "mismatches": [],
        },
    }
    proxy._qos_observer = Mock()
    proxy._qos_observer.status.return_value = {
        "enabled": True,
        "running": True,
        "moved": 2,
        "moved_total": 2,
        "restored": 0,
        "error": "local qos err",
        "mismatches": [{"topic": "/t", "endpoint_kind": "sub", "event_type": "INCOMPATIBLE", "count": 1}],
    }
    proxy._node_name = "test"
    proxy._domain_id = 79
    proxy._telemetry = Mock()
    proxy._telemetry.status.return_value = {
        "state": "running",
        "topic_health": {},
        "qos_events": proxy._qos_observer.status(),
    }
    proxy._client.snapshot.return_value = {
        "state": "running",
        "qos_events": {
            "enabled": False,
            "running": False,
            "moved": 0,
            "moved_total": 0,
            "restored": 0,
            "error": "",
            "mismatches": [],
        },
    }
    merged = proxy.status()
    assert merged["qos_events"]["running"] is True
    assert merged["qos_events"]["moved"] == 2
    assert merged["qos_events"]["error"] == "local qos err"
    assert merged["qos_events"]["mismatch_total"] == 1

    # P3-2: apply_profile rejects non-dict middleware.yaml ([] / false), and defaults handle non-dict sections.
    proot = tmp_path / "profiles"
    bad_p = proot / "badlist"
    bad_p.mkdir(parents=True)
    (bad_p / "middleware.yaml").write_text("- not-a-dict\n", encoding="utf-8")
    store = ConfigStore(tmp_path / "cfg.yaml")
    with pytest.raises(ConfigError):
        store.apply_profile({"robot_profiles": {"root": str(proot), "active": "badlist"}})
    non_dict_res = resolve_safety_tuning_defaults(
        validate_config({"robot_profiles": {"root": str(proot), "active": "badlist"}}),
        tmp_path,
        profile_override="badlist",
    )
    assert isinstance(non_dict_res["defaults"]["safety.enabled"], bool)

    # P3-7a: get_profile_topics rejects symlink escaping profile root.
    outside = tmp_path / "outside"
    outside.mkdir()
    link_p = proot / "escape"
    link_p.symlink_to(outside)
    pstore = RobotProfileManager(proot)
    with pytest.raises(RobotProfileError):
        pstore.get_profile_topics("escape")


def test_set_control_source_preserves_concurrent_config_and_rejects_pending_export(tmp_path: Path):
    from unittest.mock import AsyncMock, Mock, patch
    from middleware.core.app import create_app
    from middleware.core.config import ConfigStore, validate_config

    async def exercise():
        store = ConfigStore(tmp_path / "cfg.yaml")
        store.save(validate_config({"ros": {"enabled": False, "command_mux": {"source": "vr"}}, "vr": {"enabled": False}}))

        # Simulate concurrent config edit happening INSIDE ros.set_control_source().
        from types import SimpleNamespace
        fake_ros = Mock()
        fake_ros.ownership = SimpleNamespace(state="OFF", active=False)
        fake_ros._latest_observed_joint_names = []
        fake_ros._latest_observed_joints_mono = None
        fake_ros._latest_drag_status = None
        fake_ros._latest_teleop_capabilities = None
        fake_ros.status.return_value = {"state": "running", "command_mux": {"source": "vr", "output_enabled": True}}

        def _switch_with_concurrent_edit(src: str) -> bool:
            store.value["camera"]["bitrate_mbps"] = 9.0
            return True

        fake_ros.set_control_source.side_effect = _switch_with_concurrent_edit
        fake_rec = Mock()
        fake_rec.is_recording.return_value = False
        fake_rec.status.return_value = {"recording": False, "writer_pid": None, "export_state": "pending"}

        captured = {}
        real_init = MiddlewareRuntime.__init__

        def _capture_init(self, *args, **kwargs):
            real_init(self, *args, **kwargs)
            captured["runtime"] = self

        with patch.object(MiddlewareRuntime, "__init__", _capture_init), patch.object(
            MiddlewareRuntime, "start", AsyncMock()
        ), patch.object(MiddlewareRuntime, "stop", AsyncMock()):
            app = create_app(store)
            runtime = captured["runtime"]
            runtime.ros = fake_ros
            runtime.recorder = fake_rec
            async with TestClient(TestServer(app)) as client:
                resp = await client.post("/api/teleop/source", json={"source": "motion"})
                assert resp.status == 202
                assert store.value["ros"]["command_mux"]["source"] == "motion"
                assert store.value["camera"]["bitrate_mbps"] == 9.0

                # P3-7c: pending export rejects control restart with 409.
                restart_resp = await client.post("/api/control/restart")
                assert restart_resp.status == 409

                # GET /api/hardware/manifest returns schema payload.
                mf_resp = await client.get("/api/hardware/manifest")
                assert mf_resp.status == 200
                mf_data = await mf_resp.json()
                assert mf_data["schema"] == "hc-hardware-manifest/v1"

    asyncio.run(exercise())


def test_round2_audit_config_lock_manifest_precedence_logs_and_api_errors(tmp_path: Path, monkeypatch):
    import json
    import subprocess
    import threading
    import time
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock, patch
    import middleware.core.config as cfg_mod
    from middleware.core.app import MiddlewareRuntime, create_app
    from middleware.core.config import ConfigStore, validate_config
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.control.safety_controller import SafetyController
    from middleware.core.diagnostic_logs import (
        DiagnosticLogs,
        _filter_journal_message,
        _infer_text_level,
    )
    from middleware.core.robot.hardware_manifest import infer_manifest_from_observations

    # 1. P1-3: Multi-threaded ConfigStore.update preserves every concurrent mutation without lost updates.
    store = ConfigStore(tmp_path / "concurrent_cfg.yaml")
    base_cfg = validate_config({"ros": {"enabled": False}, "vr": {"enabled": False}})
    base_cfg["ros"]["subscriptions"] = []
    store.save(base_cfg)

    barrier = threading.Barrier(12)
    errors: list[Exception] = []

    def _worker(idx: int) -> None:
        try:
            barrier.wait(timeout=5.0)
            def _mut(cfg: dict) -> None:
                cfg["ros"]["subscriptions"].append(
                    {"topic": f"/t_{idx}", "type": "std_msgs/msg/String", "enabled": True, "outputs": ["record"]}
                )
            store.update(_mut)
        except Exception as exc:  # pragma: no cover
            errors.append(exc)

    threads = [threading.Thread(target=_worker, args=(i,)) for i in range(12)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=5.0)
    assert not errors
    topics = {item["topic"] for item in store.value["ros"]["subscriptions"]}
    assert topics == {f"/t_{i}" for i in range(12)}

    # 2. P2-9: Transient git timeout does NOT cache None and does NOT pollute .middleware.defaults.yaml.
    proot = tmp_path / "profiles"
    p_x1 = proot / "x1"
    p_x1.mkdir(parents=True)
    mw_yaml = p_x1 / "middleware.yaml"
    mw_yaml.write_text("safety:\n  enabled: false\n", encoding="utf-8")
    cfg_mod._GIT_HEAD_BYTES_CACHE.clear()

    def _timeout_git(*_a, **_kw):
        raise subprocess.TimeoutExpired(cmd=["git"], timeout=1.5)

    monkeypatch.setattr(cfg_mod.subprocess, "run", _timeout_git)
    assert cfg_mod._read_git_head_bytes(mw_yaml) is None
    assert len(cfg_mod._GIT_HEAD_BYTES_CACHE) == 0

    profile_store = ConfigStore(tmp_path / "p_cfg.yaml")
    dirty_cfg = validate_config({
        "robot_profiles": {"root": str(proot), "active": "x1"},
        "ros": {"enabled": False},
        "vr": {"enabled": False},
        "safety": {"enabled": False},
    })
    profile_store.save(dirty_cfg)
    assert not (p_x1 / ".middleware.defaults.yaml").exists()

    # 3. P1-4 & P2-10: drag_status disabled/readonly takes precedence over teleop_capabilities True,
    # and stale drag_status / teleop_capabilities expire past max_status_age_s.
    exp_arms = [f"Joint{i}_R" for i in range(1, 8)] + [f"Joint{i}_L" for i in range(1, 8)]
    mf_prec = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=exp_arms,
        observed_joint_names=exp_arms,
        drag_status={
            "left": {"enabled": False, "control_enabled": False},
            "right": {"enabled": True, "control_enabled": True},
        },
        teleop_capabilities={"left": True, "right": True},
    )
    assert mf_prec["enabled_groups"]["left_arm"] is False
    assert mf_prec["controllable_groups"]["left_arm"] is False
    assert mf_prec["controllable_groups"]["right_arm"] is True

    mf_expired = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=exp_arms,
        observed_joint_names=exp_arms,
        drag_status={"left": {"enabled": False, "control_enabled": False}},
        teleop_capabilities={"left": True},
        drag_status_age_s=15.0,
        teleop_capabilities_age_s=15.0,
    )
    assert mf_expired["drag_status_stale"] is True
    assert mf_expired["teleop_capabilities_stale"] is True
    assert mf_expired["controllable_groups"] == {}

    # 4. P2-7, P2-8, P3-11, P3-15: ANSI [HC-DIAG ...] filtering, mid-body [INFO] exception priority,
    # and runtime.status() running _causes() before _summary().
    project = tmp_path / "diag_proj"
    mw_dir = project / "runtime/middleware_logs/session_20261225_010000/middleware"
    mw_dir.mkdir(parents=True)

    diag = DiagnosticLogs(project, mw_dir, poll_interval=0.02)
    try:
        assert _filter_journal_message("\033[1;31m[HC-DIAG ERROR] echoed terminal line\033[0m") == ""
        assert _infer_text_level("RuntimeError: motor fault after [INFO] handshake") == "error"
        assert _infer_text_level("2026-12-25 12:00:00 ValueError: bad shape in [DEBUG] mode") == "error"
        assert _infer_text_level("[DEBUG] caught expected ValueError: retry") == "debug"
    finally:
        diag.close()

    # 5. P3-12 & P3-13: submit_jog_command reset_inference schema validation & SafetyController empty-reason FAULT snapshot.
    bridge = RosBridge.__new__(RosBridge)
    enqueued: list[tuple] = []
    bridge._enqueue = lambda kind, data: (enqueued.append((kind, data)) or True)
    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": json.dumps({"action": "wrong"})}) is False
    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": json.dumps({"action": "reset_session", "extra": 1})}) is False
    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": json.dumps({"action": "reset_session", "stamp_ns": True})}) is False
    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": json.dumps({"action": "reset_session", "reason": "x" * 201})}) is False
    assert bridge.submit_jog_command({
        "op": "reset_inference",
        "cmd_json": json.dumps({"action": "reset_session", "reason": "operator_reset", "stamp_ns": 12345}),
    }) is True
    assert len(enqueued) == 1

    sent_vr_events: list[dict] = []
    fake_rt = SimpleNamespace(
        config={"ros": {"command_mux": {"source": "vr"}}},
        _safety_reason="",
        ros=SimpleNamespace(
            status=lambda: {
                "state": "running",
                "command_mux": {"source": "vr", "output_enabled": False},
                "ownership": {"state": "FAULT", "dagger_enabled": True, "reason": ""},
            }
        ),
        vr=SimpleNamespace(
            status=lambda: {"peer": ["192.168.8.50", 9999]},
            send_event=lambda ev: sent_vr_events.append(ev),
        ),
    )
    SafetyController.send_snapshot(fake_rt)
    assert len(sent_vr_events) == 1
    assert sent_vr_events[0]["kind"] == "safety_stop"
    assert sent_vr_events[0]["payload"]["reason"] == "ownership fault"

    # 6. P1-3 (profile switch race during set_control_source), P2-4 (409/503 error fields),
    # P2-8 (status() runs _causes before _summary), P2-10 (set_control_source RuntimeError -> 503),
    # and P3-14 (player.status() exception -> 409 on restart).
    async def exercise_api():
        p_a = proot / "p_a"
        p_b = proot / "p_b"
        p_a.mkdir(parents=True, exist_ok=True)
        p_b.mkdir(parents=True, exist_ok=True)
        (p_a / "middleware.yaml").write_text("ros:\n  command_mux:\n    source: vr\n", encoding="utf-8")
        (p_b / "middleware.yaml").write_text("ros:\n  command_mux:\n    source: exoskeleton\n", encoding="utf-8")

        api_store = ConfigStore(tmp_path / "api_cfg.yaml")
        api_store.save(validate_config({
            "robot_profiles": {"root": str(proot), "active": "p_a"},
            "ros": {"enabled": False, "command_mux": {"source": "vr"}},
            "vr": {"enabled": False},
        }))

        fake_ros = Mock()
        fake_ros.ownership = SimpleNamespace(state="OFF", active=False)
        fake_ros._latest_observed_joint_names = []
        fake_ros._latest_observed_joints_mono = None
        fake_ros._latest_drag_status = None
        fake_ros._latest_drag_status_mono = None
        fake_ros._latest_teleop_capabilities = None
        fake_ros._latest_teleop_capabilities_mono = None
        fake_ros.status.return_value = {"state": "running", "command_mux": {"source": "vr", "output_enabled": False}}

        captured = {}
        real_init = MiddlewareRuntime.__init__

        def _capture_init(self, *args, **kwargs):
            real_init(self, *args, **kwargs)
            captured["runtime"] = self

        with patch.object(MiddlewareRuntime, "__init__", _capture_init), patch.object(
            MiddlewareRuntime, "start", AsyncMock()
        ), patch.object(MiddlewareRuntime, "stop", AsyncMock()):
            app = create_app(api_store)
            runtime = captured["runtime"]
            runtime.ros = fake_ros

            # P2-8: Inject routine safety_stop and FAULT ack entries at level=error that _causes() downgrades to info.
            runtime.diagnostics._append(runtime.diagnostics._normalize({
                "kind": "safety_stop",
                "source": "middleware",
                "event_id": "routine_stop_1",
                "payload": {
                    "level": "error",
                    "reason": "loading control configuration; explicit resume required",
                },
            }))
            runtime.diagnostics._append(runtime.diagnostics._normalize({
                "kind": "ack",
                "source": "control/ownership",
                "event_id": "ack_1",
                "payload": {
                    "level": "error",
                    "state": "FAULT",
                    "reason": "operator hold",
                },
            }))
            st = runtime.status()
            blocker_codes = [it["code"] for it in st["active_blockers"]["items"]]
            assert "recent_subsystem_error" not in blocker_codes

            async with TestClient(TestServer(app)) as client:
                # P2-10: RuntimeError from isolated RPC returns structured 503 JSON.
                fake_ros.set_control_source.side_effect = RuntimeError("isolated control rpc timeout")
                r_rpc = await client.post("/api/teleop/source", json={"source": "motion"})
                assert r_rpc.status == 503
                rpc_json = await r_rpc.json()
                assert "timeout" in rpc_json["error"]

                # P1-3: Concurrent active profile change mid-set_control_source aborts write & rolls back ROS source.
                calls_src: list[str] = []

                def _switch_and_change_profile(src: str) -> bool:
                    calls_src.append(src)
                    if src == "motion":
                        api_store.update(lambda c: c["robot_profiles"].__setitem__("active", "p_b"))
                    return True

                fake_ros.set_control_source.side_effect = _switch_and_change_profile
                r_race = await client.post("/api/teleop/source", json={"source": "motion"})
                assert r_race.status == 409
                # Rollback targets newly activated profile p_b's authoritative source ('exoskeleton'), not stale p_a ('vr').
                assert calls_src == ["motion", "exoskeleton"]
                assert runtime.config["ros"]["command_mux"]["source"] == "exoskeleton"
                assert (await r_race.json())["source"] == "exoskeleton"
                assert "source: exoskeleton" in (p_b / "middleware.yaml").read_text(encoding="utf-8")

                # P2-4: 409 responses include non-empty "error" field for api.js.
                fake_ros.submit_jog_command.return_value = False
                r_clr = await client.post("/api/teleop/clear_errors", json={"side": "both"})
                assert r_clr.status == 409
                assert (await r_clr.json()).get("error")

                r_rst = await client.post("/api/control/inference/reset", json={"reason": "test"})
                assert r_rst.status == 409
                assert (await r_rst.json()).get("error")

                # P3-14: player.status() raising blocks control restart with 409 instead of crashing 500.
                bad_player = Mock()
                bad_player.status.side_effect = RuntimeError("player state corrupted")
                runtime.player = bad_player
                r_restart = await client.post("/api/control/restart")
                assert r_restart.status == 409

    asyncio.run(exercise_api())


def test_round3_locale_safe_git_probe_defaults_isolation_and_multitag_log_levels(tmp_path: Path, monkeypatch):
    import subprocess
    import middleware.core.config as cfg_mod
    from middleware.core.config import ConfigStore, resolve_safety_tuning_defaults, validate_config
    from middleware.core.diagnostic_logs import DiagnosticLogs

    # 1. P1-2a: Under Chinese locale (LANG=zh_CN.UTF-8), _probe_git_head_bytes forces LC_ALL=C / LANGUAGE=C,
    # classifies untracked custom profiles inside a Git repo as "untracked" (not "error"), and snapshots
    # .middleware.defaults.yaml on first ConfigStore.save().
    git_repo = tmp_path / "zh_repo"
    proot = git_repo / "adapters" / "robots"
    tracked_dir = proot / "x1"
    custom_dir = proot / "custom_bot"
    tracked_dir.mkdir(parents=True)
    custom_dir.mkdir(parents=True)
    tracked_mw = tracked_dir / "middleware.yaml"
    tracked_mw.write_text(
        "safety:\n  enabled: true\nros:\n  intervention:\n    max_arm_velocity_rad_s: 0.75\n",
        encoding="utf-8",
    )
    custom_mw = custom_dir / "middleware.yaml"
    custom_mw.write_text(
        "safety:\n  enabled: true\nros:\n  intervention:\n    max_arm_velocity_rad_s: 1.85\n",
        encoding="utf-8",
    )

    real_run = cfg_mod.subprocess.run
    real_run(["git", "init", "-q"], cwd=git_repo, check=True)
    real_run(["git", "config", "user.email", "ci@example.com"], cwd=git_repo, check=True)
    real_run(["git", "config", "user.name", "CI"], cwd=git_repo, check=True)
    real_run(["git", "add", "adapters/robots/x1/middleware.yaml"], cwd=git_repo, check=True)
    real_run(["git", "commit", "-q", "-m", "init x1"], cwd=git_repo, check=True)

    monkeypatch.setenv("LANG", "zh_CN.UTF-8")
    monkeypatch.setenv("LC_ALL", "zh_CN.UTF-8")
    monkeypatch.setenv("LANGUAGE", "zh_CN:zh")
    cfg_mod._GIT_HEAD_BYTES_CACHE.clear()

    seen_envs: list[dict[str, str]] = []

    def _locale_strict_git_run(cmd, *args, **kwargs):
        env = kwargs.get("env") or {}
        seen_envs.append({"LC_ALL": env.get("LC_ALL", ""), "LANGUAGE": env.get("LANGUAGE", "")})
        # Simulate Chinese Git stderr if LC_ALL=C was NOT explicitly passed!
        if env.get("LC_ALL") != "C" and "show" in cmd:
            return subprocess.CompletedProcess(
                cmd,
                128,
                stdout=b"",
                stderr="fatal: 路径 'adapters/robots/custom_bot/middleware.yaml' 在磁盘上，但是不在 'HEAD' 中\n".encode("utf-8"),
            )
        return real_run(cmd, *args, **kwargs)

    monkeypatch.setattr(cfg_mod.subprocess, "run", _locale_strict_git_run)
    status_untracked, data_untracked = cfg_mod._probe_git_head_bytes(custom_mw)
    assert status_untracked == "untracked"
    assert data_untracked is None
    assert seen_envs and all(e == {"LC_ALL": "C", "LANGUAGE": "C"} for e in seen_envs)

    store = ConfigStore(git_repo / "middleware" / "config.yaml")
    initial_custom = store.apply_profile(
        validate_config({
            "robot_profiles": {"root": str(proot), "active": "custom_bot"},
            "ros": {"enabled": False},
            "vr": {"enabled": False},
        })
    )
    store.value = initial_custom
    edited_custom = validate_config(initial_custom)
    edited_custom["ros"]["intervention"]["max_arm_velocity_rad_s"] = 0.40
    store.save(edited_custom)

    custom_snapshot = custom_dir / ".middleware.defaults.yaml"
    assert custom_snapshot.is_file()
    restored_custom = resolve_safety_tuning_defaults(edited_custom, git_repo / "middleware")
    assert restored_custom["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == pytest.approx(1.85)

    # 2. P1-2b: When a tracked profile has dirty working-tree edits and Git fails transiently ("error"),
    # resolve_safety_tuning_defaults must NOT fall back to reading the dirty middleware.yaml.
    tracked_mw.write_text(
        "safety:\n  enabled: false\nros:\n  intervention:\n    max_arm_velocity_rad_s: 9.5\n",
        encoding="utf-8",
    )
    cfg_mod._GIT_HEAD_BYTES_CACHE.clear()

    def _dubious_git_run(cmd, *_a, **_kw):
        return subprocess.CompletedProcess(
            cmd,
            128,
            stdout="" if _kw.get("text") else b"",
            stderr="fatal: detected dubious ownership in repository" if _kw.get("text") else b"fatal: detected dubious ownership in repository",
        )

    monkeypatch.setattr(cfg_mod.subprocess, "run", _dubious_git_run)
    x1_cfg = validate_config({
        "robot_profiles": {"root": str(proot), "active": "x1"},
        "ros": {"enabled": False},
        "vr": {"enabled": False},
    })
    safe_defaults = resolve_safety_tuning_defaults(x1_cfg, git_repo / "middleware")
    assert safe_defaults["defaults"]["safety.enabled"] is True
    assert safe_defaults["defaults"]["ros.intervention.max_arm_velocity_rad_s"] != pytest.approx(9.5)

    # 3. P3-5: _infer_text_level scans ALL bracketed/unbracketed severity tags via finditer
    # so an earlier [WARN] never masks a subsequent [ERROR] or [FATAL] on the same line or multiline journald record.
    from middleware.core.diagnostic_logs import _infer_text_level

    assert _infer_text_level("[WARN] bus retry after [ERROR] servo bus fault") == "error"
    assert _infer_text_level(" [WARN] driver check:\n  [ERROR] servo fault code 7") == "error"
    assert _infer_text_level("[driver WARN] degraded; [servo FATAL] emergency latch") == "critical"
    assert _infer_text_level("WARN: slow cycle\nRuntimeError: control loop aborted") == "error"


def test_round4_set_control_source_serializes_with_put_config_and_restart(tmp_path: Path):
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock, patch
    from middleware.core.app import MiddlewareRuntime, create_app
    from middleware.core.config import ConfigStore, validate_config

    async def exercise():
        store = ConfigStore(tmp_path / "serial_cfg.yaml")
        base = validate_config({"ros": {"enabled": False, "command_mux": {"source": "vr"}}, "vr": {"enabled": False}})
        store.save(base)

        fake_ros = Mock()
        fake_ros.ownership = SimpleNamespace(state="OFF", active=False)
        fake_ros._latest_observed_joint_names = []
        fake_ros._latest_observed_joints_mono = None
        fake_ros._latest_drag_status = None
        fake_ros._latest_drag_status_mono = None
        fake_ros._latest_teleop_capabilities = None
        fake_ros._latest_teleop_capabilities_mono = None
        live_source = {"val": "vr"}
        fake_ros.status.side_effect = lambda: {
            "state": "running",
            "command_mux": {"source": live_source["val"], "output_enabled": False},
        }

        def _set_src(src: str) -> bool:
            live_source["val"] = src
            return True

        fake_ros.set_control_source.side_effect = _set_src

        captured: dict[str, MiddlewareRuntime] = {}
        real_init = MiddlewareRuntime.__init__

        def _capture_init(self, *args, **kwargs):
            real_init(self, *args, **kwargs)
            captured["runtime"] = self

        restart_entered = asyncio.Event()
        release_restart = asyncio.Event()
        events_order: list[str] = []

        async def _gated_restart(self, cfg: dict) -> None:
            async with self._restart_lock:
                events_order.append("restart_begin")
                restart_entered.set()
                await release_restart.wait()
                self.config = validate_config(cfg)
                live_source["val"] = self.config["ros"]["command_mux"]["source"]
                events_order.append("restart_end")

        with patch.object(MiddlewareRuntime, "__init__", _capture_init), patch.object(
            MiddlewareRuntime, "start", AsyncMock()
        ), patch.object(MiddlewareRuntime, "stop", AsyncMock()), patch.object(
            MiddlewareRuntime, "restart", _gated_restart
        ):
            app = create_app(store)
            runtime = captured["runtime"]
            runtime.ros = fake_ros
            runtime.control_runtime = SimpleNamespace(
                enabled=True,
                status=lambda: {"state": "running", "profile_id": ""},
            )

            async with TestClient(TestServer(app)) as client:
                put_body = validate_config(store.value)
                put_body["ros"]["command_mux"]["source"] = "vr"
                put_task = asyncio.create_task(client.put("/api/config", json=put_body))
                src_task = None
                try:
                    await asyncio.wait_for(restart_entered.wait(), timeout=3.0)

                    def _tracking_set_src(src: str) -> bool:
                        events_order.append(f"set_source:{src}")
                        live_source["val"] = src
                        return True

                    fake_ros.set_control_source.side_effect = _tracking_set_src
                    src_task = asyncio.create_task(
                        client.post("/api/teleop/source", json={"source": "exoskeleton"})
                    )
                    await asyncio.sleep(0.05)
                    # set_control_source MUST wait until put_config + runtime.restart finishes!
                    assert events_order == ["restart_begin"]
                finally:
                    release_restart.set()
                    if src_task is not None:
                        put_resp, src_resp = await asyncio.gather(put_task, src_task)
                    else:
                        put_resp = await put_task
                        src_resp = None
                assert put_resp.status == 200
                assert src_resp is not None and src_resp.status == 202
                assert events_order == ["restart_begin", "restart_end", "set_source:exoskeleton"]
                assert store.value["ros"]["command_mux"]["source"] == "exoskeleton"
                assert runtime.config["ros"]["command_mux"]["source"] == "exoskeleton"
                assert live_source["val"] == "exoskeleton"

    asyncio.run(exercise())


def test_round6_jog_recovery_drains_under_active_ownership_resume_unlatches_and_restart_lock_covers_store_update(
    tmp_path: Path,
):
    import threading
    from unittest.mock import AsyncMock, Mock, patch

    # 1. P1-1: clear_arms and reset_inference actually drain & publish while ownership.active is True
    # (FAULT / ESTOP), even under _control_actor_mode + _actor_authority_blocked, while generic publish()
    # onto /control/* stays blocked and stale positive base/drag jogs are dropped at drain time.
    bridge = RosBridge(validate_config({})["ros"], on_event=lambda *_a, **_kw: None)
    published_msgs: list[tuple[str, str, Any]] = []

    class _FakeMsg:
        def __init__(self):
            self.fields: dict[str, Any] = {}

    class _FakePub:
        def __init__(self, topic: str, msg_type: str):
            self.topic = topic
            self.msg_type = msg_type

        def publish(self, msg: _FakeMsg) -> None:
            published_msgs.append((self.topic, self.msg_type, dict(msg.fields)))

    class _FakeNode:
        def create_publisher(self, _cls, topic, _qos):
            return _FakePub(topic, _cls.__name__)

    publishers: dict[tuple[str, str], Any] = {}
    bridge._publisher = lambda _n, pubs, topic, mtype, _mcls: pubs.setdefault(  # type: ignore[method-assign]
        (topic, mtype), _FakePub(topic, mtype)
    )

    def _get_msg(_mtype: str):
        return _FakeMsg

    def _set_fields(msg: _FakeMsg, data: dict[str, Any]) -> None:
        msg.fields.update(data)

    for fault_state in ("FAULT", "ESTOP"):
        published_msgs.clear()
        bridge.ownership.state = fault_state
        assert bridge.ownership.active is True

        # Unvalidated generic publish() must remain rejected and dropped if pre-queued.
        assert bridge.publish("/control/arms/clear_errors", "std_msgs/msg/String", {"data": "{}"}) is False
        bridge._enqueue("publish", ("/control/arms/clear_errors", "std_msgs/msg/String", {"data": "{}"}))

        # Validated recovery jog ops must enqueue AND drain/publish during FAULT and ESTOP.
        assert bridge.submit_jog_command({"op": "clear_arms", "cmd_json": '{"side":"both"}'}) is True
        reset_json = json.dumps({"action": "reset_session", "reason": fault_state})
        assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": reset_json}) is True

        # Positive jog items pre-queued before transitioning to FAULT/ESTOP must be dropped at drain time,
        # while base_stop [0,0,0] and drag disable {"both":false} still drain safely.
        bridge._enqueue("jog_publish", ("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [0.3, 0.0, 0.0]}))
        bridge._enqueue("jog_publish", ("/control/arms/drag", "std_msgs/msg/String", {"data": '{"left":true}'}))
        assert bridge.submit_jog_command({"op": "base_stop"}) is True
        assert bridge.submit_jog_command({"op": "drag", "cmd_json": '{"both":false}'}) is True

        bridge._drain_commands(_FakeNode(), publishers, _get_msg, _set_fields)
        assert [item[0] for item in published_msgs] == [
            "/control/arms/clear_errors",
            "/control/motion/reset",
            "/action/base/command",
            "/control/arms/drag",
        ]
        assert published_msgs[0][2] == {"data": '{"side":"both"}'}
        assert published_msgs[1][2] == {"data": reset_json}
        assert published_msgs[2][2] == {"data": [0.0, 0.0, 0.0]}
        assert published_msgs[3][2] == {"data": '{"both":false}'}

    # Also verify _control_actor_mode=True with _actor_authority_blocked returning True.
    published_msgs.clear()
    bridge._control_actor_mode = True
    bridge._actor_thread_ident = threading.get_ident()
    bridge._actor_authority_blocked = lambda: True  # type: ignore[attr-defined]
    assert bridge.submit_jog_command({"op": "clear_arms", "cmd_json": '{"side":"left"}'}) is True
    assert bridge.submit_jog_command({"op": "reset_inference", "cmd_json": reset_json}) is True
    bridge._drain_commands(_FakeNode(), publishers, _get_msg, _set_fields)
    assert [item[0] for item in published_msgs] == [
        "/control/arms/clear_errors",
        "/control/motion/reset",
    ]

    # 2. P1-2: SafetyController.resume clears runtime._safety_reason even when ownership.active is True
    # (both in-process and isolated_control_process=True), unlatching safety_stop_active.
    from middleware.core.control.safety_controller import SafetyController

    for isolated in (False, True):
        emitted: list[tuple[dict, list[str]]] = []
        fake_ros = SimpleNamespace(
            isolated_control_process=isolated,
            ownership=SimpleNamespace(active=True, state="HOLD"),
            status=lambda: {"state": "running", "ownership": {"state": "HOLD", "dagger_enabled": True}},
            authorization_fence=lambda: ("boot-1", 2, 5),
            resume_safety_during_intervention=Mock(
                return_value={
                    "authorization_fence": ("boot-1", 2, 5),
                    "pending_recovery": False,
                    "state": "HOLD",
                }
            ),
            _command_source="vr",
        )
        rt = SimpleNamespace(
            _stopping=False,
            _safety_reason="dashboard emergency stop",
            _safety_event_lock=threading.RLock(),
            _safety_event_generation=4,
            _operator_button_claim=("stale",),
            _vr_release_receipt=("stale",),
            control_runtime=None,
            player=SimpleNamespace(acknowledge_reset=Mock()),
            config={"safety": {"stop_topic": "/control/emergency_stop"}, "ros": {"command_mux": {"source": "vr"}}},
            ros=fake_ros,
            vr=Mock(),
            emit=lambda ev, outs: emitted.append((ev, outs)),
            _log=lambda *_a, **_kw: None,
        )
        assert SafetyController.resume(rt, "dashboard safety resume", origin="dashboard") is True
        fake_ros.resume_safety_during_intervention.assert_called_once()
        assert rt._safety_reason == ""
        assert rt._operator_button_claim is None
        assert rt._vr_release_receipt is None
        rt.player.acknowledge_reset.assert_called_once()
        assert len(emitted) == 1
        assert emitted[0][0]["kind"] == "safety_resume"
        assert emitted[0][1] == ["websocket"]

    # 3. P1-3 (backend): put_config holds runtime._restart_lock BEFORE store.update executes.
    from middleware.core.app import create_app

    async def exercise_lock():
        cfg_file = tmp_path / "config_r6.yaml"
        cfg_file.write_text(
            "server:\n  host: 127.0.0.1\n  port: 8099\n"
            "ros:\n  enabled: false\n  domain_id: 79\n  command_mux:\n    source: vr\n"
            "vr:\n  enabled: false\ncamera:\n  enabled: false\n",
            encoding="utf-8",
        )
        store = ConfigStore(cfg_file)
        store.load()
        captured: dict[str, Any] = {}
        orig_init = MiddlewareRuntime.__init__

        def _cap_init(self, *a, **kw):
            orig_init(self, *a, **kw)
            captured["rt"] = self

        with patch.object(MiddlewareRuntime, "__init__", _cap_init), patch.object(
            MiddlewareRuntime, "start", AsyncMock()
        ), patch.object(MiddlewareRuntime, "stop", AsyncMock()):
            app = create_app(store)
            rt = captured["rt"]
            rt.control_runtime = SimpleNamespace(enabled=True, status=lambda: {"state": "running", "profile_id": ""})

            async with TestClient(TestServer(app)) as client:
                # Hold rt._restart_lock from an external task and verify PUT /api/config does NOT
                # persist store.value until rt._restart_lock is released!
                release_ext = asyncio.Event()
                ext_acquired = asyncio.Event()

                async def _hold_restart_lock():
                    async with rt._restart_lock:
                        ext_acquired.set()
                        await release_ext.wait()

                holder = asyncio.create_task(_hold_restart_lock())
                await asyncio.wait_for(ext_acquired.wait(), timeout=2.0)

                proposed = validate_config(store.value)
                proposed["ros"]["command_mux"]["source"] = "motion"
                put_task = asyncio.create_task(client.put("/api/config", json=proposed))
                try:
                    await asyncio.sleep(0.05)
                    # store.update must still be blocked behind rt._restart_lock!
                    assert store.value["ros"]["command_mux"]["source"] == "vr"
                finally:
                    release_ext.set()
                    await holder
                    resp = await put_task
                assert resp.status == 200
                assert store.value["ros"]["command_mux"]["source"] == "motion"

    asyncio.run(exercise_lock())


def test_round7_intervention_safety_resume_source_ipc_splitbrain_restart_and_log_backfill(
    tmp_path: Path, monkeypatch
):
    import os
    import sys as _sys
    import threading
    import time
    import types
    from unittest.mock import AsyncMock, patch
    from middleware.core.app import create_app
    from middleware.core.control.command_dispatcher import CommandDispatcher
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.control.safety_controller import SafetyController
    from middleware.core.diagnostic_logs import DiagnosticLogs

    # 1. P1-1a & P1-1b: RosBridge.resume_safety_during_intervention in HOLD (even with
    # control_ready=False due to latched E-Stop!) and in AUTO/MANUAL unlatches ROS
    # /control/emergency_stop=False + /control/hardware/enabled=True WITHOUT 409 deadlock
    # and WITHOUT interrupting AUTO/MANUAL to HOLD!
    bridge = RosBridge({"enabled": False, "domain_id": 79}, lambda *_a, **_kw: None)
    for peer in bridge.ownership.required_peers:
        bridge.ownership.peer(peer, peer)
    bridge.ownership.enable(preparing_capture=False)
    assert bridge.ownership.state == "HOLD"
    # Even while hardware_ready is False (latched startup E-Stop), HOLD resume succeeds!
    bridge._hardware_ready = False
    res_hold = bridge.resume_safety_during_intervention("/control/emergency_stop")
    assert res_hold == {"pending_recovery": False, "state": "HOLD"}
    assert bridge._command_output_enabled is False

    published_wire: list[tuple[str, Any]] = []

    class _FakeBool:
        def __init__(self, data: bool = False):
            self.data = data

    fake_std_msg = types.SimpleNamespace(Bool=_FakeBool, String=object, Header=object)
    monkeypatch.setitem(_sys.modules, "std_msgs", types.SimpleNamespace(msg=fake_std_msg))
    monkeypatch.setitem(_sys.modules, "std_msgs.msg", fake_std_msg)

    class _Pub:
        def __init__(self, topic: str):
            self.topic = topic

        def publish(self, msg: Any):
            published_wire.append((self.topic, getattr(msg, "data", msg)))

    fake_node = SimpleNamespace(
        create_publisher=lambda _t, topic, _q: _Pub(topic),
        get_logger=lambda: SimpleNamespace(info=lambda *_a: None, warning=lambda *_a: None),
    )
    CommandDispatcher.drain_commands(bridge, fake_node, {}, lambda _n: _FakeBool, lambda *_a: None)
    assert ("/control/emergency_stop", False) in published_wire
    assert ("/control/hardware/enabled", True) in published_wire

    # Transition to AUTO and verify resume_safety_during_intervention does NOT revoke AUTO to HOLD!
    bridge._hardware_ready = True
    bridge._hardware_ready_last = time.monotonic()
    bridge.ownership.start_model(control_ready=True, recording_ready=True)
    for phase_name in ("revoke", "grant"):
        for peer in bridge.ownership.required_peers:
            bridge.ownership.acknowledge(bridge.ownership.token, phase_name, peer, peer)
        bridge.ownership.advance(control_ready=True, manual_ready=False)
    assert bridge.ownership.state == "AUTO"
    published_wire.clear()
    res_auto = bridge.resume_safety_during_intervention("/control/emergency_stop")
    assert res_auto == {"pending_recovery": False, "state": "AUTO"}
    assert bridge.ownership.state == "AUTO"
    CommandDispatcher.drain_commands(bridge, fake_node, {}, lambda _n: _FakeBool, lambda *_a: None)
    assert ("/control/emergency_stop", False) in published_wire

    # 2. P1-1c: Isolated SafetyController.resume rejects missing/mismatched resumed_fence AND
    # keeps runtime._safety_reason latched when async 2s recovery fails to clear ESTOP!
    fence_now = [("boot-1", 3, 7)]
    state_now = ["ESTOP"]
    pending_now = [False]
    fake_iso_ros = SimpleNamespace(
        isolated_control_process=True,
        ownership=SimpleNamespace(active=True, state="ESTOP"),
        status=lambda: {
            "state": "running",
            "recovery_pending": pending_now[0],
            "ownership": {"state": state_now[0], "dagger_enabled": True},
        },
        authorization_fence=lambda: fence_now[0],
        resume_safety_during_intervention=lambda _topic, expected_fence=None: {
            "authorization_fence": expected_fence,
            "pending_recovery": True,
            "state": "ESTOP",
        },
    )
    rt_iso = SimpleNamespace(
        _stopping=False,
        _safety_reason="physical estop pressed",
        _safety_event_lock=threading.RLock(),
        _safety_event_generation=1,
        _operator_button_claim=None,
        _vr_release_receipt=None,
        control_runtime=None,
        player=None,
        config={"safety": {"stop_topic": "/control/emergency_stop"}, "ros": {"command_mux": {"source": "vr"}}},
        ros=fake_iso_ros,
        vr=None,
        emit=lambda *_a, **_kw: None,
        _log=lambda *_a, **_kw: None,
    )
    # Recovery finishes in child with state still ESTOP -> resume returns False, _safety_reason stays latched!
    assert SafetyController.resume(rt_iso, "dashboard safety resume", origin="dashboard") is False
    assert rt_iso._safety_reason == "physical estop pressed"

    # Recovery transitions to HOLD, THEN fence revokes mid-flight -> rejected, _safety_reason stays latched!
    state_now[0] = "HOLD"
    fake_iso_ros.resume_safety_during_intervention = lambda _topic, expected_fence=None: (
        fence_now.__setitem__(0, ("boot-1", 4, 8))
        or {"authorization_fence": expected_fence, "pending_recovery": True, "state": "ESTOP"}
    )
    assert SafetyController.resume(rt_iso, "dashboard safety resume", origin="dashboard") is False
    assert rt_iso._safety_reason == "physical estop pressed"

    # Stale pre-RPC snapshot (snapshot_monotonic_ns < RPC min_snapshot_monotonic_ns with recovery_pending=False
    # and state="ESTOP") MUST be ignored rather than triggering iteration-0 early abort, AND core_epoch + 1
    # from ownership.recover() MUST pass fence verification (while core_epoch + 2 is rejected)!
    poll_count = [0]

    def _lagging_status():
        poll_count[0] += 1
        if poll_count[0] <= 2:
            # Stale pre-RPC cache snapshot before control-ipc-reader consumed post-RPC snapshot
            return {
                "state": "running",
                "snapshot_monotonic_ns": 100,
                "recovery_pending": False,
                "ownership": {"state": "ESTOP", "dagger_enabled": True},
            }
        return {
            "state": "running",
            "snapshot_monotonic_ns": 250,
            "recovery_pending": False,
            "ownership": {"state": "HOLD", "dagger_enabled": True},
        }

    fake_iso_ros.status = _lagging_status
    # First test core_epoch + 2 (unexpected extra revocation after recover) -> rejected!
    fence_now[0] = ("boot-1", 5, 9)
    fake_iso_ros.resume_safety_during_intervention = lambda _topic, expected_fence=None: (
        fence_now.__setitem__(0, ("boot-1", 5, 11))
        or {
            "authorization_fence": expected_fence,
            "pending_recovery": True,
            "state": "ESTOP",
            "snapshot_monotonic_ns": 200,
        }
    )
    assert SafetyController.resume(rt_iso, "dashboard safety resume", origin="dashboard") is False
    assert rt_iso._safety_reason == "physical estop pressed"

    # Now test real ownership.recover() behavior: stale snapshot ignored + core_epoch advances by +1 -> accepted!
    poll_count[0] = 0
    fence_now[0] = ("boot-1", 5, 9)
    fake_iso_ros.resume_safety_during_intervention = lambda _topic, expected_fence=None: (
        fence_now.__setitem__(0, ("boot-1", 5, 10))
        or {
            "authorization_fence": expected_fence,
            "pending_recovery": True,
            "state": "ESTOP",
            "snapshot_monotonic_ns": 200,
        }
    )
    assert SafetyController.resume(rt_iso, "dashboard safety resume", origin="dashboard") is True
    assert poll_count[0] >= 3
    assert rt_iso._safety_reason == ""

    # 3. P1-2 & P2-3: POST /api/teleop/source does NOT return 500 or split-brain when
    # publish("/control/teleop/enabled", ...) raises ValueError (concurrent fence revoke),
    # and POST /api/control/restart permits FAULT/ESTOP DAgger recovery while rejecting HOLD with clear message!
    async def exercise_source_and_restart():
        cfg_file = tmp_path / "config_r7.yaml"
        cfg_file.write_text(
            "server:\n  host: 127.0.0.1\n  port: 8099\n"
            "ros:\n  enabled: false\n  domain_id: 79\n  command_mux:\n    source: vr\n"
            "vr:\n  enabled: false\ncamera:\n  enabled: false\n",
            encoding="utf-8",
        )
        store = ConfigStore(cfg_file)
        store.load()
        captured: dict[str, Any] = {}
        orig_init = MiddlewareRuntime.__init__

        def _cap_init(self, *a, **kw):
            orig_init(self, *a, **kw)
            captured["rt"] = self

        with patch.object(MiddlewareRuntime, "__init__", _cap_init), patch.object(
            MiddlewareRuntime, "start", AsyncMock()
        ), patch.object(MiddlewareRuntime, "stop", AsyncMock()), patch.object(
            MiddlewareRuntime, "restart", AsyncMock()
        ) as restart_mock:
            app = create_app(store)
            rt = captured["rt"]
            rt.control_runtime = SimpleNamespace(enabled=True, status=lambda: {"state": "running", "profile_id": ""})
            mux_live = ["vr"]
            own_stub = SimpleNamespace(active=False, state="OFF", dagger_enabled=False)

            def _set_src(s: str) -> bool:
                mux_live[0] = s
                return True

            def _revoked_publish(topic: str, *_a, **_kw):
                if topic == "/control/teleop/enabled":
                    raise ValueError("authorization revoked during request")
                return True

            rt.ros = SimpleNamespace(
                status=lambda: {"state": "running", "command_mux": {"source": mux_live[0], "output_enabled": False}},
                ownership=own_stub,
                set_control_source=_set_src,
                publish=_revoked_publish,
            )

            async with TestClient(TestServer(app)) as client:
                # Concurrent fence revoke on /control/teleop/enabled must NOT throw 500 or split-brain!
                r_src = await client.post("/api/teleop/source", json={"source": "motion"})
                assert r_src.status == 202
                assert mux_live[0] == "motion"
                assert rt.config["ros"]["command_mux"]["source"] == "motion"
                assert store.value["ros"]["command_mux"]["source"] == "motion"

                # P2-3: DAgger session in FAULT/ESTOP (with dagger_enabled=True) allows POST /api/control/restart!
                own_stub.state = "FAULT"
                own_stub.dagger_enabled = True
                r_fault_restart = await client.post("/api/control/restart", json={})
                assert r_fault_restart.status == 200
                assert restart_mock.await_count == 1

                # HOLD state returns non-contradictory 409 message asking to end the session first.
                own_stub.state = "HOLD"
                r_hold_restart = await client.post("/api/control/restart", json={})
                assert r_hold_restart.status == 409
                hold_body = await r_hold_restart.json()
                assert "结束当前模型控制与 DAgger 会话" in hold_body["error"]

    asyncio.run(exercise_source_and_restart())

    # 4. P2-4: JournaldLogSource defaults to zero-grace session boundary (--since=@started_at),
    # structurally skips HC_DIAG_EMITTED=1 self-echoes on poll, and JournaldWriter frames multiline messages.
    from middleware.core.diagnostic_logs import JournaldWriter
    seen_jcmds: list[list[str]] = []
    now_us = str(int(time.time() * 1_000_000))
    j_resps = [
        SimpleNamespace(
            returncode=0,
            stdout="\n".join([
                json.dumps({
                    "__CURSOR": "s=r7;i=1",
                    "__REALTIME_TIMESTAMP": now_us,
                    "PRIORITY": "3",
                    "SYSLOG_IDENTIFIER": "hc-middleware",
                    "HC_DIAG_EMITTED": "1",
                    "MESSAGE": "self-emitted error must be skipped on poll",
                }),
                json.dumps({
                    "__CURSOR": "s=r7;i=2",
                    "__REALTIME_TIMESTAMP": now_us,
                    "PRIORITY": "6",
                    "_SYSTEMD_UNIT": "hc-x1.service",
                    "MESSAGE": "RuntimeError: live post-startup driver fault",
                }),
            ]),
        )
    ]

    def _r7_runner(cmd):
        seen_jcmds.append(list(cmd))
        return j_resps.pop(0) if j_resps else SimpleNamespace(returncode=0, stdout="")

    diag = DiagnosticLogs(
        tmp_path,
        log_dir=tmp_path / "mw_logs" / "session_test",
        journald_units=["hc-x1.service"],
        journald_identifiers=["hc-middleware"],
        journald_runner=_r7_runner,
        terminal_echo=False,
    )
    diag._poll_journald()
    msgs = [e["message"] for e in diag._entries]
    assert not any("self-emitted error" in m for m in msgs)
    assert any("live post-startup driver fault" in m for m in msgs)
    assert any(a == f"--since=@{int(diag._started_at)}" for a in seen_jcmds[0])
    assert "+" in seen_jcmds[0]
    encoded_ml = JournaldWriter.encode_fields({"MESSAGE": "line1\nline2", "PRIORITY": "3"})
    assert b"MESSAGE\n" in encoded_ml and b"PRIORITY=3\n" in encoded_ml
    diag.close()


def test_round9_safety_disabled_manual_estop_intervention_gate_and_stale_generation(tmp_path: Path):
    import threading
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    import middleware.core.app as app_module
    from middleware.core.config import _probe_git_head_bytes
    from middleware.core.control.control_ownership import ControlOwnership
    from middleware.core.control.intervention_api import register_intervention_routes
    from middleware.core.control.safety_controller import SafetyController

    estop_calls: list[tuple[str, str]] = []
    resume_calls: list[str] = []
    emitted_events: list[tuple[dict, list[str]]] = []

    ownership = ControlOwnership(recording_enabled=False)
    ownership.peer("motion", "motion-1")
    ownership.peer("teleop", "teleop-1")

    cfg = validate_config(
        {
            "robot_profiles": {"active": ""},
            "safety": {"enabled": False, "stop_on_startup": False, "stop_topic": "/control/emergency_stop"},
            "vr": {"enabled": False},
            "camera": {"enabled": False},
            "ros": {"enabled": False},
            "uploads": {"queue_directory": str(tmp_path / "uploads")},
        }
    )
    store = ConfigStore(tmp_path / "config.yaml")
    store.save(cfg)

    rt = MiddlewareRuntime(cfg, tmp_path)
    rt.control_runtime = SimpleNamespace(enabled=False, status=lambda: {"state": "unmanaged"})
    output_enabled_box = [True]

    def _emergency_stop(topic: str, reason: str):
        output_enabled_box[0] = False
        estop_calls.append((topic, reason))
        if ownership.active:
            ownership.fault(reason, estop=True)
        return True

    def _set_output(flag: bool):
        output_enabled_box[0] = bool(flag)

    rt.ros = SimpleNamespace(
        isolated_control_process=False,
        ownership=ownership,
        control_ready=lambda: True,
        recover_intervention=lambda: ownership.recover(control_ready=True),
        resume_safety_during_intervention=lambda _topic: (
            ownership.recover(control_ready=True) if ownership.state in {"FAULT", "ESTOP"} else None
        ),
        emergency_stop=_emergency_stop,
        set_command_output_enabled=_set_output,
        publish=lambda topic, _t, data: resume_calls.append(f"{topic}:{data}") or True,
        status=lambda: {
            "state": "running",
            "ownership": ownership.snapshot(),
            "command_mux": {"source": "vr", "output_enabled": output_enabled_box[0]},
            "topic_health": {},
        },
        get_topic_health=lambda: {},
    )
    orig_emit = rt.emit
    rt.emit = lambda ev, outs: (emitted_events.append((ev, list(outs))) or orig_emit(ev, outs))

    # 1. [P0] Automatic software trigger (force=False) while safety.enabled=False -> complete no-op!
    SafetyController.trigger_stop(rt, "vr pose timeout 620ms", force=False)
    assert rt._safety_reason == ""
    assert rt._safety_event_generation == 0
    assert estop_calls == []
    assert not any(ev.get("kind") == "safety_stop" for ev, _ in emitted_events)

    async def exercise_http():
        app = web.Application()
        register_teleop_routes(app, store, rt)
        register_intervention_routes(app, rt)
        async def _status_handler(_req):
            return web.json_response(rt.status())

        app.router.add_get("/api/status", _status_handler)

        async with TestClient(TestServer(app)) as client:
            # Manual HTTP E-Stop MUST cut output even when safety.enabled=False!
            r_stop = await client.post("/api/safety/stop", json={"reason": "operator clicked stop"})
            assert r_stop.status == 202
            assert output_enabled_box[0] is False
            assert rt._safety_reason == "operator clicked stop"
            assert estop_calls[-1] == ("/control/emergency_stop", "operator clicked stop")
            st1 = await (await client.get("/api/status")).json()
            gen1 = st1["safety_generation"]
            assert isinstance(gen1, int) and gen1 >= 1

            # 2. [P1] While _safety_reason is latched, intervention start_model / recover / return MUST reject 409!
            own0 = ownership.snapshot()
            r_en = await client.post(
                "/api/control/intervention/enable",
                json={"request_id": "en-1", "session_id": own0["session_id"], "expected_epoch": own0["epoch"]},
            )
            assert r_en.status == 202
            own1 = ownership.snapshot()
            r_start_blocked = await client.post(
                "/api/control/intervention/start_model",
                json={"request_id": "sm-blocked", "session_id": own1["session_id"], "expected_epoch": own1["epoch"]},
            )
            assert r_start_blocked.status == 409
            assert "safety stop is active" in (await r_start_blocked.text())

            ownership.fault("manual estop during session", estop=True)
            own_estop = ownership.snapshot()
            assert own_estop["state"] == "ESTOP"
            r_rec_blocked = await client.post(
                "/api/control/intervention/recover",
                json={"request_id": "rec-blocked", "session_id": own_estop["session_id"], "expected_epoch": own_estop["epoch"]},
            )
            assert r_rec_blocked.status == 409
            assert "safety stop is active" in (await r_rec_blocked.text())
            assert ownership.state == "ESTOP"

            # 3. [P1] Stale safety_generation on POST /api/safety/resume MUST be rejected with 409!
            await client.post("/api/safety/stop", json={"reason": "newer stop"})
            st2 = await (await client.get("/api/status")).json()
            gen2 = st2["safety_generation"]
            assert gen2 > gen1

            r_stale_resume = await client.post(
                "/api/safety/resume",
                json={"reason": "delayed resume", "safety_generation": gen1},
            )
            assert r_stale_resume.status == 409
            assert rt._safety_reason == "newer stop"
            assert ownership.state == "ESTOP"

            # Current safety_generation succeeds, recovers ESTOP -> HOLD, and clears _safety_reason!
            r_fresh_resume = await client.post(
                "/api/safety/resume",
                json={"reason": "confirmed resume", "safety_generation": gen2},
            )
            assert r_fresh_resume.status == 202
            assert rt._safety_reason == ""
            assert ownership.state == "HOLD"

            # Now start_model is permitted!
            own_hold = ownership.snapshot()
            r_start_ok = await client.post(
                "/api/control/intervention/start_model",
                json={"request_id": "sm-ok", "session_id": own_hold["session_id"], "expected_epoch": own_hold["epoch"]},
            )
            assert r_start_ok.status == 202

    asyncio.run(exercise_http())

    # Also verify WS jog_command op == 'estop' forces stop when safety.enabled=False!
    async def exercise_ws_jog_estop():
        orig_cls = app_module.MiddlewareRuntime
        orig_start = rt.start
        orig_stop = rt.stop
        rt.start = lambda: asyncio.sleep(0)
        rt.stop = lambda: asyncio.sleep(0)
        app_module.MiddlewareRuntime = lambda *_a, **_kw: rt
        try:
            full_app = app_module.create_app(store)
            async with TestClient(TestServer(full_app)) as client:
                output_enabled_box[0] = True
                rt._safety_reason = ""
                before_stops = len(estop_calls)
                async with client.ws_connect("/ws") as ws_conn:
                    first_msg = await ws_conn.receive_json(timeout=2.0)
                    assert first_msg["kind"] == "connected"
                    await ws_conn.send_json(
                        {"kind": "jog_command", "want_ack": True, "payload": {"op": "estop"}}
                    )
                    while True:
                        msg = await ws_conn.receive_json(timeout=2.0)
                        if msg.get("kind") == "jog_ack":
                            assert msg["accepted"] is True
                            break
                assert len(estop_calls) == before_stops + 1
                assert estop_calls[-1][1] == "waist_jog_panel_ws_estop"
                assert output_enabled_box[0] is False
                assert rt._safety_reason == "waist_jog_panel_ws_estop"
        finally:
            app_module.MiddlewareRuntime = orig_cls
            rt.start = orig_start
            rt.stop = orig_stop

    asyncio.run(exercise_ws_jog_estop())

    # 4. [P2] Concurrent multi-threaded _probe_git_head_bytes cache access under lock.
    repo_file = Path(__file__).resolve()
    probe_errors: list[BaseException] = []

    def _worker():
        try:
            for _ in range(8):
                st, _raw = _probe_git_head_bytes(repo_file)
                assert st in {"ok", "untracked", "no_git", "error"}
        except BaseException as exc:
            probe_errors.append(exc)

    threads = [threading.Thread(target=_worker) for _ in range(6)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=10.0)
    assert probe_errors == []


def test_blind_review1_safety_interlocks_token_redaction_conflicts_and_ws_resilience(tmp_path: Path):
    import copy
    import math
    import time
    from aiohttp.test_utils import TestClient, TestServer
    from middleware.core import app as app_module
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.control.safety_controller import SafetyController
    from middleware.core.media.vr_pose_handler import VrPoseHandler
    from middleware.core.media.ws_broadcaster import WebSocketBroadcaster
    from middleware.core.protocol import ControllerInput, HEAD_TRACKED_FLAG, LEFT_TRACKED_FLAG, Pose, PosePacket, RIGHT_TRACKED_FLAG

    # 1. [P1-1] POST /api/teleop/source & ownership.disable() must NEVER publish /control/teleop/enabled=True
    # while software E-Stop (_safety_reason / _estop_latched) is active or output_enabled is False!
    published_teleop_en: list[bool] = []
    bridge = RosBridge(
        {"enabled": False, "stop_topic": "/custom/estop", "command_mux": {"source": "motion"}},
        lambda *_a: None,
    )
    bridge._set_status(state="running")
    orig_enqueue = bridge._enqueue

    def _spy_enqueue(cmd: str, data):
        if cmd == "publish" and isinstance(data, tuple) and data[0] == "/control/teleop/enabled":
            published_teleop_en.append(bool(data[2].get("data")))
        return orig_enqueue(cmd, data)

    bridge._enqueue = _spy_enqueue  # type: ignore[method-assign]
    bridge.emergency_stop("/custom/estop", "dashboard estop")
    assert bridge._estop_latched is True

    cfg_path = tmp_path / "config.yaml"
    profiles_dir = tmp_path / "profiles"
    profiles_dir.mkdir()
    (profiles_dir / "p1").mkdir()
    (profiles_dir / "p1" / "profile.yaml").write_text("display_name: P1\n", encoding="utf-8")
    (profiles_dir / "p2").mkdir()
    (profiles_dir / "p2" / "profile.yaml").write_text("display_name: P2\n", encoding="utf-8")

    init_cfg = validate_config(
        {
            "server": {"auth": {"token": "super-secret-lan-token-12345"}},
            "safety": {"enabled": False, "stop_on_startup": True, "stop_topic": "/custom/estop"},
            "robot_profiles": {"root": str(profiles_dir), "active": "p1"},
            "ros": {"enabled": False, "command_mux": {"source": "motion"}},
        }
    )
    store = ConfigStore(cfg_path)
    store.save(init_cfg)

    rt = app_module.MiddlewareRuntime(init_cfg, tmp_path)
    rt.ros = bridge
    rt._safety_reason = "dashboard estop"

    # Also verify P1-2: ownership.disable() while _estop_latched is True keeps /control/teleop/enabled=False!
    bridge.ownership.peers.update({"motion": "m1", "teleop": "t1"})
    bridge.ownership.enable(preparing_capture=False, dagger_enabled=True)
    bridge.emergency_stop("/custom/estop", "estop in dagger")
    published_teleop_en.clear()
    bridge.ownership.disable()
    assert published_teleop_en == [False]

    # 2. [P1-2] VR A-button during active intervention + latched _safety_reason must route through
    # _dispatch_safety_resume(origin='vr') and strip A from /vrdata so it stops at HOLD;
    # direct receive_intervention_input(resume_requested=True) or takeover while _estop_latched=True is blocked!
    bridge.ownership.enable(preparing_capture=False, dagger_enabled=True)
    bridge._boundary = SimpleNamespace(handover_ready=lambda: True, feedback_fresh=lambda: True)
    bridge.receive_hardware_ready(True)
    bridge.emergency_stop("/custom/estop", "estop in dagger")
    rt._safety_reason = "estop in dagger"
    assert bridge.ownership.state == "ESTOP"

    now_ns = bridge.ownership.ros_clock()
    bridge.receive_intervention_input(
        {
            "device_instance": "vr-1",
            "sequence": 1,
            "valid": True,
            "gripped": False,
            "stamp_ns": now_ns,
            "pause_requested": False,
            "resume_requested": True,
        }
    )
    # Direct /events/teleop/clutch resume_requested CANNOT bypass _estop_latched!
    assert bridge.ownership.state == "ESTOP"
    assert getattr(bridge, "_recovery", None) is None

    # Even if forced to HOLD while _estop_latched=True, Grip edge CANNOT trigger takeover!
    bridge.ownership.state = "HOLD"
    bridge.receive_intervention_input(
        {
            "device_instance": "vr-1",
            "sequence": 2,
            "valid": True,
            "gripped": False,
            "stamp_ns": bridge.ownership.ros_clock(),
        }
    )
    bridge.receive_intervention_input(
        {
            "device_instance": "vr-1",
            "sequence": 3,
            "valid": True,
            "gripped": True,
            "stamp_ns": bridge.ownership.ros_clock(),
        }
    )
    assert bridge.ownership.state == "HOLD"
    bridge.ownership.fault("re-enter estop", estop=True)
    assert bridge.ownership.state == "ESTOP"

    vr_resumes: list[tuple[str, str]] = []
    vrdata_frames: list[dict] = []
    orig_pub = bridge.publish

    def _capture_vr_pub(topic, msg_type, payload):
        if topic == rt.config["vr"]["data_topic"]:
            vrdata_frames.append(json.loads(payload["data"]))
            return True
        return orig_pub(topic, msg_type, payload)

    bridge.publish = _capture_vr_pub  # type: ignore[method-assign]
    rt._dispatch_safety_resume = lambda reason, *, origin="dashboard": vr_resumes.append((reason, origin))  # type: ignore[method-assign]
    pose_zero = Pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    pkt_a_down = PosePacket(
        protocol_version=2,
        sequence=10,
        vr_timestamp=1.0,
        flags=HEAD_TRACKED_FLAG | LEFT_TRACKED_FLAG | RIGHT_TRACKED_FLAG,
        head=pose_zero,
        left=pose_zero,
        right=pose_zero,
        left_input=ControllerInput(),
        right_input=ControllerInput(held_mask=1, pressed_mask=1),
    )
    handler = VrPoseHandler(rt)
    handler.handle(pkt_a_down)
    assert vr_resumes == [("VR controller A button pressed", "vr")]
    assert len(vrdata_frames) == 1
    assert (vrdata_frames[-1]["inputs"]["right"]["held_mask"] & 1) == 0
    assert (vrdata_frames[-1]["inputs"]["right"]["pressed_mask"] & 1) == 0
    assert "a" not in vrdata_frames[-1]["inputs"]["right"]["held"]
    assert "a" not in vrdata_frames[-1]["inputs"]["right"]["pressed"]

    # While Grip is still held (from sequence 3), resume_safety_during_intervention rejects AND preserves _estop_latched!
    with pytest.raises(ValueError, match="Grip"):
        bridge.resume_safety_during_intervention("/custom/estop")
    assert bridge._estop_latched is True

    # Release Grip, then custom stop_topic is preserved by resume_safety_during_intervention -> ownership_recover!
    bridge.receive_intervention_input(
        {
            "device_instance": "vr-1",
            "sequence": 4,
            "valid": True,
            "gripped": False,
            "stamp_ns": bridge.ownership.ros_clock(),
        }
    )
    res_iv = bridge.resume_safety_during_intervention("/custom/estop")
    assert res_iv["pending_recovery"] is True
    # P1-1: _estop_latched stays True while async hardware recovery is still pending (never prematurely cleared!)
    assert bridge._estop_latched is True
    assert bridge._recovery_from_estop is True
    assert bridge._recovery_stop_topic == "/custom/estop"
    bridge._recovery = None
    bridge._recovery_from_estop = False
    bridge._estop_latched = False
    bridge.ownership.disable()

    # Concurrent disable() race during SafetyController.resume falls through to normal OFF resume path
    bridge._estop_latched = True
    bridge._command_output_enabled = False
    rt._safety_reason = "estop before concurrent disable"
    orig_resume_iv = bridge.resume_safety_during_intervention
    bridge.ownership.enable(preparing_capture=False, dagger_enabled=False)

    def _race_disable_during_resume(stop_topic="/custom/estop"):
        bridge.ownership.disable()
        return orig_resume_iv(stop_topic)

    bridge.resume_safety_during_intervention = _race_disable_during_resume  # type: ignore[method-assign]
    assert SafetyController.resume(rt, "resume racing disable") is True
    assert rt._safety_reason == ""
    assert bridge._command_output_enabled is True
    assert bridge._estop_latched is False
    bridge.resume_safety_during_intervention = orig_resume_iv  # type: ignore[method-assign]

    # 3. [P1-1, P1-2.2, P1-5, P2-2, P3-2] HTTP routes test:
    # - /api/teleop/source under E-Stop keeps /control/teleop/enabled=False
    # - /api/control/intervention/{enable,enable_dagger,takeover} & /api/teleop/home blocked (409) under E-Stop
    # - PUT /api/config & POST /api/robot-profiles/{id}/activate redact server.auth.token & check replay/export conflicts
    async def exercise_routes():
        bridge.emergency_stop("/custom/estop", "latched estop")
        rt._safety_reason = "latched estop"
        rt.control_runtime = SimpleNamespace(enabled=False, status=lambda: {"state": "unmanaged"})
        restarted_cfgs: list[dict] = []

        async def _fake_restart(new_cfg):
            restarted_cfgs.append(copy.deepcopy(new_cfg))
            rt.config = copy.deepcopy(new_cfg)
            rt.started_at = time.time()
            diag = getattr(rt, "diagnostics", None)
            if diag is not None and callable(getattr(diag, "mark_runtime_restart", None)):
                diag.mark_runtime_restart()

        rt.restart = _fake_restart  # type: ignore[method-assign]

        # Build a real create_app instance wired to rt to test actual put_config & activate_robot_profile
        orig_cls = app_module.MiddlewareRuntime
        orig_start = rt.start
        orig_stop = rt.stop
        rt.start = lambda: asyncio.sleep(0)  # type: ignore[method-assign]
        rt.stop = lambda: asyncio.sleep(0)  # type: ignore[method-assign]
        app_module.MiddlewareRuntime = lambda *_a, **_kw: rt  # type: ignore[assignment]
        try:
            full_app = app_module.create_app(store)
            async with TestClient(TestServer(full_app)) as client:
                # Authenticate with LAN token
                login_r = await client.post("/api/auth/login", json={"token": "super-secret-lan-token-12345"})
                assert login_r.status == 200

                # P1-1: Switching from motion -> vr while _safety_reason is latched publishes /control/teleop/enabled=False!
                published_teleop_en.clear()
                r_src = await client.post("/api/teleop/source", json={"source": "vr"})
                assert r_src.status == 202
                assert published_teleop_en and published_teleop_en[-1] is False

                # P1-2.2: Even after entering HOLD via enable, HTTP takeover, start_model, recover, return,
                # and teleop_home are ALL blocked with 409 while _safety_reason is latched!
                rt.recorder = SimpleNamespace(
                    is_recording=lambda: False,
                    status=lambda: {"recording": False, "writer_pid": None, "export_state": "idle"},
                    corrections=SimpleNamespace(
                        capture_mode="corrections_only",
                        status=lambda: {"ready": True, "active": False},
                    ),
                    prepare_corrections=lambda *_a, **_kw: None,
                    stop_corrections=lambda *_a, **_kw: None,
                )
                own_snap0 = bridge.ownership.snapshot()
                r_en_hold = await client.post(
                    "/api/control/intervention/enable",
                    json={
                        "request_id": "en-hold-1",
                        "session_id": own_snap0["session_id"],
                        "expected_epoch": own_snap0["epoch"],
                    },
                )
                assert r_en_hold.status == 202
                assert bridge.ownership.state == "HOLD"
                assert bridge._command_output_enabled is False
                own_snap = bridge.ownership.snapshot()
                for blocked_op in ("takeover", "start_model", "recover", "return"):
                    r_iv = await client.post(
                        f"/api/control/intervention/{blocked_op}",
                        json={
                            "request_id": f"blk-{blocked_op}",
                            "session_id": own_snap["session_id"],
                            "expected_epoch": own_snap["epoch"],
                        },
                    )
                    assert r_iv.status == 409
                r_dis_hold = await client.post(
                    "/api/control/intervention/disable",
                    json={
                        "request_id": "dis-hold-1",
                        "session_id": bridge.ownership.snapshot()["session_id"],
                        "expected_epoch": bridge.ownership.snapshot()["epoch"],
                    },
                )
                assert r_dis_hold.status == 202

                # Even if ownership is active in MANUAL, /api/teleop/home checks _safety_reason FIRST and returns 409!
                bridge.ownership.state = "MANUAL"
                r_home = await client.post("/api/teleop/home", json={})
                assert r_home.status == 409
                assert "安全停机仍有效" in (await r_home.text())
                bridge.ownership.state = "OFF"

                # P2-2: PUT /api/config and profile activate return 409 when dataset replay or export draining is active!
                rt.player = SimpleNamespace(status=lambda: {"is_active": True}, acknowledge_reset=lambda: None)
                get_cfg = await (await client.get("/api/config")).json()
                assert get_cfg["server"]["auth"]["token"] == "***"
                r_put_replay = await client.put("/api/config", json=get_cfg)
                assert r_put_replay.status == 409
                r_act_replay = await client.post("/api/robot-profiles/p2/activate")
                assert r_act_replay.status == 409
                rt.player = SimpleNamespace(status=lambda: {"is_active": False}, acknowledge_reset=lambda: None)

                rt.recorder = SimpleNamespace(
                    is_recording=lambda: False,
                    status=lambda: {"recording": False, "writer_pid": 99999, "export_state": "exporting"},
                )
                r_put_export = await client.put("/api/config", json=get_cfg)
                assert r_put_export.status == 409
                rt.recorder = SimpleNamespace(
                    is_recording=lambda: False,
                    status=lambda: {"recording": False, "writer_pid": None, "export_state": "idle"},
                )

                # P1-5: PUT /api/config and POST /api/robot-profiles/p2/activate MUST redact server.auth.token to "***"
                # in both 200 and 503 responses while preserving the real token in store.value!
                r_put_ok = await client.put("/api/config", json=get_cfg)
                assert r_put_ok.status == 200
                put_body = await r_put_ok.json()
                assert put_body["config"]["server"]["auth"]["token"] == "***"
                assert store.value["server"]["auth"]["token"] == "super-secret-lan-token-12345"

                r_act_ok = await client.post("/api/robot-profiles/p2/activate")
                assert r_act_ok.status == 200
                act_body = await r_act_ok.json()
                assert act_body["config"]["server"]["auth"]["token"] == "***"
                assert store.value["server"]["auth"]["token"] == "super-secret-lan-token-12345"

                # Also verify 503 failed control_runtime path redacts token!
                rt.control_runtime = SimpleNamespace(
                    enabled=True, status=lambda: {"state": "failed", "error": "sim fail"}
                )
                r_put_503 = await client.put("/api/config", json=act_body["config"])
                assert r_put_503.status == 503
                assert (await r_put_503.json())["config"]["server"]["auth"]["token"] == "***"
                r_act_503 = await client.post("/api/robot-profiles/p1/activate")
                assert r_act_503.status == 503
                assert (await r_act_503.json())["config"]["server"]["auth"]["token"] == "***"
                rt.control_runtime = SimpleNamespace(enabled=False, status=lambda: {"state": "unmanaged"})

                # P3-2: Deleting active profile clears runtime.session_profile_metadata
                rt.session_profile_metadata = {"profile_id": "p1", "display_name": "P1"}
                r_del = await client.delete("/api/robot-profiles/p1")
                assert r_del.status == 200
                assert (await r_del.json())["cleared_active"] is True
                assert rt.session_profile_metadata == {}
        finally:
            app_module.MiddlewareRuntime = orig_cls  # type: ignore[assignment]
            rt.start = orig_start  # type: ignore[method-assign]
            rt.stop = orig_stop  # type: ignore[method-assign]

    asyncio.run(exercise_routes())

    # 4. [P1-3] safety.enabled=False + safety.stop_on_startup=True MUST force startup E-Stop!
    rt_startup = app_module.MiddlewareRuntime(
        validate_config({"safety": {"enabled": False, "stop_on_startup": True}, "ros": {"enabled": False}}),
        tmp_path,
    )
    rt_startup.ros = RosBridge({"enabled": False}, lambda *_a: None)
    assert rt_startup.ros._command_output_enabled is True
    rt_startup._on_safety_event("middleware startup", force=True)
    assert rt_startup._safety_reason == "middleware startup"
    assert rt_startup.ros._command_output_enabled is False
    # Confirm app.py start() passes force=True on stop_on_startup:
    import inspect

    start_src = inspect.getsource(app_module.MiddlewareRuntime.start)
    assert '_on_safety_event("middleware startup", force=True)' in start_src

    # 5. [P2-4.3, P2-5 & P3-3] WebSocketBroadcaster NaN/Inf sanitization, bounded handshake flush, CancelledError cleanup,
    # and JogClient.safety_resume forwarding observed safety_generation WITHOUT a pre-resume GET /api/status (TOCTOU safe)!
    from tools.jog.client import MiddlewareHttpClient

    jog_reqs: list[tuple[str, str, dict | None]] = []
    jc = MiddlewareHttpClient("127.0.0.1", 7876)

    def _fake_jog_req(method: str, path: str, payload: dict | None = None, timeout: float = 2.5):
        jog_reqs.append((method, path, payload))
        if method == "GET" and path == "/api/status":
            return {"safety_generation": 9, "ros": {"state": "running", "command_mux": {"output_enabled": False}}}
        return {"accepted": True}

    jc._request = _fake_jog_req  # type: ignore[method-assign]
    jc.get_safety_snapshot()
    jog_reqs.clear()
    jc.safety_resume()
    assert jog_reqs == [
        ("POST", "/api/safety/resume", {"reason": "waist_jog_panel_resume", "safety_generation": 9}),
    ]
    jog_reqs.clear()
    jc.safety_resume(safety_generation=7)
    assert jog_reqs == [
        ("POST", "/api/safety/resume", {"reason": "waist_jog_panel_resume", "safety_generation": 7}),
    ]

    async def exercise_ws_broadcaster():
        sent_frames: list[str] = []

        class _FakeWs:
            async def send_str(self, s: str):
                sent_frames.append(s)
                # Continuously inject discrete events during handshake flush to test bounded termination!
                if len(sent_frames) < 200 and wb._handshaking.get(self) is not None:  # type: ignore[arg-type]
                    wb._handshaking[self].append('{"kind":"flood"}')  # type: ignore[index]

            async def close(self, **_kw):
                pass

        wb = WebSocketBroadcaster(send_timeout=0.2)
        fws = _FakeWs()
        wb.begin_handshake(fws)  # type: ignore[arg-type]
        ok = await wb.finish_handshake(
            fws,  # type: ignore[arg-type]
            {"kind": "connected", "payload": {"bad_nan": math.nan, "bad_inf": math.inf, "ok": 1.5}},
        )
        assert ok is True
        assert fws not in wb._handshaking
        parsed_first = json.loads(sent_frames[0])
        assert parsed_first["payload"] == {"bad_nan": None, "bad_inf": None, "ok": 1.5}
        assert len(sent_frames) <= 130  # 1 connected + at most 128 bounded flush frames

        # CancelledError during finish_handshake cleans up clients & _handshaking
        class _CancelWs:
            async def send_str(self, _s: str):
                raise asyncio.CancelledError()

            async def close(self, **_kw):
                pass

        cws = _CancelWs()
        wb.begin_handshake(cws)  # type: ignore[arg-type]
        with pytest.raises(asyncio.CancelledError):
            await wb.finish_handshake(cws, {"kind": "connected", "payload": {}})  # type: ignore[arg-type]
        assert cws not in wb.clients
        assert cws not in wb._handshaking

    asyncio.run(exercise_ws_broadcaster())


def test_blind_review2_safety_gating_manifest_logs_profiles_uploads_and_ws(tmp_path: Path, monkeypatch):
    import asyncio
    import concurrent.futures
    import subprocess
    import sys
    import threading
    import time
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock

    import yaml
    from aiohttp.test_utils import TestClient, TestServer

    from middleware.core import app as app_module
    from middleware.core import config as cfg_mod
    from middleware.core.config import ConfigError, ConfigStore, validate_config
    from middleware.core.control.command_dispatcher import CommandDispatcher
    from middleware.core.control.control_worker import ControlWorkerHost
    from middleware.core.control.ownership_ros_wire import OwnershipRosWiring
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.control.safety_controller import SafetyController
    from middleware.core.diagnostic_logs import DiagnosticLogs
    from middleware.core.media.vr_pose_handler import VrPoseHandler
    from middleware.core.media.ws_broadcaster import WebSocketBroadcaster
    from middleware.core.robot.hardware_manifest import infer_manifest_from_observations
    from middleware.core.robot.robot_profiles import RobotProfileError, RobotProfileManager
    from middleware.core.uploads.upload_integration import register_runtime_upload_routes
    from middleware.core.protocol import (
        ControllerInput,
        HEAD_TRACKED_FLAG,
        LEFT_TRACKED_FLAG,
        Pose,
        PosePacket,
        RIGHT_TRACKED_FLAG,
    )

    # 1. [P0-1] SafetyController.resume() MUST increment _safety_event_generation in inline mode!
    emitted: list[tuple[dict, list[str]]] = []
    cfg_p01 = validate_config({"safety": {"enabled": True, "stop_on_startup": True}, "ros": {"enabled": False}})
    rt = app_module.MiddlewareRuntime(cfg_p01, tmp_path)
    rt.emit = lambda ev, outs: emitted.append((ev, list(outs)))  # type: ignore[method-assign]
    bridge = RosBridge(cfg_p01["ros"], lambda *_a: None)
    bridge._command_output_enabled = False
    bridge._estop_latched = True
    rt.ros = bridge
    rt._safety_reason = "estop active"
    rt._safety_event_generation = 7
    assert SafetyController.resume(rt, "dashboard resume", origin="dashboard") is True
    assert rt._safety_event_generation == 8
    assert rt._safety_reason == ""
    assert bridge._command_output_enabled is True

    # 2. [P0-2] RosBridge.publish(), CommandDispatcher.drain_commands(), and HTTP /api/ros/publish block
    # authoritative control topics and positive control/motion topics during latched E-Stop!
    bridge._estop_latched = True
    bridge._command_output_enabled = False
    bridge._state = "running"
    pub_calls: list[tuple[str, str, dict]] = []
    bridge._enqueue = lambda cmd, *args: pub_calls.append((cmd, *args)) or True  # type: ignore[assignment]
    for blocked_topic, blocked_type, blocked_payload in (
        ("/control/hardware/enabled", "std_msgs/msg/Bool", {"data": True}),
        ("/control/motion/permit", "std_msgs/msg/String", {"data": "{}"}),
        ("/control/emergency_stop", "std_msgs/msg/Bool", {"data": False}),
        ("/control/teleop/enabled", "std_msgs/msg/Bool", {"data": True}),
        ("/teleop/arm/home", "std_msgs/msg/Bool", {"data": True}),
        ("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [0.5, 0.0, 0.0]}),
    ):
        assert bridge.publish(blocked_topic, blocked_type, blocked_payload) is False, blocked_topic
    # Negative stop commands MUST still be permitted under E-Stop!
    assert bridge.publish("/control/emergency_stop", "std_msgs/msg/Bool", {"data": True}) is True
    assert bridge.publish("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [0.0, 0.0, 0.0]}) is True
    assert len(pub_calls) == 2

    # CommandDispatcher.actor_negative_command also enforces 3-element finite zero-vel base check!
    assert CommandDispatcher.actor_negative_command(bridge, "publish", ("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [0.0, 0.0, 0.0]})) is True
    assert CommandDispatcher.actor_negative_command(bridge, "publish", ("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [0.2, 0.0, 0.0]})) is False
    assert CommandDispatcher.actor_negative_command(bridge, "publish", ("/action/base/command", "std_msgs/msg/Float64MultiArray", {"data": [float("nan"), 0.0, 0.0]})) is False
    assert CommandDispatcher.actor_negative_command(bridge, "publish", ("/control/emergency_stop", "std_msgs/msg/Bool", {"data": False})) is False
    assert CommandDispatcher.actor_negative_command(bridge, "publish", ("/control/emergency_stop", "std_msgs/msg/Bool", {"data": True})) is True

    # 3. [P0-3] MiddlewareRuntime with stop_on_startup=False preserves latched _safety_reason across restart(),
    # and initializes RosBridge with _initial_safety_latched=True BEFORE ros.start()!
    from middleware.core.recording.topic_recorder import TopicRecorder

    cfg_no_startup = validate_config({"safety": {"enabled": True, "stop_on_startup": False}, "ros": {"enabled": False}})
    rt_restart = app_module.MiddlewareRuntime(cfg_no_startup, tmp_path)
    rt_restart._safety_reason = "operator pressed estop before config save"
    rec_r = TopicRecorder({"directory": str(tmp_path / "rec_r")}, tmp_path)
    rt_restart.recorder = rec_r
    try:
        rt_restart._wire_ros_and_recorder(rec_r)
        assert rt_restart.config["ros"]["_initial_safety_latched"] is True
        assert rt_restart.ros._command_output_enabled is False
        assert rt_restart.ros._estop_latched is True
    finally:
        rec_r.shutdown()
    # Also verify startup window for stop_on_startup=True latches RosBridge BEFORE ros.start()!
    cfg_yes_startup = validate_config({"safety": {"enabled": True, "stop_on_startup": True}, "ros": {"enabled": False}})
    rt_start = app_module.MiddlewareRuntime(cfg_yes_startup, tmp_path)
    rec_s = TopicRecorder({"directory": str(tmp_path / "rec_s")}, tmp_path)
    rt_start.recorder = rec_s
    try:
        rt_start._wire_ros_and_recorder(rec_s)
        assert rt_start.ros._command_output_enabled is False
        assert rt_start.ros._estop_latched is True
    finally:
        rec_s.shutdown()

    # 4. [P1-1] OwnershipRosWiring.tick() 2.0s recovery timeout re-latches _estop_latched=True & republishes /control/emergency_stop=True!
    b_p11 = RosBridge({"enabled": False}, lambda *_a: None)
    b_p11.ownership.required_peers = ()
    b_p11.ownership.enable(preparing_capture=False, dagger_enabled=True)
    b_p11._estop_latched = True
    b_p11._command_output_enabled = False
    b_p11.ownership.fault("estop test", estop=True)
    b_p11._recovery_from_estop = True
    b_p11._recovery_stop_topic = "/custom/estop"
    b_p11._recovery = (b_p11.ownership.token, time.monotonic() - 2.5)  # expired 2.0s recovery deadline
    b_p11._ready_locked = lambda _now: False  # hardware still not ready
    sent_wire: list[tuple[str, bool]] = []

    class _MockBool:
        def __init__(self, data: bool):
            self.data = data

    class _MockPub:
        def __init__(self, topic: str):
            self.topic = topic

        def publish(self, msg):
            sent_wire.append((self.topic, bool(msg.data)))

    monkeypatch.setitem(sys.modules, "std_msgs", SimpleNamespace(msg=SimpleNamespace(Bool=_MockBool)))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(Bool=_MockBool))
    b_p11._publisher = lambda _node, _pubs, topic, _mtype, _cls: _MockPub(topic)  # type: ignore[method-assign]
    b_p11._publish_hardware_enable_locked = lambda _node, _pubs, en: sent_wire.append(("/control/hardware/enabled", bool(en)))  # type: ignore[method-assign]
    wiring_p11 = OwnershipRosWiring.__new__(OwnershipRosWiring)
    wiring_p11.bridge = b_p11
    wiring_p11.node = SimpleNamespace()
    wiring_p11.publishers = {}
    wiring_p11.send_permit = lambda *_a, **_kw: None  # type: ignore[method-assign]
    wiring_p11.tick()
    assert b_p11._recovery is None
    assert b_p11._estop_latched is True
    assert ("/custom/estop", True) in sent_wire
    assert ("/control/hardware/enabled", False) in sent_wire

    # 5. [P1-2] Bare-hand virtual A button MUST NOT auto-resume software E-Stop during active DAgger intervention!
    vr_resumes_p12: list[tuple[str, str]] = []
    b_p12 = RosBridge({"enabled": False}, lambda *_a: None)
    b_p12.ownership.required_peers = ()
    b_p12.ownership.enable(preparing_capture=False, dagger_enabled=True)
    b_p12.ownership.fault("estop during dagger", estop=True)
    b_p12._estop_latched = True
    b_p12._command_output_enabled = False
    rt_p12 = app_module.MiddlewareRuntime(validate_config({}), tmp_path)
    rt_p12.ros = b_p12
    rt_p12._safety_reason = "estop during dagger"
    rt_p12._dispatch_safety_resume = lambda reason, *, origin="vr": vr_resumes_p12.append((reason, origin))  # type: ignore[method-assign]
    rt_p12.emit = lambda *_a, **_kw: None  # type: ignore[method-assign]
    handler_p12 = VrPoseHandler(rt_p12)
    pose_zero = Pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    hand_pkt = PosePacket(
        protocol_version=2,
        sequence=1,
        vr_timestamp=1.0,
        flags=HEAD_TRACKED_FLAG | LEFT_TRACKED_FLAG | RIGHT_TRACKED_FLAG,
        head=pose_zero,
        left=pose_zero,
        right=pose_zero,
        left_input=ControllerInput(),
        right_input=ControllerInput(held_mask=1, pressed_mask=1),
    )
    handler_p12.handle(hand_pkt, pose_dict={"input_mode": "hand"})
    assert vr_resumes_p12 == [], "hand-tracking virtual A must NOT auto-resume during active intervention E-Stop"
    ctrl_pkt = PosePacket(
        protocol_version=2,
        sequence=2,
        vr_timestamp=1.02,
        flags=HEAD_TRACKED_FLAG | LEFT_TRACKED_FLAG | RIGHT_TRACKED_FLAG,
        head=pose_zero,
        left=pose_zero,
        right=pose_zero,
        left_input=ControllerInput(),
        right_input=ControllerInput(held_mask=1, pressed_mask=1),
    )
    handler_p12.handle(ctrl_pkt, pose_dict={"input_mode": "controller"})
    assert vr_resumes_p12 == [("VR controller A button pressed", "vr")]

    # 6. [P1-3] ControlWorkerHost._is_non_motion_jog_payload allows zero-vel base [0,0,0] and rejects non-zero/NaN!
    assert ControlWorkerHost._is_non_motion_jog_payload({"op": "base", "data": [0, 0, 0]}) is True
    assert ControlWorkerHost._is_non_motion_jog_payload({"op": "base", "data": [0.0, -0.0, 0.0]}) is True
    assert ControlWorkerHost._is_non_motion_jog_payload({"op": "base", "data": [0.1, 0.0, 0.0]}) is False
    assert ControlWorkerHost._is_non_motion_jog_payload({"op": "base", "data": [float("nan"), 0.0, 0.0]}) is False
    assert ControlWorkerHost._is_non_motion_jog_payload({"op": "base", "data": [0.0, 0.0]}) is False

    # 7. [P1-5] SafetyController.dispatch_resume() in non-isolated mode offloads to _control_commands executor!
    resume_thread_ids: list[int] = []
    done_ev = threading.Event()
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
    try:
        rt_p15 = SimpleNamespace(
            _stopping=False,
            _control_commands=pool,
            ros=SimpleNamespace(isolated_control_process=False),
            _on_safety_resume=lambda *_a, **_kw: (resume_thread_ids.append(threading.get_ident()), done_ev.set()),
            _log=lambda *_a, **_kw: None,
        )
        caller_tid = threading.get_ident()
        SafetyController.dispatch_resume(rt_p15, "vr A resume", origin="vr")
        assert done_ev.wait(2.0)
        assert resume_thread_ids == [resume_thread_ids[0]]
        assert resume_thread_ids[0] != caller_tid, "non-isolated dispatch_resume must not block VrGateway caller thread"
    finally:
        pool.shutdown(wait=True)

    # 8. [P1-6 & P3-11 & P0-2 HTTP & P2-6 teleop_home] HTTP integration tests:
    # - 409 on PUT /api/config during active recording does NOT call simulation.stop()!
    # - PUT /api/config with redacted "***" when auth is env-only does NOT persist literal "***" to disk!
    # - POST /api/ros/publish returns 403/409 for authoritative/positive topics under E-Stop!
    # - POST /api/teleop/home returns 503 when ros is stopped and 409 when publish returns False!
    async def run_http_checks():
        cfg_file = tmp_path / "http_cfg.yaml"
        store = ConfigStore(cfg_file)
        rt_http = app_module.MiddlewareRuntime(validate_config({"ros": {"enabled": False}}), tmp_path)
        rt_http.start = AsyncMock()  # type: ignore[method-assign]
        rt_http.stop = AsyncMock()  # type: ignore[method-assign]
        rt_http.restart = AsyncMock()  # type: ignore[method-assign]
        rt_http.recorder = SimpleNamespace(is_recording=lambda: True, status=lambda: {"recording": True})
        rt_http._safety_reason = "estop"
        mock_ros = SimpleNamespace(
            ownership=SimpleNamespace(active=False),
            _estop_latched=True,
            status=lambda: {"state": "running", "command_mux": {"source": "vr", "output_enabled": False, "hardware_ready": True}},
            publish=Mock(return_value=False),
            request_manual_home=Mock(return_value=False),
        )
        rt_http.ros = mock_ros
        sim_stop_mock = AsyncMock()
        mock_sim = SimpleNamespace(
            state="running",
            processes=[object()],
            lock=asyncio.Lock(),
            stop=sim_stop_mock,
            status=lambda: {"state": "running", "available": True, "logs": []},
            viewers=set(),
            latest_frame=None,
            profile_id="x1",
            set_viewer=lambda *_a, **_kw: None,
        )
        monkeypatch.setattr(app_module, "MiddlewareRuntime", lambda *_a, **_kw: rt_http)
        monkeypatch.setattr(app_module, "SimulationService", lambda *_a, **_kw: mock_sim)
        monkeypatch.setenv("HC_AUTH_TOKEN", "env-secret-token")
        app = app_module.create_app(store)
        async with TestClient(TestServer(app)) as client:
            # P1-6: PUT /api/config during active recording returns 409 and does NOT stop running simulation!
            new_cfg = validate_config(store.value)
            new_cfg["ros"]["domain_id"] = 29
            resp_409 = await client.put("/api/config", json=new_cfg)
            assert resp_409.status == 409
            sim_stop_mock.assert_not_awaited()

            # P0-2: POST /api/ros/publish rejects authoritative and positive topics under E-Stop!
            r_auth = await client.post(
                "/api/ros/publish",
                json={"topic": "/control/hardware/enabled", "type": "std_msgs/msg/Bool", "data": {"data": True}},
            )
            assert r_auth.status == 403
            r_estop_clr = await client.post(
                "/api/ros/publish",
                json={"topic": "/control/emergency_stop", "type": "std_msgs/msg/Bool", "data": {"data": False}},
            )
            assert r_estop_clr.status == 403
            r_pos = await client.post(
                "/api/ros/publish",
                json={"topic": "/control/teleop/enabled", "type": "std_msgs/msg/Bool", "data": {"data": True}},
            )
            assert r_pos.status == 409
            mock_ros.publish.assert_not_called()

            # P2-6: teleop_home returns 409 when publish returns False, and 503 when ros is stopped!
            rt_http._safety_reason = ""
            mock_ros._estop_latched = False
            mock_ros.status = lambda: {"state": "running", "command_mux": {"source": "vr", "output_enabled": True, "hardware_ready": True}}
            r_home_rej = await client.post("/api/teleop/home")
            assert r_home_rej.status == 409
            mock_ros.status = lambda: {"state": "stopped", "command_mux": {"source": "vr"}}
            r_home_503 = await client.post("/api/teleop/home")
            assert r_home_503.status == 503

            # P3-11: PUT /api/config with redacted "***" when auth is env-only does NOT persist "***" to disk!
            rt_http.recorder = SimpleNamespace(is_recording=lambda: False, status=lambda: {"recording": False})
            store.value.setdefault("server", {}).setdefault("auth", {})["token"] = ""
            store.save(store.value)
            submitted = validate_config(store.value)
            submitted["server"]["auth"]["token"] = "***"
            r_save = await client.put("/api/config", json=submitted)
            assert r_save.status == 200
            persisted_on_disk = yaml.safe_load(cfg_file.read_text(encoding="utf-8"))
            assert persisted_on_disk["server"]["auth"]["token"] == ""

    asyncio.run(run_http_checks())

    # 9. [P1-7 & P2-7] DiagnosticLogs unique per-boot session_id, snapshot floor_id, [err: 0], linear regex, Traceback!
    from middleware.core.diagnostic_logs import _infer_text_level
    fixed_logs = tmp_path / "fixed_logs"
    fixed_logs.mkdir()
    now_us = str(int(time.time() * 1_000_000))
    tb_batches = [
        SimpleNamespace(
            returncode=0,
            stdout="\n".join([
                json.dumps({
                    "__CURSOR": "s=br2;i=1",
                    "__REALTIME_TIMESTAMP": now_us,
                    "PRIORITY": "6",
                    "SYSLOG_IDENTIFIER": "hc-middleware",
                    "MESSAGE": "2026-12-26 10:00:00 [INFO] normal startup message",
                }),
                json.dumps({
                    "__CURSOR": "s=br2;i=2",
                    "__REALTIME_TIMESTAMP": now_us,
                    "PRIORITY": "6",
                    "SYSLOG_IDENTIFIER": "hc-middleware",
                    "MESSAGE": (
                        "Traceback (most recent call last):\n"
                        '  File "x.py", line 10, in run\n'
                        "    boom()\n"
                        "RuntimeError: fatal boom"
                    ),
                }),
            ]),
        )
    ]
    d1 = DiagnosticLogs(
        tmp_path,
        str(fixed_logs),
        journald_identifiers=["hc-middleware"],
        journald_min_level="info",
        journald_runner=lambda _cmd: tb_batches.pop(0) if tb_batches else SimpleNamespace(returncode=0, stdout=""),
    )
    d2 = DiagnosticLogs(tmp_path, str(fixed_logs))
    try:
        assert d1.current_session_id != d2.current_session_id
        d1._append(d1._normalize({"kind": "error", "source": "middleware", "level": "error", "message": "stale boot error"}))
        d1._recent_error_floor_id = 999999
        snap = d1.snapshot()
        assert all(int(row.get("recent_errors") or 0) == 0 for row in snap["summary"])
        # [INFO] ... [err: 0] must NOT be classified as error!
        assert _infer_text_level("[INFO] [driver]: arm status ok [err: 0]") == "info"
        assert _infer_text_level("[INFO] [driver]: arm status ok [error: none]") == "info"
        assert _infer_text_level("[ERROR] [driver]: servo fault [err: 5]") == "error"
        # Long bracket line must not trigger quadratic regex backtracking!
        t0 = time.monotonic()
        long_line = "[" + ("A" * 8000) + " !not-bracket"
        _infer_text_level(long_line)
        assert (time.monotonic() - t0) < 0.2
        # Journald multiline Traceback stays intact as one error entry separate from preceding INFO!
        d1._poll_journald()
        with d1._lock:
            tb_entries = [e for e in d1._entries if e.get("source") == "journald:hc-middleware"]
        assert len(tb_entries) >= 2
        assert any(e["level"] == "info" and "Traceback" not in e["message"] for e in tb_entries)
        assert any(
            e["level"] == "error"
            and "Traceback (most recent call last):" in e["message"]
            and "RuntimeError: fatal boom" in e["message"]
            for e in tb_entries
        )
    finally:
        d1.close()
        d2.close()

    # 10. [P1-8 & P2-10] hardware_manifest unified public joint names (openarmx, HC_REALMAN),
    # expected_model=None X1 waist mismatch detection, and /status/arms/drag writable protection!
    m_openarmx = infer_manifest_from_observations(
        active_profile_id="openarmx",
        expected_arm_joints=[f"openarmx_left_joint{i}" for i in range(1, 8)] + [f"openarmx_right_joint{i}" for i in range(1, 8)],
        expected_public_arm_joints=[f"left_joint_{i}" for i in range(1, 8)] + [f"right_joint_{i}" for i in range(1, 8)],
        observed_joint_names=[f"left_joint_{i}" for i in range(1, 8)] + [f"right_joint_{i}" for i in range(1, 8)],
    )
    assert m_openarmx["profile_mismatch"] is None
    m_realman_ok = infer_manifest_from_observations(
        active_profile_id="HC_REALMAN",
        expected_arm_joints=[f"left_joint{i}" for i in range(1, 7)] + [f"right_joint{i}" for i in range(1, 7)],
        expected_public_arm_joints=[f"left_joint_{i}" for i in range(1, 7)] + [f"right_joint_{i}" for i in range(1, 7)],
        observed_joint_names=[f"left_joint_{i}" for i in range(1, 7)] + [f"right_joint_{i}" for i in range(1, 7)],
    )
    assert m_realman_ok["profile_mismatch"] is None
    # 7-DOF public names observed on 6-DOF HC_REALMAN MUST detect mismatch!
    m_realman_bad = infer_manifest_from_observations(
        active_profile_id="HC_REALMAN",
        expected_arm_joints=[f"left_joint{i}" for i in range(1, 7)] + [f"right_joint{i}" for i in range(1, 7)],
        expected_public_arm_joints=[f"left_joint_{i}" for i in range(1, 7)] + [f"right_joint_{i}" for i in range(1, 7)],
        observed_joint_names=[f"left_joint_{i}" for i in range(1, 8)] + [f"right_joint_{i}" for i in range(1, 8)],
    )
    assert m_realman_bad["profile_mismatch"] is not None
    # openarmx (expected_model=None) seeing X1 waist signature MUST detect model_signature_mismatch!
    m_openarmx_x1_waist = infer_manifest_from_observations(
        active_profile_id="openarmx",
        expected_arm_joints=[f"openarmx_left_joint{i}" for i in range(1, 8)],
        expected_public_arm_joints=[f"left_joint_{i}" for i in range(1, 8)],
        observed_joint_names=[f"left_joint_{i}" for i in range(1, 8)] + ["leg_1", "leg_2", "zhi"],
    )
    assert m_openarmx_x1_waist["profile_mismatch"] is not None
    assert m_openarmx_x1_waist["profile_mismatch"]["kind"] == "model_signature_mismatch"
    # /status/arms/drag with enabled=False (no control_enabled) or robot_connected=False must NOT become writable via /status/teleop!
    m_drag_off = infer_manifest_from_observations(
        active_profile_id="x1",
        drag_status={"left": {"enabled": False}, "right": {"enabled": False}},
        teleop_capabilities={"left_arm": True, "right_arm": True},
    )
    assert m_drag_off["controllable_groups"]["left_arm"] is False
    assert m_drag_off["controllable_groups"]["right_arm"] is False
    m_drag_disconn = infer_manifest_from_observations(
        active_profile_id="x1",
        drag_status={"robot_connected": False, "left": {"enabled": True, "control_enabled": True}},
        teleop_capabilities={"left_arm": True, "right_arm": True},
    )
    assert m_drag_disconn["controllable_groups"]["left_arm"] is False
    assert m_drag_disconn["controllable_groups"]["right_arm"] is False

    # 11. [P1-13 & P2-10] Custom safety.stop_topic preserved, strict factory tuning defaults preserved,
    # 0-byte git tracked file != untracked, robot_profiles null/invalid YAML safety, upload worker cleanup on error,
    # and WebSocketBroadcaster per-connection send_lock!
    cfg_custom_stop = validate_config({"safety": {"stop_topic": "/custom/estop_1"}})
    assert cfg_custom_stop["safety"]["stop_topic"] == "/custom/estop_1"
    for bad_stop in ("no_leading_slash", "/", "/bad//double", "/bad space"):
        with pytest.raises(ConfigError):
            validate_config({"safety": {"stop_topic": bad_stop}})

    strict_root = tmp_path / "strict_robots"
    (strict_root / "tinybot").mkdir(parents=True)
    (strict_root / "tinybot" / "middleware.yaml").write_text(
        yaml.safe_dump(
            {
                "ros": {
                    "intervention": {
                        "first_point_jump_rad": 0.02,
                        "max_target_error_rad": 0.03,
                        "max_arm_velocity_rad_s": 0.02,
                        "max_arm_acceleration_rad_s2": 0.04,
                    }
                }
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    strict_res = cfg_mod.resolve_safety_tuning_defaults(
        validate_config({"robot_profiles": {"root": str(strict_root), "active": "tinybot"}}),
        tmp_path,
        profile_override="tinybot",
    )
    assert strict_res["defaults"]["ros.intervention.first_point_jump_rad"] == 0.02
    assert strict_res["defaults"]["ros.intervention.max_target_error_rad"] == 0.03
    assert strict_res["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 0.02

    # Git tracked 0-byte middleware.yaml returns ("ok", b"") rather than "untracked"!
    zero_repo = tmp_path / "zero_git_repo"
    zero_mw = zero_repo / "adapters" / "robots" / "zbot" / "middleware.yaml"
    zero_mw.parent.mkdir(parents=True)
    zero_mw.write_bytes(b"")
    subprocess.run(["git", "init", "-q"], cwd=zero_repo, check=True)
    subprocess.run(["git", "config", "user.email", "test@example.com"], cwd=zero_repo, check=True)
    subprocess.run(["git", "config", "user.name", "Test"], cwd=zero_repo, check=True)
    subprocess.run(["git", "add", "adapters/robots/zbot/middleware.yaml"], cwd=zero_repo, check=True)
    subprocess.run(["git", "commit", "-q", "-m", "empty mw"], cwd=zero_repo, check=True)
    st_zero, bytes_zero = cfg_mod._probe_git_head_bytes(zero_mw)
    assert st_zero == "ok" and bytes_zero == b""

    # RobotProfileManager.get_profile_topics() handles null sections and malformed YAML gracefully!
    prof_root = tmp_path / "prof_edge"
    (prof_root / "nullbot").mkdir(parents=True)
    (prof_root / "nullbot" / "arm_teleop.yaml").write_text("control: null\nbody: null\n", encoding="utf-8")
    (prof_root / "badbot").mkdir(parents=True)
    (prof_root / "badbot" / "arm_teleop.yaml").write_text("control: [unterminated\n", encoding="utf-8")
    mgr = RobotProfileManager(prof_root)
    assert isinstance(mgr.get_profile_topics("nullbot"), dict)
    with pytest.raises(RobotProfileError):
        mgr.get_profile_topics("badbot")

    # register_runtime_upload_routes -> update_upload_settings closes candidate UploadService if store.update() fails!
    async def check_upload_no_leak():
        from aiohttp import web as _web

        closed_candidates: list[object] = []

        class _FakeUploadService:
            def __init__(self, *_a, **_kw):
                self.closed = False

            def close(self):
                self.closed = True
                closed_candidates.append(self)

            def start(self):
                pass

            def status(self):
                return {"enabled": True}

        monkeypatch.setattr("middleware.core.uploads.upload_service.UploadService", _FakeUploadService)
        fake_store = SimpleNamespace(
            path=tmp_path / "u_cfg.yaml",
            value=validate_config({}),
            update=lambda _fn: (_ for _ in ()).throw(RuntimeError("disk full")),
        )
        fake_rt = SimpleNamespace(
            _restart_lock=asyncio.Lock(),
            recorder=SimpleNamespace(
                status=lambda: {"recording": False},
                artifact_state_dir=tmp_path,
                directory=tmp_path,
            ),
            platform=None,
            uploads=None,
            config=validate_config({}),
        )
        u_app = _web.Application()
        register_runtime_upload_routes(u_app, fake_store, fake_rt)  # type: ignore[arg-type]
        async with TestClient(TestServer(u_app)) as u_client:
            resp = await u_client.post(
                "/api/uploads/settings", json={"enabled": True, "auto_enqueue": False}
            )
            assert resp.status >= 400
        assert len(closed_candidates) == 1 and closed_candidates[0].closed is True

    asyncio.run(check_upload_no_leak())

    # WebSocketBroadcaster serializes concurrent send_json + _send_one on same WS!
    async def check_ws_send_lock():
        in_send = False
        overlap = False

        class _OverlapCheckWs:
            async def send_str(self, _s: str):
                nonlocal in_send, overlap
                if in_send:
                    overlap = True
                in_send = True
                await asyncio.sleep(0.02)
                in_send = False

        ws_obj = _OverlapCheckWs()
        wb = WebSocketBroadcaster(send_timeout=1.0)
        wb.clients.add(ws_obj)  # type: ignore[arg-type]
        await asyncio.gather(
            wb.send_json(ws_obj, {"type": "a"}),  # type: ignore[arg-type]
            wb._send_one(ws_obj, '{"type":"b"}'),  # type: ignore[arg-type]
            wb.send_json(ws_obj, {"type": "c"}),  # type: ignore[arg-type]
        )
        assert overlap is False

    asyncio.run(check_ws_send_lock())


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

    # 4. ROS /diagnostics pure-Python entry builder
    entries = build_diagnostic_entries({
        "active_blockers": {"state": "ready", "headline": "系统就绪", "items": []},
        "hardware_manifest": {"profile_mismatch": {"message": "left arm missing"}, "controllable_groups": {}},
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
    assert by_name["HC/HardwareManifest"]["level"] == LEVEL_ERROR
    assert by_name["HC/Performance"]["level"] == LEVEL_WARN
    assert by_name["HC/Topic/action/joint_states"]["level"] == LEVEL_WARN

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
