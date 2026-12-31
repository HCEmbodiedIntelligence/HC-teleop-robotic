"""Admission uses the current raw readers, with no hardware or publishing."""
import asyncio
import json
import time
from pathlib import Path
from types import SimpleNamespace

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from middleware.core.recording import recording_readiness as gate
from middleware.core.recording.recording_api import register_recording_routes
from middleware.core.recording.recording_controller import RecordingController


OBS = "/observation/joint_states"
WRIST = "/observation/cameras/left_wrist/depth/compressed"
ACTION = "/action/joint_states"
POSE = "/action/left_arm/pose"


def sample(topic, quiet=False):
    return dict(topic=topic, type="sensor_msgs/msg/JointState", state="no_data" if quiet else "ok",
                messages=0 if quiet else 10, has_data=not quiet, hz=0 if quiet else 100, min_hz=5,
                clock_ok=True, last_received_age=None if quiet else .01,
                header_stamp_sec=None if quiet else time.time())


class Writer:
    def __init__(self):
        self.active = None

    def status(self):
        return {"recording": bool(self.active), "path": self.active and self.active[0]}

    def start(self, name, metadata):
        self.active = (name, metadata)
        return name


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setenv("HC_RECORDING_READINESS", "1")
    monkeypatch.setenv("HC_RUNTIME_MODE", "teleop")
    monkeypatch.setattr(gate, "SETTLE_SEC", 0)
    topics = (OBS, WRIST, ACTION, POSE)
    health = {t: sample(t, t.startswith("/action/")) for t in topics}
    subs = [dict(topic=t, outputs=["record"], type=health[t]["type"]) for t in topics]
    subs += [dict(topic="/uninstalled", enabled=False, outputs=["record"]), dict(topic="/other", outputs=["ws"])]
    mux = dict(source="vr", output_enabled=False, hardware_ready=False, replay_active=False)
    status = dict(ros=dict(state="running", command_mux=mux, ownership=dict(state="OFF")),
                  safety_generation=3, safety_stop_active=True, replay=dict(is_active=False),
                  recording_executor=dict(state="ready", readers=[dict(state="ready", reported_at=time.time())],
                                          topic_health=health), recording={})
    writer = Writer()
    return SimpleNamespace(config={"ros": {"subscriptions": subs}}, _safety_event_generation=3,
                           session_profile_metadata={"profile_id": "test"}, platform=None,
                           recording_ros=SimpleNamespace(prepare_recording=lambda: None),
                           status=lambda: status, recorder=writer, upload_error=None,
                           emit=lambda *args: None, _log=lambda *args: None)


def test_scope_tracks_effective_selection_and_reader_only(rig):
    result = gate.status_summary(rig, rig.status())
    assert result["ready"] and result["scope"] == "locked_observations"
    assert result["topic_count"] == 4 and result["waiting_for_actions"] == sorted([ACTION, POSE])
    assert result["observations_ready"] and not result["motion_data_ready"]
    rig.status()["ros"]["topic_health"] = {WRIST: sample(WRIST)}
    rig.status()["recording_executor"]["topic_health"].pop(WRIST)
    assert not gate.status_summary(rig, rig.status())["ready"]
    rig.config["ros"]["subscriptions"][1]["enabled"] = False
    assert gate.status_summary(rig, rig.status())["topic_count"] == 3
    assert gate.status_summary(rig, rig.status())["ready"]


def test_resolved_start_waits_for_reader_reports_and_rechecks_safety(rig, monkeypatch):
    monkeypatch.setattr(gate, "SETTLE_SEC", 1)
    status = rig.status()
    health = status["recording_executor"]["topic_health"]
    health[WRIST]["messages"] = 1
    waits = []

    def updated(timeout):
        waits.append(timeout)
        if len(waits) == 1:
            health[WRIST]["messages"] = 2
            status["startup_readiness"] = {"ready": False}
        else:
            status["startup_readiness"] = {"ready": True}
            status["safety_generation"] = 4

    rig.recording_ros.wait_for_reader_update = updated
    rig.recording_input_status = rig.status
    rig.recorder.is_recording = lambda: False
    rig.recorder.status = lambda: pytest.fail("queried the full task status on the start path")
    result = gate.prepare(rig, {"mode": "local"})[-1]
    assert result["ready"] and result["safety_generation"] == 4
    assert len(waits) == 2 and all(0 < t <= .1 for t in waits)


def test_resolved_precheck_cannot_reset_active_reader(rig):
    rig.recorder.is_recording = lambda: True
    rig.recording_ros.prepare_recording = lambda: pytest.fail("active reader reset")
    gate.prepare(rig, {"mode": "local"})


@pytest.mark.parametrize("path, value", [
    ("ros.state", "stopped"), ("safety_stop_active", None), ("ros.ownership.state", "VR"),
    ("ros.command_mux.hardware_ready", True), ("ros.command_mux.output_enabled", True),
    ("ros.command_mux.source", "program"), ("ros.command_mux.replay_active", True),
    ("replay.is_active", True), ("recording_executor.error", "dead"),
    ("recording_executor.readers", []), ("recording_executor.readers", [{"state": "ready", "reported_at": 1}]),
    ("recording_executor.state", "monitoring"), ("safety_generation", None),
])
def test_no_inferred_lock_or_stale_executor(rig, path, value):
    target = rig.status()
    *parents, key = path.split(".")
    for parent in parents:
        target = target[parent]
    target[key] = value
    assert not gate.status_summary(rig, rig.status())["ready"]


@pytest.mark.parametrize("topic,change", [
    (WRIST, {"state": "low_rate"}), (OBS, {"messages": 1}), (OBS, {"last_received_age": 2}),
    (OBS, {"header_stamp_sec": 1}), (OBS, {"hz": 0}), (OBS, {"clock_ok": False}),
    (OBS, {"header_stamp_sec": None}), (ACTION, {"messages": 2}), (POSE, {"has_data": True}),
    (POSE, {"state": "unknown"}), (POSE, None),
])
def test_mixed_or_invalid_frames_are_rejected(rig, topic, change):
    health = rig.status()["recording_executor"]["topic_health"]
    if change is None:
        del health[topic]
    else:
        health[topic].update(change)
    assert not gate.status_summary(rig, rig.status())["ready"]


def test_motion_needs_all_selected_actions_and_lock_excludes_live_actions(rig):
    status = rig.status()
    health = status["recording_executor"]["topic_health"]
    health[ACTION] = sample(ACTION)
    assert not gate.status_summary(rig, status)["ready"]
    health[POSE] = sample(POSE)
    assert not gate.status_summary(rig, status)["ready"]
    status["safety_stop_active"] = False
    status["ros"]["command_mux"].update(hardware_ready=True, output_enabled=True)
    assert gate.status_summary(rig, status)["motion_data_ready"]
    del health[POSE]
    assert not gate.status_summary(rig, status)["ready"]


def test_vr_freezes_scope_and_marks_demo_without_mutating_runtime(rig):
    rig.session_profile_metadata["sensor_sources"] = json.dumps({"hands": "simulated", "head": "physical"})
    RecordingController(rig).vr_start()
    filename, metadata = rig.recorder.active
    assert filename.startswith("simulated_teleop_")
    assert metadata["recording_start_scope"] == "locked_observations"
    assert json.loads(metadata["recording_waiting_for_actions"]) == sorted([ACTION, POSE])
    assert "recording_start_scope" not in rig.session_profile_metadata


def test_vr_rejects_generation_change_or_missing_observation(rig):
    rig._safety_event_generation += 1
    RecordingController(rig).vr_start()
    assert not rig.recorder.active
    rig._safety_event_generation -= 1
    rig.status()["recording_executor"]["topic_health"].pop(OBS)
    RecordingController(rig).vr_start()
    assert not rig.recorder.active


def test_http_cannot_force_expired_frame_or_switch_to_upload(rig):
    async def exercise():
        app = web.Application()
        register_recording_routes(app, SimpleNamespace(value={"ros": {"subscriptions": []}}), rig)
        async with TestClient(TestServer(app)) as client:
            pre = await (await client.get("/api/recording/precheck")).json()
            assert pre["ready"] and not pre["can_force"] and pre["scope"] == "locked_observations"
            url = "/api/recording/start"
            resp = await client.post(url, json={"selection": {"mode": "platform"}})
            assert resp.status == 400 and not rig.recorder.active
            health = rig.status()["recording_executor"]["topic_health"]
            del health[WRIST]
            resp = await client.post(url, json={"force": True})
            payload = await resp.json()
            assert resp.status == 400 and not payload["can_force"] and not rig.recorder.active
            assert WRIST in {issue["topic"] for issue in payload["issues"]}
            health[WRIST] = sample(WRIST)
            assert (await client.post(url, json={"filename": "capture"})).status == 200
            assert rig.recorder.active[1]["recording_start_scope"] == "locked_observations"
            assert (await client.post(url, json={"filename": "second"})).status == 409
            assert rig.recorder.active[0] == "capture"
    asyncio.run(exercise())


def test_task_replay_does_not_reset_readers_and_simulated_files_cannot_upload(rig, tmp_path, monkeypatch):
    from humanoid_upload.common import UploadError
    from test_platform_task_recording import choice, connected, finish
    from middleware.core.recording.topic_recorder import read_recording_metadata

    _, rig.platform, rig.recorder = connected(tmp_path, monkeypatch)
    rig.session_profile_metadata.update(sensor_sources='{"hands": "simulated"}', profile_id="test-profile")
    local = dict(mode="local", request_id="repeat")
    try:
        path, identity = gate.start_checked(rig, "", local)
        assert Path(path).name.startswith("simulated_")
        rig.recording_ros.prepare_recording = lambda: pytest.fail("replay reset readers")
        assert gate.start_checked(rig, "", local) == (path, identity)
        with pytest.raises(UploadError, match="RECORDING_ACTIVE"):
            gate.start_checked(rig, "other", dict(mode="local"))
        rig.recorder.record({"topic": "/test", "payload": {"frame": 0}, "stamp_ns": time.time_ns()})
        rig.recorder.stop()
        finish(rig.recorder)
        assert gate.start_checked(rig, "", local) == (path, identity)
        assert read_recording_metadata(Path(path))["recording_start_scope"] == "locked_observations"
        with pytest.raises(UploadError, match="LOCAL_RECORDING_ONLY"):
            rig.recorder.upload_recording(identity, choice(rig.platform, "A"))
    finally:
        rig.recorder.close()


def test_cold_start_is_not_ready_until_all_modules_stabilize(rig):
    status = rig.status()
    status["startup_readiness"] = {"ready": False, "reason": "正在等待所有模块稳定"}
    summary = gate.status_summary(rig, status)
    assert not summary["ready"] and "模块" in summary["reason"]
    status["startup_readiness"]["ready"] = True
    assert gate.status_summary(rig, status)["ready"]


def test_source_mode_is_explicit_and_legacy_environment_unaffected(rig, monkeypatch):
    monkeypatch.delenv("HC_RECORDING_READINESS")
    assert not gate.enabled(rig)
    monkeypatch.setenv("HC_RUNTIME_MODE", "simulation")
    monkeypatch.setenv("HC_RECORDING_READINESS", "1")
    assert not gate.enabled(rig)
    rig.session_profile_metadata["sensor_sources"] = '{"hands": "simulated"}'
    assert gate.enabled(rig)
    rig.session_profile_metadata["sensor_sources"] = 'broken'
    assert not gate.status_summary(rig, rig.status())["ready"]


def test_generic_upload_cannot_send_simulated_mcap_after_rename(tmp_path):
    from middleware.core.recording.topic_recorder import TopicRecorder
    from middleware.core.uploads.storage import GenericUploadManager

    writer = TopicRecorder({"directory": str(tmp_path), "format": "mcap"}, tmp_path)
    queue = GenericUploadManager(tmp_path / "storage", tmp_path)
    try:
        queue.create_target({"name": "test", "provider": "webdav", "set_default": True,
                             "config": {"endpoint": "http://127.0.0.1:1"}})
        queue.update_settings({"enabled": True, "auto_upload": True})
        path = Path(writer.start("renamed", {"sensor_sources": '{"hands": "simulated"}'}))
        writer.record({"topic": "/test", "payload": {"frame": 0}, "stamp_ns": time.time_ns()})
        writer.stop()
        assert queue.enqueue_if_auto([path.name]) == []
        result = queue.enqueue([path.name])
        assert not result["ok"] and "本机" in result["failed"][0]["error"]
    finally:
        queue.stop()
        writer.shutdown()


def test_simulated_namespace_never_masquerades_as_physical(rig):
    for item in rig.config["ros"]["subscriptions"]:
        if item["topic"] == WRIST:
            item["topic"] = "/simulated" + WRIST
    health = rig.status()["recording_executor"]["topic_health"]
    health["/simulated" + WRIST] = sample("/simulated" + WRIST)
    rig.session_profile_metadata["sensor_sources"] = '{"left_wrist":"physical", "hands":"simulated"}'
    assert not gate.status_summary(rig, rig.status())["ready"]
    rig.session_profile_metadata["sensor_sources"] = '{"left_wrist":"simulated"}'
    assert gate.status_summary(rig, rig.status())["ready"]


def test_headerless_custom_subscription_needs_fresh_receipts(rig):
    rig.config["ros"]["subscriptions"][0]["type"] = "std_msgs/msg/String"
    stat = rig.status()["recording_executor"]["topic_health"][OBS]
    stat.update(type="std_msgs/msg/String", header_stamp_sec=None)
    assert gate.status_summary(rig, rig.status())["ready"]
    stat.update(last_received_age=None)
    assert not gate.status_summary(rig, rig.status())["ready"]


def test_dataset_markers_persist_without_filename_or_original_mcap(tmp_path):
    folder = tmp_path / "renamed"
    (folder / "meta").mkdir(parents=True)
    sync = folder / "meta" / "teleop_sync.json"
    sync.write_text(json.dumps({"recording_profile": {"sensor_sources": '{"right_wrist":"simulated"}'}}))
    assert gate.dataset_local_only(folder)
    sync.write_text(json.dumps({"recording_profile": {"sensor_sources": '{"right_wrist":"physical"}'}}))
    assert not gate.dataset_local_only(folder)


def test_x1_profile_has_eighteen_observations_and_three_waiting_actions(rig):
    import yaml
    from middleware.core.recording.sensor_sources import GROUPS, apply_sources

    profile = Path(__file__).resolve().parents[1] / "adapters/robots/x1/middleware.yaml"
    rig.config = yaml.safe_load(profile.read_text())
    ros = rig.config["ros"]
    sources = apply_sources(ros, {name: "simulated" for name in GROUPS}, set())
    rig.session_profile_metadata["sensor_sources"] = json.dumps(sources)
    health = {}
    for item in ros["subscriptions"]:
        if item.get("enabled", True) and "record" in item["outputs"]:
            topic = item["topic"]
            health[topic] = dict(sample(topic, topic.startswith("/action/")), type=item["type"])
    rig.status()["recording_executor"]["topic_health"] = health
    summary = gate.status_summary(rig, rig.status())
    assert summary["ready"] and summary["topic_count"] == 21
    assert set(summary["waiting_for_actions"]) == {ACTION, POSE, "/action/right_arm/pose"}
    assert not summary["motion_data_ready"] and summary["observations_ready"]
    del health["/simulated" + WRIST]
    assert not gate.status_summary(rig, rig.status())["ready"]


def test_http_managed_task_accepts_replay_and_rejects_a_competing_start(rig, tmp_path, monkeypatch):
    from test_platform_task_recording import connected

    _, rig.platform, rig.recorder = connected(tmp_path, monkeypatch)
    rig.session_profile_metadata["profile_id"] = "test-profile"

    async def exercise():
        app = web.Application()
        register_recording_routes(app, SimpleNamespace(value={}), rig)
        async with TestClient(TestServer(app)) as client:
            body = {"selection": {"mode": "local", "request_id": "request-1"}}
            url = "/api/recording/start"
            first = await client.post(url, json=body)
            assert first.status == 200
            path = (await first.json())["path"]
            rig.recording_ros.prepare_recording = lambda: pytest.fail("active reader reset")
            repeat = await client.post(url, json=body)
            assert repeat.status == 200 and (await repeat.json())["path"] == path
            assert (await client.get("/api/recording/precheck")).status == 200
            body["selection"]["request_id"] = "request-2"
            conflict = await client.post(url, json=body)
            assert conflict.status == 409 and (await conflict.json())["code"] == "RECORDING_ACTIVE"
            assert rig.recorder.is_recording()
    try:
        asyncio.run(exercise())
    finally:
        rig.recorder.close()


def test_complete_physical_motion_preserves_platform_capture(rig, tmp_path, monkeypatch):
    from test_platform_task_recording import choice, connected, finish
    from middleware.core.recording.topic_recorder import read_recording_metadata

    _, rig.platform, rig.recorder = connected(tmp_path, monkeypatch)
    rig.session_profile_metadata = {"profile_id": "test-profile", "sensor_sources": '{"left_wrist": "physical"}'}
    status = rig.status()
    status["safety_stop_active"] = False
    status["ros"]["command_mux"].update(output_enabled=True, hardware_ready=True)
    status["recording_executor"]["topic_health"].update({t: sample(t) for t in (ACTION, POSE)})
    try:
        task = choice(rig.platform, "A")
        path, _ = gate.start_checked(rig, "physical", task)
        rig.recorder.record({"topic": "/test", "payload": {"frame": 1}, "stamp_ns": time.time_ns()})
        rig.recorder.stop()
        finish(rig.recorder)
        metadata = read_recording_metadata(Path(path))
        assert metadata["recording_start_scope"] == "with_actions"
        assert json.loads(metadata["platform_task"])["collection_task_id"] == "A"
        assert not gate.dataset_local_only(Path(path))
        rig.session_profile_metadata["sensor_sources"] = '{"hands": "simulated"}'
        with pytest.raises(gate.ReadinessError, match="本机"):
            gate.start_checked(rig, "denied", task)
    finally:
        rig.recorder.close()
