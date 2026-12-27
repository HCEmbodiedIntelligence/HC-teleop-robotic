"""Comprehensive tests for architectural Steps 1 through 4."""
from __future__ import annotations

import io
import json
import os
import subprocess
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from middleware.core.active_blockers import evaluate_active_blockers
from middleware.core.diagnostic_logs import DiagnosticLogs
from middleware.core.robot.hardware_manifest import infer_manifest_from_observations
from tools.runtime.cpu_topology import load_cpu_topology
from tools.runtime.process_policy import resolve_role_policy

ROBOTS_ROOT = Path(__file__).resolve().parents[1] / "adapters" / "robots"


def _wait_for(service: DiagnosticLogs, predicate, timeout: float = 5.0):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = service.snapshot(limit=500, priority=False)
        if predicate(last):
            return last
        time.sleep(0.03)
    raise AssertionError(f"Timed out waiting for condition; last snapshot={last}")


# ── Step 1: Observability, QoS Alerts, Retention & Active Blockers ──────────


def test_diagnostic_logs_severity_parser_noise_filter_and_protected_alerts(tmp_path):
    project = tmp_path / "project"
    session = project / "runtime/teleop_logs/session_20261223_170000"
    (session / "middleware").mkdir(parents=True)
    buf = io.StringIO()
    now_us = str(int(time.time() * 1_000_000))
    lines = [
        "",
        "   ",
        "NvMMLiteOpen : Block : BlockType = 4",
        "NvMMLiteBlockCreate : Block : BlockType = 277",
        "NVMEDIA: Need to set EMC bandwidth : 126000",
        "NvVideo: bBlitMode is set to TRUE",
        "===== NvVideo: NVENC =====",
        "[RTPS_QOS_CHECK Error] Incompatible QoS on /observation/joint_states",
        "[HC-Middleware ERR] failed to bind discovery port",
        "[HC-Adapters WARN] retrying bridge parameter query",
        "RuntimeError: boom during startup",
        "[HC-DIAG ERROR] [dds/qos] echoed line",
    ]
    j_stdout = "\n".join(
        json.dumps({
            "__CURSOR": f"s=step1;i={idx}",
            "__REALTIME_TIMESTAMP": now_us,
            "PRIORITY": "6",
            "SYSLOG_IDENTIFIER": "hc-control",
            "MESSAGE": text,
        })
        for idx, text in enumerate(lines, 1)
    )
    batches = [SimpleNamespace(returncode=0, stdout=j_stdout)]
    svc = DiagnosticLogs(
        project,
        session / "middleware",
        max_entries=100,
        poll_interval=0.02,
        terminal_echo=True,
        terminal_stream=buf,
        journald_identifiers=["hc-control"],
        journald_runner=lambda _cmd: batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout=""),
    ).start()
    try:
        res = _wait_for(
            svc,
            lambda r: any("Incompatible QoS" in e["message"] for e in r["entries"])
            and any("boom during startup" in e["message"] for e in r["entries"]),
        )
        levels = {e["message"].splitlines()[0]: e["level"] for e in res["entries"]}
        assert levels["[RTPS_QOS_CHECK Error] Incompatible QoS on /observation/joint_states"] == "error"
        assert levels["[HC-Middleware ERR] failed to bind discovery port"] == "error"
        assert levels["[HC-Adapters WARN] retrying bridge parameter query"] == "warning"
        assert levels["RuntimeError: boom during startup"] == "error"
        assert not any("NvMMLite" in m or "NVMEDIA" in m or "NVENC" in m for m in levels)
        assert not any("[HC-DIAG ERROR] [dds/qos] echoed line" in m for m in levels)

        # Flood with 350 INFO entries (> max_entries=100) and verify protected alerts survive.
        for i in range(350):
            svc.log("info", f"info noise line {i}", source="middleware")
        _wait_for(svc, lambda r: any("info noise line 349" in e["message"] for e in r["entries"]))
        after_flood = svc.snapshot(level="warning", limit=200)
        msgs = [e["message"] for e in after_flood["entries"]]
        assert any("Incompatible QoS" in m for m in msgs)
        assert any("failed to bind discovery port" in m for m in msgs)
        assert any("boom during startup" in m for m in msgs)

        # Verify terminal echo emitted concise tagged lines and deduplicates repeats.
        svc.emit(
            {
                "kind": "qos_mismatch",
                "source": "dds/qos",
                "payload": {"level": "error", "message": "QoS mismatch on /action/joint_states"},
            }
        )
        svc.emit(
            {
                "kind": "qos_mismatch",
                "source": "dds/qos",
                "payload": {"level": "error", "message": "QoS mismatch on /action/joint_states"},
            }
        )
        svc.emit(
            {
                "kind": "safety_stop",
                "source": "ros_bridge",
                "payload": {"level": "error", "message": "middleware startup"},
            }
        )
        _wait_for(svc, lambda r: any("QoS mismatch on /action/joint_states" in e["message"] for e in r["entries"]))
        echo_text = buf.getvalue()
        assert "[HC-DIAG ERROR] [journald:hc-control] [RTPS_QOS_CHECK Error]" in echo_text
        assert "[HC-DIAG ERROR] [dds/qos] QoS mismatch on /action/joint_states" in echo_text
        assert echo_text.count("QoS mismatch on /action/joint_states") == 1
        assert "middleware startup" not in echo_text
    finally:
        svc.close()


def test_diagnostic_logs_journald_grace_window_and_hardware_subsystem_routing(tmp_path):
    project = tmp_path / "project"
    session = project / "runtime/teleop_logs/session_20261223_170100"
    (session / "middleware").mkdir(parents=True)

    now = time.time()
    recent_ts = now - 60.0
    seen_cmds: list[list[str]] = []
    batches = [
        SimpleNamespace(
            returncode=0,
            stdout=json.dumps({
                "__CURSOR": "s=hw1;i=1",
                "__REALTIME_TIMESTAMP": str(int(recent_ts * 1_000_000)),
                "PRIORITY": "3",
                "_SYSTEMD_UNIT": "hc-x1.service",
                "SYSLOG_IDENTIFIER": "hc-hardware",
                "MESSAGE": "[ERROR] [bridge]: recent startup fault 60s ago",
            }),
        )
    ]

    def _runner(cmd):
        seen_cmds.append(list(cmd))
        return batches.pop(0) if batches else SimpleNamespace(returncode=0, stdout="")

    svc = DiagnosticLogs(
        project,
        session / "middleware",
        poll_interval=0.02,
        journald_units=["hc-x1.service"],
        journald_grace_seconds=300.0,
        journald_runner=_runner,
    ).start()
    try:
        res = _wait_for(svc, lambda r: any("recent startup fault 60s ago" in e["message"] for e in r["entries"]))
        hw_entries = [e for e in res["entries"] if e["subsystem"] == "hardware"]
        assert len(hw_entries) == 1
        assert hw_entries[0]["source"] == "journald:hc-x1.service"
        since_args = [a for a in seen_cmds[0] if a.startswith("--since=@")]
        assert len(since_args) == 1
        assert abs(int(since_args[0].split("@", 1)[1]) - int(svc._started_at - 300.0)) <= 2
    finally:
        svc.close()


def test_qos_event_observer_refresh_and_on_mismatch_reporting(monkeypatch):
    pytest.importorskip("rclpy")
    import middleware.core.control.qos_event_observer as qos_mod

    class Group:
        def __init__(self):
            self.members = []

        def add_entity(self, entity):
            self.members.append(entity)

    class Handler:
        def __init__(self, group, event_type, callback):
            self.callback_group, self.event_type, self.callback = group, event_type, callback
            self._exc = None

        def __call__(self):
            return None

        def exception(self):
            return self._exc

    class Owner:
        def __init__(self, context, name="node"):
            self.context = context
            self._name = name
            self.waitables, self.publishers, self.subscriptions = [], [], []

        def get_name(self):
            return self._name

        def add_waitable(self, item):
            self.waitables.append(item)

        def remove_waitable(self, item):
            self.waitables.remove(item)

        def destroy_node(self):
            pass

    ctx = object()
    owner = Owner(ctx, "recorder_node")
    observer_node = Owner(ctx, "recorder_node_qos_observer")
    monkeypatch.setattr(qos_mod, "Node", Mock(return_value=observer_node))
    monkeypatch.setattr(qos_mod, "QoSEventHandler", Handler)
    monkeypatch.setattr(qos_mod, "ReentrantCallbackGroup", Group)

    class FakeExec:
        def __init__(self, context):
            self.ready = []

        def add_node(self, node):
            pass

        def wait_for_ready_callbacks(self, **kwargs):
            if self.ready:
                return self.ready.pop(0)
            raise qos_mod.TimeoutException()

        def shutdown(self, timeout_sec):
            return True

    monkeypatch.setattr(qos_mod, "SingleThreadedExecutor", FakeExec)

    def _default_incompatible_qos_callback(event):
        return event

    _default_incompatible_qos_callback.__module__ = "rclpy.qos_event"
    _default_incompatible_qos_callback.__qualname__ = (
        "SubscriptionEventCallbacks.create_event_handlers.<locals>._default_incompatible_qos_callback"
    )
    reported = []
    obs = qos_mod.QosEventObserver([owner], enabled=True, on_mismatch=reported.append)
    assert obs.start()
    try:
        # Dynamically add a subscription after start() and call refresh().
        late_handler = Handler(
            Group(),
            qos_mod.QoSSubscriptionEventType.RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS,
            _default_incompatible_qos_callback,
        )
        orig_cb = late_handler.callback
        sub = SimpleNamespace(topic_name="/observation/joint_states", event_handlers=[late_handler])
        owner.subscriptions.append(sub)
        owner.waitables.append(late_handler)

        assert obs.refresh() == 1
        assert late_handler.callback is orig_cb
        assert obs._record_mismatch(late_handler) is True
        assert len(reported) == 1
        assert reported[0]["topic"] == "/observation/joint_states"
        assert reported[0]["endpoint_kind"] == "subscription"
        assert obs.status()["mismatch_total"] == 1

        # After detach_endpoint, active mismatches for the destroyed endpoint are pruned
        # and stale callbacks must not fabricate blank 'unknown' mismatch rows.
        assert obs.detach_endpoint(owner, sub) == 1
        assert obs._record_mismatch(late_handler) is False
        assert obs.status()["mismatch_total"] == 0
        assert obs.status()["mismatches"] == []
    finally:
        obs.close()


def test_evaluate_active_blockers_priorities():
    ready = evaluate_active_blockers(
        {"runtime_mode": "simulation", "ros": {"state": "running", "topic_health": {}}}
    )
    assert ready["state"] == "ready"
    assert ready["items"] == []

    blocked = evaluate_active_blockers(
        {
            "runtime_mode": "teleop",
            "uptime_seconds": 10.0,
            "safety_stop_active": True,
            "safety_reason": "startup lock",
            "vr": {"connected": True},
            "ros": {
                "state": "running",
                "domain_id": 0,
                "command_mux": {"active_source": "motion"},
                "qos_events": {
                    "mismatches": [
                        {
                            "topic": "/observation/joint_states",
                            "endpoint_kind": "subscription",
                            "event_type": "INCOMPATIBLE_QOS",
                        }
                    ]
                },
                "topic_health": {
                    "/observation/joint_states": {"state": "no_data"},
                },
            },
        },
        hardware_manifest={
            "profile_mismatch": {"message": "期望 x1，实机为 x1l"},
            "controllable_groups": {"right_arm": True, "waist": False},
        },
    )
    assert blocked["state"] == "blocked"
    codes = [item["code"] for item in blocked["items"]]
    assert "profile_hardware_mismatch" in codes
    assert "qos_mismatch" in codes
    assert "no_joint_feedback" in codes
    assert "safety_stop_active" in codes
    assert "control_source_non_vr" in codes
    assert "hardware_readonly_groups" in codes

    actor_qos = evaluate_active_blockers(
        {
            "runtime_mode": "teleop",
            "ros": {
                "state": "running",
                "control_actor": {
                    "qos_events": {
                        "mismatches": [
                            {
                                "topic": "/status/hardware/manifest",
                                "endpoint_kind": "subscription",
                                "event_type": "RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS",
                            }
                        ]
                    }
                },
            },
        }
    )
    assert actor_qos["state"] == "blocked"
    qos_items = [item for item in actor_qos["items"] if item["code"] == "qos_mismatch"]
    assert len(qos_items) == 1 and qos_items[0]["severity"] == "blocked"


# ── Step 2: Live Hardware Observation Manifest ──────────────────────────────


def test_hardware_manifest_observation_inference_and_mismatch_detection():
    # Active profile expects x1 (leg_1, leg_2, zhi) while observed hardware joints match x1l.
    synth = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=["Joint1_R"],
        expected_waist_joints=["leg_1", "leg_2", "zhi"],
        observed_joint_names=["Joint1_R", "JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"],
        teleop_capabilities={"waist": False, "right": True, "source": "teleop_status"},
    )
    assert synth["robot_model"] == "x1l"
    assert synth["profile_mismatch"] is not None
    assert synth["profile_mismatch"]["observed_model"] == "x1l"
    assert synth["controllable_groups"]["right_arm"] is True
    assert synth["controllable_groups"]["waist"] is False

    # Matching profile has zero mismatch.
    ok = infer_manifest_from_observations(
        active_profile_id="x1l",
        expected_arm_joints=["Joint1_R"],
        expected_waist_joints=["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"],
        observed_joint_names=["Joint1_R", "JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"],
        drag_status={"right": {"control_enabled": True}, "waist_control_enabled": False},
    )
    assert ok["profile_mismatch"] is None
    assert ok["controllable_groups"]["waist"] is False

    # Missing expected arm joints message includes proper Chinese punctuation before 例如.
    missing = infer_manifest_from_observations(
        active_profile_id="custom",
        expected_arm_joints=[f"J{i}" for i in range(1, 7)],
        observed_joint_names=["Other1"],
    )
    assert missing["profile_mismatch"] is not None
    assert missing["profile_mismatch"]["kind"] == "missing_expected_arm_joints"
    assert "关节，例如" in missing["profile_mismatch"]["message"]


# ── Step 3: Self-Contained Per-Model Profiles & Single-Subscription Wiring ──


def test_robot_profiles_are_independent_and_self_contained(tmp_path):
    from middleware.core.robot.robot_profiles import RobotProfileManager

    assert not (ROBOTS_ROOT / "_base_hc_humanoid").exists()
    for pid in ("x1", "x1l"):
        pdir = ROBOTS_ROOT / pid
        assert not (pdir / "overlay.yaml").exists()
        teleop = yaml.safe_load((pdir / "arm_teleop.yaml").read_text(encoding="utf-8"))
        mw = yaml.safe_load((pdir / "middleware.yaml").read_text(encoding="utf-8"))
        assert "extends" not in teleop
        assert "extends" not in mw
        assert "arms" in teleop and "right" in teleop["arms"]
        assert "ros" in mw and "subscriptions" in mw["ros"]

    builtin_mgr = RobotProfileManager(ROBOTS_ROOT)
    builtin_list = builtin_mgr.list()
    builtin_ids = [item["id"] for item in builtin_list]
    assert "x1" in builtin_ids and "x1l" in builtin_ids
    assert all(not pid.startswith("_") for pid in builtin_ids)
    assert all(item.get("schema") != "invalid" for item in builtin_list)

    # Verify underscore-prefixed internal directories are ignored by RobotProfileManager.list().
    custom_root = tmp_path / "robots"
    (custom_root / "_scratch_internal").mkdir(parents=True)
    (custom_root / "_scratch_internal" / "arm_teleop.yaml").write_text("broken: true\n", encoding="utf-8")
    bot = custom_root / "custom_bot"
    (bot / "urdf").mkdir(parents=True)
    (bot / "urdf" / "bot.urdf").write_text(
        '<robot name="custom_bot"><link name="base_link"/><link name="ee_r"/>'
        '<joint name="j1" type="revolute"><parent link="base_link"/><child link="ee_r"/>'
        '<axis xyz="0 0 1"/><limit lower="-1.5" upper="1.5" effort="10" velocity="2"/></joint></robot>',
        encoding="utf-8",
    )
    (bot / "arm_teleop.yaml").write_text(
        yaml.safe_dump(
            {
                "robot": {"urdf_path": "urdf/bot.urdf", "base_link": "base_link", "initial_joints": {"j1": 0.2}},
                "control": {"backend": "v23", "rate_hz": 100.0, "command_topic": "/control/vr/joint_states"},
                "arms": {"right": {"vr_controller": "right", "ee_link": "ee_r", "joint_names": ["j1"]}},
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    custom_mgr = RobotProfileManager(custom_root)
    assert [item["id"] for item in custom_mgr.list()] == ["custom_bot"]


def test_ros_bridge_runner_ingests_drag_and_teleop_without_duplicate_subscriptions():
    from middleware.core.control.ros_bridge_runner import _ingest_drag_status, _ingest_teleop_caps

    bridge = SimpleNamespace(_latest_drag_status=None, _latest_teleop_capabilities=None)
    _ingest_drag_status(bridge, SimpleNamespace(data='{"any_fault": true, "right": {"has_error": true}}'))
    _ingest_teleop_caps(
        bridge,
        SimpleNamespace(
            data='{"enabled": true, "generic_controller": {"hardware_group_enabled": {"right": true, "left": false, "waist": false}}}'
        ),
    )
    assert bridge._latest_drag_status == {"any_fault": True, "right": {"has_error": True}}
    assert bridge._latest_teleop_capabilities == {"right": True, "left": False, "waist": False}

    synth = infer_manifest_from_observations(
        active_profile_id="x1",
        teleop_capabilities=bridge._latest_teleop_capabilities,
    )
    assert synth["controllable_groups"] == {"right_arm": True, "left_arm": False, "waist": False}
    assert "enabled" not in synth["controllable_groups"]

    # Malformed payloads are ignored cleanly without clobbering existing telemetry.
    _ingest_drag_status(bridge, SimpleNamespace(data="not-json"))
    assert bridge._latest_drag_status["any_fault"] is True


def test_ros_bridge_runner_early_joint_names_and_observable_fallbacks():
    from middleware.core.control.ros_bridge_runner import RosBridgeRunner

    pytest.importorskip("rclpy")
    created_subs = []
    timed_names = []

    class _FakeNode:
        def create_subscription(self, msg_type, topic, cb, qos, callback_group=None):
            sub = SimpleNamespace(topic=topic, cb=cb, qos=qos)
            created_subs.append(sub)
            return sub

    bridge = SimpleNamespace(
        _control_actor_mode=False,
        _telemetry_callback_group=None,
        _latest_observed_joint_names=[],
        _latest_drag_status=None,
        _latest_teleop_capabilities=None,
        on_frame=None,
        camera_topics=set(),
        config={
            "rosout_diagnostics": False,
            "subscriptions": [
                {
                    "topic": "/observation/joint_states",
                    "type": "sensor_msgs/msg/JointState",
                    "enabled": True,
                    "outputs": ["websocket"],
                    "event_max_hz": 0.001,
                }
            ],
        },
        _timed_callback=lambda name, fn: (timed_names.append(name) or fn),
        on_event=lambda *_args, **_kwargs: None,
        _count_telemetry_message=lambda: None,
    )
    runner = RosBridgeRunner(bridge)
    runner.telemetry_node = _FakeNode()
    runner._setup_telemetry_subscriptions(lambda _t: object, lambda _m: {})

    # Passive fallback subscriptions use BEST_EFFORT QoS and are NOT added to trackers
    # so robots that do not publish them never get false no_data/low_rate health alerts.
    from rclpy.qos import ReliabilityPolicy

    for fb_topic in ("/status/arms/drag", "/status/teleop"):
        assert fb_topic in runner.subscription_names
        assert fb_topic not in runner.trackers
        assert f"telemetry:{fb_topic}" in timed_names
        fb_sub = next(s for s in created_subs if s.topic == fb_topic)
        assert fb_sub.qos.reliability == ReliabilityPolicy.BEST_EFFORT

    # Joint names update immediately even when event_max_hz throttles websocket emission.
    obs_sub = next(s for s in created_subs if s.topic == "/observation/joint_states")
    obs_sub.cb(SimpleNamespace(name=["Joint1_R", "Joint2_R"]))
    obs_sub.cb(SimpleNamespace(name=["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"]))
    assert bridge._latest_observed_joint_names == ["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"]


def test_common_env_exports_auto_tune_encoder_thread_overrides(tmp_path):
    repo_root = Path(__file__).resolve().parents[1]
    topo_file = tmp_path / "cpu_topology.local.env"
    topo_file.write_text(
        'HC_TOPOLOGY_MIN_CORES="8"\n'
        'HC_X1L_ECAT_CPU="2"\n'
        'HC_VIDEO_ENCODE_THREADS="3"\n'
        'HC_DEPTH_ENCODE_THREADS="2"\n',
        encoding="utf-8",
    )
    clean_env = {
        k: v for k, v in os.environ.items()
        if not k.startswith("HC_")
    }
    clean_env["HC_CPU_TOPOLOGY_FILE"] = str(topo_file)
    res = subprocess.run(
        [
            "bash",
            "-c",
            'source "$1/tools/runtime/common_env.sh" && hc_load_cpu_topology && '
            'python3 -c \'import json, os; print(json.dumps({k: os.environ.get(k) for k in '
            '("HC_TOPOLOGY_MIN_CORES","HC_X1L_ECAT_CPU","HC_VIDEO_ENCODE_THREADS","HC_DEPTH_ENCODE_THREADS")}))\'',
            "--",
            str(repo_root),
        ],
        env=clean_env,
        capture_output=True,
        text=True,
        check=True,
    )
    exported = json.loads(res.stdout.strip().splitlines()[-1])
    assert exported == {
        "HC_TOPOLOGY_MIN_CORES": "8",
        "HC_X1L_ECAT_CPU": "2",
        "HC_VIDEO_ENCODE_THREADS": "3",
        "HC_DEPTH_ENCODE_THREADS": "2",
    }


# ── Step 4: Unified Declarative Process Scheduling Policy ───────────────────


def test_process_policy_12_core_partitioning_and_small_host_degradation(monkeypatch):
    monkeypatch.setattr("tools.runtime.cpu_topology.find_topology_env_file", lambda _r=None: None)
    for var in (
        "HC_CPU_TOPOLOGY_FILE", "HC_RECORDING_CPUS", "HC_DATASET_CPUS", "HC_TRANSCODE_CPUS",
        "HC_MEDIA_CPUS", "HC_X1_MEDIA_CPUS", "HC_SUPPORT_CPUS", "HC_X1_SUPPORT_CPUS",
        "HC_STD_SUPPORT_CPUS", "HC_X1L_SUPPORT_CPUS", "HC_RT_EXCLUSIVE_CPUS",
        "HC_STD_RT_EXCLUSIVE_CPUS", "HC_X1L_RT_EXCLUSIVE_CPUS", "HC_MARVIN_RT_CPU",
        "HC_STD_MARVIN_RT_CPU", "HC_X1L_MARVIN_RT_CPU", "HC_X1L_ECAT_CPU",
        "HC_V23_CPU", "HC_CONTROL_CPU", "HC_TOPOLOGY_MIN_CORES", "HC_SAFE_SYSTEM_CPUS",
    ):
        monkeypatch.delenv(var, raising=False)

    topo_x1l = load_cpu_topology(has_ethercat_master=True)
    twelve = set(range(12))

    ctrl = resolve_role_policy("control_rt", topology=topo_x1l, online_cpus=twelve, allowed_cpus=twelve)
    solver = resolve_role_policy("solver_rt", topology=topo_x1l, online_cpus=twelve, allowed_cpus=twelve)
    dataset = resolve_role_policy("dataset_projection", topology=topo_x1l, online_cpus=twelve, allowed_cpus=twelve)
    shared_reader = resolve_role_policy("recording_reader_shared", topology=topo_x1l, online_cpus=twelve, allowed_cpus=twelve)
    artifact = resolve_role_policy("artifact_worker", topology=topo_x1l, online_cpus=twelve, allowed_cpus=twelve)

    assert ctrl.cpus == frozenset({3})
    assert solver.cpus == frozenset({2})
    assert dataset.cpus == frozenset({7}) and dataset.nice == -3
    assert shared_reader.cpus == frozenset({7, 8, 9, 10, 11}) and shared_reader.nice == -2
    assert artifact.nice == 10
    assert artifact.transcode_pool_cpus == frozenset({8, 9, 10, 11})
    assert artifact.cpus == frozenset({11})
    assert not (artifact.transcode_pool_cpus & {1, 2, 3, 4, 5, 6, 7})

    # On an 8-core dev machine, CPU pinning degrades gracefully to unpinned.
    eight = set(range(8))
    dev_policy = resolve_role_policy("recording_reader_shared", topology=topo_x1l, online_cpus=eight, allowed_cpus=eight)
    assert dev_policy.degraded is True
    assert dev_policy.cpus == frozenset()


def test_diagnostic_logs_bracket_regex_precision_and_journald_passthrough(tmp_path):
    from middleware.core.diagnostic_logs import _filter_journal_message, _infer_text_level

    project = tmp_path / "project"
    session = project / "runtime/teleop_logs/session_20261225_200000"
    (session / "middleware").mkdir(parents=True)
    now_us = str(int(time.time() * 1_000_000))
    j_batches = [
        SimpleNamespace(
            returncode=0,
            stdout=json.dumps({
                "__CURSOR": "s=p28;i=1",
                "__REALTIME_TIMESTAMP": now_us,
                "PRIORITY": "6",
                "SYSLOG_IDENTIFIER": "hc-hardware",
                "MESSAGE": f"[HC-Middleware ERR] [{time.time():.6f}] real aligned journald error",
            }),
        )
    ]
    svc = DiagnosticLogs(
        project,
        session / "middleware",
        poll_interval=0.02,
        journald_identifiers=["hc-hardware"],
        journald_runner=lambda _cmd: j_batches.pop(0) if j_batches else SimpleNamespace(returncode=0, stdout=""),
    ).start()
    try:
        # P2-8: module names containing _err / -error / -warn must stay info, not error/warn.
        def _level(line: str) -> str:
            filtered = _filter_journal_message(line)
            return _infer_text_level(filtered) if filtered else "filtered"

        assert _level("[camera_err] connected ok") == "info"
        assert _level("[no-error] healthy") == "info"
        assert _level("[auth-warn] ok") == "info"
        assert _level("[RTPS_QOS_CHECK Error] incompatible qos") == "error"
        assert _level("[HC-Middleware ERR] failed") == "error"
        assert _level("[HC-Adapters WARN] retrying") == "warning"
        assert _level("[my_node WARN] jitter") == "warning"
        assert _level("[camera: error] frame dropped") == "error"
        assert _level("2026-12-25 12:00:00 ValueError: bad value") == "error"

        # P2-1: recorder refreshes qos_observer after initial, capture creation (before spin), and deactivated idle_readers.
        rec_src = (Path(__file__).resolve().parents[1] / "middleware/core/recording/ros_recording_executor.py").read_text(encoding="utf-8")
        assert rec_src.count("qos_observer.refresh()") >= 4
        # Behavioral check: activate_subscriptions calls refresh() BEFORE preroll spin_once.
        act_body = rec_src.split("def activate_subscriptions()", 1)[1].split("def deactivate_capture_subscriptions()", 1)[0]
        assert act_body.index("qos_observer.refresh()") < act_body.index("executor.spin_once")

        # Behavioral QosEventObserver checks: detach closes _cb_iter; untracked waitable handler still runs.
        from middleware.core.control.qos_event_observer import QosEventObserver
        closed_flag = {"closed": False}

        class _FakeIter:
            def close(self):
                closed_flag["closed"] = True

        fake_exec = SimpleNamespace(_cb_iter=_FakeIter(), _cached_counts=(1, 1, 1))
        fake_handler = Mock()
        fake_handler.callback_group = SimpleNamespace(entities=set(), add_entity=lambda _e: None, remove_entity=lambda _e: None)
        fake_owner = SimpleNamespace(waitables=[], add_waitable=lambda h: fake_owner.waitables.append(h))
        fake_obs_node = SimpleNamespace(waitables=[fake_handler], remove_waitable=lambda h: fake_obs_node.waitables.remove(h))
        fake_ep = SimpleNamespace(event_handlers=[fake_handler])
        obs = QosEventObserver([])
        obs._executor = fake_exec
        obs._observer = fake_obs_node
        obs._group = SimpleNamespace(entities=set(), add_entity=lambda _e: None, remove_entity=lambda _e: None)
        obs._entries = [(fake_owner, fake_handler, fake_handler.callback_group)]
        assert obs.detach_endpoint(fake_owner, fake_ep) == 1
        assert closed_flag["closed"] is True
        assert fake_exec._cb_iter is None
        assert fake_exec._cached_counts is None

        # Untracked waitable (e.g. /parameter_events) still invokes handler() in _run().
        from rclpy.executors import TimeoutException
        drained = {"called": 0}
        def _fake_internal_handler():
            drained["called"] += 1
        _fake_internal_handler.exception = lambda: None
        obs2 = QosEventObserver([])
        obs2._entries = []
        obs2._handler_meta = {}
        seq = [(_fake_internal_handler, object(), None), TimeoutException()]
        def _fake_wait(timeout_sec=0.0):
            if not seq:
                obs2._stop.set()
                raise TimeoutException()
            item = seq.pop(0)
            if isinstance(item, Exception):
                obs2._stop.set()
                raise item
            return item
        obs2._executor = SimpleNamespace(wait_for_ready_callbacks=_fake_wait)
        obs2._run()
        assert drained["called"] == 1

        # P2-8: journald record ingested cleanly as hardware error with cursor tracking.
        res = _wait_for(
            svc,
            lambda r: any("real aligned journald error" in e["message"] for e in r["entries"]),
        )
        assert any(e["subsystem"] == "hardware" and e["level"] == "error" for e in res["entries"])
    finally:
        svc.close()


def test_qos_observer_cleans_humble_weakref_callback_group_entities(monkeypatch):
    import weakref

    pytest.importorskip("rclpy")
    import middleware.core.control.qos_event_observer as qos_mod

    class HumbleCallbackGroup:
        """Matches ROS 2 Humble CallbackGroup: weakref set .entities and NO remove_entity()."""

        def __init__(self):
            self.entities = set()

        def add_entity(self, entity):
            self.entities.add(weakref.ref(entity))

    class Handler:
        def __init__(self, group, event_type, callback):
            self.callback_group, self.event_type, self.callback = group, event_type, callback
            self._exc = None

        def __call__(self):
            return None

        def exception(self):
            return self._exc

    class Owner:
        def __init__(self, context, name="node"):
            self.context = context
            self._name = name
            self.waitables, self.publishers, self.subscriptions = [], [], []

        def get_name(self):
            return self._name

        def add_waitable(self, item):
            self.waitables.append(item)

        def remove_waitable(self, item):
            self.waitables.remove(item)

        def destroy_node(self):
            pass

    ctx = object()
    owner = Owner(ctx, "rec")
    obs_node = Owner(ctx, "rec_qos_observer")
    monkeypatch.setattr(qos_mod, "Node", Mock(return_value=obs_node))
    monkeypatch.setattr(qos_mod, "QoSEventHandler", Handler)
    monkeypatch.setattr(qos_mod, "ReentrantCallbackGroup", HumbleCallbackGroup)

    class FakeExec:
        def __init__(self, context):
            pass

        def add_node(self, _node):
            pass

        def wait_for_ready_callbacks(self, **_kw):
            raise qos_mod.TimeoutException()

        def shutdown(self, timeout_sec):
            return True

    monkeypatch.setattr(qos_mod, "SingleThreadedExecutor", FakeExec)

    def _default_incompatible_qos_callback(event):
        return event

    _default_incompatible_qos_callback.__module__ = "rclpy.qos_event"
    _default_incompatible_qos_callback.__qualname__ = (
        "SubscriptionEventCallbacks.create_event_handlers.<locals>._default_incompatible_qos_callback"
    )
    obs = qos_mod.QosEventObserver([owner], enabled=True)
    assert obs.start()
    try:
        orig_group = HumbleCallbackGroup()
        for _ in range(20):
            handler = Handler(
                orig_group,
                qos_mod.QoSSubscriptionEventType.RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS,
                _default_incompatible_qos_callback,
            )
            orig_group.add_entity(handler)
            sub = SimpleNamespace(topic_name="/cam/image", event_handlers=[handler])
            owner.subscriptions = [sub]
            owner.waitables = [handler]
            assert obs.refresh() == 1
            assert handler.callback_group is obs._group
            assert weakref.ref(handler) in obs._group.entities
            assert weakref.ref(handler) not in orig_group.entities
            assert obs.detach_endpoint(owner, sub) == 1
            assert weakref.ref(handler) not in obs._group.entities
            assert weakref.ref(handler) in orig_group.entities
            assert len(obs._group.entities) == 0
    finally:
        obs.close()


def test_hardware_manifest_allows_single_arm_debug_but_blocks_wrong_profile():
    # Single-arm bringup: 7 right-arm joints online, 7 left-arm joints absent -> NOT mismatch.
    expected = [f"Joint{i}_R" for i in range(1, 8)] + [f"Joint{i}_L" for i in range(1, 8)]
    single_arm = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=expected,
        observed_joint_names=[f"Joint{i}_R" for i in range(1, 8)],
    )
    assert single_arm["profile_mismatch"] is None

    # Wrong robot profile (0 matching arm joints) -> still blocked.
    wrong = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=expected,
        observed_joint_names=[f"openarm_left_joint{i}" for i in range(1, 8)],
    )
    assert wrong["profile_mismatch"] is not None
    assert wrong["profile_mismatch"]["kind"] == "missing_expected_arm_joints"


def test_round2_qos_observer_holds_exec_lock_during_handler_and_passive_joint_fallback():
    import threading

    pytest.importorskip("rclpy")
    from rclpy.executors import TimeoutException
    from middleware.core.control.qos_event_observer import QosEventObserver
    from middleware.core.control.ros_bridge_runner import RosBridgeRunner, _ingest_drag_status, _ingest_teleop_caps

    # 1. P2-2: QosEventObserver._run() holds _exec_lock across handler() and handler.exception()
    # so detach_endpoint() cannot race with an executing native handle callback.
    obs = QosEventObserver([])
    lock_states: list[bool] = []

    def _checked_handler():
        # Attempt non-blocking acquire from another thread to verify _exec_lock is held.
        acquired_other = []
        def _probe():
            got = obs._exec_lock.acquire(blocking=False)
            if got:
                obs._exec_lock.release()
            acquired_other.append(got)
        t = threading.Thread(target=_probe)
        t.start()
        t.join(timeout=2.0)
        lock_states.append(acquired_other == [False])

    _checked_handler.exception = lambda: None
    seq = [(_checked_handler, object(), None), TimeoutException()]

    def _wait_once(timeout_sec=0.0):
        item = seq.pop(0)
        if isinstance(item, Exception):
            obs._stop.set()
            raise item
        return item

    obs._executor = SimpleNamespace(wait_for_ready_callbacks=_wait_once)
    obs._run()
    assert lock_states == [True]

    # 2. P2-10: RosBridgeRunner._setup_telemetry_subscriptions attaches passive fallback subscription
    # for /observation/joint_states even when configured with outputs: [] / enabled: false,
    # and _ingest_drag_status / _ingest_teleop_caps stamp monotonic arrival times.
    created_subs: list[tuple[str, Any]] = []

    class _FakeTelNode:
        def create_subscription(self, _msg_cls, topic, cb, _qos, callback_group=None):
            created_subs.append((topic, cb))
            return SimpleNamespace(topic_name=topic)

    fake_bridge = SimpleNamespace(
        _control_actor_mode=False,
        config={
            "rosout_diagnostics": False,
            "subscriptions": [
                {
                    "topic": "/observation/joint_states",
                    "type": "sensor_msgs/msg/JointState",
                    "enabled": False,
                    "outputs": [],
                }
            ],
        },
        on_frame=None,
        camera_topics=set(),
        _telemetry_callback_group=object(),
        _timed_callback=lambda _name, fn: fn,
        _latest_observed_joint_names=[],
        _latest_observed_joints_mono=None,
        _latest_drag_status=None,
        _latest_drag_status_mono=None,
        _latest_teleop_capabilities=None,
        _latest_teleop_capabilities_mono=None,
    )
    sess = RosBridgeRunner(fake_bridge)
    sess.telemetry_node = _FakeTelNode()
    sess._setup_telemetry_subscriptions(Mock(), Mock())
    joint_cbs = [cb for topic, cb in created_subs if topic == "/observation/joint_states"]
    assert len(joint_cbs) == 1
    assert "/observation/joint_states" not in sess.trackers
    joint_cbs[0](SimpleNamespace(name=["Joint1_R", "", "Joint2_R"]))
    assert fake_bridge._latest_observed_joint_names == ["Joint1_R", "Joint2_R"]
    assert isinstance(fake_bridge._latest_observed_joints_mono, float)

    _ingest_drag_status(fake_bridge, SimpleNamespace(data='{"left": {"enabled": false, "control_enabled": false}}'))
    _ingest_teleop_caps(fake_bridge, SimpleNamespace(data='{"hardware_capabilities": {"left": true}}'))
    assert isinstance(fake_bridge._latest_drag_status_mono, float)
    assert isinstance(fake_bridge._latest_teleop_capabilities_mono, float)


def test_round3_qos_observer_detach_prunes_mismatches_and_unblocks_active_blockers(monkeypatch):
    import weakref

    pytest.importorskip("rclpy")
    import middleware.core.control.qos_event_observer as qos_mod

    class _Group:
        def __init__(self):
            self.entities = set()

        def add_entity(self, entity):
            self.entities.add(weakref.ref(entity))

    class _Handler:
        def __init__(self, group, event_type, callback):
            self.callback_group, self.event_type, self.callback = group, event_type, callback
            self._exc = None

        def __call__(self):
            return None

        def exception(self):
            return self._exc

    class _Owner:
        def __init__(self, context, name="rec"):
            self.context = context
            self._name = name
            self.waitables, self.publishers, self.subscriptions = [], [], []

        def get_name(self):
            return self._name

        def add_waitable(self, item):
            self.waitables.append(item)

        def remove_waitable(self, item):
            self.waitables.remove(item)

        def destroy_node(self):
            pass

    ctx = object()
    owner = _Owner(ctx, "hc_recorder")
    obs_node = _Owner(ctx, "hc_recorder_qos_observer")
    monkeypatch.setattr(qos_mod, "Node", Mock(return_value=obs_node))
    monkeypatch.setattr(qos_mod, "QoSEventHandler", _Handler)
    monkeypatch.setattr(qos_mod, "ReentrantCallbackGroup", _Group)

    class _FakeExec:
        def __init__(self, context):
            pass

        def add_node(self, _node):
            pass

        def wait_for_ready_callbacks(self, **_kw):
            raise qos_mod.TimeoutException()

        def shutdown(self, timeout_sec):
            return True

    monkeypatch.setattr(qos_mod, "SingleThreadedExecutor", _FakeExec)

    def _default_incompatible_qos_callback(event):
        return event

    _default_incompatible_qos_callback.__module__ = "rclpy.qos_event"
    _default_incompatible_qos_callback.__qualname__ = (
        "SubscriptionEventCallbacks.create_event_handlers.<locals>._default_incompatible_qos_callback"
    )

    obs = qos_mod.QosEventObserver([owner], enabled=True)
    assert obs.start()
    try:
        ev_type = qos_mod.QoSSubscriptionEventType.RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS
        g1, g2, g3 = _Group(), _Group(), _Group()
        h_shared_a = _Handler(g1, ev_type, _default_incompatible_qos_callback)
        h_shared_b = _Handler(g2, ev_type, _default_incompatible_qos_callback)
        h_temp = _Handler(g3, ev_type, _default_incompatible_qos_callback)
        g1.add_entity(h_shared_a)
        g2.add_entity(h_shared_b)
        g3.add_entity(h_temp)

        sub_shared_a = SimpleNamespace(topic_name="/cam/shared", event_handlers=[h_shared_a])
        sub_shared_b = SimpleNamespace(topic_name="/cam/shared", event_handlers=[h_shared_b])
        sub_temp = SimpleNamespace(topic_name="/temp/record_only", event_handlers=[h_temp])
        owner.subscriptions = [sub_shared_a, sub_shared_b, sub_temp]
        owner.waitables = [h_shared_a, h_shared_b, h_temp]
        assert obs.refresh() == 3

        assert obs._record_mismatch(h_shared_a) is True
        assert obs._record_mismatch(h_temp) is True
        assert len(obs.status()["mismatches"]) == 2

        # Recording executor reports active mismatch -> active_blockers is blocked.
        base_status = {
            "control_runtime": {"state": "running"},
            "ros": {"state": "running", "command_mux": {"source": "vr", "output_enabled": True}},
            "recording_executor": {"state": "ready", "qos_mismatches": obs.status()["mismatches"]},
            "safety_stop_active": False,
        }
        assert evaluate_active_blockers(base_status)["state"] == "blocked"

        # Detaching temporary recording subscription immediately prunes /temp/record_only mismatch.
        owner.subscriptions = [sub_shared_a, sub_shared_b]
        assert obs.detach_endpoint(owner, sub_temp) == 1
        topics_after_temp = {m["topic"] for m in obs.status()["mismatches"]}
        assert topics_after_temp == {"/cam/shared"}

        # Late in-flight _record_mismatch for an already-detached handler must NOT re-insert a zombie entry.
        stale_meta = {
            "node": "hc_recorder",
            "topic": "/temp/record_only",
            "endpoint_kind": "subscription",
            "event_type": ev_type.name,
        }
        assert obs._record_mismatch(h_temp, meta=stale_meta) is False
        assert {m["topic"] for m in obs.status()["mismatches"]} == {"/cam/shared"}

        # Detaching only ONE of the two /cam/shared subscriptions preserves the mismatch while sub_shared_b lives.
        owner.subscriptions = [sub_shared_b]
        assert obs.detach_endpoint(owner, sub_shared_a) == 1
        assert {m["topic"] for m in obs.status()["mismatches"]} == {"/cam/shared"}

        # Detaching the last /cam/shared subscription prunes the mismatch and unblocks active_blockers.
        owner.subscriptions = []
        assert obs.detach_endpoint(owner, sub_shared_b) == 1
        assert obs.status()["mismatches"] == []
        assert obs.status()["mismatch_total"] == 0
        cleared_status = {
            **base_status,
            "recording_executor": {"state": "monitoring", "qos_mismatches": obs.status()["mismatches"]},
        }
        assert evaluate_active_blockers(cleared_status)["state"] == "ready"
    finally:
        obs.close()


def test_round7_non_isolated_mux_joint_obs_ingestion_and_teardown_executor_order(monkeypatch):
    pytest.importorskip("rclpy")
    from middleware.core.control.command_dispatcher import CommandDispatcher
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.control.ros_bridge_runner import RosBridgeRunner
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs.msg import JointState

    # 1. P2-1: Real non-isolated RosBridge + RosBridgeRunner where _setup_command_mux runs before
    # _setup_telemetry_subscriptions and /observation/joint_states has outputs: ["record"] (no
    # websocket telemetry subscription): mux's observation_callback MUST populate
    # bridge._latest_observed_joint_names for hardware_manifest!
    monkeypatch.setattr(
        CommandDispatcher,
        "expected_action_joints",
        staticmethod(lambda _b: ("Joint1_L", "Joint1_R")),
    )
    domain_id = int(os.environ.get("ROS_DOMAIN_ID", "181"))
    live_bridge = RosBridge(
        {
            "enabled": True,
            "domain_id": domain_id,
            "node_name": "test_r7_non_iso_mux_obs",
            "rosout_diagnostics": False,
            "command_mux": {"enabled": True, "observation_topic": "/observation/joint_states"},
            "subscriptions": [
                {
                    "topic": "/observation/joint_states",
                    "type": "sensor_msgs/msg/JointState",
                    "enabled": True,
                    "outputs": ["record"],
                }
            ],
        },
        lambda *_a, **_kw: None,
    )
    live_runner = RosBridgeRunner(live_bridge)
    try:
        live_runner._init_nodes_and_executors(domain_id)
        live_runner._setup_command_mux()
        live_runner._setup_telemetry_subscriptions(get_message, message_to_ordereddict)
        assert live_runner._joint_obs_ingested is True
        pub = live_runner.node.create_publisher(JointState, "/observation/joint_states", 10)
        msg = JointState()
        msg.name = ["Joint1_L", "Joint2_L", "Joint1_R"]
        msg.position = [0.1, 0.2, 0.3]
        deadline = time.monotonic() + 2.0
        while not getattr(live_bridge, "_latest_observed_joint_names", None) and time.monotonic() < deadline:
            pub.publish(msg)
            live_runner.control_executor.spin_once(timeout_sec=0.05)
        assert live_bridge._latest_observed_joint_names == ["Joint1_L", "Joint2_L", "Joint1_R"]
        assert live_bridge._latest_observed_joints_mono > 0.0
    finally:
        live_runner._teardown()

    # 2. P2-2: _teardown() shuts down and joins ALL 6 executor threads BEFORE calling
    # QosEventObserver.close(), and catches RuntimeError from close() without leaking nodes or dataset_process!
    class _FakeNode:
        def __init__(self, label: str):
            self.label = label
            self.destroyed = False

        def destroy_node(self):
            self.destroyed = True

    events: list[str] = []

    class _RecExec:
        def __init__(self, tag: str):
            self.tag = tag

        def shutdown(self, timeout_sec=None):
            events.append(f"shutdown:{self.tag}")

        def remove_node(self, n):
            events.append(f"remove:{self.tag}:{n.label}")

    class _RecThread:
        def __init__(self, tag: str):
            self.tag = tag

        def join(self, timeout=None):
            events.append(f"join:{self.tag}")

    class _FailingObserver:
        def close(self):
            events.append("qos_close")
            raise RuntimeError("simulated hung observer timeout")

    stub_bridge = SimpleNamespace(
        _control_actor_mode=False,
        _qos_event_observer=_FailingObserver(),
        _permit_sender=object(),
        _control_clock=SimpleNamespace(close=lambda: events.append("clock_close")),
        status=lambda: {"state": "running"},
        _set_status=lambda **kw: events.append(f"status:{kw}"),
    )
    runner = RosBridgeRunner(stub_bridge)
    runner.node = _FakeNode("main")
    runner.command_node = _FakeNode("cmd")
    runner.control_node = _FakeNode("ctrl")
    runner.telemetry_node = _FakeNode("tel")
    runner.hand_node = _FakeNode("hand")
    runner.camera_node = _FakeNode("camera")
    runner.telemetry_executor = _RecExec("telemetry")
    runner.telemetry_executor_thread = _RecThread("telemetry")
    runner.control_executor = _RecExec("control")
    runner.control_executor_thread = _RecThread("control")
    runner.command_executor = _RecExec("command")
    runner.command_executor_thread = _RecThread("command")
    runner.hand_executor = _RecExec("hand")
    runner.hand_executor_thread = _RecThread("hand")
    runner.camera_executor = _RecExec("camera")
    runner.camera_executor_thread = _RecThread("camera")
    runner.executor = _RecExec("main")
    runner.executor_thread = _RecThread("main")
    runner.dataset_process = SimpleNamespace(close=lambda: events.append("dataset_close"))
    runner.robot_api_boundary = SimpleNamespace(close=lambda: events.append("boundary_close"))
    runner.context = SimpleNamespace(try_shutdown=lambda: events.append("ctx_shutdown"))

    runner._teardown()

    qos_idx = events.index("qos_close")
    for tag in ("telemetry", "control", "command", "hand", "camera", "main"):
        assert events.index(f"shutdown:{tag}") < qos_idx
        assert events.index(f"join:{tag}") < qos_idx
    # Even though qos_close raised RuntimeError, dataset_process and all 6 nodes were still cleaned up!
    assert "dataset_close" in events
    assert "boundary_close" in events
    assert "clock_close" in events
    assert "ctx_shutdown" in events
    for n in (
        runner.telemetry_node,
        runner.camera_node,
        runner.command_node,
        runner.hand_node,
        runner.control_node,
        runner.node,
    ):
        assert n.destroyed is True
