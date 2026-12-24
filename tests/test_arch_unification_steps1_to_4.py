"""Comprehensive tests for architectural Steps 1 through 4."""
from __future__ import annotations

import io
import json
import os
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from adapters.core.profile_inheritance import (
    ROBOTS_ROOT,
    check_profile_overlay_sync,
    load_profile_yaml,
)
from middleware.core.active_blockers import evaluate_active_blockers
from middleware.core.diagnostic_logs import DiagnosticLogs
from middleware.core.robot.hardware_manifest import (
    infer_manifest_from_observations,
    parse_hardware_manifest,
)
from middleware.core.robot.profile_capabilities import (
    allows_parallel_bundle_transcode,
    resolve_action_completion_joint_order,
    uses_action_label_provenance,
    uses_normal_recording_priority,
    uses_recorder_action_completion,
    uses_v23_legacy_intervention_topics,
)
from tools.runtime.cpu_topology import load_cpu_topology
from tools.runtime.process_policy import resolve_role_policy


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
    (session / "control").mkdir(parents=True)
    (session / "middleware").mkdir(parents=True)
    buf = io.StringIO()
    svc = DiagnosticLogs(
        project,
        session / "middleware",
        max_entries=100,
        poll_interval=0.02,
        terminal_echo=True,
        terminal_stream=buf,
    ).start()
    try:
        log_file = session / "control/dds_test.log"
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
        log_file.write_text("\n".join(lines) + "\n", encoding="utf-8")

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
        assert "[HC-DIAG ERROR] [control/dds_test] [RTPS_QOS_CHECK Error]" in echo_text
        assert "[HC-DIAG ERROR] [dds/qos] QoS mismatch on /action/joint_states" in echo_text
        assert echo_text.count("QoS mismatch on /action/joint_states") == 1
        assert "middleware startup" not in echo_text
    finally:
        svc.close()


def test_diagnostic_logs_captures_recent_preexisting_hardware_error_but_not_old(tmp_path):
    project = tmp_path / "project"
    session = project / "runtime/teleop_logs/session_20261223_170100"
    (session / "middleware").mkdir(parents=True)
    hardware = tmp_path / "HC_X1/runtime"
    latest = hardware / "session_20261223_165900"
    (latest / "drivers").mkdir(parents=True)

    now = time.time()
    recent_ts = now - 60.0  # 1 minute before startup -> inside 300s grace window
    old_ts = now - 3600.0   # 1 hour before startup -> outside 300s grace window
    upper = latest / "drivers/upper_body.log"
    upper.write_text(
        f"[ERROR] [{old_ts:.6f}] [bridge]: ancient error 1h ago\n"
        f"[ERROR] [{recent_ts:.6f}] [bridge]: recent startup fault 60s ago\n",
        encoding="utf-8",
    )
    os.utime(upper, (recent_ts, recent_ts))

    dormant = latest / "drivers/old_no_ts.log"
    dormant.write_text("[ERROR] untimestamped old fault\n", encoding="utf-8")
    os.utime(dormant, (recent_ts, recent_ts))

    svc = DiagnosticLogs(
        project,
        session / "middleware",
        poll_interval=0.02,
        external_roots=[("hardware", hardware)],
    ).start()
    try:
        res = _wait_for(svc, lambda r: any("recent startup fault 60s ago" in e["message"] for e in r["entries"]))
        messages = [e["message"] for e in res["entries"]]
        assert any("recent startup fault 60s ago" in m for m in messages)
        assert not any("ancient error 1h ago" in m for m in messages)
        assert not any("untimestamped old fault" in m for m in messages)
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
        obs._record_mismatch(late_handler)
        assert len(reported) == 1
        assert reported[0]["topic"] == "/observation/joint_states"
        assert reported[0]["endpoint_kind"] == "subscription"
        assert obs.status()["mismatch_total"] == 1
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


# ── Step 2: Hardware Self-Description Manifest ──────────────────────────────


def test_hardware_manifest_parse_and_mismatch_detection():
    raw = json.dumps(
        {
            "schema": "hc-hardware-manifest/v1",
            "robot_model": "x1l",
            "domain_id": 0,
            "enabled_groups": {"right_arm": True, "left_arm": True, "waist": True},
            "controllable_groups": {"right_arm": True, "left_arm": True, "waist": False},
            "joint_names": ["Joint1_R", "JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"],
            "kinematic_limits": {"Joint1_R": {"lower": -1.5, "upper": 1.5, "max_velocity": 2.0}},
        }
    )
    parsed = parse_hardware_manifest(raw)
    assert parsed is not None
    assert parsed["robot_model"] == "x1l"
    assert parsed["controllable_groups"]["waist"] is False
    assert parsed["kinematic_limits"]["Joint1_R"]["max_velocity"] == 2.0

    # Active profile expects x1 (leg_1, leg_2, zhi) while live manifest is x1l.
    synth = infer_manifest_from_observations(
        active_profile_id="x1",
        expected_arm_joints=["Joint1_R"],
        expected_waist_joints=["leg_1", "leg_2", "zhi"],
        observed_joint_names=["Joint1_R", "JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"],
        explicit_manifest=parsed,
    )
    assert synth["profile_mismatch"] is not None
    assert synth["profile_mismatch"]["observed_model"] == "x1l"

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


# ── Step 3: Shared Base Config, Overlays & Capability Flags ─────────────────


def test_x1_and_x1l_overlays_in_sync_and_thin_profile_inheritance(tmp_path):
    assert check_profile_overlay_sync(ROBOTS_ROOT / "x1") == []
    assert check_profile_overlay_sync(ROBOTS_ROOT / "x1l") == []

    # Simulate a brand-new thin robot profile (e.g. x1s) living outside adapters/robots.
    thin_dir = tmp_path / "x1s"
    thin_dir.mkdir()
    thin_teleop = thin_dir / "arm_teleop.yaml"
    thin_teleop.write_text(
        yaml.safe_dump(
            {
                "extends": "_base_hc_humanoid/base_arm_teleop.yaml",
                "robot": {"urdf_path": "urdf/x1s.urdf"},
                "capabilities": {
                    "action_label_provenance": False,
                    "recorder_action_completion": True,
                    "normal_recording_priority": True,
                    "parallel_bundle_transcode": True,
                    "v23_legacy_intervention_topics": True,
                    "action_completion_joint_order": ["Joint1_R", "Joint1_L", "Waist_1"],
                },
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    loaded = load_profile_yaml(thin_teleop)
    assert "extends" not in loaded
    assert loaded["robot"]["urdf_path"] == "urdf/x1s.urdf"
    assert "arms" in loaded and "right" in loaded["arms"]

    # Capability flags drive behavior without hardcoding 'x1' or 'x1l'.
    cfg = {"active_profile_dir": str(thin_dir), "isolated_control_process": True}
    assert uses_action_label_provenance(cfg) is False
    assert uses_recorder_action_completion(
        {"profile_id": "x1s", "capabilities_json": json.dumps(loaded["capabilities"])}
    ) is True
    assert resolve_action_completion_joint_order(
        {"profile_id": "x1s", "capabilities_json": json.dumps(loaded["capabilities"])}
    ) == ("Joint1_R", "Joint1_L", "Waist_1")
    assert uses_normal_recording_priority(cfg) is True
    assert allows_parallel_bundle_transcode({"local_robot": {"profile_id": "x1"}}) is True
    assert allows_parallel_bundle_transcode({"local_robot": {"profile_id": "x1l"}}) is True
    assert uses_v23_legacy_intervention_topics(loaded, "x1s") is True


# ── Step 4: Unified Declarative Process Scheduling Policy ───────────────────


def test_process_policy_12_core_partitioning_and_small_host_degradation(monkeypatch):
    monkeypatch.delenv("HC_RECORDING_CPUS", raising=False)
    monkeypatch.delenv("HC_DATASET_CPUS", raising=False)
    monkeypatch.delenv("HC_TRANSCODE_CPUS", raising=False)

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
