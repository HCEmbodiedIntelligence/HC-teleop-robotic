"""Batch 1 regression tests for D-1, D-2, D-4, P0-2, P0-4, and N-1."""
from __future__ import annotations

from collections import Counter
import builtins
import copy
import logging
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock, mock_open

import numpy as np
import pytest
import yaml

from middleware.core.control.command_dispatcher import CommandDispatcher
from middleware.core.control.control_ownership import ControlToken
from middleware.core.control.control_process import CoreProcessClient
from middleware.core.control.ownership_ros_wire import setup_ownership_ros

ROOT = Path(__file__).resolve().parents[1]


class _FakeJointMsg:
    def __init__(self, name=(), position=(), *, sec=0, nanosec=0, frame_id=""):
        self.header = SimpleNamespace(
            stamp=SimpleNamespace(sec=sec, nanosec=nanosec),
            frame_id=frame_id,
        )
        self.name = list(name)
        self.position = list(position)
        self.velocity = []
        self.effort = []


def _make_joint_msg(
    name: list[str],
    position: list[float],
    *,
    sec: int = 100,
    nanosec: int = 0,
    frame_id: str = "",
):
    return _FakeJointMsg(name, position, sec=sec, nanosec=nanosec, frame_id=frame_id)


# ---------------------------------------------------------------------------
# [P0-2] ownership_ros_wire.owned_target: shallow copy + precomputed allowed
# ---------------------------------------------------------------------------


def test_p0_2_owned_target_avoids_deepcopy_and_caches_allowed(monkeypatch):
    import middleware.core.control.ownership_ros_wire as wire_mod

    # Provide minimal rclpy.qos and ROS msg stubs if ROS is absent.
    import sys
    import types

    injected = []
    for mod_name, attrs in [
        (
            "rclpy.qos",
            {
                "DurabilityPolicy": SimpleNamespace(TRANSIENT_LOCAL=1, VOLATILE=2),
                "QoSProfile": lambda **kw: SimpleNamespace(**kw),
                "ReliabilityPolicy": SimpleNamespace(RELIABLE=1),
            },
        ),
        ("sensor_msgs.msg", {"JointState": lambda **kw: _make_joint_msg([], [])}),
        (
            "std_msgs.msg",
            {
                "Header": lambda **kw: SimpleNamespace(**kw),
                "String": lambda **kw: SimpleNamespace(**kw),
            },
        ),
    ]:
        if mod_name not in sys.modules:
            parent_name = mod_name.split(".")[0]
            if parent_name not in sys.modules:
                sys.modules[parent_name] = types.ModuleType(parent_name)
                injected.append(parent_name)
            m = types.ModuleType(mod_name)
            for k, v in attrs.items():
                setattr(m, k, v)
            sys.modules[mod_name] = m
            injected.append(mod_name)

    try:
        token = ControlToken("ctrl", "sess", 1, "vr", "seg-1")
        forwarded = []
        subscriptions = []

        class FakeBridge:
            _control_actor_mode = False
            _legacy_enabled = False
            _command_source = "vr"
            _command_output_enabled = True
            _hardware_ready = True
            _replay_active = False
            _output_epoch = 1
            _lock = threading.RLock()
            _ownership_callback_group = None
            _command_callback_group = None
            _telemetry_callback_group = None
            _mux_rejection_reasons = {}
            _boundary = None
            config = {}
            _public_api = SimpleNamespace(
                groups={
                    "left_arm": ["l1"],
                    "right_arm": ["r1"],
                    "waist": ["w1"],
                },
                joints={
                    "l1": {"public_name": "pub_l1"},
                    "r1": {"public_name": "pub_r1"},
                    "w1": {"public_name": "pub_w1"},
                },
            )
            ownership = SimpleNamespace(
                peers={},
                state="MANUAL",
                epoch=1,
                active=True,
                events=[],
                event_seq=0,
                ros_clock=lambda: 1,
                required_peers=frozenset(),
            )

            @staticmethod
            def _action_sink(_ev):
                pass

            @staticmethod
            def _timed_callback(_name, fn):
                return fn

            @staticmethod
            def forward_live_command(source, target, publish, tok):
                forwarded.append((source, target, publish, tok))

        class FakeNode:
            def create_publisher(self, *_a, **_kw):
                return SimpleNamespace(publish=lambda _m: None)

            def create_subscription(self, _t, topic, cb, *_a, **_kw):
                subscriptions.append((topic, cb))
                return topic

            def create_timer(self, *_a, **_kw):
                return None

        node = FakeNode()
        output_pub = SimpleNamespace(publish=lambda _m: None)
        setup_ownership_ros(FakeBridge(), node, {}, Mock(), output_pub, [])
        owned_cb = dict(subscriptions)["/internal/control/joint_targets"]

        monkeypatch.setattr(
            copy,
            "deepcopy",
            lambda *_a, **_kw: (_ for _ in ()).throw(AssertionError("deepcopy must not run")),
        )

        # Allowed joint passes without deepcopy and isolates mutations to original msg.
        msg = _make_joint_msg(["pub_l1", "pub_r1"], [0.1, 0.2], frame_id=f"{token.key()}#base")
        owned_cb(msg)
        msg.position[0] = 99.0
        msg.header.frame_id = "mutated"
        assert len(forwarded) == 1
        assert forwarded[0][1].position == [0.1, 0.2]
        assert forwarded[0][1].header.frame_id == "base"

        # Disallowed joint (waist is not _arm/_gripper) is rejected.
        bad = _make_joint_msg(["pub_w1"], [0.3], frame_id=f"{token.key()}#base")
        owned_cb(bad)
        assert len(forwarded) == 1
        assert not hasattr(wire_mod, "copy")
    finally:
        for name in reversed(injected):
            sys.modules.pop(name, None)


# ---------------------------------------------------------------------------
# [P0-4] CoreProcessClient.snapshot: immutable _cache replacement, no deepcopy
# ---------------------------------------------------------------------------


def test_p0_4_snapshot_avoids_deepcopy_and_isolates_cache(monkeypatch):
    client = CoreProcessClient({})
    client._cache_snapshot(
        {
            "state": "running",
            "snapshot_monotonic_ns": 100,
            "ownership": {"state": "AUTO", "peers": {"motion": "m1"}},
            "command_mux": {"output_enabled": True},
        }
    )

    monkeypatch.setattr(
        copy,
        "deepcopy",
        lambda *_a, **_kw: (_ for _ in ()).throw(AssertionError("snapshot must not deepcopy")),
    )

    snap1 = client.snapshot()
    assert snap1["isolated_control_process"] is True
    assert snap1["ownership"]["peers"]["motion"] == "m1"

    # Mutating caller's returned dict must NOT pollute internal _cache.
    snap1["ownership"]["state"] = "CORRUPTED"
    snap1["ownership"]["peers"]["motion"] = "evil"
    snap1["command_mux"]["output_enabled"] = False

    snap2 = client.snapshot()
    assert snap2["ownership"]["state"] == "AUTO"
    assert snap2["ownership"]["peers"]["motion"] == "m1"
    assert snap2["command_mux"]["output_enabled"] is True

    # revoke_intent replaces _cache instead of mutating previous dict in place.
    prev_cache = client._cache
    prev_mux = prev_cache["command_mux"]
    client._shared_value = lambda *a, **kw: 1
    client.revoke_intent()
    assert client._cache is not prev_cache
    assert prev_mux["output_enabled"] is True
    assert client.snapshot()["command_mux"]["output_enabled"] is False


# ---------------------------------------------------------------------------
# [D-1] control_worker CPU affinity fallback & priority elevation
# ---------------------------------------------------------------------------


def test_d1_cpu_pinning_multicore_fallback_and_nice(monkeypatch):
    from middleware.core.control import control_worker

    if hasattr(builtins, "open") and hasattr(control_worker.os, "sched_getaffinity"):
        monkeypatch.setenv("HC_CONTROL_CPU", "auto")
        set_calls = []
        monkeypatch.setattr(
            control_worker.os,
            "sched_setaffinity",
            lambda pid, mask: set_calls.append((pid, set(mask))),
        )
        monkeypatch.setattr(
            control_worker.os,
            "sched_getaffinity",
            lambda _pid: set(range(8)),
        )
        real_open = builtins.open

        def fake_open(path, *a, **kw):
            if path == "/sys/devices/system/cpu/online":
                return mock_open(read_data="0-7")()
            if path == "/sys/devices/system/cpu/isolated":
                return mock_open(read_data="")()
            return real_open(path, *a, **kw)

        monkeypatch.setattr(builtins, "open", fake_open)
        orig, non_iso, target_cpu = control_worker._pin_control_actor_cpu()
        assert orig == set(range(8))
        assert target_cpu == 7
        assert non_iso == set(range(7))
        assert set_calls == [(0, set(range(7)))]

    # _elevate_control_priority handles unprivileged PermissionError cleanly.
    monkeypatch.setenv("HC_CONTROL_NICE", "-10")
    monkeypatch.setattr(control_worker.os, "getpriority", lambda *_a: 0, raising=False)
    monkeypatch.setattr(
        control_worker.os,
        "setpriority",
        lambda *_a: (_ for _ in ()).throw(PermissionError("not root")),
        raising=False,
    )
    assert control_worker._elevate_control_priority() is None

    applied = []
    monkeypatch.setattr(
        control_worker.os,
        "setpriority",
        lambda which, who, prio: applied.append((which, who, prio)),
        raising=False,
    )
    assert control_worker._elevate_control_priority() == 0
    assert applied and applied[0][2] == -10


# ---------------------------------------------------------------------------
# [D-1] & [D-2] CommandDispatcher gap diagnostics & fixed full-joint schema
# ---------------------------------------------------------------------------


def _make_dispatcher_bridge(expected_joints: list[str] | None = None):
    mux_cfg = {}
    if expected_joints is not None:
        mux_cfg["expected_joints"] = expected_joints
    return SimpleNamespace(
        config={"command_mux": mux_cfg},
        _control_actor_mode=False,
        _legacy_enabled=False,
        _public_api=None,
        _boundary=None,
        _grip_targets=None,
        _motion_grips=None,
        _command_timing_sequence=0,
        _lock=threading.RLock(),
        _callback_timing_lock=threading.Lock(),
        _stop=threading.Event(),
        _command_source="vr",
        _command_output_enabled=True,
        _replay_active=False,
        _source_cutoff=0.0,
        _source_stamps={},
        _output_epoch=1,
        _mux_output_topic="/action/joint_states",
        _ready_timeout=0.5,
        _mux_received={"vr": 0},
        _mux_last_received={"vr": 0.0},
        _mux_received_times={"vr": []},
        _mux_forwarded=0,
        _mux_forwarded_times=[],
        _mux_channel_received={"arms": 0, "other": 0},
        _mux_channel_received_times={"arms": [], "other": []},
        _mux_channel_forwarded={"arms": 0, "other": 0},
        _mux_channel_forwarded_times={"arms": [], "other": []},
        _mux_rejected=0,
        _mux_rejection_reasons=Counter(),
        _command_channel_boundary=None,
        _command_channel_cache={},
        _takeover_hold=None,
        _return_hold=None,
        _actor_counts=Counter(),
        _ros_now=lambda: 100.0,
        _ready_locked=lambda _now: True,
        _actor_output_blocked=lambda: False,
        _actor_checkpoint=lambda **_kw: None,
        _command_instant=lambda _t: 0,
        _command_interval=lambda *_a: None,
        _command_checkpoint=lambda *_a: None,
        _report_commanded=lambda *_a: None,
        _complete_publication_capture=lambda *_a: None,
        ownership=SimpleNamespace(active=False),
        _command_channel=lambda names: "arms",
        _live_command_route=lambda source, names, pub: ("arms", source),
        _count_live_input_locked=lambda source, ch, now: None,
        _live_target_allowed_locked=lambda source, ch, tok, st: True,
    )


@pytest.mark.parametrize("x1l", [True, False], ids=["x1l", "custom"])
def test_d2_command_dispatcher_fixed_schema_and_epoch_reset(x1l):
    x1l_mw = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text())
    expected = x1l_mw["ros"]["command_mux"]["expected_joints"]
    assert len(expected) == 18
    if not x1l:
        expected = ["custom_" + name for name in expected]

    bridge = _make_dispatcher_bridge(expected)
    sent = []

    # Partial 14-arm input before baseline is initialized must be rejected (no fragment).
    arm_names = expected[:14]
    waist_names = expected[14:]
    partial_arm = _make_joint_msg(arm_names, [0.1] * 14, sec=100, nanosec=1_000_000)
    assert not CommandDispatcher.forward_live_command_body(bridge, "vr", partial_arm, sent.append)
    assert bridge._mux_rejection_reasons["vr:incomplete_joint_schema"] == 1
    assert sent == []

    # Fresh feedback gates partial input. On X1L, uncommanded axes latch measured feedback ONCE (0 NaN).
    obs_msg = _make_joint_msg(expected, [0.5 + i * 0.01 for i in range(18)])
    assert CommandDispatcher.observe_joint_state(bridge, obs_msg)
    assert CommandDispatcher.forward_live_command_body(bridge, "vr", partial_arm, sent.append)
    assert len(sent) == 1
    assert sent[-1].name == expected
    assert sent[-1].position[:14] == pytest.approx([0.1] * 14)
    assert sent[-1].position[14:] == pytest.approx([0.5 + i * 0.01 for i in range(14, 18)])
    assert all(math.isfinite(q) for q in sent[-1].position)

    # Subsequent obs sag must not creep the latched waist hold when still arm-only;
    # and independent waist commands must not renew the prior X1L arm target (0.1), instead latching obs.
    obs_sag = _make_joint_msg(expected, [0.5 + i * 0.01 - 0.02 for i in range(18)])
    assert CommandDispatcher.observe_joint_state(bridge, obs_sag)
    partial_arm_next = _make_joint_msg(arm_names, [0.12] * 14, sec=100, nanosec=1_500_000)
    assert CommandDispatcher.forward_live_command_body(bridge, "vr", partial_arm_next, sent.append)
    assert sent[-1].position[14:] == pytest.approx([0.5 + i * 0.01 for i in range(14, 18)])

    partial_waist = _make_joint_msg(waist_names, [0.9, 0.8, 0.7, 0.6], sec=100, nanosec=2_000_000)
    assert CommandDispatcher.forward_live_command_body(bridge, "vr", partial_waist, sent.append)
    assert len(sent) == 3
    assert sent[-1].name == expected
    # All profiles (x1l and arbitrary custom schemas) use release-latched measured hold.
    assert sent[-1].position[:14] == pytest.approx([0.5 + i * 0.01 - 0.02 for i in range(14)])
    assert sent[-1].position[14:] == pytest.approx([0.9, 0.8, 0.7, 0.6])

    # Unknown joint is rejected.
    unknown = _make_joint_msg(["bogus_joint"], [0.0], sec=100, nanosec=3_000_000)
    assert not CommandDispatcher.forward_live_command_body(bridge, "vr", unknown, sent.append)
    assert bridge._mux_rejection_reasons["vr:unexpected_joint_schema"] == 1

    # Revoking/incrementing _output_epoch clears prior last_targets; stale obs also blocked.
    bridge._output_epoch = 2
    bridge._mux_observation_joints = (dict(zip(expected, [0.0] * 18)), time.monotonic() - 2.0)
    partial_arm2 = _make_joint_msg(arm_names, [0.2] * 14, sec=100, nanosec=4_000_000)
    assert not CommandDispatcher.forward_live_command_body(bridge, "vr", partial_arm2, sent.append)
    assert bridge._mux_rejection_reasons["vr:incomplete_joint_schema"] == 2


@pytest.mark.parametrize("source", ["vr", "motion", "exoskeleton"])
def test_x1l_release_cannot_renew_waist_in_actor_or_direct_dispatch(source, monkeypatch):
    from middleware.core.control.ros_bridge import RosBridge

    mux = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text())["ros"]["command_mux"]
    names = mux["expected_joints"]
    initial = [-0.45, 0.90, -0.45, 0.20]
    measured = [-0.41, 0.82, -0.41, 0.0]
    now = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    for actor in (False, True):
        bridge = RosBridge(
            {"command_mux": {**mux, "source": source}, "enabled": False, "_control_actor_mode": actor},
            lambda *_: None,
        )
        bridge._actor_thread_ident = threading.get_ident()
        bridge._ros_now = lambda: now[0]
        sent = []
        for i in range(501):
            now[0] = 100.0 + i / 100.0
            bridge.receive_hardware_ready(True)
            # Simulate slight waist sag after release (tick 10..499): hold must stay locked at `measured`.
            obs_waist = measured if i <= 5 else [v - 0.01 for v in measured]
            assert CommandDispatcher.observe_joint_state(
                bridge, _make_joint_msg(names, [0.0] * 14 + obs_waist)
            )
            waist = initial if i == 0 else [-0.02] * 4 if i == 500 else []
            pos = [i / 1000.0] * 14 + waist
            msg = _make_joint_msg(
                names[:len(pos)], pos, sec=100 + i // 100, nanosec=(i % 100) * 10_000_000
            )
            assert bridge.forward_live_command(source, msg, sent.append)
            CommandDispatcher.drain_actor_targets(bridge)
            assert len(sent) == i + 1
            assert sent[-1].name == names
            assert sent[-1].position[:14] == pos[:14]
            assert all(math.isfinite(q) for q in sent[-1].position)
            if waist:
                assert sent[-1].position[14:] == waist
            else:
                assert sent[-1].position[14:] == pytest.approx(measured)
                assert len(msg.name) == len(msg.position) == 14
        assert not bridge._mux_schema_last_targets


@pytest.mark.parametrize("profile", ["x1l", "x1", "HC_REALMAN"])
def test_x1l_rejects_invalid_source_values_and_x1_stays_sparse(profile):
    mux = yaml.safe_load((ROOT / f"adapters/robots/{profile}/middleware.yaml").read_text())["ros"]["command_mux"]
    bridge = _make_dispatcher_bridge(mux.get("expected_joints"))
    bridge.config["active_profile_dir"] = str(ROOT / f"adapters/robots/{profile}")
    expected = CommandDispatcher.expected_action_joints(bridge)
    assert expected
    sent = []
    for bad in (math.nan, math.inf, -math.inf):
        msg = _make_joint_msg([expected[0]], [bad])
        assert not CommandDispatcher.forward_live_command_body(bridge, "vr", msg, sent.append)
    assert not sent

    # Without observation feedback, partial input must be rejected for all profiles.
    partial = _make_joint_msg([expected[0]], [0.12], sec=100, nanosec=1_000_000)
    assert not CommandDispatcher.forward_live_command_body(bridge, "vr", partial, sent.append)
    assert bridge._mux_rejection_reasons["vr:incomplete_joint_schema"] == 1

    # With fresh observation feedback, partial input normalizes to full finite schema (0 NaN).
    obs_vals = [0.05 * (i + 1) for i in range(len(expected))]
    assert CommandDispatcher.observe_joint_state(bridge, _make_joint_msg(list(expected), obs_vals))
    assert CommandDispatcher.forward_live_command_body(bridge, "vr", partial, sent.append)
    assert len(sent) == 1
    assert sent[-1].name == list(expected)
    assert sent[-1].position == pytest.approx([0.12, *obs_vals[1:]])
    assert all(math.isfinite(q) for q in sent[-1].position)


@pytest.mark.parametrize("actor", [False, True])
def test_x1l_old_independent_waist_cannot_overtake_arm_release(actor):
    from middleware.core.control.ros_bridge import RosBridge

    mux = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text())["ros"]["command_mux"]
    bridge = RosBridge(
        {"command_mux": {**mux, "source": "vr"}, "enabled": False, "_control_actor_mode": actor},
        lambda *_: None,
    )
    bridge._actor_thread_ident = threading.get_ident()
    bridge._ros_now = lambda: 100.0
    bridge.receive_hardware_ready(True)
    names = mux["expected_joints"]
    assert CommandDispatcher.observe_joint_state(bridge, _make_joint_msg(names, [0.0] * 18))
    sent = []
    old_waist = _make_joint_msg(names[14:], [0.15] * 4, nanosec=1_000_000)
    released = _make_joint_msg(names[:14], [0.1] * 14, nanosec=2_000_000)
    if actor:
        # The actor dequeues arms before the independent auxiliary slot.
        assert bridge.forward_live_command("vr", old_waist, sent.append)
    assert bridge.forward_live_command("vr", released, sent.append)
    if not actor:
        assert not bridge.forward_live_command("vr", old_waist, sent.append)
    CommandDispatcher.drain_actor_targets(bridge)
    assert len(sent) == 1
    assert sent[-1].position[14:] == pytest.approx([0.0] * 4)
    fresh_waist = _make_joint_msg(names[14:], [0.12] * 4, nanosec=4_000_000)
    assert bridge.forward_live_command("vr", fresh_waist, sent.append)
    CommandDispatcher.drain_actor_targets(bridge)
    assert len(sent) == 2
    assert sent[-1].position[14:] == [0.12] * 4
    stale_full = _make_joint_msg(names, [0.16] * 18, nanosec=3_000_000)
    bridge.forward_live_command("vr", stale_full, sent.append)
    CommandDispatcher.drain_actor_targets(bridge)
    assert len(sent) == 2


@pytest.mark.parametrize("profile", ["x1l", "x1"])
def test_x1l_waist_regrip_uses_current_feedback_for_the_first_step(profile):
    from adapters.core.body_base_controller import engage_body, update_body

    cfg = yaml.safe_load((ROOT / f"adapters/robots/{profile}/arm_teleop.yaml").read_text())
    waist = cfg["body"]["waist_joint_names"]
    pose = (np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))
    measured = np.asarray([float(cfg["robot"]["initial_joints"][n]) for n in waist], dtype=float)
    stale = measured - 0.15
    yaw_joint = cfg["body"].get("waist_yaw_joint")
    yaw_offset = waist.index(yaw_joint) if yaw_joint in waist else None
    step = cfg["body"]["max_joint_velocity"] / cfg["control"]["rate_hz"]
    target_sol = measured + step * 5.0
    if yaw_offset is not None:
        target_sol[yaw_offset] = measured[yaw_offset]
    lower = np.asarray(cfg["body"].get("joint_lower") or [-3.14] * len(waist), dtype=float)
    upper = np.asarray(cfg["body"].get("joint_upper") or [3.14] * len(waist), dtype=float)
    node = SimpleNamespace(
        control=cfg["control"], body_config=cfg["body"],
        controlled_names=list(cfg["robot"]["initial_joints"]),
        joint_state=dict(zip(waist, measured)), last_command=dict(zip(waist, stale)),
        body=SimpleNamespace(
            joint_names=waist, head_pose=pose, target_base=pose, target_link_index=1,
            torso_index=1, yaw_offset=yaw_offset, joint_indices=list(range(len(waist))),
            lower=lower, upper=upper,
        ),
        _root_pose=lambda: pose, _link_pose=lambda *_: pose,
        _relative_pose=lambda *_: pose, _world_pose=lambda *_: pose,
        _update_body_target=lambda: None, _set_group=lambda *_: None,
        _solve_waist=lambda *_: target_sol.copy(), get_logger=Mock,
    )
    engage_body(node)
    command = {}
    update_body(node, command)
    expected_step = np.clip(measured + step, lower, upper)
    if yaw_offset is not None:
        expected_step[yaw_offset] = measured[yaw_offset]
    assert [command[n] for n in waist] == pytest.approx(expected_step)


def test_d1_command_dispatcher_gap_diagnostics_and_epoch_reset(monkeypatch, caplog):
    bridge = _make_dispatcher_bridge(None)
    sent = []
    clock = [10.0]
    monkeypatch.setattr("middleware.core.control.command_dispatcher.time.monotonic", lambda: clock[0])

    caplog.set_level(logging.WARNING)
    msg1 = _make_joint_msg(["Joint1_R"], [0.1], sec=100, nanosec=1_000_000)
    assert CommandDispatcher.forward_live_command_body(bridge, "vr", msg1, sent.append)

    clock[0] = 10.085  # 85 ms gap > 50 ms
    msg2 = _make_joint_msg(["Joint1_R"], [0.2], sec=100, nanosec=2_000_000)
    assert CommandDispatcher.forward_live_command_body(bridge, "vr", msg2, sent.append)
    assert bridge._action_gap_over_50ms_total == 1
    assert bridge._action_gap_max_ms == pytest.approx(85.0)
    assert any("[action-gap]" in rec.message for rec in caplog.records)

    # Intentional pause across epoch change must NOT false-alarm.
    bridge._output_epoch = 2
    clock[0] = 12.0
    msg3 = _make_joint_msg(["Joint1_R"], [0.3], sec=100, nanosec=3_000_000)
    assert CommandDispatcher.forward_live_command_body(bridge, "vr", msg3, sent.append)
    assert bridge._action_gap_over_50ms_total == 1


# ---------------------------------------------------------------------------
# [D-4] x1l/middleware.yaml frequency quotas
# ---------------------------------------------------------------------------


def test_d4_x1l_middleware_yaml_quotas_and_expected_joints():
    cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text())
    arm_cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/arm_teleop.yaml").read_text())
    assert arm_cfg["grippers"]["publish_max_hz"] == 0.0
    by_topic = {item["topic"]: item for item in cfg["ros"]["subscriptions"]}
    for topic in (
        "/action/right_hand/joint_states",
        "/action/left_hand/joint_states",
        "/observation/cameras/head/camera_info",
        "/observation/cameras/head/extrinsics",
        "/observation/cameras/left_wrist/camera_info",
        "/observation/cameras/left_wrist/extrinsics",
        "/observation/cameras/right_wrist/camera_info",
        "/observation/cameras/right_wrist/extrinsics",
    ):
        assert "target_hz" not in by_topic[topic]
        assert by_topic[topic]["max_hz"] == 0.0

    expected_18 = [
        *(f"Joint{i}_R" for i in range(1, 8)),
        *(f"Joint{i}_L" for i in range(1, 8)),
        "JGJ_Joint",
        "QGJ_Joint",
        "YGJ_Joint",
        "QG_Joint",
    ]
    assert cfg["ros"]["command_mux"]["expected_joints"] == expected_18


# ---------------------------------------------------------------------------
# [D-1] [D-2] [D-4] [N-1] teleop_tick_pipeline & arm_teleop_node integration
# ---------------------------------------------------------------------------


def test_d4_update_grippers_rate_limits_to_30hz_and_passes_binary_edge():
    pytest.importorskip("sensor_msgs.msg")
    from builtin_interfaces.msg import Time
    from adapters.core.teleop_tick_pipeline import update_grippers

    right_pub = Mock()
    arm = SimpleNamespace(
        joy=SimpleNamespace(axes=[0.1, 0.0], header=SimpleNamespace(frame_id="")),
        joy_stamp=1.0,
        trigger_present=True,
        grip_target=None,
    )
    node = SimpleNamespace(
        config={
            "grippers": {
                "trigger_axis": 0,
                "binary_trigger_threshold": 0.5,
                "include_sim_joints": False,
                "right": {
                    "finger_joint_names": ["f1", "f2"],
                    "finger_open": [0.0, 0.0],
                    "finger_closed": [1.0, 1.0],
                    "binary_state_joint": "gripper_bin",
                },
            }
        },
        control={"pose_timeout": 0.5, "rate_hz": 100.0},
        backend="v23",
        grip_controllers={"right": "right"},
        arms={"right": arm},
        motion_grips={},
        finger_pubs={"right": right_pub},
        _input_fresh=lambda _a, _now: True,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1, nanosec=0))
        ),
    )

    # Run 100 ticks at 100 Hz (1.0s) with trigger smoothly varying below threshold: <= 30 Hz.
    for i in range(100):
        now = 1.0 + i * 0.01
        arm.joy_stamp = now
        arm.joy.axes[0] = 0.1 + 0.002 * i
        update_grippers(node, {}, now)
    assert 20 <= right_pub.publish.call_count <= 30

    # Immediate binary transition (0 -> 1) bypasses rate limit immediately even 10 ms later.
    before = right_pub.publish.call_count
    arm.joy_stamp = 2.0
    arm.joy.axes[0] = 0.9
    update_grippers(node, {}, 2.0)
    assert right_pub.publish.call_count == before + 1
    assert right_pub.publish.call_args.args[0].position[-1] == 1.0


def test_x1l_update_grippers_publishes_full_rate_when_publish_max_hz_is_zero():
    pytest.importorskip("sensor_msgs.msg")
    from builtin_interfaces.msg import Time
    from adapters.core.teleop_tick_pipeline import update_grippers

    right_pub = Mock()
    arm = SimpleNamespace(
        joy=SimpleNamespace(axes=[0.1, 0.0], header=SimpleNamespace(frame_id="")),
        joy_stamp=1.0,
        trigger_present=True,
        grip_target=None,
    )
    node = SimpleNamespace(
        config={
            "grippers": {
                "publish_max_hz": 0.0,
                "trigger_axis": 0,
                "binary_trigger_threshold": 0.5,
                "include_sim_joints": False,
                "right": {
                    "finger_joint_names": ["f1", "f2"],
                    "finger_open": [0.0, 0.0],
                    "finger_closed": [1.0, 1.0],
                    "binary_state_joint": "gripper_bin",
                },
            }
        },
        control={"pose_timeout": 0.5, "rate_hz": 100.0},
        backend="v23",
        grip_controllers={"right": "right"},
        arms={"right": arm},
        motion_grips={},
        finger_pubs={"right": right_pub},
        _input_fresh=lambda _a, _now: True,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1, nanosec=0))
        ),
    )

    for i in range(100):
        now = 1.0 + i * 0.01
        arm.joy_stamp = now
        arm.joy.axes[0] = 0.1 + 0.002 * i
        update_grippers(node, {}, now)
    assert right_pub.publish.call_count == 100


def test_d1_d2_teleop_pipeline_overtake_no_starve_and_full_schema():
    pytest.importorskip("sensor_msgs.msg")
    from sensor_msgs.msg import JointState
    from adapters.core.teleop_tick_pipeline import forward_generic_command

    x1l_cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/arm_teleop.yaml").read_text())
    expected_18 = [
        *x1l_cfg["arms"]["right"]["joint_names"],
        *x1l_cfg["arms"]["left"]["joint_names"],
        *x1l_cfg["body"]["waist_joint_names"],
    ]
    clock_ns = [1_000_000_000]
    mono = [10.0]
    published = []
    warnings = []
    state_lock_free_during_publish = []
    state_lock = threading.RLock()
    publish_lock = threading.Lock()

    def _check_publish(msg):
        published.append(msg)
        res = []
        t = threading.Thread(
            target=lambda: res.append(state_lock.acquire(blocking=False))
            or (res[-1] and state_lock.release())
        )
        t.start()
        t.join(timeout=1.0)
        state_lock_free_during_publish.append(bool(res and res[0]))

    node = SimpleNamespace(
        control={**x1l_cfg["control"], "command_topic": "/action/joint_states"},
        controlled_names=list(expected_18),
        intervention=None,
        control_source="vr",
        source_feedback_pending=False,
        backend="v23",
        enabled=True,
        hardware_ready=True,
        homing=False,
        stop_reason="",
        generic_command_stamp=0.0,
        generic_command_count=0,
        generic_aux_command={},
        last_command={},
        joint_state={},
        initial_joints=dict(x1l_cfg["robot"]["initial_joints"]),
        solver_rearm=SimpleNamespace(blocked=False),
        arms={
            "right": SimpleNamespace(active=True, joint_names=x1l_cfg["arms"]["right"]["joint_names"]),
            "left": SimpleNamespace(active=True, joint_names=x1l_cfg["arms"]["left"]["joint_names"]),
        },
        body=SimpleNamespace(active=False, joint_names=x1l_cfg["body"]["waist_joint_names"]),
        idle_holds=SimpleNamespace(clear_latched=lambda *_a: None),
        _manual_arm_sides=lambda _now: {"right", "left"},
        _ordinary_vr_arm_output_allowed=lambda: True,
        _hold_sample_fresh=lambda _ns: True,
        _last_arm_output_stamp_ns=995_000_000,
        _manual_solver_stamp_ns=0,
        _manual_solver_seen=-math.inf,
        _solver_overtake_pending=False,
        _command_state_lock=state_lock,
        _command_publish_lock=publish_lock,
        _monotonic=lambda: mono[0],
        _ensure_vr_feedback=lambda: True,
        _collision_command_allowed=lambda _m, _n: True,
        command_pub=SimpleNamespace(publish=_check_publish),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=clock_ns[0])),
        get_logger=lambda: SimpleNamespace(warning=warnings.append, info=lambda *_a: None),
    )

    arm14 = JointState(name=expected_18[:14], position=[0.2] * 14)
    arm14.header.stamp.sec = 1

    # Before joint_state/last_command baseline is ready, 14-axis fragment must be rejected.
    assert forward_generic_command(node, arm14) == "incomplete_joint_schema"
    assert published == []

    # Direct action output uses Release-Latched Measured Hold (never stale last_command).
    node.joint_state = {n: 0.33 for n in expected_18}
    node.last_command = {n: 0.42 for n in expected_18[14:]}
    assert forward_generic_command(node, arm14) is None
    assert len(published) == 1
    assert published[-1].name == expected_18
    assert published[-1].position[:14] == pytest.approx([0.2] * 14)
    assert published[-1].position[14:] == pytest.approx([0.33] * 4)
    assert all(node.last_command[n] == 0.42 for n in expected_18[14:])

    # Simulate hold stamp ahead of recovering solver stamps; overtake bumps _manual_solver_seen ONCE only.
    node._last_arm_output_stamp_ns = 1_500_000_000
    clock_ns[0] = 1_500_000_000
    mono[0] = 20.0
    older1 = JointState(name=expected_18[:14], position=[0.21] * 14)
    older1.header.stamp.sec = 1
    older1.header.stamp.nanosec = 480_000_000
    assert forward_generic_command(node, older1) == "measured_arm_hold"
    assert node._manual_solver_seen == 20.0

    mono[0] = 20.05
    clock_ns[0] = 1_510_000_000
    older2 = JointState(name=expected_18[:14], position=[0.22] * 14)
    older2.header.stamp.sec = 1
    older2.header.stamp.nanosec = 490_000_000
    assert forward_generic_command(node, older2) == "measured_arm_hold"
    # Second older packet must NOT keep pushing _manual_solver_seen forward.
    assert node._manual_solver_seen == 20.0

    # Once a newer solver sample overtakes, flag clears and gap >50 ms warning triggers.
    node._action_last_published_monotonic_ns = time.monotonic_ns() - 80_000_000
    newer = JointState(name=expected_18[:14], position=[0.25] * 14)
    newer.header.stamp.sec = 1
    newer.header.stamp.nanosec = 510_000_000
    assert forward_generic_command(node, newer) is None
    assert node._solver_overtake_pending is False
    assert node._action_publish_gap_over_50ms_total == 1
    assert any("[action-gap]" in w for w in warnings)
    assert state_lock_free_during_publish and all(state_lock_free_during_publish)


def test_n1_vr_hand_targets_lock_concurrency():
    pytest.importorskip("sensor_msgs.msg")
    import adapters.core.arm_teleop_node as teleop_mod
    from adapters.core.teleop_tick_pipeline import update_grippers

    node = SimpleNamespace(
        _vr_hand_targets_lock=threading.Lock(),
        _vr_hand_targets={},
        _smoothed_hand_fingers={},
        _hand_retarget_sides={"right"},
        _gripper_open_closed={"right": (np.zeros(2), np.ones(2))},
        _hand_finger_limits={},
        _prev_resume_requested=False,
        intervention=None,
        enabled=True,
        stop_reason="",
        body=SimpleNamespace(head_pose=None, head_stamp=0.0, active=False),
        arms={"right": SimpleNamespace(joy=None, joy_stamp=0.0, trigger_present=False, grip_target=None, pose=None, pose_stamp=0.0, predictor=SimpleNamespace(reset=lambda: None))},
        grip_controllers={"right": "right"},
        motion_grips={},
        backend="v23",
        control={"pose_timeout": 0.5, "rate_hz": 100.0},
        config={
            "grippers": {
                "trigger_axis": 0,
                "include_sim_joints": False,
                "right": {
                    "finger_joint_names": ["f1", "f2"],
                    "finger_open": [0.0, 0.0],
                    "finger_closed": [1.0, 1.0],
                },
            }
        },
        finger_pubs={"right": SimpleNamespace(publish=lambda _m: None)},
        _monotonic=time.monotonic,
        _input_fresh=lambda _a, _now: False,
        _publish_hand_triggers=lambda *_a: None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: SimpleNamespace(sec=1, nanosec=0))),
    )

    errors = []
    stop = threading.Event()
    hand_payload = '{"hands": {"right": {"pinch": 0.5}}}'
    ctrl_payload = '{"input_mode": "controller", "poses": {}, "inputs": {}}'

    original_retarget = teleop_mod.retarget_hand_to_joint_targets
    teleop_mod.retarget_hand_to_joint_targets = lambda *_a, **_kw: (np.array([0.3, 0.4]), 0.5)
    try:
        def writer_hand():
            try:
                for _ in range(150):
                    teleop_mod.RobotArmTeleopNode._vr_hand_callback(node, SimpleNamespace(data=hand_payload))
            except Exception as exc:
                errors.append(exc)
            finally:
                stop.set()

        def writer_ctrl():
            try:
                while not stop.is_set():
                    teleop_mod.RobotArmTeleopNode._vr_data_callback(node, SimpleNamespace(data=ctrl_payload))
            except Exception as exc:
                errors.append(exc)

        def reader_tick():
            try:
                while not stop.is_set():
                    update_grippers(node, {}, time.monotonic())
            except Exception as exc:
                errors.append(exc)

        threads = [
            threading.Thread(target=writer_hand),
            threading.Thread(target=writer_ctrl),
            threading.Thread(target=reader_tick),
        ]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=5.0)
        assert not errors
    finally:
        teleop_mod.retarget_hand_to_joint_targets = original_retarget


def test_d2_x1l_arm_teleop_uses_single_vr_source_topic():
    x1l_cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/arm_teleop.yaml").read_text())
    assert x1l_cfg["control"]["command_topic"] == "/control/vr/joint_states"


@pytest.mark.parametrize("profile", ["x1", "x1l", "openarmx", "HC_REALMAN"])
def test_x1l_vr_only_pads_after_the_mux_gate(profile):
    pytest.importorskip("sensor_msgs.msg")
    from adapters.core.teleop_tick_pipeline import should_enforce_full_joint_schema

    cfg = yaml.safe_load((ROOT / f"adapters/robots/{profile}/arm_teleop.yaml").read_text())
    node = SimpleNamespace(control=dict(cfg["control"]), controlled_names=list(cfg["robot"]["initial_joints"]))
    assert not should_enforce_full_joint_schema(node)
    node.control["fixed_joint_schema"] = True
    assert not should_enforce_full_joint_schema(node)
    node.control["command_topic"] = "/action/joint_states"
    assert should_enforce_full_joint_schema(node)


def test_d2_ros_bridge_runner_wires_observation_to_command_mux_18_joints():
    pytest.importorskip("rclpy")
    from io import BytesIO
    from builtin_interfaces.msg import Time
    from mcap.reader import make_reader
    from mcap.writer import Writer
    from rclpy.clock import ClockType
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import JointState
    from middleware.core.control.ros_bridge import RosBridge
    from middleware.core.control.ros_bridge_runner import RosBridgeRunner
    from middleware.core.recording.recording_cdr import trim_joint_state_cdr
    from middleware.core.recording.topic_recorder import _get_msg_def

    x1l_mw = yaml.safe_load((ROOT / "adapters/robots/x1l/middleware.yaml").read_text())
    expected_18 = x1l_mw["ros"]["command_mux"]["expected_joints"]
    bridge = RosBridge(
        {"command_mux": x1l_mw["ros"]["command_mux"], "enabled": False},
        lambda *_a: None,
    )
    bridge._ownership_callback_group = None
    bridge._command_callback_group = None
    bridge._telemetry_callback_group = None
    bridge.receive_hardware_ready(True)
    now_ns = int(time.time() * 1e9)
    bridge._ros_now = lambda: now_ns * 1e-9

    class _FakeClock:
        clock_type = ClockType.SYSTEM_TIME

        def now(self):
            return SimpleNamespace(
                nanoseconds=now_ns,
                to_msg=lambda: Time(sec=now_ns // 1_000_000_000, nanosec=now_ns % 1_000_000_000),
            )

    class _FakePub:
        def __init__(self):
            self.messages = []

        def publish(self, msg):
            self.messages.append(msg)

    class _FakeNode:
        def __init__(self):
            self.subs = {}
            self.pubs = {}

        def get_clock(self):
            return _FakeClock()

        def create_publisher(self, _cls, topic, _qos):
            pub = _FakePub()
            self.pubs[topic] = pub
            return pub

        def create_subscription(self, _cls, topic, cb, _qos, **_kw):
            self.subs[topic] = cb
            return (topic, cb)

        def create_timer(self, *_a, **_kw):
            return None

    runner = RosBridgeRunner(bridge)
    runner.node = _FakeNode()
    runner.control_node = _FakeNode()
    runner.command_node = _FakeNode()
    runner.telemetry_node = _FakeNode()
    runner._setup_command_mux()

    assert "/observation/joint_states" in runner.control_node.subs
    assert "/control/vr/joint_states" in runner.command_node.subs
    out_pub = runner.publishers[("/action/joint_states", "sensor_msgs/msg/JointState")]

    obs_cb = runner.control_node.subs["/observation/joint_states"]
    vr_cb = runner.command_node.subs["/control/vr/joint_states"]

    obs_msg = JointState(name=list(expected_18), position=[0.4 + i * 0.01 for i in range(18)])
    obs_msg.header.stamp = Time(sec=now_ns // 1_000_000_000, nanosec=now_ns % 1_000_000_000)
    obs_cb(obs_msg)

    # Send 4-waist target with newer stamp (now_ns), then 14-arm target with slightly earlier stamp.
    waist_msg = JointState(name=list(expected_18[14:]), position=[0.91, 0.92, 0.93, 0.94])
    waist_msg.header.stamp = Time(sec=now_ns // 1_000_000_000, nanosec=now_ns % 1_000_000_000)
    vr_cb(waist_msg)

    arm_ns = now_ns - 5_000_000
    arm_msg = JointState(name=list(expected_18[:14]), position=[0.15] * 14)
    arm_msg.header.stamp = Time(sec=arm_ns // 1_000_000_000, nanosec=arm_ns % 1_000_000_000)
    vr_cb(arm_msg)

    assert len(out_pub.messages) == 2
    assert out_pub.messages[0].name == expected_18
    assert out_pub.messages[0].position[14:] == pytest.approx([0.91, 0.92, 0.93, 0.94])
    assert out_pub.messages[0].position[:14] == pytest.approx([0.4 + i * 0.01 for i in range(14)])
    assert out_pub.messages[1].name == expected_18
    assert out_pub.messages[1].position[:14] == pytest.approx([0.15] * 14)
    assert out_pub.messages[1].position[14:] == pytest.approx([0.4 + i * 0.01 for i in range(14, 18)])

    # Keep the exact 18-axis finite CDR payload byte-for-byte identical in MCAP.
    stream = BytesIO()
    writer = Writer(stream)
    writer.start(profile="ros2")
    kind = "sensor_msgs/msg/JointState"
    schema = writer.register_schema(kind, "ros2msg", _get_msg_def(kind))
    channel = writer.register_channel("/action/joint_states", "cdr", schema)
    payloads = [trim_joint_state_cdr(serialize_message(action)) for action in out_pub.messages]
    for i, payload in enumerate(payloads):
        writer.add_message(channel, now_ns + i, payload, now_ns + i)
    writer.finish()
    stream.seek(0)
    recorded = [row.data for _, _, row in make_reader(stream, validate_crcs=True).iter_messages()]
    assert recorded == payloads
    for action, payload in zip(out_pub.messages, recorded):
        restored = deserialize_message(payload, JointState)
        assert restored.header == action.header
        assert restored.name == expected_18
        assert list(restored.position) == pytest.approx(list(action.position), nan_ok=True)

