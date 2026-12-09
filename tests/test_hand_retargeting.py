from __future__ import annotations

import math
from pathlib import Path
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import yaml

from adapters.core.hand_retargeting import (
    POSITION_VALID_MASK,
    extract_hand_signals,
    retarget_hand_to_joint_targets,
    supports_hand_retargeting,
)
from adapters.core.teleop_tick_pipeline import update_grippers


ROOT = Path(__file__).resolve().parents[1]

# Exact HC_X1 omnihand_o10_rs485_bridge hand_config.hpp ranges
RIGHT_MOTOR_RANGE = [
    ((0.4, 1.121), (4096, 800)),
    ((-1.642, 0.045), (4096, 0)),
    ((0.0, 1.0), (4096, 0)),
    ((-0.13, -0.05), (4096, 0)),
    ((0.0, 2.5), (4096, 0)),
    ((0.0, 2.5), (4096, 0)),
    ((0.05, 0.13), (0, 4096)),
    ((0.0, 2.5), (4096, 0)),
    ((0.05, 0.13), (4096, 0)),
    ((0.0, 2.5), (4096, 0)),
]

LEFT_MOTOR_RANGE = [
    ((-0.4, -1.121), (4096, 800)),
    ((-0.045, 1.642), (4096, 0)),
    ((0.0, -1.0), (4096, 0)),
    ((0.05, 0.13), (4096, 0)),
    ((0.0, 2.5), (4096, 0)),
    ((0.0, 2.5), (4096, 0)),
    ((-0.13, -0.05), (0, 4096)),
    ((0.0, 2.5), (4096, 0)),
    ((-0.13, 0.05), (4096, 0)),
    ((0.0, 2.5), (4096, 0)),
]


def _to_motors(ranges, targets):
    motors = []
    for (in_lo, in_hi), (out_lo, out_hi), val in zip(
        [r[0] for r in ranges], [r[1] for r in ranges], targets
    ):
        t = max(0.0, min(1.0, (float(val) - in_lo) / (in_hi - in_lo)))
        motors.append(int(out_lo + t * (out_hi - out_lo)))
    return motors


def _make_synthetic_hand(
    side: str,
    *,
    index_curl: float = 0.0,
    middle_curl: float = 0.0,
    ring_curl: float = 0.0,
    pinky_curl: float = 0.0,
    thumb_curl: float = 0.0,
    thumb_opp: float = 0.0,
    thumb_abduct: float = 1.0,
    index_splay: float = 0.05,
    ring_splay: float = -0.05,
    pinky_splay: float = -0.13,
    index_pinching: bool = False,
) -> dict:
    # Held forward (+Z), palm down (-Y), dorsal up (+Y).
    r_sign = -1.0 if side == "right" else 1.0
    e_radial = np.array([r_sign, 0.0, 0.0], dtype=float)
    e_forward = np.array([0.0, 0.0, 1.0], dtype=float)
    e_palm = np.array([0.0, -1.0, 0.0], dtype=float)

    pts = np.zeros((26, 3), dtype=float)
    pts[0] = np.array([0.0, 0.0, 0.045])  # Palm
    pts[1] = np.array([0.0, 0.0, 0.0])  # Wrist

    # Thumb
    pts[2] = 0.025 * e_radial + 0.035 * e_forward - 0.005 * e_palm * -1.0
    base_planar = thumb_abduct * e_radial + (1.0 - thumb_abduct) * e_forward
    base_planar = base_planar / np.linalg.norm(base_planar)
    opp_ang = thumb_opp * 1.35
    v_tm0 = math.cos(opp_ang) * base_planar + math.sin(opp_ang) * e_palm
    v_tm_ortho = -math.sin(opp_ang) * base_planar + math.cos(opp_ang) * e_palm
    pts[3] = pts[2] + 0.032 * v_tm0
    bend_t1 = thumb_curl * 0.90
    v_tm1 = math.cos(bend_t1) * v_tm0 + math.sin(bend_t1) * v_tm_ortho
    pts[4] = pts[3] + 0.026 * v_tm1
    bend_t2 = bend_t1 + thumb_curl * 0.85
    v_tm2 = math.cos(bend_t2) * v_tm0 + math.sin(bend_t2) * v_tm_ortho
    pts[5] = pts[4] + 0.022 * v_tm2

    def build_finger(base_idx: int, meta_pos: np.ndarray, curl: float, splay_radial: float):
        pts[base_idx] = meta_pos
        d0 = math.cos(splay_radial) * e_forward + math.sin(splay_radial) * e_radial
        pts[base_idx + 1] = pts[base_idx] + 0.038 * d0  # proximal
        b1 = curl * 1.25
        d1 = math.cos(b1) * d0 + math.sin(b1) * e_palm
        pts[base_idx + 2] = pts[base_idx + 1] + 0.030 * d1  # intermediate
        b2 = b1 + curl * 1.35
        d2 = math.cos(b2) * d0 + math.sin(b2) * e_palm
        pts[base_idx + 3] = pts[base_idx + 2] + 0.022 * d2  # distal
        b3 = b2 + curl * 0.65
        d3 = math.cos(b3) * d0 + math.sin(b3) * e_palm
        pts[base_idx + 4] = pts[base_idx + 3] + 0.018 * d3  # tip

    build_finger(6, 0.028 * e_radial + 0.080 * e_forward, index_curl, index_splay)
    build_finger(11, 0.008 * e_radial + 0.085 * e_forward, middle_curl, 0.0)
    build_finger(16, -0.012 * e_radial + 0.082 * e_forward, ring_curl, ring_splay)
    build_finger(21, -0.030 * e_radial + 0.075 * e_forward, pinky_curl, pinky_splay)

    joints = [
        {"status": POSITION_VALID_MASK | 0x0D, "position": pts[i].tolist(), "quaternion": [0, 0, 0, 1]}
        for i in range(26)
    ]
    return {
        "tracked": True,
        "index_pinching": index_pinching,
        "joints": joints,
    }


def test_retargeting_open_fist_isolation_and_symmetry():
    x1_cfg = yaml.safe_load((ROOT / "adapters/robots/x1/arm_teleop.yaml").read_text())
    r_cfg = x1_cfg["grippers"]["right"]
    l_cfg = x1_cfg["grippers"]["left"]

    assert supports_hand_retargeting(r_cfg["finger_joint_names"])
    assert supports_hand_retargeting(l_cfg["finger_joint_names"])
    assert not supports_hand_retargeting(["openarmx_right_finger_joint1"])

    # 1. Open flat hand -> near open motor range (4096) and not treated as placeholder
    for side, cfg, motor_rng in (
        ("right", r_cfg, RIGHT_MOTOR_RANGE),
        ("left", l_cfg, LEFT_MOTOR_RANGE),
    ):
        hand = _make_synthetic_hand(side)
        targets, closure = retarget_hand_to_joint_targets(
            side,
            hand,
            cfg["finger_joint_names"],
            cfg["finger_open"],
            cfg["finger_closed"],
            joint_limits=cfg["finger_joint_limits"],
        )
        assert max(abs(x) for x in targets) >= 0.4  # > 0.05 placeholder threshold in HC_X1
        assert closure < 0.2
        motors = _to_motors(motor_rng, targets)
        for pip_idx in (2, 4, 5, 7, 9):
            assert motors[pip_idx] > 3900

    # Symmetry check between Left and Right open hands
    r_open, _ = retarget_hand_to_joint_targets(
        "right", _make_synthetic_hand("right"), r_cfg["finger_joint_names"],
        r_cfg["finger_open"], r_cfg["finger_closed"], joint_limits=r_cfg["finger_joint_limits"],
    )
    l_open, _ = retarget_hand_to_joint_targets(
        "left", _make_synthetic_hand("left"), l_cfg["finger_joint_names"],
        l_cfg["finger_open"], l_cfg["finger_closed"], joint_limits=l_cfg["finger_joint_limits"],
    )
    np.testing.assert_allclose(
        _to_motors(RIGHT_MOTOR_RANGE, r_open),
        _to_motors(LEFT_MOTOR_RANGE, l_open),
        atol=20,
    )

    # 2. Full fist -> all 5 finger flexion axes near 0 motor
    for side, cfg, motor_rng in (
        ("right", r_cfg, RIGHT_MOTOR_RANGE),
        ("left", l_cfg, LEFT_MOTOR_RANGE),
    ):
        fist = _make_synthetic_hand(
            side,
            index_curl=1.0,
            middle_curl=1.0,
            ring_curl=1.0,
            pinky_curl=1.0,
            thumb_curl=1.0,
            thumb_opp=1.0,
            thumb_abduct=0.0,
        )
        targets, closure = retarget_hand_to_joint_targets(
            side, fist, cfg["finger_joint_names"], cfg["finger_open"], cfg["finger_closed"],
            joint_limits=cfg["finger_joint_limits"],
        )
        assert closure > 0.85
        motors = _to_motors(motor_rng, targets)
        for idx in (1, 2, 4, 5, 7, 9):
            assert motors[idx] < 200
        assert motors[0] < 950  # thumb_roll opposed toward 800

    # 3. Peace sign (V): index & middle extended, ring & pinky curled
    peace = _make_synthetic_hand(
        "right", index_curl=0.0, middle_curl=0.0, ring_curl=1.0, pinky_curl=1.0
    )
    p_targets, _ = retarget_hand_to_joint_targets(
        "right", peace, r_cfg["finger_joint_names"], r_cfg["finger_open"], r_cfg["finger_closed"],
        joint_limits=r_cfg["finger_joint_limits"],
    )
    p_motors = _to_motors(RIGHT_MOTOR_RANGE, p_targets)
    assert p_motors[4] > 3900 and p_motors[5] > 3900  # index & middle straight
    assert p_motors[7] < 100 and p_motors[9] < 100    # ring & pinky curled

    # 4. Thumb opposition across palm moves thumb_roll symmetrically
    r_opp = extract_hand_signals("right", _make_synthetic_hand("right", thumb_opp=1.0))
    l_opp = extract_hand_signals("left", _make_synthetic_hand("left", thumb_opp=1.0))
    assert r_opp is not None and l_opp is not None
    assert r_opp["thumb_roll"] > 0.9 and l_opp["thumb_roll"] > 0.9


def test_update_grippers_uses_vrhand_and_falls_back_to_trigger():
    from sensor_msgs.msg import JointState, Joy

    x1_cfg = yaml.safe_load((ROOT / "adapters/robots/x1/arm_teleop.yaml").read_text())
    r_cfg = x1_cfg["grippers"]["right"]
    published = []

    now = 100.0
    right_arm = SimpleNamespace(
        joy=Joy(axes=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        joy_stamp=now,
        trigger_present=True,
        grip_target=None,
    )
    node = SimpleNamespace(
        backend="v23",
        motion_grips={},
        grip_controllers={"right": "right"},
        arms={"right": right_arm},
        config={"grippers": x1_cfg["grippers"]},
        control={"rate_hz": 100.0, "pose_timeout": 0.5, "input_timeout": 0.5},
        _input_fresh=lambda arm, t: (t - arm.joy_stamp) <= 0.5,
        _gripper_open_closed={
            "right": (
                np.asarray(r_cfg["finger_open"], dtype=float),
                np.asarray(r_cfg["finger_closed"], dtype=float),
            )
        },
        _hand_finger_limits={
            "right": [(float(a), float(b)) for a, b in r_cfg["finger_joint_limits"]]
        },
        _vr_hand_targets={},
        _smoothed_hand_fingers={},
        finger_pubs={
            "right": SimpleNamespace(publish=lambda msg: published.append(msg))
        },
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: JointState().header.stamp)
        ),
    )

    # Inject a fresh /vrhand retarget target (index-only curl)
    idx_curl_hand = _make_synthetic_hand("right", index_curl=1.0, thumb_opp=1.0)
    targets, closure = retarget_hand_to_joint_targets(
        "right", idx_curl_hand, r_cfg["finger_joint_names"], r_cfg["finger_open"],
        r_cfg["finger_closed"], joint_limits=r_cfg["finger_joint_limits"],
    )
    node._vr_hand_targets["right"] = (targets, closure, now)

    command = {}
    update_grippers(node, command, now)
    assert len(published) == 1
    msg = published[-1]
    assert list(msg.name) == r_cfg["finger_joint_names"] + ["gripper_bin"]
    assert msg.position[4] > 2.0   # index_pip curled
    assert msg.position[5] < 0.2   # middle_pip extended
    assert msg.position[-1] in (0.0, 1.0)

    # Clear /vrhand targets (e.g. switched back to Controller Mode) -> falls back to trigger
    node._vr_hand_targets.clear()
    right_arm.joy.axes[0] = 1.0
    right_arm.grip_target = None
    update_grippers(node, command, now + 0.02)
    assert len(published) == 2
    msg_ctrl = published[-1]
    np.testing.assert_allclose(msg_ctrl.position[:-1], r_cfg["finger_closed"])
    assert msg_ctrl.position[-1] == 1.0


def test_legacy_control_accepts_retargeted_x1_finger_targets():
    from sensor_msgs.msg import JointState
    from middleware.core.control.legacy_control import LegacyTopicControl
    from middleware.core.control.ros_bridge import RosBridge

    x1_cfg = yaml.safe_load((ROOT / "adapters/robots/x1/arm_teleop.yaml").read_text())
    wire = []
    node = Mock()
    node.get_clock.return_value.now.side_effect = lambda: SimpleNamespace(
        nanoseconds=time.time_ns()
    )
    node.create_publisher.side_effect = lambda kind, topic, qos: SimpleNamespace(
        publish=lambda msg: wire.append((topic, msg))
    )
    bridge = RosBridge(
        {
            "legacy_control_profile": str(ROOT / "adapters/robots/x1"),
            "intervention": {"automatic_recording": False},
        },
        lambda *a: None,
    )
    bridge._command_callback_group = bridge._telemetry_callback_group = None
    with patch("adapters.core.collision_safety.ModelCollisionGuard") as guard:
        guard.return_value.check.return_value = (True, None, False)
        boundary = LegacyTopicControl(
            node, bridge, node.create_publisher(JointState, "/action/joint_states", 10)
        )
        boundary.collision = guard.return_value
    bridge._boundary = boundary
    bridge.receive_hardware_ready(True)
    bridge._command_source = "vr"
    bridge._command_output_enabled = True

    for side in ("left", "right"):
        g_cfg = x1_cfg["grippers"][side]
        fist = _make_synthetic_hand(
            side,
            index_curl=1.0,
            middle_curl=1.0,
            ring_curl=1.0,
            pinky_curl=1.0,
            thumb_curl=1.0,
            thumb_opp=1.0,
            thumb_abduct=0.0,
            index_pinching=True,
        )
        targets, _ = retarget_hand_to_joint_targets(
            side,
            fist,
            g_cfg["finger_joint_names"],
            g_cfg["finger_open"],
            g_cfg["finger_closed"],
            joint_limits=g_cfg["finger_joint_limits"],
        )
        msg = JointState(
            name=list(g_cfg["finger_joint_names"]) + ["gripper_bin"],
            position=targets.tolist() + [1.0],
        )
        ts = time.time_ns()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ts, 1_000_000_000)
        boundary.bridge.forward_live_command("vr", msg, boundary.publish_selected)

    published_topics = [topic for topic, _ in wire]
    assert "/action/left_hand/joint_states" in published_topics
    assert "/action/right_hand/joint_states" in published_topics
    assert boundary.last_rejection == ""
