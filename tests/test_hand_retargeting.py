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
    smooth_finger_targets,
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
    thumb_abduct: float = 0.7,
    index_splay: float = 0.0,
    ring_splay: float = 0.0,
    pinky_splay: float = 0.0,
    index_pinching: bool = False,
    pinch_finger: str | None = None,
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

    pinch_tip_map = {"index": 10, "middle": 15, "ring": 20, "pinky": 25}
    if pinch_finger in pinch_tip_map:
        tip_target = pts[pinch_tip_map[pinch_finger]]
        approach = pts[4] - tip_target
        norm = float(np.linalg.norm(approach))
        offset = (0.008 / norm) * approach if norm > 1e-6 else np.zeros(3, dtype=float)
        pts[5] = tip_target + offset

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

    # 1. Open flat hand with adducted fingers (并指张开) -> exact adducted abad motors, pip ~4096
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
        assert motors[0] < 2600  # thumb_roll spread open
        if side == "right":
            assert motors[1] < 400
            assert (motors[3], motors[6], motors[8]) == (0, 0, 4096)
        else:
            assert motors[1] > 3700
            assert (motors[3], motors[6], motors[8]) == (4096, 4096, 0)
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
    r_motors_open = _to_motors(RIGHT_MOTOR_RANGE, r_open)
    l_motors_open = _to_motors(LEFT_MOTOR_RANGE, l_open)
    for sym_idx in (0, 2, 4, 5, 7, 9):
        assert abs(r_motors_open[sym_idx] - l_motors_open[sym_idx]) <= 20
    for mirror_idx in (1, 3, 6, 8):
        assert abs(r_motors_open[mirror_idx] - (4096 - l_motors_open[mirror_idx])) <= 20

    # 2. Wide splayed open hand (分指张开)
    for side, cfg, motor_rng in (
        ("right", r_cfg, RIGHT_MOTOR_RANGE),
        ("left", l_cfg, LEFT_MOTOR_RANGE),
    ):
        splayed = _make_synthetic_hand(
            side, index_splay=0.35, ring_splay=-0.32, pinky_splay=-0.65
        )
        s_targets, _ = retarget_hand_to_joint_targets(
            side,
            splayed,
            cfg["finger_joint_names"],
            cfg["finger_open"],
            cfg["finger_closed"],
            joint_limits=cfg["finger_joint_limits"],
        )
        s_motors = _to_motors(motor_rng, s_targets)
        if side == "right":
            assert s_motors[3] > 3000
            assert s_motors[6] > 3000
            assert s_motors[8] < 1000
        else:
            assert s_motors[3] < 1000
            assert s_motors[6] < 1000
            assert s_motors[8] > 3000

    # 3. Tight fist (握拳) -> pips near 0, thumb opposed, fingers stay adducted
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
        for pip_idx in (4, 5, 7, 9):
            assert motors[pip_idx] < 300
        assert motors[2] < 1200
        if side == "right":
            assert motors[1] > 2200
            assert (motors[3], motors[6], motors[8]) == (0, 0, 4096)
        else:
            assert motors[1] < 1900
            assert (motors[3], motors[6], motors[8]) == (4096, 4096, 0)

    # 4. Thumb-index OK pinch (食指拇指对指捏合)
    for side, cfg, motor_rng in (
        ("right", r_cfg, RIGHT_MOTOR_RANGE),
        ("left", l_cfg, LEFT_MOTOR_RANGE),
    ):
        ok_pinch = _make_synthetic_hand(
            side,
            index_curl=0.45,
            thumb_curl=0.55,
            thumb_opp=0.80,
            thumb_abduct=0.25,
            index_pinching=True,
            pinch_finger="index",
        )
        p_targets, _ = retarget_hand_to_joint_targets(
            side, ok_pinch, cfg["finger_joint_names"], cfg["finger_open"], cfg["finger_closed"],
            joint_limits=cfg["finger_joint_limits"],
        )
        p_motors = _to_motors(motor_rng, p_targets)
        assert p_motors[0] > 3400  # thumb_roll tucked toward index
        assert p_motors[2] < 1600  # thumb_mcp flexed
        assert 2100 <= p_motors[4] <= 2700  # index_pip FK pinch target (~2417)
        assert p_motors[5] > 3600 and p_motors[7] > 3600 and p_motors[9] > 3600
        if side == "right":
            assert p_motors[1] > 3100
        else:
            assert p_motors[1] < 1000

    # 5. Thumb-middle, thumb-ring, and thumb-pinky pinches (拇指与中指/无名指/小指对指)
    pinch_specs = (
        ("middle", 5, (2600, 3400), (2000, 2700), (4, 7, 9)),
        ("ring", 7, (1900, 2600), (1900, 2600), (4, 5, 9)),
        ("pinky", 9, (850, 1500), (1650, 2300), (4, 5, 7)),
    )
    for target_finger, pip_idx, roll_bounds, pip_bounds, open_pips in pinch_specs:
        for side, cfg, motor_rng in (
            ("right", r_cfg, RIGHT_MOTOR_RANGE),
            ("left", l_cfg, LEFT_MOTOR_RANGE),
        ):
            pinch_kw = {
                f"{target_finger}_curl": 0.55,
                "thumb_curl": 0.55,
                "thumb_opp": 0.85,
                "thumb_abduct": 0.15,
                "pinch_finger": target_finger,
            }
            pinch_hand = _make_synthetic_hand(side, **pinch_kw)
            m_targets, _ = retarget_hand_to_joint_targets(
                side, pinch_hand, cfg["finger_joint_names"], cfg["finger_open"], cfg["finger_closed"],
                joint_limits=cfg["finger_joint_limits"],
            )
            m_motors = _to_motors(motor_rng, m_targets)
            assert roll_bounds[0] <= m_motors[0] <= roll_bounds[1]
            assert pip_bounds[0] <= m_motors[pip_idx] <= pip_bounds[1]
            for other_pip in open_pips:
                assert m_motors[other_pip] > 3600
            if side == "right":
                assert m_motors[1] > 3300
            else:
                assert m_motors[1] < 800

    # 6. Peace sign (V): index & middle extended, ring & pinky curled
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

    # 7. Thumb opposition across palm moves thumb_abad symmetrically
    r_opp = extract_hand_signals("right", _make_synthetic_hand("right", thumb_opp=1.0))
    l_opp = extract_hand_signals("left", _make_synthetic_hand("left", thumb_opp=1.0))
    assert r_opp is not None and l_opp is not None
    assert r_opp["thumb_abad"] > 0.85 and l_opp["thumb_abad"] > 0.85


def _o10_fk_tip_distance_mm(side: str, motors: list[int], target_finger: str) -> float:
    """Exact OmniHand O10 URDF (x1l.urdf) + OmniHand2025Solver FK tip distance in mm."""
    finger_pip2dip = [0.0, 2.192, -1.425, 0.747, -0.167]
    thumb_mcp2pip = [0.0, 1.33]
    thumb_mcp2dip = [0.0, 1.846, -0.853, 0.280]
    finger_mcp2motor = [
        0.00944480234881967,
        0.455882677008572,
        0.683758090072141,
        -0.916673507519311,
        0.459387725400186,
    ]
    thumb_mcp2motor = [
        0.00126371020922368,
        0.919140692758276,
        0.550958572722048,
        -0.785384985903032,
        1.25635285116862,
    ]

    def poly(x: float, cs: list[float]) -> float:
        return sum(c * (x ** i) for i, c in enumerate(cs))

    def inv_poly(target: float, cs: list[float], hi: float) -> float:
        lo, top = 0.0, hi
        for _ in range(40):
            mid = 0.5 * (lo + top)
            if poly(mid, cs) < target:
                lo = mid
            else:
                top = mid
        return 0.5 * (lo + top)

    def step(mat: np.ndarray, xyz: list[float], axis: str | None, angle: float) -> np.ndarray:
        tf = np.eye(4, dtype=float)
        tf[:3, 3] = xyz
        c, s = math.cos(angle), math.sin(angle)
        if axis == "x":
            tf[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]
        elif axis == "y":
            tf[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
        elif axis == "z":
            tf[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        return mat @ tf

    m = [float(v) for v in motors]
    sign = 1.0 if side == "right" else -1.0
    q = [0.0] * 10
    q[0] = sign * (1.12 - (m[0] / 4096.0) * (1.12 - (-0.03)))
    if side == "right":
        q[1] = 0.05 - (m[1] / 4096.0) * (0.05 - (-1.64))
        q[3] = -(m[3] / 4096.0) * 0.16
        q[6] = (m[6] / 4096.0) * 0.17
        q[8] = 0.19 * (1.0 - m[8] / 4096.0)
    else:
        q[1] = -(0.05 - ((4096.0 - m[1]) / 4096.0) * (0.05 - (-1.64)))
        q[3] = ((4096.0 - m[3]) / 4096.0) * 0.16
        q[6] = -((4096.0 - m[6]) / 4096.0) * 0.17
        q[8] = -(m[8] / 4096.0) * 0.19
    q[2] = sign * inv_poly(1.33 * (1.0 - m[2] / 4096.0), thumb_mcp2motor, 0.8416)
    for idx in (4, 5, 7, 9):
        q[idx] = inv_poly(1.43 * (1.0 - m[idx] / 4096.0), finger_mcp2motor, 1.48)

    t_thumb = np.eye(4, dtype=float)
    t_thumb = step(t_thumb, [0.0, sign * 0.018529, 0.046851], "x", q[0])
    t_thumb = step(t_thumb, [0.020033, sign * 0.004292, 0.00075], "z", q[1])
    t_thumb = step(t_thumb, [0.0, sign * 0.0265, -0.0058001], "x", q[2])
    t_thumb = step(t_thumb, [0.0, sign * 0.036229, 0.0026606], "x", sign * poly(abs(q[2]), thumb_mcp2pip))
    t_thumb = step(t_thumb, [0.0, sign * 0.026054, -0.008672], "x", sign * poly(abs(q[2]), thumb_mcp2dip))
    t_thumb = step(t_thumb, [0.0, sign * 0.02311, -0.01374], None, 0.0)

    specs = {
        "index": ([-0.00069782, sign * 0.026958, 0.094423], q[3], q[4]),
        "middle": ([-0.0031978, sign * 0.0079501, 0.096423], 0.0, q[5]),
        "ring": ([-0.0021978, -sign * 0.01105, 0.094423], q[6], q[7]),
        "pinky": ([-0.00069782, -sign * 0.03005, 0.089423], q[8], q[9]),
    }
    bxyz, qa, qp = specs[target_finger]
    t_finger = np.eye(4, dtype=float)
    t_finger = step(t_finger, bxyz, "x", qa)
    t_finger = step(t_finger, [0.001025, 0.0, 0.017575], "y", qp)
    t_finger = step(t_finger, [-0.0014266, 0.0, 0.036], "y", poly(qp, finger_pip2dip))
    t_finger = step(t_finger, [-0.00131, 0.0, 0.03841], None, 0.0)
    return float(np.linalg.norm(t_thumb[:3, 3] - t_finger[:3, 3]) * 1000.0)


def test_all_four_finger_oppositions_meet_within_3mm_in_o10_urdf_fk():
    x1_cfg = yaml.safe_load((ROOT / "adapters/robots/x1/arm_teleop.yaml").read_text())
    r_cfg = x1_cfg["grippers"]["right"]
    l_cfg = x1_cfg["grippers"]["left"]

    for target_finger, pip_idx in (("index", 4), ("middle", 5), ("ring", 7), ("pinky", 9)):
        for side, cfg, motor_rng in (
            ("right", r_cfg, RIGHT_MOTOR_RANGE),
            ("left", l_cfg, LEFT_MOTOR_RANGE),
        ):
            pinch_kw = {
                f"{target_finger}_curl": 0.50,
                "thumb_curl": 0.55,
                "thumb_opp": 0.85,
                "thumb_abduct": 0.20,
                "index_pinching": target_finger == "index",
                "pinch_finger": target_finger,
            }
            hand = _make_synthetic_hand(side, **pinch_kw)
            targets, _ = retarget_hand_to_joint_targets(
                side,
                hand,
                cfg["finger_joint_names"],
                cfg["finger_open"],
                cfg["finger_closed"],
                joint_limits=cfg["finger_joint_limits"],
            )
            motors = _to_motors(motor_rng, targets)
            tip_dist_mm = _o10_fk_tip_distance_mm(side, motors, target_finger)
            assert tip_dist_mm < 3.0, f"{side} {target_finger} pinch FK dist={tip_dist_mm:.2f}mm"
            for other_pip in (4, 5, 7, 9):
                if other_pip != pip_idx:
                    assert motors[other_pip] > 3600


def test_smoothing_responsiveness_defaults():
    prev = np.zeros(10, dtype=float)
    target = np.full(10, 2.5, dtype=float)
    # 10 ticks (~100ms at 100Hz) with alpha=0.72, max_step=0.22 reaches > 2.0 rad cleanly
    cur = prev
    for _ in range(10):
        cur = smooth_finger_targets(cur, target, alpha=0.72, max_step=0.22)
    assert cur[0] >= 2.15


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



def test_compact_vrhand_format_matches_legacy_and_edge_cases():
    from middleware.core.protocol import compact_hand_dict

    x1_cfg = yaml.safe_load((ROOT / "adapters/robots/x1/arm_teleop.yaml").read_text())
    for side in ("left", "right"):
        g_cfg = x1_cfg["grippers"][side]
        for kw in (
            {},
            {"index_splay": 0.35, "ring_splay": -0.32, "pinky_splay": -0.65},
            {"index_curl": 1.0, "middle_curl": 1.0, "ring_curl": 1.0, "pinky_curl": 1.0, "thumb_curl": 1.0, "thumb_opp": 1.0, "thumb_abduct": 0.0, "index_pinching": True},
            {"index_curl": 0.8, "thumb_opp": 0.9, "index_pinching": True, "pinch_finger": "index"},
        ):
            legacy = _make_synthetic_hand(side, **kw)
            compact = compact_hand_dict(legacy)
            sig_l = extract_hand_signals(side, legacy)
            sig_c = extract_hand_signals(side, compact)
            assert sig_l is not None and sig_c is not None
            for key in sig_l:
                assert sig_c[key] == sig_l[key]
            tgt_l, cls_l = retarget_hand_to_joint_targets(
                side, legacy, g_cfg["finger_joint_names"], g_cfg["finger_open"],
                g_cfg["finger_closed"], joint_limits=g_cfg["finger_joint_limits"],
            )
            tgt_c, cls_c = retarget_hand_to_joint_targets(
                side, compact, g_cfg["finger_joint_names"], g_cfg["finger_open"],
                g_cfg["finger_closed"], joint_limits=g_cfg["finger_joint_limits"],
            )
            np.testing.assert_allclose(tgt_c, tgt_l, atol=1e-12)
            assert cls_c == cls_l

    # Edge cases: empty, untracked, malformed, NaN, missing required joints, zero-length bone
    assert extract_hand_signals("right", {}) is None
    assert extract_hand_signals("right", {"tracked": False}) is None
    assert extract_hand_signals("right", {"tracked": True, "joints": []}) is None
    assert extract_hand_signals("right", {"tracked": True, "joint_positions": [0.0] * 10, "joint_statuses": [2] * 26}) is None

    nan_hand = _make_synthetic_hand("right")
    nan_hand["joints"][5]["position"][0] = float("nan")
    assert extract_hand_signals("right", nan_hand) is None
    assert extract_hand_signals("right", compact_hand_dict(nan_hand)) is None

    missing_req = _make_synthetic_hand("right")
    missing_req["joints"][12]["status"] = 0
    assert extract_hand_signals("right", missing_req) is None

    collapsed = _make_synthetic_hand("right")
    for j in collapsed["joints"]:
        j["position"] = [0.0, 0.0, 0.0]
    assert extract_hand_signals("right", collapsed) is None


def test_x1l_yaml_hand_retargeting_parity_and_custom_override():
    x1l_cfg = yaml.safe_load((ROOT / "adapters/robots/x1l/arm_teleop.yaml").read_text())
    retarget_cfg = x1l_cfg["grippers"].get("hand_retargeting")
    assert isinstance(retarget_cfg, dict)

    cases = (
        {},
        {"index_splay": 0.35, "ring_splay": -0.32, "pinky_splay": -0.65},
        {"index_curl": 0.85, "thumb_opp": 0.9, "index_pinching": True, "pinch_finger": "index"},
        {"middle_curl": 0.85, "thumb_opp": 0.9, "pinch_finger": "middle"},
        {"index_curl": 1.0, "middle_curl": 1.0, "ring_curl": 1.0, "pinky_curl": 1.0, "thumb_curl": 1.0, "thumb_opp": 1.0, "index_pinching": True},
    )
    for side in ("left", "right"):
        g_cfg = x1l_cfg["grippers"][side]
        for kw in cases:
            hand_data = _make_synthetic_hand(side, **kw)
            sig_default = extract_hand_signals(side, hand_data)
            sig_yaml = extract_hand_signals(side, hand_data, retarget_config=retarget_cfg)
            assert sig_default is not None and sig_yaml is not None
            for k in sig_default:
                assert abs(sig_yaml[k] - sig_default[k]) < 1e-6

            tgt_default, cls_default = retarget_hand_to_joint_targets(
                side,
                hand_data,
                g_cfg["finger_joint_names"],
                g_cfg["finger_open"],
                g_cfg["finger_closed"],
                joint_limits=g_cfg["finger_joint_limits"],
            )
            tgt_yaml, cls_yaml = retarget_hand_to_joint_targets(
                side,
                hand_data,
                g_cfg["finger_joint_names"],
                g_cfg["finger_open"],
                g_cfg["finger_closed"],
                joint_limits=g_cfg["finger_joint_limits"],
                retarget_config=retarget_cfg,
            )
            np.testing.assert_allclose(tgt_yaml, tgt_default, atol=1e-6)
            assert abs(cls_yaml - cls_default) < 1e-6

    pinch_hand = _make_synthetic_hand(
        "right", index_curl=0.85, thumb_opp=0.9, index_pinching=True, pinch_finger="index"
    )
    sig_base = extract_hand_signals("right", pinch_hand)
    custom_cfg = {
        "pinch_fk_targets": {"index": [0.95, 0.25, 0.30, 0.95, 0.80]},
        "thresholds": {"index_pinch_floor_weight": 0.2},
    }
    sig_custom = extract_hand_signals("right", pinch_hand, retarget_config=custom_cfg)
    assert sig_base is not None and sig_custom is not None
    assert abs(sig_custom["thumb_roll"] - sig_base["thumb_roll"]) > 0.1
    assert abs(sig_custom["index_flex"] - sig_base["index_flex"]) > 0.1
