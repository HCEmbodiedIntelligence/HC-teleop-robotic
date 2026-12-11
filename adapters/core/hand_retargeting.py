"""Retarget PICO 26-joint hand tracking (/vrhand) to dexterous finger joint targets."""
from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any, Sequence

import numpy as np

# PICO HandJoint indices (UDP_HAND_PROTOCOL_V1.md)
PALM_INDEX = 0
WRIST_INDEX = 1
THUMB_INDICES = (2, 3, 4, 5)
INDEX_INDICES = (6, 7, 8, 9, 10)
MIDDLE_INDICES = (11, 12, 13, 14, 15)
RING_INDICES = (16, 17, 18, 19, 20)
PINKY_INDICES = (21, 22, 23, 24, 25)
POSITION_VALID_MASK = 1 << 1

SUPPORTED_FINGER_SUFFIXES = frozenset(
    {
        "thumb_roll_joint",
        "thumb_abad_joint",
        "thumb_mcp_joint",
        "thumb_pip_joint",
        "thumb_dip_joint",
        "index_abad_joint",
        "index_pip_joint",
        "index_dip_joint",
        "middle_pip_joint",
        "middle_dip_joint",
        "ring_abad_joint",
        "ring_pip_joint",
        "ring_dip_joint",
        "pinky_abad_joint",
        "pinky_pip_joint",
        "pinky_dip_joint",
    }
)

# Exact OmniHand O10 URDF-FK-solved fingertip-to-fingertip opposition (对指) normalized targets:
# (thumb_roll, thumb_abad, thumb_mcp, finger_pip, finger_abad)
_PINCH_FK_TARGETS: dict[str, tuple[float, float, float, float, float]] = {
    "index": (0.10, 0.84, 0.75, 0.41, 0.15),
    "middle": (0.33, 0.89, 0.81, 0.43, 0.00),
    "ring": (0.56, 0.97, 0.81, 0.46, 0.00),
    "pinky": (0.90, 1.00, 0.83, 0.52, 0.00),
}

_DEFAULT_RETARGET_THRESHOLDS: dict[str, float] = {
    "pinch_distance_upper": 0.50,
    "pinch_distance_span": 0.28,
    "index_pinch_margin": 0.12,
    "index_pinch_floor_weight": 0.90,
    "dominance_margin": 0.10,
    "dominance_span": 0.14,
    "fist_suppress_start": 0.78,
    "fist_suppress_span": 0.14,
}


def _resolve_retarget_config(
    retarget_config: Mapping[str, Any] | None,
) -> tuple[dict[str, tuple[float, float, float, float, float]], dict[str, float]]:
    """Merge YAML retargeting parameters over OmniHand O10 calibrated defaults."""
    pinch_targets = dict(_PINCH_FK_TARGETS)
    thresholds = dict(_DEFAULT_RETARGET_THRESHOLDS)
    if not isinstance(retarget_config, Mapping):
        return pinch_targets, thresholds

    raw_pinch = retarget_config.get("pinch_fk_targets")
    if isinstance(raw_pinch, Mapping):
        for finger in ("index", "middle", "ring", "pinky"):
            vals = raw_pinch.get(finger)
            if isinstance(vals, Sequence) and not isinstance(vals, (str, bytes)) and len(vals) == 5:
                pinch_targets[finger] = tuple(float(v) for v in vals)  # type: ignore[assignment]

    raw_thresholds = retarget_config.get("thresholds")
    threshold_source: Mapping[str, Any] = (
        raw_thresholds if isinstance(raw_thresholds, Mapping) else retarget_config
    )
    for key in _DEFAULT_RETARGET_THRESHOLDS:
        if key in threshold_source and threshold_source[key] is not None:
            thresholds[key] = float(threshold_source[key])
    return pinch_targets, thresholds

Vec3 = tuple[float, float, float]
Vec2 = tuple[float, float]


def _joint_suffix(name: str) -> str:
    text = str(name)
    for prefix in ("L_", "R_", "left_", "right_"):
        if text.startswith(prefix):
            return text[len(prefix) :]
    return text


def supports_hand_retargeting(joint_names: Sequence[str]) -> bool:
    """Return True when joint_names represents a multi-DOF dexterous hand."""
    if not joint_names:
        return False
    matched = sum(
        1 for name in joint_names if _joint_suffix(name) in SUPPORTED_FINGER_SUFFIXES
    )
    return matched >= 5


def _clip01(value: float) -> float:
    if not math.isfinite(value):
        return 0.0
    if value <= 0.0:
        return 0.0
    if value >= 1.0:
        return 1.0
    return float(value)


def _clamp(value: float, lo: float, hi: float) -> float:
    if value <= lo:
        return lo
    if value >= hi:
        return hi
    return value


def _sub3(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot3(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross3(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm3(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _dist3(a: Vec3, b: Vec3) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dz = a[2] - b[2]
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _normalize3(v: Vec3) -> Vec3 | None:
    norm = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    inv = 1.0 / norm
    return (v[0] * inv, v[1] * inv, v[2] * inv)


def _angle_between_unit(u1: Vec3, u2: Vec3) -> float:
    dot = _clamp(u1[0] * u2[0] + u1[1] * u2[1] + u1[2] * u2[2], -1.0, 1.0)
    return math.acos(dot)


def _extract_positions(
    hand_data: dict[str, Any],
) -> tuple[list[Vec3], list[int]] | None:
    if not isinstance(hand_data, dict) or not hand_data.get("tracked"):
        return None

    flat_pos = hand_data.get("joint_positions")
    flat_status = hand_data.get("joint_statuses")
    if isinstance(flat_pos, (list, tuple)) and isinstance(flat_status, (list, tuple)):
        if len(flat_pos) < 78 or len(flat_status) < 26:
            return None
        positions: list[Vec3] = []
        statuses = [0] * 26
        append_pos = positions.append
        try:
            for idx in range(26):
                base = idx * 3
                x = float(flat_pos[base])
                y = float(flat_pos[base + 1])
                z = float(flat_pos[base + 2])
                if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                    return None
                append_pos((x, y, z))
                statuses[idx] = int(flat_status[idx])
        except (TypeError, ValueError):
            return None
        return positions, statuses

    raw_joints = hand_data.get("joints")
    if not isinstance(raw_joints, list) or len(raw_joints) < 26:
        return None

    positions = []
    statuses = [0] * 26
    append_pos = positions.append
    for idx in range(26):
        entry = raw_joints[idx]
        if not isinstance(entry, dict):
            return None
        pos = entry.get("position")
        if not isinstance(pos, (list, tuple)) or len(pos) != 3:
            return None
        try:
            x = float(pos[0])
            y = float(pos[1])
            z = float(pos[2])
            status = int(entry.get("status", 0))
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            return None
        append_pos((x, y, z))
        statuses[idx] = status
    return positions, statuses


def _pos_valid(statuses: list[int], idx: int) -> bool:
    return (statuses[idx] & POSITION_VALID_MASK) != 0


def _finger_curl(
    positions: list[Vec3],
    statuses: list[int],
    chain: tuple[int, int, int, int, int],
    ref_len: float,
) -> float:
    meta, prox, inter, dist, tip = chain
    if not (
        _pos_valid(statuses, meta)
        and _pos_valid(statuses, prox)
        and _pos_valid(statuses, inter)
        and _pos_valid(statuses, dist)
        and _pos_valid(statuses, tip)
    ):
        if _pos_valid(statuses, PALM_INDEX) and _pos_valid(statuses, tip):
            ratio = _dist3(positions[tip], positions[PALM_INDEX]) / max(ref_len, 0.04)
            return _clip01((1.25 - ratio) / 0.65)
        return 0.0

    p_meta = positions[meta]
    p_prox = positions[prox]
    p_inter = positions[inter]
    p_dist = positions[dist]
    p_tip = positions[tip]

    s0 = _normalize3(_sub3(p_prox, p_meta))
    s1 = _normalize3(_sub3(p_inter, p_prox))
    s2 = _normalize3(_sub3(p_dist, p_inter))
    s3 = _normalize3(_sub3(p_tip, p_dist))
    if s0 is not None and s1 is not None and s2 is not None and s3 is not None:
        a0 = _angle_between_unit(s0, s1)
        a1 = _angle_between_unit(s1, s2)
        a2 = _angle_between_unit(s2, s3)
        ang_sum = a0 + a1 + 0.5 * a2
        angle_curl = _clip01((ang_sum - 0.16) / 1.95)
        bone_len = _dist3(p_inter, p_prox) + _dist3(p_dist, p_inter) + _dist3(p_tip, p_dist)
        dist_curl = 0.0
        if bone_len > 1e-4:
            chord_ratio = _dist3(p_tip, p_prox) / bone_len
            dist_curl = _clip01((0.92 - chord_ratio) / 0.52)
        return max(angle_curl, 0.85 * dist_curl)

    if _pos_valid(statuses, PALM_INDEX) and _pos_valid(statuses, tip):
        ratio = _dist3(p_tip, positions[PALM_INDEX]) / max(ref_len, 0.04)
        return _clip01((1.25 - ratio) / 0.65)
    return 0.0


def _planar_direction(
    positions: list[Vec3],
    statuses: list[int],
    idx_a: int,
    idx_b: int,
    e_forward: Vec3,
    e_radial: Vec3,
) -> Vec2 | None:
    if not (_pos_valid(statuses, idx_a) and _pos_valid(statuses, idx_b)):
        return None
    vec = _sub3(positions[idx_b], positions[idx_a])
    pf = _dot3(vec, e_forward)
    pr = _dot3(vec, e_radial)
    norm = math.hypot(pf, pr)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    return (pf / norm, pr / norm)


def _signed_angle_2d(ref: Vec2, target: Vec2) -> float:
    # Positive angle means target is rotated from ref toward +e_radial.
    cross = ref[0] * target[1] - ref[1] * target[0]
    dot = _clamp(ref[0] * target[0] + ref[1] * target[1], -1.0, 1.0)
    return math.atan2(cross, dot)


def extract_hand_signals(
    side: str,
    hand_data: dict[str, Any],
    retarget_config: Mapping[str, Any] | None = None,
) -> dict[str, float] | None:
    """Extract normalized [0, 1] per-finger control signals from one /vrhand entry."""
    extracted = _extract_positions(hand_data)
    if extracted is None:
        return None
    positions, statuses = extracted

    for req in (WRIST_INDEX, INDEX_INDICES[0], MIDDLE_INDICES[1], PINKY_INDICES[0]):
        if not _pos_valid(statuses, req):
            return None

    p_wrist = positions[WRIST_INDEX]
    p_idx_meta = positions[INDEX_INDICES[0]]
    p_mid_prox = positions[MIDDLE_INDICES[1]]
    p_lit_meta = positions[PINKY_INDICES[0]]

    v_forward = _sub3(p_mid_prox, p_wrist)
    raw_ref = _norm3(v_forward)
    if not math.isfinite(raw_ref) or raw_ref < 1e-6:
        return None
    e_forward = (v_forward[0] / raw_ref, v_forward[1] / raw_ref, v_forward[2] / raw_ref)

    v_idx = _sub3(p_idx_meta, p_wrist)
    v_lit = _sub3(p_lit_meta, p_wrist)

    # Unity left-handed cross product matching DorsalFistFollowGesture.
    raw_dorsal = _cross3(v_lit, v_idx) if side == "left" else _cross3(v_idx, v_lit)
    e_dorsal = _normalize3(raw_dorsal)
    if e_dorsal is None:
        return None
    e_palm = (-e_dorsal[0], -e_dorsal[1], -e_dorsal[2])

    radial_base = _sub3(p_idx_meta, p_lit_meta)
    proj_f = _dot3(radial_base, e_forward)
    radial_ortho = (
        radial_base[0] - proj_f * e_forward[0],
        radial_base[1] - proj_f * e_forward[1],
        radial_base[2] - proj_f * e_forward[2],
    )
    proj_d = _dot3(radial_ortho, e_dorsal)
    e_radial = _normalize3(
        (
            radial_ortho[0] - proj_d * e_dorsal[0],
            radial_ortho[1] - proj_d * e_dorsal[1],
            radial_ortho[2] - proj_d * e_dorsal[2],
        )
    )
    if e_radial is None:
        e_radial = _normalize3(
            _cross3(e_forward, e_dorsal)
            if side == "right"
            else _cross3(e_dorsal, e_forward)
        )
        if e_radial is None:
            return None

    ref_len = min(0.14, max(0.055, raw_ref))

    index_flex = _finger_curl(positions, statuses, INDEX_INDICES, ref_len)
    middle_flex = _finger_curl(positions, statuses, MIDDLE_INDICES, ref_len)
    ring_flex = _finger_curl(positions, statuses, RING_INDICES, ref_len)
    pinky_flex = _finger_curl(positions, statuses, PINKY_INDICES, ref_len)

    thumb_flex = 0.0
    thumb_roll = 0.0
    thumb_abad = 0.0
    tm_meta, tm_prox, tm_dist, tm_tip = THUMB_INDICES
    if (
        _pos_valid(statuses, tm_meta)
        and _pos_valid(statuses, tm_prox)
        and _pos_valid(statuses, tm_dist)
        and _pos_valid(statuses, tm_tip)
    ):
        p_tm_meta = positions[tm_meta]
        p_tm_prox = positions[tm_prox]
        p_tm_dist = positions[tm_dist]
        p_tm_tip = positions[tm_tip]
        v_tm0 = _normalize3(_sub3(p_tm_prox, p_tm_meta))
        v_tm1 = _normalize3(_sub3(p_tm_dist, p_tm_prox))
        v_tm2 = _normalize3(_sub3(p_tm_tip, p_tm_dist))
        v_tm_span = _normalize3(_sub3(p_tm_dist, p_tm_meta))
        if v_tm_span is None:
            v_tm_span = v_tm0
        if v_tm0 is not None and v_tm1 is not None and v_tm2 is not None:
            bend = _angle_between_unit(v_tm0, v_tm1) + 0.85 * _angle_between_unit(
                v_tm1, v_tm2
            )
            thumb_flex = _clip01((bend - 0.12) / 1.00)

        if v_tm_span is not None:
            # On OmniHand O10, thumb_abad (motor 1) is palmar opposition across the palm,
            # while thumb_roll (motor 0) is outward radial spread (0=tucked/OK, 1=max spread).
            palm_comp = _clamp(_dot3(v_tm_span, e_palm), -1.0, 1.0)
            opp_angle = math.asin(palm_comp)
            opp_palm = _clip01((opp_angle - 0.08) / 0.88)

            idx_base = (
                positions[INDEX_INDICES[1]]
                if _pos_valid(statuses, INDEX_INDICES[1])
                else p_idx_meta
            )
            pinky_base = (
                positions[PINKY_INDICES[1]]
                if _pos_valid(statuses, PINKY_INDICES[1])
                else p_lit_meta
            )
            palm_width = max(0.04, _dist3(idx_base, pinky_base))
            ulnar_sweep = _dot3(_sub3(idx_base, p_tm_tip), e_radial) / palm_width
            opp_sweep = _clip01((ulnar_sweep + 0.15) / 0.85)
            thumb_abad = _clip01(max(opp_palm, 0.90 * opp_sweep))

            fwd_comp = _dot3(v_tm_span, e_forward)
            rad_comp = _dot3(v_tm_span, e_radial)
            if math.hypot(fwd_comp, rad_comp) > 0.08:
                spread_angle = math.atan2(rad_comp, max(fwd_comp, -0.3))
                flat_roll = _clip01((spread_angle - 0.22) / 0.88)
            else:
                flat_roll = 0.0
            opposed_roll = _clip01(0.10 + 0.80 * _clip01(ulnar_sweep))
            thumb_roll = _clip01(
                (1.0 - thumb_abad) * flat_roll + thumb_abad * opposed_roll
            )

    # Finger abduction/splay on the palm plane: 0=adducted (并拢), 1=abducted (分指).
    index_abad = 0.0
    ring_abad = 0.0
    pinky_abad = 0.0
    u_index = _planar_direction(
        positions, statuses, INDEX_INDICES[1], INDEX_INDICES[2], e_forward, e_radial
    )
    u_middle = _planar_direction(
        positions, statuses, MIDDLE_INDICES[1], MIDDLE_INDICES[2], e_forward, e_radial
    )
    u_ring = _planar_direction(
        positions, statuses, RING_INDICES[1], RING_INDICES[2], e_forward, e_radial
    )
    u_pinky = _planar_direction(
        positions, statuses, PINKY_INDICES[1], PINKY_INDICES[2], e_forward, e_radial
    )

    if u_index is not None and u_middle is not None:
        splay_idx = _signed_angle_2d(u_middle, u_index)
        raw_idx_abad = _clip01((splay_idx - 0.06) / 0.26)
        index_abad = raw_idx_abad * _clip01(1.0 - index_flex / 0.70)

    if u_ring is not None and u_middle is not None:
        splay_ring = -_signed_angle_2d(u_middle, u_ring)
        raw_ring_abad = _clip01((splay_ring - 0.05) / 0.25)
        ring_abad = raw_ring_abad * _clip01(1.0 - ring_flex / 0.70)

    if u_pinky is not None and u_ring is not None:
        splay_pinky = -_signed_angle_2d(u_ring, u_pinky)
        raw_pinky_abad = _clip01((splay_pinky - 0.06) / 0.28)
        pinky_abad = raw_pinky_abad * _clip01(1.0 - pinky_flex / 0.70)

    pinch_targets, thresholds = _resolve_retarget_config(retarget_config)
    pinch_upper = thresholds["pinch_distance_upper"]
    pinch_span = max(thresholds["pinch_distance_span"], 1e-6)
    idx_pinch_margin = thresholds["index_pinch_margin"]
    idx_pinch_floor_weight = thresholds["index_pinch_floor_weight"]
    dom_margin = thresholds["dominance_margin"]
    dom_span = max(thresholds["dominance_span"], 1e-6)
    fist_start = thresholds["fist_suppress_start"]
    fist_span = max(thresholds["fist_suppress_span"], 1e-6)

    # Continuous URDF-FK-calibrated fingertip-to-thumbtip opposition coupling (指尖对指/捏合).
    d_idx = d_mid = d_ring = d_pinky = 10.0
    rw_idx = rw_mid = rw_ring = rw_pinky = 0.0
    if _pos_valid(statuses, tm_tip):
        thumb_tip_pos = positions[tm_tip]
        if _pos_valid(statuses, INDEX_INDICES[4]):
            d_idx = _dist3(thumb_tip_pos, positions[INDEX_INDICES[4]]) / ref_len
            rw_idx = _clip01((pinch_upper - d_idx) / pinch_span)
        if _pos_valid(statuses, MIDDLE_INDICES[4]):
            d_mid = _dist3(thumb_tip_pos, positions[MIDDLE_INDICES[4]]) / ref_len
            rw_mid = _clip01((pinch_upper - d_mid) / pinch_span)
        if _pos_valid(statuses, RING_INDICES[4]):
            d_ring = _dist3(thumb_tip_pos, positions[RING_INDICES[4]]) / ref_len
            rw_ring = _clip01((pinch_upper - d_ring) / pinch_span)
        if _pos_valid(statuses, PINKY_INDICES[4]):
            d_pinky = _dist3(thumb_tip_pos, positions[PINKY_INDICES[4]]) / ref_len
            rw_pinky = _clip01((pinch_upper - d_pinky) / pinch_span)

    other_min = min(d_mid, d_ring, d_pinky)
    index_pinching_flag = bool(hand_data.get("index_pinching"))
    index_pinch_floor = index_pinching_flag and (d_idx <= other_min + idx_pinch_margin)
    if index_pinch_floor:
        rw_idx = max(rw_idx, idx_pinch_floor_weight)

    d_min = min(d_idx, d_mid, d_ring, d_pinky)
    w_idx = rw_idx * _clip01(1.0 - (d_idx - d_min - dom_margin) / dom_span)
    w_mid = rw_mid * _clip01(1.0 - (d_mid - d_min - dom_margin) / dom_span)
    w_ring = rw_ring * _clip01(1.0 - (d_ring - d_min - dom_margin) / dom_span)
    w_pinky = rw_pinky * _clip01(1.0 - (d_pinky - d_min - dom_margin) / dom_span)
    if index_pinch_floor:
        w_idx = max(w_idx, idx_pinch_floor_weight)

    min_finger_flex = min(index_flex, middle_flex, ring_flex, pinky_flex)
    fist_suppress = 1.0 - _clip01((min_finger_flex - fist_start) / fist_span)
    ew_idx = w_idx * fist_suppress
    ew_mid = w_mid * fist_suppress
    ew_ring = w_ring * fist_suppress
    ew_pinky = w_pinky * fist_suppress

    total_w = ew_idx + ew_mid + ew_ring + ew_pinky
    if total_w > 1e-6:
        blend = max(ew_idx, ew_mid, ew_ring, ew_pinky)
        t_idx = pinch_targets["index"]
        t_mid = pinch_targets["middle"]
        t_ring = pinch_targets["ring"]
        t_pinky = pinch_targets["pinky"]
        inv_w = 1.0 / total_w
        target_roll = (
            ew_idx * t_idx[0] + ew_mid * t_mid[0] + ew_ring * t_ring[0] + ew_pinky * t_pinky[0]
        ) * inv_w
        target_abad = (
            ew_idx * t_idx[1] + ew_mid * t_mid[1] + ew_ring * t_ring[1] + ew_pinky * t_pinky[1]
        ) * inv_w
        target_tmcp = (
            ew_idx * t_idx[2] + ew_mid * t_mid[2] + ew_ring * t_ring[2] + ew_pinky * t_pinky[2]
        ) * inv_w
        thumb_roll = _clip01(thumb_roll + blend * (target_roll - thumb_roll))
        thumb_abad = _clip01(thumb_abad + blend * (target_abad - thumb_abad))
        thumb_flex = _clip01(thumb_flex + blend * (target_tmcp - thumb_flex))

        index_flex = _clip01(index_flex + ew_idx * (t_idx[3] - index_flex))
        middle_flex = _clip01(middle_flex + ew_mid * (t_mid[3] - middle_flex))
        ring_flex = _clip01(ring_flex + ew_ring * (t_ring[3] - ring_flex))
        pinky_flex = _clip01(pinky_flex + ew_pinky * (t_pinky[3] - pinky_flex))
        index_abad = _clip01(index_abad + ew_idx * (t_idx[4] - index_abad))
        ring_abad = _clip01(ring_abad * (1.0 - ew_ring))
        pinky_abad = _clip01(pinky_abad * (1.0 - ew_pinky))

    mean_flex = (thumb_flex + index_flex + middle_flex + ring_flex + pinky_flex) / 5.0
    closure = max(1.0 if index_pinching_flag else 0.0, mean_flex)

    return {
        "thumb_roll": thumb_roll,
        "thumb_abad": thumb_abad,
        "thumb_flex": thumb_flex,
        "index_abad": index_abad,
        "index_flex": index_flex,
        "middle_flex": middle_flex,
        "ring_abad": ring_abad,
        "ring_flex": ring_flex,
        "pinky_abad": pinky_abad,
        "pinky_flex": pinky_flex,
        "closure": _clip01(closure),
    }


def _signal_for_joint(name: str, signals: dict[str, float]) -> float:
    suffix = _joint_suffix(name)
    if suffix == "thumb_roll_joint":
        return signals["thumb_roll"]
    if suffix == "thumb_abad_joint":
        return signals["thumb_abad"]
    if suffix in ("thumb_mcp_joint", "thumb_pip_joint", "thumb_dip_joint"):
        return signals["thumb_flex"]
    if suffix == "index_abad_joint":
        return signals["index_abad"]
    if suffix in ("index_pip_joint", "index_dip_joint"):
        return signals["index_flex"]
    if suffix in ("middle_pip_joint", "middle_dip_joint"):
        return signals["middle_flex"]
    if suffix == "ring_abad_joint":
        return signals["ring_abad"]
    if suffix in ("ring_pip_joint", "ring_dip_joint"):
        return signals["ring_flex"]
    if suffix == "pinky_abad_joint":
        return signals["pinky_abad"]
    if suffix in ("pinky_pip_joint", "pinky_dip_joint"):
        return signals["pinky_flex"]
    return signals["closure"]


def retarget_hand_to_joint_targets(
    side: str,
    hand_data: dict[str, Any],
    joint_names: Sequence[str],
    open_positions: Sequence[float],
    closed_positions: Sequence[float],
    joint_limits: Sequence[Sequence[float]] | None = None,
    retarget_config: Mapping[str, Any] | None = None,
) -> tuple[np.ndarray, float] | None:
    """Map one /vrhand snapshot into radian targets matching joint_names."""
    signals = extract_hand_signals(side, hand_data, retarget_config=retarget_config)
    if signals is None:
        return None

    use_limits = joint_limits is not None and len(joint_limits) == len(joint_names)
    targets_list: list[float] = []
    append_target = targets_list.append
    for idx, name in enumerate(joint_names):
        if use_limits:
            start_rad = float(joint_limits[idx][0])
            end_rad = float(joint_limits[idx][1])
        else:
            start_rad = float(open_positions[idx])
            end_rad = float(closed_positions[idx])

        t = _clip01(_signal_for_joint(name, signals))
        val = start_rad + t * (end_rad - start_rad)
        lo = start_rad if start_rad <= end_rad else end_rad
        hi = end_rad if start_rad <= end_rad else start_rad
        append_target(_clamp(val, lo, hi))

    return np.array(targets_list, dtype=float), signals["closure"]


def smooth_finger_targets(
    previous: np.ndarray | None,
    target: np.ndarray,
    *,
    alpha: float = 0.72,
    max_step: float = 0.22,
    limits: Sequence[Sequence[float]] | None = None,
) -> np.ndarray:
    """Apply EMA smoothing plus per-tick slew limit and clamp to joint bounds."""
    target_arr = np.asarray(target, dtype=float)
    if previous is None or len(previous) != len(target_arr):
        smoothed = target_arr.copy()
    else:
        prev_arr = np.asarray(previous, dtype=float)
        blend = _clip01(alpha)
        ema = prev_arr + blend * (target_arr - prev_arr)
        if max_step > 0.0 and math.isfinite(max_step):
            delta = np.clip(ema - prev_arr, -max_step, max_step)
            smoothed = prev_arr + delta
        else:
            smoothed = ema

    if limits is not None and len(limits) == len(smoothed):
        for idx, pair in enumerate(limits):
            p0 = float(pair[0])
            p1 = float(pair[1])
            lo = p0 if p0 <= p1 else p1
            hi = p1 if p0 <= p1 else p0
            smoothed[idx] = _clamp(float(smoothed[idx]), lo, hi)
    return smoothed
