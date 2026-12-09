"""Retarget PICO 26-joint hand tracking (/vrhand) to dexterous finger joint targets."""
from __future__ import annotations

import math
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


def _normalize(vec: np.ndarray) -> np.ndarray | None:
    norm = float(np.linalg.norm(vec))
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    return vec / norm


def _angle_between(v1: np.ndarray, v2: np.ndarray) -> float | None:
    u1 = _normalize(v1)
    u2 = _normalize(v2)
    if u1 is None or u2 is None:
        return None
    dot = float(np.clip(np.dot(u1, u2), -1.0, 1.0))
    return float(math.acos(dot))


def _extract_positions(
    hand_data: dict[str, Any],
) -> tuple[np.ndarray, list[int]] | None:
    if not isinstance(hand_data, dict) or not hand_data.get("tracked"):
        return None
    raw_joints = hand_data.get("joints")
    if not isinstance(raw_joints, list) or len(raw_joints) < 26:
        return None

    positions = np.zeros((26, 3), dtype=float)
    statuses = [0] * 26
    for idx in range(26):
        entry = raw_joints[idx]
        if not isinstance(entry, dict):
            return None
        pos = entry.get("position")
        if not isinstance(pos, (list, tuple)) or len(pos) != 3:
            return None
        vec = np.asarray(pos, dtype=float)
        if not np.isfinite(vec).all():
            return None
        positions[idx] = vec
        statuses[idx] = int(entry.get("status", 0))
    return positions, statuses


def _pos_valid(statuses: list[int], idx: int) -> bool:
    return (statuses[idx] & POSITION_VALID_MASK) != 0


def _finger_curl(
    positions: np.ndarray,
    statuses: list[int],
    chain: tuple[int, int, int, int, int],
    ref_len: float,
) -> float:
    meta, prox, inter, dist, tip = chain
    segments: list[np.ndarray] = []
    pairs = ((meta, prox), (prox, inter), (inter, dist), (dist, tip))
    for a, b in pairs:
        if _pos_valid(statuses, a) and _pos_valid(statuses, b):
            seg = _normalize(positions[b] - positions[a])
            if seg is not None:
                segments.append(seg)
            else:
                segments = []
                break
        else:
            segments = []
            break

    if len(segments) == 4:
        a0 = _angle_between(segments[0], segments[1]) or 0.0
        a1 = _angle_between(segments[1], segments[2]) or 0.0
        a2 = _angle_between(segments[2], segments[3]) or 0.0
        ang_sum = a0 + a1 + 0.5 * a2
        angle_curl = _clip01((ang_sum - 0.16) / 1.95)
        dist_curl = 0.0
        if all(_pos_valid(statuses, idx) for idx in (prox, inter, dist, tip)):
            bone_len = float(
                np.linalg.norm(positions[inter] - positions[prox])
                + np.linalg.norm(positions[dist] - positions[inter])
                + np.linalg.norm(positions[tip] - positions[dist])
            )
            if bone_len > 1e-4:
                chord_ratio = float(
                    np.linalg.norm(positions[tip] - positions[prox]) / bone_len
                )
                dist_curl = _clip01((0.92 - chord_ratio) / 0.52)
        return max(angle_curl, 0.85 * dist_curl)

    if _pos_valid(statuses, PALM_INDEX) and _pos_valid(statuses, tip):
        ratio = float(np.linalg.norm(positions[tip] - positions[PALM_INDEX])) / max(
            ref_len, 0.04
        )
        return _clip01((1.25 - ratio) / 0.65)
    return 0.0


def _planar_direction(
    positions: np.ndarray,
    statuses: list[int],
    idx_a: int,
    idx_b: int,
    e_forward: np.ndarray,
    e_radial: np.ndarray,
) -> np.ndarray | None:
    if not (_pos_valid(statuses, idx_a) and _pos_valid(statuses, idx_b)):
        return None
    vec = positions[idx_b] - positions[idx_a]
    proj = np.array(
        [float(np.dot(vec, e_forward)), float(np.dot(vec, e_radial))], dtype=float
    )
    return _normalize(proj)


def _signed_angle_2d(ref: np.ndarray, target: np.ndarray) -> float:
    # Positive angle means target is rotated from ref toward +e_radial.
    cross = float(ref[0] * target[1] - ref[1] * target[0])
    dot = float(np.clip(np.dot(ref, target), -1.0, 1.0))
    return float(math.atan2(cross, dot))


def extract_hand_signals(
    side: str, hand_data: dict[str, Any]
) -> dict[str, float] | None:
    """Extract normalized [0, 1] per-finger control signals from one /vrhand entry."""
    extracted = _extract_positions(hand_data)
    if extracted is None:
        return None
    positions, statuses = extracted

    for req in (WRIST_INDEX, INDEX_INDICES[0], MIDDLE_INDICES[1], PINKY_INDICES[0]):
        if not _pos_valid(statuses, req):
            return None

    e_forward = _normalize(positions[MIDDLE_INDICES[1]] - positions[WRIST_INDEX])
    v_idx = positions[INDEX_INDICES[0]] - positions[WRIST_INDEX]
    v_lit = positions[PINKY_INDICES[0]] - positions[WRIST_INDEX]
    if e_forward is None:
        return None

    # Unity left-handed cross product matching DorsalFistFollowGesture.
    raw_dorsal = np.cross(v_lit, v_idx) if side == "left" else np.cross(v_idx, v_lit)
    e_dorsal = _normalize(raw_dorsal)
    if e_dorsal is None:
        return None
    e_palm = -e_dorsal

    radial_raw = positions[INDEX_INDICES[0]] - positions[PINKY_INDICES[0]]
    radial_raw = radial_raw - np.dot(radial_raw, e_forward) * e_forward
    radial_raw = radial_raw - np.dot(radial_raw, e_dorsal) * e_dorsal
    e_radial = _normalize(radial_raw)
    if e_radial is None:
        e_radial = _normalize(
            np.cross(e_forward, e_dorsal)
            if side == "right"
            else np.cross(e_dorsal, e_forward)
        )
        if e_radial is None:
            return None

    raw_ref = float(
        np.linalg.norm(positions[MIDDLE_INDICES[1]] - positions[WRIST_INDEX])
    )
    ref_len = min(0.14, max(0.055, raw_ref))

    index_flex = _finger_curl(positions, statuses, INDEX_INDICES, ref_len)
    middle_flex = _finger_curl(positions, statuses, MIDDLE_INDICES, ref_len)
    ring_flex = _finger_curl(positions, statuses, RING_INDICES, ref_len)
    pinky_flex = _finger_curl(positions, statuses, PINKY_INDICES, ref_len)

    thumb_flex = 0.0
    thumb_roll = 0.0
    thumb_abad = 0.0
    tm_meta, tm_prox, tm_dist, tm_tip = THUMB_INDICES
    if all(_pos_valid(statuses, i) for i in THUMB_INDICES):
        v_tm0 = _normalize(positions[tm_prox] - positions[tm_meta])
        v_tm1 = _normalize(positions[tm_dist] - positions[tm_prox])
        v_tm2 = _normalize(positions[tm_tip] - positions[tm_dist])
        v_tm_span = _normalize(positions[tm_dist] - positions[tm_meta])
        if v_tm_span is None:
            v_tm_span = v_tm0
        if v_tm0 is not None and v_tm1 is not None and v_tm2 is not None:
            bend = (_angle_between(v_tm0, v_tm1) or 0.0) + 0.85 * (
                _angle_between(v_tm1, v_tm2) or 0.0
            )
            thumb_flex = _clip01((bend - 0.12) / 1.00)

        if v_tm_span is not None:
            # On OmniHand O10, thumb_abad (motor 1) is palmar opposition across the palm,
            # while thumb_roll (motor 0) is outward radial spread (0=tucked/OK, 1=max spread).
            palm_comp = float(np.clip(np.dot(v_tm_span, e_palm), -1.0, 1.0))
            opp_angle = math.asin(palm_comp)
            opp_palm = _clip01((opp_angle - 0.08) / 0.88)

            idx_base = (
                positions[INDEX_INDICES[1]]
                if _pos_valid(statuses, INDEX_INDICES[1])
                else positions[INDEX_INDICES[0]]
            )
            pinky_base = (
                positions[PINKY_INDICES[1]]
                if _pos_valid(statuses, PINKY_INDICES[1])
                else positions[PINKY_INDICES[0]]
            )
            palm_width = max(0.04, float(np.linalg.norm(idx_base - pinky_base)))
            ulnar_sweep = (
                float(np.dot(idx_base - positions[tm_tip], e_radial)) / palm_width
            )
            opp_sweep = _clip01((ulnar_sweep + 0.15) / 0.85)
            thumb_abad = _clip01(max(opp_palm, 0.90 * opp_sweep))

            fwd_comp = float(np.dot(v_tm_span, e_forward))
            rad_comp = float(np.dot(v_tm_span, e_radial))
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
        w_idx = _clip01(1.0 - index_flex / 0.70)
        index_abad = raw_idx_abad * w_idx

    if u_ring is not None and u_middle is not None:
        splay_ring = -_signed_angle_2d(u_middle, u_ring)
        raw_ring_abad = _clip01((splay_ring - 0.05) / 0.25)
        w_ring = _clip01(1.0 - ring_flex / 0.70)
        ring_abad = raw_ring_abad * w_ring

    if u_pinky is not None and u_ring is not None:
        splay_pinky = -_signed_angle_2d(u_ring, u_pinky)
        raw_pinky_abad = _clip01((splay_pinky - 0.06) / 0.28)
        w_pinky = _clip01(1.0 - pinky_flex / 0.70)
        pinky_abad = raw_pinky_abad * w_pinky

    # Continuous URDF-FK-calibrated fingertip-to-thumbtip opposition coupling (指尖对指/捏合).
    finger_tip_indices = {
        "index": INDEX_INDICES[4],
        "middle": MIDDLE_INDICES[4],
        "ring": RING_INDICES[4],
        "pinky": PINKY_INDICES[4],
    }
    tip_dists: dict[str, float] = {k: 10.0 for k in _PINCH_FK_TARGETS}
    raw_w: dict[str, float] = {k: 0.0 for k in _PINCH_FK_TARGETS}
    if _pos_valid(statuses, tm_tip):
        thumb_tip_pos = positions[tm_tip]
        for k, tip_idx in finger_tip_indices.items():
            if _pos_valid(statuses, tip_idx):
                d_k = (
                    float(np.linalg.norm(thumb_tip_pos - positions[tip_idx]))
                    / ref_len
                )
                tip_dists[k] = d_k
                raw_w[k] = _clip01((0.50 - d_k) / 0.28)

    other_min = min(tip_dists["middle"], tip_dists["ring"], tip_dists["pinky"])
    index_pinch_floor = bool(hand_data.get("index_pinching")) and (
        tip_dists["index"] <= other_min + 0.12
    )
    if index_pinch_floor:
        raw_w["index"] = max(raw_w["index"], 0.90)

    d_min = min(tip_dists.values())
    w: dict[str, float] = {}
    for k, d_k in tip_dists.items():
        comp = _clip01(1.0 - (d_k - d_min - 0.10) / 0.14)
        w[k] = raw_w[k] * comp
    if index_pinch_floor:
        w["index"] = max(w["index"], 0.90)

    min_finger_flex = min(index_flex, middle_flex, ring_flex, pinky_flex)
    fist_suppress = _clip01((min_finger_flex - 0.78) / 0.14)
    ew = {k: val * (1.0 - fist_suppress) for k, val in w.items()}

    total_w = sum(ew.values())
    if total_w > 1e-6:
        blend = max(ew.values())
        target_roll = (
            sum(ew[k] * _PINCH_FK_TARGETS[k][0] for k in ew) / total_w
        )
        target_abad = (
            sum(ew[k] * _PINCH_FK_TARGETS[k][1] for k in ew) / total_w
        )
        target_tmcp = (
            sum(ew[k] * _PINCH_FK_TARGETS[k][2] for k in ew) / total_w
        )
        thumb_roll = _clip01(thumb_roll + blend * (target_roll - thumb_roll))
        thumb_abad = _clip01(thumb_abad + blend * (target_abad - thumb_abad))
        thumb_flex = _clip01(thumb_flex + blend * (target_tmcp - thumb_flex))

        index_flex = _clip01(
            index_flex + ew["index"] * (_PINCH_FK_TARGETS["index"][3] - index_flex)
        )
        middle_flex = _clip01(
            middle_flex + ew["middle"] * (_PINCH_FK_TARGETS["middle"][3] - middle_flex)
        )
        ring_flex = _clip01(
            ring_flex + ew["ring"] * (_PINCH_FK_TARGETS["ring"][3] - ring_flex)
        )
        pinky_flex = _clip01(
            pinky_flex + ew["pinky"] * (_PINCH_FK_TARGETS["pinky"][3] - pinky_flex)
        )
        index_abad = _clip01(
            index_abad + ew["index"] * (_PINCH_FK_TARGETS["index"][4] - index_abad)
        )
        ring_abad = _clip01(ring_abad * (1.0 - ew["ring"]))
        pinky_abad = _clip01(pinky_abad * (1.0 - ew["pinky"]))

    mean_flex = (thumb_flex + index_flex + middle_flex + ring_flex + pinky_flex) / 5.0
    closure = max(1.0 if hand_data.get("index_pinching") else 0.0, mean_flex)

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
) -> tuple[np.ndarray, float] | None:
    """Map one /vrhand snapshot into radian targets matching joint_names."""
    signals = extract_hand_signals(side, hand_data)
    if signals is None:
        return None

    targets = np.zeros(len(joint_names), dtype=float)
    use_limits = joint_limits is not None and len(joint_limits) == len(joint_names)
    for idx, name in enumerate(joint_names):
        if use_limits:
            start_rad = float(joint_limits[idx][0])
            end_rad = float(joint_limits[idx][1])
        else:
            start_rad = float(open_positions[idx])
            end_rad = float(closed_positions[idx])

        t = _clip01(_signal_for_joint(name, signals))
        val = start_rad + t * (end_rad - start_rad)
        lo = min(start_rad, end_rad)
        hi = max(start_rad, end_rad)
        targets[idx] = float(np.clip(val, lo, hi))

    return targets, signals["closure"]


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
            lo = min(float(pair[0]), float(pair[1]))
            hi = max(float(pair[0]), float(pair[1]))
            smoothed[idx] = float(np.clip(smoothed[idx], lo, hi))
    return smoothed
