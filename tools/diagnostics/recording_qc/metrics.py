"""Timing, trajectory and tracking metrics."""
from __future__ import annotations

from bisect import bisect_left
from collections import defaultdict
from typing import Any, Sequence

def _percentile(sorted_vals: Sequence[float], q: float) -> float | None:
    if not sorted_vals:
        return None
    idx = min(len(sorted_vals) - 1, max(0, int(len(sorted_vals) * q)))
    return float(sorted_vals[idx])


def _stamp_stats(stamps: list[int], gap_limit_ms: float) -> dict[str, Any]:
    n = len(stamps)
    if n == 0:
        return {
            "count": 0,
            "hz": 0.0,
            "min_1s_hz": 0,
            "dup": 0,
            "ooo": 0,
            "p50_ms": None,
            "p95_ms": None,
            "p99_ms": None,
            "max_ms": None,
            "gaps_over_limit": 0,
            "gaps_over_40ms": 0,
            "top_gaps": [],
            "first_ns": None,
            "last_ns": None,
        }
    ooo = sum(1 for a, b in zip(stamps, stamps[1:]) if b < a)
    ordered = sorted(stamps)
    dup = n - len(set(ordered))
    diffs_ms = [(b - a) / 1e6 for a, b in zip(ordered, ordered[1:])]
    sorted_diffs = sorted(diffs_ms)
    span_s = (ordered[-1] - ordered[0]) / 1e9 if n >= 2 else 0.0
    hz = (n - 1) / span_s if span_s > 0 else 0.0

    # Per-second bucket minimum Hz (exclude first & last partial 1s edges if span >= 3s)
    t0 = ordered[0]
    buckets: dict[int, int] = defaultdict(int)
    for ts in ordered:
        buckets[int((ts - t0) // 1_000_000_000)] += 1
    if len(buckets) >= 3:
        max_b = max(buckets)
        interior = [buckets.get(b, 0) for b in range(1, max_b)]
        min_1s_hz = min(interior) if interior else min(buckets.values())
    else:
        min_1s_hz = min(buckets.values()) if buckets else 0

    gap_samples = []
    gaps_over_40 = 0
    for idx, (a, b) in enumerate(zip(ordered, ordered[1:])):
        dt_ms = (b - a) / 1e6
        if dt_ms > 40.0:
            gaps_over_40 += 1
        if dt_ms > gap_limit_ms:
            gap_samples.append(
                {
                    "index": idx,
                    "t_rel_s": round((a - t0) / 1e9, 3),
                    "gap_ms": round(dt_ms, 2),
                }
            )
    gap_samples.sort(key=lambda item: -item["gap_ms"])

    return {
        "count": n,
        "hz": round(hz, 2),
        "min_1s_hz": int(min_1s_hz),
        "dup": int(dup),
        "ooo": int(ooo),
        "p50_ms": round(_percentile(sorted_diffs, 0.50), 2) if sorted_diffs else None,
        "p95_ms": round(_percentile(sorted_diffs, 0.95), 2) if sorted_diffs else None,
        "p99_ms": round(_percentile(sorted_diffs, 0.99), 2) if sorted_diffs else None,
        "max_ms": round(sorted_diffs[-1], 2) if sorted_diffs else None,
        "gaps_over_limit": len(gap_samples),
        "gaps_over_40ms": gaps_over_40,
        "top_gaps": gap_samples[:8],
        "first_ns": ordered[0],
        "last_ns": ordered[-1],
    }


def _nearest_delta_stats(ref_stamps: list[int], target_stamps: list[int]) -> dict[str, Any]:
    if not ref_stamps or not target_stamps:
        return {"count": 0, "p50_ms": None, "p95_ms": None, "max_ms": None, "worst_t_rel_s": None}
    ordered = sorted(target_stamps)
    n = len(ordered)
    t0 = ref_stamps[0]
    deltas: list[float] = []
    worst_ms = -1.0
    worst_t_rel = 0.0
    for r in ref_stamps:
        pos = bisect_left(ordered, r)
        best = None
        if pos < n:
            best = abs(ordered[pos] - r)
        if pos > 0:
            cand = abs(r - ordered[pos - 1])
            if best is None or cand < best:
                best = cand
        ms = best / 1e6
        deltas.append(ms)
        if ms > worst_ms:
            worst_ms = ms
            worst_t_rel = (r - t0) / 1e9
    deltas.sort()
    return {
        "count": len(deltas),
        "p50_ms": round(_percentile(deltas, 0.50), 2),
        "p95_ms": round(_percentile(deltas, 0.95), 2),
        "max_ms": round(worst_ms, 2),
        "worst_t_rel_s": round(worst_t_rel, 3),
    }


def _detect_trajectory_anomalies(
    stamps: list[int],
    positions: list[tuple[float, ...]],
    joint_names: tuple[str, ...],
    *,
    sawtooth_rad: float = 0.02,
    max_step_rad: float = 0.15,
    max_pulse_len: int = 5,
    max_pulse_span_ns: int = 150_000_000,
) -> dict[str, Any]:
    """Detect 1-frame sawtooth reversals, 2..5-frame dip-and-snapback pulses, and large steps."""
    n = len(positions)
    if n < 3 or not joint_names:
        return {
            "frames": n,
            "sawtooth_1f_count": 0,
            "pulse_2_5f_count": 0,
            "step_jumps_count": 0,
            "max_single_step_rad": 0.0,
            "max_single_step_info": None,
            "sawtooth_examples": [],
            "pulse_examples": [],
            "step_jump_examples": [],
            "joint_motion_range_rad": {},
        }

    # Sort by timestamp stably to avoid false triggers if unordered
    order = sorted(range(n), key=lambda i: stamps[i])
    ts = [stamps[i] for i in order]
    qs = [positions[i] for i in order]
    t0 = ts[0]
    dof = len(joint_names)

    sawtooth_1f: list[dict[str, Any]] = []
    pulses: list[dict[str, Any]] = []
    step_jumps: list[dict[str, Any]] = []
    max_step = 0.0
    max_step_info: dict[str, Any] | None = None
    motion_range: dict[str, float] = {}

    for j in range(dof):
        jname = joint_names[j]
        col = [row[j] for row in qs]
        motion_range[jname] = round(max(col) - min(col), 4)

        # Single-step jumps + 1-frame sawtooth
        for i in range(1, n):
            dq = col[i] - col[i - 1]
            adq = abs(dq)
            if adq > max_step:
                max_step = adq
                max_step_info = {
                    "joint": jname,
                    "frame": i,
                    "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                    "dt_ms": round((ts[i] - ts[i - 1]) / 1e6, 2),
                    "delta_rad": round(dq, 5),
                }
            if adq > max_step_rad:
                step_jumps.append(
                    {
                        "joint": jname,
                        "frame": i,
                        "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                        "dt_ms": round((ts[i] - ts[i - 1]) / 1e6, 2),
                        "delta_rad": round(dq, 5),
                    }
                )
            if i + 1 < n:
                d2 = col[i + 1] - col[i]
                if dq * d2 < 0.0 and min(adq, abs(d2)) > sawtooth_rad:
                    sawtooth_1f.append(
                        {
                            "joint": jname,
                            "frame": i,
                            "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                            "d1_rad": round(dq, 5),
                            "d2_rad": round(d2, 5),
                            "dt_ms": round((ts[i + 1] - ts[i - 1]) / 1e6, 2),
                        }
                    )

        # Multi-frame (2..max_pulse_len) fake-hold dip-and-snapback pulses
        i = 1
        while i < n - 2:
            d_in = col[i] - col[i - 1]
            if abs(d_in) <= sawtooth_rad:
                i += 1
                continue
            found_k = 0
            for k in range(2, max_pulse_len + 1):
                end_idx = i + k
                if end_idx >= n:
                    break
                if ts[end_idx] - ts[i - 1] > max_pulse_span_ns:
                    break
                d_out = col[end_idx] - col[end_idx - 1]
                if d_in * d_out < 0.0 and min(abs(d_in), abs(d_out)) > sawtooth_rad:
                    # Confirm interior points stayed off the linear chord by > sawtooth_rad
                    base_start = col[i - 1]
                    base_end = col[end_idx]
                    sign = 1.0 if d_in > 0.0 else -1.0
                    min_dev = min(
                        sign * (col[m] - (base_start + (base_end - base_start) * ((m - (i - 1)) / (k + 1))))
                        for m in range(i, end_idx)
                    )
                    if min_dev > sawtooth_rad * 0.8:
                        pulses.append(
                            {
                                "joint": jname,
                                "start_frame": i,
                                "width_frames": k,
                                "t_rel_s": round((ts[i] - t0) / 1e9, 3),
                                "span_ms": round((ts[end_idx] - ts[i - 1]) / 1e6, 2),
                                "d_in_rad": round(d_in, 5),
                                "d_out_rad": round(d_out, 5),
                            }
                        )
                        found_k = k
                        break
            i += found_k if found_k else 1

    sawtooth_1f.sort(key=lambda item: -min(abs(item["d1_rad"]), abs(item["d2_rad"])))
    pulses.sort(key=lambda item: -min(abs(item["d_in_rad"]), abs(item["d_out_rad"])))
    step_jumps.sort(key=lambda item: -abs(item["delta_rad"]))

    return {
        "frames": n,
        "sawtooth_1f_count": len(sawtooth_1f),
        "pulse_2_5f_count": len(pulses),
        "step_jumps_count": len(step_jumps),
        "max_single_step_rad": round(max_step, 5),
        "max_single_step_info": max_step_info,
        "sawtooth_examples": sawtooth_1f[:10],
        "pulse_examples": pulses[:10],
        "step_jump_examples": step_jumps[:10],
        "joint_motion_range_rad": motion_range,
    }


def _compute_tracking_error(
    obs_stamps: list[int],
    obs_pos: list[tuple[float, ...]],
    act_stamps: list[int],
    act_pos: list[tuple[float, ...]],
    joint_names: tuple[str, ...],
) -> dict[str, Any]:
    if not obs_stamps or not act_stamps or not joint_names:
        return {}
    obs_ord = sorted(range(len(obs_stamps)), key=lambda i: obs_stamps[i])
    ots = [obs_stamps[i] for i in obs_ord]
    oqs = [obs_pos[i] for i in obs_ord]
    n_obs = len(ots)
    dof = len(joint_names)
    per_joint: list[list[float]] = [[] for _ in range(dof)]

    for ts, aq in zip(act_stamps, act_pos):
        if len(aq) != dof:
            continue
        idx = bisect_left(ots, ts)
        if idx >= n_obs:
            idx = n_obs - 1
        elif idx > 0 and abs(ts - ots[idx - 1]) < abs(ots[idx] - ts):
            idx -= 1
        oq = oqs[idx]
        for j in range(dof):
            per_joint[j].append(abs(aq[j] - oq[j]))

    summary: dict[str, dict[str, float]] = {}
    for j, name in enumerate(joint_names):
        errs = sorted(per_joint[j])
        if errs:
            summary[name] = {
                "p50_rad": round(_percentile(errs, 0.50), 4),
                "p95_rad": round(_percentile(errs, 0.95), 4),
                "max_rad": round(errs[-1], 4),
            }
    return summary
