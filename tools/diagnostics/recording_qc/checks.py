"""Independent bundle, schema, trajectory, timing, alignment and video checks."""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
from typing import Any

from .reader import RecordingScan
from .metrics import (
    _compute_tracking_error,
    _detect_trajectory_anomalies,
    _nearest_delta_stats,
    _stamp_stats,
)
from .schema import (
    ALL_CAMERAS, ALL_HANDS, CAMERA_INFO_FOR_COLOR, CAMERA_INFO_FOR_DEPTH,
    CAMERA_META_TOPICS, CAMERA_TOPICS, CORE_100HZ_TOPICS, HAND_ACTION_TOPICS,
    HAND_JOINTS_BY_SIDE, HAND_OBS_TOPIC, HEAD_COLOR_TOPIC, LEFT_HAND_JOINTS,
    QcHardwareSpec, RIGHT_HAND_JOINTS, VIDEO_ENCODING,
)


@dataclass(frozen=True)
class GateResult:
    name: str
    failures: list[str]
    details: dict[str, Any]
    warnings: list[str] | None = None


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def _verify_video_file(path: Path, kind: str, expected_frames: int) -> dict[str, Any]:
    import av
    import numpy as np

    result: dict[str, Any] = {
        "path": str(path),
        "kind": kind,
        "expected_frames": expected_frames,
        "decoded_frames": 0,
        "width": 0,
        "height": 0,
        "codec": "",
        "pix_fmt": "",
        "content_ok": False,
        "issues": [],
    }
    if not path.is_file():
        result["issues"].append(f"video file missing: {path.name}")
        return result

    sample_indices = {
        0,
        max(0, expected_frames // 4),
        max(0, expected_frames // 2),
        max(0, (3 * expected_frames) // 4),
        max(0, expected_frames - 1),
    }
    rgb_means: list[float] = []
    depth_nonzero_ratios: list[float] = []
    depth_max_vals: list[int] = []

    try:
        with av.open(str(path), "r") as container:
            if not container.streams.video:
                result["issues"].append("no video stream found")
                return result
            stream = container.streams.video[0]
            result["codec"] = str(stream.codec_context.name or "")
            result["pix_fmt"] = str(stream.codec_context.pix_fmt or "")
            result["width"] = int(stream.width or 0)
            result["height"] = int(stream.height or 0)
            count = 0
            for frame in container.decode(video=0):
                if count in sample_indices:
                    if kind == "rgb":
                        arr = frame.to_ndarray(format="rgb24")
                        rgb_means.append(float(arr.mean()))
                    else:
                        arr = frame.to_ndarray(format="gray16le")
                        if arr.dtype != np.uint16 or arr.ndim != 2:
                            result["issues"].append(f"depth frame {count} wrong dtype/ndim: {arr.dtype}/{arr.ndim}")
                        else:
                            depth_nonzero_ratios.append(float((arr > 0).mean()))
                            depth_max_vals.append(int(arr.max()))
                count += 1
            result["decoded_frames"] = count
    except Exception as exc:
        result["issues"].append(f"decode error: {type(exc).__name__}: {exc}")
        return result

    if result["decoded_frames"] != expected_frames:
        result["issues"].append(
            f"frame count mismatch: decoded={result['decoded_frames']} != expected={expected_frames}"
        )

    if kind == "rgb":
        if result["codec"] != "h264":
            result["issues"].append(f"unexpected RGB codec={result['codec']} (expected h264)")
        if not rgb_means or max(rgb_means) < 2.0:
            result["issues"].append(f"RGB frames appear all-black (sample means={rgb_means})")
        result["sample_rgb_mean"] = [round(v, 2) for v in rgb_means]
    else:
        if result["codec"] != "ffv1" or result["pix_fmt"] != "gray16le":
            result["issues"].append(
                f"unexpected depth codec/pix_fmt={result['codec']}/{result['pix_fmt']} (expected ffv1/gray16le)"
            )
        if not depth_nonzero_ratios or max(depth_nonzero_ratios) < 0.05 or max(depth_max_vals, default=0) == 0:
            result["issues"].append(
                f"depth frames appear empty/all-zero (nonzero={depth_nonzero_ratios}, max={depth_max_vals})"
            )
        result["sample_depth_nonzero_pct"] = [round(v * 100.0, 1) for v in depth_nonzero_ratios]
        result["sample_depth_max_mm"] = depth_max_vals

    result["content_ok"] = len(result["issues"]) == 0
    return result



def check_bundle(scan: RecordingScan, mcap_path: Path, bundle_dir: Path | None,
                 verify_sha256: bool) -> tuple[GateResult, dict[str, Any] | None]:
    # ---- Gate 1: Bundle & Manifest integrity ----
    g1_fail: list[str] = []
    g1_warn: list[str] = []
    session_json: dict[str, Any] | None = None
    manifest_json: dict[str, Any] | None = None
    if bundle_dir is not None:
        manifest_path = bundle_dir / "manifest.json"
        session_path = bundle_dir / "session.json"
        if not manifest_path.is_file():
            g1_fail.append("manifest.json missing")
        else:
            manifest_json = json.loads(manifest_path.read_text(encoding="utf-8"))
            if manifest_json.get("state") != "completed":
                g1_fail.append(f"manifest state={manifest_json.get('state')!r} != 'completed'")
            for entry in manifest_json.get("committed") or []:
                rel = entry.get("path", "")
                fp = bundle_dir / rel
                if not fp.is_file():
                    g1_fail.append(f"committed file missing: {rel}")
                    continue
                actual_size = fp.stat().st_size
                if actual_size != entry.get("size_bytes"):
                    g1_fail.append(f"{rel}: size {actual_size} != manifest {entry.get('size_bytes')}")
                elif verify_sha256 and entry.get("sha256"):
                    actual_sha = _sha256_file(fp)
                    if actual_sha != entry["sha256"]:
                        g1_fail.append(f"{rel}: sha256 mismatch")
        if not session_path.is_file():
            g1_fail.append("session.json missing")
        else:
            session_json = json.loads(session_path.read_text(encoding="utf-8"))
            if session_json.get("schema_version") != VIDEO_ENCODING:
                g1_fail.append(f"session schema_version={session_json.get('schema_version')!r}")
            if manifest_json and manifest_json.get("session_sha256"):
                canon = json.dumps(session_json, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
                actual_ssha = hashlib.sha256(canon).hexdigest()
                if actual_ssha != manifest_json["session_sha256"]:
                    g1_fail.append("session.json sha256 does not match manifest.session_sha256")

    if scan.read_error:
        g1_fail.append(scan.read_error)
    result = GateResult(
        "1_bundle_integrity",
        g1_fail,
        {
            "mcap_path": str(mcap_path),
            "mcap_size_bytes": mcap_path.stat().st_size,
            "mcap_crc_ok": scan.mcap_crc_ok,
            "bundle_dir": str(bundle_dir) if bundle_dir else None,
            "sha256_verified": bool(bundle_dir and verify_sha256),
            "committed_files": len((manifest_json or {}).get("committed") or []),
        },
        g1_warn,
    )
    return result, session_json


def check_topics(
    scan: RecordingScan,
    required_topics,
    resolved_profile,
    *,
    spec: QcHardwareSpec | None = None,
) -> GateResult:
    # ---- Gate 2: Topic completeness & schema types ----
    g2_fail: list[str] = []
    g2_warn: list[str] = []
    missing_topics = []
    wrong_schemas = []
    for topic, expected_schema in required_topics.items():
        if scan.msg_counts.get(topic, 0) == 0:
            missing_topics.append(topic)
            g2_fail.append(f"missing or empty required topic: {topic}")
        elif scan.channel_schemas.get(topic) != expected_schema:
            wrong_schemas.append((topic, scan.channel_schemas.get(topic), expected_schema))
            g2_fail.append(
                f"{topic}: schema={scan.channel_schemas.get(topic)!r} != expected {expected_schema!r}"
            )
    extra_topics = sorted(
        t for t in scan.msg_counts if t not in required_topics and not t.startswith("/internal/") and not t.startswith("/events/")
    )
    if extra_topics:
        g2_warn.append(f"extra non-spec topics recorded: {', '.join(extra_topics)}")

    details: dict[str, Any] = {
        "profile": resolved_profile,
        "required_count": len(required_topics),
        "present_required_count": len(required_topics) - len(missing_topics),
        "missing_topics": missing_topics,
        "extra_topics": extra_topics,
    }
    if spec is not None:
        details.update(
            {
                "spec_source": spec.spec_source,
                "enabled_cameras": list(spec.enabled_cameras),
                "disabled_cameras": list(spec.disabled_cameras),
                "enabled_hands": list(spec.enabled_hands),
                "disabled_hands": list(spec.disabled_hands),
                "hand_feedback_required": spec.hand_feedback_required,
            }
        )
    return GateResult("2_topic_completeness", g2_fail, details, g2_warn)


def check_sources(scan: RecordingScan) -> GateResult:
    # ---- Gate 3: Zero fake hold synthesis & zero NaN backfill ----
    g3_fail: list[str] = []
    g3_warn: list[str] = []
    x1l_comp_raw = scan.metadata.get("hc_teleop.x1l_action_completion") or {}
    if isinstance(x1l_comp_raw.get("json"), str):
        try:
            x1l_comp = json.loads(x1l_comp_raw["json"])
        except json.JSONDecodeError:
            x1l_comp = dict(x1l_comp_raw)
    else:
        x1l_comp = dict(x1l_comp_raw)
    synth_frames = int(x1l_comp.get("synthesized_hold_frames", 0) or 0) if x1l_comp else 0
    nan_filled = int(x1l_comp.get("nan_filled_frames", 0) or 0) if x1l_comp else 0
    unfilled = int(x1l_comp.get("unfilled_action_frames", 0) or 0) if x1l_comp else 0
    raw_synth_flag = x1l_comp.get("synthesize_silent_holds", "")
    synth_flag = str(raw_synth_flag).lower() if raw_synth_flag != "" else ""

    if synth_frames > 0:
        g3_fail.append(f"hc_teleop.x1l_action_completion.synthesized_hold_frames={synth_frames} (must be 0)")
    if nan_filled > 0:
        g3_fail.append(f"hc_teleop.x1l_action_completion.nan_filled_frames={nan_filled} (must be 0)")
    if unfilled > 0:
        g3_fail.append(f"hc_teleop.x1l_action_completion.unfilled_action_frames={unfilled} (must be 0)")
    if synth_flag == "true":
        g3_fail.append("hc_teleop.x1l_action_completion.synthesize_silent_holds=true (must be false)")

    act_fids = dict(scan.joint_frame_ids.get("/action/joint_states", {}))
    valid_real_fids = frozenset({"", "home"})
    invalid_fids = {
        fid: cnt for fid, cnt in act_fids.items() if fid not in valid_real_fids
    }
    if invalid_fids:
        g3_fail.append(
            f"/action/joint_states has non-command header.frame_id values {invalid_fids} "
            f"(seen={act_fids}; expected only '' or 'home')"
        )

    return GateResult(
        "3_no_fake_synthesis",
        g3_fail,
        {
            "x1l_action_completion_present": bool(x1l_comp),
            "synthesized_hold_frames": synth_frames,
            "nan_filled_frames": nan_filled,
            "unfilled_action_frames": unfilled,
            "synthesize_silent_holds": synth_flag or None,
            "homing_frames": int(act_fids.get("home", 0)),
            "action_frame_ids": act_fids,
        },
        g3_warn,
    )


def check_schema(
    scan: RecordingScan,
    expected_body_joints,
    resolved_profile,
    *,
    enabled_hands: tuple[str, ...] | None = None,
    hand_feedback_required: bool | None = None,
) -> GateResult:
    # ---- Gate 4: Numeric integrity & joint/pose/camera schema sanity ----
    g4_fail: list[str] = []
    g4_warn: list[str] = []

    for topic, cnt in sorted(scan.decode_errors.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} CDR/JSON decode errors")
    for topic, cnt in sorted(scan.nan_inf_counts.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames contain NaN/Inf")
    for topic, cnt in sorted(scan.joint_len_mismatch.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have len(position) != len(name)")
    for topic, cnt in sorted(scan.joint_dup_names.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have duplicate joint names")

    for topic in ("/observation/joint_states", "/action/joint_states"):
        seen = scan.joint_names_seen.get(topic, Counter())
        if len(seen) > 1:
            g4_fail.append(f"{topic}: joint name layout changed mid-recording ({len(seen)} layouts)")
        for names in seen:
            if names != expected_body_joints:
                g4_fail.append(f"{topic}: joint order/names mismatch (got {len(names)} joints: {list(names)})")
            if any(x in names for x in ("R_ban", "L_ban")):
                g4_fail.append(f"{topic}: contains legacy sim joints R_ban/L_ban")

    for topic, expected_hand in (
        ("/action/right_hand/joint_states", (*RIGHT_HAND_JOINTS, "gripper_bin")),
        ("/action/left_hand/joint_states", (*LEFT_HAND_JOINTS, "gripper_bin")),
    ):
        seen = scan.joint_names_seen.get(topic, Counter())
        for names in seen:
            if names != expected_hand:
                g4_fail.append(f"{topic}: unexpected hand joints {list(names)}")
        if scan.hand_bin_invalid.get(topic, 0):
            g4_fail.append(f"{topic}: {scan.hand_bin_invalid[topic]} frames have gripper_bin not in {{0.0, 1.0}}")

    effective_hands = ALL_HANDS if enabled_hands is None else tuple(enabled_hands)
    check_hand_obs = (
        hand_feedback_required
        if hand_feedback_required is not None
        else (resolved_profile == "x1l")
    )
    hand_obs_seen = scan.joint_names_seen.get(HAND_OBS_TOPIC, Counter())
    if scan.msg_counts.get(HAND_OBS_TOPIC, 0) > 0 and (check_hand_obs or effective_hands):
        if len(hand_obs_seen) > 1:
            g4_fail.append(
                f"{HAND_OBS_TOPIC}: hand feedback joint layout changed mid-recording ({len(hand_obs_seen)} layouts)"
            )
        expected_hand_obs: set[str] = set()
        for side in effective_hands:
            expected_hand_obs.update(HAND_JOINTS_BY_SIDE.get(side, ()))
        expected_dof = len(expected_hand_obs)
        if expected_dof > 0:
            for names in hand_obs_seen:
                if len(names) != expected_dof or set(names) != expected_hand_obs:
                    g4_fail.append(
                        f"{HAND_OBS_TOPIC}: unexpected {expected_dof}-DOF hand feedback joints "
                        f"for enabled_hands={list(effective_hands)} (got {len(names)}: {list(names)[:4]}...)"
                    )

    for topic, cnt in sorted(scan.quat_bad_norm.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have non-unit quaternion (|norm-1| > 0.01)")
    for topic, cnt in sorted(scan.camera_info_bad_k.items()):
        if cnt:
            g4_fail.append(f"{topic}: {cnt} frames have invalid CameraInfo dimensions or K matrix")

    return GateResult(
        "4_numeric_and_schema",
        g4_fail,
        {
            "nan_inf_total": sum(scan.nan_inf_counts.values()),
            "decode_errors_total": sum(scan.decode_errors.values()),
            "quat_bad_norm_total": sum(scan.quat_bad_norm.values()),
            "obs_joint_count": len(next(iter(scan.joint_names_seen.get("/observation/joint_states", {})), ())),
            "act_joint_count": len(next(iter(scan.joint_names_seen.get("/action/joint_states", {})), ())),
            "hand_obs_joint_count": len(next(iter(hand_obs_seen), ())),
            "hand_bin_distributions": {k: dict(v) for k, v in scan.hand_bin_values.items()},
            "camera_info_dims": {k: sorted(list(v)) for k, v in scan.camera_info_dims.items()},
        },
        g4_warn,
    )


def check_trajectory(scan: RecordingScan, expected_body_joints, sawtooth_rad, max_step_rad) -> GateResult:
    # ---- Gate 5: Trajectory continuity & anti-sawtooth ----
    g5_fail: list[str] = []
    g5_warn: list[str] = []
    act_traj = _detect_trajectory_anomalies(
        scan.act_joint_ts,
        scan.act_joint_pos,
        expected_body_joints,
        sawtooth_rad=sawtooth_rad,
        max_step_rad=max_step_rad,
    )
    obs_traj = _detect_trajectory_anomalies(
        scan.obs_joint_ts,
        scan.obs_joint_pos,
        expected_body_joints,
        sawtooth_rad=sawtooth_rad,
        max_step_rad=max_step_rad,
    )
    tracking_err = _compute_tracking_error(
        scan.obs_joint_ts, scan.obs_joint_pos, scan.act_joint_ts, scan.act_joint_pos, expected_body_joints
    )

    if act_traj["sawtooth_1f_count"] > 0:
        g5_fail.append(
            f"/action/joint_states: {act_traj['sawtooth_1f_count']} 1-frame sawtooth reversals > {sawtooth_rad} rad "
            f"(worst: {act_traj['sawtooth_examples'][0]})"
        )
    if act_traj["pulse_2_5f_count"] > 0:
        g5_fail.append(
            f"/action/joint_states: {act_traj['pulse_2_5f_count']} multi-frame dip/snapback pulses > {sawtooth_rad} rad "
            f"(worst: {act_traj['pulse_examples'][0]})"
        )
    if act_traj["step_jumps_count"] > 0:
        g5_fail.append(
            f"/action/joint_states: {act_traj['step_jumps_count']} single-step jumps > {max_step_rad} rad "
            f"(max={act_traj['max_single_step_rad']} rad: {act_traj['max_single_step_info']})"
        )
    if obs_traj["sawtooth_1f_count"] > 0:
        g5_fail.append(
            f"/observation/joint_states: {obs_traj['sawtooth_1f_count']} 1-frame sawtooth reversals > {sawtooth_rad} rad"
        )
    if obs_traj["step_jumps_count"] > 0:
        g5_fail.append(
            f"/observation/joint_states: {obs_traj['step_jumps_count']} single-step jumps > {max_step_rad} rad"
        )

    max_obs_motion = max(obs_traj["joint_motion_range_rad"].values(), default=0.0)
    max_act_motion = max(act_traj["joint_motion_range_rad"].values(), default=0.0)
    if max_obs_motion > 0.05 and max_act_motion < 1e-4:
        g5_fail.append(f"/action/joint_states appears frozen (range={max_act_motion}) while obs moved {max_obs_motion} rad")
    elif max_obs_motion < 0.02 and max_act_motion < 0.02:
        g5_warn.append(f"robot barely moved during episode (max obs range={max_obs_motion:.4f} rad, act range={max_act_motion:.4f} rad)")

    return GateResult(
        "5_trajectory_continuity",
        g5_fail,
        {
            "sawtooth_threshold_rad": sawtooth_rad,
            "max_step_threshold_rad": max_step_rad,
            "action": act_traj,
            "observation": {
                "frames": obs_traj["frames"],
                "sawtooth_1f_count": obs_traj["sawtooth_1f_count"],
                "pulse_2_5f_count": obs_traj["pulse_2_5f_count"],
                "step_jumps_count": obs_traj["step_jumps_count"],
                "max_single_step_rad": obs_traj["max_single_step_rad"],
                "max_motion_range_rad": round(max_obs_motion, 4),
            },
            "action_max_motion_range_rad": round(max_act_motion, 4),
            "tracking_error_rad": tracking_err,
        },
        g5_warn,
    )


def check_timing(scan: RecordingScan, required_topics, resolved_profile, action_gap_ms, obs_gap_ms, cam_gap_ms) -> GateResult:
    # ---- Gate 6: Frame rate, monotonicity & inter-frame gap budgets ----
    g6_fail: list[str] = []
    g6_warn: list[str] = []
    topic_timing: dict[str, dict[str, Any]] = {}

    def _limits_for(topic: str) -> tuple[float, float]:
        """Return (min_hz, max_gap_ms)."""
        if topic == "/observation/joint_states":
            return 90.0, obs_gap_ms
        if topic == "/action/joint_states":
            return 85.0, action_gap_ms
        if topic in CORE_100HZ_TOPICS:
            return 85.0, max(obs_gap_ms, action_gap_ms)
        if topic in HAND_ACTION_TOPICS:
            return (80.0, 50.0) if resolved_profile == "x1l" else (10.0, 150.0)
        if topic == HAND_OBS_TOPIC:
            return 25.0, 100.0
        if topic in CAMERA_TOPICS:
            return 27.0, cam_gap_ms
        if topic in CAMERA_META_TOPICS:
            return 27.0, cam_gap_ms
        return 1.0, 1000.0

    for topic in sorted(required_topics):
        if scan.msg_counts.get(topic, 0) == 0:
            continue
        min_hz, gap_lim = _limits_for(topic)
        h_stats = _stamp_stats(scan.hdr_stamps.get(topic, []), gap_lim)
        l_stats = _stamp_stats(scan.log_stamps.get(topic, []), gap_lim)
        topic_timing[topic] = {
            "header": h_stats,
            "log": l_stats,
            "invalid_headers": scan.invalid_headers.get(topic, 0),
            "min_hz_req": min_hz,
            "max_gap_req_ms": gap_lim,
            "max_header_log_skew_ms": round(scan.header_log_skew_max_ms.get(topic, 0.0), 2),
        }
        if scan.invalid_headers.get(topic, 0) > 0:
            g6_fail.append(f"{topic}: {scan.invalid_headers[topic]} invalid/missing header stamps")
        if h_stats["dup"] > 0:
            g6_fail.append(f"{topic}: {h_stats['dup']} duplicate header timestamps")
        if h_stats["ooo"] > 0:
            g6_fail.append(f"{topic}: {h_stats['ooo']} out-of-order header timestamps")
        if h_stats["hz"] < min_hz:
            g6_fail.append(f"{topic}: header Hz={h_stats['hz']} < min {min_hz}")
        if h_stats["gaps_over_limit"] > 0:
            g6_fail.append(
                f"{topic}: {h_stats['gaps_over_limit']} header gaps > {gap_lim:g}ms "
                f"(max={h_stats['max_ms']}ms, worst={h_stats['top_gaps'][0]})"
            )
        # Action topic ALSO checked strictly on log_time to catch burst/coalesced writes
        if topic == "/action/joint_states":
            if l_stats["gaps_over_limit"] > 0:
                g6_fail.append(
                    f"{topic}: {l_stats['gaps_over_limit']} log_time gaps > {gap_lim:g}ms "
                    f"(max={l_stats['max_ms']}ms, worst={l_stats['top_gaps'][0]})"
                )
            if l_stats["ooo"] > 0:
                g6_fail.append(f"{topic}: {l_stats['ooo']} out-of-order log_time stamps")

    return GateResult("6_timing_and_gaps", g6_fail, topic_timing, g6_warn)


def check_coverage(scan: RecordingScan, required_topics, head_tail_ms) -> GateResult:
    # ---- Gate 7: Capture window head/tail coverage ----
    g7_fail: list[str] = []
    g7_warn: list[str] = []
    cw_raw = scan.metadata.get("hc_teleop.capture_window")
    cw_details: dict[str, Any] = {"present": bool(cw_raw), "topics": {}}
    if not cw_raw:
        g7_fail.append("hc_teleop.capture_window metadata missing")
    else:
        try:
            w_start = int(cw_raw["window_start_ns"])
            adm_start = int(cw_raw["admission_start_ns"])
            stop_req = int(cw_raw["stop_requested_ns"])
            closed = int(cw_raw.get("raw_ingress_closed_ns", stop_req))
            if not (0 < w_start <= adm_start <= stop_req <= closed):
                raise ValueError("boundary ordering invalid")
            buffered = set(json.loads(cw_raw.get("buffered_topics", "[]")))
            cw_details.update(
                {
                    "duration_s": round((stop_req - w_start) / 1e9, 3),
                    "preroll_ms": round((adm_start - w_start) / 1e6, 2),
                }
            )
            for topic in sorted(required_topics):
                stamps = scan.hdr_stamps.get(topic, [])
                if not stamps:
                    continue
                first_ns, last_ns = min(stamps), max(stamps)
                ref_start = w_start if (topic in buffered or topic == "/action/joint_states") else adm_start
                head_gap = (first_ns - ref_start) / 1e6
                tail_gap = (stop_req - last_ns) / 1e6
                lim = head_tail_ms if topic != HAND_OBS_TOPIC else max(head_tail_ms, 100.0)
                cw_details["topics"][topic] = {
                    "head_gap_ms": round(head_gap, 2),
                    "tail_gap_ms": round(tail_gap, 2),
                }
                if head_gap > lim:
                    g7_fail.append(f"{topic}: head_gap={head_gap:.2f}ms > {lim:g}ms")
                if tail_gap > lim:
                    g7_fail.append(f"{topic}: tail_gap={tail_gap:.2f}ms > {lim:g}ms")
        except Exception as exc:
            g7_fail.append(f"invalid capture_window metadata: {exc}")

    return GateResult("7_capture_window_coverage", g7_fail, cw_details, g7_warn)


def check_alignment(
    scan: RecordingScan,
    required_topics,
    *,
    reference_topic: str = HEAD_COLOR_TOPIC,
) -> GateResult:
    # ---- Gate 8: Cross-topic header.stamp alignment vs reference camera ----
    g8_fail: list[str] = []
    g8_warn: list[str] = []
    align_details: dict[str, Any] = {}
    if not reference_topic:
        g8_warn.append("no reference camera enabled; cross-topic alignment skipped")
        return GateResult("8_cross_topic_alignment", g8_fail, align_details, g8_warn)
    ref_stamps = sorted(scan.hdr_stamps.get(reference_topic, []))
    if not ref_stamps:
        g8_fail.append(f"reference topic {reference_topic} has no valid header stamps")
    else:
        for topic in sorted(required_topics):
            if topic == reference_topic or not scan.hdr_stamps.get(topic):
                continue
            if topic in CORE_100HZ_TOPICS:
                budget_ms = 20.0
            elif topic in HAND_ACTION_TOPICS or topic == HAND_OBS_TOPIC:
                budget_ms = 150.0
            else:
                budget_ms = 50.0
            st = _nearest_delta_stats(ref_stamps, scan.hdr_stamps[topic])
            st["budget_ms"] = budget_ms
            align_details[topic] = st
            if st["max_ms"] is None or st["max_ms"] > budget_ms:
                g8_fail.append(
                    f"{topic}: max alignment delta vs head_color={st['max_ms']}ms > {budget_ms:g}ms "
                    f"(p95={st['p95_ms']}ms at t={st['worst_t_rel_s']}s)"
                )

    return GateResult("8_cross_topic_alignment", g8_fail, align_details, g8_warn)


def check_videos(
    scan: RecordingScan,
    bundle_dir,
    session_json,
    verify_videos,
    *,
    video_topics: tuple[str, ...] | None = None,
    enabled_cameras: tuple[str, ...] | None = None,
) -> GateResult:
    # ---- Gate 9: Enabled camera video bundle decode & content sanity ----
    g9_fail: list[str] = []
    g9_warn: list[str] = []
    video_details: dict[str, Any] = {}
    expected_video_topics = CAMERA_TOPICS if video_topics is None else tuple(video_topics)
    expected_cameras = ALL_CAMERAS if enabled_cameras is None else tuple(enabled_cameras)
    if not expected_video_topics:
        return GateResult(
            "9_video_streams",
            g9_fail,
            {"skipped": True, "reason": "no_video_streams_expected"},
            g9_warn,
        )
    if bundle_dir is not None and session_json is not None:
        session_videos = {v["topic"]: v for v in (session_json.get("videos") or [])}
        for topic in expected_video_topics:
            mcap_n = scan.msg_counts.get(topic, 0)
            sv = session_videos.get(topic)
            if sv is None:
                g9_fail.append(f"{topic}: missing from session.json videos")
                continue
            expected_n = int(sv.get("frame_count", -1))
            if expected_n != mcap_n:
                g9_fail.append(f"{topic}: session.json frame_count={expected_n} != raw.mcap count={mcap_n}")
            # Verify frame_index sequence 0..N-1 in raw.mcap
            idxs = scan.video_ref_indices.get(topic, [])
            if idxs != list(range(mcap_n)):
                g9_fail.append(f"{topic}: raw.mcap frame_index sequence is not contiguous 0..{mcap_n - 1}")
            # Verify dimensions match CameraInfo
            ci_topic = CAMERA_INFO_FOR_COLOR.get(topic) or CAMERA_INFO_FOR_DEPTH.get(topic)
            ci_dims = scan.camera_info_dims.get(ci_topic, set()) if ci_topic else set()
            ref_dims = scan.video_ref_dims.get(topic, set())
            if len(ref_dims) > 1:
                g9_fail.append(f"{topic}: video resolution changed mid-episode: {ref_dims}")
            if ci_dims and ref_dims and ci_dims != ref_dims:
                g9_fail.append(f"{topic}: video dims {ref_dims} != CameraInfo dims {ci_dims}")

            if verify_videos:
                v_rep = _verify_video_file(bundle_dir / sv["path"], sv["kind"], expected_n)
                video_details[topic] = v_rep
                for issue in v_rep["issues"]:
                    g9_fail.append(f"{topic}: {issue}")
                if ci_dims and (v_rep["width"], v_rep["height"]) not in ci_dims:
                    g9_fail.append(
                        f"{topic}: decoded video {(v_rep['width'], v_rep['height'])} != CameraInfo {ci_dims}"
                    )
            else:
                video_details[topic] = {"path": sv["path"], "kind": sv["kind"], "expected_frames": expected_n, "skipped": True}
    else:
        # Standalone raw .mcap with embedded JPEG/PNG
        import cv2
        import numpy as np

        for topic in expected_video_topics:
            samples = scan.raw_image_samples.get(topic, [])
            ok_samples = 0
            for fmt, blob in samples:
                arr = np.frombuffer(blob, dtype=np.uint8)
                if "depth" in topic:
                    png_off = blob[:32].find(b"\x89PNG\r\n\x1a\n")
                    if png_off > 0:
                        arr = np.frombuffer(blob[png_off:], dtype=np.uint8)
                    img = cv2.imdecode(arr, cv2.IMREAD_UNCHANGED)
                    if img is not None and img.ndim == 2 and img.dtype == np.uint16 and (img > 0).mean() > 0.05:
                        ok_samples += 1
                else:
                    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if img is not None and img.ndim == 3 and img.mean() > 2.0:
                        ok_samples += 1
            video_details[topic] = {
                "mode": "embedded_cdr",
                "mcap_frames": scan.msg_counts.get(topic, 0),
                "decoded_samples": ok_samples,
                "checked_samples": len(samples),
            }
            if not samples or ok_samples != len(samples):
                g9_fail.append(f"{topic}: embedded image decode failed ({ok_samples}/{len(samples)} ok)")

    # Check exact RGB-Depth frame count & timestamp pairing per enabled camera
    for cam in expected_cameras:
        ct = f"/observation/cameras/{cam}/color/compressed"
        dt = f"/observation/cameras/{cam}/depth/compressed"
        c_cnt = Counter(scan.hdr_stamps.get(ct, []))
        d_cnt = Counter(scan.hdr_stamps.get(dt, []))
        if c_cnt and d_cnt:
            paired = sum((c_cnt & d_cnt).values())
            c_only = sum((c_cnt - d_cnt).values())
            d_only = sum((d_cnt - c_cnt).values())
            video_details[f"{cam}_rgbd_pairing"] = {
                "color_frames": sum(c_cnt.values()),
                "depth_frames": sum(d_cnt.values()),
                "exact_stamp_pairs": paired,
                "color_only": c_only,
                "depth_only": d_only,
            }
            if abs(sum(c_cnt.values()) - sum(d_cnt.values())) > 2:
                g9_fail.append(
                    f"{cam} RGBD count drift: color={sum(c_cnt.values())} vs depth={sum(d_cnt.values())}"
                )

    return GateResult("9_video_streams", g9_fail, video_details, g9_warn)
