#!/usr/bin/env python3
"""Fixed hard-gate QC验收 script for HC-teleop-robotic MCAP files and video bundles.

Performs deterministic PASS/FAIL checks with zero sampling shortcuts on non-image
topics, verifying:
  1. Container / manifest / SHA-256 / CRC integrity
  2. Required topic completeness & ROS schema types (X1L 23 topics / X1 22 topics)
  3. Zero fake hold synthesis & zero NaN backfill (metadata + frame_id audit)
  4. Numeric integrity (0 NaN/Inf across 100% of frames), joint schema & quaternion sanity
  5. Trajectory continuity: 0 sawtooth reversals (1-frame & 2-5 frame pulse > 0.02 rad)
     and single-step jump guard on /action/joint_states (and /observation/joint_states)
  6. Per-topic frame rate, min 1-second Hz, monotonicity (0 dup / 0 OOO) & gap budgets
  7. Capture window head/tail coverage
  8. Cross-topic header.stamp alignment vs /observation/cameras/head/color/compressed
     (joints <= 20 ms, depth/cameras/calib <= 50 ms, hands <= 150 ms)
  9. 6-stream RGB MP4 + 16UC1 Depth MKV 1:1 decodable frame count & content sanity

Usage:
  python3 tools/diagnostics/qc_recording_gate.py --latest
  python3 tools/diagnostics/qc_recording_gate.py /path/to/bundles/teleop_20261215_140001
  python3 tools/diagnostics/qc_recording_gate.py /path/to/raw.mcap --profile x1l --json-output report.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any, Sequence

PROJECT_ROOT = Path(__file__).resolve().parents[2]
for _candidate in (PROJECT_ROOT, PROJECT_ROOT / ".deps"):
    _text = str(_candidate)
    if _text not in sys.path:
        sys.path.insert(0, _text)

from tools.diagnostics.recording_qc import checks
from tools.diagnostics.recording_qc.reader import RecordingScan, read_recording
from tools.diagnostics.recording_qc.schema import (
    CAMERA_TOPICS, X1_JOINTS, X1L_JOINTS, resolve_hardware_spec,
)


def resolve_target(path: Path | None, *, latest: bool = False) -> tuple[Path, Path | None]:
    """Return (mcap_path, bundle_dir_or_None)."""
    if path is None or latest:
        rec_root = PROJECT_ROOT / "runtime" / "topic_recordings"
        bundles_dir = rec_root / "bundles"
        candidates: list[Path] = []
        if bundles_dir.is_dir():
            candidates.extend(
                d for d in bundles_dir.iterdir()
                if d.is_dir() and not d.name.startswith(".") and (d / "raw.mcap").is_file()
            )
        if rec_root.is_dir():
            candidates.extend(p for p in rec_root.glob("*.mcap") if p.is_file())
        if not candidates:
            raise FileNotFoundError(f"No recordings found under {rec_root}")
        path = max(candidates, key=lambda p: (p.stat().st_mtime_ns, p.name))

    path = path.resolve()
    if path.is_dir():
        mcap_path = path / "raw.mcap"
        if not mcap_path.is_file():
            raise FileNotFoundError(f"Bundle directory missing raw.mcap: {path}")
        return mcap_path, path
    if not path.is_file():
        raise FileNotFoundError(f"Recording not found: {path}")
    if (path.parent / "session.json").is_file() and (path.parent / "manifest.json").is_file():
        return path, path.parent
    return path, None


# ---------------------------------------------------------------------------


def _resolve_profile(scan: RecordingScan, profile: str) -> str:
    # Auto-detect robot profile
    resolved_profile = profile.lower()
    if resolved_profile == "auto":
        sess_meta = scan.metadata.get("hc_teleop.session") or {}
        p = str(sess_meta.get("profile_id") or sess_meta.get("robot_name") or "").lower()
        if p in ("x1l", "x1"):
            resolved_profile = p
        else:
            top_names = next(iter(scan.joint_names_seen.get("/observation/joint_states", {})), ())
            if "QG_Joint" in top_names:
                resolved_profile = "x1l"
            elif "leg_1" in top_names:
                resolved_profile = "x1"
            else:
                resolved_profile = "x1l"

    return resolved_profile


def run_qc(
    target_path: Path | None = None,
    *,
    latest: bool = False,
    profile: str = "auto",
    cameras: str = "auto",
    hands: str = "auto",
    hand_feedback: str = "auto",
    middleware_config: Path | None = None,
    verify_sha256: bool = True,
    verify_videos: bool = True,
    sawtooth_rad: float = 0.02,
    max_step_rad: float = 0.15,
    action_gap_ms: float = 40.0,
    obs_gap_ms: float = 40.0,
    cam_gap_ms: float = 70.0,
    head_tail_ms: float = 50.0,
) -> dict[str, Any]:
    mcap_path, bundle_dir = resolve_target(target_path, latest=latest)

    gates: dict[str, dict[str, Any]] = {}
    all_failures: list[str] = []
    all_warnings: list[str] = []
    scan = read_recording(mcap_path)
    resolved_profile = _resolve_profile(scan, profile)
    spec = resolve_hardware_spec(
        scan.metadata,
        resolved_profile,
        cameras=cameras,
        hands=hands,
        hand_feedback=hand_feedback,
        middleware_config=middleware_config,
        project_root=PROJECT_ROOT,
    )
    required_topics = spec.required_topics
    expected_body_joints = X1L_JOINTS if resolved_profile == "x1l" else X1_JOINTS

    integrity, session_json = checks.check_bundle(scan, mcap_path, bundle_dir, verify_sha256)
    results = [
        integrity,
        checks.check_topics(scan, required_topics, resolved_profile, spec=spec),
        checks.check_sources(scan),
        checks.check_schema(
            scan,
            expected_body_joints,
            resolved_profile,
            enabled_hands=spec.enabled_hands,
            hand_feedback_required=spec.hand_feedback_required,
        ),
        checks.check_trajectory(scan, expected_body_joints, sawtooth_rad, max_step_rad),
        checks.check_timing(scan, required_topics, resolved_profile, action_gap_ms, obs_gap_ms, cam_gap_ms),
        checks.check_coverage(scan, required_topics, head_tail_ms),
        checks.check_alignment(scan, required_topics, reference_topic=spec.reference_camera_topic),
        checks.check_videos(
            scan,
            bundle_dir,
            session_json,
            verify_videos,
            video_topics=spec.video_topics,
            enabled_cameras=spec.enabled_cameras,
        ),
    ]
    for result in results:
        name, failures, warnings = result.name, result.failures, result.warnings
        gates[name] = {
            "status": "FAIL" if failures else "PASS",
            "failures": list(failures),
            "warnings": list(warnings or []),
            "details": result.details,
        }
        all_failures.extend(f"[{name}] {f}" for f in failures)
        if warnings:
            all_warnings.extend(f"[{name}] {w}" for w in warnings)

    overall = "FAIL" if all_failures else "PASS"
    return {
        "verdict": overall,
        "profile": resolved_profile,
        "hardware_spec": {
            "source": spec.spec_source,
            "enabled_cameras": list(spec.enabled_cameras),
            "disabled_cameras": list(spec.disabled_cameras),
            "enabled_hands": list(spec.enabled_hands),
            "disabled_hands": list(spec.disabled_hands),
            "hand_feedback_required": spec.hand_feedback_required,
            "reference_camera_topic": spec.reference_camera_topic,
            "video_topics": list(spec.video_topics),
        },
        "target": str(bundle_dir or mcap_path),
        "mcap_path": str(mcap_path),
        "failure_count": len(all_failures),
        "warning_count": len(all_warnings),
        "failures": all_failures,
        "warnings": all_warnings,
        "gates": gates,
    }


def format_report(report: dict[str, Any]) -> str:
    lines: list[str] = []
    verdict = report["verdict"]
    banner = "=== PASS ===" if verdict == "PASS" else "=== FAIL ==="
    lines.append(f"{banner}  Recording Hard-Gate QC ({report['profile'].upper()})")
    lines.append(f"Target   : {report['target']}")
    hw = report.get("hardware_spec")
    if isinstance(hw, dict):
        cams_s = ",".join(hw.get("enabled_cameras") or []) or "none"
        hands_s = ",".join(hw.get("enabled_hands") or []) or "none"
        hfb_s = "required" if hw.get("hand_feedback_required") else "none"
        lines.append(
            f"Hardware : cameras={cams_s} | hands={hands_s} | hand_obs={hfb_s} (source={hw.get('source')})"
        )
    lines.append(f"Verdict  : {verdict} (failures={report['failure_count']}, warnings={report['warning_count']})")
    lines.append("")
    lines.append("Gate Summary:")
    for gname, g in report["gates"].items():
        mark = "PASS" if g["status"] == "PASS" else "FAIL"
        extra = f" ({len(g['failures'])} issue(s))" if g["failures"] else ""
        lines.append(f"  [{mark}] {gname}{extra}")

    # Timing + alignment table
    timing = report["gates"]["6_timing_and_gaps"]["details"]
    align = report["gates"]["8_cross_topic_alignment"]["details"]
    lines.append("")
    hdr = (
        f"{'Topic':46s} {'N':>5s} {'Hz':>6s} {'min1s':>5s} "
        f"{'p50/p95/max(ms)':>19s} {'>Lim':>4s} {'Dup/O':>5s} {'AlignMax':>9s}"
    )
    lines.append(hdr)
    lines.append("-" * len(hdr))
    for topic in sorted(timing):
        t = timing[topic]
        h = t["header"]
        triple = (
            f"{h['p50_ms']:.1f}/{h['p95_ms']:.1f}/{h['max_ms']:.1f}"
            if h["max_ms"] is not None
            else "-"
        )
        al = align.get(topic)
        al_str = f"{al['max_ms']:.1f}/{al['budget_ms']:.0f}ms" if al and al["max_ms"] is not None else "REF"
        lines.append(
            f"{topic[:46]:46s} {h['count']:5d} {h['hz']:6.1f} {h['min_1s_hz']:5d} "
            f"{triple:>19s} {h['gaps_over_limit']:4d} {h['dup']:2d}/{h['ooo']:<2d} {al_str:>9s}"
        )
        if topic == "/action/joint_states":
            lg = t["log"]
            ltriple = f"{lg['p50_ms']:.1f}/{lg['p95_ms']:.1f}/{lg['max_ms']:.1f}" if lg["max_ms"] is not None else "-"
            lines.append(
                f"{'  └─ /action/joint_states [log_time]':46s} {lg['count']:5d} {lg['hz']:6.1f} {lg['min_1s_hz']:5d} "
                f"{ltriple:>19s} {lg['gaps_over_limit']:4d} {lg['dup']:2d}/{lg['ooo']:<2d} {'-':>9s}"
            )

    # Trajectory continuity summary
    g5 = report["gates"]["5_trajectory_continuity"]["details"]
    act = g5["action"]
    obs = g5["observation"]
    g3 = report["gates"]["3_no_fake_synthesis"]["details"]
    lines.append("")
    lines.append("Action Synthesis & Trajectory Continuity:")
    lines.append(
        f"  synthesized_hold_frames={g3['synthesized_hold_frames']}, "
        f"nan_filled_frames={g3['nan_filled_frames']}, "
        f"homing_frames={g3.get('homing_frames', 0)}, "
        f"action_frame_ids={g3['action_frame_ids']}"
    )
    lines.append(
        f"  /action/joint_states      : sawtooth_1f={act['sawtooth_1f_count']}, "
        f"pulse_2_5f={act['pulse_2_5f_count']}, step_jumps={act['step_jumps_count']}, "
        f"max_step={act['max_single_step_rad']} rad, max_range={g5['action_max_motion_range_rad']} rad"
    )
    lines.append(
        f"  /observation/joint_states : sawtooth_1f={obs['sawtooth_1f_count']}, "
        f"pulse_2_5f={obs['pulse_2_5f_count']}, step_jumps={obs['step_jumps_count']}, "
        f"max_step={obs['max_single_step_rad']} rad, max_range={obs['max_motion_range_rad']} rad"
    )

    # Video bundle table
    vids = report["gates"]["9_video_streams"]["details"]
    lines.append("")
    lines.append("Video Streams:")
    video_list = (report.get("hardware_spec") or {}).get("video_topics") or CAMERA_TOPICS
    for topic in video_list:
        v = vids.get(topic)
        if not v:
            continue
        if v.get("mode") == "embedded_cdr":
            lines.append(
                f"  {topic:48s} embedded frames={v['mcap_frames']} samples={v['decoded_samples']}/{v['checked_samples']}"
            )
        elif v.get("skipped"):
            lines.append(
                f"  {topic:48s} {v.get('expected_frames')} frames ({v.get('kind')}) [decode skipped]"
            )
        else:
            extra = (
                f"rgb_mean={v.get('sample_rgb_mean')}"
                if v.get("kind") == "rgb"
                else f"nonzero%={v.get('sample_depth_nonzero_pct')} max_mm={v.get('sample_depth_max_mm')}"
            )
            lines.append(
                f"  {topic:48s} {v.get('decoded_frames')}/{v.get('expected_frames')} "
                f"{v.get('width')}x{v.get('height')} {v.get('codec')}/{v.get('pix_fmt')} "
                f"{'OK' if v.get('content_ok') else 'FAIL'} {extra}"
            )

    if report["failures"]:
        lines.append("")
        lines.append(f"FAILURES ({len(report['failures'])}):")
        for item in report["failures"]:
            lines.append(f"  - {item}")
    if report["warnings"]:
        lines.append("")
        lines.append(f"WARNINGS ({len(report['warnings'])}):")
        for item in report["warnings"]:
            lines.append(f"  - {item}")
    return "\n".join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("path", nargs="?", type=Path, help="Bundle directory or .mcap path")
    parser.add_argument("--latest", action="store_true", help="Check latest bundle or .mcap in runtime/topic_recordings")
    parser.add_argument("--profile", choices=("auto", "x1l", "x1"), default="auto", help="Robot profile (default: auto)")
    parser.add_argument("--cameras", default="auto", help="Expected camera modules: auto|none|comma-separated subset of head,left_wrist,right_wrist")
    parser.add_argument("--hands", default="auto", help="Expected hand modules: auto|both|left|right|none")
    parser.add_argument("--hand-feedback", choices=("auto", "required", "none"), default="auto", help="Whether /observation/hands/joint_states is required (default: auto)")
    parser.add_argument("--middleware-config", type=Path, default=None, help="Explicit middleware.yaml whose enabled record topics define the expected contract")
    parser.add_argument("--skip-sha256", action="store_true", help="Skip SHA-256 verification of committed bundle files")
    parser.add_argument("--skip-videos", action="store_true", help="Skip PyAV full video frame decode verification")
    parser.add_argument("--sawtooth-rad", type=float, default=0.02, help="Sawtooth reversal threshold in rad (default: 0.02)")
    parser.add_argument("--max-step-rad", type=float, default=0.15, help="Single-step discontinuity limit in rad (default: 0.15)")
    parser.add_argument("--action-gap-ms", type=float, default=40.0, help="/action/joint_states max gap ms (default: 40)")
    parser.add_argument("--obs-gap-ms", type=float, default=40.0, help="/observation/joint_states max gap ms (default: 40)")
    parser.add_argument("--cam-gap-ms", type=float, default=70.0, help="Camera stream max gap ms (default: 70)")
    parser.add_argument("--head-tail-ms", type=float, default=50.0, help="Capture window head/tail gap ms (default: 50)")
    parser.add_argument("--json", action="store_true", help="Print JSON report to stdout")
    parser.add_argument("--json-output", type=Path, help="Write full JSON report to file")
    args = parser.parse_args(argv)

    report = run_qc(
        args.path,
        latest=args.latest or args.path is None,
        profile=args.profile,
        cameras=args.cameras,
        hands=args.hands,
        hand_feedback=args.hand_feedback,
        middleware_config=args.middleware_config,
        verify_sha256=not args.skip_sha256,
        verify_videos=not args.skip_videos,
        sawtooth_rad=args.sawtooth_rad,
        max_step_rad=args.max_step_rad,
        action_gap_ms=args.action_gap_ms,
        obs_gap_ms=args.obs_gap_ms,
        cam_gap_ms=args.cam_gap_ms,
        head_tail_ms=args.head_tail_ms,
    )
    if args.json_output:
        args.json_output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2) if args.json else format_report(report))
    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
