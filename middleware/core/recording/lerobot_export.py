"""Convert recorded ROS CDR MCAP into an official LeRobot v3 dataset.

ROS decoding stays in the middleware interpreter. The official dataset writer runs
in an isolated interpreter (LEROBOT_PYTHON, or .venv-lerobot/bin/python).

Pipeline submodules:
- ``lerobot_export_streams``: Joint/time primitives, clock alignment, grid sync, RGB decode
- ``lerobot_export_ingest``: Capture mode classification, plan resolution, MCAP stream ingestion
- ``lerobot_export_alignment``: Stream projection, causal row alignment, staging manifest builder
- ``lerobot_export_writer``: Isolated LeRobot v3 Parquet + H.264 MP4 dataset writer
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
INSTALL_COMMAND = "./tools/setup_lerobot.sh"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(ROOT / "upload_client") not in sys.path:
    sys.path.insert(0, str(ROOT / "upload_client"))

from middleware.core.recording.export_progress import ExportProgress, progress_path
from middleware.core.recording.lerobot_export_alignment import (
    _AlignedEpisodes,
    _ProjectedStreams,
    _align_and_build_episodes,
    _build_aligned_row,
    _build_export_manifest,
    _resolve_and_project_streams,
)
from middleware.core.recording.lerobot_export_ingest import (
    _CapturePlan,
    _IngestResult,
    _classify_capture_mode,
    _decode_numeric_observation,
    _ingest_mcap_streams,
    _resolve_capture_plan,
)
from middleware.core.recording.lerobot_export_streams import (
    DEFAULT_EXPORT_MAX_AGE_NS,
    HEADER_CLOCK_MAX_LAG_NS,
    HEADER_CLOCK_MAX_LEAD_NS,
    LEGACY_CAPTURE_CAMERA_MAX_AGE_NS,
    _PublishedBody,
    _check_x1_units,
    _intervention_close,
    _joint_indices,
    _project_joint_stream,
    _public_action_event,
    _recording_body,
    apply_source_clock,
    decode_rgb,
    first_complete_body_source,
    header_stamp_ns,
    joint_vector,
    latest_sample,
    preserved_episode,
    required_stream,
    sample_max_age,
    synchronized_episodes,
)
from middleware.core.recording.lerobot_export_writer import (
    _coerce_rgb_ndarray,
    _iter_staging_rgb_frames,
    _normalize_json_value,
    encode_episode_mp4,
    resolve_export_video_threads,
    write_dataset,
)


def _install_command_hint() -> str:
    script = ROOT / "tools/setup_lerobot.sh"
    try:
        if ROOT.resolve() == Path.cwd().resolve():
            return INSTALL_COMMAND
    except OSError:
        pass
    return str(script) if script.is_file() else INSTALL_COMMAND


def writer_python() -> Path:
    explicit = os.environ.get("LEROBOT_PYTHON")
    if explicit:
        return Path(explicit)
    from middleware.core.host_state import resolve_runtime_root

    candidates: list[Path] = []
    venv_dir = os.environ.get("HC_LEROBOT_VENV", "").strip()
    if venv_dir:
        candidates.append(Path(venv_dir) / "bin" / "python")
    root_py = ROOT / ".venv-lerobot/bin/python"
    if root_py not in candidates:
        candidates.append(root_py)
    runtime_py = resolve_runtime_root() / ".venv-lerobot/bin/python"
    if runtime_py not in candidates:
        candidates.append(runtime_py)
    for cand in candidates:
        if cand.is_file():
            return cand
    return candidates[0]


def ensure_export_available() -> str:
    """Cheap dependency check; deliberately does not import torch."""
    executable = writer_python()
    hint = _install_command_hint()
    if not executable.is_file():
        raise RuntimeError(f"LeRobot 导出环境未安装，请运行 {hint}")
    check_env = {
        key: value for key, value in os.environ.items() if key not in ("PYTHONPATH", "PYTHONHOME")
    }
    check = subprocess.run(
        [
            str(executable),
            "-c",
            "import importlib.util; import sys; sys.exit(0 if all(importlib.util.find_spec(x) for x in ('lerobot','av','pyarrow','torch')) else 1)",
        ],
        capture_output=True,
        text=True,
        env=check_env,
    )
    if check.returncode:
        raise RuntimeError(f"LeRobot 导出依赖不完整，请运行 {hint}")
    return str(executable)


def prepare_mcap(
    source: Path,
    staging: Path,
    fps: int,
    task: str,
    robot_type: str,
    progress: ExportProgress | None = None,
    action_sources: list | None = None,
    record_hands: Any = None,
    training_schema: str = "auto",
) -> Path:
    progress = progress or ExportProgress(None)
    progress.update("读取 MCAP", 0, force=True)
    plan = _resolve_capture_plan(source, robot_type, action_sources, record_hands, training_schema)
    ingest, names = _ingest_mcap_streams(source, staging, plan, progress, record_hands)
    projected = _resolve_and_project_streams(plan, ingest, names, training_schema)
    aligned = _align_and_build_episodes(plan, ingest, projected, source, staging, fps, progress)
    manifest = _build_export_manifest(plan, ingest, projected, aligned, task, robot_type, progress)
    path = staging / "manifest.json"
    path.write_text(json.dumps(manifest), encoding="utf-8")
    total_frames = sum(map(len, aligned.episodes))
    progress.update("对齐完成", 30, total_frames, total_frames, "帧", force=True)
    return path


def export_mcap(
    source,
    destination,
    fps: int = 20,
    task: str = "teleoperation",
    robot_type: str = "x1",
    action_sources=None,
    record_hands=None,
    training_schema: str = "auto",
) -> dict:
    executable = ensure_export_available()
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if isinstance(fps, bool) or not isinstance(fps, int) or not 1 <= fps <= 120:
        raise ValueError("fps must be an integer between 1 and 120")
    if destination.exists():
        raise FileExistsError(f"Destination already exists: {destination}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    progress = ExportProgress(progress_path(destination))
    progress.update("等待转换", 0, force=True, reset=True)
    with tempfile.TemporaryDirectory(prefix=".lerobot-staging-", dir=destination.parent) as directory:
        manifest = prepare_mcap(
            source,
            Path(directory),
            fps,
            task,
            robot_type,
            progress,
            action_sources,
            record_hands,
            training_schema,
        )
        staged_dataset = Path(directory) / "dataset"
        writer_env = {
            key: value for key, value in os.environ.items() if key not in ("PYTHONPATH", "PYTHONHOME")
        }
        process = subprocess.run(
            [
                executable,
                str(Path(__file__).resolve()),
                "--write-manifest",
                str(manifest),
                str(staged_dataset),
            ],
            capture_output=True,
            text=True,
            env=writer_env,
        )
        if process.returncode:
            raise RuntimeError("LeRobot writer failed: " + process.stderr[-6000:])
        result = json.loads(process.stdout.strip().splitlines()[-1])
        prepared = json.loads(manifest.read_text())
        if prepared.get("capture_snapshot"):
            from humanoid_upload.capture_plan import validate_lerobot_info
            from humanoid_upload.common import atomic_json, read_json

            snapshot = prepared["capture_snapshot"]
            presence = validate_lerobot_info(snapshot, read_json(staged_dataset / "meta/info.json"))
            atomic_json(
                staged_dataset / "capture-context.json",
                {
                    "schema_version": "hc-capture-context/v1",
                    "recording_id": snapshot["recording_id"],
                    "capture_snapshot": snapshot,
                    "feature_presence": presence,
                },
            )
        from middleware.core.recording.takeover_log import takeover_file

        takeovers = takeover_file(source)
        if takeovers:
            shutil.copyfile(takeovers, staged_dataset / "meta/takeovers.json")
        if destination.exists():
            raise FileExistsError(f"Destination was created during export: {destination}")
        staged_dataset.rename(destination)
        result["path"] = str(destination)
        from middleware.core.recording.artifact_state import atomic_json

        atomic_json(
            destination / ".hc-export-complete.json",
            {"source": str(source), "frames": result["frames"], "complete": True},
        )
        progress.update(
            "转换完成",
            100,
            result["frames"],
            result["frames"],
            "帧",
            state="completed",
            force=True,
        )
        return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("destination")
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--task", default="teleoperation")
    parser.add_argument("--robot-type", default="x1")
    parser.add_argument("--action-sources", default="[]", help="JSON action topic/name/unit/age mappings")
    parser.add_argument(
        "--training-schema",
        choices=("auto", "shared"),
        default="auto",
        help="shared projects historical native X1 into the ordinary ServoJ training schema; unverifiable body labels are masked",
    )
    parser.add_argument(
        "--record-hands",
        metavar="GROUPS",
        help="comma-separated recorded hand groups, or none/left/right/both (default: auto)",
    )
    parser.add_argument("--write-manifest", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        result = (
            write_dataset(Path(args.source), Path(args.destination))
            if args.write_manifest
            else export_mcap(
                args.source,
                args.destination,
                args.fps,
                args.task,
                args.robot_type,
                json.loads(args.action_sources),
                args.record_hands,
                args.training_schema,
            )
        )
        print(json.dumps(result, ensure_ascii=False))
    except Exception as error:
        if not args.write_manifest:
            ExportProgress(progress_path(Path(args.destination).resolve())).update(
                "转换失败", 0, state="error", error=str(error)[-2000:], force=True
            )
        print(str(error), file=sys.stderr)
        return 1
    return 0


__all__ = [
    "DEFAULT_EXPORT_MAX_AGE_NS",
    "HEADER_CLOCK_MAX_LAG_NS",
    "HEADER_CLOCK_MAX_LEAD_NS",
    "INSTALL_COMMAND",
    "LEGACY_CAPTURE_CAMERA_MAX_AGE_NS",
    "ROOT",
    "_AlignedEpisodes",
    "_CapturePlan",
    "_IngestResult",
    "_ProjectedStreams",
    "_PublishedBody",
    "_align_and_build_episodes",
    "_build_aligned_row",
    "_build_export_manifest",
    "_check_x1_units",
    "_classify_capture_mode",
    "_coerce_rgb_ndarray",
    "_decode_numeric_observation",
    "_ingest_mcap_streams",
    "_intervention_close",
    "_iter_staging_rgb_frames",
    "_joint_indices",
    "_normalize_json_value",
    "_project_joint_stream",
    "_public_action_event",
    "_recording_body",
    "_resolve_and_project_streams",
    "_resolve_capture_plan",
    "apply_source_clock",
    "decode_rgb",
    "encode_episode_mp4",
    "ensure_export_available",
    "export_mcap",
    "first_complete_body_source",
    "header_stamp_ns",
    "joint_vector",
    "latest_sample",
    "main",
    "prepare_mcap",
    "preserved_episode",
    "required_stream",
    "resolve_export_video_threads",
    "sample_max_age",
    "synchronized_episodes",
    "write_dataset",
    "writer_python",
]


if __name__ == "__main__":
    raise SystemExit(main())
