"""Isolated LeRobot v3 Parquet + H.264 MP4 dataset writer and teleop_sync metadata serializer."""
from __future__ import annotations

import json
import os
from pathlib import Path
import re
import shutil
import tempfile
from typing import Any

from middleware.core.recording.export_progress import ExportProgress
from middleware.core.recording.lerobot_export_streams import (
    DEFAULT_EXPORT_MAX_AGE_NS,
    LEGACY_CAPTURE_CAMERA_MAX_AGE_NS,
)
from middleware.core.recording.recording_time import JOINT_TIMESTAMP_POLICY, NSEC


def _normalize_json_value(value: Any) -> Any:
    """Recursively normalize nested tuples/dicts/lists without a JSON roundtrip."""
    if isinstance(value, dict):
        return {key: _normalize_json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_normalize_json_value(item) for item in value]
    return value


def _available_cpu_count(cpu_count: int | None = None) -> int:
    """Return process-usable logical CPU count, honoring sched_getaffinity before os.cpu_count."""
    if cpu_count is not None:
        return max(1, int(cpu_count))
    if hasattr(os, "sched_getaffinity"):
        try:
            affinity = os.sched_getaffinity(0)
            if affinity:
                return max(1, len(affinity))
        except OSError:
            pass
    return max(1, int(os.cpu_count() or 2))


def resolve_export_video_threads(cpu_count: int | None = None) -> int:
    """Return bounded libx264 thread count for offline LeRobot MP4 export."""
    cores = _available_cpu_count(cpu_count)
    raw = os.environ.get("HC_LEROBOT_ENCODE_THREADS") or os.environ.get("HC_VIDEO_ENCODE_THREADS")
    if raw is not None and str(raw).strip() != "":
        try:
            parsed = int(raw)
            if parsed > 0:
                return min(cores, parsed)
        except (TypeError, ValueError):
            pass
    return min(4, max(1, cores // 2))


def _iter_staging_rgb_frames(paths: list[str]):
    """Stream RGB uint8 frames from staging PNG paths with a 1-entry cache."""
    import numpy as np
    from PIL import Image

    cached_path: str | None = None
    cached_array: Any = None
    for path in paths:
        if path != cached_path:
            with Image.open(path) as image:
                cached_array = np.ascontiguousarray(image.convert("RGB"))
            cached_path = path
        yield cached_array


def _coerce_rgb_ndarray(item: Any):
    import numpy as np
    from PIL import Image

    if isinstance(item, np.ndarray):
        arr = item
    elif isinstance(item, (Path, str)):
        with Image.open(item) as image:
            arr = np.asarray(image.convert("RGB"))
    elif isinstance(item, Image.Image):
        arr = np.asarray(item.convert("RGB"))
    else:
        arr = np.asarray(item)
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError(f"Expected RGB (H, W, 3) frame, got shape {arr.shape}")
    if arr.dtype != np.uint8:
        arr = arr.astype(np.uint8, copy=False)
    return np.ascontiguousarray(arr)


def encode_episode_mp4(
    image_source: Any,
    destination: Path,
    fps: int,
    on_frame=None,
    *,
    total_frames: int | None = None,
    thread_count: int | None = None,
) -> None:
    """Encode exact frame-grid timestamps, without B-frame DTS reordering.

    LeRobot 0.4.3 concatenates episode MP4s using stream copy. Its default
    H.264 B-frame delay produces overlapping DTS at very short boundaries.
    Each independent episode here starts at PTS=DTS=0, has no reorder delay,
    and every packet lasts exactly one frame. No frames are padded or dropped.
    """
    import av
    from fractions import Fraction
    from PIL import Image

    if isinstance(image_source, (Path, str)):
        image_dir = Path(image_source)
        files = sorted(image_dir.glob("frame-*.png"))
        if not files:
            raise ValueError(f"No episode images in {image_dir}")
        frame_total = len(files)

        def _iter_dir():
            for filename in files:
                with Image.open(filename) as image:
                    yield image.convert("RGB")

        frames_iter = _iter_dir()
    else:
        frames_iter = iter(image_source)
        frame_total = total_frames

    resolved_threads = (
        max(1, int(thread_count))
        if thread_count is not None
        else resolve_export_video_threads()
    )

    output = None
    stream = None
    width = height = 0
    count = 0
    try:
        for index, raw_frame in enumerate(frames_iter):
            arr = _coerce_rgb_ndarray(raw_frame)
            frame_h, frame_w = int(arr.shape[0]), int(arr.shape[1])
            if output is None:
                width, height = frame_w, frame_h
                destination.parent.mkdir(parents=True, exist_ok=True)
                output = av.open(str(destination), "w", options={"movflags": "faststart"})
                stream = output.add_stream(
                    "libx264",
                    rate=fps,
                    options={"bf": "0", "preset": "fast", "crf": "23", "tune": "zerolatency"},
                )
                stream.width, stream.height = width, height
                stream.pix_fmt = "yuv420p" if width % 2 == 0 and height % 2 == 0 else "yuv444p"
                stream.codec_context.max_b_frames = 0
                stream.codec_context.thread_count = resolved_threads
                stream.codec_context.gop_size = fps
                stream.codec_context.time_base = Fraction(1, fps)
            elif (frame_w, frame_h) != (width, height):
                raise ValueError("Camera dimensions changed within an episode")

            frame = av.VideoFrame.from_ndarray(arr, format="rgb24")
            frame.pts, frame.time_base = index, Fraction(1, fps)
            for packet in stream.encode(frame):
                packet.duration = 1
                output.mux(packet)
            count = index + 1
            if on_frame is not None:
                on_frame(count, frame_total if frame_total is not None else count)

        if output is None or stream is None or count == 0:
            raise ValueError("No episode frames provided for MP4 encoding")

        for packet in stream.encode():
            packet.duration = 1
            output.mux(packet)
    finally:
        if output is not None:
            output.close()


def write_dataset(manifest_path: Path, destination: Path) -> dict:
    import numpy as np
    from PIL import Image
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    manifest = json.loads(manifest_path.read_text())
    progress = ExportProgress(Path(manifest["progress_path"]) if manifest.get("progress_path") else None)
    total_frames = sum(map(len, manifest["episodes"]))
    total_videos = len(manifest["episodes"]) * len(manifest["dimensions"])
    written_frames = encoded_videos = 0

    def work_percent():
        return 30 + 35 * written_frames / max(1, total_frames) + 30 * encoded_videos / max(1, total_videos)

    joint_names = {
        "observation.state": manifest["joint_names"],
        "action": manifest.get("action_joint_names", manifest["joint_names"]),
    }
    features = {
        key: {"dtype": "float32", "shape": (len(names),), "names": names}
        for key, names in joint_names.items()
    }
    for key in joint_names:
        if key in manifest.get("joint_units", {}):
            features[key]["units"] = manifest["joint_units"][key]
        if manifest.get("grip_contract_version"):
            features[key]["hc.grip_contract_version"] = manifest["grip_contract_version"]
            if key == "observation.state":
                features[key]["hc.grip_state_semantics"] = "previous_command_target"
                if manifest.get("public_action_schema"):
                    topics = set(manifest["binary_hand_sources"][key].values())
                    if len(topics) == 1:
                        features[key]["hc.grip_state_topic"] = topics.pop()
        if manifest.get("binary_hand_sources"):
            features[key]["hc.hand_semantics"] = {
                group: "binary_grasp"
                for group in manifest.get(
                    "binary_hand_groups",
                    [name.removesuffix("_grip") + "_hand" for name in manifest["binary_hand_sources"][key]],
                )
            }
    public_actions = manifest.get("public_action_schema")
    if public_actions:
        features["action"]["hc.public_servo_actions"] = public_actions
    shared_training = "live_camera_keys" in manifest
    for key, names in manifest.get("numeric_names", {}).items():
        features[key] = {"dtype": "float32", "shape": (len(names),), "names": names}
    for key, shape in manifest["dimensions"].items():
        features[key] = {"dtype": "video", "shape": tuple(shape), "names": ["height", "width", "channels"]}
    if not shared_training:
        features["observation.source_time"] = {
            "dtype": "float64",
            "shape": (len(manifest["source_keys"]),),
            "names": manifest["source_keys"],
        }
        features["observation.recording_time"] = {
            "dtype": "float64",
            "shape": (1,),
            "names": ["seconds_since_first_log_time"],
        }
    if manifest.get("correction") or manifest.get("session"):
        features["intervention"] = {"dtype": "bool", "shape": (1,), "names": ["human_action"]}
    if manifest.get("correction") or manifest.get("action_axis_validity"):
        features["action.valid"] = {
            "dtype": "bool",
            "shape": (len(joint_names["action"]),),
            "names": joint_names["action"],
        }
    if manifest.get("state_axis_validity"):
        features["observation.state_valid"] = {
            "dtype": "bool",
            "shape": (len(joint_names["observation.state"]),),
            "names": joint_names["observation.state"],
        }
    live_fields = {}
    if manifest.get("binary_hand_sources") or manifest.get("hc_motion_capture_contract"):
        live_fields = {
            "observation.state_time_ns": joint_names["observation.state"],
            "action.source_time_ns": joint_names["action"],
        }
    if "live_camera_keys" in manifest:
        live_fields = {
            "observation.timestamp_ns": ["ros_epoch"],
            "observation.source_timestamp_ns": manifest.get("live_source_keys", manifest["source_keys"]),
            "observation.state_time_ns": joint_names["observation.state"],
            "action.source_time_ns": joint_names["action"],
        }
        if manifest["live_camera_keys"]:
            live_fields["observation.camera_time_ns"] = manifest["live_camera_keys"]
    for field, axes in live_fields.items():
        features[field] = {"dtype": "int64", "shape": (len(axes),), "names": axes}
    if not shared_training and "sync_audit" in manifest:
        for field in ("source_available", "source_valid", "source_age"):
            features["observation." + field] = {
                "dtype": "float32",
                "shape": (len(manifest["source_keys"]),),
                "names": manifest["source_keys"],
            }
    if manifest.get("capture_snapshot"):
        from humanoid_upload.capture_plan import LEROBOT_GENERATED_FEATURES, validate_lerobot_info

        snapshot = manifest["capture_snapshot"]
        for name, declaration in snapshot["output"]["features"].items():
            source = snapshot["effective_adapter"]["feature_sources"].get(name, name)
            if source in features and features[source]["dtype"] in ("float32", "float64"):
                if declaration["dtype"] in ("float32", "float64"):
                    features[source]["dtype"] = declaration["dtype"]
                if declaration.get("units"):
                    features[source]["units"] = declaration["units"]
        validate_lerobot_info(
            manifest["capture_snapshot"],
            {
                "fps": manifest["fps"],
                "codebase_version": "v3.0",
                "features": {**LEROBOT_GENERATED_FEATURES, **_normalize_json_value(features)},
            },
        )
    repo_id = "local/" + re.sub("[^a-zA-Z0-9_-]", "_", destination.name)

    class TeleopLeRobotDataset(LeRobotDataset):
        def add_frame(self, frame: dict, *, video_paths: dict[str, str] | None = None) -> None:
            if video_paths is None:
                return super().add_frame(frame)
            from lerobot.datasets.utils import DEFAULT_FEATURES, validate_frame

            for name in frame:
                if hasattr(frame[name], "numpy") and not isinstance(frame[name], np.ndarray):
                    frame[name] = frame[name].numpy()
            non_video_features = {
                k: v for k, v in self.features.items() if k not in video_paths and k not in DEFAULT_FEATURES
            }
            validate_frame(frame, non_video_features)
            validated = getattr(self, "_validated_video_paths", None)
            if validated is None:
                validated = {}
                self._validated_video_paths = validated
            for key, path in video_paths.items():
                if key not in self.features or self.features[key]["dtype"] not in ("image", "video"):
                    raise ValueError(f"Unexpected video feature: {key}")
                cache_key = (key, str(path))
                if cache_key not in validated:
                    expected_shape = tuple(self.features[key]["shape"])
                    with Image.open(path) as img:
                        img_w, img_h = img.size
                    actual_shape = (img_h, img_w, 3)
                    if actual_shape != expected_shape:
                        raise ValueError(
                            f"Feature '{key}' shape mismatch: expected {expected_shape}, got {actual_shape}"
                        )
                    validated[cache_key] = actual_shape
            if self.episode_buffer is None:
                self.episode_buffer = self.create_episode_buffer()
            episode_index = self.episode_buffer["episode_index"]
            frame_index = self.episode_buffer["size"]
            timestamp = frame.pop("timestamp") if "timestamp" in frame else frame_index / self.fps
            self.episode_buffer["frame_index"].append(frame_index)
            self.episode_buffer["timestamp"].append(timestamp)
            self.episode_buffer["task"].append(frame.pop("task"))
            for key in frame:
                self.episode_buffer[key].append(frame[key])
            ep_videos = getattr(self, "_episode_video_paths", None)
            if ep_videos is None:
                ep_videos = {}
                self._episode_video_paths = ep_videos
            for key, path in video_paths.items():
                path_str = str(path)
                self.episode_buffer[key].append(path_str)
                ep_videos.setdefault((episode_index, key), []).append(path_str)
            self.episode_buffer["size"] += 1

        def _encode_temporary_episode_video(self, video_key, episode_index):
            nonlocal encoded_videos
            progress.update("编码视频", work_percent(), encoded_videos, total_videos, "路视频", force=True)
            temp_path = Path(tempfile.mkdtemp(dir=self.root)) / f"{video_key}_{episode_index:03d}.mp4"

            def encoded_frame(current, total):
                progress.update(
                    f"编码视频 {encoded_videos + 1}/{total_videos}",
                    work_percent() + 30 * current / max(1, total) / max(1, total_videos),
                    current,
                    total,
                    "帧",
                )

            ep_videos = getattr(self, "_episode_video_paths", None)
            paths = ep_videos.pop((episode_index, video_key), None) if ep_videos is not None else None
            if paths is not None:
                encode_episode_mp4(
                    _iter_staging_rgb_frames(paths),
                    temp_path,
                    self.fps,
                    encoded_frame,
                    total_frames=len(paths),
                )
            else:
                image_dir = self._get_image_file_dir(episode_index, video_key)
                encode_episode_mp4(image_dir, temp_path, self.fps, encoded_frame)
                shutil.rmtree(image_dir)
            encoded_videos += 1
            progress.update("合并视频", work_percent(), encoded_videos, total_videos, "路视频", force=True)
            return temp_path

    dataset = TeleopLeRobotDataset.create(
        repo_id=repo_id,
        root=destination,
        fps=manifest["fps"],
        robot_type=manifest["robot_type"],
        features=features,
        use_videos=True,
        vcodec="h264",
        video_backend="pyav",
    )
    body_action_counts = {}
    grip_counts = {}
    if shared_training:
        save_metadata = dataset.meta.save_episode

        def save_shared_metadata(episode_index, episode_length, episode_tasks, episode_stats, episode_metadata):
            if "first_complete_body_source_ns" in manifest.get("sync_audit", {}):
                from lerobot.datasets.compute_stats import get_feature_stats

                rows = manifest["episodes"][episode_index]
                action_axes = (
                    joint_names["action"]
                    if public_actions
                    else manifest["robot_api_info"]["recording"]["body"]["model_names"]
                )
                grip_names = manifest.get("nullable_logical_grips", ())
                for feature, names in joint_names.items():
                    columns = list(dict.fromkeys([*(action_axes if feature == "action" else ()), *grip_names]))
                    if not columns:
                        continue
                    matrix = np.asarray([row["values"][feature] for row in rows], dtype=np.float32)
                    stats = episode_stats[feature]
                    for name in columns:
                        i = names.index(name)
                        column = matrix[:, i]
                        finite = column[np.isfinite(column)]
                        if name in grip_names:
                            grip_counts.setdefault(feature, {})[name] = len(finite)
                        else:
                            body_action_counts[name] = len(finite)
                        if len(finite) == len(column):
                            continue
                        valid_stats = (
                            get_feature_stats(finite[:, None], axis=0, keepdims=False) if len(finite) else {}
                        )
                        for key, value in stats.items():
                            if key != "count":
                                value[i] = valid_stats[key][0] if len(finite) else float(key == "std")
            for stats in episode_stats.values():
                for key in ("min", "max"):
                    stats[key] = np.asarray(stats[key], dtype=np.float64)
            return save_metadata(episode_index, episode_length, episode_tasks, episode_stats, episode_metadata)

        dataset.meta.save_episode = save_shared_metadata
    for episode in manifest["episodes"]:
        for row in episode:
            frame = {"task": manifest["task"]}
            video_paths = {}
            for key, value in row["values"].items():
                if key in manifest["dimensions"]:
                    video_paths[key] = value
                else:
                    frame[key] = np.asarray(value, dtype=features[key]["dtype"])
            if not shared_training:
                frame["observation.source_time"] = np.asarray(row["source_times"], dtype=np.float64)
                frame["observation.recording_time"] = np.asarray([row["grid_time"]], dtype=np.float64)
            if manifest.get("correction") or manifest.get("session"):
                frame["intervention"] = np.asarray(
                    [True if manifest.get("correction") else row["intervention"]], dtype=bool
                )
            if manifest.get("correction") or manifest.get("action_axis_validity"):
                frame["action.valid"] = np.asarray(row["action_valid"], dtype=bool)
            if manifest.get("state_axis_validity"):
                frame["observation.state_valid"] = np.asarray(row["state_valid"], dtype=bool)
            if not shared_training and "sync_audit" in manifest:
                for field in ("source_available", "source_valid", "source_age"):
                    frame["observation." + field] = np.asarray(row[field], dtype=np.float32)
            for field in live_fields:
                frame[field] = np.asarray(row[field], dtype=features[field]["dtype"])
            dataset.add_frame(frame, video_paths=video_paths)
            written_frames += 1
            progress.update("写入样本", work_percent(), written_frames, total_frames, "帧")
        # The official parallel worker bypasses our per-episode encoder override.
        dataset.save_episode(parallel_encoding=False)
    progress.update("整理元数据", 95, force=True)
    dataset.finalize()
    loaded = LeRobotDataset(repo_id, root=destination, video_backend="pyav")
    if len(loaded) != sum(map(len, manifest["episodes"])):
        raise RuntimeError("Official LeRobot loader frame count mismatch")
    progress.update("校验数据集", 96, force=True)
    offset = 0
    for episode in manifest["episodes"]:
        loaded[offset]
        loaded[offset + len(episode) - 1]
        offset += len(episode)
        progress.update("校验数据集", 96 + 3 * offset / max(1, total_frames), offset, total_frames, "帧")
    synchronization = {
        key: manifest[key] for key in ("source_topics", "origin_log_time_ns", "source_keys", "joint_names")
    }
    if manifest.get("binary_hand_sources"):
        synchronization["binary_hand_sources"] = manifest["binary_hand_sources"]
        synchronization["binary_grasp"] = dict(
            unit="1",
            open=0,
            closed=1,
            state=(
                "previous_command_target"
                if manifest.get("grip_contract_version")
                else "observed aperture or measured posture"
            ),
            action="published target",
        )
    if "robot_api_info" in manifest:
        synchronization["robot_api_info"] = manifest["robot_api_info"]
    synchronization["action_joint_names"] = joint_names["action"]
    synchronization["action_sources"] = manifest.get("action_sources", [])
    synchronization["action_semantics"] = manifest.get("action_semantics", "upstream_command_not_execution")
    if manifest.get("state_axis_validity"):
        synchronization["state_axis_validity"] = (
            "observation.state_valid follows observation.state names; false for absent, NaN or stale axes; "
            "numeric placeholders hold the last measured position or zero before its first sample"
        )
    synchronization["action_axis_validity"] = bool(manifest.get("action_axis_validity"))
    synchronization["joint_alignment"] = (
        "observation.state uses feedback joints; action uses commanded joints; ordered by joint name, "
        "no feedback substituted for absent commands"
    )
    synchronization["task"] = manifest["task"]
    synchronization["source_frame_ids"] = manifest.get("source_frame_ids", {})
    synchronization["sync_audit"] = manifest.get("sync_audit", {})
    synchronization["missing_policy"] = (
        "all sources: hold last observed value when stale, source_valid=0; before first sample use zero numeric/"
        "black image placeholders with source_available=0, source_valid=0 and source_time/source_age=-1; no future samples used"
    )
    synchronization["auxiliary_policy"] = (
        "causal last observed value; never gates row selection; source_available=0 and value=0/source_time=-1/"
        "source_age=-1 before first sample; source_valid=0 when missing or stale; stale velocity is not asserted to remain active"
    )
    synchronization.update({
        "clock": (
            "per stream: ROS header stamp when every message has a unique stamp within -20 ms..+2 s of its "
            "MCAP log_time, otherwise MCAP log_time (wall receive time); see sync_audit.source_clocks"
        ),
        "selection": (
            "one recording is one episode, full MCAP log_time span on fixed FPS grid; causal last sample, "
            "no rows deleted for missing/stale values"
        ),
        "state_action_max_age_seconds": manifest.get("joint_max_age_ns", DEFAULT_EXPORT_MAX_AGE_NS) / NSEC,
        "camera_max_age_seconds": manifest.get("camera_max_age_ns", LEGACY_CAPTURE_CAMERA_MAX_AGE_NS) / NSEC,
        "source_mcap_preserved": True,
        "images": "H.264 MP4 with no B frames, CRF 23; short episodes stream-concatenated without padding or dropping frames",
        "joint_position_units": "source ROS JointState units (revolute radians, prismatic meters)",
    })
    if "live_camera_keys" in manifest:
        synchronization.update(
            clock="per sample: plausible ROS header stamp, otherwise MCAP receive time",
            grid="integer ROS epoch, nearest nanosecond (half up)",
            timestamp_units="absolute ROS nanoseconds; missing source=-1",
            missing_policy="last finite value and source stamp per axis; before first use zero and -1; validity masks mark missing/stale axes",
            auxiliary_policy="training columns follow the recorded body, optional selected hands, explicit extra action sources and declared RGB cameras",
        )
    if "first_complete_body_source_ns" in manifest.get("sync_audit", {}):
        synchronization["body_action_valid_counts"] = body_action_counts
        synchronization["body_action_statistics"] = (
            "finite body actions only; undefined statistics for axes with "
            "zero valid samples use std=1 and zero for other statistics"
        )
        synchronization.update(
            selection=(
                "ROS-epoch grid after first body state/action values and all selected camera frames; "
                "startup offsets reported in sync_audit; all subsequent grid ticks retained"
            ),
            missing_policy=(
                "body state retains its last measured value; missing or stale body actions are NaN "
                "with action.valid=false and their last observed source time; optional sources retain their own missing policy"
            ),
        )
    if manifest.get("nullable_logical_grips"):
        synchronization["logical_grip_valid_counts"] = grip_counts
        synchronization["logical_grip_statistics"] = (
            "finite binary values only; zero valid samples use std=1 and zero for other statistics"
        )
        synchronization["state_axis_validity"] = (
            "body state holds its last measured position; selected logical grip "
            "states use NaN for unknown, invalid or stale values"
        )
        synchronization["missing_policy"] += (
            "; selected logical grip state and action fields use NaN/false for "
            "unknown, invalid or stale values with the last real bit timestamp or -1"
        )
    if manifest.get("sync_audit", {}).get("joint_timestamp_policy") == JOINT_TIMESTAMP_POLICY:
        synchronization["clock"] = (
            "joint streams retain positive ROS header stamps, including delayed samples; "
            "unstamped joints use receipt time; negative and more than 20 ms future stamps "
            "are discarded. Cameras use plausible header stamps or receipt time."
        )
    if manifest.get("capture_snapshot"):
        synchronization.update(
            clock="MCAP log_time (wall receive time), preserved for all snapshot streams",
            selection="original state log_time samples, original frame count and frequency",
            missing_policy="absent optional streams remain absent; unsupported per-frame gaps stop export",
            auxiliary_policy="actual causal samples only; no numeric or image placeholders",
        )
    if manifest.get("hc_motion_capture_contract"):
        synchronization.update(
            hc_motion_capture_contract=manifest["hc_motion_capture_contract"],
            logical_grip_topic=manifest["motion_grip_topic"],
            clock="state MCAP log_time for frames; original ROS headers in state_time_ns and action.source_time_ns",
            selection="original state log_time samples; every declared joint requires a causal source within 30 ms",
            missing_policy="missing or stale required body or logical grip evidence rejects conversion; raw MCAP retained",
        )
    if manifest.get("correction"):
        synchronization.update(
            correction=manifest["correction"],
            initial_observations=manifest["initial_observations"],
            clock="MCAP log_time equals original source header or final HC send time; receive provenance retained in source",
            selection="one correction identity; continuous valid subepisodes split at gaps; recording_time preserves original offsets",
            intervention_semantics="true means human action, not success; outcome unknown",
        )
    if manifest.get("session"):
        synchronization.update(
            session=manifest["session"],
            intervention_semantics="true during human-control intervals; false outside; not a success label",
        )
    if public_actions:
        synchronization.update({
            "hc.public_servo_actions": public_actions,
            "public_action_valid_counts": {**body_action_counts, **grip_counts.get("action", {})},
            "selection": "ROS-epoch grid after complete measured body state and selected cameras",
            "action_selection": "latest selected public Servo event per axis at or before the epoch tick within the joint freshness limit",
            "action_clock": "positive ROS header or MCAP log_time if unstamped",
            "joint_alignment": "observation.state follows the measured layout; action follows public command axes and pose components",
            "missing_policy": "absent or stale public action is NaN/false/-1; state and cameras use their declared causal policies",
            "auxiliary_policy": "selected logical hand states and declared RGB cameras use their recorded observations",
        })
    if public_events := manifest.get("public_servo_actions"):
        filename = public_events["file"]
        shutil.copyfile(manifest_path.parent / filename, destination / "meta" / filename)
        synchronization["public_servo_actions"] = public_events
    (destination / "meta" / "teleop_sync.json").write_text(
        json.dumps(synchronization, ensure_ascii=False, indent=2)
    )
    return {
        "path": str(destination),
        "format": "lerobot",
        "frames": len(loaded),
        "episodes": len(manifest["episodes"]),
        "fps": manifest["fps"],
        "cameras": list(manifest["dimensions"]),
        "episode_lengths": [len(episode) for episode in manifest["episodes"]],
        "image_storage": "mp4_h264",
        "sync_audit": manifest.get("sync_audit", {}),
    }
