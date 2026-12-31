"""Stream projection, causal row alignment, episode assembly, and staging manifest generation."""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

from middleware.core.recording.export_progress import ExportProgress
from middleware.core.recording.lerobot_export_ingest import _CapturePlan, _IngestResult
from middleware.core.recording.lerobot_export_streams import (
    LEGACY_CAPTURE_CAMERA_MAX_AGE_NS,
    _check_x1_units,
    _joint_indices,
    _project_joint_stream,
    apply_source_clock,
    first_complete_body_source,
    joint_vector,
    latest_sample,
    preserved_episode,
    required_stream,
    sample_max_age,
    synchronized_episodes,
)
from middleware.core.recording.recording_grips import HAND_COMMANDS, RecordingGrips
from middleware.core.recording.recording_time import CAMERA_MAX_AGE_NS, JOINT_TIMESTAMP_POLICY
from middleware.core.recording.servo_training import SCHEMA as PUBLIC_ACTION_SCHEMA
from middleware.core.recording.x1_recording import X1_BODY_JOINTS


@dataclass
class _ProjectedStreams:
    live_recording: dict[str, Any] | None
    names: list[str]
    action_names: list[str]
    output_names: list[str]
    output_order: tuple[int, ...] | None
    action_sources: list[dict[str, Any]]
    extra_keys: dict[str, str]
    source_clocks: dict[str, str]
    strict_joint_clock: bool
    canonical_x1: bool
    fixed_body: bool
    use_public: bool
    use_wire: bool
    wire_actions_present: bool
    original_actions: Any
    historical_labels: Any
    motion_times: dict[int, tuple[Any, Any]]
    axis_source_times: dict[str, list]
    action_axis_samples: list
    state_axis_samples: list
    extra_axis_samples: dict[str, list]
    partial_action: bool
    grips: RecordingGrips | None


@dataclass
class _AlignedEpisodes:
    fps: int
    origin: int | None
    keys: list[str]
    episodes: list[list[dict[str, Any]]]
    audit: dict[str, Any]
    live_camera_keys: list[str]
    live_source_keys: list[str]


def _resolve_and_project_streams(
    plan: _CapturePlan,
    ingest: _IngestResult,
    names: list[str] | None,
    training_schema: str,
) -> _ProjectedStreams:
    from .recording_action_labels import PROVENANCE_TOPIC

    session = ingest.session
    correction = ingest.correction
    live_recording = plan.live_recording
    if session or correction:
        if training_schema == "shared":
            raise ValueError("Shared training projection requires an ordinary recording")
        live_recording = None

    wire_actions = ingest.raw_cameras.pop("published", [])
    wire_headers = ingest.header_stamps.pop("published", [])
    ingest.source_topics.pop("published", None)
    public_actions = ingest.raw_cameras.pop("public_command", [])
    public_headers = ingest.header_stamps.pop("public_command", [])
    ingest.source_topics.pop("public_command", None)

    use_public = bool(live_recording and public_actions)
    use_wire = bool(
        live_recording
        and plan.ordinary_x1
        and not plan.public_state
        and (
            plan.published_topic in ingest.topics
            or wire_actions
            or (not plan.historical and PROVENANCE_TOPIC in ingest.topics)
        )
    )
    historical_labels = None
    if plan.historical:
        label_samples = ingest.raw_cameras.get("action", ingest.label_log)
        label_headers = ingest.header_stamps.get("action", ingest.label_headers)
        historical_labels = plan.historical_labels_cls(
            label_samples, label_headers, plan.origin_index, apply_source_clock
        )

    if plan.event_grid is not None:
        if not names:
            raise ValueError("No measured observation.state joints in the public Servo recording")
        if live_recording is None:
            live_recording = {
                "body": {"model_names": names},
                "cameras": [
                    {"feature": key, "topic": ingest.source_topics[key]}
                    for key in sorted(ingest.dimensions)
                ],
            }
    elif use_public:
        ingest.raw_cameras["action"], ingest.header_stamps["action"] = public_actions, public_headers
        ingest.source_topics["action"] = plan.public_command_topic
    elif use_wire:
        ingest.raw_cameras["action"], ingest.header_stamps["action"] = wire_actions, wire_headers
        ingest.source_topics["action"] = plan.published_topic
    elif plan.historical:
        ingest.raw_cameras["action"], ingest.header_stamps["action"] = historical_labels.published(
            label_samples, label_headers
        )
        ingest.source_topics["action"] = "/action/joint_states"
    elif live_recording and (plan.public_state or plan.public_command_topic in ingest.topics):
        ingest.raw_cameras["action"], ingest.header_stamps["action"] = [], []
        ingest.source_topics["action"] = plan.public_command_topic
    elif live_recording:
        ingest.raw_cameras.setdefault("action", [])
        ingest.source_topics.setdefault("action", "/action/joint_states")

    strict_joint_clock = bool(
        live_recording
        and live_recording.get("timing", {}).get("joint_timestamp_policy") == JOINT_TIMESTAMP_POLICY
    )
    original_actions = ingest.raw_cameras.get("action", ())
    source_clocks: dict[str, str] = {}
    for collection in (
        () if correction or plan.snapshot or plan.motion else (ingest.streams, ingest.raw_cameras)
    ):
        for key in list(collection):
            source_clocks[key], collection[key] = apply_source_clock(
                collection[key],
                ingest.header_stamps.get(key, []),
                live=live_recording is not None,
                joint=strict_joint_clock and collection is ingest.raw_cameras,
            )

    if plan.snapshot:
        topic_by_numeric = {key: topic for topic, key in plan.numeric_topics.items()}
        feature_sources = plan.snapshot["effective_adapter"]["feature_sources"]
        for name, declaration in plan.snapshot["output"]["features"].items():
            key = feature_sources.get(name, name)
            topic = topic_by_numeric.get(key)
            if (
                topic
                and declaration.get("required", True)
                and declaration.get("missing") == "presence_and_validity"
            ):
                ingest.streams.setdefault(key, [])
                ingest.numeric_names.setdefault(key, list(declaration.get("names") or []))
                ingest.source_topics.setdefault(key, topic)

    motion_times: dict[int, tuple[Any, Any]] = {}
    if plan.motion:
        names = plan.motion.state_names
        for log_ns, state, action, state_stamps, action_stamps in plan.motion.rows_with_sources():
            ingest.raw_cameras.setdefault("observation.state", []).append(
                (log_ns, SimpleNamespace(name=names, position=state))
            )
            ingest.raw_cameras.setdefault("action", []).append(
                (log_ns, SimpleNamespace(name=plan.motion.action_names, position=action))
            )
            motion_times[log_ns] = (state_stamps, action_stamps)
        ingest.source_topics.update({
            "observation.state": plan.motion.state_topic,
            "action": plan.motion.action_topic,
        })
        source_clocks.update({
            "observation.state": "state log_time rows, measured ROS header per axis",
            "action": "latest causal published target ROS header per axis",
        })

    if live_recording is None and (not names or not ingest.raw_cameras.get("action")):
        raise ValueError(
            "LeRobot requires recorded /observation/joint_states and /action/joint_states; missing grid samples are explicitly masked"
        )

    tagged_x1 = (plan.metadata.get("profile_id") or plan.metadata.get("robot_name")) == "x1"
    observed_state_names = set(names or ())
    native_x1 = plan.profile == "x1" and (
        set(X1_BODY_JOINTS[:14]).issubset(observed_state_names)
        or (tagged_x1 and not set(X1_BODY_JOINTS).isdisjoint(observed_state_names))
    )
    if plan.historical and not native_x1:
        raise ValueError(
            "Historical shared projection requires native X1 model joint names on /observation/joint_states"
        )
    canonical_x1 = (
        plan.ordinary_x1
        and native_x1
        and not (plan.event_training or plan.public_state or session or correction)
    )
    fixed_body = live_recording is not None or canonical_x1

    grips = ingest.grips
    if grips and not fixed_body and not grips.logical_topic:
        if plan.requested_hands and plan.ordinary and not (session or correction):
            raise ValueError("Unable to identify a native X1 hand layout in this recording")
        grips = None

    action_sources = list(plan.action_sources)
    extra_keys = dict(plan.extra_keys)
    if not plan.event_training and (fixed_body or plan.logical_topic) and plan.mapped_hands:
        for topic in HAND_COMMANDS.keys() & plan.action_map.keys():
            key = extra_keys.pop(topic)
            ingest.raw_cameras.pop(key, None)
            source_clocks.pop(key, None)
            ingest.source_topics.pop(key, None)
        action_sources = [source for source in action_sources if source["topic"] not in HAND_COMMANDS]
    if grips:
        grips.finish(
            lambda samples, headers: apply_source_clock(
                samples,
                headers,
                live=bool(grips.logical_topic or live_recording),
                joint=bool(grips.logical_topic or strict_joint_clock),
            )
        )

    extra_names = [name for item in action_sources for name in item["names"]]
    frozen = (
        {"observation.state": plan.motion.state_names, "action": plan.motion.action_names}
        if plan.motion
        else {}
    )
    frozen_mask = False
    if plan.snapshot:
        feature_sources = plan.snapshot["effective_adapter"]["feature_sources"]
        for feature, declaration in plan.snapshot["output"]["features"].items():
            key = feature_sources.get(feature, feature)
            if key == "action.valid":
                frozen_mask = True
            if key in ("action", "observation.state") and declaration.get("names"):
                if native_x1 and not plan.motion:
                    _check_x1_units(key, declaration, action_sources)
                frozen[key] = list(declaration["names"])

    if fixed_body:
        names = list(live_recording["body"]["model_names"] if live_recording else X1_BODY_JOINTS)
        action_names = list(plan.event_grid.names) if plan.event_training else names
    else:
        names = frozen.get("observation.state", names)
        if "action" in frozen:
            if not set(extra_names).issubset(frozen["action"]):
                raise ValueError("configured action sources are outside the frozen action feature")
            action_names = [name for name in frozen["action"] if name not in extra_names]
        else:
            observed = dict.fromkeys(
                name
                for _, msg in ingest.raw_cameras["action"]
                for name, value in zip(msg.name, msg.position)
                if not correction or not math.isnan(value)
            )
            if not observed:
                raise ValueError("Action has no commanded joint positions")
            state_set = set(names)
            action_names = [name for name in names if name in observed]
            action_names.extend(name for name in observed if name not in state_set)

    combined_names = action_names + extra_names
    if len(set(combined_names)) != len(combined_names):
        raise ValueError("action source joint names overlap")
    output_names = frozen.get("action", combined_names)
    output_order = (
        _joint_indices(tuple(combined_names), tuple(output_names))
        if combined_names != output_names
        else None
    )

    axis_source_times = (
        {key: [] for key in ("observation.state", "action", *extra_keys.values())}
        if live_recording or grips
        else {}
    )
    missing_body_value = None if plan.require_body else 0.0
    action_axis_samples: list = []
    state_axis_samples: list = []
    extra_axis_samples: dict[str, list] = {}
    for key, samples in ingest.raw_cameras.items():
        stream_names = (
            names
            if key == "observation.state"
            else action_names
            if key == "action"
            else plan.action_map[ingest.source_topics[key]]["names"]
        )
        if key.startswith("action.source."):
            ingest.numeric_names[key] = stream_names
        try:
            if key == "action":
                ingest.streams[key], action_axis_samples = _project_joint_stream(
                    samples,
                    stream_names,
                    correction,
                    axis_source_times.get(key),
                    missing_value=missing_body_value,
                )
            elif (fixed_body or plan.logical_topic) and key == "observation.state":
                ingest.streams[key], state_axis_samples = _project_joint_stream(
                    samples,
                    stream_names,
                    False,
                    axis_source_times.get(key),
                    missing_value=missing_body_value,
                )
            elif fixed_body and key.startswith("action.source."):
                ingest.streams[key], extra_axis_samples[key] = _project_joint_stream(
                    samples, stream_names, False, axis_source_times.get(key)
                )
            else:
                ingest.streams[key] = [
                    (stamp, joint_vector(message, stream_names)) for stamp, message in samples
                ]
        except ValueError as error:
            raise ValueError(f"{ingest.source_topics[key]}: {error}") from error

    for topic, key in extra_keys.items():
        if key not in ingest.streams:
            ingest.streams[key] = []
            ingest.source_topics[key] = topic
            ingest.numeric_names[key] = plan.action_map[topic]["names"]

    partial_action = bool(
        fixed_body
        or bool(grips)
        or (not correction and any(not all(mask) for _, mask in action_axis_samples))
        or frozen_mask
    )
    return _ProjectedStreams(
        live_recording=live_recording,
        names=names,
        action_names=action_names,
        output_names=output_names,
        output_order=output_order,
        action_sources=action_sources,
        extra_keys=extra_keys,
        source_clocks=source_clocks,
        strict_joint_clock=strict_joint_clock,
        canonical_x1=canonical_x1,
        fixed_body=fixed_body,
        use_public=use_public,
        use_wire=use_wire,
        wire_actions_present=bool(wire_actions),
        original_actions=original_actions,
        historical_labels=historical_labels,
        motion_times=motion_times,
        axis_source_times=axis_source_times,
        action_axis_samples=action_axis_samples,
        state_axis_samples=state_axis_samples,
        extra_axis_samples=extra_axis_samples,
        partial_action=partial_action,
        grips=grips,
    )


def _build_aligned_row(
    stamp: int,
    selected: dict[str, Any],
    *,
    plan: _CapturePlan,
    ingest: _IngestResult,
    proj: _ProjectedStreams,
    placeholders: dict[str, Any],
    keys: list[str],
    origin: int | None,
    max_ages: dict[str, int],
    live_camera_keys: list[str],
    live_source_keys: list[str],
    fps: int,
    audit: dict[str, Any],
) -> dict[str, Any] | None:
    session = ingest.session
    correction = ingest.correction
    values = {
        key: sample[1] if sample is not None else placeholders[key] for key, sample in selected.items()
    }
    if proj.extra_keys:
        values["action"] = values["action"] + [
            v for key in proj.extra_keys.values() for v in values[key]
        ]
    if proj.output_order is not None:
        values["action"] = [values["action"][i] for i in proj.output_order]
    row: dict[str, Any] = {"values": values}
    if proj.live_recording is None:
        ages = [
            (stamp - selected[key][0]) / 1e9 if selected[key] is not None else -1.0 for key in keys
        ]
        row.update({
            "source_times": [
                (selected[key][0] - origin) / 1e9 if selected[key] is not None else -1.0
                for key in keys
            ],
            "source_available": [float(selected[key] is not None) for key in keys],
            "source_valid": [
                float(
                    selected[key] is not None
                    and stamp - selected[key][0] <= max_ages.get(key, sample_max_age(key))
                )
                for key in keys
            ],
            "source_age": ages,
            "grid_time": (stamp - origin) / 1e9,
        })
    if plan.motion:
        state_times, action_times = proj.motion_times[stamp]
        row["observation.state_time_ns"] = state_times
        row["action.source_time_ns"] = action_times
        for key, times in (("observation.state", state_times), ("action", action_times)):
            index = keys.index(key)
            row["source_times"][index] = (max(times) - origin) / 1e9
            row["source_age"][index] = (stamp - max(times)) / 1e9
    if proj.fixed_body or proj.grips:
        state_axis = latest_sample(proj.state_axis_samples, stamp, plan.joint_max_age_ns)
        row["state_valid"] = state_axis[1] if state_axis else [False] * len(proj.names)
    if proj.live_recording is not None or proj.grips:
        row["observation.timestamp_ns"] = [stamp]
        for key, field_name, width in (
            ("observation.state", "observation.state_time_ns", len(proj.names)),
            ("action", "action.source_time_ns", len(proj.action_names)),
        ):
            sample = latest_sample(proj.axis_source_times[key], stamp, None)
            row[field_name] = sample[1] if sample else [-1] * width
        if proj.extra_keys:
            times = list(row["action.source_time_ns"])
            for topic, key in proj.extra_keys.items():
                sample = latest_sample(proj.axis_source_times.get(key, ()), stamp, None)
                times.extend(sample[1] if sample else [-1] * len(plan.action_map[topic]["names"]))
            row["action.source_time_ns"] = times
        if live_camera_keys:
            row["observation.camera_time_ns"] = [
                selected[key][0] if selected[key] is not None else -1 for key in live_camera_keys
            ]
    if session:
        row["intervention"] = any(
            interval["start_ns"] <= stamp < interval.get("end_ns", session["end_ns"])
            for interval in session.get("interventions", [])
        )
    if correction:
        axis_times = latest_sample(proj.action_axis_samples, stamp, None)
        valid = (
            [
                value >= 0 and 0 <= stamp - value <= sample_max_age("action")
                for value in axis_times[1]
            ]
            if axis_times
            else [False] * len(proj.action_names)
        )
        row["action_valid"] = valid
        row["source_valid"][keys.index("action")] *= float(all(valid))
        usable = all(
            row["source_valid"][index] for index, key in enumerate(keys) if required_stream(key)
        )
        if not usable:
            audit["rejected_frames"] += 1
            audit["retained_frames"] -= 1
            return None
    elif plan.event_training:
        values["action"], row["action_valid"], row["action.source_time_ns"] = plan.event_grid.sample(
            stamp, fps
        )
    elif proj.partial_action:
        axis_sample = latest_sample(proj.action_axis_samples, stamp, plan.joint_max_age_ns)
        row["action_valid"] = (
            [bool(value) for value in axis_sample[1]]
            if axis_sample
            else [False] * len(proj.action_names)
        )
        for topic, key in proj.extra_keys.items():
            if key in proj.extra_axis_samples:
                axis = latest_sample(proj.extra_axis_samples[key], stamp, max_ages[key])
                valid = axis[1] if axis else [False] * len(plan.action_map[topic]["names"])
            else:
                sample = selected[key]
                available = sample is not None and stamp - sample[0] <= max_ages[key]
                valid = [available] * len(plan.action_map[topic]["names"])
            row["action_valid"].extend(valid)
        if proj.output_order is not None:
            row["action_valid"] = [row["action_valid"][i] for i in proj.output_order]
    if plan.require_body and not plan.event_training:
        body_actions = row["values"]["action"][: len(proj.action_names)]
        row["values"]["action"] = [
            value if valid else None for value, valid in zip(body_actions, row["action_valid"])
        ] + row["values"]["action"][len(proj.action_names) :]
    return row


def _align_and_build_episodes(
    plan: _CapturePlan,
    ingest: _IngestResult,
    proj: _ProjectedStreams,
    source: Path,
    staging: Path,
    fps: int,
    progress: ExportProgress,
) -> _AlignedEpisodes:
    import cv2
    from .action_origins import append_origin_range

    progress.update("对齐时间轴", 25, force=True)
    episodes: list[list[dict[str, Any]]] = []
    origin = ingest.recording_start
    recording_start = ingest.recording_start
    recording_end = ingest.recording_end
    correction = ingest.correction
    if correction:
        if proj.action_sources:
            raise ValueError(
                "correction export uses only final HC actions; disable extra action_sources for this session"
            )
        recording_start = correction.get("quality", {}).get("first_action_ns")
        recording_end = correction["end_ns"] - 1
        if recording_start is None:
            raise ValueError("No final human action in this correction; source remains downloadable")

    keys = (
        sorted((*ingest.streams, "action"))
        if plan.event_training
        else (sorted(ingest.streams) if proj.fixed_body else list(ingest.streams))
    )
    audit: dict[str, Any] = {
        "source_counts": {key: len(samples) for key, samples in ingest.streams.items()}
    }
    placeholders: dict[str, Any] = {}
    for key, shape in (
        ingest.dimensions.items() if not plan.snapshot and not plan.require_body else []
    ):
        import numpy as np

        filename = staging / key / "missing.png"
        if not cv2.imwrite(str(filename), np.zeros(shape, dtype=np.uint8)):
            raise RuntimeError(f"Cannot write masked camera placeholder: {key}")
        placeholders[key] = str(filename)
    for key in ingest.streams:
        if plan.require_body and (
            key in ("observation.state", "action") or key in ingest.dimensions
        ):
            continue
        if key not in placeholders:
            width = (
                len(proj.names)
                if key == "observation.state"
                else len(proj.action_names)
                if key == "action"
                else len(ingest.numeric_names[key])
            )
            placeholders[key] = [0.0] * width
    for key in ingest.streams:
        proj.source_clocks.setdefault(key, "log_time")
    audit["source_clocks"] = proj.source_clocks
    if proj.strict_joint_clock:
        audit["joint_timestamp_policy"] = JOINT_TIMESTAMP_POLICY

    joint_frame_variants = {}
    for topic in ingest.unstated_joint_frames:
        declared = ingest.source_frame_ids.setdefault(topic, "")
        if declared:
            joint_frame_variants[topic] = ["", declared]
    if joint_frame_variants:
        audit["joint_frame_id_variants"] = joint_frame_variants

    aligned_origins = None
    if proj.canonical_x1:
        aligned_origins = (
            dict.fromkeys((stamp for stamp, _ in ingest.streams["action"]), "published_action")
            if proj.use_public or proj.use_wire or plan.historical
            else plan.origin_index.align(
                proj.original_actions,
                ingest.header_stamps.get("action", []),
                proj.source_clocks["action"],
            )
        )
        audit["primary_action_origin_ranges"] = []

    live_camera_keys: list[str] = []
    live_source_keys: list[str] = []
    camera_ready_ns = None
    if proj.live_recording is not None:
        declared = [camera["feature"] for camera in proj.live_recording.get("cameras", ())]
        if plan.require_body:
            declared_cameras = proj.live_recording.get("cameras", ())
            missing = [
                f"{camera['feature']} ({camera['topic']})"
                for camera in declared_cameras
                if not ingest.streams.get(camera["feature"])
            ]
            if missing:
                raise ValueError("Missing selected camera samples in MCAP: " + ", ".join(missing))
            first_images = {key: ingest.streams[key][0][0] for key in declared}
            audit["first_camera_source_ns"] = first_images
            camera_ready_ns = max(first_images.values(), default=None)
        live_camera_keys = (
            [key for key in declared if key in ingest.dimensions]
            if declared
            else sorted(ingest.dimensions)
        )
        live_source_keys = sorted(["action", "observation.state", *live_camera_keys])
        audit["grid_clock"] = "ros_epoch"

    camera_max_age_ns = CAMERA_MAX_AGE_NS if plan.ordinary else LEGACY_CAPTURE_CAMERA_MAX_AGE_NS
    max_ages = dict(plan.max_ages)
    max_ages.update(dict.fromkeys(ingest.dimensions, camera_max_age_ns))
    required_body = ("observation.state",) if plan.event_training else ("observation.state", "action")
    body_ready_ns = (
        first_complete_body_source(proj.axis_source_times, proj.names, required_body)
        if plan.require_body
        else None
    )

    aligned = (
        preserved_episode(ingest.streams, fps, audit)
        if plan.snapshot or plan.motion
        else synchronized_episodes(
            ingest.streams,
            fps,
            audit,
            (recording_start, recording_end),
            max_ages,
            use_epoch_grid=proj.live_recording is not None,
            body_ready_ns=body_ready_ns,
            camera_ready_ns=camera_ready_ns,
        )
    )
    if (plan.snapshot or plan.motion) and audit.get("source_frequency_hz"):
        fps = max(1, round(audit["source_frequency_hz"]))

    for episode in aligned:
        rows: list[dict[str, Any]] = []
        origin_ranges: list = []
        if proj.canonical_x1:
            audit["primary_action_origin_ranges"].append(origin_ranges)
        for stamp, selected in episode:
            row = _build_aligned_row(
                stamp,
                selected,
                plan=plan,
                ingest=ingest,
                proj=proj,
                placeholders=placeholders,
                keys=keys,
                origin=origin,
                max_ages=max_ages,
                live_camera_keys=live_camera_keys,
                live_source_keys=live_source_keys,
                fps=fps,
                audit=audit,
            )
            if row is None:
                if rows:
                    episodes.append(rows)
                    rows = []
                continue
            if plan.historical:
                proj.historical_labels.note_grid(len(rows), stamp, plan.joint_max_age_ns)
            if proj.canonical_x1:
                append_origin_range(origin_ranges, len(rows), selected["action"], aligned_origins)
            if proj.grips:
                proj.grips.append(row, stamp, plan.joint_max_age_ns)
            if proj.live_recording is not None:
                source_ns = dict(zip(live_camera_keys, row.get("observation.camera_time_ns", ())))
                source_ns["observation.state"] = max(row["observation.state_time_ns"])
                source_ns["action"] = max(row["action.source_time_ns"])
                row["observation.source_timestamp_ns"] = [source_ns[key] for key in live_source_keys]
            rows.append(row)
        if rows:
            episodes.append(rows)

    if not episodes and body_ready_ns is not None:
        ready_ns = max(body_ready_ns, camera_ready_ns or body_ready_ns)
        raise ValueError(
            f"No export grid point at or after all required body and camera sources at {ready_ns} ns "
            f"within the MCAP capture window ending at {recording_end} ns"
        )
    if not episodes:
        raise ValueError("No recording timeline samples; check recorded topics")
    if ingest.deferred_image_topics:
        from .recording_images import stage_selected_images

        audit["staged_compressed_frames"] = stage_selected_images(
            source, staging, ingest.deferred_image_topics, episodes
        )

    return _AlignedEpisodes(
        fps=fps,
        origin=origin,
        keys=keys,
        episodes=episodes,
        audit=audit,
        live_camera_keys=live_camera_keys,
        live_source_keys=live_source_keys,
    )


def _build_export_manifest(
    plan: _CapturePlan,
    ingest: _IngestResult,
    proj: _ProjectedStreams,
    aligned: _AlignedEpisodes,
    task: str,
    robot_type: str,
    progress: ExportProgress,
) -> dict[str, Any]:
    camera_max_age_ns = CAMERA_MAX_AGE_NS if plan.ordinary else LEGACY_CAPTURE_CAMERA_MAX_AGE_NS
    manifest: dict[str, Any] = {
        "action_sources": proj.action_sources,
        "action_semantics": "upstream_command_not_execution",
        "action_axis_validity": bool(proj.partial_action),
        "fps": aligned.fps,
        "task": task,
        "robot_type": robot_type,
        "joint_names": proj.names,
        "action_joint_names": proj.output_names,
        "dimensions": ingest.dimensions,
        "numeric_names": ingest.numeric_names,
        "source_keys": aligned.keys,
        "source_topics": ingest.source_topics,
        "source_frame_ids": ingest.source_frame_ids,
        "sync_audit": aligned.audit,
        "progress_path": str(progress.path) if progress.path else None,
        "origin_log_time_ns": aligned.origin,
        "episodes": aligned.episodes,
        "joint_max_age_ns": plan.joint_max_age_ns,
        "camera_max_age_ns": camera_max_age_ns,
    }
    provenance = {key: plan.metadata[key] for key in (
        "sensor_sources", "recording_start_scope", "recording_waiting_for_actions", "hc7_simulated"
    ) if key in plan.metadata}
    if provenance:
        manifest["recording_profile"] = provenance
    if proj.live_recording:
        manifest["live_camera_keys"] = aligned.live_camera_keys
        manifest["live_source_keys"] = aligned.live_source_keys
        manifest["robot_type"] = plan.profile
        if plan.historical:
            aligned.audit["historical_x1_projection"] = {
                "schema": "hc-x1-historical-shared/v1",
                "body_evidence": (
                    "published_wire_copy"
                    if proj.use_wire
                    else "matched_publication_markers"
                    if proj.original_actions
                    else "no_verified_publication"
                ),
                "published_body_samples": len(proj.original_actions),
                "raw_label_counts": proj.historical_labels.counts,
                "raw_label_origin_ranges": proj.historical_labels.ranges,
            }
        else:
            manifest["robot_api_info"] = plan.robot_info
        if plan.event_training:
            ingest.source_topics["action"] = list(plan.event_grid.topics)
            manifest["action_semantics"] = (
                "latest causal selected public ServoJ and ServoP commands within the recorded joint freshness limit"
            )
        else:
            manifest["action_semantics"] = (
                "published pre-smoother target; measured state is observation.state"
                if proj.use_public
                or (proj.use_wire and proj.wire_actions_present)
                or (plan.historical and proj.original_actions)
                else "no published target observed"
                if plan.historical
                or proj.use_wire
                or ingest.source_topics["action"] == plan.public_command_topic
                else "native published action target; measured state is observation.state"
            )
    if proj.fixed_body:
        body_units = (
            proj.live_recording["body"].get("units")
            if proj.live_recording
            else ["rad"] * len(proj.names)
        )
        manifest["state_axis_validity"] = True
        manifest["joint_units"] = {
            "action": list(plan.event_grid.units)
            if plan.event_training
            else body_units + [u for source in proj.action_sources for u in source["units"]]
        }
        if body_units is not None:
            manifest["joint_units"]["observation.state"] = body_units
    if proj.grips:
        if not plan.event_training and set(proj.grips.names) & set(proj.output_names):
            raise ValueError("binary hand names overlap another configured action source")
        manifest["binary_hand_sources"] = proj.grips.sources
        if plan.event_training:
            proj.grips.sources["action"] = {
                name: plan.robot_info["groups"][group]["endpoints"]["servo_j"]
                for group, name in proj.grips.groups.items()
                if name in proj.grips.names
            }
        if proj.grips.logical_topic:
            manifest["grip_contract_version"] = 1
            if proj.grips.nullable:
                manifest["nullable_logical_grips"] = proj.grips.names
            manifest["binary_hand_groups"] = [
                g for g, n in proj.grips.groups.items() if n in proj.grips.names
            ]
            manifest["state_axis_validity"] = True
        manifest["joint_names"] = proj.names + proj.grips.names
        if not plan.event_training:
            manifest["action_joint_names"] = proj.output_names + proj.grips.names
        for key, units in manifest.get("joint_units", {}).items():
            if key == "observation.state" or not plan.event_training:
                manifest["joint_units"][key] = units + ["1"] * len(proj.grips.names)
    if plan.motion:
        from .motion_capture_projection import MOTION_CAPTURE_KEY, MOTION_CAPTURE_VERSION

        manifest[MOTION_CAPTURE_KEY] = MOTION_CAPTURE_VERSION
        manifest["action_semantics"] = "published Motion body targets and logical grip action"
        manifest["motion_grip_topic"] = plan.motion.grip_topic
    if plan.event_training:
        manifest["public_action_schema"] = PUBLIC_ACTION_SCHEMA
        aligned.audit["source_counts"]["action"] = ingest.selected_event_count
        proj.source_clocks["action"] = "positive ROS header or MCAP log_time if unstamped"
        event_identity = {
            key: plan.recorded_info[key]
            for key in ("profile_id", "revision")
            if plan.recorded_info.get(key)
        }
        manifest["public_servo_actions"] = dict(
            file=ingest.event_file, count=ingest.event_count, **event_identity
        )
    if plan.snapshot:
        manifest["capture_snapshot"] = plan.snapshot
    if ingest.session:
        manifest["session"] = ingest.session
    if ingest.correction:
        manifest.update(
            correction=ingest.correction,
            initial_observations=ingest.first_observations,
            action_semantics="HC final sent goal; measured feedback is observation.state; outcome unknown",
        )
    return manifest
