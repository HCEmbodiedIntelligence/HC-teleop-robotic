"""Capture plan resolution and single-pass MCAP stream/event ingestion for LeRobot export."""
from __future__ import annotations

from contextlib import nullcontext
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import TYPE_CHECKING, Any

from middleware.core.recording.export_progress import ExportProgress
from middleware.core.recording.lerobot_export_streams import (
    DEFAULT_EXPORT_MAX_AGE_NS,
    _PublishedBody,
    _intervention_close,
    _public_action_event,
    _recording_body,
    decode_rgb,
    header_stamp_ns,
)
from middleware.core.recording.public_servo import RECORDING_KEY, RECORDING_VERSION, public_servo_topics
from middleware.core.recording.recording_cameras import camera_feature
from middleware.core.recording.recording_grips import (
    HAND_COMMANDS,
    SIDES,
    RecordingGrips,
    hand_selection,
    logical_grip_groups,
)
from middleware.core.recording.recording_time import JOINT_MAX_AGE_NS
from middleware.core.recording.servo_training import PublicActionGrid

if TYPE_CHECKING:
    from .action_origins import ActionOriginIndex


@dataclass
class _CapturePlan:
    metadata: dict[str, str]
    snapshot: dict[str, Any] | None
    motion: Any
    capture_mode: str
    ordinary: bool
    event_training: bool
    historical: dict[str, Any] | None
    live_recording: dict[str, Any] | None
    profile: str
    ordinary_x1: bool
    require_body: bool
    project_hands: bool
    sides: tuple[str, ...]
    requested_hands: tuple[str, ...] | None
    mapped_hands: set[str]
    grip_info: dict[str, Any]
    logical_topic: str | None
    recorded_info: dict[str, Any]
    robot_info: dict[str, Any]
    public_body: _PublishedBody | None
    public_command_topic: str | None
    public_state: bool
    published_topic: str
    joint_max_age_ns: int
    action_sources: list[dict[str, Any]]
    action_map: dict[str, dict[str, Any]]
    extra_keys: dict[str, str]
    joint_keys: dict[str, str]
    max_ages: dict[str, int]
    numeric_topics: dict[str, str]
    camera_topics: set[str] | None
    origin_index: ActionOriginIndex | None
    event_grid: PublicActionGrid | None
    public_topics: dict[str, str]
    session: dict[str, Any] | None
    correction: dict[str, Any] | None
    historical_labels_cls: Any


@dataclass
class _IngestResult:
    streams: dict[str, list] = field(default_factory=dict)
    raw_cameras: dict[str, list] = field(default_factory=dict)
    header_stamps: dict[str, list[int | None]] = field(default_factory=dict)
    dimensions: dict[str, list[int]] = field(default_factory=dict)
    source_topics: dict[str, str] = field(default_factory=dict)
    source_frame_ids: dict[str, str] = field(default_factory=dict)
    unstated_joint_frames: set[str] = field(default_factory=set)
    numeric_names: dict[str, list[str]] = field(default_factory=dict)
    deferred_image_topics: dict[str, str] = field(default_factory=dict)
    first_observations: dict[str, Any] = field(default_factory=dict)
    label_log: list[tuple[int, Any]] = field(default_factory=list)
    label_headers: list[int | None] = field(default_factory=list)
    topics: set[str] = field(default_factory=set)
    grips: RecordingGrips | None = None
    session: dict[str, Any] | None = None
    correction: dict[str, Any] | None = None
    recording_start: int | None = None
    recording_end: int | None = None
    event_file: str = "public_servo_actions.jsonl"
    event_count: int = 0
    selected_event_count: int = 0


def _classify_capture_mode(
    *,
    motion: Any,
    snapshot: Any,
    correction: Any,
    session: Any,
    metadata: dict[str, str],
    event_training: bool,
    historical: Any,
    live_recording: Any,
) -> str:
    if motion:
        return "motion_snapshot"
    if snapshot:
        return "task_snapshot"
    if correction:
        return "correction"
    if session or metadata.get("capture_mode") == "full_session":
        return "full_session"
    if event_training:
        return "public_servo_events"
    if historical:
        return "historical_shared"
    if live_recording is not None:
        return "live_robot_api"
    return "legacy_ordinary"


def _resolve_capture_plan(
    source: Path,
    robot_type: str,
    action_sources: list | None,
    record_hands: Any,
    training_schema: str,
) -> _CapturePlan:
    from .action_origins import ActionOriginIndex
    from .capture_formats import frozen_motion_projection, lerobot_snapshot
    from .historical_x1_projection import HistoricalLabels, historical_body
    from .topic_recorder import read_recording_metadata

    metadata = read_recording_metadata(source)
    if metadata.get("capture_snapshot"):
        from humanoid_upload.capture_plan import validate_snapshot

        validate_snapshot(
            json.loads(metadata["capture_snapshot"]),
            recording_id=metadata.get("recording_id"),
        )
    snapshot = lerobot_snapshot(metadata)
    motion = frozen_motion_projection(metadata)
    if snapshot:
        from humanoid_upload.capture_plan import validate_snapshot

        expected_id = metadata.get("recording_id")
        if metadata.get("capture_snapshots"):
            expected_id += "-lerobot"
        validate_snapshot(snapshot, source_format="LEROBOT_V3", recording_id=expected_id)

    selected_sources = [] if motion else list(action_sources or ())
    action_map = {item["topic"]: item for item in selected_sources}
    extra_keys = {topic: "action.source." + str(index) for index, topic in enumerate(action_map)}
    joint_keys = {
        "/observation/joint_states": "observation.state",
        "/action/joint_states": "action",
        **extra_keys,
    }
    max_ages = {extra_keys[topic]: int(item["max_age_sec"] * 1e9) for topic, item in action_map.items()}
    numeric_topics = {
        "/observation/left_arm/ee_pose": "observation.left_arm.ee_pose",
        "/observation/right_arm/ee_pose": "observation.right_arm.ee_pose",
        "/observation/headset/pose": "observation.headset.pose",
        "/observation/base/pose": "observation.base.pose",
        "/action/left_arm/ee_pose": "action.left_arm.ee_pose",
        "/action/right_arm/ee_pose": "action.right_arm.ee_pose",
        "/action/base/velocity": "action.base.velocity",
    }

    session = (
        json.loads(source.with_suffix(".session.json").read_text())
        if source.with_suffix(".session.json").is_file()
        else None
    )
    correction = (
        json.loads(source.with_suffix(".correction.json").read_text())
        if source.with_suffix(".correction.json").is_file()
        else None
    )
    profile = metadata.get("profile_id") or metadata.get("robot_name") or robot_type
    marked = metadata.get(RECORDING_KEY) == RECORDING_VERSION and not (
        metadata.get("capture_snapshot") or metadata.get("capture_snapshots") or metadata.get("capture_mode")
    )
    if marked and not (session or correction):
        session, correction = _intervention_close(source)
    ordinary = not (snapshot or motion or session or correction or metadata.get("capture_mode"))
    event_training = marked and ordinary
    recorded_info = json.loads(metadata.get("robot_api_info") or "{}")
    robot_info = recorded_info if ordinary else {}
    live_recording = _recording_body(robot_info)
    joint_max_age_ns = JOINT_MAX_AGE_NS if event_training else DEFAULT_EXPORT_MAX_AGE_NS
    if live_recording:
        joint_max_age_ns = live_recording.get("timing", {}).get("joint_max_age_ns", joint_max_age_ns)
        if type(joint_max_age_ns) is not int or joint_max_age_ns < 0:
            raise ValueError("recording.timing.joint_max_age_ns must be a nonnegative integer")
        max_ages.update({"observation.state": joint_max_age_ns, "action": joint_max_age_ns})

    historical = historical_body(
        training_schema,
        ({} if event_training else live_recording),
        ordinary and not (metadata.get("capture_snapshot") or metadata.get("capture_snapshots")),
        metadata,
    )
    if live_recording:
        profile = robot_info.get("profile_id") or profile
    if historical:
        live_recording = historical
    ordinary_x1 = profile == "x1" and ordinary
    requested_hands = hand_selection(record_hands)
    mapped_hands = {HAND_COMMANDS[t] for t in action_map if t in HAND_COMMANDS}
    grip_info = recorded_info if not (snapshot or motion) else {}
    logical_topic = grip_info.get("endpoints", {}).get("grip_targets")
    if record_hands is not None:
        sides = requested_hands
        if sides and not snapshot:
            configured = (
                set(logical_grip_groups(grip_info))
                if grip_info.get("groups")
                else {side + "_hand" for side in SIDES}
            )
            unknown = [side + "_hand" for side in sides if side + "_hand" not in configured]
            if unknown:
                raise ValueError(f"Requested recording hand groups are not configured: {unknown}")
    elif logical_topic:
        binary_groups = logical_grip_groups(grip_info)
        sides = tuple(
            group.removesuffix("_hand")
            for group in grip_info.get("recording", {}).get("hands", binary_groups)
            if group in binary_groups
        )
    else:
        sides = tuple(side for side in SIDES if side in mapped_hands)

    require_body = bool(event_training or (ordinary and live_recording and not historical))
    project_hands = bool(sides and (logical_topic or (ordinary and (live_recording or ordinary_x1))))
    if requested_hands and ordinary and not project_hands:
        raise ValueError("This recording has no verified hand calibration")

    camera_topics = None
    if live_recording is not None:
        numeric_topics.clear()
        if not historical:
            camera_topics = {camera["topic"] for camera in live_recording.get("cameras", ())}

    public_body = _PublishedBody(robot_info) if live_recording and not historical else None
    public_command_topic = robot_info.get("endpoints", {}).get("commanded_joint_states")
    if (
        (session or metadata.get("capture_mode") == "full_session")
        and metadata.get("robot_api_schema")
        and logical_topic
        and not snapshot
    ):
        # A full Motion session observes both requests and successful publications.
        joint_keys.pop("/action/joint_states", None)
        joint_keys[recorded_info["endpoints"]["commanded_joint_states"]] = "action"
    if motion:
        joint_keys.pop("/action/joint_states", None)
        joint_keys.update({
            motion.state_topic: "observation.state",
            motion.action_topic: "action",
            motion.grip_topic: "motion.grip",
        })
    public_state = bool(public_body and live_recording.get("state", {}).get("name_domain") == "public_name")
    if public_state:
        # Motion's /action stream can carry requests; train on successful publications only.
        joint_keys.pop("/action/joint_states", None)
    if public_body and public_command_topic:
        joint_keys[public_command_topic] = "public_command"
    published_topic = "/internal/recording/published_action"
    if live_recording and ordinary_x1 and not public_state:
        joint_keys[published_topic] = "published"

    origin_index = ActionOriginIndex() if ordinary_x1 else None
    event_grid = None
    public_topics: dict[str, str] = {}
    if event_training:
        hand_groups = (
            [side + "_hand" for side in sides] if record_hands is not None or logical_topic else None
        )
        event_grid = PublicActionGrid(recorded_info, hand_groups)
        if not event_grid.names:
            raise ValueError("Recorded Robot API declares no selected public Servo action axes")
        # The measured state and cameras establish the observation timeline.
        joint_keys = {"/observation/joint_states": "observation.state"}
        selected_sources, extra_keys = [], {}
        numeric_topics = {
            topic: key for topic, key in numeric_topics.items() if not key.startswith("action.")
        }
        origin_index = None
        public_topics = public_servo_topics(recorded_info)

    capture_mode = _classify_capture_mode(
        motion=motion,
        snapshot=snapshot,
        correction=correction,
        session=session,
        metadata=metadata,
        event_training=event_training,
        historical=historical,
        live_recording=live_recording,
    )
    return _CapturePlan(
        metadata=metadata,
        snapshot=snapshot,
        motion=motion,
        capture_mode=capture_mode,
        ordinary=ordinary,
        event_training=event_training,
        historical=historical,
        live_recording=live_recording,
        profile=profile,
        ordinary_x1=ordinary_x1,
        require_body=require_body,
        project_hands=project_hands,
        sides=sides,
        requested_hands=requested_hands,
        mapped_hands=mapped_hands,
        grip_info=grip_info,
        logical_topic=logical_topic,
        recorded_info=recorded_info,
        robot_info=robot_info,
        public_body=public_body,
        public_command_topic=public_command_topic,
        public_state=public_state,
        published_topic=published_topic,
        joint_max_age_ns=joint_max_age_ns,
        action_sources=selected_sources,
        action_map=action_map,
        extra_keys=extra_keys,
        joint_keys=joint_keys,
        max_ages=max_ages,
        numeric_topics=numeric_topics,
        camera_topics=camera_topics,
        origin_index=origin_index,
        event_grid=event_grid,
        public_topics=public_topics,
        session=session,
        correction=correction,
        historical_labels_cls=HistoricalLabels,
    )


def _decode_numeric_observation(decoded: Any, kind: str, topic: str) -> tuple[list[float], list[str]]:
    if kind == "geometry_msgs/msg/PoseStamped":
        pose = decoded.pose
        values = [
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ]
        names = ["x", "y", "z", "qx", "qy", "qz", "qw"]
    elif kind == "geometry_msgs/msg/TwistStamped":
        twist = decoded.twist
        values = [
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z,
        ]
        names = ["vx", "vy", "vz", "wx", "wy", "wz"]
    else:
        raise ValueError(f"Unexpected numeric message type on {topic}: {kind}")
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"Non-finite numeric observation: {topic}")
    return values, names


def _ingest_mcap_streams(
    source: Path,
    staging: Path,
    plan: _CapturePlan,
    progress: ExportProgress,
    record_hands: Any,
) -> tuple[_IngestResult, list[str] | None]:
    import cv2
    from mcap.reader import make_reader
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from .recording_action_labels import PROVENANCE_TOPIC
    from .recording_cdr import read_event

    message_to_ordereddict = None
    if plan.event_training:
        from rosidl_runtime_py.convert import message_to_ordereddict

    ingest = _IngestResult(session=plan.session, correction=plan.correction)
    names: list[str] | None = None
    message_classes: dict[str, Any] = {}

    with (
        source.open("rb") as handle,
        (
            (staging / ingest.event_file).open("w", encoding="utf-8")
            if plan.event_training
            else nullcontext()
        ) as event_log,
    ):
        reader = make_reader(handle)
        summary = reader.get_summary()
        topics = {channel.topic for channel in summary.channels.values()} if summary else set()
        ingest.topics = topics
        public_grip_state = (
            plan.grip_info.get("endpoints", {}).get("grip_states") if plan.event_training else None
        )
        selected_grip_state = public_grip_state if public_grip_state in topics else None
        project_hands = plan.project_hands
        if (
            plan.logical_topic
            and summary
            and plan.logical_topic not in topics
            and not selected_grip_state
            and record_hands is None
        ):
            # A task can explicitly exclude the logical streams from its capture.
            project_hands = False
        ingest.grips = (
            RecordingGrips(
                plan.sides,
                plan.grip_info,
                plan.profile,
                nullable_logical=plan.require_body,
                logical_state_topic=selected_grip_state,
                state_only=plan.event_training,
            )
            if project_hands
            else None
        )
        message_total = summary.statistics.message_count if summary and summary.statistics else 0
        intervention_topics = {"/events/control/intervention", "/events/recording/sample_provenance"}
        defer_compressed = bool(
            plan.live_recording is not None and summary and not intervention_topics.intersection(topics)
        )
        if (
            "published" in plan.joint_keys.values()
            and plan.published_topic in topics
            and not intervention_topics.intersection(topics)
        ):
            plan.joint_keys.pop("/action/joint_states")

        for message_index, (schema, channel, message) in enumerate(
            reader.iter_messages(log_time_order=True), 1
        ):
            if ingest.recording_start is None:
                ingest.recording_start = message.log_time
            ingest.recording_end = message.log_time
            progress.update(
                "读取 MCAP",
                25 * message_index / max(1, message_total) if message_total else 0,
                message_index,
                message_total,
                "条消息",
            )
            topic = channel.topic
            if topic in plan.public_topics:
                kind = plan.public_topics[topic]
                if channel.message_encoding != "cdr" or schema is None or schema.name != kind:
                    raise ValueError(f"Unexpected recorded public Servo message type on {topic}")
                if kind not in message_classes:
                    message_classes[kind] = get_message(kind)
                event_msg = deserialize_message(message.data, message_classes[kind])
                event = dict(
                    topic=topic,
                    type=kind,
                    log_time_ns=message.log_time,
                    **message_to_ordereddict(event_msg),
                )
                event_log.write(
                    json.dumps(event, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n"
                )
                ingest.event_count += 1
                if topic in plan.event_grid.topics:
                    _public_action_event(plan.event_grid, topic, event_msg, message.log_time)
                    ingest.selected_event_count += 1
            if topic == PROVENANCE_TOPIC and plan.origin_index is not None:
                plan.origin_index.add_event(
                    message.log_time,
                    message.data,
                    channel.message_encoding,
                    schema.name if schema else "",
                )
                continue
            if topic in ("/events/control/intervention", "/events/recording/sample_provenance"):
                event = read_event(message.data, channel.message_encoding, schema.name if schema else "")
                if event.get("kind") == "session_close" and event.get("capture_mode") == "full_session":
                    ingest.session = ingest.session or event
                elif event.get("kind") == "manual_close" and event.get("capture_mode") != "full_session":
                    ingest.correction = ingest.correction or event
                elif event.get("role") == "initial_observation":
                    ingest.first_observations[event["topic"]] = event
            if channel.message_encoding != "cdr" or schema is None:
                continue
            kind = schema.name
            if plan.historical and topic == "/action/joint_states" and topic not in plan.joint_keys:
                from .capture_window import header_stamp_ns as cdr_header_ns

                ingest.label_log.append((message.log_time, None))
                ingest.label_headers.append(cdr_header_ns(message.data, kind))
                continue

            joint_key = plan.joint_keys.get(topic)
            is_camera = (
                kind in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")
                and "depth" not in topic.lower()
            )
            if is_camera and plan.camera_topics is not None and topic not in plan.camera_topics:
                continue
            numeric_key = plan.numeric_topics.get(topic)
            hand_tracks = (
                ingest.grips.by_topic.get(topic, ())
                if ingest.grips and kind == "sensor_msgs/msg/JointState"
                else ()
            )
            if joint_key is None and not is_camera and numeric_key is None and not hand_tracks:
                continue
            if (
                is_camera
                and topic + "/compressed" in topics
                and (plan.camera_topics is None or topic + "/compressed" in plan.camera_topics)
            ):
                continue

            if is_camera and defer_compressed and kind == "sensor_msgs/msg/CompressedImage":
                from .recording_images import compressed_fields, rgb_shape

                key = camera_feature(topic)
                if key in ingest.source_topics and ingest.source_topics[key] != topic:
                    raise ValueError(f"Camera feature name collision: {topic}")
                frame_id, stamp, payload = compressed_fields(message.data)
                shape = rgb_shape(payload)
                if key not in ingest.dimensions:
                    (staging / key).mkdir(exist_ok=True)
                elif ingest.dimensions[key] != shape:
                    raise ValueError(f"Camera resolution changed: {topic}")
                if topic in ingest.source_frame_ids and ingest.source_frame_ids[topic] != frame_id:
                    raise ValueError(f"Reference frame changed during recording: {topic}")
                ingest.dimensions[key], ingest.source_frame_ids[topic] = shape, frame_id
                ingest.deferred_image_topics[key] = ingest.source_topics[key] = topic
                samples = ingest.streams.setdefault(key, [])
                samples.append((message.log_time, len(samples)))
                ingest.header_stamps.setdefault(key, []).append(stamp)
                continue

            if kind not in message_classes:
                message_classes[kind] = get_message(kind)
            decoded = deserialize_message(message.data, message_classes[kind])
            header = getattr(decoded, "header", None)
            header_ns = header_stamp_ns(decoded)
            if header is not None:
                frame_id = header.frame_id
                if not frame_id and kind == "sensor_msgs/msg/JointState" and decoded.name:
                    ingest.unstated_joint_frames.add(topic)
                else:
                    previous = ingest.source_frame_ids.setdefault(topic, frame_id)
                    if previous != frame_id:
                        raise ValueError(
                            f"Reference frame changed during recording: {topic} ({previous!r} to {frame_id!r})"
                        )

            if plan.motion and topic in (
                plan.motion.state_topic,
                plan.motion.action_topic,
                plan.motion.grip_topic,
            ):
                if kind != "sensor_msgs/msg/JointState":
                    raise ValueError(f"Expected JointState on {topic}")
                plan.motion.observe(topic, message.log_time, header_ns, decoded.name, decoded.position)
                continue
            if hand_tracks:
                for track in hand_tracks:
                    track.observe(decoded, message.log_time, header_ns)
                if joint_key is None:
                    continue
            if joint_key == "public_command" or (plan.public_state and joint_key == "observation.state"):
                decoded = plan.public_body.select(decoded)
                if decoded is None:
                    continue

            if numeric_key:
                values, col_names = _decode_numeric_observation(decoded, kind, topic)
                ingest.numeric_names[numeric_key] = col_names
                ingest.streams.setdefault(numeric_key, []).append((message.log_time, values))
                ingest.header_stamps.setdefault(numeric_key, []).append(header_ns)
                ingest.source_topics[numeric_key] = topic
            elif joint_key:
                if kind != "sensor_msgs/msg/JointState":
                    raise ValueError(f"Expected JointState on {topic}")
                if names is None and joint_key == "observation.state":
                    names = list(decoded.name)
                    if not names:
                        raise ValueError("Feedback has no joint names")
                ingest.raw_cameras.setdefault(joint_key, []).append((message.log_time, decoded))
                ingest.header_stamps.setdefault(joint_key, []).append(header_ns)
                ingest.source_topics[joint_key] = topic
            else:
                key = camera_feature(topic)
                if key in ingest.source_topics and ingest.source_topics[key] != topic:
                    raise ValueError(f"Camera feature name collision: {topic}")
                image = decode_rgb(decoded, kind.endswith("CompressedImage"))
                shape = list(image.shape)
                if key in ingest.dimensions and ingest.dimensions[key] != shape:
                    raise ValueError(f"Camera resolution changed: {topic}")
                ingest.dimensions[key] = shape
                camera_dir = staging / key
                camera_dir.mkdir(exist_ok=True)
                filename = camera_dir / f"{len(ingest.streams.get(key, [])):09d}.png"
                if not cv2.imwrite(str(filename), cv2.cvtColor(image, cv2.COLOR_RGB2BGR)):
                    raise RuntimeError(f"Cannot save staging image {filename}")
                ingest.streams.setdefault(key, []).append((message.log_time, str(filename)))
                ingest.header_stamps.setdefault(key, []).append(header_ns)
                ingest.source_topics[key] = topic

    return ingest, names
