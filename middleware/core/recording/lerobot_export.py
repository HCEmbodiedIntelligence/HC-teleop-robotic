"""Convert recorded ROS CDR MCAP into an official LeRobot v3 dataset.

ROS decoding stays in the middleware interpreter. The official dataset writer runs
in an isolated interpreter (LEROBOT_PYTHON, or .venv-lerobot/bin/python).
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
from contextlib import nullcontext
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from typing import Any
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
INSTALL_COMMAND = "./tools/setup_lerobot.sh"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(ROOT / 'upload_client') not in sys.path:
    sys.path.insert(0, str(ROOT / 'upload_client'))
from middleware.core.recording.export_progress import ExportProgress, progress_path
from middleware.core.recording.public_servo import RECORDING_KEY, RECORDING_VERSION, public_servo_topics
from middleware.core.recording.servo_training import SCHEMA as PUBLIC_ACTION_SCHEMA, PublicActionGrid
from middleware.core.recording.recording_time import CAMERA_MAX_AGE_NS, JOINT_MAX_AGE_NS, JOINT_TIMESTAMP_POLICY, NSEC, epoch_grid
from middleware.core.recording.x1_recording import X1_BODY_JOINTS
from middleware.core.recording.recording_cameras import camera_feature
from middleware.core.recording.recording_grips import HAND_COMMANDS, SIDES, RecordingGrips, hand_selection, logical_grip_groups


def writer_python() -> Path:
    explicit = os.environ.get("LEROBOT_PYTHON")
    if explicit:
        return Path(explicit)
    venv_dir = os.environ.get("HC_LEROBOT_VENV")
    if venv_dir:
        return Path(venv_dir) / "bin" / "python"
    return ROOT / ".venv-lerobot/bin/python"


def ensure_export_available() -> str:
    """Cheap dependency check; deliberately does not import torch."""
    executable = writer_python()
    if not executable.is_file():
        raise RuntimeError(f"LeRobot 导出环境未安装，请运行 {INSTALL_COMMAND}")
    check_env = {key: value for key, value in os.environ.items() if key not in ('PYTHONPATH', 'PYTHONHOME')}
    check = subprocess.run([str(executable), "-c", "import importlib.util; import sys; sys.exit(0 if all(importlib.util.find_spec(x) for x in ('lerobot','av','pyarrow','torch')) else 1)"], capture_output=True, text=True, env=check_env)
    if check.returncode:
        raise RuntimeError(f"LeRobot 导出依赖不完整，请运行 {INSTALL_COMMAND}")
    return str(executable)


@lru_cache(maxsize=256)
def _joint_indices(source: tuple[str, ...], target: tuple[str, ...]) -> tuple[int, ...]:
    by_name = {name: idx for idx, name in enumerate(source)}
    if len(by_name) != len(source):
        raise ValueError("JointState names/positions malformed")
    return tuple(by_name.get(name, -1) for name in target)


def joint_vector(message: Any, names: list[str]) -> list[float]:
    if len(message.name) != len(message.position):
        raise ValueError("JointState names/positions malformed")
    indices = _joint_indices(tuple(message.name), tuple(names))
    if -1 in indices:
        raise ValueError("JointState changed its joint set")
    result = [float(message.position[i]) for i in indices]
    if not all(math.isfinite(value) for value in result):
        raise ValueError("JointState contains non-finite positions")
    return result


def _recording_body(info):
    recording = info.get('recording')
    if not recording or 'body' not in recording:
        return None
    if recording.get('schema') != 'hc-servoj-recording/v1':
        raise ValueError('Unsupported recorded ServoJ data contract')
    body = recording['body']
    model, public, units = (body.get(k, []) for k in ('model_names', 'joint_names', 'units'))
    if (not model or len(model) != len(public) or len(model) != len(units)
            or len(set(model)) != len(model) or len(set(public)) != len(public)
            or any(not isinstance(n, str) or not n for n in (*model, *public))
            or any(u not in ('rad', 'm') for u in units)):
        raise ValueError('Recorded ServoJ body names and units do not form a one-to-one mapping')
    return recording


class _PublishedBody:
    """Translate recorded public command snapshots into the frozen model-name layout."""
    def __init__(self, info):
        body = info['recording']['body']
        joints = {j['public_name']: j for j in info['joints']}
        self.mapping = {}
        self.layouts = {}
        for name, model in zip(body['joint_names'], body['model_names']):
            j = joints[name]
            if j['model_name'] != model:
                raise ValueError(f'{name}: inconsistent captured public/model mapping')
            self.mapping[name] = model, j['scale'], j['offset']

    def select(self, message):
        names = tuple(message.name)
        if len(names) != len(message.position):
            raise ValueError('Malformed recorded commanded JointState')
        if names not in self.layouts:
            if len(set(names)) != len(names):
                raise ValueError('Duplicate recorded commanded JointState axis')
            entries = [(i, *self.mapping[n]) for i, n in enumerate(names) if n in self.mapping]
            self.layouts[names] = (tuple(m for _, m, _, _ in entries), entries,
                                   len(entries) == len(names) and all(s == 1 and b == 0 for _, _, s, b in entries))
        model, entries, direct = self.layouts[names]
        if not model:
            return None
        positions = message.position if direct else [s*message.position[i]+b for i, _, s, b in entries]
        return SimpleNamespace(name=model, position=positions)


def _check_x1_units(feature, declaration, action_sources):
    units = declaration.get('units')
    if not units:
        return
    names = declaration['names']
    if len(units) != len(names):
        raise ValueError(f'{feature}: joint names and units have different lengths')
    known = dict.fromkeys(X1_BODY_JOINTS, 'rad')
    if feature == 'action':
        for source in action_sources:
            known.update(zip(source['names'], source['units']))
    aliases = {'radian': 'rad', 'radians': 'rad', 'meter': 'm', 'meters': 'm',
               'metre': 'm', 'metres': 'm', '1': 'unitless', 'dimensionless': 'unitless'}
    for name, unit in zip(names, units):
        if name in known and aliases.get(unit, unit) != known[name]:
            raise ValueError(f'{feature}.{name}: X1 source uses {known[name]}, frozen schema declares {unit}')


def _project_joint_stream(samples, names, correction, axis_times=None, *, missing_value=0.0):
    target = tuple(names)
    held = [missing_value] * len(target)
    last_observed = [-1] * len(target) if axis_times is not None else None
    last_sent = [-1] * len(target)
    values, validity = [], []
    for stamp, message in samples:
        if len(message.name) != len(message.position):
            raise ValueError("JointState names/positions malformed")
        indices = _joint_indices(tuple(message.name), target)
        present = [False] * len(target)
        for i, index in enumerate(indices):
            if index < 0:
                continue
            position = message.position[index]
            if math.isnan(position):
                # An explicit inactive axis revokes a preceding correction command.
                last_sent[i] = -1
                continue
            if not math.isfinite(position):
                raise ValueError("JointState contains infinite positions")
            held[i] = position
            present[i] = True
            if last_observed is not None:
                last_observed[i] = stamp
            if correction:
                last_sent[i] = stamp
        if axis_times is not None:
            axis_times.append((stamp, last_observed.copy()))
        values.append((stamp, held.copy()))
        validity.append((stamp, last_sent.copy() if correction else present))
    return values, validity


def first_complete_body_source(axis_times, names, required=('observation.state', 'action')):
    """Find the first causal instant with an observed value for every required body axis."""
    missing = []
    first = []
    for key in required:
        samples = axis_times[key]
        last = samples[-1][1] if samples else [-1] * len(names)
        absent = [name for name, stamp in zip(names, last) if stamp < 0]
        if absent:
            missing.append(f"{key}: {', '.join(absent)}")
        else:
            first.append(next(stamp for stamp, times in samples if all(t >= 0 for t in times)))
    if missing:
        raise ValueError("Missing real body samples in MCAP (" + "; ".join(missing) + ")")
    return max(first)


def latest_sample(samples: list[tuple[int, Any]], stamp: int, max_age_ns: int | None):
    index = bisect.bisect_right(samples, stamp, key=lambda sample: sample[0]) - 1
    if index < 0 or (max_age_ns is not None and stamp - samples[index][0] > max_age_ns):
        return None
    return samples[index]


# A header stamp may trail its MCAP receive time by queueing/transport delay,
# but must not lead it by more than clock jitter.
HEADER_CLOCK_MAX_LAG_NS = 2_000_000_000
HEADER_CLOCK_MAX_LEAD_NS = 20_000_000


def header_stamp_ns(message: Any) -> int | None:
    stamp = getattr(getattr(message, 'header', None), 'stamp', None)
    if stamp is None:
        return None
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec) or None


def apply_source_clock(samples: list[tuple[int, Any]], headers: list[int | None], *, live=False, joint=False):
    """Re-time one stream on its sensor header clock, or keep MCAP log_time.

    Receive time carries each subscriber's queueing jitter (tens of ms on X1),
    which misaligns color frames with joint states. The header clock is used for
    a whole stream only if every message has a stamp consistent with its receive
    time, so one stream never mixes clocks.
    """
    if live and samples and len(headers) == len(samples):
        # A running collector cannot retroactively switch an entire stream
        # to arrival time when just one input has a bad header.
        result = []
        fallback = 0
        for (received, value), header in zip(samples, headers):
            if joint:
                # A delayed positive joint stamp keeps its real age on the capture grid.
                if header is not None and (header < 0 or header > received + HEADER_CLOCK_MAX_LEAD_NS):
                    continue
                valid = header not in (None, 0)
            else:
                valid = header is not None and -HEADER_CLOCK_MAX_LEAD_NS <= received - header <= HEADER_CLOCK_MAX_LAG_NS
            fallback += not valid
            result.append((header if valid else received, value))
        # Python's stable sort preserves input order for equal source stamps.
        result.sort(key=lambda item: item[0])
        clock = 'log_time' if fallback == len(result) else ('mixed' if fallback else 'header')
        if not result:
            clock = 'none'
        return clock, result
    if not samples or len(headers) != len(samples) or any(
            header is None or not -HEADER_CLOCK_MAX_LEAD_NS <= log_time - header <= HEADER_CLOCK_MAX_LAG_NS
            for (log_time, _), header in zip(samples, headers)):
        return 'log_time', samples
    retimed = [(header, value) for (_, value), header in zip(samples, headers)]
    retimed.sort(key=lambda sample: sample[0])
    if any(b[0] <= a[0] for a, b in zip(retimed, retimed[1:])):
        # Repeated stamps are republished/merged messages, not distinct samples.
        return 'log_time', samples
    return 'header', retimed


def required_stream(key: str) -> bool:
    return key in ('observation.state', 'action') or key.startswith('observation.images.')


# Non-camera streams in archives without a declared recording window use 200 ms.
DEFAULT_EXPORT_MAX_AGE_NS = 200_000_000
# Frozen plans and intervention exports retain their existing timeline rules.
LEGACY_CAPTURE_CAMERA_MAX_AGE_NS = 250_000_000


def sample_max_age(key: str, camera_max_age_ns: int = CAMERA_MAX_AGE_NS) -> int:
    return camera_max_age_ns if key.startswith('observation.images.') else DEFAULT_EXPORT_MAX_AGE_NS


def synchronized_episodes(streams: dict[str, list], fps: int, audit: dict | None = None,
                          time_range: tuple[int, int] | None = None, max_ages: dict | None = None,
                          *, use_epoch_grid: bool = False, body_ready_ns=None, camera_ready_ns=None):
    """One recording, one episode: retain every grid point, with causal values.

    Missing and stale values are represented by validity/availability/age fields
    in the manifest. Never borrow future samples or delete time to close a gap.
    """
    required = {key: samples for key, samples in streams.items() if required_stream(key)}
    if not required or any(not samples for key, samples in required.items()
                           if not (use_epoch_grid and key == 'action')):
        raise ValueError('No required state/action/camera samples')
    nonempty = [samples for samples in streams.values() if samples]
    start, end = time_range or (min(samples[0][0] for samples in nonempty),
                                max(samples[-1][0] for samples in nonempty))
    if end < start:
        raise ValueError('Invalid recording time range')
    if audit is not None:
        audit.update({'required_keys': list(required), 'grid_start_log_time_ns': start,
                      'grid_end_log_time_ns': end, 'candidate_frames': 0,
                      'retained_frames': 0, 'rejected_frames': 0, 'rejected_by_stream': {},
                      'invalid_frames': 0, 'invalid_required_frames': 0, 'invalid_by_stream': {}})
    if audit is not None and body_ready_ns is not None:
        audit.update(first_complete_body_source_ns=body_ready_ns, body_startup_skipped_frames=0,
                     camera_ready_ns=camera_ready_ns, camera_startup_skipped_frames=0,
                     startup_skipped_frames=0, first_retained_grid_ns=None)
    def grid_rows():
        ticks = (epoch_grid(start, end, fps) if use_epoch_grid else
                 (start + round(i * 1_000_000_000 / fps)
                  for i in range((end - start) * fps // 1_000_000_000 + 1)))
        # Samples are already sorted on their selected clock. Only move indices
        # forward; each grid row references the existing joint/image sample.
        indices = dict.fromkeys(streams, -1)
        for stamp in ticks:
            awaiting_body = body_ready_ns is not None and stamp < body_ready_ns
            awaiting_camera = camera_ready_ns is not None and stamp < camera_ready_ns
            if awaiting_body or awaiting_camera:
                if audit is not None:
                    audit['candidate_frames'] += 1
                    audit['startup_skipped_frames'] += 1
                    audit['body_startup_skipped_frames'] += int(awaiting_body)
                    audit['camera_startup_skipped_frames'] += int(awaiting_camera)
                continue
            if audit is not None and body_ready_ns is not None and audit['first_retained_grid_ns'] is None:
                audit['first_retained_grid_ns'] = stamp
            selected = {}
            for key, samples in streams.items():
                i = indices[key]
                while i + 1 < len(samples) and samples[i + 1][0] <= stamp:
                    i += 1
                indices[key] = i
                selected[key] = samples[i] if i >= 0 else None
            invalid = [key for key, sample in selected.items()
                       if sample is None or stamp - sample[0] > (max_ages or {}).get(key, sample_max_age(key))]
            if audit is not None:
                audit['candidate_frames'] += 1
                audit['retained_frames'] += 1
                audit['invalid_frames'] += bool(invalid)
                audit['invalid_required_frames'] += any(key in required for key in invalid)
                for key in invalid:
                    audit['invalid_by_stream'][key] = audit['invalid_by_stream'].get(key, 0) + 1
            yield stamp, selected

    yield grid_rows() if use_epoch_grid else list(grid_rows())


def preserved_episode(streams, fps, audit):
    """Shared plans preserve source state timestamps/count; never synthesize frames."""
    from humanoid_upload.common import UploadError
    timeline = streams['observation.state']
    stamps = [sample[0] for sample in timeline]
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise UploadError('CAPTURE_STRUCTURE_MISMATCH', '状态时间戳不是严格递增')
    if len(stamps) > 1:
        actual_hz = (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0])
        audit['source_frequency_hz'] = actual_hz
    rows = []
    for stamp, _ in timeline:
        selected = {key: latest_sample(samples, stamp, sample_max_age(key, LEGACY_CAPTURE_CAMERA_MAX_AGE_NS))
                    for key, samples in streams.items()}
        missing = [key for key, value in selected.items()
                   if value is None and (streams[key] or required_stream(key))]
        if missing:
            raise UploadError('CAPTURE_SOURCE_GAPS_UNSUPPORTED', '当前 LeRobot 导出无法无损表达这些字段的帧内缺失：' + ', '.join(missing) + '；原始 MCAP 已保留')
        rows.append((stamp, selected))
    audit.update(candidate_frames=len(rows), retained_frames=len(rows), rejected_frames=0,
                 invalid_frames=0, invalid_required_frames=0, invalid_by_stream={},
                 frequency_policy='PRESERVE', timeline='original_state_log_time')
    return [rows]


def decode_rgb(message: Any, compressed: bool):
    import cv2
    import numpy as np
    if compressed:
        if "depth" in str(message.format).lower():
            raise ValueError("Depth images are not RGB observations")
        image = cv2.imdecode(np.frombuffer(bytes(message.data), np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Cannot decode compressed camera image")
        return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    encoding = str(message.encoding).lower()
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(encoding)
    if channels is None:
        raise ValueError(f"Unsupported RGB encoding: {encoding}")
    rows = np.frombuffer(bytes(message.data), np.uint8).reshape(message.height, message.step)
    image = rows[:, :message.width * channels].reshape(message.height, message.width, channels)
    if encoding == 'mono8':
        return np.repeat(image, 3, axis=2)
    if encoding.startswith('bgr'):
        return image[:, :, [2, 1, 0]]
    return image[:, :, :3]


def _public_action_event(grid, topic, message, received_ns):
    stamp_ns = header_stamp_ns(message) or received_ns
    if stamp_ns <= 0 or stamp_ns > received_ns + HEADER_CLOCK_MAX_LEAD_NS:
        raise ValueError(f'Invalid or future selected command stamp on {topic}')
    if hasattr(message, 'pose'):
        position, rotation = message.pose.position, message.pose.orientation
        grid.observe(topic, stamp_ns, pose=(position.x, position.y, position.z, rotation.x,
                                           rotation.y, rotation.z, rotation.w))
    else:
        grid.observe(topic, stamp_ns, name=message.name, position=message.position)


def _intervention_close(source):
    """An old archive may identify its session only with an in-band close event."""
    from mcap.reader import make_reader
    from .recording_cdr import read_event
    with source.open('rb') as handle:
        markers = ('/events/control/intervention', '/events/recording/sample_provenance')
        reader = make_reader(handle)
        summary = reader.get_summary()
        if summary and not any(channel.topic in markers for channel in summary.channels.values()):
            return None, None
        for schema, channel, message in reader.iter_messages(topics=markers):
            event = read_event(message.data, channel.message_encoding, schema.name if schema else '')
            if event.get('kind') == 'session_close' and event.get('capture_mode') == 'full_session':
                return event, None
            if event.get('kind') == 'manual_close' and event.get('capture_mode') != 'full_session':
                return None, event
    return None, None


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
    joint_keys = {"/observation/joint_states": "observation.state", "/action/joint_states": "action", **extra_keys}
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

    session = json.loads(source.with_suffix(".session.json").read_text()) if source.with_suffix(".session.json").is_file() else None
    correction = json.loads(source.with_suffix(".correction.json").read_text()) if source.with_suffix(".correction.json").is_file() else None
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
    if ((session or metadata.get("capture_mode") == "full_session")
            and metadata.get("robot_api_schema") and logical_topic and not snapshot):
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
        hand_groups = [side + "_hand" for side in sides] if record_hands is not None or logical_topic else None
        event_grid = PublicActionGrid(recorded_info, hand_groups)
        if not event_grid.names:
            raise ValueError("Recorded Robot API declares no selected public Servo action axes")
        # The measured state and cameras establish the observation timeline.
        joint_keys = {"/observation/joint_states": "observation.state"}
        selected_sources, extra_keys = [], {}
        numeric_topics = {topic: key for topic, key in numeric_topics.items() if not key.startswith("action.")}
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
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
        ]
        names = ["x", "y", "z", "qx", "qy", "qz", "qw"]
    elif kind == "geometry_msgs/msg/TwistStamped":
        twist = decoded.twist
        values = [
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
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
        ((staging / ingest.event_file).open("w", encoding="utf-8") if plan.event_training else nullcontext()) as event_log,
    ):
        reader = make_reader(handle)
        summary = reader.get_summary()
        topics = {channel.topic for channel in summary.channels.values()} if summary else set()
        ingest.topics = topics
        public_grip_state = plan.grip_info.get("endpoints", {}).get("grip_states") if plan.event_training else None
        selected_grip_state = public_grip_state if public_grip_state in topics else None
        project_hands = plan.project_hands
        if plan.logical_topic and summary and plan.logical_topic not in topics and not selected_grip_state and record_hands is None:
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
        if ("published" in plan.joint_keys.values()
                and plan.published_topic in topics
                and not intervention_topics.intersection(topics)):
            plan.joint_keys.pop("/action/joint_states")

        for message_index, (schema, channel, message) in enumerate(reader.iter_messages(log_time_order=True), 1):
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
                event = dict(topic=topic, type=kind, log_time_ns=message.log_time, **message_to_ordereddict(event_msg))
                event_log.write(json.dumps(event, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
                ingest.event_count += 1
                if topic in plan.event_grid.topics:
                    _public_action_event(plan.event_grid, topic, event_msg, message.log_time)
                    ingest.selected_event_count += 1
            if topic == PROVENANCE_TOPIC and plan.origin_index is not None:
                plan.origin_index.add_event(
                    message.log_time, message.data, channel.message_encoding, schema.name if schema else ""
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
            is_camera = kind in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage") and "depth" not in topic.lower()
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
            if is_camera and topic + "/compressed" in topics and (
                plan.camera_topics is None or topic + "/compressed" in plan.camera_topics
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

            if plan.motion and topic in (plan.motion.state_topic, plan.motion.action_topic, plan.motion.grip_topic):
                if kind != "sensor_msgs/msg/JointState":
                    raise ValueError(f"Expected JointState on {topic}")
                plan.motion.observe(topic, message.log_time, header_ns, decoded.name, decoded.position)
                continue
            if hand_tracks:
                for track in hand_tracks:
                    track.observe(decoded, message.log_time, header_ns)
                if joint_key is None:
                    continue
            if joint_key == "public_command" or plan.public_state and joint_key == "observation.state":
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
                "cameras": [{"feature": key, "topic": ingest.source_topics[key]} for key in sorted(ingest.dimensions)],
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
        live_recording and live_recording.get("timing", {}).get("joint_timestamp_policy") == JOINT_TIMESTAMP_POLICY
    )
    original_actions = ingest.raw_cameras.get("action", ())
    source_clocks: dict[str, str] = {}
    for collection in (() if correction or plan.snapshot or plan.motion else (ingest.streams, ingest.raw_cameras)):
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
            if topic and declaration.get("required", True) and declaration.get("missing") == "presence_and_validity":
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
        ingest.source_topics.update({"observation.state": plan.motion.state_topic, "action": plan.motion.action_topic})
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
    canonical_x1 = plan.ordinary_x1 and native_x1 and not (plan.event_training or plan.public_state or session or correction)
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
    frozen = {"observation.state": plan.motion.state_names, "action": plan.motion.action_names} if plan.motion else {}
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
        _joint_indices(tuple(combined_names), tuple(output_names)) if combined_names != output_names else None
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
                ingest.streams[key] = [(stamp, joint_vector(message, stream_names)) for stamp, message in samples]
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
    values = {key: sample[1] if sample is not None else placeholders[key] for key, sample in selected.items()}
    if proj.extra_keys:
        values["action"] = values["action"] + [v for key in proj.extra_keys.values() for v in values[key]]
    if proj.output_order is not None:
        values["action"] = [values["action"][i] for i in proj.output_order]
    row: dict[str, Any] = {"values": values}
    if proj.live_recording is None:
        ages = [(stamp - selected[key][0]) / 1e9 if selected[key] is not None else -1.0 for key in keys]
        row.update({
            "source_times": [(selected[key][0] - origin) / 1e9 if selected[key] is not None else -1.0 for key in keys],
            "source_available": [float(selected[key] is not None) for key in keys],
            "source_valid": [
                float(selected[key] is not None and stamp - selected[key][0] <= max_ages.get(key, sample_max_age(key)))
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
            [value >= 0 and 0 <= stamp - value <= sample_max_age("action") for value in axis_times[1]]
            if axis_times
            else [False] * len(proj.action_names)
        )
        row["action_valid"] = valid
        row["source_valid"][keys.index("action")] *= float(all(valid))
        usable = all(row["source_valid"][index] for index, key in enumerate(keys) if required_stream(key))
        if not usable:
            audit["rejected_frames"] += 1
            audit["retained_frames"] -= 1
            return None
    elif plan.event_training:
        values["action"], row["action_valid"], row["action.source_time_ns"] = plan.event_grid.sample(stamp, fps)
    elif proj.partial_action:
        axis_sample = latest_sample(proj.action_axis_samples, stamp, plan.joint_max_age_ns)
        row["action_valid"] = (
            [bool(value) for value in axis_sample[1]] if axis_sample else [False] * len(proj.action_names)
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
    audit: dict[str, Any] = {"source_counts": {key: len(samples) for key, samples in ingest.streams.items()}}
    placeholders: dict[str, Any] = {}
    for key, shape in (ingest.dimensions.items() if not plan.snapshot and not plan.require_body else []):
        import numpy as np

        filename = staging / key / "missing.png"
        if not cv2.imwrite(str(filename), np.zeros(shape, dtype=np.uint8)):
            raise RuntimeError(f"Cannot write masked camera placeholder: {key}")
        placeholders[key] = str(filename)
    for key in ingest.streams:
        if plan.require_body and (key in ("observation.state", "action") or key in ingest.dimensions):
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
                proj.original_actions, ingest.header_stamps.get("action", []), proj.source_clocks["action"]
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
        live_camera_keys = [key for key in declared if key in ingest.dimensions] if declared else sorted(ingest.dimensions)
        live_source_keys = sorted(["action", "observation.state", *live_camera_keys])
        audit["grid_clock"] = "ros_epoch"

    camera_max_age_ns = CAMERA_MAX_AGE_NS if plan.ordinary else LEGACY_CAPTURE_CAMERA_MAX_AGE_NS
    max_ages = dict(plan.max_ages)
    max_ages.update(dict.fromkeys(ingest.dimensions, camera_max_age_ns))
    required_body = ("observation.state",) if plan.event_training else ("observation.state", "action")
    body_ready_ns = first_complete_body_source(proj.axis_source_times, proj.names, required_body) if plan.require_body else None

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

        audit["staged_compressed_frames"] = stage_selected_images(source, staging, ingest.deferred_image_topics, episodes)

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
                if proj.use_public or (proj.use_wire and proj.wire_actions_present) or (plan.historical and proj.original_actions)
                else "no published target observed"
                if plan.historical or proj.use_wire or ingest.source_topics["action"] == plan.public_command_topic
                else "native published action target; measured state is observation.state"
            )
    if proj.fixed_body:
        body_units = proj.live_recording["body"].get("units") if proj.live_recording else ["rad"] * len(proj.names)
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
            manifest["binary_hand_groups"] = [g for g, n in proj.grips.groups.items() if n in proj.grips.names]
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
        event_identity = {key: plan.recorded_info[key] for key in ("profile_id", "revision") if plan.recorded_info.get(key)}
        manifest["public_servo_actions"] = dict(file=ingest.event_file, count=ingest.event_count, **event_identity)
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


def prepare_mcap(
    source: Path,
    staging: Path,
    fps: int,
    task: str,
    robot_type: str,
    progress: ExportProgress | None = None,
    action_sources: list | None = None,
    record_hands=None,
    training_schema="auto",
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
    progress.update("对齐完成", 30, sum(map(len, aligned.episodes)), sum(map(len, aligned.episodes)), "帧", force=True)
    return path

def _normalize_json_value(value: Any) -> Any:
    """Recursively normalize nested tuples/dicts/lists without a JSON roundtrip."""
    if isinstance(value, dict):
        return {key: _normalize_json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_normalize_json_value(item) for item in value]
    return value


def resolve_export_video_threads(cpu_count: int | None = None) -> int:
    """Return bounded libx264 thread count for offline LeRobot MP4 export."""
    cores = max(1, int(cpu_count if cpu_count is not None else (os.cpu_count() or 2)))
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
    progress = ExportProgress(Path(manifest['progress_path']) if manifest.get('progress_path') else None)
    total_frames = sum(map(len, manifest['episodes']))
    total_videos = len(manifest['episodes']) * len(manifest['dimensions'])
    written_frames = encoded_videos = 0
    def work_percent():
        return 30 + 35 * written_frames / max(1, total_frames) + 30 * encoded_videos / max(1, total_videos)
    joint_names = {'observation.state': manifest['joint_names'],
                   'action': manifest.get('action_joint_names', manifest['joint_names'])}
    features = {key: {'dtype': 'float32', 'shape': (len(names),), 'names': names}
                for key, names in joint_names.items()}
    for key in joint_names:
        if key in manifest.get('joint_units', {}):
            features[key]['units'] = manifest['joint_units'][key]
        if manifest.get('grip_contract_version'):
            features[key]['hc.grip_contract_version'] = manifest['grip_contract_version']
            if key == 'observation.state':
                features[key]['hc.grip_state_semantics'] = 'previous_command_target'
                if manifest.get('public_action_schema'):
                    topics = set(manifest['binary_hand_sources'][key].values())
                    if len(topics) == 1:
                        features[key]['hc.grip_state_topic'] = topics.pop()
        if manifest.get('binary_hand_sources'):
            features[key]['hc.hand_semantics'] = {
                group: 'binary_grasp' for group in manifest.get('binary_hand_groups',
                [name.removesuffix('_grip')+'_hand' for name in manifest['binary_hand_sources'][key]])}
    public_actions = manifest.get('public_action_schema')
    if public_actions:
        features['action']['hc.public_servo_actions'] = public_actions
    shared_training = 'live_camera_keys' in manifest
    for key, names in manifest.get('numeric_names', {}).items():
        features[key] = {'dtype': 'float32', 'shape': (len(names),), 'names': names}
    for key, shape in manifest['dimensions'].items():
        features[key] = {'dtype': 'video', 'shape': tuple(shape), 'names': ['height', 'width', 'channels']}
    if not shared_training:
        features['observation.source_time'] = {'dtype': 'float64', 'shape': (len(manifest['source_keys']),), 'names': manifest['source_keys']}
        features['observation.recording_time'] = {'dtype': 'float64', 'shape': (1,), 'names': ['seconds_since_first_log_time']}
    if manifest.get('correction') or manifest.get('session'):
        features['intervention'] = {'dtype': 'bool', 'shape': (1,), 'names': ['human_action']}
    if manifest.get('correction') or manifest.get('action_axis_validity'):
        features['action.valid'] = {'dtype': 'bool', 'shape': (len(joint_names['action']),), 'names': joint_names['action']}
    if manifest.get('state_axis_validity'):
        features['observation.state_valid'] = {
            'dtype': 'bool', 'shape': (len(joint_names['observation.state']),), 'names': joint_names['observation.state']}
    live_fields = {}
    if manifest.get('binary_hand_sources') or manifest.get('hc_motion_capture_contract'):
        live_fields = {'observation.state_time_ns': joint_names['observation.state'], 'action.source_time_ns': joint_names['action']}
    if 'live_camera_keys' in manifest:
        live_fields = {'observation.timestamp_ns': ['ros_epoch'],
                       'observation.source_timestamp_ns': manifest.get('live_source_keys', manifest['source_keys']),
                       'observation.state_time_ns': joint_names['observation.state'],
                       'action.source_time_ns': joint_names['action']}
        if manifest['live_camera_keys']:
            live_fields['observation.camera_time_ns'] = manifest['live_camera_keys']
    for field, axes in live_fields.items():
        features[field] = {'dtype': 'int64', 'shape': (len(axes),), 'names': axes}
    if not shared_training and 'sync_audit' in manifest:
        for field in ('source_available', 'source_valid', 'source_age'):
            features['observation.' + field] = {'dtype': 'float32', 'shape': (len(manifest['source_keys']),), 'names': manifest['source_keys']}
    if manifest.get('capture_snapshot'):
        from humanoid_upload.capture_plan import LEROBOT_GENERATED_FEATURES, validate_lerobot_info
        snapshot = manifest['capture_snapshot']
        for name, declaration in snapshot['output']['features'].items():
            source = snapshot['effective_adapter']['feature_sources'].get(name, name)
            if source in features and features[source]['dtype'] in ('float32', 'float64'):
                # JointState contains float64. Preserve it when the shared MCAP/LeRobot
                # contract explicitly requires that precision.
                if declaration['dtype'] in ('float32', 'float64'):
                    features[source]['dtype'] = declaration['dtype']
                if declaration.get('units'):
                    features[source]['units'] = declaration['units']
        validate_lerobot_info(manifest['capture_snapshot'], {'fps': manifest['fps'], 'codebase_version': 'v3.0',
            'features': {**LEROBOT_GENERATED_FEATURES, **_normalize_json_value(features)}})
    repo_id = 'local/' + re.sub('[^a-zA-Z0-9_-]', '_', destination.name)
    class TeleopLeRobotDataset(LeRobotDataset):
        def add_frame(self, frame: dict, *, video_paths: dict[str, str] | None = None) -> None:
            if video_paths is None:
                return super().add_frame(frame)
            from lerobot.datasets.utils import DEFAULT_FEATURES, validate_frame

            for name in frame:
                if hasattr(frame[name], 'numpy') and not isinstance(frame[name], np.ndarray):
                    frame[name] = frame[name].numpy()
            non_video_features = {
                k: v for k, v in self.features.items()
                if k not in video_paths and k not in DEFAULT_FEATURES
            }
            validate_frame(frame, non_video_features)
            validated = getattr(self, '_validated_video_paths', None)
            if validated is None:
                validated = {}
                self._validated_video_paths = validated
            for key, path in video_paths.items():
                if key not in self.features or self.features[key]['dtype'] not in ('image', 'video'):
                    raise ValueError(f"Unexpected video feature: {key}")
                cache_key = (key, str(path))
                if cache_key not in validated:
                    expected_shape = tuple(self.features[key]['shape'])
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
            episode_index = self.episode_buffer['episode_index']
            frame_index = self.episode_buffer['size']
            timestamp = frame.pop('timestamp') if 'timestamp' in frame else frame_index / self.fps
            self.episode_buffer['frame_index'].append(frame_index)
            self.episode_buffer['timestamp'].append(timestamp)
            self.episode_buffer['task'].append(frame.pop('task'))
            for key in frame:
                self.episode_buffer[key].append(frame[key])
            ep_videos = getattr(self, '_episode_video_paths', None)
            if ep_videos is None:
                ep_videos = {}
                self._episode_video_paths = ep_videos
            for key, path in video_paths.items():
                path_str = str(path)
                self.episode_buffer[key].append(path_str)
                ep_videos.setdefault((episode_index, key), []).append(path_str)
            self.episode_buffer['size'] += 1

        def _encode_temporary_episode_video(self, video_key, episode_index):
            nonlocal encoded_videos
            progress.update('编码视频', work_percent(), encoded_videos, total_videos, '路视频', force=True)
            temp_path = Path(tempfile.mkdtemp(dir=self.root)) / f"{video_key}_{episode_index:03d}.mp4"
            def encoded_frame(current, total):
                progress.update(f'编码视频 {encoded_videos + 1}/{total_videos}',
                                work_percent() + 30 * current / max(1, total) / max(1, total_videos),
                                current, total, '帧')
            ep_videos = getattr(self, '_episode_video_paths', None)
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
            progress.update('合并视频', work_percent(), encoded_videos, total_videos, '路视频', force=True)
            return temp_path

    dataset = TeleopLeRobotDataset.create(repo_id=repo_id, root=destination, fps=manifest['fps'],
                                         robot_type=manifest['robot_type'], features=features,
                                         use_videos=True, vcodec="h264", video_backend="pyav")
    body_action_counts = {}
    grip_counts = {}
    if shared_training:
        # 0.7.1 writes floating extrema even for integer and boolean features.
        # Cast only episode statistics before 0.4.3 serializes them to Parquet/JSON.
        save_metadata = dataset.meta.save_episode

        def save_shared_metadata(episode_index, episode_length, episode_tasks, episode_stats, episode_metadata):
            if 'first_complete_body_source_ns' in manifest.get('sync_audit', {}):
                from lerobot.datasets.compute_stats import get_feature_stats

                # Ordinary MCAP exports have a single episode. The v3 count is a
                # scalar sample count; include genuine per-axis counts in teleop_sync.
                rows = manifest['episodes'][episode_index]
                action_axes = (joint_names['action'] if public_actions else
                               manifest['robot_api_info']['recording']['body']['model_names'])
                grip_names = manifest.get('nullable_logical_grips', ())
                for feature, names in joint_names.items():
                    columns = list(dict.fromkeys([*(action_axes if feature == 'action' else ()), *grip_names]))
                    if not columns:
                        continue
                    matrix = np.asarray([row['values'][feature] for row in rows], dtype=np.float32)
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
                        valid_stats = get_feature_stats(finite[:, None], axis=0, keepdims=False) if len(finite) else {}
                        for key, value in stats.items():
                            if key != 'count':
                                value[i] = valid_stats[key][0] if len(finite) else float(key == 'std')
            for stats in episode_stats.values():
                for key in ('min', 'max'):
                    stats[key] = np.asarray(stats[key], dtype=np.float64)
            return save_metadata(episode_index, episode_length, episode_tasks, episode_stats, episode_metadata)

        dataset.meta.save_episode = save_shared_metadata
    for episode in manifest['episodes']:
        for row in episode:
            frame = {'task': manifest['task']}
            video_paths = {}
            for key, value in row['values'].items():
                if key in manifest['dimensions']:
                    video_paths[key] = value
                else:
                    frame[key] = np.asarray(value, dtype=features[key]['dtype'])
            if not shared_training:
                frame['observation.source_time'] = np.asarray(row['source_times'], dtype=np.float64)
                frame['observation.recording_time'] = np.asarray([row['grid_time']], dtype=np.float64)
            if manifest.get('correction') or manifest.get('session'):
                frame['intervention'] = np.asarray([True if manifest.get('correction') else row['intervention']], dtype=bool)
            if manifest.get('correction') or manifest.get('action_axis_validity'):
                frame['action.valid'] = np.asarray(row['action_valid'], dtype=bool)
            if manifest.get('state_axis_validity'):
                frame['observation.state_valid'] = np.asarray(row['state_valid'], dtype=bool)
            if not shared_training and 'sync_audit' in manifest:
                for field in ('source_available', 'source_valid', 'source_age'):
                    frame['observation.' + field] = np.asarray(row[field], dtype=np.float32)
            for field in live_fields:
                frame[field] = np.asarray(row[field], dtype=features[field]['dtype'])
            dataset.add_frame(frame, video_paths=video_paths)
            written_frames += 1
            progress.update('写入样本', work_percent(), written_frames, total_frames, '帧')
        # The official parallel worker bypasses our per-episode encoder override.
        dataset.save_episode(parallel_encoding=False)
    progress.update("整理元数据", 95, force=True)
    dataset.finalize()
    loaded = LeRobotDataset(repo_id, root=destination, video_backend='pyav')
    if len(loaded) != sum(map(len, manifest['episodes'])):
        raise RuntimeError('Official LeRobot loader frame count mismatch')
    progress.update('校验数据集', 96, force=True)
    # Decode video too, not just metadata/parquet.
    offset = 0
    for episode in manifest['episodes']:
        loaded[offset]
        loaded[offset + len(episode) - 1]
        offset += len(episode)
        progress.update('校验数据集', 96 + 3 * offset / max(1, total_frames), offset, total_frames, '帧')
    synchronization = {key: manifest[key] for key in ('source_topics', 'origin_log_time_ns', 'source_keys', 'joint_names')}
    if manifest.get('binary_hand_sources'):
        synchronization['binary_hand_sources'] = manifest['binary_hand_sources']
        synchronization['binary_grasp'] = dict(unit='1', open=0, closed=1,
            state=('previous_command_target' if manifest.get('grip_contract_version')
                   else 'observed aperture or measured posture'), action='published target')
    if 'robot_api_info' in manifest:
        synchronization['robot_api_info'] = manifest['robot_api_info']
    synchronization['action_joint_names'] = joint_names['action']
    synchronization['action_sources'] = manifest.get('action_sources', [])
    synchronization['action_semantics'] = manifest.get('action_semantics', 'upstream_command_not_execution')
    if manifest.get('state_axis_validity'):
        synchronization['state_axis_validity'] = (
            'observation.state_valid follows observation.state names; false for absent, NaN or stale axes; '
            'numeric placeholders hold the last measured position or zero before its first sample')
    synchronization['action_axis_validity'] = bool(manifest.get('action_axis_validity'))
    synchronization['joint_alignment'] = 'observation.state uses feedback joints; action uses commanded joints; ordered by joint name, no feedback substituted for absent commands'
    synchronization['task'] = manifest['task']
    synchronization['source_frame_ids'] = manifest.get('source_frame_ids', {})
    synchronization['sync_audit'] = manifest.get('sync_audit', {})
    synchronization['missing_policy'] = 'all sources: hold last observed value when stale, source_valid=0; before first sample use zero numeric/black image placeholders with source_available=0, source_valid=0 and source_time/source_age=-1; no future samples used'
    synchronization['auxiliary_policy'] = 'causal last observed value; never gates row selection; source_available=0 and value=0/source_time=-1/source_age=-1 before first sample; source_valid=0 when missing or stale; stale velocity is not asserted to remain active'
    synchronization.update({'clock': 'per stream: ROS header stamp when every message has a unique stamp within -20 ms..+2 s of its MCAP log_time, otherwise MCAP log_time (wall receive time); see sync_audit.source_clocks', 'selection': 'one recording is one episode, full MCAP log_time span on fixed FPS grid; causal last sample, no rows deleted for missing/stale values', 'state_action_max_age_seconds': manifest.get('joint_max_age_ns', DEFAULT_EXPORT_MAX_AGE_NS) / NSEC, 'camera_max_age_seconds': manifest.get('camera_max_age_ns', LEGACY_CAPTURE_CAMERA_MAX_AGE_NS) / NSEC, 'source_mcap_preserved': True, 'images': 'H.264 MP4 with no B frames, CRF 23; short episodes stream-concatenated without padding or dropping frames', 'joint_position_units': 'source ROS JointState units (revolute radians, prismatic meters)' })
    if 'live_camera_keys' in manifest:
        synchronization.update(clock='per sample: plausible ROS header stamp, otherwise MCAP receive time',
                               grid='integer ROS epoch, nearest nanosecond (half up)',
                               timestamp_units='absolute ROS nanoseconds; missing source=-1',
                               missing_policy='last finite value and source stamp per axis; before first use zero and -1; validity masks mark missing/stale axes',
                               auxiliary_policy='training columns follow the recorded body, optional selected hands, explicit extra action sources and declared RGB cameras')
    if 'first_complete_body_source_ns' in manifest.get('sync_audit', {}):
        synchronization['body_action_valid_counts'] = body_action_counts
        synchronization['body_action_statistics'] = ('finite body actions only; undefined statistics for axes with '
                                                     'zero valid samples use std=1 and zero for other statistics')
        synchronization.update(selection='ROS-epoch grid after first body state/action values and all selected camera frames; '
                               'startup offsets reported in sync_audit; all subsequent grid ticks retained',
                               missing_policy='body state retains its last measured value; missing or stale body actions are NaN '
                               'with action.valid=false and their last observed source time; optional sources retain their own missing policy')
    if manifest.get('nullable_logical_grips'):
        synchronization['logical_grip_valid_counts'] = grip_counts
        synchronization['logical_grip_statistics'] = ('finite binary values only; zero valid samples use std=1 '
                                                       'and zero for other statistics')
        synchronization['state_axis_validity'] = ('body state holds its last measured position; selected logical grip '
                                                  'states use NaN for unknown, invalid or stale values')
        synchronization['missing_policy'] += ('; selected logical grip state and action fields use NaN/false for '
                                              'unknown, invalid or stale values with the last real bit timestamp or -1')
    if manifest.get('sync_audit', {}).get('joint_timestamp_policy') == JOINT_TIMESTAMP_POLICY:
        synchronization['clock'] = ('joint streams retain positive ROS header stamps, including delayed samples; '
                                    'unstamped joints use receipt time; negative and more than 20 ms future stamps '
                                    'are discarded. Cameras use plausible header stamps or receipt time.')
    if manifest.get('capture_snapshot'):
        synchronization.update(clock='MCAP log_time (wall receive time), preserved for all snapshot streams',
            selection='original state log_time samples, original frame count and frequency',
            missing_policy='absent optional streams remain absent; unsupported per-frame gaps stop export',
            auxiliary_policy='actual causal samples only; no numeric or image placeholders')
    if manifest.get('hc_motion_capture_contract'):
        synchronization.update(hc_motion_capture_contract=manifest['hc_motion_capture_contract'],
            logical_grip_topic=manifest['motion_grip_topic'],
            clock='state MCAP log_time for frames; original ROS headers in state_time_ns and action.source_time_ns',
            selection='original state log_time samples; every declared joint requires a causal source within 30 ms',
            missing_policy='missing or stale required body or logical grip evidence rejects conversion; raw MCAP retained')
    if manifest.get('correction'):
        synchronization.update(correction=manifest['correction'], initial_observations=manifest['initial_observations'],
            clock='MCAP log_time equals original source header or final HC send time; receive provenance retained in source',
            selection='one correction identity; continuous valid subepisodes split at gaps; recording_time preserves original offsets',
            intervention_semantics='true means human action, not success; outcome unknown')
    if manifest.get('session'):
        synchronization.update(session=manifest['session'],
            intervention_semantics='true during human-control intervals; false outside; not a success label')
    if public_actions:
        synchronization.update({
            'hc.public_servo_actions': public_actions,
            'public_action_valid_counts': {**body_action_counts, **grip_counts.get('action', {})},
            'selection': 'ROS-epoch grid after complete measured body state and selected cameras',
            'action_selection': 'latest selected public Servo event per axis at or before the epoch tick within the joint freshness limit',
            'action_clock': 'positive ROS header or MCAP log_time if unstamped',
            'joint_alignment': 'observation.state follows the measured layout; action follows public command axes and pose components',
            'missing_policy': 'absent or stale public action is NaN/false/-1; state and cameras use their declared causal policies',
            'auxiliary_policy': 'selected logical hand states and declared RGB cameras use their recorded observations',
        })
    if public_events := manifest.get('public_servo_actions'):
        filename = public_events['file']
        shutil.copyfile(manifest_path.parent / filename, destination / 'meta' / filename)
        synchronization['public_servo_actions'] = public_events
    (destination / 'meta' / 'teleop_sync.json').write_text(json.dumps(synchronization, ensure_ascii=False, indent=2))
    return {'path': str(destination), 'format': 'lerobot', 'frames': len(loaded), 'episodes': len(manifest['episodes']), 'fps': manifest['fps'], 'cameras': list(manifest['dimensions']), 'episode_lengths': [len(episode) for episode in manifest['episodes']], 'image_storage': 'mp4_h264', 'sync_audit': manifest.get('sync_audit', {})}


def export_mcap(source, destination, fps=20, task='teleoperation', robot_type='x1', action_sources=None, record_hands=None, training_schema='auto') -> dict:
    executable = ensure_export_available()
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if isinstance(fps, bool) or not isinstance(fps, int) or not 1 <= fps <= 120:
        raise ValueError('fps must be an integer between 1 and 120')
    if destination.exists():
        raise FileExistsError(f'Destination already exists: {destination}')
    destination.parent.mkdir(parents=True, exist_ok=True)
    progress = ExportProgress(progress_path(destination))
    progress.update('等待转换', 0, force=True, reset=True)
    with tempfile.TemporaryDirectory(prefix='.lerobot-staging-', dir=destination.parent) as directory:
        manifest = prepare_mcap(source, Path(directory), fps, task, robot_type, progress, action_sources, record_hands, training_schema)
        staged_dataset = Path(directory) / 'dataset'
        writer_env = {key: value for key, value in os.environ.items() if key not in ('PYTHONPATH', 'PYTHONHOME')}
        process = subprocess.run([executable, str(Path(__file__).resolve()), '--write-manifest', str(manifest), str(staged_dataset)], capture_output=True, text=True, env=writer_env)
        if process.returncode:
            raise RuntimeError('LeRobot writer failed: ' + process.stderr[-6000:])
        result = json.loads(process.stdout.strip().splitlines()[-1])
        prepared = json.loads(manifest.read_text())
        if prepared.get('capture_snapshot'):
            from humanoid_upload.capture_plan import validate_lerobot_info
            from humanoid_upload.common import atomic_json, read_json
            snapshot = prepared['capture_snapshot']
            presence = validate_lerobot_info(snapshot, read_json(staged_dataset / 'meta/info.json'))
            atomic_json(staged_dataset / 'capture-context.json', {'schema_version': 'hc-capture-context/v1',
                'recording_id': snapshot['recording_id'], 'capture_snapshot': snapshot, 'feature_presence': presence})
        from middleware.core.recording.takeover_log import takeover_file
        takeovers = takeover_file(source)
        if takeovers:
            shutil.copyfile(takeovers, staged_dataset / 'meta/takeovers.json')
        if destination.exists():
            raise FileExistsError(f'Destination was created during export: {destination}')
        staged_dataset.rename(destination)
        result['path'] = str(destination)
        from middleware.core.recording.artifact_state import atomic_json
        atomic_json(destination / '.hc-export-complete.json', {'source':str(source), 'frames':result['frames'], 'complete':True})
        progress.update('转换完成', 100, result['frames'], result['frames'], '帧', state='completed', force=True)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source')
    parser.add_argument('destination')
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument('--task', default='teleoperation')
    parser.add_argument('--robot-type', default='x1')
    parser.add_argument('--action-sources', default='[]', help='JSON action topic/name/unit/age mappings')
    parser.add_argument('--training-schema', choices=('auto', 'shared'), default='auto',
                        help='shared projects historical native X1 into the ordinary ServoJ training schema; unverifiable body labels are masked')
    parser.add_argument('--record-hands', metavar='GROUPS',
                        help='comma-separated recorded hand groups, or none/left/right/both (default: auto)')
    parser.add_argument('--write-manifest', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        result = write_dataset(Path(args.source), Path(args.destination)) if args.write_manifest else export_mcap(args.source, args.destination, args.fps, args.task, args.robot_type, json.loads(args.action_sources), args.record_hands, args.training_schema)
        print(json.dumps(result, ensure_ascii=False))
    except Exception as error:
        if not args.write_manifest:
            ExportProgress(progress_path(Path(args.destination).resolve())).update('转换失败', 0, state='error', error=str(error)[-2000:], force=True)
        print(str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
