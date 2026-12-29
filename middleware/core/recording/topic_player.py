from __future__ import annotations

import hashlib
import json
import re
import logging
import math
import threading
import time
from pathlib import Path
from typing import Any, Callable

from mcap.reader import make_reader

from ..robot.binary_grip import BinaryGrip
from .recording_cdr import position_label, read_joint_state
from ..robot.robot_api import GRIP_TARGETS, SERVO_J_COMMANDED_STATE
from .topic_recorder import PUBLISHED_WIRE_METADATA, RECORDING_METADATA_NAME, read_recording_metadata


logger = logging.getLogger("hc_teleop_middleware.player")


# The eight x1 profile inputs at dbdee2498e50f0efba069fea998111a02348203b
# hash to this revision. Both arm chains and the waist have identity SI scales.
_X1_MOTION_REVISION = '0098e3161b52f196aabbaa869067e770fd9e61b4775fbc120c3e0fc75b9bc16c'
_X1_MOTION_JOINTS = {
    f'{side}_joint_{i}': f'Joint{i}_{suffix}'
    for side, suffix in (('left', 'L'), ('right', 'R')) for i in range(1, 8)
}
_X1_MOTION_JOINTS.update(zip(('waist_joint_1', 'waist_joint_2', 'waist_joint_3'),
                             ('leg_1', 'leg_2', 'zhi')))
_ARM_ACTION = '/action/joint_states'
_PUBLISHED_ACTION = '/internal/recording/published_action'


_DEFAULT_PUBLICATION_RECEIPTS = Path(__file__).resolve().parents[3] / 'runtime' / 'publication_receipts'
_PUBLICATION_RECEIPTS = _DEFAULT_PUBLICATION_RECEIPTS


def _publication_receipts_dir() -> Path:
    if _PUBLICATION_RECEIPTS != _DEFAULT_PUBLICATION_RECEIPTS:
        return _PUBLICATION_RECEIPTS
    from ..host_state import resolve_runtime_root

    return resolve_runtime_root() / 'publication_receipts'


def _published_native_arm(stream, reader, active_profile, active_api):
    """Accept a writer proof or a local receipt issued against the driver publication log."""
    proof = None
    session = {}
    for record in reader.iter_metadata():
        if record.name == PUBLISHED_WIRE_METADATA:
            if proof is not None:
                raise ValueError('ambiguous native arm publication evidence')
            proof = record.metadata
        elif record.name == RECORDING_METADATA_NAME:
            session = record.metadata
    receipt = None
    recording_id = session.get('recording_id', '')
    if re.fullmatch('[0-9a-f]{32}', recording_id):
        try:
            receipt = json.loads((_publication_receipts_dir() / (recording_id + '.json')).read_text())
        except FileNotFoundError:
            pass
    if receipt is None and proof is None:
        return False
    recorded = json.loads(session.get('robot_api_info') or '{}')
    current = json.loads(active_api.get('robot_api_info') or '{}')
    if (not active_profile or active_profile == 'x1' or session.get('profile_id') != active_profile
            or session.get('capture_mode') or session.get('capture_snapshot') or session.get('capture_snapshots')
            or session.get('robot_api_schema') or active_api.get('robot_api_schema')
            or recorded.get('profile_id') != active_profile or current.get('profile_id') != active_profile
            or not recorded.get('revision') or recorded['revision'] != current.get('revision')):
        raise ValueError('native arm replay requires the matching recorded driver profile revision')
    summary = reader.get_summary()
    arm_channels = [c for c in summary.channels.values() if c.topic == _ARM_ACTION]
    if len(arm_channels) == 1:
        channel = arm_channels[0]
        count = summary.statistics.channel_message_counts.get(channel.id, 0)
        schema = summary.schemas.get(channel.schema_id)
        if channel.message_encoding == 'cdr' and schema and schema.name == 'sensor_msgs/msg/JointState' and count > 0:
            if receipt is not None:
                # Verify the same open stream the reader will consume. The receipt
                # lives outside the upload directory and cannot be supplied by an MCAP.
                position = stream.tell()
                try:
                    stream.seek(0)
                    digest = hashlib.sha256()
                    for block in iter(lambda: stream.read(1024 * 1024), b''):
                        digest.update(block)
                finally:
                    stream.seek(position)
                expected = dict(schema='hc-verified-driver-publication/v1', recording_id=recording_id,
                                sha256=digest.hexdigest(), profile_id=active_profile,
                                profile_revision=current['revision'], topic=_ARM_ACTION, message_count=count)
                if receipt != expected:
                    raise ValueError('recording does not match the local driver publication receipt')
                return expected['sha256']
            if proof == {'topic': _ARM_ACTION, 'source': 'driver_publish_cdr', 'message_count': str(count)}:
                return True
    raise ValueError('incomplete native arm publication evidence')


class _GripReplay:
    """Replace native hand commands independently where the MCAP contains published public bits."""

    def __init__(self, groups, topic):
        self.topic = topic
        self.sides = {}
        for group in groups.values():
            if group.get('command_semantics') == 'binary_grasp':
                name = group['joint_names'][0]
                self.sides[name] = (group['native_command_topic'],
                                    BinaryGrip.from_description(name, group['grip_calibration']))
        suffix = '.action' if self.topic == GRIP_TARGETS else ''
        self.fields = {name + suffix: name for name in self.sides}
        self.signatures = [field.encode() + bytes(1) for field in self.fields]

    def bits(self, data):
        # Most legacy public messages contain arms only.
        if not any(marker in data for marker in self.signatures):
            return
        fields = read_joint_state(data)
        if len(fields.name) != len(fields.position) or len(set(fields.name)) != len(fields.name):
            raise ValueError('malformed public commanded JointState')
        for field, bit in zip(fields.name, fields.position):
            if field in self.fields:
                if bit not in (0.0, 1.0):
                    raise ValueError(f'invalid recorded {field}: expected 0 or 1')
                yield self.fields[field], bit, fields.header_prefix

    def native_topics_to_replace(self, reader, available, needs_hand_evidence):
        # Only scan for a side if an alternative recorded source actually competes.
        # If no arm command exists, also confirm that the file contains a hand command.
        needed = {name for name, (topic, _) in self.sides.items()
                  if topic in available or '/io_teleop/joint_cmd_finger_' + name.split('_')[0] in available}
        found = set()
        if needed or needs_hand_evidence:
            for schema, channel, message in reader.iter_messages(topics=[self.topic]):
                if schema and schema.name == 'sensor_msgs/msg/JointState' and channel.message_encoding == 'cdr':
                    found.update(name for name, _, _ in self.bits(message.data))
                    if found and needed <= found:
                        break
        return {self.sides[name][0] for name in found}


class _X1MotionReplay:
    """Translate verified, public-name X1 movements to the v23 model at playback."""

    def __init__(self, recording, active):
        if (recording.get('robot_api_schema') != 'hc-robot-api/v1'
                or recording.get('robot_api_revision') != _X1_MOTION_REVISION):
            raise ValueError('X1 drive replay needs a verified historical joint mapping revision')
        current = json.loads(active.get('robot_api_info') or '{}')
        joints = {j['public_name']: j for j in current.get('joints', [])}
        for public, model in _X1_MOTION_JOINTS.items():
            joint = joints.get(public, {})
            if (joint.get('model_name'), joint.get('unit'), joint.get('scale'), joint.get('offset')) != (
                    model, 'rad', 1., 0.):
                raise ValueError(f'active X1 joint mapping differs for {public}')
        self.layout = None

    def command(self, data):
        from rclpy.serialization import deserialize_message, serialize_message
        from sensor_msgs.msg import JointState
        msg = deserialize_message(data, JointState)
        if (not msg.name or len(msg.position) != len(msg.name)
                or not all(math.isfinite(q) for q in msg.position)):
            raise ValueError('X1 public drive replay requires finite recorded action positions')
        if self.layout is None or msg.name != self.layout[0]:
            if len(set(msg.name)) != len(msg.name) or any(n not in _X1_MOTION_JOINTS for n in msg.name):
                raise ValueError(f'unverified or duplicate X1 actuator names: {msg.name}')
            self.layout = (msg.name, [_X1_MOTION_JOINTS[n] for n in msg.name])
        msg.name = self.layout[1]
        return serialize_message(msg)


class TopicPlayer:
    """MCAP dataset player for replaying ROS 2 messages to drive simulation or real robot."""

    def __init__(
        self,
        directory: Path,
        ros_bridge_provider: Callable[[], Any],
        state_callback: Callable[[str, dict[str, Any]], None] | None = None,
        active_profile_provider: Callable[[], str] | None = None,
        active_api_metadata_provider: Callable[[], dict] | None = None,
    ):
        self.directory = directory
        self._get_ros = ros_bridge_provider
        self._state_callback = state_callback
        self._get_active_profile = active_profile_provider or (lambda: "")
        self._get_active_api_metadata = active_api_metadata_provider or (lambda: {})
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._play_generation = 0
        self._stop_event = threading.Event()
        self._pause_event = threading.Event()
        self._pause_event.set()

        self._state = "idle"
        self._filename = ""
        self._speed = 1.0
        self._loop = False
        self._selected_topics: list[str] = []
        self._topic_remap: dict[str, str] = {}
        self._current_time_sec = 0.0
        self._duration_sec = 0.0
        self._current_message_index = 0
        self._total_messages = 0
        self._progress = 0.0
        self._error: str | None = None
        self._requires_reset = False
        self._home_available = False
        self._aligning = False
        self._replay_interlock_armed = False
        self._recorded_profile_id = ""

    def status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "state": self._state,
                "is_active": self._state in {"playing", "paused"},
                "aligning": self._aligning,
                "requires_reset": self._requires_reset,
                "home_available": self._home_available,
                "filename": self._filename,
                "speed": self._speed,
                "loop": self._loop,
                "progress": round(self._progress, 1),
                "current_time_sec": round(self._current_time_sec, 2),
                "duration_sec": round(self._duration_sec, 2),
                "current_message": self._current_message_index,
                "total_messages": self._total_messages,
                "selected_topics": list(self._selected_topics),
                "topic_remap": dict(self._topic_remap),
                "error": self._error,
                "recorded_profile_id": self._recorded_profile_id,
            }

    def _notify_state(self, event_type: str) -> None:
        callback = self._state_callback
        if callback is None:
            return
        try:
            callback(event_type, self.status())
        except Exception:
            logger.exception("Replay state callback failed for %s", event_type)

    def play(
        self,
        filename: str,
        speed: float = 1.0,
        loop: bool = False,
        mode: str = "drive",
        selected_topics: list[str] | None = None,
        topic_remap: dict[str, str] | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if self._requires_reset:
                raise RuntimeError("acknowledge replay reset before starting another replay")
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("a replay is already active")
            self._stop_locked()
            filename = Path(filename).name
            target = (self.directory / filename).resolve()
            if not target.is_file() or not target.is_relative_to(self.directory):
                raise FileNotFoundError(f"MCAP file not found: {filename}")

            from .public_servo import RECORDING_KEY, RECORDING_VERSION
            from .replay_alignment import PublicServoReplay

            recording_metadata = read_recording_metadata(target)
            active_api = self._get_active_api_metadata()
            published_only = mode == "published"
            if published_only:
                if (recording_metadata.get(RECORDING_KEY) != RECORDING_VERSION
                        or not active_api.get("robot_api_schema") or selected_topics is not None or topic_remap):
                    raise ValueError("Published target replay requires a marked Motion recording and automatic routing")
                mode = "drive"
            if mode == "drive" and active_api.get("robot_api_schema"):
                if recording_metadata.get("robot_api_schema") != active_api["robot_api_schema"]:
                    raise ValueError("drive replay requires public joint metadata; historical native-name recordings need explicit offline conversion")
                if recording_metadata.get("robot_api_revision") != active_api.get("robot_api_revision"):
                    raise ValueError("drive replay mapping revision differs; review and explicitly convert the recording first")
            recorded_profile = str(recording_metadata.get("profile_id", "")).strip()
            active_profile = str(self._get_active_profile() or "").strip()
            if (
                mode == "drive"
                and recorded_profile
                and active_profile
                and recorded_profile != active_profile
            ):
                raise ValueError(
                    "drive replay profile mismatch: recording="
                    f"{recorded_profile}, active={active_profile}"
                )

            public_servos = None
            if RECORDING_KEY in recording_metadata and not published_only:
                if mode != "drive":
                    raise ValueError("Marked public Servo recordings require fenced drive replay")
                public_servos = PublicServoReplay(recording_metadata, active_api, active_profile,
                                                  selected_topics, topic_remap)
            legacy_drive = mode == "drive" and public_servos is None
            public_replay = None
            if legacy_drive and active_profile == 'x1' and not active_api.get('robot_api_schema'):
                schema = recording_metadata.get('robot_api_schema')
                revision = recording_metadata.get('robot_api_revision')
                if schema or revision:
                    if recorded_profile != 'x1':
                        raise ValueError('public X1 drive replay requires the recorded profile_id')
                    public_replay = _X1MotionReplay(recording_metadata, active_api)

            self._filename = filename
            self._recorded_profile_id = recorded_profile
            self._speed = max(0.1, min(10.0, float(speed)))
            self._loop = bool(loop)
            self._requires_reset = False
            self._error = None
            self._current_time_sec = 0.0
            self._current_message_index = 0
            self._progress = 0.0

            with target.open("rb") as stream:
                reader = make_reader(stream)
                summary = reader.get_summary()
                if not summary or not summary.statistics:
                    raise ValueError(f"invalid or empty MCAP file: {filename}")
                stats = summary.statistics
                self._total_messages = stats.message_count
                start_ns = stats.message_start_time
                end_ns = stats.message_end_time
                self._duration_sec = (end_ns - start_ns) / 1e9 if end_ns > start_ns else 0.0

                avail_topics = {c.topic for c in summary.channels.values()}
                motion_source = None
                native_projection = None
                correction_hands = {}
                if legacy_drive:
                    from .capture_formats import frozen_motion_projection
                    frozen_motion = frozen_motion_projection(recording_metadata)
                    if frozen_motion and frozen_motion.native_state:
                        current = json.loads(active_api.get('robot_api_info') or '{}')
                        if (active_api.get('robot_api_schema') or active_profile != recorded_profile
                                or current.get('profile_id') != recorded_profile
                                or current.get('revision') != recording_metadata.get('hc_capture_driver_revision')
                                or current.get('endpoints', {}).get('commanded_joint_states') != SERVO_J_COMMANDED_STATE
                                or current.get('endpoints', {}).get('grip_targets') != GRIP_TARGETS):
                            raise ValueError('Frozen v23 drive replay requires the matching native profile revision')
                        motion_source, native_projection = SERVO_J_COMMANDED_STATE, frozen_motion
                    elif frozen_motion and not active_api.get('robot_api_schema'):
                        raise ValueError('Frozen Motion replay requires the matching Motion mapping revision')
                if legacy_drive and active_api.get('robot_api_schema'):
                    recorded_info = json.loads(recording_metadata.get('robot_api_info') or '{}')
                    if recorded_info.get('endpoints', {}).get('grip_targets') == GRIP_TARGETS:
                        # Correction slots rebuild /action from the owner's final evidence.
                        # Ordinary and full-session archives also contain candidate requests.
                        mode_tag = recording_metadata.get('capture_mode')
                        if mode_tag == 'corrections_only':
                            motion_source = _ARM_ACTION
                            current = json.loads(active_api.get('robot_api_info') or '{}')
                            for group in current.get('groups', {}).values():
                                if group.get('command_semantics') == 'binary_grasp':
                                    grip = BinaryGrip.from_description(group['joint_names'][0], group['grip_calibration'])
                                    correction_hands[group['native_command_topic']] = grip.command_names
                        elif mode_tag == 'full_session' or frozen_motion or not (recording_metadata.get('capture_snapshot')
                                                               or recording_metadata.get('capture_snapshots')):
                            motion_source = SERVO_J_COMMANDED_STATE
                x1_default = (not motion_source and legacy_drive and selected_topics is None
                              and 'x1' in {recorded_profile, active_profile})
                native_replay = (legacy_drive and (selected_topics is None or _ARM_ACTION in selected_topics)
                                 and not native_projection and _published_native_arm(stream, reader, active_profile, active_api))
                grips = None
                replaced_hands = set()
                hand_only = False
                public_topic = GRIP_TARGETS if motion_source or GRIP_TARGETS in avail_topics else SERVO_J_COMMANDED_STATE
                wants_public = selected_topics is None or public_topic in selected_topics
                if (legacy_drive and wants_public and not public_replay and not correction_hands
                        and (motion_source or not active_api.get('robot_api_schema')) and public_topic in avail_topics):
                    info = json.loads(active_api.get('robot_api_info') or '{}')
                    if info.get('recording', {}).get('name_domain') == 'public_name':
                        grips = _GripReplay(info['groups'], public_topic)
                if public_replay or x1_default or grips or motion_source:
                    counts = stats.channel_message_counts
                    action_topics = {c.topic for c in summary.channels.values() if counts.get(c.id, 0)
                                     and c.message_encoding == 'cdr' and c.schema_id in summary.schemas
                                     and summary.schemas[c.schema_id].name == 'sensor_msgs/msg/JointState'}

                    record_only = {m.metadata.get('topic') for m in reader.iter_metadata()
                                   if m.name == 'hc_teleop.record_only'}
                if x1_default or grips or motion_source:
                    source = motion_source or next((t for t in (_PUBLISHED_ACTION, '/io_teleop/joint_cmd')
                                   if t in avail_topics), _ARM_ACTION)
                    has_arm = source in action_topics and (source not in record_only or
                              source == _ARM_ACTION and native_replay) and not (
                        x1_default and source == _ARM_ACTION and '/events/recording/action_provenance' in avail_topics)
                    if has_arm and native_projection:
                        has_arm = any(native_projection.native_command(msg.name, msg.position)
                                      for schema, chan, packet in reader.iter_messages(topics=[motion_source])
                                      if chan.message_encoding == 'cdr' and schema and schema.name == 'sensor_msgs/msg/JointState'
                                      for msg in (read_joint_state(packet.data),))
                    if (not has_arm and not x1_default and selected_topics is None
                            and source == _ARM_ACTION and source in action_topics and source in record_only):
                        raise ValueError('recorded arm actions lack driver publication evidence; '
                                         'select the grip topic explicitly for hand-only replay')
                if correction_hands:
                    correction_hands = {t: names for t, names in correction_hands.items()
                                        if t in action_topics and t not in record_only
                                        and (selected_topics is None or t in selected_topics)}
                    hand_only = bool(correction_hands) and not has_arm
                if grips:
                    if public_topic not in record_only and (public_topic == GRIP_TARGETS or public_topic in action_topics):
                        replaced_hands = grips.native_topics_to_replace(reader, action_topics, not has_arm)
                        hand_only = not has_arm and bool(replaced_hands)
                        if public_topic == GRIP_TARGETS:
                            # A missing logical axis means unknown; competing native/legacy
                            # commands must not bypass the recorded logical contract.
                            replaced_hands = {topic for topic, _ in grips.sides.values()}
                            if not has_arm and not hand_only:
                                raise ValueError('No valid recorded grip or arm actions to drive')
                    else:
                        grips = None
                if x1_default and not hand_only:
                    if not has_arm:
                        raise ValueError('X1 drive replay needs recorded final actions; '
                                         'observations and training labels can be inspected without driving')
                    if (not recording_metadata.get('robot_api_schema')
                            and not active_api.get('robot_api_schema')):
                        # Platform-selected MCAPs can omit the session metadata.
                        # Model-name CDR stays on the normal fast path after this check.
                        first = next(reader.iter_messages(topics=[source]), None)
                        if first is None:
                            raise ValueError('X1 drive replay command stream is empty')
                        if any(n in _X1_MOTION_JOINTS for n in read_joint_state(first[2].data).name):
                            raise ValueError('public X1 command names require a verified historical mapping revision')

                if published_only and (motion_source != SERVO_J_COMMANDED_STATE or grips is None):
                    raise ValueError("This Motion recording has no verified published-target replay contract")
                if public_servos is not None:
                    plan = public_servos.select(reader)
                    # Validate every selected command before arming the output.
                    for _ in public_servos.messages(reader, list(plan)):
                        pass

            if public_servos is not None:
                self._selected_topics = list(plan)
                self._topic_remap = plan
            elif selected_topics is not None:
                self._selected_topics = list(selected_topics)
                self._topic_remap = dict(topic_remap or {})
            elif mode == "drive":
                # In drive mode, we isolate robot actuator commands + visualization target markers,
                # ensuring the simulator or real robot executes the joints and tracks the end-effector marker.
                drive_passthrough = {
                    "/action/ee_poses",
                    "/control/solver/ee_targets",
                    "/observation/ee_poses",
                    "/action/base/command",
                    "/action/hands/joint_targets",
                    "/action/left_hand/joint_states",
                    "/action/right_hand/joint_states",
                    "/io_teleop/target_ee_poses",
                    "/io_teleop/controller_target_ee_poses",
                    "/io_teleop/actual_ee_poses",
                }
                legacy_drive_remap = {
                    "/io_teleop/target_base_move": "/action/base/command",
                    "/io_teleop/joint_cmd_finger_left": "/action/left_hand/joint_states",
                    "/io_teleop/joint_cmd_finger_right": "/action/right_hand/joint_states",
                }
                drive_passthrough.update(legacy_drive_remap)
                if hand_only:
                    self._selected_topics = [t for t in avail_topics if t in drive_passthrough]
                    self._topic_remap = dict(legacy_drive_remap)
                elif "/internal/recording/published_action" in avail_topics:
                    self._selected_topics = [t for t in avail_topics if t in drive_passthrough
                                             or t == '/internal/recording/published_action']
                    self._topic_remap = dict(legacy_drive_remap)
                    self._topic_remap['/internal/recording/published_action'] = '/action/joint_states'
                elif "/io_teleop/joint_cmd" in avail_topics:
                    self._selected_topics = [
                        t for t in avail_topics
                        if t in drive_passthrough or t == "/io_teleop/joint_cmd"
                    ]
                    self._topic_remap = dict(legacy_drive_remap)
                    self._topic_remap["/io_teleop/joint_cmd"] = "/action/joint_states"
                elif "/action/joint_states" in avail_topics:
                    self._selected_topics = [
                        t for t in avail_topics
                        if t in drive_passthrough or t == "/action/joint_states"
                    ]
                    self._topic_remap = dict(legacy_drive_remap)
                elif "/io_teleop/joint_cmd_arm" in avail_topics:
                    self._selected_topics = [
                        t for t in avail_topics
                        if t in drive_passthrough or t == "/io_teleop/joint_cmd_arm"
                    ]
                    self._topic_remap = dict(legacy_drive_remap)
                elif "/control/solver/joint_targets" in avail_topics:
                    self._selected_topics = [
                        t for t in avail_topics
                        if t in drive_passthrough or t == "/control/solver/joint_targets"
                    ]
                    self._topic_remap = dict(legacy_drive_remap)
                elif "/io_teleop/joint_states" in avail_topics:
                    self._selected_topics = [
                        t for t in avail_topics
                        if t in drive_passthrough or t == "/io_teleop/joint_states"
                    ]
                    self._topic_remap = {"/io_teleop/joint_states": "/io_teleop/joint_cmd"}
                elif "/observation/joint_states" in avail_topics:
                    self._selected_topics = [
                        t for t in avail_topics
                        if t in drive_passthrough or t == "/observation/joint_states"
                    ]
                    self._topic_remap = {"/observation/joint_states": "/action/joint_states"}
                else:
                    self._selected_topics = []
                    self._topic_remap = {}
            else:
                self._selected_topics = []
                self._topic_remap = {}
                if (
                    self._recorded_profile_id == "x1"
                    and "/internal/recording/published_action" in avail_topics
                ):
                    self._topic_remap["/internal/recording/published_action"] = "/action/joint_states"

            if grips:
                self._selected_topics = [t for t in self._selected_topics
                                         if self._topic_remap.get(t, t) not in replaced_hands]
                if not motion_source and grips.topic != SERVO_J_COMMANDED_STATE and SERVO_J_COMMANDED_STATE in self._selected_topics:
                    self._selected_topics.remove(SERVO_J_COMMANDED_STATE)
                if grips.topic not in self._selected_topics:
                    self._selected_topics.append(grips.topic)
            if motion_source:
                include_body = selected_topics is None or any(
                    t in selected_topics for t in (_ARM_ACTION, motion_source))
                # Only the declared command streams can drive Motion. In a correction
                # slot, a cached initial logical grip may precede manual ownership.
                self._selected_topics = list(correction_hands)
                self._topic_remap = {}
                if grips:
                    self._selected_topics.append(grips.topic)
                if include_body and has_arm:
                    self._selected_topics.append(motion_source)
                    self._topic_remap[motion_source] = _ARM_ACTION
                elif include_body and not hand_only:
                    raise ValueError('Motion replay has no recorded final arm command')
                if not self._selected_topics:
                    raise ValueError('No selected Motion replay source')
            if public_replay:
                # Old DAgger public recordings use /action for final commands.
                # Ordinary X1 captures may also store feedback/NaN training labels there.
                source = (_PUBLISHED_ACTION if _PUBLISHED_ACTION in avail_topics else _ARM_ACTION)
                if (source not in action_topics or source in record_only
                        or (source == _ARM_ACTION and (
                            '/events/recording/action_provenance' in avail_topics
                            or recording_metadata.get('capture_mode') not in {'full_session', 'corrections_only'}))):
                    raise ValueError('X1 drive replay needs recorded final actions; this file has no verified command stream')
                if (source not in self._selected_topics or self._topic_remap.get(source, source) != _ARM_ACTION
                        or any(self._topic_remap.get(t, t) == _ARM_ACTION
                               for t in self._selected_topics if t != source)):
                    raise ValueError('public X1 drive replay requires the original final command stream')
                if any(self._topic_remap.get(t, t) in {'/action/left_hand/joint_states',
                           '/action/right_hand/joint_states', '/action/hands/joint_targets'}
                       for t in self._selected_topics):
                    raise ValueError('public X1 drive replay has no verified historical hand mapping')
            # Pause live teleop controller to prevent conflict over /action/joint_states
            ros = self._get_ros()
            if public_servos is not None and (
                    getattr(ros, "supports_replay_alignment", False) is not True
                    or not all(callable(getattr(ros, name, None))
                               for name in ("begin_replay", "end_replay", "publish_replay_servo",
                                            "replay_delivery_complete", "start_replay_alignment"))):
                raise RuntimeError("Public Servo replay requires a fenced replay bridge")
            if ros is not None and hasattr(ros, "begin_replay"):
                armed = ros.begin_replay()
                if armed is False or (public_servos is not None and armed is not True):
                    raise RuntimeError(
                        "replay requires hardware_ready=true and an enabled command output"
                    )
                self._replay_interlock_armed = True
            if ros is not None and hasattr(ros, "publish"):
                ros.publish("/control/teleop/enabled", "std_msgs/msg/Bool", {"data": False})

            self._home_available = False
            self._aligning = False
            self._state = "playing"
            # A worker owns these events for its entire lifetime. A new play
            # can never clear the cancellation token of an earlier producer.
            self._stop_event = threading.Event()
            self._pause_event = threading.Event()
            self._pause_event.set()
            generation = self._play_generation
            self._state = "playing"
            self._thread = threading.Thread(
                target=self._run,
                args=(target, self._stop_event, self._pause_event, generation,
                      frozenset(self._selected_topics), self._topic_remap, public_replay, grips, correction_hands, native_projection,
                      native_replay, public_servos),
                name=f"TopicPlayer-{filename}",
                daemon=True,
            )
            self._thread.start()
            status = self.status()
        self._notify_state("replay_started")
        return status

    def pause(self) -> dict[str, Any]:
        changed = False
        with self._lock:
            if self._state == "playing":
                self._pause_event.clear()
                self._state = "paused"
                changed = True
            status = self.status()
        if changed:
            self._notify_state("replay_paused")
        return status

    def resume(self) -> dict[str, Any]:
        changed = False
        with self._lock:
            if self._state == "paused":
                self._pause_event.set()
                self._state = "playing"
                changed = True
            status = self.status()
        if changed:
            self._notify_state("replay_resumed")
        return status

    def set_speed(self, speed: float) -> dict[str, Any]:
        with self._lock:
            self._speed = max(0.1, min(10.0, float(speed)))
            return self.status()

    def stop(self, require_reset: bool = True) -> dict[str, Any]:
        with self._lock:
            was_active = self._state in {"playing", "paused"}
            was_waiting_for_reset = self._requires_reset
            self._stop_locked()
            needs_reset = was_active or was_waiting_for_reset
            self._state = "stopped" if needs_reset and require_reset else "idle"
            self._requires_reset = bool(require_reset and needs_reset)
            self._release_replay_interlock(require_reset=self._requires_reset)
            if was_active:
                self._home_available = self._requires_reset
            status = self.status()
        if was_active or was_waiting_for_reset:
            self._notify_state("replay_stopped")
        return status

    def acknowledge_reset(self) -> dict[str, Any]:
        with self._lock:
            changed = self._requires_reset
            self._requires_reset = False
            if self._state in {"completed", "stopped", "error"}:
                self._state = "idle"
            status = self.status()
        if changed:
            self._notify_state("replay_reset")
        return status

    def return_home(self, request_home: Callable[[bool], bool]) -> dict[str, Any]:
        """Keep the home action available through an explicit output resume."""
        with self._lock:
            if self._state in {"playing", "paused"} or self._replay_interlock_armed:
                raise ValueError("请先结束或停止回放")
            if not self._home_available:
                raise ValueError("当前没有待回初始位姿的回放")
            if not request_home(not self._requires_reset):
                raise ValueError("回初始位姿请求未被控制进程接受")
            self._requires_reset = False
            self._home_available = False
            self._state = "idle"
            status = self.status()
        self._notify_state("replay_home_requested")
        return status

    def _stop_locked(self) -> None:
        self._stop_event.set()
        self._pause_event.set()
        self._aligning = False
        self._play_generation += 1
        # Keep the actual worker reference until it exits. play() refuses a
        # second producer while an old reader/provider call is still blocked.
        # Joining here would deadlock a worker waiting for this same lock.

    def _release_replay_interlock(self, *, require_reset: bool) -> None:
        if not self._replay_interlock_armed:
            return
        ros = self._get_ros()
        try:
            if ros is not None and hasattr(ros, "end_replay"):
                ros.end_replay(require_reset=require_reset)
        except RuntimeError as exc:
            logger.warning("failed to release replay interlock cleanly: %s", exc)
        finally:
            self._replay_interlock_armed = False

    def _replay_current(self, generation, stop_event):
        with self._lock:
            return generation == self._play_generation and not stop_event.is_set()

    @staticmethod
    def _drive_arm_payload(data, msg_type, native_projection, public_replay):
        if msg_type != 'sensor_msgs/msg/JointState':
            raise ValueError('invalid recorded arm drive message type')
        if native_projection:
            sample = read_joint_state(data)
            target = native_projection.native_command(sample.name, sample.position)
            return position_label(sample.header_prefix, *target) if target else None
        return public_replay.command(data) if public_replay else data

    def _align_to_start(
        self,
        reader: Any,
        source_topics: list[str],
        channels: dict[int, tuple[str, str]],
        ros: Any,
        generation: int,
        stop_event: threading.Event,
        pause_event: threading.Event,
        public_replay: Any = None,
        grips=None,
        native_projection=None,
        public_servos=None,
    ) -> None:
        """Smoothly move arms/hands to replay frame 0 before starting replay timing."""
        arm_raw: bytes | None = None
        hand_raws: dict[str, bytes] = {}
        want_hands = {
            t for t, _ in channels.values()
            if t in {"/action/left_hand/joint_states", "/action/right_hand/joint_states"}
        }
        logical_hands = grips is not None and grips.topic == GRIP_TARGETS
        arm_time = None
        first_log_time: int | None = None
        samples = (public_servos.messages(reader, source_topics) if public_servos is not None
                   else reader.iter_messages(topics=source_topics))
        for _schema, channel, message in samples:
            if stop_event.is_set() or not self._replay_current(generation, stop_event):
                return
            chan_info = channels.get(channel.id)
            if chan_info is None:
                continue
            if first_log_time is None:
                first_log_time = message.log_time
            if public_servos is not None and message.log_time > first_log_time:
                # Later hand and arm requests belong at their original replay times.
                break
            t_topic = chan_info[0]
            if t_topic == "/action/joint_states" and arm_raw is None:
                arm_raw = self._drive_arm_payload(message.data, chan_info[1], native_projection, public_replay)
                if arm_raw is not None:
                    arm_time = message.log_time
            elif logical_hands and t_topic == grips.topic and (arm_time is None or message.log_time <= arm_time):
                # The sampler's complete frame defines the known bits at the arm
                # start. A later transition must occur at its original replay time.
                hand_raws.clear()
                for name, bit, header in grips.bits(message.data):
                    topic, grip = grips.sides[name]
                    hand_raws[topic] = position_label(header, grip.command_names, grip.encode(bit))
            elif public_servos is None and t_topic in want_hands and t_topic not in hand_raws:
                hand_raws[t_topic] = message.data
            if (arm_raw is not None and want_hands <= hand_raws.keys()
                    and (not logical_hands or message.log_time > arm_time)):
                break
            if (
                first_log_time is not None
                and arm_raw is not None
                and message.log_time - first_log_time > 500_000_000
            ):
                break
        if arm_raw is None:
            return
        result = ros.start_replay_alignment(arm_raw, hand_raws)
        if not isinstance(result, dict) or result.get("state") != "aligning":
            return
        with self._lock:
            if not self._replay_current(generation, stop_event):
                return
            self._aligning = True
        self._notify_state("replay_aligning")
        was_paused = False
        try:
            while not stop_event.is_set():
                if not self._replay_current(generation, stop_event):
                    return
                is_paused = not pause_event.is_set()
                if is_paused and not was_paused:
                    ros.pause_replay_alignment()
                    was_paused = True
                elif not is_paused and was_paused:
                    ros.resume_replay_alignment()
                    was_paused = False
                status = ros.replay_alignment_status()
                state_val = status.get("state") if isinstance(status, dict) else "aligned"
                if state_val == "aligned":
                    break
                if state_val in {"error", "aborted"}:
                    raise RuntimeError(status.get("error") or "replay alignment failed")
                stop_event.wait(0.015)
        finally:
            with self._lock:
                self._aligning = False
        if not stop_event.is_set() and self._replay_current(generation, stop_event):
            self._notify_state("replay_aligned")

    def _run(self, target_path: Path, stop_event, pause_event, generation,
             selected, remap, public_replay, grips, correction_hands, native_projection, native_replay, public_servos=None) -> None:
        try:
            while not stop_event.is_set():
                last_grip = {}
                with target_path.open("rb") as stream:
                    reader = make_reader(stream)
                    summary = reader.get_summary()
                    if not summary or not summary.statistics:
                        raise ValueError(f"invalid or empty MCAP file: {target_path.name}")

                    if public_servos is not None and public_servos.select(reader) != remap:
                        raise ValueError("Public Servo recording channels changed before playback")
                    stats = summary.statistics
                    total_msgs = stats.message_count
                    start_ns = stats.message_start_time
                    end_ns = stats.message_end_time
                    duration_sec = (end_ns - start_ns) / 1e9 if end_ns > start_ns else 0.0

                    schemas = {s_id: s.name for s_id, s in summary.schemas.items()}
                    # New bags can contain copies of solver inputs and outputs under
                    # their historic names. Never send those back into a live solver.
                    record_only = {m.metadata['topic'] for m in reader.iter_metadata()
                                   if m.name == 'hc_teleop.record_only' and 'topic' in m.metadata}
                    record_only.update((
                        '/control/joint_cmd',
                        '/events/recording/action_provenance',
                        '/events/recording/sample_provenance',
                    ))
                    live_x1 = bool({"x1", "x1l"} & {self._recorded_profile_id, str(self._get_active_profile() or "").strip()})
                    if live_x1:
                        # X1 captures store the final joint command. Solver labels,
                        # hardware smoother output, live joint feedback, status and
                        # dataset projections are never an additional command stream.
                        record_only.update((
                            '/action/ee_poses',
                            '/control/solver/ee_targets',
                            '/control/solver/joint_targets',
                            '/observation/ee_poses',
                            '/control/vr/joint_states',
                            '/observation/joint_states',
                            '/observation/left_arm/joint_states',
                            '/observation/right_arm/joint_states',
                            '/observation/waist/joint_states',
                            '/observation/left_arm/ee_pose',
                            '/observation/right_arm/ee_pose',
                            '/observation/head/pose',
                            '/observation/headset/pose',
                            '/action/left_arm/joint_states',
                            '/action/right_arm/joint_states',
                            '/action/waist/joint_states',
                            '/action/left_arm/ee_pose',
                            '/action/right_arm/ee_pose',
                            '/action/head/pose',
                            '/status/control/ownership',
                            '/status/teleop',
                            '/status/hardware/ready',
                            '/status/base',
                            '/vrdata',
                        ))
                    if native_replay and _published_native_arm(
                            stream, reader, str(self._get_active_profile() or '').strip(),
                            self._get_active_api_metadata()) != native_replay:
                        raise ValueError('native arm publication evidence changed before replay')
                    channels: dict[int, tuple[str, str]] = {}
                    source_topics_set: set[str] = set()
                    selected_total = 0
                    msg_counts = getattr(stats, "channel_message_counts", None) or {}
                    for channel_id, c in summary.channels.items():
                        if public_servos is not None and c.topic not in selected:
                            continue
                        dst = remap.get(c.topic, c.topic)
                        if c.topic in record_only and public_servos is None:
                            verified_arm = native_replay and c.topic == dst == _ARM_ACTION
                            remapped_state = c.topic == "/observation/joint_states" and dst == _ARM_ACTION
                            if not (verified_arm or remapped_state):
                                continue
                        if selected and c.topic not in selected and dst not in selected:
                            continue
                        if c.topic == GRIP_TARGETS and not (grips and c.topic == grips.topic):
                            continue  # Only the live control sampler may originate this status.
                        if grips and c.topic == grips.topic:
                            if schemas.get(c.schema_id) == 'sensor_msgs/msg/JointState' and c.message_encoding == 'cdr':
                                channels[channel_id] = (grips.topic, schemas[c.schema_id])
                                source_topics_set.add(c.topic)
                                selected_total += int(msg_counts.get(channel_id, 0))
                            continue
                        if public_servos is None and live_x1 and dst not in correction_hands and dst not in {
                            _ARM_ACTION, "/action/base/command", "/action/hands/joint_targets",
                            "/action/left_hand/joint_states", "/action/right_hand/joint_states",
                        }:
                            continue
                        msg_type = schemas.get(c.schema_id, "std_msgs/msg/String")
                        if "/msg/" in msg_type and (not getattr(c, "message_encoding", "") or c.message_encoding == "cdr"):
                            channels[channel_id] = (dst, msg_type)
                            source_topics_set.add(c.topic)
                            selected_total += int(msg_counts.get(channel_id, 0))

                    source_topics = sorted(source_topics_set)
                    if not source_topics:
                        total_msgs = 0
                    elif selected_total > 0 or msg_counts:
                        total_msgs = selected_total
                    else:
                        total_msgs = stats.message_count

                    with self._lock:
                        if not self._replay_current(generation, stop_event):
                            return
                        self._total_messages = total_msgs
                        self._duration_sec = duration_sec

                    if (
                        source_topics
                        and any(t == "/action/joint_states" for t, _ in channels.values())
                    ):
                        ros = self._get_ros()
                        if not self._replay_current(generation, stop_event):
                            return
                        if ros is not None and getattr(ros, "supports_replay_alignment", False) is True:
                            self._align_to_start(
                                reader,
                                source_topics,
                                channels,
                                ros,
                                generation,
                                stop_event,
                                pause_event,
                                public_replay=public_replay, grips=grips, native_projection=native_projection,
                                public_servos=public_servos,
                            )
                            if stop_event.is_set() or not self._replay_current(generation, stop_event):
                                return

                    t0_log: int | None = None
                    bag_t0_log: int | None = None
                    prev_msg_log: int | None = None
                    t0_mono = time.monotonic()
                    active_speed = self._speed
                    msg_idx = 0

                    msg_iter = (public_servos.messages(reader, source_topics) if public_servos is not None
                                else reader.iter_messages(topics=source_topics) if source_topics else ())
                    for schema, channel, message in msg_iter:
                        if stop_event.is_set():
                            break

                        chan_info = channels.get(channel.id)
                        if chan_info is None:
                            continue

                        if not pause_event.is_set():
                            pause_start = time.monotonic()
                            pause_event.wait()
                            if stop_event.is_set():
                                break
                            pause_duration = time.monotonic() - pause_start
                            if t0_log is not None:
                                t0_mono += pause_duration

                        with self._lock:
                            current_speed = self._speed

                        if t0_log is None:
                            t0_log = message.log_time
                            bag_t0_log = message.log_time
                            t0_mono = time.monotonic()
                            active_speed = current_speed
                        elif current_speed != active_speed:
                            now_anchor = time.monotonic()
                            t0_log = prev_msg_log if prev_msg_log is not None else message.log_time
                            t0_mono = now_anchor
                            active_speed = current_speed

                        prev_msg_log = message.log_time
                        log_offset = (message.log_time - t0_log) / 1e9
                        target_mono = t0_mono + (log_offset / active_speed if active_speed > 0 else 0.0)

                        while not stop_event.is_set():
                            if not pause_event.is_set():
                                pause_start = time.monotonic()
                                pause_event.wait()
                                if stop_event.is_set():
                                    break
                                pause_duration = time.monotonic() - pause_start
                                t0_mono += pause_duration
                                target_mono += pause_duration
                            remaining = target_mono - time.monotonic()
                            if remaining <= 0:
                                break
                            stop_event.wait(min(remaining, 0.02))

                        if stop_event.is_set():
                            break

                        if chan_info and grips and channel.topic == grips.topic:
                            bits = list(grips.bits(message.data))
                            if grips.topic == GRIP_TARGETS:
                                current = {name: bit for name, bit, _ in bits}
                                bits = [(name, bit, header) for name, bit, header in bits
                                        if last_grip.get(name) != bit]
                                last_grip = current
                            for name, bit, header in bits:
                                hand_topic, grip = grips.sides[name]
                                raw = position_label(header, grip.command_names, grip.encode(bit))
                                ros = self._get_ros()
                                if not self._replay_current(generation, stop_event):
                                    return
                                if ros is None or ros.publish_raw(hand_topic, chan_info[1], raw) is False:
                                    raise RuntimeError(f'control bridge refused replay of {name}')
                        elif chan_info and public_servos is not None:
                            group = public_servos.group_names[channel.topic]
                            ros = self._get_ros()
                            if not self._replay_current(generation, stop_event):
                                return
                            if ros is None or ros.publish_replay_servo(group, message.data) is not True:
                                raise RuntimeError(f"control bridge refused public ServoJ replay for {group}")
                        elif chan_info:
                            target_topic, msg_type = chan_info
                            ros = self._get_ros()
                            # The provider may have waited while stop/reset
                            # revoked this producer. Recheck its own lease,
                            # never acquire a new replay's current fence.
                            if not self._replay_current(generation, stop_event):
                                return
                            if ros is not None and hasattr(ros, "publish_raw"):
                                data = message.data
                                if target_topic in correction_hands:
                                    sample = read_joint_state(data)
                                    if (tuple(sample.name) != correction_hands[target_topic]
                                            or len(sample.position) != len(sample.name)
                                            or not all(math.isfinite(value) for value in sample.position)):
                                        raise ValueError(f'invalid recorded hand command on {target_topic}')
                                if target_topic == _ARM_ACTION and (native_projection or public_replay):
                                    data = self._drive_arm_payload(data, msg_type, native_projection, public_replay)
                                    if data is None:
                                        continue
                                accepted = ros.publish_raw(target_topic, msg_type, data)
                                if accepted is False and (target_topic in correction_hands or target_topic in {
                                        _ARM_ACTION, '/io_teleop/joint_cmd', '/action/base/command',
                                        '/action/hands/joint_targets', '/action/left_hand/joint_states',
                                        '/action/right_hand/joint_states'}):
                                    raise RuntimeError(f'replay command was refused by the control bridge: {target_topic}')
                            elif target_topic == _ARM_ACTION or target_topic in correction_hands:
                                raise RuntimeError(f'control bridge unavailable for {target_topic}')

                        msg_idx += 1
                        cur_time = (message.log_time - bag_t0_log) / 1e9 if bag_t0_log is not None else 0.0
                        progress = (msg_idx / total_msgs * 100.0) if total_msgs > 0 else 0.0

                        if msg_idx % 10 == 0 or msg_idx == total_msgs:
                            with self._lock:
                                if not self._replay_current(generation, stop_event):
                                    return
                                self._current_message_index = msg_idx
                                self._current_time_sec = cur_time
                                self._progress = progress

                # publish_raw queues final outputs. Leave ownership armed until the
                # ROS executor confirms every accepted actuator publication.
                ros = self._get_ros()
                delivered = getattr(ros, 'replay_delivery_complete', None)
                if callable(delivered) and self._replay_interlock_armed:
                    deadline = time.monotonic() + 3.
                    while self._replay_current(generation, stop_event) and not delivered():
                        if time.monotonic() >= deadline:
                            raise RuntimeError('timed out waiting for queued replay commands to publish')
                        stop_event.wait(.005)
                with self._lock:
                    if not self._loop or not self._replay_current(generation, stop_event):
                        break
                    self._current_message_index = 0
                    self._current_time_sec = 0.0
                    self._progress = 0.0

            with self._lock:
                if self._replay_current(generation, stop_event):
                    self._state = "completed"
                    self._progress = 100.0
                    self._requires_reset = True
                    self._release_replay_interlock(require_reset=True)
                    self._home_available = True
            if self._replay_current(generation, stop_event):
                self._notify_state("replay_completed")
        except Exception as exc:
            with self._lock:
                if not self._replay_current(generation, stop_event):
                    return
                logger.exception("Playback failed: %s", exc)
                self._state = "error"
                self._error = str(exc)
                self._requires_reset = True
                self._release_replay_interlock(require_reset=True)
                self._home_available = True
            self._notify_state("replay_error")
